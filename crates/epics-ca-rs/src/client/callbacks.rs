//! The thread a client runs its users' code on.
//!
//! libca calls a context's subscription callbacks, get callbacks and
//! exception handler under the context's callback lock, on its own
//! auxiliary threads (`tcpiiu.cpp:502`, `cac.cpp:867`, `cac.cpp:1082-1119`,
//! `tcpRecvWatchdog.cpp:75`), so one that blocks holds that context and no
//! other. Here each of them is a job on the client's [`CallbackLane`]: one
//! thread of its own, never a runtime worker nor a thread a circuit or the
//! coordinator runs on, taking the jobs one at a time, each circuit's in
//! the order queued and the circuits in turn.

use std::cell::Cell;
use std::collections::{HashMap, HashSet, VecDeque};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex as StdMutex, MutexGuard};
use std::task::Waker;

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::background::{DedicatedExecutor, facility};
use epics_base_rs::runtime::sync::{broadcast, mpsc, oneshot};
use epics_base_rs::runtime::task::{Reactor, ThreadPriority};
use epics_base_rs::server::snapshot::Snapshot;

use super::state::{ConnFold, ConnState, ConnectionEvent};
use super::subscription::MonitorDeliveryOutcome;
use super::types::{Delivery, DeliveryFence, FencePoint};

/// libca runs the callbacks on `CAC-TCP-recv`, one band below the thread
/// that created the context (`tcpiiu.cpp:677`).
const CALLBACK_PRIORITY: ThreadPriority =
    ThreadPriority::Custom(ThreadPriority::Medium.value() - 1);

type Job = Box<dyn FnOnce() + Send>;

thread_local! {
    static IN_CALLBACK: Cell<bool> = const { Cell::new(false) };
}

/// Whether the calling thread is running a client's user code: libca's
/// `caClientCallbackThreadId` (`tcpiiu.cpp:459`, `:1719`).
pub(crate) fn in_callback() -> bool {
    IN_CALLBACK.get()
}

/// Run `job` as user code, wherever it runs.
fn call(job: impl FnOnce()) {
    struct Restore(bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            IN_CALLBACK.set(self.0);
        }
    }
    let _restore = Restore(IN_CALLBACK.replace(true));
    job();
}

/// Where a job queues on its client's lane: a circuit's own queue, or the
/// client's for work of no circuit. libca reads each circuit on a thread
/// of its own, which takes the callback lock for a batch in turn with the
/// others (`tcpiiu.cpp:502`); here the lane serves its queues in turn, one
/// job of each, so a circuit's callbacks wait for another circuit's one
/// job at a time, never for its whole backlog. A batch of channel turns
/// that waits for a job of another circuit holds back only the releases
/// from the first delivery it holds on, and the failure points of its
/// channels' IO ([`Backlog::hold`]).
pub(crate) struct LaneQueue {
    id: u64,
    /// The exceptions raised on it, the replies its circuit read and its
    /// failure points, each a barrier among the deliveries of the circuit's
    /// channels ([`ChannelLane`]).
    barriers: AtomicU64,
    /// Jobs queued here and not yet returned.
    queued: AtomicUsize,
    /// Jobs ever queued here: the number of the newest, given out once
    /// that job is on the lane or its tail, so a job told to wait for it
    /// never waits for one the lane does not hold.
    sent: AtomicU64,
    /// Held while a job takes its number and goes on the lane or its tail,
    /// so the jobs reach either in the order of their numbers.
    sending: parking_lot::Mutex<()>,
    /// Every job up to this number has returned: job `n` has returned once
    /// this is `n` or more.
    returned: AtomicU64,
    /// Jobs past `returned` that returned ahead of an earlier one.
    ahead: parking_lot::Mutex<HashSet<u64>>,
    /// The release job queued here last, by number, with the deliveries it
    /// holds until it runs.
    releasing: parking_lot::Mutex<Option<(u64, Arc<parking_lot::Mutex<Releases>>)>>,
    /// The batch of channel turns queued here last.
    open: parking_lot::Mutex<Option<Arc<Batch>>>,
    /// The number of the newest exception raised here.
    raised: AtomicU64,
}

/// The deliveries a release job drops, at most one per fence. It takes in
/// more only until the lane first examines it ([`Backlog::hold`]), so the
/// lane decides whether it waits on every delivery it will drop.
enum Releases {
    Open(Vec<Delivery>),
    Closed(Vec<Delivery>),
}

impl Releases {
    fn close(&mut self) {
        if let Self::Open(held) = self {
            *self = Self::Closed(std::mem::take(held));
        }
    }

    fn take(&mut self) -> Vec<Delivery> {
        match std::mem::replace(self, Self::Closed(Vec::new())) {
            Self::Open(held) | Self::Closed(held) => held,
        }
    }
}

/// The channels whose IO a failure point settles ([`CallbackLane::point`]).
enum Settles {
    Circuit,
    Channels(HashSet<u64>),
}

/// Queue ids, unique for the process.
static NEXT_QUEUE: AtomicU64 = AtomicU64::new(0);

/// Channel ids, unique for the process.
static NEXT_CHANNEL: AtomicU64 = AtomicU64::new(0);

impl LaneQueue {
    /// A circuit's queue, or a lane's own.
    pub(crate) fn new() -> Arc<Self> {
        Arc::new(Self {
            id: NEXT_QUEUE.fetch_add(1, Ordering::Relaxed),
            barriers: AtomicU64::new(0),
            queued: AtomicUsize::new(0),
            sent: AtomicU64::new(0),
            sending: parking_lot::Mutex::new(()),
            returned: AtomicU64::new(0),
            ahead: parking_lot::Mutex::new(HashSet::new()),
            releasing: parking_lot::Mutex::new(None),
            open: parking_lot::Mutex::new(None),
            raised: AtomicU64::new(0),
        })
    }

    /// Let no update to come take the place of one queued before.
    pub(crate) fn bar(&self) {
        self.barriers.fetch_add(1, Ordering::SeqCst);
    }

    /// Its own among all of the process's.
    pub(crate) fn id(&self) -> u64 {
        self.id
    }

    fn finish(&self, number: u64) {
        let mut ahead = self.ahead.lock();
        let mut returned = self.returned.load(Ordering::SeqCst);
        if number != returned + 1 {
            ahead.insert(number);
            return;
        }
        returned = number;
        while ahead.remove(&(returned + 1)) {
            returned += 1;
        }
        self.returned.store(returned, Ordering::SeqCst);
    }
}

/// A job of another queue that a job waits for: number `number` of
/// `queue`.
#[derive(Clone)]
struct After {
    queue: Arc<LaneQueue>,
    number: u64,
}

impl After {
    fn returned(&self) -> bool {
        self.queue.returned.load(Ordering::SeqCst) >= self.number
    }
}

/// Channel turns between two barriers of a queue, run as one job of it
/// in the order they joined. A turn joins a batch while it is the queue's
/// newest job and has not started, if it waits for as much as the turn
/// must, so the channels of a circuit add the lane one job per run of their
/// turns between other jobs, not one each.
struct Batch {
    barrier: u64,
    /// Its number on its queue.
    number: AtomicU64,
    /// The job of another queue it waits for.
    after: Option<After>,
    /// It holds an update or an answer, whose delivery a release queued
    /// after it drops ([`CallbackLane::release`]).
    deliveries: AtomicBool,
    roster: parking_lot::Mutex<Roster>,
}

struct Roster {
    /// It takes no more turns: it has started, or the lane has examined it
    /// to run it or to hold it behind a failure point.
    closed: bool,
    /// Keyed in the order joined, with the id of the turn's channel.
    turns: VecDeque<(u64, u64, Job)>,
    next_key: u64,
}

impl Roster {
    /// It holds a turn of a channel whose IO `settles` settles.
    fn seats(&self, settles: &Settles) -> bool {
        match settles {
            Settles::Circuit => !self.turns.is_empty(),
            Settles::Channels(ids) => self.turns.iter().any(|(_, id, _)| ids.contains(id)),
        }
    }
}

impl Batch {
    fn newest_on(&self, queue: &LaneQueue) -> bool {
        self.number.load(Ordering::SeqCst) == queue.sent.load(Ordering::SeqCst)
    }

    fn covers(&self, after: Option<&After>) -> bool {
        match (after, &self.after) {
            (None, None) => true,
            (Some(after), Some(own)) => {
                after.queue.id == own.queue.id && after.number == own.number
            }
            _ => false,
        }
    }

    fn join(self: &Arc<Self>, channel: u64, turn: Job) -> Result<Staff, Job> {
        let mut roster = self.roster.lock();
        if roster.closed {
            return Err(turn);
        }
        let key = roster.next_key;
        roster.next_key += 1;
        roster.turns.push_back((key, channel, turn));
        Ok(Staff {
            batch: self.clone(),
            key,
        })
    }

    /// Run the turns still in it, a panic in one leaving the rest to run:
    /// each is the only turn at its channel's place.
    fn run(&self) {
        self.roster.lock().closed = true;
        loop {
            let Some((_, _, turn)) = self.roster.lock().turns.pop_front() else {
                return;
            };
            let _ = facility::contain(std::panic::AssertUnwindSafe(turn));
        }
    }
}

/// A channel turn in its [`Batch`].
struct Staff {
    batch: Arc<Batch>,
    key: u64,
}

impl Staff {
    /// Take the turn out of its batch, if the batch has not reached it.
    fn recall(&self) -> Option<Job> {
        let mut roster = self.batch.roster.lock();
        let i = roster
            .turns
            .binary_search_by_key(&self.key, |(key, _, _)| *key)
            .ok()?;
        let turn = roster.turns.remove(i).map(|(_, _, turn)| turn);
        if roster.turns.is_empty() {
            roster.turns = VecDeque::new();
        }
        turn
    }
}

/// A job on its way to the lane.
struct Queued {
    number: u64,
    job: Job,
    kind: Kind,
}

enum Kind {
    Batch(Arc<Batch>),
    /// A release of deliveries ([`CallbackLane::release`]).
    Release(Arc<parking_lot::Mutex<Releases>>),
    /// A failure point of IO ([`CallbackLane::point`]).
    Point(Settles),
    /// An exception, or work of no channel.
    Other,
}

enum Msg {
    Run(Arc<LaneQueue>, Queued),
    /// The executor the lane runs on, so the lane drops it on its own
    /// thread when it ends, where dropping it joins nothing.
    Hold(DedicatedExecutor),
    End,
}

/// A client's queue of user code: jobs queue on a [`LaneQueue`] each, and
/// run one at a time, those of a queue in the order queued, the queues
/// taking turns a job at a time. Once the lane has ended and run every job
/// queued before, a job runs where it is queued.
#[derive(Clone)]
pub(crate) struct CallbackLane {
    tx: mpsc::UnboundedSender<Msg>,
    shared: Arc<Shared>,
}

struct Shared {
    /// The queue of the client's work of no circuit.
    client: Arc<LaneQueue>,
    /// The jobs the closed channel refuses.
    tail: parking_lot::Mutex<Tail>,
}

#[derive(Default)]
struct Tail {
    jobs: VecDeque<(Arc<LaneQueue>, u64, Job)>,
    /// A thread is running `jobs`: the lane's own from `Msg::End` until it
    /// has run every job queued, then the first caller to find none running.
    running: bool,
}

/// The ended lane's tail, for the caller that found no thread running it.
#[must_use]
struct TailDue(Option<Arc<Shared>>);

impl TailDue {
    fn run(self) {
        if let Some(shared) = self.0 {
            shared.run_tail();
        }
    }
}

/// The lane thread's jobs taken off the channel, by queue, the queues due
/// a turn in the order they are served, and the held batches that wait for
/// a job of another queue, by that queue.
#[derive(Default)]
struct Turns {
    queues: HashMap<u64, Backlog>,
    turns: VecDeque<u64>,
    due: HashSet<u64>,
    /// The queue holding each batch and the number of the job it waits for.
    parked: HashMap<u64, Vec<(u64, u64)>>,
}

/// A queue's jobs not yet run, in the order queued: `held` before `jobs`.
struct Backlog {
    queue: Arc<LaneQueue>,
    /// Jobs passed over, each held ([`Hold`]).
    held: VecDeque<Queued>,
    /// A release in `held`, or a batch there holding a delivery: every
    /// release from here waits, as a circuit's releases drop its deliveries
    /// in the order read. True until `held` is put back.
    releases_held: bool,
    /// A failure point in `held`; true until `held` is put back.
    points_held: bool,
    jobs: VecDeque<Queued>,
}

/// Why a job is passed over.
enum Hold<'a> {
    /// A batch, until this job of another queue has returned.
    For(&'a After),
    /// Until a held job before it has run: a release behind a batch holding
    /// a delivery, which it or a release before it drops; a failure point
    /// behind a batch of a channel whose IO it settles; a batch of such a
    /// channel behind that point, which settles its IO before its next
    /// callbacks (`nciu.cpp:168-170`).
    Behind,
}

impl Backlog {
    /// Why `job`, the oldest of `jobs`, is to be passed over, if it is. A
    /// release or batch passed over takes in nothing more.
    fn hold<'a>(&mut self, job: &'a Queued) -> Option<Hold<'a>> {
        let seated = |held: &Queued, settles: &Settles| matches!(&held.kind, Kind::Batch(batch) if batch.roster.lock().seats(settles));
        match &job.kind {
            Kind::Batch(batch) => {
                if let Some(after) = batch.after.as_ref().filter(|after| !after.returned()) {
                    return Some(Hold::For(after));
                }
                let mut roster = batch.roster.lock();
                roster.closed = true;
                let behind = self.points_held
                    && self.held.iter().any(
                        |held| matches!(&held.kind, Kind::Point(settles) if roster.seats(settles)),
                    );
                behind.then_some(Hold::Behind)
            }
            Kind::Release(releases) => {
                releases.lock().close();
                self.releases_held = self.releases_held
                    || self.held.iter().any(|held| {
                        matches!(&held.kind, Kind::Batch(batch)
                            if batch.deliveries.load(Ordering::SeqCst))
                    });
                self.releases_held.then_some(Hold::Behind)
            }
            Kind::Point(settles) => {
                let behind = self.held.iter().any(|held| seated(held, settles));
                self.points_held |= behind;
                behind.then_some(Hold::Behind)
            }
            Kind::Other => None,
        }
    }
}

impl Turns {
    fn push(&mut self, queue: Arc<LaneQueue>, job: Queued) {
        let id = queue.id;
        self.queues
            .entry(id)
            .or_insert_with(|| Backlog {
                queue,
                held: VecDeque::new(),
                releases_held: false,
                points_held: false,
                jobs: VecDeque::new(),
            })
            .jobs
            .push_back(job);
        schedule(&mut self.turns, &mut self.due, id);
    }

    /// The oldest job of the next queue in turn that is not held. A batch
    /// waiting for another circuit holds back only its own channels, which
    /// wait for their turns left there and the exception it raised before
    /// disconnecting them; the jobs queued behind it run, but a release of
    /// a delivery it holds and the releases after, and a failure point of
    /// its channels' IO ([`Backlog::hold`]).
    fn next(&mut self) -> Option<(Arc<LaneQueue>, Queued)> {
        let Self {
            queues,
            turns,
            due,
            parked,
        } = self;
        while let Some(id) = turns.pop_front() {
            due.remove(&id);
            let Some(backlog) = queues.get_mut(&id) else {
                continue;
            };
            while let Some(job) = backlog.jobs.pop_front() {
                match backlog.hold(&job) {
                    Some(hold) => {
                        if let Hold::For(after) = hold {
                            let waiting = parked.entry(after.queue.id).or_default();
                            if !waiting.contains(&(id, after.number)) {
                                waiting.push((id, after.number));
                            }
                        }
                        backlog.held.push_back(job);
                    }
                    None => {
                        let queue = backlog.queue.clone();
                        if !backlog.jobs.is_empty() {
                            schedule(turns, due, id);
                        } else if backlog.held.is_empty() {
                            queues.remove(&id);
                        }
                        return Some((queue, job));
                    }
                }
            }
        }
        None
    }

    /// A job of `queue` returned: the queues holding a batch that waited for
    /// it take turns again, their held jobs first.
    fn returned(&mut self, queue: &LaneQueue) {
        let Some(waiting) = self.parked.get_mut(&queue.id) else {
            return;
        };
        let returned = queue.returned.load(Ordering::SeqCst);
        let mut due = Vec::new();
        waiting.retain(|&(id, number)| {
            let waits = number > returned;
            if !waits {
                due.push(id);
            }
            waits
        });
        if waiting.is_empty() {
            self.parked.remove(&queue.id);
        }
        for id in due {
            let Some(backlog) = self.queues.get_mut(&id) else {
                continue;
            };
            if backlog.held.is_empty() {
                continue;
            }
            backlog.releases_held = false;
            backlog.points_held = false;
            let mut jobs = std::mem::take(&mut backlog.held);
            jobs.append(&mut backlog.jobs);
            backlog.jobs = jobs;
            schedule(&mut self.turns, &mut self.due, id);
        }
    }
}

/// Give queue `id` a turn, unless it has one coming.
fn schedule(turns: &mut VecDeque<u64>, due: &mut HashSet<u64>, id: u64) {
    if due.insert(id) {
        turns.push_back(id);
    }
}

/// The owner of a client's lane: dropping it ends the lane once the jobs
/// queued before have run.
pub(crate) struct CallbackThread(CallbackLane);

impl CallbackThread {
    /// Start the lane's thread, with `reactor`'s runtime entered while its
    /// jobs run, so user code can spawn and time as it could on the reactor.
    pub(crate) fn start(reactor: &Reactor) -> std::io::Result<Self> {
        let exec = DedicatedExecutor::new("CAC-cb", CALLBACK_PRIORITY, 1)?;
        let (tx, rx) = mpsc::unbounded_channel();
        let shared = Arc::new(Shared {
            client: LaneQueue::new(),
            tail: parking_lot::Mutex::default(),
        });
        drop(reactor.spawn_on(&exec, drain(rx, shared.clone())));
        let _ = tx.send(Msg::Hold(exec));
        Ok(Self(CallbackLane { tx, shared }))
    }

    pub(crate) fn lane(&self) -> &CallbackLane {
        &self.0
    }

    /// [`CallbackLane::inline`]'s owner.
    #[cfg(test)]
    pub(crate) fn inline() -> Self {
        Self(CallbackLane::inline())
    }
}

impl Drop for CallbackThread {
    fn drop(&mut self) {
        let _ = self.0.tx.send(Msg::End);
    }
}

async fn drain(mut rx: mpsc::UnboundedReceiver<Msg>, shared: Arc<Shared>) {
    let mut _exec = None;
    let mut turns = Turns::default();
    let mut take = |msg, turns: &mut Turns| match msg {
        Msg::Run(queue, job) => {
            turns.push(queue, job);
            true
        }
        Msg::Hold(exec) => {
            _exec = Some(exec);
            true
        }
        Msg::End => false,
    };
    'serve: loop {
        // Every job queued by now takes part in the turns.
        while let Ok(msg) = rx.try_recv() {
            if !take(msg, &mut turns) {
                break 'serve;
            }
        }
        match turns.next() {
            Some((queue, job)) => {
                #[cfg(test)]
                tests::before_run(&job.kind);
                shared.run(&queue, job.number, job.job);
                turns.returned(&queue);
            }
            None => match rx.recv().await {
                Some(msg) => {
                    if !take(msg, &mut turns) {
                        break;
                    }
                }
                None => break,
            },
        }
    }
    // Every job the channel refuses from here joins the tail, which this
    // thread runs after the jobs already queued.
    shared.tail.lock().running = true;
    rx.close();
    // Not `try_recv`: it finds the channel empty while a send the channel
    // took is still claiming its slot.
    while let Some(msg) = rx.recv().await {
        take(msg, &mut turns);
    }
    while let Some((queue, job)) = turns.next() {
        shared.run(&queue, job.number, job.job);
        turns.returned(&queue);
    }
    shared.run_tail();
}

impl Shared {
    /// The one place a job runs. Its captures drop inside it, so a panic
    /// from its body or their destructors ends here, and the lane's counts
    /// and the thread draining it go on.
    fn run(&self, queue: &LaneQueue, number: u64, job: Job) {
        let _ = facility::contain(std::panic::AssertUnwindSafe(|| call(job)));
        queue.queued.fetch_sub(1, Ordering::SeqCst);
        queue.finish(number);
    }

    /// Run the tail until it is empty, for the thread that set `running`.
    fn run_tail(&self) {
        loop {
            let mut tail = self.tail.lock();
            let Some((queue, number, job)) = tail.jobs.pop_front() else {
                tail.running = false;
                return;
            };
            drop(tail);
            self.run(&queue, number, job);
        }
    }
}

impl CallbackLane {
    /// The queue of the client's work of no circuit.
    pub(crate) fn client(&self) -> &Arc<LaneQueue> {
        &self.shared.client
    }

    /// Run `job` on the client's queue, after every job queued there before.
    pub(crate) fn run(&self, job: impl FnOnce() + Send + 'static) {
        let client = self.shared.client.clone();
        self.enqueue(client, Box::new(job), Kind::Other).1.run();
    }

    /// Run `job` on `queue`, after every job queued there before but the
    /// held ones ([`Turns::next`]).
    #[cfg(test)]
    pub(crate) fn run_on(&self, queue: &Arc<LaneQueue>, job: impl FnOnce() + Send + 'static) {
        self.enqueue(queue.clone(), Box::new(job), Kind::Other)
            .1
            .run();
    }

    /// Raise an exception of `queue`'s circuit: run `job` after every job
    /// queued there before but the held ones ([`Turns::next`]), a barrier
    /// among the deliveries of the circuit's channels, so none read before
    /// it runs after it, but those still waiting for another circuit, and
    /// none read after it runs before it, as libca raises it inline before
    /// the next response (`cac.cpp:1082-1119`).
    pub(crate) fn raise_on(&self, queue: &Arc<LaneQueue>, job: impl FnOnce() + Send + 'static) {
        let (number, tail) = self.enqueue(queue.clone(), Box::new(job), Kind::Other);
        // Before the circuit's channels are disconnected, so before any of
        // them reconnects and reads it.
        queue.raised.fetch_max(number, Ordering::SeqCst);
        tail.run();
    }

    /// The point a failure the client makes up for all of circuit `queue`'s
    /// IO settles at: after the callbacks and exceptions the circuit queued
    /// before it ([`Backlog::hold`]), as libca fails the IO under the
    /// callback lock (`cac::disconnectAllIO`, `cac.cpp:679-699`).
    pub(crate) fn point(&self, queue: &Arc<LaneQueue>) -> FencePoint {
        self.fail_point(queue, Settles::Circuit)
    }

    /// [`Self::point`] for the IO of `channels` alone: no other channel's
    /// turn waiting for another circuit holds it back.
    pub(crate) fn point_of<'a>(
        &self,
        queue: &Arc<LaneQueue>,
        channels: impl IntoIterator<Item = &'a Arc<ChannelLane>>,
    ) -> FencePoint {
        let ids = channels.into_iter().map(|channel| channel.id).collect();
        self.fail_point(queue, Settles::Channels(ids))
    }

    fn fail_point(&self, queue: &Arc<LaneQueue>, settles: Settles) -> FencePoint {
        let fence = DeliveryFence::new(queue.clone());
        let delivery = fence.forward();
        let point = fence.point();
        if queue.queued.load(Ordering::SeqCst) > 0 {
            let job = Box::new(move || drop(delivery));
            self.enqueue(queue.clone(), job, Kind::Point(settles))
                .1
                .run();
        }
        point
    }

    /// Queue channel turn `turn` on `queue` among the turns of its
    /// `barrier`, after `after` has returned: in the queue's newest job if
    /// that is a batch it may join, else in a new one queued last, so it
    /// runs after every job queued before it but the held ones
    /// ([`Turns::next`]). Called holding a lock
    /// it takes: the ended lane's tail, when the caller is to run it, runs
    /// once [`TailDue::run`] is called with the lock released.
    fn staff(
        &self,
        queue: &Arc<LaneQueue>,
        barrier: u64,
        after: Option<After>,
        channel: u64,
        turn: Job,
    ) -> (Staff, TailDue) {
        let after = after.filter(|after| !after.returned());
        let mut open = queue.open.lock();
        let turn = match open.as_ref().filter(|batch| {
            batch.newest_on(queue) && batch.barrier == barrier && batch.covers(after.as_ref())
        }) {
            Some(batch) => match batch.join(channel, turn) {
                Ok(staff) => return (staff, TailDue(None)),
                Err(turn) => turn,
            },
            None => turn,
        };
        let batch = Arc::new(Batch {
            barrier,
            number: AtomicU64::new(0),
            after,
            deliveries: AtomicBool::new(false),
            roster: parking_lot::Mutex::new(Roster {
                closed: false,
                turns: VecDeque::from([(0, channel, turn)]),
                next_key: 1,
            }),
        });
        let run = batch.clone();
        let kind = Kind::Batch(batch.clone());
        let (number, tail) = self.enqueue(queue.clone(), Box::new(move || run.run()), kind);
        batch.number.store(number, Ordering::SeqCst);
        *open = Some(batch.clone());
        (Staff { batch, key: 0 }, tail)
    }

    /// Queue `job`, returning its number on `queue`. A job the ended lane
    /// refuses goes to its tail, which runs in the order queued, so what a
    /// batch waits for has returned by then. An exception is a barrier, as a
    /// failure point is by its fence.
    fn enqueue(&self, queue: Arc<LaneQueue>, job: Job, kind: Kind) -> (u64, TailDue) {
        if matches!(kind, Kind::Other) {
            queue.bar();
        }
        queue.queued.fetch_add(1, Ordering::SeqCst);
        let order = queue.clone();
        let sending = order.sending.lock();
        let number = order.sent.load(Ordering::SeqCst) + 1;
        let mut due = TailDue(None);
        let job = Queued { number, job, kind };
        if let Err(mpsc::error::SendError(Msg::Run(queue, job))) =
            self.tx.send(Msg::Run(queue, job))
        {
            let mut tail = self.shared.tail.lock();
            tail.jobs.push_back((queue, job.number, job.job));
            if !std::mem::replace(&mut tail.running, true) {
                due = TailDue(Some(self.shared.clone()));
            }
        }
        #[cfg(test)]
        tests::before_publish();
        order.sent.store(number, Ordering::SeqCst);
        drop(sending);
        (number, due)
    }

    /// Resolved once every job queued before on `queue` but the held ones
    /// has returned. Test-only: no client path waits for user code.
    #[cfg(test)]
    pub(crate) async fn drained_on(&self, queue: &Arc<LaneQueue>) {
        let (done, returned) = epics_base_rs::runtime::sync::oneshot::channel();
        self.run_on(queue, move || {
            let _ = done.send(());
        });
        let _ = returned.await;
    }

    /// [`Self::drained_on`] the client's queue.
    #[cfg(test)]
    pub(crate) async fn drained(&self) {
        self.drained_on(&self.shared.client.clone()).await;
    }

    /// Drop `delivery` once every job queued before it on its circuit's
    /// queue has returned but the held ones ([`Backlog::hold`]), so the
    /// replies it fences settle after the callbacks of the updates before
    /// them, and wait for no other circuit's backlog. With none queued that
    /// is now. A release job no other job has been queued behind takes it
    /// in, so releases add at most one job for each job they wait on.
    pub(crate) fn release(&self, delivery: Delivery) {
        let queue = delivery.queue().clone();
        if queue.queued.load(Ordering::SeqCst) == 0 {
            return;
        }
        let mut releasing = queue.releasing.lock();
        if let Some((number, releases)) = releasing.as_ref()
            && *number == queue.sent.load(Ordering::SeqCst)
            && let Releases::Open(held) = &mut *releases.lock()
        {
            let mut delivery = delivery;
            for same_fence in held.iter_mut() {
                match same_fence.merge(delivery) {
                    None => return,
                    Some(other) => delivery = other,
                }
            }
            held.push(delivery);
            return;
        }
        let releases = Arc::new(parking_lot::Mutex::new(Releases::Open(vec![delivery])));
        let taken = releases.clone();
        let (number, tail) = self.enqueue(
            queue.clone(),
            Box::new(move || drop(taken.lock().take())),
            Kind::Release(releases.clone()),
        );
        *releasing = Some((number, releases));
        drop(releasing);
        tail.run();
    }

    /// A lane with no thread: each job runs where it is queued.
    #[cfg(test)]
    pub(crate) fn inline() -> Self {
        let (tx, _) = mpsc::unbounded_channel();
        Self {
            tx,
            shared: Arc::new(Shared {
                client: LaneQueue::new(),
                tail: parking_lot::Mutex::default(),
            }),
        }
    }
}

/// One channel's deliveries to user code — its subscription callbacks'
/// updates, its ordered gets' answers and its connection changes — each run
/// by a turn in a [`Batch`] on the client's [`CallbackLane`]. libca orders
/// them all by the wire under one lock; here a channel orders its own, and a
/// reply fenced behind one of them settles only once it has run.
///
/// # Epochs
///
/// A connect begins an epoch, which lasts until the next connect and rides
/// the circuit the channel connected on: its items queue on that circuit's
/// [`LaneQueue`] in arrival order. A connection change is an item holding the
/// state announced, and running it sends the fewest events from the state sent
/// last ([`ConnState::events_to`]), every outage between them once and with it
/// a loss of the read right that is back. An epoch's first turn waits for the
/// channel's own turns left on the previous epoch's circuit and the newest
/// exception that circuit raised, so nothing of it runs before the previous
/// one's disconnect and that exception, as libca raises it before it
/// disconnects the circuit's channels (`cac.cpp:1235-1253`), and not for the
/// jobs queued there after both. An epoch begun on the previous one's circuit
/// waits for what that one still waits for.
///
/// Items take a place, and a turn runs only the items of its own place. A
/// place takes items while its turn has not started and its batch is the
/// newest job of its queue, so an item read after another job was queued
/// there — an exception the circuit raised ([`CallbackLane::raise_on`]) or a
/// reply's release — runs after that job, unless it merges into an item
/// queued before, but a release held for a channel still waiting for another
/// circuit ([`Turns::next`]), as libca runs them all in wire order and raises
/// an exception inline before the next response (`cac.cpp:1082-1119`).
/// INVARIANT: an item no started turn will run has a turn at its place that
/// has not started. A turn leaves its batch when the last item at its place
/// is dropped, so the lane holds a channel's turns only for the items it
/// keeps.
///
/// # Bound
///
/// An update queues as a [`super::subscription::MonitorQueue`] queues it
/// (I2): in order up to its subscription's capacity, then into a slot the
/// latest replaces, whatever the circuit queued since for other channels or
/// to release a delivery. A rights change queues in place while fewer than
/// `capacity` items are queued, and past that the latest replaces the newest
/// one queued. An update takes the place of the one it replaces unless an
/// exception or a reply on the circuit or a connection item it followed
/// stands behind that, a rights change unless any item of the channel does;
/// else it queues last and the item is dropped. So an update may run ahead
/// of another subscription's update or another channel's connection item it
/// followed, and of nothing else. A connect past `capacity` drops every
/// epoch none of whose items has run and that holds no answer; the
/// connection item it queues counts their outages. The answers are the gets
/// the user issued.
pub(crate) struct ChannelLane {
    id: u64,
    pending: StdMutex<Pending>,
    events: broadcast::Sender<ConnectionEvent>,
    /// The fold of the events sent, written only by this channel's jobs.
    fold: AtomicU64,
    /// Announcements the coordinator made that changed the state, written
    /// under `pending`.
    generation: AtomicU64,
    /// The generation of the newest connect or disconnect announced, written
    /// under `pending`.
    edge: AtomicU64,
    /// The newest generation whose events were sent, written under
    /// `pending`, which wakes the readers waiting for it.
    sent_generation: AtomicU64,
    /// The updates its subscriptions' queues took, counted as each takes one.
    arrivals: AtomicU64,
    /// The place among them from which on the connected channel was without
    /// the read right last: what arrived before it is below. 0 for none.
    read_lost: AtomicU64,
    /// The items past which a rights change merges and a connect drops the
    /// epochs nothing of which has run.
    capacity: usize,
    lane: CallbackLane,
}

type Callback = Box<dyn FnMut(CaResult<Snapshot>) + Send>;

struct Pending {
    /// Oldest first, the current one last. Only the current one is ever
    /// empty.
    epochs: VecDeque<Epoch>,
    /// Items queued, in every epoch.
    len: usize,
    /// The queue of the circuit the next epoch rides.
    circuit: Arc<LaneQueue>,
    /// The place of the newest arrival.
    place: Place,
    /// The items at or before it came ahead of the epoch, of a barrier of its
    /// circuit or of the newest connect or disconnect, so no arrival merges
    /// into them in their place.
    cut: u64,
    /// The newest rights change queued behind the newest connect or
    /// disconnect, 0 for none: no update merges into an item before it, and
    /// a rights change past `capacity` takes its place or drops it.
    mark: u64,
    /// The places with a turn queued that has not started.
    staffed: HashMap<Place, Staff>,
    laps: u64,
    next_seq: u64,
    subs: HashMap<u64, Sub>,
    next_sub: u64,
    /// The state the coordinator announced last.
    announced: ConnState,
    /// The state the receivers were sent to.
    sent: ConnState,
    /// `wait_connected` callers, each with the generation it waits past.
    waiters: Vec<(u64, oneshot::Sender<()>)>,
    /// Monitor queue readers holding an update read past `sent`: each
    /// reader's id, the generation whose send releases it, and its waker.
    readers: Vec<(usize, u64, Waker)>,
}

struct Epoch {
    id: u64,
    queue: Arc<LaneQueue>,
    items: VecDeque<Entry>,
    /// A job has taken one of its items.
    begun: bool,
    /// The job its turns wait for until it has returned.
    fence: Option<After>,
}

/// Items of an epoch one job runs.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
struct Place {
    epoch: u64,
    barrier: u64,
    lap: u64,
}

struct Entry {
    seq: u64,
    place: Place,
    item: Item,
}

enum Item {
    Update {
        sub: u64,
        msg: Box<CaResult<Snapshot>>,
    },
    Answer(Job),
    Conn {
        target: ConnState,
        generation: u64,
    },
}

/// A subscription callback of the channel.
struct Sub {
    callback: Arc<parking_lot::Mutex<Callback>>,
    gone: Arc<AtomicBool>,
    capacity: usize,
    /// Its updates queued.
    queued: usize,
    /// Coalescing: from the arrival that finds `capacity` queued until its
    /// last update is taken.
    merging: bool,
    /// Its newest update queued while coalescing.
    slot: Option<u64>,
    /// Its newest disconnect queued.
    disconnect: Option<u64>,
}

/// One item's turn, run with the channel unlocked.
enum Turn {
    Update(
        Arc<parking_lot::Mutex<Callback>>,
        Arc<AtomicBool>,
        Box<CaResult<Snapshot>>,
    ),
    Answer(Job),
    Conn(ConnState, u64, Vec<ConnectionEvent>),
}

impl Pending {
    fn current(&self) -> &Epoch {
        self.epochs.back().expect("a current epoch")
    }

    /// The place an item read now takes: the last one while it takes items,
    /// else a new one. Only past a barrier or in a new epoch does nothing
    /// merge into an item before.
    fn arrive(&mut self) -> Place {
        let epoch = self.current();
        let id = epoch.id;
        let barrier = epoch.queue.barriers.load(Ordering::SeqCst);
        let cut = self.place.epoch != id || self.place.barrier != barrier;
        let open = !cut
            && self
                .staffed
                .get(&self.place)
                .is_some_and(|staff| staff.batch.newest_on(&epoch.queue));
        if !open {
            self.laps += 1;
            self.place = Place {
                epoch: id,
                barrier,
                lap: self.laps,
            };
        }
        if cut {
            self.cut = self.next_seq;
        }
        self.place
    }

    fn push(&mut self, item: Item) -> u64 {
        self.next_seq += 1;
        let seq = self.next_seq;
        let place = self.place;
        self.epochs
            .back_mut()
            .expect("a current epoch")
            .items
            .push_back(Entry { seq, place, item });
        self.len += 1;
        seq
    }

    /// The current epoch's item `seq`, if still queued.
    fn find(&mut self, seq: u64) -> Option<&mut Entry> {
        let items = &mut self.epochs.back_mut()?.items;
        let i = items.binary_search_by_key(&seq, |e| e.seq).ok()?;
        items.get_mut(i)
    }

    /// Drop the current epoch's item `seq`, if still queued, and with the
    /// last one at its place the turn there.
    fn drop_item(&mut self, seq: u64) {
        let items = &mut self.epochs.back_mut().expect("a current epoch").items;
        let Ok(i) = items.binary_search_by_key(&seq, |e| e.seq) else {
            return;
        };
        let Some(Entry { place, item, .. }) = items.remove(i) else {
            return;
        };
        self.len -= 1;
        if let Item::Update { sub, .. } = item {
            taken(&mut self.subs, sub, seq);
        }
        let left = items.binary_search_by_key(&place.lap, |e| e.place.lap);
        if left.is_err()
            && let Some(staff) = self.staffed.get(&place)
            && staff.recall().is_some()
        {
            self.staffed.remove(&place);
        }
    }

    /// Drop `sub`'s updates queued after `seq`, all of the current epoch.
    fn drop_since(&mut self, sub: u64, seq: u64) {
        let of =
            |e: &&Entry| e.seq > seq && matches!(e.item, Item::Update { sub: of, .. } if of == sub);
        let since: Vec<u64> = self
            .current()
            .items
            .iter()
            .filter(of)
            .map(|e| e.seq)
            .collect();
        for seq in since {
            self.drop_item(seq);
        }
    }

    /// End the current epoch and begin one on `circuit`, whose turns wait,
    /// when that is another circuit, for the later of the ended epoch's last
    /// turn not started and that circuit's newest exception, and on the same
    /// circuit for what the ended epoch's turns still wait for, so no epoch
    /// starts ahead of an earlier one. A turn of the ended epoch already
    /// started is running, and returns before any other job starts. Past
    /// `capacity`, the epochs none of whose items has run and that hold no
    /// answer are dropped.
    fn begin(&mut self, capacity: usize) {
        let ended = self.current();
        let fence = if Arc::ptr_eq(&ended.queue, &self.circuit) {
            ended.fence.clone().filter(|fence| !fence.returned())
        } else {
            let own = self
                .staffed
                .iter()
                .filter(|(place, _)| place.epoch == ended.id)
                .map(|(_, staff)| staff.batch.number.load(Ordering::SeqCst));
            let raised = ended.queue.raised.load(Ordering::SeqCst);
            Some(After {
                queue: ended.queue.clone(),
                number: own.fold(raised, u64::max),
            })
        };
        let id = ended.id + 1;
        if self.len >= capacity {
            let Self {
                epochs, subs, len, ..
            } = self;
            let unrun = |epoch: &&mut Epoch| {
                !epoch.begun
                    && !epoch
                        .items
                        .iter()
                        .any(|e| matches!(e.item, Item::Answer(_)))
            };
            for epoch in epochs.iter_mut().filter(unrun) {
                for entry in epoch.items.drain(..) {
                    if let Item::Update { sub, .. } = entry.item {
                        taken(subs, sub, entry.seq);
                    }
                    *len -= 1;
                }
            }
        }
        self.epochs.retain(|epoch| !epoch.items.is_empty());
        let Self {
            epochs, staffed, ..
        } = self;
        staffed.retain(|place, staff| {
            let kept = epochs.iter().any(|epoch| epoch.id == place.epoch);
            if !kept {
                drop(staff.recall());
            }
            kept
        });
        self.epochs.push_back(Epoch {
            id,
            queue: self.circuit.clone(),
            items: VecDeque::new(),
            begun: false,
            fence,
        });
    }

    /// Take the oldest item, if it is of `place`.
    fn take(&mut self, place: Place) -> Option<Option<Turn>> {
        let epoch = self.epochs.front_mut()?;
        let front = epoch.items.front()?;
        if front.place != place {
            return None;
        }
        let Entry { seq, item, .. } = epoch.items.pop_front()?;
        epoch.begun = true;
        if epoch.items.is_empty() && self.epochs.len() > 1 {
            self.epochs.pop_front();
        }
        self.len -= 1;
        Some(match item {
            Item::Update { sub, msg } => taken(&mut self.subs, sub, seq)
                .map(|sub| Turn::Update(sub.callback.clone(), sub.gone.clone(), msg)),
            Item::Answer(job) => Some(Turn::Answer(job)),
            Item::Conn { target, generation } => {
                let events = self.sent.events_to(target);
                self.sent = target;
                Some(Turn::Conn(target, generation, events))
            }
        })
    }
}

/// `sub`'s update `seq` leaves the queue.
fn taken(subs: &mut HashMap<u64, Sub>, sub: u64, seq: u64) -> Option<&mut Sub> {
    let sub = subs.get_mut(&sub)?;
    sub.queued -= 1;
    if sub.slot == Some(seq) {
        sub.slot = None;
    }
    if sub.disconnect == Some(seq) {
        sub.disconnect = None;
    }
    if sub.queued == 0 {
        sub.merging = false;
    }
    Some(sub)
}

impl ChannelLane {
    /// A channel whose receivers hold `events` connection events and whose
    /// rights changes keep their place below `capacity` items.
    pub(crate) fn new(
        events: usize,
        capacity: usize,
        lane: CallbackLane,
    ) -> (Arc<Self>, broadcast::Receiver<ConnectionEvent>) {
        let (events, rx) = broadcast::channel(events);
        let client = lane.client().clone();
        let place = Place {
            epoch: 0,
            barrier: client.barriers.load(Ordering::SeqCst),
            lap: 0,
        };
        let channel = Arc::new(Self {
            id: NEXT_CHANNEL.fetch_add(1, Ordering::Relaxed),
            pending: StdMutex::new(Pending {
                epochs: VecDeque::from([Epoch {
                    id: place.epoch,
                    queue: client.clone(),
                    items: VecDeque::new(),
                    begun: false,
                    fence: None,
                }]),
                len: 0,
                circuit: client,
                place,
                cut: 0,
                mark: 0,
                staffed: HashMap::new(),
                laps: 0,
                next_seq: 0,
                subs: HashMap::new(),
                next_sub: 0,
                announced: ConnState::INITIAL,
                sent: ConnState::INITIAL,
                waiters: Vec::new(),
                readers: Vec::new(),
            }),
            events,
            fold: AtomicU64::new(ConnState::INITIAL.fold.pack()),
            generation: AtomicU64::new(0),
            edge: AtomicU64::new(0),
            sent_generation: AtomicU64::new(0),
            arrivals: AtomicU64::new(0),
            read_lost: AtomicU64::new(0),
            capacity,
            lane,
        });
        (channel, rx)
    }

    fn lock(&self) -> MutexGuard<'_, Pending> {
        self.pending.lock().expect("ChannelLane mutex poisoned")
    }

    pub(crate) fn subscribe(&self) -> broadcast::Receiver<ConnectionEvent> {
        self.events.subscribe()
    }

    pub(crate) fn fold(&self) -> ConnFold {
        ConnFold::unpack(self.fold.load(Ordering::Acquire))
    }

    /// The circuit the channel's next connect begins its epoch on.
    pub(crate) fn on(&self, queue: Arc<LaneQueue>) {
        self.lock().circuit = queue;
    }

    /// Unlock, with a turn queued at the place of the item just queued if it
    /// has none that has not started, behind what its epoch waits for. The
    /// turn is on the lane before the lock is released, so the channel's
    /// turns keep the order of its items whichever thread queues them. An
    /// item with `delivery`, which a release queued after it drops, marks
    /// its batch before that release can be queued.
    fn queue(self: &Arc<Self>, mut pending: MutexGuard<'_, Pending>, delivery: bool) {
        let place = pending.place;
        let tail = (!pending.staffed.contains_key(&place)).then(|| {
            let channel = self.clone();
            let epoch = pending.current();
            let (queue, after) = (epoch.queue.clone(), epoch.fence.clone());
            let turn = Box::new(move || channel.run_turn(place));
            let (staff, tail) = self.lane.staff(&queue, place.barrier, after, self.id, turn);
            pending.staffed.insert(place, staff);
            tail
        });
        if delivery && let Some(staff) = pending.staffed.get(&place) {
            staff.batch.deliveries.store(true, Ordering::SeqCst);
        }
        drop(pending);
        #[cfg(test)]
        tests::after_unlock();
        if let Some(tail) = tail {
            tail.run();
        }
    }

    /// A subscription callback, its updates coalescing past `capacity`.
    pub(crate) fn add_sub(
        &self,
        callback: Callback,
        gone: Arc<AtomicBool>,
        capacity: usize,
    ) -> u64 {
        let mut pending = self.lock();
        pending.next_sub += 1;
        let key = pending.next_sub;
        pending.subs.insert(
            key,
            Sub {
                callback: Arc::new(parking_lot::Mutex::new(callback)),
                gone,
                capacity,
                queued: 0,
                merging: false,
                slot: None,
                disconnect: None,
            },
        );
        key
    }

    /// The updates still queued for `key` are passed over. Its callback
    /// drops unlocked, as its captures may reach back into the channel.
    pub(crate) fn remove_sub(&self, key: u64) {
        let removed = self.lock().subs.remove(&key);
        drop(removed);
    }

    /// Queue `msg` for subscription `key`.
    pub(crate) fn update(
        self: &Arc<Self>,
        key: u64,
        msg: CaResult<Snapshot>,
    ) -> MonitorDeliveryOutcome {
        let mut pending = self.lock();
        pending.arrive();
        let cut = pending.cut.max(pending.mark);
        let Some(sub) = pending.subs.get_mut(&key) else {
            return MonitorDeliveryOutcome::ConsumerGone;
        };
        if sub.gone.load(Ordering::Acquire) {
            return MonitorDeliveryOutcome::ConsumerGone;
        }
        let disconnect = matches!(msg, Err(CaError::Disconnected));
        let merging = sub.merging || sub.queued >= sub.capacity;
        let full = sub.queued > sub.capacity;
        if disconnect {
            if let Some(standing) = sub.disconnect.filter(|d| *d > cut) {
                let since = |e: &Entry| {
                    e.seq > standing && matches!(e.item, Item::Update { sub, .. } if sub == key)
                };
                if merging || !pending.current().items.iter().any(since) {
                    pending.drop_since(key, standing);
                    return MonitorDeliveryOutcome::Slotted;
                }
            }
        } else if merging && let Some(slot) = sub.slot {
            if slot > cut
                && let Some(slot) = pending.find(slot)
            {
                slot.item = Item::Update {
                    sub: key,
                    msg: Box::new(msg),
                };
                return MonitorDeliveryOutcome::Slotted;
            }
            if full {
                pending.drop_item(slot);
            }
        }
        let seq = pending.push(Item::Update {
            sub: key,
            msg: Box::new(msg),
        });
        let sub = pending.subs.get_mut(&key).expect("looked up above");
        sub.queued += 1;
        sub.merging = merging;
        if disconnect {
            sub.slot = None;
            sub.disconnect = Some(seq);
        } else if merging {
            sub.slot = Some(seq);
        }
        self.queue(pending, true);
        if merging {
            MonitorDeliveryOutcome::Slotted
        } else {
            MonitorDeliveryOutcome::Delivered
        }
    }

    /// Queue an ordered get's answer.
    pub(crate) fn answer(self: &Arc<Self>, job: impl FnOnce() + Send + 'static) {
        let mut pending = self.lock();
        pending.arrive();
        pending.push(Item::Answer(Box::new(job)));
        pending.current().queue.bar();
        self.queue(pending, true);
    }

    /// Queue the state `change` makes of the one announced last, and return
    /// it; `None` if it is the same.
    pub(crate) fn announce(
        self: &Arc<Self>,
        change: impl FnOnce(ConnState) -> ConnState,
    ) -> Option<ConnState> {
        let mut pending = self.lock();
        let before = pending.announced;
        let target = change(before);
        if target == before {
            return None;
        }
        pending.announced = target;
        let unreadable = |state: ConnState| state.fold.connected && !state.fold.read;
        if unreadable(target) && !unreadable(before) {
            self.read_lost
                .store(self.next_arrival() + 1, Ordering::Release);
        }
        let generation = self.generation.load(Ordering::Relaxed) + 1;
        self.generation.store(generation, Ordering::Release);
        let edge = target.fold.connected != before.fold.connected;
        if edge {
            self.edge.store(generation, Ordering::Release);
        }
        if edge && target.fold.connected {
            pending.begin(self.capacity);
        }
        pending.arrive();
        let conn = Item::Conn { target, generation };
        let mark = pending.mark;
        if !edge && pending.len >= self.capacity {
            if mark > pending.cut
                && mark == pending.next_seq
                && let Some(mark) = pending.find(mark)
            {
                mark.item = conn;
                return Some(target);
            }
            pending.drop_item(mark);
        }
        let seq = pending.push(conn);
        if edge {
            pending.cut = seq;
            pending.mark = 0;
        } else {
            pending.mark = seq;
        }
        self.queue(pending, false);
        Some(target)
    }

    /// The state announced last, which the receivers may not have been sent.
    pub(crate) fn announced(&self) -> ConnState {
        self.lock().announced
    }

    /// Answer `reply` once the channel is connected and its receivers were
    /// sent the connect or disconnect announced last: at once when they
    /// were, else from the job that sends a connected state announced from
    /// now on. A rights change still queued does not hold it, as libca's
    /// `ca_pend_io` waits for no channel that is connected.
    pub(crate) fn wait_connected(&self, reply: oneshot::Sender<()>) {
        let mut pending = self.lock();
        let edge = self.edge();
        if pending.announced.fold.connected && self.sent_generation() >= edge {
            drop(pending);
            let _ = reply.send(());
            return;
        }
        pending.waiters.retain(|(_, waiter)| !waiter.is_closed());
        pending.waiters.push((edge, reply));
    }

    /// The channel's announcer is gone: every `wait_connected` caller is
    /// answered with nothing, so it fails rather than waits on a
    /// connect nobody will announce.
    pub(crate) fn end_waits(&self) {
        let waiters = std::mem::take(&mut self.lock().waiters);
        drop(waiters);
    }

    /// The generation of the newest connect or disconnect announced: an
    /// update read now is not handed over before it is sent.
    pub(crate) fn edge(&self) -> u64 {
        self.edge.load(Ordering::Acquire)
    }

    /// The place of an update a subscription's queue takes now, under that
    /// queue's lock: one taken by another queue of the channel before it is
    /// readable there by the time this one is readable here.
    pub(crate) fn next_arrival(&self) -> u64 {
        self.arrivals.fetch_add(1, Ordering::Relaxed)
    }

    /// Where the channel's last time without the read right began among the
    /// arrivals.
    pub(crate) fn read_lost(&self) -> Option<u64> {
        let at = self.read_lost.load(Ordering::Acquire);
        (at != 0).then_some(at)
    }

    /// The newest generation whose events were sent.
    pub(crate) fn sent_generation(&self) -> u64 {
        self.sent_generation.load(Ordering::Acquire)
    }

    /// Wake `waker` once the events of `generation` were sent: false if
    /// they already were. A reader registers once, however often it polls,
    /// until it is [forgotten](Self::forget_reader).
    pub(crate) fn wake_when_sent(&self, reader: usize, generation: u64, waker: &Waker) -> bool {
        let mut pending = self.lock();
        if self.sent_generation() >= generation {
            return false;
        }
        match pending.readers.iter_mut().find(|(id, ..)| *id == reader) {
            Some((_, waits_for, kept)) => {
                *waits_for = (*waits_for).min(generation);
                if !kept.will_wake(waker) {
                    kept.clone_from(waker);
                }
            }
            None => pending.readers.push((reader, generation, waker.clone())),
        }
        true
    }

    pub(crate) fn forget_reader(&self, reader: usize) {
        self.lock().readers.retain(|(id, ..)| *id != reader);
    }

    /// A turn at `place`: its items, which stop arriving as it starts.
    fn run_turn(&self, place: Place) {
        self.lock().staffed.remove(&place);
        loop {
            let Some(turn) = self.lock().take(place) else {
                return;
            };
            if let Some(turn) = turn {
                // The turn's captures drop in here too, so a user
                // destructor that panics leaves the turn to run the rest.
                let _ = facility::contain(std::panic::AssertUnwindSafe(|| self.run(turn)));
            }
        }
    }

    fn run(&self, turn: Turn) {
        match turn {
            Turn::Update(callback, gone, msg) => {
                if gone.load(Ordering::Acquire) {
                    return;
                }
                let mut callback = callback.lock();
                let run = std::panic::AssertUnwindSafe(|| (*callback)(*msg));
                if facility::contain(run).is_err() {
                    gone.store(true, Ordering::Release);
                    tracing::error!("CA monitor callback panicked; cancelling its subscription");
                }
            }
            Turn::Answer(job) => job(),
            Turn::Conn(target, generation, events) => {
                for evt in events {
                    let fold = self.fold().after(&evt);
                    self.fold.store(fold.pack(), Ordering::Release);
                    let _ = self.events.send(evt);
                }
                let (woken, readers): (Vec<_>, Vec<_>) = {
                    let mut pending = self.lock();
                    self.sent_generation.fetch_max(generation, Ordering::AcqRel);
                    let woken = if target.fold.connected {
                        pending
                            .waiters
                            .extract_if(.., |(waits_past, _)| *waits_past <= generation)
                            .collect()
                    } else {
                        Vec::new()
                    };
                    let readers = pending
                        .readers
                        .extract_if(.., |(_, waits_for, _)| *waits_for <= generation)
                        .collect();
                    (woken, readers)
                };
                for (.., reader) in readers {
                    reader.wake();
                }
                for (_, waiter) in woken {
                    let _ = waiter.send(());
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use epics_base_rs::runtime::sync::oneshot;
    use std::sync::Mutex;
    use std::sync::mpsc as std_mpsc;

    use epics_base_rs::runtime::task::timeout;
    use fact_budget::FACT_BUDGET;

    thread_local! {
        static AFTER_UNLOCK: std::cell::RefCell<Option<Box<dyn FnOnce()>>> =
            const { std::cell::RefCell::new(None) };
        static BEFORE_PUBLISH: std::cell::RefCell<Option<Box<dyn FnOnce()>>> =
            const { std::cell::RefCell::new(None) };
        static BEFORE_RELEASE: std::cell::RefCell<Option<Box<dyn FnOnce()>>> =
            const { std::cell::RefCell::new(None) };
    }

    /// What the lane thread does once it has examined a release it is
    /// about to run.
    pub(super) fn before_run(kind: &Kind) {
        if matches!(kind, Kind::Release(_))
            && let Some(then) = BEFORE_RELEASE.take()
        {
            then();
        }
    }

    /// What a thread queuing a job does once the job has its number, before
    /// a job queued after it can learn the number.
    pub(super) fn before_publish() {
        if let Some(then) = BEFORE_PUBLISH.take() {
            then();
        }
    }

    /// What a thread does in the gap after a channel unlocks, as another
    /// thread scheduled in that gap would.
    pub(super) fn after_unlock() {
        if let Some(then) = AFTER_UNLOCK.take() {
            then();
        }
    }

    mod channel_lane {
        use super::*;
        use crate::channel::AccessRights;
        use crate::client::state::Announce;
        use epics_base_rs::types::{DbFieldType, EpicsValue};

        const ALL: AccessRights = AccessRights {
            read: true,
            write: true,
        };
        const NONE: AccessRights = AccessRights {
            read: false,
            write: false,
        };

        /// A lane whose thread is held in a job until the sender is used.
        async fn held_lane() -> (CallbackThread, CallbackLane, std_mpsc::Sender<()>) {
            let reactor = Reactor::current().expect("reactor");
            let thread = CallbackThread::start(&reactor).expect("lane");
            let lane = thread.lane().clone();
            let open = hold(&lane).await;
            (thread, lane, open)
        }

        /// Hold `lane`'s thread in a job until the sender is used.
        async fn hold(lane: &CallbackLane) -> std_mpsc::Sender<()> {
            let (entered_tx, entered) = oneshot::channel();
            let (open, gate) = std_mpsc::channel::<()>();
            lane.run(move || {
                let _ = entered_tx.send(());
                let _ = gate.recv_timeout(FACT_BUDGET);
            });
            timeout(FACT_BUDGET, entered).await.unwrap().unwrap();
            open
        }

        fn long(v: i32) -> CaResult<Snapshot> {
            Ok(Snapshot::new(
                EpicsValue::Long(v),
                0,
                0,
                std::time::SystemTime::UNIX_EPOCH,
            ))
        }

        type Log = Arc<Mutex<Vec<String>>>;

        fn logging(log: &Log) -> Callback {
            let log = log.clone();
            Box::new(move |msg: CaResult<Snapshot>| {
                log.lock().unwrap().push(match msg {
                    Ok(snap) => format!("{:?}", snap.value),
                    Err(e) => format!("{e:?}"),
                })
            })
        }

        fn connect(channel: &Arc<ChannelLane>) {
            channel.announce(|s| s.connected(ALL, Some(DbFieldType::Long), 1));
        }

        /// What `disconnect_channels` does to one channel with one callback.
        fn outage(channel: &Arc<ChannelLane>, sub: u64) {
            channel.update(sub, Err(CaError::Disconnected));
            channel.announce(|s| s.after(Announce::Disconnected));
            channel.announce(|s| s.after(Announce::Rights(NONE)));
        }

        /// [`logging`], each call first logging the read right of every
        /// rights change `rx` was sent before it.
        fn logging_rights(log: &Log, mut rx: broadcast::Receiver<ConnectionEvent>) -> Callback {
            let log = log.clone();
            Box::new(move |msg: CaResult<Snapshot>| {
                let mut log = log.lock().unwrap();
                while let Ok(evt) = rx.try_recv() {
                    if let ConnectionEvent::AccessRightsChanged { read, .. } = evt {
                        log.push(format!("read={read}"));
                    }
                }
                log.push(match msg {
                    Ok(snap) => format!("{:?}", snap.value),
                    Err(e) => format!("{e:?}"),
                })
            })
        }

        /// Below its capacity a channel keeps a rights change in its wire
        /// place, as libca delivers ACCESS_RIGHTS among EVENT_ADD replies:
        /// the updates read before it run before it is sent, and the one
        /// read after it does not merge ahead of it.
        #[epics_macros_rs::epics_test]
        async fn a_rights_change_below_capacity_keeps_its_place() {
            let (_thread, lane, open) = held_lane().await;
            let (channel, rx) = ChannelLane::new(16, 8, lane.clone());
            let log = Log::default();
            let sub = channel.add_sub(logging_rights(&log, rx), Arc::default(), 8);
            connect(&channel);
            channel.update(sub, long(1));
            channel.update(sub, long(2));
            channel.announce(|s| s.after(Announce::Rights(NONE)));
            channel.update(sub, long(3));
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained()).await.unwrap();
            assert_eq!(
                *log.lock().unwrap(),
                ["read=true", "Long(1)", "Long(2)", "read=false", "Long(3)"]
            );
        }

        /// Past its capacity a subscription's newest value does not merge
        /// ahead of a disconnect it followed.
        #[epics_macros_rs::epics_test]
        async fn a_value_at_capacity_stays_behind_a_disconnect() {
            let (_thread, lane, open) = held_lane().await;
            let (channel, mut rx) = ChannelLane::new(16, 2, lane.clone());
            let log = Log::default();
            let mut value = logging(&log);
            let lost = log.clone();
            let callback = Box::new(move |msg| {
                while let Ok(evt) = rx.try_recv() {
                    if matches!(evt, ConnectionEvent::Disconnected) {
                        lost.lock().unwrap().push("lost".into());
                    }
                }
                value(msg)
            });
            let sub = channel.add_sub(callback, Arc::default(), 2);
            connect(&channel);
            for v in 0..4 {
                channel.update(sub, long(v));
            }
            channel.announce(|s| s.after(Announce::Disconnected));
            channel.update(sub, long(4));
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained()).await.unwrap();
            assert_eq!(
                *log.lock().unwrap(),
                ["Long(0)", "Long(1)", "lost", "Long(4)"]
            );
        }

        /// A rights change of a disconnect at the capacity takes none away
        /// that was told ahead of the disconnect.
        #[epics_macros_rs::epics_test]
        async fn a_rights_change_at_capacity_is_told_ahead_of_a_disconnect() {
            const CAPACITY: usize = 2;
            let (_thread, lane, open) = held_lane().await;
            let (channel, rx) = ChannelLane::new(16, CAPACITY, lane.clone());
            let log = Log::default();
            let sub = channel.add_sub(logging_rights(&log, rx), Arc::default(), CAPACITY);
            connect(&channel);
            channel.update(sub, long(0));
            channel.update(sub, long(1));
            let unreadable = AccessRights { read: false, ..ALL };
            channel.announce(|s| s.after(Announce::Rights(unreadable)));
            outage(&channel, sub);
            channel.announce(|s| s.after(Announce::Rights(ALL)));
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained()).await.unwrap();
            assert_eq!(
                log.lock().unwrap().concat(),
                "read=trueLong(0)Long(1)read=falseDisconnected"
            );
        }

        /// A read right that goes and comes back at the capacity is sent as
        /// gone and back from one item, in the place of both.
        #[epics_macros_rs::epics_test]
        async fn a_read_right_lost_and_back_at_capacity_is_sent() {
            const CAPACITY: usize = 4;
            let (_thread, lane, open) = held_lane().await;
            let (channel, rx) = ChannelLane::new(16, CAPACITY, lane.clone());
            let log = Log::default();
            let sub = channel.add_sub(logging_rights(&log, rx), Arc::default(), CAPACITY);
            connect(&channel);
            for v in 0..4 {
                channel.update(sub, long(v));
            }
            channel.announce(|s| s.after(Announce::Rights(NONE)));
            channel.announce(|s| s.after(Announce::Rights(ALL)));
            channel.update(sub, long(4));
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained()).await.unwrap();
            let log = log.lock().unwrap();
            assert_eq!(
                log.concat(),
                "read=trueLong(0)Long(1)Long(2)Long(3)read=falseread=trueLong(4)"
            );
        }

        /// `read_lost` lies between what the channel brought before a loss of
        /// the read right and what it brings after, and only a new time
        /// without it moves the place: a connect without it begins one, an
        /// outage and the write right do not.
        #[epics_macros_rs::epics_test]
        async fn a_loss_of_the_read_right_has_its_place_among_the_arrivals() {
            const READ: AccessRights = AccessRights {
                read: true,
                write: false,
            };
            let (_thread, lane, _open) = held_lane().await;
            let (channel, _rx) = ChannelLane::new(16, 8, lane);
            let rights = |rights| {
                channel.announce(|s| s.after(Announce::Rights(rights)));
            };
            let mut last = None;
            // Whether a place was taken since the last look, and it is the
            // one between the arrivals before and after `step`.
            let mut moves = |what: &str, step: &dyn Fn()| {
                let before = channel.next_arrival();
                step();
                let lost = channel.read_lost();
                let moved = lost != last;
                last = lost;
                if moved {
                    let lost = lost.expect("a place");
                    assert!(before < lost && lost <= channel.next_arrival(), "{what}");
                }
                moved
            };
            assert!(!moves("no connect yet", &|| ()));
            assert!(!moves("a connect", &|| connect(&channel)));
            assert!(!moves("the write right", &|| rights(READ)));
            assert!(moves("the read right", &|| rights(NONE)));
            assert!(!moves("its return", &|| rights(ALL)));
            assert!(!moves("an outage", &|| outage(&channel, 0)));
            assert!(!moves("a reconnect", &|| connect(&channel)));
            assert!(moves("a loss and a return", &|| {
                rights(NONE);
                rights(READ);
            }));
            outage(&channel, 0);
            assert!(moves("a connect without it", &|| {
                channel.announce(|s| s.connected(NONE, Some(DbFieldType::Long), 1));
            }));
            outage(&channel, 0);
            assert!(!moves("its return by a connect", &|| connect(&channel)));
        }

        /// Rights that flap among updates while the callbacks are held stop
        /// growing the queue at the capacity: it holds the connect, as many
        /// updates as fit and the newest, and the last rights.
        #[epics_macros_rs::epics_test]
        async fn a_rights_change_at_capacity_merges_and_the_queue_stays_bounded() {
            const CAPACITY: usize = 4;
            let (_thread, lane, open) = held_lane().await;
            let (channel, _rx) = ChannelLane::new(16, CAPACITY, lane.clone());
            let log = Log::default();
            let sub = channel.add_sub(logging(&log), Arc::default(), CAPACITY);
            connect(&channel);
            let mut most = 0;
            for v in 0..1000 {
                channel.update(sub, long(v));
                let rights = if v % 2 == 0 { ALL } else { NONE };
                channel.announce(|s| s.after(Announce::Rights(rights)));
                most = most.max(channel.lock().len);
            }
            assert_eq!(most, CAPACITY + 3, "items queued at the most");
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained()).await.unwrap();
            assert_eq!(
                *log.lock().unwrap(),
                ["Long(0)", "Long(1)", "Long(2)", "Long(3)", "Long(999)"]
            );
            let fold = channel.fold();
            assert!(fold.connected && !fold.read && !fold.write);
        }

        /// A `wait_connected` on a connected channel is answered only once
        /// its receivers were sent the connect, and at once after.
        #[epics_macros_rs::epics_test]
        async fn wait_connected_is_answered_once_the_connect_is_sent() {
            let (_thread, lane, open) = held_lane().await;
            let (channel, mut rx) = ChannelLane::new(16, 256, lane.clone());
            connect(&channel);
            let (reply, mut answered) = oneshot::channel();
            channel.wait_connected(reply);
            assert!(
                answered.try_recv().is_err(),
                "answered before the connect was sent"
            );
            open.send(()).unwrap();
            timeout(FACT_BUDGET, answered).await.unwrap().unwrap();
            assert_eq!(
                rx.try_recv().unwrap(),
                ConnectionEvent::AccessRightsChanged {
                    read: true,
                    write: true,
                }
            );
            assert_eq!(rx.try_recv().unwrap(), ConnectionEvent::Connected);
            let (reply, answered) = oneshot::channel();
            channel.wait_connected(reply);
            timeout(FACT_BUDGET, answered).await.unwrap().unwrap();
        }

        /// A `wait_connected` on a channel whose connect was sent is answered
        /// at once while a rights change is still queued behind a busy
        /// callback.
        #[epics_macros_rs::epics_test]
        async fn wait_connected_is_not_held_by_a_queued_rights_change() {
            let (_thread, lane, open) = held_lane().await;
            let (channel, _rx) = ChannelLane::new(16, 256, lane.clone());
            connect(&channel);
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained()).await.unwrap();
            let open = hold(&lane).await;
            channel.announce(|s| s.after(Announce::Rights(NONE)));
            let (reply, mut answered) = oneshot::channel();
            channel.wait_connected(reply);
            assert!(
                answered.try_recv().is_ok(),
                "held by a rights change on a connected channel"
            );
            open.send(()).unwrap();
        }

        /// A `wait_connected` caller that gave up leaves nothing behind: a
        /// channel that never connects keeps only the waiters still waiting.
        #[test]
        fn wait_connected_keeps_only_the_callers_still_waiting() {
            let (channel, _rx) = ChannelLane::new(16, 256, CallbackLane::inline());
            for _ in 0..100 {
                let (reply, gave_up) = oneshot::channel();
                channel.wait_connected(reply);
                drop(gave_up);
            }
            let (reply, _waiting) = oneshot::channel();
            channel.wait_connected(reply);
            assert_eq!(channel.lock().waiters.len(), 1);
        }

        /// An update read after an ordered get's answer runs behind it, as it
        /// did on the wire, past the capacity in the place of the one queued
        /// ahead of the answer; the update after that merges behind it.
        #[epics_macros_rs::epics_test]
        async fn an_update_never_runs_ahead_of_an_answer_it_followed() {
            let (_thread, lane, open) = held_lane().await;
            let (channel, _rx) = ChannelLane::new(16, 256, lane.clone());
            let log = Log::default();
            let sub = channel.add_sub(logging(&log), Arc::default(), 1);
            channel.update(sub, long(0));
            channel.update(sub, long(1));
            channel.answer({
                let log = log.clone();
                move || log.lock().unwrap().push("answer".into())
            });
            channel.update(sub, long(2));
            channel.update(sub, long(3));
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained()).await.unwrap();
            assert_eq!(*log.lock().unwrap(), ["Long(0)", "answer", "Long(3)"]);
        }

        /// An answer queued off the coordinator runs before an update the
        /// coordinator queues after it, even when the coordinator queues the
        /// update and a reply's release in the gap after the answer's thread
        /// unlocked: the reply settles after the update's callback.
        #[epics_macros_rs::epics_test]
        async fn a_reply_released_after_an_update_settles_after_its_callback() {
            use crate::client::types::DeliveryFence;

            let (_thread, lane, open) = held_lane().await;
            let (channel, _rx) = ChannelLane::new(16, 256, lane.clone());
            let log = Log::default();
            let fence = DeliveryFence::new(lane.client().clone());
            let delivery = fence.forward();
            let sub = channel.add_sub(
                Box::new({
                    let (log, fence) = (log.clone(), fence.clone());
                    move |_| {
                        let settled = fence.delivered() == 1;
                        log.lock()
                            .unwrap()
                            .push(format!("update, reply settled: {settled}"));
                    }
                }),
                Arc::default(),
                8,
            );
            AFTER_UNLOCK.set(Some(Box::new({
                let (channel, lane) = (channel.clone(), lane.clone());
                move || {
                    std::thread::scope(|s| {
                        s.spawn(move || {
                            channel.update(sub, long(1));
                            lane.release(delivery);
                        });
                    });
                }
            })));
            channel.answer({
                let log = log.clone();
                move || log.lock().unwrap().push("answer".into())
            });
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained()).await.unwrap();
            assert_eq!(
                *log.lock().unwrap(),
                ["answer", "update, reply settled: false"]
            );
        }

        /// An update read after a reply's release was queued on its circuit
        /// runs after the release, as libca runs both in wire order, whether
        /// its channel has a turn waiting ahead of the release or none; with
        /// no release between, the updates join the batch they follow.
        #[epics_macros_rs::epics_test]
        async fn an_update_read_after_a_release_runs_after_it() {
            use crate::client::types::DeliveryFence;

            for released in [false, true] {
                let reactor = Reactor::current().expect("reactor");
                let thread = CallbackThread::start(&reactor).expect("lane");
                let lane = thread.lane().clone();
                let circuit = LaneQueue::new();
                let fence = DeliveryFence::new(circuit.clone());
                let log = Log::default();
                let channel = |name: &'static str| {
                    let (channel, _rx) = ChannelLane::new(16, 256, lane.clone());
                    channel.on(circuit.clone());
                    let (log, fence) = (log.clone(), fence.clone());
                    let callback: Callback = Box::new(move |msg: CaResult<Snapshot>| {
                        let value = msg.map(|snap| snap.value);
                        let settled = fence.delivered() == 1;
                        log.lock()
                            .unwrap()
                            .push(format!("{name} {value:?}, reply settled: {settled}"));
                    });
                    let sub = channel.add_sub(callback, Arc::default(), 8);
                    connect(&channel);
                    (channel, sub)
                };
                let idle = channel("idle");
                timeout(FACT_BUDGET, lane.drained_on(&circuit))
                    .await
                    .unwrap();
                let open = hold(&lane).await;
                let waiting = channel("waiting");
                waiting.0.update(waiting.1, long(1));
                if released {
                    lane.release(fence.forward());
                }
                waiting.0.update(waiting.1, long(2));
                idle.0.update(idle.1, long(2));
                let jobs = circuit.queued.load(Ordering::SeqCst);
                assert_eq!(jobs, if released { 3 } else { 1 }, "released: {released}");
                open.send(()).unwrap();
                timeout(FACT_BUDGET, lane.drained_on(&circuit))
                    .await
                    .unwrap();
                assert_eq!(
                    *log.lock().unwrap(),
                    [
                        "waiting Ok(Long(1)), reply settled: false".to_string(),
                        format!("waiting Ok(Long(2)), reply settled: {released}"),
                        format!("idle Ok(Long(2)), reply settled: {released}"),
                    ]
                );
            }
        }

        /// Disconnected events a receiver holds.
        fn outages_sent(rx: &mut broadcast::Receiver<ConnectionEvent>) -> usize {
            let mut outages = 0;
            while let Ok(evt) = rx.try_recv() {
                outages += usize::from(evt == ConnectionEvent::Disconnected);
            }
            outages
        }

        /// Below its capacity a channel held across outages runs every
        /// value and disconnect in order; past it, a connect drops the
        /// epochs none of whose items ran, and still sends their outages.
        #[epics_macros_rs::epics_test]
        async fn past_capacity_a_connect_drops_the_epochs_nothing_ran_of() {
            async fn flap(capacity: usize) -> (Vec<String>, usize) {
                let (_thread, lane, open) = held_lane().await;
                let (channel, mut rx) = ChannelLane::new(64, capacity, lane.clone());
                let log = Log::default();
                let sub = channel.add_sub(logging(&log), Arc::default(), 8);
                connect(&channel);
                for v in 1..3 {
                    channel.update(sub, long(v));
                    outage(&channel, sub);
                    connect(&channel);
                }
                channel.update(sub, long(3));
                open.send(()).unwrap();
                timeout(FACT_BUDGET, lane.drained()).await.unwrap();
                let log = log.lock().unwrap().clone();
                (log, outages_sent(&mut rx))
            }
            let below = flap(256).await;
            assert_eq!(
                below.0,
                [
                    "Long(1)",
                    "Disconnected",
                    "Long(2)",
                    "Disconnected",
                    "Long(3)"
                ]
            );
            assert_eq!(below.1, 2);
            let past = flap(3).await;
            assert_eq!(past.0, ["Long(3)"]);
            assert_eq!(past.1, 2);
        }

        /// A subscription's disconnects keep the values between them below its
        /// capacity, and stand for each other with none between.
        #[epics_macros_rs::epics_test]
        async fn a_disconnect_keeps_the_values_before_it_below_capacity() {
            let (_thread, lane, open) = held_lane().await;
            let (channel, _rx) = ChannelLane::new(16, 256, lane.clone());
            let log = Log::default();
            let sub = channel.add_sub(logging(&log), Arc::default(), 8);
            channel.update(sub, Err(CaError::Disconnected));
            channel.update(sub, long(1));
            channel.update(sub, Err(CaError::Disconnected));
            channel.update(sub, Err(CaError::Disconnected));
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained()).await.unwrap();
            assert_eq!(
                *log.lock().unwrap(),
                ["Disconnected", "Long(1)", "Disconnected"]
            );
        }

        /// An update read after its circuit's exception runs behind the
        /// handler, as libca raises it before the next response
        /// (`cac.cpp:1082-1119`); past the capacity it does so in the place
        /// of the one queued before it.
        #[epics_macros_rs::epics_test]
        async fn an_update_after_an_exception_stays_behind_its_handler() {
            let (_thread, lane, open) = held_lane().await;
            let circuit = LaneQueue::new();
            let (channel, _rx) = ChannelLane::new(16, 256, lane.clone());
            channel.on(circuit.clone());
            connect(&channel);
            let log = Log::default();
            let sub = channel.add_sub(logging(&log), Arc::default(), 1);
            channel.update(sub, long(1));
            channel.update(sub, long(2));
            lane.raise_on(&circuit, {
                let log = log.clone();
                move || log.lock().unwrap().push("exception".into())
            });
            channel.update(sub, long(3));
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained_on(&circuit))
                .await
                .unwrap();
            assert_eq!(*log.lock().unwrap(), ["Long(1)", "exception", "Long(3)"]);
        }

        /// A value keeps its place ahead of an exception while its
        /// subscription has room for the one read after it.
        #[epics_macros_rs::epics_test]
        async fn a_value_ahead_of_an_exception_is_kept_while_there_is_room() {
            let (_thread, lane, open) = held_lane().await;
            let circuit = LaneQueue::new();
            let (channel, _rx) = ChannelLane::new(16, 256, lane.clone());
            channel.on(circuit.clone());
            connect(&channel);
            let log = Log::default();
            let sub = channel.add_sub(logging(&log), Arc::default(), 2);
            channel.update(sub, long(1));
            let (answer, answered) = oneshot::channel();
            channel.answer({
                let (channel, lane) = (channel.clone(), lane.clone());
                let (circuit, log) = (circuit.clone(), log.clone());
                move || {
                    lane.raise_on(&circuit, move || {
                        log.lock().unwrap().push("exception".into())
                    });
                    channel.update(sub, long(4));
                    let _ = answer.send(());
                }
            });
            channel.update(sub, long(2));
            channel.update(sub, long(3));
            open.send(()).unwrap();
            timeout(FACT_BUDGET, answered).await.unwrap().unwrap();
            timeout(FACT_BUDGET, lane.drained_on(&circuit))
                .await
                .unwrap();
            assert_eq!(
                *log.lock().unwrap(),
                ["Long(1)", "Long(2)", "Long(3)", "exception", "Long(4)"]
            );
        }

        /// A value moved behind an exception past its subscription's
        /// capacity takes its turn with it: the lane holds no more of a
        /// channel's turns than the channel has items.
        #[epics_macros_rs::epics_test]
        async fn a_value_moved_behind_an_exception_leaves_no_turn() {
            let (_thread, lane, open) = held_lane().await;
            let circuit = LaneQueue::new();
            let (channel, _rx) = ChannelLane::new(16, 256, lane.clone());
            channel.on(circuit.clone());
            connect(&channel);
            let log = Log::default();
            let sub = channel.add_sub(logging(&log), Arc::default(), 1);
            for v in 1..=50 {
                channel.update(sub, long(v));
                lane.raise_on(&circuit, || {});
            }
            let held = Arc::strong_count(&channel) - 1;
            assert!(held <= 3, "the lane holds {held} turns of the channel");
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained_on(&circuit))
                .await
                .unwrap();
            assert_eq!(*log.lock().unwrap(), ["Long(1)", "Long(50)"]);
        }

        /// Past its capacity a rights change read after an exception does
        /// not take the place of the one read before it.
        #[epics_macros_rs::epics_test]
        async fn a_rights_change_at_capacity_stays_behind_an_exception() {
            let (_thread, lane, open) = held_lane().await;
            let circuit = LaneQueue::new();
            let (channel, rx) = ChannelLane::new(16, 1, lane.clone());
            channel.on(circuit.clone());
            connect(&channel);
            channel.announce(|s| s.after(Announce::Rights(NONE)));
            let log = Log::default();
            let mut told = logging_rights(&log, rx);
            lane.raise_on(&circuit, move || told(Err(CaError::Timeout)));
            channel.announce(|s| s.after(Announce::Rights(ALL)));
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained_on(&circuit))
                .await
                .unwrap();
            assert_eq!(log.lock().unwrap().concat(), "read=trueTimeout");
        }

        /// Past its capacity a rights change read after an ordered get's
        /// reply does not merge into a connection item ahead of its answer:
        /// the answer runs before receivers are sent the change.
        #[epics_macros_rs::epics_test]
        async fn a_rights_change_past_capacity_stays_behind_an_answer() {
            let (_thread, lane, open) = held_lane().await;
            let (channel, _rx) = ChannelLane::new(16, 2, lane.clone());
            let log = Log::default();
            let sub = channel.add_sub(logging(&log), Arc::default(), 8);
            connect(&channel);
            channel.update(sub, long(1));
            let mut rx = channel.subscribe();
            channel.answer({
                let log = log.clone();
                move || {
                    let mut log = log.lock().unwrap();
                    while let Ok(evt) = rx.try_recv() {
                        if let ConnectionEvent::AccessRightsChanged { read, .. } = evt {
                            log.push(format!("read={read}"));
                        }
                    }
                    log.push("answer".into());
                }
            });
            channel.announce(|s| s.after(Announce::Rights(NONE)));
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained()).await.unwrap();
            assert_eq!(*log.lock().unwrap(), ["Long(1)", "read=true", "answer"]);
            let fold = channel.fold();
            assert!(fold.connected && !fold.read);
        }

        /// A channel that flaps past its capacity while the lane is held,
        /// its circuit raising an exception ahead of each outage, is sent
        /// no outage before the exception raised ahead of it, whether it
        /// reconnects on the same circuit or on another, as libca raises
        /// the exception before it disconnects the circuit's channels
        /// (`cac.cpp:1235-1253`). Its queue stays bounded meanwhile.
        #[epics_macros_rs::epics_test]
        async fn no_outage_is_sent_before_its_circuits_exception() {
            const FLAPS: u64 = 50;
            const CAPACITY: usize = 4;
            for another in [false, true] {
                let (_thread, lane, open) = held_lane().await;
                let (channel, mut rx) =
                    ChannelLane::new(16 * FLAPS as usize, CAPACITY, lane.clone());
                let mut circuits = vec![LaneQueue::new()];
                channel.on(circuits[0].clone());
                let sub = channel.add_sub(Box::new(|_| {}), Arc::default(), 1);
                connect(&channel);
                let seen = Arc::new(Mutex::new(Vec::new()));
                let mut most = 0;
                for flap in 1..=FLAPS {
                    channel.update(sub, long(flap as i32));
                    lane.raise_on(circuits.last().unwrap(), {
                        let (channel, seen) = (channel.clone(), seen.clone());
                        move || seen.lock().unwrap().push((flap, channel.fold().outages))
                    });
                    outage(&channel, sub);
                    if another {
                        circuits.push(LaneQueue::new());
                        channel.on(circuits.last().unwrap().clone());
                    }
                    connect(&channel);
                    most = most.max(channel.lock().len);
                }
                assert!(most < CAPACITY + 4, "{most} items queued at the most");
                open.send(()).unwrap();
                for circuit in &circuits {
                    timeout(FACT_BUDGET, lane.drained_on(circuit))
                        .await
                        .unwrap();
                }
                let seen = seen.lock().unwrap();
                assert_eq!(seen.len(), FLAPS as usize);
                for &(flap, outages) in seen.iter() {
                    assert!(
                        outages < flap,
                        "on another circuit: {another}; outage {flap} sent before its exception"
                    );
                }
                assert_eq!(outages_sent(&mut rx), FLAPS as usize);
                assert!(channel.fold().connected);
            }
        }

        /// While a callback blocks the lane, a flapping circuit's channels
        /// add it as many jobs as one of them does, whether they reconnect
        /// on the same circuit or on another, and the lane holds each
        /// channel's turns only for the epochs it keeps.
        #[epics_macros_rs::epics_test]
        async fn a_flapping_circuits_channels_add_the_lane_the_jobs_of_one() {
            const FLAPS: i32 = 50;
            const CAPACITY: usize = 4;
            async fn jobs(channels: usize, another: bool) -> usize {
                let (_thread, lane, open) = held_lane().await;
                let mut circuits = vec![LaneQueue::new()];
                let (entered_tx, entered) = oneshot::channel();
                let (unblock, gate) = std_mpsc::channel::<()>();
                let mut blocks = Some((entered_tx, gate));
                let lanes: Vec<_> = (0..channels)
                    .map(|_| {
                        let (channel, rx) =
                            ChannelLane::new(16 * FLAPS as usize, CAPACITY, lane.clone());
                        channel.on(circuits[0].clone());
                        let mut blocks = blocks.take();
                        let callback: Callback = Box::new(move |_| {
                            if let Some((entered_tx, gate)) = blocks.take() {
                                let _ = entered_tx.send(());
                                let _ = gate.recv_timeout(FACT_BUDGET);
                            }
                        });
                        let sub = channel.add_sub(callback, Arc::default(), 1);
                        connect(&channel);
                        channel.update(sub, long(0));
                        (channel, rx, sub)
                    })
                    .collect();
                open.send(()).unwrap();
                timeout(FACT_BUDGET, entered).await.unwrap().unwrap();
                for flap in 1..=FLAPS {
                    lane.raise_on(circuits.last().unwrap(), || {});
                    for (channel, _, sub) in &lanes {
                        outage(channel, *sub);
                    }
                    if another {
                        circuits.push(LaneQueue::new());
                        for (channel, _, _) in &lanes {
                            channel.on(circuits.last().unwrap().clone());
                        }
                    }
                    for (channel, _, sub) in &lanes {
                        connect(channel);
                        channel.update(*sub, long(flap));
                    }
                }
                let jobs = circuits
                    .iter()
                    .map(|circuit| circuit.queued.load(Ordering::SeqCst))
                    .sum();
                for (channel, _, _) in &lanes {
                    let held = Arc::strong_count(channel) - 1;
                    assert!(held <= 4, "the lane holds {held} turns of a channel");
                }
                unblock.send(()).unwrap();
                for circuit in &circuits {
                    timeout(FACT_BUDGET, lane.drained_on(circuit))
                        .await
                        .unwrap();
                }
                for (channel, mut rx, _) in lanes {
                    assert_eq!(outages_sent(&mut rx), FLAPS as usize);
                    assert!(channel.fold().connected);
                }
                jobs
            }
            for another in [false, true] {
                let one = jobs(1, another).await;
                let many = jobs(16, another).await;
                assert_eq!(
                    many, one,
                    "on another circuit: {another}; 16 channels added the lane {many} jobs, one {one}"
                );
                assert!(
                    one <= 3 * FLAPS as usize + 1,
                    "on another circuit: {another}; {one} jobs for {FLAPS} outages"
                );
            }
        }

        /// A callback that blocks keeps its epoch whole: below capacity a
        /// later epoch runs after it in full, and past capacity the epochs
        /// between it and the newest, none of whose items ran, are dropped,
        /// their outages still sent.
        #[epics_macros_rs::epics_test]
        async fn a_blocked_callback_keeps_its_epoch_through_one_or_several_outages() {
            async fn block_across(outages: i32) -> (Vec<String>, usize) {
                let reactor = Reactor::current().expect("reactor");
                let thread = CallbackThread::start(&reactor).expect("lane");
                let lane = thread.lane().clone();
                let (channel, mut rx) = ChannelLane::new(64, 4, lane.clone());
                let log = Log::default();
                let (entered_tx, entered) = oneshot::channel();
                let (open, gate) = std_mpsc::channel::<()>();
                let mut blocking = Some((entered_tx, gate));
                let mut logged = logging(&log);
                let sub = channel.add_sub(
                    Box::new(move |msg| {
                        logged(msg);
                        if let Some((entered, gate)) = blocking.take() {
                            let _ = entered.send(());
                            let _ = gate.recv_timeout(FACT_BUDGET);
                        }
                    }),
                    Arc::default(),
                    8,
                );
                connect(&channel);
                channel.update(sub, long(1));
                timeout(FACT_BUDGET, entered).await.unwrap().unwrap();
                for v in 2..=outages + 1 {
                    outage(&channel, sub);
                    connect(&channel);
                    channel.update(sub, long(v));
                }
                open.send(()).unwrap();
                timeout(FACT_BUDGET, lane.drained()).await.unwrap();
                let log = log.lock().unwrap().clone();
                (log, outages_sent(&mut rx))
            }
            let one = block_across(1).await;
            assert_eq!(one.0, ["Long(1)", "Disconnected", "Long(2)"]);
            assert_eq!(one.1, 1);
            let several = block_across(5).await;
            assert_eq!(several.0, ["Long(1)", "Disconnected", "Long(6)"]);
            assert_eq!(several.1, 5);
        }

        /// An ordered get's answer runs where it was queued against an
        /// outage, past capacity too: queued before it, it sees the channel
        /// connected; queued after it, it sees the outage.
        #[epics_macros_rs::epics_test]
        async fn an_answer_keeps_its_place_against_an_outage() {
            async fn answered(before_the_outage: bool) -> ConnFold {
                let (_thread, lane, open) = held_lane().await;
                let (channel, _rx) = ChannelLane::new(16, 1, lane.clone());
                let sub = channel.add_sub(Box::new(|_| {}), Arc::default(), 8);
                let (seen_tx, seen) = oneshot::channel();
                let answer = {
                    let observed = channel.clone();
                    move || {
                        let _ = seen_tx.send(observed.fold());
                    }
                };
                connect(&channel);
                if before_the_outage {
                    channel.answer(answer);
                    outage(&channel, sub);
                } else {
                    outage(&channel, sub);
                    channel.answer(answer);
                }
                for _ in 0..3 {
                    connect(&channel);
                    outage(&channel, sub);
                }
                open.send(()).unwrap();
                let fold = timeout(FACT_BUDGET, seen).await.unwrap().unwrap();
                timeout(FACT_BUDGET, lane.drained()).await.unwrap();
                assert_eq!(channel.fold().outages, 4);
                fold
            }
            let before = answered(true).await;
            assert!(before.connected && before.outages == 0, "{before:?}");
            let after = answered(false).await;
            assert!(!after.connected && after.outages == 1, "{after:?}");
        }

        /// A channel that moves while its old circuit is blocked and then
        /// reconnects on the same new circuit runs that reconnect after the
        /// one before it, once the old circuit's backlog has run: an epoch
        /// begun on its predecessor's circuit waits for what that one waits
        /// for.
        #[epics_macros_rs::epics_test]
        async fn a_reconnect_on_the_same_circuit_waits_for_the_one_before() {
            let (_thread, lane, open) = held_lane().await;
            let (old, new) = (LaneQueue::new(), LaneQueue::new());
            let (channel, _rx) = ChannelLane::new(16, 256, lane.clone());
            channel.on(old.clone());
            connect(&channel);
            lane.run_on(&old, || {});
            let (entered_tx, mut entered) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
            let gate = super::gated(&lane, &old, 0, &entered_tx);
            channel.announce(|s| s.after(Announce::Disconnected));
            channel.on(new.clone());
            connect(&channel);
            channel.announce(|s| s.after(Announce::Disconnected));
            connect(&channel);
            let (reply, connected) = oneshot::channel();
            channel.wait_connected(reply);
            open.send(()).unwrap();
            timeout(FACT_BUDGET, entered.recv()).await.unwrap().unwrap();
            let blocked = channel.fold();
            assert!(blocked.connected && blocked.outages == 0, "{blocked:?}");
            gate.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained_on(&old)).await.unwrap();
            timeout(FACT_BUDGET, lane.drained_on(&new)).await.unwrap();
            let fold = channel.fold();
            assert!(fold.connected && fold.outages == 2, "{fold:?}");
            timeout(FACT_BUDGET, connected).await.unwrap().unwrap();
        }

        /// A channel reconnecting on another circuit waits for its own turns
        /// on the old circuit and the exception the old circuit raised,
        /// whichever was queued last, and not for the jobs queued there after
        /// both: it runs before the last of them, the circuits taking turns.
        #[epics_macros_rs::epics_test]
        async fn a_reconnect_waits_for_its_own_turns_and_exception_not_the_old_backlog() {
            for exception_last in [false, true] {
                let (_thread, lane, open) = held_lane().await;
                let (old, new) = (LaneQueue::new(), LaneQueue::new());
                let (channel, _rx) = ChannelLane::new(16, 256, lane.clone());
                channel.on(old.clone());
                connect(&channel);
                let log = Log::default();
                let logging = |name: &'static str| {
                    let (log, channel) = (log.clone(), channel.clone());
                    move || {
                        let fold = channel.fold();
                        let reconnected = fold.connected && fold.outages == 1;
                        log.lock()
                            .unwrap()
                            .push(format!("{name}, reconnected: {reconnected}"));
                    }
                };
                if !exception_last {
                    lane.raise_on(&old, logging("exception"));
                }
                channel.announce(|s| s.after(Announce::Disconnected));
                if exception_last {
                    lane.raise_on(&old, logging("exception"));
                }
                lane.run_on(&old, logging("later job"));
                lane.run_on(&old, logging("last job"));
                channel.on(new.clone());
                connect(&channel);
                open.send(()).unwrap();
                timeout(FACT_BUDGET, lane.drained_on(&old)).await.unwrap();
                timeout(FACT_BUDGET, lane.drained_on(&new)).await.unwrap();
                let log = log.lock().unwrap();
                assert_eq!(log.len(), 3);
                assert_eq!(
                    [log[0].as_str(), log[2].as_str()],
                    [
                        "exception, reconnected: false",
                        "last job, reconnected: true"
                    ],
                    "exception last: {exception_last}"
                );
            }
        }

        /// A failure point waits for a held batch only if it settles the IO
        /// of one of that batch's channels, and then holds back that
        /// channel's later turns, so its IO fails after the channel's
        /// connect callback and before its next callbacks; another channel's
        /// point and turns pass, whether or not a release is held there.
        #[epics_macros_rs::epics_test]
        async fn a_failure_point_waits_only_for_its_own_channels_held_turns() {
            use crate::client::types::{Answer, DeliveryFence};
            use std::task::{Context, Poll, Waker};

            for mover_updated in [false, true] {
                let reactor = Reactor::current().expect("reactor");
                let thread = CallbackThread::start(&reactor).expect("lane");
                let lane = thread.lane().clone();
                let (old, new) = (LaneQueue::new(), LaneQueue::new());
                let fence = DeliveryFence::new(new.clone());
                let raised = Arc::new(AtomicBool::new(false));
                let log = Log::default();
                let channel = |name: &'static str, circuit: &Arc<LaneQueue>| {
                    let (channel, _rx) = ChannelLane::new(16, 256, lane.clone());
                    channel.on(circuit.clone());
                    let (log, raised) = (log.clone(), raised.clone());
                    let callback: Callback = Box::new(move |msg: CaResult<Snapshot>| {
                        let value = msg.map(|snap| snap.value);
                        let raised = raised.load(Ordering::SeqCst);
                        log.lock()
                            .unwrap()
                            .push(format!("{name} {value:?}, raised: {raised}"));
                    });
                    let sub = channel.add_sub(callback, Arc::default(), 8);
                    connect(&channel);
                    (channel, sub)
                };
                let (mover, msub) = channel("mover", &old);
                let (other, osub) = channel("other", &new);
                let (bystander, bsub) = channel("bystander", &new);
                timeout(FACT_BUDGET, lane.drained_on(&old)).await.unwrap();
                timeout(FACT_BUDGET, lane.drained_on(&new)).await.unwrap();
                let open = hold(&lane).await;
                for _ in 0..3 {
                    lane.run_on(&old, || {});
                }
                let (entered_tx, mut entered) =
                    epics_base_rs::runtime::sync::mpsc::unbounded_channel();
                let gate = super::gated(&lane, &old, 0, &entered_tx);
                let raising = raised.clone();
                lane.raise_on(&old, move || raising.store(true, Ordering::SeqCst));
                outage(&mover, msub);
                mover.on(new.clone());
                connect(&mover);
                if mover_updated {
                    mover.update(msub, long(1));
                    lane.release(fence.forward());
                }
                let settled = |point| Box::pin(Answer::new(Ok(()), point).settle());
                let mut of_other = settled(lane.point_of(&new, [&other]));
                let mut of_mover = settled(lane.point_of(&new, [&mover, &bystander]));
                bystander.update(bsub, long(2));
                lane.release(fence.forward());
                other.update(osub, long(3));
                let mut cx = Context::from_waker(Waker::noop());
                open.send(()).unwrap();
                timeout(FACT_BUDGET, entered.recv()).await.unwrap().unwrap();
                let case = format!("mover updated: {mover_updated}");
                assert!(
                    matches!(of_other.as_mut().poll(&mut cx), Poll::Ready(Ok(()))),
                    "{case}"
                );
                assert!(of_mover.as_mut().poll(&mut cx).is_pending(), "{case}");
                assert_eq!(
                    *log.lock().unwrap(),
                    ["other Ok(Long(3)), raised: false"],
                    "{case}"
                );
                gate.send(()).unwrap();
                timeout(FACT_BUDGET, lane.drained_on(&old)).await.unwrap();
                timeout(FACT_BUDGET, lane.drained_on(&new)).await.unwrap();
                timeout(FACT_BUDGET, of_mover).await.unwrap().unwrap();
                let mut expected = vec![
                    "other Ok(Long(3)), raised: false",
                    "mover Err(Disconnected), raised: true",
                ];
                if mover_updated {
                    expected.push("mover Ok(Long(1)), raised: true");
                }
                expected.push("bystander Ok(Long(2)), raised: true");
                assert_eq!(*log.lock().unwrap(), expected, "{case}");
            }
        }

        /// A release the lane has examined takes in no more deliveries: one
        /// released after it was passed, of an update of a held batch, goes
        /// to a release of its own, which waits for that batch.
        #[epics_macros_rs::epics_test]
        async fn a_release_examined_takes_in_no_delivery_of_a_held_batch() {
            use crate::client::types::DeliveryFence;

            let reactor = Reactor::current().expect("reactor");
            let thread = CallbackThread::start(&reactor).expect("lane");
            let lane = thread.lane().clone();
            let (old, new) = (LaneQueue::new(), LaneQueue::new());
            let (passed, held) = (
                DeliveryFence::new(new.clone()),
                DeliveryFence::new(new.clone()),
            );
            let (mover, _rx) = ChannelLane::new(16, 256, lane.clone());
            mover.on(old.clone());
            let seen = Arc::new(Mutex::new(Vec::new()));
            let callback: Callback = Box::new({
                let (seen, held) = (seen.clone(), held.clone());
                move |msg: CaResult<Snapshot>| {
                    if msg.is_ok() {
                        seen.lock().unwrap().push(held.delivered());
                    }
                }
            });
            let sub = mover.add_sub(callback, Arc::default(), 8);
            connect(&mover);
            timeout(FACT_BUDGET, lane.drained_on(&old)).await.unwrap();
            let open = hold(&lane).await;
            let (examined_tx, examined) = std_mpsc::channel::<()>();
            let (go, wait) = std_mpsc::channel::<()>();
            lane.run(move || {
                BEFORE_RELEASE.set(Some(Box::new(move || {
                    examined_tx.send(()).unwrap();
                    wait.recv_timeout(FACT_BUDGET).unwrap();
                })));
            });
            lane.run_on(&old, || {});
            outage(&mover, sub);
            mover.on(new.clone());
            connect(&mover);
            BEFORE_PUBLISH.set(Some(Box::new({
                let mover = mover.clone();
                move || {
                    open.send(()).unwrap();
                    examined.recv_timeout(FACT_BUDGET).unwrap();
                    mover.update(sub, long(1));
                }
            })));
            lane.release(passed.forward());
            lane.release(held.forward());
            go.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained_on(&old)).await.unwrap();
            timeout(FACT_BUDGET, lane.drained_on(&new)).await.unwrap();
            assert_eq!(*seen.lock().unwrap(), [0]);
            assert_eq!((passed.delivered(), held.delivered()), (1, 1));
        }

        /// A channel's reconnect waiting for its old circuit holds no other
        /// channel of its new one: their updates run before the old
        /// circuit's backlog has, and their releases run past it unless it
        /// holds a delivery, whose release, and those after, wait for it.
        #[epics_macros_rs::epics_test]
        async fn a_reconnect_waiting_for_its_old_circuit_holds_no_other_channel() {
            use crate::client::types::DeliveryFence;

            for mover_updated in [false, true] {
                let reactor = Reactor::current().expect("reactor");
                let thread = CallbackThread::start(&reactor).expect("lane");
                let lane = thread.lane().clone();
                let (old, new) = (LaneQueue::new(), LaneQueue::new());
                let fence = DeliveryFence::new(new.clone());
                let raised = Arc::new(AtomicBool::new(false));
                let log = Log::default();
                let channel = |name: &'static str, circuit: &Arc<LaneQueue>| {
                    let (channel, _rx) = ChannelLane::new(16, 256, lane.clone());
                    channel.on(circuit.clone());
                    let (log, fence, raised) = (log.clone(), fence.clone(), raised.clone());
                    let callback: Callback = Box::new(move |msg: CaResult<Snapshot>| {
                        let value = msg.map(|snap| snap.value);
                        let raised = raised.load(Ordering::SeqCst);
                        let delivered = fence.delivered();
                        log.lock().unwrap().push(format!(
                            "{name} {value:?}, raised: {raised}, delivered: {delivered}"
                        ));
                    });
                    let sub = channel.add_sub(callback, Arc::default(), 8);
                    connect(&channel);
                    (channel, sub)
                };
                let (mover, msub) = channel("mover", &old);
                let (other, osub) = channel("other", &new);
                timeout(FACT_BUDGET, lane.drained_on(&old)).await.unwrap();
                timeout(FACT_BUDGET, lane.drained_on(&new)).await.unwrap();
                let open = hold(&lane).await;
                for _ in 0..4 {
                    lane.run_on(&old, || {});
                }
                let raising = raised.clone();
                lane.raise_on(&old, move || raising.store(true, Ordering::SeqCst));
                outage(&mover, msub);
                mover.on(new.clone());
                connect(&mover);
                if mover_updated {
                    mover.update(msub, long(1));
                    lane.release(fence.forward());
                }
                other.update(osub, long(2));
                lane.release(fence.forward());
                other.update(osub, long(3));
                open.send(()).unwrap();
                timeout(FACT_BUDGET, lane.drained_on(&old)).await.unwrap();
                timeout(FACT_BUDGET, lane.drained_on(&new)).await.unwrap();
                let passed = u64::from(!mover_updated);
                let mut expected = vec![
                    "other Ok(Long(2)), raised: false, delivered: 0".to_string(),
                    format!("other Ok(Long(3)), raised: false, delivered: {passed}"),
                    format!("mover Err(Disconnected), raised: true, delivered: {passed}"),
                ];
                if mover_updated {
                    expected.push("mover Ok(Long(1)), raised: true, delivered: 0".to_string());
                }
                assert_eq!(
                    *log.lock().unwrap(),
                    expected,
                    "mover updated: {mover_updated}"
                );
                assert_eq!(fence.delivered(), 2 - passed);
            }
        }

        /// A channel reconnecting on another circuit while a job is still
        /// going on its old one has its connect sent though the client ends
        /// before that job is on the lane: the lane runs every job queued
        /// before it ends, and drops none waiting for one it was not given.
        #[epics_macros_rs::epics_test]
        async fn a_reconnect_as_the_client_ends_is_sent() {
            let reactor = Reactor::current().expect("reactor");
            let thread = CallbackThread::start(&reactor).expect("lane");
            let lane = thread.lane().clone();
            let (old, new) = (LaneQueue::new(), LaneQueue::new());
            let (channel, _rx) = ChannelLane::new(16, 256, lane.clone());
            channel.on(old.clone());
            connect(&channel);
            channel.announce(|s| s.after(Announce::Disconnected));
            timeout(FACT_BUDGET, lane.drained_on(&old)).await.unwrap();

            let (paused_tx, paused) = std_mpsc::channel();
            let (resume, resumed) = std_mpsc::channel::<()>();
            let ran = Arc::new(AtomicBool::new(false));
            let queuer = std::thread::spawn({
                let (lane, old, ran) = (lane.clone(), old.clone(), ran.clone());
                move || {
                    BEFORE_PUBLISH.set(Some(Box::new(move || {
                        let _ = paused_tx.send(());
                        let _ = resumed.recv_timeout(FACT_BUDGET);
                    })));
                    lane.run_on(&old, move || ran.store(true, Ordering::SeqCst));
                }
            });
            paused.recv_timeout(FACT_BUDGET).unwrap();
            channel.on(new.clone());
            connect(&channel);
            let tx = lane.tx.clone();
            drop(thread);
            timeout(FACT_BUDGET, tx.closed()).await.unwrap();
            resume.send(()).unwrap();
            queuer.join().unwrap();
            timeout(FACT_BUDGET, lane.drained_on(&new)).await.unwrap();
            assert!(
                ran.load(Ordering::SeqCst),
                "the old circuit's job never ran"
            );
            assert!(
                channel.fold().connected,
                "the reconnect was dropped as the client ended"
            );
        }

        /// A callback that cancels its subscription and whose captures panic
        /// as they drop leaves the job that ran it to run the rest of its
        /// place: the answer queued behind it still runs.
        #[epics_macros_rs::epics_test]
        async fn a_callback_that_panics_as_it_drops_leaves_its_job_whole() {
            struct PanicsOnDrop;
            impl Drop for PanicsOnDrop {
                fn drop(&mut self) {
                    panic!("a user destructor's bug");
                }
            }
            let (_thread, lane, open) = held_lane().await;
            let (channel, _rx) = ChannelLane::new(16, 256, lane.clone());
            let log = Log::default();
            let key = Arc::new(std::sync::OnceLock::new());
            let sub = channel.add_sub(
                Box::new({
                    let (channel, key, log) = (channel.clone(), key.clone(), log.clone());
                    let captured = PanicsOnDrop;
                    move |_| {
                        let _kept = &captured;
                        log.lock().unwrap().push("update".into());
                        channel.remove_sub(*key.get().unwrap());
                    }
                }),
                Arc::default(),
                8,
            );
            key.set(sub).unwrap();
            channel.update(sub, long(1));
            channel.answer({
                let log = log.clone();
                move || log.lock().unwrap().push("answer".into())
            });
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained()).await.unwrap();
            assert_eq!(*log.lock().unwrap(), ["update", "answer"]);
        }
    }

    /// IO its circuit's close fails settles after the exception the
    /// circuit queued before it, as libca fails it under the callback lock
    /// (`cac::disconnectAllIO`).
    #[epics_macros_rs::epics_test]
    async fn io_failed_by_a_close_settles_after_the_circuits_exception() {
        use crate::client::types::{CircuitIo, ReadReplyMode, ReadWaiter};

        let reactor = Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();
        let io = CircuitIo::new();
        let (entered_tx, mut entered) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let open = gated(&lane, io.queue(), 0, &entered_tx);
        timeout(FACT_BUDGET, entered.recv()).await.unwrap().unwrap();
        let (reply_tx, reply_rx) = oneshot::channel();
        io.insert_read(
            9,
            ReadWaiter::OneShot {
                cid: 1,
                mode: ReadReplyMode::Plain,
                reply_tx,
            },
        );
        let raised = Arc::new(AtomicBool::new(false));
        lane.raise_on(io.queue(), {
            let raised = raised.clone();
            move || raised.store(true, Ordering::SeqCst)
        });
        io.close(lane.point(io.queue()));
        let answer = timeout(FACT_BUDGET, reply_rx).await.unwrap().unwrap();
        let mut settled = std::pin::pin!(answer.settle());
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        assert!(
            std::future::Future::poll(settled.as_mut(), &mut cx).is_pending(),
            "the failure settled before the exception queued ahead of it"
        );
        open.send(()).unwrap();
        let result = timeout(FACT_BUDGET, settled).await.unwrap();
        assert!(
            raised.load(Ordering::SeqCst),
            "settled before the exception ran"
        );
        assert!(
            matches!(result, Err(CaError::Disconnected)),
            "{:?}",
            result.err()
        );
    }

    /// A job whose captures panic as they drop is the job's own failure: the
    /// lane goes on running the jobs after it on its thread, and a job
    /// awaited behind it returns.
    #[epics_macros_rs::epics_test]
    async fn a_job_that_panics_leaves_the_lane_running() {
        struct PanicsOnDrop;
        impl Drop for PanicsOnDrop {
            fn drop(&mut self) {
                panic!("a user destructor's bug");
            }
        }
        let reactor = Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();

        let captured = PanicsOnDrop;
        lane.run(move || {
            let _kept = &captured;
        });
        let (ran_on, ran) = oneshot::channel();
        lane.run(move || {
            let _ = ran_on.send(in_callback() && std::thread::current().name() == Some("CAC-cb"));
        });
        let on_lane = timeout(FACT_BUDGET, ran)
            .await
            .expect("ran")
            .expect("not dropped");
        assert!(on_lane, "the job ran off the lane's thread");
        timeout(FACT_BUDGET, lane.drained())
            .await
            .expect("a job awaited behind the panics never returned");
    }

    /// A job held until its sender is used, sent its number as it starts.
    fn gated(
        lane: &CallbackLane,
        queue: &Arc<LaneQueue>,
        n: usize,
        entered: &epics_base_rs::runtime::sync::mpsc::UnboundedSender<usize>,
    ) -> std_mpsc::Sender<()> {
        let (open, gate) = std_mpsc::channel::<()>();
        let entered = entered.clone();
        lane.run_on(queue, move || {
            let _ = entered.send(n);
            let _ = gate.recv_timeout(FACT_BUDGET);
        });
        open
    }

    /// The circuits' queues take turns a job at a time, as libca's receive
    /// threads take the callback lock in turn (`tcpiiu.cpp:502`): a job of
    /// one circuit runs after the job of another running when it was
    /// queued and the one that took its turn, not after its whole backlog.
    #[epics_macros_rs::epics_test]
    async fn the_circuits_take_turns_a_job_at_a_time() {
        let reactor = Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();
        let (a, b) = (LaneQueue::new(), LaneQueue::new());
        let (entered_tx, mut entered) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let open = gated(&lane, &a, 0, &entered_tx);
        timeout(FACT_BUDGET, entered.recv()).await.unwrap().unwrap();
        let log = Arc::new(Mutex::new(Vec::new()));
        let logging = |name: &'static str| {
            let log = log.clone();
            move || log.lock().unwrap().push(name)
        };
        for name in ["a1", "a2", "a3"] {
            lane.run_on(&a, logging(name));
        }
        lane.run_on(&b, logging("b"));
        open.send(()).unwrap();
        timeout(FACT_BUDGET, lane.drained_on(&a)).await.unwrap();
        timeout(FACT_BUDGET, lane.drained_on(&b)).await.unwrap();
        assert_eq!(*log.lock().unwrap(), ["a1", "b", "a2", "a3"]);
    }

    /// A release waits for the jobs queued on its circuit before it, and for
    /// another circuit's backlog only a job at a time, as the circuits take
    /// turns: it settles after its own circuit's job and the other's job
    /// that took the turn between, ahead of the rest of that backlog.
    #[epics_macros_rs::epics_test]
    async fn a_release_waits_for_another_circuits_backlog_a_job_at_a_time() {
        use crate::client::types::{Answer, DeliveryFence};

        let reactor = Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();
        let (a, b) = (LaneQueue::new(), LaneQueue::new());
        let (entered_tx, mut entered) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let opens: Vec<_> = (0..4).map(|n| gated(&lane, &a, n, &entered_tx)).collect();
        assert_eq!(timeout(FACT_BUDGET, entered.recv()).await.unwrap(), Some(0));
        lane.run_on(&b, || {});
        let fence = DeliveryFence::new(b);
        lane.release(fence.forward());
        let mut settled = std::pin::pin!(Answer::new(Ok(()), fence.point()).settle());
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        opens[0].send(()).unwrap();
        assert_eq!(timeout(FACT_BUDGET, entered.recv()).await.unwrap(), Some(1));
        assert!(
            settled.as_mut().poll(&mut cx).is_pending(),
            "settled before the job queued ahead of it on its circuit"
        );
        opens[1].send(()).unwrap();
        assert_eq!(timeout(FACT_BUDGET, entered.recv()).await.unwrap(), Some(2));
        opens[2].send(()).unwrap();
        assert_eq!(timeout(FACT_BUDGET, entered.recv()).await.unwrap(), Some(3));
        assert!(
            settled.as_mut().poll(&mut cx).is_ready(),
            "the release waited for the other circuit's whole backlog"
        );
        opens[3].send(()).unwrap();
        timeout(FACT_BUDGET, lane.drained_on(&a)).await.unwrap();
    }

    /// Releases behind a busy job are held together: they queue one job, not
    /// one each, and none settles before the busy job returns.
    #[epics_macros_rs::epics_test]
    async fn releases_behind_a_busy_job_are_held_together() {
        use crate::client::types::{Answer, DeliveryFence};

        let reactor = Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();
        let (entered_tx, entered) = oneshot::channel();
        let (open, gate) = std_mpsc::channel::<()>();
        lane.run(move || {
            let _ = entered_tx.send(());
            let _ = gate.recv_timeout(FACT_BUDGET);
        });
        timeout(FACT_BUDGET, entered).await.unwrap().unwrap();

        let fence = DeliveryFence::new(lane.client().clone());
        for _ in 0..1000 {
            lane.release(fence.forward());
        }
        assert_eq!(
            lane.client().queued.load(Ordering::SeqCst),
            2,
            "the busy job and one release"
        );
        let mut settled = std::pin::pin!(Answer::new(Ok(()), fence.point()).settle());
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        assert!(
            std::future::Future::poll(settled.as_mut(), &mut cx).is_pending(),
            "settled before the job ahead of the releases returned"
        );
        open.send(()).unwrap();
        timeout(FACT_BUDGET, settled)
            .await
            .expect("settled once the job returned")
            .unwrap();
    }

    /// A reply a callback awaits settles at once: the updates it is fenced
    /// behind queue their releases behind the callback.
    #[epics_macros_rs::epics_test]
    async fn a_callback_takes_a_reply_without_waiting_for_itself() {
        use crate::client::types::{Answer, DeliveryFence};

        let reactor = Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();
        let (settled_tx, settled) = oneshot::channel();
        lane.run({
            let lane = lane.clone();
            move || {
                let fence = DeliveryFence::new(lane.client().clone());
                lane.release(fence.forward());
                let mut reply = std::pin::pin!(Answer::new(Ok(()), fence.point()).settle());
                let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
                let _ = settled_tx.send(reply.as_mut().poll(&mut cx).is_ready());
            }
        });
        let settled = timeout(FACT_BUDGET, settled).await.unwrap().unwrap();
        assert!(settled, "a callback waited for releases queued behind it");
    }

    /// Every job queued while the lane ends runs: a send the channel took
    /// before it closed is received even when it lands after the drain
    /// found the channel empty.
    #[epics_macros_rs::epics_test]
    #[ignore = "stress: 512 spinning threads for about 40 s; run with --run-ignored only"]
    async fn every_job_queued_while_the_lane_ends_runs() {
        use std::sync::atomic::AtomicBool;
        use std::time::{Duration, Instant};

        const ROUNDS: usize = 3000;
        // Many more than the cores, slower together than the lane, so the
        // lane keeps up and many senders sit preempted at any instant.
        const SENDERS: usize = 512;
        const PACE: Duration = Duration::from_micros(100);

        struct Ticket {
            ran: bool,
            dropped: Arc<AtomicUsize>,
            lost: Arc<AtomicUsize>,
        }
        impl Drop for Ticket {
            fn drop(&mut self) {
                if !self.ran {
                    self.lost.fetch_add(1, Ordering::SeqCst);
                }
                self.dropped.fetch_add(1, Ordering::SeqCst);
            }
        }

        let reactor = Reactor::current().expect("reactor");
        let made = Arc::new(AtomicUsize::new(0));
        let dropped = Arc::new(AtomicUsize::new(0));
        let lost = Arc::new(AtomicUsize::new(0));
        let done = Arc::new(AtomicBool::new(false));
        let mut thread = CallbackThread::start(&reactor).expect("lane");
        let current = Arc::new(parking_lot::RwLock::new(thread.lane().clone()));
        let senders: Vec<_> = (0..SENDERS)
            .map(|_| {
                let (current, done, made) = (current.clone(), done.clone(), made.clone());
                let (dropped, lost) = (dropped.clone(), lost.clone());
                std::thread::spawn(move || {
                    while !done.load(Ordering::Relaxed) {
                        let paced = Instant::now();
                        while paced.elapsed() < PACE {
                            std::hint::spin_loop();
                        }
                        let lane = current.read().clone();
                        made.fetch_add(1, Ordering::SeqCst);
                        let ticket = Ticket {
                            ran: false,
                            dropped: dropped.clone(),
                            lost: lost.clone(),
                        };
                        lane.run(move || {
                            let mut ticket = ticket;
                            ticket.ran = true;
                        });
                    }
                })
            })
            .collect();
        for _ in 0..ROUNDS {
            // not-a-wait: pacing, so the senders queue jobs before the end.
            epics_base_rs::runtime::task::sleep(Duration::from_millis(1)).await;
            let ending = current.read().clone();
            let next = CallbackThread::start(&reactor).expect("lane");
            *current.write() = next.lane().clone();
            drop(std::mem::replace(&mut thread, next));
            timeout(FACT_BUDGET, async {
                while !ending.tx.is_closed() {
                    epics_base_rs::runtime::task::sleep(Duration::from_micros(100)).await;
                }
            })
            .await
            .expect("the lane ended");
        }
        done.store(true, Ordering::Relaxed);
        drop(thread);
        drop(current);
        for sender in senders {
            sender.join().expect("sender");
        }
        timeout(FACT_BUDGET, async {
            while dropped.load(Ordering::SeqCst) < made.load(Ordering::SeqCst) {
                epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("every ticket ran or was dropped");
        assert_eq!(
            lost.load(Ordering::SeqCst),
            0,
            "jobs dropped unrun of {}",
            made.load(Ordering::SeqCst)
        );
    }

    /// A job the ended lane refuses while it still runs a job queued before
    /// the end runs after that job returns, not on its caller at once.
    #[epics_macros_rs::epics_test]
    async fn a_job_refused_in_teardown_runs_after_those_queued_before() {
        let reactor = Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();
        let log = Arc::new(Mutex::new(Vec::new()));

        let (open_a, a_gate) = std_mpsc::channel::<()>();
        lane.run(move || {
            let _ = a_gate.recv_timeout(FACT_BUDGET);
        });
        drop(thread);
        let (b_started, b_running) = oneshot::channel();
        let (open_b, b_gate) = std_mpsc::channel::<()>();
        lane.run({
            let log = log.clone();
            move || {
                let _ = b_started.send(());
                let _ = b_gate.recv_timeout(FACT_BUDGET);
                log.lock().unwrap().push("B");
            }
        });
        open_a.send(()).unwrap();
        // B runs in the pass after the end, so the channel is closed now.
        timeout(FACT_BUDGET, b_running).await.unwrap().unwrap();

        let (c_done, c_ran) = oneshot::channel();
        lane.run({
            let log = log.clone();
            move || {
                log.lock().unwrap().push("C");
                let _ = c_done.send(());
            }
        });
        open_b.send(()).unwrap();
        timeout(FACT_BUDGET, c_ran).await.unwrap().unwrap();
        assert_eq!(*log.lock().unwrap(), ["B", "C"]);
    }
}
