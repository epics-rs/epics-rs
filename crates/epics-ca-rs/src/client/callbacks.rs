//! The thread a client runs its users' code on.
//!
//! libca calls a context's subscription callbacks, get callbacks and
//! exception handler under the context's callback lock, on its own
//! auxiliary threads (`tcpiiu.cpp:502`, `cac.cpp:867`, `cac.cpp:1082-1119`,
//! `tcpRecvWatchdog.cpp:75`), so one that blocks holds that context and no
//! other. Here each of them is a job on the client's [`CallbackLane`]: one
//! thread of its own, never a runtime worker nor a thread a circuit or the
//! coordinator runs on, taking the jobs one at a time in the order queued.

use std::cell::Cell;
use std::collections::{HashMap, VecDeque};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex as StdMutex, MutexGuard};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::background::{DedicatedExecutor, facility};
use epics_base_rs::runtime::sync::{broadcast, mpsc, oneshot};
use epics_base_rs::runtime::task::{Reactor, ThreadPriority};
use epics_base_rs::server::snapshot::Snapshot;

use super::state::{ConnFold, ConnState, ConnectionEvent};
use super::subscription::MonitorDeliveryOutcome;
use super::types::Delivery;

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

enum Msg {
    Run(Job),
    /// The executor the lane runs on, so the lane drops it on its own
    /// thread when it ends, where dropping it joins nothing.
    Hold(DedicatedExecutor),
    End,
}

/// A client's queue of user code. Jobs run one at a time in the order
/// queued; once the lane has ended and run every job queued before, a job
/// runs where it is queued.
#[derive(Clone)]
pub(crate) struct CallbackLane {
    tx: mpsc::UnboundedSender<Msg>,
    shared: Arc<Shared>,
}

#[derive(Default)]
struct Shared {
    /// Jobs queued and not yet returned.
    queued: AtomicUsize,
    /// Jobs ever queued: the number of the newest.
    sent: AtomicU64,
    /// The release job queued last, by number, with the deliveries it
    /// holds until it runs.
    releasing: parking_lot::Mutex<Option<(u64, Arc<Releases>)>>,
    /// The jobs the closed channel refuses.
    tail: parking_lot::Mutex<Tail>,
}

/// The deliveries a release job drops, at most one per circuit; `None` once
/// the job has taken them.
type Releases = parking_lot::Mutex<Option<Vec<Delivery>>>;

#[derive(Default)]
struct Tail {
    jobs: VecDeque<Job>,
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

/// The owner of a client's lane: dropping it ends the lane once the jobs
/// queued before have run.
pub(crate) struct CallbackThread(CallbackLane);

impl CallbackThread {
    /// Start the lane's thread, with `reactor`'s runtime entered while its
    /// jobs run, so user code can spawn and time as it could on the reactor.
    pub(crate) fn start(reactor: &Reactor) -> std::io::Result<Self> {
        let exec = DedicatedExecutor::new("CAC-cb", CALLBACK_PRIORITY, 1)?;
        let (tx, rx) = mpsc::unbounded_channel();
        let shared = Arc::<Shared>::default();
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
    while let Some(msg) = rx.recv().await {
        match msg {
            Msg::Run(job) => shared.run(job),
            Msg::Hold(exec) => _exec = Some(exec),
            Msg::End => break,
        }
    }
    // Every job the channel refuses from here joins the tail, which this
    // thread runs after the jobs already queued.
    shared.tail.lock().running = true;
    rx.close();
    // Not `try_recv`: it finds the channel empty while a send the channel
    // took is still claiming its slot.
    while let Some(msg) = rx.recv().await {
        if let Msg::Run(job) = msg {
            shared.run(job);
        }
    }
    shared.run_tail();
}

impl Shared {
    /// The one place a job runs. Its captures drop inside it, so a panic
    /// from its body or their destructors ends here, and the lane's counts
    /// and the thread draining it go on.
    fn run(&self, job: Job) {
        let _ = facility::contain(std::panic::AssertUnwindSafe(|| call(job)));
        self.queued.fetch_sub(1, Ordering::SeqCst);
    }

    /// Run the tail until it is empty, for the thread that set `running`.
    fn run_tail(&self) {
        loop {
            let mut tail = self.tail.lock();
            let Some(job) = tail.jobs.pop_front() else {
                tail.running = false;
                return;
            };
            drop(tail);
            self.run(job);
        }
    }
}

impl CallbackLane {
    /// Run `job` after every job queued before it.
    pub(crate) fn run(&self, job: impl FnOnce() + Send + 'static) {
        self.queue(Box::new(job));
    }

    /// [`Self::run`], returning the job's number.
    fn queue(&self, job: Job) -> u64 {
        let (number, tail) = self.enqueue(job);
        tail.run();
        number
    }

    /// Queue `job` while holding a lock it takes: the ended lane's tail,
    /// when the caller is to run it, runs once [`TailDue::run`] is called
    /// with the lock released.
    fn run_locked(&self, job: impl FnOnce() + Send + 'static) -> TailDue {
        self.enqueue(Box::new(job)).1
    }

    fn enqueue(&self, job: Job) -> (u64, TailDue) {
        self.shared.queued.fetch_add(1, Ordering::SeqCst);
        let number = self.shared.sent.fetch_add(1, Ordering::SeqCst) + 1;
        if let Err(mpsc::error::SendError(Msg::Run(job))) = self.tx.send(Msg::Run(job)) {
            let mut tail = self.shared.tail.lock();
            tail.jobs.push_back(job);
            if !std::mem::replace(&mut tail.running, true) {
                return (number, TailDue(Some(self.shared.clone())));
            }
        }
        (number, TailDue(None))
    }

    /// Resolved once every job queued before has returned. Test-only: no
    /// client path waits for user code.
    #[cfg(test)]
    pub(crate) async fn drained(&self) {
        let (done, returned) = epics_base_rs::runtime::sync::oneshot::channel();
        self.run(move || {
            let _ = done.send(());
        });
        let _ = returned.await;
    }

    /// Drop `delivery` once every job queued before it has returned, so the
    /// replies it fences settle after the callbacks of the updates before
    /// them. With none queued that is now. A release job no other job has
    /// been queued behind takes it in, so releases add at most one job for
    /// each job they wait on.
    pub(crate) fn release(&self, delivery: Delivery) {
        if self.shared.queued.load(Ordering::SeqCst) == 0 {
            return;
        }
        let mut releasing = self.shared.releasing.lock();
        if let Some((number, releases)) = releasing.as_ref()
            && *number == self.shared.sent.load(Ordering::SeqCst)
            && let Some(held) = releases.lock().as_mut()
        {
            let mut delivery = delivery;
            for same_circuit in held.iter_mut() {
                match same_circuit.merge(delivery) {
                    None => return,
                    Some(other) => delivery = other,
                }
            }
            held.push(delivery);
            return;
        }
        let releases = Arc::new(parking_lot::Mutex::new(Some(vec![delivery])));
        let taken = releases.clone();
        let number = self.queue(Box::new(move || drop(taken.lock().take())));
        *releasing = Some((number, releases));
    }

    /// A lane with no thread: each job runs where it is queued.
    #[cfg(test)]
    pub(crate) fn inline() -> Self {
        let (tx, _) = mpsc::unbounded_channel();
        Self {
            tx,
            shared: Arc::default(),
        }
    }
}

/// One channel's deliveries to user code — its subscription callbacks'
/// updates, its ordered gets' answers and its connection events — in the
/// order they were handed over, each run by a job on the client's
/// [`CallbackLane`]. libca orders them all by the wire under one lock; here
/// a channel orders its own, and a reply fenced behind one of them settles
/// only once it has run.
///
/// # Merging
///
/// A channel whose callbacks lag keeps a bounded queue by merging, never by
/// reordering: an arrival takes the place of an older one of its own kind
/// only where nothing that must stay between them lies between them.
///
/// - An update queues as a [`super::subscription::MonitorQueue`] queues it
///   (I2): in order up to its subscription's capacity, then into the
///   subscription's slot, the latest replacing it. A slot takes no update
///   across a barrier — an ordered get's answer, or a connection entry that
///   connects or disconnects the channel — so no update runs ahead of one
///   of those it followed; the update opens a slot behind it instead. A
///   subscription's disconnect not yet taken, with no barrier behind it,
///   stands for the next one when nothing of the subscription lies between
///   them, and, while it coalesces, drops what it queued since.
/// - A connection entry holds a state the coordinator announced, and its
///   job sends the fewest events that take receivers there
///   ([`ConnState::events_to`]), every outage once. Connection entries
///   queue by the channel's `capacity` (`EPICS_CA_MONITOR_QUEUE`), as
///   updates do. With fewer entries queued, each keeps its place, merging
///   only into the newest entry if that is a connection entry, and is a
///   barrier. Past it, a connect still merges only into the newest entry;
///   an outage merges into the oldest entry carrying an outage that no
///   answer follows, dropping the updates and connection entries behind
///   it, which belong to a connection that is gone (the next connect sends
///   the subscriptions their values again); a rights change merges into the
///   newest connection entry no answer follows. Each queues when it finds
///   none to merge into.
///
/// So past `capacity` a channel holds, between two answers, an outage
/// entry and a connect on either side of it, and per subscription its
/// capacity plus a slot and a disconnect per barrier. The answers are the
/// gets the user issued.
///
/// # Jobs
///
/// Each entry queued has a job on the lane, and each job runs the oldest
/// entry, so an entry dropped leaves its job to run the next one and no
/// entry runs after its own job.
pub(crate) struct ChannelLane {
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
    /// `pending` and notified on `sent`.
    sent_generation: AtomicU64,
    sent: tokio::sync::Notify,
    /// The entries past which a rights change merges out of its place.
    capacity: usize,
    lane: CallbackLane,
}

type Callback = Box<dyn FnMut(CaResult<Snapshot>) + Send>;

struct Pending {
    entries: VecDeque<Entry>,
    /// Jobs on the lane for this channel not yet run. INVARIANT: never
    /// fewer than `entries`.
    jobs: usize,
    next_seq: u64,
    /// The newest barrier queued.
    barrier: u64,
    /// The newest connection entry no answer follows.
    conn: Option<u64>,
    /// The connection entry carrying an outage that no answer follows.
    outage: Option<u64>,
    subs: HashMap<u64, Sub>,
    next_sub: u64,
    /// The state the coordinator announced last.
    announced: ConnState,
    /// The state the receivers were sent to.
    sent: ConnState,
    /// `wait_connected` callers, each with the generation it waits past.
    waiters: Vec<(u64, oneshot::Sender<()>)>,
}

struct Entry {
    seq: u64,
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

/// One job's turn, run with the channel unlocked.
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
    fn push(&mut self, item: Item) -> u64 {
        self.next_seq += 1;
        let seq = self.next_seq;
        self.entries.push_back(Entry { seq, item });
        seq
    }

    fn position(&self, seq: u64) -> Option<usize> {
        self.entries.binary_search_by_key(&seq, |e| e.seq).ok()
    }

    /// Drop the entries `drop` picks, keeping each subscription's count.
    fn drop_where(&mut self, drop: impl Fn(&Entry) -> bool) {
        let Self { entries, subs, .. } = self;
        entries.retain(|entry| {
            if !drop(entry) {
                return true;
            }
            if let Item::Update { sub, .. } = entry.item {
                taken(subs, sub, entry.seq);
            }
            false
        });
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
    /// rights changes keep their place below `capacity` entries.
    pub(crate) fn new(
        events: usize,
        capacity: usize,
        lane: CallbackLane,
    ) -> (Arc<Self>, broadcast::Receiver<ConnectionEvent>) {
        let (events, rx) = broadcast::channel(events);
        let channel = Arc::new(Self {
            pending: StdMutex::new(Pending {
                entries: VecDeque::new(),
                jobs: 0,
                next_seq: 0,
                barrier: 0,
                conn: None,
                outage: None,
                subs: HashMap::new(),
                next_sub: 0,
                announced: ConnState::INITIAL,
                sent: ConnState::INITIAL,
                waiters: Vec::new(),
            }),
            events,
            fold: AtomicU64::new(ConnState::INITIAL.fold.pack()),
            generation: AtomicU64::new(0),
            edge: AtomicU64::new(0),
            sent_generation: AtomicU64::new(0),
            sent: tokio::sync::Notify::new(),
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

    /// The state the receivers were last sent, from the job sending it.
    pub(crate) fn sent(&self) -> ConnState {
        self.lock().sent
    }

    /// Unlock, with a job queued for an entry that has none. The job is on
    /// the lane before the lock is released, so the channel's jobs keep the
    /// order of its entries whichever thread queues them.
    fn queue(self: &Arc<Self>, mut pending: MutexGuard<'_, Pending>) {
        let tail = (pending.entries.len() > pending.jobs).then(|| {
            pending.jobs += 1;
            let channel = self.clone();
            self.lane.run_locked(move || channel.run_oldest())
        });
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
        let barrier = pending.barrier;
        let Some(sub) = pending.subs.get_mut(&key) else {
            return MonitorDeliveryOutcome::ConsumerGone;
        };
        if sub.gone.load(Ordering::Acquire) {
            return MonitorDeliveryOutcome::ConsumerGone;
        }
        let disconnect = matches!(msg, Err(CaError::Disconnected));
        let merging = sub.merging || sub.queued >= sub.capacity;
        if disconnect {
            if let Some(standing) = sub.disconnect.filter(|d| *d > barrier) {
                let since = |e: &Entry| {
                    e.seq > standing && matches!(e.item, Item::Update { sub, .. } if sub == key)
                };
                if merging || !pending.entries.iter().any(since) {
                    pending.drop_where(since);
                    return MonitorDeliveryOutcome::Slotted;
                }
            }
        } else if merging
            && let Some(i) = sub
                .slot
                .filter(|slot| *slot > barrier)
                .and_then(|slot| pending.position(slot))
        {
            pending.entries[i].item = Item::Update {
                sub: key,
                msg: Box::new(msg),
            };
            return MonitorDeliveryOutcome::Slotted;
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
        self.queue(pending);
        if merging {
            MonitorDeliveryOutcome::Slotted
        } else {
            MonitorDeliveryOutcome::Delivered
        }
    }

    /// Queue an ordered get's answer: a barrier.
    pub(crate) fn answer(self: &Arc<Self>, job: impl FnOnce() + Send + 'static) {
        let mut pending = self.lock();
        let seq = pending.push(Item::Answer(Box::new(job)));
        pending.barrier = seq;
        pending.conn = None;
        pending.outage = None;
        self.queue(pending);
    }

    /// Queue the state `change` makes of the one announced last.
    pub(crate) fn announce(self: &Arc<Self>, change: impl FnOnce(ConnState) -> ConnState) {
        let mut pending = self.lock();
        let before = pending.announced;
        let target = change(before);
        if target == before {
            return;
        }
        pending.announced = target;
        let generation = self.generation.load(Ordering::Relaxed) + 1;
        self.generation.store(generation, Ordering::Release);
        let outage = target.fold.outages > before.fold.outages;
        let edge = outage || target.fold.connected != before.fold.connected;
        if edge {
            self.edge.store(generation, Ordering::Release);
        }
        let room = pending.entries.len() < self.capacity;
        let in_place = !edge && room;
        let newest = pending.entries.back().map(|e| e.seq);
        let newest_conn = pending.conn.filter(|conn| Some(*conn) == newest);
        let into = match (outage, edge) {
            (true, _) => match pending.outage.filter(|_| !room) {
                Some(standing) => {
                    pending.drop_where(|e| e.seq > standing);
                    pending.conn = Some(standing);
                    Some(standing)
                }
                None => newest_conn,
            },
            (false, true) => newest_conn,
            (false, false) if in_place => newest_conn,
            (false, false) => pending.conn,
        };
        let seq = match into.and_then(|seq| Some((seq, pending.position(seq)?))) {
            Some((seq, i)) => {
                pending.entries[i].item = Item::Conn { target, generation };
                seq
            }
            None => {
                let seq = pending.push(Item::Conn { target, generation });
                pending.conn = Some(seq);
                seq
            }
        };
        if edge || in_place {
            pending.barrier = seq;
        }
        if outage && pending.outage.is_none() {
            pending.outage = Some(seq);
        }
        self.queue(pending);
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

    /// The newest generation whose events were sent.
    pub(crate) fn sent_generation(&self) -> u64 {
        self.sent_generation.load(Ordering::Acquire)
    }

    /// Resolved at the next send of a connection entry's events.
    pub(crate) fn next_sent(&self) -> tokio::sync::futures::Notified<'_> {
        self.sent.notified()
    }

    /// A job's turn: the oldest entry.
    fn run_oldest(&self) {
        let turn = {
            let mut pending = self.lock();
            pending.jobs -= 1;
            let Some(Entry { seq, item }) = pending.entries.pop_front() else {
                return;
            };
            if pending.conn == Some(seq) {
                pending.conn = None;
            }
            if pending.outage == Some(seq) {
                pending.outage = None;
            }
            match item {
                Item::Update { sub, msg } => {
                    let Some(sub) = taken(&mut pending.subs, sub, seq) else {
                        return;
                    };
                    Turn::Update(sub.callback.clone(), sub.gone.clone(), msg)
                }
                Item::Answer(job) => Turn::Answer(job),
                Item::Conn { target, generation } => {
                    let events = pending.sent.events_to(target);
                    pending.sent = target;
                    Turn::Conn(target, generation, events)
                }
            }
        };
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
                let woken: Vec<_> = {
                    let mut pending = self.lock();
                    self.sent_generation.fetch_max(generation, Ordering::AcqRel);
                    if target.fold.connected {
                        pending
                            .waiters
                            .extract_if(.., |(waits_past, _)| *waits_past <= generation)
                            .collect()
                    } else {
                        Vec::new()
                    }
                };
                self.sent.notify_waiters();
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
            let sub = channel.add_sub(logging_rights(&log, rx), Arc::default(), 1);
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

        /// At its capacity a channel merges a rights change into its newest
        /// connection entry, so rights that flap among updates while the
        /// callbacks are held stop growing the queue: it holds the capacity
        /// and the slot the update after the last rights change kept in
        /// place opened behind it. The last rights are still the ones sent.
        #[epics_macros_rs::epics_test]
        async fn a_rights_change_at_capacity_merges_and_the_queue_stays_bounded() {
            const CAPACITY: usize = 4;
            let (_thread, lane, open) = held_lane().await;
            let (channel, _rx) = ChannelLane::new(16, CAPACITY, lane.clone());
            let log = Log::default();
            let sub = channel.add_sub(logging(&log), Arc::default(), 1);
            connect(&channel);
            let mut most = 0;
            for v in 0..1000 {
                channel.update(sub, long(v));
                let rights = if v % 2 == 0 { ALL } else { NONE };
                channel.announce(|s| s.after(Announce::Rights(rights)));
                most = most.max(channel.lock().entries.len());
            }
            assert_eq!(most, CAPACITY + 1, "entries queued at the most");
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained()).await.unwrap();
            assert_eq!(*log.lock().unwrap(), ["Long(0)", "Long(1)", "Long(999)"]);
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

        /// An update read after an ordered get's answer is not merged into a
        /// slot ahead of it, so the answer runs before it, as it did on the
        /// wire; the update after that merges behind the answer.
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
            assert_eq!(
                *log.lock().unwrap(),
                ["Long(0)", "Long(1)", "answer", "Long(3)"]
            );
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
            let fence = DeliveryFence::new();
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

        /// A channel that flaps while its callbacks are held keeps a queue
        /// bounded by its capacity, and its receivers are still sent every
        /// outage.
        #[epics_macros_rs::epics_test]
        async fn a_flapping_channel_keeps_a_bounded_queue_and_every_outage() {
            const FLAPS: usize = 1000;
            const CAPACITY: usize = 16;
            let (_thread, lane, open) = held_lane().await;
            let (channel, mut rx) = ChannelLane::new(8 * FLAPS, CAPACITY, lane.clone());
            let log = Log::default();
            let sub = channel.add_sub(logging(&log), Arc::default(), 4);
            connect(&channel);
            let mut most = 0;
            for v in 0..FLAPS {
                channel.update(sub, long(v as i32));
                outage(&channel, sub);
                connect(&channel);
                most = most.max(channel.lock().entries.len());
            }
            assert!(most <= CAPACITY, "{most} entries queued at the most");
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained()).await.unwrap();
            let mut outages = 0;
            while let Ok(evt) = rx.try_recv() {
                outages += usize::from(evt == ConnectionEvent::Disconnected);
            }
            assert_eq!(outages, FLAPS);
            assert_eq!(channel.fold().outages, FLAPS as u64);
            assert!(channel.fold().connected);
        }

        /// Below its capacity a channel queues each outage in its place, as
        /// an update queues: a callback held across two outages is called
        /// with the value between them and with each disconnect.
        #[epics_macros_rs::epics_test]
        async fn outages_below_capacity_keep_every_value_and_disconnect() {
            let (_thread, lane, open) = held_lane().await;
            let (channel, mut rx) = ChannelLane::new(16, 256, lane.clone());
            let log = Log::default();
            let sub = channel.add_sub(logging(&log), Arc::default(), 8);
            connect(&channel);
            channel.update(sub, long(1));
            outage(&channel, sub);
            connect(&channel);
            channel.update(sub, long(2));
            outage(&channel, sub);
            connect(&channel);
            channel.update(sub, long(3));
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained()).await.unwrap();
            assert_eq!(
                *log.lock().unwrap(),
                [
                    "Long(1)",
                    "Disconnected",
                    "Long(2)",
                    "Disconnected",
                    "Long(3)"
                ]
            );
            let mut outages = 0;
            while let Ok(evt) = rx.try_recv() {
                outages += usize::from(evt == ConnectionEvent::Disconnected);
            }
            assert_eq!(outages, 2);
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

        /// Past its capacity an outage merged into an earlier one drops the
        /// updates of the connection between them, never the updates read
        /// before the first.
        #[epics_macros_rs::epics_test]
        async fn a_merged_outage_drops_only_the_connection_it_ends() {
            let (_thread, lane, open) = held_lane().await;
            let (channel, _rx) = ChannelLane::new(16, 3, lane.clone());
            let log = Log::default();
            let sub = channel.add_sub(logging(&log), Arc::default(), 8);
            connect(&channel);
            channel.update(sub, long(1));
            outage(&channel, sub);
            connect(&channel);
            channel.update(sub, long(2));
            outage(&channel, sub);
            connect(&channel);
            channel.update(sub, long(3));
            open.send(()).unwrap();
            timeout(FACT_BUDGET, lane.drained()).await.unwrap();
            assert_eq!(*log.lock().unwrap(), ["Long(1)", "Disconnected", "Long(3)"]);
        }

        /// Past its capacity a rights change read after an ordered get's
        /// reply does not merge into a connection entry ahead of its answer:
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

        let fence = DeliveryFence::new();
        for _ in 0..1000 {
            lane.release(fence.forward());
        }
        assert_eq!(
            lane.shared.queued.load(Ordering::SeqCst),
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
                let fence = DeliveryFence::new();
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
