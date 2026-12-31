use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use asyn_rs::error::{AsynError, AsynResult};
use asyn_rs::interfaces::motor::{
    AsynMotor, Model1Motor, MotorStatus, PollFailure, PortSet, PortSets, Readback, StatusWrite,
};
use asyn_rs::port_handle::{ForbidBlocking, PortHandle, forbid_blocking};
use asyn_rs::request::RequestOp;
use asyn_rs::trace::TraceMask;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::{
    StackSizeClass, ThreadPriority, block_on_sync, sleep_background, spawn_dedicated_thread,
};
use epics_base_rs::runtime::time::{
    deadline_after, deadline_from_now, duration_from_secs, thread_sleep_quantum,
};
use epics_libcom_rs::cfmt::CFloat;
use tokio::sync::oneshot;

use crate::controller_port::{FinishedWrite, WriteValue};
use crate::device_state::*;
use crate::flags::{MotorCommand, PidGainKind, Speed, StoredSpeeds};
use crate::trace::MotorTrace;

/// A harness's own channel to an axis, whose poller it stands in for or
/// feeds; an axis of a [`ControllerBuilder`](crate::builder::ControllerBuilder)
/// is reached on its controller's queue.
pub type MotorCommandSender = mpsc::UnboundedSender<ToAxis>;

/// What reaches an axis's poller, in the order sent.
#[derive(Debug)]
pub enum ToAxis {
    /// A record pass's commands, for the poller to run.
    Batch(CommandBatch),
    /// devMotorAsyn init_controller's SyncIO writes, which return once the
    /// driver has run them (devMotorAsyn.c:190, :223): a batch whose sender
    /// waits on its [`Ran`].
    Synced(CommandBatch, Ran),
    /// What a controller-port write already ran on the port thread set on
    /// the axis, for the poller to post.
    Written(Written),
    /// A model-2 driver's parameter callback: the status drvMotorAsyn's
    /// `intCallback` hands every record on the axis (drvMotorAsyn.c:822-920).
    Callback(MotorStatus),
    /// What a driver's own thread read
    /// ([`StatusReporter`](crate::device_support::StatusReporter)): posted
    /// only if it changed the last status (`statusChanged_`,
    /// asynMotorAxis.cpp:316-322), with no poll.
    Report(MotorStatus),
}

/// Told once the poller has run a [`ToAxis::Synced`] batch; dropped unrun,
/// it tells its waiter the batch never ran.
#[derive(Debug)]
pub struct Ran(std::sync::mpsc::SyncSender<()>);

impl Ran {
    pub(crate) fn new() -> (Self, std::sync::mpsc::Receiver<()>) {
        let (tx, rx) = std::sync::mpsc::sync_channel(1);
        (Self(tx), rx)
    }

    fn ran(self) {
        let _ = self.0.send(());
    }
}

impl From<CommandBatch> for ToAxis {
    fn from(batch: CommandBatch) -> Self {
        Self::Batch(batch)
    }
}

impl From<Written> for ToAxis {
    fn from(written: Written) -> Self {
        Self::Written(written)
    }
}

/// One record pass's commands, with the record's trace: C's asynUser that
/// `build_trans` queued them on, which `asynCallback` prints through and
/// whose record a finished move processes. `record` is `None` for a
/// harness's batch, which processes no record.
#[derive(Debug)]
pub struct CommandBatch {
    pub trace: Arc<MotorTrace>,
    pub record: Option<RecordId>,
    pub commands: Vec<MotorCommand>,
}

/// A driver call a controller-port write made on the port thread: what it
/// set on the axis, which C's `pAxis->callParamCallbacks()` posts before
/// the write returns (asynMotorController.cpp:243, :417).
#[derive(Debug)]
pub struct Written {
    write: AxisWrite,
    /// Auto power switched the axis on before the move.
    powered: bool,
}

impl Written {
    pub(crate) fn new(write: AxisWrite, powered: bool) -> Self {
        Self { write, powered }
    }
}

/// Commands sent to the poll loop. The axis polls while any bound record
/// wants it, so one record settling cannot starve another of posts.
#[derive(Debug)]
pub enum PollCommand {
    /// Poll now, posting even when nothing changed: C `motorUpdateStatus_`
    /// (asynMotorController.cpp:217-222). The timed polls never stop: C's
    /// `asynMotorPoller` has no request that halts them (:615-696). On a
    /// model-1 axis it is the record's GET_INFO, which motor_task calls back
    /// to that record alone (motordrvCom.cc:441-471); with no record, or on
    /// any other axis, every bound record is called back.
    ForcePoll(Option<RecordId>),
    /// C `wakeupPoller` from outside the poller, as a driver's own thread
    /// sends after commanding a move: a pass now, with the forced fast
    /// polls reloaded.
    Wakeup,
    Shutdown,
}

/// The channels a harness drives a poller by.
pub struct PollerInbox {
    pub poll: mpsc::Receiver<PollCommand>,
    pub commands: mpsc::UnboundedReceiver<ToAxis>,
}

/// What a [`RequestQueue`] holds for the poller to run.
#[derive(Debug)]
enum Request {
    /// A [`ToAxis::Batch`], or a [`ToAxis::Synced`] with its waiter.
    Commands(CommandBatch, Option<Ran>),
    /// [`PollCommand::ForcePoll`].
    Poll(Option<RecordId>),
    /// [`PollCommand::Shutdown`], or an axis's poll requests all sent.
    Shutdown,
}

/// What was already set on an axis off the poller, for the poller to post.
#[derive(Debug)]
enum Post {
    Written(Written),
    Callback(MotorStatus),
    Report(MotorStatus),
}

impl Post {
    /// Set on `status` what this set on the axis.
    fn set_on(&self, status: &mut MotorStatus) {
        let whole = match self {
            Self::Written(Written { write, .. }) => match &write.polled {
                Some(Ok(polled)) => polled.clone(),
                Some(Err(failed)) => failed.status(),
                None => {
                    for field in &write.fields {
                        field.apply(status);
                    }
                    return;
                }
            },
            Self::Callback(status) | Self::Report(status) => status.clone(),
        };
        let last = std::mem::replace(status, whole).readbacks;
        let sets = status.readbacks.take_sets();
        for (readback, set) in Readback::ALL.into_iter().zip(sets) {
            status
                .readbacks
                .set(readback, set.unwrap_or(last.get(readback)));
        }
    }
}

/// Everything sent to a controller's axes, in the order sent: C's asyn port
/// queue, where every motor request has the one priority. A request waits
/// for those sent before it, whichever axis they are for, and no others.
/// Unbounded like C's, so a record pass never waits on the driver.
///
/// Beside the requests, what was set on the axes off the poller, which it
/// posts before it runs another. C sets an axis's parameters at once, so a
/// status to be posted starts from [`Place::status`], which has these on it,
/// and a post leaves the queue under the controller lock alone.
///
/// A sender touches only the channel, closed as the poller ends, so it never
/// waits for a reader of `requests`.
pub(crate) struct RequestQueue {
    channel: mpsc::UnboundedSender<Sent>,
    requests: Mutex<Requests>,
}

/// What a [`RequestQueue`]'s channel carries.
enum Sent {
    Request(PlaceRef, Request),
    Post(PlaceRef, Post),
    /// C `wakeupPoller`.
    Wakeup,
    /// [`AxisSender::look`].
    Look,
}

struct Requests {
    channel: mpsc::UnboundedReceiver<Sent>,
    waiting: std::collections::VecDeque<(PlaceRef, Request)>,
    posts: std::collections::VecDeque<(PlaceRef, Post)>,
    /// C `pollEventId_`, a binary event: a wakeup with no pass waiting is
    /// kept for the next wait.
    woken: bool,
    look: bool,
}

impl Default for RequestQueue {
    fn default() -> Self {
        let (tx, rx) = mpsc::unbounded_channel();
        Self {
            channel: tx,
            requests: Mutex::new(Requests {
                channel: rx,
                waiting: Default::default(),
                posts: Default::default(),
                woken: false,
                look: false,
            }),
        }
    }
}

impl Requests {
    fn take(&mut self, sent: Sent) {
        match sent {
            Sent::Request(to, request) => self.waiting.push_back((to, request)),
            Sent::Post(to, post) => self.posts.push_back((to, post)),
            Sent::Wakeup => self.woken = true,
            Sent::Look => self.look = true,
        }
    }

    fn take_all(&mut self) {
        while let Ok(sent) = self.channel.try_recv() {
            self.take(sent);
        }
    }

    /// The first request for an axis of `axes`. One for an axis still
    /// joining them waits for it; one whose address has none any more is
    /// dropped.
    fn next(&mut self, axes: &[Axis]) -> Option<(AxisAt, Request)> {
        let mut first = 0;
        while let Some((to, _)) = self.waiting.get(first) {
            if let Some(at) = AxisAt::find(axes, to) {
                let (_, request) = self.waiting.remove(first)?;
                return Some((at, request));
            }
            if to.0.strong_count() == 0 {
                self.waiting.remove(first);
            } else {
                first += 1;
            }
        }
        None
    }

    /// Whether a post waits for one of `axes`. One for an address that has
    /// no axis any more is dropped.
    fn has_posts(&mut self, axes: &[Axis]) -> bool {
        self.posts.retain(|(to, _)| to.0.strong_count() > 0);
        (self.posts.iter()).any(|(to, _)| AxisAt::find(axes, to).is_some())
    }
}

impl RequestQueue {
    /// Everything sent so far.
    fn lock(&self) -> std::sync::MutexGuard<'_, Requests> {
        let mut requests = self.requests.lock().unwrap_or_else(|e| e.into_inner());
        requests.take_all();
        requests
    }

    fn push(&self, place: &PlaceRef, request: Request) -> bool {
        self.add(place, |to| Sent::Request(to, request))
    }

    fn send(&self, place: &PlaceRef, message: ToAxis) -> bool {
        let post = match message {
            ToAxis::Batch(batch) => return self.push(place, Request::Commands(batch, None)),
            ToAxis::Synced(batch, ran) => {
                return self.push(place, Request::Commands(batch, Some(ran)));
            }
            ToAxis::Written(written) => Post::Written(written),
            ToAxis::Callback(status) => Post::Callback(status),
            ToAxis::Report(status) => Post::Report(status),
        };
        self.add(place, |to| Sent::Post(to, post))
    }

    /// `false` with no poller to run it, now or later.
    fn add(&self, place: &PlaceRef, sent: impl FnOnce(PlaceRef) -> Sent) -> bool {
        place.0.strong_count() > 0 && self.channel.send(sent(place.clone())).is_ok()
    }

    fn wakeup(&self) {
        let _ = self.channel.send(Sent::Wakeup);
    }

    fn take_woken(&self) -> bool {
        std::mem::take(&mut self.lock().woken)
    }

    /// The next request and the axis it is for.
    fn next(&self, axes: &[Axis]) -> Option<(AxisAt, Request)> {
        self.lock().next(axes)
    }

    fn has_posts(&self, axes: &[Axis]) -> bool {
        self.lock().has_posts(axes)
    }

    /// What the poller wakes for: the next request, or a wakeup, a look or a
    /// post, which stay for [`MotorPollLoop::serve`] to take.
    fn poll_next(&self, axes: &[Axis], cx: &mut std::task::Context<'_>) -> std::task::Poll<Wake> {
        use std::task::Poll;
        let mut requests = self.lock();
        loop {
            if let Some((at, request)) = requests.next(axes) {
                return Poll::Ready(Wake::Request(at, request));
            }
            if requests.woken || requests.look || requests.has_posts(axes) {
                return Poll::Ready(Wake::Look);
            }
            match requests.channel.poll_recv(cx) {
                Poll::Ready(Some(sent)) => requests.take(sent),
                // Closed only by `end`.
                Poll::Ready(None) | Poll::Pending => return Poll::Pending,
            }
        }
    }

    /// The first post waiting for one of `places`.
    fn take_post(&self, places: &[Place], _: &ControllerHeld<'_>) -> Option<Post> {
        let mut requests = self.lock();
        let at =
            (requests.posts.iter()).position(|(to, _)| places.iter().any(|place| place.is(to)))?;
        requests.posts.remove(at).map(|(_, post)| post)
    }

    /// Set on `status` what the posts waiting for `place` set on the axis.
    fn set_posts_on(&self, place: &Place, status: &mut MotorStatus) {
        for (_, post) in (self.lock().posts.iter()).filter(|(to, _)| place.is(to)) {
            post.set_on(status);
        }
    }

    fn end(&self) {
        let mut requests = self.lock();
        requests.channel.close();
        requests.take_all();
        let dropped = (
            std::mem::take(&mut requests.waiting),
            std::mem::take(&mut requests.posts),
        );
        drop(requests);
        drop(dropped);
    }
}

/// Where a [`Place`] is among a loop's axes: axis `.0`'s place `.1`.
#[derive(Clone, Copy)]
struct AxisAt(usize, usize);

impl AxisAt {
    fn find(axes: &[Axis], to: &PlaceRef) -> Option<Self> {
        axes.iter().enumerate().find_map(|(index, axis)| {
            let place = axis.places.iter().position(|place| place.is(to))?;
            Some(Self(index, place))
        })
    }
}

/// A poll loop's hold of its queue, which ends with the loop however that
/// ends: no sender then waits for a poller that is gone.
struct Served(Arc<RequestQueue>);

impl Drop for Served {
    fn drop(&mut self) {
        self.0.end();
    }
}

/// The way to an axis from outside its poller.
#[derive(Clone)]
pub(crate) enum AxisSender {
    /// Its controller's queue, for the axis at the place.
    Queue(Arc<RequestQueue>, PlaceRef),
    /// A harness's own channels.
    Harness(MotorCommandSender, mpsc::Sender<PollCommand>),
}

impl AxisSender {
    /// Send `message`; `false` once the poller has ended.
    pub(crate) fn send(&self, message: ToAxis) -> bool {
        match self {
            Self::Queue(queue, place) => queue.send(place, message),
            Self::Harness(channel, _) => channel.send(message).is_ok(),
        }
    }

    /// [`Place::status`]; `None` for a harness's channels, or once the axis
    /// is gone.
    pub(crate) fn status(&self, held: &ControllerHeld<'_>) -> Option<MotorStatus> {
        match self {
            Self::Queue(_, place) => place.upgrade().map(|place| place.status(held)),
            Self::Harness(..) => None,
        }
    }

    /// [`PollCommand::ForcePoll`], behind what is queued now.
    pub(crate) fn force_poll(&self, requester: Option<RecordId>) {
        match self {
            Self::Queue(queue, place) => {
                queue.push(place, Request::Poll(requester));
            }
            Self::Harness(_, polls) => {
                let _ = polls.try_send(PollCommand::ForcePoll(requester));
            }
        }
    }

    /// C `wakeupPoller`.
    pub(crate) fn wakeup(&self) {
        match self {
            Self::Queue(queue, _) => queue.wakeup(),
            Self::Harness(_, polls) => {
                let _ = polls.try_send(PollCommand::Wakeup);
            }
        }
    }

    /// One timed pass if none is due, which posts what has changed. A harness
    /// makes its passes itself.
    pub(crate) fn look(&self) {
        if let Self::Queue(queue, _) = self {
            let _ = queue.channel.send(Sent::Look);
        }
    }

    /// Whether a poller is there to take what is sent.
    pub(crate) fn is_open(&self) -> bool {
        match self {
            Self::Queue(queue, place) => place.0.strong_count() > 0 && !queue.channel.is_closed(),
            Self::Harness(channel, _) => !channel.is_closed(),
        }
    }
}

/// An address of a controller and the records bound there, as the axis
/// there takes them. A request is queued for the address, as C queues a
/// record's on the port and its port thread finds the axis when it runs it
/// (asynMotorController.cpp:532-537): an axis placed at the address takes
/// over what was sent to the one before it.
pub(crate) struct Place(Arc<PlaceState>);

struct PlaceState {
    requests: Arc<RequestQueue>,
    inlet: Mutex<Inlet>,
    records: AxisSubscribers,
}

/// The channels others hold the ends of, whose messages the poller moves to
/// the controller's queue before it takes the next request from it.
struct Inlet {
    /// `None` once it told of the end.
    poll: Option<mpsc::Receiver<PollCommand>>,
    /// A harness's.
    commands: Option<mpsc::UnboundedReceiver<ToAxis>>,
}

/// The [`Place`] the axes at an address hold, gone with the last of them.
#[derive(Clone, Default)]
pub(crate) struct PlaceRef(std::sync::Weak<PlaceState>);

impl std::fmt::Debug for PlaceRef {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "PlaceRef({:p})", self.0.as_ptr())
    }
}

impl Place {
    /// A place of `controller`, whose axis takes the poll requests of `poll`.
    pub(crate) fn new(
        controller: &SharedControllerPoll,
        poll: mpsc::Receiver<PollCommand>,
        records: AxisSubscribers,
    ) -> Self {
        Self::with_inlet(controller, poll, None, records)
    }

    fn with_inlet(
        controller: &SharedControllerPoll,
        poll: mpsc::Receiver<PollCommand>,
        commands: Option<mpsc::UnboundedReceiver<ToAxis>>,
        records: AxisSubscribers,
    ) -> Self {
        records.call_back_on(&controller.callbacks);
        Self(Arc::new(PlaceState {
            requests: controller.requests.clone(),
            inlet: Mutex::new(Inlet {
                poll: Some(poll),
                commands,
            }),
            records,
        }))
    }

    pub(crate) fn downgrade(&self) -> PlaceRef {
        PlaceRef(Arc::downgrade(&self.0))
    }

    /// The way to the axis here.
    pub(crate) fn sender(&self) -> AxisSender {
        AxisSender::Queue(self.0.requests.clone(), self.downgrade())
    }

    fn is(&self, to: &PlaceRef) -> bool {
        std::ptr::eq(Arc::as_ptr(&self.0), to.0.as_ptr())
    }

    fn records(&self) -> &AxisSubscribers {
        &self.0.records
    }

    /// The status of the axis whose first place this is, as C's parameters
    /// hold it: the one last posted and, on it, every set still to be. What
    /// a poll writes into, posted before the lock goes.
    fn status(&self, _: &ControllerHeld<'_>) -> MotorStatus {
        self.take_in_commands();
        let mut status = self.records().status();
        self.0.requests.set_posts_on(self, &mut status);
        // A poll's sets are its own, and so is its failure.
        status.readbacks.take_sets();
        status.readbacks.bailed = false;
        status
    }

    fn inlet(&self) -> std::sync::MutexGuard<'_, Inlet> {
        self.0.inlet.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Queue what a harness has sent so far.
    fn take_in_commands(&self) {
        if let Some(commands) = &mut self.inlet().commands {
            while let Ok(message) = commands.try_recv() {
                self.0.requests.send(&self.downgrade(), message);
            }
        }
    }

    /// Queue what is on the channels, the commands first so that a poll
    /// request sent after one sees its effect, and wait on both in `cx`.
    fn take_in(&self, cx: &mut std::task::Context<'_>) {
        use std::task::Poll;
        let mut inlet = self.inlet();
        let push = |request| {
            self.0.requests.push(&self.downgrade(), request);
        };
        if let Some(commands) = &mut inlet.commands {
            while let Poll::Ready(Some(message)) = commands.poll_recv(cx) {
                self.0.requests.send(&self.downgrade(), message);
            }
        }
        while let Some(poll) = &mut inlet.poll {
            match poll.poll_recv(cx) {
                Poll::Ready(Some(PollCommand::ForcePoll(requester))) => {
                    push(Request::Poll(requester))
                }
                Poll::Ready(Some(PollCommand::Wakeup)) => self.0.requests.wakeup(),
                // C shutdownPoller ends the controller's one poller.
                Poll::Ready(Some(PollCommand::Shutdown) | None) => {
                    inlet.poll = None;
                    push(Request::Shutdown);
                }
                Poll::Pending => break,
            }
        }
    }
}

impl PlaceRef {
    pub(crate) fn upgrade(&self) -> Option<Place> {
        self.0.upgrade().map(Place)
    }
}

/// Motor poll loop — one per controller, polling its axes in turn and
/// posting each to every record bound to it.
///
/// It is the only caller of the drivers after `init`: polls and the records'
/// commands all run on its own `motorPoller` OS thread (see [`Self::start`]),
/// as C runs one `asynMotorPoller` per controller on an epicsThread
/// (asynMotorController.cpp:615-695), so a driver blocked on a dead serial
/// line or TCP peer never stalls the IOC's async executor, and a slow axis
/// delays its controller's other axes as in C.
pub struct MotorPollLoop {
    axes: Vec<Axis>,
    /// Axes added to the controller once the poller runs.
    joining: Option<mpsc::UnboundedReceiver<Joining>>,
    schedule: Schedule,
    controller_poll: SharedControllerPoll,
    requests: Served,
}

/// An add to a running poller, and the reply once it has taken it.
pub(crate) struct Joining {
    pub(crate) join: Join,
    pub(crate) joined: std::sync::mpsc::SyncSender<()>,
}

/// What an add puts in a controller's axis list.
pub(crate) enum Join {
    /// A driver axis not added before.
    Axis(Box<Axis>),
    /// A controller port address for the axis of `motor`, added before
    /// with none: its status is mirrored there, and it takes `place`.
    Mirror {
        motor: Arc<Mutex<dyn AsynMotor>>,
        port: String,
        addr: i32,
        poll: SharedControllerPoll,
        place: Place,
    },
    /// A drvMotorAsyn port's open of the axis of `motor`, added before by
    /// another user: from now on only the driver's callback posts it.
    Callback { motor: Arc<Mutex<dyn AsynMotor>> },
}

impl Join {
    /// Apply the add to `axes`, kept in address order; the index of an
    /// axis no pass has polled yet.
    pub(crate) fn place(self, axes: &mut Vec<Axis>) -> Option<usize> {
        let of = |motor: &Arc<Mutex<dyn AsynMotor>>| {
            axes.iter()
                .position(|a| std::ptr::addr_eq(a.driver.ptr(), Arc::as_ptr(motor)))
        };
        let (axis, new) = match self {
            Self::Axis(axis) => (*axis, true),
            Self::Mirror {
                motor,
                port,
                addr,
                poll,
                place,
            } => {
                let at = of(&motor)?;
                let mut axis = axes.remove(at);
                axis.mirror_to(&port, addr, poll);
                axis.take(place);
                (axis, false)
            }
            Self::Callback { motor } => {
                if let Some(at) = of(&motor) {
                    axes[at].post_by_callback();
                }
                return None;
            }
        };
        // C's poller polls only `pAxes_` (asynMotorController.cpp:651-652),
        // where a later axis at the address replaced the earlier one.
        if axis.controller.is_some() {
            axes.retain(|a| a.controller != axis.controller);
        }
        let at = axes.partition_point(|a| a.order() <= axis.order());
        axes.insert(at, axis);
        new.then_some(at)
    }
}

/// C `asynMotorController::poll`, run before the axes on every pass,
/// returning what it set on its own port as C's sets under the controller
/// lock.
pub type ControllerPoll = Box<dyn FnMut() -> PortSets + Send>;

/// A controller's [`ControllerPoll`], shared by its poller and the port
/// thread's UPDATE_STATUS write, each of which runs it before an axis poll,
/// and the controller's lock.
#[derive(Clone, Default)]
pub(crate) struct SharedControllerPoll {
    state: Arc<Mutex<ControllerPollState>>,
    lock: Arc<Mutex<()>>,
    move_to_home: Arc<MoveToHomeEvent>,
    queue: Arc<Mutex<PortQueue>>,
    requests: Arc<RequestQueue>,
    first_polls: FirstPolls,
    /// [`MotorPollLoop::start`] has given the poller its thread, which runs
    /// what is queued with no harness to drive it.
    serving: Arc<std::sync::atomic::AtomicBool>,
    callbacks: CallbackThread,
}

/// A controller's [`FirstPollPending`]s, each one listed in the process's.
#[derive(Clone)]
struct FirstPolls(Arc<std::sync::atomic::AtomicUsize>);

fn every_first_polls() -> &'static Mutex<Vec<std::sync::Weak<std::sync::atomic::AtomicUsize>>> {
    static EVERY: std::sync::OnceLock<Mutex<Vec<std::sync::Weak<std::sync::atomic::AtomicUsize>>>> =
        std::sync::OnceLock::new();
    EVERY.get_or_init(Default::default)
}

impl Default for FirstPolls {
    fn default() -> Self {
        let count = Arc::default();
        let mut every = every_first_polls()
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        every.retain(|c| c.strong_count() > 0);
        every.push(Arc::downgrade(&count));
        Self(count)
    }
}

/// What was set on the controller port's parameters off its thread, in the
/// order set. Only the port's thread applies it, first thing each time it
/// takes the controller lock, so a write or poll there lands after
/// everything set under the lock before it, as C's sets land in lock order.
#[derive(Default)]
struct PortQueue {
    sets: Vec<(Option<i32>, Vec<PortSet>)>,
    /// A request to apply `sets` is on the port's queue.
    flush_queued: bool,
}

/// C `moveToHomeId_` and `moveToHomeAxis_`: a binary event and the one
/// axis the last MOTOR_MOVE_HOME named.
#[derive(Default)]
struct MoveToHomeEvent {
    axis: Mutex<Option<i32>>,
    signalled: std::sync::Condvar,
}

/// C's controller lock, held across a poller pass (asynMotorController.cpp:
/// 644-658) and every driver call, so a port write never lands between the
/// controller poll and the axis polls that read what it read. No blocking
/// request to the controller port may be made under it: the port's thread
/// may be waiting on it.
pub(crate) struct ControllerHeld<'a> {
    _guard: std::sync::MutexGuard<'a, ()>,
}

#[derive(Default)]
struct ControllerPollState {
    poll: Option<ControllerPoll>,
    /// The controller port, known once an axis on it is added.
    port: Option<String>,
    /// C `movingPollPeriod_` and `idlePollPeriod_`, which the poller reads
    /// at the end of each pass and setMovingPollPeriod / setIdlePollPeriod
    /// change at runtime.
    periods: PollPeriods,
}

#[derive(Clone, Copy, Default)]
struct PollPeriods {
    moving: Duration,
    idle: Duration,
}

impl SharedControllerPoll {
    fn state(&self) -> std::sync::MutexGuard<'_, ControllerPollState> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Whether `other` is this controller's.
    pub(crate) fn is(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.state, &other.state)
    }

    /// Whether the poller's thread runs what is queued on its axes.
    pub(crate) fn serving(&self) -> bool {
        self.serving.load(std::sync::atomic::Ordering::SeqCst)
    }

    /// Count a first poll pending on this controller until the guard drops.
    pub(crate) fn first_poll_pending(&self) -> FirstPollPending {
        FirstPollPending::begin(&self.first_polls.0)
    }

    /// The [`FirstPollPending`]s this controller holds.
    pub(crate) fn first_polls_pending(&self) -> usize {
        self.first_polls.0.load(std::sync::atomic::Ordering::SeqCst)
    }

    /// Take the controller's lock.
    pub(crate) fn hold(&self) -> ControllerHeld<'_> {
        ControllerHeld {
            _guard: self.lock.lock().unwrap_or_else(|e| e.into_inner()),
        }
    }

    pub(crate) fn set(&self, poll: ControllerPoll) {
        self.state().poll = Some(poll);
    }

    /// C `asynMotorController::wakeupPoller`: the poller runs a pass now,
    /// whether or not the controller has an axis yet.
    pub(crate) fn wakeup(&self) {
        self.requests.wakeup();
    }

    /// C `asynMotorController::setMovingPollPeriod`, less its wakeupPoller.
    pub(crate) fn set_moving_period(&self, period: Duration) {
        self.state().periods.moving = period;
    }

    /// C `asynMotorController::setIdlePollPeriod`, less its wakeupPoller.
    pub(crate) fn set_idle_period(&self, period: Duration) {
        self.state().periods.idle = period;
    }

    /// The controller port the queued sets go to; the startup pass can run
    /// before any axis names it. This is also C `startPoller` on `port`:
    /// setMovingPollPeriod, setIdlePollPeriod and the port's first-poll
    /// count find this poller by `port`, whoever named it.
    pub(crate) fn set_port(&self, port: &str) {
        let mut state = self.state();
        if state.port.is_some() {
            return;
        }
        state.port = Some(port.to_owned());
        drop(state);
        crate::devices::link_controller_poll(port, self);
        let mut queue = self.queue();
        if !queue.sets.is_empty() {
            self.flush(port, &mut queue);
        }
    }

    fn queue(&self) -> std::sync::MutexGuard<'_, PortQueue> {
        self.queue.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// C's `setXxxParam` / `callParamCallbacks` on the controller port from
    /// off its thread. An axis's status or wakeup goes to the poller at
    /// once; a parameter set joins the queue the port's thread applies, so
    /// nothing here waits on that thread, which may be waiting on the lock.
    pub(crate) fn post_sets(&self, axis: Option<i32>, sets: PortSets) {
        let port = self.state().port.clone();
        let mut queued = Vec::new();
        for set in sets {
            match (&port, crate::controller_port::route_readback(axis, set)) {
                (Some(port), set @ (PortSet::Status { .. } | PortSet::WakeupPoller)) => {
                    apply_axis_set(port, set)
                }
                (_, set) => queued.push(set),
            }
        }
        if queued.is_empty() {
            return;
        }
        let mut queue = self.queue();
        queue.sets.push((axis, queued));
        if let Some(port) = &port {
            self.flush(port, &mut queue);
        }
    }

    /// An axis's own parameter sets from its poll loop, which sets its
    /// readbacks: [`Self::post_sets`] with none routed back to it.
    fn post_own_sets(&self, sets: PortSets) {
        let port = self.state().port.clone();
        let mut queue = self.queue();
        queue.sets.push((None, sets.into_iter().collect()));
        if let Some(port) = &port {
            self.flush(port, &mut queue);
        }
    }

    /// Queue on the port's thread a request that takes the lock and applies
    /// the queued sets, unless one is queued already.
    fn flush(&self, port: &str, queue: &mut PortQueue) {
        if queue.flush_queued {
            return;
        }
        let Some(handle) = crate::devices::controller_port_handle(port) else {
            return;
        };
        let poll = self.clone();
        let call = asyn_rs::request::DriverCall::new(move |driver| {
            let held = poll.hold();
            poll.drain_on_port(&held, driver.base_mut());
        });
        let op = asyn_rs::request::RequestOp::WithDriver(call);
        queue.flush_queued = handle.submit_unanswered(op, AsynUser::default()).is_ok();
    }

    /// Apply on the port's thread, under the lock, what was set off it.
    pub(crate) fn drain_on_port(
        &self,
        _: &ControllerHeld<'_>,
        base: &mut asyn_rs::port::PortDriverBase,
    ) {
        let sets = {
            let mut queue = self.queue();
            queue.flush_queued = false;
            std::mem::take(&mut queue.sets)
        };
        for (axis, sets) in sets {
            crate::controller_port::apply_routed_sets(base, axis, sets);
        }
    }

    /// Run the poll on the controller port's own thread and return its
    /// sets, for the port to apply on its base.
    pub(crate) fn run(&self, _: &ControllerHeld<'_>) -> PortSets {
        let mut state = self.state();
        let _forbid = state.port.clone().map(|p| forbid_blocking(&p));
        state.poll.as_mut().map(|poll| poll()).unwrap_or_default()
    }

    /// Run the poll on the poller, its sets queued for the port.
    fn run_on_poller(&self, _: &ControllerHeld<'_>) {
        let mut state = self.state();
        let forbid = state.port.clone().map(|p| forbid_blocking(&p));
        let Some(poll) = state.poll.as_mut() else {
            return;
        };
        let sets = poll();
        drop(forbid);
        drop(state);
        self.post_sets(None, sets);
    }

    /// C `moveToHomeAxis_ = axis; epicsEventSignal(moveToHomeId_)`; with no
    /// moveToHome thread nothing waits on it.
    pub(crate) fn signal_move_to_home(&self, axis: i32) {
        *self
            .move_to_home
            .axis
            .lock()
            .unwrap_or_else(|e| e.into_inner()) = Some(axis);
        self.move_to_home.signalled.notify_one();
    }

    /// C `asynMotorController::startMoveToHomeThread`
    /// (asynMotorController.cpp:703-710).
    pub(crate) fn start_move_to_home_thread(&self) -> std::io::Result<()> {
        let poll = self.clone();
        std::thread::Builder::new()
            .name("motorMoveToHome".into())
            .spawn(move || {
                loop {
                    poll.move_to_home();
                }
            })
            .map(drop)
    }

    /// One wake of C's `asynMotorMoveToHome` (asynMotorController.cpp:
    /// 723-742): the axis's task is taken under the controller lock and run
    /// without it, as C runs `doMoveToHome`.
    fn move_to_home(&self) {
        let event = &self.move_to_home;
        let mut slot = event.axis.lock().unwrap_or_else(|e| e.into_inner());
        let addr = loop {
            if let Some(addr) = slot.take() {
                break addr;
            }
            slot = event
                .signalled
                .wait(slot)
                .unwrap_or_else(|e| e.into_inner());
        };
        drop(slot);
        let Some(port) = self.state().port.clone() else {
            return;
        };
        let Some(axis) = crate::devices::axis_at(&port, addr) else {
            return;
        };
        let task = {
            let held = self.hold();
            let Some(mut motor) = axis
                .motor()
                .and_then(|motor| lock_axis(motor, Some(&port), &held))
            else {
                return;
            };
            motor.move_to_home_task(axis.referencing_mode_move())
        };
        let trace = MotorTrace::with_user(axis.address().clone());
        let Some(task) = task else {
            trace.print(
                TraceMask::ERROR,
                0,
                format_args!("asynMotorAxis:doMoveToHome: Axis={addr} no implementation\n"),
            );
            return;
        };
        let under_lock = |sets: PortSets| {
            let _held = self.hold();
            self.post_sets(Some(addr), sets);
        };
        if task(&under_lock).is_err() {
            trace.print_self(
                TraceMask::ERROR,
                format_args!(
                    "asynMotorController:asynMotorMoveToHome: move to home failed in asynMotorController::asynMotorMoveToHome. Axis number={addr}\n"
                ),
            );
        }
    }
}

/// A [`PortSet`] on an axis's status or its poller: C's
/// `pAxis->setIntegerParam(motorStatusXxx_)` + `pAxis->callParamCallbacks()`
/// on axis `addr` of port `port`, or `epicsEventSignal(pollEventId_)`.
pub(crate) fn apply_axis_set(port: &str, set: PortSet) {
    match set {
        PortSet::Status { addr, field } => {
            if let Some(axis) = crate::devices::axis_at(port, addr) {
                let write = AxisWrite {
                    fields: vec![field],
                    ..AxisWrite::default()
                };
                axis.post_written(Written::new(write, false));
            }
        }
        PortSet::WakeupPoller => {
            for axis in crate::devices::axes_of(port) {
                axis.wakeup();
            }
        }
        PortSet::Set { .. } | PortSet::Axis { .. } | PortSet::Callbacks(_) => {}
    }
}

/// An axis's lock, during which the thread may make no blocking request to
/// the controller port: the port's own writes take the lock, so a driver
/// hands its steps on the port to the owner through
/// [`AsynMotor::take_port_sets`].
pub(crate) struct AxisLock<'a, M: ?Sized + 'static> {
    motor: std::sync::MutexGuard<'a, M>,
    _forbid: Option<ForbidBlocking>,
}

impl<M: ?Sized> std::ops::Deref for AxisLock<'_, M> {
    type Target = M;
    fn deref(&self) -> &M {
        &self.motor
    }
}

impl<M: ?Sized> std::ops::DerefMut for AxisLock<'_, M> {
    fn deref_mut(&mut self) -> &mut M {
        &mut self.motor
    }
}

/// Lock `motor`, an axis of controller port `port`, under its controller's
/// lock; `None` if poisoned.
pub(crate) fn lock_axis<'a, M: ?Sized>(
    motor: &'a Mutex<M>,
    port: Option<&str>,
    _: &ControllerHeld<'_>,
) -> Option<AxisLock<'a, M>> {
    let forbid = port.map(forbid_blocking);
    Some(AxisLock {
        motor: motor.lock().ok()?,
        _forbid: forbid,
    })
}

mod polled {
    use super::{ControllerHeld, SharedControllerPoll};

    /// Proof the controller poll has run, its lock held until this drops: C
    /// polls an axis only after `pC->poll()`, on a poller pass
    /// (asynMotorController.cpp:652-656) and in `motorUpdateStatus_`
    /// (:217-221). Only [`after`] makes one.
    pub(super) struct Polled<'a>(ControllerHeld<'a>, &'a SharedControllerPoll);

    impl<'a> Polled<'a> {
        pub(super) fn held(&self) -> &ControllerHeld<'a> {
            &self.0
        }

        /// The controller whose lock this holds.
        pub(super) fn controller(&self) -> &'a SharedControllerPoll {
            self.1
        }
    }

    /// Take the controller's lock and run its poll, for the axis polls that
    /// follow it.
    pub(super) fn after(poll: &SharedControllerPoll) -> Polled<'_> {
        let held = poll.hold();
        poll.run_on_poller(&held);
        Polled(held, poll)
    }
}
use polled::Polled;

/// When the poll loop runs a pass.
enum Schedule {
    /// C `asynMotorPoller` (asynMotorController.cpp:615-695): every axis,
    /// at the controller's moving or idle period, fast for a while after a
    /// wakeup.
    Poller {
        forced_fast_polls: u32,
        remaining: u32,
    },
    /// C motordrvCom `motor_task` (motordrvCom.cc:180-262), a scan period
    /// after the last wake while a move is held.
    MotorTask { scan: Duration },
}

/// One axis of the loop and the records bound to it.
pub(crate) struct Axis {
    /// Its own address's, then the controller port address it was added
    /// at later; each address's records hold the status the poller set.
    places: Vec<Place>,
    driver: Driver,
    /// C `statusChanged_`: a set changed the status since the last post, so
    /// the next post goes out even if it equals `last_status`.
    status_changed: bool,
    /// How many of `places`, from the first, have had a post since the axis
    /// took them. The rest are C's asynMotorAxis constructed at the address,
    /// `statusChanged_` raised there alone (asynMotorAxis.cpp:29): the next
    /// `callParamCallbacks` posts them whatever it reads.
    posted: usize,
    /// A model-2 driver's parameter library, shared with its [`MotorAxis`]
    /// for the driver's report.
    ///
    /// [`MotorAxis`]: crate::device_support::MotorAxis
    params: Model2Params,
    /// devMotorSim's `min_vel` / `max_vel` / `acc` (devMotorSim.c:70-72,
    /// 251-259), which the record's speed writes store. 0 until one is: the
    /// private struct is calloc'd.
    speeds: StoredSpeeds,
    /// The io_intr pulses owed for processes the callbacks asked for.
    pulses: Pulses,
    posts: Posts,
    /// The controller port and axis whose parameters mirror the status.
    controller: Option<(String, i32)>,
    /// The controller whose queue the mirror's sets go through.
    controller_poll: SharedControllerPoll,
    /// The status word last set in the controller port's parameters.
    mirrored_word: Option<u32>,
    /// The readback parameters the axis defined, from the sets
    /// [`Self::take_readbacks`] took.
    readbacks: Readbacks,
    /// [`AsynMotor::param_owned_msta_bits`]: bit params the driver owns.
    owned_bits: u32,
    power: Power,
    /// The axis's newest poll found it moving, whoever asked for the poll.
    in_motion: bool,
}

/// C `asynMotorAxis`'s auto-power flags, `wasMovingFlag_`, `disableFlag_`
/// and `lastEndOfMoveTime_`, as one state.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Power {
    Idle,
    /// A move ran or was seen: `wasMovingFlag_`.
    Moving,
    /// The move ended under auto power at this time: `disableFlag_`.
    Ended(Instant),
}

/// Who posts an axis's status to the records bound to it.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Posts {
    /// The poll loop, from its polls and the writes it runs.
    Poller,
    /// The driver's parameter callback, on every call: drvMotorAsyn's
    /// `intCallback` calls devMotorAsyn's `statusCallback`, which processes
    /// the record, whatever changed (devMotorAsyn.c:755-762). The poll loop
    /// posts nothing of its own.
    Callback,
}

/// The axis's driver, and how the loop's pass treats it.
enum Driver {
    /// A model-3 or model-2 driver, polled on every pass of
    /// [`Schedule::Poller`].
    Polled(Arc<Mutex<dyn AsynMotor>>),
    /// A model-1 driver under C motordrvCom `motor_task`: only the held
    /// move (`motor_motion`, with its `no_motion_count`) is queried, on
    /// every wake. An idle axis is never polled.
    Task {
        motor: Arc<Mutex<dyn Model1Motor>>,
        held: Option<Held>,
        /// The driver's [`Model1Motor::no_motion_test`].
        no_motion_test: bool,
        status_delay: StatusDelay,
    },
}

impl Driver {
    /// The driver's address, which identifies the axis.
    fn ptr(&self) -> *const () {
        match self {
            Self::Polled(motor) => Arc::as_ptr(motor).cast(),
            Self::Task { motor, .. } => Arc::as_ptr(motor).cast(),
        }
    }

    fn motor(&self) -> Motor {
        match self {
            Self::Polled(motor) => Motor::Polled(motor.clone()),
            Self::Task { motor, .. } => Motor::Model1(motor.clone()),
        }
    }
}

/// A [`Driver`]'s motor, held across a record pass that posts to its axis.
enum Motor {
    Polled(Arc<Mutex<dyn AsynMotor>>),
    Model1(Arc<Mutex<dyn Model1Motor>>),
}

/// motor_task's `motor_motion`: the held move's `no_motion_count`, the
/// record that sent it by its place, which alone its queries call back
/// (motordrvCom.cc:300-318), and that record's CDIR as the driver last left
/// it.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Held {
    count: u32,
    sender: Option<(usize, RecordId)>,
    cdir: Option<bool>,
}

/// motor_task's `status_delay`, the wake that last sent the axis a command
/// (motordrvCom.h:161), with the task's `stale_data_max_delay`: a status
/// read sooner than that after the command waits out the rest.
#[derive(Debug, Clone, Copy, PartialEq)]
struct StatusDelay {
    /// None until a command is sent: C's calloc'd `status_delay` lies so
    /// far back that the first read never waits.
    sent: Option<Instant>,
    max: Duration,
}

impl StatusDelay {
    fn new(update_delay: Duration) -> Self {
        let quantum = duration_from_secs(thread_sleep_quantum());
        Self {
            sent: None,
            max: stale_data_max_delay(update_delay, quantum),
        }
    }

    /// What is left of the delay at the wake `tick` (motordrvCom.cc:288-300,
    /// :440-447).
    fn remaining(&self, tick: Instant) -> Duration {
        self.sent.map_or(Duration::ZERO, |sent| {
            self.max
                .saturating_sub(tick.saturating_duration_since(sent))
        })
    }
}

/// motor_task's `stale_data_max_delay` (motordrvCom.cc:207-212).
fn stale_data_max_delay(update_delay: Duration, quantum: Duration) -> Duration {
    if update_delay.is_zero() {
        Duration::ZERO
    } else {
        update_delay.max(quantum * 2)
    }
}

/// The record's speed write `command` on an asynMotorController axis: the
/// port's own `writeFloat64`, whose base stores the parameter the next
/// move reads (asynMotorController.cpp:289, :297-300). `Err` is a write the
/// port's queue refused.
fn write_controller_speed(
    port: Option<&PortHandle>,
    trace: &MotorTrace,
    command: &MotorCommand,
) -> AsynResult<()> {
    if let Some(port) = port
        && let Some((function, value @ WriteValue::Float64(_))) = c_write(command)
        && let Err(e) = write_port(port, trace, function, value)
    {
        if e.is_queue_refused() {
            return Err(e);
        }
        dev_motor_asyn_reply(trace, command, function, Some(&e.message_display()));
    }
    Ok(())
}

/// `command` on the speeds an asynMotorController axis moves on: its
/// port's parameters, only those the command runs on. asyn's
/// paramList::getDouble zeroes an unset one before it fails.
fn on_controller_speeds(trace: &MotorTrace, command: &MotorCommand) -> Option<MotorCommand> {
    use crate::controller_port::index;
    let params = crate::devices::controller_params(trace.port())?;
    let (command, addr) = (command.clone(), trace.addr());
    params.read(move |base| {
        command.on_speeds(|speed| {
            let function = match speed {
                Speed::MinVelocity => index::VEL_BASE,
                Speed::Velocity => index::VELOCITY,
                Speed::Acceleration => index::ACCEL,
            };
            base.get_float64_param(function, addr).unwrap_or(0.0)
        })
    })
}

/// A record's move-class command that ran: its `asynCallback`, sent on drop.
///
/// C defect, not copied: a load's comes before the GET_INFO behind it and
/// hands the record the encoder count of the last poll before the load
/// (devMotorAsyn.c:717-726). Here it waits for the end of its batch.
struct MoveDone<'a>(&'a AxisSubscribers, RecordId, &'a MotorCommand);

impl Drop for MoveDone<'_> {
    fn drop(&mut self) {
        self.0.move_done(self.1, self.2);
    }
}

/// [`Axis::speeds_for`]'s verdict on a record command.
enum Speeds {
    /// A speed write the store took; no driver call follows.
    Stored,
    /// A move or stop on the stored speeds.
    Resolved(MotorCommand),
    /// A speed write the port's queue refused.
    Refused(AsynError),
}

/// A `motorPoller` thread [`MotorPollLoop::start`] started; awaiting it
/// waits for the thread to end, and with it the last callback it made.
/// Dropping it leaves the thread running.
pub struct PollerThread(Option<oneshot::Receiver<()>>);

impl std::future::Future for PollerThread {
    type Output = ();

    fn poll(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<()> {
        match &mut self.0 {
            Some(done) => std::pin::Pin::new(done).poll(cx).map(|_| ()),
            None => std::task::Poll::Ready(()),
        }
    }
}

/// A controller's poller whose startup pass has not ended, counted on that
/// controller until this drops: after the pass, or with the poller that
/// never got there. A driver whose own thread polls (omsBaseController's
/// omsPoller) holds one over its first pass.
#[must_use]
pub struct FirstPollPending(Arc<std::sync::atomic::AtomicUsize>);

impl FirstPollPending {
    fn begin(count: &Arc<std::sync::atomic::AtomicUsize>) -> Self {
        count.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        Self(count.clone())
    }
}

impl Drop for FirstPollPending {
    fn drop(&mut self) {
        self.0.fetch_sub(1, std::sync::atomic::Ordering::SeqCst);
    }
}

/// The sum of every live controller's
/// [`crate::builder::ControllerAxes::first_polls_pending`] in this process:
/// for a reader that ran a shell command and cannot name the controllers it
/// started or added to.
pub fn first_polls_pending_in_process() -> usize {
    let every = every_first_polls()
        .lock()
        .unwrap_or_else(|e| e.into_inner());
    every
        .iter()
        .filter_map(std::sync::Weak::upgrade)
        .map(|c| c.load(std::sync::atomic::Ordering::SeqCst))
        .sum()
}

/// C `epicsThreadCreate`'s report of a refused `pthread_create`
/// (osdThread.c:675, `checkStatusOnce`); the WIN32 port prints nothing.
pub(crate) fn thread_create_refused(e: &std::io::Error) {
    #[cfg(unix)]
    if let Some(errno) = e.raw_os_error() {
        // SAFETY: `strerror` returns a NUL-terminated string valid until the
        // next `strerror` call; it is copied out at once.
        let text = unsafe { std::ffi::CStr::from_ptr(libc::strerror(errno)) }.to_string_lossy();
        epics_base_rs::stderr_println!("pthread_create error {text}");
    }
    #[cfg(not(unix))]
    let _ = e;
}

impl Axis {
    /// An axis polled on every pass of a [`Schedule::Poller`] loop, keeping
    /// its model-2 parameters in `params`, the table its `MotorAxis` reads.
    pub(crate) fn polled(
        place: Place,
        motor: Arc<Mutex<dyn AsynMotor>>,
        params: Model2Params,
    ) -> Self {
        // C `status_` from construction: all 0 (asynMotorAxis.cpp:46), then
        // whatever the driver's constructor set. readGenericPointer returns
        // it before any poll (asynMotorController.cpp:505-525); the
        // constructor's callParamCallbacks had no record to call back.
        let mut status = MotorStatus::default();
        if let Ok(mut motor) = motor.lock() {
            for write in motor.take_status_writes() {
                write.apply(&mut status);
                let (reason, value) = model2_param(write);
                params.set(reason, value);
            }
        }
        Self::with_driver(place, Driver::Polled(motor), params, status)
    }

    /// A model-1 axis, whose held move a [`Schedule::MotorTask`] queries.
    pub(crate) fn task(place: Place, motor: Arc<Mutex<dyn Model1Motor>>) -> Self {
        let no_motion_test = motor.lock().map_or(true, |m| m.no_motion_test());
        let (status, update_delay) = {
            let mut motor = motor.lock().unwrap_or_else(|e| e.into_inner());
            (motor.take_init_status(), motor.update_delay())
        };
        let driver = Driver::Task {
            motor,
            held: None,
            no_motion_test,
            status_delay: StatusDelay::new(update_delay),
        };
        let mut axis = Self::with_driver(
            place,
            driver,
            Model2Params::default(),
            MotorStatus::default(),
        );
        axis.store_init_status(status);
        axis
    }

    fn with_driver(
        place: Place,
        driver: Driver,
        params: Model2Params,
        mut status: MotorStatus,
    ) -> Self {
        // A constructor's setDoubleParam defines a readback before any poll
        // (ScriptMotorDriver.cpp:212).
        let mut readbacks = Readbacks::default();
        readbacks.take(&mut status);
        place.records().store(status.clone());
        place.records().set_status(status);
        Self {
            places: vec![place],
            driver,
            status_changed: false,
            posted: 1,
            params,
            speeds: StoredSpeeds::default(),
            pulses: Pulses::new(),
            posts: Posts::Poller,
            controller: None,
            controller_poll: SharedControllerPoll::default(),
            mirrored_word: None,
            readbacks,
            owned_bits: 0,
            power: Power::Idle,
            in_motion: false,
        }
    }

    /// The axis's `delay` parameter when its MOTOR_POWER_AUTO_ONOFF is 1,
    /// read as C's getIntegerParam / getDoubleParam do: 0 when unset.
    fn auto_power(&self, delay: usize) -> Option<Duration> {
        use crate::controller_port::index;
        let (port, addr) = self.controller.as_ref()?;
        let addr = *addr;
        let secs = crate::devices::controller_params(port)?.read(move |base| {
            let on = base.get_int32_param(index::POWER_AUTO_ONOFF, addr);
            (on.unwrap_or(0) == 1).then(|| base.get_float64_param(delay, addr).unwrap_or(0.0))
        })??;
        Some(Duration::try_from_secs_f64(secs).unwrap_or_default())
    }

    /// One axis of C `asynMotorPoller`'s pass (asynMotorController.cpp:
    /// 652-683): the poll, then an ended move under auto power powers the
    /// axis off once MOTOR_POWER_OFF_DELAY has passed.
    fn poller_poll(&mut self, polled: &Polled, off_delay: Option<Duration>) -> bool {
        let moving = self.poll_and_notify(false, polled);
        self.power = match self.power {
            _ if moving => Power::Moving,
            Power::Moving if off_delay.is_some() => Power::Ended(Instant::now()),
            power => power,
        };
        if let (Power::Ended(at), Some(delay)) = (self.power, off_delay)
            && !moving
            && at.elapsed() >= delay
        {
            if let Driver::Polled(motor) = &self.driver
                && let Some(mut motor) = lock_axis(motor, self.own_port(), polled.held())
            {
                let _ = motor.set_closed_loop(&AsynUser::new(0), false);
            }
            self.power = Power::Idle;
        }
        moving
    }

    /// Leave posting the axis to the driver's parameter callback: a
    /// drvMotorAsyn port opened it.
    pub(crate) fn post_by_callback(&mut self) {
        self.posts = Posts::Callback;
    }

    /// The status the poller last set, what its polls write into. An
    /// autonomous poll posts only a status that differs from it, but for what
    /// [`Self::notify`] says.
    fn last_status(&self) -> MotorStatus {
        let mut status = self.places[0].records().status();
        // A poll's sets are its own.
        status.readbacks.take_sets();
        status
    }

    /// The controller port this axis mirrors its status to.
    fn own_port(&self) -> Option<&str> {
        self.controller.as_ref().map(|(port, _)| port.as_str())
    }

    /// C `asynMotorAxis`'s constructor raises `statusChanged_`
    /// (asynMotorAxis.cpp:29) and a driver constructor ending in
    /// `callParamCallbacks` lowers it again.
    pub(crate) fn construct_asyn_motor_axis(&mut self) {
        let Driver::Polled(motor) = &self.driver else {
            return;
        };
        let posted = motor
            .lock()
            .is_ok_and(|motor| motor.constructor_calls_param_callbacks());
        self.posted = if posted { self.places.len() } else { 0 };
    }

    /// Mirror each status into axis `addr` of controller port `port`, whose
    /// lock and queue are `poll`'s.
    pub(crate) fn mirror_to(&mut self, port: &str, addr: i32, poll: SharedControllerPoll) {
        self.controller = Some((port.to_owned(), addr));
        poll.set_port(port);
        self.controller_poll = poll;
        self.mirrored_word = None;
        if let Driver::Polled(motor) = &self.driver
            && let Ok(motor) = motor.lock()
        {
            self.owned_bits = motor.param_owned_msta_bits();
        }
        // What the constructor set, which the port's parameters hold before
        // the first poll: its status, and each readback it or a poll before
        // this defined.
        self.readbacks.unset_defined();
        let status = self.last_status();
        self.hold(&status);
    }

    /// Take `place` as well: its queue, and its records' cache from now on;
    /// the next status is posted there whatever it is.
    fn take(&mut self, place: Place) {
        place.records().store(self.last_status());
        place.records().set_status(self.last_status());
        self.places.push(place);
    }

    /// Send the owed pulses a queue has room for, under the controller's
    /// lock as C's statusCallback processes the record under it
    /// (devMotorAsyn.c:756-764); the rest stay owed.
    fn offer_pulses(&mut self) {
        let mut owed = std::mem::take(&mut self.pulses).into_iter();
        for io_intr in owed.by_ref() {
            if let Err(epics_base_rs::runtime::sync::mpsc::error::TrySendError::Full(())) =
                io_intr.try_send(())
            {
                self.pulses.push(io_intr);
                break;
            }
        }
        self.pulses.extend(owed);
    }

    /// Send the owed pulses, waiting on a full queue as C's callback waits
    /// in `dbProcess`.
    async fn send_pulses(&mut self) {
        for io_intr in std::mem::take(&mut self.pulses) {
            let _ = io_intr.send(()).await;
        }
    }

    /// Post what the queue holds for the axis beside the commands, which
    /// wait their turn: what controller-port writes set on it, the driver's
    /// callbacks and its thread's reports. Run before the axis's own next
    /// post, a poll's or a command's: each write and report queued it inside
    /// its own lock region, where C posts it before it unlocks
    /// (asynMotorController.cpp:243, :417), so none is posted after something
    /// newer.
    fn take_posts(&mut self, held: &ControllerHeld<'_>) {
        for place in &self.places {
            place.take_in_commands();
        }
        while let Some(post) = self.next_post(held) {
            match post {
                Post::Written(written) => self.take_written(written),
                Post::Callback(status) => self.take_callback(status),
                Post::Report(status) => self.take_report(status),
            }
        }
    }

    fn next_post(&self, held: &ControllerHeld<'_>) -> Option<Post> {
        let requests = &self.places.first()?.0.requests;
        requests.take_post(&self.places, held)
    }

    /// Post what a controller-port write set on the axis.
    fn take_written(&mut self, Written { write, powered }: Written) {
        if powered {
            self.power = Power::Moving;
        }
        self.post_writes(write, None);
    }

    /// Post the status the driver's own callback carries, its poll's.
    fn take_callback(&mut self, mut status: MotorStatus) {
        self.take_readbacks(&mut status);
        self.post(status);
    }

    /// Post what the driver's own thread read, if it changed the status.
    fn take_report(&mut self, mut status: MotorStatus) {
        self.take_readbacks(&mut status);
        self.notify(status, false);
    }

    /// Run a record's commands, posting each write's status change; a
    /// finished move then processes the record (C `asynCallback`), and a
    /// move wakes the poller (asynMotorController.cpp:303, :320, :336,
    /// :355). The axis's lock is held only across each driver call: a port
    /// call made under it would wait on a port thread waiting on the lock.
    /// `tick` is the wake that runs it, a model-1 message's send time.
    fn execute(
        &mut self,
        place: usize,
        batch: &CommandBatch,
        controller_poll: &SharedControllerPoll,
        tick: Instant,
    ) {
        // VELOCITY, MOTION and IMMEDIATE messages set `status_delay`;
        // MOVE_TERM and INFO do not (motordrvCom.cc:421, :438, :488).
        if let Driver::Task { status_delay, .. } = &mut self.driver
            && message_type(&batch.commands).is_some_and(MessageType::sets_status_delay)
        {
            status_delay.sent = Some(tick);
        }
        let motor = self.driver.motor();
        let records = self.places[place].records().clone();
        let queue = if batch.trace.is_model2() {
            crate::devices::drv_motor_asyn_port_handle(batch.trace.port())
        } else if batch.trace.is_controller() && batch.record.is_some() {
            crate::devices::controller_port_handle(batch.trace.port())
        } else {
            None
        };
        let port = PortCtx::of(&batch.trace);
        let sender = batch.record.map(|record| (place, record));
        let mut cdir = None;
        let mut load = None;
        for (at, command) in batch.commands.iter().enumerate() {
            if let MotorCommand::MoveDirection { forward } = *command {
                cdir = Some(forward);
                continue;
            }
            // devMotorSim's GET_INFO only sets needUpdate (devMotorSim.c
            // build_trans): no driver call.
            if let (MotorCommand::Poll, Some(record)) = (command, batch.record)
                && batch.trace.is_motor_interface()
            {
                self.pulses.extend(records.get_info(record));
                continue;
            }
            // C asks at `queueRequest`, and lets the axis's requests wait in
            // the port's queue once it took them (asynManager.c:877). This
            // thread serves every axis, so the whole rest is refused: a move
            // must not run without the speeds before it.
            if batch.record.is_some()
                && let Some(Err(e)) = queue.as_ref().map(|q| q.check_enabled(batch.trace.addr()))
            {
                return refuse_queued(&records, batch, at, &e, load);
            }
            if batch.record.is_some() {
                async_callback_flow(&batch.trace, command);
            }
            if let (Some(drv), true, Motor::Polled(motor)) =
                (&queue, batch.trace.is_model2(), &motor)
                && let Some(write) = drv_motor_asyn_write(command)
            {
                // The port's write takes the axis lock itself.
                let result = write_port(drv, &batch.trace, write.0, write.1);
                if let Err(e) = &result
                    && e.is_queue_refused()
                {
                    return refuse_queued(&records, batch, at, e, load);
                }
                let Ok(mut locked) = motor.lock() else {
                    return;
                };
                let axis_write =
                    drvset_axis_write(&mut *locked, command, Some(write), result.is_ok());
                drop(locked);
                let held = controller_poll.hold();
                self.take_posts(&held);
                self.post_writes(axis_write, sender);
                drop(held);
                let failure = result.err().map(|e| e.message_display().to_string());
                dev_motor_asyn_reply(
                    &batch.trace,
                    command,
                    write.0,
                    failure.as_ref().map(|e| e as &dyn std::fmt::Display),
                );
                if command.is_move()
                    && let Some(record) = batch.record
                {
                    let done = MoveDone(&records, record, &batch.commands[at]);
                    if matches!(command, MotorCommand::SetPosition { .. }) {
                        load = Some(done);
                    }
                }
                continue;
            }
            let stored;
            // The port route already moves on the port's own parameters.
            let command = match batch
                .record
                .and_then(|_| self.speeds_for(queue.as_ref(), &batch.trace, command))
            {
                Some(Speeds::Stored) => continue,
                Some(Speeds::Refused(e)) => return refuse_queued(&records, batch, at, &e, load),
                Some(Speeds::Resolved(c)) => {
                    stored = c;
                    &stored
                }
                None => command,
            };
            // C writeFloat64 powers the axis on before a move or home and
            // waits out the delay under the lock (asynMotorController.cpp:
            // 291-295, :308-312, :325-329, :342-346).
            let on_delay = (command.is_move()
                && !matches!(command, MotorCommand::SetPosition { .. }))
            .then(|| self.auto_power(crate::controller_port::index::POWER_ON_DELAY))
            .flatten();
            if on_delay.is_some() {
                self.power = Power::Moving;
            }
            if matches!(command, MotorCommand::Poll) {
                self.await_fresh_status(tick);
            }
            let trace = &batch.trace;
            let axis = Place(self.places[0].0.clone());
            let mut poisoned = false;
            execute_command(
                trace,
                command,
                &port,
                controller_poll,
                |held, c, quiet| {
                    let own = trace.is_controller().then(|| trace.port());
                    if matches!(command, MotorCommand::Poll) {
                        controller_poll.run_on_poller(held);
                    }
                    let driven = match &motor {
                        Motor::Polled(motor) => lock_axis(motor, own, held).map(|mut motor| {
                            if let Some(delay) = on_delay {
                                let _ = motor.set_closed_loop(&AsynUser::new(0), true);
                                std::thread::sleep(delay);
                            }
                            drive(&mut *motor, trace, command, c, quiet, || axis.status(held))
                        }),
                        Motor::Model1(motor) => lock_axis(motor, own, held).map(|mut motor| {
                            drive_model1(&mut *motor, command, || axis.status(held))
                        }),
                    };
                    poisoned = driven.is_none();
                    driven
                },
                &mut |held, write| {
                    self.take_posts(held);
                    if let (MotorCommand::SetPosition { .. }, Some(record)) =
                        (command, batch.record)
                    {
                        records.load_ran(record);
                    }
                    self.post_writes(write, sender);
                },
            );
            if poisoned {
                return;
            }
            if !command.is_move() {
                continue;
            }
            if let Some(record) = batch.record {
                let done = MoveDone(&records, record, &batch.commands[at]);
                if matches!(command, MotorCommand::SetPosition { .. }) {
                    load = Some(done);
                }
            }
            if !matches!(command, MotorCommand::SetPosition { .. }) {
                match &mut self.driver {
                    // drvMotorSim's motorProcTask keeps its period: nothing
                    // wakes it (drvMotorSim.c:660-690). A drvMotorAsyn port
                    // wakes its poller itself.
                    Driver::Polled(_) if batch.trace.is_controller() => controller_poll.wakeup(),
                    Driver::Polled(_) => {}
                    // A MOTION or VELOCITY message replaces the held move
                    // and clears its count (motordrvCom.cc:415-437).
                    Driver::Task { held, .. } => {
                        let replaced = held
                            .and_then(|held| held.sender)
                            .filter(|&mover| Some(mover) != sender);
                        *held = Some(Held {
                            count: 0,
                            sender,
                            cdir,
                        });
                        // C defect, not copied: motordrvCom.cc:403-418 frees
                        // another record's held move with no callback, which
                        // leaves that record's DMOV 0 for good.
                        if let Some((at, record)) = replaced {
                            // The loop's own word, whatever its last poll left.
                            let mut done = self.last_status();
                            (done.done, done.readbacks.bailed) = (true, false);
                            let pulses = self.places[at].records().post_to(record, done);
                            self.pulses.extend(pulses);
                        }
                    }
                }
            }
        }
    }

    /// What the axis's speed store makes of a record's `command`: a speed
    /// write is stored, and a move or stop runs on the stored speeds, as
    /// asynMotorController and devMotorSim read them
    /// (asynMotorController.cpp:208, :297-350; devMotorSim.c:251-296). A
    /// model-2 axis's are its port's. A model-1 driver keeps none: each
    /// SET_* reaches it in the record's order, as C's `build_trans` appends
    /// each to the message.
    fn speeds_for(
        &mut self,
        port: Option<&PortHandle>,
        trace: &MotorTrace,
        command: &MotorCommand,
    ) -> Option<Speeds> {
        if trace.is_controller() {
            if command.is_speed_write() {
                return Some(match write_controller_speed(port, trace, command) {
                    Ok(()) => Speeds::Stored,
                    Err(e) => Speeds::Refused(e),
                });
            }
            if !command.runs_on_speeds() {
                return None;
            }
            return on_controller_speeds(trace, command).map(Speeds::Resolved);
        }
        if !trace.is_motor_interface() {
            return None;
        }
        if command.store_speed(&mut self.speeds) {
            return None;
        }
        command
            .runs_on_speeds()
            .then(|| Speeds::Resolved(command.on_speeds(|speed| self.speeds.get(speed))))
    }

    /// C `asynMotorAxis::callParamCallbacks` after a write (asynMotorAxis.cpp:
    /// 316-322): `write.fields` land on the last posted status, which is
    /// posted only if one of them changed it or a poll left `statusChanged_`
    /// raised. A devMotorSim axis's parameter posts the status when it
    /// changed the parameter: paramLib flags only a new type or value
    /// (paramLib.c:112-118, 141-147), and `callCallback` calls back only
    /// then (:252-275). A drvMotorAsyn axis's driver posts its own
    /// ([`Posts::Callback`]). motor_task calls a record back for its INFO
    /// alone (motordrvCom.cc:396-471). `sender` is the record whose command
    /// it was.
    fn post_writes(&mut self, write: AxisWrite, sender: Option<(usize, RecordId)>) {
        let param_changed = write
            .params
            .into_iter()
            .fold(false, |changed, (reason, value)| {
                self.params.set(reason, value) | changed
            });
        if let Some(polled) = write.polled {
            self.publish_info(polled, sender);
            return;
        }
        if matches!(self.driver, Driver::Task { .. }) {
            return;
        }
        let mut status = self.last_status();
        // A later set putting it back does not lower statusChanged_, nor
        // does a write that sets nothing lower one a poll left raised.
        let mut changed = self.status_changed || param_changed;
        for field in write.fields {
            let before = status.clone();
            field.apply(&mut status);
            changed |= status != before;
        }
        self.take_readbacks(&mut status);
        if changed {
            self.publish(status);
            return;
        }
        self.post_unposted(status);
    }

    /// The poll loop's own post of `status`, which an axis its driver's
    /// callback posts never makes.
    fn publish(&mut self, status: MotorStatus) {
        if self.posts == Posts::Poller {
            self.post(status);
        } else {
            // Its readbacks are set all the same.
            self.set_readbacks();
        }
    }

    /// [`Self::publish`] as motor_task calls back: to `sender` alone, the
    /// record whose message it answers (motordrvCom.cc:300-318, :467-471).
    /// With no sender, or on any other axis, every record is called back.
    fn publish_to(&mut self, sender: Option<(usize, RecordId)>, status: MotorStatus) {
        let (Driver::Task { .. }, Some((place, record))) = (&self.driver, sender) else {
            return self.publish(status);
        };
        self.hold(&status);
        self.status_changed = false;
        let pulses = self.places[place].records().post_to(record, status);
        self.pulses.extend(pulses);
    }

    /// Post `status` to every bound record's `statusCallback` under a new
    /// sequence number.
    fn post(&mut self, status: MotorStatus) {
        self.post_from(0, status);
    }

    /// C `asynMotorAxis::callParamCallbacks` with `statusChanged_` lowered:
    /// `status` is posted only to the places not posted since taken.
    fn post_unposted(&mut self, status: MotorStatus) {
        if self.posts == Posts::Poller && self.posted < self.places.len() {
            self.post_from(self.posted, status);
        } else {
            self.call_param_callbacks();
        }
    }

    /// [`Self::post`] to the records of `places[from..]`.
    fn post_from(&mut self, from: usize, status: MotorStatus) {
        self.hold(&status);
        self.status_changed = false;
        for place in &self.places[from..] {
            let pulses = place.records().post(status.clone());
            self.pulses.extend(pulses);
        }
        self.posted = self.places.len();
    }

    /// Make `status` the axis's: C `asynMotorAxis::setIntegerParam` of its
    /// status bits on the controller port's axis address, then
    /// `callParamCallbacks` (asynMotorAxis.cpp:250-322). Its readbacks are
    /// [`Self::take_readbacks`]'. MOTOR_STATUS is the whole word on every
    /// set: C writes it as 0 when a non-status integer is set (`status`
    /// stays 0 at :253, :267), a bug.
    fn hold(&mut self, status: &MotorStatus) {
        self.stage(status);
        self.call_param_callbacks();
    }

    /// [`Self::hold`]'s sets without its `callParamCallbacks`, as a C poll
    /// leaves them when it returns early.
    fn stage(&mut self, status: &MotorStatus) {
        for place in &self.places {
            place.records().set_status(status.clone());
        }
        if self.controller.is_none() {
            return;
        }
        use crate::controller_port::index;
        use asyn_rs::param::ParamValue;
        let word = crate::flags::MstaFlags::from_status(status).bits();
        // C sets a MOTOR_STATUS_* bit only when a driver calls
        // setIntegerParam on it. The word here is the driver's whole status,
        // so only a bit that changed is one it set to something new; any
        // other keeps what was set last, such as pmac's COMMS_ERROR. A bit
        // the driver sets on its params itself is never mirrored.
        let changed = self.mirrored_word.map_or(!0, |last| last ^ word) & !self.owned_bits;
        self.mirrored_word = Some(word);
        let Some((addr, mut sets)) = self.param_sets(1 + changed.count_ones() as usize) else {
            return;
        };
        sets.set(addr, index::STATUS, ParamValue::Int32(word as i32));
        for bit in (0..15).filter(|bit| changed >> bit & 1 != 0) {
            let value = ((word >> bit) & 1) as i32;
            sets.set(
                addr,
                index::STATUS_DIRECTION + bit,
                ParamValue::Int32(value),
            );
        }
        self.controller_poll.post_own_sets(sets);
    }

    /// C `setXxxParam` on the axis: the readbacks taken since the last,
    /// with room for `more`, which a read sees at once and the next
    /// [`Self::call_param_callbacks`] posts. `None` with no controller port,
    /// which drops them.
    fn param_sets(&mut self, more: usize) -> Option<(i32, PortSets)> {
        let mut sets = PortSets::with_capacity(self.readbacks.unset() + more);
        let readbacks = self.readbacks.take_unset();
        let (_, addr) = self.controller.as_ref()?;
        for (reason, value) in readbacks {
            sets.set(*addr, reason, value);
        }
        Some((*addr, sets))
    }

    /// Set the readbacks taken since the last, as C's setDoubleParam sets
    /// each at once.
    fn set_readbacks(&mut self) {
        if let Some((_, sets)) = self.param_sets(0)
            && !sets.is_empty()
        {
            self.controller_poll.post_own_sets(sets);
        }
    }

    /// C's `callParamCallbacks` on the axis with no status to set: posts
    /// whatever was set on it since the last one, such as a
    /// [`WriteHook`](crate::controller_port::WriteHook)'s sets.
    fn call_param_callbacks(&mut self) {
        let Some((addr, mut sets)) = self.param_sets(1) else {
            return;
        };
        sets.call_param_callbacks(addr);
        self.controller_poll.post_own_sets(sets);
    }

    /// Take the readbacks the driver set on `status`, which the next
    /// [`Self::param_sets`] sets: C's `setDoubleParam` defines and updates
    /// MOTOR_POSITION, MOTOR_ENCODER_POSITION and MOTOR_ACT_VELOCITY, and
    /// only it, on every path a status takes into the axis.
    fn take_readbacks(&mut self, status: &mut MotorStatus) {
        self.readbacks.take(status);
    }

    /// The status a failed poll leaves in the parameter library: what it
    /// wrote with the bits `failure` raises set. Whether it posts is
    /// [`Self::poll_and_notify`]'s change gate, so a failure raising no new
    /// bit posts only on a forced poll, as C's `motorUpdateStatus_` path
    /// forces `statusChanged_` (asynMotorController.cpp:217-221) while the
    /// background poller ignores the poll status (:658).
    fn failed_poll_status(&mut self, failed: FailedPoll) -> MotorStatus {
        // The bits are the driver's own sets after what it wrote, so C's
        // status_ changes only if the two together differ from the last.
        let mut left = failed.status();
        self.take_readbacks(&mut left);
        left.readbacks.bailed = !failed.bits.raises();
        let last = self.last_status();
        if last != left {
            self.stage(&left);
            self.status_changed |= changes_status(&last, &left);
        }
        // What it set before bailing, which C's setDoubleParam set at once.
        self.set_readbacks();
        left
    }

    /// The status the driver's `motor_init` read with `set_status`
    /// ([`Model1Motor::take_init_status`]), before any record initialises,
    /// so init reads it. No record is bound yet, so it only fills the cache.
    fn store_init_status(&mut self, status: MotorStatus) {
        if status.moving {
            self.power = Power::Moving;
        }
        let mut status = status;
        self.take_readbacks(&mut status);
        self.hold(&status);
        for place in &self.places {
            place.records().store(status.clone());
        }
    }

    fn poll_result(&mut self, polled_by: &Polled) -> Result<MotorStatus, FailedPoll> {
        let user = AsynUser::new(0);
        // An `Err` is the C driver poll bailing to its error label, which
        // raises what `poll_failure` names. A poisoned driver mutex has no C
        // counterpart; it raises both bits. A forced poll still posts either
        // way, so a `STUP=BUSY` refresh cannot latch (record/status_update.rs
        // :48-58). C's poller ignores the poll status
        // (asynMotorController.cpp:658), so a failure prints nothing.
        let last = self.places[0].status(polled_by.held());
        let polled = match &self.driver {
            Driver::Polled(motor) => {
                let Some(mut motor) = lock_axis(motor, self.own_port(), polled_by.held()) else {
                    return Err(FailedPoll::poisoned(last));
                };
                let polled = poll_driver(&mut *motor, &user, last);
                let port_sets = motor.take_port_sets();
                // A model-2 driver's update sets its paramLib
                // (drvMotorSim.c:646-653); the poll's status posts them.
                for write in motor.take_status_writes() {
                    let (reason, value) = model2_param(write);
                    self.params.set(reason, value);
                }
                drop(motor);
                if let Some((_, addr)) = &self.controller {
                    polled_by.controller().post_sets(Some(*addr), port_sets);
                }
                polled
            }
            Driver::Task { motor, .. } => match lock_axis(motor, None, polled_by.held()) {
                Some(mut motor) => poll_model1(&mut *motor, &user, last),
                None => Err(FailedPoll::poisoned(last)),
            },
        };
        self.take_posts(polled_by.held());
        polled
    }

    /// C motordrvCom `query_axis` (motordrvCom.cc:270-347) on the held
    /// move: the driver's status is called back while the position moves,
    /// at a limit in the direction of travel, on done and on a problem,
    /// and the last three end the move with RA_DONE set. Every pass is
    /// called back unless the driver returned early (`set_status`'s RETRY,
    /// [`PollFailure::NONE`]) or the position sat still under the driver's
    /// [`Model1Motor::no_motion_test`]. Returns the move
    /// the axis holds after the pass.
    fn query_held(
        &mut self,
        motor: &Mutex<dyn Model1Motor>,
        mut held: Held,
        polled: &Polled,
    ) -> Option<Held> {
        let status = match self.poll_in_motion(motor, &mut held, polled) {
            Ok(mut status) => {
                self.take_readbacks(&mut status);
                status
            }
            Err(failed) if !failed.bits.raises() => {
                self.failed_poll_status(failed);
                return Some(held);
            }
            Err(failed) => self.failed_poll_status(failed),
        };
        let tested = matches!(
            self.driver,
            Driver::Task {
                no_motion_test: true,
                ..
            }
        );
        let still = tested && self.last_status().position() == status.position();
        held.count = if still { held.count + 1 } else { 0 };
        let ls_active = if status.direction {
            status.high_limit
        } else {
            status.low_limit
        };
        if ls_active || status.done || status.problem {
            self.publish_to(
                held.sender,
                MotorStatus {
                    done: true,
                    ..status
                },
            );
            return None;
        }
        if held.count == 0 {
            self.publish_to(held.sender, status);
        }
        Some(held)
    }

    /// The held move's driver poll, handing the driver its record's CDIR; a
    /// CDIR the driver changed is written into the record before the pass
    /// calls it back, as C's `set_status` writes `mr->cdir`.
    fn poll_in_motion(
        &mut self,
        motor: &Mutex<dyn Model1Motor>,
        held: &mut Held,
        polled: &Polled,
    ) -> Result<MotorStatus, FailedPoll> {
        let (Some((place, record)), Some(cdir)) = (held.sender, &mut held.cdir) else {
            return self.poll_result(polled);
        };
        let before = *cdir;
        let mut status = self.places[0].status(polled.held());
        let result = match lock_axis(motor, None, polled.held()) {
            Some(mut motor) => match motor.poll_in_motion(&AsynUser::new(0), cdir, &mut status) {
                Ok(()) => Ok(status),
                Err(_) => Err(FailedPoll::of(motor.poll_failure(), status)),
            },
            None => Err(FailedPoll::poisoned(status)),
        };
        if *cdir != before {
            self.places[place].records().set_driver_cdir(record, *cdir);
        }
        self.take_posts(polled.held());
        result
    }

    /// A model-1 INFO's wait before it reads the status: what is left of
    /// the update delay since the axis's last command, from the wake at
    /// `tick` (motordrvCom.cc:440-447).
    fn await_fresh_status(&self, tick: Instant) {
        if let Driver::Task { status_delay, .. } = &self.driver {
            std::thread::sleep(status_delay.remaining(tick));
        }
    }

    /// A GET_INFO's post, made even for an unchanged status: C
    /// motorUpdateStatus_ forces statusChanged_ (asynMotorController.cpp:
    /// 217-222). motor_task's INFO reports RA_DONE as whether no move is
    /// held, whatever the driver read (motordrvCom.cc:470-481), to the
    /// record that asked.
    fn publish_info(
        &mut self,
        polled: Result<MotorStatus, FailedPoll>,
        sender: Option<(usize, RecordId)>,
    ) {
        let mut status = match polled {
            Ok(mut status) => {
                self.take_readbacks(&mut status);
                status
            }
            Err(failure) => self.failed_poll_status(failure),
        };
        self.in_motion = status.moving;
        if let Driver::Task { held, .. } = &self.driver {
            status.done = held.is_none();
        }
        self.publish_to(sender, status);
    }

    /// One wake of `motor_task` at `tick`, before it processes the
    /// messages: query the held move, if any (motordrvCom.cc:244-254). One
    /// whose last command is newer than the update delay is left for later;
    /// returns what is left of its delay (:288-300).
    fn query_task(&mut self, polled: &Polled, tick: Instant) -> Duration {
        let Driver::Task {
            ref motor,
            held: Some(held),
            status_delay,
            ..
        } = self.driver
        else {
            return Duration::ZERO;
        };
        let remaining = status_delay.remaining(tick);
        if !remaining.is_zero() {
            return remaining;
        }
        let motor = motor.clone();
        let next = self.query_held(&motor, held, polled);
        if let Driver::Task { held, .. } = &mut self.driver {
            *held = next;
        }
        Duration::ZERO
    }

    /// Poll and post; returns whether the axis is moving. On a failed poll
    /// that is the `moving` the driver left: the last known one when it
    /// bails early, as C's `pAxis->poll(&moving)` leaves `*moving`, or the
    /// one it wrote past the failure (phytronAxisMotor.cpp:1868-1869).
    ///
    /// `force` distinguishes the two C poll paths. A forced poll (the analogue
    /// of C `motorUpdateStatus_` forcing `statusChanged_=1`, asynMotorController
    /// .cpp:217-222) always bumps the sequence and calls the records back, so the
    /// record re-processes even on a stationary axis. An autonomous (timed) poll passes
    /// `force=false` and notifies only when the polled status differs from the
    /// last one delivered — the analogue of C's `statusChanged_` gate, so a
    /// settled, unchanging axis does not re-post DIFF/RDIF every idle period.
    fn poll_and_notify(&mut self, force: bool, polled: &Polled) -> bool {
        let mut quiet = false;
        let status = match self.poll_result(polled) {
            Ok(mut status) => {
                self.take_readbacks(&mut status);
                status
            }
            Err(failed) => {
                // A driver returning before callParamCallbacks posts nothing,
                // whatever it left set, and C's poller adds none
                // (asynMotorController.cpp:658).
                quiet = !failed.bits.raises() && !force;
                self.failed_poll_status(failed)
            }
        };
        self.in_motion = status.moving;
        if !quiet {
            self.notify(status, force);
        }
        self.in_motion
    }

    /// C `asynMotorAxis::callParamCallbacks` with `status` set: posted to
    /// the records when `force`d or when it changed the last one, or is the
    /// first one after a failed poll's that raised nothing: a record does not
    /// take the end of a motion from that.
    fn notify(&mut self, status: MotorStatus, force: bool) {
        let last = self.last_status();
        let force = force || last.readbacks.bailed;
        if !force && !self.status_changed && !changes_status(&last, &status) {
            // Autonomous idle poll, status unchanged → no record pass (C posts
            // nothing when statusChanged_ stays 0). A *repeated* comms failure
            // lands here too, and correctly so: the COMM_ERR flag is already
            // set, no parameter changed, so C's `statusChanged_` stays 0 and
            // `asynMotorAxis::callParamCallbacks` posts nothing
            // (asynMotorAxis.cpp:316-322). The first failure — the one that
            // flips the flag — always differs from the last status and posts.
            // Its pC_->callParamCallbacks still posts what was set meanwhile,
            // and a place taken since the last post has the status.
            if last.moving != status.moving {
                // The pace alone, for the next poll to start from.
                self.stage(&status);
            }
            self.post_unposted(status);
            return;
        }
        self.publish(status);
    }

    /// Where the axis falls in the controller's address order; an axis of
    /// no port polls after those of one, in the order added.
    fn order(&self) -> (bool, i32) {
        match &self.controller {
            Some((_, addr)) => (false, *addr),
            None => (true, 0),
        }
    }

    fn holds_move(&self) -> bool {
        matches!(self.driver, Driver::Task { held: Some(_), .. })
    }
}

impl MotorPollLoop {
    pub fn new(
        inbox: PollerInbox,
        motor: Arc<Mutex<dyn AsynMotor>>,
        subscribers: AxisSubscribers,
        moving_poll_interval: Duration,
        idle_poll_interval: Duration,
        forced_fast_polls: u32,
    ) -> Self {
        let controller_poll = SharedControllerPoll::default();
        let PollerInbox { poll, commands } = inbox;
        let place = Place::with_inlet(&controller_poll, poll, Some(commands), subscribers);
        Self::controller(
            vec![Axis::polled(place, motor, Model2Params::default())],
            None,
            moving_poll_interval,
            idle_poll_interval,
            forced_fast_polls,
            controller_poll,
        )
    }

    /// One poller over a controller's `axes`, polled in index order after
    /// `controller_poll`.
    pub(crate) fn controller(
        axes: Vec<Axis>,
        joining: Option<mpsc::UnboundedReceiver<Joining>>,
        moving_poll_interval: Duration,
        idle_poll_interval: Duration,
        forced_fast_polls: u32,
        controller_poll: SharedControllerPoll,
    ) -> Self {
        controller_poll.state().periods = PollPeriods {
            moving: moving_poll_interval,
            idle: idle_poll_interval,
        };
        let schedule = Schedule::Poller {
            forced_fast_polls,
            remaining: 0,
        };
        Self::assembled(axes, joining, schedule, controller_poll)
    }

    /// A model-1 driver's task over its `axes`, scanning the held moves
    /// every `scan`. C motor_task has no startup pass: each axis's status is
    /// the one its `motor_init` read ([`Axis::task`]). `poll` is the one the
    /// axes' places were made of.
    pub(crate) fn motor_task(axes: Vec<Axis>, scan: Duration, poll: SharedControllerPoll) -> Self {
        Self::assembled(axes, None, Schedule::MotorTask { scan }, poll)
    }

    /// The loop over `axes` in address order. A poller's startup pass runs
    /// on its own thread ([`Self::serve`]), as C's does.
    fn assembled(
        mut axes: Vec<Axis>,
        joining: Option<mpsc::UnboundedReceiver<Joining>>,
        schedule: Schedule,
        controller_poll: SharedControllerPoll,
    ) -> Self {
        axes.sort_by_key(Axis::order);
        Self {
            axes,
            joining,
            schedule,
            requests: Served(controller_poll.requests.clone()),
            controller_poll,
        }
    }

    /// An add to the running controller: its new axis is polled under the
    /// controller lock before the add returns; whether it moves. C's poller
    /// polls it at once only if it was already waiting on the `pC->lock()`
    /// the CreateAxis holds (smarActMCSMotorDriver.cpp:816-819); one that
    /// ran first leaves it unpolled an idle period, and init_controller
    /// writes an autosaved DVAL over position 0 (devMotorAsyn.c:175-176).
    fn join(&mut self, Joining { join, joined }: Joining) {
        if let Some(at) = join.place(&mut self.axes) {
            let polled = polled::after(&self.controller_poll);
            let axis = &mut self.axes[at];
            axis.poller_poll(&polled, None);
            axis.offer_pulses();
        }
        let _ = joined.send(());
    }

    /// The axes added before a pass took the controller lock, C's in its
    /// list when it walks it (asynMotorController.cpp:648-658); each add
    /// returns once the pass has polled its axis.
    fn join_from(
        joining: &mut Option<mpsc::UnboundedReceiver<Joining>>,
        axes: &mut Vec<Axis>,
    ) -> Vec<std::sync::mpsc::SyncSender<()>> {
        let mut confirms = Vec::new();
        while let Some(Joining { join, joined }) =
            joining.as_mut().and_then(|rx| rx.try_recv().ok())
        {
            join.place(axes);
            confirms.push(joined);
        }
        confirms
    }

    /// The poller thread's startup pass, on the calling thread: for a
    /// harness standing in for the poller thread, whose first act it is.
    pub fn run_startup_pass(&mut self) {
        if self.is_motor_task() {
            return;
        }
        let moving = self.poll_axes(true);
        for axis in &mut self.axes {
            for io_intr in axis.pulses.drain(..) {
                let _ = io_intr.try_send(());
            }
        }
        self.run_callbacks();
        self.next_pass(moving);
    }

    fn run_callbacks(&self) {
        for place in self.axes.iter().flat_map(|axis| &axis.places) {
            place.0.records.run_callbacks();
        }
    }

    /// Run the requests queued so far on the calling thread: for a harness
    /// standing in for the poller thread. The IOC path is [`Self::start`]'s
    /// thread.
    pub fn run_queued_commands(&mut self) {
        let tick = Instant::now();
        loop {
            for place in self.axes.iter().flat_map(|axis| &axis.places) {
                place.take_in_commands();
            }
            self.take_posts();
            let next = self.requests.0.next(&self.axes);
            let ended = next.is_none();
            if let Some((at, request)) = next {
                self.perform(at, request, tick);
            }
            for io_intr in self.axes.iter_mut().flat_map(|axis| axis.pulses.drain(..)) {
                let _ = io_intr.try_send(());
            }
            self.run_callbacks();
            if ended {
                return;
            }
        }
    }

    /// Post what was set on the axes off the poller; whether anything was.
    fn take_posts(&mut self) -> bool {
        if !self.requests.0.has_posts(&self.axes) {
            return false;
        }
        let held = self.controller_poll.hold();
        for axis in &mut self.axes {
            axis.take_posts(&held);
        }
        true
    }

    /// Run a request on the wake at `tick`; `false` once it ends the loop.
    fn perform(&mut self, at: AxisAt, request: Request, tick: Instant) -> bool {
        let motor_task = self.is_motor_task();
        let axis = &mut self.axes[at.0];
        match request {
            Request::Commands(batch, ran) => {
                axis.execute(at.1, &batch, &self.controller_poll, tick);
                if let Some(ran) = ran {
                    ran.ran();
                }
            }
            Request::Poll(requester) if motor_task => {
                axis.await_fresh_status(tick);
                let polled = polled::after(&self.controller_poll);
                let status = axis.poll_result(&polled);
                axis.publish_info(status, requester.map(|record| (at.1, record)));
            }
            // C motorUpdateStatus_ (asynMotorController.cpp:217-221).
            Request::Poll(_) => {
                let polled = polled::after(&self.controller_poll);
                axis.poll_and_notify(true, &polled);
            }
            // C shutdownPoller ends the controller's one poller.
            Request::Shutdown => return false,
        }
        true
    }

    /// [`Self::perform`], then send what the request posted, as C's write
    /// ends in `pAxis->callParamCallbacks()` before its `wakeupPoller`
    /// (asynMotorController.cpp:317-320).
    async fn run(&mut self, at: AxisAt, request: Request, tick: Instant) -> bool {
        let serving = self.perform(at, request, tick);
        self.axes[at.0].send_pulses().await;
        serving
    }

    fn is_motor_task(&self) -> bool {
        matches!(self.schedule, Schedule::MotorTask { .. })
    }

    /// One wake of `motor_task` at `tick`, before it processes the
    /// messages: query each held move (motordrvCom.cc:244-254), its callback
    /// queued as its query returns (:280-318). Returns the longest delay
    /// left on a move not queried yet, C's `stale_data_delay`.
    async fn query_task(&mut self, tick: Instant) -> Duration {
        let polled = polled::after(&self.controller_poll);
        // C keeps only the last card's delay (motordrvCom.cc:259-260), so an
        // earlier card's later wake is lost; here the longest stands.
        let mut stale = Duration::ZERO;
        for axis in &mut self.axes {
            stale = stale.max(axis.query_task(&polled, tick));
            axis.offer_pulses();
        }
        drop(polled);
        self.send_pulses().await;
        stale
    }

    /// The pulses a pass still owes, in axis order, once the controller's
    /// lock is released: the record processing that frees a full queue may
    /// wait on a port write that waits on the lock.
    async fn send_pulses(&mut self) {
        for axis in &mut self.axes {
            axis.send_pulses().await;
        }
    }

    /// `motor_task`'s next timed wake while a move is held, and none while
    /// idle: once the `stale` delay a query left has passed, else a scan
    /// period after `tick` (motordrvCom.cc:216-238).
    fn task_due(&self, tick: Instant, stale: Duration) -> Option<Instant> {
        match self.schedule {
            Schedule::MotorTask { scan } if self.axes.iter().any(Axis::holds_move) => Some(
                deadline_after(tick, if stale.is_zero() { scan } else { stale }),
            ),
            _ => None,
        }
    }

    /// One pass of C `asynMotorPoller` (asynMotorController.cpp:632-695):
    /// the controller poll, then every axis in turn under the controller's
    /// lock, its change posted to its records before the next axis polls as
    /// `pAxis->poll` ends in callParamCallbacks, and return when the next
    /// timed pass is due. `woken` is a `wakeupPoller`, which reloads the
    /// forced fast polls.
    async fn poller_pass(&mut self, woken: bool) -> Option<Instant> {
        let moving = self.poll_axes(woken);
        self.send_pulses().await;
        self.next_pass(moving)
    }

    /// [`Self::poller_pass`]'s polls under the controller lock, each axis's
    /// pulses offered; whether any axis moves.
    fn poll_axes(&mut self, woken: bool) -> bool {
        if woken {
            self.reload_forced_fast_polls();
        }
        // Read on the port's thread, which may be waiting on the lock.
        let off_delays: Vec<_> = self
            .axes
            .iter()
            .map(|axis| {
                let delay = axis.auto_power(crate::controller_port::index::POWER_OFF_DELAY);
                (axis.driver.ptr(), delay)
            })
            .collect();
        let polled = polled::after(&self.controller_poll);
        // C's pass walks pAxes_ under the lock (asynMotorController.cpp:
        // 658), so it polls an axis added while it waited for the lock. One
        // that joins here has not moved, so no off delay applies yet.
        let confirms = Self::join_from(&mut self.joining, &mut self.axes);
        let mut moving = false;
        for axis in &mut self.axes {
            let off_delay = off_delays
                .iter()
                .find(|(motor, _)| *motor == axis.driver.ptr())
                .and_then(|(_, delay)| *delay);
            moving |= axis.poller_poll(&polled, off_delay);
            axis.offer_pulses();
        }
        drop(polled);
        for joined in confirms {
            let _ = joined.send(());
        }
        moving
    }

    fn reload_forced_fast_polls(&mut self) {
        if let Schedule::Poller {
            forced_fast_polls,
            remaining,
            ..
        } = &mut self.schedule
        {
            *remaining = *forced_fast_polls;
        }
    }

    /// A timed wake of either task.
    async fn timed_pass(&mut self) -> Option<Instant> {
        if !self.is_motor_task() {
            return self.poller_pass(false).await;
        }
        let tick = Instant::now();
        let stale = self.query_task(tick).await;
        self.task_due(tick, stale)
    }

    /// C's timeout choice (:686-694); a zero period waits on the event alone
    /// (:633-634).
    fn next_pass(&mut self, moving: bool) -> Option<Instant> {
        let Schedule::Poller { remaining, .. } = &mut self.schedule else {
            return None;
        };
        let periods = self.controller_poll.state().periods;
        let timeout = if *remaining > 0 {
            *remaining -= 1;
            periods.moving
        } else if moving {
            periods.moving
        } else {
            periods.idle
        };
        (!timeout.is_zero()).then(|| deadline_from_now(timeout))
    }

    /// Start the poll loop on a dedicated `motorPoller` thread, which serves
    /// until Shutdown. The thread exists when this returns, as C's does when
    /// `startPoller` returns, so no executor has to run first; it parks
    /// between polls on the background timer's timers.
    pub fn start(self) -> PollerThread {
        let startup = (!self.is_motor_task()).then(|| self.controller_poll.first_poll_pending());
        let (done_tx, done_rx) = oneshot::channel::<()>();
        let serving = self.controller_poll.serving.clone();
        let callbacks = self.controller_poll.callbacks.start();
        let callbacks = callbacks.inspect_err(thread_create_refused).ok();
        // C startPoller (asynMotorController.cpp:572-575).
        let spawned = spawn_dedicated_thread(
            "motorPoller".into(),
            ThreadPriority::Low,
            StackSizeClass::Medium,
            move || {
                let _ = block_on_sync(self.serve(startup));
                if let Some(callbacks) = callbacks {
                    callbacks.end();
                }
                drop(done_tx);
            },
        );
        match spawned {
            Ok(_) => {
                serving.store(true, std::sync::atomic::Ordering::SeqCst);
                PollerThread(Some(done_rx))
            }
            Err(e) => {
                thread_create_refused(&e);
                PollerThread(None)
            }
        }
    }

    /// What wakes the poller, an add first: its caller waits for it. The add
    /// is taken before the channels are looked at, so a wakeup sent ahead of
    /// it is raised by then.
    fn poll_wake(&mut self, cx: &mut std::task::Context<'_>) -> std::task::Poll<Wake> {
        use std::task::Poll;
        let add = match &mut self.joining {
            Some(rx) => rx.poll_recv(cx),
            None => Poll::Pending,
        };
        for place in self.axes.iter().flat_map(|axis| &axis.places) {
            place.take_in(cx);
        }
        match add {
            Poll::Ready(Some(join)) => return Poll::Ready(Wake::Join(Box::new(join))),
            // The axis list is gone: no axis can join any more.
            Poll::Ready(None) => self.joining = None,
            Poll::Pending => {}
        }
        self.requests.0.poll_next(&self.axes, cx)
    }

    /// The pass a wakeup runs, and when the next is due.
    async fn wakeup_pass(&mut self) -> Option<Instant> {
        if self.is_motor_task() {
            let tick = Instant::now();
            let stale = self.query_task(tick).await;
            self.task_due(tick, stale)
        } else {
            self.poller_pass(true).await
        }
    }

    /// The poller's first pass, which C's `wakeupPoller` at its start makes
    /// a woken one (asynMotorController.cpp:630). It runs on the poller's
    /// thread, so whether a record initialises before or after it is the
    /// threads' timing, as in C.
    pub(crate) async fn startup_pass(&mut self) -> Option<Instant> {
        if self.is_motor_task() {
            return None;
        }
        self.poller_pass(true).await
    }

    async fn serve(mut self, startup: Option<FirstPollPending>) {
        let mut due = self.startup_pass().await;
        drop(startup);
        loop {
            self.send_pulses().await;
            let wait = due.map(|at| at.saturating_duration_since(Instant::now()));
            let wake = tokio::select! {
                biased;
                wake = std::future::poll_fn(|cx| self.poll_wake(cx)) => wake,
                _ = sleep_background(wait.unwrap_or_default()), if wait.is_some() => Wake::Look,
            };
            if self.take_posts() {
                self.send_pulses().await;
            }
            match wake {
                Wake::Request(at, request) if self.is_motor_task() => {
                    // One wake drains the driver's whole queue after the
                    // query (motordrvCom.cc:255, :351).
                    let tick = Instant::now();
                    let stale = self.query_task(tick).await;
                    let mut next = Some((at, request));
                    while let Some((at, request)) = next {
                        if !self.run(at, request, tick).await {
                            return;
                        }
                        next = self.requests.0.next(&self.axes);
                    }
                    due = self.task_due(tick, stale);
                }
                Wake::Request(at, request) => {
                    if !self.run(at, request, Instant::now()).await {
                        return;
                    }
                }
                // The pass asked for polls the new axis with the others.
                Wake::Join(join) if self.requests.0.take_woken() => {
                    let Joining { join, joined } = *join;
                    join.place(&mut self.axes);
                    due = self.wakeup_pass().await;
                    let _ = joined.send(());
                }
                Wake::Join(join) => self.join(*join),
                Wake::Look => {}
            }
            let look = std::mem::take(&mut self.requests.0.lock().look);
            due = due.or(look.then(Instant::now));
            // A pass that is due runs before the next request, as C's
            // poller, a thread of its own, takes the controller lock
            // between two of the port thread's.
            if self.requests.0.take_woken() {
                due = self.wakeup_pass().await;
            } else if due.is_some_and(|at| at <= Instant::now()) {
                due = self.timed_pass().await;
            }
            due = self.due_in_motion(due);
        }
    }

    /// When the next pass is due after any poll that found an axis moving, the
    /// poller's own or one asked for: within the moving period. C's
    /// motorUpdateStatus_ drops what its poll finds (asynMotorController.cpp:
    /// 217-221), and an idle period of 0 then never sees the motion end.
    fn due_in_motion(&self, due: Option<Instant>) -> Option<Instant> {
        let moving = self.controller_poll.state().periods.moving;
        let motion = !self.is_motor_task() && self.axes.iter().any(|axis| axis.in_motion);
        let soon = (motion && !moving.is_zero()).then(|| deadline_from_now(moving));
        due.into_iter().chain(soon).min()
    }
}

/// What woke the poller thread.
enum Wake {
    Request(AxisAt, Request),
    Join(Box<Joining>),
    /// A pass is due, or [`SharedControllerPoll::wakeup`] asks for one, or a
    /// post waits.
    Look,
}

/// C `asynMotorController`'s parameter index for `cmd` (createParam order,
/// asynMotorController.cpp:57-129) and the value written to it.
/// The profile functions are the controller's, whose port prints their
/// write; the axis calls behind them are direct driver calls in C.
pub(crate) fn c_write(cmd: &MotorCommand) -> Option<(i32, WriteValue)> {
    use crate::controller_port::index as c;
    use WriteValue::{Float64, Int32};
    let (function, value) = match *cmd {
        MotorCommand::MoveRelative { distance, .. } => (c::MOVE_REL, Float64(distance)),
        MotorCommand::MoveAbsolute { position, .. } => (c::MOVE_ABS, Float64(position)),
        MotorCommand::MoveVelocity { velocity, .. }
        | MotorCommand::JogVelocity { velocity, .. } => (c::MOVE_VEL, Float64(velocity)),
        MotorCommand::Home { forward, .. } => (c::HOME, Float64(f64::from(u8::from(forward)))),
        // devMotorAsyn's STOP_AXIS leaves `ivalue` at 0.
        MotorCommand::Stop { .. } => (c::STOP, Int32(0)),
        MotorCommand::SetPosition { position } | MotorCommand::InitPosition { position } => {
            (c::POSITION, Float64(position))
        }
        MotorCommand::SetEncoderPosition { position } => (c::ENCODER_POSITION, Float64(position)),
        MotorCommand::DeferMoves { defer } => (c::DEFER_MOVES, Int32(defer.into())),
        MotorCommand::SetEncoderRatio { .. } | MotorCommand::InitEncoderRatio { .. } => {
            (c::ENCODER_RATIO, Float64(cmd.encoder_ratio()?))
        }
        MotorCommand::MoveToHome => (c::MOVE_TO_HOME, Int32(1)),
        MotorCommand::SetPidGain { kind, gain } => match kind {
            PidGainKind::Proportional => (c::PGAIN, Float64(gain)),
            PidGainKind::Integral => (c::IGAIN, Float64(gain)),
            PidGainKind::Derivative => (c::DGAIN, Float64(gain)),
        },
        MotorCommand::SetHighLimit { position } => (c::HIGH_LIMIT, Float64(position)),
        MotorCommand::SetLowLimit { position } => (c::LOW_LIMIT, Float64(position)),
        MotorCommand::SetClosedLoop { enable } => (c::CLOSED_LOOP, Int32(enable.into())),
        MotorCommand::SetVelocity { velocity } => (c::VELOCITY, Float64(velocity)),
        MotorCommand::SetVelBase { velocity } => (c::VEL_BASE, Float64(velocity)),
        MotorCommand::SetAccel { acceleration } => (c::ACCEL, Float64(acceleration)),
        MotorCommand::Poll => (c::UPDATE_STATUS, Int32(0)),
        MotorCommand::ProfileInitialize { .. }
        | MotorCommand::ProfileDefine { .. }
        | MotorCommand::ProfileBuild
        | MotorCommand::ProfileExecute
        | MotorCommand::ProfileAbort
        | MotorCommand::ProfileReadback
        | MotorCommand::OutParm { .. }
        | MotorCommand::Primitive { .. }
        | MotorCommand::MoveStrings { .. }
        | MotorCommand::MoveDirection { .. }
        | MotorCommand::RecordFields(_)
        | MotorCommand::Driver(_) => return None,
    };
    Some((function as i32, value))
}

/// drvMotorAsyn's `motorCommand` for `cmd` (drvMotorAsyn.c:76-104), the
/// reason a model-2 write carries. Profiles and the encoder position, which
/// only the controller port sends, have none.
fn drv_motor_asyn_reason(cmd: &MotorCommand) -> Option<i32> {
    Some(match *cmd {
        MotorCommand::SetPosition { .. } | MotorCommand::InitPosition { .. } => 0,
        MotorCommand::SetEncoderRatio { .. } | MotorCommand::InitEncoderRatio { .. } => 2,
        MotorCommand::SetLowLimit { .. } => 3,
        MotorCommand::SetHighLimit { .. } => 4,
        MotorCommand::SetPidGain { kind, .. } => match kind {
            PidGainKind::Proportional => 5,
            PidGainKind::Integral => 6,
            PidGainKind::Derivative => 7,
        },
        MotorCommand::SetClosedLoop { .. } => 8,
        MotorCommand::DeferMoves { .. } => 26,
        MotorCommand::MoveToHome => 27,
        MotorCommand::SetVelocity { .. } => 100,
        MotorCommand::SetVelBase { .. } => 101,
        MotorCommand::SetAccel { .. } => 102,
        MotorCommand::MoveRelative { .. } => 103,
        MotorCommand::MoveAbsolute { .. } => 104,
        MotorCommand::MoveVelocity { .. } | MotorCommand::JogVelocity { .. } => 105,
        MotorCommand::Home { .. } => 106,
        MotorCommand::Stop { .. } => 107,
        MotorCommand::Poll => 109,
        MotorCommand::SetEncoderPosition { .. }
        | MotorCommand::ProfileInitialize { .. }
        | MotorCommand::ProfileDefine { .. }
        | MotorCommand::ProfileBuild
        | MotorCommand::ProfileExecute
        | MotorCommand::ProfileAbort
        | MotorCommand::ProfileReadback
        | MotorCommand::OutParm { .. }
        | MotorCommand::Primitive { .. }
        | MotorCommand::MoveStrings { .. }
        | MotorCommand::MoveDirection { .. }
        | MotorCommand::RecordFields(_)
        | MotorCommand::Driver(_) => return None,
    })
}

/// Whether drvMotorAsyn hands `reason` to the driver's `setDouble` /
/// `setInteger` (drvMotorAsyn.c:613-623, 735-745), which store it as a
/// parameter. Position is a status field, posted through it.
fn is_driver_param(reason: i32) -> bool {
    (1..100).contains(&reason)
}

/// The drvMotorAsyn reason and value of a record's `cmd`: what devMotorAsyn
/// writes to a model-2 port.
fn drv_motor_asyn_write(cmd: &MotorCommand) -> Option<(i32, WriteValue)> {
    let (_, value) = c_write(cmd)?;
    Some((drv_motor_asyn_reason(cmd)?, value))
}

/// devMotorAsyn's `pasynFloat64->write` / `pasynInt32->write` on the record's
/// axis (devMotorAsyn.c:689-708). The controller's thread makes it for one
/// axis while the others wait, so it never waits for an enable.
fn write_port(
    port: &PortHandle,
    trace: &MotorTrace,
    reason: i32,
    value: WriteValue,
) -> AsynResult<()> {
    let op = match value {
        WriteValue::Float64(value) => RequestOp::Float64Write { value },
        WriteValue::Int32(value) => RequestOp::Int32Write { value },
    };
    port.submit_blocking_or_refuse(reason as usize, trace.addr(), op)
        .map(|_| ())
}

/// The position a SET_POSITION or encoder-position write sets.
fn position_write(cmd: &MotorCommand) -> Option<StatusWrite> {
    match *cmd {
        MotorCommand::SetPosition { position } | MotorCommand::InitPosition { position } => {
            Some(StatusWrite::Position(position))
        }
        MotorCommand::SetEncoderPosition { position } => {
            Some(StatusWrite::EncoderPosition(position))
        }
        _ => None,
    }
}

/// The DONE=0 a move sets.
fn move_start_write(cmd: &MotorCommand) -> Option<StatusWrite> {
    matches!(
        cmd,
        MotorCommand::MoveAbsolute { .. }
            | MotorCommand::MoveRelative { .. }
            | MotorCommand::MoveVelocity { .. }
            | MotorCommand::JogVelocity { .. }
            | MotorCommand::Home { .. }
    )
    .then_some(StatusWrite::Done(false))
}

/// What a `motorAxisDrvSET_t` driver's write `c` of `cmd` set: its own
/// status fields, then the position or DONE=0 a write that succeeded sets,
/// and the parameter it stored, which it stores only on success
/// (drvMotorSim.c:364-368, 424-428).
fn drvset_axis_write(
    motor: &mut dyn AsynMotor,
    cmd: &MotorCommand,
    c: Option<(i32, WriteValue)>,
    ok: bool,
) -> AxisWrite {
    let mut fields = motor.take_status_writes();
    if ok {
        fields.extend(position_write(cmd).or(move_start_write(cmd)));
    }
    let param = c.filter(|&(reason, _)| ok && is_driver_param(reason));
    AxisWrite {
        params: fields
            .iter()
            .map(|&w| model2_param(w))
            .chain(param)
            .collect(),
        fields,
        polled: None,
    }
}

/// The paramLib parameter a model-2 driver's `write` sets, by its
/// `motorAxisParam_t` index (motor_interface.h:278-307).
fn model2_param(write: StatusWrite) -> (i32, WriteValue) {
    let bit = |v: bool| WriteValue::Int32(v.into());
    match write {
        StatusWrite::Position(v) => (0, WriteValue::Float64(v)),
        StatusWrite::EncoderPosition(v) => (9, WriteValue::Float64(v)),
        StatusWrite::Velocity(v) => (10, WriteValue::Float64(v)),
        StatusWrite::Direction(v) => (11, bit(v)),
        StatusWrite::Done(v) => (12, bit(v)),
        StatusWrite::HighHardLimit(v) => (13, bit(v)),
        StatusWrite::HomeSignal(v) => (14, bit(v)),
        StatusWrite::EncoderHome(v) => (18, bit(v)),
        StatusWrite::PowerOn(v) => (16, bit(v)),
        StatusWrite::Problem(v) => (20, bit(v)),
        StatusWrite::Moving(v) => (21, bit(v)),
        StatusWrite::CommsError(v) => (23, bit(v)),
        StatusWrite::LowHardLimit(v) => (24, bit(v)),
        StatusWrite::Homed(v) => (25, bit(v)),
        StatusWrite::HasEncoder(v) => (19, bit(v)),
        StatusWrite::GainSupport(v) => (22, bit(v)),
    }
}

/// What one command wrote on the axis.
#[derive(Debug, Default)]
pub struct AxisWrite {
    /// The status fields it set.
    pub fields: Vec<StatusWrite>,
    /// The model-2 parameters it stored, by drvMotorAsyn reason: the
    /// status fields the driver set and the parameter the write carried.
    params: Vec<(i32, WriteValue)>,
    /// The driver poll a GET_INFO ran.
    polled: Option<Result<MotorStatus, FailedPoll>>,
}

/// Whether `status` changes C's `status_` from `last`: every field but
/// `moving`, which is poll's `*moving` out-argument, not a parameter.
fn changes_status(last: &MotorStatus, status: &MotorStatus) -> bool {
    *last
        != MotorStatus {
            moving: last.moving,
            ..status.clone()
        }
}

/// A failed driver poll: the bits its error label raises and the status it
/// wrote before bailing.
#[derive(Debug, Clone)]
struct FailedPoll {
    bits: PollFailure,
    left: MotorStatus,
}

impl FailedPoll {
    /// A poisoned driver mutex has no C counterpart; it raises both bits
    /// over `left`, which no poll wrote.
    fn poisoned(left: MotorStatus) -> Self {
        Self {
            bits: PollFailure::PROBLEM_AND_COMMS_ERROR,
            left,
        }
    }

    fn of(bits: PollFailure, left: MotorStatus) -> Self {
        Self { bits, left }
    }

    /// What it wrote with the bits it raises set.
    fn status(&self) -> MotorStatus {
        let mut left = self.left.clone();
        left.problem |= self.bits.problem;
        left.comms_error |= self.bits.comms_error;
        left
    }
}

/// An axis's MOTOR_POSITION, MOTOR_ENCODER_POSITION and MOTOR_ACT_VELOCITY,
/// each `None` while undefined, and which of them the driver set since last
/// set on the port. Only the driver's set defines or changes one, as C's
/// setDoubleParam does on every path, a poll bailing after it included
/// (XPSAxis.cpp:706, :716), so a record reads UDF until then.
#[derive(Debug, Default)]
struct Readbacks {
    defined: [Option<f64>; 3],
    unset: u8,
}

impl Readbacks {
    /// The readbacks' parameters, indexed by [`Readback`].
    const PARAMS: [usize; 3] = {
        use crate::controller_port::index;
        [
            index::POSITION,
            index::ENCODER_POSITION,
            index::ACT_VELOCITY,
        ]
    };

    /// Take the driver's sets on `status`, and leave it C's `status_`
    /// readbacks: the last value set, 0 before any.
    fn take(&mut self, status: &mut MotorStatus) {
        let sets = status.readbacks.take_sets();
        for (at, set) in sets.into_iter().enumerate() {
            // Each set reaches the port, as C's reaches pC_->setDoubleParam
            // whatever status_ holds: a set on the port's own parameter
            // since then is put back.
            if set.is_some() {
                self.defined[at] = set;
                self.unset |= 1 << at;
            }
        }
        for (readback, defined) in Readback::ALL.into_iter().zip(self.defined) {
            status.readbacks.set(readback, defined.unwrap_or(0.0));
        }
        status.readbacks.take_sets();
    }

    /// Mark every defined one unset, for a port that has none of them.
    fn unset_defined(&mut self) {
        for (at, defined) in self.defined.iter().enumerate() {
            self.unset |= u8::from(defined.is_some()) << at;
        }
    }

    fn unset(&self) -> usize {
        self.unset.count_ones() as usize
    }

    /// The parameter sets of those unset, now set.
    fn take_unset(&mut self) -> impl Iterator<Item = (usize, asyn_rs::param::ParamValue)> + use<> {
        let (unset, defined) = (std::mem::take(&mut self.unset), self.defined);
        (0..3)
            .filter(move |at| unset >> at & 1 != 0)
            .filter_map(move |at| {
                let value = asyn_rs::param::ParamValue::Float64(defined[at]?);
                Some((Self::PARAMS[at], value))
            })
    }
}

/// The driver's poll into `status`, an `Err` raising what its
/// `poll_failure` names over what it wrote.
fn poll_driver(
    motor: &mut dyn AsynMotor,
    user: &AsynUser,
    mut status: MotorStatus,
) -> Result<MotorStatus, FailedPoll> {
    match motor.poll(user, &mut status) {
        Ok(()) => Ok(status),
        Err(_) => Err(FailedPoll::of(motor.poll_failure(), status)),
    }
}

/// [`poll_driver`] on a model-1 driver.
fn poll_model1(
    motor: &mut dyn Model1Motor,
    user: &AsynUser,
    mut status: MotorStatus,
) -> Result<MotorStatus, FailedPoll> {
    match motor.poll(user, &mut status) {
        Ok(()) => Ok(status),
        Err(_) => Err(FailedPoll::of(motor.poll_failure(), status)),
    }
}

/// Whether a failed `cmd` prints C `devMotorAsyn::asynCallback`'s write line
/// (devMotorAsyn.c:661-713); `GET_INFO` has no failure print.
fn sent_by_dev_motor_asyn(cmd: &MotorCommand) -> bool {
    !matches!(cmd, MotorCommand::Poll) && dev_motor_asyn_command(cmd).is_some()
}

/// devMotorAsyn's `motorCommand` (devMotorAsyn.c:101-121) for a record's
/// `cmd`, which `build_trans` queues for `asynCallback`. Deferred moves,
/// move-to-home and profiles reach the C driver through other records;
/// init_controller's writes are synchronous.
fn dev_motor_asyn_command(cmd: &MotorCommand) -> Option<i32> {
    Some(match *cmd {
        MotorCommand::MoveAbsolute { .. } => 0,
        MotorCommand::MoveRelative { .. } => 1,
        MotorCommand::MoveVelocity { .. } | MotorCommand::JogVelocity { .. } => 2,
        MotorCommand::Home { .. } => 3,
        MotorCommand::Stop { .. } => 4,
        MotorCommand::SetVelocity { .. } => 5,
        MotorCommand::SetVelBase { .. } => 6,
        MotorCommand::SetAccel { .. } => 7,
        MotorCommand::SetPosition { .. } => 8,
        MotorCommand::SetEncoderRatio { .. } => 10,
        MotorCommand::SetPidGain { kind, .. } => match kind {
            PidGainKind::Proportional => 11,
            PidGainKind::Integral => 12,
            PidGainKind::Derivative => 13,
        },
        MotorCommand::SetHighLimit { .. } => 14,
        MotorCommand::SetLowLimit { .. } => 15,
        MotorCommand::SetClosedLoop { .. } => 16,
        MotorCommand::Poll => 18,
        _ => return None,
    })
}

/// C devMotorAsyn's `motorAsynMessage` (devMotorAsyn.c:125-130), whose
/// address and size `asynCallback` prints.
#[repr(C)]
struct MotorAsynMessage {
    command: i32,
    interface: i32,
    ivalue: i32,
    dvalue: f64,
}

impl MotorAsynMessage {
    /// The message `build_trans` queues for a record's `cmd`: both values
    /// zeroed, then the one its interface takes set.
    fn of(cmd: &MotorCommand) -> Option<Self> {
        let command = dev_motor_asyn_command(cmd)?;
        let (_, value) = c_write(cmd)?;
        Some(match value {
            WriteValue::Int32(ivalue) => Self {
                command,
                interface: 0,
                ivalue,
                dvalue: 0.0,
            },
            WriteValue::Float64(dvalue) => Self {
                command,
                interface: 1,
                ivalue: 0,
                dvalue,
            },
        })
    }
}

/// The motorRecord `build_trans` calls (motor_cmnd, value) behind a record's
/// `cmd`, the last one the call that queues it. A move is its MOVE_ABS,
/// MOVE_REL or HOME_FOR/HOME_REV and then GO; HOME's value is `hpos = 0`
/// (motorRecord.cc:2048).
fn build_trans_calls(cmd: &MotorCommand) -> Vec<(i32, f64)> {
    const GO: (i32, f64) = (8, 0.0);
    match *cmd {
        MotorCommand::MoveAbsolute { position, .. } => vec![(0, position), GO],
        MotorCommand::MoveRelative { distance, .. } => vec![(1, distance), GO],
        MotorCommand::Home { forward, .. } => vec![(if forward { 2 } else { 3 }, 0.0), GO],
        MotorCommand::SetPosition { position } => vec![(4, position)],
        MotorCommand::SetVelBase { velocity } => vec![(5, velocity)],
        MotorCommand::SetVelocity { velocity } => vec![(6, velocity)],
        MotorCommand::SetAccel { acceleration } => vec![(7, acceleration)],
        MotorCommand::SetEncoderRatio { pulses } => vec![(9, pulses[0])],
        MotorCommand::Poll => vec![(10, 0.0)],
        MotorCommand::Stop { .. } => vec![(11, 0.0)],
        MotorCommand::MoveVelocity { velocity, .. } => vec![(12, velocity)],
        MotorCommand::JogVelocity { velocity, .. } => vec![(21, velocity)],
        MotorCommand::SetPidGain { kind, gain } => vec![(
            match kind {
                PidGainKind::Proportional => 13,
                PidGainKind::Integral => 14,
                PidGainKind::Derivative => 15,
            },
            gain,
        )],
        // special CNEN passes `temp_dbl = cnen` (motorRecord.cc:3032-3037).
        MotorCommand::SetClosedLoop { enable } => {
            vec![(if enable { 16 } else { 17 }, f64::from(u8::from(enable)))]
        }
        MotorCommand::SetHighLimit { position } => vec![(19, position)],
        MotorCommand::SetLowLimit { position } => vec![(20, position)],
        _ => Vec::new(),
    }
}

/// devMotorAsyn `build_trans`'s FLOW lines for a record's `commands`
/// (devMotorAsyn.c:497-499, :634-637), sent with the record's `pact`. A
/// record in COMM_ALARM prints each call's first line and queues nothing
/// (:530-531).
pub(crate) fn build_trans_flow(
    trace: &MotorTrace,
    commands: &[MotorCommand],
    pact: bool,
    comm_alarm: bool,
) {
    if trace.is_model1() {
        return;
    }
    let reason = trace.update_status_reason();
    for cmd in commands {
        let calls = build_trans_calls(cmd);
        for &(motor_cmnd, value) in &calls {
            trace.print(
                TraceMask::FLOW,
                reason,
                format_args!(
                    "devMotorAsyn::build_trans: {} motor_cmnd={motor_cmnd}, pact={}, value={:.6}\n",
                    trace.record(),
                    u8::from(pact),
                    CFloat(value),
                ),
            );
        }
        if calls.is_empty() || comm_alarm {
            continue;
        }
        let Some(msg) = MotorAsynMessage::of(cmd) else {
            continue;
        };
        // C's format has no separator after the size.
        trace.print(
            TraceMask::FLOW,
            reason,
            format_args!(
                "devAsynMotor::build_trans: calling queueRequest, pmsg={:p}, sizeof(*pmsg)={}pmsg->command={}, pmsg->interface={}, pmsg->dvalue={:.6}\n",
                &msg,
                std::mem::size_of::<MotorAsynMessage>(),
                msg.command,
                msg.interface,
                CFloat(msg.dvalue),
            ),
        );
    }
}

/// devMotorAsyn's line for each of `commands` that asynManager would not
/// queue for `refusal`: `build_trans`'s (devMotorAsyn.c:641-648), or
/// init_controller's for its SyncIO writes.
pub(crate) fn refuse_queue(trace: &MotorTrace, commands: &[MotorCommand], refusal: &AsynError) {
    let refusal = refusal.message_display();
    for command in commands {
        let function = driver_reason(trace, command).unwrap_or(0);
        if MotorAsynMessage::of(command).is_none() {
            dev_motor_asyn_reply(trace, command, function, Some(&refusal));
            continue;
        }
        trace.print(
            TraceMask::ERROR,
            function,
            format_args!(
                "devMotorAsyn::build_trans: {} error calling queueRequest, {refusal}\n",
                trace.record()
            ),
        );
    }
}

/// `driverReasons[command]`, the port's function `cmd` writes.
fn driver_reason(trace: &MotorTrace, cmd: &MotorCommand) -> Option<i32> {
    if trace.is_model2() {
        drv_motor_asyn_reason(cmd)
    } else {
        c_write(cmd).map(|(function, _)| function)
    }
}

/// C `asynCallback`'s opening line for a record's `cmd`
/// (devMotorAsyn.c:668-674), on the reason the port's write carries.
fn async_callback_flow(trace: &MotorTrace, cmd: &MotorCommand) {
    if trace.is_model1() {
        return;
    }
    let (Some(msg), Some((function, _))) = (MotorAsynMessage::of(cmd), c_write(cmd)) else {
        return;
    };
    let reason = if trace.is_model2() {
        drv_motor_asyn_reason(cmd).unwrap_or(0)
    } else {
        function
    };
    trace.print(
        TraceMask::FLOW,
        reason,
        format_args!(
            "devMotorAsyn::asynCallback: {} pmsg={:p}, sizeof(*pmsg)={}, pmsg->command={},pmsg->interface={}, pmsg->ivalue={}, pmsg->dvalue={:.6}, pasynUser->reason={reason}\n",
            trace.record(),
            &msg,
            std::mem::size_of::<MotorAsynMessage>(),
            msg.command,
            msg.interface,
            msg.ivalue,
            CFloat(msg.dvalue),
        ),
    );
}

/// Run `commands` against the driver in order. Only the poller thread calls
/// this outside tests, so a blocking driver stalls nothing but that thread.
///
/// Each command prints what C's driver layer prints for it — on a model-3
/// axis `asynMotorController::writeFloat64` / `writeInt32`
/// (asynMotorController.cpp:181-427), on a model-2 axis drvMotorAsyn's
/// (drvMotorAsyn.c:575-735) — and then devMotorAsyn's `asynCallback` print,
/// on the record's asyn user.
///
/// After each command `on_write` gets the status fields that write set: on
/// an `asynMotorController` axis the position SET_POSITION stores before
/// `setPosition` (asynMotorController.cpp:289) and the DONE=0 every move
/// sets after it (:301, :318, :334, :353), around whatever the driver set
/// itself ([`AsynMotor::take_status_writes`]). A model-2 driver sets the
/// position and DONE=0 only once the write succeeded, after its own
/// fields (drvMM4000Asyn.c:388, :485, :518; drvEnsembleAsyn.cc:539), and
/// the parameter the write stored. A [`WriteHook`]'s sets after a write
/// land in the controller port's parameters once `on_write` has the write:
/// the next `callParamCallbacks` on the axis posts them, as C's does.
///
/// [`WriteHook`]: crate::controller_port::WriteHook
pub fn execute_commands(
    motor: &mut dyn AsynMotor,
    trace: &MotorTrace,
    commands: &[MotorCommand],
    on_write: &mut dyn FnMut(AxisWrite),
) {
    let port = PortCtx::of(trace);
    let axis = crate::devices::axis_at(trace.port(), trace.addr());
    let poll = match &axis {
        Some(axis) if trace.is_controller() => axis.controller_poll().clone(),
        _ => SharedControllerPoll::default(),
    };
    for cmd in commands {
        execute_command(
            trace,
            cmd,
            &port,
            &poll,
            |held, c, quiet| {
                let status = || match &axis {
                    Some(axis) => axis.status(held),
                    None => MotorStatus::default(),
                };
                Some(drive(&mut *motor, trace, cmd, c, quiet, status))
            },
            &mut |_, write| on_write(write),
        );
    }
}

/// [`execute_commands`] on a model-1 driver: each command reaches its
/// [`Model1Motor`] method in the record's order, with no controller port.
pub fn execute_model1_commands(
    motor: &mut dyn Model1Motor,
    trace: &MotorTrace,
    commands: &[MotorCommand],
    on_write: &mut dyn FnMut(AxisWrite),
) {
    let axis = crate::devices::axis_at(trace.port(), trace.addr());
    for cmd in commands {
        execute_command(
            trace,
            cmd,
            &PortCtx::default(),
            &SharedControllerPoll::default(),
            |held, _, _| {
                let status = || match &axis {
                    Some(axis) => axis.status(held),
                    None => MotorStatus::default(),
                };
                Some(drive_model1(&mut *motor, cmd, status))
            },
            &mut |_, write| on_write(write),
        );
    }
}

/// The controller port a record's commands reach beside the driver: the
/// subclass's [`WriteHook`] and whether the base sets parameters there.
/// Neither off a controller axis.
///
/// [`WriteHook`]: crate::controller_port::WriteHook
#[derive(Default)]
struct PortCtx {
    hook: Option<Arc<dyn crate::controller_port::WriteHook>>,
    params: bool,
}

impl PortCtx {
    fn of(trace: &MotorTrace) -> Self {
        if !trace.is_controller() {
            return Self::default();
        }
        Self {
            hook: crate::devices::write_hook(trace.port()),
            params: true,
        }
    }
}

/// The base function a record's `cmd` reaches on `trace`'s axis and the
/// value it writes, and whether the base prints none of its lines: a
/// drvMotorAsyn port, or a subclass branch that skips the base.
pub(crate) fn base_call(
    trace: &MotorTrace,
    hook: Option<&Arc<dyn crate::controller_port::WriteHook>>,
    cmd: &MotorCommand,
) -> (Option<(i32, WriteValue)>, bool) {
    // A motorAxisDrvSET_t driver, behind drvMotorAsyn or devMotorSim.
    let c = if trace.is_model2() || trace.is_motor_interface() {
        drv_motor_asyn_write(cmd)
    } else {
        c_write(cmd)
    };
    let quiet = trace.is_model2()
        || hook.is_some_and(|hook| c.is_some_and(|(function, _)| hook.handles(function as usize)));
    (c, quiet)
}

/// One record command under `poll`'s controller lock, as C's whole
/// `writeFloat64` runs under it: the subclass's check, the driver call
/// `drive` makes under the axis's lock, then, with the axis's lock
/// released, the port's sets, the post, the base's closing line, the
/// subclass's code after it and devMotorAsyn's reply. A GET_INFO's `drive`
/// runs the controller poll first, as C `motorUpdateStatus_` runs
/// `pC->poll()` (asynMotorController.cpp:217-221). `drive` returns `None`
/// when the lock is poisoned: nothing more runs.
fn execute_command(
    trace: &MotorTrace,
    cmd: &MotorCommand,
    port: &PortCtx,
    poll: &SharedControllerPoll,
    drive: impl FnOnce(&ControllerHeld<'_>, Option<(i32, WriteValue)>, bool) -> Option<Driven>,
    on_write: &mut dyn FnMut(&ControllerHeld<'_>, AxisWrite),
) {
    if port.params {
        poll.set_port(trace.port());
    }
    let held = poll.hold();
    let axis = trace.addr();
    let store = |delta: crate::controller_port::ParamDelta| {
        if !port.params {
            return;
        }
        let mut sets = PortSets::default();
        for (function, value) in delta.into_values() {
            sets.set(axis, function, value);
        }
        poll.post_sets(Some(axis), sets);
    };
    let hook = port.hook.as_ref();
    let (c, quiet) = base_call(trace, hook, cmd);
    let function = c.map_or(0, |(function, _)| function);
    let refusal = match (hook, c) {
        (Some(hook), Some((function, _))) => hook.check(axis, function as usize).err(),
        _ => None,
    };
    if let (Some(e), Some(hook), Some((function, value))) = (refusal, hook, c) {
        // The base never runs: nothing is written and it prints nothing.
        let status = Err(e);
        let outcome = hook.after_write(&FinishedWrite::new(
            axis,
            function as usize,
            value,
            &status,
            &|mask, args| trace.print(mask, function, args),
        ));
        on_write(&held, AxisWrite::default());
        store(outcome.delta);
        let status = outcome.status.unwrap_or(status);
        let failure = status.as_ref().err().map(|e| e.message_display());
        dev_motor_asyn_reply(
            trace,
            cmd,
            function,
            failure.as_ref().map(|e| e as &dyn std::fmt::Display),
        );
        return;
    }
    let Some(Driven {
        result,
        write,
        port_sets,
    }) = drive(&held, c, quiet)
    else {
        return;
    };
    if port.params {
        let mut sets = PortSets::default();
        if let Some((function, value)) = c {
            // The base sets the parameter whatever the driver returns
            // (asynMotorController.cpp:204, :289); its callParamCallbacks
            // closes the write.
            let value = match value {
                WriteValue::Float64(v) => asyn_rs::param::ParamValue::Float64(v),
                WriteValue::Int32(v) => asyn_rs::param::ParamValue::Int32(v),
            };
            sets.set(axis, function as usize, value);
            sets.call_param_callbacks(axis);
        }
        // The poll's or the write's own sets, as C's paramLib.
        sets.append(port_sets);
        poll.post_sets(Some(axis), sets);
    }
    on_write(&held, write);

    // The base closing line, which neither a drvMotorAsyn port nor a
    // subclass branch that skips the base prints.
    if let (false, Some((_, value))) = (quiet, c) {
        let status = match &result {
            Ok(()) => 0,
            Err(e) => e.c_status_code(),
        };
        let print = |iface: &str, value: std::fmt::Arguments<'_>| {
            if status != 0 {
                trace.print(
                    TraceMask::ERROR,
                    function,
                    format_args!(
                        "asynMotorController:{iface} error, status={status} axis={axis}, function={function}, value={value}\n"
                    ),
                );
            } else {
                trace.print(
                    TraceMask::IO_DRIVER,
                    function,
                    format_args!(
                        "asynMotorController:{iface}:: axis={axis}, function={function}, value={value}\n"
                    ),
                );
            }
        };
        match value {
            WriteValue::Float64(v) => print("writeFloat64", format_args!("{:.6}", CFloat(v))),
            WriteValue::Int32(v) => print("writeInt32", format_args!("{v}")),
        }
    }

    // What the subclass's write returns instead of the base's status.
    let mut returned = None;
    if let (Some(hook), Some((function, value))) = (hook, c) {
        let outcome = hook.after_write(&FinishedWrite::new(
            axis,
            function as usize,
            value,
            &result,
            &|mask, args| trace.print(mask, function, args),
        ));
        store(outcome.delta);
        returned = outcome.status;
    }

    let failure = match &returned {
        Some(status) => status
            .as_ref()
            .err()
            .map(|e| e.message_display().to_string()),
        // C axis methods get no record asynUser, so a failure leaves its
        // errorMessage as createAsynUser made it: empty.
        None => result.as_ref().err().map(|_| String::new()),
    };
    dev_motor_asyn_reply(
        trace,
        cmd,
        function,
        failure.as_ref().map(|e| e as &dyn std::fmt::Display),
    );
}

/// What one driver call left, taken under the axis's lock and applied once
/// it is released.
pub(crate) struct Driven {
    pub(crate) result: asyn_rs::error::AsynResult<()>,
    /// What it set on the axis, for the poller to post.
    pub(crate) write: AxisWrite,
    /// [`AsynMotor::take_port_sets`].
    pub(crate) port_sets: PortSets,
}

/// The driver call behind `cmd`, with the flow lines C's base prints beside
/// it unless `quiet`, on the axis's lock. It reaches no port, so the lock is
/// never held across a port call: one would wait on a port thread that
/// waits on the lock for a direct write. `c` is the base function and value;
/// a GET_INFO polls into `status`, the axis's as the poll starts.
pub(crate) fn drive(
    motor: &mut dyn AsynMotor,
    trace: &MotorTrace,
    cmd: &MotorCommand,
    c: Option<(i32, WriteValue)>,
    quiet: bool,
    status: impl FnOnce() -> MotorStatus,
) -> Driven {
    let user = AsynUser::new(0);
    let port = trace.port();
    let axis = trace.addr();
    let controller = trace.is_controller();
    let drvset = trace.is_model2() || trace.is_motor_interface();
    let function = c.map_or(0, |(function, _)| function);
    // asynMotorController's own flow lines.
    let flow = |args: std::fmt::Arguments<'_>| {
        if !quiet {
            trace.print(TraceMask::FLOW, function, args)
        }
    };
    let mut polled = None;
    let result = match *cmd {
        MotorCommand::MoveAbsolute {
            position,
            min_velocity,
            velocity,
            acceleration,
        } => {
            let r = motor.move_absolute(&user, position, min_velocity, velocity, acceleration);
            flow(format_args!(
                "asynMotorController:writeFloat64: Set driver {port}, axis {axis} move absolute to {:.6}, base velocity={:.6}, velocity={:.6}, acceleration={:.6}\n",
                CFloat(position),
                CFloat(min_velocity),
                CFloat(velocity),
                CFloat(acceleration),
            ));
            r
        }
        MotorCommand::MoveRelative {
            distance,
            min_velocity,
            velocity,
            acceleration,
        } => {
            let r = motor.move_relative(&user, distance, min_velocity, velocity, acceleration);
            flow(format_args!(
                "asynMotorController:writeFloat64: Set driver {port}, axis {axis} move relative by {:.6}, base velocity={:.6}, velocity={:.6}, acceleration={:.6}\n",
                CFloat(distance),
                CFloat(min_velocity),
                CFloat(velocity),
                CFloat(acceleration),
            ));
            r
        }
        MotorCommand::MoveVelocity {
            min_velocity,
            velocity,
            acceleration,
        }
        | MotorCommand::JogVelocity {
            min_velocity,
            velocity,
            acceleration,
        } => {
            let r = motor.move_velocity(&user, min_velocity, velocity, acceleration);
            flow(format_args!(
                "asynMotorController:writeFloat64: Set port {port}, axis {axis} move with velocity of {:.6}, acceleration={:.6}\n",
                CFloat(velocity),
                CFloat(acceleration),
            ));
            r
        }
        MotorCommand::Home {
            forward,
            min_velocity,
            velocity,
            acceleration,
        } => {
            let r = motor.home(&user, min_velocity, velocity, acceleration, forward);
            let way = if forward { "FORWARDS" } else { "REVERSE" };
            flow(format_args!(
                "asynMotorController:writeFloat64: Set driver {port}, axis {axis} to home {way}, base velocity={:.6}, velocity={:.6}, acceleration={:.6}\n",
                CFloat(min_velocity),
                CFloat(velocity),
                CFloat(acceleration),
            ));
            r
        }
        MotorCommand::Stop { acceleration } => motor.stop(&user, acceleration),
        MotorCommand::SetPosition { position } | MotorCommand::InitPosition { position } => {
            let r = motor.set_position(&user, position);
            flow(format_args!(
                "asynMotorController:writeFloat64: Set driver {port}, axis {axis} to position={:.6}\n",
                CFloat(position)
            ));
            r
        }
        MotorCommand::SetEncoderPosition { position } => {
            let r = motor.set_encoder_position(&user, position);
            flow(format_args!(
                "asynMotorController:writeFloat64: Set driver {port}, axis {axis} to encoder position={:.6}\n",
                CFloat(position)
            ));
            r
        }
        MotorCommand::SetEncoderRatio { .. } | MotorCommand::InitEncoderRatio { .. } => {
            let ratio = cmd.encoder_ratio().unwrap_or_default();
            let r = motor.set_encoder_ratio(&user, ratio);
            flow(format_args!(
                "asynMotorController:writeFloat64: Set driver {port}, axis {axis} encoder ratio={:.6}\n",
                CFloat(ratio)
            ));
            r
        }
        MotorCommand::SetClosedLoop { enable } => motor.set_closed_loop(&user, enable),
        MotorCommand::Driver(ref call) => call.run(motor, &user),
        MotorCommand::DeferMoves { defer } => motor.set_deferred_moves(&user, defer),
        MotorCommand::ProfileDefine { ref positions } => motor.define_profile(&user, positions),
        MotorCommand::ProfileBuild => motor.build_profile(&user),
        MotorCommand::ProfileExecute => motor.execute_profile(&user),
        MotorCommand::ProfileAbort => motor.abort_profile(&user),
        MotorCommand::ProfileReadback => motor.readback_profile(&user).map(|_| ()),
        // The caller signals the moveToHome thread, which calls the driver
        // (asynMotorController.cpp:236-242).
        MotorCommand::MoveToHome => {
            flow(format_args!(
                "asynMotorController:writeInt32:: Starting a move to home for axis {axis}\n"
            ));
            Ok(())
        }
        MotorCommand::SetPidGain { kind, gain } => {
            let r = motor.set_pid_gain(&user, kind, gain);
            let what = match kind {
                PidGainKind::Proportional => "proportional",
                PidGainKind::Integral => "integral",
                PidGainKind::Derivative => "derivative",
            };
            flow(format_args!(
                "asynMotorController:writeFloat64: Set driver {port}, axis {axis} {what} gain={:.6}\n",
                CFloat(gain)
            ));
            r
        }
        MotorCommand::SetHighLimit { position } | MotorCommand::SetLowLimit { position } => {
            let high = matches!(cmd, MotorCommand::SetHighLimit { .. });
            let r = if high {
                motor.set_high_limit(&user, position)
            } else {
                motor.set_low_limit(&user, position)
            };
            let which = if high { "high" } else { "low" };
            flow(format_args!(
                "asynMotorController:writeFloat64: Set driver {port}, axis {axis} {which} limit={:.6}\n",
                CFloat(position)
            ));
            r
        }
        MotorCommand::ProfileInitialize { max_points } => {
            motor.initialize_profile(&user, max_points)
        }
        // A model-1 device's alone ([`drive_model1`]).
        MotorCommand::OutParm { .. }
        | MotorCommand::Primitive { .. }
        | MotorCommand::MoveStrings { .. }
        | MotorCommand::RecordFields(_)
        | MotorCommand::MoveDirection { .. } => Ok(()),
        // GET_INFO polls inside the write, before its closing line
        // (asynMotorController.cpp:217-222; drvMotorAsyn.c:617-619).
        MotorCommand::Poll => {
            if drvset {
                motor.force_callback(&user);
            }
            let mut status = status();
            let r = motor.poll(&user, &mut status);
            polled = Some(match &r {
                Ok(()) => Ok(status),
                Err(_) => Err(FailedPoll::of(motor.poll_failure(), status)),
            });
            // drvMotorAsyn returns forceCallback's status, not the poll's.
            let succeeds = matches!(&polled, Some(Err(f)) if f.bits.succeeds);
            r.or_else(|e| {
                if controller && !succeeds {
                    Err(e)
                } else {
                    Ok(())
                }
            })
        }
        // The base only stores them; devMotorSim's store is the
        // poller's.
        MotorCommand::SetVelocity { .. }
        | MotorCommand::SetVelBase { .. }
        | MotorCommand::SetAccel { .. } => Ok(()),
    };
    let port_sets = motor.take_port_sets();
    let write = if controller {
        let mut fields = Vec::from_iter(position_write(cmd));
        fields.extend(motor.take_status_writes());
        fields.extend(move_start_write(cmd));
        AxisWrite {
            fields,
            ..AxisWrite::default()
        }
    } else {
        drvset_axis_write(motor, cmd, c, result.is_ok())
    };
    Driven {
        result,
        write: AxisWrite { polled, ..write },
        port_sets,
    }
}

/// [`drive`] on a model-1 driver: each command is the WRITE_MSG C's
/// `build_trans` appends to the axis's message, the speeds among them in
/// the record's order. motordrvCom `process_messages` sends a MOTION or
/// VELOCITY message with no callback (motordrvCom.cc:396-438); only
/// `query_axis` on the held move, or a GET_INFO, calls the record back.
fn drive_model1(
    motor: &mut dyn Model1Motor,
    cmd: &MotorCommand,
    status: impl FnOnce() -> MotorStatus,
) -> Driven {
    let user = AsynUser::new(0);
    let mut polled = None;
    let result = match *cmd {
        MotorCommand::SetVelocity { velocity } => motor.set_velocity(&user, velocity),
        MotorCommand::SetVelBase { velocity } => motor.set_vel_base(&user, velocity),
        MotorCommand::SetAccel { acceleration } => motor.set_accel(&user, acceleration),
        MotorCommand::MoveAbsolute { position, .. } => motor.move_absolute(&user, position),
        MotorCommand::MoveRelative { distance, .. } => motor.move_relative(&user, distance),
        MotorCommand::MoveVelocity { velocity, .. } => motor.move_velocity(&user, velocity),
        MotorCommand::JogVelocity { velocity, .. } => motor.jog_velocity(&user, velocity),
        MotorCommand::Home { forward, .. } => motor.home(&user, forward),
        MotorCommand::Stop { .. } => motor.stop(&user),
        MotorCommand::SetPosition { position } | MotorCommand::InitPosition { position } => {
            motor.set_position(&user, position)
        }
        MotorCommand::SetEncoderRatio { .. } | MotorCommand::InitEncoderRatio { .. } => {
            motor.set_encoder_ratio(&user, cmd.encoder_ratio().unwrap_or_default())
        }
        MotorCommand::SetClosedLoop { enable } => motor.set_closed_loop(&user, enable),
        MotorCommand::SetPidGain { kind, gain } => motor.set_pid_gain(&user, kind, gain),
        MotorCommand::SetHighLimit { position } => motor.set_high_limit(&user, position),
        MotorCommand::SetLowLimit { position } => motor.set_low_limit(&user, position),
        MotorCommand::OutParm { ref parm } => motor.set_out_parm(&user, parm.as_bytes()),
        MotorCommand::Primitive { ref init } => motor.primitive(&user, init.as_bytes()),
        MotorCommand::MoveStrings { ref prem, ref post } => {
            motor.set_move_strings(&user, prem.as_bytes(), post.clone())
        }
        MotorCommand::RecordFields(ref fields) => motor.set_record_fields(&user, fields),
        // INFO ignores what `setstat` returns and calls the record back
        // (motordrvCom.cc:441-471).
        MotorCommand::Poll => {
            polled = Some(poll_model1(motor, &user, status()));
            Ok(())
        }
        // The motor task holds it with the move it precedes.
        MotorCommand::MoveDirection { .. } => Ok(()),
        // An asynMotorController's alone.
        MotorCommand::Driver(_)
        | MotorCommand::DeferMoves { .. }
        | MotorCommand::MoveToHome
        | MotorCommand::SetEncoderPosition { .. }
        | MotorCommand::ProfileInitialize { .. }
        | MotorCommand::ProfileDefine { .. }
        | MotorCommand::ProfileBuild
        | MotorCommand::ProfileExecute
        | MotorCommand::ProfileAbort
        | MotorCommand::ProfileReadback => Ok(()),
    };
    Driven {
        result,
        write: AxisWrite {
            polled,
            ..AxisWrite::default()
        },
        port_sets: PortSets::default(),
    }
}

/// A model-1 message's motordrvCom `msg_types` (motordrvCom.h:83-90), in
/// C's order: a transaction's type is its commands' highest
/// (devSC800.cc:187-188).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum MessageType {
    Immediate,
    MoveTerm,
    Motion,
    Velocity,
    Info,
}

impl MessageType {
    /// Every C device's `msg_types` table (devSC800.cc:78-102): moves and
    /// homes MOTION, jogs VELOCITY, STOP_AXIS MOVE_TERM, GET_INFO INFO, the
    /// rest IMMEDIATE. None for a command that is no C message.
    fn of(command: &MotorCommand) -> Option<Self> {
        match command {
            MotorCommand::MoveAbsolute { .. }
            | MotorCommand::MoveRelative { .. }
            | MotorCommand::Home { .. } => Some(Self::Motion),
            MotorCommand::MoveVelocity { .. } | MotorCommand::JogVelocity { .. } => {
                Some(Self::Velocity)
            }
            MotorCommand::Stop { .. } => Some(Self::MoveTerm),
            MotorCommand::Poll => Some(Self::Info),
            MotorCommand::SetVelocity { .. }
            | MotorCommand::SetVelBase { .. }
            | MotorCommand::SetAccel { .. }
            | MotorCommand::SetPosition { .. }
            | MotorCommand::InitPosition { .. }
            | MotorCommand::SetEncoderRatio { .. }
            | MotorCommand::InitEncoderRatio { .. }
            | MotorCommand::SetClosedLoop { .. }
            | MotorCommand::SetPidGain { .. }
            | MotorCommand::SetHighLimit { .. }
            | MotorCommand::SetLowLimit { .. }
            | MotorCommand::Primitive { .. } => Some(Self::Immediate),
            MotorCommand::OutParm { .. }
            | MotorCommand::MoveStrings { .. }
            | MotorCommand::MoveDirection { .. }
            | MotorCommand::RecordFields(_)
            | MotorCommand::Driver(_)
            | MotorCommand::DeferMoves { .. }
            | MotorCommand::MoveToHome
            | MotorCommand::SetEncoderPosition { .. }
            | MotorCommand::ProfileInitialize { .. }
            | MotorCommand::ProfileDefine { .. }
            | MotorCommand::ProfileBuild
            | MotorCommand::ProfileExecute
            | MotorCommand::ProfileAbort
            | MotorCommand::ProfileReadback => None,
        }
    }

    fn sets_status_delay(self) -> bool {
        matches!(self, Self::Immediate | Self::Motion | Self::Velocity)
    }
}

/// The type of the message a model-1 batch is, if it is one.
fn message_type(commands: &[MotorCommand]) -> Option<MessageType> {
    commands.iter().filter_map(MessageType::of).max()
}

/// An axis the port answers for but never created.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MissingAxis {
    /// `asynMotorController::getAxis` is NULL: `asynError` with the
    /// `errorMessage` left empty (asynMotorController.cpp:505-513, 552-556).
    Controller,
    /// drvMotorAsyn's refusal (drvMotorAsyn.c:584-597, 683-695, 762-775):
    /// an axis number past `numAxes`, or a slot whose `open` never succeeded.
    DrvMotorAsyn { invalid: bool },
}

impl MissingAxis {
    /// The `errorMessage` `method` leaves for axis `addr`.
    pub fn message(self, method: &str, addr: i32) -> String {
        match self {
            MissingAxis::Controller => String::new(),
            MissingAxis::DrvMotorAsyn { invalid } => {
                let what = if invalid { "Invalid" } else { "Uninitialised" };
                format!("drvMotorAsyn::{method} {what} axis {addr}")
            }
        }
    }
}

/// [`execute_commands`] for a [`MissingAxis`]: every write fails before the
/// driver prints anything, and devMotorAsyn reports it as for any failure.
pub fn refuse_commands(trace: &MotorTrace, missing: MissingAxis, commands: &[MotorCommand]) {
    for command in commands {
        let function = driver_reason(trace, command);
        let method = match c_write(command) {
            Some((_, WriteValue::Int32(_))) => "writeInt32",
            _ => "writeFloat64",
        };
        let message = missing.message(method, trace.addr());
        async_callback_flow(trace, command);
        dev_motor_asyn_reply(trace, command, function.unwrap_or(0), Some(&message));
    }
}

/// The commands of `batch` from `at` on, refused by their port's queue with
/// `e`, for the record to end what they were to begin.
/// `load` ran before them.
fn refuse_queued(
    records: &AxisSubscribers,
    batch: &CommandBatch,
    at: usize,
    e: &AsynError,
    load: Option<MoveDone>,
) {
    drop(load);
    let Some(record) = batch.record else {
        return;
    };
    let commands = &batch.commands[at..];
    refuse_queue(&batch.trace, commands, e);
    records.refused(record, commands);
}

/// devMotorAsyn's own line for a finished `cmd`: `init_controller`'s report
/// of its two synchronous writes (devMotorAsyn.c:187-235), or `asynCallback`'s
/// write failure (:700-707) carrying the driver's `errorMessage`.
fn dev_motor_asyn_reply(
    trace: &MotorTrace,
    cmd: &MotorCommand,
    function: i32,
    failure: Option<&dyn std::fmt::Display>,
) {
    let record = trace.record();
    let (what, value) = match *cmd {
        MotorCommand::InitEncoderRatio { ratio } => ("encoder ratio", ratio),
        MotorCommand::InitPosition { position } => ("position", position),
        _ => {
            if let Some(e) = failure.filter(|_| sent_by_dev_motor_asyn(cmd)) {
                trace.print(
                    TraceMask::ERROR,
                    function,
                    format_args!(
                        "devMotorAsyn::asynCallback: {record} pasyn{{Float64,Int32}}->write returned {e}\n"
                    ),
                );
            }
            return;
        }
    };
    let reason = trace.status_reason();
    match failure {
        None => trace.print(
            TraceMask::FLOW,
            reason,
            format_args!(
                "devMotorAsyn::init_controller, {record} set {what} to {:.6}\n",
                CFloat(value)
            ),
        ),
        Some(_) => trace.print(
            TraceMask::ERROR,
            reason,
            format_args!(
                "devMotorAsyn::init_controller, {record} failed to set {what} to {:.6}\n",
                CFloat(value)
            ),
        ),
    }
}

/// A model-2 port for tests: drvMotorAsyn's writes (drvMotorAsyn.c:576-752)
/// on one axis's driver.
#[cfg(test)]
pub(crate) mod drv_motor_asyn_stand_in {
    use std::sync::{Arc, Mutex};

    use asyn_rs::error::AsynResult;
    use asyn_rs::interfaces::motor::AsynMotor;
    use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags};
    use asyn_rs::port_handle::PortHandle;
    use asyn_rs::registry::claim_port;
    use asyn_rs::runtime::config::RuntimeConfig;
    use asyn_rs::runtime::port::create_port_runtime;
    use asyn_rs::user::AsynUser;

    use crate::device_support::MotorAxis;
    use crate::flags::StoredSpeeds;

    struct Port {
        base: PortDriverBase,
        motor: Arc<Mutex<dyn AsynMotor>>,
        axis: MotorAxis,
        speeds: StoredSpeeds,
    }

    impl PortDriver for Port {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn write_int32(&mut self, user: &mut AsynUser, value: i32) -> AsynResult<()> {
            let s = self.speeds;
            let mut motor = self.motor.lock().unwrap();
            match user.reason {
                107 => motor.stop(user, s.acceleration),
                106 => {
                    let r =
                        motor.home(user, s.min_velocity, s.velocity, s.acceleration, value != 0);
                    self.axis.wakeup();
                    r
                }
                109 => {
                    motor.force_callback(user);
                    self.axis.force_poll();
                    Ok(())
                }
                _ => Ok(()),
            }
        }
        fn write_float64(&mut self, user: &mut AsynUser, value: f64) -> AsynResult<()> {
            let s = self.speeds;
            match user.reason {
                100 => self.speeds.velocity = value,
                101 => self.speeds.min_velocity = value,
                102 => self.speeds.acceleration = value,
                reason @ 103..=106 => {
                    let mut motor = self.motor.lock().unwrap();
                    let (min, max, acc) = (s.min_velocity, s.velocity, s.acceleration);
                    let r = match reason {
                        103 => motor.move_relative(user, value, min, max, acc),
                        104 => motor.move_absolute(user, value, min, max, acc),
                        105 => motor.move_velocity(user, min, value, acc),
                        _ => motor.home(user, min, max, acc, value != 0.0),
                    };
                    self.axis.wakeup();
                    return r;
                }
                _ => {}
            }
            Ok(())
        }
    }

    /// Model-2 port `port` with `motor` on axis 0, whose poller is `axis`'s.
    pub(crate) fn port(
        port: &str,
        motor: Arc<Mutex<dyn AsynMotor>>,
        axis: MotorAxis,
    ) -> PortHandle {
        let claim = claim_port(port).unwrap();
        let driver = Port {
            base: PortDriverBase::new(
                port,
                1,
                PortFlags {
                    multi_device: true,
                    can_block: true,
                    ..PortFlags::default()
                },
                asyn_rs::port::InterfaceMask::INT32
                    | asyn_rs::port::InterfaceMask::UINT32_DIGITAL
                    | asyn_rs::port::InterfaceMask::FLOAT64
                    | asyn_rs::port::InterfaceMask::FLOAT64_ARRAY
                    | asyn_rs::port::InterfaceMask::GENERIC_POINTER
                    | asyn_rs::port::InterfaceMask::DRV_USER,
                asyn_rs::port::InterfaceMask::INT32
                    | asyn_rs::port::InterfaceMask::UINT32_DIGITAL
                    | asyn_rs::port::InterfaceMask::FLOAT64
                    | asyn_rs::port::InterfaceMask::GENERIC_POINTER,
            ),
            motor,
            axis,
            speeds: StoredSpeeds::default(),
        };
        let (runtime, _actor) =
            create_port_runtime(&claim, driver, RuntimeConfig::default()).unwrap();
        runtime.port_handle().clone()
    }
}

#[cfg(test)]
mod tests {
    use asyn_rs::error::{AsynError, AsynResult, AsynStatus};

    use super::*;
    use crate::device_state::passes::Reads;

    impl MotorPollLoop {
        async fn execute(&mut self, index: usize, place: usize, message: ToAxis, tick: Instant) {
            let ToAxis::Batch(batch) = message else {
                panic!("only commands wait their turn");
            };
            self.run(AxisAt(index, place), Request::Commands(batch, None), tick)
                .await;
        }
    }

    /// Opens `gate` on `handle`'s port and returns once the asyn-boot-flush
    /// that runs has posted, so it cannot post a test's sets late: the
    /// staged MOVE_REL posts only through that flush.
    fn open_past_boot_flush(
        handle: &asyn_rs::port_handle::PortHandle,
        gate: &epics_base_rs::runtime::interrupt_accept::InterruptGate,
    ) {
        use crate::controller_port::index;
        let set = asyn_rs::request::ParamSetValue::new(
            index::MOVE_REL,
            0,
            asyn_rs::param::ParamValue::Float64(-1.0),
        );
        handle.set_params_blocking(0, vec![set]).unwrap();
        let (_sub, mut rx) = handle
            .interrupts()
            .register_interrupt_user(
                asyn_rs::interrupt::InterruptFilter {
                    reason: Some(index::MOVE_REL),
                    addr: Some(0),
                    ..Default::default()
                },
                1,
            )
            .unwrap();
        gate.set(true);
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_time()
            .build()
            .unwrap();
        let flushed = rt.block_on(async {
            tokio::time::timeout(std::time::Duration::from_secs(10), rx.recv()).await
        });
        assert!(
            matches!(flushed, Ok(Some(_))),
            "the boot flush: {flushed:?}"
        );
    }

    /// A pass on the test thread, which has no runtime to starve.
    fn now<F: std::future::Future>(pass: F) -> F::Output {
        block_on_sync(pass).expect("a test thread can block")
    }

    fn next_join(poll_loop: &mut MotorPollLoop) -> Joining {
        now(poll_loop.joining.as_mut().unwrap().recv()).unwrap()
    }

    use crate::flags::MstaFlags;
    use crate::trace::TraceUser;

    /// A drvMotorSim axis: `created` are its constructor's sets
    /// (drvMotorSim.c:739), `updated` the sets of each update (:646-653).
    struct Sim {
        writes: Vec<StatusWrite>,
        updated: Vec<StatusWrite>,
    }

    impl AsynMotor for Sim {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::PROBLEM_AND_COMMS_ERROR
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            self.writes.extend(self.updated.iter().copied());
            *status = MotorStatus {
                done: true,
                ..MotorStatus::default()
            };
            Ok(())
        }
        fn take_status_writes(&mut self) -> Vec<StatusWrite> {
            std::mem::take(&mut self.writes)
        }
    }

    /// A started poller on `motor` at axis 0 of model-2 port `port`, and the
    /// axis's record half.
    fn model2_axis(
        port: &str,
        motor: Arc<Mutex<dyn AsynMotor>>,
    ) -> (MotorPollLoop, crate::device_support::MotorAxis) {
        let mut controller = crate::builder::ControllerBuilder::new();
        let user = TraceUser::Model2 {
            port: port.into(),
            addr: 0,
        };
        let axis = controller.axis(motor.clone(), user).axis;
        let record_half = axis.at(axis.address().clone());
        let handle = super::drv_motor_asyn_stand_in::port(port, motor, record_half.clone());
        crate::devices::register_drv_motor_asyn_port(port, 1, handle).unwrap();
        crate::devices::register_axis(axis).unwrap();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        poll_loop.run_startup_pass();
        (poll_loop, record_half)
    }

    /// [`model2_axis`] on a [`Sim`], and the axis's parameter library.
    fn model2_sim(
        port: &str,
        created: Vec<StatusWrite>,
        updated: Vec<StatusWrite>,
    ) -> (
        MotorPollLoop,
        crate::device_support::MotorAxis,
        Model2Params,
    ) {
        let sim = Sim {
            writes: created,
            updated,
        };
        let (poll_loop, record_half) = model2_axis(port, Arc::new(Mutex::new(sim)));
        let params = crate::devices::model2_params(port, 0).unwrap();
        (poll_loop, record_half, params)
    }

    /// A record bound to the first axis of `poll_loop` through `trace`,
    /// past the gate, and its processes.
    fn bind_accepting(
        poll_loop: &MotorPollLoop,
        trace: &Arc<MotorTrace>,
    ) -> (RecordId, SharedDeviceState, Reads) {
        let state = new_shared_state();
        let reads = crate::device_state::passes::bind(&state, trace);
        let (io_intr_tx, _) = mpsc::channel(8);
        let record =
            poll_loop.axes[0].places[0]
                .records()
                .attach(state.clone(), io_intr_tx, trace.clone());
        (record, state, reads)
    }

    /// devMotorAsyn's statusCallback processes the record on every callback
    /// drvMotorAsyn's intCallback makes, a gain set's included
    /// (devMotorAsyn.c:755-762); the poll loop posts nothing of its own.
    #[test]
    fn every_model2_callback_processes_the_record_and_a_poll_posts_none() {
        let motor = EarlyReturn {
            polls: [Ok(at(1.0)), Ok(at(2.0))].into(),
            limit: 0.0,
        };
        let (mut poll_loop, axis) = model2_axis("PLM2CALLBACK", Arc::new(Mutex::new(motor)));
        let trace = Arc::new(MotorTrace::with_user(axis.address().clone()));
        let (_, _, reads) = bind_accepting(&poll_loop, &trace);
        now(poll_loop.poller_pass(true));
        assert!(reads.take().is_empty(), "a poll that moved the axis posted");
        let poster = axis.status_poster().unwrap();
        let status = at(2.0);
        for _ in 0..2 {
            poster.post(status.clone());
            poll_loop.run_queued_commands();
            assert_eq!(reads.take().len(), 1, "the callback processed nothing");
        }
    }

    /// A driver whose move calls back from inside the write, as a C model-2
    /// driver's move sets motorAxisDone 0 and calls back (drvMotorSim.c:
    /// 463-464).
    struct CallsBack {
        poster: Arc<Mutex<Option<crate::device_support::StatusPoster>>>,
        moving: MotorStatus,
    }

    impl AsynMotor for CallsBack {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            if let Some(poster) = &*self.poster.lock().unwrap() {
                poster.post(self.moving.clone());
            }
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::PROBLEM_AND_COMMS_ERROR
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            *status = at(1.0);
            Ok(())
        }
    }

    /// devMotorAsyn's asynCallback: a callback inside the move's write only
    /// copies while the move is pending, and the write's end processes the
    /// record once with it (devMotorAsyn.c:717-728, :755-762).
    #[test]
    fn a_model2_move_processes_its_record_once_with_what_the_write_called_back() {
        let poster = Arc::new(Mutex::new(None));
        let moving = MotorStatus {
            done: false,
            moving: true,
            ..at(1.0)
        };
        let motor = CallsBack {
            poster: poster.clone(),
            moving: moving.clone(),
        };
        let (mut poll_loop, axis) = model2_axis("PLM2MOVECB", Arc::new(Mutex::new(motor)));
        *poster.lock().unwrap() = axis.status_poster();
        let trace = Arc::new(MotorTrace::with_user(axis.address().clone()));
        let (record, state, reads) = bind_accepting(&poll_loop, &trace);
        state.lock().unwrap().move_queued();
        let batch = CommandBatch {
            trace,
            record: Some(record),
            commands: vec![MotorCommand::MoveAbsolute {
                position: 2.0,
                min_velocity: 0.1,
                velocity: 1.0,
                acceleration: 1.0,
            }],
        };
        let controller_poll = poll_loop.controller_poll.clone();
        poll_loop.axes[0].execute(0, &batch, &controller_poll, Instant::now());
        assert_eq!(reads.take(), [Some(moving)]);
    }

    /// The poller serves the port's other axes too, so it does not wait
    /// where C's port thread passes the one axis over.
    #[test]
    fn a_command_to_a_disabled_model2_axis_is_refused() {
        let port = "PLM2DISABLED";
        let (mut poll_loop, axis, _params) = model2_sim(port, Vec::new(), Vec::new());
        let asyn = crate::devices::drv_motor_asyn_port_handle(port).unwrap();
        let trace = Arc::new(MotorTrace::with_user(axis.address().clone()));
        let (record, state, reads) = bind_accepting(&poll_loop, &trace);
        let batch = CommandBatch {
            trace,
            record: Some(record),
            commands: vec![MotorCommand::MoveAbsolute {
                position: 2.0,
                min_velocity: 0.1,
                velocity: 1.0,
                acceleration: 1.0,
            }],
        };
        let controller_poll = poll_loop.controller_poll.clone();
        for enabled in [false, true] {
            asyn.set_enable(0, enabled).unwrap();
            state.lock().unwrap().move_queued();
            poll_loop.axes[0].execute(0, &batch, &controller_poll, Instant::now());
            assert_eq!(reads.take().len(), 1);
            let refused = state.lock().unwrap().take_refused();
            assert_eq!(refused.expect("no move is pending").is_empty(), enabled);
        }
    }

    #[test]
    fn a_model2_driver_s_update_sets_land_in_its_parameter_library() {
        let updated = vec![
            StatusWrite::Position(3.0),
            StatusWrite::EncoderPosition(4.0),
            StatusWrite::Direction(true),
            StatusWrite::Done(true),
            StatusWrite::HighHardLimit(false),
            StatusWrite::HomeSignal(true),
            StatusWrite::EncoderHome(true),
            StatusWrite::Moving(false),
            StatusWrite::LowHardLimit(true),
        ];
        let (mut poll_loop, _axis, params) = model2_sim("PLM2UPDATE", Vec::new(), updated);
        now(poll_loop.poller_pass(false));
        let want = [
            (0, WriteValue::Float64(3.0)),
            (9, WriteValue::Float64(4.0)),
            (11, WriteValue::Int32(1)),
            (12, WriteValue::Int32(1)),
            (13, WriteValue::Int32(0)),
            (14, WriteValue::Int32(1)),
            (18, WriteValue::Int32(1)),
            (21, WriteValue::Int32(0)),
            (24, WriteValue::Int32(1)),
        ];
        for (reason, value) in want {
            assert_eq!(params.get(reason), Some(value), "parameter {reason}");
        }
    }

    /// drvMotorSim's report walks its axes by card and axis (`drv.pFirst`,
    /// drvMotorSim.c:178-190) whoever opened them: a devMotorSim open alone
    /// keeps the paramLib its update sets.
    #[test]
    fn a_motor_interface_axis_s_parameter_library_reads_by_driver_card_and_signal() {
        let mut controller = crate::builder::ControllerBuilder::new();
        let sim = Sim {
            writes: Vec::new(),
            updated: vec![StatusWrite::Position(3.0)],
        };
        let user = TraceUser::MotorInterface {
            device: "PLMIDev",
            driver: "PLMIDrv",
            card: 1,
            signal: 2,
        };
        let axis = controller.axis(Arc::new(Mutex::new(sim)), user).axis;
        crate::devices::register_axis(axis).unwrap();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        now(poll_loop.poller_pass(false));
        let params = crate::devices::motor_interface_params("PLMIDrv", 1, 2).unwrap();
        assert_eq!(params.get(0), Some(WriteValue::Float64(3.0)));
        assert!(crate::devices::motor_interface_params("PLMIDrv", 1, 1).is_none());
        assert!(crate::devices::motor_interface_params("PLMIDrv", 0, 2).is_none());
        assert!(crate::devices::motor_interface_params("other", 1, 2).is_none());
    }

    #[test]
    fn a_model2_driver_s_create_position_is_in_its_parameter_library() {
        let created = vec![StatusWrite::Position(1.5)];
        let (_poll_loop, _axis, params) = model2_sim("PLM2CREATE", created, Vec::new());
        assert_eq!(params.get(0), Some(WriteValue::Float64(1.5)));
    }

    #[test]
    fn a_model2_move_start_stores_done_off() {
        let updated = vec![StatusWrite::Done(true)];
        let (mut poll_loop, axis, params) = model2_sim("PLM2MOVE", Vec::new(), updated);
        assert_eq!(params.get(12), Some(WriteValue::Int32(1)));
        axis.send(MotorCommand::MoveAbsolute {
            position: 2.0,
            min_velocity: 0.1,
            velocity: 1.0,
            acceleration: 1.0,
        });
        poll_loop.run_queued_commands();
        assert_eq!(params.get(12), Some(WriteValue::Int32(0)));
    }

    /// A motor recording the speeds of each absolute move and stop.
    struct Speeds(Vec<(f64, f64, f64)>);

    impl AsynMotor for Speeds {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            min_velocity: f64,
            velocity: f64,
            acceleration: f64,
        ) -> AsynResult<()> {
            self.0.push((min_velocity, velocity, acceleration));
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _min_velocity: f64,
            _velocity: f64,
            _acceleration: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::NONE
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, acceleration: f64) -> AsynResult<()> {
            self.0.push((0.0, 0.0, acceleration));
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            *status = MotorStatus::default();
            Ok(())
        }
    }

    /// A model-2 axis's speeds are its port's (drvMotorAsyn.c:722-733): the
    /// record's speed writes reach the port, and a move and a stop run on
    /// what the port stored, not on the command's own speeds.
    #[test]
    fn a_model2_move_runs_on_the_speeds_its_port_stored() {
        let motor = Arc::new(Mutex::new(Speeds(Vec::new())));
        let (mut poll_loop, axis) = model2_axis("PLM2SPEEDS", motor.clone());
        axis.send(MotorCommand::SetVelBase { velocity: 0.5 });
        axis.send(MotorCommand::SetVelocity { velocity: 3.0 });
        axis.send(MotorCommand::SetAccel { acceleration: 0.25 });
        axis.send(MotorCommand::MoveAbsolute {
            position: 2.0,
            min_velocity: 9.0,
            velocity: 9.0,
            acceleration: 9.0,
        });
        axis.send(MotorCommand::Stop { acceleration: 9.0 });
        poll_loop.run_queued_commands();
        assert_eq!(
            motor.lock().unwrap().0,
            [(0.5, 3.0, 0.25), (0.0, 0.0, 0.25)]
        );
    }

    /// Answers each poll from the script in turn; `None` is `set_status`
    /// returning early (RETRY).
    struct Script(std::collections::VecDeque<Option<MotorStatus>>);

    type Held = Option<super::Held>;

    /// A model-1 card that takes every write and polls as its
    /// [`AsynMotor`] does; at rest at 0 when its `motor_init` read it.
    macro_rules! model1_polled_as_asyn {
        ($card:ty) => {
            impl Model1Motor for $card {
                fn set_velocity(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
                    Ok(())
                }
                fn set_vel_base(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
                    Ok(())
                }
                fn set_accel(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
                    Ok(())
                }
                fn move_absolute(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
                    Ok(())
                }
                fn move_relative(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
                    Ok(())
                }
                fn move_velocity(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
                    Ok(())
                }
                fn home(&mut self, _: &AsynUser, _: bool) -> AsynResult<()> {
                    Ok(())
                }
                fn stop(&mut self, _: &AsynUser) -> AsynResult<()> {
                    Ok(())
                }
                fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
                    Ok(())
                }
                fn poll_failure(&self) -> PollFailure {
                    AsynMotor::poll_failure(self)
                }
                fn poll(&mut self, user: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
                    AsynMotor::poll(self, user, status)
                }
                fn update_delay(&self) -> Duration {
                    Duration::ZERO
                }
                fn take_init_status(&mut self) -> MotorStatus {
                    MotorStatus::default()
                }
            }
        };
    }

    model1_polled_as_asyn!(Script);

    impl AsynMotor for Script {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::NONE
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            *status = self.0.pop_front().flatten().ok_or(AsynError::Status {
                status: AsynStatus::Error,
                message: "retry".into(),
            })?;
            Ok(())
        }
    }

    fn at(position: f64) -> MotorStatus {
        MotorStatus {
            done: false,
            moving: true,
            direction: true,
            ..MotorStatus::default().with_position(position)
        }
    }

    const SCAN: Duration = Duration::from_secs(1);

    /// pmac's shape: each write sets COMMS_ERROR, here to the write's count.
    #[derive(Default)]
    struct CountingHook(std::sync::atomic::AtomicI32);

    impl crate::controller_port::WriteHook for CountingHook {
        fn after_write(&self, _: &FinishedWrite<'_>) -> crate::controller_port::WriteOutcome {
            let n = self.0.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1;
            let mut outcome = crate::controller_port::WriteOutcome::default();
            outcome
                .delta
                .set_int32(crate::controller_port::index::STATUS_COMMS_ERROR, n);
            outcome
        }
    }

    struct Hooked;

    impl crate::controller_port::ControllerParams for Hooked {
        const INTERFACE_MASK: asyn_rs::port::InterfaceMask = asyn_rs::port::InterfaceMask::NONE;
        const INTERRUPT_MASK: asyn_rs::port::InterfaceMask = asyn_rs::port::InterfaceMask::NONE;

        fn write_hook(&self) -> Option<Arc<dyn crate::controller_port::WriteHook>> {
            Some(Arc::new(CountingHook::default()))
        }
    }

    type Gate = Arc<epics_base_rs::runtime::interrupt_accept::InterruptGate>;

    /// Moving while `moving` is; each poll sets HIGH_LIMIT to `limit`.
    struct PollSets {
        moving: Arc<std::sync::atomic::AtomicBool>,
        limit: Arc<Mutex<f64>>,
    }

    impl AsynMotor for PollSets {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::PROBLEM_AND_COMMS_ERROR
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            let moving = self.moving.load(std::sync::atomic::Ordering::SeqCst);
            *status = MotorStatus {
                moving,
                done: !moving,
                ..MotorStatus::default()
            };
            Ok(())
        }
        fn take_port_sets(&mut self) -> PortSets {
            let limit = *self.limit.lock().unwrap();
            let mut sets = PortSets::default();
            sets.axis(
                crate::controller_port::index::HIGH_LIMIT,
                asyn_rs::param::ParamValue::Float64(limit),
            );
            sets
        }
    }

    /// Polls `polls` in turn; an `Err` returns early having left that status
    /// and set HIGH_LIMIT to `limit`.
    /// A C constructor that bailed on a dead line: PROBLEM|COMM_ERR set,
    /// and every poll bails the same way (smarActMCSMotorDriver.cpp:386-389).
    struct CtorBailed(Vec<StatusWrite>);

    impl AsynMotor for CtorBailed {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::PROBLEM_AND_COMMS_ERROR
        }
        fn poll(&mut self, _: &AsynUser, _: &mut MotorStatus) -> AsynResult<()> {
            Err(AsynError::Status {
                status: AsynStatus::Error,
                message: "dead line".into(),
            })
        }
        fn take_status_writes(&mut self) -> Vec<StatusWrite> {
            std::mem::take(&mut self.0)
        }
        fn constructor_calls_param_callbacks(&self) -> bool {
            true
        }
    }

    /// What a C constructor set stays in the status a failed poll posts:
    /// phytronAxis's HasEncoder (phytronAxisMotor.cpp:1352) under the
    /// poll's PROBLEM, MSTA 0x300.
    #[test]
    fn a_failed_poll_keeps_what_the_constructor_set() {
        let mut controller = crate::builder::ControllerBuilder::new();
        let motor: Arc<Mutex<dyn AsynMotor>> = Arc::new(Mutex::new(CtorBailed(vec![
            StatusWrite::HasEncoder(true),
            StatusWrite::GainSupport(true),
        ])));
        let user = TraceUser::Asyn {
            port: String::new(),
            addr: 0,
        };
        let axis = controller.axis(motor, user).axis;
        let record = axis.attach();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        now(poll_loop.poller_pass(false));
        let status = poll_loop.axes[0].last_status();
        assert!(status.has_encoder && status.gain_support && status.problem);
        let init = record.device_state().lock().unwrap().init_status();
        assert!(init.has_encoder && init.gain_support, "{init:?}");
    }

    /// C readGenericPointer reads the parameters the constructor set
    /// (asynMotorController.cpp:505-525), which its failed first poll keeps,
    /// so a record bound to an axis created after the poller started reads
    /// PROBLEM|COMM_ERR at init, and a poll that sets them again changes
    /// nothing and posts nothing (asynMotorAxis.cpp:316-322).
    #[test]
    fn a_record_bound_to_a_joined_axis_reads_what_its_constructor_set() {
        let controller = crate::builder::ControllerBuilder::new();
        let axes = controller.axes();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        let motor: Arc<Mutex<dyn AsynMotor>> = Arc::new(Mutex::new(CtorBailed(vec![
            StatusWrite::Problem(true),
            StatusWrite::CommsError(true),
        ])));
        let user = TraceUser::Asyn {
            port: String::new(),
            addr: 0,
        };
        let add = std::thread::spawn(move || axes.add(motor, user));
        let joining = next_join(&mut poll_loop);
        poll_loop.join(joining);
        let axis = add.join().unwrap().unwrap().axis;
        let record = axis.attach();
        let state = record.device_state().clone();
        let init = state.lock().unwrap().init_status();
        assert!(init.problem && init.comms_error, "{init:?}");
        let seq = poll_loop.axes[0].places[0].records().stamp();
        now(poll_loop.poller_pass(false));
        assert_eq!(
            poll_loop.axes[0].places[0].records().stamp(),
            seq,
            "the poll posted"
        );
        assert_eq!(state.lock().unwrap().update_values(), None);
    }

    /// Counts its polls, each at `.1`.
    struct PollsAt(Arc<Mutex<u32>>, f64);

    impl AsynMotor for PollsAt {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::NONE
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            *self.0.lock().unwrap() += 1;
            *status = at(self.1);
            Ok(())
        }
    }

    /// C's asynMotorAxis constructor sets `pC->pAxes_[axisNo]`
    /// (asynMotorAxis.cpp:46) and the poller polls only that array
    /// (asynMotorController.cpp:651-652): an axis created at an address
    /// already held replaces the one there, for the records and the poller.
    #[test]
    fn a_second_axis_at_an_address_replaces_the_first() {
        use crate::controller_port::index;
        let port = "replacedAxis";
        let handle =
            crate::devices::register_controller_port(&asyn_rs::registry::open_owner(), port, 1, ())
                .unwrap();
        let user = || TraceUser::Asyn {
            port: port.into(),
            addr: 0,
        };
        let first_polls = Arc::new(Mutex::new(0));
        let mut controller = crate::builder::ControllerBuilder::new();
        let first: Arc<Mutex<dyn AsynMotor>> =
            Arc::new(Mutex::new(PollsAt(first_polls.clone(), 1.0)));
        crate::devices::register_axis(controller.axis(first.clone(), user()).axis).unwrap();
        let axes = controller.axes();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        now(poll_loop.poller_pass(false));

        let second_polls = Arc::new(Mutex::new(0));
        let second: Arc<Mutex<dyn AsynMotor>> =
            Arc::new(Mutex::new(PollsAt(second_polls.clone(), 2.0)));
        let add = {
            let (axes, second) = (axes.clone(), second.clone());
            std::thread::spawn(move || axes.add(second, user()))
        };
        let joining = next_join(&mut poll_loop);
        poll_loop.join(joining);
        crate::devices::register_axis(add.join().unwrap().unwrap().axis).unwrap();
        let polled = *first_polls.lock().unwrap();
        now(poll_loop.poller_pass(false));
        assert_eq!(
            *first_polls.lock().unwrap(),
            polled,
            "the replaced axis polled"
        );
        // At its join, then in the pass.
        assert_eq!(*second_polls.lock().unwrap(), 2);
        assert_eq!(
            handle.read_float64_blocking(index::POSITION, 0).unwrap(),
            2.0
        );
        let bound = crate::devices::axis_at(port, 0).unwrap();
        assert!(std::ptr::addr_eq(
            Arc::as_ptr(bound.motor().unwrap()),
            Arc::as_ptr(&second)
        ));

        // The replaced one created again replaces the second in turn.
        let add = std::thread::spawn(move || axes.add(first, user()));
        let joining = next_join(&mut poll_loop);
        poll_loop.join(joining);
        crate::devices::register_axis(add.join().unwrap().unwrap().axis).unwrap();
        now(poll_loop.poller_pass(false));
        assert_eq!(*first_polls.lock().unwrap(), polled + 2);
        assert_eq!(*second_polls.lock().unwrap(), 2, "the replaced axis polled");
    }

    /// Logs its moves, polling at the last one, or `.1` before any.
    struct MovesAt(Arc<Mutex<Vec<f64>>>, f64);

    impl AsynMotor for MovesAt {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            position: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            self.0.lock().unwrap().push(position);
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _distance: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::NONE
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            *status = at(self.0.lock().unwrap().last().copied().unwrap_or(self.1));
            Ok(())
        }
    }

    /// A motor record bound through devMotorAsyn at `@asyn(port,addr)`,
    /// past init and the gate, and its io_intr pulses.
    fn bind_motor_record(
        port: &str,
        addr: i32,
    ) -> (
        crate::record::MotorRecord,
        Box<dyn epics_base_rs::server::device_support::DeviceSupport>,
        Reads,
    ) {
        use epics_base_rs::server::ioc_app::DeviceSupportContext;
        let out = format!("@asyn({port},{addr})");
        let context = DeviceSupportContext {
            record_type: "motor",
            dtyp: "asynMotor",
            inp: "",
            out: &out,
        };
        let mut support = crate::devices::device_support_factory()(&context).unwrap();
        let mut record = crate::record::MotorRecord::new();
        support.init(&mut record).unwrap();
        support.bind_dev_sup_gate(&asyn_rs::registry::open_owner());
        let reads = crate::device_state::passes::bind_support(&mut *support, record.mailbox());
        (record, support, reads)
    }

    fn move_to(position: f64) -> MotorCommand {
        MotorCommand::MoveAbsolute {
            position,
            min_velocity: 0.0,
            velocity: 1.0,
            acceleration: 1.0,
        }
    }

    /// devMotorAsyn's requests wait on the port's queue and reach the axis
    /// at the address when the port thread takes them (asynMotorController.
    /// cpp:532-537): a move a record queued before the axis there was
    /// replaced drives the new one.
    #[test]
    fn a_move_queued_before_a_replacement_drives_the_new_axis() {
        let port = "queuedAcrossReplace";
        crate::devices::register_controller_port(&asyn_rs::registry::open_owner(), port, 1, ())
            .unwrap();
        let user = || TraceUser::Asyn {
            port: port.into(),
            addr: 0,
        };
        let moves: [Arc<Mutex<Vec<f64>>>; 2] = Default::default();
        let motor = |i: usize| -> Arc<Mutex<dyn AsynMotor>> {
            Arc::new(Mutex::new(MovesAt(moves[i].clone(), 1.0)))
        };
        let mut controller = crate::builder::ControllerBuilder::new();
        crate::devices::register_axis(controller.axis(motor(0), user()).axis).unwrap();
        let axes = controller.axes();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        now(poll_loop.poller_pass(false));
        let (mut record, _support, _reads) = bind_motor_record(port, 0);
        poll_loop.run_queued_commands();

        record.send_special(vec![move_to(5.0)]);
        let add = {
            let (axes, motor) = (axes.clone(), motor(1));
            std::thread::spawn(move || axes.add(motor, user()))
        };
        let joining = next_join(&mut poll_loop);
        poll_loop.join(joining);
        crate::devices::register_axis(add.join().unwrap().unwrap().axis).unwrap();
        poll_loop.run_queued_commands();
        assert!(moves[0].lock().unwrap().is_empty());
        assert_eq!(*moves[1].lock().unwrap(), [5.0]);
    }

    /// A motor first added under a model-2 user, then at a controller port
    /// address, is the axis at that address: the records bound there before
    /// drive it, the moves they queued before it joined included, and take
    /// its posts.
    #[test]
    fn a_motor_added_later_at_a_controller_address_serves_the_records_there() {
        let port = "laterAddress";
        crate::devices::register_controller_port(&asyn_rs::registry::open_owner(), port, 1, ())
            .unwrap();
        let user = || TraceUser::Asyn {
            port: port.into(),
            addr: 0,
        };
        let moves: [Arc<Mutex<Vec<f64>>>; 2] = Default::default();
        let first: Arc<Mutex<dyn AsynMotor>> = Arc::new(Mutex::new(MovesAt(moves[0].clone(), 1.0)));
        let opened: Arc<Mutex<dyn AsynMotor>> =
            Arc::new(Mutex::new(MovesAt(moves[1].clone(), 2.0)));
        let mut controller = crate::builder::ControllerBuilder::new();
        let model2 = TraceUser::Model2 {
            port: "laterAddressModel2".into(),
            addr: 0,
        };
        let poster = controller
            .axis(opened.clone(), model2)
            .axis
            .status_poster()
            .unwrap();
        crate::devices::register_axis(controller.axis(first, user()).axis).unwrap();
        let axes = controller.axes();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        now(poll_loop.poller_pass(false));
        let (mut record, _support, reads) = bind_motor_record(port, 0);
        poll_loop.run_queued_commands();

        record.send_special(vec![move_to(7.0)]);
        let add = std::thread::spawn(move || axes.add(opened, user()));
        let joining = next_join(&mut poll_loop);
        poll_loop.join(joining);
        crate::devices::register_axis(add.join().unwrap().unwrap().axis).unwrap();
        record.send_special(vec![move_to(8.0)]);
        poll_loop.run_queued_commands();
        assert!(moves[0].lock().unwrap().is_empty());
        assert_eq!(*moves[1].lock().unwrap(), [7.0, 8.0]);
        reads.take();
        poster.post(at(8.0));
        poll_loop.run_queued_commands();
        assert_eq!(reads.take().len(), 1, "the axis posted no record there");
    }

    /// A motor added later at a controller port address is C's asynMotorAxis
    /// constructed there, `statusChanged_` raised (asynMotorAxis.cpp:29): its
    /// next poll posts the records bound there whatever it reads, and its
    /// first user's records no more than before.
    #[test]
    fn a_motor_added_later_at_a_controller_address_posts_there_from_its_next_poll() {
        use epics_base_rs::server::device_support::DeviceSupport;
        let port = "laterAddressPosts";
        crate::devices::register_controller_port(&asyn_rs::registry::open_owner(), port, 1, ())
            .unwrap();
        let motor: Arc<Mutex<dyn AsynMotor>> = Arc::new(Mutex::new(Unchanged));
        let mut controller = crate::builder::ControllerBuilder::new();
        let first = controller.axis(motor.clone(), interface_user()).axis;
        let axes = controller.axes();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        now(poll_loop.poller_pass(false));
        let mut own = first.attach();
        own.bind_dev_sup_gate(&asyn_rs::registry::open_owner());
        let mut own_pulses = own.io_intr_receiver().unwrap();
        let (_support, reads) = attach_at(port, 0);

        replace(&mut poll_loop, &axes, motor, port, 0);
        assert!(reads.take().is_empty(), "the join posted");
        now(poll_loop.poller_pass(false));
        assert_eq!(
            reads.take(),
            [Some(MotorStatus::default())],
            "the next poll posted nothing there"
        );
        assert!(
            own_pulses.try_recv().is_err(),
            "the first user's records posted"
        );
        now(poll_loop.poller_pass(false));
        assert!(reads.take().is_empty(), "an unchanged second poll posted");
    }

    /// C's port is one asynMotorController, whose poller alone polls its
    /// `pAxes_` (asynMotorController.cpp:651-652): another controller's add
    /// at an address an axis holds is refused, so no two pollers drain one
    /// address's queue, and leaves that controller's own port unnamed.
    #[test]
    fn an_add_at_an_address_another_poller_holds_is_refused() {
        let port = "otherPollerAddress";
        crate::devices::register_controller_port(&asyn_rs::registry::open_owner(), port, 1, ())
            .unwrap();
        let user = || TraceUser::Asyn {
            port: port.into(),
            addr: 0,
        };
        let moves: [Arc<Mutex<Vec<f64>>>; 2] = Default::default();
        let motor = |i: usize| -> Arc<Mutex<dyn AsynMotor>> {
            Arc::new(Mutex::new(MovesAt(moves[i].clone(), 1.0)))
        };
        let mut first = crate::builder::ControllerBuilder::new();
        crate::devices::register_axis(first.axis(motor(0), user()).axis).unwrap();
        let mut first_loop = first.build(SCAN, SCAN, 0);
        let second = crate::builder::ControllerBuilder::new();
        assert!(second.axes().add(motor(1), user()).is_err());
        let own = "otherPollerAddressOwn";
        let own_port =
            crate::devices::register_controller_port(&asyn_rs::registry::open_owner(), own, 1, ())
                .unwrap();
        let at_own = TraceUser::Asyn {
            port: own.into(),
            addr: 0,
        };
        second.axes().add(motor(1), at_own).unwrap();
        let mut second_loop = second.build(SCAN, SCAN, 0);
        second_loop.run_startup_pass();
        assert_eq!(
            own_port
                .read_float64_blocking(crate::controller_port::index::POSITION, 0)
                .unwrap(),
            1.0
        );

        let (mut record, _support, _reads) = bind_motor_record(port, 0);
        record.send_special(vec![move_to(5.0)]);
        second_loop.run_queued_commands();
        first_loop.run_queued_commands();
        assert!(moves[1].lock().unwrap().is_empty());
        assert_eq!(*moves[0].lock().unwrap(), [5.0]);
    }

    /// Reads what its constructor left: the default status.
    struct Unchanged;

    impl AsynMotor for Unchanged {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::NONE
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            *status = MotorStatus::default();
            Ok(())
        }
    }

    /// A record's mailbox bound at `@asyn(port,addr)` past the gate, and its
    /// processes.
    fn attach_at(port: &str, addr: i32) -> (crate::device_support::MotorDeviceSupport, Reads) {
        use epics_base_rs::server::device_support::DeviceSupport;
        let user = TraceUser::Asyn {
            port: port.into(),
            addr,
        };
        let slot = crate::devices::claim(&user).unwrap().unwrap();
        let mut support = slot.attach(user, Duration::ZERO, None);
        support.bind_dev_sup_gate(&asyn_rs::registry::open_owner());
        let state = support.device_state().clone();
        let reads = crate::device_state::passes::bind_support(&mut support, state);
        (support, reads)
    }

    /// Axis `motor` replacing the one at `port` address `addr` on the
    /// running `poll_loop`.
    fn replace(
        poll_loop: &mut MotorPollLoop,
        axes: &crate::builder::ControllerAxes,
        motor: Arc<Mutex<dyn AsynMotor>>,
        port: &str,
        addr: i32,
    ) {
        let user = TraceUser::Asyn {
            port: port.into(),
            addr,
        };
        let add = {
            let axes = axes.clone();
            std::thread::spawn(move || axes.add(motor, user))
        };
        let joining = next_join(poll_loop);
        poll_loop.join(joining);
        crate::devices::register_axis(add.join().unwrap().unwrap().axis).unwrap();
    }

    /// The stamps a record's needUpdate compares are its address's: an axis
    /// that replaces another there stamps past every status the records
    /// read, so its first post is new to them.
    #[test]
    fn a_replacement_never_reissues_a_stamp_its_records_read() {
        let port = "stampsAcrossReplace";
        crate::devices::register_controller_port(&asyn_rs::registry::open_owner(), port, 1, ())
            .unwrap();
        let user = TraceUser::Asyn {
            port: port.into(),
            addr: 0,
        };
        let motor = |at: f64| -> Arc<Mutex<dyn AsynMotor>> {
            Arc::new(Mutex::new(MovesAt(Arc::default(), at)))
        };
        let mut controller = crate::builder::ControllerBuilder::new();
        crate::devices::register_axis(controller.axis(motor(1.0), user).axis).unwrap();
        let axes = controller.axes();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        now(poll_loop.poller_pass(false));
        let (support, reads) = attach_at(port, 0);
        let state = support.device_state().clone();
        assert_eq!(
            state.lock().unwrap().update_values().map(|s| s.position()),
            Some(1.0)
        );

        replace(&mut poll_loop, &axes, motor(2.0), port, 0);
        now(poll_loop.poller_pass(false));
        let read = reads.take();
        assert_eq!(read.len(), 1, "the first poll posted nothing");
        assert_eq!(read[0].as_ref().map(|s| s.position()), Some(2.0));
    }

    /// C's asynMotorAxis constructor calls no record back
    /// (asynMotorAxis.cpp:31-68) and leaves `statusChanged_` raised: an axis
    /// placed at an address with records bound posts first from its first
    /// poll, at its join, whatever it reads.
    #[test]
    fn a_new_axis_at_a_live_address_posts_first_from_its_first_poll() {
        let port = "firstPollPosts";
        crate::devices::register_controller_port(&asyn_rs::registry::open_owner(), port, 1, ())
            .unwrap();
        let user = TraceUser::Asyn {
            port: port.into(),
            addr: 0,
        };
        let first: Arc<Mutex<dyn AsynMotor>> = Arc::new(Mutex::new(MovesAt(Arc::default(), 1.0)));
        let mut controller = crate::builder::ControllerBuilder::new();
        crate::devices::register_axis(controller.axis(first, user).axis).unwrap();
        let axes = controller.axes();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        now(poll_loop.poller_pass(false));
        let (support, reads) = attach_at(port, 0);
        let state = support.device_state().clone();
        assert!(state.lock().unwrap().update_values().is_some());

        replace(
            &mut poll_loop,
            &axes,
            Arc::new(Mutex::new(Unchanged)),
            port,
            0,
        );
        assert_eq!(
            reads.take(),
            [Some(MotorStatus::default())],
            "the constructor posted, or the first poll posted nothing"
        );
        now(poll_loop.poller_pass(false));
        assert!(reads.take().is_empty(), "an unchanged second poll posted");
    }

    /// devMotorAsyn reaches its axis by `getAxis(pasynUser)` on each request
    /// (asynMotorController.cpp:532-537), and its statusCallback is on the
    /// port's interrupt list at the address (devMotorAsyn.c:378-384): a
    /// record drives, and takes the posts of, the axis at its address when
    /// it sends, whether bound before that axis replaced another or where no
    /// axis was yet.
    #[test]
    fn a_record_reaches_the_axis_at_its_address_when_it_sends() {
        let port = "axisByAddress";
        crate::devices::register_controller_port(&asyn_rs::registry::open_owner(), port, 2, ())
            .unwrap();
        let user = |addr| TraceUser::Asyn {
            port: port.into(),
            addr,
        };
        let moves: [Arc<Mutex<Vec<f64>>>; 3] = Default::default();
        let motor = |i: usize| -> Arc<Mutex<dyn AsynMotor>> {
            Arc::new(Mutex::new(MovesAt(moves[i].clone(), i as f64 + 1.0)))
        };
        let mut controller = crate::builder::ControllerBuilder::new();
        crate::devices::register_axis(controller.axis(motor(0), user(0)).axis).unwrap();
        let axes = controller.axes();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        now(poll_loop.poller_pass(false));

        // One record at the first axis, one where no axis is yet.
        let mut bound = [bind_motor_record(port, 0), bind_motor_record(port, 1)];
        for (addr, i) in [(0, 1), (1, 2)] {
            let add = {
                let (axes, motor) = (axes.clone(), motor(i));
                std::thread::spawn(move || axes.add(motor, user(addr)))
            };
            let joining = next_join(&mut poll_loop);
            poll_loop.join(joining);
            crate::devices::register_axis(add.join().unwrap().unwrap().axis).unwrap();
        }
        now(poll_loop.poller_pass(false));
        for (addr, (_, _, reads)) in bound.iter().enumerate() {
            assert!(!reads.take().is_empty(), "address {addr} posted no record");
        }
        for (addr, (record, _, _)) in bound.iter_mut().enumerate() {
            record.send_special(vec![move_to(10.0 + addr as f64)]);
        }
        poll_loop.run_queued_commands();
        assert_eq!(*moves[1].lock().unwrap(), [10.0]);
        assert_eq!(*moves[2].lock().unwrap(), [11.0]);
    }

    /// C's asynMotorAxis constructor refuses an address past the
    /// controller's axes before it sets `pAxes_` (asynMotorAxis.cpp:40-44):
    /// an add its port refuses never joins the poller.
    #[test]
    fn an_axis_its_port_refuses_never_joins_the_poller() {
        let port = "refusedAxis";
        crate::devices::register_controller_port(&asyn_rs::registry::open_owner(), port, 1, ())
            .unwrap();
        let polls = Arc::new(Mutex::new(0));
        let motor: Arc<Mutex<dyn AsynMotor>> = Arc::new(Mutex::new(PollsAt(polls.clone(), 1.0)));
        let controller = crate::builder::ControllerBuilder::new();
        let axes = controller.axes();
        let past = TraceUser::Asyn {
            port: port.into(),
            addr: 1,
        };
        assert!(axes.add(motor.clone(), past).is_err());
        let model2 = TraceUser::Model2 {
            port: port.into(),
            addr: 0,
        };
        assert!(axes.add(motor, model2).is_err());
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        poll_loop.run_startup_pass();
        assert_eq!(*polls.lock().unwrap(), 0);
    }

    /// A stop whose driver sets `writes` on the axis.
    struct SetsOnStop {
        writes: Vec<StatusWrite>,
        set: Vec<StatusWrite>,
    }

    impl AsynMotor for SetsOnStop {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            self.set = self.writes.clone();
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::NONE
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            *status = MotorStatus::default();
            Ok(())
        }
        fn take_status_writes(&mut self) -> Vec<StatusWrite> {
            std::mem::take(&mut self.set)
        }
    }

    /// Each set that changes C's status_ raises statusChanged_, so a write
    /// setting a bit and clearing it again posts the status it left
    /// (asynMotorAxis.cpp:250-264, :316-322).
    #[test]
    fn a_write_changing_the_status_and_back_posts() {
        let stop = |writes: Vec<StatusWrite>| {
            let mut poll_loop = poller_on(Arc::new(Mutex::new(SetsOnStop {
                writes,
                set: Vec::new(),
            })));
            let seq = poll_loop.axes[0].places[0].records().stamp();
            let trace = Arc::new(MotorTrace::with_user(TraceUser::Asyn {
                port: String::new(),
                addr: 0,
            }));
            now(poll_loop.execute(
                0,
                0,
                ToAxis::from(CommandBatch {
                    trace,
                    record: None,
                    commands: vec![MotorCommand::Stop { acceleration: 1.0 }],
                }),
                Instant::now(),
            ));
            poll_loop.axes[0].places[0].records().stamp() - seq
        };
        assert_eq!(stop(vec![StatusWrite::Done(false)]), 0);
        assert_eq!(
            stop(vec![StatusWrite::Done(true), StatusWrite::Done(false)]),
            1
        );
    }

    /// C's first pass polls every axis in the list when it takes the lock
    /// (asynMotorController.cpp:648-658), so an axis created before the
    /// poller thread got there is polled by the startup pass.
    #[test]
    fn an_axis_added_before_the_startup_pass_is_polled_by_it() {
        let controller = crate::builder::ControllerBuilder::new();
        let axes = controller.axes();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        let motor = EarlyReturn {
            polls: [Ok(at(3.0))].into(),
            limit: 0.0,
        };
        let user = TraceUser::Asyn {
            port: String::new(),
            addr: 0,
        };
        let add = std::thread::spawn(move || axes.add(Arc::new(Mutex::new(motor)), user));
        while poll_loop.joining.as_ref().unwrap().is_empty() {
            std::thread::sleep(Duration::from_millis(1));
        }
        poll_loop.run_startup_pass();
        let status = poll_loop.axes.first().map(|a| a.last_status());
        if let Ok(joining) = poll_loop.joining.as_mut().unwrap().try_recv() {
            poll_loop.join(joining);
        }
        add.join().unwrap().unwrap();
        assert_eq!(status.map(|s| s.position()), Some(3.0));
    }

    struct EarlyReturn {
        polls: std::collections::VecDeque<Result<MotorStatus, MotorStatus>>,
        limit: f64,
    }

    impl AsynMotor for EarlyReturn {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::NONE
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            self.limit += 1.0;
            let polled = self.polls.pop_front().unwrap();
            *status = polled.clone().unwrap_or_else(|left| left);
            polled.map(|_| ()).map_err(|_| AsynError::Status {
                status: AsynStatus::Error,
                message: "failed".into(),
            })
        }
        fn take_port_sets(&mut self) -> PortSets {
            let mut sets = PortSets::default();
            sets.axis(
                crate::controller_port::index::HIGH_LIMIT,
                asyn_rs::param::ParamValue::Float64(self.limit),
            );
            sets
        }
    }

    /// C's poller makes no callParamCallbacks of its own (asynMotorController
    /// .cpp:658): a poll returning before its own leaves what it set, status
    /// and parameters alike, to the next one.
    #[test]
    fn a_poll_returning_early_leaves_its_sets_to_the_next_callback() {
        use crate::controller_port::index;
        let port = "PLEARLY";
        let gate = epics_base_rs::runtime::interrupt_accept::InterruptGate::new();
        let handle = crate::devices::register_controller_port(&gate, port, 1, ()).unwrap();
        let motor = EarlyReturn {
            polls: [Ok(at(0.0)), Ok(at(0.0)), Err(at(2.0)), Ok(at(2.0))].into(),
            limit: 0.0,
        };
        let mut controller = crate::builder::ControllerBuilder::new();
        let user = TraceUser::Asyn {
            port: port.into(),
            addr: 0,
        };
        let axis = controller.axis(Arc::new(Mutex::new(motor)), user).axis;
        crate::devices::register_axis(axis).unwrap();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        poll_loop.run_startup_pass();
        open_past_boot_flush(&handle, &gate);
        let read = |reason| handle.read_float64_blocking(reason, 0).unwrap();
        let (_sub, mut limits) = handle
            .interrupts()
            .register_interrupt_user(
                asyn_rs::interrupt::InterruptFilter {
                    reason: Some(index::HIGH_LIMIT),
                    addr: Some(0),
                    ..Default::default()
                },
                16,
            )
            .unwrap();
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_time()
            .build()
            .unwrap();
        // The mailbox keeps the latest post; none within the wait is `None`.
        let mut posted = || {
            rt.block_on(async {
                tokio::time::timeout(std::time::Duration::from_millis(50), limits.recv()).await
            })
            .ok()
            .flatten()
            .map(|iv| match iv.value {
                asyn_rs::param::ParamValue::Float64(v) => v,
                other => panic!("{other:?}"),
            })
        };
        // After the startup poll's.
        now(poll_loop.poller_pass(false));
        assert_eq!(read(index::HIGH_LIMIT), 2.0);
        assert_eq!(read(index::POSITION), 0.0);
        assert!(posted().is_some());
        now(poll_loop.poller_pass(false));
        assert_eq!(
            read(index::POSITION),
            2.0,
            "C getDoubleParam reads the status it left"
        );
        assert_eq!(
            read(index::HIGH_LIMIT),
            3.0,
            "C getDoubleParam reads the failed poll's own"
        );
        assert_eq!(posted(), None, "and no callback posts it");
        now(poll_loop.poller_pass(false));
        assert_eq!(read(index::HIGH_LIMIT), 4.0);
        assert_eq!(read(index::POSITION), 2.0);
        assert_eq!(posted(), Some(4.0));
    }

    /// A poll's or a write's own parameters post with its status when it
    /// changed, and in the bare callParamCallbacks when it did not
    /// (phytronAxisMotor.cpp:2084-2088, asynMotorController.cpp:319).
    #[test]
    fn a_poll_or_write_s_parameters_post_whether_or_not_its_status_changed() {
        use crate::controller_port::index;
        let port = "PLPOLLSETS";
        let gate = epics_base_rs::runtime::interrupt_accept::InterruptGate::new();
        let handle = crate::devices::register_controller_port(&gate, port, 1, ()).unwrap();
        let moving = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let limit = Arc::new(Mutex::new(1.0));
        let motor = PollSets {
            moving: Arc::clone(&moving),
            limit: Arc::clone(&limit),
        };
        let mut controller = crate::builder::ControllerBuilder::new();
        let user = TraceUser::Asyn {
            port: port.into(),
            addr: 0,
        };
        let axis = controller.axis(Arc::new(Mutex::new(motor)), user).axis;
        crate::devices::register_axis(axis).unwrap();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        let read = || handle.read_float64_blocking(index::HIGH_LIMIT, 0).unwrap();

        *limit.lock().unwrap() = 3.0;
        now(poll_loop.poller_pass(false));
        assert_eq!(read(), 3.0, "unchanged status");
        *limit.lock().unwrap() = 4.0;
        moving.store(true, std::sync::atomic::Ordering::SeqCst);
        now(poll_loop.poller_pass(false));
        assert_eq!(read(), 4.0, "changed status");
        *limit.lock().unwrap() = 5.0;
        let trace = Arc::new(MotorTrace::with_user(TraceUser::Asyn {
            port: port.into(),
            addr: 0,
        }));
        let write = |command| {
            ToAxis::from(CommandBatch {
                trace: Arc::clone(&trace),
                record: None,
                commands: vec![command],
            })
        };
        now(poll_loop.execute(0, 0, write(MotorCommand::Poll), Instant::now()));
        assert_eq!(read(), 5.0, "GET_INFO");
        *limit.lock().unwrap() = 6.0;
        now(poll_loop.execute(
            0,
            0,
            write(MotorCommand::Stop { acceleration: 1.0 }),
            Instant::now(),
        ));
        assert_eq!(read(), 6.0, "write leaving the status");
        *limit.lock().unwrap() = 7.0;
        let move_to = MotorCommand::MoveAbsolute {
            position: 1.0,
            min_velocity: 0.0,
            velocity: 1.0,
            acceleration: 1.0,
        };
        now(poll_loop.execute(0, 0, write(move_to), Instant::now()));
        assert_eq!(read(), 7.0, "write changing the status");
    }

    /// Records its closed-loop calls and moves; moving while `moving` is.
    struct Powered {
        calls: Arc<Mutex<Vec<&'static str>>>,
        moving: Arc<std::sync::atomic::AtomicBool>,
    }

    impl AsynMotor for Powered {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            self.calls.lock().unwrap().push("move");
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_closed_loop(&mut self, _: &AsynUser, enable: bool) -> AsynResult<()> {
            self.calls
                .lock()
                .unwrap()
                .push(if enable { "on" } else { "off" });
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::PROBLEM_AND_COMMS_ERROR
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            let moving = self.moving.load(std::sync::atomic::Ordering::SeqCst);
            *status = MotorStatus {
                moving,
                done: !moving,
                ..MotorStatus::default()
            };
            Ok(())
        }
    }

    struct PowerRig {
        poll_loop: MotorPollLoop,
        calls: Arc<Mutex<Vec<&'static str>>>,
        moving: Arc<std::sync::atomic::AtomicBool>,
        _handle: asyn_rs::port_handle::PortHandle,
        _gate: Gate,
    }

    impl PowerRig {
        /// Axis 0 of controller port `port`, MOTOR_POWER_AUTO_ONOFF `auto`
        /// and MOTOR_POWER_OFF_DELAY `off_delay` seconds.
        fn new(port: &str, auto: i32, off_delay: f64) -> Self {
            Self::started(port, auto, off_delay, false)
        }

        /// Auto power on with no delay, the axis moving at the startup pass.
        fn moving_at_startup(port: &str) -> Self {
            Self::started(port, 1, 0.0, true)
        }

        fn started(port: &str, auto: i32, off_delay: f64, moving_at_startup: bool) -> Self {
            use crate::controller_port::index;
            let gate = epics_base_rs::runtime::interrupt_accept::InterruptGate::new();
            let handle = crate::devices::register_controller_port(&gate, port, 1, ()).unwrap();
            let calls = Arc::default();
            let moving = Arc::new(std::sync::atomic::AtomicBool::new(moving_at_startup));
            let motor = Powered {
                calls: Arc::clone(&calls),
                moving: Arc::clone(&moving),
            };
            let mut controller = crate::builder::ControllerBuilder::new();
            let user = TraceUser::Asyn {
                port: port.into(),
                addr: 0,
            };
            let axis = controller.axis(Arc::new(Mutex::new(motor)), user).axis;
            crate::devices::register_axis(axis).unwrap();
            handle
                .write_int32_blocking(index::POWER_AUTO_ONOFF, 0, auto)
                .unwrap();
            handle
                .write_float64_blocking(index::POWER_OFF_DELAY, 0, off_delay)
                .unwrap();
            let mut poll_loop = controller.build(SCAN, SCAN, 0);
            poll_loop.run_startup_pass();
            Self {
                poll_loop,
                calls,
                moving,
                _handle: handle,
                _gate: gate,
            }
        }

        /// A move written to the port, C `writeFloat64(motorMoveAbs_)`.
        fn move_axis(&mut self, port: &str) {
            let trace = Arc::new(MotorTrace::with_user(TraceUser::Asyn {
                port: port.into(),
                addr: 0,
            }));
            now(self.poll_loop.execute(
                0,
                0,
                ToAxis::from(CommandBatch {
                    trace,
                    record: None,
                    commands: vec![MotorCommand::MoveAbsolute {
                        position: 5.0,
                        min_velocity: 0.0,
                        velocity: 1.0,
                        acceleration: 1.0,
                    }],
                }),
                Instant::now(),
            ));
        }

        /// A poller pass with the axis `moving`.
        fn pass(&mut self, moving: bool) {
            self.moving
                .store(moving, std::sync::atomic::Ordering::SeqCst);
            now(self.poll_loop.poller_pass(false));
        }

        fn calls(&self) -> Vec<&'static str> {
            self.calls.lock().unwrap().clone()
        }
    }

    // C writeFloat64 powers the axis on before a move, and the poller powers
    // it off once the move ends (asynMotorController.cpp:291-295, :655-683).
    #[test]
    fn auto_power_powers_on_before_a_move_and_off_after_it_ends() {
        let mut rig = PowerRig::new("autoPowerOnOff", 1, 0.0);
        rig.move_axis("autoPowerOnOff");
        assert_eq!(rig.calls(), ["on", "move"]);
        rig.pass(true);
        assert_eq!(rig.calls(), ["on", "move"]);
        rig.pass(false);
        assert_eq!(rig.calls(), ["on", "move", "off"]);
        rig.pass(false);
        assert_eq!(rig.calls(), ["on", "move", "off"]);
    }

    #[test]
    fn auto_power_off_waits_for_the_off_delay_after_the_move_ends() {
        let mut rig = PowerRig::new("autoPowerDelay", 1, 0.05);
        rig.pass(true);
        rig.pass(false);
        assert!(rig.calls().is_empty());
        std::thread::sleep(Duration::from_millis(60));
        rig.pass(false);
        assert_eq!(rig.calls(), ["off"]);
    }

    // The startup pass marks a moving axis as C's poller does, whatever the
    // auto power then (asynMotorController.cpp:660-662).
    #[test]
    fn an_axis_moving_at_startup_powers_off_when_its_move_ends() {
        let mut rig = PowerRig::moving_at_startup("autoPowerStartup");
        rig.pass(false);
        assert_eq!(rig.calls(), ["off"]);
    }

    #[test]
    fn without_auto_power_the_axis_power_is_left_alone() {
        let mut rig = PowerRig::new("autoPowerUnset", 0, 0.0);
        rig.move_axis("autoPowerUnset");
        rig.pass(true);
        rig.pass(false);
        assert_eq!(rig.calls(), ["move"]);
    }

    /// A poller on axis 0 of a [`Hooked`] controller port `port`, at rest,
    /// whose later polls answer from `script`, and the port's interruptAccept,
    /// still closed.
    fn hooked_poller(
        port: &str,
        script: Vec<MotorStatus>,
    ) -> (MotorPollLoop, asyn_rs::port_handle::PortHandle, Gate) {
        let gate = epics_base_rs::runtime::interrupt_accept::InterruptGate::new();
        let handle = crate::devices::register_controller_port(&gate, port, 1, Hooked).unwrap();
        let (_poll_tx, poll) = mpsc::channel(1);
        let (_tx, commands) = mpsc::unbounded_channel();
        let script = std::iter::once(MotorStatus::default()).chain(script);
        let motor: Arc<Mutex<dyn AsynMotor>> =
            Arc::new(Mutex::new(Script(script.map(Some).collect())));
        let mut poll_loop = MotorPollLoop::new(
            PollerInbox { poll, commands },
            motor,
            AxisSubscribers::new(),
            SCAN,
            SCAN,
            0,
        );
        poll_loop.run_startup_pass();
        let poll = poll_loop.controller_poll.clone();
        poll_loop.axes[0].mirror_to(port, 0, poll);
        (poll_loop, handle, gate)
    }

    fn write_stop(poll_loop: &mut MotorPollLoop, port: &str) {
        now(poll_loop.execute(
            0,
            0,
            ToAxis::from(CommandBatch {
                trace: Arc::new(MotorTrace::new(port, 0)),
                record: None,
                commands: vec![MotorCommand::Stop { acceleration: 1.0 }],
            }),
            Instant::now(),
        ));
    }

    #[test]
    fn a_velocity_move_is_jog_and_a_jvel_retune_jog_velocity() {
        let jog = MotorCommand::MoveVelocity {
            min_velocity: 0.0,
            velocity: -3.0,
            acceleration: 1.0,
        };
        assert_eq!(build_trans_calls(&jog), [(12, -3.0)]);
        let retune = MotorCommand::JogVelocity {
            min_velocity: 0.0,
            velocity: -3.0,
            acceleration: 1.0,
        };
        assert_eq!(build_trans_calls(&retune), [(21, -3.0)]);
    }

    #[test]
    fn a_hook_set_status_bit_stays_until_the_driver_changes_it() {
        let comms_error = MotorStatus {
            comms_error: true,
            ..at(2.0)
        };
        let script = vec![at(1.0), comms_error, at(3.0)];
        let (mut poll_loop, handle, _) = hooked_poller("PLHOOKBIT", script);
        write_stop(&mut poll_loop, "PLHOOKBIT");
        now(poll_loop.poller_pass(false));
        assert_eq!(comms(&handle), Some(1), "a new status leaves it");
        now(poll_loop.poller_pass(false));
        now(poll_loop.poller_pass(false));
        assert_eq!(comms(&handle), Some(0), "the driver's own clear");
    }

    /// IMS's shape: COMMS_ERROR is set on the controller's params by the
    /// driver (ImsMDrivePlusMotorController.cpp:403-406), never from MSTA.
    struct OwnsComms(Script);

    impl AsynMotor for OwnsComms {
        fn move_absolute(
            &mut self,
            u: &AsynUser,
            p: f64,
            a: f64,
            b: f64,
            c: f64,
        ) -> AsynResult<()> {
            AsynMotor::move_absolute(&mut self.0, u, p, a, b, c)
        }
        fn move_relative(
            &mut self,
            u: &AsynUser,
            p: f64,
            a: f64,
            b: f64,
            c: f64,
        ) -> AsynResult<()> {
            AsynMotor::move_relative(&mut self.0, u, p, a, b, c)
        }
        fn home(&mut self, u: &AsynUser, a: f64, b: f64, c: f64, f: bool) -> AsynResult<()> {
            AsynMotor::home(&mut self.0, u, a, b, c, f)
        }
        fn stop(&mut self, u: &AsynUser, a: f64) -> AsynResult<()> {
            AsynMotor::stop(&mut self.0, u, a)
        }
        fn set_position(&mut self, u: &AsynUser, p: f64) -> AsynResult<()> {
            AsynMotor::set_position(&mut self.0, u, p)
        }
        fn poll_failure(&self) -> PollFailure {
            AsynMotor::poll_failure(&self.0)
        }
        fn poll(&mut self, u: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            AsynMotor::poll(&mut self.0, u, status)
        }
        fn param_owned_msta_bits(&self) -> u32 {
            crate::flags::MstaFlags::COMM_ERR.bits()
        }
    }

    #[test]
    fn a_driver_owned_status_bit_is_never_mirrored_from_the_status() {
        use crate::controller_port::index::STATUS_COMMS_ERROR;
        use asyn_rs::param::ParamValue;
        use asyn_rs::request::ParamSetValue;
        let port = "PLOWNBIT";
        let gate = epics_base_rs::runtime::interrupt_accept::InterruptGate::new();
        let handle = crate::devices::register_controller_port(&gate, port, 1, ()).unwrap();
        let set = ParamSetValue::new(STATUS_COMMS_ERROR, 0, ParamValue::Int32(1));
        handle.set_params_and_notify_blocking(0, vec![set]).unwrap();
        let (_poll_tx, poll) = mpsc::channel(1);
        let (_tx, commands) = mpsc::unbounded_channel();
        let cleared = MotorStatus {
            comms_error: false,
            ..at(2.0)
        };
        let script = [MotorStatus::default(), at(1.0), cleared].map(Some);
        let motor: Arc<Mutex<dyn AsynMotor>> =
            Arc::new(Mutex::new(OwnsComms(Script(script.into_iter().collect()))));
        let mut poll_loop = MotorPollLoop::new(
            PollerInbox { poll, commands },
            motor,
            AxisSubscribers::new(),
            SCAN,
            SCAN,
            0,
        );
        let poll = poll_loop.controller_poll.clone();
        poll_loop.axes[0].mirror_to(port, 0, poll);
        now(poll_loop.poller_pass(false));
        assert_eq!(comms(&handle), Some(1), "the first post leaves it");
        now(poll_loop.poller_pass(false));
        assert_eq!(comms(&handle), Some(1));
    }

    fn comms(handle: &asyn_rs::port_handle::PortHandle) -> Option<i32> {
        handle
            .read_int32_blocking(crate::controller_port::index::STATUS_COMMS_ERROR, 0)
            .ok()
    }

    /// Axis 0's COMMS_ERROR callbacks on controller port `handle` from the
    /// moment `gate` opened and the port's one-shot flush ran. That flush is
    /// on its own thread, as C's `callbackThread::run` (asynPortDriver.cpp:
    /// 923-937), so it would post whatever was set by the time it got there.
    fn comms_posts(
        handle: &asyn_rs::port_handle::PortHandle,
        gate: &Gate,
    ) -> (
        asyn_rs::interrupt::InterruptSubscription,
        asyn_rs::interrupt::InterruptReceiver,
    ) {
        use crate::controller_port::index::STATUS_COMMS_ERROR;
        // A marker only that flush can post.
        let marker = asyn_rs::request::ParamSetValue::new(
            STATUS_COMMS_ERROR,
            0,
            asyn_rs::param::ParamValue::Int32(0),
        );
        handle.set_params_blocking(0, vec![marker]).unwrap();
        // A callParamCallbacks already queued (the startup pass's flush,
        // register_axis's) must run while the gate is shut, or its post is
        // taken for the gate's flush, which then lands after the test's write.
        settle(handle);
        let (sub, mut rx) = handle
            .interrupts()
            .register_interrupt_user(
                asyn_rs::interrupt::InterruptFilter {
                    reason: Some(STATUS_COMMS_ERROR),
                    addr: Some(0),
                    ..Default::default()
                },
                0,
            )
            .unwrap();
        gate.set(true);
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_time()
            .build()
            .unwrap();
        let flushed =
            rt.block_on(async { tokio::time::timeout(Duration::from_secs(10), rx.recv()).await });
        assert!(
            matches!(
                flushed,
                Ok(Some(asyn_rs::interrupt::InterruptValue {
                    value: asyn_rs::param::ParamValue::Int32(0),
                    ..
                }))
            ),
            "the one-shot flush: {flushed:?}"
        );
        (sub, rx)
    }

    /// The port's actor has run everything sent to it so far.
    fn settle(handle: &asyn_rs::port_handle::PortHandle) {
        handle
            .with_driver_blocking::<crate::controller_port::ControllerPort<Hooked>, _>(|_| ())
            .unwrap();
    }

    /// The COMMS_ERROR last posted since the last look, if one was.
    fn posted(
        handle: &asyn_rs::port_handle::PortHandle,
        rx: &mut asyn_rs::interrupt::InterruptReceiver,
    ) -> Option<i32> {
        settle(handle);
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_time()
            .build()
            .unwrap();
        let iv = rt.block_on(async { tokio::time::timeout(Duration::ZERO, rx.recv()).await });
        match iv.ok()??.value {
            asyn_rs::param::ParamValue::Int32(v) => Some(v),
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn a_hook_set_waits_for_the_next_poll_pass() {
        let (mut poll_loop, handle, gate) =
            hooked_poller("PLHOOKPASS", vec![MotorStatus::default()]);
        let (_sub, mut rx) = comms_posts(&handle, &gate);
        write_stop(&mut poll_loop, "PLHOOKPASS");
        assert_eq!(posted(&handle, &mut rx), None, "set, not yet called back");
        assert_eq!(comms(&handle), Some(1), "set in the parameter library");
        now(poll_loop.poller_pass(false));
        assert_eq!(posted(&handle, &mut rx), Some(1));
    }

    /// A driver whose move waits on the test and leaves OWN=1 on the port,
    /// and whose poll leaves OWN=2.
    struct Racing {
        entered: std::sync::mpsc::Sender<()>,
        release: Mutex<std::sync::mpsc::Receiver<()>>,
        own: i32,
    }

    impl AsynMotor for Racing {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            self.entered.send(()).unwrap();
            self.release.lock().unwrap().recv().unwrap();
            self.own = 1;
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::PROBLEM_AND_COMMS_ERROR
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            self.own = 2;
            *status = MotorStatus::default();
            Ok(())
        }
        fn take_port_sets(&mut self) -> PortSets {
            let mut sets = PortSets::default();
            let own = crate::controller_port::BASE_PARAMS.len();
            sets.axis(own, asyn_rs::param::ParamValue::Int32(self.own));
            sets
        }
    }

    struct Own;

    impl crate::controller_port::ControllerParams for Own {
        const INTERFACE_MASK: asyn_rs::port::InterfaceMask = asyn_rs::port::InterfaceMask::NONE;
        const INTERRUPT_MASK: asyn_rs::port::InterfaceMask = asyn_rs::port::InterfaceMask::NONE;

        fn create_params(&mut self, base: &mut asyn_rs::port::PortDriverBase) -> AsynResult<()> {
            base.create_param("OWN", asyn_rs::param::ParamType::Int32)?;
            Ok(())
        }
    }

    /// Once either lock is free, a newer reading or a command may take its
    /// place in the queue. The report is stalled as the channel, which no
    /// poller takes from, allocates a message's place.
    #[test]
    fn a_report_is_queued_before_its_locks_are_let_go() {
        use std::sync::TryLockError::WouldBlock;

        const ROOM: usize = 32;
        let motor = Arc::new(Mutex::new(crate::sim_motor::SimMotor::new()));
        let mut controller = crate::builder::ControllerBuilder::new();
        let user = TraceUser::Asyn {
            port: "PLREPORTLOCKS".into(),
            addr: 0,
        };
        let axis = controller.axis(motor.clone(), user).axis;
        let reporter = axis.status_reporter(&motor).unwrap();
        let poll_loop = controller.build(SCAN, SCAN, 0);
        let gate = alloc_count::stall::Gate::leaked();
        let driver = std::thread::spawn(move || {
            let message = size_of::<Sent>();
            gate.arm_this_thread_within(message..2 * message);
            (0..=ROOM).all(|_| reporter.report(|_| Some(MotorStatus::default())))
        });
        gate.wait_stalled("no report allocated");
        let axis_held = matches!(motor.try_lock(), Err(WouldBlock));
        let controller = &poll_loop.controller_poll.lock;
        let controller_held = matches!(controller.try_lock(), Err(WouldBlock));
        gate.release();
        assert!(driver.join().unwrap());
        assert!(
            axis_held && controller_held,
            "{axis_held} {controller_held}"
        );
    }

    /// A record's init waits for the commands it queued, which nobody runs
    /// once the poller ended in the one before them.
    #[test]
    fn an_init_queued_behind_a_driver_s_panic_is_let_go() {
        let port = "PLINITBEHIND";
        let gate = epics_base_rs::runtime::interrupt_accept::InterruptGate::new();
        crate::devices::register_controller_port(&gate, port, 1, ()).unwrap();
        let (entered_tx, entered) = std::sync::mpsc::channel();
        let (release, release_rx) = std::sync::mpsc::channel();
        let motor: Arc<Mutex<dyn AsynMotor>> = Arc::new(Mutex::new(Racing {
            entered: entered_tx,
            release: Mutex::new(release_rx),
            own: 0,
        }));
        let mut controller = crate::builder::ControllerBuilder::new();
        let user = TraceUser::Asyn {
            port: port.into(),
            addr: 0,
        };
        crate::devices::register_axis(controller.axis(motor, user).axis).unwrap();
        let (mut moving, _support, _moves) = bind_motor_record(port, 0);
        let (mut initialising, _init_support, _reads) = bind_motor_record(port, 0);
        let poll_loop = controller.build(SCAN, SCAN, 0);
        let requests = poll_loop.requests.0.clone();
        let _poller = poll_loop.start();
        moving.send_special(vec![move_to(1.0)]);
        entered.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        let (ran_tx, ran) = std::sync::mpsc::channel();
        std::thread::spawn(move || ran_tx.send(initialising.send_init(move_to(2.0))));
        let give_up = deadline_from_now(fact_budget::FACT_BUDGET);
        while requests.lock().waiting.is_empty() {
            assert!(Instant::now() < give_up, "the init sent nothing");
            std::thread::yield_now();
        }
        // The driver panics on the gone sender.
        drop(release);
        assert_eq!(ran.recv_timeout(fact_budget::FACT_BUDGET), Ok(true));
    }

    /// A port poll that waits on the lock a poller's write holds runs after
    /// the write's sets land, as C's lock orders them.
    #[test]
    fn a_port_poll_waiting_on_a_poller_write_lands_after_its_sets() {
        let port = "PLWRITERACE";
        let gate = epics_base_rs::runtime::interrupt_accept::InterruptGate::new();
        let handle = crate::devices::register_controller_port(&gate, port, 1, Own).unwrap();
        let (entered_tx, entered) = std::sync::mpsc::channel();
        let (release, release_rx) = std::sync::mpsc::channel();
        let motor: Arc<Mutex<dyn AsynMotor>> = Arc::new(Mutex::new(Racing {
            entered: entered_tx,
            release: Mutex::new(release_rx),
            own: 0,
        }));
        let mut controller = crate::builder::ControllerBuilder::new();
        let user = TraceUser::Asyn {
            port: port.into(),
            addr: 0,
        };
        crate::devices::register_axis(controller.axis(motor, user).axis).unwrap();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        let writer = std::thread::spawn(move || {
            let command = MotorCommand::MoveAbsolute {
                position: 1.0,
                min_velocity: 0.0,
                velocity: 1.0,
                acceleration: 1.0,
            };
            now(poll_loop.execute(
                0,
                0,
                ToAxis::from(CommandBatch {
                    trace: Arc::new(MotorTrace::new(port, 0)),
                    record: None,
                    commands: vec![command],
                }),
                Instant::now(),
            ));
        });
        entered.recv_timeout(Duration::from_secs(5)).unwrap();
        let update = {
            let handle = handle.clone();
            std::thread::spawn(move || {
                handle.write_int32_blocking(crate::controller_port::index::UPDATE_STATUS, 0, 1)
            })
        };
        // The port's thread is now waiting on the write's lock.
        std::thread::sleep(Duration::from_millis(200));
        release.send(()).unwrap();
        writer.join().unwrap();
        update.join().unwrap().unwrap();
        let own = crate::controller_port::BASE_PARAMS.len();
        assert_eq!(handle.read_int32_blocking(own, 0).unwrap(), 2);
    }

    #[test]
    fn a_hook_set_rides_the_next_write_callback() {
        let (mut poll_loop, handle, gate) =
            hooked_poller("PLHOOKWRITE", vec![MotorStatus::default()]);
        let (_sub, mut rx) = comms_posts(&handle, &gate);
        write_stop(&mut poll_loop, "PLHOOKWRITE");
        write_stop(&mut poll_loop, "PLHOOKWRITE");
        assert_eq!(
            posted(&handle, &mut rx),
            Some(1),
            "the second write's posts the first's"
        );
        now(poll_loop.poller_pass(false));
        assert_eq!(posted(&handle, &mut rx), Some(2));
    }

    #[test]
    fn a_hook_set_rides_the_next_port_write_callback() {
        let (mut poll_loop, handle, gate) =
            hooked_poller("PLHOOKPORT", vec![MotorStatus::default()]);
        let (motor_tx, _commands) = mpsc::unbounded_channel();
        let (poll_tx, _polls) = mpsc::channel(1);
        crate::devices::register_axis(crate::device_support::MotorAxis::new(
            TraceUser::Asyn {
                port: "PLHOOKPORT".into(),
                addr: 0,
            },
            Arc::new(Mutex::new(Script(Default::default()))),
            SCAN,
            poll_tx,
            motor_tx,
            AxisSubscribers::new(),
        ))
        .unwrap();
        let (_sub, mut rx) = comms_posts(&handle, &gate);
        write_stop(&mut poll_loop, "PLHOOKPORT");
        assert_eq!(posted(&handle, &mut rx), None);
        handle
            .write_float64_blocking(crate::controller_port::index::REC_RESOLUTION, 0, 0.5)
            .unwrap();
        assert_eq!(
            posted(&handle, &mut rx),
            Some(1),
            "the port's callParamCallbacks posts the axis write's"
        );
    }

    /// A model-1 axis at rest at 0 whose driver answers from `script`, and
    /// the script's handle to count the polls left.
    fn model1_task(script: Vec<Option<MotorStatus>>) -> (MotorPollLoop, Arc<Mutex<Script>>) {
        let script = Arc::new(Mutex::new(Script(script.into())));
        (model1_task_on(script.clone()), script)
    }

    fn model1_task_on(motor: Arc<Mutex<dyn Model1Motor>>) -> MotorPollLoop {
        let (_poll_tx, poll) = mpsc::channel(1);
        let (_tx, commands) = mpsc::unbounded_channel();
        let controller = SharedControllerPoll::default();
        let place = Place::with_inlet(&controller, poll, Some(commands), AxisSubscribers::new());
        let axis = Axis::task(place, motor);
        let poll_loop = MotorPollLoop::motor_task(vec![axis], SCAN, controller);
        poll_loop.axes[0].places[0]
            .records()
            .set_status(MotorStatus::default());
        poll_loop
    }

    /// Answers each poll from its list; an `Err` fails the poll raising
    /// those bits, having left that status.
    struct Failing {
        polls: std::collections::VecDeque<Result<MotorStatus, (PollFailure, Option<MotorStatus>)>>,
        failure: PollFailure,
    }

    model1_polled_as_asyn!(Failing);

    impl AsynMotor for Failing {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            self.failure
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            match self.polls.pop_front().unwrap() {
                Ok(polled) => {
                    *status = polled;
                    Ok(())
                }
                Err((failure, left)) => {
                    self.failure = failure;
                    if let Some(left) = left {
                        *status = left;
                    }
                    Err(AsynError::Status {
                        status: AsynStatus::Error,
                        message: "failed".into(),
                    })
                }
            }
        }
    }

    fn failing_poller(
        polls: Vec<Result<MotorStatus, (PollFailure, Option<MotorStatus>)>>,
    ) -> MotorPollLoop {
        let polls = std::iter::once(Ok(MotorStatus::default())).chain(polls);
        poller_on(Arc::new(Mutex::new(Failing {
            polls: polls.collect(),
            failure: PollFailure::NONE,
        })))
    }

    /// An asyn poll returning before callParamCallbacks posts nothing, but
    /// what it set leaves `statusChanged_` set: the next poll posts even an
    /// equal status (asynMotorAxis.cpp:255-264, :316-322).
    #[test]
    fn a_status_left_by_an_early_return_posts_with_the_next_poll() {
        let fresh = MotorStatus {
            home: true,
            ..MotorStatus::default()
        };
        let mut poll_loop = failing_poller(vec![
            Err((PollFailure::NONE, Some(fresh.clone()))),
            Ok(fresh.clone()),
        ]);
        let seq = poll_loop.axes[0].places[0].records().stamp();
        now(poll_loop.poller_pass(false));
        assert_eq!(
            poll_loop.axes[0].places[0].records().stamp(),
            seq,
            "the early return posts nothing"
        );
        now(poll_loop.poller_pass(false));
        assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq + 1);
        assert_eq!(poll_loop.axes[0].last_status(), fresh);
    }

    /// The write that follows calls back with statusChanged_ still set, so
    /// it posts the status the early return left (asynMotorController.cpp:
    /// 246, asynMotorAxis.cpp:316-322).
    #[test]
    fn a_status_left_by_an_early_return_posts_with_the_next_write() {
        let fresh = MotorStatus {
            home: true,
            ..MotorStatus::default()
        };
        let mut poll_loop = failing_poller(vec![Err((PollFailure::NONE, Some(fresh.clone())))]);
        let seq = poll_loop.axes[0].places[0].records().stamp();
        now(poll_loop.poller_pass(false));
        assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq);
        let trace = Arc::new(MotorTrace::with_user(TraceUser::Asyn {
            port: String::new(),
            addr: 0,
        }));
        now(poll_loop.execute(
            0,
            0,
            ToAxis::from(CommandBatch {
                trace,
                record: None,
                commands: vec![MotorCommand::Stop { acceleration: 1.0 }],
            }),
            Instant::now(),
        ));
        assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq + 1);
        assert_eq!(poll_loop.axes[0].last_status(), fresh);
    }

    #[test]
    fn a_left_status_equal_to_the_last_sets_nothing_to_post() {
        let mut poll_loop = failing_poller(vec![
            Err((PollFailure::NONE, Some(MotorStatus::default()))),
            Ok(MotorStatus::default()),
        ]);
        let seq = poll_loop.axes[0].places[0].records().stamp();
        now(poll_loop.poller_pass(false));
        now(poll_loop.poller_pass(false));
        assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq);
    }

    /// `*moving` is poll's out-argument, not a parameter: a status that
    /// differs from the last only there changes no `status_` and posts
    /// nothing, polled or failed (asynMotorAxis.cpp:255-264, :316-322).
    #[test]
    fn a_status_differing_only_in_the_pace_posts_nothing() {
        let moving = MotorStatus {
            moving: true,
            ..MotorStatus::default()
        };
        let mut poll_loop = failing_poller(vec![
            Ok(moving.clone()),
            Err((PollFailure::PROBLEM, Some(MotorStatus::default()))),
            Err((PollFailure::PROBLEM, Some(moving))),
        ]);
        let stamp = |poll_loop: &MotorPollLoop| poll_loop.axes[0].places[0].records().stamp();
        let seq = stamp(&poll_loop);
        now(poll_loop.poller_pass(false));
        assert_eq!(stamp(&poll_loop), seq);
        assert!(poll_loop.axes[0].last_status().moving);
        now(poll_loop.poller_pass(false));
        assert_eq!(stamp(&poll_loop), seq + 1);
        now(poll_loop.poller_pass(false));
        assert_eq!(stamp(&poll_loop), seq + 1);
        assert!(poll_loop.axes[0].last_status().moving);
    }

    #[test]
    fn a_failure_raising_bits_posts_them_over_what_it_left() {
        let fresh = MotorStatus {
            home: true,
            ..MotorStatus::default()
        };
        let mut poll_loop =
            failing_poller(vec![Err((PollFailure::COMMS_ERROR, Some(fresh.clone())))]);
        let seq = poll_loop.axes[0].places[0].records().stamp();
        now(poll_loop.poller_pass(false));
        assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq + 1);
        let posted = poll_loop.axes[0].last_status();
        assert!(posted.home && posted.comms_error && !posted.problem);
    }

    /// Sets its status as a C poll its parameters: the high limit on the
    /// first poll; on the next the position and home, then it fails.
    #[derive(Default)]
    struct WritesThenFails {
        polls: u32,
    }

    impl AsynMotor for WritesThenFails {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::PROBLEM
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            self.polls += 1;
            if self.polls == 1 {
                status.high_limit = true;
                return Ok(());
            }
            status.set_position(5.0);
            status.home = true;
            Err(AsynError::Status {
                status: AsynStatus::Error,
                message: "failed".into(),
            })
        }
    }

    /// A C poll bailing to its error label still calls back what it set
    /// before it (AG_UC.cpp:355-389, asynMotorAxis.cpp:316-322): the post
    /// carries those sets over what the last poll left, and the failure's
    /// bit.
    #[test]
    fn a_failed_poll_posts_what_it_set_before_failing() {
        let mut poll_loop = poller_on(Arc::new(Mutex::new(WritesThenFails::default())));
        let seq = poll_loop.axes[0].places[0].records().stamp();
        now(poll_loop.poller_pass(false));
        assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq + 1);
        let posted = poll_loop.axes[0].last_status();
        assert_eq!(posted.position(), 5.0, "{posted:?}");
        assert!(
            posted.home && posted.high_limit && posted.problem,
            "{posted:?}"
        );
    }

    /// Sets one status field per poll: the high limit on the first, the
    /// position after.
    #[derive(Default)]
    struct FieldWriter {
        polls: u32,
    }

    impl AsynMotor for FieldWriter {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::PROBLEM
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            self.polls += 1;
            if self.polls == 1 {
                status.high_limit = true;
            } else {
                status.set_position(7.0);
            }
            Ok(())
        }
    }

    /// A controller port's UPDATE_STATUS polls the axis on the port's
    /// thread into the parameters the poller set, C's one param list
    /// (asynMotorController.cpp:217-222).
    #[test]
    fn a_port_update_status_polls_into_what_the_poller_set() {
        let port = "PLPORTBASE";
        let gate = epics_base_rs::runtime::interrupt_accept::InterruptGate::new();
        let handle = crate::devices::register_controller_port(&gate, port, 1, ()).unwrap();
        let motor: Arc<Mutex<dyn AsynMotor>> = Arc::new(Mutex::new(FieldWriter::default()));
        let mut controller = crate::builder::ControllerBuilder::new();
        let user = TraceUser::Asyn {
            port: port.into(),
            addr: 0,
        };
        crate::devices::register_axis(controller.axis(motor, user).axis).unwrap();
        let mut poll_loop = controller.build(SCAN, SCAN, 0);
        now(poll_loop.poller_pass(false));
        handle
            .write_int32_blocking(crate::controller_port::index::UPDATE_STATUS, 0, 1)
            .unwrap();
        poll_loop.take_posts();
        let status = poll_loop.axes[0].last_status();
        assert!(status.high_limit && status.position() == 7.0, "{status:?}");
    }

    /// C's setIntegerParam and setDoubleParam work on the one param list, so
    /// what a poll starts from has every set on it, in their order; a status
    /// says of a readback it did not set nothing.
    #[test]
    fn a_status_to_poll_into_has_every_waiting_set_on_it() {
        let poll_loop = poller_on(Arc::new(Mutex::new(FieldWriter::default())));
        let first = &poll_loop.axes[0].places[0];
        let held = poll_loop.controller_poll.hold();
        let send = |post| {
            assert!(first.0.requests.send(&first.downgrade(), post));
            first.status(&held)
        };
        let write = |write| ToAxis::Written(Written::new(write, false));
        let status = send(write(AxisWrite {
            fields: vec![
                StatusWrite::Position(3.0),
                StatusWrite::Velocity(2.0),
                StatusWrite::PowerOn(true),
            ],
            ..AxisWrite::default()
        }));
        assert!(status.powered && status.position() == 3.0, "{status:?}");
        let moved = MotorStatus {
            high_limit: true,
            ..MotorStatus::default()
        };
        let status = send(ToAxis::Report(moved.with_position(4.0)));
        assert!(status.high_limit && !status.powered, "{status:?}");
        assert_eq!(status.position(), 4.0);
        assert_eq!(status.readbacks.get(Readback::Velocity), 2.0);
        let status = send(ToAxis::Callback(MotorStatus::default()));
        assert!(!status.high_limit && status.position() == 4.0, "{status:?}");
        let left = MotorStatus::default().with_position(6.0);
        let mut status = send(write(AxisWrite {
            polled: Some(Err(FailedPoll::of(
                PollFailure::PROBLEM_AND_COMMS_ERROR,
                left,
            ))),
            ..AxisWrite::default()
        }));
        assert!(status.problem && status.comms_error, "{status:?}");
        assert_eq!(status.position(), 6.0);
        assert_eq!(status.readbacks.take_sets(), [None; 3]);
    }

    /// A dead controller's polls each set PROBLEM again and leave the same
    /// status: only the first changes C's status_, so only it posts
    /// (ImsMDrivePlusMotorAxis.cpp:483-501, asynMotorAxis.cpp:258-264).
    #[test]
    fn a_repeated_failure_leaving_the_same_status_posts_once() {
        let left = MotorStatus {
            done: false,
            ..MotorStatus::default()
        };
        let mut poll_loop = failing_poller(vec![
            Err((PollFailure::PROBLEM, Some(left.clone()))),
            Err((PollFailure::PROBLEM, Some(left.clone()))),
            Err((PollFailure::PROBLEM, Some(left))),
        ]);
        let seq = poll_loop.axes[0].places[0].records().stamp();
        now(poll_loop.poller_pass(false));
        assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq + 1);
        now(poll_loop.poller_pass(false));
        now(poll_loop.poller_pass(false));
        assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq + 1);
    }

    /// C's startup pass is an ordinary one: the dead controller's first
    /// failure is called back to the not yet bound record and clears
    /// statusChanged_, so the next equal failure posts nothing
    /// (asynMotorController.cpp:630, asynMotorAxis.cpp:316-322).
    #[test]
    fn a_failure_the_startup_pass_called_back_does_not_post_again() {
        let left = || {
            Err((
                PollFailure::PROBLEM,
                Some(MotorStatus {
                    done: false,
                    ..MotorStatus::default()
                }),
            ))
        };
        let mut poll_loop = poller_on(Arc::new(Mutex::new(Failing {
            polls: [left(), left()].into(),
            failure: PollFailure::NONE,
        })));
        let seq = poll_loop.axes[0].places[0].records().stamp();
        assert!(poll_loop.axes[0].last_status().problem);
        now(poll_loop.poller_pass(false));
        assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq);
    }

    /// C MM3000: MS answers and TP misses (RETRY, nothing posted), then MS
    /// misses (COMM_ERR); the COMM_ERR post carries the RETRY pass's MS bits
    /// from `motor_info->status` (drvMM3000.cc:247-266, :379-381).
    #[test]
    fn a_comm_err_post_carries_what_the_retry_pass_left() {
        let fresh = MotorStatus {
            home: true,
            ..at(0.0)
        };
        let polls = [
            Err((PollFailure::NONE, Some(fresh.clone()))),
            Err((PollFailure::PROBLEM_AND_COMMS_ERROR, None)),
        ];
        let mut poll_loop = model1_task_on(Arc::new(Mutex::new(Failing {
            polls: polls.into(),
            failure: PollFailure::NONE,
        })));
        send_move(&mut poll_loop);
        let seq = poll_loop.axes[0].places[0].records().stamp();
        now(poll_loop.timed_pass());
        assert_eq!(
            poll_loop.axes[0].places[0].records().stamp(),
            seq,
            "RETRY posts nothing"
        );
        now(poll_loop.timed_pass());
        assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq + 1);
        let posted = poll_loop.axes[0].last_status();
        assert!(posted.home, "{posted:?}");
        assert!(posted.comms_error && posted.problem && posted.done);
    }

    /// The end is the loop's own word: the record takes it from no poll.
    #[test]
    fn a_replaced_model1_move_ends_after_a_poll_that_failed_quietly() {
        let mut poll_loop = model1_task_on(Arc::new(Mutex::new(Failing {
            polls: [Err((PollFailure::NONE, Some(at(1.0))))].into(),
            failure: PollFailure::NONE,
        })));
        let (record, _, reads) = bind_accepting(&poll_loop, &Arc::default());
        send_move(&mut poll_loop);
        let Driver::Task {
            held: Some(held), ..
        } = &mut poll_loop.axes[0].driver
        else {
            unreachable!()
        };
        held.sender = Some((0, record));
        now(poll_loop.timed_pass());
        assert!(poll_loop.axes[0].last_status().readbacks.bailed);
        send_move(&mut poll_loop);
        let end = reads.take().pop().flatten().unwrap();
        assert_eq!((end.done, end.readbacks.bailed), (true, false));
    }

    fn send_move(poll_loop: &mut MotorPollLoop) {
        send(
            poll_loop,
            MotorCommand::MoveAbsolute {
                position: 5.0,
                min_velocity: 0.0,
                velocity: 1.0,
                acceleration: 1.0,
            },
        );
    }

    fn send(poll_loop: &mut MotorPollLoop, command: MotorCommand) {
        send_at(poll_loop, command, Instant::now());
    }

    /// `command` alone, as the message the wake at `tick` processes.
    fn send_at(poll_loop: &mut MotorPollLoop, command: MotorCommand, tick: Instant) {
        let trace = Arc::new(MotorTrace::with_user(TraceUser::Model1 {
            device: "devHeld",
            card: 0,
            signal: 0,
        }));
        now(poll_loop.execute(
            0,
            0,
            ToAxis::from(CommandBatch {
                trace,
                record: None,
                commands: vec![command],
            }),
            tick,
        ));
    }

    /// motordrvCom sends a MOTION or VELOCITY message with no callback
    /// (motordrvCom.cc:396-438): the record hears of the move only from the
    /// held move's next query.
    #[test]
    fn a_model1_move_or_jog_posts_nothing() {
        for command in [
            MotorCommand::MoveAbsolute {
                position: 5.0,
                min_velocity: 0.1,
                velocity: 1.0,
                acceleration: 1.0,
            },
            MotorCommand::MoveVelocity {
                min_velocity: 0.1,
                velocity: 1.0,
                acceleration: 1.0,
            },
        ] {
            let (mut poll_loop, _) = model1_task(vec![]);
            let seq = poll_loop.axes[0].places[0].records().stamp();
            send(&mut poll_loop, command);
            assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq);
        }
    }

    /// A card that refuses every move.
    struct Refusing;

    impl Model1Motor for Refusing {
        fn set_velocity(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_vel_base(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_accel(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn move_absolute(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Err(AsynError::Status {
                status: AsynStatus::Error,
                message: "refused".into(),
            })
        }
        fn move_relative(&mut self, user: &AsynUser, _: f64) -> AsynResult<()> {
            self.move_absolute(user, 0.0)
        }
        fn move_velocity(&mut self, user: &AsynUser, _: f64) -> AsynResult<()> {
            self.move_absolute(user, 0.0)
        }
        fn home(&mut self, user: &AsynUser, _: bool) -> AsynResult<()> {
            self.move_absolute(user, 0.0)
        }
        fn stop(&mut self, _: &AsynUser) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::PROBLEM_AND_COMMS_ERROR
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            *status = MotorStatus::default();
            Ok(())
        }
        fn update_delay(&self) -> Duration {
            Duration::ZERO
        }
        fn take_init_status(&mut self) -> MotorStatus {
            MotorStatus::default()
        }
    }

    #[test]
    fn a_failed_model1_move_posts_nothing() {
        let mut poll_loop = model1_task_on(Arc::new(Mutex::new(Refusing)));
        let seq = poll_loop.axes[0].places[0].records().stamp();
        send_move(&mut poll_loop);
        assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq);
    }

    fn held(poll_loop: &MotorPollLoop) -> Held {
        let Driver::Task { held, .. } = poll_loop.axes[0].driver else {
            unreachable!()
        };
        held
    }

    /// A model-1 axis that sent a move from rest at 0 and then polls
    /// `script` on timed wakes; each pass's post, if any.
    fn passes(script: Vec<Option<MotorStatus>>) -> (Vec<Option<MotorStatus>>, bool) {
        let n = script.len();
        let (poll_loop, _) = model1_task(script);
        passes_of(poll_loop, n)
    }

    fn passes_of(mut poll_loop: MotorPollLoop, n: usize) -> (Vec<Option<MotorStatus>>, bool) {
        send_move(&mut poll_loop);
        let posts = (0..n)
            .map(|_| {
                let seq = poll_loop.axes[0].places[0].records().stamp();
                now(poll_loop.timed_pass());
                (poll_loop.axes[0].places[0].records().stamp() != seq)
                    .then(|| poll_loop.axes[0].last_status())
            })
            .collect();
        (posts, held(&poll_loop).is_some())
    }

    #[test]
    fn a_held_move_calls_back_while_the_position_moves() {
        let (posts, held) = passes(vec![Some(at(1.0)), Some(at(1.0)), Some(at(2.0))]);
        assert_eq!(posts, [Some(at(1.0)), None, Some(at(2.0))]);
        assert!(held);
    }

    /// A driver whose C `set_status` disabled the no-motion test.
    struct Unwatched(Script);

    /// At rest at 0 when its card's `motor_init` read it.
    impl Model1Motor for Unwatched {
        fn set_velocity(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_vel_base(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_accel(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn move_absolute(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn move_relative(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn move_velocity(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::NONE
        }
        fn poll(&mut self, user: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            AsynMotor::poll(&mut self.0, user, status)
        }
        fn update_delay(&self) -> Duration {
            Duration::ZERO
        }
        fn take_init_status(&mut self) -> MotorStatus {
            MotorStatus::default()
        }
        fn no_motion_test(&self) -> bool {
            false
        }
    }

    // drvEMC18011.cc:356-358: with the test off every pass is called back.
    #[test]
    fn a_driver_without_the_no_motion_test_calls_back_a_still_pass() {
        let script = [at(1.0), at(1.0), at(2.0)];
        let motor = Unwatched(Script(script.into_iter().map(Some).collect()));
        let (posts, held) = passes_of(model1_task_on(Arc::new(Mutex::new(motor))), 3);
        assert_eq!(posts, [Some(at(1.0)), Some(at(1.0)), Some(at(2.0))]);
        assert!(held);
    }

    #[test]
    fn a_problem_ends_the_held_move_with_done_set() {
        let problem = MotorStatus {
            problem: true,
            comms_error: true,
            ..at(1.0)
        };
        let (posts, held) = passes(vec![
            Some(at(1.0)),
            Some(problem.clone()),
            Some(problem.clone()),
        ]);
        let ended = MotorStatus {
            done: true,
            ..problem
        };
        assert_eq!(posts[..2], [Some(at(1.0)), Some(ended)]);
        assert!(!held);
    }

    #[test]
    fn a_limit_ends_the_held_move_only_in_the_direction_of_travel() {
        let behind = MotorStatus {
            low_limit: true,
            ..at(1.0)
        };
        let ahead = MotorStatus {
            high_limit: true,
            ..at(1.0)
        };
        let (posts, held) = passes(vec![Some(behind.clone()), Some(ahead.clone())]);
        let ended = MotorStatus {
            done: true,
            ..ahead
        };
        assert_eq!(posts, [Some(behind), Some(ended)]);
        assert!(!held);
    }

    #[test]
    fn a_retry_pass_calls_back_nothing_and_keeps_the_move() {
        let (posts, held) = passes(vec![None, Some(at(0.0)), None, Some(at(1.0))]);
        assert_eq!(posts, [None, None, None, Some(at(1.0))]);
        assert!(held);
    }

    // motor_task waits forever with no move held (motordrvCom.cc:216-217),
    // so a dead line on an idle axis raises nothing.
    #[test]
    fn an_idle_model1_axis_is_never_polled() {
        let (mut poll_loop, script) = model1_task(vec![Some(at(1.0))]);
        assert_eq!(now(poll_loop.timed_pass()), None);
        assert_eq!(script.lock().unwrap().0.len(), 1);
    }

    // The move's message is processed after the wake's query, so its first
    // query is a scan period later (motordrvCom.cc:225-240).
    #[test]
    fn a_new_move_is_first_queried_a_scan_period_later() {
        let (mut poll_loop, script) = model1_task(vec![Some(at(1.0))]);
        let tick = Instant::now();
        let stale = now(poll_loop.query_task(tick));
        send_move(&mut poll_loop);
        assert_eq!(
            poll_loop.task_due(tick, stale),
            Some(epics_libcom_rs::runtime::time::deadline_after(tick, SCAN))
        );
        assert_eq!(script.lock().unwrap().0.len(), 1);
        assert_eq!(held(&poll_loop).map(|held| held.count), Some(0));
    }

    // An INFO while the move is held reports it not done, whatever the
    // driver read, and done once no move is held.
    #[test]
    fn an_info_reports_done_as_no_move_held() {
        let (mut poll_loop, _) = model1_task(vec![]);
        send_move(&mut poll_loop);
        poll_loop.axes[0].publish_info(
            Ok(MotorStatus {
                done: true,
                ..at(1.0)
            }),
            None,
        );
        assert!(!poll_loop.axes[0].last_status().done);
        if let Driver::Task { held, .. } = &mut poll_loop.axes[0].driver {
            *held = None;
        }
        poll_loop.axes[0].publish_info(Ok(at(1.0)), None);
        assert!(poll_loop.axes[0].last_status().done);
    }

    // motordrvCom queues each axis's callback as its query returns
    // (motordrvCom.cc:280-318), not after the task's last axis.
    #[test]
    fn a_queried_change_reaches_the_record_in_its_query() {
        let moving = MotorStatus {
            moving: true,
            done: false,
            ..at(2.0)
        };
        let (mut poll_loop, _) = model1_task(vec![Some(moving)]);
        let trace = Arc::new(MotorTrace::new("queried", 0));
        let (_, state, reads) = bind_accepting(&poll_loop, &trace);
        state.lock().unwrap().set_dset(MotorDset::MotordevCom);
        send_move(&mut poll_loop);
        now(poll_loop.query_task(Instant::now()));
        assert!(poll_loop.axes[0].pulses.is_empty());
        let read: Vec<_> = reads
            .take_after(1)
            .into_iter()
            .map(|s| s.map(|s| s.position()))
            .collect();
        assert_eq!(read, [Some(2.0)]);
    }

    #[test]
    fn an_ended_move_stops_the_scan() {
        let done = MotorStatus {
            done: true,
            moving: false,
            ..at(1.0)
        };
        let (mut poll_loop, _) = model1_task(vec![Some(done)]);
        send_move(&mut poll_loop);
        assert_eq!(now(poll_loop.timed_pass()), None);
        assert_eq!(held(&poll_loop), None);
    }

    #[test]
    fn a_driver_thread_post_publishes_only_a_change_without_polling() {
        let (mut poll_loop, script) = model1_task(vec![Some(at(9.0))]);
        let seq = poll_loop.axes[0].places[0].records().stamp();
        poll_loop.axes[0].notify(MotorStatus::default(), false);
        assert_eq!(
            poll_loop.axes[0].places[0].records().stamp(),
            seq,
            "unchanged: no publish"
        );
        poll_loop.axes[0].notify(at(1.0), false);
        assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq + 1);
        assert_eq!(poll_loop.axes[0].last_status(), at(1.0));
        assert_eq!(
            script.lock().unwrap().0.len(),
            1,
            "the driver was not polled"
        );
    }

    /// motor_task scans while its motion list holds the axis, whatever the
    /// driver's RA_MOVING; 37 of the 40 C model-1 drivers never set it.
    #[test]
    fn a_held_move_scans_on_without_ra_moving() {
        let unflagged = MotorStatus {
            msta_moving: false,
            ..at(1.0)
        };
        let (mut poll_loop, _) = model1_task(vec![Some(unflagged)]);
        send_move(&mut poll_loop);
        assert!(now(poll_loop.timed_pass()).is_some());
        assert_eq!(held(&poll_loop).map(|held| held.count), Some(0));
    }

    /// A model-1 card with update delay `.1` whose polls answer from its
    /// script.
    struct Delayed(Script, Duration);

    impl Model1Motor for Delayed {
        fn set_velocity(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_vel_base(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_accel(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn move_absolute(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn move_relative(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn move_velocity(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::NONE
        }
        fn poll(&mut self, user: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            AsynMotor::poll(&mut self.0, user, status)
        }
        fn take_init_status(&mut self) -> MotorStatus {
            MotorStatus::default()
        }
        fn update_delay(&self) -> Duration {
            self.1
        }
    }

    const UPDATE_DELAY: Duration = Duration::from_secs(2);

    /// A model-1 task over a [`Delayed`] card with [`UPDATE_DELAY`].
    fn delayed_task(script: Vec<Option<MotorStatus>>) -> (MotorPollLoop, Arc<Mutex<Delayed>>) {
        let card = Arc::new(Mutex::new(Delayed(Script(script.into()), UPDATE_DELAY)));
        (model1_task_on(card.clone()), card)
    }

    fn status_delay(poll_loop: &MotorPollLoop) -> StatusDelay {
        let Driver::Task { status_delay, .. } = poll_loop.axes[0].driver else {
            unreachable!()
        };
        status_delay
    }

    fn polls_left(card: &Mutex<Delayed>) -> usize {
        card.lock().unwrap().0.0.len()
    }

    // motordrvCom.cc:421, :438, :488.
    #[test]
    fn an_immediate_motion_or_velocity_message_sets_the_status_delay() {
        for command in [
            MotorCommand::SetPosition { position: 1.0 },
            MotorCommand::MoveAbsolute {
                position: 5.0,
                min_velocity: 0.0,
                velocity: 1.0,
                acceleration: 1.0,
            },
            MotorCommand::JogVelocity {
                min_velocity: 0.0,
                velocity: 1.0,
                acceleration: 1.0,
            },
        ] {
            let (mut poll_loop, _) = delayed_task(vec![]);
            let tick = Instant::now();
            send_at(&mut poll_loop, command.clone(), tick);
            assert_eq!(status_delay(&poll_loop).sent, Some(tick), "{command:?}");
        }
    }

    // MOVE_TERM sends and frees the message, leaving `status_delay`
    // (motordrvCom.cc:474-481).
    #[test]
    fn a_stop_leaves_the_status_delay() {
        let (mut poll_loop, _) = delayed_task(vec![]);
        let sent = Instant::now();
        send_at(
            &mut poll_loop,
            MotorCommand::SetPosition { position: 1.0 },
            sent,
        );
        send_at(
            &mut poll_loop,
            MotorCommand::Stop { acceleration: 1.0 },
            epics_libcom_rs::runtime::time::deadline_after(sent, UPDATE_DELAY / 2),
        );
        assert_eq!(status_delay(&poll_loop).sent, Some(sent));
    }

    // INFO sleeps `max_delay - delay`, the delay counted to its wake
    // (motordrvCom.cc:440-447).
    #[test]
    fn an_info_waits_only_what_is_left_of_the_delay() {
        let (mut poll_loop, card) = delayed_task(vec![Some(at(1.0))]);
        let sent = Instant::now();
        send_at(
            &mut poll_loop,
            MotorCommand::SetPosition { position: 1.0 },
            sent,
        );
        let left = Duration::from_millis(100);
        let started = Instant::now();
        send_at(
            &mut poll_loop,
            MotorCommand::Poll,
            epics_libcom_rs::runtime::time::deadline_after(sent, UPDATE_DELAY) - left,
        );
        let waited = started.elapsed();
        assert!(waited >= left, "{waited:?}");
        assert!(waited < UPDATE_DELAY / 2, "{waited:?}");
        assert_eq!(polls_left(&card), 0);
        assert_eq!(status_delay(&poll_loop).sent, Some(sent), "INFO sets none");
    }

    // query_axis leaves a held move read too soon and returns the rest of
    // the delay, motor_task's next wait (motordrvCom.cc:220-224, :288-300).
    #[test]
    fn a_held_move_is_queried_once_its_delay_has_passed() {
        let (mut poll_loop, card) = delayed_task(vec![Some(at(1.0))]);
        let sent = Instant::now();
        send_at(
            &mut poll_loop,
            MotorCommand::MoveAbsolute {
                position: 5.0,
                min_velocity: 0.0,
                velocity: 1.0,
                acceleration: 1.0,
            },
            sent,
        );
        let early = epics_libcom_rs::runtime::time::deadline_after(sent, SCAN / 4);
        let stale = now(poll_loop.query_task(early));
        assert_eq!(stale, UPDATE_DELAY - SCAN / 4);
        assert_eq!(
            poll_loop.task_due(early, stale),
            Some(epics_libcom_rs::runtime::time::deadline_after(
                sent,
                UPDATE_DELAY
            ))
        );
        assert_eq!(polls_left(&card), 1);
        let due = epics_libcom_rs::runtime::time::deadline_after(sent, UPDATE_DELAY);
        assert_eq!(now(poll_loop.query_task(due)), Duration::ZERO);
        assert_eq!(polls_left(&card), 0);
        assert_eq!(poll_loop.axes[0].last_status(), at(1.0));
    }

    // stale_data_max_delay is 0 for an update_delay of 0
    // (motordrvCom.cc:207-208): a held move is read on the wake that sent it.
    #[test]
    fn a_zero_update_delay_never_waits() {
        let card = Delayed(Script(vec![Some(at(1.0))].into()), Duration::ZERO);
        let mut poll_loop = model1_task_on(Arc::new(Mutex::new(card)));
        let tick = Instant::now();
        send_move(&mut poll_loop);
        assert_eq!(status_delay(&poll_loop).max, Duration::ZERO);
        assert_eq!(now(poll_loop.query_task(tick)), Duration::ZERO);
        assert_eq!(poll_loop.axes[0].last_status(), at(1.0));
    }

    // motordrvCom.cc:209-212.
    #[test]
    fn an_update_delay_under_two_quanta_waits_two() {
        let quantum = Duration::from_millis(10);
        let max = |update_delay| stale_data_max_delay(update_delay, quantum);
        assert_eq!(max(Duration::from_millis(5)), quantum * 2);
        assert_eq!(max(quantum * 2), quantum * 2);
        assert_eq!(max(Duration::from_millis(30)), Duration::from_millis(30));
    }

    /// A poller at rest whose polls answer from `script`, with distinct
    /// moving and idle periods.
    fn poller(script: Vec<MotorStatus>) -> MotorPollLoop {
        let script = std::iter::once(MotorStatus::default()).chain(script);
        poller_on(Arc::new(Mutex::new(Script(script.map(Some).collect()))))
    }

    fn poller_on(motor: Arc<Mutex<dyn AsynMotor>>) -> MotorPollLoop {
        let (_poll_tx, poll) = mpsc::channel(1);
        let (_tx, commands) = mpsc::unbounded_channel();
        let mut poll_loop = MotorPollLoop::new(
            PollerInbox { poll, commands },
            motor,
            AxisSubscribers::new(),
            MOVING_PERIOD,
            IDLE_PERIOD,
            0,
        );
        poll_loop.run_startup_pass();
        poll_loop
    }

    const MOVING_PERIOD: Duration = Duration::from_millis(100);
    const IDLE_PERIOD: Duration = Duration::from_secs(60);

    /// The period of one poller pass over `status`, and the MSTA it posts.
    fn pace_and_msta(status: MotorStatus) -> (Duration, MstaFlags) {
        let mut poll_loop = poller(vec![status]);
        let due = now(poll_loop.poller_pass(false)).unwrap();
        let period = due.saturating_duration_since(Instant::now());
        let msta = MstaFlags::from_status(&poll_loop.axes[0].last_status());
        (period, msta)
    }

    /// C asynMotorPoller paces on the driver's own `*moving` (:660); MSTA
    /// RA_MOVING is set only by a driver that sets motorStatusMoving_
    /// (asynMotorAxis.cpp:255-264), which SMC100 and most others never do.
    #[test]
    fn a_moving_poll_runs_fast_without_posting_ra_moving() {
        let (period, msta) = pace_and_msta(MotorStatus {
            moving: true,
            ..MotorStatus::default()
        });
        assert!(period <= MOVING_PERIOD, "moving pace: {period:?}");
        assert!(!msta.contains(MstaFlags::MOVING), "{msta:?}");
    }

    #[test]
    fn ra_moving_posts_without_pacing_the_poller() {
        let (period, msta) = pace_and_msta(MotorStatus {
            msta_moving: true,
            ..MotorStatus::default()
        });
        assert!(period > MOVING_PERIOD, "idle pace: {period:?}");
        assert!(msta.contains(MstaFlags::MOVING), "{msta:?}");
    }

    #[test]
    fn moving_and_ra_moving_both_set_post_and_pace() {
        let (period, msta) = pace_and_msta(MotorStatus {
            moving: true,
            msta_moving: true,
            ..MotorStatus::default()
        });
        assert!(period <= MOVING_PERIOD, "moving pace: {period:?}");
        assert!(msta.contains(MstaFlags::MOVING), "{msta:?}");
    }

    #[test]
    fn a_status_that_sets_neither_idles_without_ra_moving() {
        let (period, msta) = pace_and_msta(MotorStatus::default());
        assert!(period > MOVING_PERIOD, "idle pace: {period:?}");
        assert!(!msta.contains(MstaFlags::MOVING), "{msta:?}");
    }

    #[test]
    fn ra_moving_does_not_hold_a_done_move() {
        let done = MotorStatus {
            done: true,
            msta_moving: true,
            ..at(1.0)
        };
        let (mut poll_loop, _) = model1_task(vec![Some(done)]);
        send_move(&mut poll_loop);
        assert_eq!(now(poll_loop.timed_pass()), None);
        assert_eq!(held(&poll_loop), None);
    }

    // devMotorSim on a motor_interface.h driver: drvMotorSim's motorProcTask
    // (drvMotorSim.c:660-690) calls back what changed every period, moving
    // or idle, and motor_callback copies the raw status and scanOnce's the
    // record (devMotorSim.c:73-126).

    fn interface_user() -> TraceUser {
        TraceUser::MotorInterface {
            device: "Motor Simulation",
            driver: "motorSim",
            card: 0,
            signal: 0,
        }
    }

    /// A devMotorSim axis whose startup poll reads `rest` and whose later
    /// polls answer from `script`, with one record bound past its gate.
    fn interface_task(
        rest: MotorStatus,
        script: Vec<Option<MotorStatus>>,
    ) -> (
        MotorPollLoop,
        Arc<Mutex<Script>>,
        crate::device_support::MotorDeviceSupport,
    ) {
        let script = std::iter::once(Some(rest)).chain(script);
        let script = Arc::new(Mutex::new(Script(script.collect())));
        let motor: Arc<Mutex<dyn AsynMotor>> = script.clone();
        let mut setup = crate::builder::MotorBuilder::new(motor)
            .trace_user(interface_user())
            .poll_interval(SCAN)
            .build_axis();
        setup.poll_loop.run_startup_pass();
        let support = setup.axis.attach();
        support.device_state().lock().unwrap().accept();
        (setup.poll_loop, script, support)
    }

    /// Record 0's build_trans.
    fn interface_batch(commands: Vec<MotorCommand>) -> CommandBatch {
        CommandBatch {
            trace: Arc::new(MotorTrace::with_user(interface_user())),
            record: Some(0),
            commands,
        }
    }

    fn msta(status: &MotorStatus) -> u32 {
        crate::flags::MstaFlags::from_status(status).bits()
    }

    /// The sim reflecting off its high limit still moves: each raw status
    /// is posted as the driver set it, DONE clear, and the task polls on.
    #[test]
    fn a_limit_is_posted_raw_while_the_driver_moves() {
        // drvMotorSim raises motorAxisMoving with !done (drvMotorSim.c:652).
        let hit = MotorStatus {
            high_limit: true,
            msta_moving: true,
            ..at(5.0)
        };
        let back = MotorStatus {
            direction: false,
            ..hit.clone().with_position(4.9)
        };
        let (mut poll_loop, _, _record) = interface_task(
            MotorStatus::default(),
            vec![Some(hit.clone()), Some(back.clone())],
        );
        now(poll_loop.execute(
            0,
            0,
            ToAxis::from(interface_batch(vec![MotorCommand::MoveAbsolute {
                position: 9.0,
                min_velocity: 0.0,
                velocity: 1.0,
                acceleration: 1.0,
            }])),
            Instant::now(),
        ));
        for (want, word) in [(hit, 1029), (back, 1028)] {
            assert!(now(poll_loop.timed_pass()).is_some());
            assert_eq!(poll_loop.axes[0].last_status(), want);
            assert_eq!(msta(&want), word);
        }
    }

    /// No move is needed for a pass: an idle axis is polled every period,
    /// and a change posts.
    #[test]
    fn an_idle_axis_is_polled_every_period_and_posts_a_change() {
        let rest = MotorStatus::default();
        let nudged = rest.clone().with_position(1.0);
        let (mut poll_loop, script, mut record) =
            interface_task(rest.clone(), vec![Some(rest), Some(nudged.clone())]);
        let mut io_intr = {
            use epics_base_rs::server::device_support::DeviceSupport;
            record.io_intr_receiver().unwrap()
        };
        let seq = poll_loop.axes[0].places[0].records().stamp();
        let tick = Instant::now();
        assert!(
            now(poll_loop.timed_pass()).is_some_and(
                |due| due >= epics_libcom_rs::runtime::time::deadline_after(tick, SCAN)
            )
        );
        assert_eq!(
            poll_loop.axes[0].places[0].records().stamp(),
            seq,
            "unchanged: no post"
        );
        assert!(now(poll_loop.timed_pass()).is_some());
        assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq + 1);
        assert_eq!(poll_loop.axes[0].last_status(), nudged);
        assert!(poll_loop.axes[0].pulses.is_empty());
        assert!(
            io_intr.try_recv().is_ok(),
            "the change reached the record in its pass"
        );
        assert!(script.lock().unwrap().0.is_empty());
    }

    /// A poll may overtake a load the record has queued.
    #[test]
    fn the_first_poll_after_a_load_answers_it() {
        use epics_base_rs::server::device_support::DeviceSupport;
        let script = vec![Some(at(1.0)), Some(at(2.0))];
        let (mut poll_loop, _, mut support) = interface_task(MotorStatus::default(), script);
        let state = support.device_state().clone();
        let read = || state.lock().unwrap().update_values();
        let load = || vec![MotorCommand::SetPosition { position: 2.0 }];
        let commands = crate::device_state::DeviceActions {
            commands: load(),
            ..Default::default()
        };
        state.lock().unwrap().hand_over(commands, None);
        support
            .write(&mut crate::record::MotorRecord::new())
            .unwrap();
        assert!(now(poll_loop.timed_pass()).is_some());
        assert_eq!(poll_loop.axes[0].last_status(), at(1.0));
        assert_eq!(read(), None);
        let batch = ToAxis::from(interface_batch(load()));
        now(poll_loop.execute(0, 0, batch, Instant::now()));
        assert!(now(poll_loop.timed_pass()).is_some());
        assert_eq!(read(), Some(at(2.0)));
    }

    /// The record's pass that sends `commands`, a load, and its batch.
    fn load_batch(
        support: &mut crate::device_support::MotorDeviceSupport,
        commands: &[MotorCommand],
    ) -> ToAxis {
        use epics_base_rs::server::device_support::DeviceSupport;
        let actions = crate::device_state::DeviceActions {
            commands: commands.to_vec(),
            ..Default::default()
        };
        let state = support.device_state().clone();
        state.lock().unwrap().hand_over(actions, None);
        support
            .write(&mut crate::record::MotorRecord::new())
            .unwrap();
        ToAxis::from(interface_batch(commands.to_vec()))
    }

    /// The load's write posts what waits first.
    #[test]
    fn a_report_made_before_a_load_does_not_answer_it() {
        let (mut poll_loop, _, mut support) = interface_task(MotorStatus::default(), vec![]);
        let state = support.device_state().clone();
        let read = || state.lock().unwrap().update_values();
        let load = [MotorCommand::SetPosition { position: 1.0 }];
        for reported in [None, Some(at(1.0))] {
            let batch = load_batch(&mut support, &load);
            let place = &poll_loop.axes[0].places[0];
            if let Some(status) = reported.clone() {
                let report = ToAxis::Report(status);
                assert!(place.0.requests.send(&place.downgrade(), report));
            }
            now(poll_loop.execute(0, 0, batch, Instant::now()));
            assert_eq!(read().is_some(), reported.is_none());
        }
    }

    /// No post answers a load that changes no count.
    #[test]
    fn a_load_that_changes_no_count_is_answered() {
        use epics_base_rs::server::device_support::DeviceSupport;
        for ahead in [None, Some(at(3.0))] {
            let (mut poll_loop, _, mut support) = interface_task(MotorStatus::default(), vec![]);
            let state = support.device_state().clone();
            let mut io_intr = support.io_intr_receiver().unwrap();
            let load = [
                MotorCommand::SetPosition { position: 1.0 },
                MotorCommand::Poll,
            ];
            for loads in ["a new count", "the same"] {
                let batch = load_batch(&mut support, &load);
                if let Some(status) = ahead.clone() {
                    poll_loop.axes[0].publish(status);
                    poll_loop.axes[0].publish(at(1.0));
                }
                now(poll_loop.execute(0, 0, batch, Instant::now()));
                assert!(io_intr.try_recv().is_ok(), "{loads}, {ahead:?}");
                assert!(io_intr.try_recv().is_err(), "{loads}, {ahead:?}: one pass");
                let read = state.lock().unwrap().update_values();
                assert_eq!(read.map(|status| status.position()), Some(1.0));
                let poll = ToAxis::from(interface_batch(vec![MotorCommand::Poll]));
                now(poll_loop.execute(0, 0, poll, Instant::now()));
                assert!(io_intr.try_recv().is_err(), "{loads}: a GET_INFO alone");
            }
        }
    }

    /// HOMR from rest on the high limit: motorAxisHome's done=0 callback
    /// posts at once with the other bits as they were; the finished write
    /// processes nothing more (no asynCallback), and the task keeps its
    /// period.
    #[test]
    fn a_home_off_the_limit_posts_done_clear_at_once() {
        let parked = MotorStatus {
            high_limit: true,
            direction: true,
            done: true,
            moving: false,
            ..MotorStatus::default().with_position(5.0)
        };
        let (mut poll_loop, _, mut record) = interface_task(parked.clone(), vec![]);
        let mut io_intr = {
            use epics_base_rs::server::device_support::DeviceSupport;
            record.io_intr_receiver().unwrap()
        };
        let seq = poll_loop.axes[0].places[0].records().stamp();
        now(poll_loop.execute(
            0,
            0,
            ToAxis::from(interface_batch(vec![MotorCommand::Home {
                forward: false,
                min_velocity: 0.0,
                velocity: 1.0,
                acceleration: 1.0,
            }])),
            Instant::now(),
        ));
        assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq + 1);
        assert_eq!(
            poll_loop.axes[0].last_status(),
            MotorStatus {
                done: false,
                ..parked
            }
        );
        assert!(io_intr.try_recv().is_ok());
        assert!(io_intr.try_recv().is_err());
        assert!(!poll_loop.requests.0.take_woken());
    }

    /// A motor recording the order of its GET_INFO calls.
    struct ForceCallbackOrder(Vec<&'static str>);

    impl AsynMotor for ForceCallbackOrder {
        fn move_absolute(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn move_relative(
            &mut self,
            _: &AsynUser,
            _: f64,
            _: f64,
            _: f64,
            _: f64,
        ) -> AsynResult<()> {
            Ok(())
        }
        fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
            Ok(())
        }
        fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
            Ok(())
        }
        fn poll_failure(&self) -> PollFailure {
            PollFailure::NONE
        }
        fn force_callback(&mut self, _: &AsynUser) {
            self.0.push("force_callback");
        }
        fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
            self.0.push("poll");
            *status = MotorStatus::default();
            Ok(())
        }
    }

    /// drvMotorAsyn's GET_INFO is its port's writeInt32, which calls the
    /// driver's forceCallback (drvMotorAsyn.c:617-619); the poll is the
    /// poller's, after it.
    #[test]
    fn a_model2_get_info_calls_force_callback_through_its_port() {
        let motor = Arc::new(Mutex::new(ForceCallbackOrder(Vec::new())));
        let (mut poll_loop, axis) = model2_axis("PLM2FORCE", motor.clone());
        motor.lock().unwrap().0.clear();
        axis.send(MotorCommand::Poll);
        poll_loop.run_queued_commands();
        assert_eq!(motor.lock().unwrap().0, ["force_callback", "poll"]);
    }

    /// asynMotorController's GET_INFO only polls (asynMotorController.cpp:
    /// 217-221).
    #[test]
    fn a_controller_get_info_polls_without_force_callback() {
        let mut motor = ForceCallbackOrder(Vec::new());
        let trace = MotorTrace::with_user(TraceUser::Asyn {
            port: "PLM3FORCE".into(),
            addr: 0,
        });
        execute_commands(&mut motor, &trace, &[MotorCommand::Poll], &mut |_| {});
        assert_eq!(motor.0, ["poll"]);
    }

    /// GET_INFO is `needUpdate = 1` on the status last called back: no
    /// driver call and no process.
    #[test]
    fn a_get_info_marks_need_update_and_neither_polls_nor_processes() {
        let rest = MotorStatus::default();
        let (mut poll_loop, script, record) = interface_task(rest.clone(), vec![Some(at(9.0))]);
        let state = record.device_state().clone();
        state.lock().unwrap().init_status();
        let seq = poll_loop.axes[0].places[0].records().stamp();
        now(poll_loop.execute(
            0,
            0,
            ToAxis::from(interface_batch(vec![MotorCommand::Poll])),
            Instant::now(),
        ));
        assert_eq!(
            script.lock().unwrap().0.len(),
            1,
            "the driver was not polled"
        );
        assert_eq!(poll_loop.axes[0].places[0].records().stamp(), seq);
        assert!(poll_loop.axes[0].pulses.is_empty());
        assert_eq!(state.lock().unwrap().update_values(), Some(rest));
    }

    /// A controller port address for an axis added with none mirrors its
    /// status there; a different second one is refused, as one
    /// asynMotorAxis has one address.
    #[test]
    fn a_later_asyn_address_of_an_added_axis_is_mirrored() {
        let motor: Arc<Mutex<dyn AsynMotor>> =
            Arc::new(Mutex::new(crate::sim_motor::SimMotor::default()));
        let mut controller = crate::builder::ControllerBuilder::new();
        let axes = controller.axes();
        let model2 = TraceUser::Model2 {
            port: "PLM2".into(),
            addr: 0,
        };
        let _first = controller.axis(motor.clone(), model2);
        let at = |addr| TraceUser::Asyn {
            port: "PLMIRROR".into(),
            addr,
        };
        let _second = axes.add(motor.clone(), at(3)).unwrap();
        assert!(axes.add(motor.clone(), at(3)).is_ok());
        assert!(axes.add(motor, at(4)).is_err());
        let idle = Duration::from_secs(60);
        let poll_loop = controller.build(idle, idle, 0);
        assert_eq!(poll_loop.axes.len(), 1);
        assert_eq!(
            poll_loop.axes[0].controller,
            Some(("PLMIRROR".to_owned(), 3))
        );
    }
}
