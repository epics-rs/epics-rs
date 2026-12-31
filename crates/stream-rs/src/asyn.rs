//! `AsynDriverInterface.cc`: the bus to an asyn port.
//!
//! C's one `asynUser` per client is a [`DeviceUser`] bound to the port, and
//! the port's announcements reach `Inner::exception_handler` through the
//! guard [`DeviceUser::exception_callback_add`] returns.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Once, OnceLock, Weak};
use std::time::{Duration, Instant};

use asyn_rs::error::{AsynError, AsynStatus};
use asyn_rs::exception::{AsynException, ExceptionCallbackGuard};
use asyn_rs::interfaces::InterfaceType;
use asyn_rs::interpose::EomReason;
use asyn_rs::interrupt::{InterruptFilter, InterruptValue, SyncCallbackSubscription};
use asyn_rs::manager::DeviceUser;
use asyn_rs::param::ParamValue;
use asyn_rs::port::{DpCells, QueuePriority};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::{
    CellBody, OctetRead, OctetReadOp, PortCalls, RequestCell, RequestOp, Unrun,
};
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::background::{CallbackBody, CallbackCell};
use epics_base_rs::runtime::task::{CallbackPriority, background_arm, start_cell_background};
use epics_base_rs::runtime::time::{
    deadline_after, deadline_from_now, duration_from_secs, thread_sleep_quantum,
};
use epics_libcom_rs::cfmt::CFloat;
use epics_libcom_rs::runtime::exit;
use parking_lot::{Mutex, MutexGuard};

use crate::buffer::StreamBuffer;
use crate::bus::{
    self, Client, DriverCallback, DriverCallbackKind, ReadInput, Released, StreamBusInterface,
    StreamIoStatus,
};
use crate::core::{Entry, INPUT_SIZE};
use crate::error::stream_error;
use crate::{cmsg, debug, debug2};

/// `ENUM (IoAction, ...)`
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum IoAction {
    None,
    Lock,
    Write,
    Read,
    AsyncRead,
    AsyncReadMore,
    ReceiveEvent,
    Connect,
    Disconnect,
}

impl IoAction {
    /// The run waits for input.
    fn is_read(self) -> bool {
        matches!(
            self,
            IoAction::Read | IoAction::AsyncRead | IoAction::AsyncReadMore
        )
    }

    /// The run waits for what the device sends of itself, with no request
    /// that would find it gone.
    fn listens(self) -> bool {
        self.polls() || self == IoAction::ReceiveEvent
    }

    /// The run waits for input alone.
    fn polls(self) -> bool {
        matches!(self, IoAction::AsyncRead | IoAction::AsyncReadMore)
    }

    fn to_str(self) -> &'static str {
        match self {
            IoAction::None => "None",
            IoAction::Lock => "Lock",
            IoAction::Write => "Write",
            IoAction::Read => "Read",
            IoAction::AsyncRead => "AsyncRead",
            IoAction::AsyncReadMore => "AsyncReadMore",
            IoAction::ReceiveEvent => "ReceiveEvent",
            IoAction::Connect => "Connect",
            IoAction::Disconnect => "Disconnect",
        }
    }
}

/// `toStr(asynStatus)`
fn status_str(status: AsynStatus) -> &'static str {
    status.str_status()
}

/// `ASYN_REASON_SIGNAL` (asynDriver.h:113), C's -1 as asyn-rs's reason.
const ASYN_REASON_SIGNAL: usize = -1i32 as usize;

/// The longest time in which a client that waits is told of one connection.
const LONGEST_PAUSE: Duration = Duration::from_secs(1);

/// How long an output waits for the end of a line that a device without a
/// pause is sending.
const LINE_ENDS: Duration = Duration::from_secs(1);

/// `eomReasonToStr(eomReason)`
fn eom_reason_str(eom: EomReason) -> &'static str {
    [
        "NONE",
        "CNT",
        "EOS",
        "CNT+EOS",
        "END",
        "CNT+END",
        "EOS+END",
        "CNT+EOS+END",
    ][eom.c_reason() as usize]
}

/// `ms*0.001`, as C keeps a timeout.
fn secs(ms: u64) -> f64 {
    ms as f64 * 0.001
}

fn secs_until(due: Instant) -> f64 {
    due.saturating_duration_since(Instant::now()).as_secs_f64()
}

/// `data` as the end of a line, without the longer of the terminators it ends
/// with, the read's and the port's own. What comes in a read without one is a
/// line at once, as in C.
fn before_eos<'a>(data: &'a [u8], reads: &[u8], own: &[u8]) -> Option<&'a [u8]> {
    let read_ends = data.strip_suffix(reads);
    let port_ends = data.strip_suffix(own).filter(|_| !own.is_empty());
    let lines = [read_ends, port_ends].into_iter().flatten();
    lines.min_by_key(|line| line.len())
}

/// `toStr(asynException)`
fn exception_str(exception: AsynException) -> &'static str {
    match exception {
        AsynException::Connect => "Connect",
        AsynException::Enable => "Enable",
        AsynException::AutoConnect => "AutoConnect",
        AsynException::TraceMask => "TraceMask",
        AsynException::TraceIoMask => "TraceIOMask",
        AsynException::TraceInfoMask => "TraceInfoMask",
        AsynException::TraceFile => "TraceFile",
        AsynException::TraceIoTruncateSize => "TraceIOTruncateSize",
        AsynException::Shutdown => "unknown",
    }
}

/// Where the run's last wait stands. What the port or the timer brings counts
/// for the one that is open as it lands, and the first answer closes it.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Wait {
    Closed,
    /// The request made for it is its clock, and its read, if one that may
    /// find nothing, looks for more until then.
    Open(Option<Instant>),
    /// The `timer` is, which goes off then.
    Timed(Instant),
    /// As well, for the rest of a line that came in a read the run did not
    /// ask for: its next may be the first to find that rest.
    Unread(Instant),
}

/// What a wait's asynchronous read has seen of the port.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Look {
    /// It is in the queue yet.
    No,
    First,
    /// The first one found nothing.
    Empty,
    /// It failed where none is called back: the next would at once, too.
    Failed,
}

/// Whether [`Inner::write_output`] is at the port. The connection it makes is
/// the run's own, and so is the loss it makes up for.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Writing {
    No,
    Yes,
    /// And has no connection left.
    Lost,
}

/// What one read of the port brought.
struct Piece {
    data: Vec<u8>,
    eom: EomReason,
    taken_back: usize,
}

/// How far the client is with a connection that its run did not ask for. The
/// callback that tells it keeps what came after it back until `No`.
#[derive(Clone, Copy, PartialEq, Eq)]
enum News {
    No,
    /// Its callback is behind what the driver called back before.
    Come,
    /// Told as its time has come.
    Held,
    /// Told; the first output of its `@init` is still to be written.
    Told,
}

/// What the C class keeps in its members and changes from the port thread
/// and the client's: never held across a call into the port or the client.
struct State {
    /// `connected`, which a read that finds no device clears as well.
    connected: bool,
    /// What the port said last, whatever a read found.
    open: bool,
    io_action: IoAction,
    /// `pasynGpib != NULL`
    gpib: bool,
    peeksize: usize,
    previous_asyn_status: AsynStatus,
    /// `lockTimeout`, in msec: 0 is C's -1.0, no queue timeout.
    lock_timeout_ms: u64,
    /// `writeTimeout`, in msec.
    write_timeout_ms: u64,
    /// What comes was sent before the device could have the output.
    unsent: bool,
    /// `outputBuffer`/`outputSize`: what is still to be written.
    output: Vec<u8>,
    /// `replyTimeout`, `readTimeout`, in msec.
    reply_timeout_ms: u64,
    read_timeout_ms: u64,
    expected_length: isize,
    /// `inputBuffer`: only its capacity is used, as the size of a read.
    input_buffer: StreamBuffer,
    /// The port's input still, ahead of what it has: a read whose own wait was
    /// over brought it.
    put_back: VecDeque<Piece>,
    /// What the read under way is to put back.
    kept: VecDeque<Piece>,
    /// Counts the changes of the connection.
    connection: u64,
    /// [`Input::port_ends`] of the last one the client took.
    port_ends: bool,
    /// The last [`Input::port_eos`] the client took.
    port_eos: Arc<[u8]>,
    event_mask: u64,
    received_event: u64,
    /// The waits so far, of every run, and how the last one stands.
    waits: u64,
    wait: Wait,
    look: Look,
    /// Shared by every [`Input`] and new connection the record is not done
    /// with, which C's driver's thread waits for.
    landing: Arc<()>,
    /// The client's run, counted as each ends ([`Inner::finish`]).
    run: u64,
    /// The run whose `disconnect` closed the connection.
    closed_by: Option<u64>,
    /// The connection is one the client is to be told of: the run under way
    /// as it came up did not make it.
    news: News,
    /// The connection `news` is about.
    news_of: u64,
    /// What waits in front of the client's input is to look again.
    wake: bool,
    /// The client sends an `@init` at a new connection and keeps its input
    /// behind it.
    inits: bool,
    /// The events that came before the first output of an `@init`: the next run's.
    early_event: u64,
    /// When the client was last told of one.
    told: Option<Instant>,
    writing: Writing,
    /// A request of the record's found the device gone and no run was told yet:
    /// C ends whichever it finds then, and there always is one. Over once the
    /// device is back or heard, or a run asks it and has its own answer.
    lost: bool,
    /// When the port last gave input, until a silence behind that is proven or
    /// the port has ended the message itself.
    last_input: Option<Instant>,
    /// Told that a silence behind the last input is proven: see
    /// [`DriverCallback::silent`].
    silent: Arc<AtomicBool>,
    /// How long that is to be: for ever until the protocol is known.
    silence: Duration,
}

impl State {
    /// The driver called back with input or a new connection the record is not
    /// done with.
    fn heard(&self) -> bool {
        let waits = self.inits && matches!(self.news, News::Held | News::Told);
        !waits && Arc::strong_count(&self.landing) > 1
    }

    /// The port's connection opened or closed: what the run asked for last,
    /// and whether the run did this.
    fn connection_changed(&mut self, connected: bool) -> (IoAction, bool) {
        let asked = |action| self.io_action == action && self.wait != Wait::Closed;
        let closes = !connected && asked(IoAction::Disconnect);
        let mut own =
            closes || connected && (asked(IoAction::Connect) || self.closed_by == Some(self.run));
        if self.writing != Writing::No {
            self.writing = if connected {
                Writing::Yes
            } else {
                Writing::Lost
            };
            own = true;
        }
        self.closed_by = closes.then_some(self.run);
        if connected {
            self.lost = false;
        }
        self.open = connected;
        // Input of the connection before is none of the next.
        self.put_back.clear();
        self.kept.clear();
        self.connection += 1;
        if !own {
            // no `turn`: the callback that tells of this looks behind it
            self.news = if connected { News::Come } else { News::No };
            self.news_of = self.connection;
        }
        (self.io_action, own)
    }

    /// The output is written, or not. True for a connection lost at it that
    /// the client is still to be told of.
    fn written(&mut self) -> bool {
        let lost = std::mem::replace(&mut self.writing, Writing::No) == Writing::Lost;
        if lost || self.news == News::Told {
            self.turn(News::No);
        }
        lost
    }

    /// What waits for that in front of the client's input is to look again.
    fn turn(&mut self, news: News) {
        self.news = news;
        self.wake |= self.inits;
    }

    /// What the driver calls back stays behind the client's owed `@init`.
    fn holds_input(&self) -> bool {
        self.inits && self.news != News::No
    }

    /// How long a client that listens waits for its next poll. 0 is no time
    /// given: as a time it left the client deaf, or polled without a pause.
    fn period(&self) -> Duration {
        match self.reply_timeout_ms {
            0 => LONGEST_PAUSE,
            poll_ms => Duration::from_millis(poll_ms),
        }
    }

    /// When the client is to be told of a connection. A device that closes
    /// each for what the `@init` sends would have that at the pace asyn
    /// connects, so a record that asks it for nothing but input is told of one
    /// in the time of a poll.
    fn news_due(&self) -> Option<Instant> {
        if !(self.news == News::Held && self.open) {
            return None;
        }
        let pause = self.period().min(LONGEST_PAUSE);
        let waits = self.io_action == IoAction::None || self.io_action.polls();
        let told = self.told.filter(|_| waits);
        Some(told.map_or_else(Instant::now, |told| deadline_after(told, pause)))
    }

    /// When the timer is to go off for that, or for what waits in front.
    fn news_wake(&self) -> Option<Instant> {
        if self.wake {
            return Some(Instant::now());
        }
        self.news_due()
    }

    /// Whether the client is to be told of a connection now.
    fn news_is_due(&self) -> bool {
        self.news_due().is_some_and(|due| due <= Instant::now())
    }

    /// The run has the port asked again and again for the start of its input.
    fn polls(&self) -> bool {
        self.io_action == IoAction::AsyncRead
    }

    /// The port, `asked` then, had nothing: that may prove the silence.
    fn finds_nothing(&mut self, asked: Instant) {
        let silence = self.silence;
        let behind = |last: &mut Instant| asked.saturating_duration_since(*last) >= silence;
        if self.last_input.take_if(behind).is_some() {
            self.silent.store(true, Ordering::Release);
        }
    }

    /// The port gave input: what is told once a silence behind it is proven.
    fn has_input(&mut self, came: Instant) -> Arc<AtomicBool> {
        self.last_input = Some(came);
        match Arc::get_mut(&mut self.silent) {
            Some(silent) => *silent.get_mut() = false,
            None => self.silent = Arc::default(),
        }
        Arc::clone(&self.silent)
    }

    /// What `read`, for which the port was `asked` until then, tells of the
    /// silence: not a thing if it failed, which is false.
    fn finds(&mut self, asked: Instant, read: &OctetRead, called_back: bool) -> bool {
        let over = |e: &AsynError| e.status() == AsynStatus::Timeout;
        // of a driver that never times out it is a success
        let answers = read.status().as_ref().err().is_none_or(over);
        let empty = read.nbytes_transferred() == 0;
        if answers && empty && !read.took_input() {
            self.finds_nothing(asked);
        } else if !empty && !(called_back && read.status().is_ok()) {
            self.has_input(Instant::now());
        }
        answers
    }

    /// The run waits for the answer to `action`: the number of the wait.
    fn open(&mut self, action: IoAction) -> u64 {
        if !action.listens() {
            self.lost = false;
        }
        self.io_action = action;
        self.wait = Wait::Open(None);
        self.look = Look::No;
        self.waits += 1;
        self.waits
    }

    /// How the `wait`th wait stands.
    fn stands(&self, wait: u64) -> Wait {
        if self.waits == wait {
            self.wait
        } else {
            Wait::Closed
        }
    }
}

/// The port [`Inner::connect_to_bus`] bound, and the client's run on it.
struct Bound {
    port: PortHandle,
    /// What asyn knows of the connection, with no lock to ask it.
    device: DpCells,
    requests: Mutex<Requests>,
    look: Arc<RequestCell>,
    addr: i32,
}

/// C's `pasynUser` as a request: one cell, queued for every `queueRequest`
/// C makes, while no callback made for an ended run can still use it.
struct Requests {
    cell: Arc<RequestCell>,
    handler: Arc<Handler>,
    /// The cells a callback of an ended run was last seen on.
    retired: Vec<Arc<RequestCell>>,
}

impl Requests {
    fn new(port: &PortHandle, inner: Weak<Inner>, run: u64) -> Self {
        let handler = Arc::new(Handler {
            inner,
            run: AtomicU64::new(run),
        });
        Self {
            cell: port.new_cell(handler.clone()),
            handler,
            retired: Vec::new(),
        }
    }
}

/// C's `handleRequest`/`handleTimeout` wrappers, the `pasynUser`'s
/// `processUser`/`timeoutUser`. They reach the interface through its
/// `userPvt`, held weakly: the cell belongs to the interface.
struct Handler {
    inner: Weak<Inner>,
    /// The [`State::run`] a callback that starts now is for.
    run: AtomicU64,
}

impl CellBody for Handler {
    fn process(&self, port: &mut dyn PortCalls) {
        let run = self.run.load(Ordering::Relaxed);
        if let Some(me) = self.inner.upgrade() {
            me.handle_request(run, port);
        }
    }

    /// C's `cancelRequest` calls neither callback; a queue timeout and a
    /// request the port refuses at dequeue (a disconnected device,
    /// asynManager.c:886) call `timeoutUser`.
    fn unrun(&self, why: Unrun) {
        if matches!(why, Unrun::Canceled) {
            return;
        }
        let run = self.run.load(Ordering::Relaxed);
        if let Some(me) = self.inner.upgrade() {
            me.handle_timeout(run);
        }
    }

    fn done(self: Arc<Self>) {}
}

struct Inner {
    client: Weak<dyn Client>,
    /// `clientName()`, read once: the client's own `name()` takes its lock,
    /// which a port-thread callback must not wait for.
    client_name: String,
    /// `name()`: the name [`bus::find`] gives this bus.
    name: String,
    user: Mutex<DeviceUser>,
    /// Set by [`Inner::connect_to_bus`].
    bound: OnceLock<Bound>,
    exception: Mutex<Option<ExceptionCallbackGuard>>,
    state: Mutex<State>,
    /// `intrPvtInt32` or `intrPvtUInt32`: the event interrupt registered by
    /// [`Inner::supports_event`], canceled when dropped.
    events: Mutex<Option<SyncCallbackSubscription>>,
    /// `intrPvtOctet`: the input interrupt registered by
    /// [`Inner::supports_async_read`], canceled when dropped.
    octet: Mutex<Option<SyncCallbackSubscription>>,
    /// The `timer`, made with the interface: a start restarts it.
    timer: Arc<CallbackCell<TimerExpiry>>,
    ask: Arc<CallbackCell<Ask>>,
    /// What the `timer`'s fire hands [`Client::timer_expired`].
    expiry: bus::Expiry,
    /// Set by `release`, holding what every entry holds: a driver's callback
    /// still to run is not run.
    released: AtomicBool,
}

/// What the port calls back with, its terminator dealt with.
struct Input {
    buffer: Arc<[u8]>,
    received: usize,
    end: bool,
    /// The port has a terminator of its own, and the client none.
    port_ends: bool,
    /// The port's own terminator as the input came, where it was asked.
    port_eos: Option<Vec<u8>>,
    /// The terminator the port cut off, which the stream looks for: the
    /// input's next, once `buffer` is taken.
    terminator: Option<Vec<u8>>,
    /// Whether a read waited for it, once it is with the record.
    awaited: Option<bool>,
    /// [`State::landing`]
    _landing: Arc<()>,
}

/// The [`StreamBusInterface`] [`get_bus_interface`] hands out.
pub struct AsynDriverInterface(Arc<Inner>);

/// `expire(currentTime)` (AsynDriverInterface.cc:1343-1347): the timer's
/// expiry, run by the client under the lock [`Inner::cancel_timer`] takes.
struct TimerExpiry(Weak<Inner>);

impl CallbackBody for TimerExpiry {
    fn run(&self) {
        if let Some(me) = self.0.upgrade()
            && let Some(client) = me.client()
        {
            client.timer_expired(&me.expiry);
        }
    }
}

/// Has the port asked by the timer's own thread, unless that would read it.
struct Ask(Weak<Inner>);

impl CallbackBody for Ask {
    fn admits(&self) -> bool {
        let me = self.0.upgrade();
        let queues = me.is_none_or(|me| me.bound.get().is_none_or(|b| b.port.can_block()));
        queues.then(|| self.run()).is_none()
    }

    fn run(&self) {
        if let Some(me) = self.0.upgrade()
            && !me.disconnected()
        {
            let look = &me.bound.get().expect("a live interface is bound").look;
            let _ = me.queue(look, QueuePriority::Low, Duration::ZERO);
        }
    }
}

impl CellBody for Ask {
    fn process(&self, port: &mut dyn PortCalls) {
        if let Some(me) = self.0.upgrade() {
            me.look_on(port);
        }
    }

    fn unrun(&self, _: Unrun) {}

    fn done(self: Arc<Self>) {}
}

impl Inner {
    /// `AsynDriverInterface(Client*)`
    fn new(me: &Weak<Self>, client: Weak<dyn Client>, client_name: String, name: String) -> Self {
        debug!(format!("AsynDriverInterface({client_name})\n"));
        debug!(format!(
            "AsynDriverInterface({client_name}) createAsynUser\n"
        ));
        debug!(format!(
            "AsynDriverInterface({client_name}) epicsTimerQueueActive::allocate(true)\n"
        ));
        debug!(format!(
            "AsynDriverInterface({client_name}) timerQueue->createTimer()\n"
        ));
        debug!(format!("AsynDriverInterface({client_name}) done\n"));
        Self {
            client,
            client_name,
            name,
            user: Mutex::new(DeviceUser::default()),
            bound: OnceLock::new(),
            exception: Mutex::new(None),
            state: Mutex::new(State {
                connected: false,
                open: false,
                io_action: IoAction::None,
                gpib: false,
                peeksize: 1,
                previous_asyn_status: AsynStatus::Success,
                lock_timeout_ms: 0,
                write_timeout_ms: 0,
                unsent: false,
                output: Vec::new(),
                reply_timeout_ms: 0,
                read_timeout_ms: 0,
                expected_length: 0,
                input_buffer: StreamBuffer::new(),
                put_back: VecDeque::new(),
                kept: VecDeque::new(),
                port_ends: false,
                port_eos: Arc::default(),
                event_mask: 0,
                received_event: 0,
                waits: 0,
                wait: Wait::Closed,
                look: Look::No,
                landing: Arc::default(),
                run: 0,
                closed_by: None,
                connection: 0,
                news: News::No,
                news_of: 0,
                wake: false,
                inits: false,
                early_event: 0,
                told: None,
                writing: Writing::No,
                lost: false,
                last_input: None,
                silent: Arc::default(),
                silence: Duration::MAX,
            }),
            events: Mutex::new(None),
            octet: Mutex::new(None),
            timer: CallbackCell::new(TimerExpiry(me.clone())),
            ask: CallbackCell::new(Ask(me.clone())),
            expiry: bus::Expiry::new({
                let me = me.clone();
                // unless a start or a cancel came after the fire
                move || {
                    if let Some(me) = me.upgrade()
                        && me.timer.take_due_unless_restarted()
                    {
                        me.timer_expired();
                    }
                }
            }),
            released: AtomicBool::new(false),
        }
    }

    fn client(&self) -> Option<Arc<dyn Client>> {
        self.client.upgrade()
    }

    /// `f` on the state while `run` goes on, nothing once it has ended.
    fn current<R>(&self, run: u64, f: impl FnOnce(&mut State) -> R) -> Option<R> {
        let mut state = self.state.lock();
        (state.run == run).then(|| f(&mut state))
    }

    /// The wait that a request of `run` calls back for, and how it stands. A
    /// wait whose own request is still queued gets no other's callback.
    ///
    /// The last tells that the record has input to take which C's driver's
    /// thread, being this one, has waited for it to take: what comes next is
    /// [`Self::behind_input`]. Not where this thread is giving it some. That
    /// input may have closed the wait only to open it again, so one look tells
    /// both.
    fn asked(&self, run: u64) -> Option<(IoAction, u64, Wait, bool)> {
        let elsewhere = self.client().is_some_and(|c| !c.in_entry());
        let asked = self.current(run, |state| {
            let heard = elsewhere && state.heard();
            (state.io_action, state.waits, state.wait, heard)
        })?;
        (!self.cell().is_queued()).then_some(asked)
    }

    /// `f` on the state until the `wait`th wait has its answer.
    fn waiting<R>(&self, wait: u64, f: impl FnOnce(&mut State) -> R) -> Option<R> {
        let mut state = self.state.lock();
        (state.stands(wait) != Wait::Closed).then(|| f(&mut state))
    }

    /// The port's answer to the `wait`th wait, closed unless it takes more.
    fn answer(&self, client: &dyn Client, wait: u64, entry: Entry<'_>) -> isize {
        let more = client.answer(entry, &|| self.waiting(wait, |_| ()).is_some());
        if more == 0 {
            self.waiting(wait, |state| state.wait = Wait::Closed);
        }
        more
    }

    /// `disconnectCallback()` for a device that a request of `run` found gone.
    fn offline(self: &Arc<Self>, run: Option<u64>) {
        self.state.lock().lost = true;
        self.tell_loss(run);
    }

    /// The same with its message; the port's look is a request of no run.
    fn finds_offline(self: &Arc<Self>, run: Option<u64>) {
        stream_error(&cmsg!(
            self.client_name,
            ": device ",
            self.name,
            " disconnected\n"
        ));
        self.offline(run);
    }

    /// Ends `run`, whatever it does, or the one that waits for input or an event
    /// by now. Between two commands or runs the loss is for the next such wait.
    fn tell_loss(self: &Arc<Self>, run: Option<u64>) {
        self.behind_input(move |me, client| {
            let entry = Entry::Disconnect(StreamIoStatus::StreamIoSuccess);
            client.answer(entry, &|| {
                let mut state = me.state.lock();
                let waits = state.wait != Wait::Closed;
                let input = state.io_action.listens() || state.io_action == IoAction::Read;
                let ends = run == Some(state.run) || state.lost && waits && input;
                state.lost &= !waits && !ends;
                if ends {
                    state.wait = Wait::Closed;
                } else {
                    me.wind(&state);
                }
                ends
            });
        });
    }

    /// What the read kept is the port's input again, for the `in` that waits
    /// once the record is done with the input it has to take. Where none does
    /// it is dropped, as in C.
    fn put_back(self: &Arc<Self>, wait: u64) {
        {
            let state = &mut *self.state.lock();
            let mut kept = std::mem::take(&mut state.kept);
            kept.append(&mut state.put_back);
            state.put_back = kept;
        }
        self.behind_input(move |me, _| {
            {
                let mut state = me.state.lock();
                if state.io_action != IoAction::Read || state.wait == Wait::Closed {
                    state.put_back.clear();
                }
            }
            me.read_on(wait);
        });
    }

    /// `f` once the record is done with the input it has to take.
    fn behind_input(self: &Arc<Self>, mut f: impl FnMut(&Arc<Self>, &dyn Client) + Send + 'static) {
        if let Some(client) = self.client() {
            client.driver_callback(DriverCallback::event(
                self.unless_released(move |me, client| f(me, client)),
            ));
        }
    }

    /// The end of a read for the `wait`th wait which brings no more than
    /// `rest`, if it still `counts` as the wait stands behind the input.
    fn fail_read(
        self: &Arc<Self>,
        wait: u64,
        counts: fn(Wait) -> bool,
        status: StreamIoStatus,
        rest: Vec<u8>,
    ) {
        self.behind_input(move |me, client| {
            let ends = me.waiting(wait, |state| {
                let ends = counts(state.wait);
                if ends {
                    state.wait = Wait::Closed;
                }
                ends
            });
            if ends == Some(true) {
                client.read_callback(status, ReadInput::Bytes(&rest));
            }
        });
    }

    /// `connectToBus(portname, addr)`
    fn connect_to_bus(self: &Arc<Self>, portname: &str, addr: i32) -> bool {
        let mut user = self.user.lock();
        let status = user.connect_device(Some(portname), addr);
        debug!(format!(
            "{}: AsynDriverInterface::connectToBus({portname}, {addr}): \
             pasynManager->connectDevice({:p}, {portname}, {addr}) = {}\n",
            self.client_name,
            &*user as *const DeviceUser,
            if status.is_ok() {
                "asynSuccess"
            } else {
                "asynError"
            }
        ));
        let Ok(entry) = status else {
            // asynDriver does not know this portname/address
            return false;
        };
        let handle = entry.handle;

        // find the asynCommon interface
        if user.find_common().is_err() {
            stream_error(&cmsg!(
                self.client_name,
                ": asyn port ",
                portname,
                " does not support asynCommon interface\n"
            ));
            return false;
        }
        // The port thread's exception callback takes this lock.
        drop(user);

        // find the asynOctet interface
        if !handle.has_interface(InterfaceType::Octet) {
            stream_error(&cmsg!(
                self.client_name,
                ": asyn port ",
                portname,
                " does not support asynOctet interface\n"
            ));
            return false;
        }

        // Check if device knows EOS
        if self.client().is_some_and(|c| c.in_terminator_defined())
            && handle
                .get_input_eos(&AsynUser::new(0).with_addr(addr))
                .is_err()
        {
            stream_error(&cmsg!(
                self.client_name,
                ": warning: No input EOS support.\n"
            ));
        }

        // is it a GPIB interface ?
        if handle.has_interface(InterfaceType::Gpib) {
            let mut state = self.state.lock();
            state.gpib = true;
            // asynGpib returns overflow error if we try to peek
            // (read only one byte first).
            state.peeksize = StreamBuffer::new().capacity();
        }
        let run = self.state.lock().run;
        let _ = self.bound.set(Bound {
            requests: Mutex::new(Requests::new(&handle, Arc::downgrade(self), run)),
            look: handle.new_cell(Arc::new(Ask(Arc::downgrade(self)))),
            device: handle.connect_device(addr),
            port: handle,
            addr,
        });

        // Install callback for connect/disconnect events. The callback holds
        // the interface weakly: the guard it is kept in belongs to it.
        let weak = Arc::downgrade(self);
        let mut user = self.user.lock();
        *self.exception.lock() = user.exception_callback_add(move |event| {
            if let Some(me) = weak.upgrade() {
                me.exception_handler(event.exception);
                // it may have refused to be asked
                me.ask_later(&me.state.lock());
            }
        });
        let connected = user.is_connected().unwrap_or(false);
        {
            // an exception writes what is newer behind this
            let mut state = self.state.lock();
            state.connected = connected;
            state.open = connected;
        }
        drop(user);
        debug!(format!(
            "{}: AsynDriverInterface::connectToBus({portname}, {addr}): device is now {}\n",
            self.client_name,
            if connected {
                "connected"
            } else {
                "disconnected"
            }
        ));
        true
    }

    /// `StreamBusInterface::priority()`
    fn client_priority(&self) -> i64 {
        self.client().map_or(0, |c| c.priority())
    }

    /// `priority()`: the client's, as C casts it to `asynQueuePriority`.
    fn priority(&self) -> QueuePriority {
        match self.client_priority() {
            1 => QueuePriority::Medium,
            2 => QueuePriority::High,
            3 => QueuePriority::Connect,
            _ => QueuePriority::Low,
        }
    }

    /// The cell of the run in progress.
    fn cell(&self) -> Arc<RequestCell> {
        let bound = self.bound.get().expect("a live interface is bound");
        bound.requests.lock().cell.clone()
    }

    /// The run waits for the answer to `action`, asked for `with` what it
    /// needs: the wait opens as its request takes the place of one still
    /// queued, for which C has it refused. A callback for an older request
    /// comes before both, or finds the cell queued.
    fn request(
        self: &Arc<Self>,
        action: IoAction,
        priority: QueuePriority,
        timeout: Duration,
        with: impl FnOnce(&mut State),
    ) -> Result<(), AsynError> {
        let bound = self.bound.get().expect("a live interface is bound");
        let mut state = self.state.lock();
        if !action.polls() && self.tell_first(&mut state).is_none() {
            return Ok(());
        }
        let failed = state.look == Look::Failed && action == IoAction::AsyncRead && !state.gpib;
        let wait = state.open(action);
        with(&mut state);
        let status = if failed {
            state.look = Look::Failed;
            self.poll_later(&mut state);
            Ok(())
        } else if bound.port.can_block() {
            self.cell().unqueue();
            self.queue_request(priority, timeout)
        } else {
            // called back before this returns, no request is ever queued
            MutexGuard::unlocked(&mut state, || self.queue_request(priority, timeout))
        };
        if status.is_err() && matches!(state.stands(wait), Wait::Open(_)) {
            match action {
                // silently try again later
                IoAction::AsyncRead | IoAction::AsyncReadMore => self.poll_later(&mut state),
                _ => {
                    state.io_action = IoAction::None;
                    state.wait = Wait::Closed;
                }
            }
        }
        if state.lost {
            self.wind(&state);
        }
        status
    }

    /// Before the port has a request of the client's own: the `@init` of a
    /// connection still held goes first. Whether one was; `None` when that
    /// ended the run that asks.
    fn tell_first(self: &Arc<Self>, state: &mut MutexGuard<'_, State>) -> Option<bool> {
        let run = state.run;
        let held = state.holds_input() && state.news != News::Told;
        if matches!(state.news, News::Come | News::Held) {
            state.told = None;
            MutexGuard::unlocked(state, || {
                self.behind_input(|me, client| {
                    me.tell_news(client, None);
                })
            });
        }
        (state.run == run).then_some(held)
    }

    /// `pasynManager->queueRequest(pasynUser, priority, timeout)`; a zero
    /// `timeout` arms no queue timer, as C's does not.
    fn queue_request(&self, priority: QueuePriority, timeout: Duration) -> Result<(), AsynError> {
        self.queue(&self.cell(), priority, timeout)
    }

    fn queue(
        &self,
        cell: &Arc<RequestCell>,
        priority: QueuePriority,
        timeout: Duration,
    ) -> Result<(), AsynError> {
        let bound = self.bound.get().expect("a live interface is bound");
        let mut user = AsynUser::new(0)
            .with_addr(bound.addr)
            .with_priority(priority);
        if !timeout.is_zero() {
            user = user.with_queue_timeout(timeout);
        }
        bound.port.queue_request(cell, &user).map(|_| ())
    }

    /// `reportAsynStatus(status, name)`: each change of status once.
    fn report_asyn_status(&self, status: &Result<(), AsynError>, name: &str) {
        let now = status
            .as_ref()
            .map_or_else(AsynError::status, |_| AsynStatus::Success);
        {
            let mut state = self.state.lock();
            if state.previous_asyn_status == now {
                return;
            }
            state.previous_asyn_status = now;
        }
        match status {
            Ok(()) => stream_error(&cmsg!(
                self.client_name,
                " ",
                name,
                ": status returned to normal\n"
            )),
            Err(e) => stream_error(&cmsg!(self.client_name, " ", name, ": ", e.message(), "\n")),
        }
    }

    /// `lockRequest(lockTimeout_ms)`: 0 waits for ever (`@init`).
    fn lock_request(self: &Arc<Self>, lock_timeout_ms: u64) -> bool {
        debug!(format!(
            "AsynDriverInterface::lockRequest({}, {lock_timeout_ms} msec)\n",
            self.client_name
        ));
        let timeout = Duration::from_millis(lock_timeout_ms);
        let status = self.request(IoAction::Lock, self.priority(), timeout, |state| {
            state.lock_timeout_ms = lock_timeout_ms
        });
        self.report_asyn_status(&status, "lockRequest");
        status.is_ok()
        // continues with:
        //    handleRequest() -> lockHandler() -> lockCallback()
        // or handleTimeout() -> lockCallback(StreamIoTimeout)
    }

    /// `lockHandler()`: now, we can have exclusive access (called by
    /// asynManager).
    fn lock_handler(&self, wait: u64) {
        debug!(format!(
            "AsynDriverInterface::lockHandler({})\n",
            self.client_name
        ));
        // as the run's end gives back what the cell has, no block comes after
        let Some(status) = self.waiting(wait, |_| self.cell().block_process_callback(false)) else {
            return;
        };
        let Some(client) = self.client() else {
            return;
        };
        if let Err(e) = status {
            stream_error(&cmsg!(
                self.client_name,
                " lockHandler: pasynManager->blockProcessCallback() failed: ",
                e.message(),
                "\n"
            ));
            self.answer(&*client, wait, Entry::Lock(StreamIoStatus::StreamIoFault));
            return;
        }
        self.answer(&*client, wait, Entry::Lock(StreamIoStatus::StreamIoSuccess));
    }

    /// `unlock()`: we don't need exclusive access any more.
    fn unlock(&self) -> bool {
        debug!(format!(
            "AsynDriverInterface::unlock({})\n",
            self.client_name
        ));
        if let Err(e) = self.cell().unblock_process_callback(false) {
            stream_error(&cmsg!(
                self.client_name,
                " unlock: pasynManager->unblockProcessCallback() failed: ",
                e.message(),
                "\n"
            ));
            return false;
        }
        true
    }

    /// `connectToAsynPort()`, on the port thread.
    fn connect_to_asyn_port(&self, port: &mut dyn PortCalls) -> bool {
        debug!(format!(
            "AsynDriverInterface::connectToAsynPort({})\n",
            self.client_name
        ));
        if !self.state.lock().connected {
            let status = port
                .call(&mut RequestOp::Connect, self.user_on_port())
                .map(|_| ());
            self.report_asyn_status(&status, "connectToAsynPort");
            if status.is_err() {
                return false;
            }
            self.state.lock().connected = true;
        }
        true
    }

    /// `connectRequest(connecttimeout_ms)`
    fn connect_request(self: &Arc<Self>, connecttimeout_ms: u64) -> bool {
        debug!(format!(
            "AsynDriverInterface::connectRequest {}\n",
            self.client_name
        ));
        let timeout = Duration::from_millis(connecttimeout_ms);
        let status = self.request(IoAction::Connect, QueuePriority::Connect, timeout, |_| ());
        self.report_asyn_status(&status, "connectRequest");
        status.is_ok()
        // continues with:
        //    handleRequest() -> connectHandler() -> connectCallback()
        // or handleTimeout() -> connectCallback(StreamIoTimeout)
    }

    /// `connectHandler()`
    fn connect_handler(&self, wait: u64, port: &mut dyn PortCalls) {
        let status = if self.connect_to_asyn_port(port) {
            StreamIoStatus::StreamIoSuccess
        } else {
            StreamIoStatus::StreamIoFault
        };
        if let Some(client) = self.client() {
            self.answer(&*client, wait, Entry::Connect(status));
        }
    }

    /// `disconnectRequest()`
    fn disconnect_request(self: &Arc<Self>) -> bool {
        debug!(format!(
            "AsynDriverInterface::disconnectRequest {}\n",
            self.client_name
        ));
        let priority = QueuePriority::Connect;
        let status = self.request(IoAction::Disconnect, priority, Duration::ZERO, |_| ());
        self.report_asyn_status(&status, "disconnectRequest");
        status.is_ok()
        // continues with:
        //    handleRequest() -> disconnectHandler()
    }

    /// `disconnectHandler()`
    fn disconnect_handler(&self, wait: u64, port: &mut dyn PortCalls) {
        let connected = self.state.lock().connected;
        debug!(format!(
            "AsynDriverInterface::disconnectHandler {} is {} disconnected\n",
            self.client_name,
            if connected { "not yet" } else { "already" }
        ));
        let mut status = StreamIoStatus::StreamIoSuccess;
        if connected {
            match port.call(&mut RequestOp::Disconnect, self.user_on_port()) {
                // C's message names connectRequest.
                Err(e) => {
                    stream_error(&cmsg!(
                        self.client_name,
                        " connectRequest: pasynCommon->disconnect() failed: ",
                        e.message(),
                        "\n"
                    ));
                    status = StreamIoStatus::StreamIoFault;
                }
                Ok(_) => self.state.lock().connected = false,
            }
        }
        if let Some(client) = self.client() {
            self.answer(&*client, wait, Entry::Disconnect(status));
        }
    }

    /// `finish()`: the run is over. What it still has on the port is given
    /// back, a lock it waits for or C's `finishProtocol` could not unlock
    /// included; C leaves both, and every other user of the port waits for
    /// good.
    fn finish(&self) {
        debug!(format!(
            "AsynDriverInterface::finish({}) start\n",
            self.client_name
        ));
        let (run, due) = {
            let mut state = self.state.lock();
            state.io_action = IoAction::None;
            state.wait = Wait::Closed;
            state.unsent = false;
            state.run += 1;
            state.wake |= state.news == News::Told;
            let early = std::mem::take(&mut state.early_event);
            if state.received_event == 0 {
                state.received_event = early;
            }
            self.wind(&state);
            (state.run, state.news_wake().is_some())
        };
        // the client finishes holding what it holds for `cancel_timer`
        if !due {
            self.timer.cancel();
        }
        let bound = self.bound.get().expect("a live interface is bound");
        let mut requests = bound.requests.lock();
        requests.retired.retain(|cell| !cell.give_up());
        if requests.cell.give_up() {
            requests.handler.run.store(run, Ordering::Relaxed);
        } else {
            let inner = requests.handler.inner.clone();
            let next = Requests::new(&bound.port, inner, run);
            requests.handler = next.handler;
            let ended = std::mem::replace(&mut requests.cell, next.cell);
            requests.retired.push(ended);
        }
        drop(requests);
        debug!(format!(
            "AsynDriverInterface::finish({}) done\n",
            self.client_name
        ));
    }

    /// The `pasynUser` of a call the port thread makes from a callback.
    fn user_on_port(&self) -> AsynUser {
        let bound = self.bound.get().expect("a live interface is bound");
        AsynUser::new(0).with_addr(bound.addr)
    }

    /// [`Self::user_on_port`] with `pasynUser->timeout` set.
    fn user_timed(&self, timeout: Duration) -> AsynUser {
        self.user_on_port().with_timeout(timeout)
    }

    /// `writeRequest(output, size, writeTimeout_ms)`: we want to write
    /// something.
    fn write_request(self: &Arc<Self>, output: &[u8], write_timeout_ms: u64) -> bool {
        debug!(
            "AsynDriverInterface::writeRequest(",
            self.client_name,
            ", \"",
            StreamBuffer::from_bytes(output).expand(),
            format!("\", {write_timeout_ms} msec)\n")
        );
        let timeout = Duration::from_millis(write_timeout_ms);
        let status = self.request(IoAction::Write, self.priority(), timeout, |state| {
            state.output.clear();
            state.output.extend_from_slice(output);
            state.write_timeout_ms = write_timeout_ms;
            state.unsent = true;
        });
        self.report_asyn_status(&status, "writeRequest");
        status.is_ok()
        // continues with:
        //    handleRequest() -> writeHandler() -> writeCallback()
        // or handleTimeout() -> writeCallback(StreamIoTimeout)
    }

    /// The part of [`Self::write_handler`] at the port: how the last write
    /// ended, what it wrote and its message. `None` for a run that waits no
    /// more.
    fn write_output(
        &self,
        wait: u64,
        port: &mut dyn PortCalls,
        gpib: bool,
        write_timeout: Duration,
        output: &[u8],
    ) -> Option<(AsynStatus, usize, String)> {
        if !gpib {
            // discard any early input, but forward it to potential async
            // records thus do not use pasynOctet->flush()
            // unfortunately we cannot do this with GPIB because addressing a
            // device as talker when it has nothing to say is an error.
            let kept = self.client().filter(|client| client.keeps_old_input());
            let kept = kept.map(|client| {
                let own = client.get_in_terminator();
                // a larger read may end in the midst of a line
                let size = if own.is_some() { 1 } else { 256 };
                let end = own.unwrap_or_else(|| self.state.lock().port_eos.to_vec());
                (Instant::now(), size, end)
            });
            let mut tail = Vec::new();
            loop {
                debug!(format!(
                    "AsynDriverInterface::writeHandler({}): reading old input\n",
                    self.client_name
                ));
                let last = kept
                    .as_ref()
                    .filter(|(began, ..)| began.elapsed() >= write_timeout);
                let buf_size = last.map_or(256, |(_, size, _)| *size);
                let read = port.octet_read(
                    OctetReadOp::Read { buf_size },
                    self.user_timed(Duration::ZERO),
                );
                let ended = read.eom().contains(EomReason::EOS);
                let took = read.took_input();
                let (received, read) = read.into_parts();
                let received = &received[..];
                let status = read.map_or_else(|e| e.status(), |()| AsynStatus::Success);
                if status == AsynStatus::Error || !took {
                    break;
                }
                debug!(
                    format!(
                        "AsynDriverInterface::writeHandler({}): flushing {} bytes: \"",
                        self.client_name,
                        received.len()
                    ),
                    StreamBuffer::from_bytes(received).expand(),
                    "\"\n"
                );
                if status != AsynStatus::Success {
                    break;
                }
                tail.extend_from_slice(received);
                if last.is_some_and(|(began, _, end)| {
                    ended || tail.ends_with(end) || began.elapsed() >= write_timeout + LINE_ENDS
                }) {
                    break;
                }
                let end = kept.as_ref().map_or(0, |(.., end)| end.len());
                tail.drain(..tail.len().saturating_sub(end));
            }
        } else {
            debug!(format!(
                "AsynDriverInterface::writeHandler({}): flushing old input\n",
                self.client_name
            ));
            let _ = port.call(&mut RequestOp::Flush, self.user_timed(Duration::ZERO));
        }

        // discard any early events, and with them a mask whose wait timed out:
        // it would take the event this output brings
        self.waiting(wait, |state| {
            state.unsent = false;
            state.put_back.clear();
            let early = std::mem::take(&mut state.received_event);
            if state.news == News::Told {
                state.early_event = early;
                // a driver may call the answer back inside its write
                state.turn(News::No);
            }
            state.event_mask = 0;
        })?;

        // has stream already added a terminator or should asyn do so?
        let mut old_eos = None;
        if self
            .client()
            .is_some_and(|c| c.get_out_terminator().is_some())
        {
            // stream has already added eos, don't do it again in asyn. C keeps
            // no old terminator when getOutputEos fails; asyn-rs's cannot.
            old_eos = port
                .call(&mut RequestOp::GetOutputEos, self.user_timed(write_timeout))
                .ok()
                .map(|r| r.data.unwrap_or_default());
            let _ = port.call(
                &mut RequestOp::SetOutputEos { eos: Vec::new() },
                self.user_timed(write_timeout),
            );
        }
        let mut write_try = 0;
        let (status, written, message) = loop {
            let (status, written, message) = match port.call(
                &mut RequestOp::OctetWrite {
                    data: output.to_vec(),
                },
                self.user_timed(write_timeout),
            ) {
                Ok(r) => (AsynStatus::Success, r.nbytes, String::new()),
                Err(e) => (e.status(), e.partial_write().unwrap_or(0), e.message()),
            };
            debug!(
                "AsynDriverInterface::writeHandler(",
                self.client_name,
                "): write(..., \"",
                StreamBuffer::from_bytes(output).expand(),
                format!(
                    "\", outputSize={}, written={written}) [timeout={} sec] = {} {message}{}\n",
                    output.len(),
                    CFloat(write_timeout.as_secs_f64()).g(),
                    status_str(status),
                    match (status, write_try) {
                        (AsynStatus::Success, _) => "",
                        (_, 0) => " try to connect",
                        _ => " failed twice",
                    }
                )
            );
            // When devices goes offline, we get an error only at next write.
            // Maybe the device has re-connected meanwhile? Let's try once more.
            let again = status == AsynStatus::Error && write_try == 0;
            write_try += 1;
            if !(again && self.connect_to_asyn_port(port)) {
                break (status, written, message);
            }
        };
        if let Some(eos) = old_eos {
            // restore asyn terminator
            let _ = port.call(
                &mut RequestOp::SetOutputEos { eos },
                self.user_timed(write_timeout),
            );
        }

        Some((status, written, message))
    }

    /// `writeHandler()`: now, we can write (called by asynManager).
    fn write_handler(self: &Arc<Self>, run: u64, wait: u64, port: &mut dyn PortCalls) {
        debug!(format!(
            "AsynDriverInterface::writeHandler({})\n",
            self.client_name
        ));
        let Some((gpib, write_timeout_ms, lock_timeout_ms, output)) = self.waiting(wait, |state| {
            (
                state.gpib,
                state.write_timeout_ms,
                state.lock_timeout_ms,
                std::mem::take(&mut state.output),
            )
        }) else {
            return;
        };
        self.state.lock().writing = Writing::Yes;
        let write_timeout = Duration::from_millis(write_timeout_ms);
        let written = self.write_output(wait, port, gpib, write_timeout, &output);
        let lost = self.state.lock().written();
        if lost {
            self.tell_connection(false, false);
        }
        let (Some((status, written, message)), Some(client)) = (written, self.client()) else {
            return;
        };
        let timeout = CFloat(secs(write_timeout_ms)).g().to_string();
        match status {
            AsynStatus::Success => {
                let rest = &output[written.min(output.len())..];
                if !rest.is_empty() {
                    let Some(cell) = self.waiting(wait, |state| {
                        state.output = rest.to_vec();
                        self.cell()
                    }) else {
                        return;
                    };
                    let timeout = Duration::from_millis(lock_timeout_ms);
                    let status = self.queue(&cell, self.priority(), timeout);
                    self.report_asyn_status(&status, "writeHandler");
                    if status.is_err() {
                        self.answer(&*client, wait, Entry::Write(StreamIoStatus::StreamIoFault));
                    }
                    // continues with:
                    //    handleRequest() -> writeHandler() -> writeCallback()
                    // or handleTimeout() -> writeCallback(StreamIoTimeout)
                    return;
                }
                self.answer(
                    &*client,
                    wait,
                    Entry::Write(StreamIoStatus::StreamIoSuccess),
                );
            }
            AsynStatus::Timeout => {
                stream_error(&cmsg!(
                    self.client_name,
                    ": asynTimeout (",
                    timeout,
                    " sec) in write: ",
                    message,
                    "\n"
                ));
                self.answer(
                    &*client,
                    wait,
                    Entry::Write(StreamIoStatus::StreamIoTimeout),
                );
            }
            AsynStatus::Overflow => {
                stream_error(&cmsg!(
                    self.client_name,
                    ": asynOverflow in write: ",
                    message,
                    "\n"
                ));
                self.answer(&*client, wait, Entry::Write(StreamIoStatus::StreamIoFault));
            }
            AsynStatus::Error => {
                if !self.state.lock().connected {
                    self.finds_offline(Some(run));
                } else {
                    stream_error(&cmsg!(
                        self.client_name,
                        ": asynError in write: ",
                        message,
                        "\n"
                    ));
                    self.answer(&*client, wait, Entry::Write(StreamIoStatus::StreamIoFault));
                }
            }
            AsynStatus::Disconnected => {
                stream_error(&cmsg!(
                    self.client_name,
                    ": asynDisconnected in write: ",
                    message,
                    "\n"
                ));
                self.offline(Some(run));
            }
            AsynStatus::Disabled => {
                stream_error(&cmsg!(
                    self.client_name,
                    ": asynDisabled in write: ",
                    message,
                    "\n"
                ));
                self.answer(&*client, wait, Entry::Write(StreamIoStatus::StreamIoFault));
            }
        }
    }

    /// `startTimer(timeout)`: [`Self::timer_expired`] in `timeout` seconds
    /// and half a sleep quantum, unless started again or canceled first.
    /// C's timer queue thread runs at `epicsThreadPriorityMin + 10`
    /// (epicsTimer.h:84), below every callback band but the lowest.
    ///
    /// An interface no `iocBuild` ran for arms bands still in `cbInit`, or
    /// the expiry would be refused.
    fn start_timer(&self, state: &mut State, timeout: f64, wait: fn(Instant) -> Wait) {
        let delay = duration_from_secs(timeout + thread_sleep_quantum() * 0.5);
        self.start_timer_at(state, deadline_from_now(delay), wait);
    }

    fn start_timer_at(&self, state: &mut State, due: Instant, wait: fn(Instant) -> Wait) {
        state.wait = wait(due);
        self.wind(state);
    }

    /// Sets the timer for the wait it is the clock of, or for news that is due
    /// before. A loss makes it go off at once: a run that begins to listen is
    /// still in its own request, where it can not be told.
    fn wind(&self, state: &State) {
        let wait = match state.wait {
            Wait::Closed => None,
            _ if state.lost => Some(Instant::now()),
            Wait::Open(_) => None,
            Wait::Timed(due) | Wait::Unread(due) => Some(due),
        };
        if let Some(due) = wait.into_iter().chain(state.news_wake()).min() {
            let delay = due.saturating_duration_since(Instant::now());
            background_arm();
            start_cell_background(CallbackPriority::Low, delay, &self.timer);
        }
    }

    /// The rest of a line is to come within `ReadTimeout`, whatever the port
    /// does in that time.
    fn line_begun(&self, state: &mut State, wait: fn(Instant) -> Wait) {
        state.io_action = IoAction::AsyncReadMore;
        self.start_timer(state, secs(state.read_timeout_ms), wait);
    }

    /// `cancelTimer()`, `wanted` still so: held by the client, so an expiry
    /// it runs has ended or finds the cancel.
    fn cancel_timer(&self, wanted: impl Fn() -> bool) {
        let cancel = || {
            if wanted() {
                self.timer.cancel()
            }
        };
        match self.client() {
            Some(client) => client.hold(&mut || cancel()),
            None => cancel(),
        }
    }

    /// `readRequest(replyTimeout_ms, readTimeout_ms, expectedLength, async)`:
    /// we want to read something.
    fn read_request(
        self: &Arc<Self>,
        reply_timeout_ms: u64,
        read_timeout_ms: u64,
        expected_length: isize,
        action: IoAction,
        clock: impl FnOnce(&mut State),
    ) -> bool {
        let async_ = action != IoAction::Read;
        debug!(format!(
            "AsynDriverInterface::readRequest({}, {reply_timeout_ms} msec reply, \
             {read_timeout_ms} msec read, expect {} bytes, async={})\n",
            self.client_name,
            expected_length as usize,
            if async_ { "yes" } else { "no" }
        ));
        // First poll for input (no timeout), later poll periodically if
        // no other input arrives from intrCallbackOctet()
        let (queue_timeout, queue_timeout_s) = if async_ {
            (Duration::ZERO, -1.0)
        } else {
            (
                Duration::from_millis(reply_timeout_ms),
                secs(reply_timeout_ms),
            )
        };
        let priority = self.client_priority();
        let status = self.request(action, self.priority(), queue_timeout, |state| {
            state.read_timeout_ms = read_timeout_ms;
            state.reply_timeout_ms = reply_timeout_ms;
            state.expected_length = expected_length;
            clock(state);
        });
        debug!(format!(
            "AsynDriverInterface::readRequest {}: queueRequest(..., priority={priority}, \
             queueTimeout={} sec) = {} [async={async_}] {}\n",
            self.client_name,
            CFloat(queue_timeout_s).g(),
            status_str(
                status
                    .as_ref()
                    .map_or_else(AsynError::status, |_| AsynStatus::Success)
            ),
            status
                .as_ref()
                .err()
                .map(AsynError::message)
                .unwrap_or_default()
        ));
        if !async_ {
            self.report_asyn_status(&status, "readRequest");
        }
        // Not queued for some reason (e.g. disconnected)
        status.is_ok() || async_
        // continues with:
        //    handleRequest() -> readHandler() -> readCallback()
        // or handleTimeout() -> readCallback(StreamIoTimeout)
    }

    /// `readHandler()`: now, we can read (called by asynManager).
    fn read_handler(self: &Arc<Self>, run: u64, wait: u64, port: &mut dyn PortCalls) {
        let Some(client) = self.client() else {
            return;
        };
        let Some((mut bytes_to_read, buffersize, reply_timeout_ms, read_timeout_ms, stands, poll)) =
            self.waiting(wait, |state| {
                if state.look == Look::No {
                    state.look = Look::First;
                } else if state.look == Look::Failed {
                    state.look = Look::Empty;
                }
                let mut bytes_to_read = state.peeksize;
                let buffersize = if state.expected_length > 0 {
                    if state.peeksize > 1 {
                        // we can't peek, try to read whole message
                        bytes_to_read = state.expected_length as usize;
                    }
                    state.expected_length as usize
                } else {
                    state.input_buffer.capacity()
                };
                state.input_buffer.clear().reserve(buffersize);
                (
                    bytes_to_read,
                    buffersize,
                    state.reply_timeout_ms,
                    state.read_timeout_ms,
                    state.wait,
                    state.io_action != IoAction::Read,
                )
            })
        else {
            return;
        };
        // Setup eos if required.
        let streameos = client.get_in_terminator();
        let streameoslen = streameos.as_ref().map_or(0, Vec::len);
        let mut deveos: &[u8] = streameos.as_deref().unwrap_or_default();
        let mut oldeos = None;
        // streameos == None means: don't change eos
        if streameos.is_some()
            && let Ok(old) = port.call(&mut RequestOp::GetInputEos, self.user_on_port())
        {
            let old = old.data.unwrap_or_default();
            // device (e.g. GPIB) might not accept full eos length
            while deveos != old.as_slice() {
                match port.call(
                    &mut RequestOp::SetInputEos {
                        eos: deveos.to_vec(),
                    },
                    self.user_on_port(),
                ) {
                    Ok(_) => {
                        debug2!(
                            "AsynDriverInterface::readHandler(",
                            self.client_name,
                            ") input EOS changed from \"",
                            StreamBuffer::from_bytes(&old).expand(),
                            "\" to \"",
                            StreamBuffer::from_bytes(deveos).expand(),
                            "\"\n"
                        );
                        break;
                    }
                    Err(e) => {
                        deveos = deveos.get(1..).unwrap_or_default();
                        if deveos.is_empty() {
                            stream_error(&cmsg!(
                                self.client_name,
                                ": warning: pasynOctet->setInputEos() failed: ",
                                e.message(),
                                "\n"
                            ));
                            break;
                        }
                    }
                }
            }
            oldeos = Some(old);
        }

        // A readMore larger than the buffer is read whole here; C reads it
        // into inputBuffer's `buffersize` bytes and writes past them.
        if poll {
            // In AsyncRead mode just poll and read as much as possible
            bytes_to_read = buffersize;
        }
        let mut timeout = match stands {
            Wait::Open(Some(due)) | Wait::Timed(due) | Wait::Unread(due) => secs_until(due),
            _ if poll => 0.0,
            _ => secs(reply_timeout_ms),
        };
        // An I/O Intr record has its input by callback alone. Where the port
        // calls back what it reads, a read of the `@init` gives a copy, or
        // what the read of another left above the driver, and waits on for the
        // answer.
        let copies = !poll && client.keeps_old_input();
        let calls_back = port.calls_back_octets();
        let mut wait_for_reply = true;
        let mut drains = false;
        // The connection that gave the `in` the beginning of a line.
        let mut begun = None;
        let mut kept_size = 0;
        // ReplyTimeout from here, then ReadTimeout from the last input.
        let mut end = deadline_from_now(duration_from_secs(timeout));
        loop {
            let mut read_more: isize = 0;
            let mut ignored = false;
            let mut took = true;
            // C's `received` is `buffer.len() - taken_back`: -1 when the EOS
            // layer takes back a terminator byte the last read delivered
            // (asynInterposeEos.c:201-204).
            let put_back = self.state.lock().put_back.pop_front();
            let (piece, read, called_back) = match put_back {
                Some(piece) => (piece, Ok(()), false),
                None => {
                    let asked = deadline_from_now(duration_from_secs(timeout));
                    let read = port.octet_read(
                        OctetReadOp::Read {
                            buf_size: bytes_to_read,
                        },
                        self.user_timed(duration_from_secs(timeout)),
                    );
                    took = read.took_input();
                    let (taken_back, eom) = (read.taken_back(), read.eom());
                    // to a record that listens
                    let called_back = calls_back && self.octet.lock().is_some();
                    let asked = asked.min(Instant::now());
                    self.state.lock().finds(asked, &read, called_back);
                    let (data, read) = read.into_parts();
                    let piece = Piece {
                        data,
                        eom,
                        taken_back,
                    };
                    (piece, read, called_back)
                }
            };
            let Piece {
                data: mut buffer,
                eom: mut eom_reason,
                mut taken_back,
            } = piece;
            let (mut status, message) = match read {
                Ok(()) => (AsynStatus::Success, String::new()),
                Err(e) => (e.status(), e.message()),
            };
            let in_entry = client.in_entry();
            let (heard, mut keeps, io_action, connected, connection, superseded, between) = {
                let state = self.state.lock();
                (
                    state.heard() && !in_entry,
                    !state.kept.is_empty(),
                    state.io_action,
                    state.connected,
                    state.connection,
                    state.stands(wait) == Wait::Closed,
                    state.run == run && state.io_action == IoAction::None,
                )
            };
            let awaited = io_action == IoAction::Read && !superseded;
            let own = awaited && !heard && !keeps;
            // An `in` that waits by now takes it, as in C, where no callback
            // gives it that; but not the rest of a line another had begun.
            let nothing = buffer.is_empty() && eom_reason.c_reason() == 0;
            let taken = own || called_back || begun == Some(connection);
            let puts_back =
                !(taken || nothing) && (io_action == IoAction::Read || heard && !poll || keeps);
            // Some drivers, as the UDP server port's, never time out: a read
            // of nothing is a success there. The `in` that waits looks again
            // until its time is over, where C's looks for ever and keeps the
            // port. A process that ends waits for the port.
            if status == AsynStatus::Success && nothing {
                let waits = own && connected;
                if waits && Instant::now() < end && !exit::begun() {
                    timeout = secs_until(end);
                    continue;
                }
                if waits || !awaited || drains {
                    status = AsynStatus::Timeout;
                }
            }
            let received = buffer.len() as isize - taken_back as isize;
            let drained = drains && status == AsynStatus::Timeout;
            if !(status == AsynStatus::Timeout && timeout == 0.0 && received == 0) {
                debug!(
                    format!(
                        "AsynDriverInterface::readHandler({}): ioAction={} \
                         read({bytes_to_read} bytes, timeout={} sec) returned status {}: \
                         received={} bytes, eomReason={}, buffer=\"",
                        self.client_name,
                        io_action.to_str(),
                        CFloat(timeout).g(),
                        status_str(status),
                        received,
                        eom_reason_str(eom_reason)
                    ),
                    StreamBuffer::from_bytes(&buffer).expand(),
                    "\"\n"
                );
            }
            // asyn 4.16 sets reason to ASYN_EOM_END when device disconnects.
            if !connected {
                eom_reason |= EomReason::END;
            }
            let polled = timeout == 0.0 || poll && timeout < secs(read_timeout_ms);
            let mut silent = 0.0;
            if status == AsynStatus::Timeout && (polled || puts_back) && received > 0 {
                // Jens Eden (PTB) pointed out that polling asynInterposeEos
                // with timeout = 0.0 returns asynTimeout even when bytes
                // have been received, but not yet the terminator. So it does
                // with what was left of a line's time, all of it gone by
                // since the last byte.
                status = AsynStatus::Success;
                silent = timeout;
            }
            let copied = copies && called_back;
            if copied && status != AsynStatus::Success {
                buffer.clear();
            }
            let copy = copied && own && status == AsynStatus::Success;
            let line_ends = eom_reason.intersects(EomReason::END | EomReason::EOS);
            let in_time = !matches!(status, AsynStatus::Success | AsynStatus::Timeout);
            if in_time && !calls_back && io_action == IoAction::AsyncRead {
                self.waiting(wait, |state| state.look = Look::Failed);
            }
            match status {
                AsynStatus::Success if puts_back => {
                    let mut state = self.state.lock();
                    if kept_size >= INPUT_SIZE || state.kept.is_empty() {
                        state.kept.clear();
                        kept_size = 0;
                    }
                    kept_size += buffer.len().max(1);
                    state.kept.push_back(Piece {
                        data: buffer,
                        eom: eom_reason,
                        taken_back,
                    });
                    keeps = true;
                    read_more = -1;
                    ignored = true;
                }
                AsynStatus::Success => {
                    if !own || copy {
                        debug!(
                            format!(
                                "AsynDriverInterface::readHandler({}): AsyncRead poll: \
                                 received {} of {bytes_to_read} bytes \"",
                                self.client_name, received
                            ),
                            StreamBuffer::from_bytes(&buffer).expand(),
                            format!(
                                "\" eomReason={} [data ignored]\n",
                                eom_reason_str(eom_reason)
                            )
                        );
                        // ignore what we got from here: input was already
                        // handled by asynReadHandler(); read until no more
                        // input is available
                        read_more = -1;
                        ignored = true;
                        begun = begun.filter(|_| !line_ends);
                    } else {
                        debug!(
                            format!(
                                "AsynDriverInterface::readHandler({}): \
                                 received {} of {bytes_to_read} bytes \"",
                                self.client_name, received
                            ),
                            StreamBuffer::from_bytes(&buffer).expand(),
                            format!("\" eomReason={}\n", eom_reason_str(eom_reason))
                        );
                        // asynOctet->read() cuts off terminator, but if
                        // stream has set a terminator which is longer than
                        // what the device (e.g. GPIB) can handle, only the
                        // last part is cut. Restore complete terminator and
                        // leave it to StreamCore to find out if this was
                        // really the end of the input.
                        // C skips the terminator bytes that would land before
                        // the buffer while `received` < 0.
                        if deveos.len() < streameoslen && eom_reason.contains(EomReason::EOS) {
                            let skip = taken_back.min(deveos.len());
                            buffer.extend_from_slice(&deveos[skip..]);
                            taken_back -= skip;
                            eom_reason.remove(EomReason::EOS);
                        }
                        read_more = self.answer(
                            &*client,
                            wait,
                            Entry::Read(
                                if eom_reason.intersects(EomReason::END | EomReason::EOS) {
                                    StreamIoStatus::StreamIoEnd
                                } else {
                                    StreamIoStatus::StreamIoSuccess
                                },
                                if taken_back > 0 {
                                    ReadInput::TakeBack(taken_back)
                                } else {
                                    ReadInput::Bytes(&buffer)
                                },
                            ),
                        );
                        begun = (read_more != 0 && !line_ends).then_some(connection);
                    }
                }
                AsynStatus::Timeout if drains => {
                    read_more = -1;
                    ignored = true;
                }
                AsynStatus::Timeout if superseded => {}
                AsynStatus::Timeout if poll => {
                    // Not the end of a line: what the poll read and ignored
                    // the record has had, and a line begun is the timer's.
                    debug2!(format!(
                        "AsynDriverInterface::readHandler({}): \
                         no async input, retry in in {} seconds\n",
                        self.client_name,
                        CFloat(secs(reply_timeout_ms)).g()
                    ));
                    // start next poll after timer expires
                    self.end_poll(wait);
                    // continues with:
                    //    timerExpired() -> queueRequest() ->
                    //                 handleRequest() -> readHandler()
                    // or intrCallbackOctet() -> asynReadHandler()
                }
                AsynStatus::Timeout if buffer.is_empty() && wait_for_reply => {
                    // reply timeout
                    debug!(format!(
                        "AsynDriverInterface::readHandler({}): no reply\n",
                        self.client_name
                    ));
                    self.fail_read(
                        wait,
                        |stands| stands == Wait::Open(None),
                        StreamIoStatus::StreamIoNoReply,
                        buffer,
                    );
                }
                AsynStatus::Timeout => {
                    // read timeout
                    debug!(
                        format!(
                            "AsynDriverInterface::readHandler({}): ioAction={}, \
                             timeout [{} sec] after {} of {bytes_to_read} bytes \"",
                            self.client_name,
                            io_action.to_str(),
                            CFloat(timeout).g(),
                            buffer.len()
                        ),
                        StreamBuffer::from_bytes(&buffer).expand(),
                        "\"\n"
                    );
                    if heard {
                        // we already got the data from asynReadHandler()
                        buffer.clear();
                    }
                    self.fail_read(
                        wait,
                        |stands| matches!(stands, Wait::Open(_)),
                        StreamIoStatus::StreamIoTimeout,
                        buffer,
                    );
                }
                AsynStatus::Overflow => {
                    {
                        let mut state = self.state.lock();
                        if bytes_to_read == 1 {
                            // device does not support peeking
                            // try to read whole message next time
                            state.input_buffer.clear().reserve(100);
                        } else {
                            // buffer was still too small
                            // try larger buffer next time
                            let capacity = state.input_buffer.capacity();
                            state.input_buffer.clear().reserve(capacity * 2);
                        }
                        state.peeksize = state.input_buffer.capacity();
                    }
                    // deliver whatever we could save
                    stream_error(&cmsg!(
                        self.client_name,
                        ": asynOverflow in read: ",
                        message,
                        "\n"
                    ));
                    self.fail_read(
                        wait,
                        |stands| stands != Wait::Closed,
                        StreamIoStatus::StreamIoFault,
                        buffer,
                    );
                }
                AsynStatus::Error => {
                    if !connected {
                        self.finds_offline(Some(run));
                    } else {
                        stream_error(&cmsg!(
                            self.client_name,
                            ": asynError in read: ",
                            message,
                            "\n"
                        ));
                        self.fail_read(
                            wait,
                            |stands| stands != Wait::Closed,
                            StreamIoStatus::StreamIoFault,
                            buffer,
                        );
                    }
                }
                AsynStatus::Disconnected => {
                    stream_error(&cmsg!(
                        self.client_name,
                        ": asynDisconnected in read: ",
                        message,
                        "\n"
                    ));
                    self.state.lock().connected = false;
                    self.offline(Some(run));
                }
                AsynStatus::Disabled => {
                    stream_error(&cmsg!(
                        self.client_name,
                        ": asynDisabled in read: ",
                        message,
                        "\n"
                    ));
                    self.fail_read(
                        wait,
                        |stands| stands != Wait::Closed,
                        StreamIoStatus::StreamIoFault,
                        Vec::new(),
                    );
                }
            }
            // The port gives no more than that; only the rest of a line begun is
            // read for at once. One that calls its reads back is read as by C.
            let ends = ignored && !took && status == AsynStatus::Success;
            if ends && !calls_back && !self.awaits_rest(wait) {
                // No read is left to hear a loss by this one.
                let lost = !self.user.lock().is_connected().unwrap_or(false);
                if lost {
                    self.offline(Some(run));
                }
                if heard || keeps || !poll {
                    self.put_back(wait);
                } else if !lost {
                    self.end_poll(wait);
                }
                break;
            }
            // What has come is always read. More is waited for only while no
            // other request of the run is queued or may still come.
            drains = ignored
                && (heard || between || keeps || !io_action.is_read() && self.cell().is_queued());
            let drained = drains && drained;
            // The `in` that waits has its own read queued.
            let hands_over = io_action == IoAction::Read && !(taken || heard);
            if drained || hands_over || read_more == 0 {
                if drained || keeps {
                    self.put_back(wait);
                }
                break;
            }
            bytes_to_read = if read_more > 0 {
                read_more as usize
            } else {
                self.state.lock().input_buffer.capacity()
            };
            debug!(format!(
                "AsynDriverInterface::readHandler({}) readMore={read_more} \
                 bytesToRead={bytes_to_read}\n",
                self.client_name
            ));
            let left = secs(read_timeout_ms) - silent;
            timeout = match self.state.lock().stands(wait) {
                _ if drains => 0.0,
                Wait::Open(None) if ignored && awaited => secs_until(end),
                Wait::Open(Some(due)) | Wait::Timed(due) | Wait::Unread(due) => {
                    left.min(secs_until(due))
                }
                _ => left,
            };
            wait_for_reply = false;
            if !drains {
                end = deadline_from_now(duration_from_secs(timeout));
            }
        }

        // restore original EOS. C restores only when the old terminator
        // differs from the one set in length and in bytes
        // (AsynDriverInterface.cc:1088-1089), so an old terminator of the
        // same length stays replaced, and not at all once the port is gone
        // or disabled (:1056-1072); here any different one is restored.
        if let Some(oldeos) = oldeos
            && deveos != oldeos.as_slice()
        {
            let _ = port.call(
                &mut RequestOp::SetInputEos {
                    eos: oldeos.clone(),
                },
                self.user_on_port(),
            );
            debug2!(
                "AsynDriverInterface::readHandler(",
                self.client_name,
                ") input EOS restored from \"",
                StreamBuffer::from_bytes(deveos).expand(),
                "\" to \"",
                StreamBuffer::from_bytes(&oldeos).expand(),
                "\"\n"
            );
        }
    }

    /// `supportsEvent()`: can we handle the StreamDevice command 'event'?
    fn supports_event(self: &Arc<Self>) -> bool {
        let mut events = self.events.lock();
        if events.is_some() {
            return true;
        }
        let bound = self.bound.get().expect("a live interface is bound");
        let mut message = String::new();
        // look for interfaces for events; no asynInt32 available, thus try
        // asynUInt32
        for (iface, mask) in [
            (InterfaceType::Int32, None),
            (InterfaceType::UInt32Digital, Some(0xFFFF_FFFF)),
        ] {
            if !bound.port.has_interface(iface) {
                continue;
            }
            let me = Arc::downgrade(self);
            let filter = InterruptFilter {
                // required for GPIB
                reason: Some(ASYN_REASON_SIGNAL),
                addr: Some(bound.addr),
                uint32_mask: mask,
                iface: Some(iface),
                ..InterruptFilter::default()
            };
            match bound.port.interrupts().register_sync_callback(
                filter,
                move |value: &InterruptValue| {
                    if let Some(me) = me.upgrade() {
                        me.intr_callback(&value.value);
                    }
                },
            ) {
                Ok(subscription) => {
                    *events = Some(subscription);
                    return true;
                }
                Err(e) => message = e.message(),
            }
        }
        stream_error(&cmsg!(
            self.client_name,
            ": port ",
            self.name,
            " does not allow to register for Int32 or UInt32 interrupts: ",
            message,
            "\n"
        ));
        // no event interface available
        false
    }

    /// `supportsAsyncRead()`: hook "I/O Intr" support.
    fn supports_async_read(self: &Arc<Self>) -> bool {
        let mut octet = self.octet.lock();
        if octet.is_some() {
            return true;
        }
        let bound = self.bound.get().expect("a live interface is bound");
        let me = Arc::downgrade(self);
        let filter = InterruptFilter {
            reason: Some(self.user_on_port().reason),
            addr: Some(bound.port.param_list(bound.addr)),
            iface: Some(InterfaceType::Octet),
            user_addr: Some(bound.addr),
            ..InterruptFilter::default()
        };
        match bound.port.interrupts().register_sync_callback(
            filter,
            move |value: &InterruptValue| {
                if let Some(me) = me.upgrade() {
                    me.intr_callback_octet(value);
                }
            },
        ) {
            Ok(subscription) => {
                *octet = Some(subscription);
                true
            }
            Err(e) => {
                stream_error(&cmsg!(
                    self.client_name,
                    ": asyn port ",
                    self.name,
                    " does not support asynchronous input: ",
                    e.message(),
                    "\n"
                ));
                false
            }
        }
    }

    /// `intrCallbackOctet(data, numchars, eomReason)`
    fn intr_callback_octet(self: &Arc<Self>, value: &InterruptValue) {
        let ParamValue::Octet(data) = &value.value else {
            return;
        };
        let Some(client) = self.client() else {
            return;
        };
        if !client.interrupt_accept() {
            return; // too early to process records
        }
        let (io_action, landing, paused, unsent) = {
            let mut state = self.state.lock();
            state.lost &= data.is_empty();
            let paused = state.holds_input();
            (
                state.io_action,
                state.landing.clone(),
                paused,
                state.unsent || paused,
            )
        };
        debug!(
            format!(
                "AsynDriverInterface::asynReadHandler({}, buffer=\"",
                self.client_name
            ),
            StreamBuffer::from_bytes(data).expand(),
            format!(
                "\", received={} eomReason={}) ioAction={}\n",
                data.len(),
                eom_reason_str(value.eom_reason),
                io_action.to_str()
            )
        );
        if data.is_empty() && !self.user.lock().is_connected().unwrap_or(false) {
            // The read that found the connection gone, no empty line.
            return;
        }
        let cut_off = value.eom_reason.contains(EomReason::EOS);
        let came = Instant::now();
        let (silence, silent) = {
            let mut state = self.state.lock();
            let silence = state.last_input.is_none();
            // the terminator alone ends the line begun
            let silent = (cut_off || !data.is_empty()).then(|| state.has_input(came));
            // a piece of nothing puts the question off, as C's timer
            if state.last_input.is_some() {
                self.ask_in(state.silence);
            }
            (silence, silent)
        };
        let mut input = Input {
            buffer: data.clone(),
            received: data.len(),
            end: value.eom_reason.contains(EomReason::END),
            port_ends: false,
            port_eos: None,
            terminator: None,
            awaited: None,
            _landing: landing,
        };
        if cut_off || !data.is_empty() {
            let port = &self.bound.get().expect("a live interface is bound").port;
            let user = self.user_on_port();
            // Asked here, not where the callback runs: a read of another
            // client sets its own terminator for as long as it lasts.
            let deveos = || port.get_input_eos(&user).ok();
            if client.in_terminator_defined() {
                if cut_off {
                    input.terminator = deveos().filter(|eos| !eos.is_empty());
                }
            } else {
                // That read's terminator ends this input, not the next.
                let own = port.own_input_eos(&user).ok();
                input.port_ends = own.as_ref().map_or(cut_off, |eos| !eos.is_empty());
                if cut_off {
                    // Just handle eos as normal end condition.
                    input.end = true;
                } else if let (Some(deveos), Some(own)) = (deveos(), &own)
                    && let Some(rest) = before_eos(data, &deveos, own)
                {
                    // Terminator neither cut off nor set by stream: cut it
                    // off now.
                    input.received = rest.len();
                    input.end = true;
                }
                input.port_eos = own;
            }
        }
        if input.end {
            let mut state = self.state.lock();
            state.last_input.take_if(|last| *last <= came);
        }
        let input = DriverCallback::input(
            self.unless_released(move |me, client| me.asyn_read_handler(client, &mut input)),
        );
        let input = input.holding(data.len()).unsent(unsent).paused(paused);
        client.driver_callback(input.silence(silence, silent));
    }

    /// `call` with the interface and its client, nothing once either is gone
    /// or the client has released the interface.
    fn unless_released<R: Default>(
        self: &Arc<Self>,
        mut call: impl FnMut(&Arc<Self>, &dyn Client) -> R + Send + 'static,
    ) -> impl FnMut() -> R + Send + 'static {
        let me = Arc::downgrade(self);
        move || {
            let Some(me) = me.upgrade() else {
                return R::default();
            };
            match me.client() {
                Some(client) if !me.released.load(Ordering::Relaxed) => call(&me, &*client),
                _ => R::default(),
            }
        }
    }

    /// `asynReadHandler(buffer, received, eomReason)`: get asynchronous
    /// input, `true` when `input` has another left.
    fn asyn_read_handler(self: &Arc<Self>, client: &dyn Client, input: &mut Input) -> bool {
        let awaited = *input.awaited.get_or_insert_with(|| {
            // The read this input answers is now useless (see
            // handleRequest), as cancelRequest must not block here. What
            // else the run queued is not, though C forgets that too.
            let mut state = self.state.lock();
            state.port_ends = input.port_ends;
            if let Some(eos) = input.port_eos.take()
                && *state.port_eos != *eos
            {
                state.port_eos = eos.into();
            }
            let awaited = state.wait != Wait::Closed && state.io_action.is_read();
            if awaited {
                state.io_action = IoAction::None;
                state.wait = Wait::Closed;
            }
            awaited
        });
        let buffer = &input.buffer[..input.received];
        let ends = input.end || input.terminator.is_some();
        let read_more = if input.buffer.is_empty() && !(ends && client.hears_end()) {
            awaited.into()
        } else if let Some(eos) = input.terminator.take() {
            // We can't just append the terminator: first process the received
            // data, then add the terminator.
            if !buffer.is_empty() {
                client.read_callback(StreamIoStatus::StreamIoSuccess, ReadInput::Bytes(buffer));
            }
            input.received = eos.len();
            input.buffer = eos.into();
            return true;
        } else {
            client.read_callback(
                if input.end {
                    StreamIoStatus::StreamIoEnd
                } else {
                    StreamIoStatus::StreamIoSuccess
                },
                ReadInput::Bytes(buffer),
            )
        };
        if read_more != 0 {
            // wait for more input
            self.line_begun(&mut self.state.lock(), Wait::Unread);
        }
        debug!(format!(
            "AsynDriverInterface::asynReadHandler({}) readMore={read_more}, ioAction={} \n",
            self.client_name,
            self.state.lock().io_action.to_str()
        ));
        false
    }

    /// The client starts an `@init`: what waits for it looks again once its
    /// first command stands.
    fn init_started(self: &Arc<Self>) {
        let keeps = self.client().is_some_and(|client| client.keeps_input());
        let mut state = self.state.lock();
        state.inits = keeps;
        state.wake |= state.news == News::Told;
        self.wind(&state);
    }

    /// `acceptEvent(mask, replytimeout_ms)`: we want to receive an event.
    fn accept_event(self: &Arc<Self>, mask: u64, replytimeout_ms: u64) -> bool {
        {
            let mut state = self.state.lock();
            // what came before the `@init` is no answer to a run it goes before
            let Some(held) = self.tell_first(&mut state) else {
                return true;
            };
            if held || state.received_event & mask == 0 {
                state.event_mask = mask;
                state.open(IoAction::ReceiveEvent);
                if replytimeout_ms != 0 {
                    self.start_timer(&mut state, secs(replytimeout_ms), Wait::Timed);
                } else {
                    self.wind(&state);
                }
                return true;
            }
            // handle early events
            state.received_event = 0;
        }
        if let Some(client) = self.client() {
            client.event_callback(StreamIoStatus::StreamIoSuccess);
        }
        true
    }

    /// `intrCallbackInt32(data)` and `intrCallbackUInt32(data)`, as C
    /// widens each to the `unsigned long` of the event mask.
    fn intr_callback(self: &Arc<Self>, value: &ParamValue) {
        let (name, data, shown) = match *value {
            ParamValue::Int32(v) => ("intrCallbackInt32", v as i64 as u64, v as i64),
            ParamValue::UInt32Digital(v) => ("intrCallbackUInt32", v as u64, v as i64),
            _ => return,
        };
        debug!(format!(
            "AsynDriverInterface::{name} ({}, {shown})\n",
            self.client_name
        ));
        let wait = {
            let mut state = self.state.lock();
            if state.holds_input() {
                state.received_event |= data;
                return;
            }
            if state.event_mask == 0 {
                // store early events
                state.received_event = data;
                return;
            }
            if data & state.event_mask == 0 {
                return;
            }
            state.event_mask = 0;
            state.waits
        };
        self.behind_input(move |me, client| me.answer_event(client, wait));
    }

    /// The event the `wait`th wait is for has come.
    fn answer_event(&self, client: &dyn Client, wait: u64) {
        let awaited = self.waiting(wait, |state| {
            let awaited = state.io_action == IoAction::ReceiveEvent;
            if awaited {
                state.wait = Wait::Closed;
            }
            awaited
        });
        if awaited == Some(true) {
            client.event_callback(StreamIoStatus::StreamIoSuccess);
        }
    }

    /// `timerExpired()`
    fn timer_expired(self: &Arc<Self>) {
        let (io_action, put_off) = {
            let mut state = self.state.lock();
            if state.lost {
                drop(state);
                return self.tell_loss(None);
            }
            if std::mem::take(&mut state.wake) {
                // the gate runs what waits behind this
                return self.wind(&state);
            }
            if state.news_is_due() {
                drop(state);
                return self.behind_input(|me, client| {
                    me.tell_news(client, None);
                });
            }
            if !matches!(state.wait, Wait::Timed(due) | Wait::Unread(due) if due <= Instant::now())
            {
                // It went off for what is over, or timeout of async poll
                // crossed with parasitic input
                return self.wind(&state);
            }
            if let Wait::Unread(due) = state.wait
                && state.open
            {
                state.wait = Wait::Open(Some(due));
                self.wind(&state);
                let queue_timeout = Duration::from_millis(state.read_timeout_ms.max(1));
                // a poll still queued has no end of its own to wait for
                self.cell().unqueue();
                drop(state);
                if self
                    .queue_request(QueuePriority::High, queue_timeout)
                    .is_err()
                {
                    self.poll_later(&mut self.state.lock());
                }
                return;
            }
            let io_action = state.io_action;
            match io_action {
                IoAction::ReceiveEvent => {
                    state.io_action = IoAction::None;
                    state.wait = Wait::Closed;
                }
                IoAction::AsyncReadMore => state.wait = Wait::Closed,
                _ => state.wait = Wait::Open(None),
            }
            self.wind(&state);
            (io_action, state.look == Look::Failed)
        };
        match io_action {
            IoAction::ReceiveEvent => {
                // timeout while waiting for event
                if let Some(client) = self.client() {
                    client.event_callback(StreamIoStatus::StreamIoTimeout);
                }
            }
            IoAction::AsyncReadMore => {
                // timeout after reading some async data: deliver what we
                // have
                if let Some(client) = self.client() {
                    client.read_callback(StreamIoStatus::StreamIoTimeout, ReadInput::Bytes(&[]));
                }
            }
            IoAction::AsyncRead => {
                // No async input for some time, thus let's poll.
                // a poll put off brings a single device back, as C's next one
                if !put_off && self.disconnected() {
                    // just retry later
                    self.poll_later(&mut self.state.lock());
                } else {
                    // queue for read poll (no timeout)
                    let status = self.queue_request(QueuePriority::Low, Duration::ZERO);
                    // if this fails, we are already queued by another thread
                    debug2!(format!(
                        "AsynDriverInterface::timerExpired {}: \
                         queueRequest(..., priority=Low, queueTimeout=-1) = {} {}\n",
                        self.client_name,
                        status_str(
                            status
                                .as_ref()
                                .map_or_else(AsynError::status, |_| AsynStatus::Success)
                        ),
                        status
                            .as_ref()
                            .err()
                            .map(AsynError::message)
                            .unwrap_or_default()
                    ));
                    if status.is_err() {
                        self.poll_later(&mut self.state.lock());
                    }
                    // continues with:
                    //    handleRequest() -> readHandler() -> readCallback()
                }
            }
            IoAction::None
            | IoAction::Lock
            | IoAction::Write
            | IoAction::Read
            | IoAction::Connect
            | IoAction::Disconnect => stream_error(&cmsg!(
                "INTERNAL ERROR (",
                self.client_name,
                "): timerExpired() unexpected ioAction ",
                io_action.to_str(),
                "\n"
            )),
        }
    }

    /// `handleRequest()`: the `pasynUser`'s `processUser`.
    fn handle_request(self: &Arc<Self>, run: u64, port: &mut dyn PortCalls) {
        let Some((io_action, wait, stands, heard)) = self.asked(run) else {
            return;
        };
        if (stands == Wait::Closed || io_action.is_read()) && heard {
            return self.behind_input(move |me, _| me.read_on(wait));
        }
        if stands == Wait::Closed || io_action == IoAction::ReceiveEvent {
            // ignore obsolete poll request
            return;
        }
        // the request is the clock again, unless the timer was first; the end
        // of a line begun is always the timer's, and so is what is to be told
        self.cancel_timer(|| {
            self.waiting(wait, |state| {
                let clock = state.io_action != IoAction::AsyncReadMore;
                if clock {
                    state.wait = Wait::Open(None);
                }
                clock && !state.lost && state.news_wake().is_none()
            }) == Some(true)
        });
        debug2!(format!(
            "AsynDriverInterface::handleRequest({}) {}\n",
            self.client_name,
            io_action.to_str()
        ));
        match io_action {
            IoAction::Lock => self.lock_handler(wait),
            IoAction::Write => {
                self.write_handler(run, wait, port);
                // behind the answer, which what was held must not overtake
                let state = self.state.lock();
                if state.wake {
                    self.wind(&state);
                }
            }
            // polled async input, sync input
            IoAction::AsyncRead | IoAction::AsyncReadMore | IoAction::Read => {
                self.read_handler(run, wait, port)
            }
            IoAction::Connect => self.connect_handler(wait, port),
            IoAction::Disconnect => self.disconnect_handler(wait, port),
            IoAction::None | IoAction::ReceiveEvent => stream_error(&cmsg!(
                "INTERNAL ERROR (",
                self.client_name,
                "): handleRequest() unexpected ioAction ",
                io_action.to_str(),
                "\n"
            )),
        }
    }

    /// Has explicitely been disconnected: a request would autoConnect, which is
    /// not what we want.
    fn disconnected(&self) -> bool {
        // a read may answer asynDisconnected on a port that is up
        let device = &self.bound.get().expect("a live interface is bound").device;
        device.auto_connect() && !device.connected()
    }

    /// Has the port asked for what its silence is still to prove, or for the
    /// poll that a held record does not make.
    fn ask_later(&self, state: &State) {
        let silence = state.silence;
        match state.last_input {
            Some(last) => self.ask_in(silence.saturating_sub(last.elapsed())),
            None if state.polls() => self.ask_in(silence.saturating_add(state.period())),
            None => {}
        }
    }

    fn ask_in(&self, delay: Duration) {
        background_arm();
        start_cell_background(CallbackPriority::Low, delay, &self.ask);
    }

    /// What has come unread is called back; a port that does not call its reads
    /// back has done so by itself.
    fn look_on(self: &Arc<Self>, port: &mut dyn PortCalls) {
        let (asked, user) = (Instant::now(), self.user_timed(Duration::ZERO));
        let reads = port.calls_back_octets();
        let accepts = self.client().is_some_and(|client| client.accepts_input());
        if self.released.load(Ordering::Relaxed) || reads && !accepts {
            return;
        }
        let mut state = self.state.lock();
        let early = |last: Instant| asked.saturating_duration_since(last) < state.silence;
        if state.last_input.map_or(!state.polls(), early) {
            return self.ask_later(&state);
        }
        let line = match (state.io_action, state.wait) {
            (IoAction::AsyncReadMore, Wait::Unread(due)) => Some(due),
            // an answer the run asked for owes no proof
            (IoAction::AsyncReadMore, Wait::Timed(due)) if accepts => Some(due),
            // the timer has ended the line
            (IoAction::AsyncReadMore, Wait::Closed) => None,
            (IoAction::None | IoAction::AsyncRead | IoAction::ReceiveEvent, _) => None,
            _ => return,
        };
        if line.is_some() {
            state.wait = Wait::Open(line); // the timer does not ask beside this
        }
        let (buf_size, open) = (state.input_buffer.capacity(), state.open);
        drop(state);
        let read = reads.then(|| port.octet_read(OctetReadOp::Read { buf_size }, user));
        let mut state = self.state.lock();
        let lost = reads && open && !state.open;
        let answers = if let Some(read) = read {
            state.finds(asked, &read, true)
        } else {
            state.finds_nothing(asked);
            true
        };
        if let Some(due) = line
            && state.wait == Wait::Open(line)
        {
            let ends = state.last_input.is_none() && !state.heard();
            let wait = if ends { Wait::Timed } else { Wait::Unread };
            self.start_timer_at(&mut state, due, wait);
        }
        if answers {
            self.ask_later(&state);
        }
        if lost {
            // no poll of the record's own finds it any more
            drop(state);
            self.finds_offline(None);
        }
    }

    /// A request whose turn came while the record still had input to take, for
    /// the `wait`th wait: at the head of its queue again, if the input leaves
    /// the run in that wait and the wait's own request is not queued.
    fn read_on(self: &Arc<Self>, wait: u64) {
        let Some((io_action, reply_timeout_ms)) = self
            .waiting(wait, |state| (state.io_action, state.reply_timeout_ms))
            .filter(|(io_action, _)| io_action.is_read() && !self.cell().is_queued())
        else {
            return;
        };
        let queue_timeout = match io_action {
            IoAction::Read => Duration::from_millis(reply_timeout_ms),
            _ => Duration::ZERO,
        };
        if self
            .queue_request(QueuePriority::High, queue_timeout)
            .is_err()
        {
            self.no_read(wait);
        }
    }

    /// The `wait`th wait is for the rest of a line, and its time is not over.
    fn awaits_rest(&self, wait: u64) -> bool {
        let state = self.state.lock();
        state.io_action == IoAction::AsyncReadMore
            && matches!(
                state.stands(wait),
                Wait::Open(Some(due)) | Wait::Timed(due) | Wait::Unread(due) if Instant::now() < due
            )
    }

    /// The poll for the `wait`th wait found no more to read.
    fn end_poll(&self, wait: u64) {
        self.waiting(wait, |state| {
            state.look = Look::Empty;
            self.poll_later(state);
        });
    }

    /// The next poll is the timer's, and so is the end of a line begun, unless
    /// the wait has become another.
    fn poll_later(&self, state: &mut State) {
        match (state.wait, state.io_action) {
            (Wait::Open(_), IoAction::AsyncRead) => {
                self.start_timer(state, state.period().as_secs_f64(), Wait::Timed);
                self.ask_later(state);
            }
            (Wait::Open(Some(due)), IoAction::AsyncReadMore) => {
                self.start_timer_at(state, due, Wait::Timed);
            }
            _ => {}
        }
    }

    /// The port does not run the read the `wait`th wait asked for: an
    /// asynchronous one is left to the timer.
    fn no_read(self: &Arc<Self>, wait: u64) {
        let asked = self.waiting(wait, |state| {
            self.poll_later(state);
            state.io_action
        });
        if asked == Some(IoAction::Read) {
            self.fail_read(
                wait,
                |stands| matches!(stands, Wait::Open(_)),
                StreamIoStatus::StreamIoFault,
                Vec::new(),
            );
        }
    }

    /// `handleTimeout()`: the `pasynUser`'s `timeoutUser`.
    fn handle_timeout(self: &Arc<Self>, run: u64) {
        let Some((io_action, wait, stands, _)) = self.asked(run) else {
            return;
        };
        debug!(format!(
            "AsynDriverInterface::handleTimeout({})\n",
            self.client_name
        ));
        if stands == Wait::Closed {
            return;
        }
        let Some(client) = self.client() else {
            return;
        };
        match io_action {
            IoAction::Lock => {
                self.answer(&*client, wait, Entry::Lock(StreamIoStatus::StreamIoTimeout));
            }
            IoAction::Write => {
                self.answer(
                    &*client,
                    wait,
                    Entry::Write(StreamIoStatus::StreamIoTimeout),
                );
            }
            IoAction::Read | IoAction::AsyncReadMore | IoAction::AsyncRead => self.no_read(wait),
            IoAction::Connect => {
                self.answer(
                    &*client,
                    wait,
                    Entry::Connect(StreamIoStatus::StreamIoTimeout),
                );
            }
            // should not happen because of infinite timeout
            IoAction::Disconnect => stream_error(&cmsg!(
                "AsynDriverInterface ",
                self.client_name,
                ": disconnect timeout\n"
            )),
            IoAction::None | IoAction::ReceiveEvent => stream_error(&cmsg!(
                "INTERNAL ERROR (",
                self.client_name,
                "): handleTimeout() unexpected ioAction ",
                io_action.to_str(),
                "\n"
            )),
        }
    }

    /// The port has connected anew: C lets a line begun before wait on, and
    /// what comes now joins it. At the loss itself the last of the old input
    /// may still be to come, as the read that finds it returns after it.
    fn input_ends(&self, client: &dyn Client) {
        if !client.input_ends() {
            return;
        }
        let waits = {
            let mut state = self.state.lock();
            state.io_action.is_read()
                && std::mem::replace(&mut state.wait, Wait::Closed) != Wait::Closed
        };
        if waits {
            client.read_callback(StreamIoStatus::StreamIoTimeout, ReadInput::Bytes(&[]));
        }
    }

    /// `exceptionHandler(exception)`
    fn exception_handler(self: &Arc<Self>, exception: AsynException) {
        debug!(format!(
            "AsynDriverInterface::exceptionHandler({}, {})\n",
            self.client_name,
            exception_str(exception)
        ));
        if exception != AsynException::Connect {
            return;
        }
        let connected = {
            let mut user = self.user.lock();
            let connected = user.is_connected().unwrap_or(false);
            self.state.lock().connected = connected;
            connected
        };
        let (io_action, own) = self.state.lock().connection_changed(connected);
        debug!(format!(
            "AsynDriverInterface::exceptionHandler({}) {} {}. ioAction: {}\n",
            self.client_name,
            self.name,
            if connected {
                "connected"
            } else {
                "disconnected"
            },
            io_action.to_str()
        ));
        self.tell_connection(connected, own);
    }

    /// One step of telling the client of its connection `of`, of any with
    /// `None`: whether another is left, `None` while nothing behind it is to
    /// go on.
    fn tell_news(&self, client: &dyn Client, of: Option<u64>) -> Option<bool> {
        let mut state = self.state.lock();
        state.wake &= of.is_none();
        let about = state.news_of;
        let left = if state.news == News::No || of.is_some_and(|of| of != about) {
            Some(false)
        } else if state.news == News::Told {
            let sends = matches!(state.io_action, IoAction::Lock | IoAction::Write)
                && state.wait != Wait::Closed;
            let waits = sends || MutexGuard::unlocked(&mut state, || client.init_waits());
            if !waits && state.news_of == about {
                state.turn(News::No);
            }
            (!waits).then_some(false)
        } else {
            state.news = News::Held;
            let due = state.news_is_due();
            if due {
                state.told = Some(Instant::now());
                let news = if state.inits { News::Told } else { News::No };
                state.turn(news);
                MutexGuard::unlocked(&mut state, || {
                    client.async_connect_callback(StreamIoStatus::StreamIoSuccess)
                });
            }
            (due || !state.inits).then_some(state.inits)
        };
        if state.news == News::No
            && state.io_action == IoAction::ReceiveEvent
            && state.received_event & state.event_mask != 0
        {
            state.received_event = 0;
            state.event_mask = 0;
            let wait = state.waits;
            MutexGuard::unlocked(&mut state, || self.answer_event(client, wait));
        }
        self.wind(&state);
        left
    }

    /// The client's part of [`Self::exception_handler`], whose connection
    /// changed to `connected` as its `own` run asked or not.
    fn tell_connection(self: &Arc<Self>, connected: bool, own: bool) {
        if let Some(client) = self.client() {
            let (landing, of) = {
                let state = self.state.lock();
                // What comes on a new connection is not for the run it ends.
                let landing = (connected && !own).then(|| state.landing.clone());
                (landing, state.news_of)
            };
            let mut begins = true;
            let mut step = self.unless_released(move |me, client| {
                let _landing = &landing;
                if std::mem::take(&mut begins) {
                    if connected {
                        me.input_ends(client);
                    } else if !own && !me.state.lock().connected {
                        client.async_disconnect_callback();
                    }
                }
                Some(me.tell_news(client, Some(of)))
            });
            client.driver_callback(DriverCallback::new(
                DriverCallbackKind::Connect,
                move || step().unwrap_or(Some(false)),
            ));
        }
    }
}

impl Drop for Inner {
    /// `~AsynDriverInterface()`: off the exception list, then unbound.
    fn drop(&mut self) {
        self.exception.get_mut().take();
        self.user.get_mut().disconnect();
    }
}

/// `getBusInterface(client, portname, addr, param)`: do we have this
/// port/addr ?
pub fn get_bus_interface(
    client: Weak<dyn Client>,
    portname: &str,
    addr: i32,
    _param: &str,
) -> Option<Box<dyn StreamBusInterface>> {
    let client_name = client.upgrade().map(|c| c.name()).unwrap_or_default();
    debug!(format!(
        "AsynDriverInterface::getBusInterface({client_name}, {portname}, {addr})\n"
    ));
    let name = if addr >= 0 {
        format!("{portname} {addr}")
    } else {
        portname.to_string()
    };
    let interface = Arc::new_cyclic(|me| Inner::new(me, client, client_name, name));
    if interface.connect_to_bus(portname, addr) {
        debug!(format!(
            "AsynDriverInterface::getBusInterface({portname}, {addr}): new interface allocated\n"
        ));
        return Some(Box::new(AsynDriverInterface(interface)));
    }
    None
}

impl Drop for AsynDriverInterface {
    /// `~AsynDriverInterface()`'s cancelTimer, cancelInterruptUser and
    /// cancelRequest (AsynDriverInterface.cc:285-308), made while the
    /// handlers can still reach the interface: a queued request ends with
    /// neither callback.
    fn drop(&mut self) {
        self.0.cancel_timer(|| true);
        // Dropped with neither lock held: each drop waits out a running callback.
        let events = self.0.events.lock().take();
        let octet = self.0.octet.lock().take();
        drop((events, octet));
        if let Some(bound) = self.0.bound.get() {
            let mut requests = bound.requests.lock();
            let mut cells = std::mem::take(&mut requests.retired);
            cells.push(requests.cell.clone());
            drop(requests);
            for cell in cells {
                cell.cancel();
            }
        }
    }
}

impl StreamBusInterface for AsynDriverInterface {
    /// C's release deletes the interface (StreamBusInterface.cc:101-104):
    /// its destructor up to cancelRequest (AsynDriverInterface.cc:285-305),
    /// and the exception callback C's disconnect refuses to drop
    /// (asynManager.c:1382-1385), so nothing of the port reaches a client
    /// that keeps the interface until it has let its record go. Each
    /// callback ends here; the waits for those in progress go back to the
    /// client, which holds the core and maybe the record they wait for.
    fn release(&self) -> Released {
        // the client releases holding what it holds for `cancel_timer`
        self.0.timer.cancel();
        self.0.released.store(true, Ordering::Relaxed);
        let events = self.0.events.lock().take();
        let octet = self.0.octet.lock().take();
        let exception = self.0.exception.lock().take();
        let mut released = Released::default();
        for callback in [events, octet].into_iter().flatten() {
            released.keep(callback.end());
        }
        if let Some(exception) = exception {
            released.keep(exception.end());
        }
        released
    }
    fn lock_request(&self, lock_timeout_ms: u64) -> bool {
        self.0.lock_request(lock_timeout_ms)
    }
    fn unlock(&self) -> bool {
        self.0.unlock()
    }
    fn write_request(&self, output: &[u8], timeout_ms: u64) -> bool {
        self.0.write_request(output, timeout_ms)
    }
    fn read_request(
        &self,
        replytimeout_ms: u64,
        readtimeout_ms: u64,
        expected_length: isize,
        async_: bool,
    ) -> bool {
        let action = if async_ {
            IoAction::AsyncRead
        } else {
            IoAction::Read
        };
        self.0.read_request(
            replytimeout_ms,
            readtimeout_ms,
            expected_length,
            action,
            |_| (),
        )
    }
    fn read_more_request(
        &self,
        replytimeout_ms: u64,
        readtimeout_ms: u64,
        expected_length: isize,
        timeout_ends: bool,
    ) -> bool {
        self.0.read_request(
            replytimeout_ms,
            readtimeout_ms,
            expected_length,
            IoAction::AsyncReadMore,
            |state| {
                if timeout_ends && !state.port_ends {
                    self.0.line_begun(state, Wait::Timed);
                } else {
                    let due = deadline_from_now(Duration::from_millis(readtimeout_ms));
                    state.wait = Wait::Open(Some(due));
                }
            },
        )
    }
    fn supports_event(&self) -> bool {
        self.0.supports_event()
    }
    fn supports_async_read(&self) -> bool {
        self.0.supports_async_read()
    }
    fn input_terminator(&self) -> Arc<[u8]> {
        self.0.state.lock().port_eos.clone()
    }
    fn found_at_once(&self) -> bool {
        self.0.state.lock().look == Look::First
    }
    fn set_silence(&self, readtimeout_ms: u64) {
        self.0.state.lock().silence = duration_from_secs(secs(readtimeout_ms));
    }
    fn accept_event(&self, mask: u64, replytimeout_ms: u64) -> bool {
        self.0.accept_event(mask, replytimeout_ms)
    }
    fn connect_request(&self, connecttimeout_ms: u64) -> bool {
        self.0.connect_request(connecttimeout_ms)
    }
    fn disconnect_request(&self) -> bool {
        self.0.disconnect_request()
    }
    fn finish(&self) {
        self.0.finish()
    }
    fn init_started(&self) {
        self.0.init_started()
    }
}

/// `RegisterStreamBusInterface(AsynDriverInterface)`: once per process, as
/// C's static registrar runs once.
pub fn register() {
    static ONCE: Once = Once::new();
    ONCE.call_once(|| bus::register_stream_bus_interface("AsynDriverInterface", get_bus_interface));
}

/// `streamReinit(portname, addr)`: the port's device announced down and up
/// again, without the driver, so its records reconnect. The errorMessage
/// lines go to `err`, C's stderr.
pub fn stream_reinit(portname: Option<&str>, addr: i32, err: &mut dyn std::io::Write) -> i64 {
    let Some(portname) = portname else {
        let _ = err.write_all(b"Usage: streamReinit \"portname\", [addr]\n");
        return -1;
    };
    let mut user = DeviceUser::default();
    let status = match user.connect_device(Some(portname), addr) {
        Err(_) => Err((AsynStatus::Error, user.error_message().to_owned())),
        Ok(entry) => entry
            .handle
            .exception_disconnect_blocking(addr)
            .and_then(|()| entry.handle.exception_connect_blocking(addr))
            .map_err(|e| (e.status(), e.message())),
    };
    user.disconnect();
    match status {
        Ok(()) => AsynStatus::Success as i64,
        Err((status, message)) => {
            let _ = writeln!(err, "{message}");
            status as i64
        }
    }
}

/// `AsynDriverInterfaceRegistrar`'s iocsh command `streamReinit`.
pub fn iocsh_commands() -> Vec<epics_base_rs::server::iocsh::registry::CommandDef> {
    use epics_base_rs::server::iocsh::registry::{
        ArgDesc, ArgType, ArgValue, CommandContext, CommandDef, CommandOutcome,
    };
    vec![CommandDef::new(
        "streamReinit",
        vec![
            ArgDesc {
                name: "portname",
                arg_type: ArgType::String,
            },
            ArgDesc {
                name: "[addr]",
                arg_type: ArgType::Int,
            },
        ],
        // C's iocshFuncDef has no usage
        "",
        |args: &[ArgValue], ctx: &CommandContext| {
            let portname = match args.first() {
                Some(ArgValue::String(s)) => Some(s.to_str_lossy().into_owned()),
                _ => None,
            };
            // iocsh hands a missing int as 0
            let addr = match args.get(1) {
                Some(ArgValue::Int(v)) => *v as i32,
                _ => 0,
            };
            let mut err = Vec::new();
            stream_reinit(portname.as_deref(), addr, &mut err);
            for line in String::from_utf8_lossy(&err).lines() {
                ctx.eprintln(line);
            }
            Ok(CommandOutcome::Continue)
        },
    )]
}

#[cfg(test)]
mod tests {
    use std::sync::mpsc;

    use asyn_rs::error::AsynResult;
    use asyn_rs::interfaces::InterfaceMask;
    use asyn_rs::interpose::OctetReadResult;
    use asyn_rs::interpose::eos::EosInterpose;
    use asyn_rs::manager::{PortManager, claim_port_driver};
    use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags};
    use asyn_rs::request::RequestResult;
    use epics_base_rs::server::database::PvDatabase;

    use super::*;

    /// A record that hears only its events.
    struct Events(Mutex<mpsc::Sender<StreamIoStatus>>);

    impl Client for Events {
        fn lock_callback(&self, _: StreamIoStatus) {}
        fn event_callback(&self, status: StreamIoStatus) {
            let _ = self.0.lock().send(status);
        }
        fn interrupt_accept(&self) -> bool {
            true
        }
        fn get_in_terminator(&self) -> Option<Vec<u8>> {
            None
        }
        fn get_out_terminator(&self) -> Option<Vec<u8>> {
            None
        }
        fn name(&self) -> String {
            "rec".into()
        }
    }

    #[test]
    fn a_line_ends_before_the_longer_terminator_that_it_ends_with() {
        let before = |reads: &str, own: &str| {
            before_eos(b"34\r\n", reads.as_bytes(), own.as_bytes())
                .map(|line| std::str::from_utf8(line).unwrap())
        };
        assert_eq!(before("", ""), Some("34\r\n"));
        assert_eq!(before("", "\n"), Some("34\r"));
        assert_eq!(before("", ";"), Some("34\r\n"));
        assert_eq!(before("\n", ""), Some("34\r"));
        assert_eq!(before(";", ""), None);
        for (one, other) in [(";", "\n"), ("\n", ";")] {
            assert_eq!(before(one, other), Some("34\r"));
        }
        for (one, other) in [("\r\n", "\n"), ("\n", "\r\n")] {
            assert_eq!(before(one, other), Some("34"));
        }
        assert_eq!(before(";", ";"), None);
    }

    /// startTimer restarts the interface's one timer (timer.cpp:65-126): a
    /// restarted event timeout leaves none of the starts it replaced
    /// pending, and the last one expires.
    #[test]
    fn a_restarted_timer_keeps_one_pending_expiry() {
        let (tx, events) = mpsc::channel();
        let client: Arc<dyn Client> = Arc::new(Events(Mutex::new(tx)));
        let inner =
            Arc::new_cyclic(|me| Inner::new(me, Arc::downgrade(&client), "rec".into(), "P".into()));
        assert!(inner.accept_event(1, 1_000_000));
        let held = Arc::weak_count(&inner);
        for _ in 0..1000 {
            assert!(inner.accept_event(1, 1_000_000));
        }
        assert_eq!(
            Arc::weak_count(&inner),
            held,
            "a superseded start is still pending"
        );
        assert!(inner.accept_event(1, 1));
        assert_eq!(
            events.recv_timeout(fact_budget::FACT_BUDGET),
            Ok(StreamIoStatus::StreamIoTimeout)
        );
    }

    /// Boundary: a start after the fire and before the run it requested.
    /// That expiry was the replaced wait's, so it never times out the new one.
    #[test]
    fn a_start_after_the_fire_revokes_its_expiry() {
        use epics_base_rs::runtime::task::spawn_background;
        let budget = fact_budget::FACT_BUDGET;
        let (tx, events) = mpsc::channel();
        let client: Arc<dyn Client> = Arc::new(Events(Mutex::new(tx)));
        let inner =
            Arc::new_cyclic(|me| Inner::new(me, Arc::downgrade(&client), "rec".into(), "P".into()));
        background_arm();
        let (started_tx, started) = mpsc::channel();
        let (release, held) = mpsc::channel::<()>();
        drop(spawn_background(CallbackPriority::Low, async move {
            started_tx.send(()).unwrap();
            let _ = held.recv();
        }));
        started.recv_timeout(budget).unwrap();
        assert!(inner.accept_event(1, 1));
        let fired_by = epics_libcom_rs::runtime::time::deadline_from_now(budget);
        while !inner.timer.is_queued() {
            assert!(
                std::time::Instant::now() < fired_by,
                "the timer never fired"
            );
            std::thread::yield_now();
        }
        assert!(inner.accept_event(1, 1_000_000));
        let (ran_tx, ran) = mpsc::channel();
        drop(spawn_background(CallbackPriority::Low, async move {
            ran_tx.send(()).unwrap();
        }));
        release.send(()).unwrap();
        ran.recv_timeout(budget).unwrap();
        assert_eq!(events.try_recv(), Err(mpsc::TryRecvError::Empty));
    }

    /// A record whose event callback holds the expiry until let go, its
    /// entries ordered by one lock as the core's are.
    struct HeldEvents {
        core: parking_lot::ReentrantMutex<()>,
        entered: Mutex<mpsc::Sender<()>>,
        gate: Mutex<mpsc::Receiver<()>>,
        running: std::sync::atomic::AtomicBool,
    }

    impl Client for HeldEvents {
        fn timer_expired(&self, expire: &bus::Expiry) {
            let _core = self.core.lock();
            expire.run();
        }
        fn hold(&self, f: &mut dyn FnMut()) {
            let _core = self.core.lock();
            f();
        }
        fn lock_callback(&self, _: StreamIoStatus) {}
        fn event_callback(&self, _: StreamIoStatus) {
            use std::sync::atomic::Ordering::SeqCst;
            self.running.store(true, SeqCst);
            let _ = self.entered.lock().send(());
            let _ = self.gate.lock().recv();
            self.running.store(false, SeqCst);
        }
        fn interrupt_accept(&self) -> bool {
            true
        }
        fn get_in_terminator(&self) -> Option<Vec<u8>> {
            None
        }
        fn get_out_terminator(&self) -> Option<Vec<u8>> {
            None
        }
        fn name(&self) -> String {
            "rec".into()
        }
    }

    /// cancelTimer from another thread returns only once an expiry already
    /// running has (timer.cpp:154-167), so the expiry never acts after it.
    #[test]
    fn a_cancel_waits_for_the_expiry_in_progress() {
        use std::sync::atomic::Ordering::SeqCst;
        let budget = fact_budget::FACT_BUDGET;
        let (entered_tx, entered) = mpsc::channel();
        let (release, gate) = mpsc::channel();
        let held = Arc::new(HeldEvents {
            core: Default::default(),
            entered: Mutex::new(entered_tx),
            gate: Mutex::new(gate),
            running: Default::default(),
        });
        let client: Arc<dyn Client> = held.clone();
        let inner =
            Arc::new_cyclic(|me| Inner::new(me, Arc::downgrade(&client), "rec".into(), "P".into()));
        assert!(inner.accept_event(1, 1));
        entered.recv_timeout(budget).unwrap();
        let (returned_tx, returned) = mpsc::channel();
        let canceller = {
            let inner = inner.clone();
            let held = held.clone();
            std::thread::spawn(move || {
                inner.cancel_timer(|| true);
                returned_tx.send(held.running.load(SeqCst)).unwrap();
            })
        };
        // absence-window: a cancel that does not wait returns at once.
        let early = returned.recv_timeout(Duration::from_millis(200));
        release.send(()).unwrap();
        let running = early.or_else(|_| returned.recv_timeout(budget)).unwrap();
        canceller.join().unwrap();
        assert!(!running, "cancel_timer returned while the expiry still ran");
    }

    /// A device whose every reply is the text, a timeout without one.
    struct Replies(PortDriverBase, &'static [u8]);

    impl PortDriver for Replies {
        fn base(&self) -> &PortDriverBase {
            &self.0
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.0
        }
        fn read_octet(&mut self, _: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
            buf[..self.1.len()].copy_from_slice(self.1);
            if self.1.is_empty() {
                return nothing();
            }
            OctetReadResult::ok(self.1.len(), EomReason::END)
        }
    }

    /// A device without input, which it says as a success. It tells of each
    /// read, and ends it once let go.
    struct Nothing(PortDriverBase, mpsc::Sender<()>, Mutex<mpsc::Receiver<()>>);

    impl PortDriver for Nothing {
        fn base(&self) -> &PortDriverBase {
            &self.0
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.0
        }
        fn read_octet(&mut self, _: &AsynUser, _: &mut [u8]) -> OctetReadResult {
            let _ = self.1.send(());
            let _ = self.2.lock().recv();
            OctetReadResult::ok(0, EomReason::empty())
        }
    }

    /// Keeps its port until let go.
    struct Keeps(Mutex<mpsc::Receiver<()>>);

    impl CellBody for Keeps {
        fn process(&self, _: &mut dyn PortCalls) {
            let _ = self.0.lock().recv();
        }
        fn unrun(&self, _: Unrun) {}
        fn done(self: Arc<Self>) {}
    }

    /// Tells when its port has come to it.
    struct Tells(Mutex<mpsc::Sender<()>>);

    impl CellBody for Tells {
        fn process(&self, _: &mut dyn PortCalls) {
            let _ = self.0.lock().send(());
        }
        fn unrun(&self, _: Unrun) {}
        fn done(self: Arc<Self>) {}
    }

    struct NotItsTurn;

    impl PortCalls for NotItsTurn {
        fn call(&mut self, op: &mut RequestOp, _: AsynUser) -> AsynResult<RequestResult> {
            panic!("{op:?} for another request's wait")
        }
    }

    /// A device whose driver calls back its one reply. Its record has that to
    /// take until the second read; the others tell their time.
    struct CallsBack {
        base: PortDriverBase,
        record: Arc<Reads>,
        replies: &'static [u8],
        times: Mutex<mpsc::Sender<Duration>>,
    }

    impl PortDriver for CallsBack {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn read_octet(&mut self, user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
            if std::mem::take(&mut *self.record.behind.lock()).is_empty() {
                let _ = self.times.lock().send(user.timeout.unwrap());
                if let Some((reply, rest)) = self.replies.split_first() {
                    self.replies = rest;
                    buf[0] = *reply;
                    return OctetReadResult::ok(1, EomReason::END);
                }
            }
            nothing()
        }
    }

    fn nothing() -> OctetReadResult {
        let mut read = OctetReadResult::ok(0, EomReason::empty());
        read.status = Err(AsynError::Status {
            status: AsynStatus::Timeout,
            message: "no input".into(),
        });
        read
    }

    /// A device that gives each piece once, one with a `!` in front on a new
    /// connection made in that read.
    struct Pieces {
        base: PortDriverBase,
        pieces: VecDeque<&'static str>,
    }

    impl PortDriver for Pieces {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn read_octet(&mut self, _: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
            let Some(mut piece) = self.pieces.pop_front() else {
                return nothing();
            };
            if let Some(new) = piece.strip_prefix('!') {
                self.base.set_connected(false);
                self.base.set_connected(true);
                piece = new;
            }
            let end = match piece.strip_suffix('\n') {
                Some(line) => {
                    piece = line;
                    EomReason::END
                }
                None => EomReason::empty(),
            };
            buf[..piece.len()].copy_from_slice(piece.as_bytes());
            OctetReadResult::ok(piece.len(), end)
        }
    }

    /// A record that hears how its reads end, and what waits for it to take
    /// its input when the test says so.
    struct Reads {
        ends: Mutex<mpsc::Sender<StreamIoStatus>>,
        behind: Mutex<Vec<DriverCallback>>,
        keeps_old_input: bool,
        hears_end: bool,
        has_terminator: bool,
        /// Runs once as a driver's callback asks for the terminator.
        asked: Mutex<Option<Box<dyn FnOnce() + Send>>>,
        /// Runs once as the record takes input.
        takes: Mutex<Option<Box<dyn FnOnce() + Send>>>,
        /// What the end of a lock request waits for.
        record: Mutex<()>,
    }

    impl Reads {
        fn new() -> (Arc<Self>, mpsc::Receiver<StreamIoStatus>) {
            let (ends, ended) = mpsc::channel();
            let reads = Self {
                ends: Mutex::new(ends),
                behind: Mutex::default(),
                keeps_old_input: false,
                hears_end: false,
                has_terminator: false,
                asked: Mutex::default(),
                takes: Mutex::default(),
                record: Mutex::default(),
            };
            (Arc::new(reads), ended)
        }
    }

    impl Client for Reads {
        fn driver_callback(&self, callback: DriverCallback) {
            self.behind.lock().push(callback);
        }
        fn in_entry(&self) -> bool {
            false
        }
        fn read_callback(&self, status: StreamIoStatus, _: ReadInput<'_>) -> isize {
            let _ = self.ends.lock().send(status);
            let takes = self.takes.lock().take();
            takes.into_iter().for_each(|takes| takes());
            -isize::from(status == StreamIoStatus::StreamIoSuccess)
        }
        fn keeps_old_input(&self) -> bool {
            self.keeps_old_input
        }
        fn hears_end(&self) -> bool {
            self.hears_end
        }
        fn in_terminator_defined(&self) -> bool {
            let asked = self.asked.lock().take();
            asked.into_iter().for_each(|asked| asked());
            self.has_terminator
        }
        fn lock_callback(&self, _: StreamIoStatus) {
            drop(self.record.lock());
        }
        fn interrupt_accept(&self) -> bool {
            true
        }
        fn get_in_terminator(&self) -> Option<Vec<u8>> {
            None
        }
        fn get_out_terminator(&self) -> Option<Vec<u8>> {
            None
        }
        fn name(&self) -> String {
            "rec".into()
        }
    }

    /// `port` with `device`, connected.
    fn connected_port<D: PortDriver>(
        port: &'static str,
        device: impl FnOnce(PortDriverBase) -> D,
    ) -> PortHandle {
        let interfaces = InterfaceMask::OCTET_TRANSPORT;
        let flags = PortFlags {
            can_block: true,
            ..PortFlags::default()
        };
        let mut base = PortDriverBase::new(port, 1, flags, interfaces, InterfaceMask::OCTET);
        base.init_auto_connect(false);
        let manager = PortManager::new();
        let db = PvDatabase::new();
        let gate = db.scan_control().interrupt_gate();
        manager
            .register_port(claim_port_driver(port).unwrap(), device(base), gate)
            .unwrap();
        let handle = manager.find_port_handle(port).unwrap();
        for addr in [-1, 0] {
            handle
                .submit_blocking(RequestOp::Connect, AsynUser::new(0).with_addr(addr))
                .unwrap();
        }
        handle
    }

    /// The port is asked below the state's lock, for which its callback waits
    /// with the user's.
    #[test]
    fn a_look_waits_for_no_connect_callback() {
        const PORT: &str = "CONNECTS";
        let _port = connected_port(PORT, |base| Replies(base, b""));
        let (reads, _) = Reads::new();
        let client: Arc<dyn Client> = reads;
        let inner = Arc::new_cyclic(|me| {
            Inner::new(me, Arc::downgrade(&client), "rec".into(), PORT.into())
        });
        assert!(inner.connect_to_bus(PORT, 0));
        let budget = fact_budget::FACT_BUDGET;
        let state = inner.state.lock();
        let connects = {
            let inner = inner.clone();
            std::thread::spawn(move || inner.exception_handler(AsynException::Connect))
        };
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(budget);
        while !inner.user.is_locked() {
            assert!(Instant::now() < deadline, "the callback never came");
            std::thread::yield_now();
        }
        let (asks, asked) = mpsc::channel();
        {
            let inner = inner.clone();
            std::thread::spawn(move || {
                inner.ask_in(Duration::ZERO);
                let _ = asks.send(());
            });
        }
        let asked = asked.recv_timeout(budget);
        drop(state);
        connects.join().unwrap();
        assert_eq!(asked, Ok(()));
    }

    /// A device whose write takes back the request of the interface it is
    /// given, and tells whether that was queued.
    struct TakesBack {
        base: PortDriverBase,
        begins: Mutex<mpsc::Sender<()>>,
        given: Mutex<mpsc::Receiver<Arc<Inner>>>,
        tells: Mutex<mpsc::Sender<bool>>,
    }

    impl PortDriver for TakesBack {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn write_octet(&mut self, _: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
            let _ = self.begins.lock().send(());
            let inner = self.given.lock().recv().unwrap();
            let _ = self.tells.lock().send(inner.cell().unqueue());
            Ok(data.len())
        }
    }

    /// Alone of the ends of a request that never ran, a cancel is told on the
    /// thread that asks for it, which may be the port's inside a driver call.
    #[test]
    fn a_cancel_inside_a_driver_call_waits_for_no_record() {
        const PORT: &str = "TAKES_BACK";
        let (begins, begun) = mpsc::channel();
        let (give, given) = mpsc::channel();
        let (tells, told) = mpsc::channel();
        let handle = connected_port(PORT, |base| TakesBack {
            base,
            begins: Mutex::new(begins),
            given: Mutex::new(given),
            tells: Mutex::new(tells),
        });
        let (reads, _ended) = Reads::new();
        let client: Arc<dyn Client> = reads.clone();
        let inner = Arc::new_cyclic(|me| {
            Inner::new(me, Arc::downgrade(&client), "rec".into(), PORT.into())
        });
        assert!(inner.connect_to_bus(PORT, 0));
        let write = RequestOp::OctetWrite {
            data: b"1".to_vec(),
        };
        let writes = std::thread::spawn(move || handle.submit_blocking(write, AsynUser::new(0)));
        let budget = fact_budget::FACT_BUDGET;
        begun.recv_timeout(budget).unwrap();
        let record = reads.record.lock();
        assert!(inner.lock_request(1_000_000));
        give.send(inner.clone()).unwrap();
        let was_queued = told.recv_timeout(budget);
        drop(record);
        assert_eq!(was_queued, Ok(true));
        writes.join().unwrap().unwrap();
    }

    /// The end of an answer is its own time's and owes no proof, whatever the
    /// driver called back that still waits for the record.
    #[test]
    fn a_look_leaves_an_answer_its_end() {
        let port = "ASKED_FOR";
        let handle = connected_port(port, |base| Replies(base, b""));
        let (reads, _ended) = Reads::new();
        let client: Arc<dyn Client> = reads.clone();
        let inner = Arc::new_cyclic(|me| {
            Inner::new(me, Arc::downgrade(&client), "rec".into(), port.into())
        });
        assert!(inner.connect_to_bus(port, 0));
        inner.intr_callback_octet(&InterruptValue {
            value: ParamValue::Octet(b"4".as_slice().into()),
            ..Default::default()
        });
        let begun = |state: &mut State| inner.line_begun(state, Wait::Timed);
        assert!(inner.read_request(1_000_000, 1_000_000, 0, IoAction::AsyncReadMore, begun));
        let ends = {
            let mut state = inner.state.lock();
            state.silence = Duration::ZERO;
            state.wait
        };
        let look = &inner.bound.get().unwrap().look;
        inner
            .queue(look, QueuePriority::Low, Duration::ZERO)
            .unwrap();
        // refused, but behind the look
        let last = AsynUser::new(0).with_priority(QueuePriority::Low);
        let _ = handle.submit_blocking(RequestOp::GetInputEos, last);
        assert!(inner.state.lock().wait == ends);
    }

    /// A read waits in the queue of `port` while `other` is called back for
    /// an older request: the read's own answer ends its wait.
    fn beside_a_queued_read(port: &'static str, other: impl FnOnce(&Arc<Inner>)) {
        let handle = connected_port(port, |base| Replies(base, b"7"));
        let (go, gate) = mpsc::channel();
        let keeps = handle.new_cell(Arc::new(Keeps(Mutex::new(gate))));
        let first = AsynUser::new(0).with_priority(QueuePriority::High);
        handle.queue_request(&keeps, &first).unwrap();

        let (reads, ended) = Reads::new();
        let client: Arc<dyn Client> = reads.clone();
        let inner = Arc::new_cyclic(|me| {
            Inner::new(me, Arc::downgrade(&client), "rec".into(), port.into())
        });
        assert!(inner.connect_to_bus(port, 0));
        assert!(inner.read_request(1_000_000, 1_000, 0, IoAction::Read, |_| ()));
        other(&inner);
        let next = || reads.behind.lock().pop();
        while let Some(mut callback) = next() {
            while callback.run() {}
        }
        go.send(()).unwrap();
        // refused, but behind the read
        let last = AsynUser::new(0).with_priority(QueuePriority::Low);
        let _ = handle.submit_blocking(RequestOp::GetInputEos, last);
        let ends: Vec<_> = ended.try_iter().collect();
        assert_eq!(ends, [StreamIoStatus::StreamIoEnd]);
    }

    /// The input that stands before the answer of an `in` is taken while the
    /// port is read empty: the answer still has all of its time.
    #[test]
    fn an_in_reads_on_for_its_answer_as_its_record_takes_older_input() {
        reads_on_as_its_record_takes_older_input("OLDER_INPUT", false);
        reads_on_as_its_record_takes_older_input("OLDER_INPUT_INIT", true);
    }

    fn reads_on_as_its_record_takes_older_input(port: &'static str, keeps_old_input: bool) {
        let (times, time) = mpsc::channel();
        let (mut reads, _) = Reads::new();
        Arc::get_mut(&mut reads).unwrap().keeps_old_input = keeps_old_input;
        let _port = connected_port(port, |mut base| {
            base.octet_interrupt_process = true;
            CallsBack {
                base,
                record: reads.clone(),
                replies: b"7",
                times: Mutex::new(times),
            }
        });
        let client: Arc<dyn Client> = reads;
        let inner = Arc::new_cyclic(|me| {
            Inner::new(me, Arc::downgrade(&client), "rec".into(), port.into())
        });
        assert!(inner.connect_to_bus(port, 0));
        assert!(inner.supports_async_read());
        assert!(inner.read_request(1_000_000, 1_000, 0, IoAction::Read, |_| ()));
        let time = || time.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        assert_eq!(time(), Duration::from_secs(1000));
        let rest = time();
        assert!(rest > Duration::from_secs(500), "{port}: {rest:?}");
    }

    /// A driver's callback begins during the read of an `in` and is on its
    /// way to the record's queue as that read ends.
    #[test]
    fn a_read_of_nothing_beside_a_callback_under_way_ends_no_wait() {
        const PORT: &str = "UNDER_WAY";
        let (tells, in_a_read) = mpsc::channel();
        let (go, gate) = mpsc::channel();
        let handle = connected_port(PORT, |base| Nothing(base, tells, Mutex::new(gate)));
        let (reads, ended) = Reads::new();
        let client: Arc<dyn Client> = reads.clone();
        let inner = Arc::new_cyclic(|me| {
            Inner::new(me, Arc::downgrade(&client), "rec".into(), PORT.into())
        });
        assert!(inner.connect_to_bus(PORT, 0));
        let goes_on = {
            let reads = reads.clone();
            move || {
                let (tells, behind_the_read) = mpsc::channel();
                let tells = handle.new_cell(Arc::new(Tells(Mutex::new(tells))));
                let last = AsynUser::new(0).with_priority(QueuePriority::Low);
                handle.queue_request(&tells, &last).unwrap();
                let told = behind_the_read.recv_timeout(fact_budget::FACT_BUDGET);
                assert_eq!(told, Ok(()));
                let behind = std::mem::take(&mut *reads.behind.lock());
                for mut callback in behind {
                    while callback.run() {}
                }
            }
        };
        assert!(inner.read_request(1_000_000, 1_000, 0, IoAction::Read, |_| ()));
        in_a_read.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        *reads.asked.lock() = Some(Box::new({
            let goes_on = goes_on.clone();
            move || {
                drop(go);
                goes_on();
            }
        }));
        inner.intr_callback_octet(&InterruptValue {
            value: ParamValue::Octet(b"5".as_slice().into()),
            eom_reason: EomReason::END,
            ..Default::default()
        });
        goes_on();
        let ends: Vec<_> = ended.try_iter().collect();
        assert_eq!(ends, [StreamIoStatus::StreamIoEnd]);
    }

    /// A callback of no byte is the end of the line begun, if the device tells
    /// an end: a datagram of no byte does not. A record with a terminator of its
    /// own gets that of the port, which the read has cut off.
    #[test]
    fn an_end_alone_is_told_of_a_line_begun() {
        const PORT: &str = "END_ALONE";
        let port = connected_port(PORT, |mut base| {
            base.install_octet_interpose(Box::new(EosInterpose::default()));
            Replies(base, b"7")
        });
        let user = AsynUser::new(0).with_addr(0);
        port.set_input_eos_blocking(user, b"\n").unwrap();
        let told = |hears_end, eom_reason, has_terminator| {
            let (mut reads, ended) = Reads::new();
            let record = Arc::get_mut(&mut reads).unwrap();
            record.hears_end = hears_end;
            record.has_terminator = has_terminator;
            let client: Arc<dyn Client> = reads.clone();
            let inner = Arc::new_cyclic(|me| {
                Inner::new(me, Arc::downgrade(&client), "rec".into(), PORT.into())
            });
            assert!(inner.connect_to_bus(PORT, 0));
            inner.intr_callback_octet(&InterruptValue {
                value: ParamValue::Octet(b"".as_slice().into()),
                eom_reason,
                ..Default::default()
            });
            let behind = std::mem::take(&mut *reads.behind.lock());
            for mut callback in behind {
                while callback.run() {}
            }
            ended.try_iter().collect::<Vec<_>>()
        };
        for end in [EomReason::END, EomReason::EOS] {
            assert_eq!(told(true, end, false), [StreamIoStatus::StreamIoEnd]);
            assert_eq!(told(false, end, false), []);
        }
        let cut_off = told(true, EomReason::EOS, true);
        assert_eq!(cut_off, [StreamIoStatus::StreamIoSuccess]);
        for none in [EomReason::empty(), EomReason::CNT] {
            assert_eq!(told(true, none, false), []);
        }
    }

    /// A record that hears how its commands end.
    struct Commands(Mutex<mpsc::Sender<(IoAction, StreamIoStatus)>>);

    impl Commands {
        fn ends(&self, action: IoAction, status: StreamIoStatus) {
            let _ = self.0.lock().send((action, status));
        }
    }

    impl Client for Commands {
        fn lock_callback(&self, status: StreamIoStatus) {
            self.ends(IoAction::Lock, status);
        }
        fn connect_callback(&self, status: StreamIoStatus) {
            self.ends(IoAction::Connect, status);
        }
        fn async_connect_callback(&self, _: StreamIoStatus) {}
        fn disconnect_callback(&self, status: StreamIoStatus) {
            self.ends(IoAction::Disconnect, status);
        }
        fn interrupt_accept(&self) -> bool {
            true
        }
        fn get_in_terminator(&self) -> Option<Vec<u8>> {
            None
        }
        fn get_out_terminator(&self) -> Option<Vec<u8>> {
            None
        }
        fn name(&self) -> String {
            "rec".into()
        }
    }

    /// The port takes the record's poll before, as or after it asks for
    /// something else: each command ends once, as itself.
    #[test]
    fn a_poll_taken_as_a_command_is_asked_for() {
        const PORT: &str = "POLL_TAKEN";
        let handle = connected_port(PORT, |base| Replies(base, b""));
        let (ends, ended) = mpsc::channel();
        let client: Arc<dyn Client> = Arc::new(Commands(Mutex::new(ends)));
        let inner = Arc::new_cyclic(|me| {
            Inner::new(me, Arc::downgrade(&client), "rec".into(), PORT.into())
        });
        assert!(inner.connect_to_bus(PORT, 0));
        let ends = |action, connected| {
            let end = ended.recv_timeout(fact_budget::FACT_BUDGET);
            assert_eq!(end, Ok((action, StreamIoStatus::StreamIoSuccess)));
            assert_eq!(handle.is_connected_blocking(0).unwrap(), connected);
        };
        for round in 0..6_000 {
            assert!(inner.read_request(1_000_000, 0, 0, IoAction::AsyncRead, |_| ()));
            for _ in 0..round % 600 * 2 {
                std::hint::spin_loop();
            }
            if round % 2 == 0 {
                assert!(inner.lock_request(1_000_000));
                ends(IoAction::Lock, true);
                assert!(inner.unlock());
            } else {
                assert!(inner.disconnect_request());
                ends(IoAction::Disconnect, false);
                assert!(inner.connect_request(1_000_000));
                ends(IoAction::Connect, true);
            }
        }
        assert_eq!(ended.try_recv(), Err(mpsc::TryRecvError::Empty));
    }

    /// An `in` begun on the connection before takes nothing of the new one,
    /// which its record is still to be told of, and loses nothing of it.
    fn on_a_new_connection(
        port: &'static str,
        calls_back: bool,
        pieces: &[&'static str],
        before: &[StreamIoStatus],
    ) {
        let handle = connected_port(port, |mut base| {
            base.octet_interrupt_process = calls_back;
            Pieces {
                base,
                pieces: pieces.iter().copied().collect(),
            }
        });
        let (reads, ended) = Reads::new();
        let client: Arc<dyn Client> = reads.clone();
        let inner = Arc::new_cyclic(|me| {
            Inner::new(me, Arc::downgrade(&client), "rec".into(), port.into())
        });
        assert!(inner.connect_to_bus(port, 0));
        if !pieces.iter().any(|piece| piece.starts_with('!')) {
            for op in [RequestOp::Disconnect, RequestOp::Connect] {
                handle.submit_blocking(op, AsynUser::new(0)).unwrap();
            }
        }
        let port_idle = || {
            // refused, but behind the read, once that has its connection
            let last = || AsynUser::new(0).with_priority(QueuePriority::Low);
            while handle
                .submit_blocking(RequestOp::GetInputEos, last())
                .is_err_and(|e| e.status() == AsynStatus::Disconnected)
            {
                std::thread::yield_now();
            }
        };
        assert!(inner.read_request(1_000_000, 1_000, 0, IoAction::Read, |_| ()));
        port_idle();
        assert_eq!(ended.try_iter().collect::<Vec<_>>(), before, "{port}");
        loop {
            let told = std::mem::take(&mut *reads.behind.lock());
            if told.is_empty() {
                break;
            }
            for mut callback in told {
                while callback.run() {}
            }
            port_idle();
        }
        let ends: Vec<_> = ended.try_iter().collect();
        assert_eq!(ends, [StreamIoStatus::StreamIoEnd], "{port}");
    }

    #[test]
    fn a_read_waits_until_its_record_knows_of_the_connection() {
        on_a_new_connection("NOT_TOLD", false, &["7\n"], &[]);
        on_a_new_connection("MADE_IN_A_READ", false, &["!7\n"], &[]);
        on_a_new_connection("MADE_IN_A_READ_CALLS", true, &["!7\n"], &[]);
    }

    #[test]
    fn a_connection_made_in_a_read_ends_the_line_begun() {
        let begun = &[StreamIoStatus::StreamIoSuccess];
        on_a_new_connection("MADE_IN_A_LINE", false, &["4", "!7\n"], begun);
        on_a_new_connection("MADE_IN_A_LINE_CALLS", true, &["4", "!7\n"], begun);
    }

    #[test]
    fn an_older_requests_timeout_ends_no_queued_read() {
        beside_a_queued_read("OLDER_TIMEOUT", |inner| {
            let run = inner.state.lock().run;
            inner.handle_timeout(run);
        });
    }

    #[test]
    fn an_older_requests_turn_is_not_the_queued_reads() {
        beside_a_queued_read("OLDER_TURN", |inner| {
            let (run, _landing) = {
                let state = inner.state.lock();
                (state.run, state.landing.clone())
            };
            inner.handle_request(run, &mut NotItsTurn);
        });
    }

    /// The read of an `in` comes to its turn as the record takes the beginning
    /// of a line, and goes on as the record is done with it.
    #[test]
    fn a_read_whose_turn_comes_as_a_line_begins_reads_its_rest() {
        let port = "TURN_AS_BEGUN";
        let handle = connected_port(port, |mut base| {
            base.octet_interrupt_process = true;
            Pieces {
                base,
                pieces: ["7\n"].into(),
            }
        });
        let (go, gate) = mpsc::channel();
        let keeps = handle.new_cell(Arc::new(Keeps(Mutex::new(gate))));
        let first = AsynUser::new(0).with_priority(QueuePriority::High);
        handle.queue_request(&keeps, &first).unwrap();

        let (mut reads, ended) = Reads::new();
        // so its driver's callback asks nothing of the port, which is held
        Arc::get_mut(&mut reads).unwrap().has_terminator = true;
        let client: Arc<dyn Client> = reads.clone();
        let inner = Arc::new_cyclic(|me| {
            Inner::new(me, Arc::downgrade(&client), "rec".into(), port.into())
        });
        assert!(inner.connect_to_bus(port, 0));
        assert!(inner.supports_async_read());
        assert!(inner.read_request(1_000_000, 1_000_000, 0, IoAction::Read, |_| ()));
        inner.intr_callback_octet(&InterruptValue {
            value: ParamValue::Octet(b"4".as_slice().into()),
            ..Default::default()
        });
        *reads.takes.lock() = Some(Box::new(move || {
            go.send(()).unwrap();
            // not-a-wait: the read comes to the lock held below
            std::thread::sleep(Duration::from_millis(50));
        }));
        let next = || reads.behind.lock().pop();
        let done = || {
            // refused, but behind the read
            let last = AsynUser::new(0).with_priority(QueuePriority::Low);
            let _ = handle.submit_blocking(RequestOp::GetInputEos, last);
        };
        let mut begins = next().unwrap();
        {
            let _requests = inner.bound.get().unwrap().requests.lock();
            while begins.run() {}
            drop(begins);
        }
        // that it goes on, and what it reads
        for _ in 0..2 {
            done();
            while let Some(mut callback) = next() {
                while callback.run() {}
            }
        }
        let ends: Vec<_> = ended.try_iter().collect();
        assert_eq!(
            ends,
            [StreamIoStatus::StreamIoSuccess, StreamIoStatus::StreamIoEnd]
        );
    }

    #[test]
    fn a_read_queued_already_is_not_asked_for_again() {
        beside_a_queued_read("QUEUED_ALREADY", |inner| {
            let wait = inner.state.lock().waits;
            inner.read_on(wait);
        });
    }
}
