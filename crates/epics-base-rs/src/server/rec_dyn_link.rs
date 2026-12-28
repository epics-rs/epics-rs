//! `recDynLink.c`: a record's own CA channels, opened by name at runtime.
//!
//! As in C, every link of a database goes through two threads,
//! `recDynInp` and `recDynOut` (`RecDynLinks`), each draining its own
//! queue in the order the calls were made, but neither during a build, up to
//! the `iocRun` if one follows, nor in a pause: an input's search on the
//! first; an output's search and every get and put on the second. A name
//! the database serves is `dbContext`'s channel, whose search connects at
//! once, so the owner thread itself runs the connect, the metadata read, the
//! search callback and the monitor add, and every link's monitor events
//! come from the owners' one event context ([`CaClientContext::events`])
//! in post order. A name served elsewhere goes to one network dispatcher,
//! which issues the owners' requests in their order.
//!
//! What a channel says is stored where it arrives, as the C callback stores
//! it in `dynLinkPvt` under its lock, and every accessor here reads the
//! latest: whoever runs behind an event reads what came before it, however
//! long the record's own callbacks wait for their turn.
//!
//! Only those callbacks are the record's to queue. They reach it as a
//! [`LinkEvent`] through its [`Deliver`], which takes the record's lock
//! ([`AsyncDbHandle::with_record`]) and hands the event to
//! [`RecDynLink::apply`], which answers which of them to run.
//!
//! Each lifetime of a link, from an add to [`RecDynLink::clear`] or the next
//! add, has its own store and generation number, and an event of an older one
//! is dropped, which is what `ca_set_puser(chid, NULL)` does for C.

use std::collections::VecDeque;
use std::pin::Pin;
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock, Weak};
use std::task::{Context, Poll, Waker};
use std::time::{Duration, Instant};

use epics_base_rs::error::CaError;
use epics_base_rs::runtime::env_table::EPICS_CA_CONN_TMO;
use epics_base_rs::runtime::interrupt_accept::{EdgeDone, InterruptGate, OutstandingClaim};
use epics_base_rs::runtime::stdlib::epics_parse_double;
use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::sync::{Event, EventWaiter, UnlistedPriorityInheritanceMutex};
use epics_base_rs::runtime::task::{
    StackSizeClass, TaskHandle, ThreadPriority, spawn_dedicated_thread, timeout,
};
use epics_base_rs::runtime::time::duration_from_secs;
use epics_base_rs::server::database::{
    AsyncDbHandle, CaClientContext, ClientChannel, ClientSubscription, Connection,
    InProcessChannel, InProcessOrderedSubscription, Ordered, OrderedSubscription, PutCompletion,
};
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::c_cast::{f64_to_i16, f64_to_i32};
use epics_base_rs::types::{DBR_CTRL_DOUBLE, DBR_TIME_DOUBLE, DBR_TIME_FLOAT};
use epics_base_rs::types::{DBR_TIME_LONG, DBR_TIME_SHORT, DbFieldType, EpicsValue};

/// iocsh `recDynLinkDebug`. Stored for an `st.cmd` that sets it; nothing
/// here prints by level.
pub static REC_DYN_LINK_DEBUG: AtomicI32 = AtomicI32::new(0);
/// iocsh `recDynLinkQsize`, the gets and puts each of a database's two
/// queues holds, read when its first link is added (`recDynLinkStartTasks`).
/// C counts the searches and clears too, and a link whose search finds the
/// queue full stays dead; those are never refused here. C's unexported
/// `recDynINPCallPend*` poll knobs have no counterpart: no thread here
/// polls.
pub static REC_DYN_LINK_QSIZE: AtomicI32 = AtomicI32::new(256);

/// The iocsh variables `sscanSupport.dbd` declares for `recDynLink.c`.
pub fn iocsh_vars() -> Vec<epics_base_rs::server::iocsh::vars::VarDef> {
    use epics_base_rs::server::iocsh::vars::{VarAccess, VarDef};
    vec![
        VarDef {
            name: "recDynLinkDebug",
            access: VarAccess::Int {
                get: || i64::from(REC_DYN_LINK_DEBUG.load(Ordering::Relaxed)),
                set: |v| REC_DYN_LINK_DEBUG.store(v as i32, Ordering::Relaxed),
            },
        },
        VarDef {
            name: "recDynLinkQsize",
            access: VarAccess::Int {
                get: || i64::from(REC_DYN_LINK_QSIZE.load(Ordering::Relaxed)),
                set: |v| REC_DYN_LINK_QSIZE.store(v as i32, Ordering::Relaxed),
            },
        },
    ]
}

/// `recDynLinkPutCallback`: a notify is already outstanding.
pub const NOTIFY_IN_PROGRESS: i64 = 1;
/// The command could not be queued.
pub const RINGBUFF_PUT_ERROR: i64 = 2;
/// The request failed and no CA callback will follow; the link's callback
/// runs with this in [`RecDynLink::status`].
pub const FATAL_ERROR: i16 = 3;

/// `recDynLinkCheckReadWriteAccess` bits.
pub const ACCESS_READ: i32 = 1;
pub const ACCESS_WRITE: i32 = 2;

/// The `dbrType` a link carries. A float link's values are rounded through
/// `f32`, as libca's conversion to `DBR_FLOAT` rounds them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CaType {
    Short,
    Long,
    Float,
    Double,
}

impl CaType {
    pub(crate) fn dbf(self) -> DbFieldType {
        match self {
            CaType::Short => DbFieldType::Short,
            CaType::Long => DbFieldType::Long,
            CaType::Float => DbFieldType::Float,
            CaType::Double => DbFieldType::Double,
        }
    }

    fn time_dbr(self) -> u16 {
        match self {
            CaType::Short => DBR_TIME_SHORT,
            CaType::Long => DBR_TIME_LONG,
            CaType::Float => DBR_TIME_FLOAT,
            CaType::Double => DBR_TIME_DOUBLE,
        }
    }

    fn value(self, v: f64) -> EpicsValue {
        match self {
            CaType::Short => EpicsValue::Short(f64_to_i16(v)),
            CaType::Long => EpicsValue::Long(f64_to_i32(v)),
            CaType::Float => EpicsValue::Float(v as f32),
            CaType::Double => EpicsValue::Double(v),
        }
    }

    /// `count` elements of `value`, converted the way libca converts to this
    /// type.
    fn elements(self, value: EpicsValue) -> Vec<f64> {
        match value.into_type(self.dbf()) {
            EpicsValue::DoubleArray(a) => a.iter().copied().collect(),
            EpicsValue::FloatArray(a) => a.iter().map(|&v| f64::from(v)).collect(),
            EpicsValue::LongArray(a) => a.iter().map(|&v| f64::from(v)).collect(),
            EpicsValue::ShortArray(a) => a.iter().map(|&v| f64::from(v)).collect(),
            v => v.to_f64().into_iter().collect(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Io {
    Input,
    Output,
}

/// `stateType`. `Searching` is never entered by C either.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Starting,
    Getting,
    Connected,
}

/// What a link learned, in the order C's callbacks learn it.
#[derive(Debug)]
pub enum LinkEvent {
    /// `connectCallback` with `cs_conn`: the `ca_get_callback(DBR_CTRL_DOUBLE)`
    /// is in flight.
    Up { nelem: u32, access: (bool, bool) },
    /// `getCallback`: the channel's metadata.
    Ctrl(Metadata),
    /// `connectCallback` without `cs_conn`.
    Down,
    /// `monitorCallback`.
    Monitor(Values),
    /// A get's read, in its place among the monitors: stored, with no
    /// callback, as `dbContext` stores what `userGetCallback` copies.
    Read(Values),
    /// `userGetCallback`, after its read, or the error C answers with
    /// `FATAL_ERROR`.
    GetDone(Result<(), String>),
    /// `notifyCallback`, or the error C answers with `FATAL_ERROR`.
    PutDone(Result<(), String>),
}

impl LinkEvent {
    /// The first element a monitor brought. [`RecDynLink::get`] in that
    /// monitor's turn may already read a later one's.
    pub fn monitored(&self) -> Option<f64> {
        match self {
            LinkEvent::Monitor(values) => values.values.first().copied(),
            _ => None,
        }
    }
}

/// The `DBR_CTRL_DOUBLE` fields `getCallback` keeps.
#[derive(Debug, Clone, Default)]
pub struct Metadata {
    pub graphic_low: f64,
    pub graphic_high: f64,
    pub control_low: f64,
    pub control_high: f64,
    pub units: String,
    pub precision: i16,
}

/// A limit that is no number is itself again.
impl PartialEq for Metadata {
    fn eq(&self, other: &Self) -> bool {
        let limits = |m: &Self| {
            [m.graphic_low, m.graphic_high, m.control_low, m.control_high].map(f64::to_bits)
        };
        limits(self) == limits(other)
            && self.units == other.units
            && self.precision == other.precision
    }
}

/// One `DBR_TIME_*` delivery.
#[derive(Debug, Clone)]
pub struct Values {
    pub values: Vec<f64>,
    pub status: u16,
    pub severity: u16,
}

/// How a link's events reach the record, called with no lock held: the
/// record's lock, then [`RecDynLink::apply`] with the generation the link was
/// added under.
pub type Deliver = Arc<dyn Fn(u64, LinkEvent) + Send + Sync>;

/// [`Deliver`] for one link's generation.
type Tell = Arc<dyn Fn(LinkEvent) + Send + Sync>;

/// A queued command's work on its link.
enum Cmd {
    /// `cmdSearch`.
    Search,
    Request(Request),
}

enum Request {
    Put(EpicsValue),
    PutCallback(EpicsValue),
    GetCallback { count: u32 },
}

/// `msgQCmd`.
enum Entry {
    /// Holds its link until it has run, so a command queued before the
    /// link's clear runs, on the lifetime it was made under, as C's
    /// `recDynLinkClear` waits for it; C abandons it after ten quanta.
    Cmd(Arc<LinkChan>, Cmd),
    /// `cmdClear`: the record's hold on the link. Its drop is
    /// `ca_clear_channel`, once no queued command holds the link.
    Clear(Arc<LinkChan>),
}

/// One of `recDynLink.c`'s two message queues, with its task's loop over it
/// (`:840`, `:940`).
///
/// Bounded in a pause, which may last: gets and puts by `depth`, the rest
/// because a link's clear takes back a search that still waits, so a link
/// has at most one of each here.
struct CmdQueue {
    state: UnlistedPriorityInheritanceMutex<Queued>,
    wake: Event,
    /// The database's [`ScanControl::dyn_links_gate`].
    ///
    /// [`ScanControl::dyn_links_gate`]: crate::server::scan::ScanControl::dyn_links_gate
    gate: Arc<InterruptGate>,
    depth: usize,
}

struct Queued {
    entries: VecDeque<Entry>,
    /// The gets and puts among `entries`.
    requests: usize,
    /// Nothing more is queued: the database is gone (C's `shutting_down`),
    /// or the thread is.
    closed: bool,
}

impl Entry {
    fn is_request(&self) -> bool {
        matches!(self, Entry::Cmd(_, Cmd::Request(_)))
    }
}

impl CmdQueue {
    fn new(gate: Arc<InterruptGate>, depth: usize) -> Arc<Self> {
        let queue = Arc::new(Self {
            state: UnlistedPriorityInheritanceMutex::new(Queued {
                entries: VecDeque::new(),
                requests: 0,
                closed: false,
            }),
            wake: Event::new(),
            gate: gate.clone(),
            depth,
        });
        let waiting = Arc::downgrade(&queue);
        gate.on_open(move || {
            if let Some(queue) = waiting.upgrade() {
                queue.opened();
            }
            EdgeDone::Inline
        });
        queue
    }

    /// The gate has opened. The drain reads it under the state lock, so
    /// taking the lock once orders the opening with a drain about to sleep.
    fn opened(&self) {
        drop(self.state.lock());
        self.wake.signal();
    }

    /// `false` when the queue is closed or, for a get or a put, full.
    fn push(&self, entry: Entry) -> bool {
        let request = entry.is_request();
        {
            let mut state = self.state.lock();
            if state.closed || (request && state.requests >= self.depth) {
                return false;
            }
            state.requests += usize::from(request);
            state.entries.push_back(entry);
        }
        self.wake.signal();
        true
    }

    /// `cmdClear` of `link`.
    fn clear(&self, link: Arc<LinkChan>) -> bool {
        if link.route.get().is_none() {
            let mut state = self.state.lock();
            let search = state.entries.iter().rposition(
                |entry| matches!(entry, Entry::Cmd(l, Cmd::Search) if Arc::ptr_eq(l, &link)),
            );
            if let Some(at) = search {
                let taken = state.entries.remove(at);
                drop(state);
                drop(taken);
                return true;
            }
        }
        self.push(Entry::Clear(link))
    }

    fn close(&self) {
        self.state.lock().closed = true;
        self.wake.signal();
    }

    /// The next entry once the gate lets one through; `None` when the queue
    /// is closed and no entry may run any more.
    fn next(&self, parked: &EventWaiter<'_>) -> Option<Entry> {
        let mut entry = None;
        parked.wait_until(|| {
            let mut state = self.state.lock();
            if self.gate.is_open() {
                entry = state.entries.pop_front();
            }
            if let Some(entry) = &entry {
                state.requests -= usize::from(entry.is_request());
            }
            entry.is_some() || state.closed
        });
        entry
    }

    /// The task's loop.
    fn drain(&self, dispatcher: &Dispatcher) {
        let _ended = Ended(self);
        let parked = self.wake.waiter();
        while let Some(entry) = self.next(&parked) {
            match entry {
                Entry::Cmd(link, cmd) => dispatcher.dispatch(&link, cmd),
                Entry::Clear(link) => drop(link),
            }
        }
    }
}

/// Closes the queue when its thread ends, however it ends, and drops what
/// no thread will run.
struct Ended<'a>(&'a CmdQueue);

impl Drop for Ended<'_> {
    fn drop(&mut self) {
        let rest = {
            let mut state = self.0.state.lock();
            state.closed = true;
            state.requests = 0;
            std::mem::take(&mut state.entries)
        };
        for entry in rest {
            if let Entry::Cmd(link, Cmd::Search) = entry {
                link.started();
            }
        }
    }
}

/// C's `recDynInp` and `recDynOut` for one database: the queue each link's
/// commands go to, and the threads that drain them (`recDynLinkStartTasks`).
pub(crate) struct RecDynLinks {
    inp: Arc<CmdQueue>,
    out: Arc<CmdQueue>,
}

impl RecDynLinks {
    /// `gate` is as [`CmdQueue::gate`].
    pub(crate) fn new(db: AsyncDbHandle, gate: &Arc<InterruptGate>) -> Self {
        let depth = REC_DYN_LINK_QSIZE.load(Ordering::Relaxed).max(0) as usize;
        let dispatcher = Arc::new(Dispatcher {
            ctx: db.ca_client(),
            db,
            network: OnceLock::new(),
        });
        let start = |name: &str| {
            let queue = CmdQueue::new(gate.clone(), depth);
            let (drained, dispatcher) = (queue.clone(), dispatcher.clone());
            let spawned = spawn_dedicated_thread(
                name.into(),
                ThreadPriority::Custom(ThreadPriority::CaServerHigh.value() + 3),
                StackSizeClass::Big,
                move || drained.drain(&dispatcher),
            );
            if spawned.is_err() {
                queue.close();
                tracing::error!("recDynLinkStartTasks: taskSpawn Failure");
            }
            queue
        };
        Self {
            inp: start("recDynInp"),
            out: start("recDynOut"),
        }
    }

    fn queue(&self, io: Io) -> &CmdQueue {
        match io {
            Io::Input => &self.inp,
            Io::Output => &self.out,
        }
    }
}

impl Drop for RecDynLinks {
    fn drop(&mut self) {
        self.inp.close();
        self.out.close();
    }
}

/// The owners' one client context — `recDynInp`'s `ca_context_create`,
/// which `recDynOut` attaches to — and its network half.
struct Dispatcher {
    db: AsyncDbHandle,
    ctx: CaClientContext,
    network: OnceLock<mpsc::UnboundedSender<(Arc<LinkChan>, Cmd)>>,
}

/// One lifetime of a link, as the owners see it.
struct LinkChan {
    pvname: String,
    io: Io,
    ca_type: CaType,
    scalar: bool,
    /// Whether a search callback tells the record of each connect.
    announced: bool,
    learned: Arc<UnlistedPriorityInheritanceMutex<Learned>>,
    void: Void,
    /// [`InOrder::deliver`].
    deliver: Tell,
    order: Arc<InOrder>,
    /// Set by the search, before the record can learn of a connect.
    route: OnceLock<Route>,
    /// Until its record has applied the connection and, for an input, the
    /// first value; not for a link to another IOC's record.
    starting: Mutex<Option<OutstandingClaim>>,
    /// When, if the gate was closed.
    added: Option<Instant>,
    /// When its search was made, not when that began to wait for a client.
    searched: OnceLock<Instant>,
}

/// Up to so long after `iocRun` C's `recDynOut` searches for the outputs
/// added before it (`recDynLink.c:929`).
pub(crate) const OUTPUT_SEARCH: Duration = Duration::from_secs(1);

/// Up to so long after `iocRun` a swait's put for its inputs' first values
/// is withheld. C's own is lost for 0.3 to 0.5 s, [`OUTPUT_SEARCH`] less what
/// `iocInit` took, and an ODLY that outlasts it puts there.
pub(crate) const OUTPUT_START: Duration = Duration::from_millis(500);

impl LinkChan {
    fn is_starting(&self) -> bool {
        self.starting.lock().unwrap().is_some()
    }

    /// Whether it was not already.
    fn started(&self) -> bool {
        let claim = self.starting.lock().unwrap().take();
        claim.is_some()
    }
}

/// Ends `link`'s start with its search, however that ends, unless the record
/// has been handed the event that ends it.
struct Searched<'a> {
    link: &'a LinkChan,
    handed: Arc<AtomicBool>,
}

impl Drop for Searched<'_> {
    fn drop(&mut self) {
        if !self.handed.load(Ordering::Relaxed) {
            self.link.started();
        }
    }
}

enum Route {
    Local(Local),
    /// Set once the network dispatcher has created the channel.
    Network(OnceLock<Served>),
}

/// `dbContext`'s channel, and its monitor once the search has tried to
/// add it: `None` when it did not.
struct Local {
    chan: InProcessChannel,
    monitor: OnceLock<Option<InProcessOrderedSubscription>>,
}

/// A local search's monitor slot, set on every exit as the network route's
/// `settle` sender closes on drop: a search that unwinds leaves no monitor,
/// so a get waiting on the slot reads alone instead of for good.
struct Settle<'a>(&'a OnceLock<Option<InProcessOrderedSubscription>>);

impl Settle<'_> {
    fn to(self, monitor: Option<InProcessOrderedSubscription>) {
        let _ = self.0.set(monitor);
    }
}

impl Drop for Settle<'_> {
    fn drop(&mut self) {
        let _ = self.0.set(None);
    }
}

/// Tells the record of a link's events in the order the link learned them.
struct InOrder {
    learned: Arc<UnlistedPriorityInheritanceMutex<Learned>>,
    /// Held while the record is told, for which a [`Deliver`] may wait for the
    /// record's lock: never with `learned`, which is read under that lock.
    turn: UnlistedPriorityInheritanceMutex<()>,
    tell: Tell,
}

impl InOrder {
    fn deliver(&self, event: LinkEvent) {
        self.tell(|learned| {
            learned.learn(&event);
            Some(event)
        });
    }

    /// Tells the event `known` finds in what the link learned, if any, behind
    /// all the link learned before.
    fn tell(&self, known: impl FnOnce(&mut Learned) -> Option<LinkEvent>) -> bool {
        {
            let mut learned = self.learned.lock();
            let Some(event) = known(&mut learned) else {
                return false;
            };
            learned.untold.push_back(event);
        }
        let _turn = self.turn.lock();
        loop {
            let next = self.learned.lock().untold.pop_front();
            let Some(event) = next else { return true };
            (self.tell)(event)
        }
    }
}

/// A network channel and what delivers its events.
struct Served {
    /// Its rights and connection handlers.
    handlers: Mutex<Vec<ClientSubscription>>,
    /// What its requests are finished on.
    _finishing: AbortOnDrop,
    connects: Arc<Connects>,
    /// Raised once the first connect's monitor is added or refused.
    settled: tokio::sync::watch::Receiver<bool>,
}

impl Drop for Served {
    /// The monitor ends here, not when a callback that still runs is done
    /// with the link.
    fn drop(&mut self) {
        let monitor = std::mem::take(&mut *self.connects.monitor.lock().unwrap());
        drop(monitor);
    }
}

/// How many of the values [`Learned::brought`] counts are void: they came before
/// the connect, or before the right to read went away. The one count of them,
/// which only [`Learned::void_all`] raises, under the link's lock: the record
/// asks for it at every event, without that lock.
#[derive(Clone, Default)]
struct Void(Arc<AtomicU64>);

impl Void {
    fn covers(&self, number: u64) -> bool {
        number <= self.0.load(Ordering::Acquire)
    }
}

/// The part of `dynLinkPvt` the channel's callbacks write.
struct Learned {
    scalar: bool,
    state: State,
    /// `ca_state(chid) == cs_conn`.
    connected: bool,
    /// The control gets it asked for: at each connect, and when it may be
    /// read again.
    asks: u32,
    /// The answer to the last one is to come, and announces the link.
    asking: bool,
    /// The times it was announced.
    announces: u32,
    /// None of them since it connected.
    connects: bool,
    nelem: u32,
    buffer: Vec<f64>,
    n_request: usize,
    /// The values the monitor and gets brought.
    brought: u64,
    void: Void,
    monitored: Option<Monitored>,
    meta: Metadata,
    /// What [`InOrder`] has yet to tell the record.
    untold: VecDeque<LinkEvent>,
}

/// The last value a monitor brought, beside its elements in the buffer.
struct Monitored {
    status: u16,
    severity: u16,
    /// Its place among [`Learned::brought`].
    number: u64,
}

impl Learned {
    fn new(scalar: bool) -> Self {
        Self {
            scalar,
            state: State::Starting,
            connected: false,
            asks: 0,
            asking: false,
            announces: 0,
            connects: false,
            nelem: 0,
            buffer: Vec::new(),
            n_request: 0,
            brought: 0,
            void: Void::default(),
            monitored: None,
            meta: Metadata::default(),
            untold: VecDeque::new(),
        }
    }

    fn learn(&mut self, event: &LinkEvent) {
        match event {
            LinkEvent::Up { nelem, .. } => {
                self.connected = true;
                self.connects = true;
                self.nelem = *nelem;
                self.state = State::Getting;
                self.ask();
                self.void_all();
            }
            // C leaves `state` at `stateConnected`: only `ca_state` moves.
            LinkEvent::Down => self.connected = false,
            LinkEvent::Monitor(values) => {
                self.store(&values.values);
                self.monitored = Some(Monitored {
                    status: values.status,
                    severity: values.severity,
                    number: self.brought,
                });
            }
            LinkEvent::Read(values) => self.store(&values.values),
            // Made of what is learned.
            LinkEvent::Ctrl(_) => {}
            LinkEvent::GetDone(_) | LinkEvent::PutDone(_) => {}
        }
    }

    /// The control get to be made now, by its number.
    fn ask(&mut self) -> u32 {
        self.asks = self.asks.wrapping_add(1);
        self.asking = true;
        self.asks
    }

    /// The control get is over, with `meta` or without.
    fn answered(&mut self, meta: Option<Metadata>) -> LinkEvent {
        self.asking = false;
        if let Some(meta) = meta {
            self.meta = meta;
        }
        if self.state != State::Connected {
            self.n_request = if self.scalar { 1 } else { self.nelem as usize };
            // Sized, not cleared: on a reconnect the monitor's first value may
            // already be in.
            self.buffer.resize(self.n_request, 0.0);
            self.state = State::Connected;
        }
        self.announce()
    }

    fn announce(&mut self) -> LinkEvent {
        self.announces = self.announces.wrapping_add(1);
        LinkEvent::Ctrl(self.meta.clone())
    }

    /// No value brought so far counts from here on.
    fn void_all(&mut self) {
        self.void.0.store(self.brought, Ordering::Release);
    }

    /// The monitor's last value, if it counts.
    fn counting(&self) -> Option<&Monitored> {
        self.monitored
            .as_ref()
            .filter(|last| !self.void.covers(last.number))
    }

    /// What the monitor brought last, if it counts.
    fn monitored(&self) -> Option<Values> {
        let last = self.counting()?;
        Some(Values {
            values: self.buffer.clone(),
            status: last.status,
            severity: last.severity,
        })
    }

    /// The same to be told once more: the record counts what it is told.
    fn again(&mut self) -> Option<LinkEvent> {
        let values = self.connected.then(|| self.monitored())??;
        self.brought += 1;
        self.monitored.as_mut()?.number = self.brought;
        Some(LinkEvent::Monitor(values))
    }

    /// `monitorCallback`'s copy: at most `nRequest` elements into a buffer
    /// that exists once the link has connected.
    fn store(&mut self, values: &[f64]) {
        self.brought += 1;
        let n = values.len().min(self.n_request).min(self.buffer.len());
        self.buffer[..n].copy_from_slice(&values[..n]);
    }

    /// Connected, and its metadata in: gets and puts go out.
    fn is_ready(&self) -> bool {
        self.connected && self.state == State::Connected
    }
}

/// What the record's callbacks have said of the channel so far.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Told {
    Down,
    Up,
    Found,
}

/// The record's part of `dynLinkPvt`.
struct Pvt<K> {
    io: Io,
    ca_type: CaType,
    told: Told,
    /// The [`Learned::announces`] the record has been told of.
    announces: u32,
    /// An input added while the gate was closed whose first value has not
    /// been announced.
    first_due: bool,
    /// The [`Learned::brought`] the record has been told of.
    brought: u64,
    /// The announced value is that input's first, and whether it is one of a
    /// record of this IOC.
    first: Option<bool>,
    /// The copy [`RecDynLink::get`] lends out.
    read: Vec<f64>,
    notify_in_progress: bool,
    search_callback: Option<K>,
    monitor_callback: Option<K>,
    notify_callback: Option<K>,
    user_get_callback: Option<K>,
    links: Arc<RecDynLinks>,
    chan: Arc<LinkChan>,
}

/// `recDynLink`, generic over the record's callback names `K` — C's
/// `recDynCallback` function pointers.
pub struct RecDynLink<K> {
    /// `precDynLink->status`: [`FATAL_ERROR`] when a callback ran because a
    /// request failed.
    pub status: i16,
    pub get_callback_in_progress: bool,
    generation: u64,
    pvt: Option<Pvt<K>>,
}

impl<K> Default for RecDynLink<K> {
    fn default() -> Self {
        Self {
            status: 0,
            get_callback_in_progress: false,
            generation: 0,
            pvt: None,
        }
    }
}

/// Where a link is added: the record's database and name.
pub struct LinkHost<'a> {
    pub handle: &'a AsyncDbHandle,
    pub record: &'a [u8],
}

/// The arguments C's `recDynLinkAddInput`/`recDynLinkAddOutput` take.
pub struct LinkSpec<K> {
    pub io: Io,
    pub ca_type: CaType,
    /// `rdlSCALAR`.
    pub scalar: bool,
    pub search_callback: Option<K>,
    /// Inputs only.
    pub monitor_callback: Option<K>,
}

impl<K: Copy> RecDynLink<K> {
    /// `recDynLinkAddInput` / `recDynLinkAddOutput`. A blank name is refused
    /// with -1, as C refuses it, and so is any name once the database is
    /// gone; a link already added is cleared first. The search is queued
    /// now and made when no build or pause of the database holds it back.
    pub fn add(
        &mut self,
        host: LinkHost<'_>,
        pvname: &str,
        spec: LinkSpec<K>,
        deliver: Deliver,
    ) -> i64 {
        self.add_at_start(host, pvname, spec, deliver, None)
    }

    /// [`Self::add`] for what `start` was claimed for
    /// ([`AsyncDbHandle::claim_start`]), the gate open by now or not. Behind a
    /// closed gate a link is claimed for without it too.
    ///
    /// [`AsyncDbHandle::claim_start`]: crate::server::database::AsyncDbHandle::claim_start
    pub fn add_at_start(
        &mut self,
        host: LinkHost<'_>,
        pvname: &str,
        spec: LinkSpec<K>,
        deliver: Deliver,
        start: Option<OutstandingClaim>,
    ) -> i64 {
        if pvname.is_empty() {
            return -1;
        }
        let Some(links) = host.handle.rec_dyn_links() else {
            return -1;
        };
        if self.pvt.is_some() {
            self.clear();
        }
        self.generation += 1;
        let generation = self.generation;
        let start = start.or_else(|| host.handle.claim_start());
        let first_due = start.is_some() && spec.io == Io::Input;
        let learned = Learned::new(spec.scalar);
        let void = learned.void.clone();
        let learned = Arc::new(UnlistedPriorityInheritanceMutex::new(learned));
        let order = Arc::new(InOrder {
            turn: UnlistedPriorityInheritanceMutex::new(()),
            learned: learned.clone(),
            tell: Arc::new(move |event| deliver(generation, event)),
        });
        let chan = Arc::new(LinkChan {
            pvname: pvname.to_owned(),
            io: spec.io,
            ca_type: spec.ca_type,
            scalar: spec.scalar,
            announced: spec.search_callback.is_some(),
            learned,
            void,
            deliver: {
                let order = order.clone();
                Arc::new(move |event| order.deliver(event))
            },
            order,
            route: OnceLock::new(),
            added: start.is_some().then(Instant::now),
            searched: OnceLock::new(),
            starting: Mutex::new(start),
        });
        let search = Entry::Cmd(chan.clone(), Cmd::Search);
        if !links.queue(spec.io).push(search) {
            let add = match spec.io {
                Io::Input => "recDynLinkAddInput",
                Io::Output => "recDynLinkAddOutput",
            };
            tracing::error!("{add}: epicsMessageQueueTrySend error");
            chan.started();
        }
        self.pvt = Some(Pvt {
            io: spec.io,
            ca_type: spec.ca_type,
            told: Told::Down,
            announces: 0,
            first_due,
            brought: 0,
            first: None,
            read: Vec::new(),
            notify_in_progress: false,
            search_callback: spec.search_callback,
            monitor_callback: if spec.io == Io::Input {
                spec.monitor_callback
            } else {
                None
            },
            notify_callback: None,
            user_get_callback: None,
            links,
            chan,
        });
        0
    }

    /// `recDynLinkClear`: the record's hold goes on the queue C queues
    /// `cmdClear` on, so the channel closes on that link's owner, once no
    /// queued command holds it.
    ///
    /// C defect fixed: C stops waiting after ten quanta (`recDynLink.c:339-349`),
    /// and the owner drops the queued command at `pdynLinkPvt==NULL` (`:852-856`,
    /// `:956-960`), so a slow owner silently loses a put.
    pub fn clear(&mut self) {
        self.generation += 1;
        self.status = 0;
        let Some(p) = self.pvt.take() else {
            return;
        };
        if !p.links.queue(p.io).clear(p.chan) {
            tracing::error!("recDynLinkClear: epicsMessageQueueTrySend error");
        }
    }

    /// When the start of the IOC was that brought the monitored value, `None`
    /// for a change of the input: its first value, from the `iocRun` that also
    /// let `out`'s search through. A record of this IOC has its value at the
    /// start, however late in [`OUTPUT_SEARCH`] it arrives.
    pub(crate) fn start_of_value(&self, out: &Self) -> Option<Instant> {
        let (p, out) = (self.pvt.as_ref()?, out.pvt.as_ref()?);
        let (local, added) = (p.first?, p.chan.added?);
        out.chan.added?;
        match out.chan.searched.get() {
            Some(searched) if *searched < added => None,
            Some(searched) if !local || searched.elapsed() >= OUTPUT_SEARCH => Some(*searched),
            _ => Some(Instant::now()),
        }
    }

    /// When the search went out, for a link added before the `iocRun` that
    /// let it through.
    pub(crate) fn searched_at_start(&self) -> Option<Instant> {
        let chan = &self.pvt.as_ref()?.chan;
        chan.added.and(chan.searched.get().copied())
    }

    pub fn is_added(&self) -> bool {
        self.pvt.is_some()
    }

    /// What `read` makes of the channel's state, if the link is added.
    fn learned<T>(&self, read: impl FnOnce(&Learned) -> Option<T>) -> Option<T> {
        read(&self.pvt.as_ref()?.chan.learned.lock())
    }

    /// `recDynLinkConnectionStatus`: 0 connected, -1 not.
    pub fn connection_status(&self) -> i64 {
        match self.learned(|l| l.connected.then_some(())) {
            Some(()) => 0,
            None => -1,
        }
    }

    /// Whether the search callback has told the record of the connection and
    /// the rights the channel has now, whose count and metadata are then in. A
    /// channel that is connected and not announced has the callback to come.
    pub fn is_announced(&self) -> bool {
        self.pvt.as_ref().is_some_and(|p| {
            let learned = p.chan.learned.lock();
            let told = p.told == Told::Found && learned.announces == p.announces;
            told && learned.is_ready() && !learned.asking
        })
    }

    /// Whether the channel is connected and the record's last search callback
    /// said so, whatever its rights.
    pub fn is_found(&self) -> bool {
        self.connection_status() == 0 && self.pvt.as_ref().is_some_and(|p| p.told == Told::Found)
    }

    /// Whether the record has been told a value the channel brought since it
    /// connected and since it may be read. Until the monitor or a get brings
    /// one, [`Self::get`] still reads an earlier one.
    pub fn is_valued(&self) -> bool {
        self.valued(|| ())
    }

    /// [`Self::is_valued`]; `between` runs between its two reads.
    fn valued(&self, between: impl FnOnce()) -> bool {
        self.pvt.as_ref().is_some_and(|p| {
            let told = p.brought;
            between();
            !p.chan.void.covers(told)
        })
    }

    /// Whether the channel is one C's search callback calls `PV_OK`.
    pub(crate) fn is_ready(&self) -> bool {
        self.learned(|l| l.is_ready().then_some(())).is_some()
    }

    /// `recDynLinkGetNelem`.
    pub fn nelem(&self) -> Option<usize> {
        self.learned(|l| l.connected.then_some(l.nelem as usize))
    }

    fn metadata<T>(&self, read: impl FnOnce(&Metadata) -> T) -> Option<T> {
        self.learned(|l| (l.state == State::Connected).then(|| read(&l.meta)))
    }

    /// `recDynLinkGetControlLimits` as `(low, high)`.
    pub fn control_limits(&self) -> Option<(f64, f64)> {
        self.metadata(|m| (m.control_low, m.control_high))
    }

    /// `recDynLinkGetGraphicLimits` as `(low, high)`.
    pub fn graphic_limits(&self) -> Option<(f64, f64)> {
        self.metadata(|m| (m.graphic_low, m.graphic_high))
    }

    /// `recDynLinkGetPrecision`.
    pub fn precision(&self) -> Option<i16> {
        self.metadata(|m| m.precision)
    }

    /// `recDynLinkGetUnits(.., maxlen)`: at most `maxlen - 1` bytes.
    pub fn units(&self, maxlen: usize) -> Option<String> {
        self.metadata(|m| {
            let mut end = m.units.len().min(maxlen.saturating_sub(1));
            while !m.units.is_char_boundary(end) {
                end -= 1;
            }
            m.units[..end].to_owned()
        })
    }

    /// `recDynLinkCheckReadWriteAccess`: the channel's rights now. The search
    /// callback is called again when they change.
    pub fn check_access(&self) -> i32 {
        let connected = self.pvt.as_ref().filter(|_| self.connection_status() == 0);
        let (read, write) = match connected.and_then(|p| p.chan.route.get()) {
            Some(Route::Local(_)) => (true, true),
            Some(Route::Network(served)) => served
                .get()
                .map_or((false, false), |served| served.connects.channel.access()),
            None => (false, false),
        };
        (if read { ACCESS_READ } else { 0 }) | (if write { ACCESS_WRITE } else { 0 })
    }

    /// `recDynLinkGet`: the latest value, at most `n_request` elements and at
    /// most what the link holds. `None` while not connected; the connection
    /// need not be the one that brought the value.
    pub fn get(&mut self, n_request: usize) -> Option<&[f64]> {
        self.status = 0;
        let p = self.pvt.as_mut()?;
        let learned = p.chan.learned.lock();
        if !learned.connected {
            return None;
        }
        let n = n_request.min(learned.n_request).min(learned.buffer.len());
        p.read.clear();
        p.read.extend_from_slice(&learned.buffer[..n]);
        Some(&p.read)
    }

    /// The first element of the latest value the monitor has brought since the
    /// channel connected and may be read, which the record may not be told of
    /// yet.
    pub(crate) fn current(&self) -> Option<f64> {
        self.learned(|l| {
            l.counting().filter(|_| l.is_ready())?;
            l.buffer.first().copied()
        })
    }

    /// The first element of the latest value any monitor of this link brought,
    /// connected or not.
    pub fn last_monitored(&self) -> Option<f64> {
        self.learned(|l| l.monitored.as_ref().and_then(|_| l.buffer.first().copied()))
    }

    /// `recDynLinkGetCallback`. `n_request` is clamped to the channel's
    /// element count and becomes the count later monitors copy, as in C.
    pub fn get_callback(&mut self, n_request: &mut usize, callback: K) -> i64 {
        self.status = 0;
        self.get_callback_in_progress = true;
        let Some(p) = self.pvt.as_mut() else {
            return -1;
        };
        {
            let mut learned = p.chan.learned.lock();
            if p.io != Io::Input || !p.takes_requests(&learned) {
                return -1;
            }
            *n_request = (*n_request).min(learned.nelem as usize);
            learned.n_request = *n_request;
        }
        p.user_get_callback = Some(callback);
        let get = Request::GetCallback {
            count: *n_request as u32,
        };
        if !p.request(get, "recDynLinkGetCallback") {
            return RINGBUFF_PUT_ERROR;
        }
        0
    }

    /// `recDynLinkPut`.
    pub fn put(&mut self, value: f64) -> i64 {
        self.put_inner(value, None)
    }

    /// `recDynLinkPutCallback`. Non-zero means no callback will come.
    pub fn put_callback(&mut self, value: f64, callback: K) -> i64 {
        self.put_inner(value, Some(callback))
    }

    fn put_inner(&mut self, value: f64, callback: Option<K>) -> i64 {
        self.status = 0;
        let Some(p) = self.pvt.as_mut() else {
            return -1;
        };
        if p.io != Io::Output || !p.takes_requests(&p.chan.learned.lock()) {
            return -1;
        }
        // C raises `notifyInProgress` when its out-task dispatches the put;
        // raised here, a second put-callback queued behind the first is
        // refused instead of overwriting the first one's buffer.
        if callback.is_some() {
            if p.notify_in_progress {
                return NOTIFY_IN_PROGRESS;
            }
            p.notify_callback = callback;
            p.notify_in_progress = true;
        }
        // Every sscan put is one element (`rdlSCALAR`, or `nRequest` 1).
        p.chan.learned.lock().n_request = 1;
        let value = p.ca_type.value(value);
        let put = if callback.is_some() {
            Request::PutCallback(value)
        } else {
            Request::Put(value)
        };
        if !p.request(put, "recDynLinkPut") {
            p.notify_in_progress = false;
            return RINGBUFF_PUT_ERROR;
        }
        0
    }

    /// The callback C calls from `event`, whose turn it is. An event of an
    /// earlier lifetime of this link answers nothing.
    pub fn apply(&mut self, generation: u64, event: LinkEvent) -> Option<K> {
        if generation != self.generation {
            return None;
        }
        let p = self.pvt.as_mut()?;
        match event {
            LinkEvent::Up { .. } => {
                p.told = Told::Up;
                None
            }
            LinkEvent::Read(_) => {
                p.brought += 1;
                None
            }
            LinkEvent::Ctrl(_) => {
                p.announces = p.announces.wrapping_add(1);
                if p.io == Io::Output {
                    p.chan.started();
                }
                // The get outlived its connection.
                if p.told == Told::Down {
                    return None;
                }
                p.told = Told::Found;
                p.search_callback
            }
            LinkEvent::Down => {
                p.told = Told::Down;
                p.search_callback
            }
            LinkEvent::Monitor(_) => {
                p.brought += 1;
                p.first = std::mem::take(&mut p.first_due).then(|| p.chan.started());
                p.monitor_callback
            }
            LinkEvent::GetDone(result) => {
                // C's `userGetCallback` returns on a bad `eha.status`
                // without calling back, which leaves sscan waiting on a get
                // that never completes; answered as the queueing failure is
                // answered instead.
                if result.is_err() {
                    self.status = FATAL_ERROR;
                }
                p.user_get_callback
            }
            LinkEvent::PutDone(result) => {
                p.notify_in_progress = false;
                // C's `notifyCallback` returns on a bad `eha.status` with
                // `notifyInProgress` still set, which hangs the scan and
                // refuses every later put-callback; answered as the issue
                // failure is answered instead.
                if result.is_err() {
                    self.status = FATAL_ERROR;
                }
                p.notify_callback
            }
        }
    }
}

impl<K> Pvt<K> {
    /// A record that has yet to be told of a disconnect counts on the answer
    /// its request gets from the channel.
    fn takes_requests(&self, learned: &Learned) -> bool {
        self.told == Told::Found || learned.is_ready()
    }

    /// Queue `request` for `recDynOut`, where C queues every get and put;
    /// `false` when the queue is full, reported as `caller` reports it.
    fn request(&self, request: Request, caller: &str) -> bool {
        let entry = Entry::Cmd(self.chan.clone(), Cmd::Request(request));
        let queued = self.links.out.push(entry);
        if !queued {
            tracing::error!("{caller}: epicsMessageQueueTrySend error");
        }
        queued
    }
}

/// Aborts its task when dropped, so a cleared link's monitor dies with it.
struct AbortOnDrop(Option<TaskHandle<()>>);

impl Drop for AbortOnDrop {
    fn drop(&mut self) {
        if let Some(task) = &self.0 {
            task.abort();
        }
    }
}

fn values_of(ca_type: CaType, snapshot: Snapshot) -> Values {
    Values {
        status: snapshot.alarm.status,
        severity: snapshot.alarm.severity,
        values: ca_type.elements(snapshot.value),
    }
}

/// A get's read and end, for a get read apart from the monitor.
fn deliver_get(deliver: &dyn Fn(LinkEvent), ca_type: CaType, got: Result<Snapshot, String>) {
    match got {
        Ok(snapshot) => {
            deliver(LinkEvent::Read(values_of(ca_type, snapshot)));
            deliver(LinkEvent::GetDone(Ok(())));
        }
        Err(e) => deliver(LinkEvent::GetDone(Err(e))),
    }
}

/// The monitor's callback, its reads among its events.
fn ordered_events(ca_type: CaType, deliver: Tell) -> impl Fn(Ordered) + Send + Sync + 'static {
    move |event| match event {
        Ordered::Event(Ok(snapshot)) => deliver(LinkEvent::Monitor(values_of(ca_type, snapshot))),
        Ordered::Event(Err(_)) => {}
        Ordered::Read(snapshot) => deliver(LinkEvent::Read(values_of(ca_type, snapshot))),
        Ordered::ReadDone(done) => deliver(LinkEvent::GetDone(done)),
    }
}

fn metadata_of(snapshot: &Snapshot) -> Metadata {
    let mut meta = Metadata::default();
    if let Some(d) = &snapshot.display {
        meta.graphic_low = d.lower_disp_limit;
        meta.graphic_high = d.upper_disp_limit;
        meta.precision = d.precision;
        meta.units = d.units.as_str_lossy().into_owned();
    }
    if let Some(c) = &snapshot.control {
        meta.control_low = c.lower_ctrl_limit;
        meta.control_high = c.upper_ctrl_limit;
    }
    meta
}

impl Dispatcher {
    /// One queued command, on its owner thread.
    fn dispatch(&self, link: &Arc<LinkChan>, cmd: Cmd) {
        match (cmd, link.route.get()) {
            (Cmd::Search, _) => self.search(link),
            (Cmd::Request(request), Some(Route::Local(local))) => {
                self.request(link, local, request)
            }
            (cmd @ Cmd::Request(_), Some(Route::Network(_))) => self.forward(link, cmd),
            // The record makes no request on a link that has not connected.
            (Cmd::Request(_), None) => {}
        }
    }

    /// `cmdSearch`: `ca_create_channel`. A name served here connects inside
    /// it, so `connectCallback`, `getCallback`, its search callback and
    /// `ca_add_array_event` all run here, in that order, and the first
    /// monitor event is queued behind whatever the context already holds.
    fn search(&self, link: &Arc<LinkChan>) {
        let searched = Searched {
            link,
            handed: Arc::default(),
        };
        let Some(chan) = self.ctx.create_in_process(&link.pvname) else {
            let _ = link.route.set(Route::Network(OnceLock::new()));
            self.forward(link, Cmd::Search);
            return;
        };
        let _ = link.searched.set(Instant::now());
        let route = link.route.get_or_init(|| {
            Route::Local(Local {
                chan,
                monitor: OnceLock::new(),
            })
        });
        let Route::Local(Local { chan, monitor }) = route else {
            return;
        };
        let settle = Settle(monitor);
        let nelem = chan.element_count();
        (link.deliver)(LinkEvent::Up {
            nelem,
            access: (true, true),
        });
        // C's `getCallback` returns on a failed get and leaves the link in
        // `stateGetting` for good; the link connects with empty metadata
        // instead.
        let meta = match chan.get(DBR_CTRL_DOUBLE, 1) {
            Ok(snapshot) => Some(metadata_of(&snapshot)),
            Err(e) => {
                tracing::warn!("recDynLink:getCallback: {e}");
                None
            }
        };
        link.order.tell(|learned| Some(learned.answered(meta)));
        if link.io == Io::Output {
            searched.handed.store(true, Ordering::Relaxed);
        }
        let sub = (link.io == Io::Input).then(|| {
            let count = if link.scalar { 1 } else { nelem };
            let mask = (EventMask::VALUE | EventMask::ALARM).bits();
            let events = ordered_events(link.ca_type, link.deliver.clone());
            let handed = searched.handed.clone();
            let callback = move |event| {
                let value = matches!(event, Ordered::Event(Ok(_)));
                events(event);
                if value {
                    handed.store(true, Ordering::Relaxed);
                }
            };
            chan.subscribe_ordered(link.ca_type.time_dbr(), count, mask, callback)
                .inspect_err(|e| tracing::error!("ca_add_array_event: {e}"))
                .ok()
        });
        settle.to(sub.flatten());
        // A filter can keep the first value back, so only what the context
        // holds now is waited for.
        if link.io == Io::Input && link.is_starting() {
            let _ = self.ctx.events().deliver();
        }
    }

    /// A get or put on a channel served here, made on this thread as
    /// `dbContext` makes it on its caller's.
    fn request(&self, link: &LinkChan, local: &Local, request: Request) {
        let (deliver, chan) = (&link.deliver, &local.chan);
        match request {
            Request::Put(value) => {
                if let Err(e) = chan.put(value) {
                    tracing::error!("recDynLinkTask pv={} CA Error {e}", link.pvname);
                }
            }
            Request::PutCallback(value) => {
                let issued = chan.put_callback(value, |done| self.complete_put(deliver, done));
                if let Err(e) = issued {
                    tracing::error!("recDynLinkTask pv={} CA Error {e}", link.pvname);
                    deliver(LinkEvent::PutDone(Err(e.to_string())));
                }
            }
            Request::GetCallback { count } => {
                // The search adds the monitor once the link is connected, as
                // the get is asked; read among its events, the read lands in
                // the order the record saw it.
                let ordered = local
                    .monitor
                    .wait()
                    .as_ref()
                    .is_some_and(|sub| chan.read_in_order(sub).is_ok());
                if !ordered {
                    let got = chan.get(link.ca_type.time_dbr(), count);
                    deliver_get(&**deliver, link.ca_type, got);
                }
            }
        }
    }

    /// The put callback's completion: here, when the record's processing
    /// has already ended, as `dbNotify`'s `callDone` runs it inside the put;
    /// else on the reactor once it does.
    fn complete_put(&self, deliver: &Tell, mut done: PutCompletion) {
        match done.as_mut().poll(&mut Context::from_waker(Waker::noop())) {
            Poll::Ready(result) => deliver(LinkEvent::PutDone(result)),
            Poll::Pending => {
                let deliver = deliver.clone();
                drop(
                    self.ctx
                        .spawn(async move { deliver(LinkEvent::PutDone(done.await)) }),
                );
            }
        }
    }

    /// Hand `cmd` to the network dispatcher, started by the first.
    fn forward(&self, link: &Arc<LinkChan>, cmd: Cmd) {
        let network = self.network.get_or_init(|| {
            let (tx, rx) = mpsc::unbounded_channel();
            drop(self.ctx.spawn(network(self.db.clone(), rx)));
            tx
        });
        let _ = network.send((link.clone(), cmd));
    }
}

/// The owners' commands on network channels, issued one at a time in the
/// order the owners made them, whatever the channel, as libca queues each
/// on its circuit when it is called. A search waits for the program's CA
/// client, and no request with it: a link makes none before it connects.
async fn network(db: AsyncDbHandle, mut rx: mpsc::UnboundedReceiver<(Arc<LinkChan>, Cmd)>) {
    let Some(mut client) = db.ca_client_changes() else {
        return;
    };
    let ctx = db.ca_client();
    let mut searches = Searches::default();
    loop {
        while !searches.0.is_empty() && !db.lacks_ca_client() {
            let link = searches.0.pop_front().and_then(|link| link.upgrade());
            if let Some(link) = link {
                Served::search(&ctx, &link).await;
            }
        }
        let next = tokio::select! {
            biased;
            Ok(()) = client.changed(), if !searches.0.is_empty() => continue,
            next = rx.recv() => next,
        };
        let Some((link, cmd)) = next else {
            return;
        };
        match cmd {
            Cmd::Search => searches.push(&link),
            Cmd::Request(request) => {
                let Some(Route::Network(served)) = link.route.get() else {
                    continue;
                };
                if let Some(served) = served.get() {
                    served.request(&link, request).await;
                }
            }
        }
    }
}

/// The links whose search waits, in the order they were added. One cleared
/// since is gone, and its search with it.
#[derive(Default)]
struct Searches(VecDeque<Weak<LinkChan>>);

impl Searches {
    fn push(&mut self, link: &Arc<LinkChan>) {
        if self.0.len() == self.0.capacity() {
            self.0.retain(|link| link.strong_count() > 0);
        }
        self.0.push_back(Arc::downgrade(link));
    }
}

impl Served {
    /// `ca_create_channel` on the program's CA client. A search that client
    /// does not make leaves the link unconnected.
    async fn search(ctx: &CaClientContext, link: &LinkChan) {
        let Some(Route::Network(served)) = link.route.get() else {
            return;
        };
        let _ = link.searched.set(Instant::now());
        let Some(channel) = ctx.create_network(&link.pvname).await else {
            return;
        };
        let (settle, settled) = tokio::sync::watch::channel(false);
        let (waiting, mut requests) = mpsc::unbounded_channel();
        let (asked, mut ask) = tokio::sync::watch::channel(0);
        let connects = Arc::new(Connects {
            channel,
            io: link.io,
            ca_type: link.ca_type,
            scalar: link.scalar,
            announced: link.announced,
            learned: link.learned.clone(),
            deliver: link.deliver.clone(),
            order: link.order.clone(),
            monitor: Mutex::default(),
            denied: AtomicBool::new(false),
            asked,
            settle,
            waiting,
        });
        let on = Arc::downgrade(&connects);
        let (silent, of) = (on.clone(), on.clone());
        let access = move |(read, _)| {
            if let Some(connects) = of.upgrade() {
                connects.access(read);
            }
        };
        let connection = move |state| {
            if let Some(connects) = on.upgrade() {
                connects.connection(state);
            }
        };
        let finishing = async move {
            while let Some(request) = requests.recv().await {
                request.await;
            }
        };
        let limit = silence_limit();
        let limiting = async move {
            while ask.changed().await.is_ok() {
                let mut waited = *ask.borrow_and_update();
                while let Ok(Ok(())) = timeout(limit, ask.changed()).await {
                    waited = *ask.borrow_and_update();
                }
                if let Some(connects) = silent.upgrade() {
                    connects.unanswered(waited, limit);
                }
            }
        };
        let finishing = async {
            tokio::join!(finishing, limiting);
        };
        // In place before a handler runs: the record asks it for the rights.
        let served = served.get_or_init(|| Served {
            handlers: Mutex::default(),
            _finishing: AbortOnDrop(ctx.spawn(finishing)),
            connects,
            settled,
        });
        let channel = &served.connects.channel;
        let handlers = channel
            .subscribe_access(Box::new(access))
            .and_then(|access| {
                let connection = channel.subscribe_connection(Box::new(connection))?;
                Ok(vec![access, connection])
            });
        match handlers {
            Ok(handlers) => *served.handlers.lock().unwrap() = handlers,
            Err(e) => tracing::error!("recDynLink: ca_create_channel {}: {e}", link.pvname),
        }
    }

    /// Issue one request; it is on its way when this returns. Past the
    /// channel's send backlog it waits there, and the requests behind it
    /// with it, as behind C's calling thread.
    async fn request(&self, link: &LinkChan, request: Request) {
        let (deliver, ca_type) = (&link.deliver, link.ca_type);
        let channel = &self.connects.channel;
        match request {
            Request::Put(value) => {
                let put = match channel.put(value, false).await {
                    Ok(Some(queued)) => queued.await,
                    put => put.map(drop),
                };
                if let Err(e) = put {
                    tracing::error!("recDynLinkTask pv={} CA Error {e}", link.pvname);
                }
            }
            Request::PutCallback(value) => {
                let answer = deliver.clone();
                let done = Box::new(move |put| answer(LinkEvent::PutDone(put)));
                if let Err(e) = channel.put_callback(value, done).await {
                    tracing::error!("recDynLinkTask pv={} CA Error {e}", link.pvname);
                    deliver(LinkEvent::PutDone(Err(e)));
                }
            }
            Request::GetCallback { count } => {
                // Read among the monitor's events once the connect that let
                // the record ask has added it; a sender gone is a link
                // cleared, whose get answers nothing.
                let mut settled = self.settled.clone();
                let _ = settled.wait_for(|settled| *settled).await;
                // Issued out of the monitor's lock, which the wait for the
                // send backlog would hold.
                let read = match &*self.connects.monitor.lock().unwrap() {
                    LinkMonitor::Added(monitor) => monitor.read(count),
                    LinkMonitor::None | LinkMonitor::Asked => None,
                };
                if let Some(read) = read {
                    return read.await;
                }
                let answer = deliver.clone();
                let done = Box::new(move |got| deliver_get(&*answer, ca_type, got));
                let sent = channel.get_callback(ca_type.time_dbr(), count, done);
                if let Err(e) = sent.await {
                    deliver_get(&**deliver, ca_type, Err(e))
                }
            }
        }
    }
}

type Making = Pin<Box<dyn Future<Output = ()> + Send>>;

/// How long a server may leave a connect's control get unanswered: until the
/// client would have given up a dead one, which stays quiet for
/// `EPICS_CA_CONN_TMO`, at least a second, and leaves an echo unanswered for
/// 5 s; and a second more, for the client's word to come first.
pub fn silence_limit() -> Duration {
    let set = EPICS_CA_CONN_TMO.get();
    let secs = set.and_then(|secs| epics_parse_double(&secs).ok());
    let quiet = secs.filter(|s| *s > 0.0 && s.is_finite()).unwrap_or(30.0);
    duration_from_secs(quiet.max(1.0) + 6.0)
}

/// What finishes a network link's connects, in the callbacks C finishes them
/// in. Those hold it weakly: it holds the channel that holds them.
struct Connects {
    channel: Arc<dyn ClientChannel>,
    io: Io,
    ca_type: CaType,
    scalar: bool,
    announced: bool,
    learned: Arc<UnlistedPriorityInheritanceMutex<Learned>>,
    deliver: Tell,
    order: Arc<InOrder>,
    monitor: Mutex<LinkMonitor>,
    /// The callback before this one left the channel without the right to
    /// read.
    denied: AtomicBool,
    /// The last control get, by its [`Learned::asks`].
    asked: tokio::sync::watch::Sender<u32>,
    settle: tokio::sync::watch::Sender<bool>,
    waiting: mpsc::UnboundedSender<Making>,
}

/// An input link's monitor, which lives through its channel's outages.
#[derive(Default)]
enum LinkMonitor {
    #[default]
    None,
    Asked,
    Added(OrderedSubscription),
}

impl Connects {
    /// Makes `request` in the callback that asks for it, so the circuit's
    /// requests stand in the order of its callbacks, as libca's do. One that
    /// has to wait goes on in the link's task.
    fn issue(&self, request: impl Future<Output = ()> + Send + 'static) {
        let mut request: Making = Box::pin(request);
        let made = request
            .as_mut()
            .poll(&mut Context::from_waker(Waker::noop()));
        if made.is_pending() {
            let _ = self.waiting.send(request);
        }
    }

    /// `connectCallback`, called where the monitor's events are, in its place
    /// among them.
    fn connection(self: &Arc<Self>, state: Connection) {
        let Connection::Connected(connect) = state else {
            return (self.deliver)(LinkEvent::Down);
        };
        let nelem = connect.element_count;
        self.denied.store(!connect.access.0, Ordering::Relaxed);
        (self.deliver)(LinkEvent::Up {
            nelem,
            access: connect.access,
        });
        let asks = self.learned.lock().asks;
        self.ask(asks, nelem);
    }

    /// The rights of the connected channel changed: a link the record has been
    /// told of is announced again. One that may be read again is announced by
    /// a control get, as at a connect, and its values count from then on.
    fn access(self: &Arc<Self>, read: bool) {
        let denied = self.denied.swap(!read, Ordering::Relaxed);
        let mut asked = None;
        self.order.tell(|learned| {
            if !read {
                learned.void_all();
            }
            if read && denied && learned.connected {
                asked = Some((learned.ask(), learned.nelem));
                return None;
            }
            learned.is_ready().then(|| learned.announce())
        });
        if let Some((asks, nelem)) = asked {
            self.ask(asks, nelem);
        }
    }

    /// Make control get `asks`.
    fn ask(self: &Arc<Self>, asks: u32, nelem: u32) {
        self.asked.send_replace(asks);
        let link = Arc::downgrade(self);
        let announce = move |got| {
            if let Some(link) = link.upgrade() {
                link.announce(nelem, got);
            }
        };
        let (channel, done) = (self.channel.clone(), Box::new(announce.clone()));
        self.issue(async move {
            if let Err(e) = channel.get_callback(DBR_CTRL_DOUBLE, 1, done).await {
                announce(Err(e));
            }
        });
    }

    /// `getCallback`. C's returns on a failed get and leaves the link in
    /// `stateGetting` for good; here the link connects with the metadata it
    /// has instead, unless the get failed with the connection.
    fn announce(self: &Arc<Self>, nelem: u32, got: Result<Snapshot, String>) {
        let meta = match got {
            Ok(snapshot) => Some(metadata_of(&snapshot)),
            Err(e) if e == CaError::Disconnected.to_string() => return,
            Err(e) => {
                tracing::warn!("recDynLink:getCallback: {e}");
                None
            }
        };
        let mut connects = false;
        self.order.tell(|learned| {
            connects = std::mem::take(&mut learned.connects);
            Some(learned.answered(meta))
        });
        if self.found(nelem, connects) {
            self.tell_again();
        }
    }

    /// The server is up and has left control get `asks` unanswered for
    /// `limit`: the link connects as after a failed one. An answer that comes
    /// yet announces it again, with its metadata.
    fn unanswered(self: &Arc<Self>, asks: u32, limit: Duration) {
        let (mut nelem, mut connects) = (0, false);
        let announced = self.order.tell(|learned| {
            if !learned.connected || !learned.asking || learned.asks != asks {
                return None;
            }
            nelem = learned.nelem;
            connects = std::mem::take(&mut learned.connects);
            Some(learned.answered(None))
        });
        if !announced {
            return;
        }
        tracing::warn!("recDynLink:getCallback: no answer in {limit:?}");
        if self.found(nelem, connects) {
            self.tell_known();
        }
    }

    /// What follows an announcement by a control get, the first since a connect
    /// if `connects`, but for the monitor's value: whether the record is to be
    /// told that again.
    fn found(self: &Arc<Self>, nelem: u32, connects: bool) -> bool {
        if self.io == Io::Output {
            self.settle.send_replace(true);
            return false;
        }
        let first = {
            let mut monitor = self.monitor.lock().unwrap();
            let first = matches!(*monitor, LinkMonitor::None);
            if first {
                *monitor = LinkMonitor::Asked;
            }
            first
        };
        if first {
            self.add_monitor(nelem);
        } else if !connects {
            self.bring(nelem);
        }
        !first && connects && self.announced
    }

    fn add_monitor(self: &Arc<Self>, nelem: u32) {
        let count = if self.scalar { 1 } else { nelem };
        let mask = (EventMask::VALUE | EventMask::ALARM).bits();
        let dbr_type = self.ca_type.time_dbr();
        let callback = Box::new(ordered_events(self.ca_type, self.deliver.clone()));
        let (channel, link) = (self.channel.clone(), Arc::downgrade(self));
        self.issue(async move {
            let added = channel.subscribe_ordered(dbr_type, count, mask, callback);
            let added = added.await;
            let Some(link) = link.upgrade() else { return };
            let monitor = match added {
                Ok(monitor) => LinkMonitor::Added(monitor),
                Err(e) => {
                    tracing::error!("ca_add_array_event: {e}");
                    LinkMonitor::None
                }
            };
            *link.monitor.lock().unwrap() = monitor;
            link.settle.send_replace(true);
        });
    }

    /// Get the value of a channel that may be read again, unless the monitor
    /// brings it: C's server sends one with the right, its gateway none.
    fn bring(self: &Arc<Self>, nelem: u32) {
        if self.learned.lock().counting().is_some() {
            return;
        }
        let link = Arc::downgrade(self);
        let done = Box::new(move |got| {
            if let (Some(link), Ok(snapshot)) = (link.upgrade(), got) {
                let value = LinkEvent::Monitor(values_of(link.ca_type, snapshot));
                link.order.tell(|learned| {
                    learned.counting().is_none().then(|| {
                        learned.learn(&value);
                        value
                    })
                });
            }
        });
        let count = if self.scalar { 1 } else { nelem };
        let (channel, dbr_type) = (self.channel.clone(), self.ca_type.time_dbr());
        self.issue(async move {
            // One never sent waits for the next right or connect.
            let _ = channel.get_callback(dbr_type, count, done).await;
        });
    }

    /// Tell the record the connection's first value behind the connect it is
    /// told of: the monitor, which the client restores with the channel, may
    /// have brought it before, and brings no other until it changes. C adds a
    /// monitor on every reconnect, whose first value is behind the connects of
    /// all channels that came back with this one, as this get's answer is.
    /// The value is the monitor's: the get can read one ahead of its events.
    fn tell_again(self: &Arc<Self>) {
        let link = Arc::downgrade(self);
        let done = Box::new(move |_| {
            if let Some(link) = link.upgrade() {
                link.tell_known();
            }
        });
        let (channel, dbr_type) = (self.channel.clone(), self.ca_type.time_dbr());
        self.issue(async move {
            // One never sent has no connection or no right to read, whose
            // return brings a value.
            let _ = channel.get_callback(dbr_type, 1, done).await;
        });
    }

    /// The value of [`Self::tell_again`], at once: for a server that answers no
    /// get.
    fn tell_known(&self) {
        self.order.tell(Learned::again);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::CaResult;
    use crate::runtime::sync::Notify;
    use crate::server::database::{
        AnswerCallback, CaClientService, ClientSubscription, Connect, GetSlot, InProcessEvents,
        IssuedGet, LinkRef, LinkSet, PvDatabase,
    };
    use crate::server::ioc_builder::IocBuilder;
    use crate::server::record::{FieldDesc, Record};
    use crate::server::scan::BuildHold;
    use crate::server::snapshot::DisplayInfo;
    use crate::types::RecordName;
    use std::collections::HashMap;
    use std::sync::atomic::AtomicUsize;
    use tokio::sync::watch;

    /// The connect every scripted channel here reports.
    const DOUBLE: Connect = Connect {
        native_type: DbFieldType::Double,
        element_count: 1,
        access: (true, true),
    };

    /// One circuit's send queue, which both links' channels share, and the
    /// requests it carried, in order.
    struct Circuit {
        backlogged: watch::Sender<bool>,
        waits: watch::Sender<usize>,
        sent: watch::Sender<Vec<&'static str>>,
    }

    impl Circuit {
        /// The wait a request makes for room on the circuit.
        async fn admit(&self) {
            if !*self.backlogged.borrow() {
                return;
            }
            self.waits.send_modify(|n| *n += 1);
            let _ = self
                .backlogged
                .subscribe()
                .wait_for(|backlogged| !backlogged)
                .await;
        }
    }

    struct Chan {
        circuit: Arc<Circuit>,
    }

    #[async_trait::async_trait]
    impl ClientChannel for Chan {
        fn native_type(&self) -> Option<DbFieldType> {
            Some(DbFieldType::Double)
        }

        fn element_count(&self) -> Option<u32> {
            Some(1)
        }

        fn access(&self) -> (bool, bool) {
            (true, true)
        }

        fn subscribe_connection(
            &self,
            handler: Box<dyn Fn(Connection) + Send + Sync>,
        ) -> Result<ClientSubscription, String> {
            handler(Connection::Connected(DOUBLE));
            Ok(ClientSubscription::new(()))
        }

        async fn issue_get<'s>(&self, _: u16, _: u32, slot: &'s mut GetSlot) -> IssuedGet<'s> {
            self.circuit.admit().await;
            self.circuit.sent.send_modify(|sent| sent.push("get"));
            let at = std::time::SystemTime::UNIX_EPOCH;
            slot.ready(Ok(Snapshot::new(EpicsValue::Double(0.0), 0, 0, at)))
        }

        async fn subscribe(
            &self,
            _: u16,
            _: u32,
            _: u16,
            _: Box<dyn Fn(CaResult<Snapshot>) + Send + Sync>,
        ) -> Result<ClientSubscription, String> {
            Ok(ClientSubscription::new(()))
        }

        async fn put(&self, _: EpicsValue, _: bool) -> Result<Option<PutCompletion>, String> {
            self.circuit.admit().await;
            self.circuit.sent.send_modify(|sent| sent.push("put"));
            Ok(None)
        }
    }

    /// The `ca` lset's network half: every name opens a channel on the
    /// circuit.
    struct Network(Arc<Circuit>);

    #[async_trait::async_trait]
    impl LinkSet for Network {
        fn is_connected(&self, _: LinkRef<'_>) -> bool {
            false
        }

        async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            None
        }

        fn ca_client_service(&self) -> Option<Arc<dyn CaClientService>> {
            Some(Arc::new(Network(self.0.clone())))
        }
    }

    #[async_trait::async_trait]
    impl CaClientService for Network {
        async fn create_channel(
            &self,
            _: &[u8],
            _: &InProcessEvents,
        ) -> Option<Arc<dyn ClientChannel>> {
            Some(Arc::new(Chan {
                circuit: self.0.clone(),
            }))
        }
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum Cb {
        Search,
        Get,
        Monitor,
    }

    static FIELDS: &[FieldDesc] = &[FieldDesc::new("VAL", DbFieldType::Double, false)];

    /// An input link and an output link, as sscan holds them.
    #[derive(Default)]
    struct InOut {
        links: [RecDynLink<Cb>; 2],
        handle: Option<AsyncDbHandle>,
    }

    impl Record for InOut {
        fn record_type(&self) -> &'static str {
            "in_out"
        }
        fn get_field(&self, name: &str) -> Option<EpicsValue> {
            (name == "VAL").then_some(EpicsValue::Double(0.0))
        }
        fn put_field(&mut self, name: &str, _value: EpicsValue) -> CaResult<()> {
            Err(CaError::FieldNotFound(name.into()))
        }
        fn declared_fields(&self) -> &'static [FieldDesc] {
            FIELDS
        }
        fn set_async_context(&mut self, _name: RecordName, db: AsyncDbHandle) {
            self.handle = Some(db);
        }
        fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
            Some(self)
        }
    }

    fn in_out(r: &mut dyn Record) -> &mut InOut {
        r.as_any_mut().unwrap().downcast_mut::<InOut>().unwrap()
    }

    fn with_t<R>(db: &PvDatabase, f: impl FnOnce(&mut InOut) -> R) -> R {
        let rec = db.get_record("T").unwrap();
        let mut inst = rec.write();
        f(in_out(&mut *inst.record))
    }

    async fn within<F: Future>(fut: F, what: &str) -> F::Output {
        crate::runtime::task::timeout(fact_budget::FACT_BUDGET, fut)
            .await
            .unwrap_or_else(|_| panic!("{what}"))
    }

    /// A get then a put the record makes while the circuit's send queue is
    /// over libca's bound wait in the dispatcher, as on C's calling thread:
    /// neither is sent until the queue drains, and then the get goes first.
    #[epics_macros_rs::epics_test]
    async fn a_get_then_a_put_keep_their_order_across_a_backlog_wait() {
        let circuit = Arc::new(Circuit {
            backlogged: watch::channel(false).0,
            waits: watch::channel(0).0,
            sent: watch::channel(Vec::new()).0,
        });
        let network = Network(circuit.clone());
        let (db, _) = IocBuilder::new()
            .register_record_type("in_out", || Box::new(InOut::default()))
            .register_link_type("ca", move |db| async move {
                db.register_link_set("ca", Arc::new(network)).await;
                Vec::new()
            })
            .db_string(r#"record(in_out, "T") {}"#, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        let (searched, mut searches) = watch::channel(0usize);
        let searched = Arc::new(searched);
        with_t(&db, |t| {
            let handle = t.handle.clone().unwrap();
            let links = [("NET:IN", Io::Input), ("NET:OUT", Io::Output)];
            for (li, (pv, io)) in links.into_iter().enumerate() {
                let spec = LinkSpec {
                    io,
                    ca_type: CaType::Double,
                    scalar: true,
                    search_callback: Some(Cb::Search),
                    monitor_callback: None,
                };
                let (on, searched) = (handle.clone(), searched.clone());
                let deliver: Deliver = Arc::new(move |generation, event| {
                    on.with_record("T", |r| {
                        if in_out(r).links[li].apply(generation, event) == Some(Cb::Search) {
                            searched.send_modify(|n| *n += 1);
                        }
                    })
                });
                let host = LinkHost {
                    handle: &handle,
                    record: b"T",
                };
                assert_eq!(t.links[li].add(host, pv, spec, deliver), 0);
            }
        });
        let _ = within(searches.wait_for(|n| *n == 2), "both links connect").await;

        // The connects' CTRL gets are behind the search callbacks.
        circuit.sent.send_replace(Vec::new());
        circuit.backlogged.send_replace(true);
        with_t(&db, |t| {
            let mut n_request = 1;
            assert_eq!(t.links[0].get_callback(&mut n_request, Cb::Get), 0);
            assert_eq!(t.links[1].put(1.0), 0);
        });
        let mut waits = circuit.waits.subscribe();
        let _ = within(waits.wait_for(|n| *n >= 1), "the dispatcher never waited").await;
        assert!(circuit.sent.borrow().is_empty(), "sent while backlogged");

        circuit.backlogged.send_replace(false);
        let mut sent = circuit.sent.subscribe();
        let _ = within(sent.wait_for(|sent| sent.len() == 2), "not both sent").await;
        assert_eq!(*circuit.sent.borrow(), ["get", "put"]);
    }

    type Handler = Box<dyn Fn(Connection) + Send + Sync>;
    type OnOrdered = Box<dyn Fn(Ordered) + Send + Sync>;
    type OnRights = Box<dyn Fn((bool, bool)) + Send + Sync>;

    /// A channel whose connection handler, monitor callback and get's answer
    /// the test calls, as the context's network thread calls them.
    struct Scripted {
        handler: watch::Sender<Option<Arc<Handler>>>,
        monitor: watch::Sender<Option<Arc<OnOrdered>>>,
        rights: Mutex<Option<OnRights>>,
        get: Mutex<Option<(u32, AnswerCallback<Snapshot>)>>,
        asked: Notify,
        /// Whether a connect's control get is answered; one asked while not
        /// waits in `ctrl`.
        answering: AtomicBool,
        ctrl: Mutex<Option<AnswerCallback<Snapshot>>>,
        /// Whether a monitor asked for is added; it waits while `None`.
        adding: Option<bool>,
        monitors: AtomicUsize,
        /// The link events whose turn has not come; `None` has each applied
        /// where it arrives.
        later: watch::Sender<Option<Vec<(u64, LinkEvent)>>>,
    }

    impl Scripted {
        /// Give each event kept back its turn: what it calls, and the value it
        /// brought.
        fn turns(&self, db: &PvDatabase) -> Vec<(Option<Cb>, Option<f64>)> {
            let events = self.later.send_replace(None).unwrap();
            let turn = |(generation, event): (u64, LinkEvent)| {
                let value = event.monitored();
                let called = with_t(db, |t| t.links[0].apply(generation, event));
                (called, value)
            };
            events.into_iter().map(turn).collect()
        }

        /// Answer each connect's control get from now on, and the one that
        /// waits.
        fn answer(&self) {
            self.answering.store(true, Ordering::Relaxed);
            let waits = self.ctrl.lock().unwrap().take();
            if let Some(done) = waits {
                done(Ok(read(0.0)));
            }
        }

        /// A server's restart, whose control get waits until
        /// [`Self::answer`].
        fn restart(&self, handler: &Handler) {
            self.answering.store(false, Ordering::Relaxed);
            handler(Connection::Disconnected);
            handler(Connection::Connected(DOUBLE));
            assert!(self.ctrl.lock().unwrap().is_some(), "asked at once");
        }

        async fn asked(&self) -> AnswerCallback<Snapshot> {
            self.asked_for().await.1
        }

        /// The elements a get asks for, and what answers it.
        async fn asked_for(&self) -> (u32, AnswerCallback<Snapshot>) {
            within(self.asked.notified(), "no get asked").await;
            self.get.lock().unwrap().take().unwrap()
        }

        fn change_rights(&self, read: bool, write: bool) {
            let rights = self.rights.lock().unwrap();
            rights.as_ref().expect("told of the rights")((read, write));
        }
    }

    #[async_trait::async_trait]
    impl ClientChannel for Scripted {
        fn native_type(&self) -> Option<DbFieldType> {
            Some(DbFieldType::Double)
        }

        fn element_count(&self) -> Option<u32> {
            Some(1)
        }

        fn access(&self) -> (bool, bool) {
            (true, true)
        }

        fn subscribe_connection(&self, handler: Handler) -> Result<ClientSubscription, String> {
            self.handler.send_replace(Some(Arc::new(handler)));
            Ok(ClientSubscription::new(()))
        }

        fn subscribe_access(&self, handler: OnRights) -> Result<ClientSubscription, String> {
            *self.rights.lock().unwrap() = Some(handler);
            Ok(ClientSubscription::new(()))
        }

        async fn issue_get<'s>(&self, _: u16, _: u32, slot: &'s mut GetSlot) -> IssuedGet<'s> {
            slot.ready(Ok(read(0.0)))
        }

        async fn get_callback(
            &self,
            dbr_type: u16,
            count: u32,
            done: AnswerCallback<Snapshot>,
        ) -> Result<(), String> {
            if dbr_type == DBR_CTRL_DOUBLE {
                if self.answering.load(Ordering::Relaxed) {
                    done(Ok(read(0.0)));
                } else {
                    *self.ctrl.lock().unwrap() = Some(done);
                }
                return Ok(());
            }
            *self.get.lock().unwrap() = Some((count, done));
            self.asked.notify_one();
            Ok(())
        }

        async fn subscribe(
            &self,
            _: u16,
            _: u32,
            _: u16,
            _: Box<dyn Fn(CaResult<Snapshot>) + Send + Sync>,
        ) -> Result<ClientSubscription, String> {
            Ok(ClientSubscription::new(()))
        }

        async fn subscribe_ordered(
            &self,
            _: u16,
            _: u32,
            _: u16,
            callback: OnOrdered,
        ) -> Result<OrderedSubscription, String> {
            self.monitors.fetch_add(1, Ordering::Relaxed);
            self.monitor.send_replace(Some(Arc::new(callback)));
            match self.adding {
                Some(true) => {}
                Some(false) => return Err("refused".into()),
                None => std::future::pending().await,
            }
            Ok(OrderedSubscription::new(ClientSubscription::new(()), None))
        }

        async fn put(&self, _: EpicsValue, _: bool) -> Result<Option<PutCompletion>, String> {
            Ok(None)
        }
    }

    type ScriptedLink = (
        Arc<PvDatabase>,
        Arc<Scripted>,
        Arc<Handler>,
        Arc<OnOrdered>,
        watch::Receiver<Vec<Cb>>,
    );

    struct ScriptedNet(Arc<Scripted>);

    #[async_trait::async_trait]
    impl LinkSet for ScriptedNet {
        fn is_connected(&self, _: LinkRef<'_>) -> bool {
            false
        }

        async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            None
        }

        fn ca_client_service(&self) -> Option<Arc<dyn CaClientService>> {
            Some(Arc::new(ScriptedNet(self.0.clone())))
        }
    }

    #[async_trait::async_trait]
    impl CaClientService for ScriptedNet {
        async fn create_channel(
            &self,
            _: &[u8],
            _: &InProcessEvents,
        ) -> Option<Arc<dyn ClientChannel>> {
            Some(self.0.clone())
        }
    }

    /// Record `T` with input link 0 added on a [`Scripted`] channel,
    /// connected once with its monitor added; the callbacks the link
    /// answers, from then on.
    async fn scripted_link() -> ScriptedLink {
        link_with_monitor(Some(true), Some(Cb::Search), 1).await
    }

    /// A [`scripted_link`] whose monitor is added as `adding` says, an array
    /// link for more than one of `elements`.
    async fn link_with_monitor(
        adding: Option<bool>,
        search_callback: Option<Cb>,
        elements: u32,
    ) -> ScriptedLink {
        let chan = Arc::new(Scripted {
            handler: watch::channel(None).0,
            monitor: watch::channel(None).0,
            rights: Mutex::default(),
            get: Mutex::default(),
            asked: Notify::new(),
            answering: AtomicBool::new(true),
            ctrl: Mutex::default(),
            adding,
            monitors: AtomicUsize::new(0),
            later: watch::channel(None).0,
        });
        let network = ScriptedNet(chan.clone());
        let (db, _) = IocBuilder::new()
            .register_record_type("in_out", || Box::new(InOut::default()))
            .register_link_type("ca", move |db| async move {
                db.register_link_set("ca", Arc::new(network)).await;
                Vec::new()
            })
            .db_string(r#"record(in_out, "T") {}"#, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        let (calls, called) = watch::channel(Vec::new());
        let calls = Arc::new(calls);
        with_t(&db, |t| {
            let handle = t.handle.clone().unwrap();
            let spec = LinkSpec {
                io: Io::Input,
                ca_type: CaType::Double,
                scalar: elements == 1,
                search_callback,
                monitor_callback: Some(Cb::Monitor),
            };
            let on = handle.clone();
            let to = chan.clone();
            let deliver: Deliver = Arc::new(move |generation, event| {
                let mut event = Some(event);
                to.later.send_if_modified(|later| {
                    let kept = later
                        .as_mut()
                        .map(|l| l.push((generation, event.take().unwrap())));
                    kept.is_some()
                });
                let Some(event) = event else { return };
                on.with_record("T", |r| {
                    if let Some(cb) = in_out(r).links[0].apply(generation, event) {
                        calls.send_modify(|calls| calls.push(cb));
                    }
                })
            });
            let host = LinkHost {
                handle: &handle,
                record: b"T",
            };
            assert_eq!(t.links[0].add(host, "NET:IN", spec, deliver), 0);
        });
        let mut handler = chan.handler.subscribe();
        let handler = within(handler.wait_for(Option::is_some), "no connection handler")
            .await
            .unwrap()
            .clone()
            .unwrap();
        handler(Connection::Connected(Connect {
            element_count: elements,
            ..DOUBLE
        }));
        let mut monitor = chan.monitor.subscribe();
        let monitor = within(monitor.wait_for(Option::is_some), "no monitor")
            .await
            .unwrap()
            .clone()
            .unwrap();
        (db, chan, handler, monitor, called)
    }

    /// What finishes the connects of a [`scripted_link`], once the dispatcher
    /// has put it there: behind the handler the test has already.
    async fn connects(db: &PvDatabase) -> Arc<Connects> {
        let link = chan(db, 0);
        let served = async {
            loop {
                if let Some(Route::Network(served)) = link.route.get()
                    && let Some(served) = served.get()
                {
                    return served.connects.clone();
                }
                crate::runtime::task::yield_now().await;
            }
        };
        within(served, "not a network link").await
    }

    fn read(v: f64) -> Snapshot {
        let at = std::time::SystemTime::UNIX_EPOCH;
        Snapshot::new(EpicsValue::Double(v), 0, 0, at)
    }

    fn value(v: f64) -> Ordered {
        Ordered::Event(Ok(read(v)))
    }

    /// A disconnect reaches the record before an event the channel calls
    /// after it: `connectCallback` runs where the monitor's events do.
    #[epics_macros_rs::epics_test]
    async fn a_disconnect_reaches_the_record_before_the_events_after_it() {
        let (_db, _chan, handler, monitor, called) = scripted_link().await;
        let before = called.borrow().len();

        handler(Connection::Disconnected);
        monitor(value(2.0));
        assert_eq!(called.borrow()[before..], [Cb::Search, Cb::Monitor]);
    }

    /// A get the monitor does not read among its events is answered where
    /// the channel calls its answer: the event before it is not left over it.
    #[epics_macros_rs::epics_test]
    async fn a_gets_answer_reaches_the_record_behind_the_events_before_it() {
        let (db, chan, _handler, monitor, called) = scripted_link().await;
        let before = called.borrow().len();
        assert_eq!(with_t(&db, |t| t.links[0].get_callback(&mut 1, Cb::Get)), 0);
        let answer = chan.asked().await;

        monitor(value(2.0));
        answer(Ok(read(3.0)));
        assert_eq!(called.borrow()[before..], [Cb::Monitor, Cb::Get]);
        let holds = with_t(&db, |t| t.links[0].get(1).map(<[f64]>::to_vec));
        assert_eq!(holds, Some(vec![3.0]));
    }

    /// The value a reconnected link holds is the remote's, not zero: the
    /// monitor's first value after a reconnect lands before the connect's
    /// control get, which sizes the buffer and leaves it.
    #[epics_macros_rs::epics_test]
    async fn a_reconnect_keeps_the_value_its_monitor_delivered() {
        let (db, chan, handler, monitor, called) = scripted_link().await;
        monitor(value(12.3));
        assert_eq!(
            with_t(&db, |t| t.links[0].get(1).map(<[f64]>::to_vec)),
            Some(vec![12.3])
        );

        chan.restart(&handler);
        monitor(value(12.3));
        let searched = called.borrow().len();
        chan.answer();
        assert_eq!(called.borrow()[searched..], [Cb::Search]);
        assert_eq!(
            with_t(&db, |t| t.links[0].get(1).map(<[f64]>::to_vec)),
            Some(vec![12.3])
        );
    }

    /// After a reconnect a link still lends the value of the connection
    /// before, which counts for none: nor does the answer to the control get,
    /// or its refusal, bring one. The monitor does, ahead of that answer too,
    /// and a get.
    #[epics_macros_rs::epics_test]
    async fn a_value_counts_on_the_connection_that_brought_it() {
        let (db, chan, handler, monitor, _called) = scripted_link().await;
        let counts = || with_t(&db, |t| (t.links[0].is_valued(), t.links[0].current()));
        assert_eq!(counts(), (false, None));
        monitor(value(5.0));
        assert_eq!(counts(), (true, Some(5.0)));

        chan.restart(&handler);
        chan.answer();
        assert_eq!(counts(), (false, None));
        assert_eq!(holds(&db), Some(5.0));
        monitor(value(7.0));
        assert_eq!(counts(), (true, Some(7.0)));

        chan.restart(&handler);
        let refused = chan.ctrl.lock().unwrap().take().unwrap();
        refused(Err("refused".into()));
        assert_eq!(counts(), (false, None));

        chan.restart(&handler);
        monitor(value(9.0));
        assert_eq!(counts(), (true, None), "not ready");
        chan.answer();
        assert_eq!(counts(), (true, Some(9.0)));

        chan.restart(&handler);
        chan.answer();
        chan.asked().await(Err("ECA_GETFAIL".into()));
        assert_eq!(with_t(&db, |t| t.links[0].get_callback(&mut 1, Cb::Get)), 0);
        let answer = chan.asked().await;
        assert_eq!(counts(), (false, None));
        answer(Ok(read(3.0)));
        assert_eq!(counts(), (true, None), "the monitor brought none");
    }

    /// A value from before the right to read went away counts as little, and one
    /// stays good while only the right to write changes. The monitor brings the
    /// next, or the answer to a get if it brings none.
    #[epics_macros_rs::epics_test]
    async fn a_value_counts_on_the_right_to_read_that_brought_it() {
        let (db, chan, _handler, monitor, _called) = scripted_link().await;
        let counts = || with_t(&db, |t| (t.links[0].is_valued(), t.links[0].current()));
        let changed = |read, write| chan.change_rights(read, write);
        monitor(value(5.0));
        chan.later.send_replace(Some(Vec::new()));
        changed(true, false);
        changed(true, true);
        chan.turns(&db);
        assert_eq!(counts(), (true, Some(5.0)));

        chan.later.send_replace(Some(Vec::new()));
        monitor(value(6.0));
        changed(false, true);
        assert_eq!(chan.turns(&db).len(), 2);
        assert_eq!(counts(), (false, None));
        changed(true, true);
        assert_eq!(counts(), (false, None));
        let answer = chan.asked().await;
        monitor(value(7.0));
        assert_eq!(counts(), (true, Some(7.0)));
        answer(Ok(read(3.0)));
        assert_eq!(counts(), (true, Some(7.0)));

        changed(false, true);
        changed(true, true);
        chan.asked().await(Err("refused".into()));
        assert_eq!(counts(), (false, None));
        changed(false, true);
        changed(true, true);
        chan.asked().await(Ok(read(8.0)));
        assert_eq!(counts(), (true, Some(8.0)));
    }

    /// A connection or a right to read lost while the record asks voids the
    /// value it was told of. The next, brought in that moment too, counts once
    /// the record is told of it.
    #[epics_macros_rs::epics_test]
    async fn a_loss_while_the_record_asks_voids_the_value_it_was_told() {
        let (db, chan, handler, monitor, _called) = scripted_link().await;
        let valued = |between: &dyn Fn()| with_t(&db, |t| t.links[0].valued(between));
        let denied = || {
            chan.change_rights(false, true);
            chan.change_rights(true, true);
        };
        let reconnected = || {
            chan.restart(&handler);
            chan.answer();
        };
        for (lose, how) in [(&denied as &dyn Fn(), "right"), (&reconnected, "connect")] {
            for brings in [false, true] {
                monitor(value(5.0));
                assert!(valued(&|| ()), "{how}");
                chan.later.send_replace(Some(Vec::new()));
                let lost = || {
                    lose();
                    if brings {
                        monitor(value(7.0));
                    }
                };
                assert!(!valued(&lost), "{how}: lost between the two reads");
                assert!(!valued(&|| ()), "{how}: lost before them");
                chan.turns(&db);
                assert_eq!(valued(&|| ()), brings, "{how}: told");
            }
        }
    }

    #[epics_macros_rs::epics_test]
    async fn an_array_is_asked_for_whole_with_the_right_to_read_it() {
        let (_db, chan, _handler, _monitor, _called) =
            link_with_monitor(Some(true), Some(Cb::Search), 3).await;
        chan.change_rights(false, true);
        chan.change_rights(true, true);
        assert_eq!(chan.asked_for().await.0, 3);
    }

    /// A link is announced when the record's own events have come to the
    /// answer of the channel's last connect, not of an earlier one.
    #[epics_macros_rs::epics_test]
    async fn a_link_is_announced_by_its_last_connects_answer() {
        let (db, chan, handler, _monitor, _called) = scripted_link().await;
        let announced = || with_t(&db, |t| t.links[0].is_announced());
        assert!(announced());

        chan.later.send_replace(Some(Vec::new()));
        for _ in 0..2 {
            chan.restart(&handler);
            chan.answer();
        }
        let events = chan.later.send_replace(None).unwrap();
        assert_eq!(with_t(&db, |t| t.links[0].connection_status()), 0);
        let turn = |(generation, event)| {
            with_t(&db, |t| t.links[0].apply(generation, event));
            announced()
        };
        let turns: Vec<_> = events.into_iter().map(turn).collect();
        assert_eq!(turns, [false, false, false, false, false, true]);

        handler(Connection::Disconnected);
        assert!(!announced());
    }

    /// A connect whose control get fails or is given up is announced with the
    /// metadata the link has; an answer that comes later is taken.
    #[epics_macros_rs::epics_test]
    async fn a_connect_with_no_answer_keeps_the_links_metadata() {
        let (db, chan, handler, _monitor, called) = scripted_link().await;
        let link = || with_t(&db, |t| (t.links[0].is_announced(), t.links[0].units(8)));
        let connects = connects(&db).await;
        let give_up = |connect| connects.unanswered(connect, Duration::ZERO);
        let units = |units: &str| Some(units.to_string());
        for (connect, before, now) in [(2, "", "mm"), (3, "mm", "deg")] {
            let calls = called.borrow().len();
            chan.restart(&handler);
            give_up(connect - 1);
            assert_eq!(link(), (false, None));
            give_up(connect);
            assert_eq!(called.borrow().len(), calls + 2);
            assert_eq!(link(), (true, units(before)));

            let late = chan.ctrl.lock().unwrap().take().unwrap();
            let mut answer = read(0.0);
            answer.display = Some(DisplayInfo {
                units: now.into(),
                ..Default::default()
            });
            late(Ok(answer));
            give_up(connect);
            assert_eq!(called.borrow().len(), calls + 3);
            assert_eq!(link(), (true, units(now)));
        }
        chan.restart(&handler);
        let refused = chan.ctrl.lock().unwrap().take().unwrap();
        refused(Err("refused".into()));
        assert_eq!(link(), (true, units("deg")));
    }

    /// The first value of each connection is told behind its connect, though
    /// the monitor brought it before and brings no other: the last one at the
    /// answer of a get sent then, whatever it says.
    #[epics_macros_rs::epics_test]
    async fn a_reconnects_value_is_told_behind_its_connect() {
        let (db, chan, handler, monitor, _called) = scripted_link().await;
        monitor(value(1.0));
        type Values = &'static [f64];
        let rounds: [(Values, Values); 4] =
            [(&[1.0], &[]), (&[1.0], &[2.0]), (&[], &[]), (&[], &[3.0])];
        for (ahead, behind) in rounds {
            chan.later.send_replace(Some(Vec::new()));
            chan.restart(&handler);
            ahead.iter().for_each(|&v| monitor(value(v)));
            chan.answer();
            let (_, fence) = chan.get.lock().unwrap().take().expect("asked at once");
            behind.iter().for_each(|&v| monitor(value(v)));
            fence(if behind.is_empty() {
                Err("ECA_GETFAIL".into())
            } else {
                Ok(read(7.0))
            });

            let search = (Some(Cb::Search), None);
            let told = |values: Values| values.iter().map(|&v| (Some(Cb::Monitor), Some(v)));
            let again = told(ahead).chain(told(behind)).last();
            let calls: Vec<_> = [search, (None, None)]
                .into_iter()
                .chain(told(ahead))
                .chain([search])
                .chain(told(behind))
                .chain(again)
                .collect();
            assert_eq!(chan.turns(&db), calls);
        }
        assert_eq!(holds(&db), Some(3.0));
    }

    /// A server that answers no get has the value its monitor brought ahead of
    /// the connect told behind it, with no get for it.
    #[epics_macros_rs::epics_test]
    async fn a_silent_servers_value_is_told_behind_its_connect() {
        let (db, chan, handler, monitor, _called) = scripted_link().await;
        let (search, told) = ((Some(Cb::Search), None), (Some(Cb::Monitor), Some(1.0)));
        let connects = connects(&db).await;
        for (connect, ahead) in [(2, true), (3, false)] {
            chan.later.send_replace(Some(Vec::new()));
            chan.restart(&handler);
            if ahead {
                monitor(value(1.0));
            }
            connects.unanswered(connect, Duration::ZERO);
            assert!(chan.get.lock().unwrap().is_none());

            let value = ahead.then_some(told);
            let calls: Vec<_> = [search, (None, None)]
                .into_iter()
                .chain(value)
                .chain([search])
                .chain(value)
                .collect();
            assert_eq!(chan.turns(&db), calls);
        }
    }

    /// A connect right behind the announcement of the one before has its own
    /// first value told behind it.
    #[epics_macros_rs::epics_test]
    async fn a_connect_learned_during_an_announcement_is_the_next_ones() {
        let (db, chan, handler, monitor, _called) = scripted_link().await;
        let connects = connects(&db).await;
        chan.later.send_replace(Some(Vec::new()));
        chan.restart(&handler);
        let learned = |is: fn(&Learned) -> bool| {
            let started = Instant::now();
            while !is(&connects.learned.lock()) {
                assert!(started.elapsed() < fact_budget::FACT_BUDGET, "not learned");
                std::thread::yield_now();
            }
        };
        std::thread::scope(|circuit| {
            let telling = chan.later.borrow();
            circuit.spawn(|| connects.unanswered(2, Duration::ZERO));
            learned(|l| !l.asking);
            circuit.spawn(|| handler(Connection::Disconnected));
            learned(|l| !l.connected);
            circuit.spawn(|| handler(Connection::Connected(DOUBLE)));
            learned(|l| l.connected);
            drop(telling);
        });
        chan.later.send_replace(Some(Vec::new()));
        monitor(value(1.0));
        chan.answer();
        let (_, fence) = chan.get.lock().unwrap().take().expect("asked at once");
        fence(Ok(read(1.0)));
        let (search, told) = ((Some(Cb::Search), None), (Some(Cb::Monitor), Some(1.0)));
        assert_eq!(chan.turns(&db), [told, search, told]);
    }

    /// Metadata with a limit that is no number is what it was.
    #[test]
    fn metadata_is_compared_by_what_its_limits_are() {
        let of = |control_high| Metadata {
            control_high,
            ..Metadata::default()
        };
        assert_eq!(of(f64::NAN), of(f64::NAN));
        assert_ne!(of(f64::NAN), of(0.0));
        assert_ne!(of(1.0), of(0.0));
    }

    /// A value told again for want of an answer counts as little on the next
    /// connection as one told once.
    #[epics_macros_rs::epics_test]
    async fn a_value_told_again_counts_on_its_own_connection() {
        let (db, chan, handler, monitor, _called) = scripted_link().await;
        let connects = connects(&db).await;
        let valued = || with_t(&db, |t| t.links[0].is_valued());
        chan.restart(&handler);
        monitor(value(1.0));
        connects.unanswered(2, Duration::ZERO);
        assert!(valued());
        chan.restart(&handler);
        assert!(!valued());
    }

    /// What the circuit brings while a value is told again is learned at once
    /// and told behind it.
    #[test]
    fn a_value_told_again_is_told_ahead_of_what_the_link_learns_meanwhile() {
        let up = || LinkEvent::Up {
            nelem: 1,
            access: (true, true),
        };
        let first = |v| {
            LinkEvent::Monitor(Values {
                values: vec![v],
                status: 0,
                severity: 0,
            })
        };
        let told = Arc::new(Mutex::new(Vec::new()));
        let meanwhile = Arc::new(Mutex::new(None::<std::thread::JoinHandle<()>>));
        let again = Arc::new(AtomicBool::new(false));
        let order = Arc::new_cyclic(|order: &Weak<InOrder>| {
            let (order, told) = (order.clone(), told.clone());
            let (again, meanwhile) = (again.clone(), meanwhile.clone());
            InOrder {
                turn: UnlistedPriorityInheritanceMutex::new(()),
                learned: Arc::new(UnlistedPriorityInheritanceMutex::new(Learned::new(true))),
                tell: Arc::new(move |event| {
                    if again.swap(false, Ordering::Relaxed) {
                        let order = order.upgrade().unwrap();
                        let circuit = order.clone();
                        *meanwhile.lock().unwrap() = Some(std::thread::spawn(move || {
                            for event in [LinkEvent::Down, up(), first(2.0)] {
                                circuit.deliver(event);
                            }
                        }));
                        let started = Instant::now();
                        while order.learned.lock().connected {
                            let waits = started.elapsed() < fact_budget::FACT_BUDGET;
                            assert!(waits, "the loss waits for the record");
                            std::thread::yield_now();
                        }
                        // absence-window: nothing the link learns now is told ahead
                        std::thread::sleep(Duration::from_millis(100));
                    }
                    told.lock().unwrap().push(match event {
                        LinkEvent::Monitor(values) => format!("{}", values.values[0]),
                        event => format!("{event:?}").chars().take(2).collect(),
                    });
                }),
            }
        });
        order.deliver(up());
        order.tell(|learned| Some(learned.answered(None)));
        order.deliver(first(1.0));
        again.store(true, Ordering::Relaxed);
        assert!(order.tell(Learned::again));
        meanwhile.lock().unwrap().take().unwrap().join().unwrap();
        assert_eq!(
            *told.lock().unwrap(),
            ["Up", "Ct", "1", "1", "Do", "Up", "2"]
        );

        order.deliver(LinkEvent::Down);
        assert!(!order.tell(Learned::again));
    }

    /// Events that wait while the record is told another are told in the order
    /// they were learned.
    #[test]
    fn events_that_wait_for_the_record_are_told_in_the_order_learned() {
        let told = Arc::new(Mutex::new(Vec::new()));
        let record = told.clone();
        let order = InOrder {
            turn: UnlistedPriorityInheritanceMutex::new(()),
            learned: Arc::new(UnlistedPriorityInheritanceMutex::new(Learned::new(true))),
            tell: Arc::new(move |event| {
                if let LinkEvent::Monitor(told) = event {
                    record.lock().unwrap().push(told.values[0]);
                }
            }),
        };
        std::thread::scope(|circuits| {
            let telling = order.turn.lock();
            for (waiting, v) in [1.0, 2.0, 3.0].into_iter().enumerate() {
                let order = &order;
                circuits.spawn(move || {
                    order.deliver(LinkEvent::Monitor(Values {
                        values: vec![v],
                        status: 0,
                        severity: 0,
                    }))
                });
                let started = Instant::now();
                while order.learned.lock().untold.len() == waiting {
                    let waits = started.elapsed() < fact_budget::FACT_BUDGET;
                    assert!(waits, "the event waits for the record");
                    std::thread::yield_now();
                }
            }
            drop(telling);
        });
        assert_eq!(*told.lock().unwrap(), [1.0, 2.0, 3.0]);
    }

    /// A value told again has the alarm it came with.
    #[epics_macros_rs::epics_test]
    async fn a_value_told_again_keeps_its_alarm() {
        let (_db, chan, handler, monitor, _called) = scripted_link().await;
        chan.later.send_replace(Some(Vec::new()));
        chan.restart(&handler);
        let mut alarmed = read(1.0);
        (alarmed.alarm.status, alarmed.alarm.severity) = (3, 2);
        monitor(Ordered::Event(Ok(alarmed)));
        chan.answer();
        let (_, fence) = chan.get.lock().unwrap().take().unwrap();
        fence(Ok(read(1.0)));
        let later = chan.later.borrow();
        let Some((_, LinkEvent::Monitor(again))) = later.as_ref().unwrap().last() else {
            panic!("told nothing again");
        };
        assert_eq!((again.status, again.severity), (3, 2));
    }

    /// A link with no search callback is told of no connect, and of each value
    /// once.
    #[epics_macros_rs::epics_test]
    async fn a_link_told_of_no_connect_hears_a_value_once() {
        let (db, chan, handler, monitor, _called) = link_with_monitor(Some(true), None, 1).await;
        for ahead in [true, false] {
            chan.later.send_replace(Some(Vec::new()));
            chan.restart(&handler);
            if ahead {
                monitor(value(1.0));
            }
            chan.answer();
            if !ahead {
                monitor(value(1.0));
            }
            let fence = chan.get.lock().unwrap().take();
            fence.into_iter().for_each(|(_, done)| done(Ok(read(1.0))));
            let mut calls = chan.turns(&db);
            calls.retain(|(called, _)| called.is_some());
            assert_eq!(calls, [(Some(Cb::Monitor), Some(1.0))]);
        }
    }

    /// Each change of rights is told, and a right to read that is back brings
    /// the one value the server sends with it.
    #[epics_macros_rs::epics_test]
    async fn a_right_that_is_back_tells_no_value_again() {
        let (db, chan, _handler, monitor, _called) = scripted_link().await;
        monitor(value(1.0));
        chan.later.send_replace(Some(Vec::new()));
        chan.change_rights(false, true);
        monitor(value(2.0));
        chan.change_rights(true, true);
        assert!(chan.get.lock().unwrap().is_none(), "asked for a value");
        let search = (Some(Cb::Search), None);
        let told = [search, (Some(Cb::Monitor), Some(2.0)), search];
        assert_eq!(chan.turns(&db), told);
    }

    /// A channel connected without the right to read asks for its metadata
    /// once it has it. A change told ahead of the connect asks for nothing.
    #[epics_macros_rs::epics_test]
    async fn a_right_to_read_asks_for_the_metadata() {
        const DENIED: Connect = Connect {
            access: (false, true),
            ..DOUBLE
        };
        let (_db, chan, handler, _monitor, _called) = scripted_link().await;
        let changed = |read| chan.change_rights(read, true);
        let asked = || chan.ctrl.lock().unwrap().take();
        chan.answering.store(false, Ordering::Relaxed);
        handler(Connection::Disconnected);
        changed(false);
        changed(true);
        assert!(asked().is_none(), "asked while down");
        handler(Connection::Connected(DENIED));
        asked().expect("asked at once")(Err("refused".into()));
        changed(true);
        assert!(asked().is_some(), "not asked with the right");
    }

    /// Rights that change ahead of a connect's metadata are told with it.
    #[epics_macros_rs::epics_test]
    async fn a_change_ahead_of_the_metadata_is_told_with_it() {
        let (_db, chan, handler, _monitor, called) = scripted_link().await;
        chan.restart(&handler);
        let before = called.borrow().len();
        chan.change_rights(true, false);
        assert_eq!(called.borrow().len(), before);
        chan.answer();
        assert_eq!(called.borrow()[before..], [Cb::Search]);
    }

    /// A reconnect asks for a monitor when the link has none and waits for
    /// none.
    #[epics_macros_rs::epics_test]
    async fn a_link_asks_for_one_monitor() {
        for (adding, asked) in [(None, 1), (Some(true), 1), (Some(false), 2)] {
            let (_db, chan, handler, _monitor, _called) =
                link_with_monitor(adding, Some(Cb::Search), 1).await;
            chan.restart(&handler);
            chan.answer();
            assert_eq!(chan.monitors.load(Ordering::Relaxed), asked);
        }
    }

    fn holds(db: &PvDatabase) -> Option<f64> {
        with_t(db, |t| t.links[0].get(1).map(|values| values[0]))
    }

    /// The record reads what its circuit delivered whatever callbacks are
    /// still to come, and each of those still brings its own value.
    #[epics_macros_rs::epics_test]
    async fn what_a_circuit_delivered_is_read_before_its_callbacks() {
        let (db, chan, handler, monitor, called) = scripted_link().await;
        let before = called.borrow().len();
        chan.later.send_replace(Some(Vec::new()));

        monitor(value(1.0));
        monitor(value(2.0));
        assert_eq!(holds(&db), Some(2.0));
        handler(Connection::Disconnected);
        assert_eq!(holds(&db), None, "the link is down");
        assert_ne!(with_t(&db, |t| t.links[0].connection_status()), 0);
        handler(Connection::Connected(DOUBLE));
        let mut later = chan.later.subscribe();
        let ctrl = later.wait_for(|later| {
            let is_ctrl = |(_, event): &(u64, LinkEvent)| matches!(event, LinkEvent::Ctrl(_));
            later.as_ref().unwrap().iter().any(is_ctrl)
        });
        drop(within(ctrl, "the reconnect's control get never answered").await);
        assert_eq!(with_t(&db, |t| t.links[0].connection_status()), 0);
        monitor(value(3.0));
        assert_eq!(holds(&db), Some(3.0));
        assert_eq!(called.borrow().len(), before, "a callback before its turn");

        let calls = chan.turns(&db).into_iter();
        let calls: Vec<_> = calls.filter_map(|(cb, v)| Some((cb?, v))).collect();
        assert_eq!(
            calls,
            [
                (Cb::Monitor, Some(1.0)),
                (Cb::Monitor, Some(2.0)),
                (Cb::Search, None),
                (Cb::Search, None),
                (Cb::Monitor, Some(3.0)),
            ]
        );
        assert_eq!(holds(&db), Some(3.0));
    }

    /// A connect's control get that ends behind the disconnect or with it
    /// announces no connection; the next connect's does.
    #[epics_macros_rs::epics_test]
    async fn a_get_behind_the_disconnect_announces_nothing() {
        let (db, chan, handler, _monitor, mut called) = scripted_link().await;
        for behind in [true, false] {
            chan.later.send_replace(Some(Vec::new()));
            chan.restart(&handler);
            if !behind {
                let ctrl = chan.ctrl.lock().unwrap().take().unwrap();
                ctrl(Err(CaError::Disconnected.to_string()));
            }
            handler(Connection::Disconnected);
            chan.answer();
            let turns = chan.turns(&db).into_iter();
            let calls: Vec<_> = turns.filter_map(|(called, _)| called).collect();
            assert_eq!(calls, [Cb::Search; 2]);
            assert_eq!(holds(&db), None);
        }

        let before = called.borrow().len();
        handler(Connection::Connected(DOUBLE));
        let searched = called.wait_for(|calls| calls.len() > before);
        let _ = within(searched, "the next connect was not announced").await;
        assert_eq!(called.borrow()[before..], [Cb::Search]);
    }

    /// A record not told of a disconnect gets the failure of what it asks for
    /// from its callback, as one that asked before the disconnect; one told
    /// is refused.
    #[epics_macros_rs::epics_test]
    async fn a_get_before_the_disconnect_is_announced_is_answered() {
        let (db, chan, handler, _monitor, called) = scripted_link().await;
        chan.later.send_replace(Some(Vec::new()));
        handler(Connection::Disconnected);
        let get = || with_t(&db, |t| t.links[0].get_callback(&mut 1, Cb::Get));
        assert_eq!(get(), 0);
        let answer = chan.asked().await;
        let before = called.borrow().len();
        assert_eq!(chan.turns(&db), [(Some(Cb::Search), None)]);
        answer(Err("disconnected".into()));
        assert_eq!(called.borrow()[before..], [Cb::Get]);
        assert_eq!(with_t(&db, |t| t.links[0].status), FATAL_ERROR);
        assert_eq!(get(), -1);
    }

    /// What the circuit of a cleared link delivers reaches neither the link
    /// added since nor its record.
    #[epics_macros_rs::epics_test]
    async fn a_cleared_links_values_stay_its_own() {
        let (db, chan, old_handler, old, _called) = scripted_link().await;
        chan.later.send_replace(Some(Vec::new()));
        old(value(1.0));
        chan.monitor.send_replace(None);
        with_t(&db, |t| {
            t.links[0].clear();
            assert_eq!(t.links[0].get(1), None);
            let handle = t.handle.clone().unwrap();
            let spec = LinkSpec {
                io: Io::Input,
                ca_type: CaType::Double,
                scalar: true,
                search_callback: Some(Cb::Search),
                monitor_callback: Some(Cb::Monitor),
            };
            let host = LinkHost {
                handle: &handle,
                record: b"T",
            };
            let deliver: Deliver = Arc::new(|_, _| {});
            assert_eq!(t.links[0].add(host, "NET:NEW", spec, deliver), 0);
        });
        let mut handler = chan.handler.subscribe();
        let is_new = |now: &Option<Arc<Handler>>| !Arc::ptr_eq(now.as_ref().unwrap(), &old_handler);
        let handler = within(handler.wait_for(is_new), "no connection handler").await;
        let handler = handler.unwrap().clone().unwrap();
        handler(Connection::Connected(DOUBLE));
        let mut monitor = chan.monitor.subscribe();
        let monitor = within(monitor.wait_for(Option::is_some), "no monitor").await;
        let monitor = monitor.unwrap().clone().unwrap();

        monitor(value(5.0));
        old(value(2.0));
        assert_eq!(holds(&db), Some(5.0));
        assert!(chan.turns(&db).iter().all(|(called, _)| called.is_none()));
        assert_eq!(holds(&db), Some(5.0));
    }

    /// A database in its iocBuild, with record `T`.
    async fn building() -> Arc<PvDatabase> {
        let (db, _) = IocBuilder::new()
            .register_record_type("in_out", || Box::new(InOut::default()))
            .db_string(r#"record(in_out, "T") {}"#, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        BuildHold::of(&db).ioc_built();
        db
    }

    fn add_input(db: &PvDatabase, li: usize, pv: &str) {
        with_t(db, |t| {
            let handle = t.handle.clone().unwrap();
            let spec = LinkSpec {
                io: Io::Input,
                ca_type: CaType::Double,
                scalar: true,
                search_callback: Some(Cb::Search),
                monitor_callback: None,
            };
            let host = LinkHost {
                handle: &handle,
                record: b"T",
            };
            assert_eq!(t.links[li].add(host, pv, spec, Arc::new(|_, _| {})), 0);
        });
    }

    fn queues(db: &PvDatabase) -> [Arc<CmdQueue>; 2] {
        let links = with_t(db, |t| t.handle.clone().unwrap())
            .rec_dyn_links()
            .unwrap();
        [links.inp.clone(), links.out.clone()]
    }

    fn waiting(queue: &CmdQueue) -> usize {
        queue.state.lock().entries.len()
    }

    /// A name put again and again while no command is served leaves the last
    /// search waiting, not one of each put.
    #[epics_macros_rs::epics_test]
    async fn a_search_that_still_waits_is_taken_back() {
        let db = building().await;
        for n in 0..1000 {
            add_input(&db, 0, &format!("GONE:{n}"));
        }
        let [inp, _] = queues(&db);
        assert_eq!(waiting(&inp), 1);
        with_t(&db, |t| t.links[0].clear());
        assert_eq!(waiting(&inp), 0);
    }

    /// Boundary `requests == depth`: a get or a put is refused, a search and
    /// a clear are not.
    #[epics_macros_rs::epics_test]
    async fn only_gets_and_puts_are_refused_by_a_full_queue() {
        let db = building().await;
        add_input(&db, 0, "GONE");
        let link = with_t(&db, |t| t.links[0].pvt.as_ref().unwrap().chan.clone());
        let queue = CmdQueue::new(InterruptGate::new(), 2);
        let search = || Entry::Cmd(link.clone(), Cmd::Search);
        let put = || {
            Entry::Cmd(
                link.clone(),
                Cmd::Request(Request::Put(EpicsValue::Double(0.0))),
            )
        };
        assert!([search(), put(), search(), put()].map(|e| queue.push(e)) == [true; 4]);
        assert!(!queue.push(put()));
        assert!(queue.push(search()) && queue.push(Entry::Clear(link.clone())));
        assert_eq!(waiting(&queue), 6);
    }

    /// Both threads end with their database although commands wait for a
    /// gate that never opens.
    #[epics_macros_rs::epics_test]
    async fn the_threads_end_while_commands_wait() {
        let db = building().await;
        add_input(&db, 0, "GONE");
        let ended = queues(&db).map(|queue| Arc::downgrade(&queue));
        drop(db);
        let gone = async {
            while ended.iter().any(|queue| queue.strong_count() > 0) {
                crate::runtime::task::yield_now().await;
            }
        };
        within(gone, "a thread outlived its database").await;
    }

    /// A CA client that finds no name, and keeps the ones it was asked for.
    #[derive(Clone, Default)]
    struct Asked(Arc<Mutex<Vec<String>>>);

    impl Asked {
        async fn install(&self, db: &PvDatabase) {
            db.register_link_set("ca", Arc::new(self.clone())).await;
        }
    }

    #[async_trait::async_trait]
    impl LinkSet for Asked {
        fn is_connected(&self, _: LinkRef<'_>) -> bool {
            false
        }

        async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            None
        }

        fn ca_client_service(&self) -> Option<Arc<dyn CaClientService>> {
            Some(Arc::new(self.clone()))
        }
    }

    #[async_trait::async_trait]
    impl CaClientService for Asked {
        async fn create_channel(
            &self,
            name: &[u8],
            _: &InProcessEvents,
        ) -> Option<Arc<dyn ClientChannel>> {
            let name = String::from_utf8(name.to_vec()).unwrap();
            self.0.lock().unwrap().push(name);
            None
        }
    }

    /// Record `T` of a database that has no CA client.
    async fn without_client() -> Arc<PvDatabase> {
        let (db, _) = IocBuilder::new()
            .register_record_type("in_out", || Box::new(InOut::default()))
            .db_string(r#"record(in_out, "T") {}"#, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        db
    }

    fn chan(db: &PvDatabase, li: usize) -> Arc<LinkChan> {
        with_t(db, |t| t.links[li].pvt.as_ref().unwrap().chan.clone())
    }

    /// Until `chan`'s search is with the network dispatcher and waits there.
    async fn waits(chan: &Arc<LinkChan>) {
        let waits = async {
            while Arc::weak_count(chan) == 0 {
                crate::runtime::task::yield_now().await;
            }
        };
        within(waits, "the search does not wait for a client").await;
    }

    async fn waits_no_more(chan: &Arc<LinkChan>) {
        let ends = async {
            while Arc::weak_count(chan) > 0 {
                crate::runtime::task::yield_now().await;
            }
        };
        within(ends, "the search still waits for a client").await;
    }

    /// A client installed after the links were added searches for the names
    /// they still have, in the order they were put.
    #[epics_macros_rs::epics_test]
    async fn searches_wait_for_the_client() {
        let db = without_client().await;
        for (li, pv) in [(0, "PUT:OVER"), (1, "NET:1"), (0, "NET:2")] {
            add_input(&db, li, pv);
            waits(&chan(&db, li)).await;
        }
        let client = Asked::default();
        client.install(&db).await;
        for li in [0, 1] {
            waits_no_more(&chan(&db, li)).await;
        }
        let asked = async |names| {
            while client.0.lock().unwrap().len() < names {
                crate::runtime::task::yield_now().await;
            }
        };
        within(asked(2), "no search of the links that waited").await;
        assert_eq!(*client.0.lock().unwrap(), ["NET:1", "NET:2"]);
        add_input(&db, 0, "NET:3");
        within(asked(3), "no search with the client there").await;
    }

    /// Without a client one search waits for each link, however often the
    /// link's name is put.
    #[epics_macros_rs::epics_test]
    async fn one_search_of_a_link_waits() {
        let db = building().await;
        let mut searches = Searches::default();
        for n in 0..1000 {
            for li in [0, 1] {
                add_input(&db, li, &format!("GONE:{n}"));
                searches.push(&chan(&db, li));
            }
            assert!(searches.0.len() <= 8, "{} wait", searches.0.len());
        }
        let left = searches.0.iter().filter_map(|link| link.upgrade());
        let left: Vec<_> = left.map(|link| link.pvname.clone()).collect();
        assert_eq!(left, ["GONE:999", "GONE:999"]);
    }

    /// Neither an isolated database nor one that ends keeps a search.
    #[epics_macros_rs::epics_test]
    async fn a_search_waits_for_no_client_that_cannot_come() {
        let db = without_client().await;
        add_input(&db, 0, "NET:A");
        let isolated = chan(&db, 0);
        waits(&isolated).await;
        db.ca_link_isolate();
        waits_no_more(&isolated).await;

        let db = without_client().await;
        add_input(&db, 0, "NET:A");
        let ended = chan(&db, 0);
        waits(&ended).await;
        drop(db);
        waits_no_more(&ended).await;
    }
}
