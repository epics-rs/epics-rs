//! The pv layer (`pv.h`, `pvCa.c`): what seq calls to reach a named pv.
//!
//! The system is the IOC's CA client context
//! ([`epics_base_rs::server::database::CaClientContext`]), libca with
//! `dbContext` installed: a name this IOC serves opens an in-process
//! channel, any other goes to the network client epics-ca-rs registered,
//! so a program reaches remote pvs as C's `seq_ca.c` does.
//!
//! C's `(pvEventFunc, void *arg)` pairs are closures here, one per request.
//!
//! A request is made on the caller's thread, which holds no lock a callback
//! takes. An in-process channel's runs to its end there, as `dbContext`
//! makes it: the channel is connected inside [`PvVar::create`], and a get's
//! callback runs before the call returns, as a put's may where the record's
//! processing ends there. A network channel's is on its circuit when
//! the call returns: past the circuit's send backlog the caller waits until
//! that circuit drains or is lost, and no other circuit's requests wait
//! with it (`ca_client_context.cpp:798-820`); `seqStop` ends no wait, as in
//! C, so an action that runs at the stop runs to its end. Its completion,
//! connection changes and monitor events come, in the order the circuit
//! delivered them, from the system context's `CAC-callback` thread, as C's
//! come from libca's receive thread; a request made there never waits
//! (`tcpiiu.cpp:1719`). An in-process channel's monitor events
//! come from the system's one queue, in post order, each after the
//! system's puts on its record running on their callers when it is taken,
//! on its `CAC-event` thread or at an [`EventGate`] point of a state set
//! that holds no record's lock.
//! No connection change or monitor event runs inside a call, so a caller
//! may hold seq's locks across [`PvVar::monitor_on`], as C's connection
//! handler holds `sp->lock` across `pvVarMonitorOn`.
//!
//! What libca refuses at once (disconnected, no access, too many elements)
//! is refused here at once, before anything is queued, and so is a request
//! whose circuit is lost while it waits. A get or put callback refused so
//! is never called, and its request returns [`PvStat::Disconn`] or
//! [`PvStat::Error`]; `statFromCA` makes those warning-class codes OK, and
//! C's seq then keeps the request pending for good. A request libca
//! accepted is completed exactly once: by the server, or with
//! `ECA_DISCONN` when its circuit is lost, ahead of the connection
//! handler's `false`.

use std::collections::HashMap;
use std::future::Future;
use std::sync::{Arc, LazyLock, OnceLock, Weak};
use std::task::{Context, Poll, Waker};

use epics_base_rs::error::eca::{
    CA_K_ERROR, CA_K_INFO, CA_K_SEVERE, CA_K_SUCCESS, CA_K_WARNING, ECA_BADCHID, ECA_BADCOUNT,
    ECA_CHANDESTROY, ECA_DISCONN, ECA_GETFAIL, ECA_NORDACCESS, ECA_NORMAL, ECA_NOWTACCESS,
    ECA_PUTFAIL, ECA_TIMEOUT, eca_message, eca_severity,
};
use epics_base_rs::error::{CaError, CaOp, CaResult};
use epics_base_rs::runtime::general_time::{EPICS_EPOCH_UNIX_SECS, get_current};
use epics_base_rs::runtime::log::{ErrlogSevEnum, errlog_sev_printf};
use epics_base_rs::runtime::sync::HandOverMutex;
use epics_base_rs::runtime::task::TaskHandle;
use epics_base_rs::server::database::{
    CaClientContext, ClientChannel, Connection, InProcessChannel, InProcessEvents, PutCompletion,
    PvDatabase,
};
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{
    DBR_CHAR, DBR_DOUBLE, DBR_FLOAT, DBR_LONG, DBR_SHORT, DBR_STRING, DBR_TIME_CHAR,
    DBR_TIME_DOUBLE, DBR_TIME_FLOAT, DBR_TIME_LONG, DBR_TIME_SHORT, DBR_TIME_STRING, DbFieldType,
    EpicsValue,
};
use parking_lot::{Mutex, ReentrantMutex};

use crate::types::{PvSevr, PvStat, PvType};

/// `pvEventType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PvEventType {
    Get,
    Put,
    Monitor,
}

/// What a get, put or monitor callback receives (`pvEventFunc`'s
/// arguments past `arg`). `value` is `None` for a put, and for a get or
/// monitor that failed.
pub struct PvEvent<'a> {
    pub evt: PvEventType,
    pub ty: PvType,
    pub count: u32,
    pub value: Option<&'a Snapshot>,
    /// Of a get or put, how it ended: `Ok` answered, `Disconn` lost with
    /// its circuit, `Error` refused. Of a monitor, `statFromCA` of its CA
    /// status.
    pub status: PvStat,
    /// `sevrFromCA` of the request's CA status; the value's own alarm is in
    /// `value`.
    pub severity: PvSevr,
    /// `ca_message` of the request's CA status, which C also leaves in
    /// `pvVarGetMess`.
    pub message: Option<&'a str>,
}

/// `pvSystem`: one per IOC, shared by every program (`seq_cmd.c`
/// `createOrAttachPvSystem`).
#[derive(Clone)]
pub struct PvSystem {
    ctx: CaClientContext,
}

impl PvSystem {
    /// `pvSysCreate`.
    pub fn create(db: &PvDatabase) -> PvSystem {
        PvSystem {
            ctx: db.ca_client(),
        }
    }

    /// `pvSysAttach`: make the calling thread a client of this system. The
    /// context is not per thread here, so there is nothing to attach.
    pub fn attach(&self) -> PvStat {
        PvStat::Ok
    }

    /// `pvSysFlush`: send what the calling thread has queued. A request is
    /// on its circuit when its call returns, so nothing waits for a flush.
    pub fn flush(&self) -> PvStat {
        PvStat::Ok
    }

    /// The CA client context underneath.
    pub fn context(&self) -> &CaClientContext {
        &self.ctx
    }

    /// The in-process monitor events queued now, delivered on the calling
    /// thread, which holds no record's lock.
    pub fn deliver(&self) {
        // Only a program's own thread calls this, never inside a callback.
        let _ = self.ctx.events().deliver();
    }

    /// A new [`EventGate`] over this system's queue.
    pub fn gate(&self) -> Arc<EventGate> {
        Arc::new(EventGate {
            events: self.ctx.events().clone(),
        })
    }
}

/// The points where a state set's thread takes in the in-process monitor
/// events queued: its waits. Each event is otherwise delivered by the
/// context's `CAC-event` thread while state sets run, as C's
/// `seq_mon_handler` writes the shared buffer on `CAC-event`
/// (`seq_ca.c:180-303`); under `+s` a state set sees it at its own reads
/// of that buffer. What is queued when a state set waits has landed when
/// it goes on, as `CAC-event` delivers within microseconds; a get or a put
/// is no such point, so a put's own monitor lands after the code that
/// follows the put, as C's does. A state set that waits with a record's lock
/// held takes nothing in: the events land on `CAC-event`, those that need
/// that lock after it.
#[derive(Default)]
pub struct EventGate {
    events: InProcessEvents,
}

impl EventGate {
    /// `wait`, a block of a state set.
    pub fn block<R>(&self, _ss: usize, wait: impl FnOnce() -> R) -> R {
        let r = wait();
        // A state set's thread blocks here, never inside a callback.
        let _ = self.events.deliver();
        r
    }

    /// A wait of a state set that does not block.
    pub fn pass(&self, _ss: usize) {
        // A state set's thread passes here, never inside a callback.
        let _ = self.events.deliver();
    }
}

/// A libca status (`caerr.h`): one this layer produces, or the one an event
/// came with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Eca(u32);

impl Eca {
    const NORMAL: Eca = Eca(ECA_NORMAL);
    const GETFAIL: Eca = Eca(ECA_GETFAIL);
    const PUTFAIL: Eca = Eca(ECA_PUTFAIL);
    const BADCOUNT: Eca = Eca(ECA_BADCOUNT);
    const DISCONN: Eca = Eca(ECA_DISCONN);
    const NORDACCESS: Eca = Eca(ECA_NORDACCESS);
    const NOWTACCESS: Eca = Eca(ECA_NOWTACCESS);
    const BADCHID: Eca = Eca(ECA_BADCHID);
    const TIMEOUT: Eca = Eca(ECA_TIMEOUT);

    /// `ca_message`.
    fn text(self) -> &'static str {
        eca_message(self.0)
    }

    /// `ca_message` as the shared string `pvVarGetMess` hands out, so a
    /// value does not allocate one.
    fn message(self) -> Arc<str> {
        static NORMAL: LazyLock<Arc<str>> = LazyLock::new(|| Eca::NORMAL.text().into());
        if self == Eca::NORMAL {
            NORMAL.clone()
        } else {
            self.text().into()
        }
    }

    /// `sevrFromCA`.
    fn severity(self) -> PvSevr {
        match eca_severity(self.0) {
            CA_K_INFO | CA_K_SUCCESS => PvSevr::None,
            CA_K_WARNING => PvSevr::Minor,
            CA_K_ERROR => PvSevr::Major,
            CA_K_SEVERE => PvSevr::Invalid,
            _ => PvSevr::Error,
        }
    }

    /// `statFromCA`: a warning is still [`PvStat::Ok`].
    fn stat(self) -> PvStat {
        match self.severity() {
            PvSevr::None | PvSevr::Minor => PvStat::Ok,
            _ => PvStat::Error,
        }
    }

    /// How a request with a callback ended with this status. By
    /// [`Self::stat`] a refusal, a libca warning, is an answer.
    fn ended(self) -> PvStat {
        match self {
            Eca::NORMAL => PvStat::Ok,
            Eca::DISCONN => PvStat::Disconn,
            _ => PvStat::Error,
        }
    }

    /// The errlog severity `INVOKE` prints with, `sevrFromCA` again.
    fn errlog_severity(self) -> ErrlogSevEnum {
        match self.severity() {
            PvSevr::None => ErrlogSevEnum::Info,
            PvSevr::Minor => ErrlogSevEnum::Minor,
            PvSevr::Major => ErrlogSevEnum::Major,
            PvSevr::Invalid | PvSevr::Error => ErrlogSevEnum::Fatal,
        }
    }
}

/// `typeToCA`.
fn type_to_ca(ty: PvType) -> u16 {
    match ty {
        PvType::Char => DBR_CHAR,
        PvType::Short => DBR_SHORT,
        PvType::Long => DBR_LONG,
        PvType::Float => DBR_FLOAT,
        PvType::Double => DBR_DOUBLE,
        PvType::String => DBR_STRING,
        PvType::TimeChar => DBR_TIME_CHAR,
        PvType::TimeShort => DBR_TIME_SHORT,
        PvType::TimeLong => DBR_TIME_LONG,
        PvType::TimeFloat => DBR_TIME_FLOAT,
        PvType::TimeDouble => DBR_TIME_DOUBLE,
        PvType::TimeString => DBR_TIME_STRING,
        PvType::Error => unreachable!("pv_is_valid_type is asserted first"),
    }
}

/// `pv_size_n` (`pvType.h`) over `pv.c`'s `pv_sizes` and `pv_value_sizes`:
/// the bytes of a `ty` value of `count` elements, the first inside the
/// `dbr_time_*` struct.
pub fn pv_size_n(ty: PvType, count: u32) -> usize {
    let (size, value_size) = match ty {
        PvType::Char => (1, 1),
        PvType::Short => (2, 2),
        PvType::Long => (4, 4),
        PvType::Float => (4, 4),
        PvType::Double => (8, 8),
        PvType::String => (40, 40),
        PvType::TimeChar => (16, 1),
        PvType::TimeShort => (16, 2),
        PvType::TimeLong => (16, 4),
        PvType::TimeFloat => (16, 4),
        PvType::TimeDouble => (24, 8),
        PvType::TimeString => (52, 40),
        PvType::Error => unreachable!("pv_size_n asserts pv_is_valid_type"),
    };
    match count {
        0 => size,
        n => size + (n as usize - 1) * value_size,
    }
}

type Done = Box<dyn FnOnce(PvEvent<'_>) + Send>;
type MonitorFn = Arc<dyn Fn(PvEvent<'_>) + Send + Sync>;
/// A var's connection handler, called with the element count of the
/// connect it reports, `None` for a disconnect.
type ConnFn = Arc<dyn Fn(Option<u32>) + Send + Sync>;

/// One monitor-on: its `monid`, its request and its callback.
#[derive(Clone)]
struct Monitor {
    monid: u64,
    ty: PvType,
    count: u32,
    event: MonitorFn,
}

impl Monitor {
    /// `pvCaMonitorHandler` for one event, while this is still the
    /// channel's monitor. An event whose status is not `ECA_NORMAL` comes
    /// without a value.
    fn deliver(&self, shared: &Shared, event: CaResult<Snapshot>) {
        let (value, eca) = match &event {
            Ok(snapshot) => (Some(snapshot), Eca::NORMAL),
            Err(e) => match e.to_eca_status(CaOp::Read) {
                // The two `oldSubscription::exception` keeps from the callback.
                ECA_DISCONN | ECA_CHANDESTROY => return,
                status => (None, Eca(status)),
            },
        };
        shared.callback(
            Some(eca),
            |st| st.monitor == self.monid,
            || {
                (self.event)(PvEvent {
                    evt: PvEventType::Monitor,
                    ty: self.ty,
                    count: event_count(self.count, value),
                    value,
                    status: eca.stat(),
                    severity: eca.severity(),
                    message: Some(eca.text()),
                })
            },
        )
    }
}

/// A get or put callback libca accepted and has not completed.
struct Pending {
    evt: PvEventType,
    ty: PvType,
    count: u32,
    done: Done,
}

#[derive(Default)]
struct State {
    connected: bool,
    closed: bool,
    /// The live `monid`'s generation; 0 when there is none.
    monitor: u64,
    next_id: u64,
    /// libca's `eventq` of get and put callbacks.
    pending: HashMap<u64, Pending>,
    /// `pvVarGetMess`.
    message: Option<Arc<str>>,
}

struct Shared {
    state: Mutex<State>,
    /// libca's `cbMutex`, per channel: held across every callback, and taken
    /// by destroy and monitor-off, so none runs once they return. Reentrant,
    /// so a callback may destroy its own channel.
    callback: HandOverMutex<ReentrantMutex<()>>,
}

impl Shared {
    fn new() -> Shared {
        Shared {
            state: Mutex::new(State {
                next_id: 1,
                ..State::default()
            }),
            callback: HandOverMutex::new(ReentrantMutex::new(())),
        }
    }

    /// One connection change. A disconnect ends no request: the client
    /// answers those of the lost circuit ahead of it (`cac::disconnectAllIO`),
    /// and what is pending by now may be of the next circuit.
    fn connection_change(&self, connect: Option<u32>, conn: &dyn Fn(Option<u32>)) {
        self.state.lock().connected = connect.is_some();
        self.callback(None, |_| true, || conn(connect));
    }

    /// Refuse a request as libca does before queueing it (`INVOKE`).
    fn refuse(&self, eca: Eca, expr: &str) -> PvStat {
        self.refuse_for(eca, expr, eca.text())
    }

    /// [`Self::refuse`], the log saying `why`.
    fn refuse_for(&self, eca: Eca, expr: &str, why: &str) -> PvStat {
        self.state.lock().message = Some(eca.message());
        errlog_sev_printf(eca.errlog_severity(), &format!("{expr}: {why}"));
        eca.stat()
    }

    /// [`Self::refuse`] a request whose callback then never comes, which
    /// [`PvStat::Ok`] would promise: its caller is told what the callback
    /// would be.
    fn refuse_callback(&self, eca: Eca, expr: &str) -> PvStat {
        self.refuse(eca, expr);
        eca.ended()
    }

    /// Run `call` as a libca callback, unless the channel was destroyed or
    /// `live` says the request is gone. An event callback's status is left
    /// in `pvVarGetMess` first, as `pvCaEventHandler` does.
    fn callback(
        &self,
        status: Option<Eca>,
        live: impl FnOnce(&State) -> bool,
        call: impl FnOnce(),
    ) {
        let _cb = self.callback.lock();
        {
            let mut st = self.state.lock();
            if st.closed || !live(&st) {
                return;
            }
            if let Some(eca) = status {
                st.message = Some(eca.message());
            }
        }
        call();
    }

    /// The answer to request `id`, unless a destroy took the request first.
    fn complete(&self, id: u64, result: Result<Option<Snapshot>, String>) {
        let pending = self.state.lock().pending.remove(&id);
        let Some(p) = pending else { return };
        let (value, eca) = match result {
            Ok(value) => (value, Eca::NORMAL),
            Err(e) if libca_status(&e) == Some(Eca::DISCONN) => (None, Eca::DISCONN),
            Err(_) if p.evt == PvEventType::Get => (None, Eca::GETFAIL),
            Err(_) => (None, Eca::PUTFAIL),
        };
        self.deliver(p, value.as_ref(), eca);
    }

    fn deliver(&self, p: Pending, value: Option<&Snapshot>, eca: Eca) {
        let count = event_count(p.count, value);
        self.callback(
            Some(eca),
            |_| true,
            || {
                (p.done)(PvEvent {
                    evt: p.evt,
                    ty: p.ty,
                    count,
                    value,
                    status: eca.ended(),
                    severity: eca.severity(),
                    message: Some(eca.text()),
                })
            },
        );
    }

    /// Mark the channel gone: no callback runs after this, and the accepted
    /// requests are dropped uncalled (`ECA_CHANDESTROY`).
    fn close(&self) {
        let pending = {
            let mut st = self.state.lock();
            st.closed = true;
            st.monitor = 0;
            std::mem::take(&mut st.pending)
        };
        drop(pending);
    }
}

/// `args.count`: what was asked for, or for a request of 0 elements (the
/// native count) what came back.
fn event_count(count: u32, value: Option<&Snapshot>) -> u32 {
    match (count, value) {
        (0, Some(s)) => s.value.count(),
        _ => count,
    }
}

/// The status libca names for a [`ClientChannel`]'s error, a string, if any.
fn libca_status(e: &str) -> Option<Eca> {
    static NAMED: LazyLock<[(String, Eca); 4]> = LazyLock::new(|| {
        [
            (CaError::Disconnected, Eca::DISCONN),
            (CaError::ServerError(ECA_NORDACCESS), Eca::NORDACCESS),
            (CaError::WriteFailed(ECA_NOWTACCESS), Eca::NOWTACCESS),
            (CaError::BadCount, Eca::BADCOUNT),
        ]
        .map(|(e, eca)| (e.to_string(), eca))
    });
    NAMED
        .iter()
        .find(|(text, _)| text == e)
        .map(|(_, eca)| *eca)
}

/// Why [`PvVar::create`] fails: the only way it can on a program's thread.
pub(crate) const NO_CONTEXT: &str = "the IOC's CA client context is gone";

/// Run `request` of `ctx` on the calling thread, or say why it cannot be.
fn on_caller<F: Future>(ctx: &CaClientContext, request: F) -> Result<F::Output, String> {
    match ctx.on_caller(request) {
        Some(made) => made.map_err(|e| e.to_string()),
        None => Err(NO_CONTEXT.into()),
    }
}

/// A channel no [`PvVar`] has yet.
pub(crate) enum NewChannel {
    InProcess(InProcessChannel),
    /// `None` until the program installs its CA client.
    Network(Option<Arc<dyn ClientChannel>>),
}

impl NewChannel {
    /// `ca_create_channel` without its connection handler. It may wait for
    /// the CA client's start and for a record's lock, so the caller holds no
    /// lock the client's threads or a record's routines take.
    pub(crate) fn create(sys: &PvSystem, name: &str) -> Result<NewChannel, PvStat> {
        if let Some(chan) = sys.ctx.create_in_process(name) {
            return Ok(NewChannel::InProcess(chan));
        }
        on_caller(&sys.ctx, sys.ctx.create_network(name))
            .map(NewChannel::Network)
            .map_err(|e| {
                create_refused(&e);
                PvStat::Error
            })
    }
}

/// `pvVar`: one channel. A network channel's requests wait on the calling
/// thread as libca's do: a get, a put or a monitor-on past its circuit's
/// send backlog, a create until the client has started. A task of a
/// current-thread runtime and a worker of the background facility cannot
/// wait: a request that would have to fails there.
pub struct PvVar {
    name: Arc<str>,
    shared: Arc<Shared>,
    link: Link,
}

/// The two kinds of channel, both of whose requests are made on the
/// caller's thread.
enum Link {
    InProcess(InProcess),
    Network(Arc<Network>),
}

/// A network channel.
struct Network {
    ctx: CaClientContext,
    /// Unset until the program has a CA client to look for the name.
    chan: OnceLock<Arc<dyn ClientChannel>>,
    /// What brings the connections: the subscription to them or, before
    /// `chan` is set, the task that waits for the client.
    connection: Mutex<Option<HeldSubscription>>,
    monitor: MonitorSlot,
}

/// Why a network request was not sent.
enum Refusal {
    /// With a status of libca's own.
    Named(Eca),
    Failed(String),
}

impl Refusal {
    /// The request's status, `failed` for one libca names no reason of.
    fn eca(&self, failed: Eca) -> Eca {
        match self {
            Refusal::Named(eca) => *eca,
            Refusal::Failed(_) => failed,
        }
    }

    fn text(&self) -> &str {
        match self {
            Refusal::Named(eca) => eca.text(),
            Refusal::Failed(e) => e,
        }
    }
}

impl Network {
    /// Make `chan` this channel and tell `conn` of its connections, unless a
    /// destroy came first.
    fn open(self: &Arc<Self>, shared: &Arc<Shared>, chan: Arc<dyn ClientChannel>, conn: ConnFn) {
        let mut connection = self.connection.lock();
        if shared.state.lock().closed {
            return;
        }
        let chan = self.chan.get_or_init(|| chan);
        let handler = connection_handler(Arc::downgrade(self), shared.clone(), conn);
        match chan.subscribe_connection(Box::new(handler)) {
            Ok(sub) => *connection = Some(Box::new(sub)),
            Err(e) => create_refused(&e),
        }
    }

    /// [`Self::open`] the channel `name` once the program has installed its
    /// CA client.
    fn open_with_client(self: &Arc<Self>, shared: &Arc<Shared>, name: Arc<str>, conn: ConnFn) {
        let (net, shared) = (Arc::downgrade(self), shared.clone());
        let ctx = self.ctx.clone();
        // Held until the task is stored, which may already have its client.
        let mut connection = self.connection.lock();
        let task = self.ctx.spawn(async move {
            ctx.client_installed().await;
            if let Some(chan) = ctx.create_network(&name).await
                && let Some(net) = net.upgrade()
            {
                net.open(&shared, chan, conn);
            }
        });
        *connection = task.map(|task| Box::new(AbortOnDrop(task)) as HeldSubscription);
    }

    /// Make `request`, one of the channel's, on the calling thread: until
    /// its circuit has taken it or is lost.
    fn request<T>(&self, request: impl Future<Output = Result<T, String>>) -> Result<T, Refusal> {
        on_caller(&self.ctx, request)
            .flatten()
            .map_err(|e| match libca_status(&e) {
                Some(eca) => Refusal::Named(eca),
                None => Refusal::Failed(e),
            })
    }

    fn get_callback(
        &self,
        shared: &Arc<Shared>,
        id: u64,
        dbr: u16,
        count: u32,
    ) -> Result<(), Refusal> {
        let answered = Arc::downgrade(shared);
        let done = Box::new(move |got: Result<Snapshot, String>| {
            if let Some(shared) = answered.upgrade() {
                shared.complete(id, got.map(Some))
            }
        });
        self.request(self.admitted()?.get_callback(dbr, count, done))
    }

    fn put_callback(
        &self,
        shared: &Arc<Shared>,
        id: u64,
        value: EpicsValue,
    ) -> Result<(), Refusal> {
        let answered = Arc::downgrade(shared);
        let done = Box::new(move |put: Result<(), String>| {
            if let Some(shared) = answered.upgrade() {
                shared.complete(id, put.map(|()| None))
            }
        });
        self.request(self.admitted()?.put_callback(value, done))
    }

    fn put(&self, value: EpicsValue) -> Result<(), Refusal> {
        let chan = self.admitted()?;
        self.request(async {
            match chan.put(value, false).await? {
                Some(queued) => queued.await,
                None => Ok(()),
            }
        })
    }

    /// The channel of a request [`PvVar::admit`] let through.
    fn admitted(&self) -> Result<&Arc<dyn ClientChannel>, Refusal> {
        self.chan.get().ok_or(Refusal::Named(Eca::DISCONN))
    }

    /// `ca_create_subscription` for monitor `m`: with the channel's connect
    /// when no client has made the channel yet.
    fn monitor_on(&self, shared: &Arc<Shared>, m: Monitor) -> PvStat {
        let Some((chan, m)) = self.monitor.channel_or_wait(shared, &self.chan, m) else {
            return PvStat::Ok;
        };
        let mask = (EventMask::VALUE | EventMask::ALARM).bits();
        let (monid, ty, count) = (m.monid, m.ty, m.count);
        let handler = shared.clone();
        let callback = Box::new(move |event| m.deliver(&handler, event));
        match self.request(chan.subscribe(type_to_ca(ty), count, mask, callback)) {
            Ok(sub) => self.monitor.keep(shared, monid, sub),
            Err(refusal) => return subscribe_refused(shared, monid, refusal.text()),
        }
        PvStat::Ok
    }

    /// Subscribe the monitor turned on before the channel was made.
    fn waited_monitor_on(&self, shared: &Arc<Shared>) {
        if let Some(m) = self.monitor.take_waiting() {
            self.monitor_on(shared, m);
        }
    }
}

/// Ends its task when dropped.
struct AbortOnDrop(TaskHandle<()>);

impl Drop for AbortOnDrop {
    fn drop(&mut self) {
        self.0.abort();
    }
}

/// A channel's monitor that is on, with its `monid`. No thread holds it
/// while it subscribes or drops a subscription.
#[derive(Default)]
struct MonitorSlot(Mutex<Option<(u64, HeldMonitor)>>);

enum HeldMonitor {
    /// Until the channel is made and connects.
    Waiting(Monitor),
    /// Held only for its drop.
    Subscribed { _sub: HeldSubscription },
}

impl MonitorSlot {
    /// `chan` for `m` to subscribe to; none while it is not made, `m` then
    /// kept for [`Self::take_waiting`] at its connect.
    fn channel_or_wait<'c>(
        &self,
        shared: &Shared,
        chan: &'c OnceLock<Arc<dyn ClientChannel>>,
        m: Monitor,
    ) -> Option<(&'c Arc<dyn ClientChannel>, Monitor)> {
        // Locked before the look at `chan`: a connect that found nothing
        // waiting here came after `chan` was set.
        let mut slot = self.0.lock();
        if let Some(chan) = chan.get() {
            return Some((chan, m));
        }
        if shared.state.lock().monitor == m.monid {
            *slot = Some((m.monid, HeldMonitor::Waiting(m)));
        }
        None
    }

    fn take_waiting(&self) -> Option<Monitor> {
        let waiting =
            (self.0.lock()).take_if(|(_, held)| matches!(held, HeldMonitor::Waiting(_)))?;
        match waiting.1 {
            HeldMonitor::Waiting(m) => Some(m),
            HeldMonitor::Subscribed { .. } => None,
        }
    }

    /// Keep monitor `monid`'s subscription, unless a monitor-off or destroy
    /// came in while it was made.
    fn keep(&self, shared: &Shared, monid: u64, sub: impl Send + 'static) {
        let held = HeldMonitor::Subscribed {
            _sub: Box::new(sub),
        };
        let unused = {
            let mut slot = self.0.lock();
            if shared.state.lock().monitor == monid {
                slot.replace((monid, held))
            } else {
                Some((monid, held))
            }
        };
        // Its drop waits for its running callback, which may wait on a
        // monitor-off or destroy that waits on the slot.
        drop(unused);
    }

    /// Monitor `monid`, not one turned on since.
    fn take(&self, monid: u64) -> Option<HeldMonitor> {
        self.0
            .lock()
            .take_if(|(kept, _)| *kept == monid)
            .map(|(_, held)| held)
    }
}

/// An in-process channel.
struct InProcess {
    chan: InProcessChannel,
    ctx: CaClientContext,
    monitor: MonitorSlot,
}

/// A subscription, held only for its drop. Erased so that a
/// `Program`'s `Send`/`Sync`, which reaches it through every `PvVar`, stops
/// here instead of walking the event queue's types past rustc's recursion
/// limit.
type HeldSubscription = Box<dyn Send>;

impl InProcess {
    /// `dbChannelIO::subscribe` for monitor `m`.
    fn monitor_on(&self, shared: &Arc<Shared>, m: Monitor) -> PvStat {
        let mask = (EventMask::VALUE | EventMask::ALARM).bits();
        let (monid, ty, count) = (m.monid, m.ty, m.count);
        let handler = shared.clone();
        let sub = self
            .chan
            .subscribe(type_to_ca(ty), count, mask, move |event| {
                m.deliver(&handler, event)
            });
        match sub {
            Ok(sub) => self.monitor.keep(shared, monid, sub),
            Err(e) => return subscribe_refused(shared, monid, &e),
        }
        PvStat::Ok
    }

    /// The put callback's completion: here, when the record's processing
    /// has already ended, as `dbNotify`'s `callDone` runs it before
    /// `dbProcessNotify` returns; else on the reactor once it does.
    fn complete_put(&self, shared: &Arc<Shared>, id: u64, mut done: PutCompletion) {
        let mut cx = Context::from_waker(Waker::noop());
        match done.as_mut().poll(&mut cx) {
            Poll::Ready(result) => shared.complete(id, result.map(|()| None)),
            Poll::Pending => {
                let shared = shared.clone();
                drop(
                    self.ctx
                        .spawn(async move { shared.complete(id, done.await.map(|()| None)) }),
                );
            }
        }
    }
}

impl PvVar {
    /// `pvVarCreate`: start connecting `name`; `conn` runs with `true` on
    /// each connect and `false` on each disconnect.
    ///
    /// An in-process channel is connected when this returns and stays so,
    /// as `dbChannelIO::initiateConnect` connects one inside
    /// `ca_create_channel`; `conn` never runs for it. C's handler ran there
    /// with the var already stored, so a caller that needs that call makes
    /// it once it has stored the var, when [`Self::in_process`] says so.
    pub fn create(
        sys: &PvSystem,
        name: &str,
        conn: impl Fn(Option<u32>) + Send + Sync + 'static,
    ) -> Result<PvVar, PvStat> {
        Ok(PvVar::open(sys, name, NewChannel::create(sys, name)?, conn))
    }

    /// [`Self::create`] with its channel `chan` already made: waits for
    /// nothing, so it may run under the lock `conn` takes.
    pub(crate) fn open(
        sys: &PvSystem,
        name: &str,
        chan: NewChannel,
        conn: impl Fn(Option<u32>) + Send + Sync + 'static,
    ) -> PvVar {
        let name: Arc<str> = Arc::from(name);
        let shared = Arc::new(Shared::new());
        match chan {
            NewChannel::InProcess(chan) => {
                shared.state.lock().connected = true;
                let link = Link::InProcess(InProcess {
                    chan,
                    ctx: sys.ctx.clone(),
                    monitor: MonitorSlot::default(),
                });
                PvVar { name, shared, link }
            }
            NewChannel::Network(chan) => PvVar::network(sys, name, shared, chan, Arc::new(conn)),
        }
    }

    /// The var of network channel `chan` or, without one, of the channel
    /// the CA client the program installs later makes of `name`.
    fn network(
        sys: &PvSystem,
        name: Arc<str>,
        shared: Arc<Shared>,
        chan: Option<Arc<dyn ClientChannel>>,
        conn: ConnFn,
    ) -> PvVar {
        let net = Arc::new(Network {
            ctx: sys.ctx.clone(),
            chan: OnceLock::new(),
            connection: Mutex::new(None),
            monitor: MonitorSlot::default(),
        });
        match chan {
            Some(chan) => net.open(&shared, chan, conn),
            None => net.open_with_client(&shared, name.clone(), conn),
        }
        let link = Link::Network(net);
        PvVar { name, shared, link }
    }

    /// Whether this is an in-process channel: connected inside
    /// [`Self::create`] and never changing after.
    pub fn in_process(&self) -> bool {
        matches!(self.link, Link::InProcess(_))
    }

    /// `pvVarDestroy`: no callback of this pv runs after it returns, and a
    /// later request fails. It waits for a running callback, so the caller
    /// holds no seq lock across it, as C unlocks `sp->lock` around it.
    pub fn destroy(&self) -> PvStat {
        let cb = self.shared.callback.lock();
        let held = self.close();
        // Their drops wait for their running callbacks, which take `cb`.
        drop(cb);
        drop(held);
        PvStat::Ok
    }

    /// `ca_clear_channel`: the channel's monitor goes with it.
    fn close(&self) -> impl Sized + use<> {
        self.shared.close();
        match &self.link {
            Link::InProcess(l) => (None, l.monitor.0.lock().take()),
            Link::Network(net) => (net.connection.lock().take(), net.monitor.0.lock().take()),
        }
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    /// `pvVarGetCount`: the server's element count, 0 before the first
    /// connect.
    pub fn count(&self) -> u32 {
        match &self.link {
            Link::InProcess(l) => l.chan.element_count(),
            Link::Network(net) => (net.chan.get())
                .and_then(|chan| chan.element_count())
                .unwrap_or(0),
        }
    }

    /// `pvVarGetMess`.
    pub fn message(&self) -> Option<Arc<str>> {
        self.shared.state.lock().message.clone()
    }

    /// `pvMonIsDefined`.
    pub(crate) fn monitor_is_on(&self) -> bool {
        self.shared.state.lock().monitor != 0
    }

    /// A var whose channel never connects.
    #[cfg(test)]
    pub(crate) fn unconnected(name: &str) -> PvVar {
        let sys = PvSystem::create(&PvDatabase::new());
        let shared = Arc::new(Shared::new());
        PvVar::network(&sys, Arc::from(name), shared, None, Arc::new(|_| {}))
    }

    /// The checks `nciu::read` and `nciu::write` make before queueing. The
    /// rights and count of a network channel are its client's to check: from
    /// here they may be those of a circuit lost since, whose disconnect has
    /// not been reported yet.
    fn admit(&self, count: u32) -> Result<(), Eca> {
        let connected = {
            let st = self.shared.state.lock();
            if st.closed {
                return Err(Eca::BADCHID);
            }
            st.connected
        };
        match &self.link {
            _ if !connected => Err(Eca::DISCONN),
            Link::InProcess(l) if count > l.chan.element_count() => Err(Eca::BADCOUNT),
            _ => Ok(()),
        }
    }

    /// Queue a get or put callback as libca's `eventq` holds it, unless a
    /// destroy came in after [`Self::admit`].
    fn accept(&self, evt: PvEventType, ty: PvType, count: u32, done: Done) -> Result<u64, Eca> {
        let mut st = self.shared.state.lock();
        if st.closed {
            return Err(Eca::BADCHID);
        }
        let id = st.next_id;
        st.next_id += 1;
        st.pending.insert(
            id,
            Pending {
                evt,
                ty,
                count,
                done,
            },
        );
        Ok(id)
    }

    /// What the caller of callback request `id` is told of one that was not
    /// sent. A destroy may have taken it already, as one that was sent.
    fn unsent(&self, id: u64, refusal: &Refusal, failed: Eca, expr: &str) -> PvStat {
        let pending = self.shared.state.lock().pending.remove(&id);
        if pending.is_none() {
            return PvStat::Ok;
        }
        let eca = refusal.eca(failed);
        self.shared.refuse_for(eca, expr, refusal.text());
        eca.ended()
    }

    /// What the caller of a plain put is told of one that was not sent. No
    /// callback tells it, and C's OK (`ECA_DISCONN` is a warning) hides that
    /// the value is lost.
    fn unsent_put(&self, refusal: &Refusal) -> PvStat {
        let stat = (self.shared).refuse_for(refusal.eca(Eca::PUTFAIL), PUT_EXPR, refusal.text());
        match refusal {
            Refusal::Named(Eca::DISCONN) => PvStat::Disconn,
            Refusal::Named(_) => stat,
            Refusal::Failed(_) => PvStat::Error,
        }
    }

    /// `pvVarGetCallback`.
    pub fn get_callback(
        &self,
        ty: PvType,
        count: u32,
        done: impl FnOnce(PvEvent<'_>) + Send + 'static,
    ) -> PvStat {
        assert!(ty.is_valid(), "pvVarGetCallback: {ty:?}");
        let id = match self
            .admit(count)
            .and_then(|()| self.accept(PvEventType::Get, ty, count, Box::new(done)))
        {
            Ok(id) => id,
            Err(eca) => {
                return self.shared.refuse_callback(eca, GET_CALLBACK_EXPR);
            }
        };
        let dbr = type_to_ca(ty);
        match &self.link {
            // `callReadNotify`: the callback runs before this returns.
            Link::InProcess(l) => self.shared.complete(id, l.chan.get(dbr, count).map(Some)),
            Link::Network(net) => {
                if let Err(refusal) = net.get_callback(&self.shared, id, dbr, count) {
                    return self.unsent(id, &refusal, Eca::GETFAIL, GET_CALLBACK_EXPR);
                }
            }
        }
        PvStat::Ok
    }

    /// `pvVarPutNoBlock`.
    pub fn put_no_block(&self, ty: PvType, count: u32, value: EpicsValue) -> PvStat {
        assert!(ty.is_simple(), "pvVarPutNoBlock: {ty:?}");
        if let Err(eca) = self.admit(count) {
            return self.unsent_put(&Refusal::Named(eca));
        }
        let value = put_value(value, ty, count);
        match &self.link {
            // `dbChannelIO::write` throws a refused `dbChannel_put`, which
            // `ca_array_put` answers with ECA_PUTFAIL.
            Link::InProcess(l) => {
                if l.chan.put(value).is_err() {
                    return self.shared.refuse(Eca::PUTFAIL, PUT_EXPR);
                }
            }
            Link::Network(net) => {
                if let Err(refusal) = net.put(value) {
                    return self.unsent_put(&refusal);
                }
            }
        }
        PvStat::Ok
    }

    /// `pvVarPutCallback`.
    pub fn put_callback(
        &self,
        ty: PvType,
        count: u32,
        value: EpicsValue,
        done: impl FnOnce(PvEvent<'_>) + Send + 'static,
    ) -> PvStat {
        assert!(ty.is_simple(), "pvVarPutCallback: {ty:?}");
        let id = match self
            .admit(count)
            .and_then(|()| self.accept(PvEventType::Put, ty, count, Box::new(done)))
        {
            Ok(id) => id,
            Err(eca) => return self.shared.refuse_callback(eca, PUT_CALLBACK_EXPR),
        };
        let value = put_value(value, ty, count);
        match &self.link {
            Link::InProcess(l) => match l
                .chan
                .put_callback(value, |done| l.complete_put(&self.shared, id, done))
            {
                Ok(()) => {}
                // `ca_array_put_callback` answers a throw at once and never
                // calls the callback.
                Err(e) => {
                    drop(self.shared.state.lock().pending.remove(&id));
                    let eca = match e {
                        CaError::Timeout => Eca::TIMEOUT,
                        _ => Eca::PUTFAIL,
                    };
                    return self.shared.refuse_callback(eca, PUT_CALLBACK_EXPR);
                }
            },
            Link::Network(net) => {
                if let Err(refusal) = net.put_callback(&self.shared, id, value) {
                    return self.unsent(id, &refusal, Eca::PUTFAIL, PUT_CALLBACK_EXPR);
                }
            }
        }
        PvStat::Ok
    }

    /// `pvVarMonitorOn`: a no-op while a monitor is on. Allowed while
    /// disconnected; the first event comes after the connect.
    pub fn monitor_on(
        &self,
        ty: PvType,
        count: u32,
        event: impl Fn(PvEvent<'_>) + Send + Sync + 'static,
    ) -> PvStat {
        assert!(ty.is_valid(), "pvVarMonitorOn: {ty:?}");
        let monid = {
            let mut st = self.shared.state.lock();
            if st.closed {
                drop(st);
                return self.shared.refuse(Eca::BADCHID, MONITOR_EXPR);
            }
            if st.monitor != 0 {
                return PvStat::Ok;
            }
            st.monitor = st.next_id;
            st.next_id += 1;
            st.monitor
        };
        let m = Monitor {
            monid,
            ty,
            count,
            event: Arc::new(event),
        };
        match &self.link {
            Link::InProcess(l) => l.monitor_on(&self.shared, m),
            Link::Network(net) => net.monitor_on(&self.shared, m),
        }
    }

    /// `pvVarMonitorOff`: once this returns no event of the monitor runs, so
    /// it must not be called holding a lock the monitor callback takes.
    pub fn monitor_off(&self) -> PvStat {
        let cb = self.shared.callback.lock();
        let monid = std::mem::take(&mut self.shared.state.lock().monitor);
        let monitor = match &self.link {
            Link::InProcess(l) => l.monitor.take(monid),
            Link::Network(net) => net.monitor.take(monid),
        };
        // Its drop waits for its running callback, which takes `cb`.
        drop(cb);
        drop(monitor);
        PvStat::Ok
    }
}

impl Drop for PvVar {
    /// Waits for the running callbacks of its subscriptions as
    /// [`PvVar::destroy`] does.
    fn drop(&mut self) {
        drop(self.close());
    }
}

const MONITOR_EXPR: &str = "ca_create_subscription(typeToCA(type), count, var->chid, \
     DBE_VALUE | DBE_ALARM, pvCaMonitorHandler, arg, &var->monid)";
const PUT_EXPR: &str = "ca_array_put(typeToCA(type), count, var->chid, value)";
const GET_CALLBACK_EXPR: &str =
    "ca_array_get_callback( typeToCA(type), count, var->chid, pvCaGetHandler, arg)";
const PUT_CALLBACK_EXPR: &str =
    "ca_array_put_callback( typeToCA(type), count, var->chid, value, pvCaPutHandler, arg)";

/// The channel is not created, or never told of its connections.
fn create_refused(e: &str) {
    errlog_sev_printf(
        ErrlogSevEnum::Major,
        &format!(
            "ca_create_channel(name, pvCaConnectionHandler, var, \
             CA_PRIORITY_DEFAULT, &var->chid): {e}"
        ),
    );
}

/// A subscription that was not made: `monid` stays NULL, so the next
/// monitor-on retries.
fn subscribe_refused(shared: &Shared, monid: u64, e: &str) -> PvStat {
    let mut st = shared.state.lock();
    if st.monitor == monid {
        st.monitor = 0;
    }
    st.message = Some(e.into());
    drop(st);
    errlog_sev_printf(ErrlogSevEnum::Minor, &format!("{MONITOR_EXPR}: {e}"));
    PvStat::Error
}

/// The `count` elements `ca_array_put(typeToCA(type), ...)` sends of
/// `value`: the variable's bits as `type`, so an unsigned short 0xffff goes
/// as DBR_SHORT -1, and a char as the unsigned byte `dbChannel_put` stores.
pub(crate) fn put_value(mut value: EpicsValue, ty: PvType, count: u32) -> EpicsValue {
    value.truncate(count as usize);
    let dbr = DbFieldType::from_u16(type_to_ca(ty)).expect("a simple pv type");
    value.into_type(dbr.wire_carrier())
}

/// `pvCaConnectionHandler`, called where the monitor's events are, in its
/// place among them, with the element count of the connect it reports:
/// C's handler reads `ca_element_count` inside libca's callback, for that
/// connection, which a handler run after it ended can no longer read.
fn connection_handler(
    net: Weak<Network>,
    shared: Arc<Shared>,
    conn: ConnFn,
) -> impl Fn(Connection) + Send + Sync {
    move |state| {
        let connect = match state {
            Connection::Connected(connect) => {
                if let Some(net) = net.upgrade() {
                    net.waited_monitor_on(&shared);
                }
                Some(connect.element_count)
            }
            Connection::Disconnected => None,
        };
        shared.connection_change(connect, &*conn)
    }
}

/// `pvTimeGetCurrentDouble`: seconds since the EPICS epoch.
pub fn pv_time_get_current_double() -> f64 {
    let now = get_current();
    now.unix_secs().saturating_sub(EPICS_EPOCH_UNIX_SECS) as f64
        + f64::from(now.subsec_nanos()) / 1e9
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
    use std::time::Duration;

    use epics_base_rs::runtime::sync::Notify;
    use epics_base_rs::server::database::{
        AnswerCallback, ClientSubscription, Connect, GetSlot, InProcessSubscription, IssuedGet,
    };

    use super::*;
    use crate::own_errlog::OwnErrlog;

    fn var() -> PvVar {
        PvVar::unconnected("T")
    }

    type Log = Arc<Mutex<Vec<String>>>;

    fn record(log: &Log, tag: &'static str) -> Done {
        let log = log.clone();
        Box::new(move |ev: PvEvent<'_>| {
            let (status, severity) = (ev.status, ev.severity);
            log.lock().push(format!(
                "{tag} {status:?} {severity:?} {}",
                ev.message.unwrap()
            ));
        })
    }

    fn accept(var: &PvVar, evt: PvEventType, log: &Log, tag: &'static str) -> u64 {
        var.accept(evt, PvType::TimeDouble, 1, record(log, tag))
            .unwrap_or_else(|eca| panic!("{eca:?}"))
    }

    /// Each request has its own answer, those behind the disconnect too.
    #[test]
    fn a_disconnect_ends_no_accepted_request() {
        let var = var();
        let log = Log::default();
        let [lost, got, put] = [
            (PvEventType::Put, "lost"),
            (PvEventType::Get, "got"),
            (PvEventType::Put, "put"),
        ]
        .map(|(evt, tag)| accept(&var, evt, &log, tag));
        let conn_log = log.clone();
        let conn =
            move |connect: Option<u32>| conn_log.lock().push(format!("conn {}", connect.is_some()));
        let failed = || Err(CaError::Timeout.to_string());
        var.shared
            .complete(lost, Err(CaError::Disconnected.to_string()));
        assert_eq!(var.message().as_deref(), Some("Virtual circuit disconnect"));
        var.shared.connection_change(None, &conn);
        var.shared.complete(put, failed());
        var.shared.connection_change(Some(1), &conn);
        var.shared.complete(got, Ok(None));
        for answered in [lost, got, put] {
            var.shared.complete(answered, failed());
        }
        assert_eq!(
            *log.lock(),
            [
                "lost Disconn Minor Virtual circuit disconnect",
                "conn false",
                "put Error Minor Channel write request failed",
                "conn true",
                "got Ok None Normal successful completion",
            ]
        );
    }

    /// The answer to a request a destroy already took returns without
    /// waiting for a callback that is running.
    #[test]
    fn a_completion_of_a_taken_request_does_not_wait_for_a_callback() {
        let var = var();
        let log = Log::default();
        let id = accept(&var, PvEventType::Put, &log, "put");
        var.shared.close();
        let running = var.shared.callback.lock();
        let shared = var.shared.clone();
        let (returned, completed) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            shared.complete(id, Ok(None));
            let _ = returned.send(());
        });
        completed
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("returned while the callback runs");
        drop(running);
        assert!(log.lock().is_empty());
    }

    #[test]
    fn nothing_runs_once_closed() {
        let var = var();
        let log = Log::default();
        let id = accept(&var, PvEventType::Put, &log, "put");
        let ran = Arc::new(AtomicBool::new(false));
        var.shared.close();
        assert!(
            var.shared.state.lock().pending.is_empty(),
            "dropped uncalled"
        );
        var.shared.complete(id, Ok(None));
        var.shared
            .connection_change(Some(1), &|_| ran.store(true, Ordering::SeqCst));
        var.shared.callback(
            Some(Eca::NORMAL),
            |_| true,
            || ran.store(true, Ordering::SeqCst),
        );
        assert!(log.lock().is_empty());
        assert!(!ran.load(Ordering::SeqCst));
    }

    #[test]
    fn a_stale_monitor_delivers_nothing() {
        let var = var();
        var.shared.state.lock().monitor = 7;
        let ran = AtomicBool::new(false);
        var.shared.callback(
            Some(Eca::NORMAL),
            |st| st.monitor == 3,
            || ran.store(true, Ordering::SeqCst),
        );
        assert!(!ran.load(Ordering::SeqCst));
        var.shared.callback(
            Some(Eca::NORMAL),
            |st| st.monitor == 7,
            || ran.store(true, Ordering::SeqCst),
        );
        assert!(ran.load(Ordering::SeqCst));
    }

    /// `call` made on another thread while a callback of `var` runs does
    /// not return until the callback has.
    fn waits_for_a_running_callback(var: &PvVar, call: impl FnOnce(&PvVar) -> PvStat + Send) {
        let (entered_tx, entered_rx) = std::sync::mpsc::channel();
        let (release_tx, release_rx) = std::sync::mpsc::channel::<()>();
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        std::thread::scope(|s| {
            s.spawn(move || {
                var.shared.callback(
                    None,
                    |_| true,
                    || {
                        entered_tx.send(()).unwrap();
                        release_rx.recv().unwrap();
                    },
                )
            });
            entered_rx.recv().unwrap();
            s.spawn(move || done_tx.send(call(var)).unwrap());
            assert!(
                done_rx
                    .recv_timeout(std::time::Duration::from_millis(200))
                    .is_err(),
                "returned while the callback ran"
            );
            release_tx.send(()).unwrap();
            assert_eq!(done_rx.recv().unwrap(), PvStat::Ok);
        });
    }

    #[test]
    fn destroy_and_monitor_off_wait_for_a_callback_in_flight() {
        let var = var();
        assert_eq!(var.monitor_on(PvType::TimeDouble, 1, |_| {}), PvStat::Ok);
        waits_for_a_running_callback(&var, PvVar::monitor_off);
        assert!(!var.monitor_is_on());
        waits_for_a_running_callback(&var, PvVar::destroy);
        assert!(var.shared.state.lock().closed);
    }

    /// ao records `names` at 0, on a reactor that outlives the test.
    fn served(names: &'static [&'static str]) -> PvDatabase {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            epics_base_rs::runtime::task::test_block_on(async move {
                let db = PvDatabase::new();
                for name in names {
                    db.add_record(
                        name,
                        Box::new(epics_base_rs::server::records::ao::AoRecord::new(0.0)),
                    )
                    .await
                    .unwrap();
                }
                db.mark_pini_done();
                tx.send(db).unwrap();
                std::future::pending::<()>().await
            })
        });
        rx.recv().unwrap()
    }

    /// A put of `v` to record `name` of `db` by another client.
    fn post(db: &PvDatabase, name: &str, v: f64) {
        let other = PvSystem::create(db);
        let pv = PvVar::create(&other, name, |_| {}).unwrap();
        let put = pv.put_no_block(PvType::Double, 1, EpicsValue::Double(v));
        assert_eq!(put, PvStat::Ok);
    }

    /// A monitor of `pv` counting its events, its first one in.
    fn counted(sys: &PvSystem, pv: &PvVar) -> Arc<AtomicU32> {
        let landed = Arc::new(AtomicU32::new(0));
        let count = landed.clone();
        pv.monitor_on(PvType::Double, 1, move |_| {
            count.fetch_add(1, Ordering::SeqCst);
        });
        sys.deliver();
        assert_eq!(landed.load(Ordering::SeqCst), 1, "the first event");
        landed
    }

    /// `sys`'s `CAC-event` inside a callback of record `name` of `db` until
    /// the returned sender sends, with the subscription it is in.
    fn hold_cac_event(
        sys: &PvSystem,
        db: &PvDatabase,
        name: &str,
    ) -> (InProcessSubscription, std::sync::mpsc::Sender<()>) {
        let (entered_tx, entered) = std::sync::mpsc::channel();
        let (release, released) = std::sync::mpsc::channel::<()>();
        let (entered_tx, released) = (Mutex::new(entered_tx), Mutex::new(released));
        let first = AtomicBool::new(true);
        let sub = sys
            .ctx
            .create_in_process(name)
            .unwrap()
            .subscribe(
                type_to_ca(PvType::Double),
                1,
                EventMask::VALUE.bits(),
                move |_| {
                    if !first.swap(false, Ordering::SeqCst) {
                        entered_tx.lock().send(()).unwrap();
                        let _ = released.lock().recv();
                    }
                },
            )
            .unwrap();
        sys.deliver();
        post(db, name, 1.0);
        entered.recv().unwrap();
        (sub, release)
    }

    /// Until `landed` reaches `n`, or the budget runs out.
    fn until_landed(landed: &AtomicU32, n: u32) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while landed.load(Ordering::SeqCst) < n {
            assert!(std::time::Instant::now() < deadline, "event {n}");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    /// A put's own monitor does not land at its return: with `CAC-event`
    /// still in an earlier callback, it waits for `CAC-event`.
    #[test]
    fn a_put_returns_before_its_own_monitor_lands() {
        let db = served(&["g:c", "g:d"]);
        let sys = PvSystem::create(&db);
        let d = PvVar::create(&sys, "g:d", |_| {}).unwrap();
        let landed = counted(&sys, &d);
        let (_held, release) = hold_cac_event(&sys, &db, "g:c");
        assert_eq!(
            d.put_no_block(PvType::Double, 1, EpicsValue::Double(2.0)),
            PvStat::Ok
        );
        assert_eq!(landed.load(Ordering::SeqCst), 1, "at the put's return");
        release.send(()).unwrap();
        until_landed(&landed, 2);
    }

    /// A record whose `process` takes 100 ms, then sets `ended`: a put whose
    /// FLNK reaches it runs on long after its own record posted.
    struct Lingering {
        ended: Arc<AtomicBool>,
    }

    impl epics_base_rs::server::record::Record for Lingering {
        fn record_type(&self) -> &'static str {
            "seq_lingering"
        }
        fn process(
            &mut self,
        ) -> epics_base_rs::error::CaResult<epics_base_rs::server::record::ProcessOutcome> {
            std::thread::sleep(Duration::from_millis(100));
            self.ended.store(true, Ordering::SeqCst);
            Ok(epics_base_rs::server::record::ProcessOutcome::complete())
        }
        fn get_field(&self, name: &str) -> Option<EpicsValue> {
            (name == "VAL").then_some(EpicsValue::Double(0.0))
        }
        fn put_field(&mut self, _: &str, _: EpicsValue) -> epics_base_rs::error::CaResult<()> {
            Ok(())
        }
        fn declared_fields(&self) -> &'static [epics_base_rs::server::record::FieldDesc] {
            &[]
        }
    }

    /// `put` of ao record `g:x`, whose FLNK is a [`Lingering`] record: the
    /// event `g:x` posts, which `CAC-event` takes at once, reaches its
    /// callback only once the put has returned, so after the FLNK ended.
    fn own_event_lands_after_the_put(put: impl FnOnce(&PvVar) -> PvStat) {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            epics_base_rs::runtime::task::test_block_on(async move {
                let db = PvDatabase::new();
                let ended = Arc::new(AtomicBool::new(false));
                let lingering = Lingering {
                    ended: ended.clone(),
                };
                db.add_record("g:linger", Box::new(lingering))
                    .await
                    .unwrap();
                db.add_record(
                    "g:x",
                    Box::new(epics_base_rs::server::records::ao::AoRecord::new(0.0)),
                )
                .await
                .unwrap();
                db.put_record_field_from_ca("g:x", "FLNK", EpicsValue::String("g:linger".into()))
                    .await
                    .unwrap();
                db.mark_pini_done();
                tx.send((db, ended)).unwrap();
                std::future::pending::<()>().await
            })
        });
        let (db, ended) = rx.recv().unwrap();
        let sys = PvSystem::create(&db);
        let x = PvVar::create(&sys, "g:x", |_| {}).unwrap();
        let landed = Arc::new(AtomicU32::new(0));
        let after_the_flnk = Arc::new(AtomicBool::new(false));
        let (count, after) = (landed.clone(), after_the_flnk.clone());
        x.monitor_on(PvType::Double, 1, move |_| {
            if count.load(Ordering::SeqCst) == 1 {
                after.store(ended.load(Ordering::SeqCst), Ordering::SeqCst);
            }
            count.fetch_add(1, Ordering::SeqCst);
        });
        sys.deliver();
        assert_eq!(landed.load(Ordering::SeqCst), 1, "the first event");
        assert_eq!(put(&x), PvStat::Ok);
        until_landed(&landed, 2);
        assert!(
            after_the_flnk.load(Ordering::SeqCst),
            "landed inside the put"
        );
    }

    #[test]
    fn a_puts_own_event_lands_after_it_returns() {
        own_event_lands_after_the_put(|x| {
            x.put_no_block(PvType::Double, 1, EpicsValue::Double(2.0))
        });
    }

    #[test]
    fn a_put_callbacks_own_event_lands_after_it_returns() {
        own_event_lands_after_the_put(|x| {
            x.put_callback(PvType::Double, 1, EpicsValue::Double(2.0), |_| {})
        });
    }

    /// The answer of a put that ended later runs on the reactor. While another
    /// callback of its PV runs, as one that waits for the program's lock, it
    /// holds up no other task there.
    #[cfg(tokio_backend)]
    #[test]
    fn the_tasks_behind_a_waiting_put_callback_go_on() {
        let one = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(1)
            .enable_all()
            .build()
            .unwrap();
        let db = one.block_on(async {
            let db = PvDatabase::new();
            let ao = epics_base_rs::server::records::ao::AoRecord::new(0.0);
            db.add_record("g:w", Box::new(ao)).await.unwrap();
            db
        });
        let sys = PvSystem::create(&db);
        let var = PvVar::create(&sys, "g:w", |_| {}).unwrap();
        let (tells, told) = std::sync::mpsc::channel();
        let ended = tells.clone();
        let done: Done = Box::new(move |_| ended.send("the callback").unwrap());
        let id = var
            .accept(PvEventType::Put, PvType::Double, 1, done)
            .unwrap_or_else(|eca| panic!("{eca:?}"));
        let Link::InProcess(link) = &var.link else {
            panic!("in-process");
        };
        let ends_later = async move {
            tokio::task::yield_now().await;
            tokio::spawn(async move { tells.send("the task behind").unwrap() });
            Ok(())
        };
        let next = || told.recv_timeout(fact_budget::FACT_BUDGET);
        var.shared.callback(
            None,
            |_| true,
            || {
                link.complete_put(&var.shared, id, Box::pin(ends_later));
                assert_eq!(next(), Ok("the task behind"));
            },
        );
        assert_eq!(next(), Ok("the callback"));
    }

    /// An event queued for a monitor turned off before it is taken is
    /// dropped, as `db_cancel_event` drops a queued one.
    #[test]
    fn a_queued_event_of_a_monitor_turned_off_is_dropped() {
        let db = served(&["g:e", "g:f"]);
        let sys = PvSystem::create(&db);
        let f = PvVar::create(&sys, "g:f", |_| {}).unwrap();
        let landed = counted(&sys, &f);
        let (_held, release) = hold_cac_event(&sys, &db, "g:e");
        post(&db, "g:f", 2.0);
        assert_eq!(f.monitor_off(), PvStat::Ok);
        release.send(()).unwrap();
        sys.deliver();
        assert_eq!(landed.load(Ordering::SeqCst), 1);
    }

    /// How long a thread is given to reach a lock it then waits on, which
    /// gives no sign.
    const SETTLE: Duration = Duration::from_millis(200);

    /// `call` of `var` on its own thread, its status on the receiver.
    fn spawned(
        var: &Arc<PvVar>,
        call: impl FnOnce(&PvVar) -> PvStat + Send + 'static,
    ) -> std::sync::mpsc::Receiver<PvStat> {
        let (tx, rx) = std::sync::mpsc::channel();
        let var = var.clone();
        std::thread::spawn(move || {
            let _ = tx.send(call(&var));
        });
        rx
    }

    /// Until `fact` holds, or the budget runs out.
    fn until(what: &str, fact: impl Fn() -> bool) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !fact() {
            assert!(std::time::Instant::now() < deadline, "{what}");
            std::thread::yield_now();
        }
    }

    /// The statuses of `calls`, `None` for one not back within the budget,
    /// leaking `held` then, as nothing may join the threads stuck.
    fn returned<T>(calls: Vec<std::sync::mpsc::Receiver<PvStat>>, held: T) -> Vec<Option<PvStat>> {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let statuses: Vec<_> = calls
            .iter()
            .map(|call| {
                call.recv_timeout(deadline.saturating_duration_since(std::time::Instant::now()))
                    .ok()
            })
            .collect();
        if statuses.contains(&None) {
            std::mem::forget(held);
        }
        statuses
    }

    /// `calls` of an in-process var, each waiting in turn on a callback of
    /// the var running, then an event of its monitor waiting behind them:
    /// each returns once the callback does. `CAC-event` is inside the
    /// event's subscription while it waits, so a call that drops the
    /// subscription before letting the callback in would never return.
    fn queued_behind_a_callback_return(calls: &[fn(&PvVar) -> PvStat]) {
        let db = served(&["g:h"]);
        let sys = PvSystem::create(&db);
        let var = Arc::new(PvVar::create(&sys, "g:h", |_| {}).unwrap());
        let (event, events) = std::sync::mpsc::channel();
        var.monitor_on(PvType::Double, 1, move |_| {
            let _ = event.send(());
        });
        sys.deliver();
        events.try_recv().expect("the first event");
        let callback = var.shared.callback.lock();
        let waiting: Vec<_> = calls
            .iter()
            .map(|&call| {
                let call = spawned(&var, call);
                // absence-window: a call waiting on the callback gives no
                // sign; the window also queues it ahead of the next.
                let early = call.recv_timeout(SETTLE);
                assert!(early.is_err(), "returned inside a callback");
                call
            })
            .collect();
        post(&db, "g:h", 1.0);
        // absence-window: `CAC-event` waiting on the callback gives no sign.
        let early = events.recv_timeout(SETTLE);
        assert!(early.is_err(), "an event ran inside a callback");
        drop(callback);
        let statuses = returned(waiting, (var, sys, db));
        assert_eq!(statuses, vec![Some(PvStat::Ok); calls.len()]);
    }

    /// The monitor-off takes the subscription; destroy finds it gone.
    #[test]
    fn monitor_off_then_destroy_behind_a_callback_return() {
        queued_behind_a_callback_return(&[PvVar::monitor_off, PvVar::destroy]);
    }

    #[test]
    fn destroy_behind_a_callback_returns() {
        queued_behind_a_callback_return(&[PvVar::destroy]);
    }

    /// A monitor-off that comes to the slot behind the next monitor-on.
    #[test]
    fn a_late_monitor_off_leaves_the_next_monitors_subscription() {
        let (var, slot) = (var(), MonitorSlot::default());
        var.shared.state.lock().monitor = 6;
        slot.keep(&var.shared, 6, ());
        assert!(slot.take(5).is_none());
        assert!(slot.take(6).is_some());
    }

    /// A monitor-on whose subscription a monitor-off made unused while it
    /// subscribed returns, as does the monitor-off, with `CAC-event` inside
    /// that subscription's first event waiting on the monitor-off; and the
    /// event never runs.
    #[test]
    fn a_monitor_on_turned_off_while_it_subscribes_returns() {
        let db = served(&["g:i"]);
        let sys = PvSystem::create(&db);
        let var = Arc::new(PvVar::create(&sys, "g:i", |_| {}).unwrap());
        let Link::InProcess(link) = &var.link else {
            panic!("g:i is in-process");
        };
        let slot = link.monitor.0.lock();
        let (holds, held) = std::sync::mpsc::channel();
        let (go, goes) = std::sync::mpsc::channel::<()>();
        let off = spawned(&var, move |var| {
            let _cb = var.shared.callback.lock();
            holds.send(()).unwrap();
            let _ = goes.recv();
            var.monitor_off()
        });
        held.recv().unwrap();
        let (event, events) = std::sync::mpsc::channel();
        let on = spawned(&var, move |var| {
            var.monitor_on(PvType::Double, 1, move |_| {
                let _ = event.send(());
            })
        });
        until("monitor_on took its monid", || var.monitor_is_on());
        // absence-window: monitor_on, subscribed, waiting on `slot`, and
        // `CAC-event` inside the first event on the monitor-off's callback
        // lock, give no sign; the window also queues monitor_on ahead of the
        // monitor-off.
        assert!(on.recv_timeout(SETTLE).is_err(), "monitor_on returned");
        go.send(()).unwrap();
        until("monitor_off took the monid", || !var.monitor_is_on());
        drop(slot);
        let statuses = returned(vec![on, off], (var.clone(), sys, db));
        assert_eq!(statuses, [Some(PvStat::Ok); 2]);
        assert!(!var.monitor_is_on());
        assert!(
            events.try_recv().is_err(),
            "an event of the unused subscription ran"
        );
    }

    /// A post made before a state set's wait returns lands before it runs
    /// again, though `CAC-event` hands it over after the wakeup: here the
    /// callback of the post that wakes the state set holds the pass up
    /// 100 ms, as a preemption would.
    #[test]
    fn a_block_takes_in_what_was_posted_before_it_returned() {
        let db = served(&["g:a", "g:b"]);
        let sys = PvSystem::create(&db);
        let posted = Arc::new(AtomicBool::new(false));
        let (wake, woken) = std::sync::mpsc::channel();
        let (wake, first, all_posted) = (Mutex::new(wake), AtomicBool::new(true), posted.clone());
        let _a = sys
            .ctx
            .create_in_process("g:a")
            .unwrap()
            .subscribe(
                type_to_ca(PvType::Double),
                1,
                EventMask::VALUE.bits(),
                move |_| {
                    if !first.swap(false, Ordering::SeqCst) {
                        while !all_posted.load(Ordering::SeqCst) {
                            std::thread::yield_now();
                        }
                        wake.lock().send(()).unwrap();
                        std::thread::sleep(Duration::from_millis(100));
                    }
                },
            )
            .unwrap();
        let b = PvVar::create(&sys, "g:b", |_| {}).unwrap();
        let landed = counted(&sys, &b);
        let poster = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(50));
            for name in ["g:a", "g:b"] {
                post(&db, name, 1.0);
            }
            posted.store(true, Ordering::SeqCst);
        });
        sys.gate().block(0, || woken.recv().unwrap());
        assert_eq!(landed.load(Ordering::SeqCst), 2);
        poster.join().unwrap();
    }

    type OnConnection = Box<dyn Fn(Connection) + Send + Sync>;
    type OnEvent = Box<dyn Fn(CaResult<Snapshot>) + Send + Sync>;

    /// What a [`Scripted`] channel's circuit does with a request.
    enum Circuit {
        Takes,
        /// Keeps its caller waiting, as one with a send backlog does.
        Full,
        Refuses(String),
    }

    /// A network channel that logs each request its circuit takes, and whose
    /// connection handler and monitor callback the test calls, as the
    /// context's network thread calls them.
    struct Scripted {
        name: &'static str,
        log: Log,
        circuit: Mutex<Circuit>,
        changed: Notify,
        waiting: AtomicU32,
        handler: Mutex<Option<Arc<OnConnection>>>,
        monitor: Mutex<Option<Arc<OnEvent>>>,
    }

    impl Scripted {
        fn new(name: &'static str, log: &Log) -> Arc<Scripted> {
            Arc::new(Scripted {
                name,
                log: log.clone(),
                circuit: Mutex::new(Circuit::Takes),
                changed: Notify::new(),
                waiting: AtomicU32::new(0),
                handler: Mutex::default(),
                monitor: Mutex::default(),
            })
        }

        fn circuit(&self, circuit: Circuit) {
            *self.circuit.lock() = circuit;
            self.changed.notify_waiters();
        }

        fn lose_circuit(&self) {
            self.circuit(Circuit::Refuses(CaError::Disconnected.to_string()));
        }

        fn connected(&self, elements: u32) {
            self.tell(Connection::Connected(Connect {
                native_type: DbFieldType::Double,
                element_count: elements,
                access: (true, true),
            }));
        }

        fn tell(&self, state: Connection) {
            let handler = self.handler.lock().clone().expect("a connection handler");
            handler(state);
        }

        /// `n` callers wait for the circuit.
        fn holds(&self, n: u32) {
            until("every caller waits for the circuit", || {
                self.waiting.load(Ordering::SeqCst) == n
            });
        }

        async fn take(&self, request: &str) -> Result<(), String> {
            loop {
                let mut changed = std::pin::pin!(self.changed.notified());
                changed.as_mut().enable();
                match &*self.circuit.lock() {
                    Circuit::Takes => break,
                    Circuit::Full => {}
                    Circuit::Refuses(e) => return Err(e.clone()),
                }
                struct Waits<'a>(&'a AtomicU32);
                impl Drop for Waits<'_> {
                    fn drop(&mut self) {
                        self.0.fetch_sub(1, Ordering::SeqCst);
                    }
                }
                self.waiting.fetch_add(1, Ordering::SeqCst);
                let _waits = Waits(&self.waiting);
                changed.await;
            }
            self.log.lock().push(format!("{request} {}", self.name));
            Ok(())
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

        /// None once the circuit is lost, before its loss is reported.
        fn access(&self) -> (bool, bool) {
            let live = !matches!(&*self.circuit.lock(), Circuit::Refuses(_));
            (live, live)
        }

        fn subscribe_connection(
            &self,
            handler: OnConnection,
        ) -> Result<ClientSubscription, String> {
            *self.handler.lock() = Some(Arc::new(handler));
            Ok(ClientSubscription::new(()))
        }

        async fn issue_get<'s>(&self, _: u16, _: u32, _: &'s mut GetSlot) -> IssuedGet<'s> {
            unreachable!("a sequencer's gets have a callback")
        }

        async fn get_callback(
            &self,
            _: u16,
            _: u32,
            _: AnswerCallback<Snapshot>,
        ) -> Result<(), String> {
            self.take("get").await
        }

        async fn put_callback(&self, _: EpicsValue, _: AnswerCallback<()>) -> Result<(), String> {
            self.take("put").await
        }

        async fn subscribe(
            &self,
            _: u16,
            _: u32,
            _: u16,
            callback: OnEvent,
        ) -> Result<ClientSubscription, String> {
            struct Unsubscribes(Log, &'static str);
            impl Drop for Unsubscribes {
                fn drop(&mut self) {
                    self.0.lock().push(format!("off {}", self.1));
                }
            }
            self.take("on").await?;
            *self.monitor.lock() = Some(Arc::new(callback));
            let unsubscribes = Unsubscribes(self.log.clone(), self.name);
            Ok(ClientSubscription::new(unsubscribes))
        }

        async fn put(&self, _: EpicsValue, _: bool) -> Result<Option<PutCompletion>, String> {
            self.take("put").await.map(|()| None)
        }
    }

    /// The var of `chan`, connected, of the program `sys` is for.
    fn over(sys: &PvSystem, chan: &Arc<Scripted>) -> Arc<PvVar> {
        let var = scripted(sys, chan, Arc::new(|_| {}));
        chan.connected(1);
        Arc::new(var)
    }

    fn scripted(sys: &PvSystem, chan: &Arc<Scripted>, conn: ConnFn) -> PvVar {
        let shared = Arc::new(Shared::new());
        PvVar::network(sys, chan.name.into(), shared, Some(chan.clone()), conn)
    }

    #[test]
    fn a_failed_subscribe_leaves_the_monitor_off_for_the_next_monitor_on() {
        let Some(errlog) = OwnErrlog::rerun() else {
            return;
        };
        let db = served(&[]);
        let sys = PvSystem::create(&db);
        let chan = Scripted::new("x", &Log::default());
        let var = over(&sys, &chan);
        chan.circuit(Circuit::Refuses("refused".into()));
        let lines = errlog.logged("refused", || {
            assert_eq!(var.monitor_on(PvType::TimeDouble, 1, |_| {}), PvStat::Error);
        });
        assert_eq!(lines, [format!("sevr=minor {MONITOR_EXPR}: refused")]);
        assert_eq!(var.message().as_deref(), Some("refused"));
        assert!(!var.monitor_is_on());
        chan.circuit(Circuit::Takes);
        assert_eq!(var.monitor_on(PvType::TimeDouble, 1, |_| {}), PvStat::Ok);
        assert!(var.monitor_is_on(), "retried, not a no-op");
        assert_eq!(*chan.log.lock(), ["on x"]);
    }

    /// A task of a current-thread runtime cannot wait: what it asks of a full
    /// circuit fails, and says so.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_request_that_may_not_wait_fails() {
        let db = served(&[]);
        let sys = PvSystem::create(&db);
        let chan = Scripted::new("x", &Log::default());
        let var = over(&sys, &chan);
        chan.circuit(Circuit::Full);
        assert_eq!(var.monitor_on(PvType::TimeDouble, 1, |_| {}), PvStat::Error);
        let why = "cannot block a current-thread runtime";
        assert!(var.message().unwrap().contains(why), "{:?}", var.message());
        assert!(!var.monitor_is_on());
        assert_eq!(put(&var), PvStat::Error);
        assert!(chan.log.lock().is_empty());
    }

    #[test]
    fn a_refused_put_logs_the_libca_call() {
        let Some(errlog) = OwnErrlog::rerun() else {
            return;
        };
        let db = served(&[]);
        let sys = PvSystem::create(&db);
        let chan = Scripted::new("x", &Log::default());
        let var = over(&sys, &chan);
        chan.circuit(Circuit::Refuses("refused".into()));
        let lines = errlog.logged("refused", || {
            assert_eq!(put(&var), PvStat::Error);
        });
        assert_eq!(
            lines,
            ["sevr=minor ca_array_put(typeToCA(type), count, var->chid, value): refused"]
        );
        assert_eq!(
            var.message().as_deref(),
            Some("Channel write request failed")
        );
    }

    fn put(var: &PvVar) -> PvStat {
        var.put_no_block(PvType::Double, 1, EpicsValue::Double(1.0))
    }

    /// The rule of the request path: a request waits for its own circuit.
    #[test]
    fn a_request_waits_for_no_other_channels_circuit() {
        let db = served(&[]);
        let sys = PvSystem::create(&db);
        let log = Log::default();
        let (slow, good) = (Scripted::new("slow", &log), Scripted::new("good", &log));
        let (to_slow, to_good) = (over(&sys, &slow), over(&sys, &good));
        slow.circuit(Circuit::Full);
        let waits = spawned(&to_slow, put);
        slow.holds(1);
        let get = spawned(&to_good, |var| var.get_callback(PvType::Double, 1, |_| {}));
        let got = returned(vec![get], (to_slow.clone(), to_good.clone()));
        assert_eq!(got, [Some(PvStat::Ok)]);
        assert!(waits.try_recv().is_err(), "the put waits for its circuit");
        slow.circuit(Circuit::Takes);
        assert_eq!(returned(vec![waits], to_slow), [Some(PvStat::Ok)]);
        assert_eq!(*log.lock(), ["get good", "put slow"]);
    }

    /// A caller waits while its circuit is lost: its request is refused, and
    /// never called back, whether the disconnect is told before or after.
    #[test]
    fn a_request_whose_circuit_is_lost_meanwhile_is_refused() {
        let db = served(&[]);
        let sys = PvSystem::create(&db);
        for told_first in [false, true] {
            let log = Log::default();
            let chan = Scripted::new("x", &log);
            let var = over(&sys, &chan);
            chan.circuit(Circuit::Full);
            let asked = log.clone();
            let get = spawned(&var, move |var| {
                var.get_callback(PvType::Double, 1, record(&asked, "get"))
            });
            chan.holds(1);
            let ended = match told_first {
                true => {
                    chan.tell(Connection::Disconnected);
                    chan.lose_circuit();
                    returned(vec![get], var.clone())
                }
                false => {
                    chan.lose_circuit();
                    let ended = returned(vec![get], var.clone());
                    chan.tell(Connection::Disconnected);
                    ended
                }
            };
            assert_eq!(ended, [Some(PvStat::Disconn)]);
            assert!(log.lock().is_empty(), "refused, so never called back");
            assert_eq!(var.message().as_deref(), Some("Virtual circuit disconnect"));
        }
    }

    /// A plain put whose circuit is lost while it waits is a lost put: its
    /// caller is told, where C's `pvPut` returns `pvStatOK`.
    #[test]
    fn a_put_whose_circuit_is_lost_meanwhile_is_refused_as_disconnected() {
        let Some(errlog) = OwnErrlog::rerun() else {
            return;
        };
        let db = served(&[]);
        let sys = PvSystem::create(&db);
        let chan = Scripted::new("x", &Log::default());
        let var = over(&sys, &chan);
        chan.circuit(Circuit::Full);
        let lines = errlog.logged("ca_array_put", || {
            let waits = spawned(&var, put);
            chan.holds(1);
            chan.lose_circuit();
            assert_eq!(returned(vec![waits], var.clone()), [Some(PvStat::Disconn)]);
        });
        let disconnect = Eca::DISCONN.text();
        assert_eq!(lines, [format!("sevr=minor {PUT_EXPR}: {disconnect}")]);
        assert!(chan.log.lock().is_empty());
    }

    /// A lost circuit's channels have no rights and are lost before their
    /// handlers hear of it: a request in between has lost its circuit, as one
    /// after it. A right the server denies on a live one is told as denied.
    #[test]
    fn a_request_is_refused_as_disconnected_before_it_is_as_denied() {
        let db = served(&[]);
        let sys = PvSystem::create(&db);
        let chan = Scripted::new("x", &Log::default());
        let var = over(&sys, &chan);
        let get = |var: &PvVar| var.get_callback(PvType::Double, 1, |_| {});
        let refused = |e: CaError, request: &dyn Fn(&PvVar) -> PvStat| {
            chan.circuit(Circuit::Refuses(e.to_string()));
            (request(&var), var.message().as_deref().map(String::from))
        };
        let told = |stat, eca: Eca| (stat, Some(eca.text().to_string()));

        let lost = || CaError::Disconnected;
        assert_eq!(refused(lost(), &put), told(PvStat::Disconn, Eca::DISCONN));
        assert_eq!(refused(lost(), &get), told(PvStat::Disconn, Eca::DISCONN));
        let no_write = CaError::WriteFailed(ECA_NOWTACCESS);
        assert_eq!(refused(no_write, &put), told(PvStat::Ok, Eca::NOWTACCESS));
        let no_read = CaError::ServerError(ECA_NORDACCESS);
        assert_eq!(refused(no_read, &get), told(PvStat::Error, Eca::NORDACCESS));
        assert!(chan.log.lock().is_empty());
    }

    /// A disconnect reaches the connection handler before a monitor event
    /// the channel calls after it: `pvCaConnectionHandler` runs where the
    /// events do.
    #[test]
    fn a_disconnect_reaches_the_handler_before_the_events_after_it() {
        let db = served(&[]);
        let sys = PvSystem::create(&db);
        let log = Log::default();
        let chan = Scripted::new("x", &log);
        let conn_log = log.clone();
        let conn: ConnFn = Arc::new(move |connect: Option<u32>| {
            conn_log.lock().push(format!("conn {}", connect.is_some()))
        });
        let var = scripted(&sys, &chan, conn);
        chan.connected(1);
        let monitor_log = log.clone();
        let on = var.monitor_on(PvType::Double, 1, move |_| {
            monitor_log.lock().push("monitor".to_string())
        });
        assert_eq!(on, PvStat::Ok);
        let monitor = chan.monitor.lock().clone().expect("a monitor");

        chan.tell(Connection::Disconnected);
        let at = std::time::SystemTime::UNIX_EPOCH;
        monitor(Ok(Snapshot::new(EpicsValue::Double(1.0), 0, 0, at)));
        assert_eq!(*log.lock(), ["conn true", "on x", "conn false", "monitor"]);
    }

    /// `pvCaMonitorHandler` (`pv.c:76-98`) of each event libca calls back:
    /// all but a disconnect and a destroy, which `oldSubscription::exception`
    /// keeps to itself.
    #[test]
    fn a_failed_event_comes_without_a_value_and_with_its_status() {
        use epics_base_rs::error::eca::{ECA_BADTYPE, ECA_INTERNAL};
        let db = served(&[]);
        let sys = PvSystem::create(&db);
        let chan = Scripted::new("x", &Log::default());
        let var = over(&sys, &chan);
        let (tx, rx) = std::sync::mpsc::channel();
        let on = var.monitor_on(PvType::Double, 1, move |ev| {
            assert_eq!((ev.evt, ev.count), (PvEventType::Monitor, 1));
            let message = ev.message.unwrap().to_string();
            tx.send((ev.value.is_some(), ev.status, ev.severity, message))
                .unwrap();
        });
        assert_eq!(on, PvStat::Ok);
        let monitor = chan.monitor.lock().clone().expect("a monitor");
        for (status, stat, severity, message) in [
            (
                ECA_GETFAIL,
                PvStat::Ok,
                PvSevr::Minor,
                "Channel read request failed",
            ),
            (
                ECA_NORDACCESS,
                PvStat::Ok,
                PvSevr::Minor,
                "Read access denied",
            ),
            (
                ECA_BADTYPE,
                PvStat::Error,
                PvSevr::Major,
                "The data type specified is invalid",
            ),
            (
                ECA_INTERNAL,
                PvStat::Error,
                PvSevr::Error,
                "Channel Access Internal Failure",
            ),
        ] {
            monitor(Err(CaError::ServerError(status)));
            let (value, got_stat, got_severity, text) = rx.try_recv().expect(message);
            assert!(!value && text.starts_with(message), "{text}");
            assert_eq!((got_stat, got_severity), (stat, severity), "{message}");
            assert_eq!(var.message().as_deref(), Some(&*text));
        }
        monitor(Err(CaError::ServerError(ECA_DISCONN)));
        monitor(Err(CaError::ServerError(ECA_CHANDESTROY)));
        monitor(Err(CaError::Disconnected));
        assert!(rx.try_recv().is_err());
        let at = std::time::SystemTime::UNIX_EPOCH;
        monitor(Ok(Snapshot::new(EpicsValue::Double(1.0), 0, 0, at)));
        let normal = "Normal successful completion".to_string();
        assert_eq!(rx.try_recv(), Ok((true, PvStat::Ok, PvSevr::None, normal)));
    }

    /// The connection handler is given the element count of the connect
    /// it reports, which a handler that runs after that connection ended
    /// can no longer read from the channel.
    #[test]
    fn a_connect_reaches_the_handler_with_its_own_element_count() {
        let db = served(&[]);
        let sys = PvSystem::create(&db);
        let log = Log::default();
        let chan = Scripted::new("x", &log);
        let conn_log = log.clone();
        let conn: ConnFn = Arc::new(move |connect| conn_log.lock().push(format!("{connect:?}")));
        let _var = scripted(&sys, &chan, conn);
        chan.connected(5);
        chan.tell(Connection::Disconnected);
        assert_eq!(*log.lock(), ["Some(5)", "None"]);
    }

    /// pvGetSync's `pvPut(p, ASYNC)` then `pvGet(x, SYNC)`: the get reads
    /// the record the put processed only if it leaves after the put.
    #[test]
    fn a_request_leaves_after_those_made_before_it_on_other_channels() {
        let db = served(&[]);
        let sys = PvSystem::create(&db);
        let log = Log::default();
        let [p, x] = ["p", "x"].map(|name| over(&sys, &Scripted::new(name, &log)));
        let put = p.put_callback(PvType::Double, 1, EpicsValue::Double(1.0), |_| {});
        assert_eq!(put, PvStat::Ok);
        assert_eq!(x.get_callback(PvType::Double, 1, |_| {}), PvStat::Ok);
        assert_eq!(*log.lock(), ["put p", "get x"]);
    }

    #[test]
    fn a_create_failure_logs_the_libca_call() {
        let Some(errlog) = OwnErrlog::rerun() else {
            return;
        };
        let sys = PvSystem::create(&PvDatabase::new());
        let lines = errlog.logged("ca_create_channel", || {
            assert!(PvVar::create(&sys, "SEQ:X", |_| {}).is_err());
        });
        assert_eq!(
            lines,
            [format!(
                "sevr=major ca_create_channel(name, pvCaConnectionHandler, var, \
                 CA_PRIORITY_DEFAULT, &var->chid): {NO_CONTEXT}"
            )]
        );
    }

    #[test]
    fn a_failed_request_reports_its_own_direction() {
        let var = var();
        var.shared.state.lock().connected = true;
        let log = Log::default();
        let get = accept(&var, PvEventType::Get, &log, "get");
        let put = accept(&var, PvEventType::Put, &log, "put");
        var.shared.complete(get, Err("x".into()));
        var.shared.complete(put, Err("x".into()));
        assert_eq!(
            *log.lock(),
            [
                "get Error Minor Channel read request failed",
                "put Error Minor Channel write request failed",
            ]
        );
    }

    #[test]
    fn a_callback_may_destroy_its_own_channel() {
        let var = var();
        let shared = var.shared.clone();
        shared.callback(
            None,
            |_| true,
            move || {
                assert_eq!(var.monitor_off(), PvStat::Ok);
                assert_eq!(var.destroy(), PvStat::Ok);
            },
        );
        assert!(shared.state.lock().closed);
    }

    #[test]
    fn monitor_on_while_on_is_a_no_op() {
        let db = served(&[]);
        let sys = PvSystem::create(&db);
        let log = Log::default();
        let var = over(&sys, &Scripted::new("x", &log));
        assert_eq!(var.monitor_on(PvType::TimeDouble, 1, |_| {}), PvStat::Ok);
        assert_eq!(var.monitor_on(PvType::TimeDouble, 1, |_| {}), PvStat::Ok);
        assert_eq!(var.monitor_off(), PvStat::Ok);
        assert_eq!(var.monitor_off(), PvStat::Ok);
        assert_eq!(var.monitor_on(PvType::TimeDouble, 1, |_| {}), PvStat::Ok);
        assert_eq!(*log.lock(), ["on x", "off x", "on x"]);
    }

    #[test]
    fn a_refused_request_queues_nothing_and_drops_its_callback() {
        let var = var();
        let called = Arc::new(AtomicBool::new(false));
        let c = called.clone();
        let get = var.get_callback(PvType::TimeDouble, 1, move |_| {
            c.store(true, Ordering::SeqCst)
        });
        assert_eq!(get, PvStat::Disconn);
        assert_eq!(var.message().as_deref(), Some("Virtual circuit disconnect"));
        let c = called.clone();
        let put = var.put_callback(PvType::Double, 1, EpicsValue::Double(1.0), move |_| {
            c.store(true, Ordering::SeqCst)
        });
        assert_eq!(put, PvStat::Disconn);
        assert_eq!(
            var.put_no_block(PvType::Double, 1, EpicsValue::Double(1.0)),
            PvStat::Disconn
        );
        assert_eq!(Arc::strong_count(&called), 1, "both callbacks dropped");
        assert!(!called.load(Ordering::SeqCst));
        assert_eq!(var.count(), 0);
    }

    #[test]
    fn a_request_after_destroy_fails() {
        let var = var();
        assert_eq!(var.destroy(), PvStat::Ok);
        let log = Log::default();
        assert_eq!(
            var.get_callback(PvType::TimeDouble, 1, record(&log, "get")),
            PvStat::Error
        );
        assert_eq!(var.message().as_deref(), Some("Invalid channel identifier"));
        assert_eq!(
            var.put_callback(
                PvType::Double,
                1,
                EpicsValue::Double(1.0),
                record(&log, "put")
            ),
            PvStat::Error
        );
        assert_eq!(
            var.put_no_block(PvType::Double, 1, EpicsValue::Double(1.0)),
            PvStat::Error
        );
        assert_eq!(var.monitor_on(PvType::TimeDouble, 1, |_| {}), PvStat::Error);
        // One that passed the checks before the destroy is refused too.
        assert!(matches!(
            var.accept(
                PvEventType::Get,
                PvType::TimeDouble,
                1,
                record(&log, "late")
            ),
            Err(Eca::BADCHID)
        ));
        assert!(log.lock().is_empty());
    }

    #[test]
    fn pv_size_n_counts_the_first_element_in_the_struct() {
        assert_eq!(pv_size_n(PvType::TimeChar, 0), 16);
        assert_eq!(pv_size_n(PvType::TimeChar, 1), 16);
        assert_eq!(pv_size_n(PvType::TimeChar, 4), 19);
        assert_eq!(pv_size_n(PvType::Short, 3), 6);
        assert_eq!(pv_size_n(PvType::TimeDouble, 2), 32);
        assert_eq!(pv_size_n(PvType::TimeString, 2), 92);
    }

    #[test]
    fn the_time_is_past_the_epics_epoch() {
        // 2020-01-01 is 946_684_800 s past 1990-01-01.
        assert!(pv_time_get_current_double() > 946_684_800.0);
    }
}
