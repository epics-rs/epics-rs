use std::num::NonZeroU64;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

use crate::error::{CaError, DbResult, DbStatus};
use crate::server::database::filters::FilterChain;
use crate::server::event_queue::{
    AttachId, DeliveryContext, EventReader, EventSink, EventUser, PostBurst, PostOutcome, RowOwner,
    SubscriberList, TryRecvError, no_context,
};
use crate::server::record::{AlarmAck, ProcessCompletion};
use crate::server::snapshot::{
    Contract, ControlInfo, DisplayInfo, EnumInfo, PropertySupport, PutShape, Snapshot,
    put_converted, retyped, told_type,
};
use crate::types::{DbFieldType, EpicsValue, RecordName, WallTime};

/// Why a monitor was not installed. C `db_add_event` returns NULL for both and
/// each caller prints its own line, so the reason is handed back, not logged.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SubscribeRefused {
    /// No such record or PV, or it was destroyed.
    NoRecord,
    /// The per-PV subscriber cap (`EPICS_CAS_MAX_SUBSCRIBERS_PER_PV`).
    CapReached,
    /// C `dbChannelCreate` found no such field (`pvNameLookup`,
    /// `dbChannel.c:460-462`), or a `$` on a field that is neither a string
    /// nor a link (`:500-503`).
    FieldNotFound,
    /// C `dbChannelCreate`'s `chf_parse` stopped on the filter suffix
    /// (`dbChannel.c:513-516`), having printed C's line.
    BadFilter,
}

/// A reader's drop unlinks its monitor, so the post walks live rows only.
impl RowOwner for ProcessVariable {
    fn remove_row(&self, id: AttachId) {
        drop(self.remove_subscriber(id));
    }
}

/// A destroyed PV's closed list refuses as a missing PV does.
impl From<crate::server::event_queue::Closed> for SubscribeRefused {
    fn from(_: crate::server::event_queue::Closed) -> Self {
        Self::NoRecord
    }
}

/// Per-PV subscriber cap. Default 1024 — comfortably above
/// any realistic dashboard fan-out, small enough to bound the
/// per-PV `Vec<Subscriber>` under abuse. Override via
/// `EPICS_CAS_MAX_SUBSCRIBERS_PER_PV`. A server reads it once, when it is
/// built, and hands the copy to every [`EventUser`] it makes.
pub fn max_subscribers_per_pv() -> usize {
    crate::runtime::env::get_lossy("EPICS_CAS_MAX_SUBSCRIBERS_PER_PV")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(1024)
        .max(8)
}

/// Process-global counter of monitor events the subscriber never observed
/// because a later post replaced them in the event queue — C `evSubscrip
/// ::nreplace` (`dbEvent.c:821`), summed over every monitor. Covers both
/// `ProcessVariable` and `RecordInstance` posts, because both reach the queue
/// through the single [`EventSink::post`] owner.
///
/// read via [`dropped_monitor_events`]. That reader is not yet
/// wired to a live scrape surface — the `/queues` admin endpoint
/// currently renders configured limits only, not this counter — so do
/// not assume the value is observable through an endpoint until that
/// wiring lands.
static DROPPED_MONITOR_EVENTS: AtomicU64 = AtomicU64::new(0);

/// Read the cumulative count of dropped monitor events. Intended for
/// introspection / metrics; see `DROPPED_MONITOR_EVENTS` for the
/// current wiring status.
pub fn dropped_monitor_events() -> u64 {
    DROPPED_MONITOR_EVENTS.load(Ordering::Relaxed)
}

/// Identity of the client driving a `WriteHook` invocation. Carries
/// the user/host/peer fields the CA TCP handler already tracks for
/// audit + access security, so a proxy hook (gateway, ACL filter,
/// putlog) can make decisions without re-deriving them.
#[derive(Debug, Clone, Default)]
pub struct WriteContext {
    /// CA `CLIENT_NAME` username as the client sent it, or empty if unknown.
    pub user: Vec<u8>,
    /// CA `HOST_NAME` bytes as the client sent them (or the peer IP), used
    /// for ACF matching against `HAG(...)` groups.
    pub host: Vec<u8>,
    /// Raw `peer.ip():peer.port()` string, retained for audit/log use.
    pub peer: String,
}

/// A client write to a simple PV. pcas hands both kinds to `casPV::write`
/// as one gdd and its application type tells them apart (`gddDbrToAit`,
/// casStrmClient.cc:2499-2520).
#[derive(Debug, Clone, PartialEq)]
pub enum PvWrite {
    /// A put of the value.
    Value(EpicsValue),
    /// `DBR_PUT_ACKT` / `DBR_PUT_ACKS`, with the buffer the client sent in
    /// its wire carrier (`Short`).
    AlarmAck(AlarmAck, EpicsValue),
}

impl From<EpicsValue> for PvWrite {
    fn from(value: EpicsValue) -> Self {
        Self::Value(value)
    }
}

/// Async hook invoked by client-originated writes (CA `caput`, CA
/// `WRITE_NOTIFY`) before the PV's local value is set. Used by the CA
/// gateway and similar proxies to forward writes upstream instead of
/// landing them in the local `ProcessVariable`.
///
/// The hook receives the proposed write plus a [`WriteContext`]
/// identifying the client, and must return either:
/// * `Ok(forward)` — the write was accepted, and [`WriteForward`] sends it
///   (e.g. upstream). The caller does NOT update the local `value` field —
///   the subsequent upstream-monitor event is expected to do that. This
///   matches CA-gateway semantics where the cached value reflects
///   reality after the round-trip.
/// * `Err(status)` — the write was refused with the status a pcas `write()`
///   returns, which the client is answered with (casStrmClient.cc:1088-1096,
///   1180-1187). The hook itself decides whether to update local state on
///   rejection.
///
/// The CA server awaits the hook's future, and then the [`WriteForward`]'s,
/// inside the circuit's dispatch, so neither may wait for a remote party's
/// answer.
///
/// The hook is consulted only on the client → server path. Internal
/// callers (`ProcessVariable::set`, `put_pv_and_post`) bypass it so
/// the upstream-monitor forwarder can update local state without
/// recursing into itself.
///
/// ## Stale-local hazard
///
/// "Hook returns `Ok` → caller does NOT update local value" assumes
/// the upstream will emit a monitor event reflecting the new value.
/// EPICS records can violate that assumption: PP=NO fields,
/// PUT-only fields (e.g. `.PROC`), and records configured to suppress
/// monitor events on identical values. In those cases the shadow
/// PV remains at its pre-put value indefinitely — caput appears to
/// succeed but `caget` afterwards returns the old value.
///
/// Hook implementors who target such records SHOULD update the local
/// `ProcessVariable` themselves on `Ok` — typically by invoking
/// `pv.set(new_value).await` AFTER the upstream put-ack, accepting
/// the cost of one local mutation per put. The base hook contract
/// stays "do nothing on Ok" because most monitor-driven shadows
/// (the CA gateway's primary use case) WILL receive a monitor event
/// and updating locally would race with it.
///
/// ## Reentrancy
///
/// The TCP write path clones the hook `Arc` and releases the read
/// guard BEFORE invoking it, so a hook that calls
/// `pv.set_write_hook(...)` to swap itself does not deadlock. A hook
/// that calls `pv.set(...)` reentrantly is allowed but defeats the
/// "let the upstream-monitor update local state" contract — the
/// reentrant `set` will be silently overwritten by the next
/// upstream event.
pub type WriteHook = Arc<
    dyn Fn(
            PvWrite,
            WriteContext,
        ) -> std::pin::Pin<
            Box<dyn std::future::Future<Output = Result<WriteForward, DbStatus>> + Send>,
        > + Send
        + Sync,
>;

/// Sends a write a [`WriteHook`] accepted: the write is on its way when the
/// future it returns resolves, which may first wait for an upstream
/// circuit's send backlog to drain, as libca's `ca_array_put` waits
/// (`ca_client_context.cpp:798-820`) where C ca-gateway calls it inline.
/// `Some(done)` sends it as a put callback and ends `done` when upstream
/// answers; `None` sends a plain write, whose completion nothing reports —
/// C `ca_array_put_callback` and `ca_array_put`. `Err` is a write that could
/// not be sent; a put callback's `done`, dropped with it, posts the failure.
pub type WriteForward = Box<dyn FnOnce(Option<WriteDone>) -> ForwardSent + Send>;

/// The future a [`WriteForward`] returns.
pub type ForwardSent =
    std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), CaError>> + Send>>;

/// A [`WriteForward`] whose `send` has sent the write when it returns.
pub fn forward_at_once(
    send: impl FnOnce(Option<WriteDone>) -> Result<(), CaError> + Send + 'static,
) -> WriteForward {
    Box::new(move |done| Box::pin(std::future::ready(send(done))))
}

/// ca-gateway `maxSimlWriteIO` (gateVc.h:248).
const MAX_SIMUL_WRITE_IO: usize = 100;

/// A put callback a [`WriteForward`] sent and upstream has not answered,
/// one of ca-gateway's `pendWio`. It leaves the count and posts its status
/// when it ends (`putCB` → `postIOCompletion`, gateVc.cc:1519-1533).
pub struct WriteDone {
    done: Option<crate::runtime::sync::oneshot::Sender<DbResult>>,
    io: Arc<WriteIo>,
}

impl WriteDone {
    fn start(io: &Arc<WriteIo>, done: crate::runtime::sync::oneshot::Sender<DbResult>) -> Self {
        io.in_flight.fetch_add(1, Ordering::SeqCst);
        Self {
            done: Some(done),
            io: io.clone(),
        }
    }

    /// Post `S_casApp_success`.
    pub fn succeed(mut self) {
        self.post(Ok(()));
    }

    /// Post `status`. Dropped without either, it posts `-1`, the failure
    /// `gatePvData::put` returns (gatePv.cc:1142-1146).
    pub fn fail(mut self, status: DbStatus) {
        self.post(Err(status));
    }

    fn post(&mut self, status: DbResult) {
        if let Some(done) = self.done.take() {
            // Left before the post, so a write the post wakes finds the room.
            self.io.in_flight.fetch_sub(1, Ordering::SeqCst);
            self.io.post(done, status);
        }
    }
}

impl Drop for WriteDone {
    fn drop(&mut self) {
        self.post(Err(DbStatus::FAILED));
    }
}

/// A write the PV postponed, pcas `S_casApp_postponeAsyncIO`: the client
/// waits on the PV's `ioBlockedList` until an IO on it ends, then runs the
/// request again (casPVI.cc:422-433, casStreamOS.cc:255-283).
pub struct IoBlocked(tokio::sync::watch::Receiver<()>);

impl IoBlocked {
    /// Resolves once an IO on the PV has ended since the write was
    /// postponed. Cancel-safe.
    pub async fn signalled(&mut self) {
        let _ = self.0.changed().await;
    }
}

/// How a simple PV took a client write.
pub enum PutStarted {
    /// Taken, and done when `ProcessCompletion` reports.
    Started(ProcessCompletion),
    /// Taken as write IO, which posts its status when it ends.
    Posted(WriteEnd),
    /// Not taken: the write failed at once with this status, as a pcas
    /// `write()` returns one (casStrmClient.cc:1088-1096).
    Failed(DbStatus),
    /// Not taken: run the request again once the PV signals.
    Postponed(IoBlocked),
}

/// The status a simple PV's write IO posts when it ends, pcas
/// `casAsyncIOI::postIOCompletion`. One the PV dropped un-sent, at a
/// destroy, ends canceled as `~gateVcData` posts it (gateVc.cc:426-433).
/// Cancel-safe.
///
/// Dropping it is pcas `uninstallIO`, which signals the writes postponed on
/// the PV (casPVI.cc:422-433), so the holder drops it only after it answers
/// the status: `cbFuncAsyncIO` queues the response first
/// (casAsyncWriteIOI.cpp:50-63). One dropped before the status is posted
/// leaves the signal to the post.
pub struct WriteEnd {
    state: WriteEndState,
    io: Arc<WriteIo>,
}

enum WriteEndState {
    Pending(crate::runtime::sync::oneshot::Receiver<DbResult>),
    Ended(DbResult),
}

impl WriteEnd {
    fn pending(
        posted: crate::runtime::sync::oneshot::Receiver<DbResult>,
        io: &Arc<WriteIo>,
    ) -> Self {
        Self {
            state: WriteEndState::Pending(posted),
            io: io.clone(),
        }
    }

    /// The posted status, once it is.
    pub fn try_end(&mut self) -> Option<DbResult> {
        use crate::runtime::sync::oneshot::error::TryRecvError;
        if let WriteEndState::Pending(posted) = &mut self.state {
            let status = match posted.try_recv() {
                Ok(status) => status,
                Err(TryRecvError::Closed) => Err(DbStatus::CANCELED_ASYNC_IO),
                Err(TryRecvError::Empty) => return None,
            };
            self.state = WriteEndState::Ended(status);
        }
        match self.state {
            WriteEndState::Ended(status) => Some(status),
            WriteEndState::Pending(_) => None,
        }
    }
}

impl Drop for WriteEnd {
    fn drop(&mut self) {
        let ended = match &mut self.state {
            WriteEndState::Ended(_) => true,
            WriteEndState::Pending(posted) => {
                // A post after the close fails, and signals itself.
                posted.close();
                posted.try_recv().is_ok()
            }
        };
        if ended {
            self.io.signal();
        }
    }
}

impl std::future::Future for WriteEnd {
    type Output = DbResult;

    fn poll(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<DbResult> {
        if let WriteEndState::Pending(posted) = &mut self.state {
            let status = std::task::ready!(std::pin::Pin::new(posted).poll(cx))
                .unwrap_or(Err(DbStatus::CANCELED_ASYNC_IO));
            self.state = WriteEndState::Ended(status);
        }
        match self.state {
            WriteEndState::Ended(status) => std::task::Poll::Ready(status),
            WriteEndState::Pending(_) => std::task::Poll::Pending,
        }
    }
}

/// One vc's write IO: ca-gateway's `nrWio` and `pendWio`, and the pcas
/// `ioBlockedList` a write postponed on their count waits on.
struct WriteIo {
    /// The requests not yet sent. Only [`ProcessVariable::forward_write`]
    /// and [`ProcessVariable::read_with`] add, and only the PV's sender
    /// ([`WriteIo::send_held`]), [`ProcessVariable::destroy`] and a read's
    /// [`ReadAsker`] take, each under this lock.
    held: parking_lot::Mutex<Held>,
    /// `pendWio`: one per [`WriteDone`] not yet posted, added only under
    /// `held`.
    in_flight: std::sync::atomic::AtomicUsize,
    /// How many [`WriteMark`]s were given out: a read sent after a look at
    /// this is behind what those tell of.
    marked: std::sync::atomic::AtomicUsize,
    /// How many of `marked` the stored value is known to be behind.
    shown: std::sync::atomic::AtomicUsize,
    /// `ioBlockedList`, signalled only by the last of an IO's post and its
    /// [`WriteEnd`].
    unblocked: tokio::sync::watch::Sender<()>,
}

/// What a PV has to serve its clients with.
#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum Serving {
    /// Nothing yet: reads, writes and monitors all wait.
    Nothing,
    /// Its source, not a value: writes go through and a read hook answers
    /// GETs, while a GET without one and the monitors wait.
    Source,
    /// The value it was made with or its source gave.
    Value,
}

/// The writes a PV has not sent and the reads for its [`ReadForward`], in
/// arrival order, so a client's read is sent behind the writes it made
/// first. They are held while the PV serves [`Serving::Nothing`] and while its
/// sender runs, so one made then goes behind them: `requests` is empty unless
/// one of the two holds.
#[derive(Default)]
struct Held {
    /// By their places in the line.
    requests: std::collections::BTreeMap<u64, HeldRequest>,
    /// The place of the next one.
    next: u64,
    /// `nrWio.count()`: how many of `requests` are writes.
    writes: usize,
    /// The sender of the held requests still runs.
    sending: bool,
}

enum HeldRequest {
    Write(DeferredWrite),
    Read(HeldRead),
}

impl Held {
    /// Whether a request made now goes behind the held ones.
    fn holds(&self, serving: Serving) -> bool {
        serving == Serving::Nothing || self.sending
    }

    /// Whether a sender is to be started for the held requests, which counts
    /// as running from here.
    fn start_sending(&mut self) -> bool {
        let start = !self.sending && !self.requests.is_empty();
        self.sending |= start;
        start
    }

    fn push(&mut self, request: HeldRequest) {
        self.writes += usize::from(matches!(request, HeldRequest::Write(_)));
        self.requests.insert(self.next, request);
        self.next += 1;
    }

    /// Hold `read` in the line of `io`, unless nobody asks for it any more.
    fn push_read(&mut self, read: HeldRead, io: &Arc<WriteIo>) {
        if read.read.done.waits_in(io, self.next) {
            self.push(HeldRequest::Read(read));
        }
    }

    fn pop(&mut self) -> Option<HeldRequest> {
        let (_, request) = self.requests.pop_first()?;
        self.writes -= usize::from(matches!(request, HeldRequest::Write(_)));
        Some(request)
    }

    fn take(&mut self) -> std::collections::BTreeMap<u64, HeldRequest> {
        self.writes = 0;
        std::mem::take(&mut self.requests)
    }
}

impl ReadLine for WriteIo {
    fn leave(&self, place: u64) {
        let left = self.held.lock().requests.remove(&place);
        drop(left);
    }
}

impl WriteIo {
    /// The PV's sender: each held request in turn, each sent once the one
    /// before it is, as ca-gateway's `flushAsyncWriteQueue` puts the writes
    /// in order (gateVc.cc:984-1012). It ends when it finds none held.
    async fn send_held(self: Arc<Self>) {
        loop {
            let send = {
                let mut held = self.held.lock();
                match held.pop() {
                    Some(HeldRequest::Write(write)) => Ok(write.start(&self)),
                    Some(HeldRequest::Read(held)) => Err(held),
                    None => {
                        held.sending = false;
                        return;
                    }
                }
            };
            match send {
                Ok(write) => write.await,
                Err(held) => held.send().await,
            }
        }
    }

    /// `ioBlockedList::signal`.
    fn signal(&self) {
        self.unblocked.send_modify(|()| {});
    }

    /// Post a write IO's `status` to its [`WriteEnd`], which signals once
    /// answered; one already dropped leaves it to this post.
    fn post(&self, done: crate::runtime::sync::oneshot::Sender<DbResult>, status: DbResult) {
        if done.send(status).is_err() {
            self.signal();
        }
    }
}

/// read/write access decision for a gateway shadow PV,
/// evaluated for a specific downstream `(user, host)`. Mirrors the CA
/// access-rights model the server reports to the client and gates
/// reads on.
///
/// Access security levels are ordered, and write includes read: `write`
/// without `read` is no level, and the server grants nothing for it.
#[derive(Debug, Clone, Copy)]
pub struct AccessDecision {
    /// Client may GET / MONITOR (`EVENT_ADD`) the PV.
    pub read: bool,
    /// Client may PUT (`WRITE` / `WRITE_NOTIFY`) the PV, if `read` is set too.
    pub write: bool,
}

/// per-PV access hook installed by a proxy (the CA
/// gateway) so the CA server routes a shadow PV's access-rights
/// decision through the proxy's own ACF instead of the server's.
/// Given the downstream client's `(user, host)`, it returns the
/// [`AccessDecision`].
///
/// Symmetric to [`WriteHook`]: the gateway captures its single
/// `ArcSwap<AccessConfig>` and the PV's `.pvlist` ASG/ASL in the
/// closure, so `compute_access` reports access rights and gates reads
/// with the same `can_read` / `can_write` the write hook uses — one
/// ACF authority, no second copy to keep in sync. The hook is
/// synchronous (it only reads an in-memory `ArcSwap`, no `.await`); the
/// server consults it at `CREATE_CHAN` and on access-rights
/// re-evaluation.
pub type AccessHook = Arc<dyn Fn(&[u8], &[u8]) -> AccessDecision + Send + Sync>;

/// per-PV read hook consulted by the CA server's one-shot GET path
/// (`CA_PROTO_READ` / `CA_PROTO_READ_NOTIFY`) when set. A bare PV serves
/// reads straight from its stored value cell; a proxy (the CA gateway in
/// its no-cache mode) installs this hook so each downstream GET is
/// satisfied by a *fresh* upstream fetch instead of the last cached
/// value. Mirrors C ca-gateway `-no_cache`, where a connected channel
/// with caching disabled forwards every read as a fresh
/// `ca_array_get_callback()` to the IOC (`gateVc.cc:1361-1369`) rather
/// than returning `vc->eventData()`.
///
/// The hook is given the DBR type the client asked for and returns a full
/// [`Snapshot`] with all an answer of that type shows: the fresh value
/// *together with* its upstream alarm, the timestamp for the types that carry
/// one, and the display/control/enum metadata for a `DBR_GR_*` or
/// `DBR_CTRL_*`, as C ca-gateway reads its control type for those and its
/// time type for the others (`gatePv.cc:943-1000`). What the snapshot leaves
/// `None` is filled from the PV's own metadata.
///
/// The hook is async (it performs an upstream get) and fallible: on
/// `Err` the server surfaces the failure to the client (`ECA_GETFAIL`)
/// exactly as the IOC's own get-callback error would propagate. Only the
/// GET path consults it ([`ProcessVariable::read_snapshot`]); monitor
/// fan-out, the initial monitor event, and access-rights re-posts keep
/// serving the stored snapshot, so a no-cache PV still backs a downstream
/// monitor with its upstream subscription's events.
///
/// `None` (the default) leaves the read path byte-for-byte unchanged for
/// every record-backed and cached PV — the hook is purely additive.
pub type ReadHook = Arc<
    dyn Fn(
            u16,
        )
            -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<Snapshot, CaError>> + Send>>
        + Send
        + Sync,
>;

/// A [`ReadHook`] whose source also posts this PV's monitor events, and so
/// answers each read itself, in the place its value has among them: C's
/// `gatePvData::getTimeCB` answers from the thread that runs `eventCB`
/// (gatePv.cc:1757-1830). It is given the DBR type and the [`ReadDone`] to
/// answer. The read has its place in the source's send order from the first
/// poll of the future, and is sent when that resolves.
pub type ReadForward = Arc<dyn Fn(u16, ReadDone) -> ReadSent + Send + Sync>;

/// The future a [`ReadForward`] returns.
pub type ReadSent = std::pin::Pin<Box<dyn std::future::Future<Output = ()> + Send>>;

/// Something a client knows of its write to a PV, which the PV's stored value
/// may not show yet ([`ProcessVariable::mark_write`]). A later mark is the
/// greater.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct WriteMark(usize);

/// The answer owed to one read of a PV ([`ProcessVariable::read_with`]), as
/// whoever is to give it holds it. Dropped without one, it answers
/// [`CaError::Disconnected`]; the PV's own destruction alone leaves it
/// unanswered. A read whose [`ReadAsker`] is gone has nobody to answer, but
/// its value still tells the PV what it shows
/// ([`ProcessVariable::refresh_with`]).
pub struct ReadDone {
    owed: Arc<ReadOwed>,
    refreshes: Option<Refresh>,
}

/// What a value read anew is behind: the first `behind` of `writes.marked`.
struct Refresh {
    writes: Arc<WriteIo>,
    behind: usize,
}

/// The asker's end of a read. A read lives no longer than this: dropped, it
/// takes the read out of the line it waits in, sent or not, and what has yet
/// to come of it is dropped on arrival. The caller holds no lock.
#[must_use = "dropping it takes the read back"]
pub struct ReadAsker(Arc<ReadOwed>);

/// A line that reads wait in, each at a place of its own.
pub trait ReadLine: Send + Sync {
    /// Nobody asks for the read at `place` any more: let go of all that is
    /// kept for it. It may have left the line.
    fn leave(&self, place: u64);
}

/// `None` once the read is answered or taken back. Lock order: a
/// [`ReadLine`]'s lock, then this one, under which no other is taken.
struct ReadOwed(parking_lot::Mutex<Option<Owed>>);

struct Owed {
    done: Box<dyn FnOnce(Result<Snapshot, CaError>) + Send>,
    line: Option<(std::sync::Weak<dyn ReadLine>, u64)>,
}

impl ReadOwed {
    fn end(&self) -> Option<Owed> {
        self.0.lock().take()
    }
}

impl ReadDone {
    /// A read that `done` is to be called for, and the end its asker keeps.
    pub fn new(done: impl FnOnce(Result<Snapshot, CaError>) + Send + 'static) -> (Self, ReadAsker) {
        let owed = Arc::new(ReadOwed(parking_lot::Mutex::new(Some(Owed {
            done: Box::new(done),
            line: None,
        }))));
        let done = Self {
            owed: owed.clone(),
            refreshes: None,
        };
        (done, ReadAsker(owed))
    }

    /// The answer as a future, which is the read's asker.
    fn to_wait_for() -> (
        Self,
        impl std::future::Future<Output = Result<Snapshot, CaError>> + Send + 'static,
    ) {
        let (answer, answered) = crate::runtime::sync::oneshot::channel();
        let (done, asker) = Self::new(move |result| {
            let _ = answer.send(result);
        });
        let answered = async move {
            let _asker = asker;
            answered.await.unwrap_or(Err(CaError::Disconnected))
        };
        (done, answered)
    }

    /// Answer the read, on this thread: a CA server appends the reply to the
    /// client's send buffer here, so the caller holds no lock of a record or
    /// of a PV.
    pub fn answer(self, result: Result<Snapshot, CaError>) {
        if let (Ok(_), Some(refresh)) = (&result, &self.refreshes) {
            let shown = &refresh.writes.shown;
            shown.fetch_max(refresh.behind, Ordering::SeqCst);
        }
        self.complete(result);
    }

    fn complete(&self, result: Result<Snapshot, CaError>) {
        if let Some(owed) = self.owed.end() {
            (owed.done)(result);
        }
    }

    /// The read is about to wait at `place` in `line`, whose lock the caller
    /// holds until it does, so that an asker who leaves meanwhile finds it
    /// there. `false`, if the asker has left.
    pub fn waits_in<L: ReadLine + 'static>(&self, line: &Arc<L>, place: u64) -> bool {
        match &mut *self.owed.0.lock() {
            Some(owed) => {
                owed.line = Some((Arc::downgrade(line) as _, place));
                true
            }
            None => false,
        }
    }

    fn is_asked_for(&self) -> bool {
        self.owed.0.lock().is_some()
    }

    fn leave_unanswered(self) {
        drop(self.owed.end());
    }

    /// Have `map` applied to the answer first.
    fn map(
        &self,
        map: impl FnOnce(Result<Snapshot, CaError>) -> Result<Snapshot, CaError> + Send + 'static,
    ) {
        let mut state = self.owed.0.lock();
        *state = state.take().map(|Owed { done, line }| Owed {
            done: Box::new(move |result| done(map(result))),
            line,
        });
    }
}

impl Drop for ReadDone {
    fn drop(&mut self) {
        self.complete(Err(CaError::Disconnected));
    }
}

impl Drop for ReadAsker {
    fn drop(&mut self) {
        if let Some(Owed { line, .. }) = self.0.end()
            && let Some((line, place)) = line
            && let Some(line) = line.upgrade()
        {
            line.leave(place);
        }
    }
}

/// Where a PV's reads go that its own value does not answer.
#[derive(Clone)]
enum ReadSource {
    Fetch(ReadHook),
    Forward(ReadForward),
}

/// What a server opened on a PV, for [`AttachHook`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Attach {
    /// A client's channel.
    Channel,
    /// A client's monitor, selecting the `DBE_*` events in `mask`.
    Monitor { mask: u16 },
}

/// What a server holds while what it opened on a PV stays open: dropping it
/// is the close, so every way a channel or monitor ends — a clear, a cancel,
/// the PV's destruction, the circuit going — closes it exactly once.
pub type Attached = Box<dyn std::any::Any + Send + Sync>;

/// Per-PV hook a server calls as it opens a channel or a monitor on the PV,
/// as C pcas asks a PV for each channel (`casPV::createChannel`) and tells
/// it of its first and last monitor (`interestRegister` / `interestDelete`).
/// The CA gateway counts its downstream attachments with it: a shadow PV is
/// `Active` while it has a channel (gatePv.cc:384-405, 433-447), and in
/// no-cache mode holds its upstream monitors while it has monitors
/// (gateVc.cc:1192-1204).
pub type AttachHook = Arc<dyn Fn(Attach) -> Attached + Send + Sync>;

/// C `union native_value` (`db_field_log.h:42-53`): one scalar no wider than
/// 8 bytes, with its type. `DB_EVENT_LOG_STRINGS` is undefined, so a string
/// is never one.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum NativeValue {
    Short(i16),
    Float(f32),
    Enum(u16),
    Char(u8),
    Long(i32),
    Double(f64),
    Int64(i64),
    UInt64(u64),
    UShort(u16),
    ULong(u32),
    UChar(u8),
}

impl NativeValue {
    fn of(value: &EpicsValue) -> Option<Self> {
        Some(match *value {
            EpicsValue::Short(v) => Self::Short(v),
            EpicsValue::Float(v) => Self::Float(v),
            EpicsValue::Enum(v) => Self::Enum(v),
            EpicsValue::Char(v) => Self::Char(v),
            EpicsValue::Long(v) => Self::Long(v),
            EpicsValue::Double(v) => Self::Double(v),
            EpicsValue::Int64(v) => Self::Int64(v),
            EpicsValue::UInt64(v) => Self::UInt64(v),
            EpicsValue::UShort(v) => Self::UShort(v),
            EpicsValue::ULong(v) => Self::ULong(v),
            EpicsValue::UChar(v) => Self::UChar(v),
            _ => return None,
        })
    }

    fn value(self) -> EpicsValue {
        match self {
            Self::Short(v) => EpicsValue::Short(v),
            Self::Float(v) => EpicsValue::Float(v),
            Self::Enum(v) => EpicsValue::Enum(v),
            Self::Char(v) => EpicsValue::Char(v),
            Self::Long(v) => EpicsValue::Long(v),
            Self::Double(v) => EpicsValue::Double(v),
            Self::Int64(v) => EpicsValue::Int64(v),
            Self::UInt64(v) => EpicsValue::UInt64(v),
            Self::UShort(v) => EpicsValue::UShort(v),
            Self::ULong(v) => EpicsValue::ULong(v),
            Self::UChar(v) => EpicsValue::UChar(v),
        }
    }
}

/// What a [`PostLog`] holds of the field's value (`db_field_log.h:112-132`).
#[derive(Debug, Clone)]
pub(crate) enum LogData {
    /// `dbfl_type_val`: a scalar copied into the log.
    Val(NativeValue),
    /// `dbfl_type_ref` with `dtor == NULL`: nothing copied, the consumer
    /// reads the live field at delivery.
    Ref,
    /// `dbfl_type_ref` with a `dtor`: a copy a filter made (`arr`), freed
    /// with the log.
    Owned(Box<EpicsValue>),
    /// What the monitor's next post takes the place of, as it does a
    /// [`Self::Ref`]'s, and leaves nothing of.
    Latest(Latest),
}

/// What a [`LogData::Latest`] is.
#[derive(Debug, Clone)]
pub(crate) enum Latest {
    /// A value posted alone, which the field does not hold, to a monitor
    /// that would read the field at delivery. It stands for the field, and
    /// every monitor the post reaches holds the one copy.
    Posted(Arc<EpicsValue>),
    /// No value: the queue has taken it back ([`EventSink::take_back`]), and
    /// the entry only keeps its place in the ring.
    TakenBack,
}

impl LogData {
    /// `value` held by the log: by value when it fits `native_value`, else
    /// the copy.
    fn holding(value: EpicsValue) -> Self {
        match NativeValue::of(&value) {
            Some(v) => Self::Val(v),
            None => Self::Owned(Box::new(value)),
        }
    }

    pub(crate) fn is_ref(&self) -> bool {
        matches!(self, Self::Ref)
    }

    /// Whether a later log of the field takes this one's place in the queue
    /// rather than queueing behind it.
    pub(crate) fn latest_only(&self) -> bool {
        matches!(self, Self::Ref | Self::Latest(_))
    }
}

/// C `DB_AMSG_SIZE`: the message and its NUL.
const AMSG_SIZE: usize = 40;

/// The poster's side of a field log: what `db_create_field_log` copies off
/// the record (`dbEvent.c:704-713`), borrowed until the log copies it. Made
/// only from a record or a read of one, so a log's time is never invented.
#[derive(Debug, Clone, Copy)]
pub struct LogHead {
    pub(crate) stat: u16,
    pub(crate) sevr: u16,
    /// Cut once per post, not once per subscriber.
    pub(crate) amsg: [u8; AMSG_SIZE],
    pub(crate) time: WallTime,
    pub(crate) utag: i32,
    /// [`Snapshot::place`] of the post or read.
    pub(crate) place: Option<NonZeroU64>,
}

/// `amsg` as a log holds it: NUL-terminated, cut to `AMSG_SIZE - 1` bytes on
/// a char boundary (`strncpy` + `pbuffer[DB_AMSG_SIZE-1] = '\0'`,
/// `dbAccess.c:368-373`). A prefix, a middle and a suffix, as
/// [`SparseText`](crate::server::record::SparseText) holds a link failure's
/// `"field %s"` or `"%s Disconn"` without rendering it.
pub(crate) fn log_amsg(
    (prefix, text, suffix): (&'static str, &str, &'static str),
) -> [u8; AMSG_SIZE] {
    let mut amsg = [0u8; AMSG_SIZE];
    // C copies the rendered amsg once per log. The prefix is SparseText's
    // short ASCII constant, stored bytewise, so `text` is the one copy, and
    // an empty one is none.
    let mut at = 0;
    for (slot, byte) in amsg[..AMSG_SIZE - 1].iter_mut().zip(prefix.bytes()) {
        *slot = byte;
        at += 1;
    }
    let mut n = text.len().min(AMSG_SIZE - 1 - at);
    while !text.is_char_boundary(n) {
        n -= 1;
    }
    if n != 0 {
        amsg[at..at + n].copy_from_slice(&text.as_bytes()[..n]);
        at += n;
    }
    for (slot, byte) in amsg[at..AMSG_SIZE - 1].iter_mut().zip(suffix.bytes()) {
        *slot = byte;
    }
    amsg
}

/// [`log_amsg`] of a record's `amsg`, which almost every post finds absent:
/// only that test is inline, as in `SparseText`'s drop. Inline, the
/// three-part render merged into the absent path at every post.
#[inline(always)]
pub(crate) fn log_record_amsg(amsg: &crate::server::record::SparseText) -> [u8; AMSG_SIZE] {
    if amsg.is_empty() {
        return [0; AMSG_SIZE];
    }
    log_present_amsg(amsg)
}

#[cold]
#[inline(never)]
fn log_present_amsg(amsg: &crate::server::record::SparseText) -> [u8; AMSG_SIZE] {
    log_amsg(amsg.parts())
}

impl LogHead {
    pub(crate) fn of(snapshot: &Snapshot) -> Self {
        Self {
            stat: snapshot.alarm.status,
            sevr: snapshot.alarm.severity,
            amsg: log_amsg(("", &snapshot.alarm.amsg, "")),
            time: snapshot.timestamp,
            utag: snapshot.user_tag,
            place: snapshot.place,
        }
    }
}

/// C `db_field_log` as `db_create_event_log` fills it (`dbEvent.c:702-730`):
/// fixed size, so an event queue holds it in its own ring and a post copies
/// into storage made at attach.
#[derive(Debug, Clone)]
pub struct PostLog {
    stat: u16,
    sevr: u16,
    /// As [`log_amsg`] cut it.
    amsg: [u8; AMSG_SIZE],
    time: WallTime,
    utag: i32,
    /// The `DBE_*` class(es) this post carries FOR THIS SUBSCRIBER — the
    /// poster's mask intersected with the subscriber's `select`
    /// (`pLog->mask = caEventMask & pevent->select`, `dbEvent.c:896-900`),
    /// produced by `Subscriber::delivered_mask`, the delivery gate, so the
    /// two cannot drift apart. When a post replaces a queued one the masks
    /// OR (see the event queue's documented deviations).
    mask: crate::server::recgbl::EventMask,
    /// Origin writer id; a subscription with the same `ignore_origin`
    /// skips it. Tagged by the `put_*_post` tier and inherited inside a
    /// `put_*_process` cascade through `AmbientWriteOriginScope`; 0 outside,
    /// and where a log read at delivery stands for posts of several writers.
    pub(crate) origin: u64,
    /// [`Snapshot::place`] of the value, unless it is read at delivery.
    place: Option<NonZeroU64>,
    pub(crate) value: LogData,
}

impl PostLog {
    fn new(
        head: LogHead,
        value: LogData,
        origin: u64,
        mask: crate::server::recgbl::EventMask,
    ) -> Self {
        Self {
            stat: head.stat,
            sevr: head.sevr,
            amsg: head.amsg,
            time: head.time,
            utag: head.utag,
            mask,
            origin,
            place: head.place,
            value,
        }
    }

    pub(crate) fn mask(&self) -> crate::server::recgbl::EventMask {
        self.mask
    }

    pub(crate) fn value(&self) -> &LogData {
        &self.value
    }

    /// Take the value out, and the classes a post in its place would inherit.
    pub(crate) fn empty(&mut self) -> LogData {
        self.mask = crate::server::recgbl::EventMask::NONE;
        std::mem::replace(&mut self.value, LogData::Latest(Latest::TakenBack))
    }

    /// Fold in the classes of a post this log absorbed.
    pub(crate) fn set_mask_or(&mut self, mask: crate::server::recgbl::EventMask) {
        self.mask |= mask;
    }
}

/// A log not yet made: what a post with no pre chain hands the event queue,
/// which builds the [`PostLog`] in the ring slot it lands in.
pub(crate) struct LogParts<'h> {
    pub(crate) head: &'h LogHead,
    pub(crate) value: LogData,
    pub(crate) origin: u64,
    pub(crate) mask: crate::server::recgbl::EventMask,
}

impl LogParts<'_> {
    #[inline]
    pub(crate) fn into_log(self) -> PostLog {
        PostLog::new(*self.head, self.value, self.origin, self.mask)
    }
}

/// One monitor update as a consumer takes it off the queue: a [`PostLog`].
#[derive(Debug, Clone)]
pub struct MonitorEvent {
    pub(crate) log: PostLog,
}

/// A monitor event's value, as C's `db_field_log` holds it
/// (`db_field_log.h:112-132`).
#[derive(Debug, Clone, PartialEq)]
pub enum LogValue<'a> {
    /// A scalar no wider than C's `union native_value`, by value
    /// (`dbfl_type_val`).
    Val(EpicsValue),
    /// A copy the log holds: a filter's (`arr`), a consumer's read, or a
    /// value posted alone.
    Owned(&'a EpicsValue),
    /// No copy: read the live field at delivery (`dbfl_type_ref`).
    Ref,
}

impl LogValue<'_> {
    /// The value the event holds, `None` for a field read at delivery.
    pub fn as_value(&self) -> Option<&EpicsValue> {
        match self {
            LogValue::Val(v) => Some(v),
            LogValue::Owned(v) => Some(v),
            LogValue::Ref => None,
        }
    }
}

impl MonitorEvent {
    /// The log a producer posts for `snapshot`: its value copied only when
    /// it fits `native_value`, else read at delivery (`dbEvent.c:719-730`).
    /// Allocates nothing.
    pub fn post_log(
        snapshot: &Snapshot,
        origin: u64,
        mask: crate::server::recgbl::EventMask,
    ) -> Self {
        Self::posted(LogHead::of(snapshot), &snapshot.value, origin, mask)
    }

    /// [`Self::post_log`] of `head` and `value`.
    pub(crate) fn posted(
        head: LogHead,
        value: &EpicsValue,
        origin: u64,
        mask: crate::server::recgbl::EventMask,
    ) -> Self {
        let value = NativeValue::of(value).map_or(LogData::Ref, LogData::Val);
        Self {
            log: PostLog::new(head, value, origin, mask),
        }
    }

    pub(crate) fn into_log(self) -> PostLog {
        self.log
    }

    pub(crate) fn of_log(log: PostLog) -> Self {
        Self { log }
    }

    /// The posted value.
    pub fn value(&self) -> LogValue<'_> {
        match &self.log.value {
            LogData::Val(v) => LogValue::Val(v.value()),
            LogData::Owned(v) => LogValue::Owned(v),
            LogData::Latest(Latest::Posted(v)) => LogValue::Owned(v),
            LogData::Ref | LogData::Latest(Latest::TakenBack) => LogValue::Ref,
        }
    }

    pub fn stat(&self) -> u16 {
        self.log.stat
    }

    pub fn sevr(&self) -> u16 {
        self.log.sevr
    }

    pub fn amsg(&self) -> &str {
        let n = self
            .log
            .amsg
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(AMSG_SIZE);
        // `log_amsg` cut on a char boundary.
        std::str::from_utf8(&self.log.amsg[..n]).unwrap_or_default()
    }

    pub fn time(&self) -> WallTime {
        self.log.time
    }

    pub fn utag(&self) -> i32 {
        self.log.utag
    }

    pub fn mask(&self) -> crate::server::recgbl::EventMask {
        self.log.mask
    }

    pub fn origin(&self) -> u64 {
        self.log.origin
    }

    /// [`Snapshot::place`] of the post.
    pub fn place(&self) -> Option<NonZeroU64> {
        self.log.place
    }

    /// Pre-chain filters rewrite their subscriber's log in place
    /// (`dbChannelRunPreChain`, `dbEvent.c:901`).
    pub fn set_time(&mut self, time: WallTime) {
        self.log.time = time;
    }

    pub fn set_utag(&mut self, utag: i32) {
        self.log.utag = utag;
    }

    pub fn set_mask(&mut self, mask: crate::server::recgbl::EventMask) {
        self.log.mask = mask;
    }

    /// Swap in `value`, handing back the one it replaces. The log must hold
    /// a value: a consumer gives a read-at-delivery log its read first
    /// ([`Self::set_value`]).
    pub fn replace_value(&mut self, value: EpicsValue) -> EpicsValue {
        match std::mem::replace(&mut self.log.value, LogData::holding(value)) {
            LogData::Val(v) => v.value(),
            LogData::Owned(v) => *v,
            LogData::Latest(Latest::Posted(v)) => Arc::unwrap_or_clone(v),
            LogData::Ref | LogData::Latest(Latest::TakenBack) => {
                debug_assert!(false, "replace_value on a log read at delivery");
                EpicsValue::Long(0)
            }
        }
    }

    /// Give the log `value`, a read of the field made at delivery.
    pub fn set_value(&mut self, value: EpicsValue) {
        self.log.value = LogData::holding(value);
    }

    /// The value a consumer of `record`'s `field` delivers for this log: its
    /// own, or for a log that holds none the field read now, as
    /// `dbChannelGet` reads a `dbfl_type_ref` log (`dbChannel.h`
    /// `dbfl_pfield`). `None` when the field cannot be read.
    pub fn delivered_value(
        &self,
        record: &crate::server::record::RecordInstance,
        field: &str,
    ) -> Option<EpicsValue> {
        match self.value() {
            LogValue::Val(v) => Some(v),
            LogValue::Owned(v) => Some(v.clone()),
            LogValue::Ref => record.channel_field_value(field, false),
        }
    }

    /// C `db_create_read_log` filled from `read`: the log a GET's filter
    /// chain runs on (`dbChannelGet`), handed back to the read by
    /// [`Self::write_log_over`]. The value moves out of `read` until then.
    pub fn read_log(read: &mut Snapshot, mask: crate::server::recgbl::EventMask) -> Self {
        let head = LogHead::of(read);
        Self::read_of(
            head,
            std::mem::replace(&mut read.value, EpicsValue::Long(0)),
            mask,
        )
    }

    /// C `db_create_read_log` of `value`, read from a record whose log head
    /// is `head`.
    pub(crate) fn read_of(
        head: LogHead,
        value: EpicsValue,
        mask: crate::server::recgbl::EventMask,
    ) -> Self {
        Self {
            log: PostLog::new(head, LogData::holding(value), 0, mask),
        }
    }

    /// The value this log holds, `None` for one read at delivery.
    pub(crate) fn into_value(self) -> Option<EpicsValue> {
        match self.log.value {
            LogData::Val(v) => Some(v.value()),
            LogData::Owned(v) => Some(*v),
            LogData::Latest(Latest::Posted(v)) => Some(Arc::unwrap_or_clone(v)),
            LogData::Ref | LogData::Latest(Latest::TakenBack) => None,
        }
    }

    /// Append this log's DBR `dbr_type` wire body to `dst` — `dbGet` into
    /// the reserved reply space (`dbAccess.c:1017-1018`) — for a class that
    /// reads no option ([`crate::types::encode_log_dbr_into`]). A log with
    /// no value of its own fails, as a `dbGet` with no field would.
    pub fn encode_dbr_into(&self, dst: &mut Vec<u8>, dbr_type: u16) -> crate::error::CaResult<()> {
        let value = self.value();
        let Some(value) = value.as_value() else {
            return Err(crate::error::CaError::GetConvertFailed(
                "a field log read at delivery has no value of its own".into(),
            ));
        };
        crate::types::encode_log_dbr_into(
            dst,
            dbr_type,
            value,
            self.stat(),
            self.sevr(),
            self.time(),
        )
    }

    /// Write this log's value, alarm, time and utag over `base`, a read of
    /// the channel made at delivery; every other option, ACKT/ACKS included,
    /// stays `base`'s (`getOptions`, `dbAccess.c:336-414`), narrowed to the
    /// log's type as a `ts` filter's `pfl->field_type` narrows it
    /// (`dbAccess.c:341-348,387-394`). A log read at delivery keeps `base`'s
    /// value.
    pub fn write_log_over(&self, base: &mut Snapshot) {
        if let Some(v) = self.value().as_value() {
            let told = told_type(v, base.typed_by_ca);
            base.properties = base.properties.narrowed_to_field(told, false);
            base.value = v.clone();
            base.place = self.log.place;
        }
        base.alarm.status = self.stat();
        base.alarm.severity = self.sevr();
        self.amsg().clone_into(&mut base.alarm.amsg);
        base.timestamp = self.time();
        base.user_tag = self.utag();
    }
}

/// A subscriber waiting for PV value updates — C `evSubscrip`'s producer-side
/// view. Its pending events live in the shared event queue
/// ([`crate::server::event_queue`]), reached only through `sink`.
pub struct Subscriber {
    pub sid: u32,
    pub data_type: DbFieldType,
    pub mask: u16,
    /// Producer half of this monitor's slot in the circuit's event queue.
    /// `pub(crate)` so no code outside this crate can enqueue past the
    /// append-vs-replace rule the queue owns.
    pub(crate) sink: EventSink,
    /// Server-side channel filter chain (epics-base 3.15.7).
    /// Defaults to empty — every event passes unchanged. Populated
    /// by the subscription path when the channel name carries a
    /// `.{filter:opts}` JSON suffix (`dbnd`, `arr`, `ts`, ...). Private:
    /// its filters are `Arc`s, and a reader of a shared entry must not be
    /// able to clone one and become its last owner.
    filters: crate::server::database::filters::FilterChain,
    /// Delivery gate. `true` (the default) delivers events normally;
    /// `false` suppresses every post to this subscriber at the source —
    /// nothing reaches the event queue, no filter is evaluated — so a
    /// paused monitor stops the record-event work entirely, not just the
    /// downstream frame. Mirrors EPICS `db_event_disable` / pvxs
    /// `onStart(false)` (singlesource.cpp:151-173, groupsource.cpp:151-281):
    /// the subscription object survives, only its event flow is gated, so
    /// the same subscriber resumes on re-enable. Atomic so a rights change
    /// flips it in a shared entry, never by replacing the entry.
    active: std::sync::atomic::AtomicBool,
    /// [`MonitorOpening::shows_metadata`].
    shows_metadata: bool,
}

/// What [`ProcessVariable::open_monitor_on`] opens.
#[derive(Debug, Clone, Copy)]
pub struct MonitorOpening {
    pub data_type: DbFieldType,
    pub mask: u16,
    /// The client may read the PV. Without it no post reaches the monitor, and
    /// [`ProcessVariable::enable_event`] gives it its first event.
    pub readable: bool,
    /// What the client gets of an event depends on the PV's metadata, as a
    /// text or a `DBR_CTRL_*` does: [`ProcessVariable::post_metadata`]
    /// reaches it.
    pub shows_metadata: bool,
}

impl Subscriber {
    /// An enabled monitor with no filters, posting into `sink`.
    pub(crate) fn new(sid: u32, data_type: DbFieldType, mask: u16, sink: EventSink) -> Self {
        Self {
            sid,
            data_type,
            mask,
            sink,
            filters: crate::server::database::filters::FilterChain::new(),
            active: std::sync::atomic::AtomicBool::new(true),
            shows_metadata: true,
        }
    }

    /// Whether this monitor runs a channel-filter chain.
    pub fn has_filters(&self) -> bool {
        !self.filters.is_empty()
    }

    /// Append `filter` to this monitor's chain, before it is shared.
    pub(crate) fn push_filter(
        &mut self,
        filter: Arc<dyn crate::server::database::filters::SubscriptionFilter>,
    ) {
        self.filters.push(filter);
    }

    /// Install `filters` as this monitor's chain, before it is shared.
    pub(crate) fn set_filters(&mut self, filters: crate::server::database::filters::FilterChain) {
        self.filters = filters;
    }

    /// Whether posts reach this monitor (`db_event_enable` state).
    pub fn is_active(&self) -> bool {
        self.active.load(Ordering::Acquire)
    }

    /// C `db_event_enable` (`true`) / `db_event_disable` (`false`).
    pub(crate) fn set_active(&self, active: bool) {
        self.active.store(active, Ordering::Release);
    }

    /// The mask this subscriber's field log carries for `post`, or `None`
    /// when the post is not for it.
    ///
    /// C `db_post_events` evaluates `caEventMask & pevent->select` TWICE
    /// (`dbEvent.c:896-900`): once as the delivery gate, and again as the
    /// mask stamped on the log the pre-chain filters then see
    /// (`pLog->mask = caEventMask & pevent->select`). Returning the
    /// narrowed mask rather than a bool is what keeps the two inseparable
    /// — a caller cannot learn that it may deliver without also learning
    /// what mask to deliver under, so the wide poster mask can no longer
    /// leak past the gate into `dbnd`/`sync`/`dec`.
    ///
    /// An all-zero intersection means no delivery, which is also C: an
    /// empty `caEventMask` ands to zero and the poster loop skips the
    /// subscriber entirely.
    pub(crate) fn delivered_mask(
        &self,
        post: crate::server::recgbl::EventMask,
    ) -> Option<crate::server::recgbl::EventMask> {
        let narrowed = post & crate::server::recgbl::EventMask::from_bits(self.mask);
        (!narrowed.is_empty()).then_some(narrowed)
    }

    /// The single post path for both event sources (`ProcessVariable` value /
    /// alarm / property posts and `RecordInstance` field monitors): hand the
    /// event to this monitor's event queue, which owns C's append-vs-replace
    /// decision (`db_queue_event_log`), and apply the one piece of accounting
    /// that lives outside the queue — the counter for a value that a later post
    /// displaced before the consumer ever saw it (C `nreplace`, plus the
    /// latest-only collapse that C leaves uncounted; both mean one value the
    /// consumer will never see). The readers wake when `burst` drops.
    ///
    /// C `db_create_event_log` then `dbChannelRunPreChain` first: this
    /// monitor's log of `head` and `value` (`None` for a post that carries
    /// none), of the kind fixed at attach. With no pre chain the queue writes
    /// the log straight into its ring slot; a pre chain runs on the log as it
    /// is, copying nothing (`dbnd.c:75` reads only a `dbfl_type_val`,
    /// `sync.c:150`), and may drop it. The post chain's copies (`arr`, `ts`)
    /// are the consumer's.
    pub(crate) fn post(
        &self,
        burst: &mut PostBurst,
        head: &LogHead,
        value: Option<&EpicsValue>,
        origin: u64,
        mask: crate::server::recgbl::EventMask,
    ) {
        let value = match (self.sink.kind(), value) {
            (crate::server::event_queue::LogKind::Val, Some(value)) => {
                NativeValue::of(value).map_or(LogData::Ref, LogData::Val)
            }
            _ => LogData::Ref,
        };
        self.post_log(burst, head, value, origin, mask);
    }

    /// [`Self::post`] of a value the PV does not store, which a log read at
    /// delivery would not find: each log holds it, those of one post the one
    /// copy in `held`, made by the first log that needs it.
    pub(crate) fn post_held(
        &self,
        burst: &mut PostBurst,
        head: &LogHead,
        value: &EpicsValue,
        held: &mut Option<Arc<EpicsValue>>,
        origin: u64,
        mask: crate::server::recgbl::EventMask,
    ) {
        let value = match (self.sink.kind(), NativeValue::of(value)) {
            (crate::server::event_queue::LogKind::Val, Some(v)) => LogData::Val(v),
            _ => LogData::Latest(Latest::Posted(Arc::clone(
                held.get_or_insert_with(|| Arc::new(value.clone())),
            ))),
        };
        self.post_log(burst, head, value, origin, mask);
    }

    fn post_log(
        &self,
        burst: &mut PostBurst,
        head: &LogHead,
        value: LogData,
        origin: u64,
        mask: crate::server::recgbl::EventMask,
    ) {
        use crate::server::database::filters::FilteredMonitorEvent;
        let parts = LogParts {
            head,
            value,
            origin,
            mask,
        };
        let outcome = if self.filters.is_empty() {
            self.sink.post_parts(burst, parts)
        } else {
            let event = MonitorEvent::of_log(parts.into_log());
            let Some(mut fe) = self.filters.apply(FilteredMonitorEvent::new(event)) else {
                return;
            };
            // A log `sync` kept back is posted now.
            fe.event.log.place = head.place;
            self.sink.post_in(burst, fe.event)
        };
        if matches!(outcome, PostOutcome::Replaced | PostOutcome::Collapsed) {
            DROPPED_MONITOR_EVENTS.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// The consumer for this monitor is gone; the producer row can be reaped.
    pub(crate) fn is_closed(&self) -> bool {
        self.sink.is_closed()
    }

    /// This subscriber's slot, the key it is found by. Never `sid`: a client
    /// chooses that, and two circuits monitoring one PV can both choose it.
    pub fn id(&self) -> AttachId {
        self.sink.id()
    }

    /// C `db_post_single_event`: queue `snapshot` for this monitor alone,
    /// under its `select` (`db_create_event_log`) and through its pre-chain.
    /// `active` does not gate it; C posts before `db_event_enable` and
    /// before `db_event_disable`.
    pub(crate) fn post_single(&self, snapshot: Arc<Snapshot>) {
        let mask = crate::server::recgbl::EventMask::from_bits(self.mask);
        let head = LogHead::of(&snapshot);
        self.post(&mut PostBurst::new(), &head, Some(&snapshot.value), 0, mask);
    }

    /// Queue the consumer's own read of the target as an
    /// [`EventMask::READ`](crate::server::recgbl::EventMask::READ) entry, so
    /// it reaches the consumer in its place among the posts. Not a post: no
    /// pre chain, and `active` does not gate it. `false` when the
    /// subscription is gone.
    pub(crate) fn post_read(&self, snapshot: &Snapshot) -> bool {
        let head = LogHead::of(snapshot);
        let value = match self.sink.kind() {
            crate::server::event_queue::LogKind::Val => {
                NativeValue::of(&snapshot.value).map_or(LogData::Ref, LogData::Val)
            }
            crate::server::event_queue::LogKind::Ref => LogData::Ref,
        };
        let parts = LogParts {
            head: &head,
            value,
            origin: 0,
            mask: crate::server::recgbl::EventMask::READ,
        };
        match self.sink.post_parts(&mut PostBurst::new(), parts) {
            PostOutcome::Closed => false,
            PostOutcome::Replaced | PostOutcome::Collapsed => {
                DROPPED_MONITOR_EVENTS.fetch_add(1, Ordering::Relaxed);
                true
            }
            PostOutcome::Appended { .. } => true,
        }
    }
}

/// Whether a post's value is the one the PV stores, which a log may read at
/// delivery, or one posted alone, which each log holds.
#[derive(Clone, Copy)]
enum Posted {
    Stored,
    Alone,
}

/// Monitors [`ProcessVariable::remove_subscriber`] took off the list. Its
/// drop ends each one's consumer stream; hold it past a lock to keep that
/// outside the lock.
pub struct RemovedMonitors(Vec<Arc<Subscriber>>);

impl Drop for RemovedMonitors {
    fn drop(&mut self) {
        // Not left to the last `Arc`: the map the removal retired holds one
        // until the list's next store.
        for sub in &self.0 {
            sub.sink.close();
        }
    }
}

impl RemovedMonitors {
    /// How many monitors were removed.
    pub fn len(&self) -> usize {
        self.0.len()
    }

    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
}

/// Shadow `DBR_GR_*` / `DBR_CTRL_*` / enum metadata for a
/// non-record-backed PV.
///
/// A bare [`ProcessVariable`] has no record engine to derive units /
/// precision / display+alarm+control limits / enum labels from, so a
/// proxy that fronts an upstream IOC (the CA / PVA gateway) fetches the
/// upstream's control metadata and installs it here via
/// [`ProcessVariable::set_metadata`]. Every snapshot the PV emits —
/// the GET path ([`ProcessVariable::snapshot`]) and every monitor
/// event ([`ProcessVariable::post_property`], value, alarm, and
/// gateway snapshot posts) — then carries it, so a downstream client
/// that requested a `DBR_GR_*` / `DBR_CTRL_*` type receives the
/// upstream metadata instead of zeroed limits.
///
/// Mirrors the C ca-gateway, where `gatePvData` subscribes to
/// `DBE_PROPERTY` and issues a control-type `ca_array_get_callback`
/// (`gatePv.cc:850-934`) then copies units / precision / graphic +
/// control limits into the gateway's gdd attributes
/// (`gatePv.cc:1916-2007`).
#[derive(Debug, Clone, Default)]
pub struct PvMetadata {
    pub display: Option<DisplayInfo>,
    pub control: Option<ControlInfo>,
    pub enums: Option<EnumInfo>,
}

/// The [`PvMetadata`] a PV serves, and its [`Snapshot::precision_seeded`].
#[derive(Clone, Default)]
struct ShadowMetadata {
    metadata: PvMetadata,
    precision_seeded: bool,
}

/// Metadata of the most recent full-snapshot write to a bare PV:
/// alarm + acquisition timestamp + userTag. A bare `ProcessVariable`
/// has no alarm engine, so without this it would forget everything a
/// full-value write carried beyond the raw value. pvxs mailbox
/// `SharedPV::post()` assigns the *whole* posted value to the current
/// value (`sharedpv.cpp:417-432`); to match that, a PV that received a
/// full posted Value must reflect its alarm/time on every later GET,
/// not just to the monitor subscribers that saw the post live.
struct Stamp {
    alarm: crate::server::snapshot::AlarmInfo,
    timestamp: WallTime,
    user_tag: i32,
}

/// What a write leaves beside the value. Every write replaces it whole.
#[derive(Default)]
struct PostedMeta {
    stamp: Option<Stamp>,
    /// [`ProcessVariable::show_read`]'s.
    read_ahead: Option<Box<Snapshot>>,
}

impl PostedMeta {
    fn of(snapshot: &Snapshot) -> Self {
        Self {
            stamp: Some(Stamp {
                alarm: snapshot.alarm.clone(),
                timestamp: snapshot.timestamp,
                user_tag: snapshot.user_tag,
            }),
            read_ahead: None,
        }
    }

    /// `value` with the metadata of its write (pvxs mailbox parity: a posted
    /// full Value stays the current value, alarm/time included), or without
    /// one the bare-PV default of NO_ALARM + wall-clock-now.
    fn stamped(&self, value: EpicsValue) -> Snapshot {
        match &self.stamp {
            Some(stamp) => {
                let mut snap = Snapshot::new(value, 0, 0, stamp.timestamp);
                snap.alarm = stamp.alarm.clone();
                snap.user_tag = stamp.user_tag;
                snap
            }
            None => Snapshot::new(value, 0, 0, crate::runtime::time::now_wall()),
        }
    }
}

/// A process variable hosted by the server.
pub struct ProcessVariable {
    pub name: RecordName,
    /// The stored value. A synchronous `parking_lot::RwLock` (matching the
    /// sibling `posted_meta` / `metadata` / hook locks): no `.await` is held
    /// across a guard, so the value-read path (`get`, `snapshot`) is pure
    /// lock work with no reactor dependency — the sans-io READ path. Its
    /// hold also orders `posted_meta` and the monitor posts: a writer keeps
    /// it over all three, a reader over the value and the alarm it pairs.
    /// Its type, or CA's of it ([`Self::typed_by_ca`]), and its shape are the
    /// PV's from the first value on ([`Self::fitted`]).
    value: parking_lot::RwLock<EpicsValue>,
    /// Monitor fan-out list, C's `mlis` for this PV — every monitor under
    /// field 0. The post path walks a loaded map and takes no lock; only
    /// add, remove and [`Self::destroy`] take the list's writer mutex, from
    /// server threads, so a record-processing thread never waits on a
    /// `CAS-client` thread here.
    subscribers: SubscriberList<Subscriber>,
    /// The last [`Snapshot::place`] given.
    places: AtomicU64,
    /// The `stamp` is the sticky metadata of the last full-snapshot write:
    /// `None` until a [`Self::set_snapshot`] lands and after a value-only
    /// [`Self::set`], which carries no alarm/time. A `read_ahead` is what the
    /// GETs are shown instead of `value` ([`Self::show_read`]).
    posted_meta: parking_lot::RwLock<PostedMeta>,
    /// Shadow DBR_GR_*/DBR_CTRL_*/enum metadata, installed by a proxy
    /// (CA / PVA gateway) via [`Self::set_metadata`]. Empty for a plain
    /// local PV. Stored under the same sync `parking_lot::RwLock` slot
    /// rationale as the hooks: every snapshot builder reads it without
    /// an `.await`. See [`PvMetadata`].
    metadata: parking_lot::RwLock<ShadowMetadata>,
    /// Optional hook consulted on client-originated writes. When set,
    /// the CA TCP write path delegates to the hook instead of doing a
    /// local `pv.set()`. See [`WriteHook`].
    ///
    /// Stored under `parking_lot::RwLock` (sync) rather than the
    /// async `tokio::sync::RwLock` so the hot put-path can read it
    /// without an `.await` round-trip — `write_hook()` is now a
    /// constant-time clone of the optional `Arc`. The hook itself
    /// is async (returns a `Future`); only the slot is sync.
    write_hook: parking_lot::RwLock<Option<WriteHook>>,
    /// optional access hook consulted by the CA server's
    /// `compute_access` to decide a downstream client's read/write
    /// rights for this PV. When set, it overrides the server's own ACF
    /// for this PV — the gateway uses it to enforce `.pvlist` ASG-based
    /// `can_read` / `can_write`, symmetric to [`Self::write_hook`].
    /// Same sync `parking_lot::RwLock` slot rationale as `write_hook`.
    access_hook: parking_lot::RwLock<Option<AccessHook>>,
    /// optional read hook consulted by the CA server's one-shot GET path
    /// ([`Self::read_snapshot`]) to fetch a fresh value instead of the
    /// stored cell. Used by the CA gateway's no-cache mode to forward
    /// each downstream GET to upstream. `None` (the default) keeps the
    /// read path serving the stored value, identical to before. Same
    /// sync slot rationale as [`Self::write_hook`]: the GET path clones
    /// the optional `Arc` without an `.await`, then awaits the hook
    /// outside any lock. See [`ReadHook`].
    read_source: parking_lot::RwLock<Option<ReadSource>>,
    /// Fetches the stored value anew for a client whose own write it may not
    /// show yet. See [`Self::set_read_refresh`].
    read_refresh: parking_lot::RwLock<Option<ReadForward>>,
    /// Optional hook told of every channel and monitor a server opens on
    /// this PV. See [`AttachHook`].
    attach_hook: parking_lot::RwLock<Option<AttachHook>>,
    /// A [`Serving`], which only grows. [`Self::make_ready`] sets
    /// [`Serving::Value`] under the `value` write hold an attach reads it
    /// under.
    serving: std::sync::atomic::AtomicU8,
    /// See [`Self::outdate`]. Written under the `value` write hold.
    current: std::sync::atomic::AtomicBool,
    /// Wakes the GETs parked on a pending PV, at [`Self::forward_pending`],
    /// [`Self::make_ready`] or [`Self::destroy`].
    ready_wake: tokio::sync::Notify,
    /// The writes held, the put callbacks in flight, and the writes
    /// postponed on them.
    writes: Arc<WriteIo>,
    /// See [`Self::no_elements`].
    elements: Elements,
    /// See [`Self::under_whole_name`].
    whole_name: bool,
    /// See [`Self::relaying`].
    relay: bool,
    /// The PV was built with a count of its own, [`Self::with_no_elements`] or
    /// [`Self::announcing`].
    either_shape: bool,
    /// `Some` on a PV [`Self::typed_by_ca`], and in it whether
    /// [`Self::serves_held_type`] has logged the PV.
    typed_by_ca: Option<std::sync::atomic::AtomicBool>,
}

/// What [`ProcessVariable::forward_write`] does with a write, decided under
/// the `held` lock and sent out of it.
enum Taken {
    Decided(PutStarted),
    Plain(WriteForward),
    Notify(
        WriteForward,
        WriteDone,
        crate::runtime::sync::oneshot::Receiver<DbResult>,
    ),
}

/// A write a PV holds until its sender sends it, which posts its status as
/// C posts a queued write's completion (gateVc.cc:984-1012).
struct DeferredWrite {
    forward: WriteForward,
    done: DeferredDone,
}

/// A read a PV holds until its sender sends it.
struct DeferredRead {
    forward: ReadForward,
    dbr_type: u16,
    done: ReadDone,
}

impl DeferredRead {
    /// Send it, if it is asked for still.
    async fn send(self) {
        if self.done.is_asked_for() {
            (self.forward)(self.dbr_type, self.done).await;
        }
    }
}

/// A [`DeferredRead`] among the held requests, and whom to tell that it is
/// sent.
struct HeldRead {
    read: DeferredRead,
    sent: crate::runtime::sync::oneshot::Sender<()>,
}

impl HeldRead {
    /// Send it while its asker waits for that: a client that left has taken
    /// its read back.
    async fn send(mut self) {
        tokio::select! {
            biased;
            () = self.sent.closed() => {}
            () = self.read.send() => {}
        }
    }
}

enum DeferredDone {
    /// A plain write, which ends when it is sent.
    Plain(crate::runtime::sync::oneshot::Sender<DbResult>),
    /// A put callback held while the PV was pending, in `nrWio`: counted in
    /// `pendWio` once sent, as `flushAsyncWriteQueue` moves it there.
    Held(crate::runtime::sync::oneshot::Sender<DbResult>),
    /// A put callback taken while the PV was ready, counted in `pendWio`
    /// when taken, as ca-gateway's `write` adds it there and sends it.
    Counted(WriteDone),
}

impl DeferredWrite {
    /// The write's IO, under the `held` lock; it is sent when the returned
    /// future resolves.
    fn start(self, io: &Arc<WriteIo>) -> impl std::future::Future<Output = ()> + Send + 'static {
        let io = io.clone();
        let (sent, posted) = match self.done {
            DeferredDone::Plain(done) => ((self.forward)(None), Some(done)),
            // The forward owns `done` from here, and posts through it.
            DeferredDone::Held(done) => ((self.forward)(Some(WriteDone::start(&io, done))), None),
            DeferredDone::Counted(done) => ((self.forward)(Some(done)), None),
        };
        async move {
            let status = sent.await.map_err(|_| DbStatus::FAILED);
            if let Some(done) = posted {
                io.post(done, status);
            }
        }
    }

    /// `~gateVcData` posting a queued write canceled (gateVc.cc:426-429).
    fn cancel(self, io: &WriteIo) {
        match self.done {
            DeferredDone::Plain(done) | DeferredDone::Held(done) => {
                io.post(done, Err(DbStatus::CANCELED_ASYNC_IO))
            }
            DeferredDone::Counted(done) => done.fail(DbStatus::CANCELED_ASYNC_IO),
        }
    }
}

/// The element count a PV was declared with.
enum Elements {
    /// A value that holds more raises it.
    AtLeast(u32),
    Exactly(u32),
}

impl ProcessVariable {
    pub fn new(name: impl Into<RecordName>, initial: EpicsValue) -> Self {
        Self {
            elements: Elements::AtLeast(initial.count() as u32),
            whole_name: false,
            relay: false,
            either_shape: false,
            typed_by_ca: None,
            name: name.into(),
            value: parking_lot::RwLock::new(initial),
            subscribers: SubscriberList::default(),
            places: AtomicU64::new(0),
            metadata: parking_lot::RwLock::new(ShadowMetadata::default()),
            posted_meta: Default::default(),
            write_hook: parking_lot::RwLock::new(None),
            access_hook: parking_lot::RwLock::new(None),
            read_source: parking_lot::RwLock::new(None),
            read_refresh: parking_lot::RwLock::new(None),
            attach_hook: parking_lot::RwLock::new(None),
            serving: std::sync::atomic::AtomicU8::new(Serving::Value as u8),
            current: std::sync::atomic::AtomicBool::new(true),
            ready_wake: tokio::sync::Notify::new(),
            writes: Arc::new(WriteIo {
                held: parking_lot::Mutex::new(Held::default()),
                in_flight: std::sync::atomic::AtomicUsize::new(0),
                marked: std::sync::atomic::AtomicUsize::new(0),
                shown: std::sync::atomic::AtomicUsize::new(0),
                unblocked: tokio::sync::watch::Sender::new(()),
            }),
        }
    }

    /// A PV starting from `snapshot`: its value, alarm, time and user tag.
    pub fn from_snapshot(name: impl Into<RecordName>, snapshot: Snapshot) -> Self {
        let posted = PostedMeta::of(&snapshot);
        let pv = Self::new(name, snapshot.value);
        *pv.posted_meta.write() = posted;
        pv
    }

    /// This PV declaring `n` elements, where the value it starts with holds
    /// fewer, as a waveform's does whose `NORD` is below `NELM`. Its value may
    /// be a scalar now and an array next, as CA counts its elements and does
    /// not tell a scalar from an array of one.
    pub fn with_no_elements(mut self, n: u32) -> Self {
        self.elements = Elements::AtLeast(n);
        self.either_shape = true;
        self
    }

    /// This PV announcing `n` elements whatever value it holds: a proxy's PV
    /// for an upstream channel, whose count the upstream announced. Its value
    /// may be a scalar or an array, as [`Self::with_no_elements`]'s.
    pub fn announcing(mut self, n: u32) -> Self {
        self.elements = Elements::Exactly(n);
        self.either_shape = true;
        self
    }

    /// This PV having the CA type of its first value, not that value's own: a
    /// binding's PV of a value its program gave no type. CA clients are told
    /// DOUBLE of an `Int64`, so 4.7 after a 4 stays 4.7, and a value of
    /// another CA type becomes one of this. PVA does not serve such a PV.
    pub fn typed_by_ca(mut self) -> Self {
        self.typed_by_ca = Some(std::sync::atomic::AtomicBool::new(false));
        self
    }

    /// Whether `view`, which tells its clients the type of the value held, can
    /// serve this PV. It cannot one that is [`Self::typed_by_ca`], whose value
    /// may be of another type next; the first `view` told so is logged.
    pub fn serves_held_type(&self, view: &str) -> bool {
        let Some(logged) = &self.typed_by_ca else {
            return true;
        };
        if !logged.swap(true, Ordering::Relaxed) {
            tracing::warn!(pv = %self.name, "{view} does not serve a PV typed by CA");
        }
        false
    }

    /// This PV answering to its own name only, spelled whole: a proxy's PV for
    /// the upstream channel `X.VAL$`, whose `$` or filter the upstream has
    /// applied. None is applied to it here, and the PV `X.VAL` answers no
    /// `X.VAL$` or `X.VAL[0:1]`, each a channel of its own upstream.
    pub fn under_whole_name(mut self) -> Self {
        self.whole_name = true;
        self
    }

    /// Whether the PV answers to its whole name only
    /// ([`Self::under_whole_name`]).
    pub fn has_whole_name(&self) -> bool {
        self.whole_name
    }

    /// This PV relaying another one's events: a proxy's PV, whose source posts
    /// an event of its own when the rights it grants change. A server so posts
    /// none here for a change of the write right.
    pub fn relaying(mut self) -> Self {
        self.relay = true;
        self
    }

    /// Whether the PV relays another one's events ([`Self::relaying`]).
    pub fn is_relay(&self) -> bool {
        self.relay
    }

    /// C `dbAddr.no_elements`: what a channel to this PV advertises at create
    /// and clamps a request's count to. A shorter value does not lower it, so
    /// a fixed-count reply is zero-filled past the value as rsrv pads past
    /// `NORD` (camessage.c:563-567); a longer value raises it, unless the PV
    /// is [`Self::announcing`] its count.
    pub fn no_elements(&self) -> u32 {
        match self.elements {
            Elements::AtLeast(n) => n.max(self.value.read().count() as u32),
            Elements::Exactly(n) => n,
        }
    }

    /// The elements the value holds now.
    pub fn element_count(&self) -> u32 {
        self.value.read().count() as u32
    }

    /// The type its clients were told: that of its value, or CA's of it
    /// ([`Self::typed_by_ca`]).
    pub fn db_field_type(&self) -> crate::types::DbFieldType {
        self.told(&self.value.read())
    }

    fn told(&self, value: &EpicsValue) -> DbFieldType {
        told_type(value, self.typed_by_ca.is_some())
    }

    /// This PV with no value to serve yet: a GET parks and a monitor gets its
    /// first event when [`Self::make_ready`] supplies one — pcas's server-tool
    /// `read` returning `S_casApp_asyncCompletion` while the ca-gateway vc is
    /// not ready (gateVc.cc:1323-1347, casStrmClient.cc:2085-2097).
    pub fn pending(self) -> Self {
        self.serve(Serving::Nothing);
        self
    }

    /// Whether [`Self::make_ready`] is still owed.
    pub fn is_pending(&self) -> bool {
        self.serving() != Serving::Value
    }

    /// The source's events no longer reach this PV, so its value may be an old
    /// one: no monitor is given it and a GET asks the source
    /// ([`Self::set_read_refresh`]), until the source's next value is posted.
    /// The metadata stays good.
    pub fn outdate(&self) {
        let _value = self.value.write();
        self.end_read_ahead();
        self.current.store(false, Ordering::Release);
    }

    /// Whether the PV has a value and it is its source's of now, no
    /// [`Self::pending`] or [`Self::outdate`] standing.
    pub fn is_current(&self) -> bool {
        !self.is_pending() && self.current.load(Ordering::Acquire)
    }

    fn serving(&self) -> Serving {
        match self.serving.load(Ordering::Acquire) {
            0 => Serving::Nothing,
            1 => Serving::Source,
            _ => Serving::Value,
        }
    }

    fn serve(&self, serving: Serving) {
        self.serving.store(serving as u8, Ordering::Release);
    }

    /// Let a [`Self::pending`] PV's source serve it while it has no value, as
    /// ca-gateway without its cache does (gateVc.cc:1361-1369): the requests
    /// held meanwhile are sent as [`Self::make_ready`] sends them, later ones
    /// go through, and the read hook answers every GET. The monitors, and a
    /// GET without a read hook, still wait for [`Self::make_ready`].
    pub fn forward_pending(&self, reactor: &crate::runtime::task::Reactor) {
        let mut held = self.writes.held.lock();
        if self.serving() != Serving::Nothing {
            return;
        }
        let send = held.start_sending();
        self.serve(Serving::Source);
        drop(held);
        self.ready_wake.notify_waiters();
        if send {
            reactor.spawn(self.writes.clone().send_held());
        }
    }

    /// End [`Self::pending`] with `snapshot`, as ca-gateway's `vcAdd` →
    /// `vcNew` sets the vc ready and completes what queued while it was not
    /// (gateVc.cc:553-557, 944-962, 1018-1072): the requests held meanwhile
    /// go to a sender spawned on `reactor`, which sends each once its
    /// upstream admits it and one made before it is sent, then each
    /// parked GET is answered with `snapshot` and each active monitor attached
    /// meanwhile gets it as its first event; [`Self::enable_event`] gives the
    /// others theirs. A PV that is not pending ignores it.
    pub fn make_ready(&self, snapshot: Snapshot, reactor: &crate::runtime::task::Reactor) {
        self.end_pending(snapshot, true, reactor);
    }

    /// [`Self::make_ready`] with a `snapshot` its source's events do not
    /// follow yet: the PV is outdated ([`Self::outdate`]) from the start, and
    /// the post that makes it current is every monitor's first event.
    pub fn make_ready_outdated(&self, snapshot: Snapshot, reactor: &crate::runtime::task::Reactor) {
        self.end_pending(snapshot, false, reactor);
    }

    fn end_pending(
        &self,
        snapshot: Snapshot,
        current: bool,
        reactor: &crate::runtime::task::Reactor,
    ) {
        let mut held = self.writes.held.lock();
        if !self.is_pending() {
            return;
        }
        // Set in the hold that ends `Serving::Nothing`, so a write that finds
        // the PV ready goes behind the held ones.
        let send = held.start_sending();
        self.ready(held, snapshot, current);
        if send {
            reactor.spawn(self.writes.clone().send_held());
        }
    }

    /// [`Self::end_pending`]'s end, under the `held` lock.
    fn ready(&self, held: parking_lot::MutexGuard<'_, Held>, snapshot: Snapshot, current: bool) {
        let mut value = self.value.write();
        *self.posted_meta.write() = PostedMeta::of(&snapshot);
        *value = snapshot.value;
        self.current.store(current, Ordering::Release);
        self.serve(Serving::Value);
        // One write hold to the last post: a monitor attached or enabled after
        // it finds the PV ready and takes its own first event.
        if current {
            let waiting = self.subscribers.load();
            let first = Arc::new(self.snapshot_of(value.clone()));
            for sub in waiting.of(0).filter(|sub| sub.is_active()) {
                sub.post_single(first.clone());
            }
        }
        drop(value);
        drop(held);
        self.ready_wake.notify_waiters();
    }

    /// Send `forward`, the write a [`WriteHook`] accepted, as a put callback
    /// when `notify`. A PV with [`Serving::Nothing`] holds it instead, as
    /// ca-gateway queues a write to a vc that is not ready
    /// (gateVc.cc:1464-1482), and a PV whose sender still runs holds it
    /// behind the writes it sends; a destroyed one refuses it. Past
    /// `maxSimlWriteIO` held writes the write is postponed (gateVc.cc:1467),
    /// and on a ready PV past `maxSimlWriteIO` put callbacks in flight, the
    /// ones held behind its sender among them (gateVc.cc:1483), plain or
    /// not.
    pub(crate) async fn forward_write(
        &self,
        forward: WriteForward,
        notify: bool,
    ) -> Result<PutStarted, CaError> {
        let notified = {
            let held = self.writes.held.lock();
            self.take_write(held, forward, notify)?
        };
        match notified {
            Taken::Decided(started) => Ok(started),
            // gatePvData::put's -1, which ca-gateway returns from write().
            Taken::Plain(forward) => Ok(match forward(None).await {
                Ok(()) => PutStarted::Started(ProcessCompletion::Unprocessed),
                Err(_) => PutStarted::Failed(DbStatus::FAILED),
            }),
            Taken::Notify(forward, done, posted) => {
                let _ = forward(Some(done)).await;
                Ok(PutStarted::Posted(WriteEnd::pending(posted, &self.writes)))
            }
        }
    }

    /// [`Self::forward_write`]'s decision, under the `held` lock.
    fn take_write(
        &self,
        mut held: parking_lot::MutexGuard<'_, Held>,
        forward: WriteForward,
        notify: bool,
    ) -> Result<Taken, CaError> {
        self.refuse_if_destroyed()?;
        let ready = self.serving() != Serving::Nothing;
        if ready && self.writes.in_flight.load(Ordering::SeqCst) >= MAX_SIMUL_WRITE_IO {
            // A put callback that ends after the subscribe wakes it; one that
            // ended before it shows in the second count.
            let blocked = IoBlocked(self.writes.unblocked.subscribe());
            if self.writes.in_flight.load(Ordering::SeqCst) >= MAX_SIMUL_WRITE_IO {
                return Ok(Taken::Decided(PutStarted::Postponed(blocked)));
            }
        }
        if held.holds(self.serving()) {
            // Only this lock's holders change the count, so no wake is lost.
            if held.writes > MAX_SIMUL_WRITE_IO {
                return Ok(Taken::Decided(PutStarted::Postponed(IoBlocked(
                    self.writes.unblocked.subscribe(),
                ))));
            }
            let (done, posted) = crate::runtime::sync::oneshot::channel();
            let done = match (notify, ready) {
                (false, _) => DeferredDone::Plain(done),
                (true, false) => DeferredDone::Held(done),
                (true, true) => DeferredDone::Counted(WriteDone::start(&self.writes, done)),
            };
            held.push(HeldRequest::Write(DeferredWrite { forward, done }));
            return Ok(Taken::Decided(PutStarted::Posted(WriteEnd::pending(
                posted,
                &self.writes,
            ))));
        }
        if !notify {
            return Ok(Taken::Plain(forward));
        }
        // Counted under the lock, so concurrent writes cannot pass the bound
        // together. A forward that fails has dropped `done`, which posts the
        // failure: ca-gateway posts it and still answers asyncCompletion
        // (gateVc.cc:1504-1510).
        let (done, posted) = crate::runtime::sync::oneshot::channel();
        let done = WriteDone::start(&self.writes, done);
        Ok(Taken::Notify(forward, done, posted))
    }

    /// Park until a GET can be answered, and from where, none for the
    /// stored value; `Err` if the PV is destroyed first, as C's `delete vc`
    /// drops the queued reads unanswered (gatePv.cc:599). A [`ReadForward`]
    /// is not waited for: [`Self::forward_read`] holds the read in its order.
    async fn until_readable(&self) -> Result<Option<ReadSource>, CaError> {
        loop {
            // Taken before the checks, so a wake between them is kept.
            let woken = self.ready_wake.notified();
            let serving = self.serving();
            let source = self.read_source();
            if match &source {
                None => serving == Serving::Value,
                Some(ReadSource::Fetch(_)) => serving != Serving::Nothing,
                Some(ReadSource::Forward(_)) => true,
            } {
                return Ok(source);
            }
            if self.is_destroyed() {
                return Err(CaError::Disconnected);
            }
            woken.await;
        }
    }

    /// Install (or replace) the shadow DBR_GR_*/DBR_CTRL_*/enum
    /// metadata served on this PV's snapshots. Used by the CA / PVA
    /// gateway after fetching the upstream IOC's control metadata. See
    /// [`PvMetadata`]. [`Self::refresh_property`] publishes the change to
    /// downstream property monitors too.
    pub fn set_metadata(&self, metadata: PvMetadata) {
        self.set_metadata_seeded(metadata, false);
    }

    /// [`Self::set_metadata`], where `precision_seeded` tells a real without a
    /// precision, which a `DBR_CTRL_*` gives precision 0 and an IOC shows as
    /// a `DBR_STRING` with 6 digits.
    pub fn set_metadata_seeded(&self, metadata: PvMetadata, precision_seeded: bool) {
        *self.metadata.write() = ShadowMetadata {
            metadata,
            precision_seeded,
        };
    }

    /// Snapshot (clone) of the installed shadow metadata; empty
    /// (`Default`) for a plain local PV.
    pub fn metadata(&self) -> PvMetadata {
        self.metadata.read().metadata.clone()
    }

    /// Fill any metadata field the snapshot leaves `None` from the
    /// installed shadow metadata. A field the caller already populated
    /// (e.g. a gateway snapshot that carried its own metadata) wins —
    /// this only supplies what is otherwise absent, so every emission
    /// path serves the upstream metadata uniformly without clobbering a
    /// richer source.
    fn apply_metadata(&self, snap: &mut Snapshot) {
        let shadow = self.metadata.read();
        let meta = &shadow.metadata;
        if snap.display.is_none() {
            snap.display = meta.display.clone();
            snap.precision_seeded = shadow.precision_seeded;
        }
        if snap.control.is_none() {
            snap.control = meta.control.clone();
        }
        if snap.enums.is_none() {
            snap.enums = meta.enums.clone();
        }
        // A bare PV has no `rset`, so "which properties does this channel
        // supply" is answered by what metadata it actually HAS: a proxy that
        // shadowed an upstream IOC's display/control/enum info supplies those
        // properties, a mailbox PV that nobody gave metadata to supplies none.
        // Assigned here, in the one owner of a bare PV's metadata, so the mask
        // and the values it describes cannot disagree.
        // See [`crate::server::snapshot::PropertySupport`].
        snap.properties = PropertySupport {
            units: snap.display.is_some(),
            precision: snap.display.is_some(),
            graphic_double: snap.display.is_some(),
            alarm_double: snap.display.is_some(),
            control_double: snap.control.is_some(),
            enum_strs: snap.enums.is_some(),
        }
        .narrowed_to_field(self.told(&snap.value), false);
        snap.typed_by_ca = self.typed_by_ca.is_some();
    }

    /// Install an access hook. Replaces any previously
    /// installed hook.
    pub fn set_access_hook(&self, hook: AccessHook) {
        *self.access_hook.write() = Some(hook);
    }

    /// Snapshot of the installed access hook (clone of the `Arc`), or
    /// `None`. Consulted by the CA server's `compute_access`; cheap and
    /// non-async, like [`Self::write_hook`].
    pub fn access_hook(&self) -> Option<AccessHook> {
        self.access_hook.read().clone()
    }

    /// Install an attach hook. Replaces any previously installed hook; what
    /// the old one handed out still closes through it.
    pub fn set_attach_hook(&self, hook: AttachHook) {
        *self.attach_hook.write() = Some(hook);
    }

    /// Tell the attach hook a server opened `what` on this PV; the server
    /// holds the result until it closes it. `None` without a hook.
    pub fn attachment(&self, what: Attach) -> Option<Attached> {
        let hook = self.attach_hook.read().clone()?;
        Some(hook(what))
    }

    /// Install a read hook. Replaces any previously-installed hook.
    /// Used by the CA gateway's no-cache mode so each downstream GET is
    /// served by a fresh upstream fetch. See [`ReadHook`].
    pub fn set_read_hook(&self, hook: ReadHook) {
        *self.read_source.write() = Some(ReadSource::Fetch(hook));
    }

    /// [`Self::set_read_hook`] with one that answers each read itself.
    pub fn set_read_forward(&self, forward: ReadForward) {
        *self.read_source.write() = Some(ReadSource::Forward(forward));
    }

    /// Give a PV that answers reads with its stored value, which follows its
    /// source, a way to read that source: `refresh` gives what it reads to
    /// [`Self::show_read`] before it answers the [`ReadDone`]. A client's
    /// write goes to the source
    /// and comes back as an update, so a read behind it that must show it or
    /// something newer goes through [`Self::refresh_with`] first. Only a
    /// server that can answer a read later asks.
    pub fn set_read_refresh(&self, refresh: ReadForward) {
        *self.read_refresh.write() = Some(refresh);
    }

    /// Mark what the source did for a client's write, for a server to call
    /// each time before the client can act on it: once this PV took the write,
    /// and as its put callback is answered, since the source answers it ahead
    /// of the updates for what the write set going. Only a refresh sent from
    /// here on is known to show it. `None` for a PV without
    /// [`Self::set_read_refresh`].
    pub fn mark_write(&self) -> Option<WriteMark> {
        self.read_refresh.read().as_ref()?;
        Some(WriteMark(
            self.writes.marked.fetch_add(1, Ordering::SeqCst) + 1,
        ))
    }

    /// Whether the stored value is known to be behind what `mark` tells of.
    pub fn shows(&self, mark: WriteMark) -> bool {
        self.writes.shown.load(Ordering::SeqCst) >= mark.0
    }

    fn read_source(&self) -> Option<ReadSource> {
        self.read_source.read().clone()
    }

    /// Snapshot of the installed read hook (clone of the `Arc`), or
    /// `None`. Cheap and non-async, like [`Self::write_hook`]: the read
    /// lock is released before the cloned `Arc` returns, so the caller's
    /// subsequent `await` on the hook holds no lock.
    pub fn read_hook(&self) -> Option<ReadHook> {
        Some(match self.read_source()? {
            ReadSource::Fetch(hook) => hook,
            ReadSource::Forward(forward) => Arc::new(move |dbr_type| {
                let (done, answered) = ReadDone::to_wait_for();
                let sent = forward(dbr_type, done);
                Box::pin(async move {
                    sent.await;
                    answered.await
                })
            }),
        })
    }

    /// Install a write hook. Replaces any previously-installed hook.
    pub fn set_write_hook(&self, hook: WriteHook) {
        *self.write_hook.write() = Some(hook);
    }

    /// Remove any installed write hook.
    pub fn clear_write_hook(&self) {
        *self.write_hook.write() = None;
    }

    /// Snapshot of the installed write hook (clone of the `Arc`), or
    /// `None` if none. Used by the CA TCP write path; cheap and
    /// non-async — the read lock is released before the cloned `Arc`
    /// returns, so the caller's subsequent `await` on the hook does
    /// not hold any lock.
    pub fn write_hook(&self) -> Option<WriteHook> {
        self.write_hook.read().clone()
    }

    /// The time [`Self::snapshot`] gives: the posted one, or now while none
    /// is posted.
    pub(crate) fn time(&self) -> WallTime {
        let posted = self.posted_meta.read();
        match (&posted.read_ahead, &posted.stamp) {
            (Some(read), _) => read.timestamp,
            (None, Some(stamp)) => stamp.timestamp,
            (None, None) => crate::runtime::time::now_wall(),
        }
    }

    /// Get the current value.
    ///
    /// Synchronous: a single-expression read-lock clone with no `.await`,
    /// so the value-read path carries no reactor dependency (sans-io).
    pub fn get(&self) -> EpicsValue {
        let value = self.value.read();
        match &self.posted_meta.read().read_ahead {
            Some(read) => read.value.clone(),
            None => value.clone(),
        }
    }

    /// Show the GETs of this PV `read`, which its source answered ahead of the
    /// updates it sent before ([`Self::set_read_refresh`]). To the monitors it
    /// is no value: the next store, though it may be of an older one, ends it,
    /// as an alarm and [`Self::outdate`] do, and [`Self::posted`] leaves it
    /// out. `read` is given back as it is shown; on `Err` it is refused as by
    /// [`Self::set`], and is not shown.
    pub fn show_read(&self, mut read: Snapshot) -> Result<Snapshot, DbStatus> {
        let value = self.value.write();
        read.value = self.fitted(&value, read.value, Contract::Owners)?;
        self.posted_meta.write().read_ahead = Some(Box::new(read.clone()));
        Ok(read)
    }

    /// In a hold of `value`, by a loss of the source.
    fn end_read_ahead(&self) {
        self.posted_meta.write().read_ahead = None;
    }

    /// Build a Snapshot for this bare PV.
    ///
    /// A `ProcessVariable` is a non-record-backed channel: it has no
    /// alarm engine, no DESC/EGU/PREC metadata and no timestamp user
    /// tag of its own. The snapshot is therefore value + `NO_ALARM` +
    /// wall-clock now, with `user_tag` = 0. Display / control / enum
    /// metadata is `None` *unless* a proxy installed it via
    /// [`Self::set_metadata`] (the CA / PVA gateway shadowing an
    /// upstream IOC) — see `Self::apply_metadata`. Record-backed
    /// channels build their snapshot via
    /// `RecordInstance::snapshot_for_field`, which carries the record's
    /// own alarm/metadata. The only path that injects a non-zero alarm
    /// onto a bare PV is [`Self::post_alarm`] (used by the gateway
    /// adapter to surface upstream disconnect).
    pub fn snapshot(&self) -> Snapshot {
        let value = self.value.read();
        let posted = self.posted_meta.read();
        let mut snap = match &posted.read_ahead {
            Some(read) => (**read).clone(),
            None => posted.stamped(value.clone()),
        };
        drop(posted);
        self.place(&mut snap);
        snap
    }

    /// [`Self::snapshot`] for a monitor: the value of the last store, which
    /// the next event follows, where [`Self::show_read`] shows a GET another.
    pub fn posted(&self) -> Snapshot {
        let value = self.value.read();
        self.snapshot_of(value.clone())
    }

    /// The next [`Snapshot::place`], for what the caller reads or posts in
    /// its hold of `value`.
    fn next_place(&self) -> Option<NonZeroU64> {
        NonZeroU64::new(self.places.fetch_add(1, Ordering::Relaxed) + 1)
    }

    /// [`Self::posted`] around `value`, in the caller's hold of it.
    fn snapshot_of(&self, value: EpicsValue) -> Snapshot {
        let mut snap = self.posted_meta.read().stamped(value);
        self.place(&mut snap);
        snap
    }

    /// Give `snap`, read in the caller's hold of `value`, its place and this
    /// PV's metadata.
    fn place(&self, snap: &mut Snapshot) {
        snap.place = self.next_place();
        self.apply_metadata(snap);
    }

    /// `event` as a GET at delivery reads it: options from this PV now
    /// (`getOptions`, `dbAccess.c:336-414`), value, alarm, time and utag
    /// from the log.
    fn delivered(&self, event: &MonitorEvent) -> Snapshot {
        // A by-reference log holds no value: the stored one is read here.
        let value = match event.value() {
            LogValue::Ref => self.value.read().clone(),
            _ => EpicsValue::Long(0),
        };
        let mut snap = Snapshot::new(value, 0, 0, std::time::SystemTime::UNIX_EPOCH);
        if let Some(stamp) = &self.posted_meta.read().stamp {
            snap.alarm.ackt = stamp.alarm.ackt;
            snap.alarm.acks = stamp.alarm.acks;
        }
        event.write_log_over(&mut snap);
        // Properties narrow to the value's type, so the log goes in first.
        self.apply_metadata(&mut snap);
        snap
    }

    /// Build the snapshot served on a one-shot client GET
    /// (`CA_PROTO_READ` / `CA_PROTO_READ_NOTIFY`).
    ///
    /// When a [`ReadHook`] is installed (the CA gateway's no-cache mode),
    /// the snapshot is fetched fresh through the hook, for the DBR type the
    /// client asked for, and the shadow's last-known property metadata
    /// (display/control/enum) is overlaid for what it does not carry; on hook
    /// error the failure propagates so the server can answer `ECA_GETFAIL`,
    /// matching C ca-gateway forwarding each read to the IOC under
    /// `-no_cache` (`gateVc.cc:1361-1369`, `gatePv.cc:976`/`:1789-1794`).
    /// Without a hook this is exactly [`Self::snapshot`] wrapped in `Ok`,
    /// so the GET path is unchanged for every record-backed and cached PV.
    ///
    /// Only the GET path calls this; monitor fan-out, the initial monitor
    /// event, and access-rights re-posts keep using [`Self::posted`]
    /// (the stored value), so a no-cache PV still backs a downstream
    /// monitor with its upstream subscription's events rather than a
    /// per-event upstream get.
    ///
    /// A [`Self::pending`] PV parks the read until [`Self::make_ready`], or
    /// with a read hook [`Self::forward_pending`], and fails it if the PV is
    /// destroyed first.
    pub async fn read_snapshot(&self, dbr_type: u16) -> Result<Snapshot, CaError> {
        let mut snap = match self.until_readable().await? {
            None if self.is_current() => return Ok(self.snapshot()),
            None => {
                let (done, answered) = ReadDone::to_wait_for();
                self.refresh(dbr_type, done).await;
                answered.await?
            }
            // Never graft the fresh value onto the stored snapshot's
            // alarm/time, which may be stale or the bare-PV default.
            Some(ReadSource::Fetch(hook)) => hook(dbr_type).await?,
            Some(ReadSource::Forward(forward)) => {
                let (done, answered) = ReadDone::to_wait_for();
                self.forward_read(forward, dbr_type, done).await;
                answered.await?
            }
        };
        self.apply_metadata(&mut snap);
        Ok(snap)
    }

    /// [`Self::read_snapshot`] answered by `done`, where the answer is found:
    /// with a [`ReadForward`] by the task that posts this PV's events, in the
    /// place the value has among them, so `done` must neither block nor wait.
    /// It is called once, or never if the PV is destroyed before the read is
    /// sent or its [`ReadAsker`] is dropped, which takes the read back
    /// wherever it is. The future resolves when the read is sent; dropped
    /// before, it answers [`CaError::Disconnected`].
    ///
    /// Reads whose futures are first polled one after the other are sent in
    /// that order, behind the writes this PV took before them.
    pub async fn read_with(self: Arc<Self>, dbr_type: u16, done: ReadDone) {
        let source = match self.until_readable().await {
            Ok(None) if self.is_current() => return done.answer(Ok(self.snapshot())),
            Ok(source) => source,
            Err(e) => return done.answer(Err(e)),
        };
        self.add_metadata(&done);
        match source {
            Some(ReadSource::Fetch(hook)) => done.answer(hook(dbr_type).await),
            Some(ReadSource::Forward(forward)) => self.forward_read(forward, dbr_type, done).await,
            None => self.refresh(dbr_type, done).await,
        }
    }

    /// Read this PV's source anew ([`Self::set_read_refresh`]), behind every
    /// write it took so far: the value `done` gets shows all that was marked
    /// before ([`Self::mark_write`]) or something newer.
    /// `done` is called and the future resolves as in [`Self::read_with`].
    pub async fn refresh_with(self: Arc<Self>, dbr_type: u16, done: ReadDone) {
        self.add_metadata(&done);
        self.refresh(dbr_type, done).await
    }

    fn add_metadata(self: &Arc<Self>, done: &ReadDone) {
        let pv = self.clone();
        done.map(move |result| {
            result.map(|mut snap| {
                pv.apply_metadata(&mut snap);
                snap
            })
        });
    }

    async fn refresh(&self, dbr_type: u16, mut done: ReadDone) {
        done.refreshes = Some(Refresh {
            behind: self.writes.marked.load(Ordering::SeqCst),
            writes: self.writes.clone(),
        });
        let refresh = self.read_refresh.read().clone();
        match refresh {
            Some(refresh) => self.forward_read(refresh, dbr_type, done).await,
            None => done.answer(Ok(self.snapshot())),
        }
    }

    /// Send a read through `forward`, behind the requests this PV holds.
    async fn forward_read(&self, forward: ReadForward, dbr_type: u16, done: ReadDone) {
        let read = DeferredRead {
            forward,
            dbr_type,
            done,
        };
        let taken = {
            let mut held = self.writes.held.lock();
            if !self.is_destroyed() && held.holds(self.serving()) {
                let (sent, sending) = crate::runtime::sync::oneshot::channel();
                held.push_read(HeldRead { read, sent }, &self.writes);
                Ok(sending)
            } else {
                Err(read)
            }
        };
        match taken {
            // Its sender drops the other end when it is through with the read.
            Ok(sending) => {
                let _ = sending.await;
            }
            Err(read) => read.send().await,
        }
    }

    /// Synchronous companion to [`Self::read_snapshot`] for the one-shot GET
    /// path (`CA_PROTO_READ` / `CA_PROTO_READ_NOTIFY`).
    ///
    /// `Some(snapshot)` when NO read hook is installed — the sans-io GET that
    /// every record-backed and cached PV takes: [`Self::snapshot`] of the
    /// stored value, produced with no `.await` and no reactor dependency.
    /// `None` when a gateway no-cache [`ReadHook`] IS installed, whose `hook()`
    /// is a genuine upstream network GET, or while the PV is not
    /// [`Self::is_current`]; the caller must then take the async
    /// [`Self::read_snapshot`] instead. This keeps the hook / no-hook decision
    /// in one owner, in lockstep with `read_snapshot` — the only difference is
    /// that the async wait is surfaced to the caller as `None` rather than
    /// performed here.
    pub fn read_snapshot_local(&self) -> Option<Snapshot> {
        if !self.is_current() {
            return None;
        }
        match self.read_source() {
            Some(_) => None,
            None => Some(self.snapshot()),
        }
    }

    /// `value` in the type and shape of `held`, which the PV's clients opened
    /// it with, converted as [`Snapshot::put_value`] converts a put but for what
    /// `contract` refuses. The rule of every value this PV stores or posts after
    /// its first.
    #[inline]
    fn fitted(
        &self,
        held: &EpicsValue,
        value: EpicsValue,
        contract: Contract,
    ) -> Result<EpicsValue, DbStatus> {
        match self.conversion(held, &value) {
            None => Ok(value),
            Some((to, shape)) => put_converted(
                value,
                to,
                shape,
                self.metadata.read().metadata.enums.as_ref(),
                contract,
            ),
        }
    }

    /// The type and shape [`Self::fitted`] converts `value` to, `None` when it
    /// has them.
    fn conversion(&self, held: &EpicsValue, value: &EpicsValue) -> Option<(DbFieldType, PutShape)> {
        let retyped = retyped(held, value, self.typed_by_ca.is_some());
        let shape = match self.either_shape {
            true => PutShape::Either,
            false => PutShape::of(held),
        };
        let fits = shape == PutShape::Either || shape == PutShape::of(value);
        (!fits || retyped.is_some()).then(|| (retyped.unwrap_or(value.db_field_type()), shape))
    }

    /// The owner's write: store `new_value` in the type and shape the PV has
    /// ([`Snapshot::put_value`]) and notify all subscribers. On `Err` it has no
    /// conversion, or the PV is a whole number with no room for it
    /// ([`EpicsValue::first_without_room`]: 70000 for a `Short`, NaN), and the
    /// PV keeps what it holds and posts nothing. To give a PV another type,
    /// [`PvDatabase::reopen_simple_pv`](crate::server::database::PvDatabase::reopen_simple_pv).
    pub fn set(&self, new_value: EpicsValue) -> DbResult {
        self.set_with_origin(new_value, 0)
    }

    /// [`Self::set`] tagged with the writer's origin: the value post carries
    /// `origin` so an origin-aware consumer can recognise (and skip) the
    /// writer's own event — the simple-PV side of the
    /// `put_pv_and_post_with_origin` self-write contract. Origin 0 is the
    /// untagged default (never filtered).
    pub fn set_with_origin(&self, new_value: EpicsValue, origin: u64) -> DbResult {
        let mut value = self.value.write();
        let new_value = self.fitted(&value, new_value, Contract::Owners)?;
        *value = new_value;
        self.current.store(true, Ordering::Release);
        // A plain value write carries no explicit alarm/time — revert to
        // the bare-PV default so a stale full-snapshot's metadata does
        // not linger on a value the client never stamped.
        *self.posted_meta.write() = PostedMeta::default();
        self.notify_subscribers(&value, origin);
        Ok(())
    }

    /// A client's put: [`Self::set`], storing no alarm and the time now. A
    /// number the PV's type has no room for becomes what C's cast makes of it.
    pub fn put(&self, value: EpicsValue) -> DbResult {
        self.update_snapshot(|held| {
            held.value = value;
            held.alarm = Default::default();
            held.timestamp = crate::runtime::time::now_wall();
            held.user_tag = 0;
            Ok(())
        })
    }

    /// Set value from a full snapshot (value + alarm + timestamp) and post
    /// it to every value, log and alarm monitor. The value is converted or
    /// refused as [`Self::set`] does it.
    pub fn set_snapshot(&self, snapshot: Snapshot) -> DbResult {
        use crate::server::recgbl::EventMask;
        self.set_snapshot_as(
            snapshot,
            EventMask::VALUE | EventMask::LOG | EventMask::ALARM,
        )
    }

    /// [`Self::set_snapshot`] posting to the monitors that select `post`
    /// alone, as C ca-gateway's `vcPostEvent(mask)` does: the gateway posts
    /// `DBE_ALARM` only on a status or severity change.
    pub fn set_snapshot_as(
        &self,
        snapshot: Snapshot,
        post: crate::server::recgbl::EventMask,
    ) -> DbResult {
        self.store(self.value.write(), snapshot, post, Contract::Owners)
    }

    /// [`Self::set_snapshot`] of what `change` makes of the stored snapshot,
    /// with no other write between the read and the store; alarm monitors get
    /// it only when the alarm changed. Its value is a client's, converted as
    /// [`Self::put`] converts it. On `Err` the PV keeps what it holds and
    /// posts nothing. `change` runs under the PV's value lock, so it must not
    /// reach for this PV.
    pub fn update_snapshot<E: From<DbStatus>>(
        &self,
        change: impl FnOnce(&mut Snapshot) -> Result<(), E>,
    ) -> Result<(), E> {
        use crate::server::recgbl::EventMask;
        let value = self.value.write();
        let mut snapshot = self.snapshot_of(value.clone());
        let alarm = snapshot.alarm.clone();
        change(&mut snapshot)?;
        let mut post = EventMask::VALUE | EventMask::LOG;
        if snapshot.alarm != alarm {
            post |= EventMask::ALARM;
        }
        self.store(value, snapshot, post, Contract::Put)?;
        Ok(())
    }

    /// Store `snapshot` and post it in one `value` hold, as every write of
    /// this PV does: a read never pairs one write's value with another's
    /// alarm, and a monitor's last event is the last write. One that posts
    /// nothing does not end [`Self::outdate`].
    fn store(
        &self,
        mut value: parking_lot::RwLockWriteGuard<'_, EpicsValue>,
        mut snapshot: Snapshot,
        post: crate::server::recgbl::EventMask,
        contract: Contract,
    ) -> DbResult {
        snapshot.value = self.fitted(&value, snapshot.value, contract)?;
        *value = snapshot.value.clone();
        // Persist the posted alarm/time/userTag so a later GET reflects
        // the full posted value, not just the live monitor fan-out.
        *self.posted_meta.write() = PostedMeta::of(&snapshot);
        if !post.is_empty() {
            self.current.store(true, Ordering::Release);
        }
        self.deliver(&value, post, snapshot, 0, Posted::Stored);
        Ok(())
    }

    /// Post `snapshot` to the monitors that select `post`, leaving the
    /// stored value, alarm and time as they are. Its value is converted or
    /// refused as [`Self::set`] does it.
    pub fn post_snapshot(
        &self,
        mut snapshot: Snapshot,
        post: crate::server::recgbl::EventMask,
    ) -> DbResult {
        let value = self.value.read();
        snapshot.value = self.fitted(&value, snapshot.value, Contract::Owners)?;
        self.deliver(&value, post, snapshot, 0, Posted::Alone);
        Ok(())
    }

    /// Post the stored value again, as metadata that came late shows it: to
    /// the monitors that show metadata and to those selecting `DBE_PROPERTY`.
    /// To another it would be one value sent twice, and so to one whose event
    /// still waits, which is shown as the metadata is at its delivery.
    /// `false`: the PV is not [`Self::is_current`], and what makes it so posts
    /// instead.
    pub fn post_metadata(&self) -> bool {
        use crate::server::recgbl::EventMask;
        let value = self.value.read();
        if !self.is_current() {
            return false;
        }
        let post = EventMask::VALUE | EventMask::ALARM | EventMask::PROPERTY;
        let snapshot = self.snapshot_of(value.clone());
        self.deliver_to(&value, post, snapshot, 0, Posted::Stored, |sub| {
            (sub.shows_metadata || sub.delivered_mask(EventMask::PROPERTY).is_some())
                && sub.sink.report().npend == 0
        });
        true
    }

    fn deliver(
        &self,
        held: &EpicsValue,
        post: crate::server::recgbl::EventMask,
        snapshot: Snapshot,
        origin: u64,
        posted: Posted,
    ) {
        self.deliver_to(held, post, snapshot, origin, posted, |_| true);
    }

    /// Single delivery owner: emit `snapshot` to every live subscriber
    /// that `takes` it and whose `DBE_*` mask intersects `post`.
    ///
    /// Every emission path ([`Self::notify_subscribers`] value posts,
    /// [`Self::post_alarm`], [`Self::set_snapshot_as`] and
    /// [`Self::post_snapshot`] gateway posts, [`Self::post_property`])
    /// routes through here so the mask gate (`caEventMask &
    /// pevent->select`, `dbEvent.c:896-900`), the per-subscriber
    /// channel-filter chain, and the slow-consumer
    /// coalesce-overflow accounting are applied identically — one event
    /// class differs per caller, nothing else. The snapshot is built once
    /// by the caller (one timestamp per logical event); each subscriber gets
    /// a fixed field log of it, a wide value read at delivery only when it
    /// is the one the PV stores.
    ///
    /// `_held` is the caller's hold of [`Self::value`], from the event's place
    /// to its last monitor: [`Self::disable_event`] waits for it.
    fn deliver_to(
        &self,
        _held: &EpicsValue,
        post: crate::server::recgbl::EventMask,
        snapshot: Snapshot,
        origin: u64,
        posted: Posted,
        takes: impl Fn(&Subscriber) -> bool,
    ) {
        // A pending PV's only event is the one `make_ready` gives.
        if self.is_pending() {
            return;
        }
        // Same ambient-origin inheritance as the record funnels
        // (`notify_field_with_origin` / `notify_from_snapshot`): a post
        // carrying no origin of its own inherits the current thread's
        // ambient write origin, so a simple PV written from inside an
        // in-process writer's synchronous put cascade tags its event
        // with the writer's origin too. 0 outside any scope.
        let origin = if origin != 0 {
            origin
        } else {
            crate::server::record::ambient_write_origin()
        };
        let subs = self.subscribers.load();
        let mut burst = PostBurst::new();
        let mut head = None;
        let mut held = None;
        for sub in subs.of(0) {
            // Paused subscribers (`db_event_disable`) receive nothing —
            // skip before any work so a disabled monitor stops the event
            // flow at the source.
            if !sub.is_active() {
                continue;
            }
            // Gate and narrow in one step: `Subscriber::delivered_mask`
            // owns C's twice-used `caEventMask & pevent->select`.
            let Some(mask) = sub.delivered_mask(post) else {
                continue;
            };
            if !takes(sub) {
                continue;
            }
            // The channel-filter chain may suppress this event (e.g.
            // `dbnd` deadband not crossed); the event's mask tells value
            // filters whether to pass through (446e0d4a). The queue appends,
            // or replaces this monitor's last entry in place when it is in
            // flow control or nearly full.
            // The snapshot may be one read from another record or PV.
            let head = head.get_or_insert_with(|| LogHead {
                place: self.next_place(),
                ..LogHead::of(&snapshot)
            });
            match posted {
                Posted::Stored => sub.post(&mut burst, head, Some(&snapshot.value), origin, mask),
                Posted::Alone => {
                    sub.post_held(&mut burst, head, &snapshot.value, &mut held, origin, mask)
                }
            }
        }
    }

    /// Push a fresh monitor event holding the current value but with
    /// the supplied alarm severity/status. Used by the PVA / CA
    /// gateway adapter to surface upstream-disconnect to downstream
    /// monitor subscribers without dropping the simple PV (which
    /// would force every downstream client into ECA_DISCONN +
    /// reconnect storms when the upstream is just briefly
    /// unreachable). Mirrors gatePvData::death's "alarm-post"
    /// alternative discussed in the C++ ca-gateway audit.
    pub fn post_alarm(&self, severity: u16, status: u16) {
        use crate::server::recgbl::EventMask;
        let value = self.value.read();
        self.end_read_ahead();
        let now = crate::runtime::time::now_wall();
        let snapshot = Snapshot::new(value.clone(), status, severity, now);
        // ALARM|LOG so DBE_LOG (archiver) subscribers receive alarm events.
        self.deliver(
            &value,
            EventMask::ALARM | EventMask::LOG,
            snapshot,
            0,
            Posted::Stored,
        );
    }

    /// Post a `DBE_PROPERTY` monitor event carrying the decoded upstream
    /// CTRL event `snapshot` — its value plus the upstream status /
    /// severity and timestamp — so downstream property-change monitors
    /// re-read the installed units / precision / limits / enum labels at
    /// delivery with the *upstream* alarm state.
    ///
    /// For an upstream `DBE_PROPERTY` event (metadata changed), which
    /// [`Self::refresh_property`] installs and posts in one step. The caller
    /// supplies the snapshot rather than
    /// this method synthesising one: C ca-gateway decodes the upstream
    /// `DBR_CTRL_*` callback and re-posts the value with `setStatSevr()`
    /// status/severity preserved (`gatePv.cc:2413-2438`,
    /// `runValueDataCB`), leaving the timestamp as the control DBR carries
    /// none — it must NOT be replaced with a fresh `NO_ALARM` /
    /// wall-clock-now snapshot just because metadata changed. Pass the
    /// timestamp the upstream value carried (the control event has none of
    /// its own); pass `status`/`severity` from the upstream CTRL payload.
    /// Property events are a distinct class from value/alarm: only
    /// `DBE_PROPERTY` subscribers receive them.
    pub async fn post_property(&self, snapshot: Snapshot) -> DbResult {
        self.post_snapshot(snapshot, crate::server::recgbl::EventMask::PROPERTY)
    }

    /// [`Self::set_metadata`] of `metadata` and [`Self::post_property`] of
    /// `snapshot`, whose enum label is one of `metadata`'s. On `Err` the value
    /// is refused as by [`Self::set`] and the PV keeps the metadata it had.
    pub fn refresh_property(&self, metadata: PvMetadata, snapshot: Snapshot) -> DbResult {
        let value = self.value.read();
        let snapshot = self.fitted_to(&value, &metadata, snapshot)?;
        self.set_metadata(metadata);
        let post = crate::server::recgbl::EventMask::PROPERTY;
        self.deliver(&value, post, snapshot, 0, Posted::Alone);
        Ok(())
    }

    /// `snapshot` as [`Self::set_snapshot`] would store it once the PV serves
    /// `metadata`, one of whose labels a text put to an enum names. On `Err`
    /// its value is refused as by [`Self::set`]: a caller asks before it
    /// installs the metadata such a value came with.
    pub fn fitted_with(
        &self,
        metadata: &PvMetadata,
        snapshot: Snapshot,
    ) -> Result<Snapshot, DbStatus> {
        self.fitted_to(&self.value.read(), metadata, snapshot)
    }

    fn fitted_to(
        &self,
        held: &EpicsValue,
        metadata: &PvMetadata,
        mut snapshot: Snapshot,
    ) -> Result<Snapshot, DbStatus> {
        let conversion = self.conversion(held, &snapshot.value);
        if let Some((to, shape)) = conversion {
            snapshot.value = put_converted(
                snapshot.value,
                to,
                shape,
                metadata.enums.as_ref(),
                Contract::Owners,
            )?;
        }
        Ok(snapshot)
    }

    /// Notify all subscribers of a new value, tagged with the writer's
    /// `origin` (0 = untagged).
    fn notify_subscribers(&self, value: &EpicsValue, origin: u64) {
        use crate::server::recgbl::EventMask;
        let snapshot = Snapshot::new(value.clone(), 0, 0, crate::runtime::time::now_wall());
        // VALUE|LOG so DBE_LOG (archiver) subscribers receive value events.
        self.deliver(
            value,
            EventMask::VALUE | EventMask::LOG,
            snapshot,
            origin,
            Posted::Stored,
        );
    }

    /// Add an in-process subscriber, attached to an event queue of its own.
    ///
    /// C `db_add_event(ctx, ...)` puts a monitor on the queue chain of the
    /// `event_user` (client) that owns it. An in-process consumer is its own
    /// client, so it gets its own [`EventUser`] — nothing else shares its
    /// queue, and flow control (a CA circuit concept) never engages on it.
    /// The CA server, whose subscriptions DO share one circuit-wide queue, uses
    /// [`Self::add_subscriber_on`].
    pub fn add_subscriber(
        self: &Arc<Self>,
        sid: u32,
        data_type: DbFieldType,
        mask: u16,
    ) -> Result<EventReader, SubscribeRefused> {
        self.add_subscriber_on(&EventUser::new(), sid, data_type, mask, no_context())
    }

    /// Add a subscriber whose events are queued on `user`'s event queue —
    /// C `db_add_event` with the circuit's `event_user` as context. Every
    /// subscription on one CA circuit shares that queue, and therefore its
    /// `nDuplicates`: a duplicate queued for one of them releases the
    /// EVENTS_OFF drain for all of them (`dbEvent.c:947`).
    ///
    /// Refuses with [`SubscribeRefused::CapReached`] when the per-PV subscriber
    /// cap is reached (defends
    /// against a misbehaving client opening many MONITOR ops against one shared
    /// PV; the per-channel cap limits channels but not subscriber rows on a
    /// single PV). Operators override it via `EPICS_CAS_MAX_SUBSCRIBERS_PER_PV`.
    pub fn add_subscriber_on(
        self: &Arc<Self>,
        user: &EventUser,
        sid: u32,
        data_type: DbFieldType,
        mask: u16,
        context: &DeliveryContext,
    ) -> Result<EventReader, SubscribeRefused> {
        // One value hold, so a `make_ready` finds it enabled or comes before.
        let _value = self.value.read();
        let opening = MonitorOpening {
            data_type,
            mask,
            readable: true,
            shows_metadata: true,
        };
        let (sub, reader) = self.attach(user, sid, opening, context, FilterChain::new())?;
        sub.set_active(true);
        Ok(reader)
    }

    /// CA EVENT_ADD on this PV: [`Self::add_subscriber_on`] with the
    /// channel's `filters` in the monitor before it is published, so no post
    /// reaches it unfiltered, then C `db_post_single_event`'s first value
    /// (`camessage.c:1904`) through that chain — on a pending PV,
    /// [`Self::make_ready`]'s. Pass a fresh chain per monitor: `dbnd`, `dec`
    /// and `sync` keep state.
    pub fn add_monitor_on(
        self: &Arc<Self>,
        user: &EventUser,
        sid: u32,
        data_type: DbFieldType,
        mask: u16,
        context: &DeliveryContext,
        filters: FilterChain,
    ) -> Result<EventReader, SubscribeRefused> {
        let opening = MonitorOpening {
            data_type,
            mask,
            readable: true,
            shows_metadata: true,
        };
        self.open_monitor_on(user, sid, opening, context, filters)
    }

    /// [`Self::add_monitor_on`] of a monitor as `opening` has it.
    pub fn open_monitor_on(
        self: &Arc<Self>,
        user: &EventUser,
        sid: u32,
        opening: MonitorOpening,
        context: &DeliveryContext,
        filters: FilterChain,
    ) -> Result<EventReader, SubscribeRefused> {
        let (sub, reader) = self.attach(user, sid, opening, context, filters)?;
        if opening.readable {
            self.enable(&sub);
        }
        Ok(reader)
    }

    /// C `db_add_event`: the monitor is inactive, as `db_event_enable` is still
    /// to come.
    fn attach(
        self: &Arc<Self>,
        user: &EventUser,
        sid: u32,
        opening: MonitorOpening,
        context: &DeliveryContext,
        filters: FilterChain,
    ) -> Result<(Arc<Subscriber>, EventReader), SubscribeRefused> {
        let cap = user.subscriber_cap();
        // Recursive: a caller attaches under its own value hold.
        let kind = crate::server::event_queue::LogKind::of_value(&self.value.read_recursive());
        let mask = crate::server::recgbl::EventMask::from_bits(opening.mask);
        let (sink, reader) =
            crate::server::event_queue::attach_with(user, sid, kind, mask, context);
        let mut sub = Subscriber::new(sid, opening.data_type, opening.mask, sink);
        sub.shows_metadata = opening.shows_metadata;
        sub.set_filters(filters);
        sub.set_active(false);
        let sub = Arc::new(sub);
        self.subscribers.try_add(
            0,
            sub.clone(),
            // A destroyed PV's list is closed: the list refuses before this.
            |subs| {
                if subs.len() >= cap {
                    Err(SubscribeRefused::CapReached)
                } else {
                    Ok(())
                }
            },
            || (),
        )?;
        let owner: Arc<dyn RowOwner> = self.clone();
        Ok((sub, reader.owned_by(Arc::downgrade(&owner))))
    }

    /// C `db_post_single_event` (`dbEvent.c:914-927`) for the subscriber
    /// holding slot `id`. The value read hold spans the read and the enqueue,
    /// as C's dbScanLock does: a set waits for it, so the monitor's last
    /// value is never older than the PV's.
    pub fn post_single_event(&self, id: AttachId) {
        let value = self.value.read();
        if let Some(sub) = self.subscribers.load().of(0).find(|s| s.id() == id) {
            self.post_single_held(sub, &value);
        }
    }

    /// [`Self::post_single_event`] under the caller's hold of `value`. A PV
    /// that is not [`Self::is_current`] posts nothing: what makes it current
    /// gives the event.
    fn post_single_held(&self, sub: &Subscriber, value: &EpicsValue) {
        if self.is_current() {
            sub.post_single(Arc::new(self.snapshot_of(value.clone())));
        }
    }

    /// The one place that gives a monitor its first event on a PV that
    /// [`Self::is_current`]. On another it is the post that makes it so, which
    /// reaches the active ones in a write hold of `value`. A write hold here
    /// too: a post under way in a read hold would reach the monitor as well.
    fn enable(&self, sub: &Subscriber) {
        let value = self.value.write();
        sub.set_active(true);
        self.post_single_held(sub, &value);
    }

    /// [`Subscriber::post_read`] of the value for the subscriber holding
    /// slot `id`, in one value hold as [`Self::post_single_event`].
    pub(crate) fn post_read(&self, id: AttachId) -> bool {
        let value = self.value.read();
        if !self.is_current() {
            return false;
        }
        self.subscribers
            .load()
            .of(0)
            .find(|s| s.id() == id)
            .is_some_and(|sub| sub.post_read(&self.snapshot_of(value.clone())))
    }

    /// C `db_event_enable` (`true`) / `db_event_disable` (`false`) for the
    /// subscriber holding slot `id`; see
    /// [`RecordInstance::set_subscriber_active`](crate::server::record::record_instance::RecordInstance::set_subscriber_active).
    pub fn set_subscriber_active(&self, id: AttachId, active: bool) {
        if let Some(sub) = self.subscribers.load().of(0).find(|s| s.id() == id) {
            sub.set_active(active);
        }
    }

    /// [`Self::set_subscriber_active`]`(id, true)` and
    /// [`Self::post_single_event`] in one `value` hold, so a value posted
    /// meanwhile, [`Self::make_ready`]'s among them, reaches the subscriber
    /// once.
    pub fn enable_event(&self, id: AttachId) {
        if let Some(sub) = self.subscribers.load().of(0).find(|s| s.id() == id) {
            self.enable(sub);
        }
    }

    /// [`Self::set_subscriber_active`]`(id, false)` with no post under way,
    /// taking back what the monitor was posted: the value of it is among what
    /// [`Self::enable_event`] gives. An entry still queued is emptied, so no
    /// later post is merged into it; one its consumer holds has an earlier
    /// [`MonitorEvent::place`] than the one returned, the first an event can
    /// have from now on.
    pub fn disable_event(&self, id: AttachId) -> NonZeroU64 {
        let _value = self.value.write();
        if let Some(sub) = self.subscribers.load().of(0).find(|s| s.id() == id) {
            sub.set_active(false);
            sub.sink.take_back();
        }
        NonZeroU64::MIN.saturating_add(self.places.load(Ordering::Relaxed))
    }

    /// Remove the subscriber holding slot `id` (its reader's
    /// [`EventReader::id`]). The removed monitor is returned: dropping it
    /// is its consumer's end of stream, and runs after the writer mutex is
    /// released.
    pub fn remove_subscriber(&self, id: AttachId) -> RemovedMonitors {
        RemovedMonitors(self.subscribers.retain(|_, s| s.id() != id))
    }

    /// The number of monitors on this PV, live or not yet reaped.
    pub fn subscriber_count(&self) -> usize {
        self.subscribers.load().len()
    }

    /// Destroy this PV: drop every monitor and refuse every future one.
    ///
    /// The `casPV` destruction ca-gateway performs with `delete vc` when an
    /// upstream channel dies (`gatePv.cc:601`) — the downstream monitors
    /// stop rather than receive one more frame. Dropping the [`Subscriber`]
    /// rows drops their producer halves, so each consumer observes
    /// end-of-stream instead of silence.
    ///
    /// Reserved to the database's removal funnels ([`crate::server::database::PvDatabase::remove_simple_pv`]),
    /// so *removed from the database* and *destroyed* cannot come apart.
    /// Returns `true` for the call that performed the transition.
    pub(crate) fn destroy(&self) -> bool {
        // Destroyed is the list's closed state: one writer section empties
        // it and refuses every later add; the monitors end after it.
        let destroyed = self.subscribers.close().map(RemovedMonitors).is_some();
        // C cancels the writes `delete vc` finds queued (gateVc.cc:426-429)
        // and drops the reads unanswered (gatePv.cc:599). Answering one here
        // would ask for a client's send lock under the registration gate,
        // which a thread takes inside a record's lock.
        let held = self.writes.held.lock().take();
        for request in held.into_values() {
            match request {
                HeldRequest::Write(write) => write.cancel(&self.writes),
                HeldRequest::Read(held) => held.read.done.leave_unanswered(),
            }
        }
        self.ready_wake.notify_waiters();
        // Stands in for the canceled `pendWio`'s `uninstallIO`: the put
        // callbacks in flight are upstream's to end.
        self.writes.signal();
        destroyed
    }

    /// Whether `Self::destroy` has run. A server holding an `Arc` to this
    /// PV reads it to learn that the channel it serves has to be torn down.
    #[inline]
    pub fn is_destroyed(&self) -> bool {
        self.subscribers.is_closed()
    }

    /// The refusal of a put to a destroyed PV: the `ChannelNotFound` a
    /// removed record's channel gives.
    #[inline]
    pub(crate) fn refuse_if_destroyed(&self) -> Result<(), CaError> {
        if self.is_destroyed() {
            return Err(self.destroyed_refusal());
        }
        Ok(())
    }

    // Out of line, so the put's live-PV path is the flag test alone.
    #[cold]
    #[inline(never)]
    fn destroyed_refusal(&self) -> CaError {
        CaError::ChannelNotFound(self.name.to_string())
    }

    /// `fresh`, LIVE, given this PV's identity: its name, whole
    /// ([`Self::under_whole_name`]) if it is, whether it relays
    /// ([`Self::relaying`]), and each of its
    /// write / access / read / attach hooks, display, control and enum
    /// metadata that `fresh` has none of its own for.
    ///
    /// The replacement a proxy installs when what it fronts comes back —
    /// ca-gateway builds a new `gateVcData` on the next exist-test after
    /// `gatePvData::death` deleted the old one (`gatePv.cc:601`). The
    /// destruction mark is deliberately NOT carried: the corpse stays a
    /// corpse, and the replacement is a different object that the retired
    /// channels never held, so no client can be handed the new PV without
    /// a fresh `CREATE_CHANNEL`.
    pub fn respawn(&self, mut fresh: Self) -> Self {
        fn fill<T>(own: &mut Option<T>, old: Option<T>) {
            *own = own.take().or(old);
        }
        fresh.name = self.name.clone();
        fresh.whole_name |= self.whole_name;
        fresh.relay |= self.relay;
        fill(fresh.write_hook.get_mut(), self.write_hook());
        fill(fresh.access_hook.get_mut(), self.access_hook());
        fill(fresh.read_source.get_mut(), self.read_source());
        fill(
            fresh.read_refresh.get_mut(),
            self.read_refresh.read().clone(),
        );
        fill(fresh.attach_hook.get_mut(), self.attach_hook.read().clone());
        let old = self.metadata.read().clone();
        let own = fresh.metadata.get_mut();
        if own.metadata.display.is_none() {
            own.precision_seeded = old.precision_seeded;
        }
        fill(&mut own.metadata.display, old.metadata.display);
        fill(&mut own.metadata.control, old.metadata.control);
        fill(&mut own.metadata.enums, old.metadata.enums);
        fresh
    }
}

/// Subscriber-id source for in-process [`PvSubscription`] monitors on a
/// [`ProcessVariable`]. A `ProcessVariable`'s subscriber `Vec` is disjoint
/// from any `RecordInstance`'s, so this is independent of the record-side
/// allocator; it only has to stay unique among the simple-PV subscribers
/// competing for one PV. Seeded at 1_000_000 for the same reason the
/// record allocator is — keep in-process sids clear of the low,
/// client-assigned wire subscription ids the CA server also registers on
/// the same PV.
static NEXT_PV_SUB_SID: AtomicU32 = AtomicU32::new(1_000_000);

fn next_pv_sub_sid() -> u32 {
    NEXT_PV_SUB_SID.fetch_add(1, Ordering::Relaxed)
}

/// In-process value-change monitor on a simple [`ProcessVariable`], the
/// counterpart of the record-side `DbSubscription`.
///
/// The PUT path (`ProcessVariable::set` / `set_snapshot`) calls
/// `notify_subscribers`, which fans the new value out to every registered
/// subscriber, so a consumer holding a `PvSubscription` observes every
/// later PUT — not just the connect-time snapshot. This mirrors pvxs
/// `SharedPV::post()` delivering a cloned update to each stored subscriber
/// (`sharedpv.cpp:417-440`).
///
/// The handle owns its `Subscriber` slot: `Drop` removes it, so a dropped
/// consumer cannot leave a dead subscriber row in
/// `ProcessVariable.subscribers` — the same leak `DbSubscription`'s `Drop`
/// closes for records.
pub struct PvSubscription {
    reader: EventReader,
    pv: Arc<ProcessVariable>,
}

impl PvSubscription {
    /// Register a value-change monitor on `pv`, refused when the per-PV
    /// subscriber cap is reached. The caller emits the initial
    /// snapshot itself (pvxs `SharedPV::attach` posts the current value
    /// before storing the subscriber); registering the subscriber *before*
    /// reading that snapshot is the miss-free ordering — a PUT racing the
    /// two is then delivered through the stream rather than lost.
    pub async fn subscribe(pv: Arc<ProcessVariable>) -> Result<Self, SubscribeRefused> {
        use crate::server::recgbl::EventMask;
        // VALUE|LOG matches the record-side `DbSubscription` default so
        // simple-PV and record-backed monitors gate identically; a
        // pure-alarm `post_alarm` (ALARM|LOG) still intersects via LOG.
        let mask = (EventMask::VALUE | EventMask::LOG).bits();
        let sid = next_pv_sub_sid();
        // `data_type` is nominal for snapshot consumers: `deliver` ships
        // the full `Snapshot` and gates only on mask/filters, never on the
        // stored type — `DbSubscription` likewise registers as `Double`.
        let reader = pv.add_subscriber(sid, DbFieldType::Double, mask)?;
        Ok(Self { reader, pv })
    }

    /// [`Self::subscribe`] with the PV's value of now as the first update, as
    /// [`ProcessVariable::add_monitor_on`] gives it: a value read beside the
    /// subscription can be newer than the updates that follow it.
    pub fn open(pv: Arc<ProcessVariable>) -> Result<Self, SubscribeRefused> {
        use crate::server::recgbl::EventMask;
        let mask = (EventMask::VALUE | EventMask::LOG).bits();
        let reader = pv.add_monitor_on(
            &EventUser::new(),
            next_pv_sub_sid(),
            DbFieldType::Double,
            mask,
            no_context(),
            FilterChain::new(),
        )?;
        Ok(Self { reader, pv })
    }

    /// Await the next value change as a full `Snapshot`. A consumer that falls
    /// behind sees the same thing a C monitor does: its earlier distinct queued
    /// updates, and then — once the queue ran short of room — a tail entry
    /// carrying the latest value, because further posts replaced that entry in
    /// place rather than appending (`db_queue_event_log`, `dbEvent.c:812-827`).
    pub async fn recv_snapshot(&mut self) -> Option<Snapshot> {
        let event = self.reader.recv().await?;
        Some(self.pv.delivered(&event))
    }

    /// Non-blocking [`Self::recv_snapshot`]. Delegates to
    /// [`EventReader::try_recv`] (`event_queue.rs:807`) — same queue, same
    /// EVENTS_OFF gate, no suspension.
    ///
    /// Lets a PVA monitor source that adapts this stream be polled from a
    /// blocking drain loop with no reactor present.
    pub fn try_recv_snapshot(&mut self) -> Result<Snapshot, TryRecvError> {
        let event = self.reader.try_recv()?;
        Ok(self.pv.delivered(&event))
    }

    /// Await the next change as the full [`MonitorEvent`] — snapshot plus the
    /// per-event `DBE_*` mask. The mask-carrying counterpart of
    /// [`recv_snapshot`](Self::recv_snapshot), matching
    /// `DbSubscription::recv_event` so a consumer can treat a simple-PV and a
    /// record subscription through one shape.
    pub async fn recv_event(&mut self) -> Option<MonitorEvent> {
        self.reader.recv().await
    }

    /// Non-blocking [`Self::recv_event`].
    pub fn try_recv_event(&mut self) -> Result<MonitorEvent, TryRecvError> {
        self.reader.try_recv()
    }

    /// C `npend`: the events queued for this subscription.
    pub fn npend(&self) -> usize {
        self.reader.npend()
    }
}

impl Drop for PvSubscription {
    /// Remove this monitor's row from the PV, on the dropping thread.
    ///
    /// C cancels a monitor synchronously on the caller's thread
    /// (`db_cancel_event`, dbEvent.c), and here that is reachable:
    /// [`ProcessVariable::remove_subscriber`] takes
    /// `ProcessVariable::subscribers`, whose writer is a plain mutex, so the removal
    /// needs no executor and is complete when `drop` returns.
    ///
    /// `DbSubscription::drop` defers the same work to the background
    /// executor because *its* `remove_subscriber` is behind the record's
    /// async `RwLock`, which sync `drop` cannot take. Copying the deferral
    /// here also copied a `Handle::try_current()` test that decided whether
    /// to do the removal at all, and that predicate answers a question
    /// nobody asked: it is false on every callback-band worker and on every
    /// blocking CA connection thread, so a monitor dropped there kept its
    /// row for the life of the IOC and every later `notify_subscribers`
    /// paid to build an event for a reader that was gone.
    fn drop(&mut self) {
        self.pv.remove_subscriber(self.reader.id());
    }
}

#[cfg(test)]
mod log_amsg_tests {
    use super::*;

    fn logged(parts: (&'static str, &str, &'static str)) -> String {
        let head = LogHead {
            stat: 0,
            sevr: 0,
            amsg: log_amsg(parts),
            time: WallTime::UNIX_EPOCH,
            utag: 0,
            place: None,
        };
        let mask = crate::server::recgbl::EventMask::VALUE;
        MonitorEvent::of_log(PostLog::new(head, LogData::Ref, 0, mask))
            .amsg()
            .to_owned()
    }

    /// The 39-byte cut lands where the per-subscriber copy put it.
    #[test]
    fn a_long_amsg_is_cut_to_39_bytes_on_a_char_boundary() {
        let a41 = "a".repeat(41);
        assert_eq!(logged(("", &a41, "")), a41[..39]);
        // `é` would take bytes 39 and 40: the cut drops it whole.
        let a38 = "a".repeat(38);
        assert_eq!(logged(("", &format!("{a38}é"), "")), a38);
        assert_eq!(logged(("", "", "")), "");
        let name = "N".repeat(40);
        assert_eq!(
            logged(("field ", &name, "")),
            format!("field {}", &name[..33])
        );
        assert_eq!(logged(("field ", "", "")), "field ");
        assert_eq!(logged(("", "INP", " Disconn")), "INP Disconn");
        let n35 = "N".repeat(35);
        assert_eq!(logged(("", &n35, " Disconn")), format!("{n35} Dis"));
    }
}

#[cfg(test)]
mod mask_gate_tests {
    use super::*;

    // CA DBE_* monitor mask bits (db_access.h).
    const DBE_VALUE: u16 = 1;
    const DBE_LOG: u16 = 2;
    const DBE_ALARM: u16 = 4;

    fn pv() -> Arc<ProcessVariable> {
        Arc::new(ProcessVariable::new("test:pv", EpicsValue::Double(0.0)))
    }

    /// A full-snapshot write must persist alarm + timestamp + userTag so
    /// a later `snapshot()` (the GET path) reflects them — not just the
    /// live monitor fan-out. A subsequent value-only `set()` carries no
    /// explicit metadata and must revert the snapshot to NO_ALARM.
    #[epics_macros_rs::epics_test]
    async fn set_snapshot_metadata_persists_then_value_set_clears() {
        let pv = pv();

        // 42 ns exact: a `SystemTime` rounds this to 0 on Windows, so the
        // round-trip is built from `WallTime` integers to actually exercise
        // sub-100 ns persistence through `PostedMeta`.
        let posted_time = WallTime::from_unix(1_600_000_000, 42);
        let mut snap = Snapshot::new(EpicsValue::Double(7.0), 3, 2, posted_time);
        snap.user_tag = 9;
        pv.set_snapshot(snap).expect("a value of the PV's type");

        let got = pv.snapshot();
        assert_eq!(got.value, EpicsValue::Double(7.0), "value persisted");
        assert_eq!(got.alarm.status, 3, "alarm.status persisted to GET");
        assert_eq!(got.alarm.severity, 2, "alarm.severity persisted to GET");
        assert_eq!(got.user_tag, 9, "userTag persisted to GET");
        assert_eq!(got.timestamp, posted_time, "timestamp persisted to GET");

        // A plain value write reverts to the bare-PV default.
        pv.set(EpicsValue::Double(8.0))
            .expect("a value of the PV's type");
        let after = pv.snapshot();
        assert_eq!(after.value, EpicsValue::Double(8.0));
        assert_eq!(after.alarm.status, 0, "value set clears posted alarm");
        assert_eq!(after.alarm.severity, 0, "value set clears posted severity");
        assert_eq!(after.user_tag, 0, "value set clears posted userTag");
        assert_ne!(
            after.timestamp, posted_time,
            "value set must restamp the timestamp, not keep the posted one"
        );
    }

    /// Two threads doing `each(i)` at once, `rounds` times; `after` checks
    /// what each round left.
    fn race(rounds: u16, each: [&(dyn Fn(u16) + Sync); 2], mut after: impl FnMut(u16)) {
        let start = std::sync::Barrier::new(2);
        for i in 1..=rounds {
            std::thread::scope(|s| {
                for f in each {
                    let start = &start;
                    s.spawn(move || {
                        start.wait();
                        f(i);
                    });
                }
            });
            after(i);
        }
    }

    /// Two updates of different parts both stand, whichever stores last.
    #[test]
    fn concurrent_updates_of_different_parts_both_stand() {
        let pv = pv();
        let update = |change: &dyn Fn(&mut Snapshot)| {
            let done: DbResult = pv.update_snapshot(|s| {
                change(s);
                Ok(())
            });
            done.unwrap();
        };
        race(
            500,
            [
                &|i| update(&|s| s.value = EpicsValue::Double(f64::from(i))),
                &|i| update(&|s| s.alarm.severity = i),
            ],
            |i| {
                let got = pv.snapshot();
                assert_eq!(got.value, EpicsValue::Double(f64::from(i)));
                assert_eq!(got.alarm.severity, i);
            },
        );
    }

    /// A refused update leaves the PV and its monitors as they were.
    #[epics_macros_rs::epics_test]
    async fn a_refused_update_stores_and_posts_nothing() {
        let pv = pv();
        let mut sub = PvSubscription::subscribe(pv.clone()).await.unwrap();
        pv.update_snapshot(|s| {
            s.value = EpicsValue::Double(9.0);
            Err(DbStatus::FAILED)
        })
        .unwrap_err();
        assert_eq!(pv.get(), EpicsValue::Double(0.0));
        assert!(sub.try_recv_snapshot().is_err());
    }

    /// A put is stored and posted in the PV's type, to an alarm monitor only
    /// when it clears an alarm; one that does not convert changes nothing.
    #[test]
    fn a_put_keeps_the_type_and_posts_an_alarm_it_changed() {
        let pv = pv();
        let mut values = pv
            .add_subscriber(1, DbFieldType::Double, DBE_VALUE)
            .unwrap();
        let mut alarms = pv
            .add_subscriber(2, DbFieldType::Double, DBE_ALARM)
            .unwrap();
        while values.try_recv().is_ok() {}
        while alarms.try_recv().is_ok() {}

        pv.put(EpicsValue::String("2.5".into())).unwrap();
        assert_eq!(pv.get(), EpicsValue::Double(2.5));
        let event = values.try_recv().expect("the put posts its value");
        assert_eq!(event.value().as_value(), Some(&EpicsValue::Double(2.5)));
        assert!(alarms.try_recv().is_err(), "no alarm changed");

        pv.put(EpicsValue::String("abc".into())).unwrap_err();
        assert_eq!(pv.get(), EpicsValue::Double(2.5));
        assert!(values.try_recv().is_err(), "a refused put posts nothing");

        let mut held = pv.snapshot();
        held.alarm.severity = 2;
        held.user_tag = 7;
        held.timestamp = crate::types::WallTime::from_unix(1, 0);
        pv.set_snapshot(held).expect("a value of the PV's type");
        while alarms.try_recv().is_ok() {}
        pv.put(EpicsValue::Long(4)).unwrap();
        let after = pv.snapshot();
        assert_eq!(after.value, EpicsValue::Double(4.0));
        assert_eq!((after.alarm.severity, after.user_tag), (0, 0));
        assert!(after.timestamp.unix_secs() > 1, "stamped by the put");
        assert!(alarms.try_recv().is_ok(), "the put cleared the alarm");
    }

    /// By every write, `value` on a PV of `new` is stored and posted as
    /// `fitted`, or with `None` refused with nothing stored and nothing posted.
    fn every_write_leaves(
        new: &dyn Fn() -> ProcessVariable,
        value: EpicsValue,
        fitted: Option<EpicsValue>,
    ) {
        writes_leave(new, value, fitted.clone(), fitted);
    }

    /// [`every_write_leaves`], with `by_owner` of the owner's writes and
    /// `by_put` of a client's.
    fn writes_leave(
        new: &dyn Fn() -> ProcessVariable,
        value: EpicsValue,
        by_owner: Option<EpicsValue>,
        by_put: Option<EpicsValue>,
    ) {
        use crate::server::recgbl::EventMask;
        const DBE_PROPERTY: u16 = 8;
        type Write = fn(&ProcessVariable, EpicsValue) -> DbResult;
        fn with(pv: &ProcessVariable, value: EpicsValue) -> Snapshot {
            let mut snapshot = pv.snapshot();
            snapshot.value = value;
            snapshot
        }
        let writes: [(&str, bool, Write); 10] = [
            ("set", true, |pv, v| pv.set(v)),
            ("set_with_origin", true, |pv, v| pv.set_with_origin(v, 3)),
            ("put", true, |pv, v| pv.put(v)),
            ("set_snapshot", true, |pv, v| pv.set_snapshot(with(pv, v))),
            ("set_snapshot_as", true, |pv, v| {
                pv.set_snapshot_as(with(pv, v), EventMask::VALUE)
            }),
            ("update_snapshot", true, |pv, v| {
                pv.update_snapshot(|held| {
                    held.value = v;
                    Ok(())
                })
            }),
            ("put_value", true, |pv, v| {
                pv.update_snapshot(|held| held.put_value(v))
            }),
            ("post_snapshot", false, |pv, v| {
                pv.post_snapshot(with(pv, v), EventMask::VALUE)
            }),
            ("post_property", false, |pv, v| {
                crate::runtime::task::block_on_sync(pv.post_property(with(pv, v)))
                    .expect("no reactor is needed")
            }),
            ("refresh_property", false, |pv, v| {
                let snapshot = with(pv, v);
                let metadata = pv.metadata.read().metadata.clone();
                pv.refresh_property(metadata, snapshot)
            }),
        ];
        // As text, in which one NaN is another.
        let shown = |v: &EpicsValue| format!("{v:?}");
        for (how, stores, write) in writes {
            let pv = Arc::new(new());
            // A snapshot has one shape, also where its PV takes either.
            if how == "put_value" && pv.either_shape {
                continue;
            }
            let fitted = match how {
                "put" | "update_snapshot" | "put_value" => &by_put,
                _ => &by_owner,
            };
            let held = pv.get();
            let what = format!("{how} of {value:?} on {held:?}");
            let mut sub = pv
                .add_subscriber(1, held.db_field_type(), DBE_VALUE | DBE_PROPERTY)
                .expect("subscriber added");
            while sub.try_recv().is_ok() {}
            let result = write(&pv, value.clone());
            assert_eq!(result.is_ok(), fitted.is_some(), "{what}");
            let now = fitted.clone().filter(|_| stores).unwrap_or(held);
            assert_eq!(shown(&pv.get()), shown(&now), "{what}");
            let posted = sub.try_recv().ok();
            assert_eq!(posted.is_some(), fitted.is_some(), "{what}");
            // An array's event is read from the PV at delivery.
            if let Some(value) = posted
                .as_ref()
                .map(MonitorEvent::value)
                .as_ref()
                .and_then(LogValue::as_value)
            {
                assert_eq!(Some(shown(value)), fitted.as_ref().map(shown), "{what}");
            }
        }
    }

    #[test]
    fn an_owners_write_fits_the_pvs_type_or_changes_nothing() {
        let text = |s: &str| EpicsValue::String(s.into());
        let double = EpicsValue::Double;
        let doubles = |v: &[f64]| EpicsValue::DoubleArray(v.to_vec().into());
        let scalar = || ProcessVariable::new("D:fit", double(1.0));
        let array = || ProcessVariable::new("D:fit", doubles(&[1.0]));
        let either = || scalar().with_no_elements(4);
        let switch = || {
            let pv = ProcessVariable::new("D:fit", EpicsValue::Enum(0));
            pv.set_metadata(PvMetadata {
                enums: Some(EnumInfo::new(vec!["OFF".into(), "ON".into()])),
                ..Default::default()
            });
            pv
        };
        let cases: [(&dyn Fn() -> ProcessVariable, EpicsValue, Option<EpicsValue>); 18] = [
            (&scalar, double(2.0), Some(double(2.0))),
            (&scalar, EpicsValue::Long(3), Some(double(3.0))),
            (&scalar, text("4.5"), Some(double(4.5))),
            (&scalar, text("abc"), None),
            (&scalar, text(""), Some(double(0.0))),
            (&scalar, doubles(&[5.0, 6.0]), Some(double(5.0))),
            (&scalar, doubles(&[]), None),
            (&array, doubles(&[2.0, 3.0]), Some(doubles(&[2.0, 3.0]))),
            (&array, doubles(&[]), Some(doubles(&[]))),
            (&array, double(4.0), Some(doubles(&[4.0]))),
            (&array, EpicsValue::Long(5), Some(doubles(&[5.0]))),
            (&array, text("abc"), None),
            (&either, doubles(&[]), Some(doubles(&[]))),
            (&either, EpicsValue::Long(7), Some(double(7.0))),
            (&either, doubles(&[8.0, 9.0]), Some(doubles(&[8.0, 9.0]))),
            (&either, text("abc"), None),
            (&switch, text("ON"), Some(EpicsValue::Enum(1))),
            (&switch, text("MAYBE"), None),
        ];
        for (new, value, fitted) in cases {
            every_write_leaves(new, value, fitted);
        }
    }

    /// A number a whole-number PV has no room for is refused as its owner's and
    /// C's cast of it as a client's; what the type rounds or cuts to the value
    /// next to it is stored by both.
    #[test]
    fn an_owners_write_without_room_is_refused_and_a_put_is_cast() {
        use EpicsValue::{
            CharArray, DoubleArray, Float, Int64, Long, LongArray, ShortArray, UCharArray,
        };
        let double = EpicsValue::Double;
        let of = |held: EpicsValue| move || ProcessVariable::new("D:room", held.clone());
        let long = of(Long(1));
        let typed = || of(Long(1))().typed_by_ca();
        let shorts = of(ShortArray(vec![1, 2].into()));
        let bytes = of(UCharArray(vec![1, 2].into()));
        let signed = of(CharArray(vec![1, 2].into()));
        let float = of(Float(1.0));
        let switch = of(EpicsValue::Enum(1));
        let refused: [(&dyn Fn() -> ProcessVariable, EpicsValue, EpicsValue); 10] = [
            (&long, double(f64::NAN), Long(i32::MIN)),
            (&long, double(f64::INFINITY), Long(i32::MIN)),
            (&long, double(1e300), Long(i32::MIN)),
            (&long, Int64(1 << 40), Long(0)),
            (&typed, double(f64::NAN), Long(i32::MIN)),
            (
                &long,
                DoubleArray(vec![f64::NAN, 1.0].into()),
                Long(i32::MIN),
            ),
            (
                &shorts,
                DoubleArray(vec![1.0, 70000.0].into()),
                ShortArray(vec![1, 4464].into()),
            ),
            (&shorts, Long(70000), ShortArray(vec![4464].into())),
            (
                &bytes,
                LongArray(vec![300, 1].into()),
                UCharArray(vec![44, 1].into()),
            ),
            (
                &signed,
                LongArray(vec![10, 200].into()),
                CharArray(vec![10, 200].into()),
            ),
        ];
        for (new, value, cast) in refused {
            writes_leave(new, value.clone(), None, Some(cast));
            let (pv, mut snapshot) = (new(), new().snapshot());
            snapshot.value = value;
            assert!(pv.show_read(snapshot.clone()).is_err());
            assert!(pv.fitted_with(&PvMetadata::default(), snapshot).is_err());
        }
        let kept: [(&dyn Fn() -> ProcessVariable, EpicsValue, EpicsValue); 9] = [
            (&long, double(4.7), Long(4)),
            (&long, double(-2147483648.9), Long(i32::MIN)),
            // The element a scalar PV does not take is not asked about.
            (&long, DoubleArray(vec![5.9, f64::NAN].into()), Long(5)),
            (&long, EpicsValue::String("4.7".into()), Long(4)),
            (
                &shorts,
                DoubleArray(vec![4.7, -2.5].into()),
                ShortArray(vec![4, -2].into()),
            ),
            (
                &signed,
                UCharArray(vec![10, 200].into()),
                CharArray(vec![10, 200].into()),
            ),
            (
                &bytes,
                CharArray(vec![10, 200].into()),
                UCharArray(vec![10, 200].into()),
            ),
            (&float, double(1e300), Float(f32::MAX)),
            (&switch, Long(70000), EpicsValue::Enum(4464)),
        ];
        for (new, value, fitted) in kept {
            every_write_leaves(new, value, Some(fitted));
        }
    }

    /// A PV typed by CA keeps each value its CA type carries, whichever Rust
    /// type held the one before, makes that type of any other, and refuses what
    /// a PV of one type refuses.
    #[test]
    fn a_pv_typed_by_ca_keeps_what_its_ca_type_carries() {
        use DbFieldType::{Int64, UInt64, ULong, UShort};
        let text = |s: &str| EpicsValue::String(s.into());
        let double = EpicsValue::Double;
        let doubles = |v: &[f64]| EpicsValue::DoubleArray(v.to_vec().into());
        let long = EpicsValue::Long;
        let longs = |v: &[i32]| EpicsValue::LongArray(v.to_vec().into());
        let one = |of| long(1).get_convert(of).expect("1 is of every type");
        let ones = |of| longs(&[1, 1]).get_convert(of).expect("1 is of every type");
        let check = |held: EpicsValue, value: EpicsValue, fitted: Option<EpicsValue>| {
            let new = || ProcessVariable::new("D:ca", held.clone()).typed_by_ca();
            every_write_leaves(&new, value, fitted);
        };
        for of in [Int64, UInt64, ULong] {
            for v in [4.7, -3.2, f64::NAN, f64::INFINITY, 1e300] {
                check(one(of), double(v), Some(double(v)));
                check(ones(of), doubles(&[v, 8.5]), Some(doubles(&[v, 8.5])));
                check(ones(of), double(v), Some(doubles(&[v])));
            }
            check(one(of), text("1e3"), Some(double(1e3)));
            check(one(of), text("4.7"), Some(double(4.7)));
            check(one(of), long(6), Some(double(6.0)));
            check(one(of), doubles(&[5.5, 6.5]), Some(double(5.5)));
            check(one(of), one(of), Some(one(of)));
            check(one(of), ones(of), Some(one(of)));
            check(ones(of), ones(of), Some(ones(of)));
            check(one(of), text("abc"), None);
            check(one(of), doubles(&[]), None);
            check(ones(of), text("abc"), None);
        }
        check(double(1.0), one(Int64), Some(one(Int64)));
        for v in [70_000, -5] {
            check(one(UShort), long(v), Some(long(v)));
            check(ones(UShort), longs(&[v, 2]), Some(longs(&[v, 2])));
            check(one(UShort), text(&v.to_string()), Some(long(v)));
        }
        check(one(UShort), one(UShort), Some(one(UShort)));
        check(one(UShort), double(4.7), Some(long(4)));
        check(ones(UShort), doubles(&[4.7, 5.9]), Some(longs(&[4, 5])));
        check(one(UShort), text("abc"), None);
        let bytes = EpicsValue::UCharArray(vec![1, 200].into());
        check(
            bytes.clone(),
            longs(&[7, 201]),
            Some(EpicsValue::UCharArray(vec![7, 201].into())),
        );
        let signed = EpicsValue::CharArray(vec![1, 200].into());
        check(bytes.clone(), signed.clone(), Some(signed.clone()));
        check(signed, bytes.clone(), Some(bytes.clone()));
        check(bytes.clone(), bytes.clone(), Some(bytes));
        check(text("a"), double(4.5), Some(text("4.500000")));
    }

    /// The precision goes with the type its clients were told, in a read and
    /// in an update of either number type.
    #[test]
    fn a_pv_typed_by_ca_gives_its_precision_with_every_number() {
        let int = || ProcessVariable::new("D:prec", EpicsValue::Int64(1));
        for (pv, held, told) in [
            (int(), None, DbFieldType::Int64),
            (int().typed_by_ca(), Some(3), DbFieldType::Double),
        ] {
            let pv = Arc::new(pv);
            pv.set_metadata(PvMetadata {
                display: Some(DisplayInfo {
                    precision: 3,
                    ..Default::default()
                }),
                ..Default::default()
            });
            let mut sub = pv
                .add_subscriber(1, DbFieldType::Double, DBE_VALUE)
                .expect("subscriber added");
            while sub.try_recv().is_ok() {}
            let mut before = pv.snapshot();
            for value in [EpicsValue::Int64(4), EpicsValue::Double(4.0)] {
                pv.set(value).expect("a number");
                assert_eq!(pv.db_field_type(), told);
                assert_eq!(pv.snapshot().precision(), held);
                let event = sub.try_recv().expect("an update");
                for mut read in [before, pv.snapshot()] {
                    event.write_log_over(&mut read);
                    assert_eq!(read.precision(), held);
                }
                before = pv.snapshot();
            }
        }
    }

    /// A reopened PV has the type its new one brings, not the old one's.
    #[test]
    fn a_reopened_pv_is_typed_as_the_new_one() {
        let int = || ProcessVariable::new("D:re", EpicsValue::Int64(1));
        for (old, new, kept) in [
            (int().typed_by_ca(), int(), EpicsValue::Int64(4)),
            (int(), int().typed_by_ca(), EpicsValue::Double(4.7)),
        ] {
            let pv = old.respawn(new);
            pv.set(EpicsValue::Double(4.7)).expect("a number");
            assert_eq!(pv.get(), kept);
        }
    }

    /// The last event a monitor gets is what the PV holds, and a read never
    /// pairs one write's value with the other's alarm.
    #[test]
    fn concurrent_writes_reach_monitors_in_store_order() {
        let pv = pv();
        let mut sub = pv
            .add_subscriber(1, DbFieldType::Double, DBE_VALUE | DBE_LOG)
            .expect("subscriber added");
        let write = |n: u16| {
            let time = std::time::SystemTime::UNIX_EPOCH;
            pv.set_snapshot(Snapshot::new(EpicsValue::Double(n.into()), 0, n, time))
                .expect("a value of the PV's type");
            let got = pv.snapshot();
            assert_eq!(got.value, EpicsValue::Double(got.alarm.severity.into()));
        };
        race(500, [&|i| write(2 * i), &|i| write(2 * i + 1)], |_| {
            let last = std::iter::from_fn(|| sub.try_recv().ok()).last().unwrap();
            assert_eq!(last.value().as_value(), Some(&pv.get()));
        });
    }

    /// A stored full snapshot keeps its alarm message.
    #[test]
    fn set_snapshot_keeps_the_alarm_message() {
        let pv = pv();
        let mut snap = pv.snapshot();
        snap.alarm.amsg = "hello".into();
        pv.set_snapshot(snap).expect("a value of the PV's type");
        assert_eq!(pv.snapshot().alarm.amsg, "hello");
    }

    /// A subscription delivers a value its log does not hold, one per
    /// by-reference shape.
    #[epics_macros_rs::epics_test]
    async fn a_subscription_delivers_a_string_and_an_array() {
        for (old, new) in [
            (
                EpicsValue::String("a".into()),
                EpicsValue::String("b".into()),
            ),
            (
                EpicsValue::DoubleArray(vec![1.0].into()),
                EpicsValue::DoubleArray(vec![2.0, 3.0].into()),
            ),
        ] {
            let pv = Arc::new(ProcessVariable::new("test:ref", old));
            let mut sub = PvSubscription::subscribe(pv.clone()).await.unwrap();
            pv.set(new.clone()).expect("a value of the PV's type");
            assert_eq!(sub.recv_snapshot().await.unwrap().value, new);
        }
    }

    /// The entry that waits is read at delivery: it has the alarm of the last
    /// post, whichever of a value and an alarm that was.
    #[epics_macros_rs::epics_test]
    async fn a_waiting_string_or_array_has_the_alarm_of_the_last_post() {
        for value in [
            EpicsValue::String("a".into()),
            EpicsValue::DoubleArray(vec![1.0].into()),
        ] {
            let pv = Arc::new(ProcessVariable::new("test:ref", value.clone()));
            let mut sub = PvSubscription::subscribe(pv.clone()).await.unwrap();
            pv.post_alarm(3, 9);
            pv.set(value.clone()).expect("a value of the PV's type");
            let over = sub.recv_snapshot().await.unwrap();
            assert_eq!((over.alarm.severity, over.alarm.status), (0, 0));
            pv.set(value.clone()).expect("a value of the PV's type");
            pv.post_alarm(3, 9);
            let raised = sub.recv_snapshot().await.unwrap();
            assert_eq!((raised.alarm.severity, raised.alarm.status), (3, 9));
            assert!(raised.timestamp >= over.timestamp);
            assert!(sub.try_recv_snapshot().is_err());
        }
    }

    /// a `DBE_ALARM`-only subscriber must not receive a plain
    /// value set, but must receive an alarm post.
    #[epics_macros_rs::epics_test]
    async fn alarm_only_subscriber_skips_value_post() {
        let pv = pv();
        let mut rx = pv
            .add_subscriber(1, DbFieldType::Double, DBE_ALARM)
            .expect("subscriber added");
        pv.set(EpicsValue::Double(1.0))
            .expect("a value of the PV's type");
        assert!(
            rx.try_recv().is_err(),
            "DBE_ALARM-only subscriber must not receive a value post"
        );
        pv.post_alarm(2, 3);
        assert!(
            rx.try_recv().is_ok(),
            "DBE_ALARM subscriber must receive an alarm post"
        );
    }

    /// a `DBE_VALUE`-only subscriber must not receive a
    /// `post_alarm`, but must receive value sets.
    #[epics_macros_rs::epics_test]
    async fn value_only_subscriber_skips_alarm_post() {
        let pv = pv();
        let mut rx = pv
            .add_subscriber(1, DbFieldType::Double, DBE_VALUE)
            .expect("subscriber added");
        pv.post_alarm(2, 3);
        assert!(
            rx.try_recv().is_err(),
            "DBE_VALUE-only subscriber must not receive an alarm post"
        );
        pv.set(EpicsValue::Double(1.0))
            .expect("a value of the PV's type");
        assert!(
            rx.try_recv().is_ok(),
            "DBE_VALUE subscriber must receive a value post"
        );
    }

    /// C `db_post_events` stamps the field log with `caEventMask &
    /// pevent->select` (`dbEvent.c:896-900`), not with the poster's mask.
    /// `set_snapshot` posts `VALUE|LOG|ALARM` (the gateway-parity class
    /// set), so a `DBE_VALUE`-only subscriber must see `DBE_VALUE` alone
    /// on the delivered event.
    #[epics_macros_rs::epics_test]
    async fn delivered_mask_is_narrowed_to_the_subscriber_select() {
        use crate::server::recgbl::EventMask;
        let pv = pv();
        let mut rx = pv
            .add_subscriber(1, DbFieldType::Double, DBE_VALUE)
            .expect("subscriber added");
        pv.set_snapshot(snapshot())
            .expect("a value of the PV's type");
        let ev = rx.try_recv().expect("value-class post delivered");
        assert_eq!(
            ev.mask(),
            EventMask::VALUE,
            "delivered mask must be post & select, not the poster's full class set"
        );

        // The same narrowing on the other side: an ALARM-only subscriber
        // hears the same post as DBE_ALARM alone.
        let mut rx_alarm = pv
            .add_subscriber(2, DbFieldType::Double, DBE_ALARM)
            .expect("subscriber added");
        pv.set_snapshot(snapshot())
            .expect("a value of the PV's type");
        let ev = rx_alarm.try_recv().expect("alarm-class post delivered");
        assert_eq!(
            ev.mask(),
            EventMask::ALARM,
            "narrowed for an ALARM-only sub"
        );
    }

    /// `set_snapshot_as` reaches only the monitors that select its classes,
    /// and `post_snapshot` reaches them without storing what it posts.
    #[epics_macros_rs::epics_test]
    async fn a_snapshot_post_reaches_only_the_classes_it_names() {
        use crate::server::recgbl::EventMask;
        let pv = pv();
        let mut value = pv
            .add_subscriber(1, DbFieldType::Double, DBE_VALUE)
            .expect("subscriber added");
        let mut log = pv
            .add_subscriber(2, DbFieldType::Double, DBE_LOG)
            .expect("subscriber added");

        pv.set_snapshot_as(snapshot(), EventMask::VALUE)
            .expect("a value of the PV's type");
        let ev = value.try_recv().expect("the VALUE monitor hears it");
        assert_eq!(ev.value().as_value(), Some(&EpicsValue::Double(2.0)));
        assert!(log.try_recv().is_err(), "the LOG monitor does not");

        let logged = Snapshot::new(
            EpicsValue::Double(3.0),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        pv.post_snapshot(logged, EventMask::LOG)
            .expect("a value of the PV's type");
        let ev = log.try_recv().expect("the LOG monitor hears it");
        assert_eq!(ev.value().as_value(), Some(&EpicsValue::Double(3.0)));
        assert!(value.try_recv().is_err(), "the VALUE monitor does not");
        assert_eq!(pv.snapshot().value, EpicsValue::Double(2.0));
    }

    /// A waveform's `DBE_LOG` post of a value older than the one it stores
    /// reaches the LOG monitor with the posted value, not the stored one a
    /// log read at delivery would find.
    #[epics_macros_rs::epics_test]
    async fn a_waveform_log_post_delivers_the_value_it_posts() {
        use crate::server::recgbl::EventMask;
        let wave = |v: f64| EpicsValue::DoubleArray(vec![v; 4].into());
        let pv = Arc::new(ProcessVariable::new("test:wave", wave(0.0)));
        let mut log = pv
            .add_subscriber(1, DbFieldType::Double, DBE_LOG)
            .expect("subscriber added");

        pv.set_snapshot_as(
            Snapshot::new(wave(2.0), 0, 0, std::time::SystemTime::UNIX_EPOCH),
            EventMask::VALUE,
        )
        .expect("a value of the PV's type");
        pv.post_snapshot(
            Snapshot::new(wave(1.0), 0, 0, std::time::SystemTime::UNIX_EPOCH),
            EventMask::LOG,
        )
        .expect("a value of the PV's type");
        let ev = log.try_recv().expect("the LOG monitor hears it");
        assert_eq!(ev.value().as_value(), Some(&wave(1.0)));
        assert_eq!(pv.snapshot().value, wave(2.0));
    }

    /// Every monitor a waveform's `DBE_LOG` post reaches holds the one copy
    /// the post made, not a copy each.
    #[epics_macros_rs::epics_test]
    async fn the_monitors_of_a_waveform_log_post_share_one_copy() {
        use crate::server::recgbl::EventMask;
        let wave = |v: f64| EpicsValue::DoubleArray(vec![v; 4].into());
        let pv = Arc::new(ProcessVariable::new("test:wave", wave(0.0)));
        let mut first = pv
            .add_subscriber(1, DbFieldType::Double, DBE_LOG)
            .expect("subscriber added");
        let mut second = pv
            .add_subscriber(2, DbFieldType::Double, DBE_LOG)
            .expect("subscriber added");

        pv.post_snapshot(
            Snapshot::new(wave(1.0), 0, 0, std::time::SystemTime::UNIX_EPOCH),
            EventMask::LOG,
        )
        .expect("a value of the PV's type");
        let (a, b) = (
            first.try_recv().expect("the first monitor hears it"),
            second.try_recv().expect("the second monitor hears it"),
        );
        let (a, b) = (a.value(), b.value());
        let (Some(a), Some(b)) = (a.as_value(), b.as_value()) else {
            panic!("each log holds the posted value");
        };
        assert_eq!(a, &wave(1.0));
        assert!(std::ptr::eq(a, b), "each monitor holds a copy of its own");
    }

    /// However many `DBE_LOG` posts a waveform monitor's consumer has not
    /// taken, the monitor holds one copy, of the latest.
    #[epics_macros_rs::epics_test]
    async fn a_waveform_monitor_holds_one_copy_of_its_log_posts() {
        use crate::server::recgbl::EventMask;
        let wave = |v: f64| EpicsValue::DoubleArray(vec![v; 4].into());
        let pv = Arc::new(ProcessVariable::new("test:wave", wave(0.0)));
        let mut log = pv
            .add_subscriber(1, DbFieldType::Double, DBE_LOG)
            .expect("subscriber added");

        for v in 1..=1000 {
            pv.post_snapshot(
                Snapshot::new(wave(f64::from(v)), 0, 0, std::time::SystemTime::UNIX_EPOCH),
                EventMask::LOG,
            )
            .expect("a value of the PV's type");
        }
        let ev = log.try_recv().expect("the LOG monitor hears it");
        assert_eq!(ev.value().as_value(), Some(&wave(1000.0)));
        assert!(log.try_recv().is_err(), "one entry");
    }

    /// A waveform monitor taking stored and log posts keeps the later of
    /// two: a log post's own value over a stored post, and the stored value,
    /// read at delivery, over a log post.
    #[epics_macros_rs::epics_test]
    async fn a_waveform_monitor_keeps_the_later_of_a_stored_and_a_log_post() {
        use crate::server::recgbl::EventMask;
        let wave = |v: f64| EpicsValue::DoubleArray(vec![v; 4].into());
        let at = |v: f64| Snapshot::new(wave(v), 0, 0, std::time::SystemTime::UNIX_EPOCH);
        let pv = Arc::new(ProcessVariable::new("test:wave", wave(0.0)));
        let mut both = pv
            .add_subscriber(1, DbFieldType::Double, DBE_VALUE | DBE_LOG)
            .expect("subscriber added");

        pv.set_snapshot_as(at(1.0), EventMask::VALUE)
            .expect("a value of the PV's type");
        pv.post_snapshot(at(2.0), EventMask::LOG)
            .expect("a value of the PV's type");
        let ev = both.try_recv().expect("the monitor hears them");
        assert_eq!(ev.value().as_value(), Some(&wave(2.0)));
        assert_eq!(ev.mask(), EventMask::VALUE | EventMask::LOG);
        assert!(both.try_recv().is_err(), "one entry");

        pv.post_snapshot(at(3.0), EventMask::LOG)
            .expect("a value of the PV's type");
        pv.set_snapshot_as(at(4.0), EventMask::VALUE)
            .expect("a value of the PV's type");
        let ev = both.try_recv().expect("the monitor hears them");
        assert_eq!(ev.value().as_value(), None, "read at delivery");
        assert_eq!(ev.mask(), EventMask::VALUE | EventMask::LOG);
        assert!(both.try_recv().is_err(), "one entry");
        assert_eq!(pv.snapshot().value, wave(4.0));
    }

    /// The consequence the narrowing exists for: a `.{dbnd}` pre-chain
    /// filter passes an event unconditionally when the log mask carries a
    /// class other than `DBE_VALUE`/`DBE_LOG` (`dbnd.c:84`, `send =
    /// pfl->mask & ~(DBE_VALUE|DBE_LOG)`). Handing it the poster's
    /// `VALUE|LOG|ALARM` therefore let every sub-deadband update through on
    /// the `DBE_ALARM` bit the client never subscribed to, silently
    /// defeating the deadband.
    #[epics_macros_rs::epics_test]
    async fn dbnd_on_a_value_only_subscriber_is_not_bypassed_by_the_alarm_bit() {
        use crate::server::database::filters::parser::parse_filter_chain;
        let pv = pv();
        let (sub, mut rx) = pv
            .attach(
                &EventUser::new(),
                1,
                MonitorOpening {
                    data_type: DbFieldType::Double,
                    mask: DBE_VALUE,
                    readable: true,
                    shows_metadata: true,
                },
                no_context(),
                parse_filter_chain(r#"{"dbnd":{"d":10}}"#),
            )
            .expect("subscriber added");
        sub.set_active(true);

        // First event: `dbnd`'s baseline is NaN, so C's `delta > deadband`
        // is INF > 10 and it always passes.
        pv.set_snapshot(Snapshot::new(
            EpicsValue::Double(0.0),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        ))
        .expect("a value of the PV's type");
        assert!(
            rx.try_recv().is_ok(),
            "first event establishes the baseline"
        );

        // Second event moves 0 -> 6 with a MINOR alarm: inside the band, so
        // C drops it. The alarm class is not in this subscriber's select and
        // must not reach the filter.
        pv.set_snapshot(Snapshot::new(
            EpicsValue::Double(6.0),
            7,
            1,
            std::time::SystemTime::UNIX_EPOCH,
        ))
        .expect("a value of the PV's type");
        assert!(
            rx.try_recv().is_err(),
            "sub-deadband update must stay dropped; the poster's DBE_ALARM \
             bit is not part of a DBE_VALUE-only subscription"
        );
    }

    /// `dbnd` passes every log post of a string PV, numeric text or not,
    /// and keeps no baseline from it: a string log is never C's
    /// `dbfl_type_val`, the only kind `dbnd.c:75` deadbands.
    #[epics_macros_rs::epics_test]
    async fn dbnd_passes_every_log_post_of_a_string_pv() {
        use crate::server::database::filters::parser::parse_filter_chain;
        use crate::server::recgbl::EventMask;
        let text = |s: &str| EpicsValue::String(s.into());
        let pv = Arc::new(ProcessVariable::new("test:si", text("1.0")));
        let (sub, mut rx) = pv
            .attach(
                &EventUser::new(),
                1,
                MonitorOpening {
                    data_type: DbFieldType::String,
                    mask: DBE_LOG,
                    readable: true,
                    shows_metadata: true,
                },
                no_context(),
                parse_filter_chain(r#"{"dbnd":{"abs":5}}"#),
            )
            .expect("subscriber added");
        sub.set_active(true);

        for s in ["1.0", "3.0"] {
            pv.post_snapshot(
                Snapshot::new(text(s), 0, 0, std::time::SystemTime::UNIX_EPOCH),
                EventMask::LOG,
            )
            .expect("a value of the PV's type");
            let ev = rx.try_recv().expect("the post passes");
            assert_eq!(ev.value().as_value(), Some(&text(s)));
        }
    }

    // --- Regression: set_snapshot must reach DBE_LOG and DBE_ALARM-only subs ---

    fn snapshot() -> Snapshot {
        Snapshot::new(
            EpicsValue::Double(2.0),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        )
    }

    /// A DBE_LOG (archiver) subscriber must receive a set_snapshot post.
    #[epics_macros_rs::epics_test]
    async fn log_subscriber_receives_snapshot_post() {
        let pv = pv();
        let mut rx = pv
            .add_subscriber(1, DbFieldType::Double, DBE_LOG)
            .expect("subscriber added");
        pv.set_snapshot(snapshot())
            .expect("a value of the PV's type");
        assert!(
            rx.try_recv().is_ok(),
            "DBE_LOG subscriber must receive a set_snapshot post"
        );
    }

    /// A DBE_ALARM-only subscriber must receive a set_snapshot post.
    #[epics_macros_rs::epics_test]
    async fn alarm_only_subscriber_receives_snapshot_post() {
        let pv = pv();
        let mut rx = pv
            .add_subscriber(1, DbFieldType::Double, DBE_ALARM)
            .expect("subscriber added");
        pv.set_snapshot(snapshot())
            .expect("a value of the PV's type");
        assert!(
            rx.try_recv().is_ok(),
            "DBE_ALARM-only subscriber must receive a set_snapshot post"
        );
    }

    /// A DBE_VALUE subscriber must still receive a set_snapshot post.
    #[epics_macros_rs::epics_test]
    async fn value_subscriber_receives_snapshot_post() {
        let pv = pv();
        let mut rx = pv
            .add_subscriber(1, DbFieldType::Double, DBE_VALUE)
            .expect("subscriber added");
        pv.set_snapshot(snapshot())
            .expect("a value of the PV's type");
        assert!(
            rx.try_recv().is_ok(),
            "DBE_VALUE subscriber must receive a set_snapshot post"
        );
    }

    /// A `DBE_VALUE | DBE_ALARM` subscriber receives both event classes.
    #[epics_macros_rs::epics_test]
    async fn both_classes_receive_both_posts() {
        let pv = pv();
        let mut rx = pv
            .add_subscriber(1, DbFieldType::Double, DBE_VALUE | DBE_ALARM)
            .expect("subscriber added");
        pv.set(EpicsValue::Double(1.0))
            .expect("a value of the PV's type");
        assert!(rx.try_recv().is_ok(), "value post delivered to VALUE|ALARM");
        pv.post_alarm(2, 3);
        assert!(rx.try_recv().is_ok(), "alarm post delivered to VALUE|ALARM");
    }

    /// A DBE_LOG-only subscriber (archiver) must receive both value
    /// events and alarm events.  Pre-fix: VALUE-only / ALARM-only post masks
    /// never intersected DBE_LOG(2), so archivers received silence.
    #[epics_macros_rs::epics_test]
    async fn br_r52_log_subscriber_receives_value_and_alarm_events() {
        const DBE_LOG: u16 = 2;
        let pv = pv();
        let mut rx = pv
            .add_subscriber(1, DbFieldType::Double, DBE_LOG)
            .expect("subscriber added");
        pv.set(EpicsValue::Double(1.0))
            .expect("a value of the PV's type");
        assert!(
            rx.try_recv().is_ok(),
            "DBE_LOG subscriber must receive a value post"
        );
        pv.post_alarm(2, 3);
        assert!(
            rx.try_recv().is_ok(),
            "DBE_LOG subscriber must receive an alarm post"
        );
    }

    /// Every delivered event carries its post's `DBE_*` class — the
    /// per-event mask C attaches to the field log (`db_field_log.mask()`)
    /// and pvxs narrows monitor decoding with (`groupsource.cpp:331-337`).
    #[epics_macros_rs::epics_test]
    async fn monitor_event_carries_post_class_mask() {
        use crate::server::recgbl::EventMask;
        let pv = pv();
        let mut rx = pv
            .add_subscriber(1, DbFieldType::Double, DBE_VALUE | DBE_LOG | DBE_ALARM)
            .expect("subscriber added");
        pv.set(EpicsValue::Double(1.0))
            .expect("a value of the PV's type");
        assert_eq!(
            rx.try_recv().expect("value event").mask(),
            EventMask::VALUE | EventMask::LOG,
            "value post carries VALUE|LOG"
        );
        pv.post_alarm(2, 3);
        assert_eq!(
            rx.try_recv().expect("alarm event").mask(),
            EventMask::ALARM | EventMask::LOG,
            "alarm post carries ALARM|LOG"
        );
    }

    /// When the queue runs short of room and a post replaces this monitor's
    /// last entry in place, the surviving entry's mask is the OR of the
    /// displaced event's class and its own: the displaced *value* is gone (C
    /// frees the field log), but a narrow consumer must still learn that an
    /// ALARM-class change happened inside the coalesced tail.
    #[epics_macros_rs::epics_test]
    async fn in_place_replacement_accumulates_event_class_masks() {
        use crate::server::event_queue::{event_que_size, events_per_que};
        use crate::server::recgbl::EventMask;
        let pv = Arc::new(ProcessVariable::new(
            "coalesce:mask",
            EpicsValue::Double(0.0),
        ));
        let mut reader = pv
            .add_subscriber(7, DbFieldType::Double, DBE_VALUE | DBE_LOG | DBE_ALARM)
            .expect("subscriber added");
        // Append VALUE|LOG posts until the ring space reaches the replace
        // threshold; from here every post overwrites the tail entry.
        let appended = event_que_size() - events_per_que();
        for i in 1..=appended {
            pv.set(EpicsValue::Double(i as f64))
                .expect("a value of the PV's type");
        }
        // Replaces the tail: its class (ALARM|LOG) must not be lost.
        pv.post_alarm(2, 3);
        // Replaces it again with a value post — both classes fold into the
        // survivor.
        pv.set(EpicsValue::Double(99.0))
            .expect("a value of the PV's type");

        let mut last = None;
        while let Ok(event) = reader.try_recv() {
            last = Some(event);
        }
        let delivered = last.expect("the tail entry is delivered");
        assert_eq!(
            delivered.value().as_value().and_then(EpicsValue::to_f64),
            Some(99.0),
            "the tail entry carries the newest value"
        );
        assert!(
            delivered
                .mask()
                .contains(EventMask::VALUE | EventMask::ALARM | EventMask::LOG),
            "the displaced alarm class survives in the delivered mask (got {:?})",
            delivered.mask()
        );
    }

    /// R8-22 (simple-PV path): a monitor whose queue runs out of room during a
    /// burst must receive its EARLIER DISTINCT queued updates and then a tail
    /// entry carrying the latest value — C `db_queue_event_log` replaces only
    /// `*pLastLog` (`dbEvent.c:812-827`) and leaves the earlier entries queued.
    ///
    /// The old primitive parked the newest value in a side coalesce slot, and
    /// the consumer, finding it set, discarded the ENTIRE queued backlog and
    /// delivered only that newest value — so a 200-post burst came out as a
    /// single event instead of {1..107, 200}.
    #[epics_macros_rs::epics_test]
    async fn r8_22_pv_burst_keeps_earlier_distinct_updates() {
        use crate::server::event_queue::{event_que_size, events_per_que};
        use std::time::Duration;
        let pv = Arc::new(ProcessVariable::new("coalesce:pv", EpicsValue::Double(0.0)));
        let mut sub = PvSubscription::subscribe(pv.clone())
            .await
            .expect("subscribe");
        // With nothing draining, the first `appended` posts take ring entries
        // and every later post replaces the tail entry in place.
        let appended = event_que_size() - events_per_que();
        let burst = appended + 92;
        for i in 1..=burst {
            pv.set(EpicsValue::Double(i as f64))
                .expect("a value of the PV's type");
        }
        let mut seq = Vec::new();
        while let Ok(Some(snap)) =
            crate::runtime::task::timeout(Duration::from_millis(200), sub.recv_snapshot()).await
        {
            seq.push(snap.value.to_f64().expect("double value"));
        }
        let want: Vec<f64> = (1..appended)
            .map(|i| i as f64)
            .chain(std::iter::once(burst as f64))
            .collect();
        assert_eq!(
            seq, want,
            "burst delivery must be {{earlier distinct backlog…, coalesced tail}}"
        );
    }
}

#[cfg(test)]
mod metadata_tests {
    use super::*;

    fn meta() -> PvMetadata {
        PvMetadata {
            display: Some(DisplayInfo {
                units: "degC".into(),
                precision: 2,
                upper_disp_limit: 100.0,
                lower_disp_limit: -50.0,
                upper_alarm_limit: 90.0,
                upper_warning_limit: 80.0,
                lower_warning_limit: -20.0,
                lower_alarm_limit: -40.0,
                ..Default::default()
            }),
            control: Some(ControlInfo {
                upper_ctrl_limit: 95.0,
                lower_ctrl_limit: -45.0,
            }),
            enums: None,
        }
    }

    fn pv() -> Arc<ProcessVariable> {
        Arc::new(ProcessVariable::new("m:pv", EpicsValue::Double(1.0)))
    }

    /// `set_with_origin` tags the value event with the writer's origin,
    /// plain `set` stays untagged, and a plain `set` inside an
    /// `AmbientWriteOriginScope` inherits the scope's origin — the
    /// simple-PV side of the record funnels' inheritance rule.
    #[epics_macros_rs::epics_test]
    async fn set_with_origin_tags_the_value_event() {
        const DBE_VALUE: u16 = 1;
        let pv = pv();
        let mut rx = pv
            .add_subscriber(1, DbFieldType::Double, DBE_VALUE)
            .expect("subscriber added");

        pv.set(EpicsValue::Double(2.0))
            .expect("a value of the PV's type");
        assert_eq!(rx.try_recv().expect("plain set posts").origin(), 0);

        pv.set_with_origin(EpicsValue::Double(3.0), 77)
            .expect("a value of the PV's type");
        assert_eq!(rx.try_recv().expect("tagged set posts").origin(), 77);

        {
            let _scope = crate::server::record::ambient_write_origin_scope(88);
            pv.set(EpicsValue::Double(4.0))
                .expect("a value of the PV's type");
        }
        assert_eq!(
            rx.try_recv().expect("ambient-scoped set posts").origin(),
            88,
            "an originless simple-PV post inside an ambient scope must inherit it"
        );
    }

    /// A bare PV serves no metadata until a proxy installs it; after
    /// `set_metadata`, the GET snapshot carries the shadow DBR_GR/DBR_CTRL.
    #[epics_macros_rs::epics_test]
    async fn set_metadata_serves_on_get_snapshot() {
        let pv = pv();
        assert!(
            pv.snapshot().display.is_none(),
            "bare PV must carry no metadata before install"
        );
        pv.set_metadata(meta());
        let snap = pv.snapshot();
        let d = snap.display.expect("display installed");
        assert_eq!(d.units, "degC");
        assert_eq!(d.precision, 2);
        assert_eq!(
            snap.control.expect("control installed").upper_ctrl_limit,
            95.0
        );
    }

    /// `PvSubscription::recv_snapshot` reads the PV's metadata when the
    /// event is read, not when it was posted.
    #[epics_macros_rs::epics_test]
    async fn a_queued_value_is_read_with_the_metadata_installed_since() {
        let pv = pv();
        let mut sub = PvSubscription::subscribe(pv.clone()).await.unwrap();
        pv.set(EpicsValue::Double(1.5))
            .expect("a value of the PV's type");
        pv.set_metadata(meta());
        let snap = sub.try_recv_snapshot().expect("set posts the value");
        assert_eq!(snap.value, EpicsValue::Double(1.5));
        assert_eq!(snap.display.expect("installed display").units, "degC");
    }

    /// `post_property` reaches DBE_PROPERTY subscribers and not
    /// DBE_VALUE-only subscribers.
    #[epics_macros_rs::epics_test]
    async fn post_property_reaches_only_property_subscribers() {
        const DBE_VALUE: u16 = 1;
        const DBE_PROPERTY: u16 = 8;
        let pv = pv();
        pv.set_metadata(meta());
        let mut prop_rx = pv
            .add_subscriber(1, DbFieldType::Double, DBE_PROPERTY)
            .expect("subscriber added");
        let mut val_rx = pv
            .add_subscriber(2, DbFieldType::Double, DBE_VALUE)
            .expect("subscriber added");
        pv.post_property(Snapshot::new(
            EpicsValue::Double(1.0),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        ))
        .await
        .expect("a value of the PV's type");
        prop_rx
            .try_recv()
            .expect("DBE_PROPERTY subscriber receives property post");
        assert!(
            val_rx.try_recv().is_err(),
            "DBE_VALUE-only subscriber must not receive a property post"
        );
    }

    /// The labels a property event brings are the ones its own value is read
    /// by, and a value with none of them leaves the PV its old ones.
    #[test]
    fn refresh_property_reads_a_label_by_the_metadata_it_brings() {
        const DBE_PROPERTY: u16 = 8;
        let labels = |a: &str, b: &str| PvMetadata {
            enums: Some(EnumInfo::new(vec![a.into(), b.into()])),
            ..Default::default()
        };
        let text = |s: &str| {
            let value = EpicsValue::String(s.into());
            Snapshot::new(value, 0, 0, std::time::SystemTime::UNIX_EPOCH)
        };
        let pv = Arc::new(ProcessVariable::new("test:switch", EpicsValue::Enum(0)));
        pv.set_metadata(labels("OFF", "ON"));
        let mut prop_rx = pv
            .add_subscriber(1, DbFieldType::Enum, DBE_PROPERTY)
            .expect("subscriber added");

        assert!(
            pv.refresh_property(labels("SHUT", "OPEN"), text("ON"))
                .is_err()
        );
        assert!(prop_rx.try_recv().is_err());
        assert_eq!(pv.metadata().enums.unwrap().strings, ["OFF", "ON"]);

        pv.refresh_property(labels("SHUT", "OPEN"), text("OPEN"))
            .expect("one of its own labels");
        let ev = prop_rx.try_recv().expect("the property post");
        assert_eq!(ev.value().as_value(), Some(&EpicsValue::Enum(1)));
        assert_eq!(pv.metadata().enums.unwrap().strings, ["SHUT", "OPEN"]);
    }

    /// A waveform's property post carries the control value it posts, which
    /// the PV does not store, as a scalar's does.
    #[epics_macros_rs::epics_test]
    async fn a_waveform_property_post_delivers_the_value_it_posts() {
        const DBE_PROPERTY: u16 = 8;
        let wave = |v: f64| EpicsValue::DoubleArray(vec![v; 4].into());
        let pv = Arc::new(ProcessVariable::new("test:wave", wave(0.0)));
        let mut prop_rx = pv
            .add_subscriber(1, DbFieldType::Double, DBE_PROPERTY)
            .expect("subscriber added");
        pv.set(wave(2.0)).expect("a value of the PV's type");
        pv.post_property(Snapshot::new(
            wave(1.0),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        ))
        .await
        .expect("a value of the PV's type");
        let ev = prop_rx.try_recv().expect("the property post");
        assert_eq!(ev.value().as_value(), Some(&wave(1.0)));
    }

    /// A property post
    /// must carry the upstream CTRL event's status/severity and timestamp,
    /// not a fabricated `NO_ALARM` / wall-clock-now snapshot. C ca-gateway
    /// preserves `setStatSevr()` on the property callback
    /// (`gatePv.cc:2413-2438`); a downstream `DBE_PROPERTY` monitor must
    /// see `severity=MAJOR` and the upstream timestamp, even though only
    /// metadata changed.
    #[epics_macros_rs::epics_test]
    async fn post_property_preserves_upstream_alarm_and_timestamp() {
        const DBE_PROPERTY: u16 = 8;
        const MAJOR: u16 = 2; // epicsSevMajor
        const HIGH: u16 = 3; // epicsAlarmHigh
        let pv = pv();
        pv.set_metadata(meta());
        let mut prop_rx = pv
            .add_subscriber(1, DbFieldType::Double, DBE_PROPERTY)
            .expect("subscriber added");
        // The upstream CTRL event timestamp: a fixed point in the past, so
        // it is unmistakably NOT a fresh wall clock minted by the post.
        let upstream_ts = WallTime::from_unix(1_000_000, 0);
        pv.post_property(Snapshot::new(
            EpicsValue::Double(2.0),
            HIGH,
            MAJOR,
            upstream_ts,
        ))
        .await
        .expect("a value of the PV's type");
        let ev = prop_rx.try_recv().expect("property post delivered");
        assert_eq!(
            ev.sevr(),
            MAJOR,
            "property post must carry the upstream MAJOR severity, not NO_ALARM"
        );
        assert_eq!(ev.stat(), HIGH, "upstream status preserved");
        assert_eq!(
            ev.time(),
            upstream_ts,
            "property post must keep the upstream timestamp, not a fresh wall clock"
        );
    }
}

#[cfg(test)]
mod read_hook_tests {
    use super::*;
    use crate::server::snapshot::DbrClass;
    use crate::types::DBR_TIME_DOUBLE;

    fn pv() -> Arc<ProcessVariable> {
        Arc::new(ProcessVariable::new("g:pv", EpicsValue::Double(1.0)))
    }

    /// No hook installed (the default for every record-backed and cached
    /// PV): `read_snapshot` is exactly `snapshot` wrapped in `Ok` — the
    /// stored value, byte-for-byte unchanged.
    #[epics_macros_rs::epics_test]
    async fn read_snapshot_without_hook_equals_snapshot() {
        let pv = pv();
        let read = pv
            .read_snapshot(DBR_TIME_DOUBLE)
            .await
            .expect("no-hook read never errors");
        let stored = pv.snapshot();
        assert_eq!(read.value, stored.value);
        assert_eq!(read.value, EpicsValue::Double(1.0));
    }

    /// With a hook installed (no-cache mode), the GET value comes fresh
    /// from the hook, NOT from the stored shadow value — the stored value
    /// stays a stale sentinel that the hook overrides.
    #[epics_macros_rs::epics_test]
    async fn read_snapshot_fires_hook_for_fresh_value() {
        let pv = pv();
        // Stored shadow value is a sentinel the hook must override.
        pv.set(EpicsValue::Double(999.0))
            .expect("a value of the PV's type");
        pv.set_read_hook(Arc::new(|_| {
            Box::pin(async {
                Ok(Snapshot::new(
                    EpicsValue::Double(42.0),
                    0,
                    0,
                    std::time::UNIX_EPOCH,
                ))
            })
        }));
        let read = pv
            .read_snapshot(DBR_TIME_DOUBLE)
            .await
            .expect("hook returns Ok");
        assert_eq!(
            read.value,
            EpicsValue::Double(42.0),
            "GET must serve the hook's fresh value, not the stored sentinel"
        );
    }

    /// The hook reads for the type asked, and what it brings of the metadata
    /// wins over the PV's own.
    #[epics_macros_rs::epics_test]
    async fn read_snapshot_asks_the_hook_for_the_type_and_keeps_its_metadata() {
        let pv = pv();
        let units = |units: &str| {
            Some(DisplayInfo {
                units: units.into(),
                ..Default::default()
            })
        };
        pv.set_metadata(PvMetadata {
            display: units("mm"),
            ..Default::default()
        });
        pv.set_read_hook(Arc::new(move |dbr_type| {
            Box::pin(async move {
                let value = EpicsValue::Double(f64::from(dbr_type));
                let mut snap = Snapshot::new(value, 0, 0, std::time::UNIX_EPOCH);
                if DbrClass::from_dbr_type(dbr_type) == Some(DbrClass::Ctrl) {
                    snap.display = units("cm");
                }
                Ok(snap)
            })
        }));
        let ctrl_double = DbFieldType::Double.ctrl_dbr_type();
        for (asked, shown) in [(DBR_TIME_DOUBLE, "mm"), (ctrl_double, "cm")] {
            let read = pv.read_snapshot(asked).await.expect("hook returns Ok");
            assert_eq!(read.value, EpicsValue::Double(f64::from(asked)));
            assert_eq!(read.display.expect("metadata").units, shown);
        }
    }

    /// A hook failure propagates so the server can answer `ECA_GETFAIL`,
    /// matching C ca-gateway forwarding each read to the IOC.
    #[epics_macros_rs::epics_test]
    async fn read_snapshot_propagates_hook_error() {
        let pv = pv();
        pv.set_read_hook(Arc::new(|_| Box::pin(async { Err(CaError::Disconnected) })));
        let err = pv
            .read_snapshot(DBR_TIME_DOUBLE)
            .await
            .expect_err("hook error propagates");
        assert!(matches!(err, CaError::Disconnected));
    }

    /// No hook (every record-backed and cached PV): the sync companion
    /// `read_snapshot_local` yields `Some(snapshot)`, byte-for-byte the same
    /// value as `snapshot` / the async `read_snapshot` — the fully sans-io
    /// GET path.
    #[test]
    fn read_snapshot_local_without_hook_is_some_and_matches_snapshot() {
        let pv = pv();
        let local = pv
            .read_snapshot_local()
            .expect("no hook ⇒ sync snapshot is Some");
        assert_eq!(local.value, pv.snapshot().value);
        assert_eq!(local.value, EpicsValue::Double(1.0));
    }

    /// A read hook installed (gateway no-cache): the sync companion returns
    /// `None`, the signal that the caller must take the async upstream-GET
    /// path — `read_snapshot_local` never fires the hook itself.
    #[test]
    fn read_snapshot_local_with_hook_is_none() {
        let pv = pv();
        pv.set_read_hook(Arc::new(|_| {
            Box::pin(async {
                Ok(Snapshot::new(
                    EpicsValue::Double(42.0),
                    0,
                    0,
                    std::time::UNIX_EPOCH,
                ))
            })
        }));
        assert!(
            pv.read_snapshot_local().is_none(),
            "a read hook ⇒ the sync path defers to the async upstream GET"
        );
    }

    /// The read hook is GET-path only: `snapshot` (monitor fan-out, the
    /// initial monitor event, access-rights re-posts) keeps serving the
    /// stored value even when a hook is installed.
    #[epics_macros_rs::epics_test]
    async fn snapshot_ignores_read_hook() {
        let pv = pv();
        pv.set(EpicsValue::Double(7.0))
            .expect("a value of the PV's type");
        pv.set_read_hook(Arc::new(|_| {
            Box::pin(async {
                Ok(Snapshot::new(
                    EpicsValue::Double(42.0),
                    0,
                    0,
                    std::time::UNIX_EPOCH,
                ))
            })
        }));
        let snap = pv.snapshot();
        assert_eq!(
            snap.value,
            EpicsValue::Double(7.0),
            "snapshot must serve the stored value, never the read hook"
        );
    }

    /// Fresh value + upstream alarm/time ride from the hook; the shadow's
    /// installed *property* metadata (display/control/enum) — which a
    /// `DBR_TIME_*` event does not carry — is overlaid for those fields.
    #[epics_macros_rs::epics_test]
    async fn read_snapshot_carries_shadow_metadata() {
        let pv = pv();
        pv.set_metadata(PvMetadata {
            display: Some(DisplayInfo {
                units: "mm".into(),
                precision: 3,
                ..Default::default()
            }),
            control: None,
            enums: None,
        });
        // The hook returns a Time-class snapshot (value + alarm + time,
        // no display/control/enum), exactly as `get_with_metadata(Time)`.
        pv.set_read_hook(Arc::new(|_| {
            Box::pin(async {
                Ok(Snapshot::new(
                    EpicsValue::Double(5.0),
                    0,
                    0,
                    std::time::UNIX_EPOCH,
                ))
            })
        }));
        let read = pv
            .read_snapshot(DBR_TIME_DOUBLE)
            .await
            .expect("hook returns Ok");
        assert_eq!(read.value, EpicsValue::Double(5.0));
        assert_eq!(
            read.display
                .expect("shadow property metadata rides fresh value")
                .units,
            "mm"
        );
    }

    /// A no-cache GET must report the FRESH upstream alarm and timestamp
    /// that travel with the value (C `getTimeCB` decodes the `DBR_TIME_*`
    /// event's status/severity/time before `setEventData`,
    /// `gatePv.cc:1789-1794`), NOT the shadow's last monitor-posted (or
    /// bare-PV default) alarm/time. Before the fix the read hook returned
    /// a bare value and `read_snapshot` grafted it onto the stored
    /// snapshot, so the GET reported the new value with a stale or default
    /// status/severity/timestamp.
    #[epics_macros_rs::epics_test]
    async fn read_snapshot_carries_upstream_alarm_not_shadow() {
        use std::time::{Duration, UNIX_EPOCH};
        let pv = pv();
        // The shadow's stored snapshot carries one alarm/time (a prior
        // monitor post). Make it concrete and DIFFERENT from the upstream
        // GET so a graft-onto-shadow regression is observable.
        let shadow_time = UNIX_EPOCH + Duration::from_secs(1_000);
        pv.set_snapshot(Snapshot::new(EpicsValue::Double(1.0), 7, 1, shadow_time))
            .expect("a value of the PV's type");
        // The fresh upstream GET reports a different value, alarm, and time.
        let upstream_time = WallTime::from_unix(2_000, 0);
        pv.set_read_hook(Arc::new(move |_| {
            Box::pin(
                async move { Ok(Snapshot::new(EpicsValue::Double(5.0), 17, 2, upstream_time)) },
            )
        }));
        let read = pv
            .read_snapshot(DBR_TIME_DOUBLE)
            .await
            .expect("hook returns Ok");
        assert_eq!(read.value, EpicsValue::Double(5.0), "fresh upstream value");
        assert_eq!(
            read.alarm.status, 17,
            "upstream alarm status, not shadow's 7"
        );
        assert_eq!(read.alarm.severity, 2, "upstream severity, not shadow's 1");
        assert_eq!(
            read.timestamp, upstream_time,
            "upstream timestamp, not shadow's"
        );
    }
}

/// BR-3 — removal from the database IS destruction, and destruction stops
/// the monitors instead of handing them one more event.
///
/// C ca-gateway `gatePvData::death` deletes the downstream virtual channel
/// when its upstream dies (`delete vc; vc = NULL;`, gatePv.cc:600-601). The
/// tests below pin the two halves that make that expressible here: a
/// destroyed PV has no subscribers and can gain none, and `respawn` is the
/// only way back — onto a different object.
#[cfg(test)]
mod destruction_tests {
    use super::*;
    use crate::server::database::PvDatabase;
    use crate::server::snapshot::DisplayInfo;
    use crate::types::PvString;

    #[epics_macros_rs::epics_test]
    async fn removing_a_simple_pv_destroys_it_and_ends_its_monitors() {
        let db = PvDatabase::new();
        db.add_pv("D:pv", EpicsValue::Double(1.0))
            .await
            .expect("fresh name registers");
        let pv = db.find_pv("D:pv").expect("just registered");
        let mut reader = pv
            .add_subscriber(7, DbFieldType::Double, u16::MAX)
            .expect("first subscriber");

        let removed = db.remove_simple_pv("D:pv").await.expect("was registered");
        assert!(
            removed.is_destroyed(),
            "the removal funnel is `destroy`'s only caller, so removed => destroyed"
        );
        assert!(
            removed.subscriber_count() == 0,
            "destruction drops the subscriber rows"
        );
        assert!(
            matches!(reader.try_recv(), Err(TryRecvError::Disconnected)),
            "the consumer must observe end-of-stream, not silence"
        );
    }

    #[epics_macros_rs::epics_test]
    async fn a_destroyed_pv_refuses_a_new_monitor() {
        let db = PvDatabase::new();
        db.add_pv("D:refuse", EpicsValue::Double(1.0))
            .await
            .expect("fresh name registers");
        let removed = db
            .remove_simple_pv("D:refuse")
            .await
            .expect("was registered");
        assert!(
            removed
                .add_subscriber(1, DbFieldType::Double, u16::MAX)
                .is_err(),
            "a CREATE_CHAN + EVENT_ADD racing the removal must not re-attach"
        );
    }

    /// A shorter value keeps the declared count, from `new` or
    /// `with_no_elements`; a longer one raises it, but not an announced one.
    #[test]
    fn no_elements_is_the_declared_count_unless_the_value_holds_more() {
        let pv = ProcessVariable::new("D:ne", EpicsValue::DoubleArray(vec![1.0; 4].into()));
        pv.set(EpicsValue::DoubleArray(Vec::<f64>::new().into()))
            .expect("a value of the PV's type");
        assert_eq!(pv.no_elements(), 4);
        let pv = pv.with_no_elements(8);
        assert_eq!(pv.no_elements(), 8);
        pv.set(EpicsValue::DoubleArray(vec![1.0; 12].into()))
            .expect("a value of the PV's type");
        assert_eq!(pv.no_elements(), 12);
        assert_eq!(pv.announcing(0).no_elements(), 0);
    }

    /// A PV built with a count takes a value of either shape whole, whichever
    /// it began with; one built without keeps its own shape.
    #[test]
    fn a_pv_with_a_count_of_its_own_takes_either_shape() {
        let began = |name| ProcessVariable::new(name, EpicsValue::Char(0));
        let text = || EpicsValue::CharArray(b"ab".to_vec().into());
        let kept = |pv: ProcessVariable| {
            pv.set(text()).expect("a value of the PV's type");
            pv.get()
        };
        assert_eq!(kept(began("D:own")), EpicsValue::Char(b'a'));
        assert_eq!(kept(began("D:least").with_no_elements(1)), text());
        assert_eq!(kept(began("D:exact").announcing(1)), text());
    }

    #[epics_macros_rs::epics_test]
    async fn respawn_carries_the_hooks_and_metadata_onto_a_live_pv() {
        let pv = ProcessVariable::new("D:respawn", EpicsValue::Double(1.0)).relaying();
        pv.set_write_hook(Arc::new(|_v, _ctx| {
            Box::pin(async {
                let sent: WriteForward = forward_at_once(|_| Ok(()));
                Ok(sent)
            })
        }));
        pv.set_access_hook(Arc::new(|_user, _host| AccessDecision {
            read: true,
            write: false,
        }));
        pv.set_read_hook(Arc::new(|_| {
            Box::pin(async {
                Ok(Snapshot::new(
                    EpicsValue::Double(9.0),
                    0,
                    0,
                    std::time::SystemTime::UNIX_EPOCH,
                ))
            })
        }));
        let display = DisplayInfo {
            units: "mA".into(),
            ..Default::default()
        };
        pv.set_metadata(PvMetadata {
            display: Some(display),
            control: None,
            enums: None,
        });
        pv.destroy();

        let fresh = pv.respawn(ProcessVariable::new("D:respawn", EpicsValue::Double(5.0)));
        assert!(!fresh.is_destroyed(), "the replacement is live");
        assert!(pv.is_destroyed(), "the corpse stays a corpse");
        assert!(fresh.is_relay(), "a relay's replacement relays");
        assert!(fresh.write_hook().is_some(), "write hook carried");
        assert!(fresh.access_hook().is_some(), "access hook carried");
        assert!(fresh.read_hook().is_some(), "read hook carried");
        assert_eq!(
            fresh.metadata().display.expect("display carried").units,
            PvString::from("mA"),
            "shadow DBR_CTRL metadata carried, not zeroed"
        );
        assert_eq!(*fresh.value.read(), EpicsValue::Double(5.0));
    }

    /// The replacement takes the name of the PV it replaces, whatever name
    /// it was built under, so it registers where that PV's hooks served.
    #[epics_macros_rs::epics_test]
    async fn a_respawned_pv_takes_the_name_of_the_pv_it_replaces() {
        let pv = ProcessVariable::new("D:respawn", EpicsValue::Double(1.0));
        pv.destroy();
        let fresh = pv.respawn(ProcessVariable::new("D:other", EpicsValue::Double(5.0)));
        assert_eq!(fresh.name, pv.name);
    }

    #[epics_macros_rs::epics_test]
    async fn removing_a_record_destroys_it_too() {
        let db = PvDatabase::new();
        db.add_record(
            "D:rec",
            Box::new(crate::server::records::ai::AiRecord::default()),
        )
        .await
        .expect("ai record");
        let rec = db.get_record("D:rec").expect("just added");
        assert!(!rec.read().is_destroyed());
        assert!(db.remove_record("D:rec").await, "record was registered");
        assert!(
            rec.read().is_destroyed(),
            "the record funnel marks the instance a CA channel still holds"
        );
    }
}

#[cfg(test)]
mod pending_tests {
    use super::*;
    use crate::server::recgbl::EventMask;
    use crate::types::DBR_TIME_DOUBLE;
    use std::future::Future;
    use std::task::Poll;

    const DBE_VALUE: u16 = 1;
    const DBE_PROPERTY: u16 = 8;

    fn pending() -> Arc<ProcessVariable> {
        Arc::new(ProcessVariable::new("P:pending", EpicsValue::Double(0.0)).pending())
    }

    fn first(value: f64) -> Snapshot {
        Snapshot::new(
            EpicsValue::Double(value),
            3,
            2,
            std::time::SystemTime::UNIX_EPOCH + std::time::Duration::from_secs(7),
        )
    }

    async fn poll_once<F: Future>(fut: std::pin::Pin<&mut F>) -> Poll<F::Output> {
        let mut fut = Some(fut);
        std::future::poll_fn(|cx| Poll::Ready(fut.take().unwrap().poll(cx))).await
    }

    fn value_of(event: MonitorEvent) -> EpicsValue {
        event.value().as_value().cloned().expect("a value event")
    }

    fn queued(monitor: &mut EventReader) -> Vec<f64> {
        std::iter::from_fn(|| monitor.try_recv().ok().map(value_of))
            .map(|value| value.to_f64().expect("a number"))
            .collect()
    }

    /// Late metadata has the stored value posted again to the monitors that
    /// show it and have the value without it.
    #[epics_macros_rs::epics_test]
    async fn late_metadata_is_posted_to_those_that_show_it() {
        let pv = Arc::new(ProcessVariable::new("P:late", EpicsValue::Double(1.0)));
        let user = EventUser::new();
        let open = |sid, mask, readable, shows_metadata| {
            let opening = MonitorOpening {
                data_type: DbFieldType::Double,
                mask,
                readable,
                shows_metadata,
            };
            pv.open_monitor_on(&user, sid, opening, no_context(), FilterChain::new())
                .expect("a monitor")
        };
        let mut plain = open(1, DBE_VALUE, true, false);
        let mut text = open(2, DBE_VALUE, true, true);
        let mut property = open(3, DBE_VALUE | DBE_PROPERTY, true, false);
        let mut waiting = open(4, DBE_VALUE, true, true);
        let mut denied = open(5, DBE_VALUE, false, true);
        for monitor in [&mut plain, &mut text, &mut property] {
            assert_eq!(queued(monitor), [1.0]);
        }
        assert!(pv.post_metadata());
        let mut taken = || [&mut plain, &mut text, &mut property, &mut waiting].map(queued);
        assert_eq!(taken(), [vec![], vec![1.0], vec![1.0], vec![1.0]]);
        assert!(queued(&mut denied).is_empty());
        pv.outdate();
        assert!(!pv.post_metadata());
        assert!(taken().iter().all(Vec::is_empty));
    }

    /// A GET on a pending PV waits for `make_ready` and is answered with its
    /// snapshot, alarm and time included, never the placeholder.
    #[epics_macros_rs::epics_test]
    async fn a_get_waits_for_make_ready() {
        let pv = pending();
        assert!(pv.read_snapshot_local().is_none(), "no sync answer");
        let mut read = std::pin::pin!(pv.read_snapshot(DBR_TIME_DOUBLE));
        assert!(poll_once(read.as_mut()).await.is_pending());

        make_ready_sent(&pv, first(9.0)).await;
        let got = read.await.expect("answered");
        assert_eq!(got.value, EpicsValue::Double(9.0));
        assert_eq!((got.alarm.status, got.alarm.severity), (3, 2));
        assert_eq!(got.timestamp, first(9.0).timestamp);
        assert_eq!(
            pv.read_snapshot_local().map(|s| s.value),
            Some(EpicsValue::Double(9.0))
        );
    }

    /// The writes a [`forward`] sent, by tag, and whether as a put callback.
    type Sent = Arc<parking_lot::Mutex<Vec<(u32, bool)>>>;

    /// Records itself in `sent` as `tag`, then completes at once, or fails.
    fn forward(sent: &Sent, tag: u32, ok: bool) -> WriteForward {
        let sent = sent.clone();
        forward_at_once(move |done| {
            sent.lock().push((tag, done.is_some()));
            if !ok {
                return Err(CaError::Disconnected);
            }
            if let Some(done) = done {
                done.succeed();
            }
            Ok(())
        })
    }

    /// Records itself in `sent` as `tag` and keeps its put callback in
    /// flight in `open`.
    fn held_open(sent: &Sent, tag: u32, open: &Open) -> WriteForward {
        let (sent, open) = (sent.clone(), open.clone());
        forward_at_once(move |done| {
            sent.lock().push((tag, done.is_some()));
            open.lock().extend(done);
            Ok(())
        })
    }

    /// [`ProcessVariable::forward_write`], whose forwards here send at once.
    fn forward_write_now(
        pv: &ProcessVariable,
        forward: WriteForward,
        notify: bool,
    ) -> Result<PutStarted, CaError> {
        now(pv.forward_write(forward, notify))
    }

    /// The test's reactor, for [`ProcessVariable::make_ready`]'s sender.
    fn reactor() -> crate::runtime::task::Reactor {
        crate::runtime::task::Reactor::current().expect("the test's runtime")
    }

    /// Until the PV's sender has sent every write it holds.
    async fn sender_done(pv: &ProcessVariable) {
        while pv.writes.held.lock().sending {
            crate::runtime::task::yield_now().await;
        }
    }

    /// [`ProcessVariable::make_ready`], once its sender has sent the writes.
    async fn make_ready_sent(pv: &ProcessVariable, snapshot: Snapshot) {
        pv.make_ready(snapshot, &reactor());
        sender_done(pv).await;
    }

    fn now<T>(fut: impl std::future::Future<Output = T>) -> T {
        let mut fut = std::pin::pin!(fut);
        let cx = &mut std::task::Context::from_waker(std::task::Waker::noop());
        match fut.as_mut().poll(cx) {
            std::task::Poll::Ready(out) => out,
            std::task::Poll::Pending => panic!("a write waited"),
        }
    }

    /// The put callbacks [`held_open`] keeps in flight.
    type Open = Arc<parking_lot::Mutex<Vec<WriteDone>>>;

    /// The write IO a taken write started; `None` for a plain write sent at
    /// once.
    fn started(put: Result<PutStarted, CaError>) -> Option<WriteEnd> {
        match put.expect("taken") {
            PutStarted::Started(ProcessCompletion::Unprocessed) => None,
            PutStarted::Started(other) => panic!("{other:?}"),
            PutStarted::Posted(end) => Some(end),
            PutStarted::Postponed(_) => panic!("postponed"),
            PutStarted::Failed(status) => panic!("{status}"),
        }
    }

    fn postponed(put: Result<PutStarted, CaError>) -> IoBlocked {
        match put.expect("not refused") {
            PutStarted::Postponed(blocked) => blocked,
            PutStarted::Started(_) | PutStarted::Posted(_) | PutStarted::Failed(_) => {
                panic!("taken")
            }
        }
    }

    /// A forward that waits for `room` before it records itself as `tag`.
    fn waits_for_room(sent: &Sent, tag: u32) -> (WriteForward, tokio::sync::oneshot::Sender<()>) {
        let (room_tx, room) = tokio::sync::oneshot::channel::<()>();
        let sent = sent.clone();
        let forward: WriteForward = Box::new(move |done| {
            Box::pin(async move {
                let _ = room.await;
                sent.lock().push((tag, done.is_some()));
                if let Some(done) = done {
                    done.succeed();
                }
                Ok(())
            })
        });
        (forward, room_tx)
    }

    /// `make_ready` readies the PV in the hold that hands its writes to the
    /// sender: a held write upstream has no room for holds neither the PV
    /// nor the caller, and a write made meanwhile goes behind it, so a
    /// steady writer cannot keep the PV pending.
    #[epics_macros_rs::epics_test]
    async fn make_ready_readies_at_once_and_holds_later_writes_behind_the_held() {
        let pv = pending();
        let sent = Sent::default();
        let (waits, room) = waits_for_room(&sent, 1);
        let mut first_end = started(forward_write_now(&pv, waits, false)).expect("held");
        pv.make_ready(first(1.0), &reactor());
        assert!(
            !pv.is_pending(),
            "ready while its held write waits for room"
        );

        let mut second =
            started(forward_write_now(&pv, forward(&sent, 2, true), true)).expect("held");
        assert!(sent.lock().is_empty(), "nothing overtakes the held write");
        room.send(()).unwrap();
        sender_done(&pv).await;
        assert_eq!(*sent.lock(), [(1, false), (2, true)]);
        assert_eq!(first_end.try_end(), Some(Ok(())));
        assert_eq!(second.try_end(), Some(Ok(())));

        started(forward_write_now(&pv, forward(&sent, 3, true), false));
        assert_eq!(sent.lock().last(), Some(&(3, false)), "sent at once");
    }

    /// A read hook that answers every GET with `answer`.
    fn source(pv: &ProcessVariable, answer: Result<f64, CaError>) {
        let answer = Arc::new(parking_lot::Mutex::new(Some(answer)));
        pv.set_read_hook(Arc::new(move |_| {
            let answer = answer.lock().take().expect("one GET is forwarded");
            Box::pin(async move { answer.map(first) })
        }));
    }

    /// `forward_pending` sends the held writes once and in order, and later
    /// ones behind them, while the PV still has no value.
    #[epics_macros_rs::epics_test]
    async fn forward_pending_sends_the_held_writes_and_lets_later_ones_through() {
        let pv = pending();
        let sent = Sent::default();
        let (waits, room) = waits_for_room(&sent, 1);
        let mut first_end = started(forward_write_now(&pv, waits, false)).expect("held");
        pv.forward_pending(&reactor());
        assert!(pv.is_pending(), "no value came");

        let mut second =
            started(forward_write_now(&pv, forward(&sent, 2, true), true)).expect("held");
        assert!(sent.lock().is_empty(), "nothing overtakes the held write");
        room.send(()).unwrap();
        sender_done(&pv).await;
        assert_eq!(*sent.lock(), [(1, false), (2, true)]);
        assert_eq!(first_end.try_end(), Some(Ok(())));
        assert_eq!(second.try_end(), Some(Ok(())));

        started(forward_write_now(&pv, forward(&sent, 3, true), false));
        assert_eq!(sent.lock().last(), Some(&(3, false)), "sent at once");
        assert!(pv.is_pending());
    }

    /// The value comes while the sender of `forward_pending` runs: that
    /// sender goes on, and a second one sends nothing past it.
    #[epics_macros_rs::epics_test]
    async fn make_ready_leaves_the_writes_to_the_sender_that_runs() {
        let pv = pending();
        let sent = Sent::default();
        let (waits, room) = waits_for_room(&sent, 1);
        started(forward_write_now(&pv, waits, false)).expect("held");
        pv.forward_pending(&reactor());
        while !pv.writes.held.lock().requests.is_empty() {
            crate::runtime::task::yield_now().await;
        }
        started(forward_write_now(&pv, forward(&sent, 2, true), true)).expect("held");
        assert!(!pv.writes.held.lock().start_sending(), "one runs");
        pv.make_ready(first(1.0), &reactor());
        assert!(!pv.is_pending());
        started(forward_write_now(&pv, forward(&sent, 3, true), true)).expect("held");
        assert!(sent.lock().is_empty(), "nothing overtakes the held write");
        room.send(()).unwrap();
        sender_done(&pv).await;
        assert_eq!(*sent.lock(), [(1, false), (2, true), (3, true)]);
    }

    /// A read forward that keeps each read it is sent as `(0, false)` in
    /// `sent`, to be answered by its [`ReadDone`].
    fn reads_into(sent: &Sent) -> (ReadForward, Arc<parking_lot::Mutex<Vec<ReadDone>>>) {
        let owed = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let (sent, taken) = (sent.clone(), owed.clone());
        let forward: ReadForward = Arc::new(move |_, done| {
            let (sent, taken) = (sent.clone(), taken.clone());
            Box::pin(async move {
                sent.lock().push((0, false));
                taken.lock().push(done);
            })
        });
        (forward, owed)
    }

    type Answers = Arc<parking_lot::Mutex<Vec<Result<EpicsValue, CaError>>>>;

    /// A read's asker, and the answers it got.
    struct Asked {
        answers: Answers,
        asker: ReadAsker,
    }

    impl Asked {
        fn new() -> (ReadDone, Self) {
            let answers = Answers::default();
            let answered = answers.clone();
            let (done, asker) = ReadDone::new(move |result| {
                answered.lock().push(result.map(|snapshot| snapshot.value));
            });
            (done, Self { answers, asker })
        }

        fn lock(&self) -> parking_lot::MutexGuard<'_, Vec<Result<EpicsValue, CaError>>> {
            self.answers.lock()
        }
    }

    /// Read `pv` as a server does, polled once; the answers it gets, and the
    /// future where the read is held.
    async fn read_now(pv: &Arc<ProcessVariable>) -> (Asked, Option<ReadSent>) {
        let (done, asked) = Asked::new();
        let mut read: ReadSent = Box::pin(pv.clone().read_with(DBR_TIME_DOUBLE, done));
        let held = poll_once(std::pin::Pin::new(&mut read)).await.is_pending();
        (asked, held.then_some(read))
    }

    /// A client's read shows the write it made first, so a PV that holds the
    /// write holds the read behind it, while it is pending and while its
    /// sender runs. Only the writes count for `nrWio`.
    #[epics_macros_rs::epics_test]
    async fn a_read_is_sent_behind_the_writes_held_before_it() {
        let pv = pending();
        let sent = Sent::default();
        let (forward_read, owed) = reads_into(&sent);
        pv.set_read_forward(forward_read);
        let (waits, room) = waits_for_room(&sent, 1);
        started(forward_write_now(&pv, waits, false)).expect("held");
        let (pending_read, first_held) = read_now(&pv).await;
        pv.make_ready(first(1.0), &reactor());
        started(forward_write_now(&pv, forward(&sent, 2, true), true)).expect("held");
        let (sending_read, second_held) = read_now(&pv).await;
        assert!(sent.lock().is_empty(), "nothing overtakes the held write");
        room.send(()).unwrap();
        sender_done(&pv).await;
        assert_eq!(
            *sent.lock(),
            [(1, false), (0, false), (2, true), (0, false)]
        );
        assert!(pending_read.lock().is_empty() && sending_read.lock().is_empty());
        for held in [first_held, second_held] {
            held.expect("held").await;
        }

        let done = std::mem::take(&mut *owed.lock());
        for (done, value) in done.into_iter().zip([4.0, 5.0]) {
            done.answer(Ok(first(value)));
        }
        assert!(matches!(
            pending_read.lock()[..],
            [Ok(EpicsValue::Double(4.0))]
        ));
        assert!(matches!(
            sending_read.lock()[..],
            [Ok(EpicsValue::Double(5.0))]
        ));

        let (after, held) = read_now(&pv).await;
        assert!(held.is_none(), "sent at once: nothing is held");
        assert_eq!(sent.lock().len(), 5);
        drop(owed.lock().pop());
        assert!(matches!(after.lock()[..], [Err(CaError::Disconnected)]));
    }

    /// A read held when its PV dies is neither sent nor answered: `destroy`
    /// runs under the registration gate, where no client's send lock may be
    /// asked for.
    #[epics_macros_rs::epics_test]
    async fn a_destroy_leaves_the_held_reads_unanswered() {
        let pv = pending();
        let sent = Sent::default();
        pv.set_read_forward(reads_into(&sent).0);
        let (read, held) = read_now(&pv).await;
        let held = held.expect("held");
        assert!(pv.destroy());
        assert!(read.lock().is_empty(), "answered under the gate");
        assert_eq!(Arc::strong_count(&read.answers), 1, "its answer is let go");
        held.await;
        assert!(sent.lock().is_empty() && read.lock().is_empty());
    }

    /// A client that leaves takes its held read back: it is not sent.
    #[epics_macros_rs::epics_test]
    async fn a_held_read_whose_future_is_dropped_is_not_sent() {
        let pv = pending();
        let sent = Sent::default();
        pv.set_read_forward(reads_into(&sent).0);
        let (left, held) = read_now(&pv).await;
        let (_stays, stays) = read_now(&pv).await;
        drop(held.expect("held"));
        started(forward_write_now(&pv, forward(&sent, 1, true), false)).expect("held");
        pv.make_ready(first(1.0), &reactor());
        sender_done(&pv).await;
        assert_eq!(*sent.lock(), [(0, false), (1, false)]);
        assert!(matches!(left.lock()[..], [Err(CaError::Disconnected)]));
        stays.expect("held").await;
    }

    /// One that leaves while its read waits for its place upstream takes it
    /// back too, and what is held behind it goes on.
    #[epics_macros_rs::epics_test]
    async fn a_held_read_whose_future_is_dropped_while_it_is_sent_lets_the_next_go() {
        let pv = pending();
        let sent = Sent::default();
        pv.set_read_forward(Arc::new(|_, done| {
            Box::pin(async move {
                std::future::pending::<()>().await;
                drop(done);
            })
        }));
        let (left, held) = read_now(&pv).await;
        pv.make_ready(first(1.0), &reactor());
        while !pv.writes.held.lock().requests.is_empty() {
            crate::runtime::task::yield_now().await;
        }
        started(forward_write_now(&pv, forward(&sent, 1, true), true)).expect("held");
        assert!(sent.lock().is_empty() && left.lock().is_empty());
        drop(held.expect("held"));
        sender_done(&pv).await;
        assert_eq!(*sent.lock(), [(1, true)]);
        assert!(matches!(left.lock()[..], [Err(CaError::Disconnected)]));
    }

    /// A held read leaves its line with its asker, and lets go of all it
    /// kept, though its future lives on and the PV never readies.
    #[epics_macros_rs::epics_test]
    async fn a_held_read_leaves_the_line_with_its_asker() {
        let pv = pending();
        let sent = Sent::default();
        let (forward_read, owed) = reads_into(&sent);
        pv.set_read_forward(forward_read);
        let (left, held) = read_now(&pv).await;
        let (stays, _its_future) = read_now(&pv).await;
        drop(left.asker);
        assert_eq!(pv.writes.held.lock().requests.len(), 1);
        assert_eq!(Arc::strong_count(&left.answers), 1);
        assert!(left.answers.lock().is_empty(), "nobody is left to tell");
        held.expect("held").await;

        pv.make_ready(first(1.0), &reactor());
        sender_done(&pv).await;
        assert_eq!(*sent.lock(), [(0, false)]);
        owed.lock().pop().expect("sent").answer(Ok(first(2.0)));
        assert_eq!(stays.lock().len(), 1);
    }

    /// Its asker gone, a read is not sent, and one that was has nobody to be
    /// answered to and no line to wait in; its value is known to be behind the
    /// writes before it all the same.
    #[epics_macros_rs::epics_test]
    async fn a_read_ends_with_its_asker_wherever_it_is() {
        #[derive(Default)]
        struct Line(parking_lot::Mutex<Vec<u64>>);
        impl ReadLine for Line {
            fn leave(&self, place: u64) {
                self.0.lock().push(place);
            }
        }

        let pv = Arc::new(ProcessVariable::new("P:source", EpicsValue::Double(0.0)));
        let sent = Sent::default();
        let (refresh, owed) = reads_into(&sent);
        pv.set_read_refresh(refresh);
        let (done, asked) = Asked::new();
        drop(asked.asker);
        pv.clone().refresh_with(DBR_TIME_DOUBLE, done).await;
        assert!(sent.lock().is_empty(), "sent for nobody");

        started(forward_write_now(&pv, forward(&sent, 1, true), true));
        let line = Arc::new(Line::default());
        for waits in [true, false] {
            let write = pv.mark_write().expect("it can be asked");
            let (asked, _) = refresh_now(&pv).await;
            let done = owed.lock().pop().expect("sent");
            assert!(!waits || done.waits_in(&line, 7));
            drop(asked.asker);
            assert_eq!(*line.0.lock(), [7]);
            assert!(!done.waits_in(&line, 8));
            assert!(!pv.shows(write));
            done.answer(Ok(first(1.0)));
            assert!(asked.answers.lock().is_empty());
            assert!(pv.shows(write));
        }

        let (asked, _) = refresh_now(&pv).await;
        let done = owed.lock().pop().expect("sent");
        assert!(done.waits_in(&line, 9));
        done.answer(Ok(first(1.0)));
        assert_eq!(asked.answers.lock().len(), 1);
        drop(asked.asker);
        assert_eq!(*line.0.lock(), [7], "an answered read waits nowhere");
    }

    /// Refresh `pv` as a server does, polled once; the answers, and the future
    /// where the read is held.
    async fn refresh_now(pv: &Arc<ProcessVariable>) -> (Asked, Option<ReadSent>) {
        let (done, asked) = Asked::new();
        let mut read: ReadSent = Box::pin(pv.clone().refresh_with(DBR_TIME_DOUBLE, done));
        let held = poll_once(std::pin::Pin::new(&mut read)).await.is_pending();
        (asked, held.then_some(read))
    }

    /// The stored value is known to be behind a write once a refresh sent
    /// after it is answered, and not by one that fails or was sent before it.
    #[epics_macros_rs::epics_test]
    async fn a_write_is_shown_by_the_refresh_sent_behind_it() {
        let pv = Arc::new(ProcessVariable::new("P:source", EpicsValue::Double(0.0)));
        let sent = Sent::default();
        started(forward_write_now(&pv, forward(&sent, 1, true), false));
        assert!(pv.mark_write().is_none(), "there is no way to ask");

        let (refresh, owed) = reads_into(&sent);
        pv.set_read_refresh(refresh);
        let first_write = pv.mark_write().expect("it can be asked");
        let (failed, _) = refresh_now(&pv).await;
        drop(owed.lock().pop());
        assert!(matches!(failed.lock()[..], [Err(CaError::Disconnected)]));
        assert!(!pv.shows(first_write));

        let (early, _) = refresh_now(&pv).await;
        started(forward_write_now(&pv, forward(&sent, 2, true), true));
        let second_write = pv.mark_write().expect("it can be asked");
        let (late, _) = refresh_now(&pv).await;
        let [first_answer, second_answer]: [ReadDone; 2] = std::mem::take(&mut *owed.lock())
            .try_into()
            .ok()
            .expect("two");
        first_answer.answer(Ok(first(1.0)));
        assert!(matches!(early.lock()[..], [Ok(EpicsValue::Double(1.0))]));
        assert!(pv.shows(first_write) && !pv.shows(second_write));
        second_answer.answer(Ok(first(2.0)));
        assert!(matches!(late.lock()[..], [Ok(EpicsValue::Double(2.0))]));
        assert!(pv.shows(second_write));

        let its_end = pv.mark_write().expect("it can be asked");
        assert!(its_end > second_write && !pv.shows(its_end));
        let _asked = refresh_now(&pv).await;
        owed.lock().pop().expect("sent").answer(Ok(first(3.0)));
        assert!(pv.shows(its_end));
    }

    /// The refresh behind a write that a pending PV holds is held with it.
    #[epics_macros_rs::epics_test]
    async fn a_refresh_is_sent_behind_the_writes_held_before_it() {
        let pv = pending();
        let sent = Sent::default();
        let (refresh, owed) = reads_into(&sent);
        pv.set_read_refresh(refresh);
        started(forward_write_now(&pv, forward(&sent, 1, true), false)).expect("held");
        let held_write = pv.mark_write().expect("it can be asked");
        let (answers, held) = refresh_now(&pv).await;
        pv.make_ready(first(1.0), &reactor());
        sender_done(&pv).await;
        held.expect("held").await;
        assert_eq!(*sent.lock(), [(1, false), (0, false)]);
        assert!(!pv.shows(held_write), "the refresh is still out");
        owed.lock().pop().expect("sent").answer(Ok(first(2.0)));
        assert_eq!(answers.lock().len(), 1);
        assert!(pv.shows(held_write));
    }

    /// Held reads take no write's place: a pending PV with one more read than
    /// `MAX_SIMUL_WRITE_IO` still holds a write.
    #[epics_macros_rs::epics_test]
    async fn held_reads_do_not_count_as_writes() {
        let pv = pending();
        let sent = Sent::default();
        pv.set_read_forward(reads_into(&sent).0);
        let mut reads = Vec::new();
        for _ in 0..=MAX_SIMUL_WRITE_IO {
            reads.push(read_now(&pv).await);
        }
        started(forward_write_now(&pv, forward(&sent, 1, true), false)).expect("held");
        let count = || {
            let held = pv.writes.held.lock();
            (held.requests.len(), held.writes)
        };
        assert_eq!(count(), (reads.len() + 1, 1));
        reads.clear();
        assert_eq!(count(), (1, 1));
    }

    /// `forward_pending` has the read hook answer a parked GET, with its
    /// error too, and leaves the PV without a value.
    #[epics_macros_rs::epics_test]
    async fn forward_pending_answers_a_parked_get_by_the_read_hook() {
        for answer in [Ok(9.0), Err(CaError::Timeout)] {
            let pv = pending();
            source(
                &pv,
                answer.as_ref().map(|v| *v).map_err(|_| CaError::Timeout),
            );
            let mut read = std::pin::pin!(pv.read_snapshot(DBR_TIME_DOUBLE));
            assert!(poll_once(read.as_mut()).await.is_pending());

            pv.forward_pending(&reactor());
            assert!(pv.read_snapshot_local().is_none(), "no sync answer");
            match (read.await, answer) {
                (Ok(got), Ok(value)) => assert_eq!(got.value, EpicsValue::Double(value)),
                (Err(CaError::Timeout), Err(_)) => {}
                (got, answer) => panic!("{got:?} for {answer:?}"),
            }
            assert!(pv.is_pending());
        }
    }

    /// What only the value can answer still waits after `forward_pending`:
    /// a monitor, and a GET without a read hook.
    #[epics_macros_rs::epics_test]
    async fn forward_pending_answers_nothing_from_the_placeholder() {
        let pv = pending();
        pv.forward_pending(&reactor());
        let mut monitor = pv
            .add_monitor_on(
                &EventUser::new(),
                1,
                DbFieldType::Double,
                DBE_VALUE,
                no_context(),
                FilterChain::new(),
            )
            .expect("a monitor");
        let mut read = std::pin::pin!(pv.read_snapshot(DBR_TIME_DOUBLE));
        assert!(poll_once(read.as_mut()).await.is_pending());
        assert!(pv.read_snapshot_local().is_none(), "no sync answer");
        assert!(monitor.try_recv().is_err(), "no first event");

        pv.make_ready(first(9.0), &reactor());
        assert_eq!(read.await.expect("answered").value, EpicsValue::Double(9.0));
        let event = monitor.try_recv().expect("its first event");
        assert_eq!(value_of(event), EpicsValue::Double(9.0));
        assert!(monitor.try_recv().is_err(), "one first event");
    }

    fn monitor_of(pv: &Arc<ProcessVariable>, sid: u32) -> EventReader {
        pv.add_monitor_on(
            &EventUser::new(),
            sid,
            DbFieldType::Double,
            DBE_VALUE,
            no_context(),
            FilterChain::new(),
        )
        .expect("a monitor")
    }

    fn values(monitor: &mut EventReader) -> Vec<EpicsValue> {
        std::iter::from_fn(|| monitor.try_recv().ok().map(value_of)).collect()
    }

    /// No monitor is given the value of an outdated PV, one added to it or
    /// enabled again on it included; the source's next value reaches each
    /// once.
    #[epics_macros_rs::epics_test]
    async fn an_outdated_pv_gives_its_value_to_no_monitor() {
        let pv = Arc::new(ProcessVariable::new("P:source", EpicsValue::Double(1.0)));
        let mut had = monitor_of(&pv, 1);
        assert_eq!(values(&mut had), [EpicsValue::Double(1.0)]);
        pv.disable_event(had.id());
        pv.outdate();
        assert!(!pv.is_current());
        let mut late = monitor_of(&pv, 2);
        pv.disable_event(late.id());
        for monitor in [&had, &late] {
            pv.enable_event(monitor.id());
            pv.post_single_event(monitor.id());
            assert!(!pv.post_read(monitor.id()));
        }
        assert_eq!((values(&mut had), values(&mut late)), (vec![], vec![]));

        pv.set_snapshot(first(2.0)).expect("a double");
        assert!(pv.is_current());
        for monitor in [&mut had, &mut late] {
            assert_eq!(values(monitor), [EpicsValue::Double(2.0)]);
            pv.disable_event(monitor.id());
            pv.enable_event(monitor.id());
            assert_eq!(values(monitor), [EpicsValue::Double(2.0)]);
        }
    }

    /// A pending PV still owes a monitor its first event, outdated or not.
    #[epics_macros_rs::epics_test]
    async fn a_pending_pv_outdated_gives_the_first_event_of_make_ready() {
        for outdated in [false, true] {
            let pv = pending();
            let mut monitor = monitor_of(&pv, 1);
            if outdated {
                pv.outdate();
            }
            assert!(!pv.is_current());
            pv.disable_event(monitor.id());
            pv.enable_event(monitor.id());
            assert!(values(&mut monitor).is_empty(), "{outdated}");
            pv.make_ready(first(9.0), &reactor());
            assert!(pv.is_current(), "{outdated}");
            assert_eq!(values(&mut monitor), [EpicsValue::Double(9.0)]);
        }
    }

    /// `make_ready_outdated` answers a parked GET and sends a held write as
    /// `make_ready` does, and gives no monitor its value: the next post is the
    /// first event of each, attached before it or after.
    #[epics_macros_rs::epics_test]
    async fn make_ready_outdated_leaves_the_first_event_to_the_next_post() {
        let pv = pending();
        let mut before = monitor_of(&pv, 1);
        let mut get = std::pin::pin!(pv.read_snapshot(DBR_TIME_DOUBLE));
        assert!(poll_once(get.as_mut()).await.is_pending());
        let sent = Sent::default();
        forward_write_now(&pv, forward(&sent, 1, true), false).expect("held");
        pv.make_ready_outdated(first(1.0), &reactor());
        sender_done(&pv).await;
        assert_eq!(*sent.lock(), [(1, false)]);
        let got = get.await.expect("answered");
        assert_eq!(got.value, EpicsValue::Double(1.0));
        assert!(!pv.is_pending() && !pv.is_current());
        let mut after = monitor_of(&pv, 2);
        assert_eq!((values(&mut before), values(&mut after)), (vec![], vec![]));

        pv.set_snapshot(first(1.0)).expect("a double");
        assert!(pv.is_current());
        for monitor in [&mut before, &mut after] {
            assert_eq!(values(monitor), [EpicsValue::Double(1.0)]);
        }
    }

    /// A value that is posted ends [`ProcessVariable::outdate`]; one that is
    /// only stored, and an event that stores none, do not.
    #[epics_macros_rs::epics_test]
    async fn only_a_posted_value_makes_an_outdated_pv_current() {
        type Post = fn(&ProcessVariable);
        let posts: [(&str, bool, Post); 7] = [
            ("a set", true, |pv| {
                pv.set(EpicsValue::Double(2.0)).expect("a double");
            }),
            ("a value event", true, |pv| {
                pv.set_snapshot_as(first(2.0), EventMask::VALUE)
                    .expect("a double");
            }),
            ("a log event's value", true, |pv| {
                pv.set_snapshot_as(first(2.0), EventMask::LOG)
                    .expect("a double");
            }),
            ("a store that posts nothing", false, |pv| {
                pv.set_snapshot_as(first(2.0), EventMask::NONE)
                    .expect("a double");
            }),
            ("a read's answer", false, |pv| {
                pv.show_read(first(2.0)).expect("a double");
            }),
            ("an event alone", false, |pv| {
                pv.post_snapshot(first(2.0), EventMask::LOG)
                    .expect("a double");
            }),
            ("a property event", false, |pv| {
                pv.refresh_property(PvMetadata::default(), first(2.0))
                    .expect("a double");
            }),
        ];
        for (name, current, post) in posts {
            let pv = Arc::new(ProcessVariable::new("P:source", EpicsValue::Double(1.0)));
            pv.outdate();
            post(&pv);
            assert_eq!(pv.is_current(), current, "{name}");
            assert_eq!(pv.read_snapshot_local().is_some(), current, "{name}");
        }
    }

    /// A GET on an outdated PV is answered by what its source answers, with
    /// the error too; without a way to ask, by the stored value.
    #[epics_macros_rs::epics_test]
    async fn a_get_on_an_outdated_pv_asks_the_source() {
        let pv = Arc::new(ProcessVariable::new("P:source", EpicsValue::Double(1.0)));
        pv.outdate();
        let got = pv.read_snapshot(DBR_TIME_DOUBLE).await.expect("a value");
        assert_eq!(got.value, EpicsValue::Double(1.0));

        let sent = Sent::default();
        let (refresh, owed) = reads_into(&sent);
        pv.set_read_refresh(refresh);
        assert!(pv.read_snapshot_local().is_none(), "no sync answer");
        for answer in [Some(2.0), None] {
            let mut read = std::pin::pin!(pv.read_snapshot(DBR_TIME_DOUBLE));
            assert!(poll_once(read.as_mut()).await.is_pending());
            let (done, asked) = Asked::new();
            pv.clone().read_with(DBR_TIME_DOUBLE, done).await;
            assert!(asked.answers.lock().is_empty());
            for done in std::mem::take(&mut *owed.lock()) {
                done.answer(match answer {
                    Some(value) => Ok(pv.show_read(first(value)).expect("a double")),
                    None => Err(CaError::Timeout),
                });
            }
            let got = read.await.map(|snapshot| snapshot.value);
            match answer {
                Some(value) => {
                    assert_eq!(got.expect("answered"), EpicsValue::Double(value));
                    assert!(matches!(
                        asked.answers.lock()[..],
                        [Ok(EpicsValue::Double(v))] if v == value
                    ));
                }
                None => {
                    assert!(matches!(got, Err(CaError::Timeout)));
                    assert!(matches!(asked.answers.lock()[..], [Err(CaError::Timeout)]));
                }
            }
        }
        assert_eq!(sent.lock().len(), 4);

        pv.set(EpicsValue::Double(3.0)).expect("a double");
        assert_eq!(
            pv.read_snapshot_local().map(|s| s.value),
            Some(EpicsValue::Double(3.0))
        );
    }

    /// [`ProcessVariable::show_read`]'s value is the GETs' alone: a monitor
    /// opened behind it starts with the last store's.
    #[epics_macros_rs::epics_test]
    async fn a_shown_read_is_no_monitor_s_value() {
        let pv = Arc::new(ProcessVariable::new("P:source", EpicsValue::Double(1.0)));
        pv.set_snapshot(first(1.0)).expect("a double");
        let mut read = first(2.0);
        read.timestamp = crate::types::WallTime::UNIX_EPOCH;
        read.alarm.severity = 0;
        assert_eq!(
            pv.show_read(read.clone()).expect("a double").value,
            read.value
        );
        for got in [
            pv.snapshot(),
            pv.read_snapshot_local().expect("current"),
            pv.read_snapshot(DBR_TIME_DOUBLE).await.expect("current"),
        ] {
            assert_eq!(
                (got.value, got.timestamp, got.alarm.severity),
                (EpicsValue::Double(2.0), read.timestamp, 0)
            );
        }
        assert_eq!((pv.get(), pv.time()), (read.value, read.timestamp));
        let posted = pv.posted();
        assert_eq!(
            (posted.value, posted.timestamp, posted.alarm.severity),
            (EpicsValue::Double(1.0), first(1.0).timestamp, 2)
        );
        assert_eq!(
            values(&mut monitor_of(&pv, 1)),
            [EpicsValue::Double(1.0)],
            "a monitor's first value"
        );
    }

    /// The next store ends it, and so does a loss of the source. An event
    /// that stores nothing says nothing of the value.
    #[epics_macros_rs::epics_test]
    async fn a_shown_read_lasts_until_the_next_store() {
        type Event = fn(&Arc<ProcessVariable>);
        let events: [(&str, f64, Event); 11] = [
            ("a set", 3.0, |pv| {
                pv.set(EpicsValue::Double(3.0)).expect("a double");
            }),
            ("a put", 3.0, |pv| {
                pv.put(EpicsValue::Double(3.0)).expect("a double");
            }),
            ("a snapshot", 3.0, |pv| {
                pv.set_snapshot(first(3.0)).expect("a double");
            }),
            ("a log event's value", 3.0, |pv| {
                pv.set_snapshot_as(first(3.0), EventMask::LOG)
                    .expect("a double");
            }),
            ("a store that posts nothing", 3.0, |pv| {
                pv.set_snapshot_as(first(3.0), EventMask::NONE)
                    .expect("a double");
            }),
            ("an alarm", 1.0, |pv| pv.post_alarm(1, 1)),
            ("an event alone", 2.0, |pv| {
                pv.post_snapshot(first(3.0), EventMask::LOG)
                    .expect("a double");
            }),
            ("a property event", 2.0, |pv| {
                pv.refresh_property(PvMetadata::default(), first(3.0))
                    .expect("a double");
            }),
            ("metadata", 2.0, |pv| {
                pv.post_metadata();
            }),
            ("a loss", 1.0, |pv| pv.outdate()),
            ("a later read", 3.0, |pv| {
                pv.show_read(first(3.0)).expect("a double");
            }),
        ];
        for (name, shown, event) in events {
            let pv = Arc::new(ProcessVariable::new("P:source", EpicsValue::Double(1.0)));
            pv.show_read(first(2.0)).expect("a double");
            assert_eq!(pv.get(), EpicsValue::Double(2.0), "{name}");
            event(&pv);
            assert_eq!(pv.snapshot().value, EpicsValue::Double(shown), "{name}");
            assert_eq!(pv.get(), EpicsValue::Double(shown), "{name}");
        }
    }

    /// It is shown with the properties the PV has by then.
    #[epics_macros_rs::epics_test]
    async fn a_shown_read_has_the_properties_of_now() {
        let labels = |labels: [&str; 2]| PvMetadata {
            enums: Some(EnumInfo::new(labels.map(Into::into).to_vec())),
            ..PvMetadata::default()
        };
        let pv = Arc::new(ProcessVariable::new("P:source", EpicsValue::Enum(0)));
        pv.set_metadata(labels(["off", "on"]));
        let read = Snapshot::new(
            EpicsValue::Enum(1),
            0,
            0,
            crate::types::WallTime::UNIX_EPOCH,
        );
        pv.show_read(read).expect("an enum");
        pv.refresh_property(labels(["shut", "open"]), first(0.0))
            .expect("a property event");
        let shown = pv.snapshot();
        assert_eq!(shown.value, EpicsValue::Enum(1));
        assert_eq!(shown.enums.expect("its labels").strings, ["shut", "open"]);
    }

    /// A read the PV's clients cannot be shown is refused and leaves what was
    /// shown; one of another number type is shown in the PV's.
    #[epics_macros_rs::epics_test]
    async fn a_shown_read_has_the_type_of_the_pv() {
        let pv = Arc::new(ProcessVariable::new("P:source", EpicsValue::Double(1.0)));
        let read = |value| Snapshot::new(value, 0, 0, crate::types::WallTime::UNIX_EPOCH);
        let shown = pv.show_read(read(EpicsValue::Long(2))).expect("a number");
        assert_eq!(shown.value, EpicsValue::Double(2.0));
        assert!(
            pv.show_read(read(EpicsValue::String("two".into())))
                .is_err()
        );
        assert_eq!(pv.get(), EpicsValue::Double(2.0));
    }

    /// A PV that has its value keeps it, whether it was made with one or a
    /// source gave it.
    #[epics_macros_rs::epics_test]
    async fn forward_pending_leaves_a_ready_pv_alone() {
        let readied = pending();
        readied.make_ready(first(9.0), &reactor());
        let made = Arc::new(ProcessVariable::new("P:made", EpicsValue::Double(9.0)));
        for pv in [readied, made] {
            pv.forward_pending(&reactor());
            assert!(!pv.is_pending());
            assert_eq!(
                pv.read_snapshot_local().map(|s| s.value),
                Some(EpicsValue::Double(9.0))
            );
        }
    }

    /// A write to a ready PV meets `maxSimlWriteIO` put callbacks in flight
    /// though it is held behind the sender, as ca-gateway's `write` checks
    /// `pendWio` for every write to a ready vc (gateVc.cc:1483).
    #[epics_macros_rs::epics_test]
    async fn a_ready_pv_postpones_at_max_simul_write_io_while_its_sender_runs() {
        let pv = pending();
        let sent = Sent::default();
        let (waits, room) = waits_for_room(&sent, 0);
        let mut first_end = started(forward_write_now(&pv, waits, false)).expect("held");
        pv.make_ready(first(1.0), &reactor());
        while !pv.writes.held.lock().requests.is_empty() {
            crate::runtime::task::yield_now().await;
        }

        let mut held: Vec<_> = (1..=MAX_SIMUL_WRITE_IO as u32)
            .map(|tag| {
                started(forward_write_now(&pv, forward(&sent, tag, true), true)).expect("held")
            })
            .collect();
        for notify in [true, false] {
            postponed(forward_write_now(&pv, forward(&sent, 0, true), notify));
        }

        room.send(()).unwrap();
        sender_done(&pv).await;
        assert_eq!(first_end.try_end(), Some(Ok(())));
        assert!(held.iter_mut().all(|end| end.try_end() == Some(Ok(()))));
        assert_eq!(pv.writes.in_flight.load(Ordering::SeqCst), 0);
        assert_eq!(sent.lock().len(), MAX_SIMUL_WRITE_IO + 1);
    }

    /// The sender is the PV's: the caller of `make_ready` may be gone, and a
    /// destroy cancels only the writes it has not started (gateVc.cc:426-429).
    #[epics_macros_rs::epics_test]
    async fn a_destroy_while_sending_cancels_only_the_writes_not_started() {
        let pv = pending();
        let sent = Sent::default();
        let (waits, room) = waits_for_room(&sent, 1);
        let mut first_end = started(forward_write_now(&pv, waits, true)).expect("held");
        let readied = {
            let (pv, reactor) = (pv.clone(), reactor());
            reactor
                .clone()
                .spawn(async move { pv.make_ready(first(1.0), &reactor) })
        };
        let _ = readied.await;
        let mut behind =
            started(forward_write_now(&pv, forward(&sent, 2, true), true)).expect("held");
        // Started: the sender took it, and it waits for room.
        while pv.writes.held.lock().requests.len() > 1 {
            crate::runtime::task::yield_now().await;
        }

        assert!(pv.destroy());
        assert_eq!(behind.try_end(), Some(Err(DbStatus::CANCELED_ASYNC_IO)));
        room.send(()).unwrap();
        sender_done(&pv).await;
        assert_eq!(*sent.lock(), [(1, true)], "the started one is sent");
        assert_eq!(first_end.try_end(), Some(Ok(())));
    }

    /// A pending PV holds every write until `make_ready` sends them, in
    /// arrival order and ahead of any write after it, each completing as what
    /// it sent did (gateVc.cc:956, 984-1012, 1464-1482).
    #[epics_macros_rs::epics_test]
    async fn a_pending_pv_holds_its_writes_until_make_ready() {
        let pv = pending();
        let sent = Sent::default();
        let mut held =
            [(1, true, false), (2, true, true), (3, false, false)].map(|(tag, ok, notify)| {
                started(forward_write_now(&pv, forward(&sent, tag, ok), notify)).expect("held")
            });
        assert!(sent.lock().is_empty(), "nothing is sent while pending");
        assert_eq!(held[0].try_end(), None);

        make_ready_sent(&pv, first(1.0)).await;
        assert_eq!(*sent.lock(), [(1, false), (2, true), (3, false)]);
        assert_eq!(held[0].try_end(), Some(Ok(())), "a plain write, sent");
        assert_eq!(held[1].try_end(), Some(Ok(())), "a put callback, completed");
        assert_eq!(
            held[2].try_end(),
            Some(Err(DbStatus::FAILED)),
            "a write that failed to send"
        );

        let mut after =
            started(forward_write_now(&pv, forward(&sent, 4, true), true)).expect("posted");
        assert_eq!(after.try_end(), Some(Ok(())), "completed at once");
        assert_eq!(sent.lock().last(), Some(&(4, true)));
    }

    /// A put callback posts the status it ends with, `-1` when it was not
    /// sent or ended without one, as `gatePvData::put` returns and ca-gateway
    /// posts it (gateVc.cc:1504-1510, 1519-1533).
    #[test]
    fn a_put_callback_posts_its_status() {
        let pv = ProcessVariable::new("P:ready", EpicsValue::Double(0.0));
        let (sent, open) = (Sent::default(), Open::default());
        let mut unsent =
            started(forward_write_now(&pv, forward(&sent, 1, false), true)).expect("posted");
        assert_eq!(unsent.try_end(), Some(Err(DbStatus::FAILED)));

        let mut ends: Vec<_> = (2..5)
            .map(|tag| {
                started(forward_write_now(&pv, held_open(&sent, tag, &open), true)).expect("posted")
            })
            .collect();
        let mut open = std::mem::take(&mut *open.lock()).into_iter();
        open.next().expect("in flight").succeed();
        open.next()
            .expect("in flight")
            .fail(DbStatus::CANCELED_ASYNC_IO);
        drop(open.next());
        let ended: Vec<_> = ends.iter_mut().map(WriteEnd::try_end).collect();
        assert_eq!(
            ended,
            [
                Some(Ok(())),
                Some(Err(DbStatus::CANCELED_ASYNC_IO)),
                Some(Err(DbStatus::FAILED))
            ]
        );
    }

    /// A destroy cancels the writes held un-sent, and a destroyed PV takes
    /// none (gateVc.cc:426-429).
    #[test]
    fn a_destroy_cancels_the_held_writes() {
        let pv = pending();
        let sent = Sent::default();
        let mut held =
            started(forward_write_now(&pv, forward(&sent, 1, true), true)).expect("held");
        assert!(pv.destroy());
        assert_eq!(held.try_end(), Some(Err(DbStatus::CANCELED_ASYNC_IO)));
        assert!(matches!(
            forward_write_now(&pv, forward(&sent, 2, true), false),
            Err(CaError::ChannelNotFound(name)) if name == "P:pending"
        ));
        assert!(sent.lock().is_empty());
    }

    /// A pending PV holds `maxSimlWriteIO + 1` writes and postpones the
    /// next until one `make_ready` sends is answered (gateVc.cc:1467, `>`):
    /// an end dropped unread after its post signals.
    #[epics_macros_rs::epics_test]
    async fn a_pending_pv_postpones_past_max_simul_write_io_held() {
        let pv = pending();
        let sent = Sent::default();
        let mut held: Vec<_> = (0..=MAX_SIMUL_WRITE_IO as u32)
            .map(|tag| {
                started(forward_write_now(
                    &pv,
                    forward(&sent, tag, true),
                    tag % 2 == 0,
                ))
            })
            .collect();
        let mut blocked = postponed(forward_write_now(&pv, forward(&sent, 999, true), false));
        let mut woken = std::pin::pin!(blocked.signalled());
        assert!(poll_once(woken.as_mut()).await.is_pending());

        make_ready_sent(&pv, first(1.0)).await;
        assert!(
            poll_once(woken.as_mut()).await.is_pending(),
            "posted, none answered"
        );
        assert_eq!(sent.lock().len(), held.len(), "the postponed one was not");
        drop(held.pop());
        assert!(poll_once(woken.as_mut()).await.is_ready());
        started(forward_write_now(&pv, forward(&sent, 1000, true), false));
    }

    /// A write IO ends a write postponed on it only once its status is
    /// answered and its end dropped, as `cbFuncAsyncIO` answers before
    /// `uninstallIO` (casAsyncWriteIOI.cpp:50-63).
    #[epics_macros_rs::epics_test]
    async fn a_postponed_write_waits_for_the_ended_io_to_be_answered() {
        let pv = ProcessVariable::new("P:ready", EpicsValue::Double(0.0));
        let (sent, open) = (Sent::default(), Open::default());
        let mut ends: Vec<_> = (0..MAX_SIMUL_WRITE_IO as u32)
            .map(|tag| {
                started(forward_write_now(&pv, held_open(&sent, tag, &open), true)).expect("posted")
            })
            .collect();
        let mut blocked = postponed(forward_write_now(&pv, forward(&sent, 100, true), true));
        let mut woken = std::pin::pin!(blocked.signalled());

        open.lock().remove(0).succeed();
        assert!(
            poll_once(woken.as_mut()).await.is_pending(),
            "posted, not answered"
        );
        let mut end = ends.remove(0);
        assert_eq!(end.try_end(), Some(Ok(())));
        assert!(
            poll_once(woken.as_mut()).await.is_pending(),
            "answered, its end still held"
        );
        drop(end);
        assert!(poll_once(woken.as_mut()).await.is_ready());
        started(forward_write_now(&pv, forward(&sent, 101, true), true));
    }

    /// With every held write's end already dropped, `make_ready`'s posts
    /// wake the postponed one, as each held write's IO ends at `vcNew`
    /// (gateVc.cc:984-1012).
    #[epics_macros_rs::epics_test]
    async fn make_ready_wakes_a_write_postponed_behind_plain_writes() {
        let pv = pending();
        let sent = Sent::default();
        for tag in 0..=MAX_SIMUL_WRITE_IO as u32 {
            started(forward_write_now(&pv, forward(&sent, tag, true), false));
        }
        let mut blocked = postponed(forward_write_now(&pv, forward(&sent, 999, true), false));
        let mut woken = std::pin::pin!(blocked.signalled());
        assert!(poll_once(woken.as_mut()).await.is_pending());

        make_ready_sent(&pv, first(1.0)).await;
        assert!(poll_once(woken.as_mut()).await.is_ready());
    }

    /// A ready PV postpones any write, plain or not, while `maxSimlWriteIO`
    /// put callbacks are in flight, until one ends either way
    /// (gateVc.cc:1483, `>=`; putCB, :1519-1533).
    #[epics_macros_rs::epics_test]
    async fn a_ready_pv_postpones_at_max_simul_write_io_in_flight() {
        let pv = ProcessVariable::new("P:ready", EpicsValue::Double(0.0));
        let (sent, open) = (Sent::default(), Open::default());
        for tag in 0..MAX_SIMUL_WRITE_IO as u32 - 1 {
            started(forward_write_now(&pv, held_open(&sent, tag, &open), true));
        }
        started(forward_write_now(&pv, forward(&sent, 200, true), false));
        started(forward_write_now(&pv, held_open(&sent, 99, &open), true));
        for notify in [false, true] {
            postponed(forward_write_now(&pv, forward(&sent, 100, true), notify));
        }

        for end in [WriteDone::succeed as fn(WriteDone), drop] {
            let mut blocked = postponed(forward_write_now(&pv, forward(&sent, 100, true), true));
            let mut woken = std::pin::pin!(blocked.signalled());
            assert!(poll_once(woken.as_mut()).await.is_pending());
            end(open.lock().pop().expect("in flight"));
            assert!(poll_once(woken.as_mut()).await.is_ready());
            started(forward_write_now(&pv, held_open(&sent, 101, &open), true));
        }
        assert_eq!(sent.lock().len(), MAX_SIMUL_WRITE_IO + 3);
    }

    /// A destroy wakes the writes postponed on the PV, which then find it
    /// gone.
    #[epics_macros_rs::epics_test]
    async fn a_destroy_wakes_a_postponed_write() {
        let pv = pending();
        let sent = Sent::default();
        for tag in 0..=MAX_SIMUL_WRITE_IO as u32 {
            started(forward_write_now(&pv, forward(&sent, tag, true), false));
        }
        let mut blocked = postponed(forward_write_now(&pv, forward(&sent, 999, true), false));
        let mut woken = std::pin::pin!(blocked.signalled());
        assert!(poll_once(woken.as_mut()).await.is_pending());
        assert!(pv.destroy());
        assert!(poll_once(woken.as_mut()).await.is_ready());
        assert!(matches!(
            forward_write_now(&pv, forward(&sent, 1000, true), false),
            Err(CaError::ChannelNotFound(name)) if name == "P:pending"
        ));
    }

    /// A destroy ends a parked GET with an error instead of an answer.
    #[epics_macros_rs::epics_test]
    async fn a_destroy_ends_a_parked_get() {
        let pv = pending();
        let mut read = std::pin::pin!(pv.read_snapshot(DBR_TIME_DOUBLE));
        assert!(poll_once(read.as_mut()).await.is_pending());

        assert!(pv.destroy());
        let ended = crate::runtime::task::timeout(fact_budget::FACT_BUDGET, read).await;
        assert!(matches!(ended, Ok(Err(CaError::Disconnected))));
    }

    /// A monitor attached while pending gets nothing, re-posts included,
    /// until `make_ready` gives it one first event whatever its mask; one
    /// attached after gets its own.
    #[epics_macros_rs::epics_test]
    async fn a_monitor_takes_its_first_event_from_make_ready() {
        let pv = pending();
        let user = EventUser::new();
        let attach = |sid, mask| {
            pv.add_monitor_on(
                &user,
                sid,
                DbFieldType::Double,
                mask,
                no_context(),
                FilterChain::new(),
            )
            .expect("added")
        };
        let mut value = attach(1, DBE_VALUE);
        let mut property = attach(2, DBE_PROPERTY);
        pv.post_single_event(value.id());
        pv.set(EpicsValue::Double(5.0))
            .expect("a value of the PV's type");
        pv.post_alarm(1, 1);
        assert!(matches!(value.try_recv(), Err(TryRecvError::Empty)));
        assert!(matches!(property.try_recv(), Err(TryRecvError::Empty)));

        pv.make_ready(first(9.0), &reactor());
        for reader in [&mut value, &mut property] {
            let event = reader.try_recv().expect("the first event");
            assert_eq!((event.stat(), event.sevr()), (3, 2));
            assert_eq!(value_of(event), EpicsValue::Double(9.0));
            assert!(matches!(reader.try_recv(), Err(TryRecvError::Empty)));
        }

        let mut late = attach(3, DBE_VALUE);
        assert_eq!(
            value_of(late.try_recv().expect("its own first event")),
            EpicsValue::Double(9.0)
        );
        assert!(matches!(late.try_recv(), Err(TryRecvError::Empty)));
    }

    /// An attach racing `make_ready` gets exactly one first event: neither
    /// lost between the two nor posted by both.
    #[epics_macros_rs::epics_test]
    async fn an_attach_racing_make_ready_gets_one_first_event() {
        let reactor = reactor();
        for _ in 0..300 {
            let pv = pending();
            let user = EventUser::new();
            let mut reader = std::thread::scope(|s| {
                let ready = s.spawn(|| pv.make_ready(first(9.0), &reactor));
                let reader = pv
                    .add_monitor_on(
                        &user,
                        1,
                        DbFieldType::Double,
                        DBE_VALUE,
                        no_context(),
                        FilterChain::new(),
                    )
                    .expect("added");
                ready.join().unwrap();
                reader
            });
            assert_eq!(
                value_of(reader.try_recv().expect("a first event")),
                EpicsValue::Double(9.0)
            );
            assert!(matches!(reader.try_recv(), Err(TryRecvError::Empty)));
        }
    }

    /// A monitor enabled while `make_ready` runs gets one first event, from
    /// whichever of the two finds it active on a ready PV.
    #[epics_macros_rs::epics_test]
    async fn an_enable_racing_make_ready_gets_one_first_event() {
        let reactor = reactor();
        for round in 0..3000 {
            let pv = pending();
            let mut monitors: Vec<_> = (0..8).map(|sid| monitor_of(&pv, sid)).collect();
            for monitor in &monitors {
                pv.disable_event(monitor.id());
            }
            let start = std::sync::Barrier::new(2);
            std::thread::scope(|s| {
                s.spawn(|| {
                    start.wait();
                    pv.make_ready(first(9.0), &reactor)
                });
                start.wait();
                for monitor in monitors.iter().rev() {
                    pv.enable_event(monitor.id());
                }
            });
            for monitor in &mut monitors {
                assert_eq!(values(monitor), [EpicsValue::Double(9.0)], "{round}");
            }
        }
    }

    /// What a disabled monitor has queued is older than the place it is told,
    /// and what the enable gives is not.
    #[epics_macros_rs::epics_test]
    async fn a_disabled_monitor_has_only_older_events_queued() {
        let pv = Arc::new(ProcessVariable::new("P:disable", EpicsValue::Double(1.0)));
        let user = EventUser::new();
        for round in 0..3000 {
            let opening = MonitorOpening {
                data_type: DbFieldType::Double,
                mask: DBE_VALUE,
                readable: true,
                shows_metadata: true,
            };
            let mut monitor = pv
                .open_monitor_on(&user, 1, opening, no_context(), FilterChain::new())
                .expect("a monitor");
            assert_eq!(queued(&mut monitor).len(), 1);
            let start = std::sync::Barrier::new(2);
            let mut from = None;
            std::thread::scope(|s| {
                s.spawn(|| {
                    start.wait();
                    pv.post_metadata();
                    let _ = pv.set_snapshot_as(first(f64::from(round)), EventMask::VALUE);
                    pv.post_metadata();
                });
                start.wait();
                from = Some(pv.disable_event(monitor.id()));
            });
            while let Ok(older) = monitor.try_recv() {
                assert!(older.place() < from, "{round}");
            }
            pv.enable_event(monitor.id());
            let Ok(given) = monitor.try_recv() else {
                panic!("no value of now, {round}");
            };
            assert!(given.place() >= from, "{round}");
            assert!(monitor.try_recv().is_err(), "{round}");
        }
    }

    /// What a loss empties in the queue is the room of the posts after it: a
    /// client with its events off is owed no more for each loss.
    #[epics_macros_rs::epics_test]
    async fn losses_under_events_off_do_not_fill_the_queue() {
        for wave in [false, true] {
            let value = |v: f64| match wave {
                true => EpicsValue::DoubleArray(vec![v; 3].into()),
                false => EpicsValue::Double(v),
            };
            let pv = Arc::new(ProcessVariable::new("P:losses", value(0.0)));
            let user = EventUser::new();
            let mut monitor = pv
                .add_monitor_on(
                    &user,
                    1,
                    DbFieldType::Double,
                    DBE_VALUE,
                    no_context(),
                    FilterChain::new(),
                )
                .unwrap();
            user.flow_ctrl_on();
            let mut from = 0;
            for v in 1..=100 {
                from = pv.disable_event(monitor.id()).get();
                pv.enable_event(monitor.id());
                pv.set(value(v.into())).unwrap();
            }
            user.flow_ctrl_off();
            let places: Vec<_> = std::iter::from_fn(|| monitor.try_recv().ok())
                .map(|event| event.place().unwrap().get() >= from)
                .collect();
            assert_eq!(places, [true], "wave {wave}");
        }
    }

    /// The first event of a monitor enabled again is wholly of now, whichever
    /// of its entries from before the queue puts it in.
    #[epics_macros_rs::epics_test]
    async fn a_monitor_enabled_again_is_told_nothing_of_an_entry_from_before() {
        const ALL: EventMask = EventMask::from_bits(DBE_VALUE | 2 | 4);
        type Form = fn(u16) -> EpicsValue;
        const FORMS: [Form; 4] = [
            |v| EpicsValue::Double(v.into()),
            |v| EpicsValue::Enum(v),
            |v| EpicsValue::String(v.to_string().into()),
            |v| EpicsValue::DoubleArray(vec![f64::from(v); 3].into()),
        ];
        let at = |secs| std::time::SystemTime::UNIX_EPOCH + std::time::Duration::from_secs(secs);
        #[derive(Clone, Copy, Debug, PartialEq)]
        enum Queue {
            Room,
            EventsOff,
            Full,
        }
        for (form, queue, entries, outdated) in FORMS.into_iter().flat_map(|form| {
            [Queue::Room, Queue::EventsOff, Queue::Full]
                .into_iter()
                .flat_map(move |queue| {
                    [(1, false), (1, true), (3, false), (3, true)].map(|(n, o)| (form, queue, n, o))
                })
        }) {
            let case = format!("{:?}, {queue:?}, {entries}, outdated {outdated}", form(0));
            let pv = Arc::new(ProcessVariable::new("P:again", form(0)));
            let other = Arc::new(ProcessVariable::new("P:fill", EpicsValue::Double(0.0)));
            let user = EventUser::new();
            let open = |pv: &Arc<ProcessVariable>, sid, data_type| {
                let opening = MonitorOpening {
                    data_type,
                    mask: ALL.bits(),
                    readable: true,
                    shows_metadata: true,
                };
                pv.open_monitor_on(&user, sid, opening, no_context(), FilterChain::new())
                    .expect("a monitor")
            };
            let mut monitor = open(&pv, 1, form(0).db_field_type());
            let _filler = open(&other, 2, DbFieldType::Double);
            assert_eq!(monitor.try_recv().map(|e| e.mask()), Ok(ALL), "{case}");
            for v in 1..=entries {
                let old = Snapshot::new(form(v), 3, 2, at(7));
                pv.set_snapshot_as(old, EventMask::ALARM).unwrap();
            }
            match queue {
                Queue::Room => {}
                Queue::EventsOff => user.flow_ctrl_on(),
                Queue::Full => {
                    for v in 0..1000 {
                        let _ = other.set_snapshot_as(first(v.into()), EventMask::VALUE);
                    }
                }
            }

            let from = pv.disable_event(monitor.id());
            if outdated {
                pv.outdate();
            }
            pv.enable_event(monitor.id());
            if outdated {
                let now = Snapshot::new(form(8), 0, 0, at(9));
                pv.set_snapshot_as(now, EventMask::VALUE).unwrap();
            }
            user.flow_ctrl_off();

            let events: Vec<_> = std::iter::from_fn(|| monitor.try_recv().ok())
                .filter(|event| event.place() >= Some(from))
                .collect();
            let [event] = &events[..] else {
                panic!("{case}: {} events of now", events.len());
            };
            let told = (event.mask(), event.sevr(), event.time());
            let want = if outdated {
                (EventMask::VALUE, 0, at(9))
            } else {
                (ALL, 2, at(7))
            };
            assert_eq!(told, (want.0, want.1, want.2.into()), "{case}");
            if let Some(value) = event.value().as_value() {
                assert_eq!(*value, form(if outdated { 8 } else { entries }), "{case}");
            }
        }
    }
}

#[cfg(test)]
mod subscription_drop_tests {
    use super::*;

    /// The thread a monitor is actually dropped on is not the thread it was
    /// created on. A blocking CA connection thread and a callback-band worker
    /// are both outside every tokio runtime, and that is where a circuit
    /// teardown releases its `PvSubscription`.
    #[epics_macros_rs::epics_test]
    async fn a_subscription_dropped_on_a_bare_thread_removes_its_row() {
        let pv = Arc::new(ProcessVariable::new("D:baredrop", EpicsValue::Double(0.0)));
        let sub = PvSubscription::subscribe(pv.clone())
            .await
            .expect("first subscriber");
        assert_eq!(pv.subscriber_count(), 1, "the monitor registered");

        let dropper = {
            let pv = pv.clone();
            std::thread::spawn(move || {
                assert!(
                    tokio::runtime::Handle::try_current().is_err(),
                    "the case is only meaningful off a runtime"
                );
                drop(sub);
                // Synchronous, so the row is gone before this thread joins —
                // no polling, no executor to wait for.
                assert!(
                    pv.subscriber_count() == 0,
                    "removal completes inside `drop`"
                );
            })
        };
        dropper.join().expect("the dropping thread must not panic");

        assert!(
            pv.subscriber_count() == 0,
            "a monitor dropped off a runtime must not leave its row behind"
        );
    }

    /// [`PvSubscription::open`]'s first update is the value of now, and the
    /// later ones follow it.
    #[epics_macros_rs::epics_test]
    async fn an_opened_subscription_starts_with_the_value_of_now() {
        for value in [
            |v| EpicsValue::Double(v),
            |v| EpicsValue::DoubleArray(vec![v; 2].into()),
        ] {
            let pv = Arc::new(ProcessVariable::new("D:open", value(1.0)));
            pv.set(value(2.0)).expect("a value of its type");
            let mut updates = PvSubscription::open(pv.clone()).expect("a subscriber");
            let mut told = || updates.try_recv_snapshot().map(|update| update.value).ok();
            assert_eq!([told(), told()], [Some(value(2.0)), None]);
            pv.set(value(3.0)).expect("a value of its type");
            assert_eq!([told(), told()], [Some(value(3.0)), None]);
        }
    }

    /// The other boundary: a drop removes one row, not the PV's whole
    /// subscriber list.
    #[epics_macros_rs::epics_test]
    async fn dropping_one_subscription_leaves_its_sibling_registered() {
        let pv = Arc::new(ProcessVariable::new("D:sibling", EpicsValue::Double(0.0)));
        let first = PvSubscription::subscribe(pv.clone())
            .await
            .expect("first subscriber");
        let second = PvSubscription::subscribe(pv.clone())
            .await
            .expect("second subscriber");
        assert_eq!(pv.subscriber_count(), 2, "both monitors registered");

        drop(first);
        assert_eq!(
            pv.subscriber_count(),
            1,
            "only the dropped monitor's row goes"
        );
        drop(second);
        assert!(pv.subscriber_count() == 0, "and then the other one");
    }
}

#[cfg(test)]
mod subscriber_list_consumer_tests {
    use super::*;
    use crate::server::database::filters::{FilteredMonitorEvent, SubscriptionFilter};
    use std::sync::Mutex as StdMutex;
    use std::sync::atomic::AtomicUsize;

    const DBE_VALUE: u16 = 1;

    fn pv() -> Arc<ProcessVariable> {
        Arc::new(ProcessVariable::new("P", EpicsValue::Double(0.0)))
    }

    /// Drops every event and counts what it saw.
    struct DropAll(Arc<AtomicUsize>);

    impl SubscriptionFilter for DropAll {
        fn name(&self) -> &'static str {
            "drop-all"
        }
        fn apply(&self, _: FilteredMonitorEvent) -> Option<FilteredMonitorEvent> {
            self.0.fetch_add(1, Ordering::Relaxed);
            None
        }
    }

    /// Racing a destroy, an add is refused or published and then removed by
    /// it, whose drop ends the add's stream: destroyed never has a monitor.
    #[test]
    fn an_add_racing_destroy_is_refused_or_ended() {
        for _ in 0..300 {
            let pv = pv();
            let added = std::thread::scope(|s| {
                let adder = s.spawn(|| pv.add_subscriber(1, DbFieldType::Double, DBE_VALUE));
                assert!(pv.destroy());
                adder.join().unwrap()
            });
            assert_eq!(pv.subscriber_count(), 0, "destroyed with a monitor");
            match added {
                Ok(mut reader) => assert!(
                    matches!(reader.try_recv(), Err(TryRecvError::Disconnected)),
                    "a removed monitor's stream did not end"
                ),
                Err(why) => assert_eq!(why, SubscribeRefused::NoRecord),
            }
        }
    }

    /// The chain is in the monitor before it is published: neither the seed
    /// nor a post racing the add reaches the queue unfiltered.
    #[test]
    fn a_post_racing_add_monitor_runs_its_filter() {
        let pv = pv();
        let seen = Arc::new(AtomicUsize::new(0));
        let stop = std::sync::atomic::AtomicBool::new(false);
        std::thread::scope(|s| {
            s.spawn(|| {
                let mut v = 0.0;
                while !stop.load(Ordering::Relaxed) {
                    v += 1.0;
                    pv.set(EpicsValue::Double(v))
                        .expect("a value of the PV's type");
                }
            });
            // Stops the poster on every exit, a failed assertion included.
            struct Stop<'a>(&'a std::sync::atomic::AtomicBool);
            impl Drop for Stop<'_> {
                fn drop(&mut self) {
                    self.0.store(true, Ordering::Relaxed);
                }
            }
            let _stop = Stop(&stop);
            let user = EventUser::new();
            for sid in 0..200 {
                let mut chain = FilterChain::new();
                chain.push(Arc::new(DropAll(seen.clone())));
                let mut reader = pv
                    .add_monitor_on(
                        &user,
                        sid,
                        DbFieldType::Double,
                        DBE_VALUE,
                        no_context(),
                        chain,
                    )
                    .expect("added");
                assert!(
                    matches!(reader.try_recv(), Err(TryRecvError::Empty)),
                    "monitor {sid} got an unfiltered event"
                );
                drop(pv.remove_subscriber(reader.id()));
            }
        });
        assert!(
            seen.load(Ordering::Relaxed) >= 200,
            "the seeds ran the chain"
        );
    }

    /// Parks the first event (the seed) while a `set` runs on another thread.
    struct ParkSeed(
        std::sync::Weak<ProcessVariable>,
        StdMutex<Option<std::thread::JoinHandle<()>>>,
    );

    impl SubscriptionFilter for ParkSeed {
        fn name(&self) -> &'static str {
            "park-seed"
        }
        fn apply(&self, ev: FilteredMonitorEvent) -> Option<FilteredMonitorEvent> {
            let mut setter = self.1.lock().unwrap();
            if setter.is_none() {
                let pv = self.0.upgrade().unwrap();
                let (tx, rx) = std::sync::mpsc::channel();
                *setter = Some(std::thread::spawn(move || {
                    pv.set(EpicsValue::Double(1.0))
                        .expect("a value of the PV's type");
                    // Gone once the seed stopped waiting.
                    let _ = tx.send(());
                }));
                drop(setter);
                let _ = rx.recv_timeout(std::time::Duration::from_millis(300));
            }
            Some(ev)
        }
    }

    /// A set racing EVENT_ADD's seed orders after it: the monitor's last value
    /// is the set's, as C's dbScanLock across create and queue gives
    /// (dbEvent.c:920-926). Without the hold the set's post is queued first
    /// and the consumer ends on the stale seed.
    #[test]
    fn a_set_racing_the_seed_is_delivered_after_it() {
        let pv = pv();
        let park = Arc::new(ParkSeed(Arc::downgrade(&pv), StdMutex::new(None)));
        let mut chain = FilterChain::new();
        chain.push(park.clone());
        let user = EventUser::new();
        let mut reader = pv
            .add_monitor_on(
                &user,
                1,
                DbFieldType::Double,
                DBE_VALUE,
                no_context(),
                chain,
            )
            .expect("added");
        let setter = park.1.lock().unwrap().take().unwrap();
        setter.join().unwrap();
        let mut got = Vec::new();
        while let Ok(ev) = reader.try_recv() {
            got.push(pv.delivered(&ev).value);
        }
        assert_eq!(got.last(), Some(&EpicsValue::Double(1.0)), "{got:?}");
    }

    /// Turns a monitor off and on again in the middle of a post, if the post
    /// lets it.
    struct TurnOther {
        pv: std::sync::Weak<ProcessVariable>,
        other: StdMutex<Option<AttachId>>,
        from: StdMutex<Option<NonZeroU64>>,
    }

    impl SubscriptionFilter for TurnOther {
        fn name(&self) -> &'static str {
            "turn-other"
        }
        fn apply(&self, ev: FilteredMonitorEvent) -> Option<FilteredMonitorEvent> {
            let pv = self.pv.upgrade().unwrap();
            if pv.value.try_write().is_some()
                && let Some(other) = self.other.lock().unwrap().take()
            {
                *self.from.lock().unwrap() = Some(pv.disable_event(other));
                pv.enable_event(other);
            }
            Some(ev)
        }
    }

    /// Enables `other` in the middle of a post and keeps it from its first
    /// value, for which it needs the metadata, until `posted`.
    struct EnableOther {
        pv: std::sync::Weak<ProcessVariable>,
        other: StdMutex<Option<AttachId>>,
        posted: Arc<std::sync::Barrier>,
        enabling: StdMutex<Option<std::thread::JoinHandle<()>>>,
    }

    impl SubscriptionFilter for EnableOther {
        fn name(&self) -> &'static str {
            "enable-other"
        }
        fn apply(&self, ev: FilteredMonitorEvent) -> Option<FilteredMonitorEvent> {
            let pv = self.pv.upgrade().unwrap();
            if let Some(other) = self.other.lock().unwrap().take() {
                let (holding, held) = std::sync::mpsc::channel();
                let (keeper, posted) = (pv.clone(), self.posted.clone());
                std::thread::spawn(move || {
                    let _metadata = keeper.metadata.write();
                    holding.send(()).unwrap();
                    posted.wait();
                });
                held.recv().unwrap();
                let enabled = pv.clone();
                *self.enabling.lock().unwrap() =
                    Some(std::thread::spawn(move || enabled.enable_event(other)));
                let subs = pv.subscribers.load();
                let other = subs.of(0).find(|sub| sub.id() == other).unwrap();
                // No read hold is given while a write hold is waited for.
                while !other.is_active() && pv.value.try_read().is_some() {
                    std::thread::yield_now();
                }
            }
            Some(ev)
        }
    }

    /// A monitor enabled while metadata is posted gets the value once.
    #[test]
    fn a_monitor_enabled_during_a_post_starts_once() {
        let pv = Arc::new(ProcessVariable::new("P", EpicsValue::Double(1.0)));
        let enable = Arc::new(EnableOther {
            pv: Arc::downgrade(&pv),
            other: StdMutex::new(None),
            posted: Arc::new(std::sync::Barrier::new(2)),
            enabling: StdMutex::new(None),
        });
        let monitor = |readable, chain| {
            let opening = MonitorOpening {
                data_type: DbFieldType::Double,
                mask: DBE_VALUE,
                readable,
                shows_metadata: true,
            };
            pv.open_monitor_on(&EventUser::new(), 1, opening, no_context(), chain)
                .expect("a monitor")
        };
        let mut chain = FilterChain::new();
        chain.push(enable.clone());
        let (mut first, mut other) = (monitor(true, chain), monitor(false, FilterChain::new()));
        assert!(first.try_recv().is_ok() && other.try_recv().is_err());

        *enable.other.lock().unwrap() = Some(other.id());
        assert!(pv.post_metadata());
        enable.posted.wait();
        let enabling = enable.enabling.lock().unwrap().take();
        enabling.expect("enabled in the post").join().unwrap();
        assert!(other.try_recv().is_ok(), "no value");
        assert!(other.try_recv().is_err(), "the value twice");
    }

    /// A monitor that is turned off and on keeps the value it gets with that:
    /// no post under way puts an event of an earlier place over it.
    #[test]
    fn a_post_under_way_replaces_nothing_a_monitor_was_enabled_with() {
        use crate::server::recgbl::EventMask;
        type Post = fn(&ProcessVariable, Snapshot);
        let posts: [(&str, Post); 7] = [
            ("set", |pv, now| pv.set(now.value).unwrap()),
            ("set_snapshot", |pv, now| pv.set_snapshot(now).unwrap()),
            ("post_snapshot", |pv, now| {
                pv.post_snapshot(now, EventMask::PROPERTY).unwrap()
            }),
            ("post_property", |pv, now| {
                crate::runtime::task::block_on_sync(pv.post_property(now))
                    .unwrap()
                    .unwrap()
            }),
            ("refresh_property", |pv, now| {
                pv.refresh_property(PvMetadata::default(), now).unwrap()
            }),
            ("post_metadata", |pv, _| assert!(pv.post_metadata())),
            ("post_alarm", |pv, _| pv.post_alarm(2, 3)),
        ];
        const ALL: u16 = DBE_VALUE | 2 | 4 | 8;
        for value in [
            EpicsValue::Double(1.0),
            EpicsValue::String("1".into()),
            EpicsValue::DoubleArray(vec![1.0; 3].into()),
        ] {
            for (name, post) in posts {
                let case = format!("{name}, {value:?}");
                let pv = Arc::new(ProcessVariable::new("P", value.clone()));
                let turn = Arc::new(TurnOther {
                    pv: Arc::downgrade(&pv),
                    other: StdMutex::new(None),
                    from: StdMutex::new(None),
                });
                let monitor = |chain| {
                    let opening = MonitorOpening {
                        data_type: value.db_field_type(),
                        mask: ALL,
                        readable: true,
                        shows_metadata: true,
                    };
                    pv.open_monitor_on(&EventUser::new(), 1, opening, no_context(), chain)
                        .expect("a monitor")
                };
                let mut chain = FilterChain::new();
                chain.push(turn.clone());
                let (mut first, mut other) = (monitor(chain), monitor(FilterChain::new()));
                assert!(
                    first.try_recv().is_ok() && other.try_recv().is_ok(),
                    "{case}"
                );

                *turn.other.lock().unwrap() = Some(other.id());
                post(
                    &pv,
                    Snapshot::new(value.clone(), 0, 0, std::time::SystemTime::now()),
                );
                let from = turn.from.lock().unwrap().take();
                let told: Vec<_> = std::iter::from_fn(|| other.try_recv().ok())
                    .filter(|event| event.place() >= from)
                    .collect();
                assert!(!told.is_empty(), "{case}: no value of now");
            }
        }
    }

    /// CANCEL: the removed monitor keeps its consumer's stream open until the
    /// caller drops what `remove_subscriber` returned.
    #[test]
    fn a_removed_monitor_ends_its_stream_when_dropped() {
        let pv = pv();
        let mut reader = pv
            .add_subscriber(1, DbFieldType::Double, DBE_VALUE)
            .expect("added");
        let gone = pv.remove_subscriber(reader.id());
        assert_eq!(gone.len(), 1);
        assert_eq!(pv.subscriber_count(), 0);
        assert!(matches!(reader.try_recv(), Err(TryRecvError::Empty)));
        drop(gone);
        assert!(matches!(reader.try_recv(), Err(TryRecvError::Disconnected)));
    }

    /// At the cap an add is refused and publishes nothing; a dropped reader
    /// frees its place.
    #[test]
    fn an_add_at_the_cap_is_refused_until_a_row_closes() {
        // 8 is the floor `max_subscribers_per_pv` applies.
        if own_process::rerun_with_env(&[("EPICS_CAS_MAX_SUBSCRIBERS_PER_PV", "8")]) {
            return;
        }
        let pv = pv();
        let mut held: Vec<_> = (0..8)
            .map(|sid| pv.add_subscriber(sid, DbFieldType::Double, DBE_VALUE))
            .collect();
        assert!(held.iter().all(Result::is_ok));
        assert_eq!(
            pv.add_subscriber(8, DbFieldType::Double, DBE_VALUE).err(),
            Some(SubscribeRefused::CapReached)
        );
        assert_eq!(pv.subscriber_count(), 8, "a refused add published");
        drop(held.pop());
        held.push(pv.add_subscriber(9, DbFieldType::Double, DBE_VALUE));
        assert!(held[7].is_ok());
        assert_eq!(pv.subscriber_count(), 8);
    }

    /// A reader dropped with no CANCEL unlinks its row as it drops: the map a
    /// post walks holds no row whose reader is gone, with no add between.
    #[test]
    fn a_dropped_reader_leaves_the_walked_map_at_once() {
        let pv = pv();
        let kept = pv
            .add_subscriber(1, DbFieldType::Double, DBE_VALUE)
            .expect("added");
        let dropped = pv
            .add_subscriber(2, DbFieldType::Double, DBE_VALUE)
            .expect("added");
        let id = dropped.id();
        drop(dropped);
        assert_eq!(pv.subscriber_count(), 1, "a gone reader's row is walked");
        assert!(pv.subscribers.load().of(0).all(|s| s.id() == kept.id()));
        assert!(pv.remove_subscriber(id).is_empty());
        drop(pv);
        drop(kept);
    }
}
