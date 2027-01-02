//! Per-PV channel state machine.
//!
//! A [`Channel`] is the long-lived handle through which ops (GET / PUT /
//! MONITOR / RPC) reach a server. Internally:
//!
//! ```text
//!   Idle
//!     │  ensure_active()
//!     ▼
//!   Searching ────► Connecting ────► Active
//!     ▲                                 │
//!     │  ServerConn closed              │
//!     └─────────────────────────────────┘
//! ```
//!
//! Multiple ops can ride on the same channel concurrently: each gets a
//! fresh `ioid` and registers with the underlying [`ServerConn`] router.
//! Reconnect is **automatic** and transparent to monitor consumers — see
//! [`crate::client_native::ops_v2::op_monitor_handle`] for the loop that
//! re-issues INIT/START on each new server conn.

// (1 search-timeout test gated out on the exec backend below; §4.2 UDP search,
// stage 3.)

// RTEMS-EXEC-MODEL-ALLOW(3): checked - these run and pass in the exec-backend
// suite.
use epics_base_rs::runtime::task::{
    Instant, Reactor, deadline_after, deadline_from_now, timeout_at,
};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Weak};

use parking_lot::RwLock;
use tokio::sync::{Mutex, Notify};

use crate::auth::{ClientTls, TlsClientConfig};
use crate::error::{PvaError, PvaResult};

use super::beacon_throttle::BeaconTracker;
use super::login::{CertificateRequired, Login};
use super::monitor_queue::{DeliveryFence, FencePoint};
use super::ops_v2::PutClaim;
use super::owed::{Holder, Owed};
use super::put_line::PutLine;
use super::search_engine::{
    Entry, RING_HOLDOFF, SearchEngine, SearchHit, SearchReason, SearchWaiter,
};
use super::server_conn::{ChanStat, ConnConfig, CreateReply, CreatedSid, Line, OpEnd, ServerConn};
use super::transport::dial_with;
use super::turns::Number;

// pvxs seeds each ID namespace from a distinct non-zero base (commit
// 3b641bed) so a misused id fails loudly instead of aliasing a live one.
// CID base = pvxs `clientimpl.h:263` `nextCID=0x12345678` (pvxs reuses the
// CID as the channel's searchID, `clientimpl.h:181`).
static NEXT_CID: AtomicU32 = AtomicU32::new(0x1234_5678);

#[derive(Clone)]
pub enum ChannelState {
    Idle,
    Searching,
    Connecting,
    Active {
        server: Arc<ServerConn>,
        sid: u32,
        /// GUID of the SEARCH_RESPONSE that resolved the address; `None` for
        /// a forced server. A beacon naming another one ends nothing: a
        /// replaced server is noticed by its circuit ending.
        expected_guid: Option<[u8; 12]>,
    },
    Closed,
}

/// A resolution candidate: a server address plus the GUID that resolved
/// it, when known. Search hits carry `Some(guid)` from the resolving
/// `SEARCH_RESPONSE`; direct-connect resolvers carry `None` (no search,
/// hence no reply GUID — matching pvxs forced-server, which also has no
/// channel GUID).
#[derive(Debug, Clone, Copy)]
struct Candidate {
    addr: std::net::SocketAddr,
    guid: Option<[u8; 12]>,
    /// Its reply was for `tls`.
    answered_tls: bool,
}

impl From<&SearchHit> for Candidate {
    fn from(hit: &SearchHit) -> Self {
        Self {
            addr: hit.server,
            guid: Some(hit.guid),
            answered_tls: hit.proto == "tls",
        }
    }
}

pub struct Channel {
    pub pv_name: String,
    pub cid: u32,
    /// The executor a channel's own tasks are spawned through. A `Channel`
    /// is built inside the client's async context and every task it owns
    /// (monitor loops, operation drivers, the connection handshake) belongs
    /// to that same reactor, so the capability rides with the channel rather
    /// than being re-derived from whatever thread happens to call a method.
    reactor: Reactor,
    state: RwLock<ChannelState>,
    /// Serializes state transitions so concurrent ops don't open multiple
    /// connections.
    transition_lock: Arc<Mutex<()>>,
    /// Cancelled as the channel closes, or its client does: a task of the
    /// channel's, which holds it only weakly, learns of the close here.
    closed: tokio_util::sync::CancellationToken,
    /// Pulsed whenever the state changes, and as a `Coming` drops. Monitor
    /// loops await this to learn of disconnect / reconnect.
    pub state_changed: Notify,
    login: Arc<Login>,
    /// The circuit bound threaded through `ConnectionPool::get_or_connect`
    /// into each `ServerConn`: pvxs `effective.tcpTimeout`
    /// (clientconn.cpp:71-72).
    tcp_timeout: std::time::Duration,
    /// Shared connection pool (so multiple channels to the same server
    /// share a single TCP virtual circuit).
    pool: Arc<ConnectionPool>,
    resolver: Resolver,
    /// Alternative server addresses cached from the most recent search
    /// (excluding the one currently being tried). Multi-server failover:
    /// if `ensure_active` fails to connect or `CREATE_CHANNEL`s to the
    /// first server, it pops the next alternative before falling back to
    /// a fresh UDP search.
    alternatives: parking_lot::Mutex<Vec<Candidate>>,
    /// What an op meets until the channel tries again, set per failure class
    /// (see `reconnect_holdoff`).
    hold: parking_lot::Mutex<Option<Hold>>,
    /// What the bindings of the channel's SIDs share.
    link: Arc<Link>,
    /// The SID the channel holds (`activate`), released
    /// (`ServerConn::release_channel`) on the way out of Active. Changed only
    /// under the state lock.
    last_close_registration: parking_lot::Mutex<Option<Bound>>,
    /// The [`Coming`]s there are.
    coming: std::sync::atomic::AtomicUsize,
    /// Latched when a `find()` of this channel first returns. Only the first
    /// search is `SearchReason::Initial` (immediate broadcast); every later
    /// one, after a disconnect or a failed attempt, is
    /// `SearchReason::Reconnect` and waits for the next ring tick, as pvxs
    /// `Channel::disconnect` puts the channel back in the current bucket.
    searched_before: std::sync::atomic::AtomicBool,
    /// The channel's search, pvxs's `searchBuckets` entry
    /// (`client.cpp:209-214`). It outlives the op that started it, so an op
    /// that gives up leaves the search and its backoff to the next op; only
    /// its answer, the channel binding, closing or dropping it ends it.
    search: parking_lot::Mutex<Search>,
    /// Pulsed when `search` is answered.
    search_changed: Notify,
    /// Warm-GET fast path: the ops of successfully completed GETs, one per
    /// INIT pvRequest, so a later GET on the same channel with the same
    /// request can skip INIT and reuse the server-side binding. Lazily
    /// invalidated when `ensure_active` returns a different (server, sid) —
    /// no need to hook the state transition path. See `op_get_inner`.
    pub(crate) cached_get: parking_lot::Mutex<WarmGets>,
    pub(super) put_line: Arc<PutLine>,
    /// This channel's report counters (pvxs `Channel::statTx` / `statRx`,
    /// clientimpl.h:213): every request sent and reply received for it,
    /// across every circuit it has been on.
    stats: Arc<ChanStat>,
}

/// Server-side state cached after a successful GET against a channel. Lets
/// later GETs with the same pvRequest skip INIT — saves one round-trip per
/// call (~50µs localhost).
pub(crate) struct CachedGet {
    pub(crate) server: std::sync::Weak<ServerConn>,
    pub(crate) sid: u32,
    pub(crate) ioid: u32,
    pub(crate) intro: Arc<crate::pvdata::FieldDesc>,
    pub(crate) sent: Sent,
    /// The INIT pvRequest the op was opened with, as encoded on the wire:
    /// only a GET sending the same bytes may re-exec it.
    pub(crate) request: Box<[u8]>,
}

/// What a kept op has sent, which tells how to read a later reply that
/// leaves fields out.
pub(crate) enum Sent {
    /// The value, after a first reply that marked the whole structure: a
    /// field left out later is unchanged, as in pvDatabase's
    /// `ChannelGetLocal::get`.
    Whole(crate::pvdata::PvField),
    /// The marks of its replies: a field left out later may be unchanged or
    /// no longer set, and only a fresh op's reply tells.
    Marks(crate::proto::BitSet),
}

/// A channel's kept GET ops, at most [`WarmGets::BOUND`], least recently
/// kept first. A GET takes its request's op out for as long as it runs, so a
/// concurrent GET with the same request finds none and runs cold; whichever
/// of the two is kept last stays, and the other is dropped.
#[derive(Default)]
pub(crate) struct WarmGets(Vec<CachedGet>);

impl WarmGets {
    /// Each kept op holds a server op and a router slot, so the bound caps
    /// what one channel pins upstream however many requests its callers
    /// send. Past it a request runs cold, as every GET did before the cache.
    const BOUND: usize = 4;

    /// The op opened with `request`, out of the cache.
    pub(crate) fn take(&mut self, request: &[u8]) -> Option<CachedGet> {
        let at = self.0.iter().position(|c| *c.request == *request)?;
        Some(self.0.remove(at))
    }

    /// Keep `op` as the most recently used. Dropped, which ends them: an op
    /// kept for the same request, and past the bound the least recently
    /// kept, which is where an op of a lost binding ends up.
    pub(crate) fn keep(&mut self, op: CachedGet) {
        self.0.retain(|c| *c.request != *op.request);
        if self.0.len() == Self::BOUND {
            self.0.remove(0);
        }
        self.0.push(op);
    }
}

/// A cached op that is not put back is abandoned however it left the
/// cache, so it ends here, as pvxs `_cancel` ends an op
/// (`clientget.cpp:198-209`).
impl Drop for CachedGet {
    fn drop(&mut self) {
        if let Some(server) = self.server.upgrade() {
            server.cancel_op(self.ioid);
        }
    }
}

/// A channel nobody holds ends its binding, as pvxs `~Channel` runs
/// `disconnect` (`client.cpp:115-118`). This runs before any field drops,
/// so the circuit is still reachable, and the cached op found unbound
/// sends no DESTROY_REQUEST of its own.
impl Drop for Channel {
    fn drop(&mut self) {
        self.close();
    }
}

/// The channel's side of one SID it binds, which the circuit's close
/// registration of the SID holds: whoever ends the SID ends it through here,
/// and an end or release names the binding it ends, so none reaches a SID
/// bound since.
#[derive(Default)]
pub(crate) struct Binding {
    /// Set when the SID ends on its circuit — a server-initiated
    /// `CMD_DESTROY_CHANNEL`, the channel's own release or the circuit's
    /// loss — before any op of the SID is woken, so the next `ensure_active`
    /// falls through to a fresh search though the state still says `Active`.
    /// Without it monitor streams silently hang after a server-side
    /// SharedPV close (pvxs e668038).
    destroyed: AtomicBool,
    /// When the SID ended: for a lost circuit, the loss.
    ended_at: std::sync::OnceLock<std::time::Instant>,
    /// Pulsed as the SID ends, after `destroyed`.
    ended: Notify,
    /// A link put that asked again here has not had its readback in time
    /// ([`PutOp::again`]).
    ///
    /// [`PutOp::again`]: super::ops_v2::PutOp::again
    pub(super) readback_owed: AtomicBool,
    /// What the channel's bindings share; none for a bare registration.
    link: Option<Arc<dyn SidEnd>>,
    cid: u32,
}

/// Told of a SID's end by its [`Binding`]. A circuit holds the bindings, so
/// they name no type of the channel: see [`ChannelRef`].
trait SidEnd: Send + Sync {
    fn created(&self, binding: &Arc<Binding>, sid: u32, line: &Arc<Line>);
    /// The channel did not take the SID.
    fn unbound(&self, binding: &Binding);
    fn ended(&self, binding: &Binding, after: FencePoint);
}

/// The channel, as what it owns points back at it. Erased: a type that names
/// its owner makes rustc prove `Channel: Send` round the loop, up to its
/// recursion limit.
struct ChannelRef(std::sync::Weak<dyn std::any::Any + Send + Sync>);

impl ChannelRef {
    fn new(ch: &Arc<Channel>) -> Self {
        let ch = Arc::downgrade(ch);
        Self(ch)
    }

    fn upgrade(&self) -> Option<Arc<Channel>> {
        self.0.upgrade()?.downcast().ok()
    }
}

impl Default for ChannelRef {
    fn default() -> Self {
        Self(std::sync::Weak::<Channel>::new())
    }
}

/// What a channel's bindings share.
#[derive(Default)]
struct Link {
    /// Pulsed at each end of the bound SID, after `destroyed`, even when no
    /// state transition occurs.
    ended: Notify,
    connectors: parking_lot::Mutex<Connectors>,
    /// Taken inside the channel's `search`, and ahead of a [`Line`]. The end
    /// of a circuit takes it, so no [`ServerConn`] is dropped inside it.
    owed: parking_lot::Mutex<Owed>,
}

/// A link's put as one its channel owes its server: where it stands among
/// all and with which channel's, and its last op. It does not hold the channel.
pub(crate) struct OwedPut(
    parking_lot::Mutex<(Number, With)>,
    parking_lot::Mutex<Option<OpAt>>,
    /// [`Self::asked`] of a test's op, which is on no circuit.
    #[cfg(test)]
    parking_lot::Mutex<Option<Instant>>,
);

/// An op's circuit and ioid.
pub(crate) type OpAt = (Weak<ServerConn>, u32);

enum With {
    None,
    Link(Arc<Link>),
    /// The put is over, and enters no more.
    Over,
}

impl With {
    fn is(&self, link: &Arc<Link>) -> bool {
        matches!(self, With::Link(with) if Arc::ptr_eq(with, link))
    }
}

impl OwedPut {
    /// Of a put to go out as one written at `order`
    /// ([`super::turns::next_order`]).
    pub(crate) fn new(order: u64) -> Self {
        let stands = (Number::of(order), With::None);
        Self(
            parking_lot::Mutex::new(stands),
            Default::default(),
            #[cfg(test)]
            Default::default(),
        )
    }

    /// Each of its requests waits its turn for `bound` at most.
    pub(crate) fn enter(&self, ch: &Channel, bound: std::time::Duration) {
        let put = &mut *self.0.lock();
        if !put.1.is(&ch.link) {
            Self::owed_by(put, ch, |owed, number| owed.enter(number, bound));
        }
    }

    /// `enters` it with the puts of `ch`, and no other channel's.
    fn owed_by(
        (number, with): &mut (Number, With),
        ch: &Channel,
        enters: impl FnOnce(&mut Owed, Number),
    ) {
        if matches!(with, With::Over) {
            return;
        }
        enters(&mut ch.link.owed.lock(), *number);
        if !with.is(&ch.link) {
            let was = std::mem::replace(with, With::Link(Arc::clone(&ch.link)));
            Self::left(*number, was);
        }
    }

    fn left(number: Number, was: With) {
        if let With::Link(link) = was {
            link.owed.lock().leave(number);
        }
    }

    /// Its op on `ch`, which is at `at`.
    pub(crate) fn claim(
        &self,
        ch: Arc<Channel>,
        at: (Arc<ServerConn>, u32),
        bound: std::time::Duration,
    ) -> PutClaim {
        // Held to the claim: a place renumbered in between would stay open.
        let put = &mut *self.0.lock();
        Self::owed_by(put, &ch, |owed, number| {
            owed.claim(number, bound, (at.0.line(), at.1));
        });
        self.goes_by(|| {
            let claimed = PutClaim::new(ch, at, Some((bound, put.0)));
            (claimed.at(), claimed)
        })
    }

    /// It goes on by the op `begins` gives, which may take the place of the
    /// one before over: who asks for that place sees no moment in between.
    pub(super) fn goes_by<T>(&self, begins: impl FnOnce() -> (OpAt, T)) -> T {
        let mut op = self.1.lock();
        let (at, begun) = begins();
        *op = Some(at);
        begun
    }

    /// Whether its next request has its place ahead of that of the op at `at`:
    /// `gone` is told once it has not.
    pub(super) fn is_ahead(&self, (server, ioid): (&ServerConn, u32), gone: &Arc<Notify>) -> bool {
        self.on(server, |number, first| {
            (server.line()).is_behind(ioid, number, first, gone)
        })
    }

    /// Its next request goes behind that of the op `first` on `server`.
    pub(super) fn goes_behind(&self, server: &ServerConn, first: u32) {
        self.on(server, |_, second| {
            if let Some(second) = second {
                server.line().keep_behind(first, second);
            }
        });
    }

    /// `asks` by its number and its op on `server`, which stay meanwhile.
    fn on<T>(&self, server: &ServerConn, asks: impl FnOnce(Number, Option<u32>) -> T) -> T {
        let number = self.0.lock().0;
        let op = self.1.lock();
        let on = (op.as_ref()).filter(|(on, _)| std::ptr::eq(on.as_ptr(), server));
        asks(number, on.map(|(_, ioid)| *ioid))
    }

    /// Ends its op at the server now, though its owner still waits on it.
    pub(crate) fn cancel(&self) {
        let op = self.1.lock().take();
        if let Some((server, ioid)) = op.and_then(|(on, ioid)| Some((on.upgrade()?, ioid))) {
            server.end_in_turn(ioid, OpEnd::Cancel);
        }
    }

    /// [`ServerConn::asked`] of its op.
    pub(crate) fn asked(&self) -> Option<Instant> {
        #[cfg(test)]
        if let Some(asked) = *self.2.lock() {
            return Some(asked);
        }
        let (on, ioid) = self.1.lock().clone()?;
        on.upgrade()?.asked(ioid)
    }

    /// Until when a request sent at `asked`, an INIT or a readback, holds what
    /// stands behind it on its channel: the other put or, with none, a newer
    /// write. It is the request's own time, as those that wait for its answer
    /// are replaced by newer ones.
    pub(crate) fn held_until(asked: Instant, timeout: std::time::Duration) -> Instant {
        deadline_after(asked, timeout)
    }

    /// [`Self::held_until`] for its op, while that is to come. With no request
    /// out there is none to count from yet: until one looks again.
    pub(crate) fn holds(&self, timeout: std::time::Duration) -> Option<Instant> {
        let Some(asked) = self.asked() else {
            return Some(deadline_from_now(timeout));
        };
        let until = Self::held_until(asked, timeout);
        (Instant::now() < until).then_some(until)
    }

    #[cfg(test)]
    pub(crate) fn asks(&self, asked: Option<Instant>) {
        *self.2.lock() = asked;
    }

    /// An op that has claimed its place keeps it.
    pub(crate) fn renumber(&self, order: u64) {
        let (number, with) = &mut *self.0.lock();
        if number.order() == order {
            return;
        }
        let was = std::mem::replace(number, Number::of(order));
        if let With::Link(link) = with {
            link.owed.lock().renumber(was, *number);
        }
    }

    /// It replaces `was`, which is over.
    pub(crate) fn replace(&self, was: &Self) {
        let (from, was) = &mut *was.0.lock();
        let (to, with) = &mut *self.0.lock();
        *with = std::mem::replace(was, With::Over);
        if let With::Link(link) = with {
            link.owed.lock().replace(*from, *to);
        }
    }

    pub(crate) fn end(&self) {
        let (number, with) = &mut *self.0.lock();
        Self::left(*number, std::mem::replace(with, With::Over));
    }

    pub(crate) fn order(&self) -> u64 {
        self.0.lock().0.order()
    }
}

/// A tenth of the default time a request waits its turn: how long a channel's
/// second put waits for the channels of older puts, as no one knows whether the
/// server will ever create them. One created later gets its put behind it.
const CREATE_LATE: std::time::Duration = std::time::Duration::from_millis(500);

/// An answer to the channel's search, or its attempt with a server, over when
/// it drops.
struct Attempting(Arc<Link>, Holder);

impl Attempting {
    /// By an answer of the server whose circuit keeps its order on `line`.
    fn found(link: &Arc<Link>, line: &Arc<Line>) -> Self {
        Self(Arc::clone(link), link.owed.lock().found(line))
    }

    /// With that server. Whoever tries holds the transition lock.
    fn on(link: &Arc<Link>, line: &Arc<Line>) -> Self {
        Self(Arc::clone(link), link.owed.lock().attempt(line))
    }

    /// Sends `frame`, the CREATE_CHANNEL, in the oldest put's place: after how
    /// long the reply is late, and until when it waits there if it has to.
    fn create(
        &self,
        server: &ServerConn,
        frame: Vec<u8>,
    ) -> PvaResult<(std::time::Duration, Option<Instant>)> {
        let mut owed = self.0.owed.lock();
        let Some((number, bound)) = owed.create(server.line(), self.1) else {
            return server.send_sync(frame).map(|()| (CREATE_LATE, None));
        };
        let due = deadline_from_now(bound);
        let waits = server.create_in_turn(number, frame, due)?;
        Ok((bound / 10, waits.then_some(due)))
    }

    /// See [`Owed::late`].
    fn late(&self) -> Option<Number> {
        self.0.owed.lock().late(self.1)
    }
}

impl Drop for Attempting {
    fn drop(&mut self) {
        self.0.owed.lock().lapse(self.1);
    }
}

/// The SID a channel holds on a circuit, and its binding.
struct Bound {
    sid: u32,
    server: Arc<ServerConn>,
    binding: Arc<Binding>,
}

/// The channel's `connect()` registrations, pvxs `Channel::connectors`
/// (`clientimpl.h:206`).
#[derive(Default)]
struct Connectors {
    /// The binding the connectors were last told is up: set as the channel
    /// enters `Active` on it, cleared as it ends, whether or not any is
    /// registered. pvxs reads `state==Active` on the worker that runs both
    /// edges.
    bound: Option<std::sync::Weak<Binding>>,
    list: Vec<Arc<Connector>>,
    /// Set by the first registration, so an end can resolve the channel again.
    channel: ChannelRef,
    /// [`reconnect_forced`] while it runs, with its number: an aborted one
    /// may still finish an attempt after another has replaced it.
    resolving: Option<(u64, epics_base_rs::runtime::task::TaskHandle<()>)>,
    spawned: u64,
}

impl Binding {
    fn of(ch: &Channel) -> Arc<Self> {
        Arc::new(Self {
            link: Some(Arc::<Link>::clone(&ch.link)),
            cid: ch.cid,
            ..Self::default()
        })
    }

    pub(crate) fn cid(&self) -> u32 {
        self.cid
    }

    pub(crate) fn is_destroyed(&self) -> bool {
        self.destroyed.load(Ordering::Relaxed)
    }

    #[cfg(test)]
    pub(crate) fn ended(&self) -> &Notify {
        &self.ended
    }

    /// The reply that gives the channel this SID is read. Called before
    /// anything waiting for it wakes, so what the channel owes has its places
    /// in the order the replies came in.
    pub(super) fn created(self: &Arc<Self>, sid: u32, line: &Arc<Line>) {
        if let Some(link) = &self.link {
            link.created(self, sid, line);
        }
    }

    pub(crate) fn unbound(&self) {
        if let Some(link) = &self.link {
            link.unbound(self);
        }
    }

    /// Ends the SID: marks it destroyed and runs `teardown`, then, if the
    /// channel is still bound to it, tells each connector, resolves a channel
    /// connectors hold again and wakes the SID's waiters. Whoever took the
    /// SID's close registration calls it. The connectors' edge runs once
    /// `fence`, its circuit's, has handed on what was routed before the end,
    /// as pvxs tells a channel's connectors after its ops, in wire order.
    pub(crate) fn end<R>(&self, fence: &Arc<DeliveryFence>, teardown: impl FnOnce() -> R) -> R {
        let _ = self.ended_at.set(std::time::Instant::now());
        self.destroyed.store(true, Ordering::Relaxed);
        let r = teardown();
        if let Some(link) = &self.link {
            link.ended(self, fence.point());
        }
        self.ended.notify_waiters();
        r
    }
}

impl SidEnd for Link {
    fn created(&self, binding: &Arc<Binding>, sid: u32, line: &Arc<Line>) {
        self.owed.lock().created(line, sid, binding);
    }

    fn unbound(&self, binding: &Binding) {
        self.owed.lock().ended(binding);
    }

    /// `binding` ended: a late end of a SID the channel has since replaced
    /// tells no one, and one the channel had not entered yet only puts it back
    /// in its search.
    fn ended(&self, binding: &Binding, after: FencePoint) {
        self.unbound(binding);
        {
            let mut c = self.connectors.lock();
            let entered = c.bound.take();
            if entered
                .as_ref()
                .is_some_and(|b| !std::ptr::eq(b.as_ptr(), binding))
            {
                c.bound = entered;
                return;
            }
            if !c.list.is_empty()
                && let Some(ch) = c.channel.upgrade()
            {
                if entered.is_some() {
                    for k in &c.list {
                        if k.edge(false, after.clone()) {
                            ch.deliver(k);
                        }
                    }
                }
                c.resolve(&ch);
            }
        }
        self.ended.notify_waiters();
    }
}

impl Link {
    /// The channel enters `Active` on `binding`, under its state lock so no
    /// resolver sees it active before its connectors are told. False if the
    /// SID ended since the bind: that end found it unbound and told no one,
    /// and an end after this tells the connectors itself.
    fn entered(&self, ch: &Channel, binding: &Arc<Binding>) -> bool {
        let mut c = self.connectors.lock();
        if binding.is_destroyed() {
            return false;
        }
        c.bound = Some(Arc::downgrade(binding));
        for k in &c.list {
            if k.edge(true, FencePoint::default()) {
                ch.deliver(k);
            }
        }
        true
    }

    /// The channel closed: its connectors are told it is down now, whether or
    /// not its SID's end has run yet. That end then finds it unbound and tells
    /// no one, so each connector gets the edge once.
    fn closed(&self, ch: &Channel) {
        let mut c = self.connectors.lock();
        if c.bound.take().is_none() {
            return;
        }
        for k in &c.list {
            if k.edge(false, FencePoint::default()) {
                ch.deliver(k);
            }
        }
    }

    /// Whether resolver `id` goes on after an attempt.
    fn keep_resolving(&self, id: u64, closed: bool) -> bool {
        let mut c = self.connectors.lock();
        if !matches!(c.resolving, Some((n, _)) if n == id) {
            return false;
        }
        if closed || c.bound.is_some() || c.list.is_empty() {
            c.resolving = None;
            return false;
        }
        true
    }
}

impl Connectors {
    /// Resolves an unbound channel its connectors hold, as pvxs keeps a built
    /// channel in its search ring, or its forced server's reconnect timer,
    /// until it connects (`client.cpp:206-224`): a searched channel waits in
    /// the ring with no task, its answer moving it on. Its locks are leaves,
    /// so a SID's end can call it under the channel's state lock.
    fn resolve(&mut self, ch: &Arc<Channel>) {
        if self.list.is_empty() {
            return;
        }
        match &ch.resolver {
            Resolver::Search(engine) => {
                ch.ensure_search(engine, ch.ring_entry(), false);
            }
            Resolver::Direct(_) if self.resolving.is_none() => {
                self.spawned += 1;
                let id = self.spawned;
                self.resolving =
                    Some((id, ch.reactor().spawn(reconnect_forced(Arc::clone(ch), id))));
            }
            Resolver::Direct(_) => {}
        }
    }
}

/// Reconnects a forced-server channel its connectors hold until it binds. It
/// ends once the channel binds or closes, or its last connector goes; the end
/// of the next SID starts it again.
async fn reconnect_forced(ch: Arc<Channel>, id: u64) {
    loop {
        let failed = ch.ensure_active().await.is_err();
        if !ch.link.keep_resolving(id, failed && ch.is_closed()) {
            return;
        }
        // An op ends at a refused login; a connector outlasts it.
        tokio::select! {
            biased;
            () = ch.until_closed() => {}
            () = ch.hold_ends() => {}
        }
    }
}

/// Callback type for `ConnectBuilder::on_connect` / `on_disconnect`.
pub(crate) type ConnectCb = Box<dyn Fn() + Send + Sync + 'static>;

/// A `connect()` registration, pvxs `ConnectImpl` (`clientimpl.h:160-178`):
/// its callbacks run on the client's callback thread, one edge at a time in
/// the order the channel made them.
pub(crate) struct Connector {
    on_connect: Option<ConnectCb>,
    on_disconnect: Option<ConnectCb>,
    /// The edges recorded under the channel's connector lock, shifted left of
    /// the state the last one left (pvxs `_connected`).
    edges: AtomicU64,
    /// The edges its runs have delivered; only its runs touch it.
    delivered: AtomicU64,
    /// Its runs deliver nothing more.
    stopped: AtomicBool,
    /// The fence points its recorded edges trail, until each is reached.
    trails: parking_lot::Mutex<Vec<FencePoint>>,
}

impl Connector {
    pub(crate) fn new(on_connect: Option<ConnectCb>, on_disconnect: Option<ConnectCb>) -> Self {
        Self {
            on_connect,
            on_disconnect,
            edges: AtomicU64::new(0),
            delivered: AtomicU64::new(0),
            stopped: AtomicBool::new(false),
            trails: parking_lot::Mutex::default(),
        }
    }

    /// Records the initial edge, pvxs's callback for the state the channel is
    /// in when the connector is added (`client.cpp:274-282`).
    fn first(&self, up: bool) {
        self.edges.store(2 | u64::from(up), Ordering::Release);
    }

    /// Records the edge to `up`, delivered once `after` is reached: false if
    /// the last one left it there.
    fn edge(&self, up: bool, after: FencePoint) -> bool {
        let e = self.edges.load(Ordering::Relaxed);
        if (e & 1 == 1) == up {
            return false;
        }
        if !after.is_reached() {
            self.trails.lock().push(after);
        }
        self.edges
            .store((((e >> 1) + 1) << 1) | u64::from(up), Ordering::Release);
        true
    }

    pub(crate) fn stop(&self) {
        self.stopped.store(true, Ordering::Release);
    }
}

impl Connector {
    /// The first point its recorded edges trail that is not reached yet;
    /// those reached are let go, and with them their circuit's fence.
    fn trailing(&self) -> Option<FencePoint> {
        let mut trails = self.trails.lock();
        trails.retain(|p| !p.is_reached());
        trails.first().cloned()
    }

    /// Once every point its recorded edges trail is reached.
    async fn trailed(&self) {
        while let Some(pending) = self.trailing() {
            pending.reached().await;
        }
    }

    fn run(&self, returned: impl Fn()) {
        let e = self.edges.load(Ordering::Acquire);
        // The delivery of the edge that trails it runs it.
        if self.trailing().is_some() {
            return;
        }
        let (recorded, last_up) = (e >> 1, e & 1 == 1);
        let mut done = self.delivered.load(Ordering::Relaxed);
        while done < recorded && !self.stopped.load(Ordering::Acquire) {
            done += 1;
            self.delivered.store(done, Ordering::Relaxed);
            // Each later edge flipped the state once.
            let cb = if last_up ^ ((recorded - done) & 1 == 1) {
                &self.on_connect
            } else {
                &self.on_disconnect
            };
            if let Some(cb) = cb {
                cb();
                returned();
            }
        }
    }
}

/// What a channel's search holds.
#[derive(Default)]
enum Search {
    #[default]
    None,
    /// In the ring; dropping the ticket ends the search. With no op waiting
    /// on it in [`Channel::searched`], its answer starts the act task.
    Pending {
        /// A [`SearchTicket`], erased: it names the channel, so proving
        /// `Channel: Send` through it passes rustc's recursion limit.
        ticket: Arc<dyn SearchWaiter>,
        op_waits: bool,
    },
    /// Answered, for whoever holds the transition lock to act on.
    Found(SearchHit, Coming),
    /// The channel closed: no search starts again. Kept here, not read from
    /// the state, so a search can start under the state lock.
    Closed,
}

/// A server answered the channel's search ([`Channel::is_found`]): it goes
/// with the answer, and is dropped as the attempt the answer led to has ended.
struct Coming {
    ch: ChannelRef,
    _attempting: Attempting,
}

impl Coming {
    /// The circuit to the server keeps its order on `line`.
    fn of(ch: &Arc<Channel>, line: &Arc<Line>) -> Self {
        ch.coming.fetch_add(1, Ordering::Release);
        Self {
            ch: ChannelRef::new(ch),
            _attempting: Attempting::found(&ch.link, line),
        }
    }
}

impl Drop for Coming {
    fn drop(&mut self) {
        if let Some(ch) = self.ch.upgrade() {
            ch.coming.fetch_sub(1, Ordering::Release);
            ch.state_changed.notify_waiters();
        }
    }
}

/// The channel's search in the ring. The engine holds it weakly and hands
/// it the answer; the channel's `search` owns it, and holds the channel only
/// weakly, so an unanswered search keeps no unused channel alive.
struct SearchTicket(std::sync::Weak<Channel>);

impl SearchWaiter for SearchTicket {
    fn found(&self, hit: SearchHit) {
        if let Some(ch) = self.0.upgrade() {
            ch.found(self, hit);
        }
    }
}

/// An op waiting on the channel's search in [`Channel::searched`]: dropped
/// with the answer still there, it leaves it to the act task.
struct OpWaits<'a>(&'a Arc<Channel>);

impl Drop for OpWaits<'_> {
    fn drop(&mut self) {
        let left = match &mut *self.0.search.lock() {
            Search::Pending { op_waits, .. } => {
                *op_waits = false;
                false
            }
            Search::Found(..) => true,
            Search::None | Search::Closed => false,
        };
        if left {
            self.0.spawn_act();
        }
    }
}

/// The transition lock, held to move the channel on: by an op's `resolve`,
/// the pass it hands an attempt to, or the act task. A channel its
/// connectors hold that is left unbound goes back in the ring, which a
/// failed or abandoned attempt left it out of. It holds the channel weakly,
/// so a pass waiting on the wire keeps no unused channel alive.
struct Resolving {
    ch: std::sync::Weak<Channel>,
    _lock: tokio::sync::OwnedMutexGuard<()>,
}

impl Drop for Resolving {
    fn drop(&mut self) {
        if let Some(ch) = self.ch.upgrade() {
            let mut c = ch.link.connectors.lock();
            if c.bound.is_none() {
                c.resolve(&ch);
            }
        }
    }
}

fn channel_closed() -> PvaError {
    PvaError::Protocol("channel closed".into())
}

/// How one pass over a channel's candidates ended.
enum Attempt {
    Bound(Arc<ServerConn>, u32),
    /// A searched channel every candidate refused: back to searching.
    Refused,
    /// Its failure class's holdoff is armed, after which it tries again.
    HeldOff,
    /// It cannot try again: its search cannot re-enter the ring.
    Failed(PvaError),
}

/// A failed attempt's hold on the ops that come after it.
struct Hold {
    until: std::time::Instant,
    /// Ops end with this, the server's refusal of the login: waiting mends
    /// nothing. Without it they wait for `until`; those of a searched channel
    /// wait in the ring instead.
    refusal: Option<PvaError>,
}

/// How a channel resolves its PV name to a server address.
pub(super) enum Resolver {
    /// Use the SearchEngine — full UDP search + retry + beacon listener.
    Search(SearchEngine),
    /// Connect directly to a known address (used by `PvaClientBuilder::server_addr`).
    Direct(std::net::SocketAddr),
}

/// What the channels of one circuit have in common, as pvxs keys its
/// `connByAddr` (clientimpl.h:305): a server's TLS circuit is not its
/// plaintext one, whatever port both are on.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
struct CircuitKey {
    addr: std::net::SocketAddr,
    tls: bool,
}

impl CircuitKey {
    fn of(conn: &ServerConn) -> Self {
        Self {
            addr: conn.addr,
            tls: conn.is_tls(),
        }
    }
}

/// Pool of live `ServerConn`s, one per server address and transport.
///
/// Dials in plaintext unless given a [`ClientTls`] that says otherwise.
#[derive(Default)]
pub struct ConnectionPool {
    /// Cached circuits, held **weakly**.
    ///
    /// INVARIANT: the pool caches a connection, it does not own one. The owners
    /// are the channels bound to it (`ChannelState::Active::server`) and the
    /// in-flight operations holding `(Arc<ServerConn>, sid, ioid)`; when the
    /// last of those goes away the circuit is torn down by
    /// `ServerConn::drop`, and this entry expires with it.
    ///
    /// pvxs keys the same map `std::weak_ptr<Connection>` (`clientimpl.h:299`)
    /// for exactly this reason, and `Context::report` skips an entry whose weak
    /// no longer locks (`client.cpp:470-474`). A strong entry would keep an idle
    /// zero-channel circuit — socket, reader, writer and heartbeat task — alive
    /// until `close()`, and report it as a client connection, because no side
    /// path (`cacheClear`, `Channel::close`, the cache GC sweep) releases the
    /// entry.
    inner: parking_lot::Mutex<std::collections::HashMap<CircuitKey, std::sync::Weak<ServerConn>>>,
    /// Single-flight gate: per-circuit async mutex held for the duration
    /// of a `ServerConn::connect`. Two concurrent `get_or_connect` calls
    /// for the same circuit serialize on this lock — the first dials, the
    /// second waits and then reuses the cached connection, or returns the
    /// failure the dial left in the gate, as pvxs fails every channel
    /// waiting on one connection at once. Without it,
    /// both callers opened a real TCP connection and the race loser
    /// dropped its `Arc<ServerConn>`; since `ServerConn` has no Drop
    /// that cancels its tasks, the redundant socket and its
    /// reader/writer/heartbeat tasks leaked until idle timeout.
    connecting: parking_lot::Mutex<std::collections::HashMap<CircuitKey, DialGate>>,
    /// The line of the next circuit to each server that has none up, while a
    /// channel or a dial holds it. A dial's entry goes as the dial ends, so
    /// no line is dialled twice. Taken inside `inner`.
    next_lines: parking_lot::Mutex<std::collections::HashMap<CircuitKey, std::sync::Weak<Line>>>,
    tls: parking_lot::Mutex<ClientTls>,
    /// Optional opt-in cap on a single inbound message's payload length,
    /// threaded into every `ServerConn` this pool dials. `None` (the
    /// default) means **unbounded** — pvxs keeps no client-side RX cap,
    /// and the streaming reader reserves memory only in step with the bytes
    /// that arrive, under the `tcp_timeout` read deadline, regardless. `Some(n)` rejects (and
    /// drops) any server header announcing more than `n` bytes.
    max_message_size: parking_lot::Mutex<Option<usize>>,
    /// Set by `PvaClient::close` (pvxs `Context::close`). Once true,
    /// reconnect attempts (especially the name-server fallback in
    /// `Channel::connect`) MUST refuse to dial — pvxs commit
    /// 4d12da87205e adds the same gate on the C++ side. Without it,
    /// an in-flight operation tearing down can spawn fresh
    /// connections during shutdown and leak the search-engine task.
    shutdown: tokio_util::sync::CancellationToken,
    /// The thread this client's monitor drains, and so its users' callbacks,
    /// run on, started by the first drain. One per client, as pvxs runs a
    /// context's callbacks on that context's worker: a callback that blocks
    /// stalls its own client's delivery, never another client's.
    callbacks: parking_lot::Mutex<ClientThreadSlot>,
    /// The channels with `connect()` registrations, keyed by CID, so
    /// `PvaClient::close` reaches a forced-server one that is not in the
    /// client's map, as pvxs reaches every channel of each circuit
    /// (`clientconn.cpp:186-203`).
    watched: parking_lot::Mutex<std::collections::HashMap<u32, ChannelRef>>,
    /// The thread the rest of this client's tasks run on (circuits,
    /// heartbeats, search, reconnects), as pvxs runs a context's I/O and
    /// timers on its own `PVXCTCP` worker (`client.cpp:1386`); unbound they
    /// would share the callback pool's Medium band with the IOC's callbacks.
    /// On tokio the runtime is the executor.
    #[cfg(exec_backend)]
    tasks: parking_lot::Mutex<ClientThreadSlot>,
}

/// A connection's `(peer, bytes_rx, bytes_tx, alive, channels)` in
/// [`ConnectionPool::connection_byte_reports`].
pub type ConnectionByteReport = (std::net::SocketAddr, u64, u64, bool, Vec<ChannelByteReport>);

/// A channel's `(name, sid, bytes_rx, bytes_tx)` in a [`ConnectionByteReport`].
pub type ChannelByteReport = (String, u32, u64, u64);

/// One of a client's threads: started by its first user and released as its
/// client closes, after which none starts again.
#[derive(Default)]
enum ClientThreadSlot {
    #[default]
    Unstarted,
    Running(Arc<ClientThread>),
    /// With what a started one runs on with.
    Released(Option<Arc<ThreadWork>>),
}

impl ClientThreadSlot {
    fn work(&self) -> Option<Arc<ThreadWork>> {
        match self {
            Self::Unstarted => None,
            Self::Running(thread) => Some(Arc::clone(&thread.work)),
            Self::Released(work) => work.clone(),
        }
    }
}

/// What waits on one of a client's threads: what the client's close waits
/// out, and the places taken there.
#[derive(Default)]
pub(crate) struct ThreadWork {
    /// The thread's one worker, once the first task it runs has recorded it.
    worker: std::sync::OnceLock<std::thread::ThreadId>,
    /// The [`ClientThread::spawn`] tasks that have not ended.
    unended: parking_lot::Mutex<usize>,
    /// Told of each end, and of each callback that returned.
    moved: parking_lot::Condvar,
    pub(super) places: super::monitor_queue::PlacesTaken,
}

impl ThreadWork {
    fn begin(self: &Arc<Self>) -> UnendedTask {
        *self.unended.lock() += 1;
        UnendedTask(Arc::clone(self))
    }

    /// The thread has come back from a callback, so none blocks it.
    pub(crate) fn callback_returned(&self) {
        self.moved.notify_all();
    }

    /// Blocks until every task has ended: false once no callback has returned
    /// for `stalled`.
    fn wait(&self, stalled: std::time::Duration) -> bool {
        let mut unended = self.unended.lock();
        while *unended > 0 {
            if self.moved.wait_for(&mut unended, stalled).timed_out() {
                return *unended == 0;
            }
        }
        true
    }
}

struct UnendedTask(Arc<ThreadWork>);

impl Drop for UnendedTask {
    fn drop(&mut self) {
        *self.0.unended.lock() -= 1;
        self.0.moved.notify_all();
    }
}

/// One of a client's threads. It ends when its client and every task on it
/// let go, so a close does not cut short the work it hands that thread.
pub(crate) struct ClientThread {
    /// Taken only by its drop.
    exec: Option<epics_base_rs::runtime::background::DedicatedExecutor>,
    work: Arc<ThreadWork>,
}

impl ClientThread {
    fn exec(&self) -> &epics_base_rs::runtime::background::DedicatedExecutor {
        self.exec.as_ref().expect("taken only by its drop")
    }

    /// Runs `future` on this thread, with `reactor` entered, holding the
    /// thread until it ends. The client's close waits for its end, so it must
    /// end once the client's channels are closed.
    pub(crate) fn spawn<F>(
        self: &Arc<Self>,
        reactor: &Reactor,
        future: F,
    ) -> epics_base_rs::runtime::background::JoinFuture<F::Output>
    where
        F: std::future::Future + Send + 'static,
        F::Output: Send + 'static,
    {
        self.start(reactor, future, Some(self.work.begin()))
    }

    pub(crate) fn work(&self) -> Arc<ThreadWork> {
        Arc::clone(&self.work)
    }

    /// [`Self::spawn`] for a task the client's close does not wait for.
    pub(crate) fn spawn_unawaited<F>(
        self: &Arc<Self>,
        reactor: &Reactor,
        future: F,
    ) -> epics_base_rs::runtime::background::JoinFuture<F::Output>
    where
        F: std::future::Future + Send + 'static,
        F::Output: Send + 'static,
    {
        self.start(reactor, future, None)
    }

    fn start<F>(
        self: &Arc<Self>,
        reactor: &Reactor,
        future: F,
        unended: Option<UnendedTask>,
    ) -> epics_base_rs::runtime::background::JoinFuture<F::Output>
    where
        F: std::future::Future + Send + 'static,
        F::Output: Send + 'static,
    {
        reactor.spawn_on(
            self.exec(),
            ThreadTask {
                future,
                unended,
                _thread: Arc::clone(self),
            },
        )
    }
}

/// A task of a [`ClientThread`]: `future` alone, where an `async` block keeps
/// it twice, as what it captured and as what it awaits. Dropped first, so the
/// client's close waits for its drop too.
struct ThreadTask<F> {
    future: F,
    unended: Option<UnendedTask>,
    _thread: Arc<ClientThread>,
}

impl<F: std::future::Future> std::future::Future for ThreadTask<F> {
    type Output = F::Output;

    fn poll(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<F::Output> {
        // SAFETY: `future` is structurally pinned: `ThreadTask` has no `Drop`,
        // is not `Unpin` unless `F` is, and nothing moves the field out.
        let this = unsafe { self.get_unchecked_mut() };
        let polled = unsafe { std::pin::Pin::new_unchecked(&mut this.future) }.poll(cx);
        if let Some(unended) = &this.unended {
            unended.0.callback_returned();
        }
        polled
    }
}

/// The client's threads are released, never joined: the last holder is often
/// a task on the thread itself.
impl Drop for ClientThread {
    fn drop(&mut self) {
        if let Some(exec) = self.exec.take() {
            exec.release();
        }
    }
}

/// RAII guard for the single-flight gate slot in
/// [`ConnectionPool::connecting`]. Created by the dialer that owns the
/// per-circuit gate; on drop it removes the `key` entry from
/// `connecting` — but only if the entry is still the exact gate this
/// guard owns (`Arc::ptr_eq`), so it never evicts a slot a later
/// dialer installed.
///
/// The guard runs on every exit path of the dialing block: normal
/// return, `?` early return, and a panic inside `ServerConn::connect`.
/// That panic-safety is the point — without it a panicking dial leaked
/// the `Arc<Mutex<()>>` entry permanently and every future caller for
/// `key` serialized on a dead gate.
type DialGate = Arc<Mutex<Option<PvaError>>>;

/// `e` again, for each caller that waits on the one failure.
pub(crate) fn copy_of(e: &PvaError) -> PvaError {
    match e {
        PvaError::Io(io) => PvaError::Io(match CertificateRequired::of(e) {
            Some(refusal) => std::io::Error::new(io.kind(), refusal.clone()),
            None => std::io::Error::new(io.kind(), io.to_string()),
        }),
        PvaError::Timeout => PvaError::Timeout,
        PvaError::Interrupted => PvaError::Interrupted,
        PvaError::ChannelNotFound(s) => PvaError::ChannelNotFound(s.clone()),
        PvaError::Protocol(s) => PvaError::Protocol(s.clone()),
        PvaError::ResourceExhausted(s) => PvaError::ResourceExhausted(s.clone()),
        PvaError::ConnectionRefused => PvaError::ConnectionRefused,
        PvaError::InvalidValue(s) => PvaError::InvalidValue(s.clone()),
        PvaError::Decode(s) => PvaError::Decode(s.clone()),
        PvaError::Disconnected => PvaError::Disconnected,
        PvaError::RemoteError(status) => PvaError::RemoteError(status.clone()),
        PvaError::Finished => PvaError::Finished,
        PvaError::Connected => PvaError::Connected,
    }
}

struct RemoveSlotOnDrop<'a> {
    pool: &'a ConnectionPool,
    key: CircuitKey,
    gate: &'a DialGate,
}

impl Drop for RemoveSlotOnDrop<'_> {
    fn drop(&mut self) {
        self.pool.next_lines.lock().remove(&self.key);
        let mut g = self.pool.connecting.lock();
        if let Some(current) = g.get(&self.key) {
            if Arc::ptr_eq(current, self.gate) {
                g.remove(&self.key);
            }
        }
    }
}

/// What a closed client refuses every new operation with, as pvxs throws
/// "Context close()d" (`client.cpp:349-352`).
pub(crate) fn context_closed() -> PvaError {
    PvaError::Protocol("context closed".into())
}

/// The thread in `slot`, started now if it is not yet. A start that fails
/// leaves `slot` unstarted for the next caller; a released one starts no more,
/// its client having closed.
fn start_once(
    slot: &parking_lot::Mutex<ClientThreadSlot>,
    name: &str,
) -> PvaResult<Arc<ClientThread>> {
    let mut slot = slot.lock();
    match &*slot {
        ClientThreadSlot::Running(thread) => return Ok(Arc::clone(thread)),
        ClientThreadSlot::Released(_) => return Err(context_closed()),
        ClientThreadSlot::Unstarted => {}
    }
    let exec = epics_base_rs::runtime::background::DedicatedExecutor::new(
        name,
        super::server_conn::PVA_CLIENT_PRIORITY,
        1,
    )
    .map_err(|e| PvaError::ResourceExhausted(format!("cannot start thread {name}: {e}")))?;
    let work = Arc::<ThreadWork>::default();
    // Queued before the thread is published, so nothing runs on it first.
    drop(epics_base_rs::runtime::background::spawn_future(
        &exec.handle(),
        epics_base_rs::runtime::background::CallbackPriority::Medium,
        {
            let work = Arc::clone(&work);
            async move {
                let _ = work.worker.set(std::thread::current().id());
            }
        },
    ));
    let thread = Arc::new(ClientThread {
        exec: Some(exec),
        work,
    });
    *slot = ClientThreadSlot::Running(Arc::clone(&thread));
    Ok(thread)
}

/// Leaves the thread in `slot` released, returning what it held.
fn release(slot: &parking_lot::Mutex<ClientThreadSlot>) -> ClientThreadSlot {
    let mut slot = slot.lock();
    let work = slot.work();
    std::mem::replace(&mut *slot, ClientThreadSlot::Released(work))
}

impl ConnectionPool {
    pub fn new() -> Arc<Self> {
        Arc::new(Self::default())
    }

    /// The client's callback thread, which [`Self::bind`] starts before the
    /// client builds a channel. A pool a channel was built on without `bind`
    /// starts it here, failing the caller that needed it.
    pub(crate) fn callbacks(&self) -> PvaResult<Arc<ClientThread>> {
        start_once(&self.callbacks, "PVAC-cb")
    }

    /// Blocks until the monitors and connects on the callback thread have
    /// ended, each behind its last callback, as pvxs `ContextImpl::close`
    /// syncs its worker (`client.cpp:730-733`): false once a callback has
    /// blocked them for `stalled`. On that thread it returns at once: they end
    /// after the caller.
    pub(crate) fn sync_callbacks(&self, stalled: std::time::Duration) -> bool {
        let Some(work) = self.callbacks.lock().work() else {
            return true;
        };
        work.worker.get() == Some(&std::thread::current().id()) || work.wait(stalled)
    }

    /// Drops the client's hold on its threads as its close ends, as pvxs's
    /// context threads end with the context, not with the operations that
    /// outlive it (`client.cpp:1385-1393`); none starts again. The callback
    /// thread runs on until the monitors and connects on it have ended.
    pub(crate) fn release_threads(&self) {
        // Out of the locks: the last hold's drop cancels the tasks parked on
        // its thread, whose destructors may take them.
        let _callbacks = release(&self.callbacks);
        #[cfg(exec_backend)]
        let _tasks = release(&self.tasks);
    }

    /// Removes and returns the channels with `connect()` registrations.
    pub(crate) fn take_watched(&self) -> Vec<Arc<Channel>> {
        self.watched
            .lock()
            .drain()
            .filter_map(|(_, w)| w.upgrade())
            .collect()
    }

    /// Starts the client's threads, if they are not yet, and returns
    /// `reactor` spawning onto its task thread.
    #[cfg(exec_backend)]
    pub(crate) fn bind(&self, reactor: Reactor) -> PvaResult<Reactor> {
        start_once(&self.callbacks, "PVAC-cb")?;
        Ok(reactor.with_executor(start_once(&self.tasks, "PVACTASK")?.exec()))
    }

    /// See the `exec_backend` twin: the runtime is the executor here.
    #[cfg(tokio_backend)]
    pub(crate) fn bind(&self, reactor: Reactor) -> PvaResult<Reactor> {
        start_once(&self.callbacks, "PVAC-cb")?;
        Ok(reactor)
    }

    /// Make every subsequent connect call TLS, or with `None` plaintext.
    pub fn set_tls(&self, tls: Option<Arc<TlsClientConfig>>) {
        self.set_client_tls(tls.map_or(ClientTls::Off, ClientTls::Required));
    }

    /// What subsequent connect calls do about TLS.
    pub(crate) fn set_client_tls(&self, tls: ClientTls) {
        *self.tls.lock() = tls;
    }

    /// set the opt-in inbound message-size cap applied to
    /// every subsequent connect call. `None` (the default) is unbounded.
    pub fn set_max_message_size(&self, cap: Option<usize>) {
        *self.max_message_size.lock() = cap;
    }

    /// per-connection `(peer, bytes_rx, bytes_tx, alive, channels)`
    /// snapshot for `PvaClient::report`, where `channels` is the
    /// per-channel `(name, sid, bytes_rx, bytes_tx)` list pvxs copies into
    /// each `Report::Connection::channels` (src/client.cpp:495-496). When `zero`
    /// is true both the connection and the per-channel counters are reset
    /// after the read (pvxs `report(bool zero)` delta semantics).
    pub fn connection_byte_reports(&self, zero: bool) -> Vec<ConnectionByteReport> {
        // An expired weak is a circuit whose last channel and operation are
        // gone, so it is not a connection this client holds — pvxs `report`
        // skips the entry for the same reason (`client.cpp:470-474`).
        self.inner
            .lock()
            .iter()
            .filter_map(|(key, w)| {
                let c = w.upgrade()?;
                let (rx, tx) = c.byte_counters(zero);
                Some((key.addr, rx, tx, c.is_alive(), c.channel_reports(zero)))
            })
            .collect()
    }

    /// The configuration every connection is dialled over TLS with, `None`
    /// where a connection may be plaintext.
    pub fn tls(&self) -> Option<Arc<TlsClientConfig>> {
        dial_with(&self.tls.lock(), false)
    }

    /// The cached circuit for `key`, if one is still owned by a channel or an
    /// operation *and* still alive. The single reader of the weak map: an
    /// expired weak and a dead connection are the same answer to every caller,
    /// so neither is distinguished here.
    fn live(&self, key: CircuitKey) -> Option<Arc<ServerConn>> {
        let conn = self.inner.lock().get(&key)?.upgrade()?;
        conn.is_alive().then_some(conn)
    }

    /// The line of the circuit to `candidate`: the one that is up, or the
    /// next.
    fn line_to(&self, candidate: &Candidate) -> Arc<Line> {
        self.line(CircuitKey {
            addr: candidate.addr,
            tls: dial_with(&self.tls.lock(), candidate.answered_tls).is_some(),
        })
    }

    fn line(&self, key: CircuitKey) -> Arc<Line> {
        // Dropped after the guard: the last holder of a circuit ends it.
        let conn;
        let inner = self.inner.lock();
        conn = inner.get(&key).and_then(std::sync::Weak::upgrade);
        if let Some(conn) = conn.as_ref().filter(|conn| conn.is_alive()) {
            return Arc::clone(conn.line());
        }
        let mut next = self.next_lines.lock();
        if let Some(line) = next.get(&key).and_then(std::sync::Weak::upgrade) {
            return line;
        }
        let line = Arc::default();
        next.retain(|_, line| line.strong_count() > 0);
        next.insert(key, Arc::downgrade(&line));
        line
    }

    /// The circuit to a server at `addr` that nobody searched for: over TLS
    /// only where every connection is.
    pub async fn get_or_connect(
        self: &Arc<Self>,
        reactor: &epics_base_rs::runtime::task::Reactor,
        addr: std::net::SocketAddr,
        user: &[u8],
        host: &[u8],
        tcp_timeout: std::time::Duration,
    ) -> PvaResult<Arc<ServerConn>> {
        let tls = dial_with(&self.tls.lock(), false);
        let login = Arc::new(Login::own(user, host));
        self.circuit(reactor, addr, tls, login, tcp_timeout).await
    }

    /// The circuit to what a channel's resolver named.
    async fn candidate(
        self: &Arc<Self>,
        reactor: &epics_base_rs::runtime::task::Reactor,
        candidate: &Candidate,
        login: Arc<Login>,
        tcp_timeout: std::time::Duration,
    ) -> PvaResult<Arc<ServerConn>> {
        let tls = dial_with(&self.tls.lock(), candidate.answered_tls);
        self.circuit(reactor, candidate.addr, tls, login, tcp_timeout)
            .await
    }

    /// The circuit to `addr` over `tls`, or in plaintext.
    async fn circuit(
        self: &Arc<Self>,
        reactor: &epics_base_rs::runtime::task::Reactor,
        addr: std::net::SocketAddr,
        tls: Option<Arc<TlsClientConfig>>,
        login: Arc<Login>,
        tcp_timeout: std::time::Duration,
    ) -> PvaResult<Arc<ServerConn>> {
        let key = CircuitKey {
            addr,
            tls: tls.is_some(),
        };
        // Closed-context gate (pvxs 4d12da87205e): once `close()` /
        // `clear()` has run, refuse to dial. This is the dial-boundary
        // half of the single shutdown owner — without it an in-flight
        // operation tearing down (or a name-server reconnect path) could
        // still open a fresh socket after the context was closed, and
        // the channel-factory gate alone would be a false invariant.
        if self.is_shutdown() {
            return Err(context_closed());
        }
        // Fast path: existing alive conn.
        if let Some(conn) = self.live(key) {
            return Ok(conn);
        }
        // Single-flight: acquire (or create) the per-circuit gate and
        // hold it across the dial so concurrent callers for `key` open
        // exactly one TCP connection. Without it both callers dialed and
        // the race loser dropped its `Arc<ServerConn>` — but `ServerConn`
        // has no Drop cancelling its tasks, so the redundant socket and
        // its reader/writer/heartbeat tasks leaked until idle timeout.
        //
        // The slot must be re-resolved on EVERY iteration: a peer dialer
        // that owns the slot removes it from `connecting` only after it
        // has published its result to `inner` (or failed). A late caller
        // arriving in that window must observe either the freshly cached
        // connection or the still-present gate — never a removed slot
        // that lets it start a second concurrent dial. Looping closes
        // that churn window: each pass re-checks `inner`, then takes
        // whatever gate is current.
        loop {
            // Acquire (or create) the per-circuit gate slot. We clone the
            // `Arc<Mutex<()>>` while holding the `connecting` lock, then
            // release `connecting` before awaiting the async gate mutex —
            // a parking_lot guard must never be held across `.await`.
            let gate = {
                let mut g = self.connecting.lock();
                g.entry(key).or_default().clone()
            };
            let mut dialing = gate.lock().await;

            // Re-check under the gate: a peer caller may have just
            // connected and published to `inner`.
            if let Some(conn) = self.live(key) {
                // A peer dialer owns this gate slot; it will
                // remove it from `connecting`. We must not.
                return Ok(conn);
            }
            if let Some(failed) = &*dialing {
                return Err(copy_of(failed));
            }

            // The slot we acquired may be a stale gate that a previous
            // owning dialer has already removed from `connecting`
            // (it removes after publishing/failing). If so, a NEW slot
            // now lives under `key` and a fresh dial is in flight on it
            // — loop and contend on that one instead of dialing on a
            // detached gate, which would double-dial.
            {
                let g = self.connecting.lock();
                match g.get(&key) {
                    Some(current) if Arc::ptr_eq(current, &gate) => {
                        // We own the live slot for `key`. Fall through
                        // and dial; `RemoveSlotOnDrop` guarantees the
                        // slot is removed even on panic / early return.
                    }
                    _ => {
                        // Stale gate (removed, or replaced by a newer
                        // dialer's slot). Release and retry.
                        drop(g);
                        drop(dialing);
                        continue;
                    }
                }
            }

            // RAII guard: removes our owned slot from `connecting` on
            // any exit path — normal return, `?` early return, or a
            // panic inside `ServerConn::connect`. Without it a panicking
            // dial leaked the `Arc<Mutex<()>>` entry permanently and
            // every future caller for `key` serialized on a dead gate.
            let _slot_guard = RemoveSlotOnDrop {
                pool: self,
                key,
                gate: &gate,
            };

            // Drop an expired or dead entry and connect fresh.
            self.inner
                .lock()
                .retain(|k, w| *k != key || w.upgrade().is_some_and(|c| c.is_alive()));
            let conn_config = ConnConfig {
                tcp_timeout,
                max_message_size: *self.max_message_size.lock(),
            };
            // Boxed: the dial is most of this future, which every channel's
            // resolution holds, and only the dialing owner gets this far.
            let connect_result = Box::pin(ServerConn::connect_with(
                reactor,
                addr,
                tls,
                login,
                conn_config,
                self.line(key),
            ))
            .await;
            let fresh = match connect_result {
                Ok(fresh) => fresh,
                Err(e) => {
                    *dialing = Some(copy_of(&e));
                    return Err(e);
                }
            };
            // The gate serialized dialing; still prefer an alive existing
            // one in case a dead entry was re-inserted between the
            // re-check and here.
            if let Some(existing) = self.live(key) {
                return Ok(existing);
            }
            // Checked under the lock `clear` drains the map under: a circuit
            // it does not find there is ended here.
            let pooled = {
                let mut inner = self.inner.lock();
                let open = !self.is_shutdown();
                if open {
                    inner.insert(key, Arc::downgrade(&fresh));
                }
                open
            };
            if !pooled {
                fresh.close();
                *dialing = Some(context_closed());
                return Err(context_closed());
            }
            // `_slot_guard` removes the gate slot from `connecting` here,
            // after the connection is visible in `inner`, so a caller
            // arriving next either finds the cached conn or — if it
            // already cloned this gate — loops and sees the slot gone.
            return Ok(fresh);
        }
    }

    pub fn close_dead(&self) {
        let mut map = self.inner.lock();
        map.retain(|_, w| w.upgrade().is_some_and(|c| c.is_alive()));
    }

    /// Drop `server` from the pool regardless of liveness, so no channel
    /// resolving to it again reuses it. Only if it is still the circuit
    /// pooled for its address and transport: a channel bound to an older
    /// circuit must not evict the one another channel rebound to.
    pub fn invalidate(&self, server: &Arc<ServerConn>) {
        let key = CircuitKey::of(server);
        let mut inner = self.inner.lock();
        if inner
            .get(&key)
            .is_some_and(|w| std::ptr::eq(w.as_ptr(), Arc::as_ptr(server)))
        {
            inner.remove(&key);
        }
    }

    /// Terminal teardown: close and drop every cached connection. Used by
    /// `PvaClient::close` for explicit shutdown. Also flips the shutdown
    /// flag so any subsequent `get_or_connect` / name-server reconnect path
    /// returns an error instead of dialing out (pvxs 4d12da87205e).
    ///
    /// Each connection is `close()`d, not merely dropped: a live operation
    /// handle — e.g. a monitor's subscription state, which holds
    /// `(Arc<ServerConn>, sid, ioid)` — keeps its own `Arc`, so dropping
    /// the map's `Arc` alone would leave the reader/writer tasks running
    /// and the monitor receiving data until idle timeout or peer
    /// disconnect. `close()` ends the circuit before it returns: it drops
    /// every per-ioid sender, so each op in flight wakes and each monitor
    /// stream ends behind the updates it holds. Mirrors pvxs
    /// `Connection::cleanup()` on context close (clientconn.cpp:176-204).
    pub fn clear(&self) {
        self.shutdown.cancel();
        // Drain under the lock, then close after releasing it so a
        // connection teardown can never re-enter the pool while held.
        let conns: Vec<Arc<ServerConn>> = self
            .inner
            .lock()
            .drain()
            .filter_map(|(_, w)| w.upgrade())
            .collect();
        for conn in conns {
            conn.close();
        }
    }

    /// `true` after `clear()` (i.e. after `PvaClient::close`) has run.
    /// Channel reconnect paths consult this to skip name-server
    /// fallback during shutdown.
    pub fn is_shutdown(&self) -> bool {
        self.shutdown.is_cancelled()
    }

    /// Resolves once [`Self::clear`] has run.
    pub async fn until_shutdown(&self) {
        self.shutdown.cancelled().await;
    }
}

/// How long a forced-server channel waits after its server refused or lost
/// its connection, or refused its CREATE_CHANNEL. It has no search ring to
/// pace it, so pvxs paces the connection: `Channel::disconnect` rebuilds the
/// circuit at once (src/client.cpp:206-224) and the `reconn` flag arms a flat
/// 2 s timer before `startConnecting()` (clientconn.cpp:26-32).
///
/// A refused create is a deliberate deviation: pvxs asks again only when the
/// circuit is next rebuilt (clientconn.cpp:386-392), which never comes while
/// another channel keeps it up, so a PV that was away for a moment would stay
/// lost. The wait is shorter than an op's default timeout, so an op outlives it.
const DIRECT_RECONNECT_HOLDOFF: std::time::Duration = std::time::Duration::from_secs(2);

/// How long a forced-server channel waits after a dial this process could not
/// make: the ring's own holdoff, which a searched channel takes, as no
/// server's reconnect timer applies. pvxs paces none: a socket it cannot open
/// throws out of `Connection::build` (clientconn.cpp:62, evhelper.cpp:401-409)
/// before the channel leaves its search bucket.
const LOCAL_FAILURE_HOLDOFF: std::time::Duration = std::time::Duration::from_secs(10);

/// How a single candidate attempt failed inside `ensure_active`. pvxs
/// paces reconnect differently for a Connecting-stage TCP failure, a
/// `CREATE_CHANNEL` refusal and a circuit lost while Creating, so they must
/// not collapse into one exponential counter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FailureClass {
    /// TCP connect failed before `CREATE_CHANNEL` was sent.
    Connect,
    /// This process could not make the dial ([`PvaError::ResourceExhausted`]):
    /// no server is to blame.
    Local,
    /// The server answered `CREATE_CHANNEL` with an error status.
    CreateRefusal,
    /// The circuit dropped while `CREATE_CHANNEL` was in flight, including
    /// a reply that did not decode and so reset it.
    CircuitLost,
}

/// How a failed pass holds off the channel's next attempt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Holdoff {
    /// The search re-enters the ring at [`Entry::Holdoff`], once, at the
    /// failure, as pvxs `Channel::disconnect` pushes the channel
    /// (src/client.cpp:156-165, :206-214): a later request joins it.
    Ring,
    /// The next attempt waits this long.
    Wait(std::time::Duration),
}

/// Map a candidate-loop failure to the reconnect holdoff pvxs would apply.
///
/// The resolver kind selects the *mechanism*, not just the duration: pvxs
/// paces a searched channel by where it lands in the search ring and a
/// forced-server channel by the circuit's own reconnect timer.
///
/// - searched, Connecting-stage TCP failure or a dial this process could not
///   make → [`Holdoff::Ring`] (pvxs src/client.cpp:156-165 / :206-213).
/// - searched, `CREATE_CHANNEL` refusal → no holdoff; pvxs sets the channel
///   back to Searching in the current bucket and the ≤1 s ring tick paces
///   the re-search (clientconn.cpp:368-378).
/// - direct, TCP failure → [`DIRECT_RECONNECT_HOLDOFF`], pvxs's flat
///   connection-layer 2 s (clientconn.cpp:26-32), and a `CREATE_CHANNEL`
///   refusal the same, the one deviation (clientconn.cpp:386-392).
/// - direct, a dial this process could not make → [`LOCAL_FAILURE_HOLDOFF`].
/// - circuit lost while Creating: `Channel::disconnect` gives a Creating
///   channel no ring holdoff (src/client.cpp:166-168) and rebuilds a forced
///   server's circuit through the 2 s reconnect timer (:219-223) → none when
///   searched, [`DIRECT_RECONNECT_HOLDOFF`] when direct.
fn reconnect_holdoff(class: Option<FailureClass>, is_direct: bool) -> Option<Holdoff> {
    match class {
        Some(FailureClass::Local) if is_direct => Some(Holdoff::Wait(LOCAL_FAILURE_HOLDOFF)),
        Some(FailureClass::Connect | FailureClass::CreateRefusal | FailureClass::CircuitLost)
            if is_direct =>
        {
            Some(Holdoff::Wait(DIRECT_RECONNECT_HOLDOFF))
        }
        Some(FailureClass::Local | FailureClass::Connect) => Some(Holdoff::Ring),
        Some(FailureClass::CreateRefusal | FailureClass::CircuitLost) => None,
        // No candidate: the search engine dropped the find. Unreachable for
        // a direct resolver, whose candidate list is never empty.
        None => Some(Holdoff::Ring),
    }
}

/// Whose failure a dial that did not connect was, by its error's type.
fn dial_failure_class(e: &PvaError) -> FailureClass {
    match e {
        PvaError::ResourceExhausted(_) => FailureClass::Local,
        _ => FailureClass::Connect,
    }
}

/// Whether an exhausted candidate batch should re-enter the search ring
/// instead of surfacing the error to the waiting operation.
///
/// pvxs treats a `CREATE_CHANNEL` refusal on a *searched* channel as a state
/// transition back to `Searching`: it re-pushes the channel into
/// `searchBuckets[currentBucket]` and the operation stays pending until a
/// server accepts or the caller's own deadline ends it
/// (clientconn.cpp:368-378). That applies only when the channel is searched
/// (not direct) and every candidate failed at the CREATE stage — a
/// Connecting-stage TCP failure instead keeps the fixed reconnect holdoff
/// (clientconn.cpp:379-385) so an unreachable address is not hot-retried with
/// no pacing.
fn refusal_reenters_search(
    last_failure: Option<FailureClass>,
    saw_connect_failure: bool,
    is_direct: bool,
) -> bool {
    !is_direct && !saw_connect_failure && last_failure == Some(FailureClass::CreateRefusal)
}

impl Channel {
    pub fn new(
        reactor: Reactor,
        pv_name: String,
        user: epics_base_rs::types::PvString,
        host: epics_base_rs::types::PvString,
        tcp_timeout: std::time::Duration,
        pool: Arc<ConnectionPool>,
        search: SearchEngine,
    ) -> Self {
        let login = Arc::new(Login::own(user, host));
        let resolver = Resolver::Search(search);
        let line = Arc::default();
        Self::with_login(reactor, pv_name, login, tcp_timeout, pool, resolver, line)
    }

    /// Construct a channel that targets a fixed server address (no UDP search).
    pub fn new_direct(
        reactor: Reactor,
        pv_name: String,
        user: epics_base_rs::types::PvString,
        host: epics_base_rs::types::PvString,
        tcp_timeout: std::time::Duration,
        pool: Arc<ConnectionPool>,
        addr: std::net::SocketAddr,
    ) -> Self {
        let login = Arc::new(Login::own(user, host));
        let resolver = Resolver::Direct(addr);
        let line = Arc::default();
        Self::with_login(reactor, pv_name, login, tcp_timeout, pool, resolver, line)
    }

    pub(super) fn with_login(
        reactor: Reactor,
        pv_name: String,
        login: Arc<Login>,
        tcp_timeout: std::time::Duration,
        pool: Arc<ConnectionPool>,
        resolver: Resolver,
        put_line: Arc<PutLine>,
    ) -> Self {
        Self {
            reactor,
            cid: NEXT_CID.fetch_add(1, Ordering::Relaxed),
            state: RwLock::new(ChannelState::Idle),
            transition_lock: Arc::new(Mutex::new(())),
            closed: pool.shutdown.child_token(),
            state_changed: Notify::new(),
            login,
            tcp_timeout,
            pool,
            resolver,
            alternatives: parking_lot::Mutex::new(Vec::new()),
            hold: parking_lot::Mutex::new(None),
            link: Arc::default(),
            last_close_registration: parking_lot::Mutex::new(None),
            coming: std::sync::atomic::AtomicUsize::new(0),
            searched_before: std::sync::atomic::AtomicBool::new(false),
            search: parking_lot::Mutex::default(),
            search_changed: Notify::new(),
            cached_get: parking_lot::Mutex::new(WarmGets::default()),
            put_line,
            stats: ChanStat::new(&pv_name),
            pv_name,
        }
    }

    /// The reactor this channel's tasks are spawned through.
    pub fn reactor(&self) -> &Reactor {
        &self.reactor
    }

    /// The executor this channel's client runs its monitor drains on.
    pub(crate) fn callbacks(&self) -> PvaResult<Arc<ClientThread>> {
        self.pool.callbacks()
    }

    pub fn current_state(&self) -> ChannelState {
        self.state.read().clone()
    }

    pub fn is_active(&self) -> bool {
        matches!(*self.state.read(), ChannelState::Active { ref server, .. }
            if server.is_alive() && !self.bound_ended())
    }

    /// Whether the channel has a server: it is bound to one, or one answered
    /// its search and the attempt with it has not ended. Two channels' servers
    /// are found in the order of the answers, whichever's tasks run first.
    pub(crate) fn is_found(&self) -> bool {
        // In this order: `activate` binds before the attempt's `Coming` drops.
        self.coming.load(Ordering::Acquire) > 0 || self.is_active()
    }

    /// Whether the SID the channel holds has ended. Read under the state lock,
    /// which every change of the held SID takes.
    fn bound_ended(&self) -> bool {
        self.last_close_registration
            .lock()
            .as_ref()
            .is_some_and(|b| b.binding.is_destroyed())
    }

    /// The binding of `sid` on `server`, while the channel holds it.
    pub(crate) fn binding_of(&self, server: &Arc<ServerConn>, sid: u32) -> Option<Arc<Binding>> {
        self.last_close_registration
            .lock()
            .as_ref()
            .filter(|b| b.sid == sid && Arc::ptr_eq(&b.server, server))
            .map(|b| Arc::clone(&b.binding))
    }

    /// The binding of the SID the channel holds.
    fn held(&self) -> Option<Arc<Binding>> {
        self.last_close_registration
            .lock()
            .as_ref()
            .map(|b| Arc::clone(&b.binding))
    }

    /// Fast-path check to get the active server and sid without allocating
    /// async futures or timers. Used by op_get / op_put to avoid timeout
    /// overhead when the channel is already active.
    pub fn try_get_active(&self) -> Option<(Arc<ServerConn>, u32)> {
        let s = self.state.read();
        if let ChannelState::Active { server, sid, .. } = &*s
            && !self.bound_ended()
            && server.is_alive()
        {
            return Some((server.clone(), *sid));
        }
        None
    }

    /// Notify pulsed at each end of the channel's SID: a server-initiated
    /// `CMD_DESTROY_CHANNEL`, its release or its circuit's loss. Await it
    /// alongside `state_changed` to observe an end that changes no state.
    pub fn server_destroyed_notify(&self) -> &Notify {
        &self.link.ended
    }

    pub fn close(&self) {
        // Through `set_state`, which ends the Active binding on the server;
        // entering Closed is never refused.
        let _ = self.set_state(ChannelState::Closed);
        self.link.closed(self);
    }

    /// The channel was closed, or its client was: a forced-server channel is
    /// not in the client's map, so `PvaClient::close` reaches it only through
    /// the pool, which refuses every connect from then on.
    pub(crate) fn is_closed(&self) -> bool {
        self.closed.is_cancelled()
    }

    /// Resolves once [`Self::is_closed`] holds.
    pub(crate) async fn until_closed(&self) {
        self.closed.cancelled().await;
    }

    /// pvxs `Channel::disconnect` (`client.cpp:151-228`): end the binding as a
    /// server's DESTROY_CHANNEL ends it, so the SID's ops wake to a destroyed
    /// channel and their next `ensure_active` connects it again. Refused on a
    /// closed channel, which stays closed.
    pub(crate) fn disconnect(&self) {
        if let Some(held) = self.held() {
            let _ = self.unbind(&held);
        }
    }

    /// Ends `observed`, if the channel still holds it: a caller that saw it
    /// end or go stale ends that binding, never one bound since. A forced
    /// server whose circuit was lost is dialed again
    /// [`DIRECT_RECONNECT_HOLDOFF`] after the loss, as pvxs rebuilds that
    /// circuit through a reconnect timer started as it cleans up the lost one
    /// (`client.cpp:219-223`, `clientconn.cpp:26-32`); one that only destroyed
    /// the channel is asked again at once.
    fn unbind(&self, observed: &Arc<Binding>) -> PvaResult<()> {
        let state = self.state.write();
        let lost = match &*self.last_close_registration.lock() {
            Some(b) if Arc::ptr_eq(&b.binding, observed) => !b.server.is_alive(),
            _ => return Ok(()),
        };
        if lost && matches!(self.resolver, Resolver::Direct(_)) {
            let lost_at = observed
                .ended_at
                .get()
                .copied()
                .unwrap_or_else(std::time::Instant::now);
            *self.hold.lock() = Some(Hold {
                until: epics_base_rs::runtime::time::deadline_after(
                    lost_at,
                    DIRECT_RECONNECT_HOLDOFF,
                ),
                refusal: None,
            });
        }
        self.transition(state, ChannelState::Idle)
    }

    /// The SID the channel holds, if it is live; one that ended or whose
    /// circuit died it ends by name first.
    fn live_or_unbind(&self) -> PvaResult<Option<(Arc<ServerConn>, u32)>> {
        let observed = {
            let s = self.state.read();
            match &*s {
                ChannelState::Active { server, sid, .. } => {
                    if !self.bound_ended() && server.is_alive() {
                        return Ok(Some((server.clone(), *sid)));
                    }
                    self.held()
                }
                ChannelState::Closed => {
                    return Err(PvaError::Protocol("channel closed".into()));
                }
                _ => None,
            }
        };
        if let Some(observed) = observed {
            self.unbind(&observed)?;
        }
        Ok(None)
    }

    /// Ensure the channel is in `Active` state, transitioning through
    /// Searching → Connecting as needed. Returns the live `(ServerConn, sid)`
    /// pair.
    pub async fn ensure_active(self: &Arc<Self>) -> PvaResult<(Arc<ServerConn>, u32)> {
        let mut ended = None;
        {
            let s = self.state.read();
            match &*s {
                ChannelState::Active { server, sid, .. } => {
                    if self.bound_ended() {
                        tracing::debug!(
                            sid = *sid,
                            addr = %server.addr,
                            "channel destroyed by server — re-searching"
                        );
                        // Its circuit stays pooled for the re-search to reuse
                        // (pvxs connByAddr, clientconn.cpp:44-56).
                        ended = self.held();
                    } else if server.is_alive() {
                        return Ok((server.clone(), *sid));
                    }
                }
                ChannelState::Closed => {
                    return Err(PvaError::Protocol("channel closed".into()));
                }
                _ => {}
            }
        }
        if let Some(observed) = ended {
            self.unbind(&observed)?;
            self.alternatives.lock().clear();
        }

        // A closed channel waits on neither the wire nor the clock: closing
        // it, or its client, ends whatever search, holdoff, dial or create
        // is in flight, and the search engine never sends a dropped search.
        tokio::select! {
            biased;
            () = self.until_closed() => Err(PvaError::Protocol("channel closed".into())),
            r = self.resolve() => r,
        }
    }

    /// [`Self::ensure_active`] past its quick path.
    async fn resolve(self: &Arc<Self>) -> PvaResult<(Arc<ServerConn>, u32)> {
        // Serialize transitions across concurrent callers.
        let mut resolving = self.resolving().await;

        let is_direct = matches!(self.resolver, Resolver::Direct(_));
        // A searched CREATE_CHANNEL refusal is a channel-state transition (back
        // to Searching), not a terminal operation error: pvxs re-pushes the
        // channel into searchBuckets[currentBucket] and the waiting operation
        // stays pending until a server accepts or the caller's own deadline
        // ends it (clientconn.cpp:368-378). Mirror that by re-entering the
        // search ring and retrying here; the op-level timeout in
        // ops_v2::ensure_active_with_op_timeout (and SubscriptionHandle drop
        // for monitors) owns the user-visible deadline.
        // Whether the last pass ended refused: only that pass's re-search
        // parks one ring revolution out.
        let mut refused = false;
        loop {
            // Re-check under the lock. Before the holdoff: ending a binding
            // whose circuit was lost arms one.
            if let Some(live) = self.live_or_unbind()? {
                return Ok(live);
            }

            if let Some(refusal) = self.standing_refusal() {
                return Err(refusal);
            }
            self.hold_ends().await;

            // Pull a candidate server. Prefer cached alternatives from the
            // most recent multi-window search; otherwise issue a fresh search.
            // The lock guard from parking_lot is !Send, so we drop it before
            // any await.
            let cached: Option<Vec<Candidate>> = {
                let mut alts = self.alternatives.lock();
                if alts.is_empty() {
                    None
                } else {
                    Some(std::mem::take(&mut *alts))
                }
            };
            let mut coming = None;
            let candidates = match cached {
                Some(list) => list,
                None => {
                    self.set_state(ChannelState::Searching)?;
                    // `ring_entry` picks `Reconnect` once a search has
                    // returned, so the search lands in the current bucket and
                    // waits for the next 1 Hz tick (pvxs `Channel::disconnect`
                    // parity); a fresh resolve is `Initial`, which earns the
                    // immediate broadcast for fast first-attempt latency.
                    let entry = if refused {
                        // A refused CREATE_CHANNEL usually recurs on retry, so
                        // the re-search parks in the furthest future bucket —
                        // one ring revolution, ~30 s — instead of riding the
                        // ≤1 s tick (pvxs 084336bb, `clientconn.cpp:376-381`).
                        Entry::Reason(SearchReason::CreateRefused)
                    } else {
                        self.ring_entry()
                    };
                    // The channel's search, not the op's: it has no deadline
                    // of its own, and an op that gives up (its timeout, a
                    // dropped `SubscriptionHandle`) leaves it in the ring
                    // with its backoff for the next op, as pvxs leaves the
                    // channel in `searchBuckets` (src/client.cpp:209-214).
                    // The first SEARCH_RESPONSE resolves it, rather than
                    // `find_all`'s reply window.
                    match &self.resolver {
                        Resolver::Search(engine) => match self.searched(engine, entry).await {
                            Some((hit, found)) => {
                                coming = Some(found);
                                vec![Candidate::from(&hit)]
                            }
                            None => Vec::new(),
                        },
                        Resolver::Direct(addr) => vec![Candidate {
                            addr: *addr,
                            guid: None,
                            answered_tls: false,
                        }],
                    }
                }
            };
            let (back, attempt) = self.pass(resolving, candidates, coming, is_direct).await?;
            resolving = back;
            match attempt {
                Attempt::Bound(server, sid) => return Ok((server, sid)),
                // A searched CREATE_CHANNEL refusal re-enters the search ring
                // and keeps the waiting operation pending (pvxs
                // clientconn.cpp:368-381); the next pass issues a
                // CreateRefused search parked one ring revolution out (pvxs
                // 084336bb).
                Attempt::Refused => refused = true,
                // The op stays pending across the holdoff and tries again, as
                // pvxs keeps it on a channel it rebuilds or re-searches
                // (`client.cpp:206-224`); only its own deadline ends it, or a
                // refused login, which the next turn reports. Its
                // search enters the ring as any other re-search, as pvxs
                // re-searches a channel whose circuit was lost while creating
                // on the next tick (`client.cpp:166-168`, :211-213).
                Attempt::HeldOff => refused = false,
                Attempt::Failed(e) => return Err(e),
            }
        }
    }

    /// [`Self::attempt`] on a task of the channel's, which holds `resolving`
    /// until it ends: an op that gives up leaves its dial and CREATE_CHANNEL
    /// to the channel, and a late reply binds it, as pvxs keeps the channel
    /// creating (`clientconn.cpp:396-404`). A close ends the pass.
    async fn pass(
        self: &Arc<Self>,
        resolving: Resolving,
        candidates: Vec<Candidate>,
        coming: Option<Coming>,
        is_direct: bool,
    ) -> PvaResult<(Resolving, Attempt)> {
        let ch = Arc::downgrade(self);
        let closed = self.closed.clone();
        let pass = self.reactor.spawn(async move {
            let attempt = tokio::select! {
                biased;
                () = closed.cancelled() => Err(channel_closed()),
                r = Self::attempt(&ch, &candidates, is_direct) => r,
            };
            drop(coming);
            (resolving, attempt)
        });
        let (resolving, attempt) = pass
            .await
            .map_err(|e| PvaError::Protocol(format!("connect attempt ended: {e}")))?;
        Ok((resolving, attempt?))
    }

    /// One pass over `candidates`: connect, create, bind. A searched channel
    /// that every candidate refused goes back to searching; any other failure
    /// arms the holdoff its class calls for. It holds `ch` only between waits,
    /// as pvxs holds a connecting or creating channel weakly
    /// (`clientimpl.h:100-103`): one nobody else holds is swept meanwhile, and
    /// its close ends the pass.
    async fn attempt(
        ch: &std::sync::Weak<Self>,
        candidates: &[Candidate],
        is_direct: bool,
    ) -> PvaResult<Attempt> {
        let held = || ch.upgrade().ok_or_else(channel_closed);
        *held()?.hold.lock() = None;
        if candidates.is_empty() {
            if held()?.hold_off(reconnect_holdoff(None, is_direct), None) {
                return Ok(Attempt::HeldOff);
            }
            return Ok(Attempt::Failed(PvaError::Protocol(
                "no servers found for PV".into(),
            )));
        }
        // Try each candidate in order; stash the rest as alternatives.
        let mut last_err: Option<PvaError> = None;
        let mut last_failure: Option<FailureClass> = None;
        let mut saw_connect_failure = false;
        let link = Arc::clone(&held()?.link);
        for (idx, cand) in candidates.iter().enumerate() {
            let (pool, reactor, login, tcp_timeout) = {
                let this = held()?;
                this.set_state(ChannelState::Connecting)?;
                (
                    Arc::clone(&this.pool),
                    this.reactor.clone(),
                    this.login.clone(),
                    this.tcp_timeout,
                )
            };
            let attempting = Attempting::on(&link, &pool.line_to(cand));
            let server = match pool.candidate(&reactor, cand, login, tcp_timeout).await {
                Ok(server) => server,
                Err(e) => {
                    let class = dial_failure_class(&e);
                    saw_connect_failure |= class == FailureClass::Connect;
                    last_failure = Some(class);
                    last_err = Some(e);
                    continue;
                }
            };
            let bound = match Self::create_channel(ch, &server, &attempting).await {
                // A channel closed meanwhile ends the connect (`?`), as every
                // other refused transition here does.
                Ok((this, created, binding)) => this
                    .activate(created, binding, &server, cand.guid)?
                    .ok_or(PvaError::Disconnected),
                Err(e) => Err(e),
            };
            match bound {
                Ok(sid) => {
                    let this = held()?;
                    // Stash remaining candidates as alternatives.
                    let leftovers: Vec<_> = candidates.iter().skip(idx + 1).copied().collect();
                    *this.alternatives.lock() = leftovers;
                    return Ok(Attempt::Bound(server, sid));
                }
                Err(e) => {
                    last_failure = Some(match e {
                        PvaError::Disconnected => FailureClass::CircuitLost,
                        _ => FailureClass::CreateRefusal,
                    });
                    last_err = Some(e);
                }
            }
        }
        // Otherwise pace the next attempt by the pvxs failure class *and*
        // the resolver kind (see `reconnect_holdoff`): pvxs paces the two
        // through different machinery — the search ring for a searched
        // channel, the circuit's own reconnect timer for a forced one.
        if refusal_reenters_search(last_failure, saw_connect_failure, is_direct) {
            return Ok(Attempt::Refused);
        }
        let refusal = last_err
            .as_ref()
            .filter(|e| CertificateRequired::of(e).is_some())
            .map(copy_of);
        if held()?.hold_off(reconnect_holdoff(last_failure, is_direct), refusal) {
            return Ok(Attempt::HeldOff);
        }
        Ok(Attempt::Failed(last_err.unwrap_or_else(|| {
            PvaError::Protocol("connect failed".into())
        })))
    }

    /// The refusal that ended the last attempt, until the next is due.
    fn standing_refusal(&self) -> Option<PvaError> {
        let hold = self.hold.lock();
        let hold = hold.as_ref()?;
        let refusal = hold.refusal.as_ref()?;
        (hold.until > std::time::Instant::now()).then(|| copy_of(refusal))
    }

    async fn hold_ends(&self) {
        let until = self.hold.lock().as_ref().map(|hold| hold.until);
        let left = until.and_then(|t| t.checked_duration_since(std::time::Instant::now()));
        if let Some(left) = left {
            epics_base_rs::runtime::task::sleep(left).await;
        }
    }

    /// Arms `holdoff`; false if the channel cannot try again: its search
    /// cannot re-enter the ring.
    fn hold_off(self: &Arc<Self>, holdoff: Option<Holdoff>, refusal: Option<PvaError>) -> bool {
        let lasts = match holdoff {
            Some(Holdoff::Wait(d)) => Some(d),
            Some(Holdoff::Ring) => refusal.is_some().then_some(RING_HOLDOFF),
            None => None,
        };
        *self.hold.lock() = lasts.map(|d| Hold {
            until: epics_base_rs::runtime::time::deadline_from_now(d),
            refusal,
        });
        match (holdoff, &self.resolver) {
            (Some(Holdoff::Ring), Resolver::Search(engine)) => {
                self.ensure_search(engine, Entry::Holdoff, false)
            }
            _ => true,
        }
    }

    /// Waits for the channel's search to be answered, first starting one at
    /// `entry` if it has none. `None` once the engine is gone or the channel
    /// closed.
    async fn searched(
        self: &Arc<Self>,
        engine: &SearchEngine,
        entry: Entry,
    ) -> Option<(SearchHit, Coming)> {
        let _waits = OpWaits(self);
        loop {
            let changed = self.search_changed.notified();
            tokio::pin!(changed);
            changed.as_mut().enable();
            {
                let mut slot = self.search.lock();
                match std::mem::take(&mut *slot) {
                    Search::Found(hit, coming) => return Some((hit, coming)),
                    Search::Pending { ticket, .. } => {
                        *slot = Search::Pending {
                            ticket,
                            op_waits: true,
                        };
                    }
                    Search::Closed => {
                        *slot = Search::Closed;
                        return None;
                    }
                    Search::None => {
                        drop(slot);
                        if !self.ensure_search(engine, entry, true) {
                            return None;
                        }
                        continue;
                    }
                }
            }
            changed.await;
        }
    }

    /// Puts the channel in the search ring at `entry` unless a search holds
    /// it already. False if the channel or its client closed, or the engine
    /// is gone. It takes only the `search` lock, so it can run under the
    /// state lock.
    fn ensure_search(
        self: &Arc<Self>,
        engine: &SearchEngine,
        entry: Entry,
        op_waits: bool,
    ) -> bool {
        let mut slot = self.search.lock();
        match &*slot {
            Search::None if self.pool.is_shutdown() => return false,
            Search::None => {}
            Search::Pending { .. } | Search::Found(..) => return true,
            Search::Closed => return false,
        }
        let ticket: Arc<dyn SearchWaiter> = Arc::new(SearchTicket(Arc::downgrade(self)));
        // Under the lock: whoever finds the search pending comes behind it in
        // the ring.
        if !engine.watch(&self.pv_name, Arc::downgrade(&ticket), entry) {
            return false;
        }
        *slot = Search::Pending { ticket, op_waits };
        true
    }

    /// Where the channel's next search enters the ring: as its first or a
    /// later one.
    fn ring_entry(&self) -> Entry {
        if self.searched_before.load(Ordering::Relaxed) {
            Entry::Reason(SearchReason::Reconnect)
        } else {
            Entry::Reason(SearchReason::Initial)
        }
    }

    /// Takes the transition lock to move the channel on.
    async fn resolving(self: &Arc<Self>) -> Resolving {
        Resolving {
            ch: Arc::downgrade(self),
            _lock: Arc::clone(&self.transition_lock).lock_owned().await,
        }
    }

    /// The engine's answer to the channel's search `ticket`: an op waiting on
    /// it takes it, otherwise the act task starts with it, as pvxs moves a
    /// channel to connecting on the reply (`client.cpp:926-936`).
    fn found(self: &Arc<Self>, ticket: &SearchTicket, hit: SearchHit) {
        self.searched_before.store(true, Ordering::Relaxed);
        let line = self.pool.line_to(&Candidate::from(&hit));
        let op_waits = {
            let mut slot = self.search.lock();
            let op_waits = match &*slot {
                Search::Pending {
                    ticket: t,
                    op_waits,
                } if std::ptr::addr_eq(Arc::as_ptr(t), ticket) => *op_waits,
                // A close since took it.
                _ => return,
            };
            *slot = Search::Found(hit, Coming::of(self, &line));
            op_waits
        };
        self.search_changed.notify_waiters();
        if !op_waits {
            self.spawn_act();
        }
    }

    /// The act task: the channel acts on an answer no op took. It holds the
    /// channel only weakly, as [`Self::attempt`] does.
    fn spawn_act(self: &Arc<Self>) {
        let ch = Arc::downgrade(self);
        let closed = self.closed.clone();
        self.reactor.spawn(async move {
            tokio::select! {
                biased;
                () = closed.cancelled() => {}
                () = Self::act_on_found(&ch) => {}
            }
        });
    }

    /// Acts on an answer no op took, as the op's own pass would have: an op
    /// that holds the transition lock to wait on it takes the answer itself.
    async fn act_on_found(ch: &std::sync::Weak<Self>) {
        let Some(lock) = ch.upgrade().map(|this| Arc::clone(&this.transition_lock)) else {
            return;
        };
        let _resolving = Resolving {
            ch: ch.clone(),
            _lock: lock.lock_owned().await,
        };
        let (candidate, _coming) = {
            let Some(this) = ch.upgrade() else {
                return;
            };
            // pvxs acts on a reply only for a channel still searching
            // (`client.cpp:926`): one bound since keeps its SID.
            if !matches!(this.live_or_unbind(), Ok(None)) {
                let mut slot = this.search.lock();
                if matches!(*slot, Search::Found(..)) {
                    *slot = Search::None;
                }
                return;
            }
            let mut slot = this.search.lock();
            let (hit, coming) = match std::mem::take(&mut *slot) {
                Search::Found(hit, coming) => (hit, coming),
                other => {
                    *slot = other;
                    return;
                }
            };
            if !matches!(this.resolver, Resolver::Search(_)) {
                return;
            }
            (Candidate::from(&hit), coming)
        };
        if let Ok(Attempt::Refused) = Self::attempt(ch, &[candidate], false).await
            && let Some(this) = ch.upgrade()
            && let Resolver::Search(engine) = &this.resolver
            && this.set_state(ChannelState::Searching).is_ok()
        {
            this.ensure_search(engine, Entry::Reason(SearchReason::CreateRefused), false);
        }
    }

    fn set_state(&self, new_state: ChannelState) -> PvaResult<()> {
        self.transition(self.state.write(), new_state)
    }

    /// Binds the SID the router registered on this channel's CREATE_CHANNEL
    /// reply, with `binding`, and enters `Active`, the only way in, returning
    /// the SID. It refuses a closed channel, and the channel is not created
    /// (`None`) if its circuit died or the SID ended since the reply, its bind
    /// included;
    /// `created` dropped unbound ends the SID on the server if it is still
    /// registered, as pvxs answers a reply for a channel no one holds
    /// (`clientconn.cpp:341-362`).
    fn activate(
        &self,
        created: CreatedSid,
        binding: Arc<Binding>,
        server: &Arc<ServerConn>,
        expected_guid: Option<[u8; 12]>,
    ) -> PvaResult<Option<u32>> {
        let mut state = self.state.write();
        match *state {
            ChannelState::Connecting => {}
            ChannelState::Closed => return Err(PvaError::Protocol("channel closed".into())),
            _ => return Err(PvaError::Protocol("channel left Connecting".into())),
        }
        let sid = created.sid();
        if !server.is_alive() || !created.bind() {
            return Ok(None);
        }
        // A bound channel leaves the ring, as pvxs drops one that is not
        // searching from its bucket (`client.cpp:1109-1112`). Before
        // `entered`, so the resolve of an end after it is not undone.
        *self.search.lock() = Search::None;
        if !self.link.entered(self, &binding) {
            return Ok(None);
        }
        *self.last_close_registration.lock() = Some(Bound {
            sid,
            server: server.clone(),
            binding: Arc::clone(&binding),
        });
        *state = ChannelState::Active {
            server: server.clone(),
            sid,
            expected_guid,
        };
        drop(state);
        self.state_changed.notify_waiters();
        Ok(Some(sid))
    }

    /// Ends the SID the channel holds on the server, if it holds one.
    fn release_binding(&self) {
        let held = self.last_close_registration.lock().take();
        if let Some(b) = held {
            b.server.release_channel(b.sid, self.cid, &b.binding);
        }
    }

    /// `state` is held across the whole transition so no reader is handed
    /// the old binding once its release has begun.
    ///
    /// `Closed` is terminal: leaving it is refused. A held SID ends only by
    /// name ([`Self::unbind`]) or as the channel closes, so a transition from
    /// a stale view cannot end a SID bound since; [`Self::activate`] is the
    /// only way into `Active`.
    fn transition(
        &self,
        mut state: parking_lot::RwLockWriteGuard<'_, ChannelState>,
        new_state: ChannelState,
    ) -> PvaResult<()> {
        if matches!(*state, ChannelState::Closed) && !matches!(new_state, ChannelState::Closed) {
            return Err(PvaError::Protocol("channel closed".into()));
        }
        match (&*state, &new_state) {
            (_, ChannelState::Active { .. }) => {
                return Err(PvaError::Protocol(
                    "a channel binds only in activate".into(),
                ));
            }
            (ChannelState::Active { .. }, ChannelState::Searching | ChannelState::Connecting) => {
                return Err(PvaError::Protocol("channel bound".into()));
            }
            _ => {}
        }

        self.release_binding();
        if let ChannelState::Closed = new_state {
            *self.search.lock() = Search::Closed;
            self.closed.cancel();
        }
        *state = new_state;
        drop(state);
        self.state_changed.notify_waiters();
        Ok(())
    }

    /// `ch`'s CREATE_CHANNEL on `server`, handing the channel back with the
    /// reply. The wait holds it only weakly.
    async fn create_channel(
        ch: &std::sync::Weak<Self>,
        server: &Arc<ServerConn>,
        attempting: &Attempting,
    ) -> PvaResult<(Arc<Self>, CreatedSid, Arc<Binding>)> {
        use crate::codec::PvaCodec;

        let (binding, mut waiter, waits, late) = {
            let this = ch.upgrade().ok_or_else(channel_closed)?;
            let big_endian = matches!(server.byte_order(), crate::proto::ByteOrder::Big);
            let codec = PvaCodec { big_endian };
            let req = codec.build_create_channel(this.cid, &this.pv_name);

            // The router decodes the reply, counts it and registers its SID.
            let binding = Binding::of(&this);
            let waiter = server.register_cid_waiter(this.cid, &this.stats, &binding);
            // pvxs counts the request and its reply against the channel before
            // it has a SID (clientconn.cpp:113, :366).
            let req_len = req.len() as u64;
            let (late, waits) = attempting.create(server, req)?;
            this.stats.count_tx(req_len);
            let late = late.saturating_sub(server.line().creating_for());
            (binding, waiter, waits, deadline_from_now(late))
        };

        // The channel creates until the reply comes, as in pvxs
        // (`clientconn.cpp:341-400`); only the channel's close ends the wait
        // early. A dropped waiter means the circuit went down mid-create.
        let mut reply = timeout_at(late, &mut waiter).await;
        if reply.is_err() {
            let place = attempting.late();
            if let (Some(number), Some(due)) = (place, waits) {
                reply = timeout_at(due, &mut waiter).await;
                if reply.is_err() {
                    server.pass_create(number);
                }
            }
        }
        let reply = match reply {
            Ok(reply) => reply,
            Err(_) => waiter.await,
        };
        let reply = reply.map_err(|_| PvaError::Disconnected)?;
        let this = ch.upgrade().ok_or_else(channel_closed)?;
        match reply {
            CreateReply::Created(created) => Ok((this, created, binding)),
            CreateReply::Refused(status) => Err(PvaError::Protocol(format!(
                "create_channel({}) failed: {:?}",
                this.pv_name, status
            ))),
        }
    }

    /// Registers `connector` (pvxs `ConnectBuilder::exec`,
    /// `client.cpp:268-283`): it is told the channel's state now and then each
    /// edge, and the channel resolves itself while it is unbound and has
    /// connectors. Returns the callback thread its edges run on, or fails if
    /// that cannot start.
    pub(crate) fn add_connector(
        self: &Arc<Self>,
        connector: &Arc<Connector>,
    ) -> PvaResult<Arc<ClientThread>> {
        let callbacks = self.callbacks()?;
        let mut c = self.link.connectors.lock();
        self.pool
            .watched
            .lock()
            .insert(self.cid, ChannelRef::new(self));
        c.channel = ChannelRef::new(self);
        connector.first(c.bound.is_some());
        c.list.push(Arc::clone(connector));
        self.deliver(connector);
        if c.bound.is_none() {
            c.resolve(self);
        }
        Ok(callbacks)
    }

    /// pvxs `~ConnectImpl` (`client.cpp:255-267`): no edge is recorded for
    /// `connector` after this, and the channel stops resolving itself once its
    /// last connector goes.
    pub(crate) fn remove_connector(&self, connector: &Arc<Connector>) {
        let mut c = self.link.connectors.lock();
        c.list.retain(|k| !Arc::ptr_eq(k, connector));
        if c.list.is_empty() {
            self.pool.watched.lock().remove(&self.cid);
            if let Some((_, resolving)) = c.resolving.take() {
                resolving.abort();
            }
        }
    }

    /// Runs `connector` on the client's callback thread with the client's
    /// runtime entered, as its monitor drains run, so a callback can use it.
    fn deliver(&self, connector: &Arc<Connector>) {
        // add_connector started the thread; none is left once the client
        // closed, which told every connector first.
        let Ok(callbacks) = self.pool.callbacks() else {
            return;
        };
        let connector = Arc::clone(connector);
        let work = callbacks.work();
        drop(callbacks.spawn(&self.reactor, async move {
            connector.trailed().await;
            connector.run(|| work.callback_returned());
        }));
    }

    /// Wait until the channel transitions out of its current `Active` state
    /// (i.e. the `ServerConn` died OR the server sent CMD_DESTROY_CHANNEL
    /// for our SID). Used by monitor loops to drive reconnect.
    pub async fn wait_until_inactive(&self) {
        self.watch(|| (!self.is_active()).then_some(())).await
    }

    /// Runs `lost` whenever the channel is seen with no server
    /// ([`Self::is_found`]). A server that is back before this task runs is
    /// not seen as lost.
    pub(crate) async fn watch_lost(&self, mut lost: impl FnMut()) -> std::convert::Infallible {
        self.watch(|| {
            if !self.is_found() {
                lost();
            }
            None
        })
        .await
    }

    /// `seen` of the channel's state, again after each change of it, until it
    /// is `Some`.
    async fn watch<T>(&self, mut seen: impl FnMut() -> Option<T>) -> T {
        loop {
            let state_n = self.state_changed.notified();
            let destroyed_n = self.link.ended.notified();
            tokio::pin!(state_n);
            tokio::pin!(destroyed_n);
            // enable() registers the waiter eagerly, so a notify_waiters
            // that fires between the recheck and the await is captured.
            // Without it, a state transition firing in that window
            // leaves this loop blocked until the next transition.
            state_n.as_mut().enable();
            destroyed_n.as_mut().enable();
            if let Some(seen) = seen() {
                return seen;
            }
            tokio::select! {
                _ = state_n => {}
                _ = destroyed_n => {}
            }
        }
    }
}

#[cfg(test)]
impl Channel {
    pub(crate) fn holdoff_armed(&self) -> bool {
        self.hold.lock().is_some()
    }

    /// Whether its server is found and its CREATE_CHANNEL still to be made.
    pub(crate) fn is_to_create(&self) -> bool {
        self.link.owed.lock().is_to_create()
    }

    /// Answers its search with `hit`: false if none is in the ring.
    pub(crate) fn answer_search(&self, hit: &SearchHit) -> bool {
        let ticket = match &*self.search.lock() {
            Search::Pending { ticket, .. } => ticket.clone(),
            _ => return false,
        };
        ticket.found(hit.clone());
        true
    }

    /// Whether it ever made a CREATE_CHANNEL, which may wait its turn.
    pub(crate) fn has_made_create(&self) -> bool {
        self.stats.tx() > 0
    }
}

// Used by tests / external code that wants to inspect throttle status.
impl Channel {
    pub fn beacon_tracker(&self) -> Option<Arc<BeaconTracker>> {
        match &self.resolver {
            Resolver::Search(engine) => Some(engine.beacons.clone()),
            Resolver::Direct(_) => None,
        }
    }
}

/// Refused thread starts, for the tests of what a client does when one of
/// its threads cannot start.
#[cfg(all(test, target_os = "linux"))]
pub(crate) mod thread_limit {
    /// Refuses every thread start of this process while it lives, through
    /// `RLIMIT_NPROC`, which Linux counts threads against.
    pub(crate) struct NoThreads(libc::rlimit);

    impl NoThreads {
        pub(crate) fn new() -> Self {
            assert_ne!(
                unsafe { libc::geteuid() },
                0,
                "root bypasses RLIMIT_NPROC, so no thread start can be refused"
            );
            let mut was = libc::rlimit {
                rlim_cur: 0,
                rlim_max: 0,
            };
            assert_eq!(unsafe { libc::getrlimit(libc::RLIMIT_NPROC, &mut was) }, 0);
            let none = libc::rlimit {
                rlim_cur: 1,
                rlim_max: was.rlim_max,
            };
            assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_NPROC, &none) }, 0);
            Self(was)
        }
    }

    impl Drop for NoThreads {
        fn drop(&mut self) {
            unsafe { libc::setrlimit(libc::RLIMIT_NPROC, &self.0) };
        }
    }
}

/// Callbacks that take [`Self::STALLED`] together, but not one of them alone.
#[cfg(test)]
pub(crate) struct PacedCallbacks {
    /// When the last one returned, and the longest wait for one so far.
    returned: parking_lot::Mutex<(std::time::Instant, std::time::Duration)>,
}

#[cfg(test)]
impl PacedCallbacks {
    pub(crate) const COUNT: usize = 25;
    const STALLED: std::time::Duration = std::time::Duration::from_secs(2);

    pub(crate) fn new() -> Arc<Self> {
        Arc::new(Self {
            returned: parking_lot::Mutex::new((std::time::Instant::now(), Default::default())),
        })
    }

    pub(crate) fn callback(&self) {
        // absence-window: the sync giving up on COUNT of these.
        std::thread::sleep(std::time::Duration::from_millis(100));
        let mut returned = self.returned.lock();
        let now = std::time::Instant::now();
        *returned = (now, returned.1.max(now - returned.0));
    }

    fn longest_wait(&self) -> std::time::Duration {
        let (last, longest) = *self.returned.lock();
        longest.max(last.elapsed())
    }

    /// Syncs `pool` until its callbacks have ended. A starved thread can hold
    /// one up for `STALLED`, and the sync is then right to give up. Half of it
    /// is asked for: the thread may stop between noting a return here and
    /// telling the sync, which splits the wait in two.
    pub(crate) fn sync(&self, pool: &ConnectionPool, whose: &str) {
        if !pool.sync_callbacks(Self::STALLED) {
            let longest = self.longest_wait();
            assert!(
                longest >= Self::STALLED / 2,
                "gave up on {whose}, whose callbacks returned within {longest:?}"
            );
            assert!(
                pool.sync_callbacks(fact_budget::FACT_BUDGET),
                "{whose} never ended"
            );
        }
    }
}

#[cfg(all(test, tokio_backend))]
impl Channel {
    /// The channel waits in the search ring.
    pub(crate) fn is_searched(&self) -> bool {
        matches!(&*self.search.lock(), Search::Pending { .. })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::SocketAddr;

    /// One poll of `f`: its output, or `None` while it is pending.
    async fn futures_poll_once<F: std::future::Future + Unpin>(mut f: F) -> Option<F::Output> {
        std::future::poll_fn(|cx| {
            std::task::Poll::Ready(match std::pin::Pin::new(&mut f).poll(cx) {
                std::task::Poll::Ready(v) => Some(v),
                std::task::Poll::Pending => None,
            })
        })
        .await
    }

    /// Must be called from an async test body: a `Channel` holds the executor
    /// its search and operation tasks are spawned on, so one built off an
    /// executor is a shape `PvaClient` cannot produce.
    fn make_channel() -> Channel {
        let pool = ConnectionPool::new();
        let addr: std::net::SocketAddr = "127.0.0.1:5075".parse().unwrap();
        Channel::new_direct(
            crate::test_reactor(),
            "TEST:PV".into(),
            "u".into(),
            "h".into(),
            std::time::Duration::from_secs(40),
            pool,
            addr,
        )
    }

    /// One case per (failure class, resolver kind) boundary, because the
    /// resolver kind picks which pvxs mechanism paces the retry — the search
    /// ring (src/client.cpp:156-165) or the circuit's reconnect timer
    /// (clientconn.cpp:26-32) — and the two carry different durations.
    #[test]
    fn reconnect_holdoff_matches_pvxs_failure_classes() {
        // Searched, Connecting-stage TCP failure → the 10-bucket ring
        // placement.
        assert_eq!(
            reconnect_holdoff(Some(FailureClass::Connect), false),
            Some(Holdoff::Ring)
        );
        // Direct, same failure → the circuit's flat 2 s holdoff. Ten seconds
        // here left a pinned client waiting out a search-ring bucket count on
        // a channel with no ring, so it kept sleeping through a server that
        // had already restarted.
        assert_eq!(
            reconnect_holdoff(Some(FailureClass::Connect), true),
            Some(Holdoff::Wait(DIRECT_RECONNECT_HOLDOFF))
        );
        assert_eq!(DIRECT_RECONNECT_HOLDOFF, std::time::Duration::from_secs(2));
        // Searched CREATE_CHANNEL refusal → no holdoff (re-enter the
        // current search bucket; the ≤1 s ring tick paces the re-search).
        assert_eq!(
            reconnect_holdoff(Some(FailureClass::CreateRefusal), false),
            None
        );
        // Direct CREATE_CHANNEL refusal → the same 2 s: pvxs's "retry on
        // reconnect" never comes on a circuit that stays up.
        assert_eq!(
            reconnect_holdoff(Some(FailureClass::CreateRefusal), true),
            Some(Holdoff::Wait(DIRECT_RECONNECT_HOLDOFF))
        );
        // Circuit lost while Creating → no ring holdoff when searched, the
        // circuit's 2 s when direct (src/client.cpp:166-168, :219-223).
        assert_eq!(
            reconnect_holdoff(Some(FailureClass::CircuitLost), false),
            None
        );
        assert_eq!(
            reconnect_holdoff(Some(FailureClass::CircuitLost), true),
            Some(Holdoff::Wait(DIRECT_RECONNECT_HOLDOFF))
        );
        // No classified failure → the conservative searched default.
        assert_eq!(reconnect_holdoff(None, false), Some(Holdoff::Ring));
        // A dial this process could not make → the ring when searched, its
        // own wait and not the server's 2 s when direct.
        assert_eq!(
            reconnect_holdoff(Some(FailureClass::Local), false),
            Some(Holdoff::Ring)
        );
        assert_eq!(
            reconnect_holdoff(Some(FailureClass::Local), true),
            Some(Holdoff::Wait(LOCAL_FAILURE_HOLDOFF))
        );
    }

    /// A dial failure is the server's unless the dial says this process
    /// could not make it.
    #[test]
    fn a_dial_this_process_could_not_make_is_no_servers_failure() {
        assert_eq!(
            dial_failure_class(&PvaError::ResourceExhausted("cannot dial".into())),
            FailureClass::Local
        );
        for e in [
            PvaError::Io(std::io::ErrorKind::ConnectionRefused.into()),
            PvaError::Timeout,
            PvaError::Protocol("handshake".into()),
        ] {
            assert_eq!(dial_failure_class(&e), FailureClass::Connect, "{e}");
        }
    }

    #[test]
    fn refusal_reenters_search_only_for_pure_searched_create_refusal() {
        // Searched channel, every candidate refused CREATE → re-enter the
        // search ring (pvxs sets state=Searching, re-pushes into the bucket).
        assert!(refusal_reenters_search(
            Some(FailureClass::CreateRefusal),
            false,
            false
        ));
        // Direct channel refusal → no search ring; surface with holdoff.
        assert!(!refusal_reenters_search(
            Some(FailureClass::CreateRefusal),
            false,
            true
        ));
        // A Connecting-stage TCP failure anywhere in the batch → keep the
        // 10-bucket reconnect holdoff, do NOT hot-retry an unreachable addr.
        assert!(!refusal_reenters_search(
            Some(FailureClass::CreateRefusal),
            true,
            false
        ));
        assert!(!refusal_reenters_search(
            Some(FailureClass::Connect),
            true,
            false
        ));
        // No classified failure (empty candidate set already returned) →
        // not a refusal, do not loop.
        assert!(!refusal_reenters_search(None, false, false));
    }

    /// `close()` must route through `set_state` so the SID-close
    /// hook (`ServerConn::router.by_sid_close`) is unregistered when
    /// leaving Active. A direct `state.write()` would leak the entry
    /// until the connection itself dies.
    // `async` because `make_channel` reads the executor a `Channel` spawns
    // its ops on.
    #[epics_macros_rs::epics_test]
    async fn close_transitions_to_closed_via_set_state() {
        let ch = Arc::new(make_channel());
        assert!(matches!(*ch.state.read(), ChannelState::Idle));
        ch.close();
        assert!(matches!(*ch.state.read(), ChannelState::Closed));
        // ensure_active should now error.
        let res = ch.ensure_active().await;
        assert!(matches!(
            res,
            Err(PvaError::Protocol(ref m)) if m.contains("closed")
        ));
    }

    #[epics_macros_rs::epics_test]
    async fn disconnect_leaves_a_closed_channel_closed() {
        let ch = make_channel();
        ch.close();
        ch.disconnect();
        assert!(matches!(*ch.state.read(), ChannelState::Closed));
    }

    /// pvxs 4d12da87205e — `ConnectionPool::clear` (called by
    /// `PvaClient::close`) must flip the shutdown flag so subsequent
    /// reconnect paths reject. Otherwise tearing down an in-flight
    /// operation can re-spawn fresh TCP dials to name-servers.
    #[test]
    fn connection_pool_clear_marks_shutdown() {
        let pool = ConnectionPool::new();
        assert!(!pool.is_shutdown());
        pool.clear();
        assert!(pool.is_shutdown());
    }

    /// `is_shutdown` is sticky — a fresh pool that has never been
    /// cleared returns false.
    #[test]
    fn connection_pool_fresh_is_not_shutdown() {
        let pool = ConnectionPool::new();
        assert!(!pool.is_shutdown());
    }

    /// The sync waits for a task that takes several turns of the thread, one
    /// released with its client included; gives up on one that blocks, also
    /// once the client has let go of the thread; and on the thread itself does
    /// not wait.
    #[epics_macros_rs::epics_test]
    async fn sync_callbacks_waits_for_the_tasks_to_end_unless_one_blocks() {
        use fact_budget::FACT_BUDGET;
        use std::time::Duration;

        let pool = ConnectionPool::new();
        assert!(pool.sync_callbacks(Duration::ZERO), "no thread was started");
        let thread = pool.callbacks().unwrap();
        let reactor = crate::test_reactor();

        let ended = Arc::new(AtomicBool::new(false));
        drop(thread.spawn(&reactor, {
            let (pool, ended) = (Arc::clone(&pool), Arc::clone(&ended));
            async move {
                for _ in 0..100 {
                    epics_base_rs::runtime::task::yield_now().await;
                }
                assert!(pool.sync_callbacks(Duration::ZERO), "on the thread itself");
                ended.store(true, Ordering::SeqCst);
            }
        }));
        assert!(pool.sync_callbacks(FACT_BUDGET));
        assert!(ended.load(Ordering::SeqCst), "the task had not ended");

        let (release, held) = std::sync::mpsc::channel::<()>();
        drop(thread.spawn(&reactor, async move {
            let _ = held.recv();
        }));
        assert!(!pool.sync_callbacks(Duration::from_millis(10)));
        drop(thread);
        pool.release_threads();
        assert!(!pool.sync_callbacks(Duration::from_millis(10)));
        drop(release);
        assert!(pool.sync_callbacks(FACT_BUDGET));
    }

    /// The sync does not give up while callbacks return, however long they
    /// take in all: those of a task, and those of one run of a connector.
    #[epics_macros_rs::epics_test]
    async fn sync_callbacks_waits_while_callbacks_return() {
        use std::time::Duration;

        let of_a_task = ConnectionPool::new();
        let task_paced = PacedCallbacks::new();
        drop(
            of_a_task
                .callbacks()
                .unwrap()
                .spawn(&crate::test_reactor(), {
                    let paced = Arc::clone(&task_paced);
                    async move {
                        for _ in 0..PacedCallbacks::COUNT {
                            paced.callback();
                            epics_base_rs::runtime::task::yield_now().await;
                        }
                    }
                }),
        );
        let of_a_connector = ConnectionPool::new();
        let ch = Channel::new_direct(
            crate::test_reactor(),
            "SLOW:CALLBACKS:PV".into(),
            "u".into(),
            "h".into(),
            Duration::from_secs(40),
            of_a_connector.clone(),
            "127.0.0.1:1".parse().unwrap(),
        );
        ch.pool.callbacks().unwrap();
        let connector_paced = PacedCallbacks::new();
        let callback = || -> Box<dyn Fn() + Send + Sync> {
            let paced = Arc::clone(&connector_paced);
            Box::new(move || paced.callback())
        };
        let connector = Connector::new(Some(callback()), Some(callback()));
        connector.first(false);
        for edge in 1..PacedCallbacks::COUNT {
            assert!(connector.edge(edge % 2 == 1, FencePoint::default()));
        }
        ch.deliver(&Arc::new(connector));

        std::thread::scope(|s| {
            s.spawn(|| task_paced.sync(&of_a_task, "a task"));
            s.spawn(|| connector_paced.sync(&of_a_connector, "a connector"));
        });
    }

    /// A forced-server channel that loses its bound circuit waits out the
    /// reconnect holdoff before it dials again, rather than at once.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_lost_bound_circuit_arms_the_direct_holdoff() {
        use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add("LOST:PV", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let ch = Arc::new(Channel::new_direct(
            crate::test_reactor(),
            "LOST:PV".into(),
            "u".into(),
            "h".into(),
            fact_budget::FACT_BUDGET,
            ConnectionPool::new(),
            server.tcp_addr(),
        ));
        let (conn, _) = ch.ensure_active().await.expect("bound");
        assert!(!ch.holdoff_armed());
        let lost = std::time::Instant::now();
        conn.close();
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, ch.ensure_active())
            .await
            .expect("never dialed again")
            .expect("the redial failed");
        assert!(
            lost.elapsed() >= DIRECT_RECONNECT_HOLDOFF,
            "dialed again {:?} after losing its circuit",
            lost.elapsed()
        );
    }

    /// `invalidate` drops only the circuit it is handed: one bound to an
    /// older circuit at the same address leaves the newer pooled one alone.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn invalidate_keeps_a_newer_circuit_at_the_same_address() {
        use crate::server_native::{PvaServer, SharedSource};
        let server =
            PvaServer::isolated(Arc::new(SharedSource::new())).expect("test PVA server must start");
        let addr = server.tcp_addr();
        let pool = ConnectionPool::new();
        let reactor = crate::test_reactor();
        let dial = || pool.get_or_connect(&reactor, addr, b"u", b"h", fact_budget::FACT_BUDGET);
        let old = dial().await.expect("first circuit");
        pool.invalidate(&old);
        let new = dial().await.expect("second circuit");
        assert!(!Arc::ptr_eq(&old, &new), "the first was invalidated");
        pool.invalidate(&old);
        let pooled = dial().await.expect("pooled circuit");
        assert!(
            Arc::ptr_eq(&pooled, &new),
            "the older circuit's invalidate evicted the newer one"
        );
    }

    /// A fresh channel's initial search must NOT
    /// fail with "no servers found" at the 200 ms `MULTI_SERVER_WINDOW`:
    /// `ensure_active` stays pending until a SEARCH_RESPONSE arrives or the
    /// caller's operation-level timeout fires, so the failure lands at the
    /// *operation* timeout.
    ///
    /// Companion to `search_engine::reconnect_find_does_not_complete_without_response`,
    /// which guards the same invariant for the `Reconnect` reason at the
    /// engine layer; this guards the `Initial` reason at the
    /// `ensure_active` layer where the cap actually lived.
    // Drives a search that never resolves and asserts the op-timeout owner
    // fires; the search engine's spawned tick `interval` now runs on the
    // reactor-less callback pool under `exec_backend` (§4.2 UDP search is
    // deferred). Reactor-dependent — gated out on the exec backend (stage
    // 3).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn initial_search_failure_is_owned_by_op_timeout_not_200ms() {
        use std::time::Duration;

        // Suppress real broadcast so no stray SEARCH on the LAN can be
        // answered and resolve the channel out from under the test.
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }
        let engine = crate::client_native::search_engine::SearchEngine::spawn(
            &crate::test_reactor(),
            Vec::new(),
            Vec::new(),
        )
        .await
        .expect("spawn engine");

        let op_timeout = Duration::from_millis(600);
        let ch = Arc::new(Channel::new(
            crate::test_reactor(),
            "PVAFR12:MISSING:PV".into(),
            "u".into(),
            "h".into(),
            Duration::from_secs(40),
            ConnectionPool::new(),
            engine,
        ));

        // Drive ensure_active under the operation-level timeout, exactly
        // as `ops_v2::ensure_active_with_op_timeout` does for one-shot ops.
        let started = std::time::Instant::now();
        let res = tokio::time::timeout(op_timeout, ch.ensure_active()).await;
        let elapsed = started.elapsed();

        // `ServerConn` is not `Debug`, so summarize the outcome by hand.
        let outcome = match &res {
            Ok(Ok((conn, sid))) => format!("resolved to {} (sid {sid})", conn.addr),
            Ok(Err(_)) => "inner error (e.g. \"no servers found\")".to_string(),
            Err(_) => "timed out — still pending".to_string(),
        };

        // find() stays pending, so the outer timeout owns the failure at
        // ~op_timeout.
        assert!(
            res.is_err(),
            "ensure_active resolved before the op timeout — the 200 ms \
             MULTI_SERVER_WINDOW initial-search ceiling was reintroduced; \
             outcome: {outcome}"
        );
        assert!(
            elapsed >= op_timeout,
            "initial search bailed early (elapsed {elapsed:?} < op_timeout \
             {op_timeout:?}) — failure must be owned by the operation \
             timeout, not the 200 ms window"
        );
    }

    /// Callers racing on one `addr` share one dial: one TCP connection,
    /// and its failure fails every caller, none of which dials again
    /// after it. The probe listener accepts and never completes the PVA
    /// handshake, so the dial fails at `tcp_timeout`.
    #[tokio::test]
    async fn get_or_connect_single_flights_concurrent_callers() {
        use std::sync::atomic::AtomicUsize;
        use std::time::Duration;

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
            .await
            .expect("bind probe listener");
        let addr = listener.local_addr().expect("probe addr");

        let accepts = Arc::new(AtomicUsize::new(0));
        let accepts_srv = accepts.clone();
        // Accept loop: count every accepted connection, then hold the
        // socket so the client's handshake stalls until tcp_timeout.
        let _srv = tokio::spawn(async move {
            let mut held = Vec::new();
            while let Ok((sock, _)) = listener.accept().await {
                accepts_srv.fetch_add(1, Ordering::SeqCst);
                held.push(sock); // keep alive, never reply
            }
        });

        let pool = ConnectionPool::new();
        let tcp_timeout = Duration::from_millis(400);

        // Two concurrent callers for the SAME addr.
        let p1 = pool.clone();
        let c1 = tokio::spawn(async move {
            p1.get_or_connect(&crate::test_reactor(), addr, b"u", b"h", tcp_timeout)
                .await
        });
        let p2 = pool.clone();
        let c2 = tokio::spawn(async move {
            p2.get_or_connect(&crate::test_reactor(), addr, b"u", b"h", tcp_timeout)
                .await
        });

        let r1 = c1.await.expect("join c1");
        let r2 = c2.await.expect("join c2");
        assert!(r1.is_err(), "stalled handshake must fail");
        assert!(r2.is_err(), "stalled handshake must fail");
        assert_eq!(
            accepts.load(Ordering::SeqCst),
            1,
            "a caller dialed again after the dial it waited on failed"
        );
    }

    /// Panic-safety and no double dial under churn.
    ///
    /// 1. Panic-safety: if `ServerConn::connect` panics, the
    ///    `RemoveSlotOnDrop` RAII guard must still remove the gate slot
    ///    from `connecting` — otherwise the `Arc<Mutex<()>>` entry leaks
    ///    and every future caller for that addr serializes on a dead
    ///    gate. We can't make the real `connect` panic, so we drive the
    ///    gate-slot lifecycle directly: install a slot via the same
    ///    `entry().or_default()` path, then run a closure that panics
    ///    while a `RemoveSlotOnDrop` for that slot is live, and assert
    ///    the slot is gone afterwards.
    ///
    /// 2. No double-dial under churn: a late caller arriving after the
    ///    owning dialer removed its slot must observe the cached
    ///    connection on the re-check (or loop onto the current slot) —
    ///    never start a second concurrent dial. The serialization test
    ///    above already exercises the happy path; here we assert the
    ///    `connecting` map is empty once `get_or_connect` has returned,
    ///    i.e. the owning dialer's slot was removed (not leaked) after
    ///    publishing its failure.
    #[tokio::test]
    async fn gate_slot_removed_on_panic_and_after_dial() {
        use std::time::Duration;

        let pool = ConnectionPool::new();
        let at = |addr: &str| CircuitKey {
            addr: addr.parse().unwrap(),
            tls: false,
        };
        let key = at("127.0.0.1:5075");

        // --- (1) panic-safety ---------------------------------------
        // Install a gate slot exactly as `get_or_connect` does.
        let gate = {
            let mut g = pool.connecting.lock();
            g.entry(key).or_default().clone()
        };
        assert!(
            pool.connecting.lock().contains_key(&key),
            "slot must be present before the (panicking) dial"
        );
        // Run a closure that panics while a `RemoveSlotOnDrop` is live.
        let panicked = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _slot_guard = RemoveSlotOnDrop {
                pool: &pool,
                key,
                gate: &gate,
            };
            panic!("simulated ServerConn::connect panic");
        }));
        assert!(panicked.is_err(), "closure must have panicked");
        assert!(
            !pool.connecting.lock().contains_key(&key),
            "RAII guard must remove the gate slot even when the dial panics — \
             otherwise the slot leaks and future callers serialize on a dead gate"
        );

        // --- (2) no slot leak after a real (failed) dial ------------
        // A listener that accepts then stalls: the dial fails on
        // tcp_timeout. After `get_or_connect` returns, the `connecting`
        // map must be empty — the owning dialer removed its slot.
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
            .await
            .expect("bind probe listener");
        let probe_addr = listener.local_addr().expect("probe addr");
        let _srv = tokio::spawn(async move {
            let mut held = Vec::new();
            while let Ok((sock, _)) = listener.accept().await {
                held.push(sock); // keep alive, never reply
            }
        });

        let res = pool
            .get_or_connect(
                &crate::test_reactor(),
                probe_addr,
                b"u",
                b"h",
                Duration::from_millis(300),
            )
            .await;
        assert!(res.is_err(), "stalled handshake must fail");
        assert!(
            !pool
                .connecting
                .lock()
                .contains_key(&at(&probe_addr.to_string())),
            "the owning dialer must remove its gate slot after the dial \
             completes (success OR failure) — no churn-window leak"
        );
    }

    /// A close during a dial ends the circuit the dial then opens: `clear`
    /// did not find it in the pool.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_dial_that_a_close_overtakes_leaves_no_circuit() {
        let (_server, hit) = serve_one("CLOSED:DIAL:PV");
        let pool = ConnectionPool::new();
        let reactor = crate::test_reactor();
        let mut dial = Box::pin(pool.get_or_connect(
            &reactor,
            hit.server,
            b"u",
            b"h",
            fact_budget::FACT_BUDGET,
        ));
        assert!(
            futures_poll_once(dial.as_mut()).await.is_none(),
            "the dial ended before the close"
        );
        pool.clear();
        let dialed = dial.await.map(|conn| conn.is_alive());
        assert!(
            matches!(dialed, Err(PvaError::Protocol(ref m)) if m.contains("closed")),
            "{dialed:?}"
        );
        assert!(pool.inner.lock().is_empty(), "a closed pool kept a circuit");
    }

    /// One port serving both: what each answer named is what is dialled, and
    /// neither circuit is handed out for the other.
    #[cfg(all(tokio_backend, feature = "tls"))]
    #[tokio::test(flavor = "current_thread")]
    async fn a_servers_tls_circuit_is_not_its_plaintext_one() {
        let (server_tls, trusting) = super::super::server_conn::tests::localhost_tls();
        let (_server, hit) = serve_one_with_tls("BOTH:WAYS:PV", server_tls);
        let pool = ConnectionPool::new();
        pool.set_client_tls(ClientTls::Offered(Arc::new(trusting)));
        let reactor = crate::test_reactor();
        let dial = async |answered_tls| {
            let candidate = Candidate {
                addr: hit.server,
                guid: None,
                answered_tls,
            };
            let login = Arc::new(Login::own("u", "h"));
            pool.candidate(&reactor, &candidate, login, fact_budget::FACT_BUDGET)
                .await
                .unwrap()
        };
        let (plain, tls) = (dial(false).await, dial(true).await);
        assert_eq!((plain.is_tls(), tls.is_tls()), (false, true));
        assert!(Arc::ptr_eq(&plain, &dial(false).await));
        assert!(Arc::ptr_eq(&tls, &dial(true).await));

        pool.invalidate(&tls);
        assert!(Arc::ptr_eq(&plain, &dial(false).await));
        assert!(!Arc::ptr_eq(&tls, &dial(true).await));
    }

    /// Closing the client ends a channel's wait on its connect holdoff at
    /// once, not when the holdoff ends.
    #[epics_macros_rs::epics_test]
    async fn a_client_close_ends_the_holdoff_wait() {
        use fact_budget::FACT_BUDGET;

        let closed = named_port::HeldPort::closed_tcp();
        let client = crate::client_native::context::PvaClient::builder()
            .server_addr(SocketAddr::from(([127, 0, 0, 1], closed.port)))
            .timeout(FACT_BUDGET)
            .build();
        let ch = client.channel("HOLD:PV").await.unwrap();
        let active = ch.ensure_active();
        tokio::pin!(active);
        // A refused connect arms the holdoff, and the op waits it out.
        let tried = std::time::Instant::now();
        while !ch.holdoff_armed() {
            assert!(tried.elapsed() < FACT_BUDGET, "no connect was refused");
            assert!(
                futures_poll_once(active.as_mut()).await.is_none(),
                "the op ended at the refused connect"
            );
            epics_base_rs::runtime::task::yield_now().await;
        }
        let holdoff_end = ch.hold.lock().as_ref().expect("armed just above").until;
        assert!(
            futures_poll_once(active.as_mut()).await.is_none(),
            "a channel in its holdoff connected"
        );
        client.close();
        let got = epics_base_rs::runtime::task::timeout(FACT_BUDGET, active)
            .await
            .expect("the holdoff wait never ended");
        assert!(
            std::time::Instant::now() < holdoff_end,
            "the wait lasted the whole holdoff"
        );
        assert!(got.is_err());
    }

    /// Closing the client ends a search nobody answers, and the channel's
    /// search never goes out again.
    #[epics_macros_rs::epics_test]
    async fn a_client_close_ends_an_unanswered_search() {
        close_ends_an_unanswered_search(Held::OpWaits).await;
    }

    /// An op that gave up leaves the search to its channel, so the close
    /// still ends it.
    #[epics_macros_rs::epics_test]
    async fn a_client_close_ends_a_search_its_op_gave_up() {
        close_ends_an_unanswered_search(Held::OpGaveUp).await;
    }

    /// The close ends the search of a channel a handle holds outside the
    /// client's cache, which the close cannot reach.
    #[epics_macros_rs::epics_test]
    async fn a_client_close_ends_the_search_of_a_channel_outside_its_cache() {
        close_ends_an_unanswered_search(Held::HandleOutsideCache).await;
    }

    /// A channel a handle holds outside the client's cache, bound when the
    /// close ends its circuit, does not search again.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_client_close_leaves_a_bound_channel_outside_its_cache_unsearched() {
        close_ends_an_unanswered_search(Held::BoundOutsideCache).await;
    }

    /// What holds the search a client close ends.
    #[derive(Clone, Copy)]
    enum Held {
        OpWaits,
        OpGaveUp,
        HandleOutsideCache,
        #[cfg(tokio_backend)]
        BoundOutsideCache,
    }

    async fn close_ends_an_unanswered_search(held: Held) {
        use fact_budget::FACT_BUDGET;
        use std::cell::Cell;
        use std::time::Duration;

        const NAME: &str = "QUIET:SEARCH:PV";
        const CONTROL: &str = "QUIET:CONTROL:PV";
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        sink.set_nonblocking(true).unwrap();
        // Which of the two names the next search datagram carries.
        let next = async |remaining: Duration| {
            let deadline = epics_libcom_rs::runtime::task::deadline_from_now(remaining);
            let mut buf = [0u8; 2048];
            loop {
                if let Ok(len) = sink.recv(&mut buf) {
                    let has = |n: &str| buf[..len].windows(n.len()).any(|w| w == n.as_bytes());
                    return Some((has(NAME), has(CONTROL)));
                }
                if epics_libcom_rs::runtime::task::Instant::now() >= deadline {
                    return None;
                }
                epics_base_rs::runtime::task::sleep(Duration::from_millis(10)).await;
            }
        };
        let client = quiet_client(&sink);
        // Another client's search, started with the channel's and left
        // running by the close, paces the claim that the channel's ended.
        let control = quiet_client(&sink);
        let _control = control.connect(CONTROL).exec().await.unwrap();
        let (named, controls, late) = (Cell::new(false), Cell::new(0), Cell::new(false));
        #[cfg(tokio_backend)]
        let served = matches!(held, Held::BoundOutsideCache).then(|| serve_one(NAME));
        let (mut active, _handle) = match held {
            Held::OpWaits | Held::OpGaveUp => {
                let ch = client.channel(NAME).await.unwrap();
                let mut active = Box::pin(async move { ch.ensure_active().await });
                assert!(futures_poll_once(active.as_mut()).await.is_none());
                (Some(active), None)
            }
            Held::HandleOutsideCache => {
                let handle = client.connect(NAME).exec().await.unwrap();
                client
                    .cache_clear_action(NAME, crate::client_native::context::CacheAction::Drop)
                    .await;
                (None, Some(handle))
            }
            #[cfg(tokio_backend)]
            Held::BoundOutsideCache => {
                let hit = served.as_ref().unwrap().1.clone();
                let handle = client.connect(NAME).exec().await.unwrap();
                let ch = client.channel(NAME).await.unwrap();
                pending_ticket(&ch).found(hit);
                epics_base_rs::runtime::task::timeout(FACT_BUDGET, ch.ensure_active())
                    .await
                    .expect("the channel never bound")
                    .unwrap();
                // It bound before its search left the engine.
                named.set(true);
                client
                    .cache_clear_action(NAME, crate::client_native::context::CacheAction::Drop)
                    .await;
                (None, Some(handle))
            }
        };
        let unsent = named.get();
        fact_budget::barrier::until_async(
            "the first searches",
            |_| false,
            |&(name, control)| {
                named.set(named.get() || name);
                controls.set(controls.get() + usize::from(control));
                named.get() && controls.get() > 0
            },
            next,
        )
        .await;

        match held {
            Held::OpWaits => {
                client.close();
                let got =
                    epics_base_rs::runtime::task::timeout(FACT_BUDGET, active.take().unwrap())
                        .await
                        .expect("the search outlived the close");
                assert!(got.is_err());
            }
            Held::OpGaveUp => {
                drop(active.take());
                client.close();
            }
            Held::HandleOutsideCache => client.close(),
            #[cfg(tokio_backend)]
            Held::BoundOutsideCache => client.close(),
        }
        // Those sent before the close. One more may be on its way out.
        while sink.recv(&mut [0; 2048]).is_ok() {}
        controls.set(0);
        fact_budget::barrier::until_async(
            "the closed client's search ending",
            |&(name, _)| name && (unsent || late.replace(true)),
            |&(_, control)| {
                controls.set(controls.get() + usize::from(control));
                controls.get() >= 3
            },
            next,
        )
        .await;
    }

    /// A search answer that arrives with no op waiting moves the channel on
    /// at once, as pvxs connects on the reply (`client.cpp:926-936`): the
    /// channel connects by itself, and when that server dies the next op
    /// searches again within a tick, not after the holdoff a stale address
    /// would cost.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_answer_no_op_waits_for_connects_the_channel() {
        use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
        use crate::server_native::blocking::{BlockingPvaServer, bind_udp_search};
        use crate::server_native::{PvaServerConfig, SharedPV, SharedSource};
        use fact_budget::FACT_BUDGET;
        use std::net::{Ipv4Addr, SocketAddrV4};
        use std::time::Duration;

        const NAME: &str = "LATE:ANSWER:PV";
        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add(NAME, pv);
        let config = PvaServerConfig::isolated();
        // Bound now, served only once the first op has given up: its SEARCH
        // waits in the socket, and the answer comes with no op waiting.
        let search = bind_udp_search(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0), &config).unwrap();
        let search_port = search.local_addr().unwrap().port();
        let server = Arc::new(
            BlockingPvaServer::bind((Ipv4Addr::LOCALHOST, 0), Arc::new(source), config).unwrap(),
        );
        let reactor = Reactor::current().unwrap();
        let searching = reactor.clone();
        let serving = server.clone();
        std::thread::spawn(move || serving.serve(&reactor, || true));
        // A second search destination, to see when the channel searches.
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        // How long until the channel's next SEARCH reaches the sink.
        let next_search = |sink: std::net::UdpSocket| {
            tokio::task::spawn_blocking(move || {
                let start = std::time::Instant::now();
                let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
                let mut buf = [0u8; 2048];
                loop {
                    let remaining = deadline.saturating_duration_since(std::time::Instant::now());
                    assert!(!remaining.is_zero(), "the channel never searched");
                    sink.set_read_timeout(Some(remaining)).unwrap();
                    if let Ok(n) = sink.recv(&mut buf)
                        && buf[..n].windows(NAME.len()).any(|w| w == NAME.as_bytes())
                    {
                        return start.elapsed();
                    }
                }
            })
        };
        let beacon = named_port::HeldPort::udp();
        let client = crate::client_native::context::PvaClient::builder()
            .auto_addr_list(false)
            .addr_list(vec![
                crate::config::Endpoint::parse("127.0.0.1", search_port).unwrap(),
                crate::config::Endpoint::from(sink.local_addr().unwrap()),
            ])
            .broadcast_port(beacon.port)
            .timeout(FACT_BUDGET)
            .build();
        let ch = client.channel(NAME).await.unwrap();

        // The first op gives up once its SEARCH is out, unanswered.
        let first = tokio::spawn({
            let ch = ch.clone();
            async move { ch.ensure_active().await }
        });
        next_search(sink.try_clone().unwrap()).await.unwrap();
        first.abort();
        let _ = first.await;
        assert!(!ch.is_active(), "connected with nothing answering");
        let answering = server.clone();
        std::thread::spawn(move || answering.serve_udp_search(search, &searching));
        let start = std::time::Instant::now();
        while !ch.is_active() {
            assert!(
                start.elapsed() < FACT_BUDGET,
                "the answer was left for a later op"
            );
            tokio::time::sleep(Duration::from_millis(10)).await;
        }

        server.shutdown();
        while ch.is_active() {
            assert!(
                start.elapsed() < FACT_BUDGET,
                "the circuit outlived its server"
            );
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        // The SEARCHes the channel sent before its answer, all queued by now.
        sink.set_nonblocking(true).unwrap();
        while sink.recv(&mut [0u8; 2048]).is_ok() {}
        sink.set_nonblocking(false).unwrap();
        let next = tokio::spawn({
            let ch = ch.clone();
            async move { ch.ensure_active().await }
        });
        let after = next_search(sink).await.unwrap();
        next.abort();
        assert!(
            after < Duration::from_secs(3),
            "the next op searched again only after {after:?}, not before a \
             connect failure's holdoff"
        );
    }

    /// A server for `name` alone, and the hit a search for it would carry.
    #[cfg(tokio_backend)]
    fn serve_one(
        name: &str,
    ) -> (
        crate::server_native::PvaServer,
        super::super::search_engine::SearchHit,
    ) {
        serve_one_with(name, crate::server_native::PvaServerConfig::isolated())
    }

    /// [`serve_one`] from a server that takes TLS and plaintext on one port.
    #[cfg(all(tokio_backend, feature = "tls"))]
    fn serve_one_with_tls(
        name: &str,
        config: rustls::ServerConfig,
    ) -> (
        crate::server_native::PvaServer,
        super::super::search_engine::SearchHit,
    ) {
        let tls = crate::auth::TlsServerConfig {
            config: Arc::new(config),
            require_client_cert: false,
            trust_roots: Arc::new(rustls::RootCertStore::empty()),
        };
        let config = crate::server_native::PvaServerConfig {
            tls: Some(Arc::new(tls)),
            ..crate::server_native::PvaServerConfig::isolated()
        };
        serve_one_with(name, config)
    }

    #[cfg(tokio_backend)]
    fn serve_one_with(
        name: &str,
        config: crate::server_native::PvaServerConfig,
    ) -> (
        crate::server_native::PvaServer,
        super::super::search_engine::SearchHit,
    ) {
        serve(&[name], config)
    }

    #[cfg(tokio_backend)]
    fn serve(
        names: &[&str],
        config: crate::server_native::PvaServerConfig,
    ) -> (
        crate::server_native::PvaServer,
        super::super::search_engine::SearchHit,
    ) {
        use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        for name in names {
            source.add(*name, pv.clone());
        }
        let server = PvaServer::start(Arc::new(source), config).unwrap();
        let hit = super::super::search_engine::SearchHit {
            server: server.tcp_addr(),
            guid: [0; 12],
            proto: "tcp".into(),
            peer_version: crate::proto::PVA_VERSION,
        };
        (server, hit)
    }

    /// A closed client's threads end though a channel of it is still held,
    /// as an op holds its channel, as pvxs's context threads end with the
    /// context and not with its operations (`client.cpp:1385-1393`).
    #[epics_macros_rs::epics_test]
    async fn a_closed_client_releases_its_threads_while_a_channel_is_held() {
        const THREADS: &[&str] = if cfg!(exec_backend) {
            &["PVAC-cb", "PVACTASK"]
        } else {
            &["PVAC-cb"]
        };
        // A thread is in the report from when it runs, not from its start.
        async fn until_running(count: usize, otherwise: &str) {
            let start = std::time::Instant::now();
            while epics_base_rs::runtime::task::thread_report()
                .iter()
                .filter(|t| THREADS.contains(&t.name()))
                .count()
                != count
            {
                assert!(start.elapsed() < fact_budget::FACT_BUDGET, "{otherwise}");
                epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(10)).await;
            }
        }
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let held = client.channel("HELD:CHANNEL:PV").await.unwrap();
        until_running(THREADS.len(), "the client started no thread").await;
        client.close();
        drop(client);
        until_running(0, "a held channel kept the closed client's threads").await;
        drop(held);
    }

    /// A task parked on the callback thread as its client closes, as a
    /// monitor drain is, runs to its end, and the thread ends after it.
    #[epics_macros_rs::epics_test]
    async fn a_closed_client_keeps_its_callback_thread_for_a_task_on_it() {
        let callback_threads = || {
            epics_base_rs::runtime::task::thread_report()
                .into_iter()
                .filter(|t| t.name() == "PVAC-cb")
                .count()
        };
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel("PARKED:TASK:PV").await.unwrap();
        let (wake, parked) = tokio::sync::oneshot::channel::<()>();
        let task = ch.callbacks().unwrap().spawn(ch.reactor(), parked);
        client.close();
        drop(client);
        wake.send(()).unwrap();
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, task)
            .await
            .expect("the task never ended")
            .expect("the close cancelled a task on the callback thread")
            .unwrap();
        let start = std::time::Instant::now();
        while callback_threads() > 0 {
            assert!(
                start.elapsed() < fact_budget::FACT_BUDGET,
                "the callback thread outlived its last task"
            );
            epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(10)).await;
        }
        drop(ch);
    }

    /// A client whose searches go to `sink` alone, so only a test answers.
    fn quiet_client(sink: &std::net::UdpSocket) -> crate::client_native::context::PvaClient {
        crate::client_native::context::PvaClient::builder()
            .auto_addr_list(false)
            .addr_list(vec![crate::config::Endpoint::from(
                sink.local_addr().unwrap(),
            )])
            .timeout(fact_budget::FACT_BUDGET)
            .build()
    }

    /// A `close()` racing another returns only once the close's
    /// `on_disconnect` has run, as pvxs blocks every caller on the one close
    /// (`client.cpp:698-700`). The first is held closing the channel, whose
    /// circuit is out of the pool so that close is what tells the connect.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_close_racing_another_returns_after_its_on_disconnect() {
        use std::sync::atomic::AtomicUsize;
        const NAME: &str = "RACED:CLOSE:PV";
        let (_server, hit) = serve_one(NAME);
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel(NAME).await.unwrap();
        let downs = Arc::new(AtomicUsize::new(0));
        let (tx, mut connected) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let _handle = client
            .connect(NAME)
            .on_connect(move || {
                let _ = tx.send(());
            })
            .on_disconnect({
                let downs = downs.clone();
                move || {
                    downs.fetch_add(1, Ordering::SeqCst);
                }
            })
            .exec()
            .await
            .unwrap();
        pending_ticket(&ch).found(hit);
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, connected.recv())
            .await
            .expect("the connect never connected");
        let (circuit, _) = ch.try_get_active().unwrap();
        ch.pool.invalidate(&circuit);

        let held = ch.state.read();
        let first = std::thread::spawn({
            let client = client.clone();
            move || client.close()
        });
        let start = std::time::Instant::now();
        while !(ch.pool.is_shutdown() && ch.pool.watched.lock().is_empty()) {
            assert!(
                start.elapsed() < fact_budget::FACT_BUDGET,
                "the first close never took the channels"
            );
            std::thread::yield_now();
        }
        let (done, second_done) = std::sync::mpsc::channel();
        let second = std::thread::spawn({
            let (client, downs) = (client.clone(), downs.clone());
            move || {
                client.close();
                let _ = done.send(downs.load(Ordering::SeqCst));
            }
        });
        let early = second_done
            // absence-window: the second close returning while the first is held.
            .recv_timeout(std::time::Duration::from_millis(500))
            .ok();
        drop(held);
        first.join().unwrap();
        let seen = early.unwrap_or_else(|| second_done.recv().unwrap());
        second.join().unwrap();
        assert_eq!(
            seen, 2,
            "the second close returned before the close's on_disconnect ran"
        );
    }

    /// The ticket of `ch`'s search in the ring, which the engine answers.
    #[cfg(any(tokio_backend, target_os = "linux"))]
    fn pending_ticket(ch: &Channel) -> Arc<dyn SearchWaiter> {
        match &*ch.search.lock() {
            Search::Pending { ticket, .. } => ticket.clone(),
            _ => panic!("no search in the ring"),
        }
    }

    /// How a scripted server answers one CREATE_CHANNEL.
    #[cfg(tokio_backend)]
    #[derive(Clone, Copy)]
    enum CreateAnswer {
        /// With the channel's CID as its SID.
        Accept,
        Refuse,
        /// Closes the circuit.
        Drop,
        /// Leaves it unanswered, the circuit up.
        Never,
    }

    /// A server that validates every client and answers its CREATE_CHANNELs
    /// in turn from `answers`, then leaves the rest unanswered, telling the
    /// test each CID it reads.
    #[cfg(tokio_backend)]
    async fn scripted_creates(
        answers: Vec<CreateAnswer>,
    ) -> (
        SocketAddr,
        epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<u32>,
    ) {
        use crate::proto::{
            ByteOrder, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
            encode_string_into,
        };
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        const ORDER: ByteOrder = ByteOrder::Little;
        fn frame(cmd: Command, payload: Vec<u8>) -> Vec<u8> {
            let mut out = Vec::new();
            PvaHeader::application(true, ORDER, cmd.code(), payload.len() as u32)
                .write_into(&mut out);
            out.extend_from_slice(&payload);
            out
        }
        let u32_at = |p: &[u8], at: usize| u32::from_le_bytes(p[at..at + 4].try_into().unwrap());

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let (seen_tx, seen) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let answers = Arc::new(parking_lot::Mutex::new(
            answers
                .into_iter()
                .collect::<std::collections::VecDeque<_>>(),
        ));
        tokio::spawn(async move {
            while let Ok((mut sock, _)) = listener.accept().await {
                let (seen_tx, answers) = (seen_tx.clone(), answers.clone());
                tokio::spawn(async move {
                    let mut hello = Vec::new();
                    PvaHeader::control(true, ORDER, ControlCommand::SetByteOrder.code(), 0)
                        .write_into(&mut hello);
                    let mut p = Vec::new();
                    p.put_u32(0x10000, ORDER);
                    p.put_u16(32_767, ORDER);
                    encode_size_into(1, ORDER, &mut p);
                    encode_string_into("anonymous", ORDER, &mut p);
                    hello.extend(frame(Command::ConnectionValidation, p));
                    sock.write_all(&hello).await.unwrap();
                    let (mut buf, mut chunk) = (Vec::new(), [0u8; 4096]);
                    loop {
                        let n = sock.read(&mut chunk).await.unwrap_or(0);
                        if n == 0 {
                            return;
                        }
                        buf.extend_from_slice(&chunk[..n]);
                        while buf.len() >= 8 {
                            if buf[2] & 1 != 0 {
                                buf.drain(..8);
                                continue;
                            }
                            let len = u32_at(&buf, 4) as usize;
                            if buf.len() < 8 + len {
                                break;
                            }
                            let (cmd, payload) = (buf[3], buf[8..8 + len].to_vec());
                            buf.drain(..8 + len);
                            let reply = if cmd == Command::ConnectionValidation.code() {
                                frame(Command::ConnectionValidated, vec![0xFF])
                            } else if cmd == Command::CreateChannel.code() {
                                let cid = u32_at(&payload, 2);
                                let _ = seen_tx.send(cid);
                                let answer = answers.lock().pop_front();
                                let (sid, status) = match answer.unwrap_or(CreateAnswer::Never) {
                                    CreateAnswer::Accept => (cid, Status::ok()),
                                    CreateAnswer::Refuse => (0, Status::error("refused")),
                                    CreateAnswer::Drop => return,
                                    CreateAnswer::Never => continue,
                                };
                                let mut p = Vec::new();
                                p.put_u32(cid, ORDER);
                                p.put_u32(sid, ORDER);
                                status.write_into(ORDER, &mut p);
                                frame(Command::CreateChannel, p)
                            } else {
                                continue;
                            };
                            sock.write_all(&reply).await.unwrap();
                        }
                    }
                });
            }
        });
        (addr, seen)
    }

    /// A channel has a server from its search's answer on: through the
    /// attempt, bound or not, and while bound, with no moment between. One
    /// whose attempt was refused has none again, and its watcher is told.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_channel_has_a_server_from_the_answer_to_the_attempts_end() {
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);

        for (pv, op_waits) in [("FOUND:BY:OP:PV", true), ("FOUND:BY:ACT:PV", false)] {
            let (_server, hit) = serve_one(pv);
            let ch = client.channel(pv).await.unwrap();
            let _op = if op_waits {
                let ch = ch.clone();
                Some(tokio::spawn(
                    async move { ch.ensure_active().await.map(|_| ()) },
                ))
            } else {
                let Resolver::Search(engine) = &ch.resolver else {
                    unreachable!("the client searches")
                };
                assert!(ch.ensure_search(engine, ch.ring_entry(), false));
                None
            };
            assert!(!ch.is_found(), "{pv}: found with its search unanswered");
            answer_search(&ch, hit).await;
            assert!(ch.is_found(), "{pv}: not found by its answer");
            tokio::task::spawn_blocking(move || {
                let start = std::time::Instant::now();
                while !ch.is_active() {
                    assert!(ch.is_found(), "{pv}: not found on the way to its server");
                    assert!(start.elapsed() < fact_budget::FACT_BUDGET, "{pv}: unbound");
                }
            })
            .await
            .unwrap();
        }

        let (addr, mut creates) = scripted_creates(vec![CreateAnswer::Refuse]).await;
        let hit = super::super::search_engine::SearchHit {
            server: addr,
            guid: [0; 12],
            proto: "tcp".into(),
            peer_version: crate::proto::PVA_VERSION,
        };
        let ch = client.channel("FOUND:REFUSED:PV").await.unwrap();
        let _op = tokio::spawn({
            let ch = ch.clone();
            async move { ch.ensure_active().await.map(|_| ()) }
        });
        answer_search(&ch, hit).await;
        let (lost_tx, mut lost) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let _watch = tokio::spawn({
            let ch = ch.clone();
            async move { ch.watch_lost(|| lost_tx.send(()).unwrap()).await }
        });
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            creates.recv().await.expect("no CREATE_CHANNEL");
            lost.recv().await.expect("the watcher was not told");
        })
        .await
        .expect("a refused channel still has a server");
        assert!(!ch.is_found());
    }

    /// Waits for `ch`'s search to be in the ring, and answers it with `hit`.
    #[cfg(tokio_backend)]
    async fn answer_search(ch: &Channel, hit: super::super::search_engine::SearchHit) {
        let start = std::time::Instant::now();
        while !ch.answer_search(&hit) {
            assert!(
                start.elapsed() < fact_budget::FACT_BUDGET,
                "the channel never searched"
            );
            tokio::time::sleep(std::time::Duration::from_millis(5)).await;
        }
    }

    /// The search after a pass whose circuit was lost while creating rides
    /// the next tick, as pvxs re-searches such a channel in the current bucket
    /// (`client.cpp:166-168`, :211-213), though an earlier pass was refused.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_lost_create_after_a_refused_one_searches_on_the_next_tick() {
        const NAME: &str = "REFUSED:THEN:LOST:PV";
        let (addr, mut creates) =
            scripted_creates(vec![CreateAnswer::Refuse, CreateAnswer::Drop]).await;
        let hit = super::super::search_engine::SearchHit {
            server: addr,
            guid: [0; 12],
            proto: "tcp".into(),
            peer_version: crate::proto::PVA_VERSION,
        };
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel(NAME).await.unwrap();
        let _op = tokio::spawn({
            let ch = ch.clone();
            async move { ch.ensure_active().await.map(|_| ()) }
        });

        answer_search(&ch, hit.clone()).await;
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, creates.recv())
            .await
            .expect("no CREATE_CHANNEL")
            .unwrap();
        // The SEARCHes sent so far. The refused pass's re-search waits a ring
        // revolution out, and is answered before it goes.
        sink.set_nonblocking(true).unwrap();
        while sink.recv(&mut [0u8; 2048]).is_ok() {}
        sink.set_nonblocking(false).unwrap();
        answer_search(&ch, hit).await;
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, creates.recv())
            .await
            .expect("no second CREATE_CHANNEL")
            .unwrap();

        let start = std::time::Instant::now();
        let searched = tokio::task::spawn_blocking(move || {
            sink.set_read_timeout(Some(fact_budget::FACT_BUDGET))
                .unwrap();
            let mut buf = [0u8; 2048];
            loop {
                let n = sink.recv(&mut buf).expect("the channel never searched");
                if buf[..n].windows(NAME.len()).any(|w| w == NAME.as_bytes()) {
                    return;
                }
            }
        });
        searched.await.unwrap();
        assert!(
            start.elapsed() < std::time::Duration::from_secs(5),
            "the search after the lost circuit waited {:?}, a refusal's bucket",
            start.elapsed()
        );
    }

    /// A CREATE_CHANNEL its server never answers holds the channel only
    /// weakly, as pvxs `creatingByCID` does (`clientimpl.h:103`): once its op
    /// gives up, the cache sweep frees the channel, and the next op creates a
    /// fresh one.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn an_unanswered_create_leaves_the_channel_to_the_cache_sweep() {
        const NAME: &str = "UNANSWERED:CREATE:PV";
        let (addr, mut creates) = scripted_creates(Vec::new()).await;
        let hit = super::super::search_engine::SearchHit {
            server: addr,
            guid: [0; 12],
            proto: "tcp".into(),
            peer_version: crate::proto::PVA_VERSION,
        };
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);

        let ch = client.channel(NAME).await.unwrap();
        let op = tokio::spawn({
            let ch = ch.clone();
            async move { ch.ensure_active().await.map(|_| ()) }
        });
        answer_search(&ch, hit.clone()).await;
        let first = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, creates.recv())
            .await
            .expect("no CREATE_CHANNEL")
            .unwrap();
        op.abort();
        let _ = op.await;
        drop(ch);
        client
            .cache_clear_action(NAME, crate::client_native::context::CacheAction::Clean)
            .await;

        let ch = client.channel(NAME).await.unwrap();
        let _op = tokio::spawn({
            let ch = ch.clone();
            async move { ch.ensure_active().await.map(|_| ()) }
        });
        answer_search(&ch, hit).await;
        let second =
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, creates.recv())
                .await
                .expect("the next op sent no CREATE_CHANNEL: the unanswered one kept the channel")
                .unwrap();
        assert_ne!(first, second, "the next op reused the unanswered channel");
    }

    #[cfg(tokio_backend)]
    fn alive_tasks() -> usize {
        tokio::runtime::Handle::current()
            .metrics()
            .num_alive_tasks()
    }

    /// A search waits in the ring with no task, and an op waiting on it
    /// takes the answer itself, so the answer starts none either.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn an_answer_an_op_waits_for_starts_no_task() {
        const NAME: &str = "WAITED:ANSWER:PV";
        let (_server, hit) = serve_one(NAME);
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel(NAME).await.unwrap();

        // Current-thread: no task runs, or is reaped, between the counts.
        let before = alive_tasks();
        let mut op = Box::pin(ch.ensure_active());
        assert!(futures_poll_once(op.as_mut()).await.is_none());
        assert_eq!(alive_tasks(), before, "the search in the ring holds a task");
        pending_ticket(&ch).found(hit);
        assert_eq!(alive_tasks(), before, "the answer started a task");
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, op)
            .await
            .expect("the op never took its answer")
            .expect("the op connected nowhere");
    }

    /// The puts a channel owes have their place among those of the server's
    /// other channels from the answer on, whenever the channel's task runs,
    /// and none once the channel gives the answer up.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn an_answer_opens_the_place_of_the_puts_owed() {
        const NAME: &str = "OWING:ANSWER:PV";
        let (_server, hit) = serve_one(NAME);
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel(NAME).await.unwrap();
        let owed = OwedPut::new(crate::client_native::turns::next_order());
        owed.enter(&ch, std::time::Duration::from_secs(5));
        let mut op = Box::pin(ch.ensure_active());
        assert!(futures_poll_once(op.as_mut()).await.is_none());
        let line = ch.pool.line_to(&Candidate::from(&hit));
        assert_eq!(line.places().len(), 0);
        pending_ticket(&ch).found(hit);
        assert_eq!(line.places().len(), 1);
        ch.close();
        assert_eq!(line.places().len(), 0);
    }

    /// The last holder of a circuit ends it, and that end waits for the
    /// circuit's reader, which takes what the channel owes.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    async fn an_attempt_looks_its_circuit_up_outside_what_the_channel_owes() {
        const NAME: &str = "LOOKUP:OWING:PV";
        let (_server, hit) = serve_one(NAME);
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel(NAME).await.unwrap();
        let mut op = Box::pin(ch.ensure_active());
        assert!(futures_poll_once(op.as_mut()).await.is_none());
        pending_ticket(&ch).found(hit);
        let reactor = tokio::runtime::Handle::current();
        std::thread::scope(|threads| {
            let lookups = ch.pool.inner.lock();
            threads.spawn(|| reactor.block_on(futures_poll_once(op.as_mut())));
            let begun = std::time::Instant::now();
            while !matches!(*ch.state.read(), ChannelState::Connecting) {
                assert!(begun.elapsed() < fact_budget::FACT_BUDGET, "no attempt");
                std::thread::yield_now();
            }
            // absence-window: the attempt locking it before the lookup.
            std::thread::sleep(std::time::Duration::from_millis(50));
            let free = ch.link.owed.try_lock().is_some();
            drop(lookups);
            assert!(free, "locked while the attempt waits for the lookup");
        });
    }

    /// An op dropped after its answer arrived leaves the answer to the
    /// channel, which connects on it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn an_answer_its_op_dropped_connects_the_channel() {
        const NAME: &str = "DROPPED:ANSWER:PV";
        let (_server, hit) = serve_one(NAME);
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel(NAME).await.unwrap();
        let mut op = Box::pin(ch.ensure_active());
        assert!(futures_poll_once(op.as_mut()).await.is_none());
        pending_ticket(&ch).found(hit);

        let before = alive_tasks();
        drop(op);
        assert_eq!(alive_tasks(), before + 1, "nothing took the answer over");
        let start = std::time::Instant::now();
        while !ch.is_active() {
            assert!(
                start.elapsed() < fact_budget::FACT_BUDGET,
                "the answer was left for a later op"
            );
            epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(10)).await;
        }
    }

    /// A connect handle's channel waits for its search answer with no task,
    /// as it does in the ring again once its SID ends.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_connect_waits_in_the_ring_with_no_task() {
        const NAME: &str = "RING:CONNECT:PV";
        let (_server, hit) = serve_one(NAME);
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel(NAME).await.unwrap();
        let (tx, mut connected) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();

        // Current-thread: no task runs, or is reaped, between the counts.
        let before = alive_tasks();
        let _handle = client
            .connect(NAME)
            .on_connect(move || {
                let _ = tx.send(());
            })
            .exec()
            .await
            .unwrap();
        assert_eq!(alive_tasks(), before, "the waiting connect holds a task");
        pending_ticket(&ch).found(hit);
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, connected.recv())
            .await
            .expect("the answer never connected the channel");

        let before = alive_tasks();
        ch.disconnect();
        assert_eq!(alive_tasks(), before, "the ended SID started a task");
        pending_ticket(&ch);
    }

    /// The channels of a lost circuit are searched again in the order they were
    /// made, whatever order their servers' SIDs came in, as pvxs walks its
    /// `chanBySID` map (`clientconn.cpp:186-203`).
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_lost_circuits_channels_are_searched_in_the_order_they_were_made() {
        use crate::client_native::search_engine::searched_names;
        const NAMES: [&str; 8] = [
            "LOST:H", "LOST:C", "LOST:F", "LOST:A", "LOST:G", "LOST:B", "LOST:E", "LOST:D",
        ];
        let (server, hit) = serve(&NAMES, crate::server_native::PvaServerConfig::isolated());
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let mut held = Vec::new();
        for name in NAMES {
            held.push(client.connect(name).exec().await.unwrap());
        }
        assert_eq!(searched_names(&sink, NAMES.len()).await, NAMES);
        for name in NAMES.iter().rev() {
            let ch = client.channel(name).await.unwrap();
            pending_ticket(&ch).found(hit.clone());
            let start = std::time::Instant::now();
            while !ch.is_active() {
                assert!(
                    start.elapsed() < fact_budget::FACT_BUDGET,
                    "{name} never connected"
                );
                epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(10)).await;
            }
        }
        while sink.recv(&mut [0u8; 2048]).is_ok() {}

        server.stop();
        assert_eq!(searched_names(&sink, NAMES.len()).await, NAMES);
    }

    /// So are those whose CREATE_CHANNEL the server had not answered when the
    /// circuit was lost, each at its place among the created ones.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_lost_circuits_creating_channels_are_searched_in_their_turn() {
        use crate::client_native::search_engine::searched_names;
        use CreateAnswer::{Accept, Drop, Never};
        const NAMES: [&str; 9] = [
            "HALF:H", "HALF:C", "HALF:F", "HALF:A", "HALF:G", "HALF:B", "HALF:E", "HALF:D",
            "HALF:I",
        ];
        for answered in [
            [Never; 8],
            [Accept, Never, Never, Accept, Never, Accept, Accept, Never],
            [Accept; 8],
        ] {
            // The channels are created last to first, and the last CREATE_CHANNEL
            // read, the first channel's, ends the circuit.
            let script = answered.iter().copied().chain([Drop]).collect();
            let (addr, mut creates) = scripted_creates(script).await;
            let hit = super::super::search_engine::SearchHit {
                server: addr,
                guid: [0; 12],
                proto: "tcp".into(),
                peer_version: crate::proto::PVA_VERSION,
            };
            let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
            let client = quiet_client(&sink);
            let mut held = Vec::new();
            for name in NAMES {
                held.push(client.connect(name).exec().await.unwrap());
            }
            assert_eq!(searched_names(&sink, NAMES.len()).await, NAMES);
            for (i, name) in NAMES.iter().rev().enumerate() {
                let ch = client.channel(name).await.unwrap();
                while sink.recv(&mut [0u8; 2048]).is_ok() {}
                pending_ticket(&ch).found(hit.clone());
                epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, creates.recv())
                    .await
                    .expect("no CREATE_CHANNEL came");
                let start = std::time::Instant::now();
                while matches!(answered.get(i), Some(Accept)) && !ch.is_active() {
                    assert!(
                        start.elapsed() < fact_budget::FACT_BUDGET,
                        "{name} never connected"
                    );
                    epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(10)).await;
                }
            }
            assert_eq!(searched_names(&sink, NAMES.len()).await, NAMES);
        }
    }

    /// A CREATE_CHANNEL waits for its reply, as pvxs leaves the channel
    /// creating until it comes (`clientconn.cpp:341-400`): a reply slower
    /// than the client's operation timeout still binds the channel.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_create_reply_slower_than_the_op_timeout_binds_the_channel() {
        const NAME: &str = "SLOW:CREATE:PV";
        let (_server, hit) = serve_one(NAME);
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = crate::client_native::context::PvaClient::builder()
            .auto_addr_list(false)
            .addr_list(vec![crate::config::Endpoint::from(
                sink.local_addr().unwrap(),
            )])
            // not-a-wait: the value under test, which no reply beats.
            .timeout(std::time::Duration::from_nanos(1))
            .build();
        let ch = client.channel(NAME).await.unwrap();
        let (tx, mut connected) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let _handle = client
            .connect(NAME)
            .on_connect(move || {
                let _ = tx.send(());
            })
            .exec()
            .await
            .unwrap();
        pending_ticket(&ch).found(hit);
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, connected.recv())
            .await
            .expect("the create gave up on its reply");
    }

    /// An op that gives up while its CREATE_CHANNEL is out leaves the create
    /// to the channel: the late reply binds it, and the server's channel is
    /// not destroyed.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_create_reply_after_its_op_gave_up_binds_the_channel() {
        use crate::proto::{
            ByteOrder, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
            encode_string_into,
        };
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        const ORDER: ByteOrder = ByteOrder::Little;
        let frame = |cmd: Command, payload: Vec<u8>| {
            let mut out = Vec::new();
            PvaHeader::application(true, ORDER, cmd.code(), payload.len() as u32)
                .write_into(&mut out);
            out.extend_from_slice(&payload);
            out
        };
        let u32_at = |p: &[u8], at: usize| u32::from_le_bytes(p[at..at + 4].try_into().unwrap());

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let (created_tx, created) = tokio::sync::oneshot::channel();
        let (release_tx, release) = tokio::sync::oneshot::channel::<()>();
        let (destroyed_tx, mut destroyed) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        tokio::spawn(async move {
            let (mut sock, _) = listener.accept().await.unwrap();
            let mut hello = Vec::new();
            PvaHeader::control(true, ORDER, ControlCommand::SetByteOrder.code(), 0)
                .write_into(&mut hello);
            let mut p = Vec::new();
            p.put_u32(0x10000, ORDER);
            p.put_u16(32_767, ORDER);
            encode_size_into(1, ORDER, &mut p);
            encode_string_into("anonymous", ORDER, &mut p);
            hello.extend(frame(Command::ConnectionValidation, p));
            sock.write_all(&hello).await.unwrap();
            let (mut created_tx, mut release) = (Some(created_tx), Some(release));
            let (mut buf, mut chunk) = (Vec::new(), [0u8; 4096]);
            loop {
                let n = sock.read(&mut chunk).await.unwrap_or(0);
                if n == 0 {
                    return;
                }
                buf.extend_from_slice(&chunk[..n]);
                while buf.len() >= 8 {
                    if buf[2] & 1 != 0 {
                        buf.drain(..8);
                        continue;
                    }
                    let len = u32_at(&buf, 4) as usize;
                    if buf.len() < 8 + len {
                        break;
                    }
                    let (cmd, payload) = (buf[3], buf[8..8 + len].to_vec());
                    buf.drain(..8 + len);
                    let reply = if cmd == Command::ConnectionValidation.code() {
                        frame(Command::ConnectionValidated, vec![0xFF])
                    } else if cmd == Command::CreateChannel.code() {
                        let _ = created_tx.take().map(|t| t.send(()));
                        if let Some(release) = release.take() {
                            let _ = release.await;
                        }
                        let mut p = Vec::new();
                        p.put_u32(u32_at(&payload, 2), ORDER);
                        p.put_u32(7, ORDER);
                        Status::ok().write_into(ORDER, &mut p);
                        frame(Command::CreateChannel, p)
                    } else {
                        if cmd == Command::DestroyChannel.code() {
                            let _ = destroyed_tx.send(());
                        }
                        continue;
                    };
                    sock.write_all(&reply).await.unwrap();
                }
            }
        });

        let ch = Arc::new(Channel::new_direct(
            crate::test_reactor(),
            "LATE:CREATE:PV".into(),
            "u".into(),
            "h".into(),
            fact_budget::FACT_BUDGET,
            ConnectionPool::new(),
            addr,
        ));
        tokio::select! {
            r = ch.ensure_active() => panic!("ended before the server replied: {:?}", r.err()),
            _ = created => {}
        }
        release_tx.send(()).unwrap();
        let start = std::time::Instant::now();
        while !ch.is_active() {
            assert!(
                start.elapsed() < fact_budget::FACT_BUDGET,
                "the late reply did not bind the channel"
            );
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
        }
        assert!(
            destroyed.try_recv().is_err(),
            "the late reply was answered with DESTROY_CHANNEL"
        );
    }

    /// A SID that ends after the bind found its registration but before the
    /// channel entered `Active` is not handed to the attempt's op, and the
    /// connectors, never told of it, still hold the channel unbound: it goes
    /// back in the ring and binds again.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_sid_that_ends_before_the_channel_enters_active_is_resolved_again() {
        const NAME: &str = "WINDOW:END:PV";
        let (_server, hit) = serve_one(NAME);
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel(NAME).await.unwrap();
        let (tx, mut connected) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let _handle = client
            .connect(NAME)
            .on_connect(move || {
                let _ = tx.send(());
            })
            .exec()
            .await
            .unwrap();

        // An attempt on the answer, its SID ended as the reader ends it,
        // between the bind's check of the registration and `entered`.
        {
            let _resolving = ch.resolving().await;
            *ch.search.lock() = Search::None;
            ch.set_state(ChannelState::Connecting).unwrap();
            let server = ch
                .pool
                .get_or_connect(&ch.reactor, hit.server, b"u", b"h", ch.tcp_timeout)
                .await
                .unwrap();
            let attempting = Attempting::on(&ch.link, server.line());
            let weak = Arc::downgrade(&ch);
            let (_, created, binding) = Channel::create_channel(&weak, &server, &attempting)
                .await
                .unwrap();
            binding.end(&DeliveryFence::new(), || ());
            let handed = ch
                .activate(created, binding, &server, Some(hit.guid))
                .unwrap();
            assert_eq!(handed, None, "the op was handed the ended SID");
        }
        assert!(!ch.is_active(), "an ended SID read as active");
        pending_ticket(&ch).found(hit);
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, connected.recv())
            .await
            .expect("the connectors' channel never bound again");
        assert!(ch.is_active());
    }

    /// A CREATE_CHANNEL made on a circuit that has ended fails, though a put
    /// written since keeps another channel's place ahead of it.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn a_create_on_an_ended_circuit_fails_behind_an_open_place() {
        for other_owes in [false, true] {
            let server = crate::client_native::server_conn::tests::lost_circuit().await;
            let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
            let client = quiet_client(&sink);
            let ch = client.channel("ENDED:CREATE:PV").await.unwrap();
            let other = client.channel("ENDED:CREATE:OTHER").await.unwrap();
            let attempting = Attempting::on(&ch.link, server.line());
            let _others = Attempting::on(&other.link, server.line());
            let bound = std::time::Duration::from_millis(200);
            if other_owes {
                (other.link.owed.lock()).enter(Number::of(1), bound);
            }
            ch.link.owed.lock().enter(Number::of(2), bound);
            let weak = Arc::downgrade(&ch);
            let made = Channel::create_channel(&weak, &server, &attempting);
            let made = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, made)
                .await
                .expect("the CREATE_CHANNEL still waits");
            assert!(matches!(made, Err(PvaError::Disconnected)));
        }
    }

    /// A connect handle's channel whose connect fails goes back in the ring,
    /// held off as pvxs holds off a channel whose connect failed.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_failed_connect_puts_a_connect_back_in_the_ring() {
        const NAME: &str = "REFUSED:CONNECT:PV";
        let (_server, mut hit) = serve_one(NAME);
        let closed = named_port::HeldPort::closed_tcp();
        hit.server = SocketAddr::from(([127, 0, 0, 1], closed.port));
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel(NAME).await.unwrap();
        let _handle = client.connect(NAME).exec().await.unwrap();
        let first = pending_ticket(&ch);
        first.found(hit);

        let start = std::time::Instant::now();
        loop {
            if let Search::Pending { ticket, .. } = &*ch.search.lock()
                && !Arc::ptr_eq(ticket, &first)
            {
                break;
            }
            assert!(
                start.elapsed() < fact_budget::FACT_BUDGET,
                "the channel left the ring after its failed connect"
            );
            epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(10)).await;
        }
    }

    /// A connect handle's channel this process had no socket to dial with is
    /// held off in the ring too: a search entering for the next tick goes out
    /// before its own.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_connect_with_no_socket_left_is_held_off_in_the_ring() {
        const NAME: &str = "NOSOCKET:CONNECT:PV";
        const CONTROL: &str = "NOSOCKET:CONTROL:PV";
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let hit = SearchHit {
            server: listener.local_addr().unwrap(),
            guid: [0; 12],
            proto: "tcp".into(),
            peer_version: crate::proto::PVA_VERSION,
        };
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        sink.set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .unwrap();
        let sink = Arc::new(sink);
        // The next SEARCH naming either channel: which of them it names.
        let next_search = |sink: &Arc<std::net::UdpSocket>| {
            let sink = Arc::clone(sink);
            async move {
                epics_base_rs::runtime::task::spawn_blocking(move || {
                    let mut buf = [0u8; 2048];
                    loop {
                        let n = sink.recv(&mut buf).expect("no SEARCH went out");
                        let names =
                            |pv: &str| buf[..n].windows(pv.len()).any(|w| w == pv.as_bytes());
                        let named = (names(NAME), names(CONTROL));
                        if named != (false, false) {
                            return named;
                        }
                    }
                })
                .await
                .unwrap()
            }
        };
        epics_base_rs::runtime::task::test_block_on(async {
            let client = quiet_client(&sink);
            let ch = client.channel(NAME).await.unwrap();
            let control = client.channel(CONTROL).await.unwrap();
            let _handle = client.connect(NAME).exec().await.unwrap();
            assert_eq!(next_search(&sink).await, (true, false));

            {
                let _held = own_process::NoFdLeft::hold();
                pending_ticket(&ch).found(hit);
                let start = std::time::Instant::now();
                while !matches!(*ch.search.lock(), Search::Pending { .. }) {
                    assert!(
                        start.elapsed() < fact_budget::FACT_BUDGET,
                        "the channel left the ring after its failed dial"
                    );
                    epics_base_rs::runtime::task::yield_now().await;
                }
            }
            let Resolver::Search(engine) = &control.resolver else {
                unreachable!("a searched channel")
            };
            assert!(control.ensure_search(engine, Entry::Reason(SearchReason::Reconnect), false));
            assert_eq!(
                next_search(&sink).await,
                (false, true),
                "the channel searched again on the next tick"
            );
        });
    }

    /// A server that answered `tls` and whose certificate the client does not
    /// trust is not used in plaintext, though it would serve it.
    #[cfg(all(tokio_backend, feature = "tls"))]
    #[tokio::test(flavor = "current_thread")]
    async fn a_failed_tls_dial_does_not_fall_back_to_plaintext() {
        use super::super::server_conn::tests::localhost_tls;
        const NAME: &str = "UNTRUSTED:TLS:PV";
        let ((server_tls, _), (_, trusting_another)) = (localhost_tls(), localhost_tls());
        let (_server, hit) = serve_one_with_tls(NAME, server_tls);
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel(NAME).await.unwrap();
        ch.pool
            .set_client_tls(ClientTls::Offered(Arc::new(trusting_another)));
        let _handle = client.connect(NAME).exec().await.unwrap();
        // Whether the channel is bound once it has dealt with an answer.
        let bound_by = async |hit: SearchHit| {
            pending_ticket(&ch).found(hit);
            let start = std::time::Instant::now();
            loop {
                if ch.try_get_active().is_some() {
                    return true;
                }
                if matches!(*ch.search.lock(), Search::Pending { .. }) {
                    return false;
                }
                assert!(
                    start.elapsed() < fact_budget::FACT_BUDGET,
                    "the channel neither bound nor searched again"
                );
                epics_base_rs::runtime::task::yield_now().await;
            }
        };
        let over_tls = SearchHit {
            proto: "tls".into(),
            ..hit.clone()
        };
        assert!(!bound_by(over_tls).await, "bound to an untrusted server");
        assert!(bound_by(hit).await, "the server does serve plaintext");
    }

    /// Binds `ch` through an op on its search, answered with `hit`.
    #[cfg(tokio_backend)]
    async fn bind_on(ch: &Arc<Channel>, hit: SearchHit) {
        let mut op = Box::pin(ch.ensure_active());
        assert!(futures_poll_once(op.as_mut()).await.is_none());
        pending_ticket(ch).found(hit);
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, op)
            .await
            .expect("the op never took its answer")
            .expect("the op connected nowhere");
    }

    /// A beacon with another GUID at the bound address, stale or forged, ends
    /// neither the channel nor the circuit under it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_beacon_with_another_guid_leaves_a_live_channel_bound() {
        const NAME: &str = "OTHER:GUID:PV";
        let (_server, hit) = serve_one(NAME);
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel(NAME).await.unwrap();
        bind_on(&ch, hit.clone()).await;
        let bound = ch.held().unwrap();
        let (circuit, _) = ch.ensure_active().await.unwrap();

        ch.beacon_tracker()
            .unwrap()
            .observe(hit.server, "tcp", hit.guid.map(|b| !b), 2, 0);
        let (again, _) = futures_poll_once(Box::pin(ch.ensure_active()).as_mut())
            .await
            .expect("the channel searched again")
            .unwrap();
        assert!(Arc::ptr_eq(&again, &circuit), "the circuit was replaced");
        assert!(
            Arc::ptr_eq(&ch.held().unwrap(), &bound) && !bound.is_destroyed(),
            "the beacon ended the channel"
        );
    }

    /// A late end of a SID the channel has replaced, as a lost circuit's
    /// teardown delivers it, leaves the new SID bound.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_late_end_of_a_replaced_sid_leaves_the_new_one_bound() {
        const NAME: &str = "LATE:END:PV";
        let (_server, hit) = serve_one(NAME);
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel(NAME).await.unwrap();
        bind_on(&ch, hit.clone()).await;
        let replaced = ch.held().unwrap();
        ch.disconnect();
        bind_on(&ch, hit).await;
        let second = ch.held().unwrap();

        replaced.end(&DeliveryFence::new(), || ());
        assert!(ch.is_active(), "the late end ended the new SID");
        ch.ensure_active().await.unwrap();
        assert!(
            Arc::ptr_eq(&ch.held().unwrap(), &second) && !second.is_destroyed(),
            "the late end released the new SID"
        );
    }

    /// An op that saw the held SID end and releases it after another op has
    /// bound the next one leaves that one bound.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_release_of_an_ended_sid_leaves_the_next_one_bound() {
        const NAME: &str = "STALE:RELEASE:PV";
        let (_server, hit) = serve_one(NAME);
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel(NAME).await.unwrap();
        bind_on(&ch, hit.clone()).await;
        let observed = ch.held().unwrap();
        observed.end(&DeliveryFence::new(), || ());
        assert!(!ch.is_active(), "an ended SID read as active");
        bind_on(&ch, hit).await;
        let next = ch.held().unwrap();

        ch.unbind(&observed).unwrap();
        assert!(ch.is_active(), "the stale release ended the next SID");
        ch.ensure_active().await.unwrap();
        assert!(
            Arc::ptr_eq(&ch.held().unwrap(), &next) && !next.is_destroyed(),
            "the stale release released the next SID"
        );
    }

    /// An answer to a search that outlived its channel's bind, as a connect
    /// added mid-bind leaves one, leaves the bound SID alone.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn an_answer_for_a_bound_channel_leaves_its_sid_bound() {
        const NAME: &str = "BOUND:ANSWER:PV";
        let (_server, hit) = serve_one(NAME);
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel(NAME).await.unwrap();
        bind_on(&ch, hit.clone()).await;
        let bound = ch.held().unwrap();
        let Resolver::Search(engine) = &ch.resolver else {
            unreachable!("a searched channel")
        };
        assert!(ch.ensure_search(engine, Entry::Reason(SearchReason::Reconnect), false));
        pending_ticket(&ch).found(hit);

        let start = std::time::Instant::now();
        while matches!(*ch.search.lock(), Search::Found(..)) {
            assert!(
                start.elapsed() < fact_budget::FACT_BUDGET,
                "nothing took the answer"
            );
            epics_base_rs::runtime::task::yield_now().await;
        }
        assert!(ch.is_active(), "the answer unbound the channel");
        assert!(
            Arc::ptr_eq(&ch.held().unwrap(), &bound) && !bound.is_destroyed(),
            "the answer rebound the channel"
        );
    }

    /// A channel of a server that refuses its login, held until `until`.
    fn refused_channel(server: SocketAddr, until: std::time::Instant) -> Arc<Channel> {
        let ch = Channel::new_direct(
            crate::test_reactor(),
            "TEST:PV".into(),
            "u".into(),
            "h".into(),
            fact_budget::FACT_BUDGET,
            ConnectionPool::new(),
            server,
        );
        let login = Login::Anonymous(super::super::context::AssertedIdentity {
            downstream_method: "anonymous".into(),
            downstream_authority: String::new(),
        });
        *ch.hold.lock() = Some(Hold {
            until,
            refusal: login.certificate_required(),
        });
        Arc::new(ch)
    }

    fn after_a_fact_budget() -> std::time::Instant {
        epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET)
    }

    /// While a refused login holds the channel, an op ends with the refusal at
    /// once; after that it tries again.
    #[epics_macros_rs::epics_test]
    async fn an_op_ends_with_the_refusal_that_holds_its_channel() {
        let closed = named_port::HeldPort::closed_tcp();
        let server = SocketAddr::from(([127, 0, 0, 1], closed.port));

        let held = refused_channel(server, after_a_fact_budget());
        let ended = futures_poll_once(Box::pin(held.ensure_active())).await;
        let refusal = ended.expect("the op waited").map(drop).unwrap_err();
        assert!(CertificateRequired::of(&refusal).is_some(), "{refusal}");

        let due = refused_channel(server, std::time::Instant::now());
        let ended = futures_poll_once(Box::pin(due.ensure_active())).await;
        assert!(ended.is_none(), "the op ended without an attempt");
    }

    /// A connector sleeps out a refused login instead of asking the channel
    /// again and again.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_connector_sleeps_out_the_refusal_that_holds_its_channel() {
        struct Woken(AtomicBool);
        impl std::task::Wake for Woken {
            fn wake(self: Arc<Self>) {
                self.0.store(true, Ordering::SeqCst);
            }
        }
        let closed = named_port::HeldPort::closed_tcp();
        let server = SocketAddr::from(([127, 0, 0, 1], closed.port));
        let ch = refused_channel(server, after_a_fact_budget());
        let connector = Arc::new(Connector::new(None, None));
        let _callbacks = ch.add_connector(&connector).unwrap();
        let id = ch.link.connectors.lock().resolving.as_ref().unwrap().0;

        let woken = Arc::new(Woken(AtomicBool::new(false)));
        let waker = std::task::Waker::from(woken.clone());
        let mut resolver = Box::pin(reconnect_forced(ch.clone(), id));
        let polled = resolver
            .as_mut()
            .poll(&mut std::task::Context::from_waker(&waker));
        assert!(polled.is_pending(), "the connector gave up");
        // tokio wakes a task that is out of its budget once others have run.
        epics_base_rs::runtime::task::yield_now().await;
        assert!(!woken.0.load(Ordering::SeqCst), "the connector goes on");
        ch.remove_connector(&connector);
    }

    /// A failed connect holds the channel's search off in the ring once, at
    /// the failure, as pvxs does: an op or connect that comes during the
    /// holdoff joins that search instead of holding off a new one from its
    /// own start.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_request_during_a_holdoff_joins_the_search_its_failure_placed() {
        const NAME: &str = "HELDOFF:OP:PV";
        let (_server, mut hit) = serve_one(NAME);
        let closed = named_port::HeldPort::closed_tcp();
        hit.server = SocketAddr::from(([127, 0, 0, 1], closed.port));
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = quiet_client(&sink);
        let ch = client.channel(NAME).await.unwrap();
        let mut op = Box::pin(ch.ensure_active());
        assert!(futures_poll_once(op.as_mut()).await.is_none());
        pending_ticket(&ch).found(hit);
        // The op takes the answer, fails to connect and stays pending while
        // the failure puts the search back in the ring.
        let start = std::time::Instant::now();
        while !matches!(*ch.search.lock(), Search::Pending { .. }) {
            assert!(
                start.elapsed() < fact_budget::FACT_BUDGET,
                "the failure left the channel out of the ring"
            );
            assert!(
                futures_poll_once(op.as_mut()).await.is_none(),
                "the op ended at the failed connect"
            );
            epics_base_rs::runtime::task::yield_now().await;
        }
        drop(op);

        let held = match &*ch.search.lock() {
            Search::Pending { ticket, .. } => ticket.clone(),
            _ => panic!("the failure left the channel out of the ring"),
        };
        let _handle = client.connect(NAME).exec().await.unwrap();
        let mut late = Box::pin(ch.ensure_active());
        assert!(futures_poll_once(late.as_mut()).await.is_none());
        match &*ch.search.lock() {
            Search::Pending { ticket, op_waits } => {
                assert!(Arc::ptr_eq(ticket, &held), "a later request held off anew");
                assert!(*op_waits, "the op waits on something else");
            }
            _ => panic!("the channel left the ring"),
        }
    }

    /// A client thread that cannot start fails the connect that needed it,
    /// and the next connect starts it once threads are free.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_client_thread_that_cannot_start_fails_the_connect_and_starts_later() {
        use super::thread_limit::NoThreads;
        if own_process::rerun_on_loopback() {
            return;
        }
        epics_base_rs::runtime::task::test_block_on(async {
            const NAME: &str = "NOTHREAD:PV";
            let dead: SocketAddr = "127.0.0.1:1".parse().unwrap();
            let client = crate::client_native::context::PvaClient::builder()
                .timeout(fact_budget::FACT_BUDGET)
                .build();
            let refused = {
                let _none = NoThreads::new();
                client.connect(NAME).server(dead).exec().await
            };
            assert!(refused.is_err(), "a connect ran with no client thread");
            client
                .connect(NAME)
                .server(dead)
                .exec()
                .await
                .expect("the client's threads never started once free");
        });
    }

    /// A monitor on a channel built over a pool no client bound fails when
    /// the callback thread it needs cannot start, and starts it once free.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_monitor_on_an_unbound_pool_fails_while_its_callback_thread_cannot_start() {
        use super::thread_limit::NoThreads;
        if own_process::rerun_on_loopback() {
            return;
        }
        epics_base_rs::runtime::task::test_block_on(async {
            let ch = Arc::new(Channel::new_direct(
                crate::test_reactor(),
                "NOTHREAD:MONITOR:PV".into(),
                "u".into(),
                "h".into(),
                std::time::Duration::from_secs(40),
                ConnectionPool::new(),
                "127.0.0.1:1".parse().unwrap(),
            ));
            let monitor = |ch: &Arc<Channel>| {
                super::super::ops_v2::op_monitor_handle(Arc::clone(ch), &[], 0, |_, _| (), |_| ())
            };
            let refused = {
                let _none = NoThreads::new();
                monitor(&ch)
            };
            assert!(refused.is_err(), "a monitor ran with no callback thread");
            monitor(&ch).expect("the callback thread never started once free");
        });
    }

    /// A connect callback runs inside the client's runtime, as its monitor
    /// callbacks do, so it can spawn or time on it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_connect_callback_runs_in_the_clients_runtime() {
        const NAME: &str = "RUNTIME:CALLBACK:PV";
        let (_server, hit) = serve_one(NAME);
        let client = crate::client_native::context::PvaClient::builder()
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let (tx, mut entered) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let _handle = client
            .connect(NAME)
            .server(hit.server)
            .on_connect(move || {
                let _ = tx.send(tokio::runtime::Handle::try_current().is_ok());
            })
            .exec()
            .await
            .unwrap();
        let in_runtime =
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, entered.recv())
                .await
                .expect("on_connect never ran")
                .unwrap();
        assert!(in_runtime, "on_connect ran outside the client's runtime");
    }

    /// The last handle of a dropped client drops at once while its connect
    /// callback still runs, as the `ConnectHandle` doc promises.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_last_handle_drops_while_its_callback_runs() {
        const NAME: &str = "HELD:CALLBACK:PV";
        let (_server, hit) = serve_one(NAME);
        let client = crate::client_native::context::PvaClient::builder()
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let (entered, running) = std::sync::mpsc::channel::<()>();
        let (release, held) = std::sync::mpsc::channel::<()>();
        let held = std::sync::Mutex::new(held);
        let handle = client
            .connect(NAME)
            .server(hit.server)
            .on_connect(move || {
                let _ = entered.send(());
                let _ = held.lock().unwrap().recv();
            })
            .exec()
            .await
            .unwrap();
        tokio::task::spawn_blocking(move || running.recv_timeout(fact_budget::FACT_BUDGET))
            .await
            .unwrap()
            .expect("on_connect never ran");
        drop(client);

        let (dropped, done) = std::sync::mpsc::channel::<()>();
        std::thread::spawn(move || {
            drop(handle);
            let _ = dropped.send(());
        });
        let returned =
            tokio::task::spawn_blocking(move || done.recv_timeout(fact_budget::FACT_BUDGET))
                .await
                .unwrap()
                .is_ok();
        drop(release);
        assert!(returned, "the drop waited for the running callback");
    }

    /// A connect handle keeps a direct channel resolving after its first
    /// connect is refused, so it connects once a server listens on the port.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_connect_handle_connects_once_a_refusing_port_starts_serving() {
        use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
        use crate::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
        use fact_budget::FACT_BUDGET;
        use std::time::Duration;

        const NAME: &str = "DRV:PV";
        let held = named_port::HeldPort::tcp();
        let port = held.port;
        let addr = SocketAddr::from((std::net::Ipv4Addr::LOCALHOST, port));
        let client = crate::client_native::context::PvaClient::builder()
            .server_addr(addr)
            .timeout(FACT_BUDGET)
            .build();
        let ch = client.channel(NAME).await.unwrap();
        let (tx, mut connected) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let handle = client
            .connect(NAME)
            .on_connect(move || {
                let _ = tx.send(());
            })
            .exec()
            .await
            .unwrap();

        // The channel's own attempt failed once its holdoff is armed.
        let start = std::time::Instant::now();
        while !ch.holdoff_armed() {
            assert!(
                start.elapsed() < FACT_BUDGET,
                "the first connect never failed"
            );
            epics_base_rs::runtime::task::sleep(Duration::from_millis(10)).await;
        }

        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add(NAME, pv);
        let server = PvaServer::start(
            Arc::new(source),
            PvaServerConfig {
                tcp_port: port,
                ..PvaServerConfig::isolated()
            },
        )
        .expect("the server binds the refusing port");
        assert_eq!(
            server.report().tcp_port,
            port,
            "the server lost the held number"
        );

        assert!(
            epics_base_rs::runtime::task::timeout(FACT_BUDGET, connected.recv())
                .await
                .is_ok_and(|v| v.is_some()),
            "the connect handle stopped driving after the refused connect"
        );
        drop(handle);
    }

    /// A connector's runs deliver every recorded edge, in order, however many
    /// one run finds, and none once it is stopped.
    #[test]
    fn a_connector_delivers_each_edge_in_order() {
        let seen = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let (up, down) = (seen.clone(), seen.clone());
        let k = Connector::new(
            Some(Box::new(move || up.lock().push(true))),
            Some(Box::new(move || down.lock().push(false))),
        );
        k.first(false);
        k.run(|| ());
        let now = FencePoint::default;
        assert!(k.edge(true, now()));
        assert!(!k.edge(true, now()), "an edge to the state it is in");
        assert!(k.edge(false, now()));
        assert!(k.edge(true, now()));
        k.run(|| ());
        assert_eq!(*seen.lock(), [false, true, false, true]);
        assert!(k.edge(false, now()));
        k.stop();
        k.run(|| ());
        assert_eq!(seen.lock().len(), 4, "a stopped connector delivered");
    }

    /// An edge recorded behind its circuit's fence point is delivered once
    /// the updates routed before it are handed on, never ahead of them, as
    /// pvxs runs both on one loop in wire order.
    #[test]
    fn a_connector_edge_trails_the_updates_routed_before_it() {
        use crate::client_native::monitor_queue::{Deliver, MonitorSink};
        use crate::decode::Frame;
        use crate::proto::{ByteOrder, Command, PvaHeader, WriteExt};
        struct Update(Arc<parking_lot::Mutex<Vec<&'static str>>>);
        impl Deliver for Update {
            fn deliver(&mut self, _: &Frame) -> bool {
                self.0.lock().push("update");
                true
            }
            fn closed(&mut self) {}
            fn cancelled(&mut self) {}
        }
        let seen = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let fence = DeliveryFence::new();
        let (sink, monitor) = MonitorSink::new(4, false, &fence);
        monitor.attach_unrun(Box::new(Update(seen.clone())));
        let order = ByteOrder::Little;
        let mut payload = Vec::new();
        payload.put_u32(1, order);
        payload.put_u8(0x00);
        let header =
            PvaHeader::application(true, order, Command::Monitor.code(), payload.len() as u32);
        sink.push(Frame {
            header,
            payload: payload.into(),
        });
        let down = seen.clone();
        let k = Connector::new(None, Some(Box::new(move || down.lock().push("down"))));
        k.first(true);
        assert!(k.edge(false, fence.point()));
        k.run(|| ());
        assert!(
            seen.lock().is_empty(),
            "the edge ran ahead of the update routed before it"
        );
        fence.hand_on_ready();
        k.run(|| ());
        assert_eq!(*seen.lock(), ["update", "down"]);
        assert!(k.trailing().is_none(), "a reached point is let go");
    }

    /// A task takes its own room on a client's thread and no copy's.
    #[epics_macros_rs::epics_test]
    async fn a_client_thread_keeps_a_task_once() {
        let ch = make_channel();
        let thread = ch.callbacks().unwrap();
        for awaited in [true, false] {
            let task = async {
                let held = [7u8; 1 << 14];
                std::future::ready(()).await;
                held.len()
            };
            let size = size_of_val(&task);
            assert!(size >= 1 << 14);
            let (ran, taken) = crate::test_alloc::peak_bytes(|| {
                if awaited {
                    thread.spawn(ch.reactor(), task)
                } else {
                    thread.spawn_unawaited(ch.reactor(), task)
                }
            });
            assert_eq!(ran.await.unwrap(), 1 << 14);
            assert!(
                (size..size + 1024).contains(&taken),
                "awaited({awaited}): {taken} bytes for a task of {size}"
            );
        }
    }

    /// Once a connect's channel is bound, nothing runs for the connect: the
    /// channel's own resolution ended with the bind.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_bound_connect_runs_no_task() {
        use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
        use crate::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
        use fact_budget::FACT_BUDGET;

        const NAME: &str = "BOUND:PV";
        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add(NAME, pv);
        let server = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).unwrap();
        let client = crate::client_native::context::PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(FACT_BUDGET)
            .build();
        let ch = client.channel(NAME).await.unwrap();
        let (tx, mut connected) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let _handle = client
            .connect(NAME)
            .on_connect(move || {
                let _ = tx.send(());
            })
            .exec()
            .await
            .unwrap();
        epics_base_rs::runtime::task::timeout(FACT_BUDGET, connected.recv())
            .await
            .expect("the connect never connected");
        let bound = std::time::Instant::now();
        while ch.link.connectors.lock().resolving.is_some() {
            assert!(
                bound.elapsed() < FACT_BUDGET,
                "the channel still resolves itself once bound"
            );
            epics_base_rs::runtime::task::yield_now().await;
        }
        assert!(ch.link.connectors.lock().bound.is_some());
    }
}
