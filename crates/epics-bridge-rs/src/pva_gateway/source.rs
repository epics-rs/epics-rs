//! `ChannelSource` impl that bridges the gateway's [`ChannelCache`] to
//! the downstream [`epics_pva_rs::server`].
//!
//! Mirrors the role of `pva2pva GWServerChannelProvider` (server.cpp):
//! every downstream PVA op (search, get, put, monitor, get_field) is
//! resolved by looking up the PV name in the cache and forwarding to
//! the cached upstream channel. Monitor subscriptions are fanned out
//! through a per-entry tokio broadcast channel so multiple downstream
//! clients share one upstream subscription.

// RTEMS-EXEC-MODEL-ALLOW(25): checked to pass on the exec backend under
// `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p epics-bridge-rs
// --features pva-gateway` (the gateway's spawns/timers ride the runtime::task
// seam; 678 run, 678 passed on this tree). The default exec-backend gate omits
// `pva-gateway`, so re-run that combo when touching this module.

use std::borrow::Cow;
use std::collections::{HashMap, HashSet};
use std::net::SocketAddr;
use std::pin::Pin;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, OnceLock, Weak};
use std::task::{Context, Poll, Waker};
use std::time::{Duration, Instant};

use arc_swap::ArcSwap;
use parking_lot::Mutex;

use epics_base_rs::runtime::task::{Reactor, TaskHandle};
use epics_base_rs::server::access_security::{AccessSecurityConfig, AcfPairCell, AsgMap};
// `AccessLevel` is referenced only by the `#[cfg(test)]` `acl_level`
// introspection helper, so the import is gated to match.
#[cfg(test)]
use epics_base_rs::server::access_security::AccessLevel;
use epics_pva_rs::client::{AssertedIdentity, MarkedRead, PvaClient};
use epics_pva_rs::client_native::ops_v2::{PutError, PutSession, RpcArg, RpcError};
use epics_pva_rs::error::PvaError;
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pv_request::{PvRequest, PvRequestBuilder};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, RpcReply};
use epics_pva_rs::server_native::source::{
    AccessChecked, ChannelContext, ChannelControl, ChannelSource, FlatRead, MonitorStream, OpError,
    PutSink, SourceRead,
};

use super::channel_cache::{ChannelCache, Subscribed, Wait};
use super::descriptors::{Descriptors, Opening, Share};
use super::error::GwError;
use crate::acf_inp::{InpClient, PolicyPublisher};
use crate::match_lane::{LaneSearch, SearchLane};
use crate::putlog::PutLog;
use crate::pvlist::{PolicyHost, PvList, PvListMatch};
use epics_pva_rs::server_native::{MonitorRing, SearchContext, SquashTail};

/// An upstream GET as the downstream framing
/// contract sees it: the value plus the leaves the UPSTREAM marked.
///
/// `MarkedRead::marked` is `None` when the upstream set the root bit — it
/// framed the whole structure — which is precisely what [`SourceRead`]'s
/// `None` means downstream, so the two `None`s pass straight through. When
/// the upstream marked a subset, the gateway declares that same subset: the
/// decoder zero-filled every other leaf, and framing them as assigned would
/// ship values the upstream never sent.
fn upstream_read(read: MarkedRead) -> SourceRead {
    match read.marked {
        Some(marked) => SourceRead::marked_bits(read.value, read.desc, marked),
        None => SourceRead::from(read.value),
    }
}

/// One upstream GET of `name` on `client`, failing with the upstream's error.
async fn get_upstream(client: &PvaClient, name: &str) -> Result<SourceRead, OpError> {
    client
        .pvget_marked(name)
        .await
        .map(upstream_read)
        .map_err(upstream_op_error)
}

/// The pvlist (p4p's per-server `pvlist`): which names each peer is answered
/// for, the upstream name each forwards to, and the ASG/ASL of its ACF check.
/// No list serves every name unchanged.
struct ServedNames {
    list: Option<Arc<PvList>>,
    /// Which of the policy's lists it is, in the order they came in force.
    number: u64,
}

impl AsgMap for ServedNames {
    /// With no pvlist, and for a name the pvlist refuses, this is p4p's
    /// implicit `.* ALLOW`: the `DEFAULT` group at the pvlist's default level.
    /// The group is text, as p4p's syntax keeps no word that is not UTF-8.
    fn asg_asl(&self, name: &[u8]) -> (String, u8) {
        let m = self
            .list
            .as_ref()
            .and_then(|list| list.match_name(name))
            .unwrap_or_else(|| PvListMatch {
                resolved_name: name.into(),
                asg: None,
                asl: super::policy::PVLIST_SYNTAX.default_asl,
                is_alias: false,
            });
        let asl = m.asl.clamp(0, u8::MAX.into()) as u8;
        let asg = m.asg.map_or_else(
            || "DEFAULT".to_string(),
            |g| String::from_utf8_lossy(&g).into_owned(),
        );
        (asg, asl)
    }
}

/// Who a downstream PUT or RPC is to the upstream.
#[derive(Clone, PartialEq, Eq, Debug)]
enum UpstreamIdentity {
    /// Every peer without an account of its own, and a call without a peer.
    Anonymous,
    Named(NamedIdentity),
}

/// A downstream user. A pooled client serves one of these, so it holds
/// every field the client asserts.
#[derive(Clone, PartialEq, Eq, Hash, Debug)]
struct NamedIdentity {
    account: epics_base_rs::types::PvString,
    method: String,
    host: String,
    authority: String,
}

impl UpstreamIdentity {
    fn from_ctx(ctx: &ChannelContext) -> Self {
        if ctx.creds.account.is_empty() || ctx.creds.method == "anonymous" {
            return Self::Anonymous;
        }
        Self::Named(NamedIdentity {
            account: ctx.creds.account.clone(),
            method: ctx.creds.method.clone(),
            host: ctx.creds.host.clone(),
            authority: ctx.creds.authority.clone(),
        })
    }
}

impl NamedIdentity {
    /// A client with this identity that reaches `base`'s upstream.
    ///
    /// The wire carries `ca` (a user and a host) and `anonymous` and nothing
    /// else a client could name (pvxs `clientconn.cpp:217-305`), so a peer
    /// that logged in by any other method goes upstream as `ca` too.
    fn client(&self, base: &PvaClient) -> PvaClient {
        let Self {
            account,
            method,
            host,
            authority,
        } = self;
        if method != "ca" {
            tracing::info!(
                downstream_account = %account,
                downstream_method = %method,
                downstream_authority = %authority,
                downstream_host = %host,
                "PVA gateway asserting downstream identity upstream as CA-style \
                 credentials: the pvAccess wire cannot forward this auth method/authority",
            );
        }
        base.with_asserted_identity(
            account.clone(),
            host.clone(),
            AssertedIdentity {
                downstream_method: method.clone(),
                downstream_authority: authority.clone(),
            },
        )
    }
}

/// One named identity's upstream client.
struct IdentitySlot {
    client: Arc<PvaClient>,
    user: Arc<User>,
}

/// What each lease of a slot holds.
struct User {
    /// When a lease last began or ended.
    used: Mutex<Instant>,
    share: Share,
    /// Each PUT op of the identity holds it while it is open.
    put_ops: Arc<()>,
}

impl IdentitySlot {
    fn idle(&self) -> bool {
        Arc::strong_count(&self.user) == 1
    }

    /// Since when no lease holds it, if none does.
    fn idle_since(&self) -> Option<Instant> {
        self.idle().then(|| *self.user.used.lock())
    }

    fn count(&self) {
        let connected = || {
            let connections = self.client.report_zeroed(false).connections;
            let alive = connections.iter().filter(|c| c.alive);
            alive.map(|c| c.peer).collect()
        };
        self.user.share.count(connected);
    }
}

/// How long after its last request, and with no PUT op open, an identity's
/// client is closed.
const GONE_AFTER: Duration = Duration::from_secs(30);

/// At most `max` named identities' clients. A new identity takes the slot
/// of the least recently used idle one; a slot with a lease alive is never
/// evicted, so a pool whose every slot is leased admits no new identity.
///
/// Bounds remote-controllable resource growth: a downstream client that
/// presents distinct identity keys on every connection can force at most
/// `max` upstream clients rather than an unlimited number.
struct IdentityPool {
    slots: HashMap<NamedIdentity, IdentitySlot>,
    max: usize,
    /// [`GONE_AFTER`].
    gone_after: Duration,
    /// Whether a task runs [`Self::sweep`]: one does while there are slots.
    swept: bool,
}

impl IdentityPool {
    fn new(max: usize) -> Self {
        Self {
            slots: HashMap::new(),
            max: max.max(1),
            gone_after: GONE_AFTER,
            swept: false,
        }
    }

    /// Evict idle slots, least recently used first, until fewer than
    /// `below` remain, moving their clients to `evicted`. False when the
    /// leased slots alone are that many.
    fn evict_idle(&mut self, below: usize, evicted: &mut Vec<Arc<PvaClient>>) -> bool {
        while self.slots.len() >= below {
            let Some((_, lru)) = self.longest_idle(|_| true) else {
                return false;
            };
            evicted.extend(self.slots.remove(&lru).map(|slot| slot.client));
        }
        true
    }

    fn longest_idle(&self, of: fn(&IdentitySlot) -> bool) -> Option<(Instant, NamedIdentity)> {
        let slots = self.slots.iter().filter(|(_, slot)| of(slot));
        slots
            .filter_map(|(key, slot)| Some((slot.idle_since()?, key)))
            .min_by_key(|(since, _)| *since)
            .map(|(since, key)| (since, key.clone()))
    }

    /// The idle slots over `max`.
    fn trim(&mut self) -> Vec<Arc<PvaClient>> {
        let mut evicted = Vec::new();
        self.evict_idle(self.max + 1, &mut evicted);
        evicted
    }

    /// Takes out the clients whose identity is gone by `now`, and counts the
    /// connections of the others.
    fn sweep(&mut self, now: Instant) -> Vec<Arc<PvaClient>> {
        let gone = |slot: &IdentitySlot| {
            Arc::strong_count(&slot.user.put_ops) == 1
                && (slot.idle_since())
                    .is_some_and(|since| now.saturating_duration_since(since) >= self.gone_after)
        };
        let gone = self.slots.extract_if(|_, slot| gone(slot));
        let gone = gone.map(|(_, slot)| slot.client).collect();
        self.slots.values().for_each(IdentitySlot::count);
        gone
    }
}

/// Runs [`IdentityPool::sweep`] until the pool is empty or gone.
async fn sweep_identities(pool: Weak<Mutex<IdentityPool>>) {
    loop {
        let Some(every) = pool.upgrade().map(|pool| pool.lock().gone_after / 3) else {
            return;
        };
        epics_base_rs::runtime::task::sleep(every).await;
        let Some(pool) = pool.upgrade() else {
            return;
        };
        let (gone, swept) = {
            let mut pool = pool.lock();
            let gone = pool.sweep(Instant::now());
            pool.swept = !pool.slots.is_empty();
            (gone, pool.swept)
        };
        close_evicted(gone);
        if !swept {
            return;
        }
    }
}

fn close_evicted(evicted: Vec<Arc<PvaClient>>) {
    for client in evicted {
        client.close();
    }
}

/// The connections that the users of several pools have, and those pools.
struct Users {
    descriptors: Descriptors,
    pools: Mutex<Vec<Weak<Mutex<IdentityPool>>>>,
    /// When everybody's were counted last for one who needs a connection.
    all_counted: Mutex<Option<Instant>>,
}

/// How often everybody's connections are counted at the limit: often enough
/// to find those a server took with it, and not at each refused request.
const COUNT_ALL_EVERY: Duration = Duration::from_secs(1);

/// The process's: every gateway in it opens from one descriptor table.
static USERS: Users = Users::new(Descriptors::of_the_process());

impl Users {
    const fn new(descriptors: Descriptors) -> Self {
        Self {
            descriptors,
            pools: Mutex::new(Vec::new()),
            all_counted: Mutex::new(None),
        }
    }

    fn pool(&self, max: usize) -> Arc<Mutex<IdentityPool>> {
        let pool = Arc::new(Mutex::new(IdentityPool::new(max)));
        let mut pools = self.pools.lock();
        pools.retain(|pool| pool.strong_count() > 0);
        pools.push(Arc::downgrade(&pool));
        pool
    }

    fn pools(&self) -> Vec<Arc<Mutex<IdentityPool>>> {
        self.pools.lock().iter().filter_map(Weak::upgrade).collect()
    }

    /// Counts the connections of the users who opened ops since they were
    /// counted last, and at times everybody's, some of which may be lost.
    fn count(&self) {
        let now = Instant::now();
        let all = {
            let mut last = self.all_counted.lock();
            let recent = |last| now.saturating_duration_since(last) < COUNT_ALL_EVERY;
            let due = !last.is_some_and(recent);
            if due {
                *last = Some(now);
            }
            due
        };
        for pool in self.pools() {
            let pool = pool.lock();
            let slots = pool.slots.values();
            slots
                .filter(|slot| all || slot.user.share.uncounted())
                .for_each(IdentitySlot::count);
        }
    }

    /// Closes the client of the user idle the longest of those who have a
    /// connection. False when there is none.
    fn close_longest_idle(&self) -> bool {
        let connected = |slot: &IdentitySlot| slot.user.share.held() > 0;
        loop {
            let pools = self.pools();
            let idle = pools.iter().filter_map(|pool| {
                let (since, user) = pool.lock().longest_idle(connected)?;
                Some((since, user, pool))
            });
            let Some((_, user, pool)) = idle.min_by_key(|(since, ..)| *since) else {
                return false;
            };
            let closed = {
                let mut pool = pool.lock();
                let idle = pool.slots.get(&user).is_some_and(IdentitySlot::idle);
                idle.then(|| pool.slots.remove(&user)).flatten()
            };
            if let Some(slot) = closed {
                slot.client.close();
                return true;
            }
        }
    }
}

/// One request's use of an identity's upstream client, held while the
/// request is in flight.
struct UpstreamLease {
    client: Arc<PvaClient>,
    /// A named identity's hold on its slot.
    slot: Option<SlotHold>,
}

/// Keeps a slot of the pool from eviction, so no request is ended by
/// another identity's arrival.
struct SlotHold {
    /// Taken when the hold ends.
    user: Option<Arc<User>>,
    of: UpstreamIdentities,
}

impl std::ops::Deref for UpstreamLease {
    type Target = PvaClient;

    fn deref(&self) -> &PvaClient {
        &self.client
    }
}

impl UpstreamLease {
    fn user(&self) -> Option<&User> {
        self.slot.as_ref()?.user.as_deref()
    }

    /// What `open` gives, which opens an op on `name`, once there is room for
    /// the connection it may make.
    async fn opened<T>(
        &self,
        name: &str,
        open: impl Future<Output = Result<T, PvaError>>,
    ) -> Result<T, OpError> {
        let room = self.room(name)?;
        let opened = open.await;
        if let Some(room) = room
            && !matches!(opened, Err(PvaError::Timeout))
        {
            room.ended();
        }
        opened.map_err(upstream_op_error)
    }

    /// Room for the connection that an op on `name` may make, to be held
    /// until the op is open. `None` for the anonymous client's. The clients
    /// of idle users are closed for it; when none is idle the op is refused
    /// at once.
    fn room(&self, name: &str) -> Result<Option<Opening<'_>>, OpError> {
        let (Some(user), Some(slot)) = (self.user(), &self.slot) else {
            return Ok(None);
        };
        let gateways = slot.of.cache.server_of(name);
        if let Some(opening) = user.share.open(gateways) {
            return Ok(Some(opening));
        }
        let users = slot.of.users;
        users.count();
        let to = self.connected_to(name).or(gateways);
        loop {
            if let Some(opening) = user.share.open(to) {
                return Ok(Some(opening));
            }
            if !users.close_longest_idle() {
                return Err(OpError::failed(format!(
                    "no upstream connection to spare for this user: the gateway may have {} \
                     for its users, and each one is in use",
                    users.descriptors.limit().unwrap_or(usize::MAX)
                )));
            }
        }
    }

    /// The server its own client has the channel `name` on.
    fn connected_to(&self, name: &str) -> Option<SocketAddr> {
        let connections = self.client.report_zeroed(false).connections;
        let mut alive = connections.iter().filter(|c| c.alive);
        let has = alive.find(|c| c.channels.iter().any(|channel| channel.name == name));
        has.map(|c| c.peer)
    }
}

impl Drop for SlotHold {
    /// A slot left over `max` by a shrink goes when its last hold ends.
    fn drop(&mut self) {
        if let Some(user) = self.user.take() {
            *user.used.lock() = Instant::now();
        }
        let evicted = self.of.pool.lock().trim();
        close_evicted(evicted);
    }
}

/// The per-identity upstream clients every PUT and RPC goes through: the
/// anonymous one, and at most the pool's capacity of named ones, whose
/// connections are limited by [`Descriptors`]. The pool is the named ones'
/// only owner and closes a client only once it took it out, which it does
/// only to an idle one: a PUT op whose session that ends reopens through the
/// pool.
#[derive(Clone)]
struct UpstreamIdentities {
    /// Its client is the gateway's own, which every identity client derives
    /// from. That carries the gateway's rights, so no PUT or RPC goes through
    /// it.
    cache: Arc<ChannelCache>,
    /// The one client of [`UpstreamIdentity::Anonymous`], built at its first
    /// use and kept: outside the pool, so named users with requests in
    /// flight cannot shut an anonymous one out.
    anonymous: Arc<OnceLock<Arc<PvaClient>>>,
    pool: Arc<Mutex<IdentityPool>>,
    users: &'static Users,
    /// The longest a client makes a connection: its TCP timeout to connect,
    /// and the same for the server's first answer.
    dial: Duration,
}

impl UpstreamIdentities {
    fn new(cache: Arc<ChannelCache>, users: &'static Users) -> Self {
        Self {
            dial: 2 * cache.client().config().enforced_tcp_timeout(),
            cache,
            anonymous: Arc::default(),
            pool: users.pool(256),
            users,
        }
    }

    /// Set the cap to `n`: identities over it are evicted, idle ones at
    /// once and a leased one when its last lease ends.
    fn set_capacity(&self, n: usize) {
        let evicted = {
            let mut pool = self.pool.lock();
            pool.max = n.max(1);
            pool.trim()
        };
        close_evicted(evicted);
    }

    fn capacity(&self) -> usize {
        self.pool.lock().max
    }

    /// The client a PUT or RPC from this peer goes through.
    fn client_for(&self, ctx: &ChannelContext) -> Result<UpstreamLease, OpError> {
        match UpstreamIdentity::from_ctx(ctx) {
            UpstreamIdentity::Anonymous => Ok(self.anonymous()),
            UpstreamIdentity::Named(identity) => self.named(identity),
        }
    }

    /// [`Self::client_for`] `ctx`'s peer, or for a call without one.
    fn lease(&self, ctx: Option<&ChannelContext>) -> Result<UpstreamLease, OpError> {
        ctx.map_or_else(|| Ok(self.anonymous()), |ctx| self.client_for(ctx))
    }

    /// The client a PUT or RPC without a peer goes through.
    fn anonymous(&self) -> UpstreamLease {
        let client = self.anonymous.get_or_init(|| {
            Arc::new(
                self.cache
                    .client()
                    .with_anonymous_identity(AssertedIdentity {
                        downstream_method: "anonymous".to_string(),
                        downstream_authority: String::new(),
                    }),
            )
        });
        UpstreamLease {
            client: client.clone(),
            slot: None,
        }
    }

    /// Every client built, the gateway's own first.
    #[cfg(tokio_backend)]
    fn clients(&self) -> Vec<Arc<PvaClient>> {
        let pool = self.pool.lock();
        std::iter::once(self.cache.client())
            .chain(self.anonymous.get())
            .chain(pool.slots.values().map(|slot| &slot.client))
            .cloned()
            .collect()
    }

    /// A new identity at a full pool whose every identity has a request in
    /// flight is refused at once.
    fn named(&self, identity: NamedIdentity) -> Result<UpstreamLease, OpError> {
        let mut evicted = Vec::new();
        let leased = {
            let mut pool = self.pool.lock();
            let max = pool.max;
            if let Some(slot) = pool.slots.get(&identity) {
                *slot.user.used.lock() = Instant::now();
                Ok((slot.client.clone(), slot.user.clone()))
            } else if !pool.evict_idle(max, &mut evicted) {
                Err(OpError::failed(format!(
                    "upstream identity pool full: each of its {max} identities has a \
                     request in flight"
                )))
            } else {
                let client = Arc::new(identity.client(self.cache.client()));
                let user = Arc::new(User {
                    used: Mutex::new(Instant::now()),
                    share: Share::new(&self.users.descriptors, self.dial),
                    put_ops: Arc::default(),
                });
                let slot = IdentitySlot {
                    client: client.clone(),
                    user: user.clone(),
                };
                pool.slots.insert(identity, slot);
                if !std::mem::replace(&mut pool.swept, true) {
                    let sweeping = sweep_identities(Arc::downgrade(&self.pool));
                    drop(self.cache.reactor().spawn(sweeping));
                }
                Ok((client, user))
            }
        };
        close_evicted(evicted);
        let (client, user) = leased?;
        Ok(UpstreamLease {
            client,
            slot: Some(SlotHold {
                user: Some(user),
                of: self.clone(),
            }),
        })
    }
}

/// `ChannelSource` impl handed to the downstream `PvaServer`. Cheap
/// to clone (Arc-backed cache + a couple of `Duration`s).
#[derive(Clone)]
pub struct GatewayChannelSource {
    cache: Arc<ChannelCache>,
    /// How long a downstream channel creation waits for its upstream channel
    /// to connect. A monitor waits for its upstream's INIT answer as long as
    /// its client does.
    pub connect_timeout: Duration,
    /// The only limit on a forwarded RPC, connecting its upstream channel
    /// included; the upstream client's own operation timeout does not apply.
    /// Default 30 s.
    pub rpc_timeout: Duration,
    /// Hard cap on simultaneous live subscribe-bridge tasks across all
    /// downstream peers. The PvaServer has no per-connection channel or
    /// per-channel op cap (pvxs has none either), so this is the one
    /// ceiling that defends against a coordinated burst from many peers
    /// exhausting the gateway's monitor-fanout machinery. Default 100 000.
    pub max_subscribers: usize,
    /// Put log for PUTs an ACF `TRAPWRITE` rule grants, one p4p audit line
    /// each. Every source writing one file must share this `Arc`: the
    /// writer's lock is what keeps their lines and rotation in order.
    pub putlog: Option<Arc<PutLog>>,
    /// Live subscribe-bridge counter (decremented when the bridge
    /// task exits). Shared via Arc so cloning the source preserves
    /// the count across the multiple `Arc<dyn ChannelSourceObj>`
    /// handles the runtime holds.
    subscriber_count: Arc<AtomicUsize>,
    /// The upstream clients PUTs and RPCs go through, one per
    /// [`UpstreamIdentity`]: the upstream's ASG rules and audit logs see the
    /// downstream user on a write, an anonymous one as `anonymous`, and
    /// never the gateway. Reads, introspection and monitors go through the
    /// cache's shared client under the gateway's identity, as p4p's do.
    ///
    /// The named ones are bounded via `IdentityPool` at
    /// `max_upstream_identities`, so a downstream client that presents
    /// unbounded distinct accounts cannot exhaust memory.
    identities: UpstreamIdentities,
    /// The ACF and pvlist this source enforces, shared with every source
    /// serving the same downstream ([`Self::share_policy`]).
    policy: Arc<SourcePolicy>,
    /// What its SEARCHes leave on the lane.
    searching: Arc<LaneHold>,
}

/// What a SEARCH finds of the pvlist's decision on a name.
enum Searched<'a> {
    /// Forwarded to this upstream name.
    Upstream(Cow<'a, str>),
    /// Refused, or not served yet.
    Refused,
    /// Not decided: only a match on the list decides it.
    Undecided,
}

/// A source's searches on its [`SearchLane`]: the pvlist's match of the
/// name, then the hold of the upstream channel the match admits, as the
/// requester's next SEARCH would make it, in the order p4p's `testChannel`
/// matches and then tests (`p4p/gw.py:370-380`). The hold is made by a task
/// on the cache's reactor, never on the lane's thread: a thread the busy
/// workers can keep off the CPU must not hold the lock every admission and
/// monitor attach waits on.
struct LaneHold {
    policy: Arc<SourcePolicy>,
    cache: Arc<ChannelCache>,
}

impl LaneHold {
    fn new(policy: &Arc<SourcePolicy>, cache: &Arc<ChannelCache>) -> Arc<Self> {
        Arc::new(Self {
            policy: Arc::clone(policy),
            cache: Arc::clone(cache),
        })
    }
}

impl LaneSearch for LaneHold {
    fn search(&self, name: &[u8], host: &PolicyHost) {
        let upstream = self.policy.upstream_for(name, Some(host));
        if let Some(upstream) = upstream.filter(|_| self.policy.publisher.is_served()) {
            let (cache, upstream) = (Arc::clone(&self.cache), upstream.into_owned());
            self.cache.reactor().spawn(async move {
                cache.searched(&upstream);
            });
        }
    }
}

/// The one place an upstream client-side failure becomes a downstream
/// [`OpError`] — the gateway's whole error-forwarding contract (R18-27).
///
/// An upstream op that answered with a non-success `Status` gives us that
/// `Status`; it goes downstream **as itself** — kind, message and stack —
/// because the downstream client asked the upstream question and is owed the
/// upstream answer. pva2pva gets this for free: it hands the downstream
/// requester straight to the upstream channel (`p2pApp/channel.cpp:117-127`),
/// so it has no opportunity to re-author the Status. Our two legs are separate
/// operations, so the forwarding is explicit — but it must be lossless.
/// Rendering it (`format!("{e}")`) is what put a Rust `Debug` dump on the PVA
/// wire and coerced every upstream FATAL/WARN into a downstream ERROR.
///
/// Anything else (a timeout, a dropped circuit, a decode error) is OUR
/// failure, not a forwarded one, and is authored here as a local error.
pub(super) fn upstream_op_error(e: epics_pva_rs::error::PvaError) -> OpError {
    match e {
        epics_pva_rs::error::PvaError::RemoteError(status) => OpError::remote(status),
        other => OpError::failed(other.to_string()),
    }
}

/// What a downstream monitor whose upstream lookup failed is refused with:
/// the upstream's own error when its upstream monitor failed to start, as
/// p4p answers the monitors waiting on a failed upstream setup with it
/// (`pvxs_gw.cpp:697-719`), else the gateway's.
fn monitor_refusal(error: GwError) -> OpError {
    match error {
        GwError::UpstreamSetup(error) => error,
        other => OpError::failed(other.to_string()),
    }
}

/// What a source enforces and the feed its `INP*` watcher serves. Sources
/// serving one downstream share one, as p4p's handlers for a server share
/// its access engine, so one watcher and one gate version cover them all.
struct SourcePolicy {
    /// Gateway-side ACF, with the pvlist it is enforced with. When set, every
    /// downstream GET / PUT / MONITOR is gated through the ACF BEFORE the
    /// upstream forward. `None` gates nothing here, and the upstream IOC's
    /// ACF sees each peer only on a PUT or RPC: reads reach it under the
    /// gateway's identity, so it cannot refuse one peer a read it grants the
    /// gateway. An operation takes both from one load of the cell.
    access: AcfPairCell<ServedNames>,
    /// Where SEARCH and CREATE_CHANNEL admission match the pvlist.
    matching: SearchLane,
    /// Upstream names never forwarded: the gateway's own status PVs, which
    /// p4p bans on its clients so they never search for them (`gw.py:674-676`).
    banned: BannedNames,
    /// Type-state-enforced access gate over `access`.
    gate: epics_base_rs::server::access_security::AccessGate,
    /// Every ACF reaches the `INP*` watcher here before `access` takes it.
    publisher: PolicyPublisher,
    /// The pvlists of the stores not yet in force, each under its store's
    /// number: [`Self::enforce`] takes them.
    waiting_pvlists: Mutex<Vec<(u64, Arc<PvList>)>>,
    /// The number of the last [`Self::store`]. Held while one hands over, so
    /// that ACFs are published in the order of their stores' numbers.
    stores: Mutex<u64>,
    /// Where every change to what `gate` decides is announced.
    rights: Arc<PolicyRights>,
    /// The open channels of the sources enforcing this policy. A pvlist put
    /// in force closes each one whose name it forwards elsewhere.
    channels: Mutex<HashMap<ChannelControl, Arc<OpenChannel>>>,
    /// The pvlists put in force whose [`Self::close_moved`] is not through:
    /// [`Self::end_if_moved`] checks an operation's channel against them.
    unsettled: ArcSwap<Vec<Arc<ServedNames>>>,
    /// Runs a [`Self::store`] waiting for its ACF's first readings, and
    /// [`Self::close_moved`].
    reactor: Reactor,
}

/// An open downstream channel, and the upstream name the pvlist forwarded
/// it to as it opened.
struct OpenChannel {
    name: Box<[u8]>,
    peer: SocketAddr,
    upstream: Box<str>,
    /// That pvlist's [`ServedNames::number`].
    opened_by: u64,
}

impl OpenChannel {
    /// Whether `to`, where a pvlist forwards its name, is another upstream
    /// name. One the list no longer serves is not moved.
    fn moved(&self, to: Option<Cow<'_, str>>) -> bool {
        to.is_some_and(|to| *to != *self.upstream)
    }
}

/// What an operation needs of the ACF, and how it is refused.
#[derive(Clone, Copy)]
enum Right {
    Get,
    Readback,
    Put,
    Rpc,
}

impl Right {
    fn given_by(self, checked: &AccessChecked) -> bool {
        match self {
            Self::Get | Self::Readback => checked.allows_read(),
            Self::Put => checked.allows_put(),
            Self::Rpc => checked.allows_rpc(),
        }
    }

    /// The answer to one `checked` does not give it to, or whose name the
    /// policy does not serve.
    fn refusal(self, checked: &AccessChecked, ctx: Option<&ChannelContext>) -> OpError {
        let (op, denied) = match self {
            Self::Get => return OpError::not_found(),
            Self::Readback => ("GET", OpError::denied("Get permission denied by gateway")),
            Self::Put => ("PUT", super::error::put_denied()),
            Self::Rpc => ("RPC", super::error::rpc_denied()),
        };
        if self.given_by(checked) {
            return not_served(checked.pv_name().as_bytes());
        }
        tracing::debug!(
            pv = %checked.pv_name(),
            account = ctx.map(|ctx| tracing::field::display(&ctx.creds.account)),
            method = ctx.map(|ctx| tracing::field::display(&ctx.creds.method)),
            "pva-gateway: {op} denied by gateway ACF"
        );
        denied
    }
}

/// A downstream operation the policy lets go upstream, by its last check: the
/// server's, or the one a policy change since then made due.
struct Forward<'a> {
    checked: AccessChecked,
    /// `None` for a call without a peer, which is checked as anonymous.
    ctx: Option<&'a ChannelContext>,
    right: Right,
    /// The upstream name `checked` sends it to.
    upstream: String,
}

/// The ACF and pvlist one downstream server enforces (p4p's per-server
/// `access` and `pvlist`), with the `INP*` watcher that feeds the ACF: one
/// per server, whether or not it proxies an upstream, shared by every
/// source proxying for it and by its status PVs.
#[derive(Clone)]
pub(crate) struct ServerPolicy {
    policy: Arc<SourcePolicy>,
}

/// The one owner of a change to a policy's access decisions: the gate's
/// version moves first, so a check made after the change misses the gate's
/// cache, then every cache the policy serves marks the change in its
/// fan-outs' streams, where a downstream monitor re-checks read access in
/// order with the frames published around it, then what still waits for its
/// upstream ([`Self::while_allowed`]), which has no such stream yet.
struct PolicyRights {
    gate: epics_base_rs::server::access_security::AccessGate,
    caches: parking_lot::Mutex<Vec<Weak<ChannelCache>>>,
    changes: tokio::sync::watch::Sender<()>,
}

impl PolicyRights {
    fn changed(&self) {
        self.gate.bump_acl_version();
        self.caches.lock().retain(|cache| match cache.upgrade() {
            Some(cache) => {
                cache.rights_changed();
                true
            }
            None => false,
        });
        self.changes.send_replace(());
    }

    /// What `waited` gives, or `None` once a change has `allowed` say no.
    async fn while_allowed<T, F: Future<Output = bool>>(
        &self,
        waited: impl Future<Output = T>,
        allowed: impl Fn() -> F,
    ) -> Option<T> {
        let refused = async {
            let mut changes = self.changes.subscribe();
            while allowed().await {
                if changes.changed().await.is_err() {
                    return std::future::pending().await;
                }
            }
        };
        tokio::select! {
            biased;
            () = refused => None,
            given = waited => Some(given),
        }
    }

    /// Announce the policy's changes on `cache` from now on.
    fn serve(&self, cache: &Arc<ChannelCache>) {
        let mut caches = self.caches.lock();
        if !caches
            .iter()
            .any(|served| std::ptr::eq(served.as_ptr(), Arc::as_ptr(cache)))
        {
            caches.push(Arc::downgrade(cache));
        }
    }
}

/// The rest of a [`SourcePolicy::store`]: done once the policy is enforced
/// or superseded.
pub(crate) type Installing = Pin<Box<dyn Future<Output = ()> + Send>>;

/// The upstream names a server's policy never forwards.
pub(crate) type BannedNames = Arc<HashSet<Box<str>>>;

impl SourcePolicy {
    /// With `inputs`, the policy's one `INP*` watcher reads them through
    /// it until the policy drops; without, every input stays bad. Each
    /// update re-evaluates access for live monitors and the next operation.
    fn new(
        reactor: &Reactor,
        acf: Option<Arc<AccessSecurityConfig>>,
        pvlist: Option<Arc<PvList>>,
        inputs: Option<Arc<dyn InpClient>>,
        banned: BannedNames,
    ) -> Self {
        let names = ServedNames {
            list: pvlist,
            number: 0,
        };
        let access = AcfPairCell::new(acf.clone(), Arc::new(names));
        let gate = epics_base_rs::server::access_security::AccessGate::paired(&access);
        let publisher = PolicyPublisher::new(acf);
        let rights = Arc::new(PolicyRights {
            gate: gate.clone(),
            caches: parking_lot::Mutex::default(),
            changes: Default::default(),
        });
        if let Some(client) = inputs {
            let rights = rights.clone();
            crate::acf_inp::spawn_inp_watcher(reactor, publisher.subscribe(), client, move || {
                rights.changed()
            });
        }
        Self {
            access,
            matching: SearchLane::pva_gateway(),
            banned,
            gate,
            publisher,
            waiting_pvlists: Mutex::default(),
            stores: Mutex::default(),
            rights,
            channels: Mutex::default(),
            unsettled: ArcSwap::default(),
            reactor: reactor.clone(),
        }
    }

    /// Hand `acf`, with `pvlist` when given, to the gate once `acf`'s
    /// `INP*` inputs hold their first readings or 4 s pass. Until then the
    /// gate keeps the pair it has, as C serves the old groups until
    /// `gateAsCa` ends, so no CALC rule reads a not-yet-connected input.
    ///
    /// Stores take the order of their calls, not of their first polls: a
    /// later one supersedes the ACF of one still waiting, and a later
    /// pvlist, [`Self::set_pvlist`]'s included, supersedes its pvlist. A
    /// store runs to its end though its caller is gone: the watcher serves
    /// the inputs of the published ACF alone, so the one in force would
    /// keep the readings it had.
    fn store(
        self: &Arc<Self>,
        acf: Option<Arc<AccessSecurityConfig>>,
        pvlist: Option<Arc<PvList>>,
    ) -> Installing {
        let mut stores = self.stores.lock();
        *stores += 1;
        let store = *stores;
        if let Some(pvlist) = pvlist {
            self.waiting_pvlists.lock().push((store, pvlist));
        }
        let policy = Arc::clone(self);
        let mut installing: Installing = Box::pin(async move {
            let enforce = || policy.enforce(store, acf.clone());
            if policy.publisher.publish(acf.clone(), enforce).await {
                policy.rights.changed();
            }
        });
        // The first poll publishes the ACF.
        match installing
            .as_mut()
            .poll(&mut Context::from_waker(Waker::noop()))
        {
            Poll::Ready(()) => Box::pin(std::future::ready(())),
            Poll::Pending => {
                let installed = self.reactor.spawn(installing);
                Box::pin(async move {
                    let _ = installed.await;
                })
            }
        }
    }

    /// Put the ACF of the store numbered `store` in force, with the newest
    /// pvlist that came with it or with a store it superseded. One that came
    /// with a later store waits for that store's ACF. The lock orders the
    /// pvlists put in force here and in [`Self::set_pvlist`].
    fn enforce(self: &Arc<Self>, store: u64, acf: Option<Arc<AccessSecurityConfig>>) {
        let mut waiting = self.waiting_pvlists.lock();
        let due = waiting.partition_point(|(of, _)| *of <= store);
        match waiting.drain(..due).next_back() {
            Some((_, pvlist)) => {
                self.put_in_force(Some(pvlist), |names| self.access.store(acf, names))
            }
            None => self.access.acf().store(acf),
        }
    }

    fn set_pvlist(self: &Arc<Self>, pvlist: Option<Arc<PvList>>) {
        {
            let mut waiting = self.waiting_pvlists.lock();
            waiting.clear();
            self.put_in_force(pvlist, |names| self.access.store_map(names));
        }
        self.rights.changed();
    }

    /// Have `store` put `pvlist` in force, and close the channels it moves:
    /// unsettled first, so that no operation is checked against a list that
    /// is neither unsettled nor through. Called with [`Self::waiting_pvlists`]
    /// locked, which numbers the lists in the order they come in force.
    fn put_in_force(
        self: &Arc<Self>,
        pvlist: Option<Arc<PvList>>,
        store: impl FnOnce(Arc<ServedNames>),
    ) {
        let names = Arc::new(ServedNames {
            list: pvlist,
            number: self.access.load().map().number + 1,
        });
        self.unsettled
            .rcu(|lists| [lists.as_slice(), std::slice::from_ref(&names)].concat());
        store(names.clone());
        self.close_moved(names);
    }

    /// Close the channels open now whose name `names`, just put in force,
    /// forwards to another upstream name than they opened on: their monitors
    /// are on the old one, and the peer's next open goes to the new. A put or
    /// RPC running on one is answered first, as its client would send it again
    /// on the new. One the list no longer serves stays, its monitors ending in
    /// their streams.
    fn close_moved(self: &Arc<Self>, names: Arc<ServedNames>) {
        let open: Vec<_> = {
            let channels = self.channels.lock();
            channels
                .iter()
                .map(|(c, o)| (c.clone(), o.clone()))
                .collect()
        };
        if open.is_empty() {
            self.settled(names.number);
            return;
        }
        let policy = Arc::clone(self);
        self.reactor.spawn(async move {
            for (channel, open) in open {
                let to = policy
                    .admit_by(names.list.clone(), &open.name, Some(open.peer))
                    .await;
                if open.moved(to) {
                    channel.close_when_answered();
                }
            }
            policy.settled(names.number);
        });
    }

    fn settled(&self, number: u64) {
        self.unsettled.rcu(|lists| {
            let left = lists.iter().filter(|names| names.number != number);
            left.cloned().collect::<Vec<_>>()
        });
    }

    /// Close `channel`, ahead of its next operation, when a pvlist put in
    /// force since it opened moves it and [`Self::close_moved`] has not come
    /// to it yet: the client knows the operation by the type of the upstream
    /// the channel is on.
    fn end_if_moved(&self, channel: &ChannelControl) {
        let unsettled = self.unsettled.load();
        if unsettled.is_empty() {
            return;
        }
        let Some(open) = self.channels.lock().get(channel).cloned() else {
            return;
        };
        let host = PolicyHost::from_peer(open.peer);
        let moved = unsettled
            .iter()
            .filter(|names| names.number > open.opened_by)
            .any(|names| open.moved(self.upstream_in(names, &open.name, Some(&host))));
        if moved {
            channel.close_when_answered();
        }
    }

    /// The upstream name `channel`, just opened by `peer` as `name`, is on
    /// until it closes; `None` when the pvlist does not serve it, or gave way
    /// to another meanwhile, whose [`Self::close_moved`] may have missed it.
    fn channel_opened<'a>(
        &self,
        name: &'a [u8],
        peer: SocketAddr,
        channel: &ChannelControl,
    ) -> Option<Cow<'a, str>> {
        let access = self.access.load();
        let upstream = self.upstream_in(access.map(), name, Some(&PolicyHost::from_peer(peer)))?;
        let open = OpenChannel {
            name: name.into(),
            peer,
            upstream: upstream.as_ref().into(),
            opened_by: access.map().number,
        };
        self.channels.lock().insert(channel.clone(), Arc::new(open));
        (access.map().number == self.access.load().map().number).then_some(upstream)
    }

    fn channel_closed(&self, channel: &ChannelControl) {
        self.channels.lock().remove(channel);
    }

    /// The check of `name` by the policy in force for `ctx`'s peer, or for an
    /// anonymous one.
    async fn check(&self, name: &[u8], ctx: Option<&ChannelContext>) -> AccessChecked {
        let Some(creds) = ctx.map(|ctx| &ctx.creds) else {
            return self.gate.check(name, "", "", "anonymous", "").await;
        };
        self.gate
            .check_with_roles(
                name,
                &creds.host,
                &creds.account,
                &creds.roles,
                &creds.method,
                &creds.authority,
            )
            .await
    }

    /// The check of `name` for `ctx`'s peer by the policy in force, or `None`
    /// when that does not give it the right `allows` tests, or the name.
    async fn granted(
        &self,
        name: &[u8],
        ctx: &ChannelContext,
        allows: impl Fn(&AccessChecked) -> bool,
    ) -> Option<AccessChecked> {
        let checked = self.check(name, Some(ctx)).await;
        if !allows(&checked) {
            return None;
        }
        self.upstream_of_check(&checked, Some(ctx.peer))?;
        Some(checked)
    }

    /// What `waited` gives, or `None` once the policy no longer gives the
    /// peer `checked` was made for what `allows` tests: the upstream may take
    /// any time to answer.
    async fn while_granted<T>(
        &self,
        checked: &AccessChecked,
        ctx: &ChannelContext,
        allows: impl Fn(&AccessChecked) -> bool,
        waited: impl Future<Output = T>,
    ) -> Option<T> {
        let name = checked.pv_name().as_bytes();
        self.rights
            .while_allowed(waited, || async {
                checked.is_current(&self.gate) || self.granted(name, ctx, &allows).await.is_some()
            })
            .await
    }

    /// The operation `checked` lets go upstream, or its refusal.
    fn forward<'a>(
        &self,
        checked: AccessChecked,
        ctx: Option<&'a ChannelContext>,
        right: Right,
    ) -> Result<Forward<'a>, OpError> {
        let upstream = self
            .target(&checked, ctx, right)
            .ok_or_else(|| right.refusal(&checked, ctx))?
            .into_owned();
        Ok(Forward {
            checked,
            ctx,
            right,
            upstream,
        })
    }

    /// The upstream name `checked` sends an operation needing `right` to.
    fn target<'a>(
        &self,
        checked: &'a AccessChecked,
        ctx: Option<&ChannelContext>,
        right: Right,
    ) -> Option<Cow<'a, str>> {
        if !right.given_by(checked) {
            return None;
        }
        self.upstream_of_check(checked, ctx.map(|ctx| ctx.peer))
    }

    /// What `waited` gives, `None` once the policy sends `call` to another
    /// upstream name, `call`'s from then on, or `call`'s refusal once it lets
    /// it go to none. The policy in force as this returns has checked `call`:
    /// a request sent at its first poll, made next, is one it lets go.
    async fn while_forwarded<T>(
        &self,
        call: &mut Forward<'_>,
        waited: impl Future<Output = T>,
    ) -> Result<Option<T>, OpError> {
        let (ctx, right) = (call.ctx, call.right);
        let (made, upstream) = (&call.checked, &*call.upstream);
        let name = made.pv_name().clone();
        let given = self
            .rights
            .while_allowed(waited, || async {
                made.is_current(&self.gate)
                    || self
                        .target(&self.check(name.as_bytes(), ctx).await, ctx, right)
                        .is_some_and(|to| to == upstream)
            })
            .await;
        if call.checked.is_current(&self.gate) {
            return Ok(given);
        }
        let to = loop {
            call.checked = self.check(name.as_bytes(), ctx).await;
            let to = self.target(&call.checked, ctx, right);
            if call.checked.is_current(&self.gate) {
                break to.map(Cow::into_owned);
            }
        };
        let Some(to) = to else {
            return Err(right.refusal(&call.checked, ctx));
        };
        if to == call.upstream {
            return Ok(given);
        }
        call.upstream = to;
        Ok(None)
    }

    /// What `waited` gives for the upstream name `call` goes to, waited for
    /// anew at another one a policy change names in the meantime, or `call`'s
    /// refusal.
    async fn follow<T, F: Future<Output = Result<T, OpError>>>(
        &self,
        call: &mut Forward<'_>,
        waited: impl Fn(String) -> F,
    ) -> Result<T, OpError> {
        loop {
            let waited = waited(call.upstream.clone());
            if let Some(given) = self.while_forwarded(call, waited).await? {
                return given;
            }
        }
    }

    /// What `waited` gives for the upstream name `name` forwards to, or
    /// `None` once the pvlist does not serve it to `peer`. A pvlist that
    /// moves the name has the new upstream name waited for in place of the
    /// old.
    async fn while_served<T, F: Future<Output = Option<T>>>(
        &self,
        name: &[u8],
        peer: Option<SocketAddr>,
        waited: impl Fn(String) -> F,
    ) -> Option<T> {
        let in_force = || self.access.load().map().number;
        // A match is awaited, so the list can be replaced under it.
        let forwards_to = async || loop {
            let served_by = in_force();
            let upstream = self.admit(name, peer).await.map(Cow::into_owned);
            if served_by == in_force() {
                return (served_by, upstream);
            }
        };
        let (mut served_by, mut upstream) = forwards_to().await;
        while let Some(to) = upstream.clone() {
            let given = self
                .rights
                .while_allowed(waited(to), || async {
                    served_by == in_force() || forwards_to().await.1 == upstream
                })
                .await;
            let now = if served_by == in_force() {
                (served_by, upstream.clone())
            } else {
                forwards_to().await
            };
            if let Some(given) = given
                && now.1 == upstream
            {
                return given;
            }
            (served_by, upstream) = now;
        }
        None
    }

    /// The upstream name `name` forwards to, or `None` when the gateway or
    /// the pvlist refuses it to `peer`. Paths that carry no peer match
    /// host-less, so only global `DENY` rules apply there.
    fn upstream_of<'a>(&self, name: &'a [u8], peer: Option<SocketAddr>) -> Option<Cow<'a, str>> {
        self.upstream_for(name, peer.map(PolicyHost::from_peer).as_ref())
    }

    /// [`Self::upstream_of`] for `host`.
    fn upstream_for<'a>(&self, name: &'a [u8], host: Option<&PolicyHost>) -> Option<Cow<'a, str>> {
        self.upstream_in(self.access.load().map(), name, host)
    }

    /// The upstream name the PV of `checked` forwards to for `peer`, by the
    /// pvlist of the pair `checked` was made with: a reload since then must
    /// not send what the old ACF granted to a name of the new pvlist.
    fn upstream_of_check<'a>(
        &self,
        checked: &'a AccessChecked,
        peer: Option<SocketAddr>,
    ) -> Option<Cow<'a, str>> {
        self.upstream_in(
            self.access.pair_of(checked).map(),
            checked.pv_name().as_bytes(),
            peer.map(PolicyHost::from_peer).as_ref(),
        )
    }

    fn upstream_in<'a>(
        &self,
        names: &ServedNames,
        name: &'a [u8],
        host: Option<&PolicyHost>,
    ) -> Option<Cow<'a, str>> {
        if !answerable(name) {
            return None;
        }
        let Some(list) = &names.list else {
            return self.unlisted(name);
        };
        let m = match host {
            Some(host) => list.match_name_for_host(name, host),
            None => list.match_name(name),
        }?;
        self.forwarded(&m)
    }

    /// What a SEARCH of `name` from `host` finds of the pvlist's decision.
    fn searched<'a>(&self, name: &'a [u8], host: &PolicyHost) -> Searched<'a> {
        if !self.publisher.is_served() || !answerable(name) {
            return Searched::Refused;
        }
        let access = self.access.load();
        let Some(list) = &access.map().list else {
            return self
                .unlisted(name)
                .map_or(Searched::Refused, Searched::Upstream);
        };
        match list.decided(name, Some(host)) {
            None => Searched::Undecided,
            Some(decided) => decided
                .as_ref()
                .and_then(|m| self.forwarded(m))
                .map_or(Searched::Refused, Searched::Upstream),
        }
    }

    /// [`Self::upstream_of`], matched on [`SearchLane`].
    async fn admit<'a>(&self, name: &'a [u8], peer: Option<SocketAddr>) -> Option<Cow<'a, str>> {
        let pvlist = self.access.load().map().list.clone();
        self.admit_by(pvlist, name, peer).await
    }

    /// [`Self::admit`] by `pvlist`.
    async fn admit_by<'a>(
        &self,
        pvlist: Option<Arc<PvList>>,
        name: &'a [u8],
        peer: Option<SocketAddr>,
    ) -> Option<Cow<'a, str>> {
        if !answerable(name) {
            return None;
        }
        let Some(list) = pvlist else {
            return self.unlisted(name);
        };
        self.forwarded(&self.matching.match_name(list, name, peer).await?)
    }

    /// The upstream name `name` forwards to with no pvlist: itself.
    fn unlisted<'a>(&self, name: &'a [u8]) -> Option<Cow<'a, str>> {
        self.unbanned(Cow::Borrowed(upstream_name(name)?))
    }

    /// The upstream name a pvlist match forwards to.
    fn forwarded(&self, m: &PvListMatch) -> Option<Cow<'static, str>> {
        self.unbanned(Cow::Owned(upstream_name(&m.resolved_name)?.to_owned()))
    }

    fn unbanned<'a>(&self, upstream: Cow<'a, str>) -> Option<Cow<'a, str>> {
        (!self.banned.contains(upstream.as_ref())).then_some(upstream)
    }
}

/// The refusal of a name the policy forwards to no upstream name.
fn not_served(name: &[u8]) -> OpError {
    upstream_name_op(name).err().unwrap_or_else(|| {
        OpError::denied(format!(
            "PV '{}' is not served by this gateway",
            String::from_utf8_lossy(name)
        ))
    })
}

impl GatewayChannelSource {
    pub fn new(cache: Arc<ChannelCache>) -> Self {
        Self::enforcing(cache, None, None, None)
    }

    /// A source enforcing `acf` and `pvlist` from its first operation, its
    /// `INP*` inputs read through `inputs`.
    pub(super) fn enforcing(
        cache: Arc<ChannelCache>,
        acf: Option<Arc<AccessSecurityConfig>>,
        pvlist: Option<Arc<PvList>>,
        inputs: Option<Arc<dyn InpClient>>,
    ) -> Self {
        let policy = ServerPolicy::new(cache.reactor(), acf, pvlist, inputs, Default::default());
        Self::under(cache, &policy)
    }

    /// A source over `cache` enforcing `policy`, which the server's other
    /// sources and status PVs share.
    pub(crate) fn under(cache: Arc<ChannelCache>, policy: &ServerPolicy) -> Self {
        let policy = Arc::clone(&policy.policy);
        policy.rights.serve(&cache);
        let identities = UpstreamIdentities::new(cache.clone(), &USERS);
        let searching = LaneHold::new(&policy, &cache);
        Self {
            cache,
            connect_timeout: Duration::from_secs(5),
            rpc_timeout: Duration::from_secs(30),
            max_subscribers: 100_000,
            putlog: None,
            subscriber_count: Arc::new(AtomicUsize::new(0)),
            identities,
            policy,
            searching,
        }
    }

    /// Enforce `other`'s policy from now on: its ACF, pvlist, gate and
    /// `INP*` watcher, for a source serving the same downstream.
    pub fn share_policy(mut self, other: &GatewayChannelSource) -> Self {
        self.policy = Arc::clone(&other.policy);
        self.policy.rights.serve(&self.cache);
        self.searching = LaneHold::new(&self.policy, &self.cache);
        self
    }

    /// Install (or hot-swap) the pvlist. Its `DENY FROM` hosts must already
    /// be resolved ([`PvList::resolve_hosts`]): an unresolved host name
    /// matches no peer. `None` serves every name unchanged.
    pub fn set_pvlist(&self, pvlist: Option<Arc<PvList>>) {
        self.policy.set_pvlist(pvlist);
    }

    /// [`SourcePolicy::upstream_of`].
    fn upstream_of<'a>(&self, name: &'a [u8], peer: Option<SocketAddr>) -> Option<Cow<'a, str>> {
        self.policy.upstream_of(name, peer)
    }

    /// The upstream GET a downstream GET forwards to, failing with the
    /// upstream's error. The answer of an upstream the policy no longer sends
    /// the peer to is not given: a GET reads nothing the peer may not see.
    async fn forward_get(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> Result<SourceRead, OpError> {
        let client = self.cache.client();
        let mut call = self.policy.forward(checked, Some(&ctx), Right::Get)?;
        self.policy
            .follow(&mut call, |upstream| async move {
                get_upstream(client, &upstream).await
            })
            .await
    }

    /// Whether `name`, admitted for `peer`, connects upstream within
    /// `connect_timeout`. Admission is on upstream CONNECTION, not on a first
    /// MONITOR event: pva2pva `ChannelCache::lookup` (`chancache.cpp:166-199`)
    /// never creates a monitor, and gating on the monitor cache made a
    /// connectable PV that is slow to (or never does) produce a monitor event
    /// look "not found". The cache holds the upstream channel, so the
    /// GET/PUT/RPC that follow reuse it. A pvlist that moves the name while
    /// it waits has its new upstream waited for, for that one's window.
    ///
    /// None is admitted before the ACF's `INP*` inputs hold their first
    /// readings (or 4 s pass). C serves no client before `gateAsCa` ends; a
    /// channel admitted earlier would meet CALC rules reading inputs not
    /// yet read, and be refused what the first readings grant.
    async fn connects(&self, name: &[u8], peer: Option<SocketAddr>) -> bool {
        self.policy.publisher.served().await;
        let connected = |upstream: String| async move {
            let admitted = self.cache.admit_connection(&upstream, self.connect_timeout);
            admitted.await.ok()
        };
        let connected = self.policy.while_served(name, peer, connected);
        connected.await.is_some()
    }

    /// The type `upstream` gives, `None` once it refuses to. Unbounded in
    /// time: the caller sets how long it waits.
    async fn upstream_type(&self, upstream: &str) -> Option<FieldDesc> {
        self.cache
            .client()
            .pvinfo_timeout(upstream, Duration::MAX)
            .await
            .ok()
    }

    /// Install (or hot-swap) the gateway-side ACF policy. `None` disables
    /// gateway-level enforcement: PUTs and RPCs still reach the upstream
    /// under the peer's own identity, but reads go under the gateway's, so
    /// only the gateway ACF can refuse a peer a read (`SourcePolicy::acf`).
    /// The gate keeps the ACF it has until the new one's `INP*` inputs
    /// hold their first readings; see `SourcePolicy::store`.
    pub async fn set_acf(&self, cfg: Option<AccessSecurityConfig>) {
        self.policy.store(cfg.map(Arc::new), None).await;
    }

    // No accessor hands out the policy's cell: a direct write would skip
    // `PolicyRights::changed` and the INP publisher, leaving monitors on
    // the old policy and the watcher serving inputs the gate no longer
    // reads. Every policy mutation flows through `SourcePolicy::store` or
    // `SourcePolicy::set_pvlist`.

    /// Test-only ACL introspection: evaluate the gateway-side ACL
    /// for `(pv, ctx)` and return the resolved [`AccessLevel`].
    /// Mirrors what the production `AccessGate::check` path would
    /// produce, but returns the bare level instead of an
    /// `AccessChecked` token so tests can inspect ACF behaviour
    /// without committing to a typed call.
    ///
    /// Gated on `#[cfg(test)]` so production
    /// code physically cannot bypass the gate by calling this
    /// alternate ACL path — the single owner of an ACL evaluation
    /// in a non-test build is the policy's gate.
    #[cfg(test)]
    async fn acl_level(&self, pv: &str, ctx: &ChannelContext) -> AccessLevel {
        let access = self.policy.access.load();
        match access.acf() {
            None => AccessLevel::ReadWrite,
            Some(cfg) => {
                let (asg, asl) = access.map().asg_asl(pv.as_bytes());
                cfg.check_access_method(
                    &asg,
                    &ctx.creds.host,
                    &ctx.creds.account,
                    asl,
                    &ctx.creds.method,
                    "",
                )
            }
        }
    }

    /// The executor this source's subscribe-bridge tasks are spawned
    /// through. Taken from the cache the source was built over, so a
    /// source and every cache it administers share one executor.
    pub fn reactor(&self) -> &Reactor {
        self.cache.reactor()
    }

    fn put_sink(
        &self,
        desc: Arc<FieldDesc>,
        pv_request: Option<PvRequest>,
        session: Option<OpenPut>,
    ) -> GatewayPutSink {
        GatewayPutSink {
            identities: self.identities.clone(),
            policy: Arc::clone(&self.policy),
            pv_request,
            desc,
            session,
            putlog: self.putlog.clone(),
        }
    }

    /// One upstream RPC under the peer's own identity, or as anonymous,
    /// limited by [`Self::rpc_timeout`] alone. The policy in force as the
    /// argument is sent decides whether and where it goes; one that was sent
    /// is not taken back. A lost channel has it opened and sent again, as
    /// pvxs re-queues its one-call RPC, and each sending asks the policy.
    async fn forward_rpc(
        &self,
        checked: AccessChecked,
        ctx: Option<&ChannelContext>,
        desc: &FieldDesc,
        value: &PvField,
    ) -> Result<RpcReply, OpError> {
        let name = checked.pv_name().clone();
        let mut call = self.policy.forward(checked, ctx, Right::Rpc)?;
        let client = self.identities.lease(ctx)?;
        let pv_request = ctx.and_then(|ctx| ctx.pv_request.as_ref());
        let pv_request = pv_request.map(PvRequest::to_send);
        let answered = async {
            loop {
                let opened = |upstream: String| {
                    let client = &client;
                    async move {
                        let open = client.pvrpc_open(&upstream, pv_request, Duration::MAX);
                        client.opened(&upstream, open).await
                    }
                };
                let op = self.policy.follow(&mut call, opened).await?;
                match op.execute(RpcArg::Typed { desc, value }).await {
                    Err(
                        RpcError::NotSent(PvaError::Disconnected)
                        | RpcError::Sent(PvaError::Disconnected),
                    ) => {}
                    answer => return answer.map_err(|e| upstream_op_error(e.into())),
                }
            }
        };
        epics_base_rs::runtime::task::timeout(self.rpc_timeout, answered)
            .await
            .unwrap_or_else(|_| Err(OpError::failed(format!("upstream rpc timeout for {name}"))))
    }

    /// A sink on the upstream PUT op `call` opens, under the peer's own
    /// identity or as anonymous.
    async fn opened_put(
        &self,
        call: &mut Forward<'_>,
        pv_request: Option<PvRequest>,
    ) -> Result<GatewayPutSink, OpError> {
        let lease = &self.identities.lease(call.ctx)?;
        let request = pv_request.as_ref();
        let open = self
            .policy
            .follow(call, |upstream| OpenPut::open(lease, upstream, request))
            .await?;
        Ok(self.put_sink(open.session.introspection().clone(), pv_request, Some(open)))
    }

    /// One PUT of `value`, whole or the bare one of its `value` member, on an
    /// upstream op of its own. The client's timeout bounds the op's opening;
    /// a sent put lasts until the upstream answers it or is lost. Without a
    /// downstream pvRequest it sends `field(value)`.
    async fn put_once(
        &self,
        checked: AccessChecked,
        ctx: Option<&ChannelContext>,
        value: PvField,
    ) -> Result<(), OpError> {
        let mut call = self.policy.forward(checked, ctx, Right::Put)?;
        let pv_request = match ctx.and_then(|ctx| ctx.pv_request.clone()) {
            Some(request) => request,
            None => PvRequestBuilder::new()
                .field("value")
                .build()
                .to_pv_field()
                .into(),
        };
        let mut sink = self.opened_put(&mut call, Some(pv_request)).await?;
        let (delta, changed) = whole_value_delta(&sink.desc, value)?;
        sink.send(call, &changed, &delta).await
    }

    /// The policy of the server this source proxies for.
    pub(crate) fn server_policy(&self) -> ServerPolicy {
        ServerPolicy {
            policy: Arc::clone(&self.policy),
        }
    }

    /// Cache handle — useful for the gateway's own diagnostics.
    pub fn cache(&self) -> &Arc<ChannelCache> {
        &self.cache
    }

    /// Update the upstream-identity pool cap. Takes effect immediately:
    /// identities over it are evicted, idle ones at once and one with a
    /// request in flight when that request ends. The one client all
    /// anonymous peers share is not counted in it and never evicted.
    /// All clones of this `GatewayChannelSource` share the same pools and
    /// will see the new cap.
    pub fn set_max_upstream_identities(&self, n: usize) {
        self.identities.set_capacity(n);
    }

    /// current upstream-identity pool cap. Reads the live
    /// identity pool's capacity directly, so this accessor can never
    /// desync from the cap actually enforced — unlike the removed
    /// `pub max_upstream_identities` field, which `set_max_upstream_identities`
    /// did not update. Default 256.
    pub fn max_upstream_identities(&self) -> usize {
        self.identities.capacity()
    }

    /// Diagnostic accessor: how many entries are currently cached.
    pub async fn cached_entry_count(&self) -> usize {
        self.cache.entry_count().await
    }

    /// Diagnostic: open downstream monitors.
    pub fn live_subscribers(&self) -> usize {
        self.subscriber_count.load(Ordering::Relaxed)
    }

    fn subscriber_slot(&self, name: &str) -> Option<SubscriberSlot> {
        let reserved =
            self.subscriber_count
                .try_update(Ordering::Relaxed, Ordering::Relaxed, |live| {
                    (live < self.max_subscribers).then_some(live + 1)
                });
        match reserved {
            Ok(_) => Some(SubscriberSlot(self.subscriber_count.clone())),
            Err(live) => {
                tracing::warn!(
                    pv = %name,
                    live,
                    cap = self.max_subscribers,
                    "pva-gateway: subscriber cap reached, refusing"
                );
                None
            }
        }
    }

    /// What `open` gives, or `None`, a refusal like one at the start, once
    /// the peer may no longer read the PV.
    async fn open_while_readable<T>(
        &self,
        checked: &AccessChecked,
        ctx: &ChannelContext,
        open: impl Future<Output = Result<Option<T>, OpError>>,
    ) -> Result<Option<T>, OpError> {
        self.policy
            .while_granted(checked, ctx, AccessChecked::allows_read, open)
            .await
            .unwrap_or(Ok(None))
    }

    /// Internal raw-subscribe helper behind `subscribe_raw` and the
    /// `_checked` / `_seeded` raw monitors.
    async fn subscribe_raw_inner(
        &self,
        cache: Arc<ChannelCache>,
        name: &str,
        pv_request: Option<&PvRequest>,
        queue_size: u32,
    ) -> Result<
        Option<(
            Option<SourceRead>,
            MonitorRing<epics_pva_rs::server_native::RawMonitorEvent>,
        )>,
        OpError,
    > {
        // default ON — opt out via EPICS_PVA_GW_RAW_FRAMES=NO.
        if let Some(v) = epics_base_rs::runtime::env::get_lossy("EPICS_PVA_GW_RAW_FRAMES") {
            if v.eq_ignore_ascii_case("NO") || v.eq_ignore_ascii_case("FALSE") || v == "0" {
                return Ok(None);
            }
        }
        let Some(slot) = self.subscriber_slot(name) else {
            return Ok(None);
        };
        // Single-seed: the connect-time value is returned as the
        // SubscriptionSeed seed (a decoded `PvField`, since the server
        // encodes the START frame through the regular path even on the
        // raw path) and emitted by the server — NOT replayed into this
        // raw stream. pva2pva moncache.cpp:285-311 delivers `lastelem`
        // once on start(); `subscribe_raw` takes the seed and registers the
        // queue together, so no event is in both.
        let Subscribed { seed, updates } = cache
            .subscribe_raw_holding(
                name,
                pv_request,
                Wait::WhileAwaited(self.connect_timeout),
                queue_size as usize,
                slot,
            )
            .await
            .map_err(monitor_refusal)?;
        Ok(Some((seed, updates)))
    }

    /// Internal typed-subscribe helper. Routes `subscribe`,
    /// `subscribe_checked`, and `subscribe_seeded` through a
    /// caller-supplied cache. Returns the connect-time `snapshot` seed
    /// alongside an **updates-only** stream (the snapshot is NOT replayed
    /// into the stream); single-seed callers emit the seed themselves,
    /// legacy callers discard it. `item` is what the stream carries of an
    /// update, `None` for one it leaves out.
    async fn subscribe_inner<T: SquashTail + Send + 'static>(
        &self,
        cache: Arc<ChannelCache>,
        name: &str,
        pv_request: Option<&PvRequest>,
        queue_size: u32,
        item: fn(epics_pva_rs::server_native::MonitorUpdate) -> Option<T>,
    ) -> Result<Option<(Option<SourceRead>, MonitorRing<T>)>, OpError> {
        let Some(slot) = self.subscriber_slot(name) else {
            return Ok(None);
        };
        let Subscribed { seed, updates } = cache
            .subscribe_holding(
                name,
                pv_request,
                Wait::WhileAwaited(self.connect_timeout),
                queue_size as usize,
                item,
                slot,
            )
            .await
            .map_err(monitor_refusal)?;
        Ok(Some((seed, updates)))
    }
}

/// A monitor's place in `max_subscribers`, taken before its upstream lookup
/// and held by its queue: given back when the open is refused or cancelled,
/// or when the monitor drops its queue.
struct SubscriberSlot(Arc<AtomicUsize>);

impl Drop for SubscriberSlot {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::Relaxed);
    }
}

/// A decoded update as the legacy ctx-less `subscribe` / `subscribe_checked`
/// trait methods carry it (direct/test callers, NOT the server's
/// wire-dispatch path): a bare `PvField`. A `type_changed` boundary or a
/// rights-change marker has no representation there, so it is left out; only
/// the server's `subscribe_seeded` path keeps the `MonitorUpdate` stream and
/// acts on them.
fn plain_value(update: epics_pva_rs::server_native::MonitorUpdate) -> Option<PvField> {
    (!update.type_changed && !update.rights_changed).then(|| update.value.into_owned())
}

/// p4p's put audit line (`pvxs_gw.cpp` `GWSource::auditPush`):
/// `<local time> <method>/<account>@<peer> <dsname> as <usname>`, then
/// ` -> <value>` when the PUT carries a non-compound `value`, shown as pvxs
/// `Value::format().arrayLimit(10)` does.
fn audit_line(
    dsname: &[u8],
    usname: &str,
    value: Option<&PvField>,
    ctx: &ChannelContext,
) -> String {
    let mut line = format!(
        "{} {}/{}@{} {} as {}",
        chrono::Local::now().format("%Y-%m-%d %H:%M:%S%.9f"),
        ctx.creds.method,
        ctx.creds.account,
        ctx.peer,
        String::from_utf8_lossy(dsname),
        usname,
    );
    if let Some(PvField::Structure(s)) = value
        && let Some(
            v @ (PvField::Scalar(_) | PvField::ScalarArray(_) | PvField::ScalarArrayTyped(_)),
        ) = s.get_field("value")
    {
        line.push_str(" -> ");
        line.push_str(epics_pva_rs::pvdata::render_value_limited(v, 10).trim_end_matches('\n'));
    }
    line
}

/// The upstream PUT op one downstream PUT op forwards to, from the
/// downstream INIT until the server drops the sink, as pva2pva's
/// `GWChannel::createChannelPut` hands the downstream op the upstream's
/// (`p2pApp/channel.cpp:117-127`). Each put sends exactly the leaves the
/// downstream marked, after the checks `put_value_checked` makes, and a
/// readback reads the upstream op. A session an upstream disconnect spent,
/// one for a name the pvlist no longer routes to, or one on a client other
/// than the one the call leased, is replaced; a call that found its session
/// spent before sending anything is made once more on the replacement, and
/// one that was sent never is. A call waits for its session, and for the
/// answer an earlier call left on it, only while the policy sends it to that
/// upstream: one the policy refuses by then is refused, and one a pvlist
/// moves starts over under that list, with the client it leased.
struct GatewayPutSink {
    /// Where each session's client comes from: the sink holds none, so the
    /// pool's bound covers the identities its ops use.
    identities: UpstreamIdentities,
    policy: Arc<SourcePolicy>,
    pv_request: Option<PvRequest>,
    /// The op's type: the upstream PUT op's, as the session opened at the
    /// downstream INIT gave it, or the channel's when the ACF refused the
    /// peer WRITE then and no session was opened.
    desc: Arc<FieldDesc>,
    session: Option<OpenPut>,
    putlog: Option<Arc<PutLog>>,
}

/// An upstream PUT op, with the name and the client it was opened under. An
/// identity has a new client once the pool gave up its last one, which is
/// closed a moment later.
struct OpenPut {
    name: String,
    client: Weak<PvaClient>,
    session: PutSession,
    /// A named identity's [`User::put_ops`].
    _op: Option<Arc<()>>,
}

impl OpenPut {
    async fn open(
        lease: &UpstreamLease,
        name: String,
        pv_request: Option<&PvRequest>,
    ) -> Result<Self, OpError> {
        let open = lease.pvput_open(&name, pv_request.map(PvRequest::to_send));
        let session = lease.opened(&name, open).await?;
        Ok(Self {
            name,
            client: Arc::downgrade(&lease.client),
            session,
            _op: lease.user().map(|user| user.put_ops.clone()),
        })
    }
}

impl GatewayPutSink {
    /// The session on the upstream `call` goes to as `lease`'s identity, whose
    /// next request is sent at its first poll: the open one, unless it was
    /// spent or opened for another name or on another client. The
    /// downstream's changed bits are numbered against the op's type, so a
    /// reopened session must have that type.
    async fn session(
        &mut self,
        lease: &UpstreamLease,
        call: &mut Forward<'_>,
    ) -> Result<&mut OpenPut, OpError> {
        loop {
            self.session.take_if(|open| {
                open.name != call.upstream || open.client.as_ptr() != Arc::as_ptr(&lease.client)
            });
            if let Some(open) = &mut self.session {
                if !open.session.is_unanswered() && call.checked.is_current(&self.policy.gate) {
                    break;
                }
                let answered = open.session.read_past_unanswered();
                match self.policy.while_forwarded(call, answered).await? {
                    Some(Ok(())) => break,
                    Some(Err(_)) => self.session = None,
                    None => {}
                }
                continue;
            }
            let open = OpenPut::open(lease, call.upstream.clone(), self.pv_request.as_ref());
            if let Some(open) = self.policy.while_forwarded(call, open).await? {
                let open = open?;
                if **open.session.introspection() != *self.desc {
                    return Err(OpError::failed(format!(
                        "upstream PUT type of '{}' is not this op's; reopen the put",
                        open.name
                    )));
                }
                self.session = Some(open);
                break;
            }
        }
        Ok(self.session.as_mut().expect("the loop ends on an open one"))
    }

    /// A session call's result, ending the session it found spent or whose
    /// circuit it lost.
    fn settle<T>(&mut self, result: Result<T, PutError>) -> Result<T, OpError> {
        if let Err(PutError::NotSent(_) | PutError::Sent(PvaError::Disconnected)) = &result {
            self.session = None;
        }
        result.map_err(|e| upstream_op_error(e.into()))
    }

    /// Sends `call`, the put of the leaves `changed` marks in `delta`. A put
    /// of a peer under a trapwrite rule is in the put log once sent.
    async fn send(
        &mut self,
        mut call: Forward<'_>,
        changed: &BitSet,
        delta: &PvField,
    ) -> Result<(), OpError> {
        let lease = self.identities.lease(call.ctx)?;
        let (putlog, reactor) = (self.putlog.clone(), self.policy.reactor.clone());
        let value_marked =
            (self.desc.bit_for_path("value")).is_some_and(|bit| changed.get(bit) || changed.get(0));
        let mut reopened = false;
        loop {
            let open = self.session(&lease, &mut call).await?;
            let logged = || {
                let ctx = call.ctx?;
                let putlog = putlog.clone().filter(|_| call.checked.rule_was_trap())?;
                let value = value_marked.then_some(delta);
                let line = audit_line(call.checked.pv_name(), &open.name, value, ctx);
                Some(write_put_log(&reactor, putlog, line))
            };
            match put_and_log(&mut open.session, delta, changed, logged).await {
                Err(PutError::NotSent(_)) if !reopened => {
                    self.session = None;
                    reopened = true;
                }
                result => return self.settle(result),
            }
        }
    }
}

impl PutSink for GatewayPutSink {
    fn desc(&self) -> Arc<FieldDesc> {
        self.desc.clone()
    }

    fn get<'a>(
        &'a mut self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<SourceRead, OpError>> + Send + 'a>>
    {
        Box::pin(async move {
            let mut call = self.policy.forward(checked, Some(&ctx), Right::Readback)?;
            let lease = self.identities.lease(call.ctx)?;
            let mut reopened = false;
            let (value, marked) = loop {
                let open = self.session(&lease, &mut call).await?;
                match open.session.get().await {
                    Err(PutError::NotSent(_)) if !reopened => {
                        self.session = None;
                        reopened = true;
                    }
                    result => break self.settle(result)?,
                }
            };
            Ok(if marked.get(0) {
                SourceRead::from(value)
            } else {
                SourceRead::marked_bits(value, self.desc.clone(), marked)
            })
        })
    }

    fn put<'a>(
        &'a mut self,
        checked: AccessChecked,
        changed: BitSet,
        delta: &'a PvField,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>> {
        Box::pin(async move {
            let call = self.policy.forward(checked, Some(&ctx), Right::Put)?;
            self.send(call, &changed, delta).await
        })
    }
}

/// `value`, whole or the bare one of its `value` member, as a put on an op of
/// type `desc`: only the leaves it holds are marked. An op without a `value`
/// member takes `value` as its own.
fn whole_value_delta(desc: &FieldDesc, value: PvField) -> Result<(PvField, BitSet), OpError> {
    let mut delta = if desc.bit_for_path("value").is_none() {
        value
    } else {
        let value = match value {
            PvField::Structure(mut s) => {
                let at = s.fields.iter().position(|(name, _)| name == "value");
                let at = at.ok_or_else(|| {
                    OpError::failed("whole-value PUT structure has no 'value' member")
                })?;
                s.fields.swap_remove(at).1
            }
            bare => bare,
        };
        let mut whole = PvStructure::new("");
        whole.fields.push(("value".into(), value));
        PvField::Structure(whole)
    };
    let mut changed = BitSet::new();
    mark_leaves(desc, &mut delta, 0, &mut changed)?;
    Ok((delta, changed))
}

/// Marks each leaf `value` holds of the type `desc`, whose first bit is
/// `bit`. A scalar field takes an array's first element, and an array field a
/// scalar as its one element; any other conversion is the client's.
fn mark_leaves(
    desc: &FieldDesc,
    value: &mut PvField,
    bit: usize,
    changed: &mut BitSet,
) -> Result<(), OpError> {
    if let FieldDesc::Structure { fields, .. } = desc {
        let PvField::Structure(held) = value else {
            let given = value.descriptor();
            return Err(OpError::failed(format!(
                "Unable to assign struct with {given}"
            )));
        };
        if let Some((name, _)) =
            (held.fields.iter()).find(|(name, _)| !fields.iter().any(|(member, _)| member == name))
        {
            return Err(OpError::failed(format!(
                "field '{name}' not present in target structure"
            )));
        }
        let mut child_bit = bit + 1;
        for (name, child) in fields {
            if let Some((_, value)) = held.fields.iter_mut().find(|(member, _)| member == name) {
                mark_leaves(child, value, child_bit, changed)?;
            }
            child_bit += child.total_bits();
        }
        return Ok(());
    }
    let taken = match (desc, &*value) {
        (FieldDesc::Scalar(_), PvField::ScalarArray(items)) => {
            items.first().cloned().map(PvField::Scalar)
        }
        (FieldDesc::Scalar(_), PvField::ScalarArrayTyped(items)) => {
            items.get(0).map(PvField::Scalar)
        }
        (FieldDesc::ScalarArray(_), PvField::Scalar(one)) => {
            Some(PvField::ScalarArray(vec![one.clone()]))
        }
        _ => {
            changed.set(bit);
            return Ok(());
        }
    };
    if let Some(taken) = taken {
        *value = taken;
        changed.set(bit);
    }
    Ok(())
}

/// Puts `delta` on `session`; `logged` starts the put log's line once the put
/// is sent, and the line is written when this returns.
async fn put_and_log(
    session: &mut PutSession,
    delta: &PvField,
    changed: &BitSet,
    logged: impl FnOnce() -> Option<TaskHandle<()>>,
) -> Result<(), PutError> {
    let mut put = std::pin::pin!(session.put(delta, changed));
    // The first poll sends the put or fails.
    let first = std::future::poll_fn(|cx| Poll::Ready(put.as_mut().poll(cx))).await;
    let line = match first {
        Poll::Ready(Err(PutError::NotSent(_) | PutError::FixValue(_))) => None,
        _ => logged(),
    };
    let result = match first {
        Poll::Ready(result) => result,
        Poll::Pending => put.await,
    };
    if let Some(line) = line {
        let _ = line.await;
    }
    result
}

/// Writes `line` in a task of its own: a put the client gives up while it is
/// written was sent all the same.
fn write_put_log(reactor: &Reactor, putlog: Arc<PutLog>, line: String) -> TaskHandle<()> {
    reactor.spawn(async move {
        if let Err(e) = putlog.write_record(line.as_bytes()).await {
            tracing::warn!(path = %putlog.path().display(), error = %e, "pva-gateway: put log write failed");
        }
    })
}

/// No EPICS name is empty or holds a newline, and p4p's answers for such
/// names hinge on quirks of Python's `re`.
fn answerable(name: &[u8]) -> bool {
    !name.is_empty() && !name.contains(&b'\n')
}

/// Upstream `PvaClient` names are text: a downstream name that is not UTF-8
/// has no upstream counterpart and is refused here, as the CA gateway does.
fn upstream_name(name: &[u8]) -> Option<&str> {
    std::str::from_utf8(name).ok()
}

fn upstream_name_op(name: &[u8]) -> Result<&str, OpError> {
    upstream_name(name).ok_or_else(|| {
        OpError::failed(format!(
            "PV name '{}' is not UTF-8 and cannot be forwarded upstream",
            String::from_utf8_lossy(name)
        ))
    })
}

impl ChannelSource for GatewayChannelSource {
    fn access(&self) -> &epics_base_rs::server::access_security::AccessGate {
        &self.policy.gate
    }

    /// A channel the pvlist no longer serves to its peer, after a reload
    /// since its admission, is closed instead of attached.
    fn notify_channel_open(&self, name: &[u8], ctx: &ChannelContext, channel: &ChannelControl) {
        match self.policy.channel_opened(name, ctx.peer, channel) {
            Some(upstream) => self.cache.attach_downstream(&upstream, channel),
            None => channel.close_when_answered(),
        }
    }

    fn notify_channel_operation(
        &self,
        _name: &[u8],
        _ctx: &ChannelContext,
        channel: &ChannelControl,
    ) {
        self.policy.end_if_moved(channel);
    }

    fn notify_channel_close(&self, _name: &[u8], _ctx: &ChannelContext, channel: &ChannelControl) {
        self.policy.channel_closed(channel);
        self.cache.detach_downstream(channel);
    }

    fn list_pvs(&self) -> Vec<epics_base_rs::types::RecordName> {
        // pva2pva's `GWServerChannelProvider` overrides only `channelFind`
        // and `createChannel`, NOT `channelList` (p2pApp/server.h:9-31), so
        // the base `ChannelProvider::channelList` returns
        // `Status::error("not implemented")` with an empty name array
        // (pvAccess ChannelAccessFactory.cpp:249-258); a gateway's built-in
        // `server` `op=channels` is therefore not a PV inventory. Returning
        // the proxied cache keys here masqueraded as that inventory — a
        // partial, lazily-populated, possibly-stale snapshot of upstream PVs
        // (never-touched PVs absent, disconnected entries lingering) that
        // pva2pva never exposes. Return empty to match: the gateway proxies
        // channels, it does not own a channel list.
        //
        // The operator cache dump is still available, but through a separate
        // diagnostic surface that does not claim to be `channelList`: the
        // `<prefix>:report` control RPC (`ControlSource::build_report` →
        // `ChannelCache::entry_status`), with per-channel connected/subscriber
        // detail.
        Vec::new()
    }

    async fn has_pv(&self, name: &[u8]) -> bool {
        self.connects(name, None).await
    }

    /// [`Self::claims`]'s answer, holding, poking and matching nothing. Like
    /// a SEARCH, it keeps the pvlist's decision on `name` among its recent
    /// ones.
    async fn searchable_from(&self, name: &[u8], requester: SocketAddr) -> bool {
        match self
            .policy
            .searched(name, &PolicyHost::from_peer(requester))
        {
            Searched::Upstream(upstream) => self.cache.connected(&upstream),
            Searched::Refused | Searched::Undecided => false,
        }
    }

    /// Answered at once, as p4p's `GWSource::test` answers
    /// (`pvxs_gw.cpp:849-881`): found when the pvlist has decided `name` for
    /// the requester and its upstream channel, held from this search on, is
    /// connected. A name the pvlist has not decided is left to its
    /// `SearchLane`, whatever becomes of this search: matched there, and
    /// its upstream channel held there if the match admits it, for the
    /// requester's next SEARCH.
    fn claims(&self, name: &[u8], search: &SearchContext<'_>) -> bool {
        let host = PolicyHost::from_peer(search.requester());
        match self.policy.searched(name, &host) {
            Searched::Upstream(upstream) => self.cache.searched(&upstream),
            Searched::Refused => false,
            Searched::Undecided => {
                self.policy.matching.search(&self.searching, name, host);
                false
            }
        }
    }

    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        // Forward a real upstream GET_FIELD rather than reading the monitor
        // cache descriptor. pva2pva forwards introspection through the
        // connected channel independently of monitor setup
        // (`p2pApp/channel.cpp:98-149`); `pvinfo` issues a one-shot
        // GET_FIELD that reuses the client's connection pool and no longer
        // waits on a first monitor event (see `has_pv`).
        let typed = |upstream: String| async move { self.upstream_type(&upstream).await };
        let typed = self.policy.while_served(name, None, typed);
        epics_base_rs::runtime::task::timeout(self.connect_timeout, typed)
            .await
            .ok()?
    }

    /// A downstream CREATE_CHANNEL, credentialed or not, resolves existence
    /// on the shared cache's held upstream channel under the gateway's own
    /// identity, as `has_pv` does (see there for the pva2pva
    /// `p2pApp/server.cpp:35-57` / `chancache.cpp:166-199` rationale); only
    /// the pvlist's `DENY FROM` makes the peer matter here.
    async fn has_pv_checked(&self, name: &[u8], ctx: ChannelContext) -> bool {
        self.connects(name, Some(ctx.peer)).await
    }

    /// A name the pvlist no longer serves to this peer (after `:reload`)
    /// fails the per-event ACL re-check, so its monitors end like a revoked
    /// READ.
    async fn revalidate_read(&self, pv_name: &[u8], ctx: ChannelContext) -> Option<AccessChecked> {
        self.policy
            .granted(pv_name, &ctx, AccessChecked::allows_read)
            .await
    }

    /// [`Self::await_introspection`] for a caller that cannot wait: `None`
    /// also when the upstream has not answered within `connect_timeout`.
    async fn get_introspection_checked(
        &self,
        name: &[u8],
        ctx: ChannelContext,
    ) -> Option<FieldDesc> {
        epics_base_rs::runtime::task::timeout(
            self.connect_timeout,
            self.await_introspection(name, ctx),
        )
        .await
        .ok()?
    }

    /// The type a downstream channel's first operation needs, waited for
    /// however late the upstream answers: a refusal here ends the client's
    /// operation for good. Losing the upstream channel closes the downstream
    /// one, which drops this wait. A pvlist that no longer serves the name to
    /// the peer ends it refused; one that moves it also closes the channel,
    /// and the old upstream's type is no answer from then on.
    async fn await_introspection(&self, name: &[u8], ctx: ChannelContext) -> Option<FieldDesc> {
        self.policy
            .while_served(name, Some(ctx.peer), |upstream| async move {
                self.upstream_type(&upstream).await
            })
            .await
    }

    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        // Forward a real upstream ChannelGet rather than serving the cached
        // monitor snapshot. pva2pva `p2pApp/channel.cpp:109-115` implements
        // GET as `entry->channel->createChannelGet(channelGetRequester,
        // pvRequest)`; the monitor cache (`moncache.cpp`) feeds downstream
        // MONITOR fanout only and never answers a ChannelGet. Replaying the
        // snapshot returned a value that could be stale at GET time, skipped
        // any upstream GET-side processing, and forced non-monitorable PVs
        // through the monitor path. `pvget` issues a one-shot GET that reuses
        // the client's connection pool, so no extra upstream search is paid.
        let client = self.cache.client();
        let read = |upstream: String| async move { client.pvget(&upstream).await.ok() };
        self.policy.while_served(name, None, read).await
    }

    /// Ctx-less PUT (no downstream credentials). BUG 3: this path
    /// MUST apply the same gateway-side ACF gate as
    /// `put_value_checked` — pre-fix it forwarded `pvput`
    /// unconditionally, so a `read_only` / deny-WRITE ACF policy was
    /// silently inert for any non-credentialed PUT. The check runs
    /// with empty/anonymous credentials (the only identity available
    /// on this path); when no ACF is installed the gate returns
    /// `ReadWrite`, preserving the legacy pass-through.
    async fn put_value(&self, name: &[u8], value: PvField) -> Result<(), OpError> {
        let checked = self.policy.check(name, None).await;
        // No monitor-gated preflight. The PUT forwards through the anonymous
        // client, which connects on demand and surfaces the upstream error
        // itself — exactly as `put_value_checked` does. pva2pva forwards
        // PUT through the connected upstream channel independently of
        // monitor setup (`p2pApp/channel.cpp:98-149`); a monitor-cache
        // lookup here made a write wait on a first monitor event (see
        // `has_pv`).
        self.put_once(checked, None, value).await
    }

    /// Credential-aware PUT — migration to the
    /// type-state API. Routes the put through the peer's own upstream
    /// identity, so the upstream IOC's ASG rules see the downstream user
    /// and never the gateway. The AccessChecked token gates entry — `NoAccess` or
    /// `Read`-only peers receive the same gateway-identifying error
    /// the default put_value_checked would produce.
    async fn put_value_checked(
        &self,
        checked: AccessChecked,
        value: PvField,
        ctx: ChannelContext,
    ) -> Result<(), OpError> {
        // no shared-cache preflight. The earlier
        // `self.cache.lookup(...)` confirmed existence but warmed the
        // *shared* client's pool and opened an upstream monitor under
        // the gateway/shared identity — yet the PUT below runs through
        // the per-credential client, so the preflight warmed the wrong pool
        // and leaked a shared-identity monitor as a side effect of a
        // credentialed write. Let the per-credential client resolve
        // existence and surface the upstream error itself.
        self.put_once(checked, Some(&ctx), value).await
    }

    /// A put on an op `open_put` opened nothing upstream for, because the
    /// ACF refused its peer then: refused still, or forwarded as
    /// `GatewayPutSink::put` forwards any put, on an upstream op of its
    /// own, once a rule grants it.
    async fn put_delta_checked(
        &self,
        checked: AccessChecked,
        desc: Arc<FieldDesc>,
        changed: BitSet,
        delta: &PvField,
        ctx: ChannelContext,
    ) -> Result<(), OpError> {
        self.put_sink(desc, ctx.pv_request.clone(), None)
            .put(checked, changed, delta, ctx)
            .await
    }

    async fn is_writable(&self, name: &[u8]) -> bool {
        // Proxy the UPSTREAM channel's connection state, not the local cache.
        //
        // pva2pva `GWChannel::getAccessRights` delegates to the connected
        // upstream channel — `return entry->channel->getAccessRights(pvField)`
        // (modules/pva2pva/p2pApp/channel.cpp:92-96) — so a gateway reports
        // the proxied upstream's rights, never a gateway-local flag.
        // Reporting mere monitor-cache presence advertised "writable"
        // whenever any prior op had populated the cache (and "not writable"
        // for a connectable PV not yet cached), independent of the upstream's
        // actual access — wrong on both edges.
        //
        // PVA transmits no per-field access-rights message and this client
        // exposes no per-field writability, so the faithful, physically-
        // available proxy is the upstream channel's CONNECTION: a channel the
        // gateway can connect to is the one whose rights pva2pva would
        // forward. Route the probe through the gateway-owned cache (the same
        // accounting as `has_pv`): a connectable PV counts in `cacheSize`, is
        // charged against the admission cap, and is reachable by
        // `:drop`/`:flush`, so repeated probes reuse the one cached channel
        // rather than opening an untracked connection per call.
        self.connects(name, None).await
    }

    /// Forward an RPC request through the upstream client. The default
    /// trait impl returns "RPC Not Implemented", which is a major p2pApp
    /// parity gap (review §1). With this override, RPC requests pass
    /// through transparently — `pvrpc` reuses the cached channel
    /// connection-pool entry so we don't pay a fresh search per call.
    async fn rpc(
        &self,
        name: &[u8],
        request_desc: FieldDesc,
        request_value: PvField,
    ) -> Result<RpcReply, OpError> {
        let checked = self.policy.check(name, None).await;
        // No monitor-gated preflight (see `put_value`): the RPC forwards
        // through the anonymous client, which connects on demand and
        // surfaces the upstream error itself.
        self.forward_rpc(checked, None, &request_desc, &request_value)
            .await
    }

    /// One upstream PUT op per downstream PUT op, under the downstream
    /// peer's identity like `put_value_checked`, whose type the downstream
    /// op takes; every put on it is gated by the gateway ACF in
    /// `GatewayPutSink::put`. A peer the ACF does not let write gets no
    /// upstream op: its op keeps the channel's type and each put goes to
    /// `put_delta_checked`.
    async fn open_put(
        &self,
        checked: AccessChecked,
        _desc: Arc<FieldDesc>,
        ctx: ChannelContext,
    ) -> Result<Option<Box<dyn PutSink>>, OpError> {
        if !checked.allows_put() {
            return match self.policy.upstream_of_check(&checked, Some(ctx.peer)) {
                Some(_) => Ok(None),
                None => Err(not_served(checked.pv_name().as_bytes())),
            };
        }
        let mut call = self.policy.forward(checked, Some(&ctx), Right::Put)?;
        match self.opened_put(&mut call, ctx.pv_request.clone()).await {
            Ok(sink) => Ok(Some(Box::new(sink))),
            Err(_) if !call.checked.allows_put() => Ok(None),
            Err(e) => Err(e),
        }
    }

    /// Credential-aware RPC. RPC is treated as WRITE-class for ACF: a
    /// peer with neither WRITE nor RPC is refused at the gateway with a
    /// gateway-identifying error (so an unauthorised caller cannot
    /// trigger archiver-control / state-change RPCs on the upstream
    /// IOC). pva2pva classifies `createChannelRPC` write-class — it
    /// blocks RPC under `p2pReadOnly` alongside Put/Process
    /// (`p2pApp/channel.cpp:140-149`) — and pvxs `sharedpv.cpp:162-179` has no
    /// built-in read-class RPC gate, so the prior READ-class gating let
    /// a read-only peer drive state-changing RPCs. On allow, the request
    /// is forwarded through the per-identity upstream client pool — the
    /// same identity-preserving routing `put_value_checked` uses — so the
    /// upstream IOC's ASG rules and audit logs see the real downstream
    /// identity instead of the gateway's.
    async fn rpc_checked(
        &self,
        checked: AccessChecked,
        request_desc: FieldDesc,
        request_value: PvField,
        ctx: ChannelContext,
    ) -> Result<RpcReply, OpError> {
        // no shared-cache preflight (see put_value_checked).
        // The RPC runs through the per-credential client, which resolves
        // existence and returns the upstream error itself.
        //
        // `forward_rpc` forwards the downstream RPC INIT pvRequest — captured
        // into `ctx.pv_request` at RPC INIT — as the upstream
        // create-time pvRequest, distinct from the EXEC argument
        // (`request_desc`/`request_value`). pva2pva forwards the original
        // create-time pvRequest into `createChannelRPC(..., pvRequest)`
        // (p2pApp/channel.cpp:140-149); the prior code reissued the
        // argument as the upstream INIT pvRequest, so a provider that
        // interprets create-time fields saw the wrong request shape.
        self.forward_rpc(checked, Some(&ctx), &request_desc, &request_value)
            .await
    }

    async fn subscribe_raw(
        &self,
        name: &[u8],
    ) -> Option<MonitorStream<epics_pva_rs::server_native::RawMonitorEvent>> {
        // legacy ctx-less path: updates-only, seed discarded (the
        // single-seed server path uses `subscribe_raw_seeded`).
        let open = |upstream: String| async move {
            self.subscribe_raw_inner(
                self.cache.clone(),
                &upstream,
                None,
                epics_pva_rs::server_native::source::DEFAULT_MONITOR_QUEUE_LIMIT,
            )
            .await
            .ok()
            .flatten()
        };
        let (_initial, updates) = self.policy.while_served(name, None, open).await?;
        Some(MonitorStream::Ring(updates))
    }

    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        // legacy ctx-less path: updates-only, seed discarded (the
        // single-seed server path uses `subscribe_seeded`). The internal
        // stream is `MonitorUpdate`; adapt to bare `PvField` for this
        // legacy signature (boundary dropped — not a wire-dispatch path).
        let open = |upstream: String| async move {
            self.subscribe_inner(
                self.cache.clone(),
                &upstream,
                None,
                epics_pva_rs::server_native::source::DEFAULT_MONITOR_QUEUE_LIMIT,
                plain_value,
            )
            .await
            .ok()
            .flatten()
        };
        let (_initial, updates) = self.policy.while_served(name, None, open).await?;
        Some(MonitorStream::Ring(updates))
    }

    /// Forward GET through the shared upstream client. Pre-fix this
    /// served `entry.snapshot()` from the monitor cache, which returned
    /// stale cached state instead of forwarding a real upstream ChannelGet
    /// (see `get_value` for the pva2pva `p2pApp/channel.cpp:109-115`
    /// rationale). The GET framing path: forward the
    /// upstream read AND the leaves the upstream marked in it.
    ///
    /// The trait default wraps [`Self::get_value_checked`] as
    /// `marked: None` — "the source assigned everything" — which for a
    /// gateway is false: the upstream frames only the leaves ITS source
    /// assigned (`to_wire_valid`), and the client decoder zero-fills the
    /// rest. Re-framing a full mask downstream would put those fabricated
    /// zeros on the wire (e.g. the seven `getProperties` never assigns).
    /// pva2pva forwards the upstream reply's own bitset
    /// (`p2pApp/channel.cpp:109-115`), which is what the upstream marks
    /// carried here reproduce. A root-bit reply (upstream said "whole
    /// structure") arrives as `None` and stays `None`.
    ///
    /// The upstream GET carries the default request, as p4p's cached GET
    /// does (`pvxs_gw.cpp` `onGetCached`): the op has the channel's whole
    /// type and the server applies the downstream selection to it. A
    /// pvDatabase upstream answers a forwarded `field(...)` with a narrower
    /// structure than that type.
    async fn read_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> Option<SourceRead> {
        self.forward_get(checked, ctx).await.ok()
    }

    async fn try_read_flat_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> Result<FlatRead, OpError> {
        self.forward_get(checked, ctx).await.map(FlatRead::Tree)
    }

    async fn get_value_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> Option<PvField> {
        // Forward a real upstream ChannelGet so the upstream IOC owns GET
        // freshness. pva2pva `p2pApp/channel.cpp:109-115` forwards createChannelGet
        // rather than replaying the monitor cache; the snapshot path
        // returned stale cache state and never ran the upstream GET-side
        // handler. The request is the default one: see `read_checked`.
        let read = self.forward_get(checked, ctx).await;
        read.ok().map(|read| read.value)
    }

    async fn subscribe_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> Option<MonitorStream<PvField>> {
        self.subscribe_checked_opts(checked, ctx, Default::default())
            .await
    }

    async fn subscribe_raw_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> Option<MonitorStream<epics_pva_rs::server_native::RawMonitorEvent>> {
        self.subscribe_raw_checked_opts(checked, ctx, Default::default())
            .await
    }

    /// decoded MONITOR with the downstream's event-affecting
    /// pvRequest options.
    ///
    /// The gateway no longer fans a single default-pvRequest upstream
    /// monitor out to every subscriber for a PV name. Following pva2pva
    /// (`p2pApp/channel.cpp:157-224`, `p2pApp/moncache.cpp:34-43,56-102`),
    /// the upstream monitor cache is keyed by `(pv_name, serialized
    /// pvRequest)`: each distinct downstream pvRequest opens — and shares
    /// — its own upstream monitor, opened with that exact pvRequest. A
    /// server-side `_filter` chain, `field(...)` projection, and the
    /// `record._options` (`queueSize`, `pipeline`) all travel verbatim to
    /// the upstream IOC, which produces the event stream the option set
    /// asks for; subscribers with an identical pvRequest still coalesce
    /// onto one upstream monitor.
    ///
    /// Carrying the request upstream removes the dual meaning that forced
    /// the old reject-gate: there is no longer a "default fanout" stream
    /// whose events diverge from what an event-affecting option demands,
    /// so nothing has to be rejected. The full request is forwarded
    /// structurally via `ctx.pv_request` (threaded through
    /// `subscribe_inner` → `ChannelCache::lookup_with_request`); of `opts`
    /// only `queue_size` is read, which sizes this monitor's own queue.
    async fn subscribe_checked_opts(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<MonitorStream<PvField>> {
        let name = self.policy.upstream_of_check(&checked, Some(ctx.peer))?;
        if !checked.allows_read() {
            return None;
        }
        let open = self.subscribe_inner(
            self.cache.clone(),
            &name,
            ctx.pv_request.as_ref(),
            opts.queue_size,
            plain_value,
        );
        self.open_while_readable(&checked, &ctx, open)
            .await
            .ok()
            .flatten()
            .map(|(_initial, updates)| MonitorStream::Ring(updates))
    }

    /// Raw-path counterpart of [`Self::subscribe_checked_opts`]. Same
    /// per-pvRequest upstream-monitor forwarding via `ctx.pv_request`.
    async fn subscribe_raw_checked_opts(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<MonitorStream<epics_pva_rs::server_native::RawMonitorEvent>> {
        let name = self.policy.upstream_of_check(&checked, Some(ctx.peer))?;
        if !checked.allows_read() {
            return None;
        }
        let open = self.subscribe_raw_inner(
            self.cache.clone(),
            &name,
            ctx.pv_request.as_ref(),
            opts.queue_size,
        );
        self.open_while_readable(&checked, &ctx, open)
            .await
            .ok()
            .flatten()
            .map(|(_initial, updates)| MonitorStream::Ring(updates))
    }

    /// Single-seed MONITOR (the server's monitor START dispatch path).
    /// The gateway seeds the monitor from its shared upstream-monitor
    /// CACHED snapshot, captured atomically with subscriber registration
    /// inside `subscribe_inner` — matching pvxs/pva2pva, which copy one
    /// cached `lastelem` per `start()` (`moncache.cpp:270-320`). The
    /// trait default would instead seed via `read_checked`, which for the
    /// gateway forwards a FRESH upstream ChannelGet (like its
    /// `get_value_checked` — correct for a standalone GET, wrong for a
    /// monitor seed) AND would double-seed against this stream. The full
    /// request travels upstream via `ctx.pv_request`; `opts.queue_size`
    /// sizes this monitor's own queue.
    async fn subscribe_seeded(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> epics_pva_rs::server_native::source::MonitorOpen<
        epics_pva_rs::server_native::source::MonitorUpdate,
    > {
        let Some(name) = self.policy.upstream_of_check(&checked, Some(ctx.peer)) else {
            return Ok(None);
        };
        if !checked.allows_read() {
            return Ok(None);
        }
        let open = self.subscribe_inner(
            self.cache.clone(),
            &name,
            ctx.pv_request.as_ref(),
            opts.queue_size,
            Some,
        );
        let Some((initial, updates)) = self.open_while_readable(&checked, &ctx, open).await? else {
            return Ok(None);
        };
        // `subscribe_inner` already yields a `MonitorUpdate` stream that
        // carries the `type_changed` boundary; forward it as the
        // seed's update stream so the server's decoded loop emits MONITOR
        // FINISH on an upstream descriptor change.
        // The gateway suspends its single upstream subscription per
        // `(name, ctx)` cache layer via `notify_monitor_start`, not per
        // downstream op, so no per-op `MonitorGate` here.
        Ok(Some(
            epics_pva_rs::server_native::source::SubscriptionSeed {
                // The seed is the cache's merged upstream snapshot, declared
                // whole-structure — pva2pva's `changedBitSet->set(0)` on the
                // element it hands a starting MonitorUser (`moncache.cpp:304-312`),
                // rendered as the canonical full leaf bitset because our encoder
                // cannot emit the root bit. `channel_cache::monitor_seed` owns that
                // rule; nothing here may re-declare it. Post-seed updates are the
                // other rule — they carry the upstream event's own changed bitset
                // through `MonitorUpdate::marked` (`moncache.cpp:142`).
                initial,
                updates: MonitorStream::Ring(updates),
                on_start: None,
                rights: epics_pva_rs::server_native::source::RightsChanges::InStream {
                    stale_check: !checked.is_current(&self.policy.gate),
                },
                judge: None,
            },
        ))
    }

    /// Raw-path counterpart of [`Self::subscribe_seeded`]. Same cached
    /// snapshot seed (decoded — the server encodes the START frame
    /// through the regular path even on the raw path) captured
    /// atomically with raw subscriber registration.
    async fn subscribe_raw_seeded(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> epics_pva_rs::server_native::source::MonitorOpen<
        epics_pva_rs::server_native::RawMonitorEvent,
    > {
        let Some(name) = self.policy.upstream_of_check(&checked, Some(ctx.peer)) else {
            return Ok(None);
        };
        if !checked.allows_read() {
            return Ok(None);
        }
        let open = self.subscribe_raw_inner(
            self.cache.clone(),
            &name,
            ctx.pv_request.as_ref(),
            opts.queue_size,
        );
        let Some((initial, updates)) = self.open_while_readable(&checked, &ctx, open).await? else {
            return Ok(None);
        };
        Ok(Some(
            epics_pva_rs::server_native::source::SubscriptionSeed {
                // Same contract as `subscribe_seeded`: the seed is whole-structure
                // (`channel_cache::monitor_seed`). The raw path's seed is encoded
                // through the decoded path, so it goes on the wire with exactly
                // that bitset.
                initial,
                updates: MonitorStream::Ring(updates),
                on_start: None,
                rights: epics_pva_rs::server_native::source::RightsChanges::InStream {
                    stale_check: !checked.is_current(&self.policy.gate),
                },
                judge: None,
            },
        ))
    }

    /// The gateway declares NO pipeline-window watermarks, and therefore
    /// never asks the server for pause/resume callbacks (the trait default
    /// `notify_watermark` is a no-op).
    ///
    /// A downstream monitor must not throttle the upstream: that upstream is
    /// shared with every co-subscriber of the same (PV, credential), and a
    /// pause is not divisible. pva2pva does not throttle either — its
    /// `MonitorCacheEntry::monitorEvent` polls the upstream dry with a bare
    /// `//TODO: flow control` where an upstream throttle would go
    /// (`moncache.cpp:133-137`) and absorbs a slow downstream in that
    /// downstream's OWN `overflowElement`, counting the coalesced updates in
    /// `ndropped` (`:157-174`).
    ///
    /// Declaring `Some((0, 0))` here is what made the R18-25 starvation
    /// reachable: it turned every downstream DATA emission into a pause vote
    /// on the shared upstream, and an op became a *voter* only by crossing LOW
    /// itself — so a non-pipelined co-subscriber could neither vote nor undo
    /// the pause, and starved. The overflow absorption the gateway already has
    /// (broadcast lag → `pending_overrun` → the overrun mark on the next body,
    /// see `subscribe_raw_inner` / `subscribe_inner`) IS pva2pva's mechanism,
    /// and it needs no upstream throttle.
    async fn monitor_watermarks(&self, name: &[u8]) -> Option<(usize, usize)> {
        let name = upstream_name(name)?;
        let _ = name;
        None
    }

    /// The upstream name, p4p's `GWChanInfo::usname`: the gateway status
    /// tables group downstream traffic by it.
    async fn channel_report_info(&self, name: &[u8], ctx: ChannelContext) -> Option<String> {
        self.upstream_name(name, Some(ctx.peer))
            .map(|n| String::from_utf8_lossy(&n).into_owned())
    }
}

impl ServerPolicy {
    /// [`SourcePolicy::store`].
    pub(crate) fn store(
        &self,
        acf: Option<Arc<AccessSecurityConfig>>,
        pvlist: Option<Arc<PvList>>,
    ) -> Installing {
        self.policy.store(acf, pvlist)
    }

    /// [`SourcePolicy::set_pvlist`].
    pub(crate) fn set_pvlist(&self, pvlist: Option<Arc<PvList>>) {
        self.policy.set_pvlist(pvlist);
    }

    /// Whether `self` and `other` are one server's policy.
    pub(crate) fn same(&self, other: &ServerPolicy) -> bool {
        Arc::ptr_eq(&self.policy, &other.policy)
    }

    /// A server's policy enforcing `acf` and `pvlist` from its first check,
    /// its `INP*` inputs read through `inputs` on `reactor`, forwarding no
    /// `banned` name upstream.
    pub(crate) fn new(
        reactor: &Reactor,
        acf: Option<Arc<AccessSecurityConfig>>,
        pvlist: Option<Arc<PvList>>,
        inputs: Option<Arc<dyn InpClient>>,
        banned: BannedNames,
    ) -> Self {
        Self {
            policy: Arc::new(SourcePolicy::new(reactor, acf, pvlist, inputs, banned)),
        }
    }

    /// The rights the server grants `user` with `roles` from `host` on
    /// `name`, through its pvlist and gate; `None` when the pvlist does not
    /// serve `name` to `host`.
    #[cfg(tokio_backend)]
    pub(crate) async fn access_test(
        &self,
        name: &[u8],
        host: &PolicyHost,
        user: &[u8],
        roles: &[epics_base_rs::types::PvString],
        method: &str,
        authority: &str,
    ) -> Option<AccessTest> {
        let checked = self
            .policy
            .gate
            .check_with_roles(name, host.as_str(), user, roles, method, authority)
            .await;
        let access = self.policy.access.pair_of(&checked);
        self.policy.upstream_in(access.map(), name, Some(host))?;
        let (asg, asl) = access.map().asg_asl(name);
        Some(AccessTest { asg, asl, checked })
    }

    /// The ACF the server enforces, read-only.
    #[cfg(tokio_backend)]
    pub(crate) fn acf(&self) -> Option<Arc<AccessSecurityConfig>> {
        self.policy.access.acf().load_full()
    }

    /// The gate the server checks every operation of its proxies with.
    #[cfg(tokio_backend)]
    pub(crate) fn gate(&self) -> &epics_base_rs::server::access_security::AccessGate {
        &self.policy.gate
    }
}

/// What [`ServerPolicy::access_test`] resolves: p4p's `asTest`.
#[cfg(tokio_backend)]
pub(crate) struct AccessTest {
    pub(crate) asg: String,
    pub(crate) asl: u8,
    pub(crate) checked: AccessChecked,
}

impl GatewayChannelSource {
    /// The upstream name `peer`'s `name` resolves to through the live
    /// pvlist; `None` when the pvlist does not serve it to `peer`.
    pub(crate) fn upstream_name(
        &self,
        name: &[u8],
        peer: Option<SocketAddr>,
    ) -> Option<epics_base_rs::types::RecordName> {
        self.upstream_of(name, peer)
            .map(|n| epics_base_rs::types::RecordName::from(n.as_ref()))
    }
}

impl super::middleware::HeldUpstream for GatewayChannelSource {
    fn upstream_name(
        &self,
        name: &[u8],
        peer: SocketAddr,
    ) -> Option<epics_base_rs::types::RecordName> {
        GatewayChannelSource::upstream_name(self, name, Some(peer))
    }

    fn upstream_name_checked(
        &self,
        checked: &AccessChecked,
        peer: SocketAddr,
    ) -> Option<epics_base_rs::types::RecordName> {
        self.policy
            .upstream_of_check(checked, Some(peer))
            .map(|n| epics_base_rs::types::RecordName::from(n.as_ref()))
    }

    /// Through the gateway's own upstream client, under no peer's identity.
    fn read(&self, name: epics_base_rs::types::RecordName) -> super::middleware::UpstreamRead {
        let client = Arc::clone(self.cache.client());
        Box::pin(async move { get_upstream(&client, upstream_name_op(name.as_bytes())?).await })
    }
}

impl GatewayChannelSource {
    /// The gateway's upstream client and every per-identity client derived
    /// from it.
    #[cfg(tokio_backend)]
    pub(crate) fn upstream_clients(&self) -> Vec<Arc<PvaClient>> {
        self.identities.clients()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[cfg(tokio_backend)]
    use crate::match_lane::MatchLane;
    use epics_base_rs::runtime::task::Period;
    use epics_base_rs::server::access_security::{parse_acf, parse_p4p_acf};
    use epics_pva_rs::server_native::source::OpErrorKind;

    /// The upstream client names text, so a non-UTF-8 downstream name is
    /// refused at the gateway rather than forwarded under a lossy rename.
    #[test]
    fn a_non_utf8_name_is_refused_at_the_upstream_boundary() {
        assert_eq!(upstream_name(b"GW:PV"), Some("GW:PV"));
        assert_eq!(upstream_name(b"TEMP:\xb0C"), None);
        let err = upstream_name_op(b"TEMP:\xb0C").unwrap_err();
        assert_eq!(err.kind, OpErrorKind::Failed);
    }

    fn make_ctx(host: &str, account: &str, method: &str) -> ChannelContext {
        use std::net::{IpAddr, Ipv4Addr, SocketAddr};
        ChannelContext {
            peer: SocketAddr::new(IpAddr::V4(Ipv4Addr::new(127, 0, 0, 1)), 0),
            creds: std::sync::Arc::new(epics_pva_rs::server_native::config::ClientCredentials {
                account: account.into(),
                method: method.to_string(),
                host: host.to_string(),
                authority: String::new(),
                roles: Vec::new(),
            }),
            pv_request: None,
            log: Default::default(),
        }
    }

    fn make_source() -> GatewayChannelSource {
        GatewayChannelSource::new(make_cache())
    }

    fn make_cache() -> Arc<ChannelCache> {
        let client = Arc::new(PvaClient::builder().build());
        ChannelCache::new(
            crate::test_reactor(),
            client,
            Period::new(Duration::from_secs(60)).unwrap(),
        )
    }

    /// Mint an [`AccessChecked`] token for `(pv, ctx)` through the
    /// source's own gate — the same path tcp.rs uses before calling
    /// the typed `_checked` op methods. Used by the tests below to
    /// exercise the type-state API after the `_ctx` methods were
    /// folded into the `_checked` family.
    async fn check(src: &GatewayChannelSource, pv: &str, ctx: &ChannelContext) -> AccessChecked {
        src.access()
            .check(
                pv,
                &ctx.creds.host,
                &ctx.creds.account,
                &ctx.creds.method,
                "",
            )
            .await
    }

    /// A channel open on `upstream` as `name`, attached at `src`.
    #[cfg(tokio_backend)]
    fn open_channel(
        src: &GatewayChannelSource,
        sid: u32,
        name: &str,
        closes: &tokio::sync::mpsc::UnboundedSender<ChannelControl>,
    ) -> ChannelControl {
        let channel = ChannelControl::new(sid, closes.clone());
        let ctx = make_ctx("", "", "anonymous");
        src.notify_channel_open(name.as_bytes(), &ctx, &channel);
        channel
    }

    /// The next channel closed by its source.
    #[cfg(tokio_backend)]
    async fn next_closed(
        closed: &mut tokio::sync::mpsc::UnboundedReceiver<ChannelControl>,
    ) -> ChannelControl {
        tokio::time::timeout(fact_budget::FACT_BUDGET, closed.recv())
            .await
            .expect("no channel was closed")
            .unwrap()
    }

    /// A pvlist put in force, alone or with an ACF, closes the channels whose
    /// name it forwards to another upstream, and no other: not one it
    /// forwards where it opened, by whatever rule, nor one it stops serving.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_new_pvlist_closes_the_channels_it_forwards_elsewhere() {
        for with_acf in [false, true] {
            let src = make_source();
            for upstream in ["US:A", "US:B", "GW:SAME"] {
                src.cache.insert_test_connection(upstream).await;
            }
            let (tx, mut closed) = tokio::sync::mpsc::unbounded_channel();
            src.set_pvlist(pvlist(".* ALLOW\nGW:N ALIAS US:A\nGW:M ALIAS US:A\n"));
            let moved = open_channel(&src, 1, "GW:N", &tx);
            open_channel(&src, 2, "GW:M", &tx);
            open_channel(&src, 3, "GW:SAME", &tx);
            open_channel(&src, 4, "US:A", &tx);
            let gone = open_channel(&src, 5, "GW:N", &tx);
            src.notify_channel_close(b"GW:N", &make_ctx("", "", "anonymous"), &gone);
            assert!(closed.try_recv().is_err(), "with_acf {with_acf}");

            let list = pvlist(".* ALLOW\nGW:N ALIAS US:B\nGW:(M) ALIAS US:A\nUS:A DENY\n");
            if with_acf {
                src.server_policy().store(None, list).await;
            } else {
                src.set_pvlist(list);
            }
            assert_eq!(next_closed(&mut closed).await, moved, "with_acf {with_acf}");
            let reopened = open_channel(&src, 6, "GW:N", &tx);
            src.set_pvlist(pvlist(".* ALLOW\nGW:N ALIAS US:A\nGW:M ALIAS US:A\n"));
            assert_eq!(
                next_closed(&mut closed).await,
                reopened,
                "with_acf {with_acf}"
            );
        }
    }

    /// One peer opens a name twice across a pvlist reload that remaps it: each
    /// channel stays credited to the upstream it opened on, so closing the
    /// first frees only the first upstream's hold, and a drop of the second
    /// upstream closes only the second channel.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_channel_reopened_across_a_reload_is_credited_to_its_own_upstream() {
        let src = make_source();
        let (tx, mut closed) = tokio::sync::mpsc::unbounded_channel();
        src.cache.insert_test_connection("US:A").await;
        src.cache.insert_test_connection("US:B").await;
        src.set_pvlist(pvlist(".* ALLOW\nGW:N ALIAS US:A\n"));
        let first = open_channel(&src, 1, "GW:N", &tx);
        src.set_pvlist(pvlist(".* ALLOW\nGW:N ALIAS US:B\n"));
        let second = open_channel(&src, 2, "GW:N", &tx);

        assert_eq!(next_closed(&mut closed).await, first);
        src.notify_channel_close(b"GW:N", &make_ctx("", "", "anonymous"), &first);
        src.cache.cleanup_tick_for_test().await;
        src.cache.cleanup_tick_for_test().await;
        assert_eq!(src.cache.names().await, ["US:B"]);
        assert!(src.cache.drop_entry("US:B").await);
        assert_eq!(closed.try_recv().ok(), Some(second));
        assert!(closed.try_recv().is_err());
    }

    /// A channel opening while a reload moves its name to another upstream
    /// ends up on the new one or closed.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn no_channel_opened_during_a_reload_stays_on_the_old_upstream() {
        const RELOADS: usize = 60;
        let src = Arc::new(make_source());
        src.cache.insert_test_connection("US:0").await;
        src.cache.insert_test_connection("US:1").await;
        let rules: String = (0..20).map(|n| format!("OTHER{n}:.* ALLOW\n")).collect();
        let list = |n: usize| pvlist(&format!(".* ALLOW\nGW:N ALIAS US:{}\n{rules}", n % 2));
        src.set_pvlist(list(0));
        let ctx = make_ctx("", "", "anonymous");
        for n in 1..=RELOADS {
            let (tx, mut closed) = tokio::sync::mpsc::unbounded_channel();
            let next = list(n);
            let start = Arc::new(std::sync::Barrier::new(2));
            let opening = std::thread::spawn({
                let (src, start) = (src.clone(), start.clone());
                move || {
                    start.wait();
                    open_channel(&src, 1, "GW:N", &tx)
                }
            });
            start.wait();
            src.set_pvlist(next);
            let channel = opening.join().unwrap();
            let on = src.policy.channels.lock()[&channel].upstream.clone();
            if *on != *format!("US:{}", n % 2) {
                assert_eq!(next_closed(&mut closed).await, channel);
            }
            src.notify_channel_close(b"GW:N", &ctx, &channel);
        }
    }

    /// Until `close_moved` has gone through every list it still has to, the
    /// operation itself finds a channel one of them moved, though a later one
    /// moved it back, and ends it. Not one the lists leave where it opened,
    /// nor one they stop serving, nor one opened by the newest of them.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_operation_ends_a_moved_channel_ahead_of_close_moved() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let src = make_source();
        for upstream in ["US:A", "US:B"] {
            src.cache.insert_test_connection(upstream).await;
        }
        let (tx, mut closed) = tokio::sync::mpsc::unbounded_channel();
        let on_a = ".* ALLOW\nGW:N ALIAS US:A\nGW:M ALIAS US:A\n";
        src.set_pvlist(pvlist(on_a));
        let moved = open_channel(&src, 1, "GW:N", &tx);
        let same = open_channel(&src, 2, "GW:M", &tx);
        let gone = open_channel(&src, 3, "US:A", &tx);
        let ctx = make_ctx("", "", "anonymous");
        let mut ended_by_operation = |name: &str, channel: &ChannelControl| {
            src.notify_channel_operation(name.as_bytes(), &ctx, channel);
            closed.try_recv().ok()
        };

        let lane = MatchLane::pva_gateway().hold();
        assert_eq!(ended_by_operation("GW:N", &moved), None, "before a reload");
        src.set_pvlist(pvlist(
            ".* ALLOW\nGW:N ALIAS US:B\nGW:(M) ALIAS US:A\nUS:A DENY\n",
        ));
        src.set_pvlist(pvlist(on_a));
        let reopened = open_channel(&src, 4, "GW:N", &tx);
        assert_eq!(ended_by_operation("GW:M", &same), None);
        assert_eq!(ended_by_operation("US:A", &gone), None);
        assert_eq!(ended_by_operation("GW:N", &reopened), None);
        assert_eq!(ended_by_operation("GW:N", &moved), Some(moved.clone()));

        drop(lane);
        until("close_moved never went through its lists", || {
            src.policy.unsettled.load().is_empty()
        })
        .await;
        assert!(closed.try_recv().is_err(), "a second close, or another's");
    }

    /// A GET, a PUT, an RPC and a put on a held session that reach a channel
    /// a reload moved, ahead of the reload's own close: the channel ends
    /// instead of running them with the old PV's type, so the client's next
    /// channel gives each the new PV's, once, and the held put runs nowhere.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn an_operation_ahead_of_a_moved_channels_close_runs_on_the_new_upstream() {
        use epics_pva_rs::client_native::ops_v2::PutError;
        use epics_pva_rs::pvdata::{ScalarType, ScalarValue};
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let typed = |ty, value| {
            let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
            s.set("value", PvField::Scalar(value));
            let desc = FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ty))].into(),
            };
            (desc, PvField::Structure(s))
        };
        let ran = Arc::new(Mutex::new(Vec::new()));
        let source = SharedSource::new();
        for (name, (desc, value)) in [
            (
                "US:OLD",
                typed(ScalarType::Double, ScalarValue::Double(1.0)),
            ),
            (
                "US:NEW",
                typed(ScalarType::String, ScalarValue::String("new".into())),
            ),
        ] {
            let pv = SharedPV::new();
            let puts = ran.clone();
            pv.on_put(move |_, _| {
                puts.lock().push(format!("PUT {name}"));
                Ok(())
            });
            let (rpcs, reply) = (ran.clone(), (desc.clone(), value.clone()));
            pv.on_rpc(move |_, _, _| {
                rpcs.lock().push(format!("RPC {name}"));
                Ok(reply.clone())
            });
            pv.open(desc, value).unwrap();
            source.add(name, pv);
        }
        let upstream = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).unwrap();
        let value_in = |field: PvField| match field {
            PvField::Structure(s) => s.get_field("value").cloned(),
            _ => None,
        };
        let new = Some(PvField::Scalar(ScalarValue::String("new".into())));

        for op in ["GET", "PUT", "RPC", "held PUT"] {
            let src = Arc::new(source_pinned_at(upstream.tcp_addr()));
            src.set_pvlist(pvlist("GW:N ALIAS US:OLD\n"));
            let gateway = PvaServer::start(src.clone(), PvaServerConfig::isolated()).unwrap();
            let ds = PvaClient::builder()
                .server_addr(gateway.tcp_addr())
                .timeout(fact_budget::FACT_BUDGET)
                .build();
            ds.pvget("GW:N").await.expect("a get of the old PV");
            let mut held = ds.pvput_open("GW:N", None).await.expect("a session");

            let lane = MatchLane::pva_gateway().hold();
            src.set_pvlist(pvlist("GW:N ALIAS US:NEW\n"));
            match op {
                "GET" => {
                    let got = ds.pvget("GW:N").await.expect("a get of the new PV");
                    assert_eq!(value_in(got), new);
                }
                "PUT" => ds.pvput("GW:N", "text").await.expect("a put"),
                "RPC" => {
                    let (desc, arg) = typed(ScalarType::Double, ScalarValue::Double(3.0));
                    let reply = ds.pvrpc("GW:N", &desc, &arg).await.expect("an RPC");
                    assert_eq!(value_in(reply.into_value().unwrap().1), new);
                }
                _ => {
                    let (delta, changed) = nt_double(3.0);
                    let put =
                        tokio::time::timeout(fact_budget::FACT_BUDGET, held.put(&delta, &changed));
                    let put = put.await.expect("the held put never ended");
                    assert!(
                        matches!(put, Err(PutError::Sent(_) | PutError::NotSent(_))),
                        "{put:?}"
                    );
                }
            }
            drop(lane);
            until("close_moved never went through its list", || {
                src.policy.unsettled.load().is_empty()
            })
            .await;
            let got = ds.pvget("GW:N").await.expect("a get after the close");
            assert_eq!(value_in(got), new, "{op}");
            let want = match op {
                "PUT" | "RPC" => vec![format!("{op} US:NEW")],
                _ => Vec::new(),
            };
            assert_eq!(std::mem::take(&mut *ran.lock()), want, "{op}");
        }
    }

    /// A channel opening on an upstream that is not connected by then is
    /// closed, as p4p closes one whose `connector->connected()` is false
    /// (`pvxs_gw.cpp:818-823`): the upstream was lost, or dropped, after
    /// the channel's admission, or the pvlist stopped serving its name.
    /// One on a connected upstream stays open.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_channel_opening_on_an_unconnected_upstream_is_closed() {
        let src = make_source();
        let ctx = make_ctx("", "", "anonymous");
        let (tx, mut closed) = tokio::sync::mpsc::unbounded_channel();
        src.cache.insert_test_connection("US:LOST").await;
        src.cache.lose_test_connection("US:LOST").await;
        src.cache.insert_test_connection("US:DROPPED").await;
        assert!(src.cache.drop_entry("US:DROPPED").await);
        src.cache.insert_test_connection("US:UP").await;
        src.set_pvlist(pvlist(".* ALLOW\nUS:DENIED DENY\n"));
        for (sid, name) in [
            (1, "US:LOST"),
            (2, "US:DROPPED"),
            (3, "US:DENIED"),
            (4, "US:UP"),
        ] {
            let channel = ChannelControl::new(sid, tx.clone());
            src.notify_channel_open(name.as_bytes(), &ctx, &channel);
            let close = closed.try_recv().ok().map(|c| c.sid());
            let want = (name != "US:UP").then_some(sid);
            assert_eq!(close, want, "{name}");
        }
    }

    /// A monitor closed on a PV that never posts again gives back its
    /// subscriber slot and stops retaining the cache entry as it closes, on
    /// the decoded and the raw path alike.
    #[tokio::test]
    async fn closing_a_monitor_on_a_quiet_pv_gives_back_its_slot() {
        let src = make_source();
        for raw in [false, true] {
            src.cache.insert_test_entry("Q:PV").await;
            let stream = if raw {
                src.subscribe_raw(b"Q:PV").await.map(drop)
            } else {
                src.subscribe(b"Q:PV").await.map(drop)
            };
            assert!(stream.is_some(), "raw {raw}");
            assert_eq!(src.live_subscribers(), 0, "raw {raw}");
            let entry = src.cache.peek("Q:PV").await.expect("the entry");
            assert_eq!(entry.subscriber_count(), 0, "raw {raw}");
        }
    }

    /// pva2pva exposes no `channelList`, so a gateway's `server`
    /// `op=channels` must not be a PV inventory. `list_pvs()` must return
    /// empty even when the cache holds proxied upstream PVs — those names
    /// are visible only through the `<prefix>:report` diagnostic, not as
    /// channel inventory.
    #[tokio::test]
    async fn list_pvs_does_not_expose_cached_upstream_pvs() {
        let src = make_source();
        src.cache.insert_test_entry("UPSTREAM:PV").await;
        // The entry really is cached (so the empty list_pvs is a
        // deliberate hide, not an empty cache).
        assert!(
            src.cache.names().await.contains(&"UPSTREAM:PV".to_string()),
            "test entry must be present in the cache"
        );
        assert!(
            src.list_pvs().is_empty(),
            "gateway list_pvs must not masquerade the cache as channelList (pva2pva parity)"
        );
    }
    /// R18-25: the gateway declares NO pipeline watermarks, so the server
    /// never asks it to pause a shared upstream. pva2pva does not throttle
    /// upstream either (`moncache.cpp:133-137`, the `//TODO: flow control`);
    /// a slow downstream is absorbed in its own overflow element.
    ///
    /// Pre-fix this returned `Some((0, 0))`, which turned every downstream
    /// DATA emission into a pause vote on the shared upstream and let one slow
    /// pipelined client starve every co-subscriber.
    #[tokio::test]
    async fn r18_25_gateway_declares_no_pipeline_watermarks() {
        let src = make_source();
        assert_eq!(
            <GatewayChannelSource as ChannelSource>::monitor_watermarks(&src, b"ANY:PV").await,
            None,
            "a downstream monitor must never throttle the shared upstream"
        );
    }

    /// Baseline: with no ACF attached, `acl_level` reports
    /// `ReadWrite` so the gateway's pre-existing pass-through fast
    /// path stays hot. This was previously the only behaviour.
    #[tokio::test]
    async fn acl_level_no_acf_is_readwrite() {
        let src = make_source();
        let level = src
            .acl_level("any:pv", &make_ctx("h", "anyone", "anonymous"))
            .await;
        assert!(matches!(level, AccessLevel::ReadWrite));
    }

    /// A monitor checked before the gate's ACF was swapped re-checks read
    /// access before its seed, though the swap moved no version: refused by
    /// an ACF that denies it, and by one that does not still asked again for
    /// the swap its open may have missed.
    #[epics_base_rs::epics_test]
    async fn a_monitor_checked_before_an_acf_swap_rechecks_before_its_seed() {
        use epics_pva_rs::server_native::MonitorOptions;
        use epics_pva_rs::server_native::source::RightsChanges;
        const READS: &str = "ASG(DEFAULT) {\n    RULE(1, READ)\n}\n";
        for (swapped, reads) in [("ASG(DEFAULT)\n", false), (READS, true)] {
            let src = make_source();
            src.set_acf(Some(parse_acf(READS).unwrap())).await;
            src.cache.insert_test_entry("SWAP:PV").await;
            let ctx = make_ctx("h", "u", "anonymous");
            let checked = check(&src, "SWAP:PV", &ctx).await;
            src.policy
                .access
                .acf()
                .store(Some(Arc::new(parse_acf(swapped).unwrap())));

            let decoded = src
                .subscribe_seeded(checked.clone(), ctx.clone(), MonitorOptions::default())
                .await
                .expect("the decoded monitor's answer")
                .map(|seed| seed.rights);
            let raw = src
                .subscribe_raw_seeded(checked, ctx, MonitorOptions::default())
                .await
                .expect("the raw monitor's answer")
                .map(|seed| seed.rights);
            for rights in [decoded, raw] {
                match rights {
                    None => assert!(!reads, "refused by {swapped}"),
                    Some(RightsChanges::InStream { stale_check: true }) => assert!(reads),
                    rights => panic!("{rights:?}"),
                }
            }
        }
    }

    /// With an ACF attached, downstream peers must match
    /// the DEFAULT ASG's rules. PUT is denied for callers not in
    /// the WRITE rule; GET still goes through when READ is granted
    /// (none of these tests hit `cache.lookup` because the ACL
    /// check runs first and returns Err/None).
    #[tokio::test]
    async fn put_value_ctx_denied_when_acf_no_write() {
        let src = make_source();
        let cfg = parse_acf(
            r#"
UAG(admins) { admin }
ASG(DEFAULT) {
    RULE(1, READ)
    RULE(1, WRITE) { UAG(admins) }
}
"#,
        )
        .unwrap();
        src.set_acf(Some(cfg)).await;

        // PUT as non-admin → must be denied at the gateway (no
        // upstream lookup needed).
        let dummy_value = PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(0.0));
        let ctx = make_ctx("h", "intruder", "anonymous");
        let token = check(&src, "any:pv", &ctx).await;
        let err = src
            .put_value_checked(token, dummy_value, ctx)
            .await
            .expect_err("PUT must be denied for non-admin under DEFAULT ASG");
        assert_eq!(
            err.kind,
            OpErrorKind::Denied,
            "gateway ACF write denial must classify as Denied: {err:?}"
        );
        assert_eq!(
            err.message, "Put permission denied by gateway",
            "denial reason must name the gateway as enforcement point: {err:?}",
        );
    }

    /// A NoAccess rule denies GET and MONITOR (returns
    /// None — same shape as unknown PV at the wire layer).
    #[tokio::test]
    async fn get_and_subscribe_denied_when_acf_no_access() {
        let src = make_source();
        let cfg = parse_acf(
            r#"
UAG(ops) { alice }
ASG(DEFAULT) {
    RULE(1, READ) { UAG(ops) }
}
"#,
        )
        .unwrap();
        src.set_acf(Some(cfg)).await;

        let ctx = make_ctx("h", "intruder", "anonymous");
        let get_token = check(&src, "any:pv", &ctx).await;
        assert!(
            src.get_value_checked(get_token, ctx.clone())
                .await
                .is_none(),
            "GET must be denied for non-ops"
        );
        let sub_token = check(&src, "any:pv", &ctx).await;
        assert!(
            src.subscribe_checked(sub_token, ctx).await.is_none(),
            "MONITOR must be denied for non-ops"
        );
    }

    /// Hot-swapping the ACF cell takes effect on the next
    /// op. Mirrors the PVA-server-side AcfCell test.
    #[tokio::test]
    async fn acf_swap_takes_effect_on_next_op() {
        let src = make_source();
        let deny = parse_acf(r#"ASG(DEFAULT) { RULE(1, READ) }"#).unwrap();
        src.set_acf(Some(deny)).await;

        let dummy_value = PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(0.0));
        let ctx = make_ctx("h", "anyone", "anonymous");
        let deny_token = check(&src, "any:pv", &ctx).await;
        assert!(
            src.put_value_checked(deny_token, dummy_value.clone(), ctx.clone())
                .await
                .is_err(),
            "initial deny-WRITE policy must reject PUT"
        );

        let permissive = parse_acf(r#"ASG(DEFAULT) { RULE(1, READ) RULE(1, WRITE) }"#).unwrap();
        src.set_acf(Some(permissive)).await;

        // After swap the ACL check passes; the call now reaches the
        // upstream `cache.lookup` which fails (no upstream IOC in
        // test), so the error is a lookup/timeout — NOT the gateway
        // ACL denial. We assert the denial string is gone.
        let allow_token = check(&src, "any:pv", &ctx).await;
        let result = src.put_value_checked(allow_token, dummy_value, ctx).await;
        if let Err(msg) = result {
            assert!(
                !msg.message.contains("permission denied by gateway"),
                "post-swap PUT must NOT be ACL-denied: {msg:?}",
            );
            assert_eq!(
                msg.kind,
                OpErrorKind::Failed,
                "forwarded upstream error must classify as Failed, not a gateway denial: {msg:?}"
            );
        }
    }

    fn pvlist(text: &str) -> Option<Arc<PvList>> {
        Some(Arc::new(
            crate::pvlist::parse_pvlist(text, crate::pva_gateway::policy::PVLIST_SYNTAX).unwrap(),
        ))
    }

    /// The gateway no longer hard-codes the ASG name to
    /// `DEFAULT`. The pvlist routes each channel through its own ASG,
    /// mirroring the per-record `ASG` field behaviour of a C IOC.
    #[tokio::test]
    async fn acl_level_uses_per_pv_asg_from_the_pvlist() {
        let src = make_source();
        // Two PV namespaces — `set:*` lives under WRITE-restricted
        // OPERATOR; `dev:*` lives under READ-only LOCKED. A peer
        // without WRITE on OPERATOR may still PUT to DEFAULT.
        let cfg = parse_acf(
            r#"
UAG(admins) { admin }
ASG(DEFAULT) {
    RULE(1, READ)
    RULE(1, WRITE)
}
ASG(OPERATOR) {
    RULE(1, READ)
    RULE(1, WRITE) { UAG(admins) }
}
ASG(LOCKED) {
    RULE(1, READ)
}
"#,
        )
        .unwrap();
        src.set_acf(Some(cfg)).await;

        src.set_pvlist(pvlist(
            ".*      ALLOW\n\
             set:.*  ALLOW OPERATOR\n\
             dev:.*  ALLOW LOCKED\n",
        ));

        let guest = make_ctx("anyhost", "guest", "anonymous");
        let admin = make_ctx("anyhost", "admin", "anonymous");

        // DEFAULT-routed PV: open to everyone for RW.
        assert_eq!(
            src.acl_level("other:val", &guest).await,
            AccessLevel::ReadWrite
        );

        // OPERATOR-routed PV: guest READ-only, admin RW.
        assert_eq!(
            src.acl_level("set:current", &guest).await,
            AccessLevel::Read
        );
        assert_eq!(
            src.acl_level("set:current", &admin).await,
            AccessLevel::ReadWrite
        );

        // LOCKED-routed PV: everyone READ-only (no WRITE rule).
        assert_eq!(src.acl_level("dev:hwid", &admin).await, AccessLevel::Read);
        assert_eq!(src.acl_level("dev:hwid", &guest).await, AccessLevel::Read);
    }

    /// Sources serving one downstream share one policy: a store through one
    /// is enforced by the other's gate, under one ACL version.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_shared_policy_is_enforced_by_every_sharing_source() {
        let a = make_source();
        let b = make_source().share_policy(&a);
        a.set_acf(Some(
            parse_acf("ASG(DEFAULT) {\n RULE(1, READ)\n}\n").unwrap(),
        ))
        .await;
        let ctx = make_ctx("h", "anyone", "anonymous");
        assert_eq!(b.acl_level("X", &ctx).await, AccessLevel::Read);
        assert_eq!(a.access().acl_version(), b.access().acl_version());
    }

    /// Poll the gate until a PUT to `pv` is `writable`: a check cached
    /// before the input moved only misses once the ACL version moves.
    #[cfg(tokio_backend)]
    async fn write_right_becomes(
        src: &GatewayChannelSource,
        pv: &str,
        ctx: &ChannelContext,
        writable: bool,
    ) {
        tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            while check(src, pv, ctx).await.allows_write() != writable {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .unwrap_or_else(|_| panic!("PUT to {pv} never became writable={writable}"));
    }

    #[cfg(tokio_backend)]
    const ENABLE_GATED_WRITE: &str = "ASG(DEFAULT) {\n INPA(gw:enable)\n RULE(1, READ)\n \
                                      RULE(1, WRITE) { CALC(\"A=1\") }\n}\n";

    /// A source enforcing `acf` with its inputs read through a recording
    /// client.
    #[cfg(tokio_backend)]
    fn source_reading_inputs(
        acf: &str,
    ) -> (
        GatewayChannelSource,
        Arc<crate::acf_inp::recording::Recording>,
    ) {
        let client = crate::acf_inp::recording::Recording::new();
        let src = GatewayChannelSource::enforcing(
            make_cache(),
            Some(Arc::new(parse_acf(acf).unwrap())),
            None,
            Some(client.clone()),
        );
        (src, client)
    }

    #[cfg(tokio_backend)]
    fn reading(value: f64) -> epics_base_rs::server::access_security::InpEvent {
        epics_base_rs::server::access_security::InpEvent::Reading(
            epics_base_rs::server::access_security::InpReading {
                value,
                severity: epics_base_rs::server::record::AlarmSeverity::NoAlarm,
            },
        )
    }

    /// An `INP*` input opens and closes a CALC write rule: each update
    /// moves the gate's ACL version, so the next PUT check (and a live
    /// monitor's per-event re-check) sees the new right.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_inp_update_opens_and_closes_a_calc_write_rule() {
        let (src, client) = source_reading_inputs(ENABLE_GATED_WRITE);
        client.live_until(&["gw:enable"]).await;
        let ctx = make_ctx("h", "alice", "ca");
        assert!(
            !check(&src, "GW:PV", &ctx).await.allows_write(),
            "an input that never posted keeps the CALC false"
        );

        for (value, writable) in [(1.0, true), (0.0, false)] {
            client.sink("gw:enable").post(reading(value));
            write_right_becomes(&src, "GW:PV", &ctx, writable).await;
        }
    }

    /// The same for a rule in p4p's words, whose `CALC` is Python's.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_inp_update_opens_and_closes_a_calc_put_rule() {
        use epics_base_rs::server::access_security::{InpEvent, parse_p4p_acf};
        let (src, client) = source_reading_inputs(ENABLE_GATED_WRITE);
        let acf = "ASG(DEFAULT) { INPA(gw:level) RULE(1, PUT) { CALC(\"0<A<10\") } }";
        let acf = parse_p4p_acf(acf, |_| Default::default()).unwrap();
        let ctx = make_ctx("h", "alice", "ca");
        let puts = async || check(&src, "GW:PV", &ctx).await.allows_put();
        let first_reading = async {
            client.live_until(&["gw:level"]).await;
            client.sink("gw:level").post(InpEvent::Disconnected);
        };
        tokio::join!(src.set_acf(Some(acf)), first_reading);
        assert!(!puts().await, "a level not connected is 0");

        for (level, writable) in [(5.0, true), (50.0, false), (0.5, true)] {
            client.sink("gw:level").post(InpEvent::Pva {
                reading: None,
                number: Some(level),
            });
            tokio::time::timeout(fact_budget::FACT_BUDGET, async {
                while puts().await != writable {
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            })
            .await
            .unwrap_or_else(|_| panic!("a level of {level} never gave {writable}"));
        }
    }

    /// Nothing is found and no channel admitted before the ACF's first
    /// readings, as C serves no client before `gateAsCa` ends: a search is
    /// answered "not found" at once, and a creation waits for them. The
    /// pvlist refuses the name so the answer needs no upstream: only when it
    /// comes is under test.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn admission_waits_for_the_inp_first_readings() {
        let client = crate::acf_inp::recording::Recording::new();
        let src = GatewayChannelSource::enforcing(
            make_cache(),
            Some(Arc::new(parse_acf(ENABLE_GATED_WRITE).unwrap())),
            pvlist(".* DENY\n"),
            Some(client.clone()),
        );
        client.live_until(&["gw:enable"]).await;
        let peer: SocketAddr = "127.0.0.1:5000".parse().unwrap();
        assert!(!claimed(&src, b"GW:PV", peer));
        let mut create =
            std::pin::pin!(src.has_pv_checked(b"GW:PV", make_ctx("", "", "anonymous")));
        tokio::select! {
            biased;
            _ = &mut create => panic!("answered before the input was read"),
            () = std::future::ready(()) => {}
        }
        client.sink("gw:enable").post(reading(1.0));
        assert!(
            !tokio::time::timeout(fact_budget::FACT_BUDGET, create)
                .await
                .expect("answered once the input is read")
        );
    }

    /// A source whose upstream client is pinned at `upstream`, and whose
    /// channel admission would wait out a whole fact budget.
    fn source_pinned_at(upstream: SocketAddr) -> GatewayChannelSource {
        let client = PvaClient::builder()
            .server_addr(upstream)
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        let mut src = GatewayChannelSource::new(cache);
        src.connect_timeout = fact_budget::FACT_BUDGET;
        src
    }

    /// An upstream that types a GET as pvDatabase's PVCopy does: a request
    /// naming fields gets a structure of only those fields, the default
    /// request the whole record, which is also what GET_FIELD gives.
    #[cfg(tokio_backend)]
    async fn pvdatabase_upstream() -> SocketAddr {
        use epics_pva_rs::proto::{
            ByteOrder, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
            encode_string_into,
        };
        use epics_pva_rs::pvdata::ScalarType;
        use epics_pva_rs::pvdata::encode::{decode_type_desc, encode_type_desc};
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        const LE: ByteOrder = ByteOrder::Little;
        fn frame(cmd: Command, payload: Vec<u8>) -> Vec<u8> {
            let mut out = Vec::new();
            PvaHeader::application(true, LE, cmd.code(), payload.len() as u32).write_into(&mut out);
            out.extend_from_slice(&payload);
            out
        }
        fn u32_at(p: &[u8], at: usize) -> u32 {
            u32::from_le_bytes([p[at], p[at + 1], p[at + 2], p[at + 3]])
        }
        fn names_fields(request: &[u8]) -> bool {
            let Ok(FieldDesc::Structure { fields, .. }) =
                decode_type_desc(&mut std::io::Cursor::new(request), LE)
            else {
                return false;
            };
            fields.iter().any(|(name, desc)| {
                name == "field"
                    && matches!(desc, FieldDesc::Structure { fields, .. } if !fields.is_empty())
            })
        }
        let record = FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
                ("count".into(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        };
        let copy = FieldDesc::Structure {
            struct_id: "structure".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        };

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move {
            while let Ok((mut sock, _)) = listener.accept().await {
                let (record, copy) = (record.clone(), copy.clone());
                tokio::spawn(async move {
                    let mut hello = Vec::new();
                    PvaHeader::control(true, LE, ControlCommand::SetByteOrder.code(), 0)
                        .write_into(&mut hello);
                    let mut p = Vec::new();
                    p.put_u32(0x10000, LE);
                    p.put_u16(32_767, LE);
                    encode_size_into(1, LE, &mut p);
                    encode_string_into("anonymous", LE, &mut p);
                    hello.extend_from_slice(&frame(Command::ConnectionValidation, p));
                    if sock.write_all(&hello).await.is_err() {
                        return;
                    }
                    let mut copied = HashMap::new();
                    let (mut buf, mut chunk) = (Vec::new(), [0u8; 4096]);
                    while let Ok(got @ 1..) = sock.read(&mut chunk).await {
                        buf.extend_from_slice(&chunk[..got]);
                        while buf.len() >= 8 && buf.len() >= 8 + u32_at(&buf, 4) as usize {
                            let len = u32_at(&buf, 4) as usize;
                            let (cmd, payload) = (buf[3], buf[8..8 + len].to_vec());
                            buf.drain(..8 + len);
                            let reply = match Command::from_code(cmd) {
                                Some(Command::ConnectionValidation) => {
                                    frame(Command::ConnectionValidated, vec![0xFF])
                                }
                                Some(Command::CreateChannel) => {
                                    let mut p = Vec::new();
                                    p.put_u32(u32_at(&payload, 2), LE);
                                    p.put_u32(1, LE);
                                    Status::ok().write_into(LE, &mut p);
                                    frame(Command::CreateChannel, p)
                                }
                                Some(Command::GetField) => {
                                    let mut p = Vec::new();
                                    p.put_u32(u32_at(&payload, 4), LE);
                                    Status::ok().write_into(LE, &mut p);
                                    encode_type_desc(&record, LE, &mut p);
                                    frame(Command::GetField, p)
                                }
                                Some(Command::Get) => {
                                    let (ioid, subcmd) = (u32_at(&payload, 4), payload[8]);
                                    let mut p = Vec::new();
                                    p.put_u32(ioid, LE);
                                    p.put_u8(subcmd);
                                    Status::ok().write_into(LE, &mut p);
                                    if subcmd & 0x08 != 0 {
                                        let narrowed = names_fields(&payload[9..]);
                                        copied.insert(ioid, narrowed);
                                        let op = if narrowed { &copy } else { &record };
                                        encode_type_desc(op, LE, &mut p);
                                    } else if copied.get(&ioid) == Some(&true) {
                                        p.extend_from_slice(&[0x01, 0x02]);
                                        p.extend_from_slice(&2.5f64.to_le_bytes());
                                    } else {
                                        p.extend_from_slice(&[0x01, 0x06]);
                                        p.extend_from_slice(&2.5f64.to_le_bytes());
                                        p.extend_from_slice(&7i32.to_le_bytes());
                                    }
                                    frame(Command::Get, p)
                                }
                                _ => continue,
                            };
                            if sock.write_all(&reply).await.is_err() {
                                return;
                            }
                        }
                    }
                });
            }
        });
        addr
    }

    /// A downstream GET that selects fields reads a pvDatabase upstream
    /// through the gateway. p4p sends a cached GET upstream with the
    /// default request and its server applies the downstream selection
    /// (`pvxs_gw.cpp` `onGetCached`), so the op keeps the record's type.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_field_get_reads_a_pvdatabase_upstream() {
        let src = source_pinned_at(pvdatabase_upstream().await);
        let server = epics_pva_rs::server_native::PvaServer::start(
            Arc::new(src),
            epics_pva_rs::server_native::PvaServerConfig::isolated(),
        )
        .unwrap();
        let ds = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let request = epics_pva_rs::pv_request::PvRequestExpr::parse("field(value)")
            .unwrap()
            .to_pv_field();
        let (_, value) = ds
            .pvget_pv_field_with_request_value("US:REC", &request)
            .await
            .expect("a field GET through the gateway");
        let PvField::Structure(s) = value else {
            panic!("not a structure: {value:?}");
        };
        assert_eq!(
            s.get_value(),
            Some(&epics_pva_rs::pvdata::ScalarValue::Double(2.5))
        );
    }

    /// An upstream serving one writable NTScalar double, `name`.
    #[cfg(tokio_backend)]
    fn writable_upstream(
        name: &str,
    ) -> (
        epics_pva_rs::server_native::PvaServer,
        epics_pva_rs::server_native::SharedPV,
    ) {
        let (server, [pv]) = writable_upstreams([name]);
        (server, pv)
    }

    /// The type of [`nt_double`]'s value.
    #[cfg(tokio_backend)]
    fn double_desc() -> Arc<FieldDesc> {
        Arc::new(FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![(
                "value".into(),
                FieldDesc::Scalar(epics_pva_rs::pvdata::ScalarType::Double),
            )]
            .into(),
        })
    }

    /// [`writable_upstream`] of each of `names`, each PV 1.0 at first.
    #[cfg(tokio_backend)]
    fn writable_upstreams<const N: usize>(
        names: [&str; N],
    ) -> (
        epics_pva_rs::server_native::PvaServer,
        [epics_pva_rs::server_native::SharedPV; N],
    ) {
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
        let source = SharedSource::new();
        let pvs = names.map(|name| {
            let pv = SharedPV::build_mailbox();
            pv.open(double_desc().as_ref().clone(), nt_double(1.0).0)
                .unwrap();
            source.add(name, pv.clone());
            pv
        });
        let server = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).unwrap();
        (server, pvs)
    }

    /// The accounts of the connections the upstream holds.
    #[cfg(tokio_backend)]
    fn upstream_accounts(us: &epics_pva_rs::server_native::PvaServer) -> Vec<String> {
        us.report()
            .peers
            .into_iter()
            .filter_map(|(_, p)| p.credentials.map(|(account, _)| account.to_string()))
            .collect()
    }

    /// The bytes of operation frames the upstream has received.
    #[cfg(tokio_backend)]
    fn upstream_op_bytes(us: &epics_pva_rs::server_native::PvaServer) -> u64 {
        us.report()
            .peers
            .iter()
            .flat_map(|(_, p)| &p.channels_detail)
            .map(|channel| channel.rx)
            .sum()
    }

    /// A downstream server over `src`, and a client of it for `account`.
    #[cfg(tokio_backend)]
    fn serve_downstream(
        src: GatewayChannelSource,
    ) -> (
        epics_pva_rs::server_native::PvaServer,
        impl Fn(&str) -> PvaClient,
    ) {
        let server = epics_pva_rs::server_native::PvaServer::start(
            Arc::new(src),
            epics_pva_rs::server_native::PvaServerConfig::isolated(),
        )
        .unwrap();
        let addr = server.tcp_addr();
        let client = move |account: &str| {
            PvaClient::builder()
                .server_addr(addr)
                .user(account)
                .timeout(fact_budget::FACT_BUDGET)
                .build()
        };
        (server, client)
    }

    #[cfg(tokio_backend)]
    fn nt_double(v: f64) -> (PvField, epics_pva_rs::proto::BitSet) {
        let mut s = epics_pva_rs::pvdata::PvStructure::new("epics:nt/NTScalar:1.0");
        s.fields.push((
            "value".into(),
            PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(v)),
        ));
        let mut changed = epics_pva_rs::proto::BitSet::new();
        changed.set(1);
        (PvField::Structure(s), changed)
    }

    /// A peer the gateway ACF does not let write opens a PUT op, as p4p
    /// lets it, and its put is refused; nothing reaches the upstream, under
    /// its account at the op's INIT or under any at the put.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_peer_denied_write_opens_nothing_upstream() {
        let (us, _pv) = writable_upstream("US:W");
        let src = source_pinned_at(us.tcp_addr());
        src.set_acf(Some(
            parse_acf(
                "UAG(W) { alice }\nASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE) { UAG(W) }\n}\n",
            )
            .unwrap(),
        ))
        .await;
        let (_ds, client) = serve_downstream(src);
        let bob = client("bob");
        let mut op = bob
            .pvput_open("US:W", None)
            .await
            .expect("bob's PUT op opens");
        let before = upstream_op_bytes(&us);
        let (value, changed) = nt_double(5.0);
        let refused = op
            .put(&value, &changed)
            .await
            .expect_err("bob's put is refused");
        assert!(
            refused
                .to_string()
                .contains("Put permission denied by gateway"),
            "{refused}"
        );
        assert_eq!(
            upstream_op_bytes(&us),
            before,
            "bob's refused put reached the upstream"
        );
        assert!(
            !upstream_accounts(&us).iter().any(|a| a == "bob"),
            "the upstream saw bob: {:?}",
            upstream_accounts(&us)
        );
    }

    /// The identity pool bounds the upstream connections PUT ops hold: with
    /// room for one identity, carol's op closes alice's connection, and
    /// alice's op then puts through a connection reopened for her.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn put_ops_hold_no_more_identities_than_the_pool_allows() {
        let (us, pv) = writable_upstream("US:W");
        let src = source_pinned_at(us.tcp_addr());
        src.set_max_upstream_identities(1);
        let (_ds, client) = serve_downstream(src);
        let (alice, carol) = (client("alice"), client("carol"));
        let mut alice_op = alice.pvput_open("US:W", None).await.expect("alice's op");
        let _carol_op = carol.pvput_open("US:W", None).await.expect("carol's op");

        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while upstream_accounts(&us).iter().any(|a| a == "alice") {
            assert!(
                Instant::now() < deadline,
                "alice's upstream connection outlived her eviction: {:?}",
                upstream_accounts(&us)
            );
            // Alice's downstream circuit stays busy, so only the eviction
            // can end her upstream connection.
            alice.pvget("US:W").await.expect("alice's get");
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        let (value, changed) = nt_double(5.0);
        alice_op
            .put(&value, &changed)
            .await
            .expect("alice's put after her eviction");
        let PvField::Structure(now) = pv.current().unwrap() else {
            panic!("not a structure");
        };
        assert_eq!(
            now.get_value(),
            Some(&epics_pva_rs::pvdata::ScalarValue::Double(5.0))
        );
    }

    /// A put on an op whose client the pool has given up goes through the
    /// user's new one, so closing the old one, which is done after the slot
    /// is gone, does not cut it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_after_its_identitys_eviction_is_not_cut_by_the_close() {
        let (us, pv) = writable_upstream("US:W");
        let (started_tx, mut started) = tokio::sync::mpsc::unbounded_channel::<()>();
        let (release, released) = std::sync::mpsc::channel::<()>();
        let released = Mutex::new(released);
        pv.on_put(move |_pv, _value| {
            let _ = started_tx.send(());
            tokio::task::block_in_place(|| released.lock().recv()).map_err(|e| e.to_string())
        });
        let src = source_pinned_at(us.tcp_addr());
        let ctx = make_ctx("h", "alice", "ca");
        let checked = src.policy.gate.check("US:W", "h", "alice", "ca", "").await;
        let mut op = src
            .open_put(checked.clone(), double_desc(), ctx.clone())
            .await
            .expect("alice's op opens")
            .expect("a session of its own");
        let mut evicted = Vec::new();
        src.identities.pool.lock().evict_idle(1, &mut evicted);
        assert_eq!(evicted.len(), 1);

        let put = tokio::spawn(async move {
            let (value, changed) = nt_double(5.0);
            op.put(checked, changed, &value, ctx).await
        });
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, started.recv())
            .await
            .expect("the put never reached the upstream");
        close_evicted(evicted);
        release.send(()).unwrap();
        put.await
            .unwrap()
            .expect("the put, running when the old client was closed");
        assert!(started.try_recv().is_err(), "the put ran twice");
    }

    /// A writable upstream that waits for a permit of `answers` before it
    /// opens a PUT op of a `LATE` PV, gives the type of `UNTYPED`, opens a
    /// channel of `HELD`, or answers a put to or an RPC of `SLOW`; anything
    /// else it answers at once. `asked` counts the waits, and `made` holds the
    /// PV of each GET, put and RPC as it is made, `puts` each put's account and
    /// value.
    #[cfg(tokio_backend)]
    #[derive(Clone)]
    struct LateOps {
        asked: tokio::sync::watch::Sender<usize>,
        answers: Arc<tokio::sync::Semaphore>,
        made: Arc<Mutex<Vec<String>>>,
        puts: Arc<Mutex<Vec<(String, PvField)>>>,
    }

    #[cfg(tokio_backend)]
    impl LateOps {
        async fn make(&self, pv: &str) {
            self.made.lock().push(pv.to_owned());
            if pv == "SLOW" {
                self.permit().await;
            }
        }

        async fn permit(&self) {
            self.permitted().await.forget();
        }

        async fn permitted(&self) -> tokio::sync::SemaphorePermit<'_> {
            self.asked.send_modify(|n| *n += 1);
            self.answers.acquire().await.unwrap()
        }

        async fn asked_reaches(&self, want: usize) {
            let mut asked = self.asked.subscribe();
            let reached = asked.wait_for(|n| *n >= want);
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, reached)
                .await
                .expect("the upstream is asked")
                .unwrap();
        }
    }

    /// A gateway source to a [`LateOps`] with `permits` answers to give.
    #[cfg(tokio_backend)]
    fn late_ops(
        permits: usize,
    ) -> (
        Arc<LateOps>,
        epics_pva_rs::server_native::PvaServer,
        GatewayChannelSource,
    ) {
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig};
        let upstream = Arc::new(LateOps {
            asked: Default::default(),
            answers: Arc::new(tokio::sync::Semaphore::new(permits)),
            made: Default::default(),
            puts: Default::default(),
        });
        let us = PvaServer::start(upstream.clone(), PvaServerConfig::isolated()).unwrap();
        let src = source_pinned_at(us.tcp_addr());
        (upstream, us, src)
    }

    /// The type of a [`LateOps`] PV.
    #[cfg(tokio_backend)]
    fn late_desc(pv: &str) -> Arc<FieldDesc> {
        match pv {
            "TEXT" => Arc::new(FieldDesc::Scalar(epics_pva_rs::pvdata::ScalarType::String)),
            _ => double_desc(),
        }
    }

    /// The puts of one op on the named PV.
    #[cfg(tokio_backend)]
    struct NotedPuts(String, LateOps);

    #[cfg(tokio_backend)]
    impl PutSink for NotedPuts {
        fn desc(&self) -> Arc<FieldDesc> {
            late_desc(&self.0)
        }
        fn put<'a>(
            &'a mut self,
            _: AccessChecked,
            _: epics_pva_rs::proto::BitSet,
            value: &'a PvField,
            ctx: ChannelContext,
        ) -> Pin<Box<dyn Future<Output = Result<(), OpError>> + Send + 'a>> {
            Box::pin(async move {
                let put = (ctx.creds.account.to_string(), value.clone());
                self.1.puts.lock().push(put);
                self.1.make(&self.0).await;
                Ok(())
            })
        }
        fn get<'a>(
            &'a mut self,
            _: AccessChecked,
            _: ChannelContext,
        ) -> Pin<Box<dyn Future<Output = Result<SourceRead, OpError>> + Send + 'a>> {
            Box::pin(std::future::ready(Ok(SourceRead::from(nt_double(1.0).0))))
        }
    }

    #[cfg(tokio_backend)]
    impl ChannelSource for LateOps {
        fn list_pvs(&self) -> Vec<epics_base_rs::types::RecordName> {
            Vec::new()
        }
        async fn has_pv(&self, pv: &[u8]) -> bool {
            if pv == b"HELD" {
                // A search and a create both ask, and one permit lets them.
                drop(self.permitted().await);
            }
            true
        }
        async fn get_introspection(&self, pv: &[u8]) -> Option<FieldDesc> {
            if pv == b"UNTYPED" {
                self.permit().await;
            }
            Some(late_desc(std::str::from_utf8(pv).unwrap()).as_ref().clone())
        }
        async fn get_value(&self, pv: &[u8]) -> Option<PvField> {
            self.make(std::str::from_utf8(pv).unwrap()).await;
            Some(nt_double(1.0).0)
        }
        async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
            Err(OpError::failed("a PUT here goes through its op"))
        }
        async fn rpc(
            &self,
            pv: &[u8],
            desc: FieldDesc,
            value: PvField,
        ) -> Result<RpcReply, OpError> {
            self.make(std::str::from_utf8(pv).unwrap()).await;
            Ok((desc, value).into())
        }
        async fn is_writable(&self, _: &[u8]) -> bool {
            true
        }
        async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
            None
        }
        async fn open_put(
            &self,
            checked: AccessChecked,
            _: Arc<FieldDesc>,
            _: ChannelContext,
        ) -> Result<Option<Box<dyn PutSink>>, OpError> {
            let pv = checked.pv_name().to_string();
            if pv.starts_with("LATE") {
                self.permit().await;
            }
            Ok(Some(Box::new(NotedPuts(pv, self.clone()))))
        }
    }

    /// A put and a readback that wait for the upstream to open their op again
    /// are refused at once by an ACF that takes their right meanwhile, and
    /// the put is never made; one that leaves it lets them go on.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_call_waiting_for_its_reopened_put_op_ends_once_the_acf_refuses_it() {
        const NOTHING: &str = "ASG(DEFAULT) {\n RULE(1, NONE)\n}\n";
        const READ: &str = "ASG(DEFAULT) {\n RULE(1, READ)\n}\n";
        const WRITE: &str = "ASG(DEFAULT) {\n RULE(1, WRITE)\n}\n";
        let acf = |text: &str| Some(parse_acf(text).unwrap());
        for (is_put, reloaded, refusal) in [
            (true, READ, Some("Put permission denied by gateway")),
            (true, WRITE, None),
            (false, NOTHING, Some("Get permission denied by gateway")),
            (false, READ, None),
        ] {
            let (upstream, _us, src) = late_ops(1);
            src.set_acf(acf(WRITE)).await;
            let ctx = make_ctx("h", "alice", "ca");
            let checked = check(&src, "LATE", &ctx).await;
            let mut op = src
                .open_put(checked.clone(), double_desc(), ctx.clone())
                .await
                .expect("alice's op opens")
                .expect("a session of its own");
            let mut evicted = Vec::new();
            src.identities.pool.lock().evict_idle(1, &mut evicted);
            close_evicted(evicted);

            let call = tokio::spawn(async move {
                if is_put {
                    let (value, changed) = nt_double(5.0);
                    op.put(checked, changed, &value, ctx).await
                } else {
                    op.get(checked, ctx).await.map(drop)
                }
            });
            upstream.asked_reaches(2).await;
            src.set_acf(acf(reloaded)).await;
            if refusal.is_none() {
                upstream.answers.add_permits(1);
            }
            let ended = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET / 2, call)
                .await
                .expect("the call still waits")
                .unwrap();
            match refusal {
                Some(refusal) => {
                    let refused = ended.expect_err("the ACF refuses it");
                    assert_eq!(refused.kind, OpErrorKind::Denied);
                    assert_eq!(refused.message, refusal);
                }
                None => ended.expect("the ACF still lets it"),
            }
            let made = is_put && refusal.is_none();
            assert_eq!(upstream.made.lock().len(), usize::from(made));
        }
    }

    /// A put that waits for the upstream to open its op again is made once on
    /// the upstream name a pvlist moves it to meanwhile, and never on the old
    /// one; it is refused when that name is of another type. The put log names
    /// the upstream it was sent to, and no other.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_waiting_for_its_reopened_op_follows_the_pvlist() {
        for (moved_to, made) in [("NEW", true), ("TEXT", false)] {
            let (upstream, _us, mut src) = late_ops(1);
            let log = tempfile::NamedTempFile::new().unwrap();
            src.putlog = Some(Arc::new(PutLog::new(log.path().to_owned())));
            let trapped = "ASG(DEFAULT) {\n RULE(1, WRITE, TRAPWRITE)\n}\n";
            src.set_acf(Some(parse_acf(trapped).unwrap())).await;
            let list = |to: &str| pvlist(&format!("GW ALIAS {to}\n"));
            src.set_pvlist(list("LATE"));
            let ctx = make_ctx("h", "alice", "ca");
            let checked = check(&src, "GW", &ctx).await;
            let mut op = src
                .open_put(checked.clone(), double_desc(), ctx.clone())
                .await
                .expect("alice's op opens")
                .expect("a session of its own");
            let mut evicted = Vec::new();
            src.identities.pool.lock().evict_idle(1, &mut evicted);
            close_evicted(evicted);

            let call = tokio::spawn(async move {
                let (value, changed) = nt_double(5.0);
                op.put(checked, changed, &value, ctx).await
            });
            upstream.asked_reaches(2).await;
            src.set_pvlist(list(moved_to));
            let ended = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET / 2, call)
                .await
                .expect("the put still waits for the old upstream")
                .unwrap();
            if made {
                ended.expect("the new upstream takes it");
                assert_eq!(*upstream.made.lock(), [moved_to]);
            } else {
                let refused = ended.expect_err("the new upstream is of another type");
                assert!(refused.message.contains("is not this op's"), "{refused:?}");
                assert!(upstream.made.lock().is_empty());
            }
            let logged = std::fs::read_to_string(log.path()).unwrap();
            let targets: Vec<_> = logged
                .lines()
                .map(|line| line.split_once(" GW as ").expect("a GW line").1)
                .collect();
            let sent: &[&str] = if made { &["NEW -> double = 5"] } else { &[] };
            assert_eq!(targets, sent);
        }
    }

    /// The operations a source sends upstream, each once.
    #[cfg(tokio_backend)]
    #[derive(Clone, Copy, Debug, PartialEq)]
    enum Sent {
        Get,
        GetValue,
        BareGet,
        Put,
        BarePut,
        PutOp,
        Rpc,
        BareRpc,
    }

    #[cfg(tokio_backend)]
    impl Sent {
        async fn through(
            self,
            src: &GatewayChannelSource,
            checked: AccessChecked,
            ctx: ChannelContext,
        ) -> Result<(), OpError> {
            let name = checked.pv_name().clone();
            let (value, changed) = nt_double(5.0);
            let desc = value.descriptor();
            match self {
                Self::Get => src.try_read_flat_checked(checked, ctx).await.map(drop),
                Self::GetValue => (src.get_value_checked(checked, ctx).await.map(drop))
                    .ok_or_else(OpError::not_found),
                Self::BareGet => {
                    (src.get_value(name.as_bytes()).await.map(drop)).ok_or_else(OpError::not_found)
                }
                Self::Put => src.put_value_checked(checked, value, ctx).await,
                Self::BarePut => src.put_value(name.as_bytes(), value).await,
                Self::PutOp => {
                    let op = src.open_put(checked.clone(), double_desc(), ctx.clone());
                    match op.await? {
                        Some(mut op) => op.put(checked, changed, &value, ctx).await,
                        None => {
                            let desc = double_desc();
                            src.put_delta_checked(checked, desc, changed, &value, ctx)
                                .await
                        }
                    }
                }
                Self::Rpc => (src.rpc_checked(checked, desc, value, ctx).await).map(drop),
                Self::BareRpc => (src.rpc(name.as_bytes(), desc, value).await).map(drop),
            }
        }

        fn reads(self) -> bool {
            matches!(self, Self::Get | Self::GetValue | Self::BareGet)
        }
    }

    /// A reload while an operation waits, and the upstream PV the operation
    /// is then made on, if on any.
    #[cfg(tokio_backend)]
    #[derive(Clone, Copy, Debug, PartialEq)]
    enum Reloaded {
        Ungranted,
        Granted,
        Unserved,
        Moved,
    }

    #[cfg(tokio_backend)]
    impl Reloaded {
        const ALL: [Self; 4] = [Self::Ungranted, Self::Granted, Self::Unserved, Self::Moved];

        /// `src` serving `GW` as `upstream`, every put logged in `log`.
        async fn before(src: &mut GatewayChannelSource, upstream: &str, log: &std::path::Path) {
            src.putlog = Some(Arc::new(PutLog::new(log.to_owned())));
            src.set_acf(Some(parse_acf(Self::WRITE).unwrap())).await;
            src.set_pvlist(pvlist(&format!("GW ALIAS {upstream}\n")));
        }

        const WRITE: &str = "ASG(DEFAULT) {\n RULE(1, WRITE, TRAPWRITE)\n}\n";

        async fn reload(self, src: &GatewayChannelSource) {
            let acf = |text| src.set_acf(Some(parse_acf(text).unwrap()));
            match self {
                Self::Ungranted => acf("ASG(DEFAULT) {\n RULE(1, NONE)\n}\n").await,
                Self::Granted => acf(Self::WRITE).await,
                Self::Unserved => src.set_pvlist(pvlist("GW DENY\n")),
                Self::Moved => src.set_pvlist(pvlist("GW ALIAS NEW\n")),
            }
        }

        fn target(self, upstream: &'static str) -> Option<&'static str> {
            match self {
                Self::Ungranted | Self::Unserved => None,
                Self::Granted => Some(upstream),
                Self::Moved => Some("NEW"),
            }
        }
    }

    /// The upstream PVs the put log names.
    #[cfg(tokio_backend)]
    fn logged_targets(log: &std::path::Path) -> Vec<String> {
        let logged = std::fs::read_to_string(log).unwrap();
        logged
            .lines()
            .map(|line| {
                let target = line.split_once(" GW as ").expect("a GW line").1;
                target.split(' ').next().unwrap().to_owned()
            })
            .collect()
    }

    /// An operation that waits for its upstream channel is made by the policy
    /// in force once the channel is there: on the name the pvlist gives then,
    /// or on none, refused while it still waits, once the ACF or the pvlist
    /// refuses it. The put log names the upstream that got the put.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn an_operation_waiting_for_its_upstream_goes_by_the_policy_in_force() {
        use Sent::*;
        for op in [Get, GetValue, BareGet, Put, BarePut, PutOp, Rpc, BareRpc] {
            for reloaded in Reloaded::ALL {
                if op == BareGet && reloaded == Reloaded::Ungranted {
                    continue; // no ACF applies to it
                }
                let (upstream, _us, mut src) = late_ops(0);
                let log = tempfile::NamedTempFile::new().unwrap();
                Reloaded::before(&mut src, "HELD", log.path()).await;
                let ctx = make_ctx("h", "alice", "ca");
                let checked = check(&src, "GW", &ctx).await;
                let src = Arc::new(src);
                let call = tokio::spawn({
                    let src = src.clone();
                    async move { op.through(&src, checked, ctx).await }
                });
                upstream.asked_reaches(1).await;
                reloaded.reload(&src).await;
                let target = reloaded.target("HELD");
                if target == Some("HELD") {
                    upstream.answers.add_permits(1);
                }
                let ended = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, call)
                    .await
                    .expect("the call still waits")
                    .unwrap();
                match target {
                    Some(_) => ended.unwrap_or_else(|e| panic!("{op:?}, {reloaded:?}: {e:?}")),
                    None => {
                        let refused = ended.expect_err("the policy refuses it");
                        let as_told = match op.reads() {
                            true => refused.message == OpError::not_found().message,
                            false => refused.kind == OpErrorKind::Denied,
                        };
                        assert!(as_told, "{op:?}, {reloaded:?}: {refused:?}");
                    }
                }
                let made = target.into_iter().collect::<Vec<_>>();
                assert_eq!(*upstream.made.lock(), made, "{op:?}, {reloaded:?}");
                let logged = match op {
                    Put | PutOp => made,
                    _ => Vec::new(),
                };
                assert_eq!(logged_targets(log.path()), logged, "{op:?}, {reloaded:?}");
            }
        }
    }

    /// A put or RPC the upstream runs is not taken back by a reload: its
    /// client gets the upstream's answer, and it runs once.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_sent_put_or_rpc_outlives_a_reload() {
        use Sent::*;
        for op in [Put, BarePut, PutOp, Rpc, BareRpc] {
            for reloaded in Reloaded::ALL {
                let (upstream, _us, mut src) = late_ops(0);
                let log = tempfile::NamedTempFile::new().unwrap();
                Reloaded::before(&mut src, "SLOW", log.path()).await;
                let ctx = make_ctx("h", "alice", "ca");
                let checked = check(&src, "GW", &ctx).await;
                let src = Arc::new(src);
                let call = tokio::spawn({
                    let src = src.clone();
                    async move { op.through(&src, checked, ctx).await }
                });
                upstream.asked_reaches(1).await;
                reloaded.reload(&src).await;
                upstream.answers.add_permits(1);
                epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, call)
                    .await
                    .expect("the call still waits")
                    .unwrap()
                    .unwrap_or_else(|e| panic!("{op:?}, {reloaded:?}: {e:?}"));
                assert_eq!(*upstream.made.lock(), ["SLOW"], "{op:?}, {reloaded:?}");
            }
        }
    }

    /// A one-shot put the upstream runs is not reported timed out, however
    /// short the limit on a channel's creation: it is made all the same.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_one_shot_put_waits_for_its_answer_past_the_connect_timeout() {
        for op in [Sent::Put, Sent::BarePut] {
            let (upstream, _us, mut src) = late_ops(0);
            src.connect_timeout = Duration::ZERO;
            let ctx = make_ctx("h", "alice", "ca");
            let checked = check(&src, "SLOW", &ctx).await;
            let call = tokio::spawn(async move { op.through(&src, checked, ctx).await });
            upstream.asked_reaches(1).await;
            upstream.answers.add_permits(1);
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, call)
                .await
                .expect("the put still waits")
                .unwrap()
                .unwrap_or_else(|e| panic!("{op:?}: {e:?}"));
            assert_eq!(*upstream.made.lock(), ["SLOW"], "{op:?}");
        }
    }

    /// An RPC whose upstream is lost while it runs there is sent again only
    /// while the policy lets it go.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_lost_rpc_the_acf_refuses_by_then_is_not_sent_again() {
        let (upstream, us, mut src) = late_ops(0);
        let log = tempfile::NamedTempFile::new().unwrap();
        Reloaded::before(&mut src, "SLOW", log.path()).await;
        let ctx = make_ctx("h", "alice", "ca");
        let checked = check(&src, "GW", &ctx).await;
        let src = Arc::new(src);
        let call = tokio::spawn({
            let src = src.clone();
            async move { Sent::Rpc.through(&src, checked, ctx).await }
        });
        upstream.asked_reaches(1).await;
        Reloaded::Ungranted.reload(&src).await;
        drop(us);
        let ended = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, call)
            .await
            .expect("the RPC still waits")
            .unwrap();
        let refused = ended.expect_err("the ACF refuses it");
        assert_eq!(refused.kind, OpErrorKind::Denied, "{refused:?}");
    }

    /// A put that waits for the answer an earlier, given-up put on its op
    /// left there goes by the policy in force once its turn comes.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_behind_a_dropped_one_goes_by_the_policy_in_force() {
        for reloaded in Reloaded::ALL {
            let (upstream, _us, mut src) = late_ops(0);
            let log = tempfile::NamedTempFile::new().unwrap();
            Reloaded::before(&mut src, "SLOW", log.path()).await;
            let ctx = make_ctx("h", "alice", "ca");
            let checked = check(&src, "GW", &ctx).await;
            let mut op = src
                .open_put(checked.clone(), double_desc(), ctx.clone())
                .await
                .expect("alice's op opens")
                .expect("a session of its own");
            let (value, changed) = nt_double(5.0);
            let mut dropped = op.put(checked.clone(), changed.clone(), &value, ctx.clone());
            tokio::select! {
                _ = &mut dropped => panic!("the upstream answered"),
                () = upstream.asked_reaches(1) => {}
            }
            drop(dropped);

            let mut put = op.put(checked, changed, &value, ctx);
            let first = std::future::poll_fn(|cx| Poll::Ready(put.as_mut().poll(cx))).await;
            assert!(first.is_pending(), "the earlier put is not answered yet");
            reloaded.reload(&src).await;
            let target = reloaded.target("SLOW");
            if target == Some("SLOW") {
                upstream.answers.add_permits(2);
            }
            let ended = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET / 2, put)
                .await
                .expect("the put still waits");
            match target {
                Some(_) => ended.unwrap_or_else(|e| panic!("{reloaded:?}: {e:?}")),
                None => {
                    let refused = ended.expect_err("the policy refuses it");
                    assert_eq!(refused.kind, OpErrorKind::Denied, "{refused:?}");
                }
            }
            let made: Vec<_> = Some("SLOW").into_iter().chain(target).collect();
            assert_eq!(*upstream.made.lock(), made, "{reloaded:?}");
        }
    }

    /// A put its client gives up as soon as it is sent is in the put log.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_sent_put_its_client_drops_is_in_the_put_log() {
        let (_upstream, _us, mut src) = late_ops(0);
        let log = tempfile::NamedTempFile::new().unwrap();
        src.putlog = Some(Arc::new(PutLog::new(log.path().to_owned())));
        let trapped = "ASG(DEFAULT) {\n RULE(1, WRITE, TRAPWRITE)\n}\n";
        src.set_acf(Some(parse_acf(trapped).unwrap())).await;
        let ctx = make_ctx("h", "alice", "ca");
        let checked = check(&src, "NEW", &ctx).await;
        let mut op = src
            .open_put(checked.clone(), double_desc(), ctx.clone())
            .await
            .expect("alice's op opens")
            .expect("a session of its own");
        let (value, changed) = nt_double(5.0);
        let mut put = op.put(checked, changed, &value, ctx);
        let first = std::future::poll_fn(|cx| Poll::Ready(put.as_mut().poll(cx))).await;
        assert!(first.is_pending(), "the upstream's answer takes a turn");
        drop(put);
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !std::fs::read_to_string(log.path())
            .unwrap()
            .ends_with("NEW as NEW -> double = 5\n")
        {
            assert!(Instant::now() < deadline, "the put is not in the log");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    /// A put keeps its identity's place in a full pool however often a pvlist
    /// moves it while it waits.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_a_pvlist_moves_keeps_its_place_in_the_identity_pool() {
        const MOVES: usize = 200;
        let (upstream, _us, src) = late_ops(1);
        src.set_max_upstream_identities(1);
        src.set_pvlist(pvlist("GW ALIAS LATE\n"));
        let ctx = make_ctx("h", "alice", "ca");
        let checked = check(&src, "GW", &ctx).await;
        let mut op = src
            .open_put(checked.clone(), double_desc(), ctx.clone())
            .await
            .expect("alice's op opens")
            .expect("a session of its own");
        let mut evicted = Vec::new();
        src.identities.pool.lock().evict_idle(1, &mut evicted);
        close_evicted(evicted);
        let put = tokio::spawn(async move {
            let (value, changed) = nt_double(5.0);
            op.put(checked, changed, &value, ctx).await
        });
        upstream.asked_reaches(2).await;

        let moved = std::sync::atomic::AtomicBool::new(false);
        let carol = make_ctx("h", "carol", "ca");
        let runtime = tokio::runtime::Handle::current();
        let taken = tokio::task::block_in_place(|| {
            std::thread::scope(|threads| {
                let taking = threads.spawn(|| {
                    let _in = runtime.enter();
                    while !moved.load(std::sync::atomic::Ordering::Relaxed) {
                        if let Ok(lease) = src.identities.client_for(&carol) {
                            return Some(lease);
                        }
                    }
                    None
                });
                for n in 1..=MOVES {
                    src.set_pvlist(pvlist(&format!("GW ALIAS LATE{n}\n")));
                    runtime.block_on(upstream.asked_reaches(2 + n));
                }
                moved.store(true, std::sync::atomic::Ordering::Relaxed);
                taking.join().unwrap()
            })
        });
        assert!(taken.is_none(), "carol got alice's place");
        src.set_pvlist(pvlist("GW ALIAS NEW\n"));
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, put)
            .await
            .expect("the put is made")
            .unwrap()
            .expect("the new upstream takes it");
        assert_eq!(*upstream.made.lock(), ["NEW"]);
    }

    /// A type awaited from the upstream a pvlist moves the name off is the
    /// new upstream's, though the old one answers first after the move.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn an_awaited_type_is_that_of_the_upstream_the_pvlist_moves_it_to() {
        let (upstream, _us, src) = late_ops(0);
        let src = Arc::new(src);
        let list = |to: &str| pvlist(&format!("GW ALIAS {to}\n"));
        src.set_pvlist(list("UNTYPED"));
        let ctx = make_ctx("h", "alice", "ca");
        let waiting = tokio::spawn({
            let src = src.clone();
            async move { src.await_introspection(b"GW", ctx).await }
        });
        upstream.asked_reaches(1).await;
        src.set_pvlist(list("TEXT"));
        upstream.answers.add_permits(1);
        let desc = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET / 2, waiting)
            .await
            .expect("the type is still awaited")
            .unwrap();
        assert_eq!(desc, Some(late_desc("TEXT").as_ref().clone()));
    }

    /// Makes `pv` answer its first RPC only once the returned sender is used
    /// or dropped, and every other at once. The receiver hears of the first.
    #[cfg(tokio_backend)]
    fn hold_first_rpc(
        pv: &epics_pva_rs::server_native::SharedPV,
    ) -> (
        tokio::sync::oneshot::Receiver<()>,
        tokio::sync::oneshot::Sender<()>,
    ) {
        let (started_tx, started) = tokio::sync::oneshot::channel::<()>();
        let (release, released) = tokio::sync::oneshot::channel::<()>();
        let held = Arc::new(Mutex::new(Some((started_tx, released))));
        pv.on_rpc_async(move |_pv, desc, value| {
            let held = held.lock().take();
            async move {
                if let Some((started, released)) = held {
                    let _ = started.send(());
                    let _ = released.await;
                }
                Ok((desc, value))
            }
        });
        (started, release)
    }

    /// With room for one named identity and alice's RPC waiting on the
    /// upstream, the pool is full of requests in flight: carol's RPC is
    /// refused rather than alice's client closed under it, and an anonymous
    /// peer still puts and calls. Alice's RPC completes.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_pool_full_of_requests_in_flight_refuses_a_new_user_and_serves_anonymous() {
        let (us, pv) = writable_upstream("US:W");
        let (started, release) = hold_first_rpc(&pv);
        let src = source_pinned_at(us.tcp_addr());
        src.set_max_upstream_identities(1);
        let (_ds, client) = serve_downstream(src);
        let (alice, carol) = (client("alice"), client("carol"));
        let anonymous = client("nobody").with_anonymous_identity(AssertedIdentity {
            downstream_method: "anonymous".into(),
            downstream_authority: String::new(),
        });
        let (value, changed) = nt_double(5.0);
        let desc = value.descriptor();
        let alices = {
            let (desc, value) = (desc.clone(), value.clone());
            tokio::spawn(async move { alice.pvrpc("US:W", &desc, &value).await })
        };
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, started)
            .await
            .expect("alice's RPC never reached the upstream")
            .unwrap();
        let carols = carol.pvrpc("US:W", &desc, &value).await;
        let called = anonymous.pvrpc("US:W", &desc, &value).await;
        let put = match anonymous.pvput_open("US:W", None).await {
            Ok(mut op) => op.put(&value, &changed).await.map_err(PvaError::from),
            Err(e) => Err(e),
        };
        let accounts = upstream_accounts(&us);
        let _ = release.send(());
        alices
            .await
            .unwrap()
            .expect("alice's RPC, in flight when carol's came, completes");
        let refused = carols.expect_err("carol's RPC is refused while every identity is busy");
        assert!(refused.to_string().contains("in flight"), "{refused}");
        called.expect("an anonymous RPC while every named identity is busy");
        put.expect("an anonymous put while every named identity is busy");
        assert!(accounts.iter().any(|a| a == "anonymous"), "{accounts:?}");
        let PvField::Structure(now) = pv.current().unwrap() else {
            panic!("not a structure");
        };
        assert_eq!(
            now.get_value(),
            Some(&epics_pva_rs::pvdata::ScalarValue::Double(5.0))
        );
    }

    /// Whether searches of `name` from `peer`, made again as a client makes
    /// them, find it within the fact budget.
    #[cfg(tokio_backend)]
    async fn found_by_searching(src: &GatewayChannelSource, name: &[u8], peer: SocketAddr) -> bool {
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while !claimed(src, name, peer) {
                tokio::task::yield_now().await;
            }
        })
        .await
        .is_ok()
    }

    /// The server's SEARCH answer for `name` from `requester`, the work it
    /// leaves run on this test's reactor.
    fn claimed(src: &GatewayChannelSource, name: &[u8], requester: SocketAddr) -> bool {
        let reactor = crate::test_reactor();
        src.claims(name, &SearchContext::new(requester, &reactor))
    }

    /// [`claimed`] from one requester.
    #[cfg(tokio_backend)]
    fn answer_at_once(src: &GatewayChannelSource, name: &[u8]) -> bool {
        claimed(src, name, "127.0.0.1:5000".parse().unwrap())
    }

    /// An upstream that accepts the TCP connection and never validates it:
    /// the search for a name not yet held is answered "not found" at once and
    /// leaves the upstream channel held, and so is each search after it
    /// while the channel stays unconnected.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_search_for_an_unheld_name_holds_it_without_waiting() {
        let silent = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let src = source_pinned_at(silent.local_addr().unwrap());
        assert!(!answer_at_once(&src, b"US:SILENT"));
        assert_eq!(src.cache.entry_count().await, 1, "the search's hold opened");
        assert!(!answer_at_once(&src, b"US:SILENT"));
        assert_eq!(src.cache.entry_count().await, 1, "the channel is held once");
    }

    /// A channel admission waits for the held upstream channel only until
    /// `connect_timeout` after it was last seen down: asked again within the
    /// same outage, as a composite asks each source in turn, it answers at
    /// once.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_admission_waits_once_per_upstream_outage() {
        let silent = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let mut src = source_pinned_at(silent.local_addr().unwrap());
        src.connect_timeout = Duration::from_millis(200);
        assert!(!src.has_pv(b"US:SILENT").await);
        let again = std::pin::pin!(src.has_pv(b"US:SILENT"));
        tokio::select! {
            biased;
            found = again => assert!(!found),
            () = std::future::ready(()) => panic!("the admission waited out a window that had passed"),
        }
    }

    /// A search finds a name once its held upstream channel connects, and
    /// after that at once — also after the client's idle reaper has swept
    /// twice, since the cache, not a pending search, keeps the channel.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_held_channel_answers_a_search_without_waiting() {
        use epics_pva_rs::pvdata::{PvStructure, ScalarType, ScalarValue};
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};

        let pv = SharedPV::new();
        let mut value = PvStructure::new("epics:nt/NTScalar:1.0");
        value
            .fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(value),
        )
        .unwrap();
        let upstream = SharedSource::new();
        upstream.add("US:HELD", pv);
        let server = PvaServer::start(Arc::new(upstream), PvaServerConfig::isolated()).unwrap();
        let src = source_pinned_at(server.tcp_addr());

        assert!(
            found_by_searching(&src, b"US:HELD", "127.0.0.1:5000".parse().unwrap()).await,
            "the held channel connects"
        );
        for _ in 0..2 {
            src.cache.client().cache_clear("").await;
        }
        assert!(answer_at_once(&src, b"US:HELD"));
    }

    /// A search for a name whose upstream is not listening yet holds the
    /// channel, and the hold keeps trying: once a server starts on the
    /// pinned port, the search finds the name.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_search_hold_connects_once_its_upstream_starts_listening() {
        use epics_pva_rs::pvdata::{PvStructure, ScalarType, ScalarValue};
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};

        let held = named_port::HeldPort::tcp();
        let addr = SocketAddr::from(([127, 0, 0, 1], held.port));
        let src = source_pinned_at(addr);
        let peer: SocketAddr = "127.0.0.1:5000".parse().unwrap();
        assert!(
            !answer_at_once(&src, b"US:LATE"),
            "found before its upstream listened"
        );

        let pv = SharedPV::new();
        let mut value = PvStructure::new("epics:nt/NTScalar:1.0");
        value
            .fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(value),
        )
        .unwrap();
        let upstream = SharedSource::new();
        upstream.add("US:LATE", pv);
        let config = PvaServerConfig {
            tcp_port: addr.port(),
            ..PvaServerConfig::isolated()
        };
        let server = PvaServer::start(Arc::new(upstream), config).unwrap();
        assert_eq!(
            server.report().tcp_port,
            held.port,
            "the upstream lost the held number"
        );

        assert!(
            found_by_searching(&src, b"US:LATE", peer).await,
            "the held channel connects once its upstream listens"
        );
    }

    /// A new ACF reaches the gate only with its inputs' first readings, so
    /// reloading the same rules never drops a CALC grant in between:
    /// `gateAs::reInitialize` runs `gateAsCa` before any client sees the
    /// new groups.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_new_acf_keeps_the_old_grant_until_its_inp_first_readings() {
        let (src, client) = source_reading_inputs(ENABLE_GATED_WRITE);
        client.live_until(&["gw:enable"]).await;
        client.sink("gw:enable").post(reading(1.0));
        let ctx = make_ctx("h", "alice", "ca");
        write_right_becomes(&src, "GW:PV", &ctx, true).await;

        let reload = src.set_acf(Some(parse_acf(ENABLE_GATED_WRITE).unwrap()));
        let between = async {
            tokio::time::timeout(fact_budget::FACT_BUDGET, async {
                while client.watched().len() < 2 {
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            })
            .await
            .expect("the new load subscribes its input");
            assert!(
                check(&src, "GW:PV", &ctx).await.allows_write(),
                "the new load reached the gate before its input was read"
            );
            client.sink("gw:enable").post(reading(1.0));
        };
        tokio::join!(reload, between);
        assert!(check(&src, "GW:PV", &ctx).await.allows_write());
    }

    /// The newest pvlist stands whatever became of the ACF it came with: a
    /// store still waiting for its inputs does not put its own back over a
    /// later one, and a superseded store's is not lost with its ACF.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn the_newest_pvlist_stands_over_a_store_still_waiting() {
        const GATED: &str = "ASG(DEFAULT) {\n INPA(gw:enable)\n RULE(1, READ)\n}\n";
        const OPEN: &str = "ASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE)\n}\n";
        let acf = |text| Some(Arc::new(parse_acf(text).unwrap()));
        let to = |ioc| pvlist(&format!(".* ALLOW\nGW:N ALIAS {ioc}\n"));
        for (what, later_acf, later_pvlist, upstream, writable) in [
            ("a pvlist alone", None, to("US:NEW"), "US:NEW", false),
            ("an ACF alone", acf(OPEN), None, "US:OLD", true),
            ("both", acf(OPEN), to("US:NEW"), "US:NEW", true),
        ] {
            let (src, client) = source_reading_inputs(ENABLE_GATED_WRITE);
            client.live_until(&["gw:enable"]).await;
            client.sink("gw:enable").post(reading(1.0));
            src.policy.publisher.served().await;

            let policy = src.server_policy();
            let older = policy.store(acf(GATED), to("US:OLD"));
            if later_acf.is_some() {
                policy.store(later_acf, later_pvlist).await;
            } else {
                policy.set_pvlist(later_pvlist);
                tokio::time::timeout(fact_budget::FACT_BUDGET, async {
                    while client.watched().len() < 2 {
                        tokio::time::sleep(Duration::from_millis(5)).await;
                    }
                })
                .await
                .expect("the older ACF's input is subscribed");
                client.sink("gw:enable").post(reading(1.0));
            }
            older.await;
            let peer = Some(SocketAddr::from(([127, 0, 0, 1], 0)));
            assert_eq!(
                src.upstream_name(b"GW:N", peer),
                Some(upstream.into()),
                "{what}: the pvlist in force"
            );
            let ctx = make_ctx("h", "alice", "ca");
            assert_eq!(
                check(&src, "GW:N", &ctx).await.allows_write(),
                writable,
                "{what}: the ACF in force"
            );
        }
    }

    /// An ACF goes into force with its own pvlist, not with one whose ACF
    /// is still to come: a later store may be handing over just then.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_acf_goes_into_force_without_a_later_stores_pvlist() {
        const GATED: &str = "ASG(DEFAULT) {\n INPA(gw:enable)\n RULE(1, READ)\n}\n";
        let to = |ioc| pvlist(&format!(".* ALLOW\nGW:N ALIAS {ioc}\n"));
        let (src, client) = source_reading_inputs(ENABLE_GATED_WRITE);
        client.live_until(&["gw:enable"]).await;
        client.sink("gw:enable").post(reading(1.0));
        src.policy.publisher.served().await;
        let ctx = make_ctx("h", "alice", "ca");
        let in_force = async || {
            let peer = Some(SocketAddr::from(([127, 0, 0, 1], 0)));
            let upstream = src.upstream_name(b"GW:N", peer);
            let writable = check(&src, "GW:N", &ctx).await.allows_write();
            (upstream.expect("a listed name"), writable)
        };

        let first = src
            .server_policy()
            .store(Some(Arc::new(parse_acf(GATED).unwrap())), to("US:FIRST"));
        let second = *src.policy.stores.lock() + 1;
        let theirs = to("US:SECOND").expect("a pvlist");
        src.policy.waiting_pvlists.lock().push((second, theirs));
        tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            while client.watched().len() < 2 {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the first store's input is subscribed");
        client.sink("gw:enable").post(reading(1.0));
        first.await;
        assert_eq!(in_force().await, ("US:FIRST".into(), false));

        let open = "ASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE)\n}\n";
        src.set_acf(Some(parse_acf(open).unwrap())).await;
        assert_eq!(in_force().await, ("US:SECOND".into(), true));
    }

    /// A reload whose client left while it waited for its inputs is still
    /// enforced: its ACF is the one the `INP*` watcher serves.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_store_whose_caller_left_is_still_enforced() {
        let (src, client) = source_reading_inputs(ENABLE_GATED_WRITE);
        client.live_until(&["gw:enable"]).await;
        client.sink("gw:enable").post(reading(0.0));
        let ctx = make_ctx("h", "alice", "ca");
        write_right_becomes(&src, "GW:PV", &ctx, false).await;

        let mut reload = Box::pin(src.set_acf(Some(
            parse_acf(ENABLE_GATED_WRITE.replace("gw:enable", "gw:other")).unwrap(),
        )));
        tokio::select! {
            biased;
            () = &mut reload => panic!("the reload did not wait for its input"),
            () = client.live_until(&["gw:other"]) => {}
        }
        drop(reload);
        client.sink("gw:other").post(reading(1.0));
        write_right_becomes(&src, "GW:PV", &ctx, true).await;
    }

    /// An ACF and its pvlist, which puts every PV in `group`: `rule` is all
    /// the ACF grants there, but anybody may write in `writable`.
    #[cfg(tokio_backend)]
    fn half_of_a_reload(
        group: &str,
        rule: &str,
        writable: &str,
    ) -> (Option<Arc<AccessSecurityConfig>>, Option<Arc<PvList>>) {
        let acf = format!(
            "ASG(DEFAULT)\nASG({group}) {{\n{rule}\n}}\n\
             ASG({writable}) {{\n RULE(1, READ)\n RULE(1, WRITE)\n}}\n"
        );
        (
            Some(Arc::new(parse_acf(&acf).unwrap())),
            pvlist(&format!(".* ALLOW {group}\n")),
        )
    }

    /// A check made while reloads of an ACF and its pvlist go into force is
    /// one of the two pairs, never the ACF of one with the pvlist of the
    /// other, which would let anybody write.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_check_racing_a_reload_never_sees_one_half_new() {
        const RELOADS: usize = 5_000;
        let pairs = [
            half_of_a_reload("READS", " RULE(1, READ)", "NOTHING"),
            half_of_a_reload("NOTHING", " RULE(1, NONE)", "READS"),
        ];
        let src = make_source();
        let policy = src.server_policy();
        let (acf, list) = pairs[0].clone();
        policy.store(acf, list).await;
        let reloading = src.server_policy();
        let reloads = tokio::spawn(async move {
            for (acf, list) in pairs.iter().cycle().skip(1).take(RELOADS) {
                reloading.store(acf.clone(), list.clone()).await;
            }
        });

        let ctx = make_ctx("h", "alice", "ca");
        let host = PolicyHost::from_peer(ctx.peer);
        while !reloads.is_finished() {
            assert!(!check(&src, "GW:N", &ctx).await.allows_write());
            let tested = policy
                .access_test(b"GW:N", &host, b"alice", &[], "ca", "")
                .await
                .expect("a listed name");
            let level = match tested.asg.as_str() {
                "READS" => AccessLevel::Read,
                _ => AccessLevel::NoAccess,
            };
            assert_eq!(tested.checked.level(), level, "in {}", tested.asg);
        }
        reloads.await.unwrap();
    }

    /// A put or readback on an op already open upstream goes by the policy in
    /// force, not by the one its check was made under.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_open_ops_put_checked_before_a_reload_goes_by_the_new_policy() {
        let to = |ioc| pvlist(&format!(".* ALLOW\nGW:N ALIAS {ioc}\n"));
        let (us, [old, new]) = writable_upstreams(["US:OLD", "US:NEW"]);
        let src = source_pinned_at(us.tcp_addr());
        let acf = "ASG(DEFAULT) {\n RULE(1, WRITE)\n}\nASG(SHUT) {\n RULE(1, NONE)\n}\n";
        src.set_acf(Some(parse_acf(acf).unwrap())).await;
        let ctx = make_ctx("127.0.0.1", "alice", "ca");
        let value_of = |field: Option<PvField>| match field {
            Some(PvField::Structure(s)) => s.get_field("value").cloned(),
            other => other,
        };
        let double = |v| {
            Some(PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(
                v,
            )))
        };

        for (is_put, reloaded) in [
            (true, "US:OLD SHUT 1"),
            (false, "US:OLD SHUT 1"),
            (true, "US:NEW"),
            (false, "US:NEW"),
        ] {
            let what = format!("put {is_put}, {reloaded}");
            old.put(nt_double(1.0).0).unwrap();
            new.put(nt_double(2.0).0).unwrap();
            src.set_pvlist(to("US:OLD"));
            let checked = check(&src, "GW:N", &ctx).await;
            let opened = src
                .open_put(checked.clone(), double_desc(), ctx.clone())
                .await;
            let mut sink = opened.expect("a PUT op").expect("a sink");
            src.set_pvlist(to(reloaded));
            let given = if is_put {
                let (value, changed) = nt_double(3.0);
                let put = sink.put(checked, changed, &value, ctx.clone()).await;
                put.map(|()| None)
            } else {
                let got = sink.get(checked, ctx.clone()).await;
                got.map(|read| value_of(Some(read.value)))
            };
            let moved = reloaded == "US:NEW";
            match given {
                Ok(got) => {
                    assert!(moved, "{what}: went to the upstream of the old list");
                    assert_eq!(got, if is_put { None } else { double(2.0) }, "{what}");
                }
                Err(refused) => {
                    assert!(!moved, "{what}: {refused:?}");
                    assert_eq!(refused.kind, OpErrorKind::Denied, "{what}");
                }
            }
            let written = if is_put && moved { 3.0 } else { 2.0 };
            assert_eq!(value_of(old.current()), double(1.0), "{what}: old");
            assert_eq!(value_of(new.current()), double(written), "{what}: new");
        }
    }

    /// An operation checked before a reload goes by the policy the reload put
    /// in force: to the upstream PV of the new pvlist when the new ACF grants
    /// that one, and nowhere when it does not. A monitor is left to the
    /// channel's close.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_op_checked_before_a_reload_goes_by_the_new_policy() {
        let double = |v| PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(v));
        let value_of = |field: PvField| match field {
            PvField::Structure(s) => s.get_field("value").cloned(),
            other => Some(other),
        };
        let to = |ioc| pvlist(&format!(".* ALLOW\nGW:N ALIAS {ioc}\n"));
        let (us, [old, new]) = writable_upstreams(["US:OLD", "US:NEW"]);
        new.put(nt_double(2.0).0).unwrap();
        let src = source_pinned_at(us.tcp_addr());
        let acf = "ASG(DEFAULT) {\n RULE(1, WRITE)\n}\nASG(SHUT) {\n RULE(1, NONE)\n}\n";
        src.set_acf(Some(parse_acf(acf).unwrap())).await;
        let ctx = make_ctx("127.0.0.1", "alice", "ca");
        let checked_then_reloaded = async |new| {
            src.set_pvlist(to("US:OLD"));
            let checked = check(&src, "GW:N", &ctx).await;
            src.set_pvlist(to(new));
            checked
        };

        let read = src
            .read_checked(checked_then_reloaded("US:NEW").await, ctx.clone())
            .await
            .expect("a GET");
        assert_eq!(value_of(read.value), Some(double(2.0)), "GET");

        let checked = checked_then_reloaded("US:NEW").await;
        src.put_value_checked(checked, nt_double(3.0).0, ctx.clone())
            .await
            .expect("a PUT");
        assert_eq!(value_of(new.current().unwrap()), Some(double(3.0)), "PUT");

        let checked = checked_then_reloaded("US:NEW").await;
        let opened = src.open_put(checked, double_desc(), ctx.clone()).await;
        let mut sink = opened.expect("a PUT op").expect("a sink");
        let read = sink
            .get(checked_then_reloaded("US:NEW").await, ctx.clone())
            .await
            .expect("a PUT op's GET");
        assert_eq!(value_of(read.value), Some(double(3.0)), "GET of a PUT op");
        let (value, changed) = nt_double(4.0);
        let checked = checked_then_reloaded("US:NEW").await;
        sink.put(checked, changed.clone(), &value, ctx.clone())
            .await
            .expect("a PUT op's PUT");
        assert_eq!(
            value_of(new.current().unwrap()),
            Some(double(4.0)),
            "PUT op"
        );

        const SHUT: &str = "US:NEW SHUT 1";
        let read = src.read_checked(checked_then_reloaded(SHUT).await, ctx.clone());
        assert!(read.await.is_none(), "GET");
        let (put, _) = nt_double(5.0);
        let checked = checked_then_reloaded(SHUT).await;
        let refused = src
            .put_value_checked(checked, put.clone(), ctx.clone())
            .await;
        assert_eq!(refused.expect_err("PUT").kind, OpErrorKind::Denied);
        let checked = checked_then_reloaded(SHUT).await;
        let refused = sink.put(checked, changed, &put, ctx.clone()).await;
        assert_eq!(refused.expect_err("PUT op").kind, OpErrorKind::Denied);
        let checked = checked_then_reloaded(SHUT).await;
        let refused = src.rpc_checked(checked, put.descriptor(), put, ctx.clone());
        assert_eq!(refused.await.expect_err("RPC").kind, OpErrorKind::Denied);
        assert_eq!(value_of(new.current().unwrap()), Some(double(4.0)));

        let mut monitor = src
            .subscribe_seeded(
                checked_then_reloaded("US:NEW").await,
                ctx.clone(),
                Default::default(),
            )
            .await
            .expect("a MONITOR")
            .expect("an open monitor");
        let first = match monitor.initial {
            Some(seed) => seed.value,
            None => loop {
                let next = tokio::time::timeout(fact_budget::FACT_BUDGET, monitor.updates.recv());
                let update = next.await.expect("the first event").expect("an update");
                if !update.rights_changed {
                    break update.value.into_owned();
                }
            },
        };
        assert_eq!(value_of(first), Some(double(1.0)), "MONITOR");
        assert_eq!(value_of(old.current().unwrap()), Some(double(1.0)));
    }

    /// The pvlist must be hot-swappable after the gateway is wrapped
    /// behind an Arc / handed to PvaServer, and the new policy observed
    /// on subsequent ACL checks.
    #[tokio::test]
    async fn pvlist_swap_takes_effect_on_next_acl_check() {
        let src = make_source();
        let cfg = parse_acf(
            r#"
ASG(DEFAULT) {
    RULE(1, READ)
    RULE(1, WRITE)
}
ASG(LOCKED) {
    RULE(1, READ)
}
"#,
        )
        .unwrap();
        src.set_acf(Some(cfg)).await;

        // No pvlist: everything is DEFAULT (RW).
        let ctx = make_ctx("h", "anyone", "anonymous");
        assert_eq!(src.acl_level("X", &ctx).await, AccessLevel::ReadWrite);

        // Hot-swap: route everything to LOCKED (read-only).
        src.set_pvlist(pvlist(".* ALLOW LOCKED"));
        assert_eq!(src.acl_level("X", &ctx).await, AccessLevel::Read);

        // Swap back to no pvlist.
        src.set_pvlist(None);
        assert_eq!(src.acl_level("X", &ctx).await, AccessLevel::ReadWrite);
    }

    /// A rule applies iff the channel's ASL is at most the rule's level, so
    /// the pvlist ASL decides between `RULE(0, WRITE)` and `RULE(1, READ)`.
    /// An omitted ASL, and no pvlist at all, is p4p's level 0: a level-0
    /// grant applies there, and only an explicit level 1 withholds it.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn pvlist_asl_decides_level_zero_rules_and_the_default_is_zero() {
        let src = make_source();
        src.set_acf(Some(
            parse_acf("ASG(DEFAULT) {\n RULE(1, READ)\n RULE(0, WRITE)\n}\n").unwrap(),
        ))
        .await;
        let ctx = make_ctx("h", "anyone", "anonymous");

        assert_eq!(
            check(&src, "B:X", &ctx).await.level(),
            AccessLevel::ReadWrite
        );

        src.set_pvlist(pvlist(".* ALLOW\nA:.* ALLOW DEFAULT 1\n"));
        assert_eq!(check(&src, "A:X", &ctx).await.level(), AccessLevel::Read);
        assert_eq!(
            check(&src, "B:X", &ctx).await.level(),
            AccessLevel::ReadWrite
        );
    }

    /// The search responder answers each name on the thread that reads its
    /// socket, so the pvlist is matched elsewhere: a SEARCH for a name the
    /// pvlist has not decided yet is answered "not found" at once and leaves
    /// one match on the lane, which a repeat of it while the match waits
    /// does not add to.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_search_leaves_one_pvlist_match_on_the_lane() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let src = make_source();
        src.set_pvlist(pvlist(".* DENY\n"));
        let lane = MatchLane::pva_gateway().hold();
        let peer: SocketAddr = "10.1.2.3:5076".parse().unwrap();
        for _ in 0..2 {
            assert!(!claimed(&src, b"GW:PV", peer));
            assert_eq!(SearchLane::pva_gateway().waiting(), 1);
            assert_eq!(lane.waiting(), 1, "the SEARCH's match takes its turn");
        }
    }

    /// `searchable_from` answers as the SEARCH does and leaves nothing: no
    /// match of a name the pvlist has not decided, no hold of one it has,
    /// and found once a SEARCH's hold connected.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn searchable_from_answers_as_a_search_and_leaves_nothing() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (upstream, _pv) = writable_upstream("US:A");
        let src = source_pinned_at(upstream.tcp_addr());
        let list = pvlist(".* ALLOW\n").unwrap();
        src.set_pvlist(Some(list.clone()));
        let peer: SocketAddr = "10.1.2.3:5076".parse().unwrap();
        let lane = MatchLane::pva_gateway().hold();
        assert!(!src.searchable_from(b"US:A", peer).await);
        assert_eq!(SearchLane::pva_gateway().waiting(), 0, "a match was left");
        drop(lane);
        assert!(list.match_name(b"US:A").is_some());
        assert!(!src.searchable_from(b"US:A", peer).await);
        assert_eq!(
            src.cache.entry_count().await,
            0,
            "the decided name was held"
        );
        assert!(found_by_searching(&src, b"US:A", peer).await);
        assert!(src.searchable_from(b"US:A", peer).await);
    }

    /// Until `done`, yielding to the work searches left.
    #[cfg(tokio_backend)]
    async fn until(what: &str, done: impl Fn() -> bool) {
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while !done() {
                tokio::task::yield_now().await;
            }
        })
        .await
        .unwrap_or_else(|_| panic!("{what}"));
    }

    /// SEARCHes of `FLOOD:<i>` from `peer`, from `i = 0`, each answered "not
    /// found", until one leaves nothing on the lane; how many did.
    #[cfg(tokio_backend)]
    fn flood_lane(src: &GatewayChannelSource, peer: SocketAddr) -> usize {
        let mut left = 0;
        loop {
            assert!(!claimed(src, format!("FLOOD:{left}").as_bytes(), peer));
            if SearchLane::pva_gateway().waiting() == left {
                return left;
            }
            left += 1;
        }
    }

    /// A flood of SEARCHes for names the pvlist has not decided fills the
    /// lane's backlog and no more: the name past it is answered "not found"
    /// and leaves nothing behind, and a SEARCH of it after the matches ended
    /// leaves its match.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_search_flood_leaves_at_most_the_lane_backlog() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let src = make_source();
        let list = pvlist(".* DENY\n").unwrap();
        src.set_pvlist(Some(list.clone()));
        let peer: SocketAddr = "10.1.2.3:5076".parse().unwrap();
        let lane = MatchLane::pva_gateway().hold();
        let left = flood_lane(&src, peer);
        drop(lane);

        let (last, past) = (format!("FLOOD:{}", left - 1), format!("FLOOD:{left}"));
        decided_by(&list, last.as_bytes()).await;
        assert!(
            list.decided(past.as_bytes(), None).is_none(),
            "the name past the backlog was matched"
        );
        assert!(!claimed(&src, past.as_bytes(), peer));
        decided_by(&list, past.as_bytes()).await;
    }

    /// A reload while a SEARCH's match waits has it made on the new list:
    /// the replaced list is not kept for it, the name the reload denies is
    /// decided by the new list alone, and nothing is held.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_reload_while_a_match_waits_decides_on_the_new_list() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (upstream, _pv) = writable_upstream("US:A");
        let src = source_pinned_at(upstream.tcp_addr());
        let peer: SocketAddr = "10.1.2.3:5076".parse().unwrap();
        let allowing = pvlist(".* ALLOW\n").unwrap();
        let replaced = Arc::downgrade(&allowing);
        src.set_pvlist(Some(allowing));
        let lane = MatchLane::pva_gateway().hold();
        assert!(!claimed(&src, b"US:A", peer));
        let denying = pvlist(".* ALLOW\nUS:A DENY\n");
        src.set_pvlist(denying.clone());
        assert!(!claimed(&src, b"US:A", peer));
        assert_eq!(SearchLane::pva_gateway().waiting(), 1);
        assert!(replaced.upgrade().is_none(), "the replaced list is kept");
        drop(lane);

        decided_by(&denying.unwrap(), b"US:A").await;
        assert!(!claimed(&src, b"US:A", peer));
        assert_eq!(src.cache.entry_count().await, 0, "the denied name is held");
    }

    /// A CREATE_CHANNEL's pvlist match waits behind one of the matches a
    /// flood of SEARCHes left, not behind all of them.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_admission_waits_behind_one_search_match() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (upstream, _pv) = writable_upstream("US:A");
        let src = source_pinned_at(upstream.tcp_addr());
        src.set_pvlist(pvlist(".* ALLOW\nFLOOD:.* DENY\n"));
        let peer: SocketAddr = "10.1.2.3:5076".parse().unwrap();
        let lane = MatchLane::pva_gateway().hold();
        for i in 0..100 {
            let name = format!("FLOOD:{i}");
            assert!(!claimed(&src, name.as_bytes(), peer));
        }
        assert_eq!(SearchLane::pva_gateway().waiting(), 100);
        let create = tokio::spawn({
            let (src, ctx) = (src.clone(), make_ctx("", "", "anonymous"));
            async move { src.has_pv_checked(b"US:A", ctx).await }
        });
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while lane.waiting() < 2 {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the CREATE's match reached the lane");
        assert_eq!(lane.waiting(), 2, "the CREATE's match is second in line");
        assert_eq!(SearchLane::pva_gateway().waiting(), 100);
        drop(lane);
        assert!(create.await.unwrap(), "the CREATE is admitted");
    }

    /// A SEARCH of a decided name holds its upstream channel by the time it
    /// is answered, on each of two sources sharing one cache as a
    /// multi-downstream gateway's do: no hold waits for another source's,
    /// nor for the CREATE that follows it.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn sources_sharing_a_cache_each_hold_before_answering() {
        let (upstream, _pv) = writable_upstream("US:A");
        let first = source_pinned_at(upstream.tcp_addr());
        let second = GatewayChannelSource::new(Arc::clone(&first.cache));
        let peer: SocketAddr = "10.1.2.3:5076".parse().unwrap();
        assert!(!claimed(&first, b"US:A", peer));
        assert!(first.cache.held_up("US:A").is_some());
        assert!(!claimed(&second, b"US:B", peer));
        assert!(first.cache.held_up("US:B").is_some());
        assert_eq!(first.cache.entry_count().await, 2);
        let ctx = make_ctx("", "", "anonymous");
        assert!(
            second.has_pv_checked(b"US:A", ctx).await,
            "the CREATE is admitted"
        );
    }

    /// The lane never takes the cache's lock: with the lock held elsewhere it
    /// matches a name its pvlist admits and then the next one, and each
    /// name's hold is made once the lock is free.
    #[epics_base_rs::epics_test]
    async fn the_lane_matches_while_the_cache_lock_is_held_elsewhere() {
        let closed = named_port::HeldPort::closed_tcp();
        let unserved = SocketAddr::from(([127, 0, 0, 1], closed.port));
        let client = PvaClient::builder()
            .server_addr(unserved)
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let src = GatewayChannelSource::new(ChannelCache::new(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(Duration::from_secs(60)).unwrap(),
        ));
        let list = pvlist("US:.* ALLOW\n").unwrap();
        src.set_pvlist(Some(list.clone()));
        let peer: SocketAddr = "10.1.2.3:5076".parse().unwrap();
        let host = PolicyHost::from_peer(peer);
        let names = [&b"US:A"[..], b"US:B"];
        {
            let _locked = src.cache.lock_for_test();
            let deadline =
                epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            for name in names {
                assert!(!claimed(&src, name, peer));
                while list.decided(name, Some(&host)).is_none() {
                    assert!(
                        Instant::now() < deadline,
                        "the lane waited on the cache's lock"
                    );
                    std::thread::yield_now();
                }
            }
        }
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while ["US:A", "US:B"]
                .iter()
                .any(|name| src.cache.held_up(name).is_none())
            {
                epics_base_rs::runtime::task::yield_now().await;
            }
        })
        .await
        .expect("the lane's matches left their holds");
    }

    /// A pvlist reload between the lane's match of a name and its hold does
    /// not cost the hold.
    #[epics_base_rs::epics_test]
    async fn a_reload_after_the_lanes_match_leaves_its_hold() {
        let closed = named_port::HeldPort::closed_tcp();
        let unserved = SocketAddr::from(([127, 0, 0, 1], closed.port));
        let client = PvaClient::builder()
            .server_addr(unserved)
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let src = GatewayChannelSource::new(ChannelCache::new(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(Duration::from_secs(60)).unwrap(),
        ));
        let list = pvlist("US:.* ALLOW\n").unwrap();
        src.set_pvlist(Some(list.clone()));
        let peer: SocketAddr = "10.1.2.3:5076".parse().unwrap();
        let host = PolicyHost::from_peer(peer);
        {
            let _locked = src.cache.lock_for_test();
            assert!(!claimed(&src, b"US:A", peer));
            let deadline =
                epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while list.decided(b"US:A", Some(&host)).is_none() {
                assert!(Instant::now() < deadline, "the lane never matched");
                std::thread::yield_now();
            }
            src.set_pvlist(pvlist("US:.* ALLOW\n"));
        }
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while src.cache.held_up("US:A").is_none() {
                epics_base_rs::runtime::task::yield_now().await;
            }
        })
        .await
        .expect("the lane's match left its hold");
    }

    /// A flood of SEARCHes for names the pvlist has not decided, filling
    /// the lane's backlog, leaves a SEARCH of a decided name its hold: the
    /// matches waiting take nothing the holds need.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_match_flood_leaves_a_decided_name_its_hold() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (upstream, _pv) = writable_upstream("US:A");
        let src = source_pinned_at(upstream.tcp_addr());
        let list = pvlist(".* ALLOW\nFLOOD:.* DENY\n").unwrap();
        src.set_pvlist(Some(list.clone()));
        let peer: SocketAddr = "10.1.2.3:5076".parse().unwrap();
        assert!(list.match_name(b"US:A").is_some());
        let lane = MatchLane::pva_gateway().hold();
        flood_lane(&src, peer);
        claimed(&src, b"US:A", peer);
        assert!(
            src.cache.held_up("US:A").is_some(),
            "the decided name is not held"
        );
        assert!(found_by_searching(&src, b"US:A", peer).await);
        drop(lane);
    }

    /// A name the pvlist has decided, its upstream channel held and
    /// connected, is claimed in the reply to the first SEARCH for it: the
    /// server answers on the spot only a lookup ready at its first poll.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_held_channel_through_a_pvlist_answers_the_first_search() {
        use epics_pva_rs::decode::{decode_search_response, try_parse_frame};
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig};

        let (upstream, _pv) = writable_upstream("US:HELD");
        let src = Arc::new(source_pinned_at(upstream.tcp_addr()));
        src.set_pvlist(pvlist(".* ALLOW\n"));
        assert!(
            found_by_searching(&src, b"US:HELD", "127.0.0.1:5000".parse().unwrap()).await,
            "the held channel connects"
        );
        let gateway = PvaServer::start(src, PvaServerConfig::isolated()).unwrap();

        let sock = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let reply_port = sock.local_addr().unwrap().port();
        let search = epics_pva_rs::codec::PvaCodec { big_endian: false }
            .build_search(1, 7, "US:HELD", [0; 4], reply_port, true);
        sock.send_to(&search, ("127.0.0.1", gateway.config().udp_port))
            .await
            .unwrap();
        let mut buf = [0u8; 1500];
        let n =
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, sock.recv(&mut buf))
                .await
                .expect("the first SEARCH went unanswered")
                .unwrap();
        let (frame, _) = try_parse_frame(&buf[..n]).unwrap().unwrap();
        let reply = decode_search_response(&frame).unwrap();
        assert!(reply.found);
        assert_eq!(reply.cids, [7]);
    }

    /// Until `list` has decided `name`, which a search left to its lane.
    #[cfg(tokio_backend)]
    async fn decided_by(list: &PvList, name: &[u8]) {
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while list.decided(name, None).is_none() {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the lane decided the name");
    }

    /// A reloaded list decides every name afresh: a name the old list had
    /// decided, and answered on the spot, is refused once a reload denies
    /// it, on SEARCH and CREATE alike.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_reload_denying_a_decided_name_refuses_it() {
        let (upstream, _pv) = writable_upstream("US:A");
        let src = source_pinned_at(upstream.tcp_addr());
        let ctx = make_ctx("", "", "anonymous");
        let peer: SocketAddr = "10.1.2.3:5076".parse().unwrap();
        src.server_policy().store(None, pvlist(".* ALLOW\n")).await;
        assert!(found_by_searching(&src, b"US:A", peer).await);
        assert!(claimed(&src, b"US:A", peer));

        let denying = pvlist(".* ALLOW\nUS:A DENY\n");
        src.server_policy().store(None, denying.clone()).await;
        assert!(
            !claimed(&src, b"US:A", peer),
            "answered from the list the reload replaced"
        );
        decided_by(&denying.unwrap(), b"US:A").await;
        assert!(!claimed(&src, b"US:A", peer));
        assert!(!src.has_pv_checked(b"US:A", ctx).await);
    }

    /// A CREATE whose match is on the lane when a reload lands is decided by
    /// the new list, and a channel opened under it all the same is closed.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_match_in_flight_across_a_reload_opens_no_channel() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (upstream, _pv) = writable_upstream("US:A");
        let src = source_pinned_at(upstream.tcp_addr());
        let ctx = make_ctx("", "", "anonymous");
        src.server_policy().store(None, pvlist(".* ALLOW\n")).await;

        let lane = MatchLane::pva_gateway().hold();
        let create = tokio::spawn({
            let (src, ctx) = (src.clone(), ctx.clone());
            async move { src.has_pv_checked(b"US:A", ctx).await }
        });
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while lane.waiting() == 0 {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the match reached the lane");
        src.server_policy()
            .store(None, pvlist(".* ALLOW\nUS:A DENY\n"))
            .await;
        drop(lane);
        assert!(
            !create.await.unwrap(),
            "admitted by the list the reload replaced"
        );

        let (tx, mut closed) = tokio::sync::mpsc::unbounded_channel();
        src.notify_channel_open(b"US:A", &ctx, &ChannelControl::new(1, tx));
        assert_eq!(closed.try_recv().ok().map(|c| c.sid()), Some(1));
        assert!(!src.has_pv_checked(b"US:A", ctx).await);
    }

    /// A CREATE the pvlist refuses is admitted when a reload allows its name
    /// while the match is on the lane.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_refusal_in_flight_across_a_reload_goes_by_the_new_list() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (upstream, _pv) = writable_upstream("US:A");
        let src = source_pinned_at(upstream.tcp_addr());
        src.set_pvlist(pvlist(".* ALLOW\nUS:A DENY\n"));
        let lane = MatchLane::pva_gateway().hold();
        let create = tokio::spawn({
            let src = src.clone();
            async move {
                src.has_pv_checked(b"US:A", make_ctx("", "", "anonymous"))
                    .await
            }
        });
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while lane.waiting() == 0 {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the match reached the lane");
        src.set_pvlist(pvlist(".* ALLOW\n"));
        drop(lane);
        assert!(
            create.await.unwrap(),
            "refused by the list the reload replaced"
        );
    }

    /// An upstream's answer that comes while a reloaded list has yet to match
    /// the name goes to no peer the list refuses the name to, nor for the
    /// upstream it moves the name off.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_answer_ahead_of_a_reloads_match_goes_by_the_new_list() {
        use fact_budget::FACT_BUDGET;
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        for (reloaded, given) in [
            (".* ALLOW\nGW:N DENY\n", None),
            ("GW:N ALIAS US:NEW\n", Some("US:NEW")),
            ("GW:N ALIAS US:OLD\n", Some("US:OLD")),
        ] {
            let src = make_source();
            src.set_pvlist(pvlist("GW:N ALIAS US:OLD\n"));
            let (answer, answered) = tokio::sync::watch::channel(false);
            let (asked, mut asks) = tokio::sync::mpsc::unbounded_channel();
            let served = tokio::spawn({
                let src = src.clone();
                async move {
                    let upstream = |upstream: String| {
                        let mut answered = answered.clone();
                        asked.send(()).unwrap();
                        async move {
                            answered.wait_for(|up| *up).await.ok()?;
                            Some(upstream)
                        }
                    };
                    src.policy.while_served(b"GW:N", None, upstream).await
                }
            });
            asks.recv().await.expect("asks the upstream");
            let lane = MatchLane::pva_gateway().hold();
            src.set_pvlist(pvlist(reloaded));
            answer.send_replace(true);
            epics_base_rs::runtime::task::timeout(FACT_BUDGET, async {
                while lane.waiting() == 0 && !served.is_finished() {
                    tokio::task::yield_now().await;
                }
            })
            .await
            .expect("the new list is asked");
            drop(lane);
            assert_eq!(served.await.unwrap().as_deref(), given, "{reloaded:?}");
        }
    }

    /// A CREATE waiting for an upstream that is away is answered by the list
    /// a reload puts in force: admitted at the upstream it moves the name to,
    /// refused once it denies the name.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_create_waiting_for_an_absent_upstream_follows_a_reload() {
        use fact_budget::FACT_BUDGET;
        for (reloaded, served) in [
            ("GW:N ALIAS US:HERE\n", true),
            (".* ALLOW\nGW:N DENY\n", false),
        ] {
            let (upstream, _pv) = writable_upstream("US:HERE");
            let mut src = source_pinned_at(upstream.tcp_addr());
            src.connect_timeout = 2 * FACT_BUDGET;
            src.set_pvlist(pvlist("GW:N ALIAS US:AWAY\n"));
            let create = tokio::spawn({
                let src = src.clone();
                async move {
                    src.has_pv_checked(b"GW:N", make_ctx("", "", "anonymous"))
                        .await
                }
            });
            let answered = epics_base_rs::runtime::task::timeout(FACT_BUDGET, async {
                while src.cache.entry_count().await == 0 {
                    tokio::task::yield_now().await;
                }
                assert!(!create.is_finished(), "answered with its upstream away");
                src.set_pvlist(pvlist(reloaded));
                create.await.unwrap()
            });
            let answered = answered.await.expect("waits on for the old upstream");
            assert_eq!(answered, served, "{reloaded:?}");
        }
    }

    /// One must-reply SEARCH of `name` from `sock` to the server listening
    /// on UDP `port`: whether the reply claims the name.
    #[cfg(tokio_backend)]
    async fn search_claims(sock: &tokio::net::UdpSocket, port: u16, seq: u32, name: &str) -> bool {
        use epics_pva_rs::decode::{decode_search_response, try_parse_frame};
        let reply_port = sock.local_addr().unwrap().port();
        let mut search = epics_pva_rs::codec::PvaCodec { big_endian: false }
            .build_search(seq, 7, name, [0; 4], reply_port, true);
        search[12] |= 0x01;
        sock.send_to(&search, ("127.0.0.1", port)).await.unwrap();
        let mut buf = [0u8; 1500];
        let n =
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, sock.recv(&mut buf))
                .await
                .expect("the SEARCH went unanswered")
                .unwrap();
        let (frame, _) = try_parse_frame(&buf[..n]).unwrap().unwrap();
        decode_search_response(&frame).unwrap().cids == [7]
    }

    /// A gateway serving `pvlist` over an upstream of `name`, a requester's
    /// socket, and a held lane on which the requester's SEARCH of `name`
    /// waits to be matched against `pvlist`.
    #[cfg(tokio_backend)]
    async fn search_waiting_on_the_lane(
        name: &str,
        pvlist_text: &str,
    ) -> (
        Arc<GatewayChannelSource>,
        epics_pva_rs::server_native::PvaServer,
        epics_pva_rs::server_native::PvaServer,
        tokio::net::UdpSocket,
        crate::match_lane::Held,
    ) {
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig};
        let (upstream, _pv) = writable_upstream(name);
        let src = Arc::new(source_pinned_at(upstream.tcp_addr()));
        src.server_policy().store(None, pvlist(pvlist_text)).await;
        let gateway = PvaServer::start(src.clone(), PvaServerConfig::isolated()).unwrap();
        let sock = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let lane = MatchLane::pva_gateway().hold();
        assert!(!search_claims(&sock, gateway.config().udp_port, 1, name).await);
        until("the SEARCH's lookup waits on the lane", || {
            lane.waiting() == 1
        })
        .await;
        (src, upstream, gateway, sock, lane)
    }

    /// A lookup in flight when a reload denies its name does not answer a
    /// SEARCH made after the reload: every one is the new list's to answer.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_search_after_a_reload_denying_its_name_is_never_claimed() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (src, _upstream, gateway, sock, lane) =
            search_waiting_on_the_lane("US:A", ".* ALLOW\n").await;
        let denying = pvlist(".* ALLOW\nUS:A DENY\n");
        src.server_policy().store(None, denying.clone()).await;
        drop(lane);

        let (denying, port) = (denying.unwrap(), gateway.config().udp_port);
        let mut seq = 2;
        while denying.decided(b"US:A", None).is_none() {
            assert!(
                !search_claims(&sock, port, seq, "US:A").await,
                "SEARCH {seq} claimed the name the reload denies"
            );
            seq += 1;
        }
        assert!(!search_claims(&sock, port, seq, "US:A").await);
    }

    /// The first SEARCH after a reload allowing a name looks it up on the
    /// new list, though a lookup on the old one was in flight, and a later
    /// one claims it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_search_after_a_reload_allowing_its_name_looks_it_up_afresh() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (src, _upstream, gateway, sock, lane) =
            search_waiting_on_the_lane("US:B", ".* ALLOW\nUS:B DENY\n").await;
        let allowing = pvlist(".* ALLOW\n");
        src.server_policy().store(None, allowing.clone()).await;
        drop(lane);

        let (allowing, port) = (allowing.unwrap(), gateway.config().udp_port);
        assert!(!search_claims(&sock, port, 2, "US:B").await);
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while allowing.decided(b"US:B", None).is_none() {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the SEARCH after the reload looked the name up on the new list");
        let mut seq = 3;
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while !search_claims(&sock, port, seq, "US:B").await {
                seq += 1;
            }
        })
        .await
        .expect("a SEARCH claims the newly allowed name");
    }

    /// A reload that allows a name the old list had decided to refuse
    /// answers it, and its channel stays open.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_reload_allowing_a_refused_name_answers_it() {
        let (upstream, _pv) = writable_upstream("US:B");
        let src = source_pinned_at(upstream.tcp_addr());
        let ctx = make_ctx("", "", "anonymous");
        let peer: SocketAddr = "10.1.2.3:5076".parse().unwrap();
        let refusing = pvlist(".* ALLOW\nUS:B DENY\n");
        src.server_policy().store(None, refusing.clone()).await;
        assert!(!claimed(&src, b"US:B", peer));
        decided_by(&refusing.unwrap(), b"US:B").await;
        assert!(!claimed(&src, b"US:B", peer));

        src.server_policy().store(None, pvlist(".* ALLOW\n")).await;
        assert!(found_by_searching(&src, b"US:B", peer).await);
        assert!(src.has_pv_checked(b"US:B", ctx.clone()).await);
        let (tx, mut closed) = tokio::sync::mpsc::unbounded_channel();
        src.notify_channel_open(b"US:B", &ctx, &ChannelControl::new(1, tx));
        assert!(closed.try_recv().is_err(), "the allowed channel was closed");
    }

    /// A name the pvlist refuses is answered for no peer and never reaches
    /// the upstream: SEARCH, CREATE and the ops all stop at the pvlist.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_pvlist_deny_stops_search_create_and_ops_before_the_upstream() {
        let src = make_source();
        src.set_pvlist(pvlist(".* ALLOW\nGW:SECRET.* DENY\n"));
        let ctx = make_ctx("h", "alice", "ca");
        let peer: SocketAddr = "10.1.2.3:5076".parse().unwrap();

        assert!(!src.searchable_from(b"GW:SECRET", peer).await);
        assert!(!src.has_pv_checked(b"GW:SECRET", ctx.clone()).await);
        assert!(!src.has_pv(b"GW:SECRET").await);
        let token = check(&src, "GW:SECRET", &ctx).await;
        let err = src
            .put_value_checked(
                token,
                PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(1.0)),
                ctx,
            )
            .await
            .unwrap_err();
        assert_eq!(err.kind, OpErrorKind::Denied);
        assert_eq!(src.cache.entry_count().await, 0);
    }

    /// `DENY FROM` refuses only the named host: the refused peer is not
    /// answered at SEARCH or CREATE, and the host-less ACF check still
    /// resolves the name's ASG for every other peer.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn deny_from_refuses_only_the_named_peer() {
        let src = make_source();
        let mut list = crate::pvlist::parse_pvlist(
            ".* ALLOW\nGW:PV DENY FROM 10.1.2.3\n",
            crate::pva_gateway::policy::PVLIST_SYNTAX,
        )
        .unwrap();
        list.resolve_hosts().await.unwrap();
        src.set_pvlist(Some(Arc::new(list)));
        let denied: SocketAddr = "10.1.2.3:40000".parse().unwrap();
        let mut ctx = make_ctx("h", "alice", "ca");
        ctx.peer = denied;

        assert!(!src.searchable_from(b"GW:PV", denied).await);
        assert!(!src.has_pv_checked(b"GW:PV", ctx).await);
        assert_eq!(
            src.upstream_of(b"GW:PV", Some("10.9.9.9:40000".parse().unwrap()))
                .as_deref(),
            Some("GW:PV")
        );
    }

    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_empty_name_or_one_holding_a_newline_is_refused_before_the_pvlist() {
        let src = make_source();
        let peer: SocketAddr = "10.9.9.9:40000".parse().unwrap();
        for list in [
            None,
            pvlist("(?s:.*) ALLOW\n"),
            pvlist("(?s:(.*)) ALIAS PFX:\\1\nQQQ ALLOW\nX DENY\n"),
        ] {
            let served = list.is_some();
            src.set_pvlist(list);
            for name in [&b""[..], b"\n", b"A\n", b"A\nB"] {
                assert_eq!(src.upstream_of(name, Some(peer)), None, "{name:?} {served}");
                assert_eq!(src.upstream_of(name, None), None, "{name:?} {served}");
                assert_eq!(
                    src.policy.admit(name, Some(peer)).await,
                    None,
                    "{name:?} {served}"
                );
            }
            assert!(src.upstream_of(b"A", Some(peer)).is_some(), "{served}");
            assert!(
                src.policy.admit(b"A", Some(peer)).await.is_some(),
                "{served}"
            );
        }
    }

    /// An ALIAS sends the downstream name upstream under the rule's
    /// expansion, for every op and every peer.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn alias_maps_the_downstream_name_to_the_upstream_name() {
        let src = make_source();
        src.set_pvlist(pvlist(".* ALLOW\nGW:(.*) ALIAS IOC:\\1\n"));
        let peer: SocketAddr = "10.9.9.9:40000".parse().unwrap();
        assert_eq!(
            src.upstream_of(b"GW:TEMP", Some(peer)).as_deref(),
            Some("IOC:TEMP")
        );
        assert_eq!(
            src.upstream_of(b"GW:TEMP", None).as_deref(),
            Some("IOC:TEMP")
        );
        assert_eq!(src.upstream_of(b"OTHER", None).as_deref(), Some("OTHER"));
    }

    /// RPC must consult the gateway ACF too.
    /// Pre-fix every PVA RPC reached the upstream IOC carrying the
    /// gateway's identity; a `NoAccess` peer could trigger
    /// archiver-control RPCs, custom-record state changes, or any
    /// upstream action RPC.
    #[tokio::test]
    async fn rpc_ctx_denies_when_acf_no_access() {
        use epics_pva_rs::pvdata::{FieldDesc, PvField};
        let src = make_source();
        let cfg = parse_acf(
            r#"
UAG(ops) { alice }
ASG(DEFAULT) {
    RULE(1, READ) { UAG(ops) }
}
"#,
        )
        .unwrap();
        src.set_acf(Some(cfg)).await;

        let ctx = make_ctx("anyhost", "intruder", "anonymous");
        let token = check(&src, "some:rpc", &ctx).await;
        let result = src
            .rpc_checked(token, FieldDesc::Variant, PvField::Null, ctx)
            .await;
        let err = result.expect_err("RPC must be denied for NoAccess peer");
        assert_eq!(
            err.kind,
            OpErrorKind::Denied,
            "gateway ACF read-class RPC denial must classify as Denied: {err:?}"
        );
        assert_eq!(
            err.message, "RPC permission denied by gateway",
            "denial message must name the gateway as enforcer: {err:?}",
        );
    }

    /// RPC is WRITE-class for ACF (pva2pva blocks createChannelRPC under
    /// readOnly alongside Put/Process; pvxs sharedpv has no built-in
    /// read-class RPC gate). A peer holding only READ must be denied —
    /// pre-fix the READ-class gate let a read-only peer drive
    /// state-changing RPCs on the upstream IOC.
    #[tokio::test]
    async fn rpc_denied_for_read_only_peer() {
        use epics_pva_rs::pvdata::{FieldDesc, PvField};
        let src = make_source();
        // alice has READ but no WRITE rule.
        let cfg = parse_acf(
            r#"
UAG(ops) { alice }
ASG(DEFAULT) {
    RULE(1, READ) { UAG(ops) }
}
"#,
        )
        .unwrap();
        src.set_acf(Some(cfg)).await;

        let ctx = make_ctx("anyhost", "alice", "anonymous");
        let token = check(&src, "some:rpc", &ctx).await;
        let err = src
            .rpc_checked(token, FieldDesc::Variant, PvField::Null, ctx)
            .await
            .expect_err("read-only peer must be denied RPC (write-class)");
        assert_eq!(
            err.kind,
            OpErrorKind::Denied,
            "write-class RPC denial for read-only peer must classify as Denied: {err:?}"
        );
        assert_eq!(
            err.message, "RPC permission denied by gateway",
            "read-only RPC must be ACL-denied at the gateway: {err:?}",
        );
    }

    /// p4p's PUT and RPC each give their own right and reads, WRITE both, and
    /// UNCACHED neither; the operation not granted is refused here.
    #[epics_base_rs::epics_test]
    async fn p4ps_put_and_rpc_rules_give_one_right_each() {
        let src = make_source();
        let ctx = make_ctx("h", "alice", "ca");
        for (rules, get, put, rpc) in [
            ("RULE(1, PUT)", true, true, false),
            ("RULE(1, RPC)", true, false, true),
            ("RULE(1, WRITE)", true, true, true),
            ("RULE(1, UNCACHED)", false, false, false),
        ] {
            let acf = format!("ASG(DEFAULT) {{ {rules} }}");
            let acf = parse_p4p_acf(acf, |_| Default::default()).unwrap();
            src.set_acf(Some(acf)).await;
            let checked = check(&src, "PV", &ctx).await;
            let given = [Right::Get, Right::Put, Right::Rpc].map(|r| r.given_by(&checked));
            assert_eq!(given, [get, put, rpc], "{rules}");
            assert_eq!(checked.allows_write(), put && rpc, "{rules}");
            let value = PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(1.0));
            if !put {
                let opened = src
                    .open_put(checked.clone(), Arc::new(FieldDesc::Variant), ctx.clone())
                    .await;
                assert!(opened.unwrap().is_none(), "{rules}");
                let refused = src
                    .put_value_checked(checked.clone(), value.clone(), ctx.clone())
                    .await
                    .expect_err(rules);
                assert_eq!(refused.message, "Put permission denied by gateway");
            }
            if !rpc {
                let refused = src
                    .rpc_checked(checked, value.descriptor(), value, ctx.clone())
                    .await
                    .expect_err(rules);
                assert_eq!(refused.message, "RPC permission denied by gateway");
            }
        }
    }

    /// A user with PUT alone puts and one with RPC alone calls, each upstream
    /// under their own name, and the put `TRAPWRITE` marks is logged.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_put_rule_puts_and_an_rpc_rule_calls_upstream() {
        let (us, pv) = writable_upstream("US:W");
        pv.on_rpc_async(|_pv, desc, value| async move { Ok((desc, value)) });
        let mut src = source_pinned_at(us.tcp_addr());
        let log = tempfile::NamedTempFile::new().unwrap();
        src.putlog = Some(Arc::new(PutLog::new(log.path().to_owned())));
        let acf = "UAG(puts) { alice }\nUAG(calls) { bob }\nASG(DEFAULT) {\n \
                   RULE(1, PUT, TRAPWRITE) { UAG(puts) }\n RULE(1, RPC) { UAG(calls) }\n}\n";
        let acf = parse_p4p_acf(acf, |_| Default::default()).unwrap();
        src.set_acf(Some(acf)).await;

        let alice = make_ctx("h", "alice", "ca");
        let checked = check(&src, "US:W", &alice).await;
        let opened = src.open_put(checked.clone(), double_desc(), alice.clone());
        let mut op = opened.await.expect("a PUT op").expect("a sink");
        let (value, changed) = nt_double(5.0);
        op.put(checked, changed, &value, alice)
            .await
            .expect("a PUT");
        assert_eq!(pv.current(), Some(value.clone()));
        let logged = std::fs::read_to_string(log.path()).unwrap();
        assert_eq!(logged.lines().count(), 1, "{logged}");
        assert!(logged.contains("ca/alice@"), "{logged}");

        let bob = make_ctx("h", "bob", "ca");
        let checked = check(&src, "US:W", &bob).await;
        src.rpc_checked(checked, value.descriptor(), value, bob)
            .await
            .expect("an RPC");
        let mut accounts = upstream_accounts(&us);
        accounts.sort();
        assert_eq!(accounts, ["alice", "bob"]);
    }

    /// BUG 3 regression: the ctx-less `put_value` path must apply the
    /// gateway-side ACF gate, exactly like `put_value_checked`.
    /// Pre-fix `put_value` forwarded `pvput` unconditionally, so a
    /// deny-WRITE / `read_only` ACF policy was silently inert for any
    /// non-credentialed PUT.
    #[tokio::test]
    async fn bug3_put_value_denied_when_acf_no_write() {
        let src = make_source();
        // ASG with READ but no WRITE rule — every peer is denied WRITE.
        let cfg = parse_acf(r#"ASG(DEFAULT) { RULE(1, READ) }"#).unwrap();
        src.set_acf(Some(cfg)).await;

        let dummy = PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(0.0));
        let err = src
            .put_value(b"any:pv", dummy)
            .await
            .expect_err("ctx-less PUT must be denied by the gateway ACF");
        assert_eq!(
            err.kind,
            OpErrorKind::Denied,
            "ctx-less PUT gateway ACF denial must classify as Denied: {err:?}"
        );
        assert_eq!(
            err.message, "Put permission denied by gateway",
            "denial must name the gateway as enforcer: {err:?}",
        );
    }

    /// An RPC without a peer is judged as the anonymous peer: an ACF that
    /// gives it no WRITE refuses the call, which reaches no upstream, and one
    /// that does lets it through.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_rpc_without_a_peer_needs_the_acfs_write() {
        let (us, pv) = writable_upstream("US:W");
        pv.on_rpc_async(|_pv, desc, value| async move { Ok((desc, value)) });
        let src = source_pinned_at(us.tcp_addr());
        let call = async || {
            let value = nt_double(5.0).0;
            src.rpc(b"US:W", value.descriptor(), value).await
        };
        src.set_acf(Some(parse_acf("ASG(DEFAULT) { RULE(1, READ) }").unwrap()))
            .await;
        let refused = call().await.expect_err("no WRITE");
        assert_eq!(refused.kind, OpErrorKind::Denied);
        assert_eq!(refused.message, "RPC permission denied by gateway");
        assert_eq!(upstream_accounts(&us), [""; 0]);
        src.set_acf(Some(parse_acf("ASG(DEFAULT) { RULE(1, WRITE) }").unwrap()))
            .await;
        call().await.expect("WRITE");
    }

    /// BUG 3: with no ACF installed (legacy pass-through), the ctx-less
    /// `put_value` is NOT ACL-denied — the gate returns ReadWrite and
    /// the call proceeds to the upstream lookup (which fails in-test
    /// with a lookup/timeout error, never the ACL denial).
    #[tokio::test]
    async fn bug3_put_value_passthrough_when_no_acf() {
        let src = make_source();
        let dummy = PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(0.0));
        if let Err(msg) = src.put_value(b"any:pv", dummy).await {
            assert!(
                !msg.message.contains("permission denied by gateway"),
                "no-ACF PUT must NOT be ACL-denied: {msg:?}",
            );
            assert_eq!(
                msg.kind,
                OpErrorKind::Failed,
                "forwarded upstream error must classify as Failed, not a gateway denial: {msg:?}"
            );
        }
    }

    /// The raw-frame fast path must consult
    /// the same ACF gate as the decoded `subscribe_ctx` path. Pre-fix
    /// a NoAccess peer could mount a `subscribe_raw` subscription
    /// (since the gate covered `subscribe_ctx` only) and
    /// receive every upstream MONITOR event byte-for-byte.
    #[tokio::test]
    async fn subscribe_raw_ctx_denies_when_acf_no_access() {
        let src = make_source();
        // ASG with no fall-through rule — every UAG-less peer hits
        // NoAccess.
        let cfg = parse_acf(
            r#"
UAG(ops) { alice }
ASG(DEFAULT) {
    RULE(1, READ) { UAG(ops) }
}
"#,
        )
        .unwrap();
        src.set_acf(Some(cfg)).await;

        let ctx = make_ctx("anyhost", "intruder", "anonymous");
        let token = check(&src, "any:pv", &ctx).await;
        let rx = src.subscribe_raw_checked(token, ctx).await;
        assert!(
            rx.is_none(),
            "raw subscribe must be denied for a NoAccess peer"
        );
    }

    /// A monitor whose check a reload made stale before its open started to
    /// wait: refused, and nothing asked of the upstream, on both paths.
    #[epics_base_rs::epics_test]
    async fn a_monitor_checked_before_a_reload_does_not_wait_for_what_it_denies() {
        let src = make_source();
        src.set_pvlist(pvlist(".* ALLOW\n"));
        let ctx = make_ctx("", "", "anonymous");
        let checked = check(&src, "PV", &ctx).await;
        src.set_pvlist(pvlist(".* ALLOW\nPV DENY\n"));
        let opened = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            let raw = src.subscribe_raw_seeded(checked.clone(), ctx.clone(), Default::default());
            let raw = raw.await.unwrap().is_some();
            let decoded = src.subscribe_seeded(checked, ctx, Default::default());
            (raw, decoded.await.unwrap().is_some())
        });
        assert_eq!(opened.await.expect("it waits"), (false, false));
        assert_eq!(src.cache.entry_count().await, 0);
        assert_eq!(src.live_subscribers(), 0);
    }

    /// a downstream peer authenticating with `x509` cannot be
    /// forwarded verbatim — the pvAccess CONNECTION_VALIDATION wire
    /// has no `x509` method and the `ca` credential carries only
    /// `user`/`host` (pvxs `clientconn.cpp:217-305`). The gateway
    /// must convert the identity into a CA-style assertion *and make
    /// that conversion explicit*: the upstream `PvaClient` it builds
    /// must carry an `AssertedIdentity` recording the real downstream
    /// method + certificate authority.
    ///
    /// Pre-fix the upstream client was built with only
    /// `.user(account).host(host)` — `asserted_identity()` returned
    /// `None`, indistinguishable from a first-party `ca` login.
    #[tokio::test]
    async fn br_r8_x509_downstream_recorded_as_asserted_identity() {
        use std::net::{IpAddr, Ipv4Addr, SocketAddr};

        let src = make_source();
        let ctx = ChannelContext {
            peer: SocketAddr::new(IpAddr::V4(Ipv4Addr::new(127, 0, 0, 1)), 0),
            creds: std::sync::Arc::new(epics_pva_rs::server_native::config::ClientCredentials {
                account: "alice".into(),
                method: "x509".to_string(),
                host: "ws01.lab".to_string(),
                authority: "Lab Root CA".to_string(),
                roles: Vec::new(),
            }),
            pv_request: None,
            log: Default::default(),
        };
        let client = src.identities.client_for(&ctx).unwrap();
        let asserted = client
            .asserted_identity()
            .expect("x509 downstream must be recorded as a gateway-asserted identity");
        assert_eq!(
            asserted.downstream_method, "x509",
            "the real downstream auth method must be preserved for audit",
        );
        assert_eq!(
            asserted.downstream_authority, "Lab Root CA",
            "the downstream certificate authority must be preserved for audit",
        );
    }

    /// Companion: a first-party `ca` downstream is forwarded
    /// verbatim — the wire carries the same `ca` method + `user`/
    /// `host` — so the recorded `AssertedIdentity` reports `ca` with
    /// no authority. This documents that the assertion record is not
    /// a divergence for the wire-faithful case.
    #[tokio::test]
    async fn br_r8_ca_downstream_records_ca_method() {
        let src = make_source();
        let ctx = make_ctx("ws02.lab", "bob", "ca");
        let client = src.identities.client_for(&ctx).unwrap();
        let asserted = client
            .asserted_identity()
            .expect("per-credential upstream client must record the downstream identity");
        assert_eq!(asserted.downstream_method, "ca");
        assert_eq!(asserted.downstream_authority, "");
    }

    /// An option set with no event-affecting option
    /// (`affects_upstream_events() == false`) is transparent through
    /// the gateway — the gateway does not reject it on the basis of
    /// options. (It still goes through the normal ACF + upstream
    /// lookup path.)
    #[test]
    fn br_r14_field_projection_is_not_event_affecting() {
        use epics_pva_rs::server_native::MonitorOptions;

        // The default `MonitorOptions` — what a plain `pvmonitor`
        // produces (field projection is captured as a separate
        // BitSet mask, not here) — must not be flagged as
        // event-affecting.
        let plain = MonitorOptions::default();
        assert!(
            !plain.affects_upstream_events(),
            "a plain monitor (no pipeline / queueSize / filter) must be \
             transparent through the gateway",
        );
    }

    /// Regression: the upstream-identity pool must be keyed
    /// by host and authority too, not only `(account, method)`.
    /// Pre-fix two downstream peers with the same account+method but
    /// different host (or x509 certificate authority) collided on the
    /// `(account, method)` key and shared the first peer's upstream
    /// PvaClient — so the upstream IOC saw stale host / asserted-authority
    /// data for audit and ACF.
    #[tokio::test]
    async fn mr_r16_identity_pools_keyed_by_host_and_authority() {
        // Build a ChannelContext with an explicit authority — the
        // `make_ctx` helper always leaves authority empty.
        fn ctx_with(host: &str, account: &str, method: &str, authority: &str) -> ChannelContext {
            let mut c = make_ctx(host, account, method);
            std::sync::Arc::make_mut(&mut c.creds).authority = authority.to_string();
            c
        }

        let src = make_source();

        // Same account + method, different host.
        let alice_h1 = ctx_with("host-1", "alice", "ca", "");
        let alice_h2 = ctx_with("host-2", "alice", "ca", "");

        let client_h1 = src.identities.client_for(&alice_h1).unwrap();
        let client_h2 = src.identities.client_for(&alice_h2).unwrap();
        assert!(
            !Arc::ptr_eq(&client_h1.client, &client_h2.client),
            "same account/method from different hosts must get distinct \
             upstream clients"
        );

        // Same account + method + host, different x509 authority.
        let alice_ca_a = ctx_with("host-x", "alice", "x509", "Authority-A");
        let alice_ca_b = ctx_with("host-x", "alice", "x509", "Authority-B");

        let client_a = src.identities.client_for(&alice_ca_a).unwrap();
        let client_b = src.identities.client_for(&alice_ca_b).unwrap();
        assert!(
            !Arc::ptr_eq(&client_a.client, &client_b.client),
            "same account/method/host with different certificate \
             authorities must get distinct upstream clients"
        );

        // Fully identical identity must still pool-share.
        let client_h1_again = src.identities.client_for(&alice_h1).unwrap();
        assert!(
            Arc::ptr_eq(&client_h1.client, &client_h1_again.client),
            "an identical identity (account, method, host, authority) \
             must reuse the pooled upstream client"
        );
    }

    /// the upstream identity pool must be bounded. Pre-fix
    /// `upstream_pool` was a plain `HashMap`; a downstream client that
    /// varied `(account, method)` on every connection could grow it
    /// without limit. Post-fix the pool caps at `max_upstream_identities`
    /// and evicts the LRU entry.
    ///
    /// This test fails on main (pool.len() == 3 after 3 distinct
    /// identities with cap=2) and passes after fix (pool.len() == 2).
    #[tokio::test]
    async fn br_r7_gateway_credential_pool_bounded() {
        let src = make_source();
        // Cap the pool at 2 so the third identity triggers eviction.
        src.set_max_upstream_identities(2);

        let alice = make_ctx("h1", "alice", "ca");
        let bob = make_ctx("h2", "bob", "ca");
        let charlie = make_ctx("h3", "charlie", "ca");

        // Fill pool to cap; each lease ends at once, leaving both idle.
        drop(src.identities.client_for(&alice));
        drop(src.identities.client_for(&bob));
        assert_eq!(
            src.identities.pool.lock().slots.len(),
            2,
            "pool must hold exactly 2 entries after 2 distinct identities"
        );

        // Access alice to make it the most-recently used.
        drop(src.identities.client_for(&alice));

        // Third distinct identity: must evict LRU (bob), keeping alice + charlie.
        drop(src.identities.client_for(&charlie));
        let pool_len = src.identities.pool.lock().slots.len();
        assert_eq!(
            pool_len, 2,
            "pool must not exceed cap=2 after a third distinct identity; got {pool_len}"
        );

        assert_eq!(pooled(&src), ["alice", "charlie"], "bob is the LRU");
    }

    /// Regression: the reported upstream-identity cap must
    /// always reflect the cap actually enforced by the pool.
    /// Pre-fix `max_upstream_identities` was a `pub` field that
    /// `set_max_upstream_identities` never updated, so the reported
    /// value desynced from the real pool capacity. Post-fix
    /// the accessor reads the live pool cap directly.
    #[tokio::test]
    async fn mr_r6_max_upstream_identities_tracks_setter() {
        let src = make_source();
        // Default cap.
        assert_eq!(
            src.max_upstream_identities(),
            256,
            "default cap must be 256"
        );

        // After the setter the accessor must report the new cap, not
        // the stale default.
        src.set_max_upstream_identities(2);
        assert_eq!(
            src.max_upstream_identities(),
            2,
            "accessor must reflect the cap installed by set_max_upstream_identities"
        );

        // The accessor must agree with the actual pool eviction bound.
        assert_eq!(
            src.max_upstream_identities(),
            src.identities.pool.lock().max,
            "reported cap must equal upstream_pool capacity"
        );

        // The setter floors at 1; the accessor must reflect that too.
        src.set_max_upstream_identities(0);
        assert_eq!(
            src.max_upstream_identities(),
            1,
            "accessor must report the floored cap of 1"
        );
    }

    /// The accounts the pool holds.
    fn pooled(src: &GatewayChannelSource) -> Vec<String> {
        let mut held: Vec<String> = src
            .identities
            .pool
            .lock()
            .slots
            .keys()
            .map(|identity| identity.account.to_string())
            .collect();
        held.sort();
        held
    }

    /// A new identity at a full pool takes the slot of the least recently
    /// used idle identity, passing over an older one with a lease alive.
    #[tokio::test]
    async fn a_new_identity_evicts_the_least_recent_idle_identity_only() {
        let src = make_source();
        src.set_max_upstream_identities(2);
        let alice = src
            .identities
            .client_for(&make_ctx("h", "alice", "ca"))
            .unwrap();
        drop(src.identities.client_for(&make_ctx("h", "bob", "ca")));
        drop(
            src.identities
                .client_for(&make_ctx("h", "carol", "ca"))
                .unwrap(),
        );
        assert_eq!(pooled(&src), ["alice", "carol"]);
        let again = src
            .identities
            .client_for(&make_ctx("h", "alice", "ca"))
            .unwrap();
        assert!(Arc::ptr_eq(&alice.client, &again.client));
    }

    /// `src` with its users' connections counted by `users`.
    fn counted_by(mut src: GatewayChannelSource, users: &'static Users) -> GatewayChannelSource {
        src.identities = UpstreamIdentities::new(src.cache.clone(), users);
        src
    }

    fn leased(src: &GatewayChannelSource, account: &str) -> UpstreamLease {
        let user = make_ctx("h", account, "ca");
        src.identities.client_for(&user).unwrap()
    }

    /// An identity's client goes once its last request ended [`GONE_AFTER`]
    /// ago, not before, and not while a request or a PUT op of it is open.
    #[epics_base_rs::epics_test]
    async fn an_identity_is_gone_a_while_after_its_last_request() {
        let src = make_source();
        let _in_flight = leased(&src, "alice");
        let op = leased(&src, "bob").user().unwrap().put_ops.clone();
        let carol = leased(&src, "carol");
        let begun = Instant::now();
        while Instant::now() == begun {
            std::hint::spin_loop();
        }
        drop(carol);
        let sweep_gone_after = |since| {
            let at = epics_base_rs::runtime::time::deadline_after(since, GONE_AFTER);
            let gone = src.identities.pool.lock().sweep(at);
            close_evicted(gone);
            pooled(&src)
        };
        let ended = Instant::now();
        assert_eq!(sweep_gone_after(begun), ["alice", "bob", "carol"]);
        assert_eq!(sweep_gone_after(ended), ["alice", "bob"]);
        drop(op);
        assert_eq!(sweep_gone_after(ended), ["alice"]);
    }

    async fn all_gone(src: &GatewayChannelSource) {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !pooled(src).is_empty() {
            assert!(Instant::now() < deadline, "still held: {:?}", pooled(src));
            epics_base_rs::runtime::task::sleep(Duration::from_millis(2)).await;
        }
    }

    /// The pool is swept while it has an identity, again after it was empty.
    #[epics_base_rs::epics_test]
    async fn identities_gone_are_closed_without_another_request() {
        let src = make_source();
        src.identities.pool.lock().gone_after = Duration::from_millis(15);
        for _ in 0..2 {
            drop((leased(&src, "alice"), leased(&src, "bob")));
            all_gone(&src).await;
        }
    }

    /// At the connection limit, which all pools share, a user's op closes the
    /// client of the user idle the longest, passing over one without a
    /// connection. When every one is in use the op is refused, and none of an
    /// anonymous peer is. One user's ops to servers yet unknown count as one.
    #[epics_base_rs::epics_test]
    async fn a_user_over_the_connection_limit_takes_the_longest_idle_ones_or_is_refused() {
        static TWO: Users = Users::new(Descriptors::limited(|| Some(2)));
        let (one, other) = (
            counted_by(make_source(), &TWO),
            counted_by(make_source(), &TWO),
        );
        drop(leased(&other, "unconnected"));
        let (alice, bob) = (leased(&other, "alice"), leased(&one, "bob"));
        let alices = ["X", "Y", "Z"].map(|name| alice.room(name).unwrap());
        let _bobs = bob.room("X").unwrap();
        let carol = leased(&one, "carol");
        let refused = carol.room("X").err().expect("each connection is in use");
        assert!(
            refused.to_string().contains("no upstream connection"),
            "{refused}"
        );
        assert!(one.identities.anonymous().room("X").unwrap().is_none());

        // Counted still, as the connection her op would have made.
        std::mem::forget(alices);
        drop(alice);
        let _carols = carol.room("X").unwrap().expect("alice's");
        assert_eq!(pooled(&other), ["unconnected"]);
        assert_eq!(pooled(&one), ["bob", "carol"]);
        assert!(leased(&other, "dave").room("X").is_err());
    }

    /// The connection a user's client goes on making for an op that gave up
    /// counts until the client is closed: another user's op has it only then.
    #[epics_base_rs::epics_test]
    async fn a_connection_in_the_making_counts_after_its_op_gave_up() {
        use futures_util::future::{Either, select};
        static ONE: Users = Users::new(Descriptors::limited(|| Some(1)));
        // It takes the connection and never speaks.
        let server = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        server.set_nonblocking(true).unwrap();
        let src = counted_by(source_pinned_at(server.local_addr().unwrap()), &ONE);
        let (alice, bob) = (leased(&src, "alice"), leased(&src, "bob"));
        let dialed = async {
            loop {
                if let Ok((socket, _)) = server.accept() {
                    return socket;
                }
                epics_base_rs::runtime::task::sleep(Duration::from_millis(2)).await;
            }
        };
        let open = OpenPut::open(&alice, "X".to_owned(), None);
        let socket = match select(Box::pin(open), Box::pin(dialed)).await {
            Either::Left((opened, _)) => panic!("opened: {:?}", opened.err()),
            Either::Right((socket, _)) => socket,
        };
        assert!(bob.room("X").is_err(), "alice's is in the making");

        drop(alice);
        assert!(bob.room("X").unwrap().is_some());
        socket.set_nonblocking(true).unwrap();
        let mut said = [0; 512];
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !matches!(std::io::Read::read(&mut &socket, &mut said), Ok(0)) {
            assert!(Instant::now() < deadline, "alice's client is closed");
            epics_base_rs::runtime::task::sleep(Duration::from_millis(2)).await;
        }
    }

    /// A connection lost since it was counted is another user's to make,
    /// though its user has a request running and no sweep has come.
    #[epics_base_rs::epics_test]
    async fn a_lost_connection_is_given_to_another_user() {
        static ONE: Users = Users::new(Descriptors::limited(|| Some(1)));
        let src = counted_by(make_source(), &ONE);
        let (alice, bob) = (leased(&src, "alice"), leased(&src, "bob"));
        alice.room("X").unwrap().unwrap().ended();
        let lost = SocketAddr::from(([127, 0, 0, 1], 1));
        alice.user().unwrap().share.count(|| vec![lost]);
        assert!(bob.room("X").unwrap().is_some());
    }

    /// An op that failed leaves no connection in the making, one that timed
    /// out may.
    #[epics_base_rs::epics_test]
    async fn only_an_op_that_timed_out_leaves_its_connection_in_the_making() {
        static ONE: Users = Users::new(Descriptors::limited(|| Some(1)));
        let src = counted_by(make_source(), &ONE);
        let (alice, bob) = (leased(&src, "alice"), leased(&src, "bob"));
        let failing = |with: PvaError| alice.opened("X", async { Err::<(), _>(with) });
        failing(PvaError::Disconnected).await.unwrap_err();
        bob.room("X").unwrap().unwrap().ended();
        failing(PvaError::Timeout).await.unwrap_err();
        assert!(bob.room("X").is_err());
    }

    /// The PUT ops of a user on their way to one server count as the one
    /// connection they share, however many and whatever their PVs: another
    /// user's idle client is not closed for them, and neither that user's ops
    /// nor a third's are refused.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn ops_of_one_user_to_one_server_count_as_one_connection() {
        static THREE: Users = Users::new(Descriptors::limited(|| Some(3)));
        const LATE: [&str; 5] = ["LATE:0", "LATE:1", "LATE:2", "LATE:3", "LATE:4"];
        let (upstream, us, src) = late_ops(0);
        let src = counted_by(src, &THREE);
        for pv in LATE {
            let admitted = src.cache.admit_connection(pv, fact_budget::FACT_BUDGET);
            admitted.await.expect("the upstream has it");
        }
        let open = |user: &str, pv: &'static str| {
            let (src, ctx) = (src.clone(), make_ctx("h", user, "ca"));
            tokio::spawn(async move {
                let checked = check(&src, pv, &ctx).await;
                let opened = src.open_put(checked, double_desc(), ctx).await;
                opened.map(|op| op.expect("a session of its own"))
            })
        };
        drop(open("bob", "PV").await.unwrap().expect("bob's op"));
        let alices = LATE.map(|pv| open("alice", pv));
        upstream.asked_reaches(LATE.len()).await;
        assert_eq!(pooled(&src), ["alice", "bob"]);
        let _in_use = ["bob", "carol"].map(|user| leased(&src, user));
        drop(open("bob", "PV").await.unwrap().expect("bob's next op"));
        drop(open("carol", "PV").await.unwrap().expect("carol's op"));
        assert!(open("dave", "PV").await.unwrap().is_err(), "a fourth user");
        // The gateway has no channel to `PV` that tells its server.
        drop(open("bob", "PV").await.unwrap().expect("bob's third op"));

        upstream.answers.add_permits(LATE.len());
        for opened in alices {
            opened.await.unwrap().expect("each of alice's ops opens");
        }
        let of_alice = |account: &String| account == "alice";
        let accounts = upstream_accounts(&us);
        assert_eq!(accounts.iter().filter(|a| of_alice(a)).count(), 1);
    }

    /// A PUT op whose server restarted makes no connection of its own while
    /// other users have all there are: its next put is refused unmade, and the
    /// one after they left is made.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_op_whose_server_restarted_connects_only_when_there_is_room() {
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
        static ONE: Users = Users::new(Descriptors::limited(|| Some(1)));
        let held = named_port::HeldPort::tcp();
        let serve = || {
            let (source, pv) = (SharedSource::new(), SharedPV::build_mailbox());
            pv.open(double_desc().as_ref().clone(), nt_double(1.0).0)
                .unwrap();
            source.add("US:W", pv.clone());
            let config = PvaServerConfig {
                tcp_port: held.port,
                ..PvaServerConfig::isolated()
            };
            (PvaServer::start(Arc::new(source), config).unwrap(), pv)
        };
        let addr = SocketAddr::from(([127, 0, 0, 1], held.port));
        let src = counted_by(source_pinned_at(addr), &ONE);
        // No sweep counts the connections for bob.
        src.identities.pool.lock().gone_after = Duration::from_secs(3600);
        let (first, _) = serve();
        let ctx = make_ctx("h", "alice", "ca");
        let checked = check(&src, "US:W", &ctx).await;
        let opened = src.open_put(checked.clone(), double_desc(), ctx.clone());
        let mut op = opened.await.unwrap().expect("a session of its own");
        let (value, changed) = nt_double(5.0);
        let (_alice_in_use, bob) = (leased(&src, "alice"), leased(&src, "bob"));
        assert!(bob.room("US:W").is_err(), "alice has the connection");

        drop(first);
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let bobs = loop {
            match bob.room("US:W") {
                Ok(bobs) => break bobs,
                Err(e) => assert!(Instant::now() < deadline, "alice's is lost: {e}"),
            }
            epics_base_rs::runtime::task::sleep(Duration::from_millis(2)).await;
        };
        let (us, pv) = serve();
        let admitted = (src.cache).admit_connection("US:W", fact_budget::FACT_BUDGET);
        admitted.await.expect("the gateway finds the new server");
        let refused = op
            .put(checked.clone(), changed.clone(), &value, ctx.clone())
            .await
            .expect_err("a put without a connection");
        assert!(
            refused.to_string().contains("no upstream connection"),
            "{refused}"
        );
        assert!(!upstream_accounts(&us).contains(&"alice".to_owned()));
        assert_eq!(pv.current(), Some(nt_double(1.0).0));

        bobs.unwrap().ended();
        op.put(checked, changed, &value, ctx)
            .await
            .expect("alice's put once there is room");
        assert_eq!(pv.current(), Some(value));
    }

    /// Two users with one connection between them, whose clients close all the
    /// while: each put that was answered well reached the upstream once, in
    /// order and as its user's, and no other did.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn puts_while_clients_close_are_made_once_and_as_their_user() {
        static ONE: Users = Users::new(Descriptors::limited(|| Some(1)));
        let (upstream, _us, src) = late_ops(0);
        let src = counted_by(src, &ONE);
        src.identities.pool.lock().gone_after = Duration::from_millis(3);
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let putting = ["alice", "bob"].map(|user| {
            let src = src.clone();
            tokio::spawn(async move {
                let ctx = make_ctx("h", user, "ca");
                let checked = check(&src, "PV", &ctx).await;
                let mut made = Vec::new();
                let mut refused = 0;
                while made.len() < 60 {
                    assert!(Instant::now() < deadline, "{user} made {}", made.len());
                    let opened = src.open_put(checked.clone(), double_desc(), ctx.clone());
                    let Ok(Some(mut op)) = opened.await else {
                        refused += 1;
                        tokio::task::yield_now().await;
                        continue;
                    };
                    for _ in 0..3 {
                        let (value, changed) = nt_double((made.len() + refused) as f64);
                        match op.put(checked.clone(), changed, &value, ctx.clone()).await {
                            Ok(()) => made.push((user.to_string(), value)),
                            Err(_) => refused += 1,
                        }
                        // not-a-wait: pacing, so that clients expire between puts
                        tokio::time::sleep(Duration::from_millis(1)).await;
                    }
                }
                made
            })
        });
        for putting in putting {
            let made = putting.await.unwrap();
            let user = &made[0].0;
            let mut arrived = upstream.puts.lock().clone();
            arrived.retain(|(account, _)| account == user);
            assert_eq!(arrived, made);
        }
        all_gone(&src).await;
    }

    /// A user who left gives their upstream connection back, one with a PUT
    /// op open keeps it, and one who comes back has a new one.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_user_who_left_has_no_upstream_connection() {
        let (us, _pv) = writable_upstream("US:W");
        let src = source_pinned_at(us.tcp_addr());
        src.identities.pool.lock().gone_after = Duration::from_millis(60);
        let (_ds, client) = serve_downstream(src);
        let bob = client("bob");
        let mut bobs = bob.pvput_open("US:W", None).await.expect("bob's op");
        for _ in 0..2 {
            let (value, changed) = nt_double(5.0);
            let alice = client("alice");
            let mut op = alice.pvput_open("US:W", None).await.expect("alice's op");
            op.put(&value, &changed).await.expect("alice's put");
            assert!(upstream_accounts(&us).iter().any(|a| a == "alice"));
            drop(op);
            let deadline =
                epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while upstream_accounts(&us).iter().any(|a| a == "alice") {
                assert!(Instant::now() < deadline, "alice's connection is kept");
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert!(upstream_accounts(&us).iter().any(|a| a == "bob"));
            bobs.put(&value, &changed).await.expect("bob's put");
        }
    }

    /// A full pool whose every identity has a lease alive refuses a new
    /// identity at once and keeps the busy ones.
    #[tokio::test]
    async fn a_full_pool_of_leased_identities_refuses_a_new_one_at_once() {
        let src = make_source();
        src.set_max_upstream_identities(1);
        let _alice = src
            .identities
            .client_for(&make_ctx("h", "alice", "ca"))
            .unwrap();
        let refused = src
            .identities
            .client_for(&make_ctx("h", "carol", "ca"))
            .err()
            .expect("a new identity is refused");
        assert!(refused.to_string().contains("in flight"), "{refused}");
        assert_eq!(pooled(&src), ["alice"]);
    }

    /// Every peer without an account of its own, from any host, and every
    /// call without a peer share one client, which is not the gateway's own.
    /// It takes no slot of the pool, and neither a full pool nor a shrunk
    /// one replaces it.
    #[tokio::test]
    async fn anonymous_peers_share_one_client_that_is_not_the_gateways() {
        let src = make_source();
        let anonymous = src.identities.anonymous().client.clone();
        assert!(!Arc::ptr_eq(&anonymous, src.identities.cache.client()));
        for (host, account, method) in [
            ("h1", "anonymous", "anonymous"),
            ("h2", "", "anonymous"),
            ("h3", "", "ca"),
        ] {
            let peer = src
                .identities
                .client_for(&make_ctx(host, account, method))
                .unwrap();
            assert!(
                Arc::ptr_eq(&anonymous, &peer.client),
                "{host} {account} {method}"
            );
        }
        assert!(pooled(&src).is_empty());
        for account in ["alice", "bob"] {
            src.identities
                .client_for(&make_ctx("h", account, "ca"))
                .unwrap();
        }
        src.set_max_upstream_identities(1);
        assert_eq!(pooled(&src), ["bob"]);
        assert!(Arc::ptr_eq(&anonymous, &src.identities.anonymous().client));
    }

    /// An identity whose last lease ends is idle, and the next new identity
    /// takes its slot.
    #[tokio::test]
    async fn an_identity_whose_last_lease_ends_frees_its_slot() {
        let src = make_source();
        src.set_max_upstream_identities(1);
        let first = src
            .identities
            .client_for(&make_ctx("h", "alice", "ca"))
            .unwrap();
        let second = src
            .identities
            .client_for(&make_ctx("h", "alice", "ca"))
            .unwrap();
        drop(first);
        assert!(
            src.identities
                .client_for(&make_ctx("h", "carol", "ca"))
                .is_err()
        );
        drop(second);
        drop(
            src.identities
                .client_for(&make_ctx("h", "carol", "ca"))
                .unwrap(),
        );
        assert_eq!(pooled(&src), ["carol"]);
    }

    /// A pool shrunk below the identities with a lease alive keeps them
    /// until each one's last lease ends, then evicts it.
    #[tokio::test]
    async fn a_shrunk_pool_evicts_a_leased_identity_when_its_lease_ends() {
        let src = make_source();
        src.set_max_upstream_identities(3);
        let alice = src
            .identities
            .client_for(&make_ctx("h", "alice", "ca"))
            .unwrap();
        let bob = src
            .identities
            .client_for(&make_ctx("h", "bob", "ca"))
            .unwrap();
        drop(
            src.identities
                .client_for(&make_ctx("h", "carol", "ca"))
                .unwrap(),
        );
        src.set_max_upstream_identities(1);
        assert_eq!(pooled(&src), ["alice", "bob"]);
        drop(bob);
        assert_eq!(pooled(&src), ["alice"]);
        drop(alice);
        assert_eq!(pooled(&src), ["alice"]);
    }

    /// The searches' background work: what a SEARCH leaves undecided or
    /// unheld goes on by name on the gateway's own lane and tasks, whatever
    /// becomes of the SEARCH, and the next SEARCH is answered from it.
    #[cfg(tokio_backend)]
    mod by_name {
        use super::*;
        use epics_pva_rs::pvdata::{ScalarType, ScalarValue};
        use epics_pva_rs::server_native::{MonitorStream, PvaServer, PvaServerConfig};
        use proptest::prelude::*;
        use std::collections::{BTreeMap, BTreeSet};

        const NAMES: [&str; 6] = ["US:0", "US:1", "US:2", "US:3", "US:4", "US:5"];
        const PVLIST: &str = "US:[0-3] ALLOW\nUS:1 DENY FROM 127.0.0.2\n";

        fn admitted(name: &str) -> bool {
            matches!(name, "US:0" | "US:1" | "US:2" | "US:3")
        }

        /// Whether [`PVLIST`] admits `name` to requester `r`.
        fn admitted_to(name: &str, r: usize) -> bool {
            admitted(name) && !(name == "US:1" && r == 1)
        }

        fn served(name: &str) -> bool {
            matches!(name, "US:0" | "US:1" | "US:4")
        }

        /// What a SEARCH of `name` from requester `r` finds once the work its
        /// searches left is done and an admitted requester searched it.
        fn found(name: &str, r: usize) -> bool {
            admitted_to(name, r) && served(name)
        }

        fn requester(r: usize) -> SocketAddr {
            SocketAddr::from(([127, 0, 0, 1 + r as u8], 5076))
        }

        /// An upstream serving [`served`] names, counting the channels each
        /// name's CREATE_CHANNELs opened.
        #[derive(Default)]
        struct Upstream {
            creates: Mutex<HashMap<String, usize>>,
        }

        impl ChannelSource for Upstream {
            fn list_pvs(&self) -> Vec<epics_base_rs::types::RecordName> {
                Vec::new()
            }
            async fn has_pv(&self, name: &[u8]) -> bool {
                std::str::from_utf8(name).is_ok_and(served)
            }
            fn notify_channel_open(&self, name: &[u8], _: &ChannelContext, _: &ChannelControl) {
                let name = String::from_utf8_lossy(name).into_owned();
                *self.creates.lock().entry(name).or_default() += 1;
            }
            async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
                Some(FieldDesc::Scalar(ScalarType::Double))
            }
            async fn get_value(&self, _: &[u8]) -> Option<PvField> {
                Some(PvField::Scalar(ScalarValue::Double(1.0)))
            }
            async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
                Err(OpError::denied("read-only fixture"))
            }
            async fn is_writable(&self, _: &[u8]) -> bool {
                false
            }
            async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
                None
            }
        }

        /// A gateway source over a fresh [`Upstream`] enforcing [`PVLIST`].
        async fn gateway() -> (GatewayChannelSource, Arc<Upstream>, PvaServer) {
            let upstream = Arc::new(Upstream::default());
            let server = PvaServer::start(upstream.clone(), PvaServerConfig::isolated()).unwrap();
            let src = source_pinned_at(server.tcp_addr());
            let mut list =
                crate::pvlist::parse_pvlist(PVLIST, crate::pva_gateway::policy::PVLIST_SYNTAX)
                    .unwrap();
            list.resolve_hosts().await.unwrap();
            src.set_pvlist(Some(Arc::new(list)));
            (src, upstream, server)
        }

        /// What the model knows of the searches made so far.
        #[derive(Default)]
        struct Searches {
            /// Each name searched, with the requester of its first SEARCH.
            first: BTreeMap<&'static str, usize>,
            /// The names the pvlist has decided: searched before work the
            /// searches left was last waited out.
            decided: BTreeSet<&'static str>,
            /// The names a requester they are admitted to searched: each held
            /// once the work its SEARCH left is done, by that SEARCH itself
            /// once the name is decided.
            asked: BTreeSet<&'static str>,
        }

        impl Searches {
            fn note(&mut self, name: &'static str, r: usize) {
                self.first.entry(name).or_insert(r);
                if admitted_to(name, r) {
                    self.asked.insert(name);
                }
            }

            /// The work the searches left was waited out: every name searched
            /// is decided.
            fn settled(&mut self) {
                self.decided.extend(self.first.keys().copied());
            }
        }

        /// The list `src` enforces.
        fn list_of(src: &GatewayChannelSource) -> Arc<PvList> {
            let access = src.policy.access.load();
            access.map().list.clone().expect("the model's pvlist")
        }

        /// SEARCH every name searched so far from every requester, each
        /// answer found only where the model finds it.
        fn probe(src: &GatewayChannelSource, searches: &mut Searches) -> Result<(), TestCaseError> {
            let names: Vec<&'static str> = searches.first.keys().copied().collect();
            for name in names {
                for r in 0..2 {
                    let answer = claimed(src, name.as_bytes(), requester(r));
                    prop_assert!(!answer || found(name, r), "{} found for {}", name, r);
                    searches.note(name, r);
                    prop_assert!(
                        !(searches.decided.contains(name) && admitted_to(name, r))
                            || src.cache.held_up(name).is_some(),
                        "{} not held when its SEARCH answered",
                        name
                    );
                }
            }
            Ok(())
        }

        /// Once the work is done, the cache holds exactly the names an
        /// admitted requester asked for.
        fn held_within(
            src: &GatewayChannelSource,
            searches: &Searches,
        ) -> Result<(), TestCaseError> {
            for name in NAMES {
                prop_assert_eq!(
                    src.cache.held_up(name).is_some(),
                    searches.asked.contains(name),
                    "{} held",
                    name
                );
            }
            Ok(())
        }

        /// Until the work the searches left is done: every name searched
        /// decided and no search waiting, every name an admitted requester
        /// asked for held, and every held served name connected.
        async fn settle(src: &GatewayChannelSource, searches: &mut Searches) {
            let list = list_of(src);
            let done = || {
                SearchLane::pva_gateway().waiting() == 0
                    && searches
                        .first
                        .keys()
                        .all(|name| list.decided(name.as_bytes(), None).is_some())
                    && searches
                        .asked
                        .iter()
                        .all(|name| src.cache.held_up(name).is_some())
                    && NAMES
                        .iter()
                        .all(|name| src.cache.held_up(name) != Some(false) || !served(name))
            };
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
                while !done() {
                    tokio::task::yield_now().await;
                }
            })
            .await
            .expect("the searches' background work ends");
            searches.settled();
        }

        /// SEARCH rounds of (name, requester), each followed or not by
        /// waiting out the work they left.
        type Rounds = Vec<(Vec<(usize, usize)>, bool)>;

        fn rounds() -> impl Strategy<Value = Rounds> {
            proptest::collection::vec(
                (
                    proptest::collection::vec((0..NAMES.len(), 0..2usize), 1..8),
                    any::<bool>(),
                ),
                1..6,
            )
        }

        /// Settle, check what is held, then SEARCH every name from every
        /// requester and settle again: every name searched is then held if
        /// any requester is admitted to it.
        async fn settle_and_probe(
            src: &GatewayChannelSource,
            searches: &mut Searches,
        ) -> Result<(), TestCaseError> {
            settle(src, searches).await;
            held_within(src, searches)?;
            probe(src, searches)?;
            settle(src, searches).await;
            Ok(())
        }

        /// Every SEARCH is answered on its first poll and dropped. None finds
        /// a name before its first SEARCH, nor one the model refuses its
        /// requester, and none holds a name for a requester the pvlist
        /// refuses it. Once the work is done and every requester searched,
        /// every searched name is found for exactly the requesters the model
        /// finds it for. The first round, all of whose names are undecided,
        /// holds nothing and leaves one match per name and host waiting, one
        /// turn on the lane, and each served admitted name searched is
        /// created upstream once.
        fn check(rt: &tokio::runtime::Runtime, rounds: &Rounds) -> Result<(), TestCaseError> {
            rt.block_on(async {
                let (src, upstream, _server) = gateway().await;
                let mut searches = Searches::default();
                let mut lane = Some(MatchLane::pva_gateway().hold());
                for (round, settled) in rounds {
                    for &(n, r) in round {
                        let name = NAMES[n];
                        let answer = claimed(&src, name.as_bytes(), requester(r));
                        prop_assert!(!answer || found(name, r), "{} found for {}", name, r);
                        prop_assert!(
                            !answer || searches.first.contains_key(name),
                            "{} found by its first SEARCH",
                            name
                        );
                        searches.note(name, r);
                    }
                    if let Some(held) = lane.take() {
                        let asked: BTreeSet<_> = round.iter().copied().collect();
                        prop_assert_eq!(held.waiting(), 1, "turns on the lane");
                        prop_assert_eq!(
                            SearchLane::pva_gateway().waiting(),
                            asked.len(),
                            "matches waiting"
                        );
                        prop_assert_eq!(src.cache.entry_count().await, 0, "held channels");
                    }
                    if *settled {
                        settle_and_probe(&src, &mut searches).await?;
                        for &name in searches.first.keys() {
                            for r in 0..2 {
                                let answer = claimed(&src, name.as_bytes(), requester(r));
                                prop_assert_eq!(answer, found(name, r), "{} for {}", name, r);
                            }
                        }
                    }
                }
                settle_and_probe(&src, &mut searches).await?;
                let creates = upstream.creates.lock().clone();
                for name in NAMES {
                    let once = usize::from(
                        searches.first.contains_key(name) && admitted(name) && served(name),
                    );
                    prop_assert_eq!(
                        creates.get(name).copied().unwrap_or(0),
                        once,
                        "{} created",
                        name
                    );
                }
                prop_assert_eq!(
                    src.cache.entry_count().await,
                    searches.first.keys().filter(|name| admitted(name)).count(),
                    "held channels"
                );
                Ok(())
            })
        }

        #[cfg(tokio_backend)]
        #[test]
        fn searches_follow_the_model() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            let rt = tokio::runtime::Builder::new_multi_thread()
                .worker_threads(2)
                .enable_all()
                .build()
                .unwrap();
            proptest::test_runner::TestRunner::new(ProptestConfig::with_cases(32))
                .run(&rounds(), |rounds| check(&rt, &rounds))
                .unwrap();
        }

        /// A SEARCH from a requester a `DENY FROM` refuses holds nothing
        /// upstream for the name, though the pvlist admits it to others; a
        /// SEARCH from one it admits holds and finds it.
        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
        async fn a_refused_requester_holds_nothing_upstream() {
            let (src, upstream, _server) = gateway().await;
            let mut searches = Searches::default();
            assert!(!claimed(&src, b"US:1", requester(1)));
            searches.note("US:1", 1);
            settle(&src, &mut searches).await;
            assert_eq!(src.cache.held_up("US:1"), None);
            assert_eq!(src.cache.entry_count().await, 0);
            assert!(found_by_searching(&src, b"US:1", requester(0)).await);
            assert_eq!(upstream.creates.lock().get("US:1"), Some(&1));
        }

        /// One SEARCH round, which the gateway server answers "not found" and
        /// drops, leaves its name matched and its upstream channel held: one
        /// retry, once that channel connected, is answered from it, and the
        /// upstream sees one CREATE_CHANNEL.
        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
        async fn one_search_round_and_one_retry_find_a_name() {
            let (src, upstream, _server) = gateway().await;
            let src = Arc::new(src);
            let gateway = PvaServer::start(src.clone(), PvaServerConfig::isolated()).unwrap();
            let sock = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
            let port = gateway.config().udp_port;
            assert!(!search_claims(&sock, port, 1, "US:0").await);
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
                while src.cache.held_up("US:0") != Some(true) {
                    tokio::task::yield_now().await;
                }
            })
            .await
            .expect("the first SEARCH's match held and connected its upstream channel");
            assert!(search_claims(&sock, port, 2, "US:0").await);
            assert_eq!(upstream.creates.lock().get("US:0"), Some(&1));
        }
    }

    use epics_pva_rs::proto::{BitSet, ByteOrder};
    use epics_pva_rs::pvdata::encode::decode_pv_field_with_bitset;
    use epics_pva_rs::pvdata::{ScalarType, ScalarValue};

    async fn next_value(
        rx: &mut MonitorRing<epics_pva_rs::server_native::MonitorUpdate>,
    ) -> Option<epics_pva_rs::server_native::MonitorUpdate> {
        loop {
            let u = rx.recv().await?;
            if !u.rights_changed {
                return Some(u);
            }
        }
    }

    async fn next_raw_value(
        rx: &mut MonitorRing<epics_pva_rs::server_native::RawMonitorEvent>,
    ) -> Option<epics_pva_rs::server_native::RawMonitorEvent> {
        loop {
            let ev = rx.recv().await?;
            if !ev.rights_changed {
                return Some(ev);
            }
        }
    }

    /// A downstream monitor never delivers an update older than, or equal
    /// to, one it already delivered. A slow consumer leaves both monitors'
    /// one-deep queues squashing; each stream must stay strictly increasing
    /// across a squash, and end on the newest value.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_lagging_subscriber_receives_strictly_increasing_updates() {
        const N: usize = 200;
        let src = make_source();
        src.cache.insert_test_entry("ORD:PV").await;
        let desc = FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        };
        let desc = Arc::new(desc);
        let frame = |v: f64| {
            let mut s = epics_pva_rs::pvdata::PvStructure::new("epics:nt/NTScalar:1.0");
            s.fields
                .push(("value".into(), PvField::Scalar(ScalarValue::Double(v))));
            let mut changed = BitSet::new();
            changed.set(1);
            let mut body = Vec::new();
            changed.write_into(ByteOrder::Little, &mut body);
            epics_pva_rs::pvdata::encode::encode_pv_field_with_bitset(
                &PvField::Structure(s),
                &desc,
                &changed,
                0,
                ByteOrder::Little,
                &mut body,
            )
            .unwrap();
            bytes::Bytes::from(body)
        };
        let value_of = |v: &PvField| match v {
            PvField::Structure(s) => match s.get_field("value") {
                Some(PvField::Scalar(ScalarValue::Double(d))) => *d,
                other => panic!("unexpected value {other:?}"),
            },
            other => panic!("unexpected value {other:?}"),
        };
        src.cache
            .test_publish_frame("ORD:PV", &desc, frame(0.0), ByteOrder::Little)
            .await;
        let (_, mut cooked) = src
            .subscribe_inner(src.cache.clone(), "ORD:PV", None, 1, Some)
            .await
            .expect("cooked open")
            .expect("cooked subscribe");
        let (_, mut raw) = src
            .subscribe_raw_inner(src.cache.clone(), "ORD:PV", None, 1)
            .await
            .expect("raw open")
            .expect("raw subscribe");
        for i in 1..=N {
            src.cache
                .test_publish_frame("ORD:PV", &desc, frame(i as f64), ByteOrder::Little)
                .await;
        }

        let raw_value = |ev: &epics_pva_rs::server_native::RawMonitorEvent| {
            let mut cur = std::io::Cursor::new(&ev.body_bytes[..]);
            let changed = BitSet::decode(&mut cur, ev.byte_order).expect("changed");
            let v = decode_pv_field_with_bitset(&desc, &changed, 0, &mut cur, ev.byte_order)
                .expect("raw body decodes");
            value_of(&v)
        };
        let newest = N as f64;
        let cooked_seen = fact_budget::barrier::until_async(
            "cooked: the newest value never arrived",
            |_| false,
            |v: &f64| *v == newest,
            async |remaining| {
                let u = tokio::time::timeout(remaining, next_value(&mut cooked))
                    .await
                    .ok()??;
                Some(value_of(&u.value))
            },
        )
        .await;
        let raw_seen = fact_budget::barrier::until_async(
            "raw: the newest value never arrived",
            |_| false,
            |v: &f64| *v == newest,
            async |remaining| {
                let ev = tokio::time::timeout(remaining, next_raw_value(&mut raw))
                    .await
                    .ok()??;
                Some(raw_value(&ev))
            },
        )
        .await;
        // One more post is the barrier for a stale update behind the newest:
        // each stream delivers in order, so one would arrive before it.
        let last = newest + 1.0;
        src.cache
            .test_publish_frame("ORD:PV", &desc, frame(last), ByteOrder::Little)
            .await;
        fact_budget::barrier::until_async(
            "cooked: a stale update followed the newest",
            |v: &f64| *v != last,
            |v: &f64| *v == last,
            async |remaining| {
                let u = tokio::time::timeout(remaining, next_value(&mut cooked))
                    .await
                    .ok()??;
                Some(value_of(&u.value))
            },
        )
        .await;
        fact_budget::barrier::until_async(
            "raw: a stale update followed the newest",
            |v: &f64| *v != last,
            |v: &f64| *v == last,
            async |remaining| {
                let ev = tokio::time::timeout(remaining, next_raw_value(&mut raw))
                    .await
                    .ok()??;
                Some(raw_value(&ev))
            },
        )
        .await;
        for (stream, seen) in [("cooked", &cooked_seen), ("raw", &raw_seen)] {
            assert!(
                seen.len() < N,
                "{stream}: the slow consumer must have squashed: {seen:?}"
            );
            assert!(
                seen.windows(2).all(|w| w[0] < w[1]),
                "{stream}: an update older than, or equal to, one already delivered: {seen:?}"
            );
            assert_eq!(seen.last(), Some(&(N as f64)), "{stream}: {seen:?}");
        }
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): checked to pass on the exec backend under
    // `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p epics-bridge-rs
    // --features pva-gateway`.
    /// A monitor whose open is cancelled while it waits on its upstream INIT
    /// gives back its subscriber slot, on the decoded and the raw path alike.
    #[tokio::test]
    async fn a_monitor_cancelled_during_its_lookup_gives_back_its_slot() {
        let src = make_source();
        for raw in [false, true] {
            src.cache.insert_unanswered_test_entry("Q:PV").await;
            let mut open = Box::pin(async {
                if raw {
                    src.subscribe_raw(b"Q:PV").await.map(drop)
                } else {
                    src.subscribe(b"Q:PV").await.map(drop)
                }
            });
            let deadline =
                epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while src.cache.init_waiters("Q:PV").await == 0 {
                std::future::poll_fn(|cx| {
                    let polled = std::future::Future::poll(open.as_mut(), cx);
                    assert!(
                        polled.is_pending(),
                        "the open waits on the INIT (raw {raw})"
                    );
                    std::task::Poll::Ready(())
                })
                .await;
                assert!(
                    Instant::now() < deadline,
                    "the open never waited on the INIT (raw {raw})"
                );
                epics_base_rs::runtime::task::yield_now().await;
            }
            drop(open);
            assert_eq!(src.live_subscribers(), 0, "raw {raw}");
        }
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): checked to pass on the exec backend under
    // `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p epics-bridge-rs
    // --features pva-gateway`.
    /// A monitor closing while another is refused at the cap leaves its
    /// place to the next: the refused one never takes a place of its own.
    #[tokio::test]
    async fn a_monitor_refused_at_the_cap_holds_no_place_in_it() {
        use tracing_subscriber::layer::SubscriberExt;
        struct OnEvent(Box<dyn Fn() + Send + Sync>);
        impl<S: tracing::Subscriber> tracing_subscriber::Layer<S> for OnEvent {
            fn on_event(
                &self,
                _: &tracing::Event<'_>,
                _: tracing_subscriber::layer::Context<'_, S>,
            ) {
                (self.0)();
            }
        }
        let mut src = make_source();
        src.max_subscribers = 1;
        let src = Arc::new(src);
        let open = Arc::new(parking_lot::Mutex::new(src.subscriber_slot("A")));
        assert!(open.lock().is_some(), "the first monitor takes the place");
        let next = Arc::new(parking_lot::Mutex::new(None));
        let close_then_open = {
            let (src, open, next) = (src.clone(), open.clone(), next.clone());
            move || {
                if open.lock().take().is_some() {
                    let admitted = src.subscriber_slot("C").is_some();
                    *next.lock() = Some(admitted);
                }
            }
        };
        let refused = tracing::subscriber::with_default(
            tracing_subscriber::registry().with(OnEvent(Box::new(close_then_open))),
            || src.subscriber_slot("B"),
        );
        assert!(
            refused.is_none(),
            "the second monitor is refused at the cap"
        );
        assert_eq!(
            *next.lock(),
            Some(true),
            "a monitor opened after the first closed, during the refusal, is admitted"
        );
        assert_eq!(src.live_subscribers(), 0);
    }
}
