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
use std::collections::HashMap;
use std::hash::Hash;
use std::net::SocketAddr;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use arc_swap::ArcSwapOption;
use parking_lot::Mutex;

use epics_base_rs::runtime::task::Reactor;
use epics_base_rs::server::access_security::AccessSecurityConfig;
// `AccessLevel` is referenced only by the `#[cfg(test)]` `acl_level`
// introspection helper, so the import is gated to match.
#[cfg(test)]
use epics_base_rs::server::access_security::AccessLevel;
use epics_pva_rs::client::{AssertedIdentity, MarkedRead, PvaClient};
use epics_pva_rs::client_native::ops_v2::PutError;
use epics_pva_rs::error::PvaError;
use epics_pva_rs::pvdata::{FieldDesc, PvField, RpcReply};
use epics_pva_rs::server::native_source::AcfCell;
use epics_pva_rs::server_native::source::{
    AccessChecked, ChannelContext, ChannelControl, ChannelSource, MonitorStream, OpError, PutSink,
    SourceRead,
};

use super::channel_cache::{AbortOnDrop, ChannelCache, Delivery};
use super::error::GwError;
use crate::acf_inp::{InpClient, PolicyPublisher};
use crate::match_lane::MatchLane;
use crate::putlog::PutLog;
use crate::pvlist::{PolicyHost, PvList, PvListMatch};
use epics_pva_rs::server_native::{MonitorRing, SquashTail};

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

/// Raw upstream MONITOR DATA body bytes flowing through the
/// per-entry broadcast channel. `body` is the wire-format
/// `changed | value | overrun` triplet refcount-shared via `Bytes`.
#[derive(Debug, Clone)]
pub struct RawEvent {
    pub body: bytes::Bytes,
    pub byte_order: epics_pva_rs::proto::ByteOrder,
    /// when set, this event signals an upstream descriptor
    /// change. The body is meaningless under the downstream's
    /// original INIT descriptor — the downstream wire layer must
    /// emit `MONITOR FINISH` rather than forwarding the body bytes,
    /// because they were encoded for the new (incompatible)
    /// upstream descriptor.
    pub type_changed: bool,
    /// When set, this event is a rights-change marker
    /// ([`epics_pva_rs::server_native::RawMonitorEvent::rights_changed`]);
    /// the body is meaningless.
    pub rights_changed: bool,
    /// The introspection `body` is encoded against; `None` on a boundary.
    pub intro: Option<Arc<FieldDesc>>,
}

/// The frame a subscriber gets after the gateway fanout dropped events under
/// its OWN backpressure (a tokio `broadcast::Lagged`) — a **re-frame** of the
/// channel's merged snapshot, never the next delta.
///
/// pva2pva does not forward a delta across a downstream overflow. The
/// `MonitorUser` enters overflow and folds every dropped event into one
/// coalesced element (`moncache.cpp:156-174`):
///
/// ```text
/// overrun |= lastelem->overrun            // upstream overflows
/// overrun |= changed & lastelem->changed  // downstream overflows
/// changed |= lastelem->changed            // ACCUMULATE the changed bits
/// value.copyUnchecked(lastelem->value, lastelem->changed)
/// ```
///
/// The changed BITS accumulate and the VALUES come from the merged element,
/// so a transition that happened only in a dropped event — an alarm going
/// MAJOR — still reaches the client. Forwarding the next event's delta
/// unchanged loses exactly that: the next event marks only ITS OWN leaves, and
/// on the raw path carries only its own bytes, so the alarm transition is gone
/// from the wire for good.
///
/// The broadcast ring has overwritten the dropped events, so their individual
/// changed bitsets are unrecoverable — but their EFFECT is not: the channel
/// cache's `latest` is the merge of every upstream event
/// ([`crate::pva_gateway::channel_cache::UpstreamEntry::snapshot`], the same whole-structure element a monitor seed
/// is built from). Re-framing from it delivers every accumulated value with
/// every leaf marked changed — a superset of pva2pva's accumulated bitset, and
/// the same values. No transition can be lost, and the subscriber needs no
/// "next delta is special" state to carry the loss forward.
///
/// The overrun bitset flags every leaf: after a drop, any leaf may have taken
/// an intermediate value the subscriber never saw. That is pva2pva's
/// `overrun |= changed & lastelem->changed` under a full changed set, and the
/// conservative direction — it can over-report "you may have missed a value",
/// never hide a real loss.
fn reframe_raw_body_after_lag(
    value: &PvField,
    desc: &FieldDesc,
    order: epics_pva_rs::proto::ByteOrder,
) -> Option<bytes::Bytes> {
    use epics_pva_rs::proto::BitSet;
    // pva2pva's "all changed" is the root bit (`elem->changedBitSet->set(0)`,
    // moncache.cpp:304-312). Our encoder cannot emit bit 0 (it trims to leaves,
    // as pvxs's `Value::mark` does), so the decodable equivalent is the
    // canonical FULL leaf set — the identical rule `SourceRead { marked: None }`
    // frames a seed with. Select every bit, canonicalise to the leaves.
    let mut all = BitSet::new();
    for b in 0..desc.total_bits() {
        all.set(b);
    }
    let changed = epics_pva_rs::pvdata::encode::canonical_changed_bitset(desc, &all);
    if changed.is_empty() {
        return None;
    }
    let mut body = Vec::new();
    changed.write_into(order, &mut body);
    epics_pva_rs::pvdata::encode::encode_pv_field_with_bitset(
        value, desc, &changed, 0, order, &mut body,
    );
    // overrun == changed: every leaf of the re-framed structure may have had an
    // unobserved intermediate value across the dropped range.
    changed.write_into(order, &mut body);
    Some(bytes::Bytes::from(body))
}

/// Lost-leaf paths to record in a cooked [`epics_pva_rs::server_native::source::MonitorUpdate::overrun`] after a
/// fanout broadcast lag — the port's own loss accounting, mirroring pva2pva
/// unioning the surviving element's changed leaves into the overrun bitset on
/// downstream overflow (`overrun |= changed & lastelem->changed`,
/// epics-base/modules/pva2pva/p2pApp/moncache.cpp:160-168). The cooked gateway
/// fanout re-encodes the whole value (changed = full selection mask) on every
/// event, so a dropped intermediate may have moved any leaf; the surviving
/// snapshot's changed leaves are therefore the value's own leaves, named here
/// as top-level fields. A non-structure value (no gateway PV produces one)
/// reports no overrun.
///
/// Unlike `reframe_raw_body_after_lag`, which writes into the raw body the
/// forwarder puts on the wire, this set stays SERVER-SIDE: every cooked MONITOR
/// DATA frame ends in a hard-empty overrun bitset, as pvxs's does
/// (`servermon.cpp:174-176`). See `MonitorUpdate::overrun`.
fn value_overrun_paths(value: &PvField) -> Vec<String> {
    match value {
        PvField::Structure(s) => s.fields.iter().map(|(k, _)| k.clone()).collect(),
        _ => Vec::new(),
    }
}

/// The ASG and ASL the gateway's ACF check uses for `name`. With no pvlist,
/// and for a name the pvlist refuses, that is p4p's implicit `.* ALLOW`: the
/// `DEFAULT` group at the pvlist's default level.
fn asg_asl(pvlist: Option<&PvList>, name: &[u8]) -> (String, u8) {
    let m = pvlist
        .and_then(|list| list.match_name(name))
        .unwrap_or_else(|| PvListMatch {
            resolved_name: name.into(),
            asg: None,
            asl: super::policy::PVLIST_SYNTAX.default_asl,
            is_alias: false,
        });
    let asl = m.asl.clamp(0, u8::MAX.into()) as u8;
    (m.asg.unwrap_or_else(|| "DEFAULT".to_string()), asl)
}

/// identity key for the per-credential upstream `PvaClient` pool.
///
/// Every field that the gateway forwards into the asserted upstream
/// identity must be part of this key. `UpstreamIdentities::client_for` builds the
/// upstream client from `account` + `host` and records `method` +
/// `authority` in the `AssertedIdentity`. Keying only on
/// `(account, method)` let two downstream peers with the same account
/// and method but different `host` / `authority` share the first
/// peer's upstream client — the upstream IOC would then see stale host /
/// certificate-authority data for audit and ACF.
///
/// Invariant: a pool entry is reused for a `ChannelContext` only when
/// every upstream-identity field matches. Adding a new identity field
/// to the asserted upstream credential MUST add it here too.
#[derive(Clone, PartialEq, Eq, Hash, Debug)]
struct UpstreamIdentityKey {
    account: epics_base_rs::types::PvString,
    method: String,
    host: String,
    authority: String,
}

impl UpstreamIdentityKey {
    fn from_ctx(ctx: &ChannelContext) -> Self {
        Self {
            account: ctx.creds.account.clone(),
            method: ctx.creds.method.clone(),
            host: ctx.creds.host.clone(),
            authority: ctx.creds.authority.clone(),
        }
    }
}

/// One identity's upstream client, and the token each lease of it holds.
struct IdentitySlot {
    client: Arc<PvaClient>,
    in_flight: Arc<()>,
    used: Instant,
}

impl IdentitySlot {
    fn idle(&self) -> bool {
        Arc::strong_count(&self.in_flight) == 1
    }
}

/// At most `max` identity clients. A new identity takes the slot of the
/// least recently used idle one; a slot with a lease alive is never
/// evicted, so a pool whose every slot is leased admits no new identity.
///
/// Bounds remote-controllable resource growth: a downstream client that
/// presents distinct identity keys on every connection can force at most
/// `max` upstream connections rather than an unlimited number.
struct IdentityPool {
    slots: HashMap<UpstreamIdentityKey, IdentitySlot>,
    max: usize,
}

impl IdentityPool {
    fn new(max: usize) -> Self {
        Self {
            slots: HashMap::new(),
            max: max.max(1),
        }
    }

    /// Evict idle slots, least recently used first, until fewer than
    /// `below` remain, moving their clients to `evicted`. False when the
    /// leased slots alone are that many.
    fn evict_idle(&mut self, below: usize, evicted: &mut Vec<Arc<PvaClient>>) -> bool {
        while self.slots.len() >= below {
            let Some(lru) = self
                .slots
                .iter()
                .filter(|(_, slot)| slot.idle())
                .min_by_key(|(_, slot)| slot.used)
                .map(|(key, _)| key.clone())
            else {
                return false;
            };
            evicted.extend(self.slots.remove(&lru).map(|slot| slot.client));
        }
        true
    }

    /// The idle slots over `max`.
    fn trim(&mut self) -> Vec<Arc<PvaClient>> {
        let mut evicted = Vec::new();
        self.evict_idle(self.max + 1, &mut evicted);
        evicted
    }
}

fn close_evicted(evicted: Vec<Arc<PvaClient>>) {
    for client in evicted {
        client.close();
    }
}

/// One request's use of an upstream client, held while the request is in
/// flight. A lease of a pooled identity keeps that identity's slot from
/// eviction, so no request is ended by another identity's arrival.
struct UpstreamLease {
    client: Arc<PvaClient>,
    /// The slot's token and its pool; `None` for the gateway's own client.
    slot: Option<(Arc<()>, Arc<Mutex<IdentityPool>>)>,
}

impl std::ops::Deref for UpstreamLease {
    type Target = PvaClient;

    fn deref(&self) -> &PvaClient {
        &self.client
    }
}

impl Drop for UpstreamLease {
    /// A slot left over `max` by a shrink goes when its last lease ends.
    fn drop(&mut self) {
        if let Some((in_flight, pool)) = self.slot.take() {
            drop(in_flight);
            let evicted = pool.lock().trim();
            close_evicted(evicted);
        }
    }
}

/// The per-identity upstream clients PUTs and RPCs go through, at most the
/// pool's capacity of them. The pool is their only owner and closes a
/// client only once it evicts it, which it does only to an idle one: a
/// PUT op whose session that ends reopens through the pool.
#[derive(Clone)]
struct UpstreamIdentities {
    /// The gateway's own client, which every identity client derives from
    /// and which anonymous peers use.
    base: Arc<PvaClient>,
    pool: Arc<Mutex<IdentityPool>>,
}

impl UpstreamIdentities {
    fn new(base: Arc<PvaClient>) -> Self {
        Self {
            base,
            pool: Arc::new(Mutex::new(IdentityPool::new(256))),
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

    /// Look up (or lazily build) the upstream client a PUT or RPC from
    /// these downstream credentials goes through. Each identity gets its
    /// own connection so the upstream ACF checks writes against the real
    /// user; reads, GETs and monitors use the shared cache under the
    /// gateway's own identity instead. Empty/anonymous credentials fall
    /// through to the cache's shared client (no new connection allocated).
    ///
    /// the pvAccess CONNECTION_VALIDATION handshake carries
    /// only the `ca` / `anonymous` auth methods, and the `ca`
    /// credential carries solely `user` + `host` (pvxs
    /// `clientconn.cpp:217-305` — `handle_CONNECTION_VALIDATION`
    /// selects only `"ca"` / `"anonymous"`; the `ca` cred sets only
    /// `cred["user"]` and `cred["host"]`). There is no wire method
    /// that forwards an `x509` downstream method or its certificate
    /// `AUTHORITY` upstream, so a PVA-to-PVA gateway *cannot* be
    /// transparent for non-`ca` methods — it converts the downstream
    /// identity into a CA-style assertion.
    ///
    /// To make that conversion explicit rather than silently
    /// indistinguishable from a first-party `ca` login, the upstream
    /// client is built with [`AssertedIdentity`] recording the real
    /// downstream `method` + certificate `authority`, and a non-`ca`
    /// downstream method is logged at `info` so the gateway's
    /// identity-assertion trust boundary is visible in audit output.
    ///
    /// A new identity at a full pool whose every identity has a request in
    /// flight is refused at once.
    fn client_for(&self, ctx: &ChannelContext) -> Result<UpstreamLease, OpError> {
        if ctx.creds.account.is_empty() || ctx.creds.method == "anonymous" {
            return Ok(UpstreamLease {
                client: self.base.clone(),
                slot: None,
            });
        }
        let key = UpstreamIdentityKey::from_ctx(ctx);
        let mut evicted = Vec::new();
        let leased = {
            let mut pool = self.pool.lock();
            let max = pool.max;
            if let Some(slot) = pool.slots.get_mut(&key) {
                slot.used = Instant::now();
                Ok((slot.client.clone(), slot.in_flight.clone()))
            } else if !pool.evict_idle(max, &mut evicted) {
                Err(OpError::failed(format!(
                    "upstream identity pool full: each of its {max} identities has a \
                     request in flight"
                )))
            } else {
                // a downstream method other than `ca` cannot be
                // forwarded verbatim — the upstream `ca` credential is a
                // gateway assertion. Make that explicit in audit output.
                if ctx.creds.method != "ca" {
                    tracing::info!(
                        downstream_account = %ctx.creds.account,
                        downstream_method = %ctx.creds.method,
                        downstream_authority = %ctx.creds.authority,
                        downstream_host = %ctx.creds.host,
                        "PVA gateway asserting downstream identity upstream as CA-style \
                         credentials: the pvAccess wire cannot forward this auth method/authority",
                    );
                }
                // Derive the per-credential client from the gateway's base
                // upstream client so it reaches the SAME upstream server /
                // transport — only the asserted identity differs. Building a
                // bare `PvaClient::builder()` here would drop the gateway's
                // `server_addr` and the client would fall back to UDP search,
                // never reaching a pinned or discovery-isolated upstream.
                let client = Arc::new(self.base.with_asserted_identity(
                    ctx.creds.account.clone(),
                    ctx.creds.host.clone(),
                    AssertedIdentity {
                        downstream_method: ctx.creds.method.clone(),
                        downstream_authority: ctx.creds.authority.clone(),
                    },
                ));
                let in_flight = Arc::new(());
                pool.slots.insert(
                    key,
                    IdentitySlot {
                        client: client.clone(),
                        in_flight: in_flight.clone(),
                        used: Instant::now(),
                    },
                );
                Ok((client, in_flight))
            }
        };
        close_evicted(evicted);
        let (client, in_flight) = leased?;
        Ok(UpstreamLease {
            client,
            slot: Some((in_flight, self.pool.clone())),
        })
    }
}

/// `ChannelSource` impl handed to the downstream `PvaServer`. Cheap
/// to clone (Arc-backed cache + a couple of `Duration`s).
#[derive(Clone)]
pub struct GatewayChannelSource {
    cache: Arc<ChannelCache>,
    /// How long a downstream channel creation or monitor waits for its
    /// upstream channel to connect or answer the monitor's INIT, and how long a
    /// SEARCH's background lookup waits for it to connect.
    pub connect_timeout: Duration,
    /// Per-call timeout for forwarded RPC requests. Configurable so
    /// long-running channelArchiver-style RPCs don't get cut off at
    /// an arbitrary 30 s ceiling. Default 30 s (matches pvxs).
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
    /// Per-`UpstreamIdentityKey` upstream PvaClient pool for PUTs and
    /// RPCs. When the downstream peer authenticates as `(alice, ca)` from a
    /// given host/authority the gateway reuses (or builds) a client
    /// whose CONNECTION_VALIDATION to upstream advertises that same
    /// identity, so upstream ASG rules and audit logs see the *real*
    /// client identity on a write. Reads, introspection and monitors go
    /// through the cache's shared client under the gateway's identity, as
    /// p4p's do. Anonymous / empty-account peers write through the shared
    /// client too.
    ///
    /// keyed by account, method, host, AND authority — see
    /// [`UpstreamIdentityKey`].
    ///
    /// bounded via `IdentityPool` at `max_upstream_identities`, so a
    /// downstream client that presents unbounded distinct accounts cannot
    /// exhaust memory.
    identities: UpstreamIdentities,
    /// The ACF and pvlist this source enforces, shared with every source
    /// serving the same downstream ([`Self::share_policy`]).
    policy: Arc<SourcePolicy>,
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
    /// Gateway-side ACF. When set, every downstream GET / PUT / MONITOR is
    /// gated through it BEFORE the upstream forward. `None` gates nothing
    /// here, and the upstream IOC's ACF sees each peer only on a PUT or
    /// RPC: reads reach it under the gateway's identity, so it cannot
    /// refuse one peer a read it grants the gateway.
    acf: AcfCell,
    /// The pvlist (p4p's per-server `pvlist`): which names each peer is
    /// answered for, the upstream name each forwards to, and the ASG/ASL
    /// of its ACF check. `None` serves every name unchanged.
    pvlist: Arc<ArcSwapOption<PvList>>,
    /// Where SEARCH and CREATE_CHANNEL admission match `pvlist`.
    matching: MatchLane,
    /// Type-state-enforced access gate over `acf`, resolving ASG/ASL
    /// through `pvlist` on every check.
    gate: epics_base_rs::server::access_security::AccessGate,
    /// Every ACF reaches the `INP*` watcher here before `acf` takes it.
    publisher: PolicyPublisher,
    /// Where every change to what `gate` decides is announced.
    rights: Arc<PolicyRights>,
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
/// order with the frames published around it.
struct PolicyRights {
    gate: epics_base_rs::server::access_security::AccessGate,
    caches: parking_lot::Mutex<Vec<std::sync::Weak<ChannelCache>>>,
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

impl SourcePolicy {
    /// With `inputs`, the policy's one `INP*` watcher reads them through
    /// it until the policy drops; without, every input stays bad. Each
    /// update re-evaluates access for live monitors and the next operation.
    fn new(
        reactor: &Reactor,
        acf: Option<Arc<AccessSecurityConfig>>,
        pvlist: Option<Arc<PvList>>,
        inputs: Option<Arc<dyn InpClient>>,
    ) -> Self {
        let cell: AcfCell = epics_base_rs::server::access_security::new_acf_cell(None);
        cell.store(acf.clone());
        let pvlist = Arc::new(ArcSwapOption::new(pvlist));
        let gate = Self::build_gate(cell.clone(), Arc::clone(&pvlist));
        let publisher = PolicyPublisher::new(acf);
        let rights = Arc::new(PolicyRights {
            gate: gate.clone(),
            caches: parking_lot::Mutex::default(),
        });
        if let Some(client) = inputs {
            let rights = rights.clone();
            crate::acf_inp::spawn_inp_watcher(reactor, publisher.subscribe(), client, move || {
                rights.changed()
            });
        }
        Self {
            acf: cell,
            pvlist,
            matching: MatchLane::pva_gateway(),
            gate,
            publisher,
            rights,
        }
    }

    fn build_gate(
        acf: AcfCell,
        pvlist: Arc<ArcSwapOption<PvList>>,
    ) -> epics_base_rs::server::access_security::AccessGate {
        use epics_base_rs::server::access_security::{AccessGate, AsgAslResolver};
        let resolver: AsgAslResolver = Arc::new(move |pv_name| {
            let resolved = asg_asl(pvlist.load().as_deref(), &pv_name);
            Box::pin(async move { resolved })
        });
        AccessGate::required(acf, resolver)
    }

    /// Hand `acf`, with `pvlist` when given, to the gate once `acf`'s
    /// `INP*` inputs hold their first readings or 4 s pass. Until then the
    /// gate keeps the pair it has, as C serves the old groups until
    /// `gateAsCa` ends, so no CALC rule reads a not-yet-connected input. A
    /// later store supersedes one still waiting.
    async fn store(&self, acf: Option<Arc<AccessSecurityConfig>>, pvlist: Option<Arc<PvList>>) {
        let committed = self
            .publisher
            .publish(acf.clone(), || {
                self.acf.store(acf);
                if let Some(pvlist) = pvlist {
                    self.pvlist.store(Some(pvlist));
                }
            })
            .await;
        if committed {
            self.rights.changed();
        }
    }

    fn set_pvlist(&self, pvlist: Option<Arc<PvList>>) {
        self.pvlist.store(pvlist);
        self.rights.changed();
    }

    /// The upstream name `name` forwards to, or `None` when the pvlist
    /// refuses it to `peer`. Paths that carry no peer match host-less, so
    /// only global `DENY` rules apply there.
    fn upstream_of<'a>(&self, name: &'a [u8], peer: Option<SocketAddr>) -> Option<Cow<'a, str>> {
        let pvlist = self.pvlist.load();
        let Some(list) = pvlist.as_deref() else {
            return upstream_name(name).map(Cow::Borrowed);
        };
        let m = match peer.map(PolicyHost::from_peer) {
            Some(host) => list.match_name_for_host(name, &host),
            None => list.match_name(name),
        }?;
        forwarded(&m)
    }

    /// [`Self::upstream_of`], matched on [`MatchLane`].
    async fn admit<'a>(&self, name: &'a [u8], peer: Option<SocketAddr>) -> Option<Cow<'a, str>> {
        let Some(list) = self.pvlist.load_full() else {
            return upstream_name(name).map(Cow::Borrowed);
        };
        forwarded(&self.matching.match_name(list, name, peer).await?)
    }

    fn upstream_of_op<'a>(
        &self,
        name: &'a [u8],
        peer: Option<SocketAddr>,
    ) -> Result<Cow<'a, str>, OpError> {
        upstream_name_op(name)?;
        self.upstream_of(name, peer).ok_or_else(|| {
            OpError::denied(format!(
                "PV '{}' is not served by this gateway",
                String::from_utf8_lossy(name)
            ))
        })
    }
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
        let policy = ServerPolicy::new(cache.reactor(), acf, pvlist, inputs);
        Self::under(cache, &policy)
    }

    /// A source over `cache` enforcing `policy`, which the server's other
    /// sources and status PVs share.
    pub(crate) fn under(cache: Arc<ChannelCache>, policy: &ServerPolicy) -> Self {
        let policy = Arc::clone(&policy.policy);
        policy.rights.serve(&cache);
        let identities = UpstreamIdentities::new(cache.client().clone());
        Self {
            cache,
            connect_timeout: Duration::from_secs(5),
            rpc_timeout: Duration::from_secs(30),
            max_subscribers: 100_000,
            putlog: None,
            subscriber_count: Arc::new(AtomicUsize::new(0)),
            identities,
            policy,
        }
    }

    /// Enforce `other`'s policy from now on: its ACF, pvlist, gate and
    /// `INP*` watcher, for a source serving the same downstream.
    pub fn share_policy(mut self, other: &GatewayChannelSource) -> Self {
        self.policy = Arc::clone(&other.policy);
        self.policy.rights.serve(&self.cache);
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

    /// [`SourcePolicy::admit`] once the ACF's `INP*` inputs hold their first
    /// readings (or 4 s pass). C serves no client before `gateAsCa` ends; a
    /// channel admitted earlier would meet CALC rules reading inputs not
    /// yet read, and be refused what the first readings grant.
    async fn admitted<'a>(&self, name: &'a [u8], peer: Option<SocketAddr>) -> Option<Cow<'a, str>> {
        self.policy.publisher.served().await;
        self.policy.admit(name, peer).await
    }

    fn upstream_of_op<'a>(
        &self,
        name: &'a [u8],
        peer: Option<SocketAddr>,
    ) -> Result<Cow<'a, str>, OpError> {
        self.policy.upstream_of_op(name, peer)
    }

    /// Whether `name`, admitted for `peer`, connects upstream within
    /// `connect_timeout`. Admission is on upstream CONNECTION, not on a first
    /// MONITOR event: pva2pva `ChannelCache::lookup` (`chancache.cpp:166-199`)
    /// never creates a monitor, and gating on the monitor cache made a
    /// connectable PV that is slow to (or never does) produce a monitor event
    /// look "not found". The cache holds the upstream channel, so the
    /// GET/PUT/RPC that follow reuse it.
    async fn connects(&self, name: &[u8], peer: Option<SocketAddr>) -> bool {
        let Some(name) = self.admitted(name, peer).await else {
            return false;
        };
        self.cache
            .admit_connection(&name, self.connect_timeout)
            .await
            .is_ok()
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

    /// [`Self::set_acf`], swapping in `pvlist`, when given, with the ACF.
    pub(super) async fn store_policy(
        &self,
        acf: Option<Arc<AccessSecurityConfig>>,
        pvlist: Option<Arc<PvList>>,
    ) {
        self.policy.store(acf, pvlist).await;
    }

    // No accessor hands out the `AcfCell`: a direct cell write would skip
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
        match self.policy.acf.load_full() {
            None => AccessLevel::ReadWrite,
            Some(cfg) => {
                let (asg, asl) = asg_asl(self.policy.pvlist.load().as_deref(), pv.as_bytes());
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

    /// Cache handle — useful for the gateway's own diagnostics.
    pub fn cache(&self) -> &Arc<ChannelCache> {
        &self.cache
    }

    /// Update the upstream-identity pool cap. Takes effect immediately:
    /// identities over it are evicted, idle ones at once and one with a
    /// request in flight when that request ends.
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

    /// Diagnostic: live subscribe-bridge tasks.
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

    /// Internal raw-subscribe helper behind `subscribe_raw` and the
    /// `_checked` / `_seeded` raw monitors.
    async fn subscribe_raw_inner(
        &self,
        cache: Arc<ChannelCache>,
        name: &str,
        pv_request: Option<&PvField>,
        queue_size: u32,
    ) -> Result<
        Option<(
            Option<SourceRead>,
            MonitorRing<epics_pva_rs::server_native::RawMonitorEvent>,
            u64,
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
        // once on start(); `subscribe_raw` takes the seed and the receiver
        // together, so no event is in both.
        let gate = self.policy.gate.clone();
        let (initial_decoded, initial_order, mut bcast) = cache
            .subscribe_raw(name, pv_request, self.connect_timeout, || {
                gate.acl_version()
            })
            .await
            .map_err(monitor_refusal)?;
        let rights_at = bcast.rights_at();
        // The monitor's own queue, as pvxs sizes one by its queueSize
        // (`servermon.cpp:533-543`): the forwarder never waits on the
        // downstream, so an overload squashes here and nowhere behind it.
        let (outbox, ring) = MonitorRing::bounded(queue_size as usize);
        let forwarder = cache.reactor().spawn(async move {
            let _slot = slot;
            // updates-only: the cached snapshot is delivered once via the
            // SubscriptionSeed seed, not replayed here.
            // The byte order of a boundary marker: the one the upstream is
            // speaking, refreshed on every event.
            let mut order = initial_order.unwrap_or(epics_pva_rs::proto::ByteOrder::Little);
            loop {
                let out = match bcast.next().await {
                    Delivery::Event(ev) => {
                        order = ev.byte_order;
                        epics_pva_rs::server_native::RawMonitorEvent {
                            body_bytes: ev.body,
                            byte_order: ev.byte_order,
                            type_changed: ev.type_changed,
                            rights_changed: ev.rights_changed,
                            intro: ev.intro,
                        }
                    }
                    // Events dropped under this receiver's own backpressure.
                    // Close the loss HERE, from the channel's merged snapshot —
                    // the delta that arrives next carries neither the dropped
                    // events' changed bits nor (on this raw path) their bytes,
                    // so forwarding it loses an alarm transition that happened
                    // only in a dropped event. See [`reframe_raw_body_after_lag`].
                    Delivery::Resync {
                        seed,
                        desc,
                        order: resync_order,
                    } => {
                        order = resync_order;
                        // The dropped events may have held a rights change:
                        // the re-frame is judged under the rights now.
                        if !outbox.post(
                            epics_pva_rs::server_native::RawMonitorEvent::rights_change(),
                            false,
                        ) {
                            return;
                        }
                        let Some(body) = reframe_raw_body_after_lag(&seed.value, &desc, order)
                        else {
                            continue;
                        };
                        epics_pva_rs::server_native::RawMonitorEvent {
                            body_bytes: body,
                            byte_order: order,
                            type_changed: false,
                            rights_changed: false,
                            intro: Some(desc),
                        }
                    }
                    Delivery::Boundary => epics_pva_rs::server_native::RawMonitorEvent {
                        body_bytes: bytes::Bytes::new(),
                        byte_order: order,
                        type_changed: true,
                        rights_changed: false,
                        intro: None,
                    },
                    Delivery::Closed => return,
                };
                // type-change marker is end-of-stream.
                let end = out.type_changed;
                if !outbox.post(out, false) || end {
                    return;
                }
            }
        });
        // The ring owns its forwarder, which otherwise learns the monitor
        // closed only at its next post, never for a PV that stops posting.
        let ring = ring.holding(AbortOnDrop(forwarder.abort_handle()));
        Ok(Some((initial_decoded, ring, rights_at)))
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
        pv_request: Option<&PvField>,
        queue_size: u32,
        item: fn(epics_pva_rs::server_native::MonitorUpdate) -> Option<T>,
    ) -> Result<Option<(Option<SourceRead>, MonitorRing<T>, u64)>, OpError> {
        let Some(slot) = self.subscriber_slot(name) else {
            return Ok(None);
        };
        let gate = self.policy.gate.clone();
        let (initial, mut bcast_rx) = cache
            .subscribe(name, pv_request, self.connect_timeout, || {
                gate.acl_version()
            })
            .await
            .map_err(monitor_refusal)?;
        let rights_at = bcast_rx.rights_at();
        // The monitor's own queue: see `subscribe_raw_inner`.
        let (outbox, ring) = MonitorRing::bounded(queue_size as usize);
        let forwarder = cache.reactor().spawn(async move {
            let _slot = slot;
            // updates-only: the connect-time `initial` snapshot is
            // returned as the SubscriptionSeed seed and emitted by the
            // server, NOT replayed into this stream (double-seed fix).
            loop {
                let update = match bcast_rx.next().await {
                    Delivery::Event(update) => update,
                    // Drops under this receiver's backpressure. Close the loss
                    // HERE, by re-framing the channel's merged snapshot — the
                    // same rule as the raw path ([`reframe_raw_body_after_lag`]),
                    // and the same rule a monitor seed follows: a frame built
                    // from `latest` declares the WHOLE structure. The next
                    // event's delta marks only its own leaves, so forwarding it
                    // would drop the changed bits of everything the dropped
                    // events moved — an alarm transition among them.
                    //
                    // The lost leaves are also recorded in the cooked `overrun`
                    // set, which stays SERVER-SIDE: the cooked DATA frame ends in
                    // pvxs's hard-empty overrun bitset (`servermon.cpp:174-176`),
                    // so only a downstream on the raw path sees overrun bits.
                    Delivery::Resync { seed, .. } => {
                        // As on the raw path: the dropped events may have
                        // held a rights change.
                        if let Some(marker) =
                            item(epics_pva_rs::server_native::MonitorUpdate::rights_change())
                            && !outbox.post(marker, false)
                        {
                            return;
                        }
                        resynced_update(seed)
                    }
                    Delivery::Boundary => epics_pva_rs::server_native::MonitorUpdate::type_change(),
                    Delivery::Closed => return,
                };
                // A `type_changed` boundary is the last event the decoded
                // stream carries: forward it so the server emits MONITOR
                // FINISH, then end the forwarder.
                let end = update.type_changed;
                if let Some(item) = item(update)
                    && !outbox.post(item, false)
                {
                    return;
                }
                if end {
                    return;
                }
            }
        });
        let ring = ring.holding(AbortOnDrop(forwarder.abort_handle()));
        Ok(Some((initial, ring, rights_at)))
    }
}

/// A monitor's place in `max_subscribers`, taken before its upstream lookup
/// and held by its forwarder: given back when the open is refused or
/// cancelled, or when the forwarder's future drops, whether it ran to an end
/// or was aborted before its first poll.
struct SubscriberSlot(Arc<AtomicUsize>);

impl Drop for SubscriberSlot {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::Relaxed);
    }
}

/// The decoded stream's re-frame of `seed`, the merged snapshot a lagging
/// forwarder resumes from (see the cooked forwarder in `subscribe_inner`).
fn resynced_update(seed: SourceRead) -> epics_pva_rs::server_native::MonitorUpdate {
    epics_pva_rs::server_native::MonitorUpdate {
        overrun: value_overrun_paths(&seed.value),
        value: seed.value.into(),
        marked: None,
        type_changed: false,
        rights_changed: false,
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

/// Upstream `PvaClient` names are text: a downstream name that is not UTF-8
/// has no upstream counterpart and is refused here, as the CA gateway does.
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
/// or one for a name the pvlist no longer routes to, is replaced; a call
/// that found its session spent before sending anything is made once more
/// on the replacement, and one that was sent never is.
struct GatewayPutSink {
    /// Where each session's client comes from: the sink holds none, so the
    /// pool's bound covers the identities its ops use.
    identities: UpstreamIdentities,
    policy: Arc<SourcePolicy>,
    pv_request: Option<PvField>,
    /// The op's type: the upstream PUT op's, as the session opened at the
    /// downstream INIT gave it.
    desc: Arc<FieldDesc>,
    /// The upstream name the session was opened for, and the session.
    session: Option<(String, epics_pva_rs::client_native::ops_v2::PutSession)>,
    putlog: Option<Arc<PutLog>>,
}

impl GatewayPutSink {
    async fn open(
        client: &PvaClient,
        name: &str,
        pv_request: Option<&PvField>,
    ) -> Result<epics_pva_rs::client_native::ops_v2::PutSession, OpError> {
        client
            .pvput_open(name, pv_request)
            .await
            .map_err(upstream_op_error)
    }

    /// The session for upstream `name`: the open one, unless it was spent or
    /// opened for another name. The downstream's changed bits are numbered
    /// against the op's type, so a reopened session must have that type.
    async fn session(
        &mut self,
        name: Cow<'_, str>,
        client: &PvaClient,
    ) -> Result<&mut epics_pva_rs::client_native::ops_v2::PutSession, OpError> {
        if self
            .session
            .as_ref()
            .is_some_and(|(open, _)| *open != *name)
        {
            self.session = None;
        }
        match &mut self.session {
            Some((_, session)) => Ok(session),
            slot @ None => {
                let session = Self::open(client, &name, self.pv_request.as_ref()).await?;
                if **session.introspection() != *self.desc {
                    return Err(OpError::failed(format!(
                        "upstream PUT type of '{name}' changed since the op opened"
                    )));
                }
                Ok(&mut slot.insert((name.into_owned(), session)).1)
            }
        }
    }

    /// A session call's result, ending the session it found spent or whose
    /// circuit it lost.
    fn settle<T>(&mut self, result: Result<T, PutError>) -> Result<T, OpError> {
        if let Err(PutError::NotSent(_) | PutError::Sent(PvaError::Disconnected)) = &result {
            self.session = None;
        }
        result.map_err(|e| upstream_op_error(e.into()))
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
            if !checked.allows_read() {
                return Err(OpError::denied("Get permission denied by gateway"));
            }
            let name = self
                .policy
                .upstream_of_op(checked.pv_name().as_bytes(), Some(ctx.peer))?;
            let lease = self.identities.client_for(&ctx)?;
            let result = match self.session(name.clone(), &lease).await?.get().await {
                Err(PutError::NotSent(_)) => {
                    self.session = None;
                    self.session(name, &lease).await?.get().await
                }
                result => result,
            };
            let (value, marked) = self.settle(result)?;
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
        changed: epics_pva_rs::proto::BitSet,
        delta: &'a PvField,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>> {
        Box::pin(async move {
            refuse_unwritable(&checked, &ctx)?;
            let name = self
                .policy
                .upstream_of_op(checked.pv_name().as_bytes(), Some(ctx.peer))?;
            let lease = self.identities.client_for(&ctx)?;
            if let Some(putlog) = self.putlog.as_ref().filter(|_| checked.rule_was_trap()) {
                let value_marked = self
                    .desc
                    .bit_for_path("value")
                    .is_some_and(|bit| changed.get(bit) || changed.get(0));
                let line = audit_line(
                    checked.pv_name(),
                    &name,
                    value_marked.then_some(delta),
                    &ctx,
                );
                if let Err(e) = putlog.write_record(line.as_bytes()).await {
                    tracing::warn!(path = %putlog.path().display(), error = %e, "pva-gateway: put log write failed");
                }
            }
            let result = match self
                .session(name.clone(), &lease)
                .await?
                .put(delta, &changed)
                .await
            {
                Err(PutError::NotSent(_)) => {
                    self.session = None;
                    self.session(name, &lease).await?.put(delta, &changed).await
                }
                result => result,
            };
            self.settle(result)
        })
    }
}

/// The gateway ACF's write gate, which every PUT passes before anything of
/// it goes upstream.
fn refuse_unwritable(checked: &AccessChecked, ctx: &ChannelContext) -> Result<(), OpError> {
    if checked.allows_write() {
        return Ok(());
    }
    tracing::debug!(
        pv = %checked.pv_name(),
        account = %ctx.creds.account,
        method = %ctx.creds.method,
        "pva-gateway: PUT denied by gateway ACF"
    );
    Err(super::error::put_denied())
}

fn upstream_name(name: &[u8]) -> Option<&str> {
    std::str::from_utf8(name).ok()
}

/// The upstream name a pvlist match forwards to.
fn forwarded(m: &PvListMatch) -> Option<Cow<'static, str>> {
    upstream_name(&m.resolved_name).map(|n| Cow::Owned(n.to_owned()))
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
        match self.upstream_of(name, Some(ctx.peer)) {
            Some(upstream) => self.cache.attach_downstream(&upstream, channel),
            None => channel.close(),
        }
    }

    fn notify_channel_close(&self, _name: &[u8], _ctx: &ChannelContext, channel: &ChannelControl) {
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

    /// [`Self::has_pv`], matched against the requester so a pvlist
    /// `DENY FROM` withholds the reply (p4p `GWHandler::testChannel`). The
    /// server asks it in the background and answers the requester's next
    /// SEARCH with what it found.
    async fn searchable_from(&self, name: &[u8], requester: SocketAddr) -> bool {
        self.connects(name, Some(requester)).await
    }

    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        let name = self.upstream_of(name, None)?;
        // Forward a real upstream GET_FIELD rather than reading the monitor
        // cache descriptor. pva2pva forwards introspection through the
        // connected channel independently of monitor setup
        // (`p2pApp/channel.cpp:98-149`); `pvinfo` issues a one-shot
        // GET_FIELD that reuses the client's connection pool and no longer
        // waits on a first monitor event (see `has_pv`).
        epics_base_rs::runtime::task::timeout(
            self.connect_timeout,
            self.cache.client().pvinfo(&name),
        )
        .await
        .ok()?
        .ok()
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
        self.upstream_of(pv_name, Some(ctx.peer))?;
        let checked = self
            .policy
            .gate
            .check_with_roles(
                pv_name,
                &ctx.creds.host,
                &ctx.creds.account,
                &ctx.creds.roles,
                &ctx.creds.method,
                &ctx.creds.authority,
            )
            .await;
        checked.allows_read().then_some(checked)
    }

    /// Descriptor discovery (CREATE_CHANNEL GET-INIT / GET_FIELD) forwards
    /// a one-shot upstream GET_FIELD through the shared client, as
    /// `get_introspection` does.
    async fn get_introspection_checked(
        &self,
        name: &[u8],
        ctx: ChannelContext,
    ) -> Option<FieldDesc> {
        let name = self.upstream_of(name, Some(ctx.peer))?;
        epics_base_rs::runtime::task::timeout(
            self.connect_timeout,
            self.cache.client().pvinfo(&name),
        )
        .await
        .ok()?
        .ok()
    }

    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        let name = self.upstream_of(name, None)?;
        // Forward a real upstream ChannelGet rather than serving the cached
        // monitor snapshot. pva2pva `p2pApp/channel.cpp:109-115` implements
        // GET as `entry->channel->createChannelGet(channelGetRequester,
        // pvRequest)`; the monitor cache (`moncache.cpp`) feeds downstream
        // MONITOR fanout only and never answers a ChannelGet. Replaying the
        // snapshot returned a value that could be stale at GET time, skipped
        // any upstream GET-side processing, and forced non-monitorable PVs
        // through the monitor path. `pvget` issues a one-shot GET that reuses
        // the client's connection pool, so no extra upstream search is paid.
        self.cache.client().pvget(&name).await.ok()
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
        let checked = self.policy.gate.check(name, "", "", "anonymous", "").await;
        if !checked.allows_write() {
            tracing::debug!(
                pv = %String::from_utf8_lossy(name),
                "pva-gateway: ctx-less PUT denied by gateway ACF"
            );
            return Err(super::error::put_denied());
        }
        let name = self.upstream_of_op(name, None)?;
        // No monitor-gated preflight. The PUT forwards through the shared
        // client, which connects on demand and surfaces the upstream error
        // itself — exactly as `put_value_checked` does. pva2pva forwards
        // PUT through the connected upstream channel independently of
        // monitor setup (`p2pApp/channel.cpp:98-149`); a monitor-cache
        // lookup here made a write wait on a first monitor event (see
        // `has_pv`).
        // typed pass-through — forward the PvField as-is without
        // re-encoding through string form. pvxs serialises the PUT value
        // with to_wire_valid(R, temp) (pvxs/src/clientget.cpp:305) — no
        // string round-trip in the reference implementation.
        self.cache
            .client()
            .pvput_pv_field(&name, &value)
            .await
            .map_err(upstream_op_error)
    }

    /// Credential-aware PUT — migration to the
    /// type-state API. Routes the put through a per-(account,
    /// method) upstream PvaClient so the upstream IOC's ASG rules
    /// see the real downstream identity instead of the gateway's.
    /// Anonymous / empty-account peers fall back to the shared
    /// client. The AccessChecked token gates entry — `NoAccess` or
    /// `Read`-only peers receive the same gateway-identifying error
    /// the default put_value_checked would produce.
    async fn put_value_checked(
        &self,
        checked: AccessChecked,
        value: PvField,
        ctx: ChannelContext,
    ) -> Result<(), OpError> {
        refuse_unwritable(&checked, &ctx)?;
        let name = self.upstream_of_op(checked.pv_name(), Some(ctx.peer))?;
        // no shared-cache preflight. The earlier
        // `self.cache.lookup(...)` confirmed existence but warmed the
        // *shared* client's pool and opened an upstream monitor under
        // the gateway/shared identity — yet the PUT below runs through
        // the per-credential `identities.client_for(&ctx)` client, so the
        // preflight warmed the wrong pool and leaked a shared-identity
        // monitor as a side effect of a credentialed write. Let the
        // per-credential client resolve existence and surface the
        // upstream error itself.
        let client = self.identities.client_for(&ctx)?;
        if let Some(putlog) = self.putlog.as_ref().filter(|_| checked.rule_was_trap())
            && let Err(e) = putlog
                .write_record(audit_line(checked.pv_name(), &name, Some(&value), &ctx).as_bytes())
                .await
        {
            tracing::warn!(path = %putlog.path().display(), error = %e, "pva-gateway: put log write failed");
        }
        tracing::debug!(
            pv = %name,
            account = %ctx.creds.account,
            method = %ctx.creds.method,
            "pva-gateway: forwarding PUT with downstream credentials"
        );
        // Forward the downstream PUT INIT pvRequest — preserved into
        // `ctx.pv_request` (PUT INIT stash) — so upstream
        // `record._options.process`/`block` are honored. pva2pva forwards
        // `createChannelPut(..., pvRequest)` verbatim
        // (p2pApp/channel.cpp:117-127); the prior `pvput_pv_field` reissued
        // the gateway default request, dropping process/block. The data leg
        // still targets the `value` bit (typed pass-through, see put_value).
        // Falls back to the default request when the downstream sent none.
        let result = match ctx.pv_request.as_ref() {
            Some(req) => {
                client
                    .pvput_pv_field_with_request_value(&name, req, &value)
                    .await
            }
            None => client.pvput_pv_field(&name, &value).await,
        };
        result.map_err(upstream_op_error)
    }

    /// A put on an op `open_put` opened nothing upstream for. The write gate
    /// comes before the trait default's read of the prior, so a peer the
    /// ACF does not let write reaches nothing upstream; one a rule has
    /// granted since merges and writes as that default does.
    async fn put_delta_checked(
        &self,
        checked: AccessChecked,
        desc: Arc<FieldDesc>,
        changed: epics_pva_rs::proto::BitSet,
        delta: &PvField,
        ctx: ChannelContext,
    ) -> Result<(), OpError> {
        refuse_unwritable(&checked, &ctx)?;
        let merged = match self.get_value_checked(checked.clone(), ctx.clone()).await {
            Some(prior) => epics_pva_rs::pvdata::encode::fill_unmarked_from_prior(
                &desc,
                &changed,
                0,
                delta.clone(),
                &prior,
            ),
            None => delta.clone(),
        };
        self.put_value_checked(checked, merged, ctx).await
    }

    async fn is_writable(&self, name: &[u8]) -> bool {
        let Some(name) = self.upstream_of(name, None) else {
            return false;
        };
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
        self.cache
            .admit_connection(&name, self.connect_timeout)
            .await
            .is_ok()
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
        let name = self.upstream_of_op(name, None)?;
        // No monitor-gated preflight (see `put_value`): the RPC forwards
        // through the shared client, which connects on demand and surfaces
        // the upstream error itself.
        let result = epics_base_rs::runtime::task::timeout(
            self.rpc_timeout,
            self.cache
                .client()
                .pvrpc(&name, &request_desc, &request_value),
        )
        .await;
        match result {
            Ok(Ok(pair)) => Ok(pair),
            Ok(Err(e)) => Err(upstream_op_error(e)),
            Err(_) => Err(OpError::failed(format!("upstream rpc timeout for {name}"))),
        }
    }

    /// One upstream PUT op per downstream PUT op, under the downstream
    /// peer's identity like `put_value_checked`, whose type the downstream
    /// op takes; every put on it is gated by the gateway ACF in
    /// `GatewayPutSink::put`. A peer the ACF does not let write gets no
    /// upstream op: its op keeps the channel's type and each put is refused
    /// in `put_value_checked`, or forwarded there once a rule grants it.
    async fn open_put(
        &self,
        checked: AccessChecked,
        _desc: Arc<FieldDesc>,
        ctx: ChannelContext,
    ) -> Result<Option<Box<dyn PutSink>>, OpError> {
        let name = self
            .upstream_of_op(checked.pv_name(), Some(ctx.peer))?
            .into_owned();
        if !checked.allows_write() {
            return Ok(None);
        }
        let client = self.identities.client_for(&ctx)?;
        let session = GatewayPutSink::open(&client, &name, ctx.pv_request.as_ref()).await?;
        Ok(Some(Box::new(GatewayPutSink {
            identities: self.identities.clone(),
            policy: Arc::clone(&self.policy),
            pv_request: ctx.pv_request,
            desc: session.introspection().clone(),
            session: Some((name, session)),
            putlog: self.putlog.clone(),
        })))
    }

    /// Credential-aware RPC. RPC is treated as WRITE-class for ACF: a
    /// peer without write access is refused at the gateway with a
    /// gateway-identifying error (so an unauthorised caller cannot
    /// trigger archiver-control / state-change RPCs on the upstream
    /// IOC). pva2pva classifies `createChannelRPC` write-class — it
    /// blocks RPC under `p2pReadOnly` alongside Put/Process
    /// (`p2pApp/channel.cpp:140-149`) — and pvxs `sharedpv.cpp:162-179` has no
    /// built-in read-class RPC gate, so the prior READ-class gating let
    /// a read-only peer drive state-changing RPCs. On allow, the request
    /// is forwarded through the per-(account, method) upstream client
    /// pool — the same identity-preserving routing `put_value_checked`
    /// uses — so the upstream IOC's ASG rules and audit logs see the
    /// real downstream identity instead of the gateway's.
    async fn rpc_checked(
        &self,
        checked: AccessChecked,
        request_desc: FieldDesc,
        request_value: PvField,
        ctx: ChannelContext,
    ) -> Result<RpcReply, OpError> {
        if !checked.allows_write() {
            tracing::debug!(
                pv = %checked.pv_name(),
                account = %ctx.creds.account,
                method = %ctx.creds.method,
                "pva-gateway: RPC denied by gateway ACF"
            );
            return Err(super::error::rpc_denied());
        }
        let name = self.upstream_of_op(checked.pv_name(), Some(ctx.peer))?;
        // no shared-cache preflight (see put_value_checked).
        // The RPC runs through the per-credential client, which resolves
        // existence and returns the upstream error itself.
        let client = self.identities.client_for(&ctx)?;
        // Forward the downstream RPC INIT pvRequest — captured into
        // `ctx.pv_request` at RPC INIT — as the upstream
        // create-time pvRequest, distinct from the EXEC argument
        // (`request_desc`/`request_value`). pva2pva forwards the original
        // create-time pvRequest into `createChannelRPC(..., pvRequest)`
        // (p2pApp/channel.cpp:140-149); the prior code reissued the
        // argument as the upstream INIT pvRequest, so a provider that
        // interprets create-time fields saw the wrong request shape. Fall
        // back to the default empty pvRequest when the downstream sent none.
        let call = async {
            match ctx.pv_request.as_ref() {
                Some(req) => {
                    let req_desc = req.descriptor();
                    client
                        .pvrpc_with_request(&name, &req_desc, req, &request_desc, &request_value)
                        .await
                }
                None => client.pvrpc(&name, &request_desc, &request_value).await,
            }
        };
        let result = epics_base_rs::runtime::task::timeout(self.rpc_timeout, call).await;
        match result {
            Ok(Ok(pair)) => Ok(pair),
            Ok(Err(e)) => Err(upstream_op_error(e)),
            Err(_) => Err(OpError::failed(format!("upstream rpc timeout for {name}"))),
        }
    }

    async fn subscribe_raw(
        &self,
        name: &[u8],
    ) -> Option<MonitorStream<epics_pva_rs::server_native::RawMonitorEvent>> {
        let name = self.upstream_of(name, None)?;
        // legacy ctx-less path: updates-only, seed discarded (the
        // single-seed server path uses `subscribe_raw_seeded`).
        self.subscribe_raw_inner(
            self.cache.clone(),
            &name,
            None,
            epics_pva_rs::server_native::source::DEFAULT_MONITOR_QUEUE_LIMIT,
        )
        .await
        .ok()
        .flatten()
        .map(|(_initial, updates, _)| MonitorStream::Ring(updates))
    }

    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        let name = self.upstream_of(name, None)?;
        // legacy ctx-less path: updates-only, seed discarded (the
        // single-seed server path uses `subscribe_seeded`). The internal
        // stream is `MonitorUpdate`; adapt to bare `PvField` for this
        // legacy signature (boundary dropped — not a wire-dispatch path).
        self.subscribe_inner(
            self.cache.clone(),
            &name,
            None,
            epics_pva_rs::server_native::source::DEFAULT_MONITOR_QUEUE_LIMIT,
            plain_value,
        )
        .await
        .ok()
        .flatten()
        .map(|(_initial, updates, _)| MonitorStream::Ring(updates))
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
        let name = self.upstream_of(checked.pv_name(), Some(ctx.peer))?;
        if !checked.allows_read() {
            return None;
        }
        self.cache
            .client()
            .pvget_marked(&name)
            .await
            .ok()
            .map(upstream_read)
    }

    async fn get_value_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> Option<PvField> {
        let name = self.upstream_of(checked.pv_name(), Some(ctx.peer))?;
        if !checked.allows_read() {
            return None;
        }
        // Forward a real upstream ChannelGet so the upstream IOC owns GET
        // freshness. pva2pva `p2pApp/channel.cpp:109-115` forwards createChannelGet
        // rather than replaying the monitor cache; the snapshot path
        // returned stale cache state and never ran the upstream GET-side
        // handler. The request is the default one: see `read_checked`.
        self.cache.client().pvget(&name).await.ok()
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
        let name = self.upstream_of(checked.pv_name(), Some(ctx.peer))?;
        if !checked.allows_read() {
            return None;
        }
        self.subscribe_inner(
            self.cache.clone(),
            &name,
            ctx.pv_request.as_ref(),
            opts.queue_size,
            plain_value,
        )
        .await
        .ok()
        .flatten()
        .map(|(_initial, updates, _)| MonitorStream::Ring(updates))
    }

    /// Raw-path counterpart of [`Self::subscribe_checked_opts`]. Same
    /// per-pvRequest upstream-monitor forwarding via `ctx.pv_request`.
    async fn subscribe_raw_checked_opts(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<MonitorStream<epics_pva_rs::server_native::RawMonitorEvent>> {
        let name = self.upstream_of(checked.pv_name(), Some(ctx.peer))?;
        if !checked.allows_read() {
            return None;
        }
        self.subscribe_raw_inner(
            self.cache.clone(),
            &name,
            ctx.pv_request.as_ref(),
            opts.queue_size,
        )
        .await
        .ok()
        .flatten()
        .map(|(_initial, updates, _)| MonitorStream::Ring(updates))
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
        let Some(name) = self.upstream_of(checked.pv_name(), Some(ctx.peer)) else {
            return Ok(None);
        };
        if !checked.allows_read() {
            return Ok(None);
        }
        let checked_at = checked.acl_version();
        let Some((initial, updates, rights_at)) = self
            .subscribe_inner(
                self.cache.clone(),
                &name,
                ctx.pv_request.as_ref(),
                opts.queue_size,
                Some,
            )
            .await?
        else {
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
                    stale_check: rights_at != checked_at,
                },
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
        let Some(name) = self.upstream_of(checked.pv_name(), Some(ctx.peer)) else {
            return Ok(None);
        };
        if !checked.allows_read() {
            return Ok(None);
        }
        let checked_at = checked.acl_version();
        let Some((initial, updates, rights_at)) = self
            .subscribe_raw_inner(
                self.cache.clone(),
                &name,
                ctx.pv_request.as_ref(),
                opts.queue_size,
            )
            .await?
        else {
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
                    stale_check: rights_at != checked_at,
                },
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
    /// A server's policy enforcing `acf` and `pvlist` from its first check,
    /// its `INP*` inputs read through `inputs` on `reactor`.
    pub(crate) fn new(
        reactor: &Reactor,
        acf: Option<Arc<AccessSecurityConfig>>,
        pvlist: Option<Arc<PvList>>,
        inputs: Option<Arc<dyn InpClient>>,
    ) -> Self {
        Self {
            policy: Arc::new(SourcePolicy::new(reactor, acf, pvlist, inputs)),
        }
    }

    /// The rights the server grants `user` with `roles` from `host` on
    /// `name`, through its pvlist and gate; `None` when the pvlist does not
    /// serve `name` to `host`.
    #[cfg(tokio_backend)]
    pub(crate) async fn access_test(
        &self,
        name: &[u8],
        host: std::net::IpAddr,
        user: &[u8],
        roles: &[epics_base_rs::types::PvString],
        method: &str,
        authority: &str,
    ) -> Option<AccessTest> {
        self.policy
            .upstream_of(name, Some(SocketAddr::new(host, 0)))?;
        let (asg, asl) = asg_asl(self.policy.pvlist.load().as_deref(), name);
        let checked = self
            .policy
            .gate
            .check_with_roles(name, &host.to_string(), user, roles, method, authority)
            .await;
        Some(AccessTest { asg, asl, checked })
    }

    /// The ACF the server enforces, read-only.
    #[cfg(tokio_backend)]
    pub(crate) fn acf(&self) -> Option<Arc<AccessSecurityConfig>> {
        self.policy.acf.load_full()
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

    /// The gateway's upstream client and every per-identity client derived
    /// from it.
    #[cfg(tokio_backend)]
    pub(crate) fn upstream_clients(&self) -> Vec<Arc<PvaClient>> {
        let pool = self.identities.pool.lock();
        std::iter::once(Arc::clone(&self.identities.base))
            .chain(pool.slots.values().map(|slot| Arc::clone(&slot.client)))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use epics_base_rs::runtime::task::Period;
    use epics_base_rs::server::access_security::parse_acf;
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

    /// One peer opens a name twice across a pvlist reload that remaps it: each
    /// channel stays credited to the upstream it opened on, so closing the
    /// first frees only the first upstream's hold, and a drop of the second
    /// upstream closes only the second channel.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_channel_reopened_across_a_reload_is_credited_to_its_own_upstream() {
        let src = make_source();
        let ctx = make_ctx("", "", "anonymous");
        let (tx, mut closed) = tokio::sync::mpsc::unbounded_channel();
        let (first, second) = (
            ChannelControl::new(1, tx.clone()),
            ChannelControl::new(2, tx),
        );
        src.cache.insert_test_connection("US:A").await;
        src.cache.insert_test_connection("US:B").await;
        src.set_pvlist(pvlist(".* ALLOW\nGW:N ALIAS US:A\n"));
        src.notify_channel_open(b"GW:N", &ctx, &first);
        src.set_pvlist(pvlist(".* ALLOW\nGW:N ALIAS US:B\n"));
        src.notify_channel_open(b"GW:N", &ctx, &second);

        src.notify_channel_close(b"GW:N", &ctx, &first);
        src.cache.cleanup_tick_for_test().await;
        src.cache.cleanup_tick_for_test().await;
        assert_eq!(src.cache.names().await, ["US:B"]);
        assert!(src.cache.drop_entry("US:B").await);
        assert_eq!(closed.try_recv().ok(), Some(second));
        assert!(closed.try_recv().is_err());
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

    /// A monitor closed on a PV that never posts again ends its forwarder:
    /// its subscriber slot frees and the cache entry stops being retained
    /// by it, on the decoded and the raw path alike.
    #[tokio::test]
    async fn closing_a_monitor_on_a_quiet_pv_ends_its_forwarder() {
        let src = make_source();
        for raw in [false, true] {
            src.cache.insert_test_entry("Q:PV").await;
            let stream = if raw {
                src.subscribe_raw(b"Q:PV").await.map(drop)
            } else {
                src.subscribe(b"Q:PV").await.map(drop)
            };
            assert!(stream.is_some(), "raw {raw}");
            let deadline =
                epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while src.live_subscribers() > 0 {
                assert!(
                    Instant::now() < deadline,
                    "a closed monitor's forwarder kept its slot (raw {raw})"
                );
                epics_base_rs::runtime::task::sleep(Duration::from_millis(20)).await;
            }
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

    /// Search and channel creation wait for the ACF's first readings, as C
    /// serves no client before `gateAsCa` ends. The pvlist refuses the name
    /// so the answer needs no upstream: only when it comes is under test.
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
        let mut search =
            std::pin::pin!(src.searchable_from(b"GW:PV", "127.0.0.1:5000".parse().unwrap()));
        tokio::select! {
            biased;
            _ = &mut search => panic!("answered before the input was read"),
            () = std::future::ready(()) => {}
        }
        client.sink("gw:enable").post(reading(1.0));
        assert!(
            !tokio::time::timeout(fact_budget::FACT_BUDGET, search)
                .await
                .expect("answered once the input is read")
        );
    }

    /// A source whose upstream client is pinned at `upstream`, and whose
    /// channel admission would wait out a whole fact budget.
    #[cfg(tokio_backend)]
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
        use epics_pva_rs::pvdata::{PvStructure, ScalarType, ScalarValue};
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
        let pv = SharedPV::build_mailbox();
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
        let source = SharedSource::new();
        source.add(name, pv.clone());
        let server = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).unwrap();
        (server, pv)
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

    /// The GET, PUT, MONITOR and RPC frames the upstream has received.
    #[cfg(tokio_backend)]
    fn upstream_ops(us: &epics_pva_rs::server_native::PvaServer) -> u64 {
        us.report().peers.iter().map(|(_, p)| p.ops_init).sum()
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
        let ops = upstream_ops(&us);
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
            upstream_ops(&us),
            ops,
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

    /// A request in flight on one identity outlives a new identity's
    /// arrival at a full pool: with room for one identity, alice's RPC
    /// waits on the upstream while carol's comes, and carol's is refused
    /// rather than alice's client closed under it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_full_pool_refuses_a_new_identity_rather_than_end_a_request_in_flight() {
        let (us, pv) = writable_upstream("US:W");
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
        let src = source_pinned_at(us.tcp_addr());
        src.set_max_upstream_identities(1);
        let (_ds, client) = serve_downstream(src);
        let (alice, carol) = (client("alice"), client("carol"));
        let (value, _) = nt_double(1.0);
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
        let _ = release.send(());
        alices
            .await
            .unwrap()
            .expect("alice's RPC, in flight when carol's came, completes");
        let refused = carols.expect_err("carol's RPC is refused while every identity is busy");
        assert!(refused.to_string().contains("in flight"), "{refused}");
    }

    /// The search answer for `name`, which must come on the first poll, as
    /// the server answers on the spot what is ready.
    #[cfg(tokio_backend)]
    async fn answer_at_once(src: &GatewayChannelSource, name: &[u8]) -> bool {
        let search = std::pin::pin!(src.searchable_from(name, "127.0.0.1:5000".parse().unwrap()));
        tokio::select! {
            biased;
            found = search => found,
            () = std::future::ready(()) => panic!(
                "the search for {} waited on the upstream",
                String::from_utf8_lossy(name)
            ),
        }
    }

    /// An upstream that accepts the TCP connection and never validates it:
    /// the search for a name not yet held opens the upstream channel and is
    /// answered "not found" once `connect_timeout` passes, and again at once
    /// within the same outage.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_search_for_an_unheld_name_waits_out_its_upstream_once() {
        let silent = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let mut src = source_pinned_at(silent.local_addr().unwrap());
        src.connect_timeout = Duration::from_millis(200);
        let peer: SocketAddr = "127.0.0.1:5000".parse().unwrap();
        assert!(!src.searchable_from(b"US:SILENT", peer).await);
        assert!(!answer_at_once(&src, b"US:SILENT").await);
        assert_eq!(src.cache.entry_count().await, 1, "the channel is held");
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
            src.searchable_from(b"US:HELD", "127.0.0.1:5000".parse().unwrap())
                .await,
            "the held channel connects"
        );
        for _ in 0..2 {
            src.cache.client().cache_clear("").await;
        }
        assert!(answer_at_once(&src, b"US:HELD").await);
    }

    /// A search for a name whose upstream is not listening yet holds the
    /// channel, and the hold keeps trying: once a server starts on the
    /// pinned port, the search finds the name.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_search_hold_connects_once_its_upstream_starts_listening() {
        use epics_pva_rs::pvdata::{PvStructure, ScalarType, ScalarValue};
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};

        let addr = std::net::TcpListener::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap();
        let src = source_pinned_at(addr);
        let peer: SocketAddr = "127.0.0.1:5000".parse().unwrap();
        let mut search = std::pin::pin!(src.searchable_from(b"US:LATE", peer));
        let first = std::future::poll_fn(|cx| std::task::Poll::Ready(search.as_mut().poll(cx)));
        assert!(
            first.await.is_pending(),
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
        let _server = PvaServer::start(Arc::new(upstream), config).unwrap();

        assert!(
            search.await,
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

    /// The search responder awaits each name on the thread that reads its
    /// socket, so the pvlist is matched elsewhere: the first poll of a
    /// SEARCH for a name the pvlist has not decided yet leaves its match on
    /// the lane.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_searchs_first_poll_matches_no_pvlist() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let src = make_source();
        src.set_pvlist(pvlist(".* DENY\n"));
        let lane = MatchLane::pva_gateway().hold();
        let mut search =
            std::pin::pin!(src.searchable_from(b"GW:PV", "10.1.2.3:5076".parse().unwrap()));
        let first = search
            .as_mut()
            .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()));
        assert!(first.is_pending(), "matched on the first poll");
        assert_eq!(lane.waiting(), 1, "the SEARCH's match waits on the lane");
        drop(lane);
        assert!(!search.await);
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
            src.searchable_from(b"US:HELD", "127.0.0.1:5000".parse().unwrap())
                .await,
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

    /// What `lookup` answers on its first poll, the one poll the search
    /// responder gives it before looking it up in the background.
    #[cfg(tokio_backend)]
    fn on_the_spot(lookup: impl std::future::Future<Output = bool>) -> Option<bool> {
        let lookup = std::pin::pin!(tokio::task::unconstrained(lookup));
        match lookup.poll(&mut std::task::Context::from_waker(std::task::Waker::noop())) {
            std::task::Poll::Ready(found) => Some(found),
            std::task::Poll::Pending => None,
        }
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
        src.store_policy(None, pvlist(".* ALLOW\n")).await;
        assert!(src.searchable_from(b"US:A", peer).await);
        assert_eq!(on_the_spot(src.searchable_from(b"US:A", peer)), Some(true));

        src.store_policy(None, pvlist(".* ALLOW\nUS:A DENY\n"))
            .await;
        assert_ne!(
            on_the_spot(src.searchable_from(b"US:A", peer)),
            Some(true),
            "answered from the list the reload replaced"
        );
        assert!(!src.searchable_from(b"US:A", peer).await);
        assert!(!src.has_pv_checked(b"US:A", ctx).await);
    }

    /// A match on the lane when a reload lands answers from the list it
    /// began on, so the CREATE it serves is told the name exists; the
    /// channel then opens under the new list, which closes it, and the
    /// next CREATE is refused.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_match_in_flight_across_a_reload_opens_no_channel() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (upstream, _pv) = writable_upstream("US:A");
        let src = source_pinned_at(upstream.tcp_addr());
        let ctx = make_ctx("", "", "anonymous");
        src.store_policy(None, pvlist(".* ALLOW\n")).await;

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
        src.store_policy(None, pvlist(".* ALLOW\nUS:A DENY\n"))
            .await;
        drop(lane);
        assert!(
            create.await.unwrap(),
            "the match answered from the list it began on"
        );

        let (tx, mut closed) = tokio::sync::mpsc::unbounded_channel();
        src.notify_channel_open(b"US:A", &ctx, &ChannelControl::new(1, tx));
        assert_eq!(closed.try_recv().ok().map(|c| c.sid()), Some(1));
        assert!(!src.has_pv_checked(b"US:A", ctx).await);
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
        src.store_policy(None, pvlist(pvlist_text)).await;
        let gateway = PvaServer::start(src.clone(), PvaServerConfig::isolated()).unwrap();
        let sock = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let lane = MatchLane::pva_gateway().hold();
        assert!(!search_claims(&sock, gateway.config().udp_port, 1, name).await);
        assert_eq!(lane.waiting(), 1, "the SEARCH's lookup waits on the lane");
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
        src.store_policy(None, denying.clone()).await;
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
        src.store_policy(None, allowing.clone()).await;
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
        src.store_policy(None, pvlist(".* ALLOW\nUS:B DENY\n"))
            .await;
        assert!(!src.searchable_from(b"US:B", peer).await);
        assert_eq!(on_the_spot(src.searchable_from(b"US:B", peer)), Some(false));

        src.store_policy(None, pvlist(".* ALLOW\n")).await;
        assert!(src.searchable_from(b"US:B", peer).await);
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

        // bob (LRU) must be gone; alice and charlie must be present.
        {
            let pool = src.identities.pool.lock();
            assert!(
                !pool
                    .slots
                    .contains_key(&UpstreamIdentityKey::from_ctx(&bob)),
                "bob (LRU) must be evicted"
            );
            assert!(
                pool.slots
                    .contains_key(&UpstreamIdentityKey::from_ctx(&alice)),
                "alice (MRU) must be retained"
            );
            assert!(
                pool.slots
                    .contains_key(&UpstreamIdentityKey::from_ctx(&charlie)),
                "charlie (newest) must be retained"
            );
        }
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

    /// The identities the pool holds.
    fn pooled(src: &GatewayChannelSource) -> Vec<String> {
        let mut held: Vec<String> = src
            .identities
            .pool
            .lock()
            .slots
            .keys()
            .map(|key| key.account.to_string())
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

    /// A full pool whose every identity has a lease alive refuses a new
    /// identity at once and keeps the busy ones; an anonymous peer, which
    /// takes no slot, is still served.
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
            .expect("carol is refused");
        assert!(refused.to_string().contains("in flight"), "{refused}");
        assert_eq!(pooled(&src), ["alice"]);
        let anonymous = src
            .identities
            .client_for(&make_ctx("h", "", "anonymous"))
            .unwrap();
        assert!(Arc::ptr_eq(&anonymous.client, &src.identities.base));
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

    // ---- re-framing a lagged subscriber from the merged snapshot -------

    use epics_pva_rs::proto::{BitSet, ByteOrder};
    use epics_pva_rs::pvdata::encode::decode_pv_field_with_bitset;
    use epics_pva_rs::pvdata::{ScalarType, ScalarValue};

    /// R19-44: the frame a lagged subscriber gets is a RE-FRAME of the merged
    /// snapshot — every leaf present, every leaf marked changed — not the next
    /// delta. This is the boundary the defect lived on: a leaf that moved ONLY
    /// in a dropped event (an alarm going MAJOR) must still reach the client,
    /// and a delta cannot carry it (pva2pva accumulates the changed bits and
    /// copies the merged values instead, `moncache.cpp:156-174`).
    #[test]
    fn lag_reframes_every_leaf_of_the_merged_snapshot() {
        // Structure { a: Int, b: Int }: bit 0 = struct, bit 1 = a, bit 2 = b.
        let desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                ("a".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                ("b".to_string(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        };
        // The merged snapshot: `b` moved in an event this subscriber never saw.
        let merged = {
            let mut s = epics_pva_rs::pvdata::PvStructure::new("");
            s.fields
                .push(("a".to_string(), PvField::Scalar(ScalarValue::Int(7))));
            s.fields
                .push(("b".to_string(), PvField::Scalar(ScalarValue::Int(9))));
            PvField::Structure(s)
        };

        let body =
            reframe_raw_body_after_lag(&merged, &desc, ByteOrder::Little).expect("re-framed body");

        let mut cur = std::io::Cursor::new(body.as_ref());
        let changed = BitSet::decode(&mut cur, ByteOrder::Little).expect("changed");
        assert!(
            changed.get(1) && changed.get(2),
            "every leaf is marked changed"
        );
        let decoded =
            decode_pv_field_with_bitset(&desc, &changed, 0, &mut cur, ByteOrder::Little).unwrap();
        assert_eq!(
            decoded, merged,
            "the dropped events' values ride the re-frame; a delta would carry only its own leaf"
        );

        // Loss is still signalled: after a drop any leaf may have taken an
        // intermediate value the subscriber never observed.
        let overrun = BitSet::decode(&mut cur, ByteOrder::Little).expect("overrun");
        assert!(
            overrun.get(1) && overrun.get(2),
            "every re-framed leaf is flagged overrun: {overrun:?}"
        );
    }

    /// A scalar channel has one leaf and no struct bit — the same rule, on the
    /// degenerate shape.
    #[test]
    fn lag_reframes_a_scalar_channel() {
        let desc = FieldDesc::Scalar(ScalarType::Double);
        let value = PvField::Scalar(ScalarValue::Double(42.0));

        let body =
            reframe_raw_body_after_lag(&value, &desc, ByteOrder::Little).expect("re-framed body");

        let mut cur = std::io::Cursor::new(body.as_ref());
        let changed = BitSet::decode(&mut cur, ByteOrder::Little).expect("changed");
        assert!(changed.get(0), "the scalar leaf is marked changed");
        let decoded =
            decode_pv_field_with_bitset(&desc, &changed, 0, &mut cur, ByteOrder::Little).unwrap();
        assert_eq!(decoded, value);
        let overrun = BitSet::decode(&mut cur, ByteOrder::Little).expect("overrun");
        assert!(overrun.get(0), "the lost intermediate values are flagged");
    }

    #[test]
    fn value_overrun_paths_lists_struct_top_fields() {
        let mut s = epics_pva_rs::pvdata::PvStructure::new("epics:nt/NTScalar:1.0");
        s.fields.push((
            "value".to_string(),
            PvField::Scalar(ScalarValue::Double(1.0)),
        ));
        s.fields
            .push(("alarm".to_string(), PvField::Scalar(ScalarValue::Int(0))));
        let paths = value_overrun_paths(&PvField::Structure(s));
        assert_eq!(paths, vec!["value".to_string(), "alarm".to_string()]);

        // A non-structure value reports no overrun (no gateway PV produces one).
        assert!(value_overrun_paths(&PvField::Scalar(ScalarValue::Double(1.0))).is_empty());
    }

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
    /// one-deep queues squashing, and their forwarders lagging when they fall
    /// behind; each stream must stay strictly increasing across a squash or
    /// a lag's re-frame, and end on the newest value.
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
            );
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
        let (_, mut cooked, _) = src
            .subscribe_inner(src.cache.clone(), "ORD:PV", None, 1, Some)
            .await
            .expect("cooked open")
            .expect("cooked subscribe");
        let (_, mut raw, _) = src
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
                "{stream}: the slow consumer must have lagged: {seen:?}"
            );
            assert!(
                seen.windows(2).all(|w| w[0] < w[1]),
                "{stream}: an update older than, or equal to, one already delivered: {seen:?}"
            );
            assert_eq!(seen.last(), Some(&(N as f64)), "{stream}: {seen:?}");
        }
    }

    /// Cooked/typed fanout loss accounting: when a subscriber's broadcast
    /// receiver lags (its forwarder fell behind while the upstream kept
    /// producing), the update its forwarder sends next must carry the lost
    /// leaves in its `overrun` set (pva2pva moncache.cpp:160-168).
    /// Server-side accounting: the cooked DATA frame's trailing overrun bitset
    /// stays hard-empty, as pvxs's is (servermon.cpp:174-176) — only the raw
    /// forwarder puts overrun bits on the wire.
    #[tokio::test]
    async fn cooked_fanout_reframes_the_snapshot_on_subscriber_lag() {
        let src = make_source();
        src.cache.insert_test_entry("OV:PV").await;
        let (_seed, mut rx) = src
            .cache
            .subscribe("OV:PV", None, Duration::from_secs(2), || 0)
            .await
            .expect("the parked test entry");

        // Burst far past the broadcast buffer capacity with nothing reading,
        // so the receiver lags. Each value is FOLDED into the entry, so
        // `latest` is the merged snapshot a live upstream would leave behind —
        // 63.0, the value of the last event, which this subscriber never saw.
        let mk = |v: f64| {
            let mut s = epics_pva_rs::pvdata::PvStructure::new("epics:nt/NTScalar:1.0");
            s.fields
                .push(("value".to_string(), PvField::Scalar(ScalarValue::Double(v))));
            PvField::Structure(s)
        };
        for i in 0..64 {
            src.cache.test_publish("OV:PV", mk(i as f64)).await;
        }
        let Delivery::Resync { seed, .. } = rx.next().await else {
            panic!("a lagging receiver resumes from the merged snapshot");
        };

        // R19-44: the post-lag update is a RE-FRAME of the merged snapshot —
        // whole structure (`marked: None`), carrying the value of an event the
        // subscriber never received — and it names the lost leaves in `overrun`.
        // Forwarding the next delta instead would have shipped only that
        // event's own leaves, losing every transition inside the dropped range.
        let u = resynced_update(seed);
        assert!(
            u.overrun.iter().any(|p| p == "value"),
            "overrun must name the lost leaf, got {:?}",
            u.overrun
        );
        assert!(
            u.marked.is_none(),
            "a re-frame declares the WHOLE structure, not the last delta's leaves"
        );
        assert_eq!(
            *u.value,
            mk(63.0),
            "the re-frame must carry the snapshot AS OF THE LAG"
        );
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
