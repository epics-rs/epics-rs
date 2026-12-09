//! Per-PV upstream-channel cache for the PVA gateway.
//!
//! Mirrors `pva2pva/p2pApp/chancache.{h,cpp}` `ChannelCache` /
//! `ChannelCacheEntry` — a deduplicated map keyed by PV name. Each
//! entry owns one upstream connection and one upstream monitor task
//! (spun up on first interest, kept alive for the entry's lifetime),
//! plus a tokio broadcast channel that fans the upstream values out
//! to every downstream subscriber.
//!
//! The C++ version uses `epicsTimer` to expire entries that have lost
//! all interest; we use a simple periodic sweep (default 30 s) over
//! the map and prune entries whose `drop_poke` is false AND whose
//! broadcast sender has zero receivers. Downstream `subscribe()` calls
//! re-set `drop_poke = true` so a repeatedly-asked PV stays alive even
//! between bursts.
//!
//! "Interest" here means downstream MONITOR interest specifically — a
//! narrower predicate than C's `interested` (the set of ALL open
//! downstream channels, `chancache.cpp:121`). This is deliberate: the
//! gateway's one-shot GET / PUT / RPC / introspection ops bypass this
//! cache entirely (they would otherwise spawn a shared-identity upstream
//! monitor as a side effect), so only the MONITOR path ever creates an
//! entry. See `UpstreamEntry::is_retained` for the full rationale and
//! the (Low) cost of the narrowing.

// RTEMS-EXEC-MODEL-ALLOW(8): checked to pass on the exec backend under
// `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p epics-bridge-rs
// --features pva-gateway` (the gateway's spawns/timers ride the runtime::task
// seam; 672 run, 672 passed on this tree). The default exec-backend gate omits
// `pva-gateway`, so re-run that combo when touching this module.

use std::collections::{HashMap, HashSet};
use std::num::NonZeroU64;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::{Duration, Instant};

use parking_lot::RwLock;
use tokio::sync::{Mutex, Notify, broadcast};

use epics_base_rs::runtime::task::{Period, Reactor};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::context::ConnectHandle;
use epics_pva_rs::pvdata::{FieldDesc, PvField};
use epics_pva_rs::server_native::MonitorUpdate;
use epics_pva_rs::server_native::source::{ChannelControl, SourceRead};

use super::error::{GwError, GwResult};

/// Default broadcast channel capacity. Each downstream monitor's forwarder
/// moves events from here into its own queue, sized by the monitor's
/// queueSize, without waiting on the downstream; a forwarder that still
/// falls this far behind resumes from the merged snapshot
/// ([`Delivery::Resync`]).
pub const BROADCAST_CAPACITY: usize = 16;

/// Default cache cleanup period — matches p2pApp `cacheClean` 30 s.
pub const DEFAULT_CLEANUP_INTERVAL: Period = Period::from_secs(NonZeroU64::new(30).unwrap());

/// Default ceiling on cached entries. A misbehaving client searching
/// random PV names would otherwise cause the cache to grow until
/// `cleanup_interval` fires, holding one upstream-monitor task per
/// entry. 50 000 is comfortably above any real IOC's PV count and
/// well below typical heap/socket budgets.
pub const DEFAULT_MAX_ENTRIES: usize = 50_000;

// No negative-result cache: pva2pva's `ChannelCache::lookup`
// (`p2pApp/chancache.cpp:166-206`) keeps a failed/not-yet-connected
// name as a LIVE cache entry whose upstream channel observes a later
// connection — it has no negative-admission table that suppresses
// re-probing for a fixed TTL. A 30 s negative LRU here made a PV that
// appears shortly after a failed search stay "not found" until the TTL
// lapsed or an operator dropped the name. The
// probe-storm DoS the LRU originally guarded is bounded instead:
// existence probes open a connection-only `UpstreamHold`, never an
// upstream monitor, charged against `max_entries`, aged out by the
// cleaner and, while it has never connected, the first to yield a full
// cache to a new name, and a failed `lookup` removes its fresh monitor variant
// immediately via the `CleanupGuard` rather than pinning a task.

/// Per-PV upstream entry. One entry → one upstream channel → one
/// upstream monitor task → N downstream subscribers via broadcast.
pub struct UpstreamEntry {
    pub pv_name: String,
    /// The cached value and both fan-out streams, shared with the monitor
    /// task so it can publish without a reference to the entry.
    fanout: Arc<Fanout>,
    /// Background upstream monitor task. Aborted on entry drop.
    _monitor_task: AbortOnDrop,
    /// Sticky "recently used" bit, lowered by the cleanup tick.
    drop_poke: parking_lot::Mutex<bool>,
}

// **Invariant: a downstream monitor never throttles the upstream** (R18-25).
//
// One upstream monitor fans out to every downstream subscriber of the same
// (PV, credential). Nothing a single downstream does may slow that shared
// upstream, because the upstream is not its to slow: its co-subscribers are
// reading the same stream and a pause is not divisible.
//
// This is pva2pva's design, and it is explicit about it —
// `MonitorCacheEntry::monitorEvent` (`moncache.cpp:133-174`) polls the
// upstream dry (`while((update=monitor->poll()))`) with a bare
// `//TODO: flow control` where an upstream throttle would go, and absorbs
// a downstream that cannot keep up *in that downstream's own buffer*: its
// `overflowElement` accumulates the changed/overrun bitsets and takes the
// latest value, `ndropped` counts what was coalesced away, and the upstream
// keeps flowing for everyone else.
//
// The port does the same, structurally: each downstream forwarder owns a
// [`FanoutRx`] and its monitor's queue, sized by the monitor's queueSize, and
// a slow downstream squashes into that queue's tail (`subscribe_raw_inner` /
// `subscribe_inner` in `source.rs`). That is the overflow element. A
// forwarder that itself falls behind lags its OWN receiver, which resyncs to
// the merged snapshot, re-framed with every leaf marked overrun.
//
// What used to be here — a `PauseControl` that reference-counted per-op
// pipeline-window votes and drove the upstream client's `Pauser` — could not
// be made correct: an op became a *voter* only by crossing its own LOW
// watermark, so a non-pipelined downstream never voted, and the aggregate
// "pause iff every voting op wants pause" then ignored it entirely. One slow
// pipelined client paused the shared upstream and every healthy co-subscriber
// starved with no way to resume it. Deleting the throttle is what closes that
// family: there is no sink to drive, so no vote can strand anyone.

#[derive(Default)]
struct EntryState {
    /// Most recent value seen on the upstream monitor: the merge of every
    /// upstream event since the snapshot began (a first event, an
    /// introspection change, or a disconnect starts a new one). A delta
    /// event's changed leaves are decoded into it in place
    /// (`apply_monitor_event`), so this is always a whole structure.
    ///
    /// It carries no mark set of its own, because a monitor seed built from
    /// it does not declare one: pva2pva's seed is `elem->changedBitSet->set(0)`
    /// — the ROOT bit, "all changed" (`moncache.cpp:304-312`). See
    /// `monitor_seed`, the one owner of that rule.
    ///
    /// Downstream may have been served it, so the end of its subscription
    /// removes it with a boundary ([`Fanout::end`]); a lost connection
    /// removes it without one, the downstream channels' close standing for
    /// it ([`Fanout::disconnected`]).
    latest: Option<Snapshot>,
    /// The descriptor `latest` was decoded under: the `Arc` the client hands
    /// every frame of that upstream INIT cycle. Each INIT allocates a new
    /// one, so a frame's descriptor is compared only when its `Arc` is new.
    introspection: Option<Arc<FieldDesc>>,
    /// Boundaries sent so far, so a subscriber that dropped events can tell
    /// whether one was among them (`FanoutRx::resync`).
    boundaries: u64,
    /// The cache's rights epoch as of the last rights-change marker this
    /// fan-out sent ([`mark_rights_change`]).
    rights: u64,
    /// The id of the upstream subscription whose callbacks act on this
    /// fan-out ([`Fanout::open_subscription`]). Its end ([`Fanout::end`]) or
    /// a frame that fails to decode moves it past every id handed out, so no
    /// subscription is live until the monitor task opens the next.
    subscription: u64,
}

/// The merged upstream value and the byte order its upstream speaks.
struct Snapshot {
    value: PvField,
    order: epics_pva_rs::proto::ByteOrder,
}

/// A frame that did not decode completely. It took the snapshot it was
/// being folded into, whose byte order `revoked` carries.
#[cfg_attr(test, derive(Debug))]
struct Torn {
    revoked: Option<epics_pva_rs::proto::ByteOrder>,
}

/// An upstream subscription's claim on a [`Fanout`]. Only the live one's
/// frames and connection events act on it, so the late callbacks of a
/// subscription torn down for a restart are inert.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct SubscriptionId(u64);

/// What [`Fanout::publish`] did with one upstream frame.
#[derive(Debug, PartialEq, Eq)]
enum Published {
    /// Folded into the snapshot; fanned out unless it changed the type.
    Folded,
    /// It did not decode, so its subscription has ended and the snapshot is
    /// revoked. The caller restarts the upstream monitor.
    Undecodable,
    /// Its subscription is no longer the live one.
    Stale,
}

/// The monitor seed for a cached snapshot — the ONE place the gateway
/// decides what a downstream seed declares (R18-28).
///
/// pva2pva seeds a starting `MonitorUser` with the cache's merged element
/// and marks the **root** bit: `elem->pvStructurePtr->copy(*lval);
/// elem->changedBitSet->set(0); // indicate all changed`
/// (`moncache.cpp:304-312`) — *not* the union of the upstream marks that
/// built `lval`. Our encoder cannot emit bit 0 (`pvdata/encode.rs`
/// trims to leaves), so the decodable equivalent is the canonical full leaf
/// bitset, which is exactly what `SourceRead { marked: None }` frames.
/// Routing every seed through this function makes "a seed is whole-structure"
/// hold by construction: no caller can hand the server a partial mask.
///
/// A `None` return means no upstream event has arrived yet (pva2pva's
/// `!havedata`, `moncache.cpp:285` + `:304`), so there is no seed frame at
/// all: the downstream monitor's first frame is the first upstream update.
fn monitor_seed(state: &EntryState) -> Option<SourceRead> {
    state
        .latest
        .as_ref()
        .map(|snapshot| SourceRead::from(snapshot.value.clone()))
}

/// One upstream monitor's cached value and its two downstream fan-out
/// streams, under pva2pva's one entry mutex (`moncache.cpp:131` in
/// `monitorEvent`, `:279` in `MonitorUser::start`): an event is cached and
/// sent, and a subscriber registers and takes its seed, each under
/// `publish`, so a subscriber gets every event once — in its seed or on its
/// stream.
struct Fanout {
    publish: parking_lot::Mutex<()>,
    state: RwLock<EntryState>,
    /// Pulsed by each frame that leaves a snapshot where there was none: the
    /// first event, and the first after a revocation. `await_snapshot` waits
    /// on it.
    snapshot_ready: Notify,
    tx: broadcast::Sender<MonitorUpdate>,
    /// Raw MONITOR DATA bodies (`changed | value | overrun`), refcounted so
    /// every raw subscriber shares one allocation.
    tx_raw: broadcast::Sender<crate::pva_gateway::source::RawEvent>,
    /// The cache's rights epoch ([`ChannelCache::rights_changed`]).
    rights: Arc<AtomicU64>,
}

impl Fanout {
    fn new(capacity: usize, rights: Arc<AtomicU64>) -> Self {
        let state = EntryState {
            rights: rights.load(Ordering::Acquire),
            ..EntryState::default()
        };
        Self {
            publish: parking_lot::Mutex::new(()),
            state: RwLock::new(state),
            snapshot_ready: Notify::new(),
            tx: broadcast::channel(capacity).0,
            tx_raw: broadcast::channel(capacity).0,
            rights,
        }
    }

    /// Make a new upstream subscription the live one, ending the previous.
    fn open_subscription(&self) -> SubscriptionId {
        let _held = self.publish.lock();
        let mut state = self.state.write();
        state.subscription += 1;
        SubscriptionId(state.subscription)
    }

    /// The live subscription of a fan-out that no monitor task drives.
    #[cfg(test)]
    fn live_subscription(&self) -> SubscriptionId {
        SubscriptionId(self.state.read().subscription)
    }

    /// Fold one frame of subscription `sub` into the cache and fan it out on
    /// both streams.
    fn publish(
        &self,
        sub: SubscriptionId,
        pv_name: &str,
        desc: &Arc<FieldDesc>,
        body: bytes::Bytes,
        order: epics_pva_rs::proto::ByteOrder,
    ) -> Published {
        use crate::pva_gateway::source::RawEvent;
        let _held = self.publish.lock();
        if self.state.read().subscription != sub.0 {
            return Published::Stale;
        }
        mark_rights_change(self, order);
        let outcome = match apply_monitor_event(&self.state, desc, &body, order) {
            Ok(outcome) => outcome,
            Err(Torn { revoked }) => {
                // pvxs resets the circuit on a MONITOR frame it cannot decode
                // (clientmon.cpp:601-605) and the reconnect's INIT brings a
                // complete first update. Folding this subscription's next
                // delta frame onto no snapshot would rebuild it from type
                // defaults.
                self.state.write().subscription += 1;
                if let Some(order) = revoked {
                    broadcast_boundary(self, order);
                }
                return Published::Undecodable;
            }
        };
        if outcome.refilled {
            self.snapshot_ready.notify_waiters();
        }
        if outcome.type_changed {
            tracing::warn!(
                pv = %pv_name,
                "pva-gateway: upstream introspection changed — \
                 emitting type-change boundary to downstream monitors \
                 (cache descriptor reset)"
            );
            // pvxs treats a type change as a subscription boundary
            // (ioc/pvalink_channel.cpp:342-351 `onTypeChange()`): the new body
            // under a downstream's original INIT descriptor is undecodable, so
            // the boundary (MONITOR FINISH downstream) replaces it, on both
            // streams.
            broadcast_boundary(self, order);
            return Published::Folded;
        }
        // A decoded subscriber registers under `publish`, so with none now
        // no one can take this update.
        if self.tx.receiver_count() > 0
            && let Some(update) = self.decoded_update(desc, &outcome.changed)
        {
            let _ = self.tx.send(update);
        }
        let _ = self.tx_raw.send(RawEvent {
            body,
            byte_order: order,
            type_changed: false,
            rights_changed: false,
            intro: Some(desc.clone()),
        });
        Published::Folded
    }

    /// The decoded stream's update for the frame just folded in: the merged
    /// snapshot, marked with that frame's own changed leaves, as pva2pva
    /// copies the upstream changedBitSet onto each element
    /// (`moncache.cpp:142,187`). A set root bit is the whole structure,
    /// which has no path: `marked: None`.
    fn decoded_update(
        &self,
        desc: &FieldDesc,
        changed: &epics_pva_rs::proto::BitSet,
    ) -> Option<MonitorUpdate> {
        let value = self.state.read().latest.as_ref()?.value.clone();
        let marked = (!changed.get(0))
            .then(|| epics_pva_rs::pvdata::encode::changed_bitset_paths(desc, changed).into());
        Some(MonitorUpdate {
            value: value.into(),
            marked,
            type_changed: false,
            rights_changed: false,
            overrun: Vec::new(),
        })
    }

    /// A decoded subscriber, its seed, the boundary count it starts at, and
    /// what `rights_at` reads as it registers.
    fn subscribe(
        &self,
        rights_at: impl FnOnce() -> u64,
    ) -> (
        Option<SourceRead>,
        broadcast::Receiver<MonitorUpdate>,
        Start,
    ) {
        let _held = self.publish.lock();
        let state = self.state.read();
        let start = Start {
            boundaries: state.boundaries,
            rights_at: rights_at(),
        };
        (monitor_seed(&state), self.tx.subscribe(), start)
    }

    /// A raw subscriber, its seed, the byte order of the cached frame, and
    /// its [`Start`].
    fn subscribe_raw(
        &self,
        rights_at: impl FnOnce() -> u64,
    ) -> (
        Option<SourceRead>,
        Option<epics_pva_rs::proto::ByteOrder>,
        broadcast::Receiver<crate::pva_gateway::source::RawEvent>,
        Start,
    ) {
        let _held = self.publish.lock();
        let state = self.state.read();
        let start = Start {
            boundaries: state.boundaries,
            rights_at: rights_at(),
        };
        (
            monitor_seed(&state),
            state.latest.as_ref().map(|snapshot| snapshot.order),
            self.tx_raw.subscribe(),
            start,
        )
    }
}

/// Where a subscriber registered on a [`Fanout`]: the boundaries sent before
/// it, and the access version its source read under `publish`, so a rights
/// change marked later is in its stream and an earlier one is not.
struct Start {
    boundaries: u64,
    rights_at: u64,
}

/// What a downstream monitor's [`FanoutRx`] yields next.
pub enum Delivery<T> {
    /// The next upstream event.
    Event(T),
    /// This subscriber was too slow and events were dropped. Its stream now
    /// resumes after `seed`, the merged snapshot as of the drop, which the
    /// forwarder sends whole as a re-frame.
    Resync {
        seed: SourceRead,
        desc: Arc<FieldDesc>,
        order: epics_pva_rs::proto::ByteOrder,
    },
    /// A boundary was among the dropped events, or there is no snapshot to
    /// re-frame: end the downstream monitor as a boundary event does.
    Boundary,
    /// The upstream entry is gone.
    Closed,
}

/// One downstream monitor's place in an entry's fan-out. It never yields an
/// event older than, or equal to, one it already yielded: a lag moves the
/// receiver to the ring's tail together with the snapshot the re-frame is
/// built from, under `publish`, so the dropped events still in the ring are
/// never read after the newer re-frame.
pub struct FanoutRx<T> {
    entry: Arc<UpstreamEntry>,
    rx: broadcast::Receiver<T>,
    boundaries: u64,
    rights_at: u64,
}

impl<T> FanoutRx<T> {
    /// What the source's `rights_at` read as this subscriber registered.
    pub fn rights_at(&self) -> u64 {
        self.rights_at
    }
}

impl<T: Clone> FanoutRx<T> {
    pub async fn next(&mut self) -> Delivery<T> {
        match self.rx.recv().await {
            Ok(ev) => Delivery::Event(ev),
            Err(broadcast::error::RecvError::Lagged(_)) => self.resync(),
            Err(broadcast::error::RecvError::Closed) => Delivery::Closed,
        }
    }

    fn resync(&mut self) -> Delivery<T> {
        let fanout = &self.entry.fanout;
        let _held = fanout.publish.lock();
        let state = fanout.state.read();
        if state.boundaries != self.boundaries {
            return Delivery::Boundary;
        }
        let (Some(seed), Some(desc), Some(snapshot)) = (
            monitor_seed(&state),
            state.introspection.clone(),
            state.latest.as_ref(),
        ) else {
            return Delivery::Boundary;
        };
        let order = snapshot.order;
        self.rx = self.rx.resubscribe();
        Delivery::Resync { seed, desc, order }
    }
}

/// A frame folded into [`EntryState`].
#[derive(Debug, Clone)]
struct MonitorEventOutcome {
    /// No snapshot was cached before this frame, so it starts one.
    refilled: bool,
    /// The upstream introspection changed vs. the cached descriptor.
    type_changed: bool,
    /// The frame's changed bitset.
    changed: epics_pva_rs::proto::BitSet,
}

/// Decode one upstream raw monitor frame and fold it into `state`; [`Torn`]
/// when it does not decode completely.
///
/// BUG 2: this runs for EVERY upstream monitor event so a gateway GET
/// (`UpstreamEntry::snapshot` → `get_value`) always returns the
/// CURRENT upstream value. Pre-fix the callback decoded only the first
/// event, freezing `state.latest` forever.
///
/// `body` is the wire `changed | value | overrun` triplet. Its changed
/// leaves are decoded straight into the snapshot and the others keep their
/// value, so the snapshot is never rebuilt per event. A frame with no
/// snapshot to fold onto, which is an INIT cycle's complete first frame,
/// or an introspection change starts a new snapshot from the type's
/// defaults.
fn apply_monitor_event(
    state: &RwLock<EntryState>,
    desc: &Arc<FieldDesc>,
    body: &[u8],
    order: epics_pva_rs::proto::ByteOrder,
) -> Result<MonitorEventOutcome, Torn> {
    use epics_pva_rs::pvdata::encode::{
        TypeCache, decode_pv_field_with_bitset_into, default_value_for,
    };
    let mut cur = std::io::Cursor::new(body);
    let changed = epics_pva_rs::proto::BitSet::decode(&mut cur, order);
    let mut s = state.write();
    let s = &mut *s;
    let type_changed = s
        .introspection
        .as_ref()
        .is_some_and(|cached| !Arc::ptr_eq(cached, desc) && **cached != **desc);
    // Every frame takes the snapshot out and only a completely decoded one
    // puts it back, so a torn copy is never left to serve.
    let prior = s.latest.take();
    let torn = Torn {
        revoked: prior.as_ref().map(|snapshot| snapshot.order),
    };
    let refilled = prior.is_none();
    let Ok(changed) = changed else {
        return Err(torn);
    };
    let mut value = match prior {
        Some(snapshot) if !type_changed => snapshot.value,
        _ => default_value_for(desc),
    };
    if decode_pv_field_with_bitset_into(
        &mut value,
        desc,
        &changed,
        0,
        &mut cur,
        order,
        &mut TypeCache::new(),
    )
    .is_err()
    {
        return Err(torn);
    }
    s.latest = Some(Snapshot { value, order });
    s.introspection = Some(desc.clone());
    Ok(MonitorEventOutcome {
        refilled,
        type_changed,
        changed,
    })
}

/// Emit a subscription-boundary marker to **both** downstream fanout
/// streams — the raw `tx_raw` (`RawEvent { type_changed: true }`) and the
/// decoded `tx` (`MonitorUpdate::type_change()`). Single owner of the
/// "a boundary reaches every downstream monitor" invariant: a downstream
/// monitor takes the raw fast path only with a full field mask, no
/// pipeline, and no server-side filter — otherwise it is on the decoded
/// path. A boundary (upstream descriptor change or the end of the upstream
/// subscription) MUST reach it on whichever stream it subscribed, or it
/// keeps serving values under the stale INIT descriptor. Every emit site —
/// [`Fanout::publish`] and [`Fanout::end`] — routes through here so none
/// can notify one stream and silently drop the other. Called under
/// `publish`.
/// Put a rights-change marker on both streams ahead of the frame published
/// next, once the cache's rights epoch moved past the last marker sent: the
/// frames published before it were posted under the rights they had, and the
/// downstream monitor re-checks read access at the marker, after them
/// ([`epics_pva_rs::server_native::source::RightsChanges::InStream`]). Called
/// under `publish`.
fn mark_rights_change(fanout: &Fanout, byte_order: epics_pva_rs::proto::ByteOrder) {
    let now = fanout.rights.load(Ordering::Acquire);
    {
        let mut state = fanout.state.write();
        if state.rights == now {
            return;
        }
        state.rights = now;
    }
    let _ = fanout.tx_raw.send(crate::pva_gateway::source::RawEvent {
        body: bytes::Bytes::new(),
        byte_order,
        type_changed: false,
        rights_changed: true,
        intro: None,
    });
    let _ = fanout.tx.send(MonitorUpdate::rights_change());
}

fn broadcast_boundary(fanout: &Fanout, byte_order: epics_pva_rs::proto::ByteOrder) {
    fanout.state.write().boundaries += 1;
    let _ = fanout.tx_raw.send(crate::pva_gateway::source::RawEvent {
        body: bytes::Bytes::new(),
        byte_order,
        type_changed: true,
        rights_changed: false,
        intro: None,
    });
    let _ = fanout.tx.send(MonitorUpdate::type_change());
}

impl Fanout {
    /// Subscription `sub` lost its upstream connection: its snapshot is no
    /// longer live, so a subscriber attaching during the outage waits for
    /// the reconnect's first frame. Nothing is sent downstream. A downstream
    /// monitor learns of the loss from its channel's close
    /// ([`Downstream::lose`]), on which its client re-creates it, as p4p
    /// masks its upstream monitor's disconnect for the upstream connect to
    /// close the downstream channels (`pvxs_gw.cpp:111-123`, `:692`). A
    /// boundary here would end each downstream monitor for good: a client
    /// takes the MONITOR FINISH it becomes as end-of-stream (pvxs
    /// `clientmon.cpp:743-744`).
    fn disconnected(&self, sub: SubscriptionId) {
        let _held = self.publish.lock();
        let mut state = self.state.write();
        if state.subscription == sub.0 {
            state.latest = None;
        }
    }

    /// Subscription `sub` ended, never to deliver again: its snapshot is
    /// revoked and every downstream monitor on it ends with a boundary
    /// (MONITOR FINISH), as p4p finishes its downstream monitors on an
    /// upstream `Finished` (`pvxs_gw.cpp:626-641`). It ends once: no later
    /// callback of `sub` acts on this fan-out.
    fn end(&self, sub: SubscriptionId) {
        let _held = self.publish.lock();
        let order = {
            let mut state = self.state.write();
            if state.subscription != sub.0 {
                return;
            }
            state.subscription += 1;
            state
                .latest
                .take()
                .map_or(epics_pva_rs::proto::ByteOrder::Little, |s| s.order)
        };
        broadcast_boundary(self, order);
    }
}

impl UpstreamEntry {
    /// The downstream monitor seed for this entry's cached snapshot — the
    /// merged upstream value, declared whole-structure, or `None` when no
    /// upstream event has arrived yet. See `monitor_seed` for the rule and
    /// its pva2pva citation; this is a thin accessor so that rule has exactly
    /// one owner.
    pub fn snapshot(&self) -> Option<SourceRead> {
        monitor_seed(&self.fanout.state.read())
    }

    /// Cached introspection if known.
    pub fn introspection(&self) -> Option<Arc<FieldDesc>> {
        self.fanout.state.read().introspection.clone()
    }

    /// Subscribe to upstream events, with the seed: the cached snapshot,
    /// or `None` before the first event. An event lands in exactly one of
    /// the two (`Fanout`). The stream carries `MonitorUpdate` so an
    /// upstream descriptor change reaches decoded subscribers as a
    /// `type_changed` boundary.
    ///
    /// `rights_at` is read as the subscriber registers, ordered with the
    /// rights-change markers the stream carries ([`FanoutRx::rights_at`]).
    pub fn subscribe(
        self: &Arc<Self>,
        rights_at: impl FnOnce() -> u64,
    ) -> (Option<SourceRead>, FanoutRx<MonitorUpdate>) {
        self.poke();
        let (seed, rx, start) = self.fanout.subscribe(rights_at);
        let rx = FanoutRx {
            entry: self.clone(),
            rx,
            boundaries: start.boundaries,
            rights_at: start.rights_at,
        };
        (seed, rx)
    }

    /// Raw-frame counterpart of [`Self::subscribe`]: upstream MONITOR DATA
    /// bodies verbatim, so the server skips its own `encode_pv_field`, plus
    /// the byte order of the cached frame.
    pub fn subscribe_raw(
        self: &Arc<Self>,
        rights_at: impl FnOnce() -> u64,
    ) -> (
        Option<SourceRead>,
        Option<epics_pva_rs::proto::ByteOrder>,
        FanoutRx<crate::pva_gateway::source::RawEvent>,
    ) {
        self.poke();
        let (seed, order, rx, start) = self.fanout.subscribe_raw(rights_at);
        let rx = FanoutRx {
            entry: self.clone(),
            rx,
            boundaries: start.boundaries,
            rights_at: start.rights_at,
        };
        (seed, order, rx)
    }

    /// Number of live downstream subscribers (broadcast receivers).
    pub fn subscriber_count(&self) -> usize {
        // Count both fan-out streams: typed PvField subscribers AND
        // raw-frame subscribers. The upstream monitor task should
        // stay alive when either path has consumers.
        self.fanout.tx.receiver_count() + self.fanout.tx_raw.receiver_count()
    }

    /// Single keep-predicate for both eviction paths: an entry is retained
    /// when it still holds its one-tick `drop_poke` grace (freshly spawned /
    /// recently looked up) or has at least one live downstream MONITOR
    /// subscriber.
    ///
    /// Deliberate deviation from C, NOT a mirror of it. pva2pva
    /// `cacheClean::expire` evicts on `!dropPoke && interested.empty()`
    /// (`chancache.cpp:121`), where `interested` is the set of ALL open
    /// downstream `GWChannel`s — every channel inserted at `createChannel`
    /// (`p2pApp/server.cpp:75-80`) regardless of whether it does
    /// GET/PUT/MONITOR/RPC. The Rust gateway cannot key retention on that
    /// set: its one-shot
    /// GET / PUT / RPC / introspection ops deliberately bypass this cache
    /// (`source.rs` `get_value` / `put_value*` / `get_introspection*` go
    /// straight to `cache.client()`), because routing them through a cache
    /// entry would spawn a shared-identity upstream monitor as a side effect
    /// — the leak removed in `source.rs` `put_value_checked`. Only the
    /// MONITOR path creates an entry, so retention here is exactly "monitor
    /// interest", by construction. The sole consequence of the narrowing is
    /// that a MONITOR opened after a monitor-less idle gap re-searches and
    /// reconnects the upstream (Low cost); no in-flight op can be stranded,
    /// because non-monitor ops never consult this cache.
    ///
    /// Pure read — it does NOT consume the grace; only `cleanup_tick` resets
    /// `drop_poke`. The cache-full emergency sweep in [`ChannelCache::lookup`] used
    /// `Arc::strong_count > 1`, which does not mean "has a subscriber": a
    /// subscribed-but-not-mid-lookup entry had `strong_count == 1` and was
    /// wrongly swept — silently killing the shared upstream monitor for
    /// every downstream subscriber. Retention is the RECEIVER count, which is
    /// what "monitor interest" actually is; routing both paths through this
    /// predicate makes that divergence unrepresentable, whatever else happens
    /// to hold an `Arc` (a forwarder task keeps one so it can re-frame from
    /// `latest` after a fanout lag).
    fn is_retained(&self) -> bool {
        *self.drop_poke.lock() || self.subscriber_count() > 0
    }

    fn poke(&self) {
        *self.drop_poke.lock() = true;
    }
}

/// Drop guard that aborts a spawned task when its owner is dropped.
pub(super) struct AbortOnDrop(pub(super) epics_base_rs::runtime::task::TaskAbortHandle);

impl Drop for AbortOnDrop {
    fn drop(&mut self) {
        self.0.abort();
    }
}

/// One cached upstream channel — pva2pva `ChannelCacheEntry`
/// (`p2pApp/chancache.h:103-125`). Groups the per-pvRequest upstream
/// monitors opened for a single PV name. The top-level cache
/// ([`ChannelCache::entries`]) is keyed by channel name; `cacheSize`, the
/// admission cap, and the cleaner counters all operate on this level
/// (channels), exactly as pva2pva reports `entries.size()` channels and
/// `cleanerDust` channels (`p2pApp/server.cpp:182-198`). Each channel
/// holds its own nested map of monitor variants keyed by serialized
/// downstream
/// pvRequest (pva2pva `mon_entries`, `chancache.h:123-125`): two
/// downstream monitors that ask for different field sets / `record._options`
/// / `_filter` chains each get their own upstream monitor opened with their
/// own request rather than all sharing one gateway-default stream
/// (`moncache.cpp:34-43`, `p2pApp/channel.cpp:157-224`). An empty
/// pvRequest key is the no-request default fanout (the ctx-less
/// `subscribe`/`subscribe_raw` paths, which carry no downstream request).
///
/// Splitting the two levels keeps `cacheSize` a *channel* count: one PV
/// asked for under three pvRequests is ONE cached channel with three
/// unique subscriptions, not three cache entries — so it consumes one slot
/// of the admission cap and increments `cleanerRemoved` by one when it ages
/// out, matching pva2pva.
struct ChannelEntry {
    /// Upstream monitor variants for this channel, keyed by serialized
    /// downstream pvRequest bytes (see [`pv_request_key`]). pva2pva
    /// `ChannelCacheEntry::mon_entries`.
    monitors: HashMap<Vec<u8>, Arc<UpstreamEntry>>,
    /// The upstream channel a search or channel admission opened, without a
    /// monitor — pva2pva `ChannelCacheEntry::channel`. `None` for a channel
    /// only the MONITOR path has asked for.
    upstream: Option<UpstreamHold>,
}

/// An upstream channel held open, connected or not, for as long as its cache
/// entry keeps it. The held [`ConnectHandle`] keeps the client's channel
/// referenced, so the client's idle reaper cannot collect a channel the cache
/// still counts; the channel searches and reconnects itself until the client
/// closes, and the connect's callbacks move `link` and close the
/// [`Downstream`] channels open on it when it disconnects.
struct UpstreamHold {
    link: Arc<HoldLink>,
    /// Where `link` is registered under `upstream`, for a channel attaching
    /// to read.
    downstream: Arc<Downstream>,
    upstream: String,
    /// Recency grace, lowered one cleaner tick at a time like
    /// [`UpstreamEntry::drop_poke`].
    poke: bool,
    /// `None` when the connect failed to open.
    connect: Option<ConnectHandle>,
}

/// A held upstream channel's connection state.
#[derive(Clone, Copy, Debug)]
enum Link {
    /// Opened at this instant and never connected since.
    Opening(Instant),
    Up,
    /// Disconnected at this instant.
    Down(Instant),
    /// The hold was dropped.
    Ended,
}

/// A hold's [`Link`], which its connect's callbacks move and admission waits
/// on.
struct HoldLink {
    link: parking_lot::Mutex<Link>,
    /// Pulsed at each change of `link`.
    changed: Notify,
}

impl HoldLink {
    fn new(link: Link) -> Arc<Self> {
        Arc::new(Self {
            link: parking_lot::Mutex::new(link),
            changed: Notify::new(),
        })
    }

    fn get(&self) -> Link {
        *self.link.lock()
    }

    /// `to` applied to the link unless the hold has ended, which no later
    /// callback leaves; whether it changed.
    fn update(&self, to: impl FnOnce(Link) -> Option<Link>) -> bool {
        let changed = {
            let mut link = self.link.lock();
            match to(*link) {
                Some(next) if !matches!(*link, Link::Ended) => {
                    *link = next;
                    true
                }
                _ => false,
            }
        };
        if changed {
            self.changed.notify_waiters();
        }
        changed
    }

    /// The first link `done` accepts.
    async fn wait_for(&self, done: impl Fn(Link) -> bool) -> Link {
        loop {
            let changed = self.changed.notified();
            tokio::pin!(changed);
            changed.as_mut().enable();
            let link = self.get();
            if done(link) {
                return link;
            }
            changed.await;
        }
    }
}

/// The downstream channels open on each upstream channel: p4p
/// `GWUpstream::dschans` (`pvxs_gw.h:83`), which its upstream's disconnect
/// closes and for which its sweep keeps the upstream (`pvxs_gw.cpp:111-123`,
/// `:919`). Kept by upstream name and shared with each hold of that name, not
/// in one hold: the server reports a channel's open and close synchronously,
/// while holds sit behind the cache's async lock, and an operator drop may
/// replace a hold under open channels. Each live hold's link is here too, so
/// a channel attaching reads its upstream's connection as p4p reads
/// `connector->connected()` (`pvxs_gw.cpp:818-823`).
#[derive(Default)]
struct Downstream(parking_lot::Mutex<DownstreamChannels>);

#[derive(Default)]
struct DownstreamChannels {
    /// Each upstream's open downstream channels; an upstream is listed only
    /// while one is open.
    by_upstream: HashMap<String, HashSet<ChannelControl>>,
    /// The upstream each open downstream channel attached to, so its close
    /// detaches from that one whatever the pvlist maps its name to by then.
    attached: HashMap<ChannelControl, String>,
    /// The link of each upstream's live hold.
    links: HashMap<String, Arc<HoldLink>>,
}

impl Downstream {
    /// Attaches `channel` to `upstream`, and closes it unless `upstream`'s
    /// hold is connected: a loss or drop before the attach closed nothing.
    /// Read after the insert, the link misses no loss: one landing later
    /// closes the channel through [`Self::close_on`].
    fn attach(&self, upstream: &str, channel: &ChannelControl) {
        let up = {
            let c = &mut *self.0.lock();
            c.by_upstream
                .entry(upstream.to_owned())
                .or_default()
                .insert(channel.clone());
            c.attached.insert(channel.clone(), upstream.to_owned());
            c.links
                .get(upstream)
                .is_some_and(|link| matches!(link.get(), Link::Up))
        };
        if !up {
            channel.close();
        }
    }

    fn register(&self, upstream: &str, link: &Arc<HoldLink>) {
        self.0
            .lock()
            .links
            .insert(upstream.to_owned(), Arc::clone(link));
    }

    /// Unregisters `link` unless a newer hold of `upstream` replaced it.
    fn unregister(&self, upstream: &str, link: &Arc<HoldLink>) {
        let c = &mut *self.0.lock();
        if c.links.get(upstream).is_some_and(|l| Arc::ptr_eq(l, link)) {
            c.links.remove(upstream);
        }
    }

    /// `link` went from connected to disconnected: close what is open on
    /// `upstream`.
    fn lose(&self, upstream: &str, link: &HoldLink) {
        if link.update(|link| matches!(link, Link::Up).then(|| Link::Down(Instant::now()))) {
            self.close_on(upstream);
        }
    }

    fn detach(&self, channel: &ChannelControl) {
        let c = &mut *self.0.lock();
        let Some(upstream) = c.attached.remove(channel) else {
            return;
        };
        if let Some(open) = c.by_upstream.get_mut(&upstream) {
            open.remove(channel);
            if open.is_empty() {
                c.by_upstream.remove(&upstream);
            }
        }
    }

    fn in_use(&self, upstream: &str) -> bool {
        self.0.lock().by_upstream.contains_key(upstream)
    }

    /// Closes the downstream channels open on `upstream`.
    fn close_on(&self, upstream: &str) {
        let open: Vec<ChannelControl> = match self.0.lock().by_upstream.get(upstream) {
            Some(open) => open.iter().cloned().collect(),
            None => return,
        };
        for channel in open {
            channel.close();
        }
    }
}

impl UpstreamHold {
    fn new(
        link: Arc<HoldLink>,
        connect: Option<ConnectHandle>,
        upstream: &str,
        downstream: &Arc<Downstream>,
    ) -> Self {
        downstream.register(upstream, &link);
        Self {
            link,
            downstream: Arc::clone(downstream),
            upstream: upstream.to_owned(),
            poke: true,
            connect,
        }
    }

    async fn open(client: &PvaClient, pv_name: &str, downstream: &Arc<Downstream>) -> Self {
        let link = HoldLink::new(Link::Opening(Instant::now()));
        let (up, down) = (link.clone(), link.clone());
        let (lost, upstream) = (Arc::clone(downstream), pv_name.to_owned());
        let connect = client
            .connect(pv_name)
            .on_connect(move || {
                up.update(|_| Some(Link::Up));
            })
            .on_disconnect(move || lost.lose(&upstream, &down))
            .exec()
            .await
            .inspect_err(|e| {
                tracing::debug!(
                    pv = %pv_name,
                    error = %e,
                    "pva-gateway: upstream hold failed to open"
                )
            })
            .ok();
        Self::new(link, connect, pv_name, downstream)
    }

    fn is_connected(&self) -> bool {
        matches!(self.link.get(), Link::Up)
    }

    /// Whether its channel still searches and reconnects itself: not once the
    /// connect failed to open, nor once its client closed.
    fn is_driven(&self) -> bool {
        self.connect.as_ref().is_some_and(|connect| {
            std::pin::pin!(connect.closed())
                .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()))
                .is_pending()
        })
    }

    /// When it was opened, while it has never connected.
    fn opening_since(&self) -> Option<Instant> {
        match self.link.get() {
            Link::Opening(since) => Some(since),
            Link::Up | Link::Down(_) | Link::Ended => None,
        }
    }
}

/// An admission waiting on the link returns once the hold is gone.
impl Drop for UpstreamHold {
    fn drop(&mut self) {
        self.link.update(|_| Some(Link::Ended));
        self.downstream.unregister(&self.upstream, &self.link);
    }
}

impl ChannelEntry {
    fn new() -> Self {
        Self {
            monitors: HashMap::new(),
            upstream: None,
        }
    }

    /// Live downstream subscribers summed across this channel's monitor
    /// variants (decoded + raw fan-outs of each variant).
    fn subscriber_count(&self) -> usize {
        self.monitors.values().map(|e| e.subscriber_count()).sum()
    }

    /// `true` while the held upstream channel is connected, or once any
    /// variant's upstream has delivered ≥1 event (its snapshot is populated)
    /// — pva2pva per-channel `haveData`.
    fn connected(&self) -> bool {
        self.upstream
            .as_ref()
            .is_some_and(UpstreamHold::is_connected)
            || self
                .monitors
                .values()
                .any(|e| e.fanout.state.read().latest.is_some())
    }

    /// `true` while any variant still holds its `drop_poke` recency grace.
    fn drop_poke(&self) -> bool {
        self.monitors.values().any(|e| *e.drop_poke.lock())
    }
}

/// Remove the monitor variant `req_key` from `pv_name`'s channel, dropping
/// the channel entry itself when it has no remaining variant and holds no
/// upstream channel. The single shape used by every variant-removal site (the
/// lookup cleanup guard) so an emptied channel never lingers as a
/// zero-variant ghost in `cacheSize`.
fn remove_variant(map: &mut HashMap<String, ChannelEntry>, pv_name: &str, req_key: &[u8]) {
    if let Some(channel) = map.get_mut(pv_name) {
        channel.monitors.remove(req_key);
        if channel.monitors.is_empty() && channel.upstream.is_none() {
            map.remove(pv_name);
        }
    }
}

/// `pv_request`, or `None` when it selects every field and sets no option,
/// as no request does: the Rust default `{}`, pvxs's default `field()`
/// (`clientreq.cpp:297-301`) and an empty `record` all mean the default
/// monitor, so they key one variant and open one upstream monitor.
fn canonical_request(pv_request: Option<&PvField>) -> Option<&PvField> {
    fn no_leaves(field: &PvField) -> bool {
        matches!(field, PvField::Structure(s) if s.fields.iter().all(|(_, f)| no_leaves(f)))
    }
    let selects_all_without_options = |req: &PvField| {
        let PvField::Structure(req) = req else {
            return false;
        };
        req.fields.iter().all(|(name, member)| match name.as_str() {
            "field" => matches!(member, PvField::Structure(f) if f.fields.is_empty()),
            "record" => no_leaves(member),
            _ => false,
        })
    };
    pv_request.filter(|req| !selects_all_without_options(req))
}

/// Serialize a downstream pvRequest VALUE, in its [`canonical_request`]
/// form, into the key bytes for a [`ChannelEntry`]'s nested monitor-variant
/// map. Fixed little-endian so the key is stable regardless of the
/// downstream connection's byte order — it is a dedup key, never sent on
/// the wire (the forward path re-encodes per upstream connection). `None`
/// maps to the empty default-fanout key.
fn pv_request_key(pv_request: Option<&PvField>) -> Vec<u8> {
    match pv_request {
        Some(req) => epics_pva_rs::client_native::ops_v2::encode_pv_request_value(
            req,
            epics_pva_rs::proto::ByteOrder::Little,
        ),
        None => Vec::new(),
    }
}

/// Decide the re-subscribe delay for [`ChannelCache::spawn_upstream_monitor`]'s
/// reconnect loop after an upstream monitor subscription ends.
///
/// The returned `delay` is slept UNCONDITIONALLY before the loop re-issues
/// the upstream monitor — on a clean `MONITOR FINISH` (the wait returned
/// `Ok`) exactly as on a disconnect/error (`Err`). Without it a clean
/// FINISH (the upstream channel stays Active, only the IOID is
/// unregistered) would tight-loop INIT→FINISH→resubscribe with zero delay,
/// spinning the CPU. pva2pva treats unlisten as terminal
/// (moncache.cpp:214-236); the gateway reconnects transparently but must
/// never do so with zero delay.
///
/// `event_seen` is whether the just-ended subscription delivered at least
/// one upstream event during its lifetime:
/// - `true` (a healthy connection that dropped): the delay re-arms the
///   `floor` so the reconnect is prompt — mirrors ca_gateway/upstream.rs:896.
/// - `false` (a clean FINISH that ended without ever delivering an event,
///   or an immediate end): the delay keeps the grown `backoff` so repeated
///   immediate ends back off geometrically instead of spinning.
///
/// Returns `(delay, next_backoff)`: `delay` is slept now; `next_backoff` is
/// the running backoff for the following iteration, doubled toward `max`.
/// The delay is never zero — `floor` and `backoff` are both positive — so a
/// clean FINISH cannot busy-loop.
fn resubscribe_backoff(
    event_seen: bool,
    backoff: Duration,
    floor: Duration,
    max: Duration,
) -> (Duration, Duration) {
    let delay = if event_seen { floor } else { backoff };
    let next_backoff = std::cmp::min(delay * 2, max);
    (delay, next_backoff)
}

/// Process-wide cache. Handed to the gateway server source as an
/// `Arc<ChannelCache>`; cheap to clone (only the Arc is bumped).
pub struct ChannelCache {
    /// The executor every task this cache owns is spawned through — the
    /// cleanup tick, each upstream monitor, and the contended-lock orphan
    /// reaper in `lookup_with_request`'s drop guard. Held as a value so a
    /// `Drop` impl and the `ChannelSource` trait methods, neither of which
    /// can take an extra parameter, still spawn through a capability the
    /// caller had to prove it holds.
    reactor: Reactor,
    client: Arc<PvaClient>,
    /// Top-level cache, keyed by channel (PV) name — pva2pva
    /// `ChannelCache::entries` (`p2pApp/chancache.cpp:165-209`). Each
    /// [`ChannelEntry`] nests the per-pvRequest upstream monitors for that
    /// name, so `cacheSize`, the admission cap, and the cleaner counters
    /// all operate on channels, not monitor variants.
    entries: Arc<Mutex<HashMap<String, ChannelEntry>>>,
    /// Cleanup-tick handle. Aborted on `ChannelCache` drop.
    cleanup_task: parking_lot::Mutex<Option<epics_base_rs::runtime::task::TaskHandle<()>>>,
    /// Hard cap on the number of cached *channels* (`entries.len()`) —
    /// defends against probe-storm DoS where a client searches N random
    /// names and forces N upstream channels. A new channel past this limit
    /// returns `GwError::CacheFull`; adding another pvRequest *variant* to
    /// an already-cached channel does NOT consume a slot, matching pva2pva
    /// where the cap is on `ChannelCacheEntry` count, not `mon_entries`
    /// (a per-name variant accumulation is bounded instead by each idle
    /// variant aging out of its channel's nested map via the cleaner).
    max_entries: usize,
    /// Lifetime count of cleanup-tick sweeps (pva2pva `cleanerRuns`,
    /// `p2pApp/chancache.cpp:104-130`). Surfaced in the control status
    /// report so an operator can confirm the idle-eviction loop is live.
    cleaner_runs: AtomicU64,
    /// Lifetime count of entries evicted by the cleanup tick (pva2pva
    /// `cleanerDust`, same path). Distinguishes "cache shrank because
    /// idle entries aged out" from "downstream dropped its interest".
    cleaner_removed: AtomicU64,
    /// The downstream channels open on each upstream, closed when its hold
    /// disconnects or an operator `<prefix>:drop` / `:flush` removes its
    /// entry through [`Self::drop_entry`] / [`Self::flush`], the single
    /// removal owner.
    downstream: Arc<Downstream>,
    /// Moved by [`Self::rights_changed`]; each fan-out marks it in its
    /// streams ahead of the frame it publishes next.
    rights: Arc<AtomicU64>,
}

/// One cached channel's status row for the control report.
#[derive(Debug, Clone)]
pub struct EntryStatus {
    pub pv_name: String,
    /// The held upstream channel is connected, or upstream has delivered ≥1
    /// event (snapshot populated) on any of this channel's monitor variants.
    pub connected: bool,
    /// Live downstream subscribers across both fan-outs (decoded + raw),
    /// summed over this channel's monitor variants.
    pub subscribers: usize,
    /// Distinct downstream pvRequest variants (upstream monitors) open for
    /// this channel — pva2pva's per-channel "`<n>` unique subscription(s)"
    /// (`p2pApp/server.cpp:218,228`).
    pub subscriptions: usize,
    /// Idle-eviction grace bit (set while any variant is still poked).
    pub drop_poke: bool,
}

/// One cache's status for the control report: cleaner counters plus a
/// (possibly truncated) list of per-entry rows.
#[derive(Debug, Clone)]
pub struct CacheStatus {
    /// Total cached entries (before any row truncation).
    pub total: usize,
    /// Rows omitted from `entries` due to the row cap.
    pub truncated: usize,
    pub entries: Vec<EntryStatus>,
    pub cleaner_runs: u64,
    pub cleaner_removed: u64,
    pub max_entries: usize,
}

impl ChannelCache {
    /// Build a cache that will route upstream requests through `client`.
    /// Spawns a periodic cleanup task with the given interval; pass
    /// [`DEFAULT_CLEANUP_INTERVAL`] to match p2pApp's 30 s. The
    /// resulting cache uses [`DEFAULT_MAX_ENTRIES`] for its ceiling;
    /// override via [`Self::with_max_entries`] before publishing the
    /// `Arc` if a larger or smaller cap is needed.
    pub fn new(reactor: Reactor, client: Arc<PvaClient>, cleanup_interval: Period) -> Arc<Self> {
        Self::with_max_entries(reactor, client, cleanup_interval, DEFAULT_MAX_ENTRIES)
    }

    /// Variant of [`Self::new`] with an explicit max-entries cap.
    pub fn with_max_entries(
        reactor: Reactor,
        client: Arc<PvaClient>,
        cleanup_interval: Period,
        max_entries: usize,
    ) -> Arc<Self> {
        let cache = Arc::new(Self {
            reactor,
            client,
            entries: Arc::new(Mutex::new(HashMap::new())),
            cleanup_task: parking_lot::Mutex::new(None),
            max_entries,
            cleaner_runs: AtomicU64::new(0),
            cleaner_removed: AtomicU64::new(0),
            downstream: Arc::default(),
            rights: Arc::default(),
        });
        let weak = Arc::downgrade(&cache);
        let task = cache.reactor.spawn(async move {
            let mut tick = epics_base_rs::runtime::task::interval(cleanup_interval);
            tick.tick().await; // skip first immediate tick
            loop {
                tick.tick().await;
                let Some(c) = weak.upgrade() else { break };
                c.cleanup_tick().await;
            }
        });
        *cache.cleanup_task.lock() = Some(task);
        cache
    }

    /// Public accessor for the underlying client. Used by the source
    /// to issue one-shot GET / PUT through the same connection pool.
    pub fn client(&self) -> &Arc<PvaClient> {
        &self.client
    }

    /// The executor this cache spawns through. Callers that own an
    /// `Arc<ChannelCache>` — the gateway source, the control surface —
    /// take their capability from here rather than re-deriving one.
    pub fn reactor(&self) -> &Reactor {
        &self.reactor
    }

    /// Cheap, non-spawning probe for "is this PV in the cache right
    /// now?". Returns the cached entry if present (and pokes its
    /// recency bit), or `None` without inserting / spawning.
    ///
    /// Used by paths that act on an ALREADY-cached entry without wanting to
    /// resolve a miss, and simply skip when the entry is gone. The full
    /// `lookup` path remains for
    /// `has_pv`/`get_value`/`subscribe`/`is_writable` etc. that genuinely need
    /// to resolve (connect) the PV.
    pub async fn peek(&self, pv_name: &str) -> Option<Arc<UpstreamEntry>> {
        let map = self.entries.lock().await;
        // Existence probe by PV name: return any cached monitor variant for
        // the channel — callers here need only the entry, not a specific
        // request variant.
        let existing = map.get(pv_name)?.monitors.values().next()?.clone();
        existing.poke();
        Some(existing)
    }

    /// Name-only lookup — the default-fanout entry (empty pvRequest).
    /// Used by existence-warming paths that carry no downstream request
    /// (the ctx-less `subscribe`/`subscribe_raw` and existence probes).
    /// Delegates to [`Self::lookup_with_request`] with `None`.
    pub async fn lookup(
        &self,
        pv_name: &str,
        connect_timeout: Duration,
    ) -> GwResult<Arc<UpstreamEntry>> {
        self.lookup_with_request(pv_name, None, connect_timeout)
            .await
    }

    /// Look up or create the entry for `pv_name` under the downstream
    /// `pv_request` (`None` = the default-fanout key). Each distinct
    /// `(pv_name, serialized pv_request)` shares exactly one upstream
    /// monitor, opened with that request — pva2pva keys its monitor
    /// cache the same way (`p2pApp/moncache.cpp:34-43`,
    /// `p2pApp/channel.cpp:157-224`). Waits up to `connect_timeout` for the
    /// first upstream event so downstream callers see a populated
    /// `snapshot()` before this returns. Mirrors `pva2pva
    /// ChannelCache::lookup` blocking on `isConnected()`.
    ///
    /// Concurrency: spawn-and-insert happens under the same lock, so
    /// two concurrent lookups for the same key cannot each spawn an
    /// upstream monitor task. The wait for the first upstream event
    /// happens AFTER the lock is released so the lock is never held
    /// across the network round-trip.
    ///
    /// **Not-connected handling**: if the upstream never delivers a
    /// first event within `connect_timeout`, the freshly-inserted
    /// entry is removed before returning the error. This prevents a
    /// search storm vector where a typo'd PV name would otherwise
    /// pin an upstream-monitor task on every call until the next 30 s
    /// cleanup tick (review §3f). A subsequent lookup for the same key
    /// re-probes upstream — there is no negative-admission TTL that
    /// would keep a now-available PV "not found" (pva2pva parity, see
    /// the module-level note).
    ///
    /// **Cancel safety**: cleanup of the freshly-inserted entry uses
    /// a drop guard so an awaiting future being cancelled
    /// (`tokio::select!` losing, deadline-exceeded wrapper, etc.) does
    /// not leave the cache pinned.
    pub async fn lookup_with_request(
        &self,
        pv_name: &str,
        pv_request: Option<&PvField>,
        connect_timeout: Duration,
    ) -> GwResult<Arc<UpstreamEntry>> {
        let pv_request = canonical_request(pv_request);
        let req_key = pv_request_key(pv_request);
        let (entry, was_fresh) = {
            let mut map = self.entries.lock().await;
            // Existing variant for this (channel, request)? `.cloned()` ends
            // the immutable borrow so the else-branch can mutate `map`.
            let existing = map
                .get(pv_name)
                .and_then(|ch| ch.monitors.get(&req_key))
                .cloned();
            if let Some(existing) = existing {
                existing.poke();
                (existing, false)
            } else {
                // The admission cap counts CHANNELS (pva2pva
                // `ChannelCacheEntry` count), so only a brand-new channel
                // may be refused; adding another pvRequest variant to an
                // already-cached channel never trips it.
                if !map.contains_key(pv_name) && !self.make_room(&mut map) {
                    tracing::warn!(
                        pv = %pv_name,
                        len = map.len(),
                        cap = self.max_entries,
                        "pva-gateway: channel cache full, refusing new channel"
                    );
                    return Err(GwError::CacheFull(self.max_entries));
                }
                let fresh = self.spawn_upstream_monitor(pv_name, pv_request.cloned());
                map.entry(pv_name.to_string())
                    .or_insert_with(ChannelEntry::new)
                    .monitors
                    .insert(req_key.clone(), fresh.clone());
                (fresh, true)
            }
        };

        // Drop guard: removes the entry on early-exit (timeout OR
        // cancellation). Disarmed on success.
        struct CleanupGuard<'a> {
            cache: &'a ChannelCache,
            pv_name: &'a str,
            req_key: &'a [u8],
            armed: bool,
        }
        impl<'a> CleanupGuard<'a> {
            fn disarm(&mut self) {
                self.armed = false;
            }
        }
        impl<'a> Drop for CleanupGuard<'a> {
            fn drop(&mut self) {
                if !self.armed {
                    return;
                }
                // Remove the fresh-but-unconnected variant so a
                // cancellation race (caller's outer timeout / abort
                // dropping the future before await_snapshot returns)
                // does not pin an upstream-monitor task. Pruning an emptied
                // channel is the `remove_variant` owner's job. A later
                // lookup re-probes from scratch.
                if let Ok(mut map) = self.cache.entries.try_lock() {
                    remove_variant(&mut map, self.pv_name, self.req_key);
                    return;
                }
                // Lock contended — spawn a tiny task that takes the
                // async lock and removes the orphan. Without this,
                // the orphan survives a full cleanup TTL because
                // cleanup_tick treats drop_poke=true (initial state)
                // as "recently used, keep".
                let entries = self.cache.entries.clone();
                let pv_name = self.pv_name.to_string();
                let req_key = self.req_key.to_vec();
                self.cache.reactor.spawn(async move {
                    let mut map = entries.lock().await;
                    remove_variant(&mut map, &pv_name, &req_key);
                });
            }
        }

        let mut guard = CleanupGuard {
            cache: self,
            pv_name,
            req_key: &req_key,
            armed: was_fresh,
        };
        match self.await_snapshot(entry, connect_timeout).await {
            Ok(e) => {
                guard.disarm();
                Ok(e)
            }
            Err(e) => {
                // Guard fires on drop to remove the unconnected entry.
                // No negative-result record: the next lookup re-probes
                // upstream (pva2pva parity).
                Err(e)
            }
        }
    }

    /// Free a slot for a new channel if the cache is full; `false` when none
    /// can be freed. The channels the cleaner would evict go first, without
    /// consuming any grace (subscribers hold a `broadcast::Receiver`, not an
    /// `Arc<UpstreamEntry>`, so `is_retained` is the test, not a strong
    /// count). Then the monitor-less channel whose held upstream has gone
    /// longest without ever connecting yields, so names nobody serves cannot
    /// lock out one that is served. A hold a downstream channel is open on
    /// never yields.
    fn make_room(&self, map: &mut HashMap<String, ChannelEntry>) -> bool {
        if map.len() < self.max_entries {
            return true;
        }
        map.retain(|name, ch| {
            ch.monitors.retain(|_, e| e.is_retained());
            if ch.upstream.as_ref().is_some_and(|hold| !hold.poke) && !self.downstream.in_use(name)
            {
                ch.upstream = None;
            }
            !ch.monitors.is_empty() || ch.upstream.is_some()
        });
        if map.len() < self.max_entries {
            return true;
        }
        let never_connected = map
            .iter()
            .filter(|(name, ch)| ch.monitors.is_empty() && !self.downstream.in_use(name))
            .filter_map(|(name, ch)| Some((ch.upstream.as_ref()?.opening_since()?, name)))
            .min()
            .map(|(_, name)| name.clone());
        never_connected.is_some_and(|name| map.remove(&name).is_some())
    }

    /// Hold `pv_name`'s upstream channel open — opening it on first ask —
    /// poke its recency, and return its connection state. Only a brand-new
    /// channel may be refused by the admission cap, when
    /// [`Self::make_room`] frees no slot.
    async fn hold(
        &self,
        map: &mut HashMap<String, ChannelEntry>,
        pv_name: &str,
    ) -> GwResult<Arc<HoldLink>> {
        if !map.contains_key(pv_name) && !self.make_room(map) {
            tracing::warn!(
                pv = %pv_name,
                len = map.len(),
                cap = self.max_entries,
                "pva-gateway: channel cache full, refusing connection admission"
            );
            return Err(GwError::CacheFull(self.max_entries));
        }
        let channel = map
            .entry(pv_name.to_string())
            .or_insert_with(ChannelEntry::new);
        let hold = match &mut channel.upstream {
            Some(hold) if hold.is_driven() => hold,
            ended => {
                ended.insert(UpstreamHold::open(&self.client, pv_name, &self.downstream).await)
            }
        };
        hold.poke = true;
        Ok(hold.link.clone())
    }

    /// Answer a SEARCH for `pv_name` from the cache alone: `true` only when
    /// the channel is already connected upstream. A channel not yet held is
    /// opened and answered `false`; the client's next search finds it
    /// connected. pva2pva `ChannelCache::lookup` (`chancache.cpp:166-206`).
    pub async fn answer_search(&self, pv_name: &str) -> bool {
        let mut map = self.entries.lock().await;
        self.hold(&mut map, pv_name).await.is_ok()
            && map.get(pv_name).is_some_and(ChannelEntry::connected)
    }

    /// Admit a channel by upstream CONNECTION only (no monitor): hold it as
    /// [`Self::answer_search`] does and wait for it to connect, until
    /// `connect_timeout` after the upstream was last seen down. Every
    /// admission during one outage shares that one window, so a source asked
    /// again for a name its upstream lacks answers at once instead of waiting
    /// it out per ask. The held channel counts in `cacheSize`, is charged
    /// against the admission cap, is surfaced in the operator status report
    /// and is reachable by `:drop`/`:flush`.
    pub async fn admit_connection(&self, pv_name: &str, connect_timeout: Duration) -> GwResult<()> {
        let link = {
            let mut map = self.entries.lock().await;
            self.hold(&mut map, pv_name).await?
        };
        let closed = || {
            Err(GwError::Other(format!(
                "upstream channel {pv_name:?} closed before it connected"
            )))
        };
        let down_since = match link.get() {
            Link::Up => return Ok(()),
            Link::Opening(since) | Link::Down(since) => since,
            Link::Ended => return closed(),
        };
        let window = epics_base_rs::runtime::time::deadline_after(down_since, connect_timeout)
            .saturating_duration_since(Instant::now());
        // A closed client stops its channels resolving but not the hold, which
        // keeps `link` until it is dropped.
        let connected = async {
            tokio::select! {
                link = link.wait_for(|l| matches!(l, Link::Up | Link::Ended)) => {
                    matches!(link, Link::Up)
                }
                () = self.client.closed() => false,
            }
        };
        match epics_base_rs::runtime::task::timeout(window, connected).await {
            Ok(true) => Ok(()),
            Ok(false) => closed(),
            Err(_) => Err(GwError::UpstreamTimeout(pv_name.to_string())),
        }
    }

    /// Spawn an upstream monitor task and return a populated
    /// `UpstreamEntry`. The task writes directly into shared `Arc`s
    /// (state + snapshot signal + broadcast sender) so the entry
    /// itself doesn't have to exist before the task is spawned.
    ///
    /// **Auto-restart**: `pvmonitor_typed` returns when the upstream
    /// channel ends (transient I/O, IOC restart). Without restart,
    /// the cache entry would happily serve a stale `snapshot()`
    /// forever (review §3a). We wrap the call in a backoff loop so a
    /// re-subscribe is attempted on every drop. When the backoff hits
    /// the configured ceiling without a successful subscribe AND
    /// nobody is listening anymore, the loop exits and the cleanup
    /// tick eventually evicts the orphan entry.
    fn spawn_upstream_monitor(
        &self,
        pv_name: &str,
        pv_request: Option<PvField>,
    ) -> Arc<UpstreamEntry> {
        let fanout = Arc::new(Fanout::new(BROADCAST_CAPACITY, self.rights.clone()));

        let pv_name_owned = pv_name.to_string();
        let client = self.client.clone();
        let fanout_for_task = fanout.clone();
        // The downstream-forwarded pvRequest (if any) is re-cloned per
        // reconnect because each `pvmonitor_raw_frames_handle_with_request`
        // call consumes it; the client re-encodes it per upstream
        // connection.
        let pv_request_for_task = pv_request;

        let join = self.reactor.spawn(async move {
            let mut backoff = Duration::from_millis(250);
            let max_backoff = Duration::from_secs(30);
            // Whether the current subscription delivered any upstream event
            // before it ended. Set by `raw_cb` on each folded frame, read +
            // reset after the subscription ends to decide whether to re-arm the
            // backoff floor (healthy connection that dropped) or keep the
            // grown backoff (a clean MONITOR FINISH that ended without ever
            // delivering an event, or a frame that never decodes, must not
            // tight-loop).
            let event_seen = Arc::new(AtomicBool::new(false));
            loop {
                let sub = fanout_for_task.open_subscription();
                let restart = Arc::new(Notify::new());
                let restart_inner = restart.clone();
                let fanout_inner = fanout_for_task.clone();

                // final form: TRUE wire-bytes forwarding via
                // `pvmonitor_raw_frames_handle` — the upstream monitor
                // task never decodes the value. The body bytes flow
                // straight from upstream socket → broadcast →
                // downstream socket. We only decode lazily when
                // `state.latest` is genuinely needed (the cache's
                // first-event signal + future typed `subscribe()`
                // callers, which today are unused for the gateway
                // path).
                let pv_clone = pv_name_owned.clone();
                let event_seen_inner = event_seen.clone();
                let raw_cb =
                    move |desc: &Arc<FieldDesc>,
                          body: bytes::Bytes,
                          order: epics_pva_rs::proto::ByteOrder| {
                        match fanout_inner.publish(sub, &pv_clone, desc, body, order) {
                            Published::Folded => event_seen_inner.store(true, Ordering::Relaxed),
                            Published::Undecodable => restart_inner.notify_one(),
                            Published::Stale => {}
                        }
                    };
                // The upstream monitor's connection-state stream, not the
                // handle's end, says the upstream went: the handle
                // re-subscribes internally on a lost circuit and does not
                // return.
                let fanout_conn = fanout_for_task.clone();
                let pv_name_conn = pv_name_owned.clone();
                let conn_cb = move |ev: epics_pva_rs::client_native::ops_v2::MonitorConnEvent| {
                    use epics_pva_rs::client_native::ops_v2::MonitorConnEvent;
                    match ev {
                        MonitorConnEvent::Connected { .. } => {}
                        MonitorConnEvent::Disconnected => {
                            tracing::debug!(
                                pv = %pv_name_conn,
                                "pva-gateway: upstream monitor lost its connection — \
                                 revoking the cached value"
                            );
                            fanout_conn.disconnected(sub);
                        }
                        MonitorConnEvent::Finished => {
                            tracing::debug!(
                                pv = %pv_name_conn,
                                "pva-gateway: upstream monitor finished — \
                                 ending the downstream monitors on it"
                            );
                            fanout_conn.end(sub);
                        }
                    }
                };

                // Open the upstream monitor with the downstream's
                // forwarded pvRequest when one was captured (so the
                // upstream server applies the same field projection /
                // `record._options._filter` chain the client asked
                // for), else the default all-fields request. pva2pva
                // `p2pApp/channel.cpp:157-224` forwards the serialized
                // downstream pvRequest rather than a gateway default.
                let handle_result = match pv_request_for_task.clone() {
                    Some(req) => {
                        client
                            .pvmonitor_raw_frames_handle_with_request(
                                &pv_name_owned,
                                req,
                                raw_cb,
                                conn_cb,
                            )
                            .await
                    }
                    None => {
                        client
                            .pvmonitor_raw_frames_handle(&pv_name_owned, raw_cb, conn_cb)
                            .await
                    }
                };
                // `pvmonitor_raw_frames_handle*` returns immediately
                // with a handle whose internal task drives the
                // monitor loop; we wait for that task to terminate
                // (clean disconnect, channel close, or fatal error).
                // The handle's `pauser()` is deliberately unused: the
                // gateway never throttles a shared upstream (see the
                // invariant above the `UpstreamEntry` fields).
                let handle = match handle_result {
                    Ok(h) => h,
                    Err(e) => {
                        tracing::warn!(
                            pv = %pv_name_owned,
                            error = %e,
                            backoff_ms = backoff.as_millis() as u64,
                            "pva-gateway: raw upstream monitor failed to start, will retry"
                        );
                        fanout_for_task.end(sub);
                        // guard removed — cleanup_tick aborts via AbortOnDrop.
                        epics_base_rs::runtime::task::sleep(backoff).await;
                        backoff = std::cmp::min(backoff * 2, max_backoff);
                        continue;
                    }
                };
                // Why the subscription ENDED — never why it disconnected.
                // `MonitorTermination` carries no connection state by
                // construction; the disconnect already reached `conn_cb`
                // above, whether or not the loop ended. `None` is a restart
                // for an undecodable frame: dropping the handle tears the
                // subscription down.
                let raw_result = {
                    let terminal = handle.wait_terminal();
                    tokio::pin!(terminal);
                    tokio::select! {
                        r = &mut terminal => Some(r),
                        () = restart.notified() => None,
                    }
                };
                // The subscription ended for good, so the downstream monitors
                // on it end; the loop re-subscribes for later ones.
                fanout_for_task.end(sub);
                match raw_result {
                    Some(epics_pva_rs::client_native::ops_v2::MonitorTermination::Failed(e)) => {
                        tracing::warn!(
                            pv = %pv_name_owned,
                            error = %e,
                            backoff_ms = backoff.as_millis() as u64,
                            "pva-gateway: raw upstream monitor failed, will retry"
                        );
                    }
                    None => tracing::warn!(
                        pv = %pv_name_owned,
                        backoff_ms = backoff.as_millis() as u64,
                        "pva-gateway: upstream monitor frame did not decode, \
                         restarting the upstream monitor"
                    ),
                    Some(_) => {}
                }
                // Unconditional re-subscribe delay. The loop top re-issues
                // the upstream monitor; sleeping on EVERY iteration — clean
                // FINISH (Ok) and disconnect/error (Err) alike — is what
                // stops a clean MONITOR FINISH from tight-looping
                // INIT→FINISH→resubscribe with zero delay. The channel stays
                // Active after a FINISH (only the IOID is unregistered), so
                // without this a complete-then-finish PV spins at the CPU's
                // mercy. pva2pva treats unlisten as terminal
                // (moncache.cpp:214-236); we reconnect transparently but
                // never with zero delay, matching the ca_gateway and pvalink
                // sibling loops that always sleep before re-opening. A
                // subscription that delivered an event re-arms the floor for
                // a prompt reconnect; one that never delivered one keeps the
                // grown backoff (see `resubscribe_backoff`).
                let (delay, next_backoff) = resubscribe_backoff(
                    event_seen.swap(false, Ordering::Relaxed),
                    backoff,
                    Duration::from_millis(250),
                    max_backoff,
                );
                epics_base_rs::runtime::task::sleep(delay).await;
                backoff = next_backoff;
                // guard removed — cleanup_tick aborts via AbortOnDrop.

                // Both typed (PvField) and raw-frame channels feed
                // downstreams; raw-forwarding is default-on so
                // most production subscribers ride tx_raw and tx is
                // empty. Only exit when BOTH have no live receivers,
                // otherwise upstream IOC restart silently kills every
                // raw-path downstream monitor.
                // guard removed — cleanup_tick evicts idle entries
                // (subscriber_count==0 && !drop_poke) and aborts this task
                // via AbortOnDrop. Keeping the task alive until eviction
                // prevents new subscribers from joining a dead broadcast.
            }
        });

        Arc::new(UpstreamEntry {
            pv_name: pv_name.to_string(),
            fanout,
            _monitor_task: AbortOnDrop(join.abort_handle()),
            drop_poke: parking_lot::Mutex::new(true),
        })
    }

    /// Wait up to `connect_timeout` for `entry` to hold a snapshot: the
    /// upstream monitor's first frame, or after a revocation the next INIT's
    /// first frame. Returns the entry once populated, or
    /// `GwError::UpstreamTimeout` on deadline.
    ///
    /// Race-safe: pins `notified()` before checking the snapshot,
    /// so a value that lands between the snapshot check and the
    /// await is still observed. (`tokio::sync::Notify` only delivers
    /// to waiters created before `notify_waiters`.)
    async fn await_snapshot(
        &self,
        entry: Arc<UpstreamEntry>,
        connect_timeout: Duration,
    ) -> GwResult<Arc<UpstreamEntry>> {
        // Hold the fan-out Arc separately so we can `notified()` it
        // without borrowing `entry` (which we'd return below).
        let fanout = entry.fanout.clone();
        let notified = fanout.snapshot_ready.notified();
        // Pin so subsequent notify_waiters() wakes us.
        tokio::pin!(notified);
        if entry.snapshot().is_some() {
            return Ok(entry);
        }
        let res = epics_base_rs::runtime::task::timeout(connect_timeout, &mut notified).await;
        if res.is_err() && entry.snapshot().is_none() {
            return Err(GwError::UpstreamTimeout(entry.pv_name.clone()));
        }
        Ok(entry)
    }

    /// Remove every entry that hasn't been touched since the previous
    /// cleanup tick AND has zero downstream subscribers and no downstream
    /// channel open on its upstream. Mirrors p2pApp `cacheClean::expire`.
    async fn cleanup_tick(&self) {
        let mut map = self.entries.lock().await;
        let before = map.len();
        map.retain(|name, channel| {
            // Evict idle monitor variants within the channel, then drop the
            // channel itself once it holds no variant. cacheSize / the
            // cleaner counter are channel-level, so an evicted variant of a
            // still-busy channel does not count as a removed channel.
            channel.monitors.retain(|_, entry| {
                // Same keep-predicate as the cache-full emergency sweep.
                let retained = entry.is_retained();
                if retained {
                    // Consume one tick of `drop_poke` grace (pva2pva resets
                    // `dropPoke` on keep, `chancache.cpp:126`), so a
                    // poked-but-idle variant is evicted on the next tick once
                    // it has no subscribers. Harmless on a subscriber-
                    // retained variant whose poke may already be false.
                    *entry.drop_poke.lock() = false;
                }
                retained
            });
            // Age out the held upstream channel the same one-tick way: a
            // poked hold consumes its grace, an idle one is dropped and
            // releases the upstream channel. A channel with live monitors is
            // retained regardless; a connection-only channel survives
            // exactly one idle tick, unless a downstream channel is open on
            // it, as p4p's sweep skips an upstream a downstream channel
            // holds (pvxs_gw.cpp:919).
            let upstream_retained = match channel.upstream.as_mut() {
                Some(_) if self.downstream.in_use(name) => true,
                Some(hold) if hold.poke => {
                    hold.poke = false;
                    true
                }
                Some(_) => {
                    channel.upstream = None;
                    false
                }
                None => false,
            };
            !channel.monitors.is_empty() || upstream_retained
        });
        // pva2pva bumps `cleanerRuns` every sweep and `cleanerDust` by the
        // number of evicted CHANNELS (`chancache.cpp:112-124`,
        // `p2pApp/server.cpp:182-198`); both surface in the operator
        // status report.
        // Relaxed is sufficient — these are monotonic diagnostic counters
        // with no ordering dependency.
        self.cleaner_runs.fetch_add(1, Ordering::Relaxed);
        self.cleaner_removed
            .fetch_add((before - map.len()) as u64, Ordering::Relaxed);
    }

    /// Snapshot of cached PV names — used by `ChannelSource::list_pvs`.
    /// The top-level cache is keyed by channel name (one entry per PV
    /// regardless of how many pvRequest variants it holds), so the keys are
    /// already unique; just sort for a stable listing.
    pub async fn names(&self) -> Vec<String> {
        let map = self.entries.lock().await;
        let mut names: Vec<String> = map.keys().cloned().collect();
        drop(map);
        names.sort_unstable();
        names
    }

    /// Diagnostic: total cached channels (one per PV name, irrespective of
    /// how many pvRequest variants each holds) — pva2pva `entries.size()`.
    pub async fn entry_count(&self) -> usize {
        self.entries.lock().await.len()
    }

    /// Configured hard cap on cached entries for this cache, for
    /// control-status reporting.
    pub fn max_entries(&self) -> usize {
        self.max_entries
    }

    /// Number of cleanup-tick sweeps run so far (pva2pva `cleanerRuns`).
    pub fn cleaner_runs(&self) -> u64 {
        self.cleaner_runs.load(Ordering::Relaxed)
    }

    /// Total entries evicted by the cleanup tick (pva2pva `cleanerDust`).
    pub fn cleaner_removed(&self) -> u64 {
        self.cleaner_removed.load(Ordering::Relaxed)
    }

    /// Per-entry status snapshot for the control status report.
    /// Mirrors the per-channel detail
    /// pva2pva's `status_client` emits at verbose levels
    /// (`p2pApp/server.cpp:203-230`): upstream connection state,
    /// downstream subscriber count, and the idle-eviction grace bit.
    /// `limit` caps the returned rows so a 50 k-entry cache cannot
    /// produce a multi-megabyte report PV; the returned `truncated`
    /// flag reports how many rows were dropped.
    pub async fn entry_status(&self, limit: usize) -> CacheStatus {
        let map = self.entries.lock().await;
        let total = map.len();
        let mut entries: Vec<EntryStatus> = Vec::with_capacity(total.min(limit));
        for (pv_name, channel) in map.iter().take(limit) {
            entries.push(EntryStatus {
                pv_name: pv_name.clone(),
                // Channel-level aggregates over the monitor variants — pva2pva
                // emits one row per channel with its `<n>` unique
                // subscriptions (`p2pApp/server.cpp:218,228`), not one row per
                // variant.
                connected: channel.connected(),
                subscribers: channel.subscriber_count(),
                subscriptions: channel.monitors.len(),
                drop_poke: channel.drop_poke(),
            });
        }
        CacheStatus {
            total,
            truncated: total.saturating_sub(entries.len()),
            entries,
            cleaner_runs: self.cleaner_runs(),
            cleaner_removed: self.cleaner_removed(),
            max_entries: self.max_entries,
        }
    }

    /// The access rights of a source this cache serves changed: each fan-out
    /// marks the change in its streams ahead of the frame it publishes next.
    pub(crate) fn rights_changed(&self) {
        self.rights.fetch_add(1, Ordering::AcqRel);
    }

    /// Downstream `channel` opened on `upstream`'s channel: until it
    /// closes, the upstream's hold is kept and the upstream's loss or
    /// removal closes it, as p4p's `GWChan` joins its upstream's `dschans`
    /// (`pvxs_gw.cpp:139-152`). Closed at once when that hold is not
    /// connected.
    pub(crate) fn attach_downstream(&self, upstream: &str, channel: &ChannelControl) {
        self.downstream.attach(upstream, channel);
    }

    /// Downstream `channel` closed.
    pub(crate) fn detach_downstream(&self, channel: &ChannelControl) {
        self.downstream.detach(channel);
    }

    /// B6: operator-driven cache flush. Drops every cached channel (and
    /// with it every nested `UpstreamEntry`), then returns the number of
    /// channels removed.
    ///
    /// Each removed entry's `AbortOnDrop` aborts its upstream monitor
    /// task once the last `Arc<UpstreamEntry>` is released; any live
    /// downstream subscriber holding a `broadcast::Receiver` simply
    /// stops receiving events (the next downstream search re-opens a
    /// fresh upstream monitor). This mirrors `pva2pva`'s manual
    /// channel-cache drop.
    ///
    /// As the single removal owner, flush also closes every downstream
    /// channel open on a dropped entry, not merely starving it of events.
    /// pva2pva drops the `ChannelCacheEntry` and `channel->destroy()` fans
    /// `DESTROYED` to every `GWChannel` (chancache.cpp:76-99), so no
    /// downstream channel outlives its entry to bind to the one the next
    /// search creates.
    pub async fn flush(&self) -> usize {
        let names: Vec<String> = self
            .entries
            .lock()
            .await
            .drain()
            .map(|(name, _)| name)
            .collect();
        for name in &names {
            self.downstream.close_on(name);
        }
        names.len()
    }

    /// B6: drop the cached channel for an exact PV name, taking all its
    /// pvRequest monitor variants with it (an operator-driven drop targets
    /// the channel, so every variant under it goes). Returns `true` if the
    /// channel was present and removed.
    ///
    /// On a removal, also closes the downstream channels open on it (same
    /// rationale as [`Self::flush`]).
    pub async fn drop_entry(&self, pv_name: &str) -> bool {
        let removed = self.entries.lock().await.remove(pv_name).is_some();
        if removed {
            self.downstream.close_on(pv_name);
        }
        removed
    }

    /// Test-only: insert a synthetic, parked entry under `pv_name` so
    /// cache-administration paths (`entry_count` / `flush` /
    /// `drop_entry`) can be exercised without a live upstream IOC.
    #[cfg(test)]
    pub(crate) async fn insert_test_entry(&self, pv_name: &str) {
        // Default-fanout variant (empty pvRequest key).
        self.insert_test_variant(pv_name, Vec::new()).await;
    }

    /// Test-only: insert a synthetic, parked monitor variant for `pv_name`
    /// under the serialized-pvRequest key `req_key`, creating the channel
    /// entry if absent. Lets accounting tests build a single channel with
    /// several pvRequest variants without a live upstream IOC.
    #[cfg(test)]
    pub(crate) async fn insert_test_variant(&self, pv_name: &str, req_key: Vec<u8>) {
        let task = self.reactor.spawn(std::future::pending::<()>());
        let entry = Arc::new(UpstreamEntry {
            pv_name: pv_name.to_string(),
            fanout: Arc::new(Fanout::new(4, self.rights.clone())),
            _monitor_task: AbortOnDrop(task.abort_handle()),
            drop_poke: parking_lot::Mutex::new(false),
        });
        // Pre-mark the parked variant connected: store a `snapshot_ready`
        // permit so a `lookup_with_request` resolves it immediately
        // (`await_snapshot` consumes the permit) without a live upstream
        // IOC ever firing the signal.
        entry.fanout.snapshot_ready.notify_one();
        self.entries
            .lock()
            .await
            .entry(pv_name.to_string())
            .or_insert_with(ChannelEntry::new)
            .monitors
            .insert(req_key, entry);
    }

    /// Test-only: insert a synthetic connected hold (no monitor variant) for
    /// `pv_name`, as `admit_connection` leaves after a successful connect —
    /// lets accounting tests exercise cacheSize / cleanup grace / drop
    /// without a live upstream IOC.
    #[cfg(test)]
    pub(crate) async fn insert_test_connection(&self, pv_name: &str) {
        let hold = UpstreamHold::new(HoldLink::new(Link::Up), None, pv_name, &self.downstream);
        let mut map = self.entries.lock().await;
        map.entry(pv_name.to_string())
            .or_insert_with(ChannelEntry::new)
            .upstream = Some(hold);
    }

    /// Test-only: `pv_name`'s held upstream disconnects.
    #[cfg(all(test, tokio_backend))]
    pub(crate) async fn lose_test_connection(&self, pv_name: &str) {
        let map = self.entries.lock().await;
        let hold = map[pv_name].upstream.as_ref().expect("a held upstream");
        self.downstream.lose(pv_name, &hold.link);
    }

    /// Test-only: run one cleanup sweep (the periodic cleaner's body) so a
    /// test can drive idle eviction deterministically.
    #[cfg(test)]
    pub(crate) async fn cleanup_tick_for_test(&self) {
        self.cleanup_tick().await;
    }

    /// Test-only: publish one wire frame on `pv_name`'s default variant
    /// through the upstream monitor callback's own `Fanout::publish`.
    #[cfg(test)]
    pub(crate) async fn test_publish_frame(
        &self,
        pv_name: &str,
        desc: &Arc<FieldDesc>,
        body: bytes::Bytes,
        order: epics_pva_rs::proto::ByteOrder,
    ) {
        let entry = self
            .entries
            .lock()
            .await
            .get(pv_name)
            .and_then(|ch| ch.monitors.get(&Vec::new()).cloned())
            .expect("default test monitor variant must exist");
        let sub = entry.fanout.live_subscription();
        entry.fanout.publish(sub, pv_name, desc, body, order);
    }

    /// Test-only: publish one decoded value on `pv_name`'s default variant the
    /// way the upstream monitor callback does — FOLD it into the entry's
    /// `latest` (and its introspection), then fan it out. Pushing straight into
    /// the broadcast sender instead would leave `latest` empty — a state no live
    /// upstream can be in once it has delivered a value, and one in which there
    /// is no merged snapshot to re-frame a lagged subscriber from
    /// (`source::reframe_raw_body_after_lag`).
    #[cfg(test)]
    pub(crate) async fn test_publish(&self, pv_name: &str, value: PvField) {
        let entry = self
            .entries
            .lock()
            .await
            .get(pv_name)
            .and_then(|ch| ch.monitors.get(&Vec::new()).cloned())
            .expect("default test monitor variant must exist");
        let _held = entry.fanout.publish.lock();
        {
            let mut s = entry.fanout.state.write();
            s.introspection = Some(Arc::new(value.descriptor()));
            s.latest = Some(Snapshot {
                value: value.clone(),
                order: epics_pva_rs::proto::ByteOrder::Little,
            });
        }
        let _ = entry.fanout.tx.send(MonitorUpdate::from(value));
    }
}

impl Drop for ChannelCache {
    fn drop(&mut self) {
        if let Some(task) = self.cleanup_task.lock().take() {
            task.abort();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use epics_pva_rs::proto::{BitSet, ByteOrder};
    use epics_pva_rs::pvdata::{ScalarType, ScalarValue};

    /// The cached snapshot's merged value. What a monitor seed built from it
    /// declares on the wire is asserted by
    /// [`r18_28_monitor_seed_declares_the_whole_structure`].
    fn latest_value(state: &RwLock<EntryState>) -> Option<PvField> {
        state.read().latest.as_ref().map(|s| s.value.clone())
    }

    /// Absent, empty and default requests are one request; a field
    /// selection or a set option is another.
    #[test]
    fn requests_selecting_all_with_no_option_are_canonically_absent() {
        use epics_pva_rs::pvdata::PvStructure;
        fn st(fields: Vec<(&str, PvField)>) -> PvField {
            let mut s = PvStructure::new("");
            s.fields = fields.into_iter().map(|(n, v)| (n.into(), v)).collect();
            PvField::Structure(s)
        }
        let process = st(vec![(
            "_options",
            st(vec![(
                "process",
                PvField::Scalar(ScalarValue::String("true".into())),
            )]),
        )]);
        let default = [
            st(vec![]),
            st(vec![("field", st(vec![]))]),
            st(vec![
                ("field", st(vec![])),
                ("record", st(vec![("_options", st(vec![]))])),
            ]),
        ];
        for req in &default {
            assert!(canonical_request(Some(req)).is_none(), "{req:?}");
        }
        let selective = [
            st(vec![("field", st(vec![("value", st(vec![]))]))]),
            st(vec![("record", process)]),
        ];
        for req in &selective {
            assert!(canonical_request(Some(req)).is_some(), "{req:?}");
        }
    }

    /// The reconnect loop's re-subscribe delay must be applied on EVERY
    /// path — a clean MONITOR FINISH (Ok) as well as an error (Err) — so a
    /// completing upstream PV cannot tight-loop INIT→FINISH→resubscribe with
    /// zero delay (the BRPVAGW-1 busy-loop). Pre-fix the Ok path slept 0 and
    /// reset the floor unconditionally. By invariant boundary:
    /// - delivered an event → re-arm the floor (prompt reconnect);
    /// - no event, grown backoff → keep it and STILL sleep it (never 0);
    /// - doubling saturates at `max`.
    #[test]
    fn resubscribe_backoff_never_zero_and_floors_only_after_event() {
        let floor = Duration::from_millis(250);
        let max = Duration::from_secs(30);

        // Delivered an event then dropped (healthy): a grown backoff
        // collapses back to the floor for a prompt reconnect.
        let (delay, next) = resubscribe_backoff(true, Duration::from_secs(8), floor, max);
        assert_eq!(delay, floor, "event-bearing subscription re-arms the floor");
        assert_eq!(
            next,
            Duration::from_millis(500),
            "next backoff doubles the floor"
        );

        // Clean FINISH with NO event: keep the grown backoff and still sleep
        // it. This is the busy-loop fix — the delay is never zero.
        let (delay, next) = resubscribe_backoff(false, Duration::from_secs(4), floor, max);
        assert_eq!(
            delay,
            Duration::from_secs(4),
            "no-event end keeps the grown backoff"
        );
        assert_ne!(
            delay,
            Duration::ZERO,
            "a clean FINISH must never re-subscribe with zero delay"
        );
        assert_eq!(next, Duration::from_secs(8), "backoff doubles toward max");

        // First end with no event still sleeps the floor (> 0), not zero.
        let (delay, _next) = resubscribe_backoff(false, floor, floor, max);
        assert_eq!(delay, floor);
        assert!(delay > Duration::ZERO);

        // Doubling saturates at `max`.
        let (delay, next) = resubscribe_backoff(false, Duration::from_secs(20), floor, max);
        assert_eq!(delay, Duration::from_secs(20));
        assert_eq!(next, max, "next backoff saturates at max");
    }

    /// Encode a wire monitor body (`changed | value`) for `value`
    /// against `desc`, marking the bits in `set_bits` as changed.
    /// Mirrors what `pvmonitor_raw_frames_handle` hands the gateway
    /// callback (the trailing overrun bitset is not consumed by the
    /// decoder so it is omitted).
    fn encode_body(desc: &FieldDesc, value: &PvField, set_bits: &[usize]) -> Vec<u8> {
        let mut changed = BitSet::new();
        for &b in set_bits {
            changed.set(b);
        }
        let mut body = Vec::new();
        changed.write_into(ByteOrder::Little, &mut body);
        epics_pva_rs::pvdata::encode::encode_pv_field_with_bitset(
            value,
            desc,
            &changed,
            0,
            ByteOrder::Little,
            &mut body,
        );
        body
    }

    /// A subscriber taken while events are being published gets each later
    /// event exactly once: its seed is event `k` and its stream carries
    /// `k+1..=N`, on both streams. The seed and the receiver used to be
    /// taken apart, and an event published between them reached a
    /// subscriber twice (gateway_155's `[7.0, 7.0]`).
    #[test]
    fn a_subscriber_gets_each_event_once_in_its_seed_or_its_stream() {
        const N: usize = 5000;
        let desc = FieldDesc::Scalar(ScalarType::Double);
        let desc = Arc::new(desc);
        let fanout = Arc::new(Fanout::new(N + 1, Arc::default()));
        let sub = fanout.open_subscription();
        let publisher = {
            let fanout = fanout.clone();
            let desc = desc.clone();
            std::thread::spawn(move || {
                for i in 1..=N {
                    let v = PvField::Scalar(ScalarValue::Double(i as f64));
                    let body = bytes::Bytes::from(encode_body(&desc, &v, &[0]));
                    fanout.publish(sub, "X", &desc, body, ByteOrder::Little);
                }
            })
        };
        let mut subs = Vec::new();
        while !publisher.is_finished() && subs.len() < 2000 {
            subs.push((fanout.subscribe(|| 0), fanout.subscribe_raw(|| 0)));
        }
        publisher.join().unwrap();
        let seq = |seed: &Option<SourceRead>| match seed.as_ref().map(|r| &r.value) {
            None => 0,
            Some(PvField::Scalar(ScalarValue::Double(v))) => *v as usize,
            Some(other) => panic!("seed {other:?}"),
        };
        for ((seed, mut rx, _), (raw_seed, _, raw_rx, _)) in subs {
            let first = seq(&seed);
            assert_eq!(rx.len(), N - first, "decoded after seed {first}");
            if let Ok(u) = rx.try_recv() {
                assert_eq!(
                    u.value.into_owned(),
                    PvField::Scalar(ScalarValue::Double((first + 1) as f64)),
                    "the stream resumes right after seed {first}"
                );
            }
            let raw_first = seq(&raw_seed);
            assert_eq!(raw_rx.len(), N - raw_first, "raw after seed {raw_first}");
        }
    }

    /// BUG 2 regression: `apply_monitor_event` must update
    /// `state.latest` on EVERY upstream monitor event, so a gateway
    /// GET (`UpstreamEntry::snapshot` → `get_value`) returns the live
    /// value. Pre-fix only the first event was decoded — the snapshot
    /// froze at the first value forever.
    #[test]
    fn bug2_get_value_tracks_every_monitor_event() {
        let desc = FieldDesc::Scalar(ScalarType::Double);
        let desc = Arc::new(desc);
        let state = RwLock::new(EntryState::default());

        // First event: value = 1.0.
        let body1 = encode_body(&desc, &PvField::Scalar(ScalarValue::Double(1.0)), &[0]);
        let o1 = apply_monitor_event(&state, &desc, &body1, ByteOrder::Little).expect("decodes");
        assert!(o1.refilled && !o1.type_changed);
        assert_eq!(
            latest_value(&state),
            Some(PvField::Scalar(ScalarValue::Double(1.0)))
        );

        // Second event: value = 2.0. Pre-fix this was DROPPED — the
        // snapshot would still read 1.0.
        let body2 = encode_body(&desc, &PvField::Scalar(ScalarValue::Double(2.0)), &[0]);
        apply_monitor_event(&state, &desc, &body2, ByteOrder::Little).expect("decodes");
        assert_eq!(
            latest_value(&state),
            Some(PvField::Scalar(ScalarValue::Double(2.0))),
            "snapshot must reflect the 2nd monitor event, not freeze at the 1st"
        );

        // Third event: value = 3.0.
        let body3 = encode_body(&desc, &PvField::Scalar(ScalarValue::Double(3.0)), &[0]);
        apply_monitor_event(&state, &desc, &body3, ByteOrder::Little).expect("decodes");
        assert_eq!(
            latest_value(&state),
            Some(PvField::Scalar(ScalarValue::Double(3.0))),
            "snapshot must track the live value across many events"
        );
    }

    #[cfg(tokio_backend)]
    async fn still_pending<F: std::future::Future + Unpin>(fut: &mut F) -> bool {
        tokio::select! {
            biased;
            _ = fut => false,
            () = std::future::ready(()) => true,
        }
    }

    /// pvxs resets the circuit on a MONITOR frame it cannot decode and gets
    /// a complete first update on the reconnect. A frame failing part-way
    /// ends its subscription, so the delta frame after it is not folded onto
    /// type defaults, and a subscriber waiting for a snapshot gets the next
    /// subscription's first frame.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_undecodable_frame_serves_nothing_until_a_complete_first_frame() {
        use fact_budget::FACT_BUDGET;
        let desc = Arc::new(FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                ("a".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                ("b".to_string(), FieldDesc::Scalar(ScalarType::String)),
                ("c".to_string(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        });
        let value = |a: i32, b: &str, c: i32| {
            let mut s = epics_pva_rs::pvdata::PvStructure::new("");
            s.fields
                .push(("a".to_string(), PvField::Scalar(ScalarValue::Int(a))));
            s.fields.push((
                "b".to_string(),
                PvField::Scalar(ScalarValue::String(b.into())),
            ));
            s.fields
                .push(("c".to_string(), PvField::Scalar(ScalarValue::Int(c))));
            PvField::Structure(s)
        };
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        let entry = parked_entry(8);
        let publish = |sub, body: Vec<u8>| {
            entry
                .fanout
                .publish(sub, "X", &desc, body.into(), ByteOrder::Little)
        };
        let seeds = || {
            let (seed, _, _) = entry.fanout.subscribe(|| 0);
            let (raw_seed, _, _, _) = entry.fanout.subscribe_raw(|| 0);
            (seed.map(|s| s.value), raw_seed.map(|s| s.value))
        };
        let sub = entry.fanout.open_subscription();
        let whole = encode_body(&desc, &value(1, "x", 3), &[0]);
        assert_eq!(publish(sub, whole), Published::Folded);
        let (_, mut before) = entry.subscribe(|| 0);

        // `a` decodes, then the body ends inside `b`'s characters.
        let mut torn = encode_body(&desc, &value(9, "a long message", 8), &[1, 2, 3]);
        torn.truncate(torn.len() - 4 - 3);
        assert_eq!(publish(sub, torn), Published::Undecodable);
        assert_eq!(seeds(), (None, None), "no torn snapshot is served");
        assert!(
            matches!(before.next().await, Delivery::Event(u) if u.type_changed),
            "a subscriber that had the snapshot gets the boundary"
        );

        let (_, mut after) = entry.subscribe(|| 0);
        let mut waiter = std::pin::pin!(cache.await_snapshot(entry.clone(), FACT_BUDGET));
        assert!(still_pending(&mut waiter).await, "no snapshot to wake on");

        let delta = encode_body(&desc, &value(5, "y", 7), &[1]);
        assert_eq!(publish(sub, delta), Published::Stale);
        assert_eq!(
            seeds(),
            (None, None),
            "the delta is not folded onto defaults"
        );
        assert!(still_pending(&mut waiter).await, "still no snapshot");

        let next = entry.fanout.open_subscription();
        let first = encode_body(&desc, &value(5, "y", 6), &[0]);
        assert_eq!(publish(next, first), Published::Folded);
        let woken = tokio::time::timeout(FACT_BUDGET, waiter)
            .await
            .expect("the waiter wakes on the complete first frame")
            .expect("a snapshot");
        assert_eq!(woken.snapshot().map(|s| s.value), Some(value(5, "y", 6)));
        assert_eq!(seeds(), (Some(value(5, "y", 6)), Some(value(5, "y", 6))));
        let Delivery::Event(u) = after.next().await else {
            panic!("an update follows");
        };
        assert_eq!(
            u.value.into_owned(),
            value(5, "y", 6),
            "the first update is the complete frame"
        );
    }

    /// BUG 2 / BUG 3 regression: a delta monitor event (only some
    /// fields marked changed) must be MERGED onto the prior snapshot,
    /// so unmarked fields keep their current value rather than being
    /// zero-filled. This is what makes the gateway's default
    /// `put_delta_checked` (get_value → fill_unmarked_from_prior →
    /// pvput) merge against CURRENT upstream data.
    #[test]
    fn bug2_delta_event_merges_onto_prior_snapshot() {
        // A 2-field structure: bit 0 = struct, 1 = a, 2 = b.
        let desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                ("a".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                ("b".to_string(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        };
        let desc = Arc::new(desc);
        let full = |a: i32, b: i32| {
            let mut s = epics_pva_rs::pvdata::PvStructure::new("");
            s.fields
                .push(("a".to_string(), PvField::Scalar(ScalarValue::Int(a))));
            s.fields
                .push(("b".to_string(), PvField::Scalar(ScalarValue::Int(b))));
            PvField::Structure(s)
        };
        let state = RwLock::new(EntryState::default());

        // First event: full value a=10, b=20 (whole struct marked).
        let body1 = encode_body(&desc, &full(10, 20), &[0, 1, 2]);
        apply_monitor_event(&state, &desc, &body1, ByteOrder::Little).expect("decodes");
        assert_eq!(latest_value(&state), Some(full(10, 20)));

        // Delta event: only `a` changed → bit 1. `b` is unmarked and
        // arrives zero-filled; the merge must restore b=20.
        let body2 = encode_body(&desc, &full(99, 0), &[1]);
        apply_monitor_event(&state, &desc, &body2, ByteOrder::Little).expect("decodes");
        assert_eq!(
            latest_value(&state),
            Some(full(99, 20)),
            "delta merge must keep unmarked field `b` at its prior value"
        );
    }

    /// BR-2 regression: a decoded subscriber's update carries the upstream
    /// event's real changed-leaf paths, so the downstream cooked monitor
    /// advertises the upstream changedBitSet (pva2pva
    /// `p2pApp/moncache.cpp:142,187` copy it verbatim) instead of a full mask
    /// of every requested leaf. A whole-structure (root-bit) event marks
    /// `None` (= full mask); a delta marks exactly its changed leaves.
    #[test]
    fn br2_decoded_update_carries_upstream_changed_leaves() {
        let desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                ("a".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                ("b".to_string(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        };
        let desc = Arc::new(desc);
        let full = |a: i32, b: i32| {
            let mut s = epics_pva_rs::pvdata::PvStructure::new("");
            s.fields
                .push(("a".to_string(), PvField::Scalar(ScalarValue::Int(a))));
            s.fields
                .push(("b".to_string(), PvField::Scalar(ScalarValue::Int(b))));
            PvField::Structure(s)
        };
        let fanout = Fanout::new(8, Arc::default());
        let sub = fanout.open_subscription();
        let (_, mut rx, _) = fanout.subscribe(|| 0);
        let mut publish = |value: PvField, bits: &[usize]| {
            let body = encode_body(&desc, &value, bits);
            fanout.publish(sub, "X", &desc, body.into(), ByteOrder::Little);
            rx.try_recv()
                .expect("a decoded subscriber gets every event")
        };

        // Whole struct (root bit 0) → `marked` None (full mask).
        let u1 = publish(full(10, 20), &[0, 1, 2]);
        assert!(
            u1.marked.is_none(),
            "root-bit event reports the whole structure as a full mask"
        );

        // Delta: only `a` changed (bit 1) → marks exactly `a`, NOT a full
        // mask. This is the BR-2 fix: pre-fix every delta fanned out
        // marked:None and the server synthesised an all-leaves bitset.
        let u2 = publish(full(99, 0), &[1]);
        assert_eq!(
            u2.marked.map(|m| m.into_vec()),
            Some(vec!["a".to_string()]),
            "a single-leaf delta marks only the leaf the upstream changed"
        );
        assert_eq!(u2.value.into_owned(), full(99, 20));

        // Delta: only `b` changed (bit 2) → marks exactly `b`.
        let u3 = publish(full(0, 77), &[2]);
        assert_eq!(u3.marked.map(|m| m.into_vec()), Some(vec!["b".to_string()]));
    }

    /// A late subscriber's seed, decoded or raw, is the merged upstream
    /// state whichever leaves each frame carried, with or without a decoded
    /// subscriber attached; a reconnect or a type change starts the merge
    /// over from the new cycle's frames alone. Each INIT cycle's frames share
    /// one descriptor `Arc`, as the client hands them.
    #[test]
    fn a_late_subscriber_seed_is_the_merged_upstream_state() {
        use epics_pva_rs::pvdata::PvStructure;
        fn st(id: &str, fields: Vec<(&str, PvField)>) -> PvField {
            let mut s = PvStructure::new(id);
            s.fields = fields
                .into_iter()
                .map(|(n, v)| (n.to_string(), v))
                .collect();
            PvField::Structure(s)
        }
        let string = |v: &str| PvField::Scalar(ScalarValue::String(v.into()));
        // Bits: 0 root, 1 value, 2 alarm, 3 alarm.severity,
        // 4 alarm.message, 5 tag.
        let desc_a = FieldDesc::Structure {
            struct_id: "a_t".into(),
            fields: vec![
                ("value".to_string(), FieldDesc::Scalar(ScalarType::Double)),
                (
                    "alarm".to_string(),
                    FieldDesc::Structure {
                        struct_id: "alarm_t".into(),
                        fields: vec![
                            ("severity".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                            ("message".to_string(), FieldDesc::Scalar(ScalarType::String)),
                        ]
                        .into(),
                    },
                ),
                ("tag".to_string(), FieldDesc::Scalar(ScalarType::String)),
            ]
            .into(),
        };
        let a = |value: f64, severity: i32, message: &str, tag: &str| {
            st(
                "a_t",
                vec![
                    ("value", PvField::Scalar(ScalarValue::Double(value))),
                    (
                        "alarm",
                        st(
                            "alarm_t",
                            vec![
                                ("severity", PvField::Scalar(ScalarValue::Int(severity))),
                                ("message", string(message)),
                            ],
                        ),
                    ),
                    ("tag", string(tag)),
                ],
            )
        };
        // Bits: 0 root, 1 value, 2 units.
        let desc_b = FieldDesc::Structure {
            struct_id: "b_t".into(),
            fields: vec![
                ("value".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                ("units".to_string(), FieldDesc::Scalar(ScalarType::String)),
            ]
            .into(),
        };
        let b = |value: i32, units: &str| {
            st(
                "b_t",
                vec![
                    ("value", PvField::Scalar(ScalarValue::Int(value))),
                    ("units", string(units)),
                ],
            )
        };

        let fanout = Fanout::new(8, Arc::default());
        let sub = fanout.open_subscription();
        let publish = |desc: &Arc<FieldDesc>, value: PvField, bits: &[usize]| {
            let body = encode_body(desc, &value, bits);
            fanout.publish(sub, "X", desc, body.into(), ByteOrder::Little);
        };
        let assert_seeds = |want: PvField, why: &str| {
            let (seed, _, _) = fanout.subscribe(|| 0);
            let (raw_seed, _, _, _) = fanout.subscribe_raw(|| 0);
            assert_eq!(seed.map(|s| s.value).as_ref(), Some(&want), "{why}");
            assert_eq!(
                raw_seed.map(|s| s.value).as_ref(),
                Some(&want),
                "{why} (raw)"
            );
        };

        let cycle = Arc::new(desc_a.clone());
        publish(&cycle, a(1.0, 0, "", "t1"), &[0]);
        assert_seeds(a(1.0, 0, "", "t1"), "a whole first frame");
        publish(&cycle, a(2.0, 9, "x", "zz"), &[1]);
        assert_seeds(a(2.0, 0, "", "t1"), "a value-only frame");
        publish(&cycle, a(0.0, 9, "minor", "zz"), &[4]);
        assert_seeds(a(2.0, 0, "minor", "t1"), "a nested-leaf frame");

        let (_, mut rx, _) = fanout.subscribe(|| 0);
        publish(&cycle, a(0.0, 2, "major", "zz"), &[2]);
        assert_eq!(
            rx.try_recv().map(|u| u.value.into_owned()).ok(),
            Some(a(2.0, 2, "major", "t1")),
            "the decoded update is the merged state"
        );
        assert_seeds(a(2.0, 2, "major", "t1"), "a whole-subtree frame");
        drop(rx);
        publish(&cycle, a(0.0, 0, "", "t2"), &[5]);
        assert_seeds(
            a(2.0, 2, "major", "t2"),
            "a frame with no decoded subscriber",
        );

        fanout.disconnected(sub);
        let cycle = Arc::new(desc_a);
        publish(&cycle, a(3.0, 1, "re", "t3"), &[0]);
        publish(&cycle, a(4.0, 0, "", ""), &[1]);
        assert_seeds(a(4.0, 1, "re", "t3"), "a reconnect of the same type");

        fanout.disconnected(sub);
        let cycle = Arc::new(desc_b);
        publish(&cycle, b(7, "mm"), &[0]);
        assert_seeds(b(7, "mm"), "a type change replaces the merged state");
        publish(&cycle, b(0, "cm"), &[2]);
        assert_seeds(b(7, "cm"), "the new type merges on its own frames");
    }

    /// An upstream that reopens its PV with another type is caught on the
    /// reconnect's first frame: the cached descriptor and the seed both
    /// become the new type's.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_upstream_retype_replaces_the_cached_descriptor() {
        use epics_pva_rs::pvdata::PvStructure;
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
        use fact_budget::FACT_BUDGET;
        let nt = |t: ScalarType| FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(t))].into(),
        };
        let value = |v: ScalarValue| {
            let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
            s.fields.push(("value".into(), PvField::Scalar(v)));
            PvField::Structure(s)
        };
        let pv = SharedPV::new();
        pv.open(nt(ScalarType::Double), value(ScalarValue::Double(1.0)))
            .unwrap();
        let upstream = SharedSource::new();
        upstream.add("US:RETYPE", pv.clone());
        let server = PvaServer::start(Arc::new(upstream), PvaServerConfig::isolated()).unwrap();
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(FACT_BUDGET)
            .build();
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        let entry = cache.lookup("US:RETYPE", FACT_BUDGET).await.unwrap();
        assert_eq!(
            entry.introspection().as_deref(),
            Some(&nt(ScalarType::Double))
        );

        pv.close();
        pv.open(nt(ScalarType::Int), value(ScalarValue::Int(7)))
            .unwrap();
        tokio::time::timeout(FACT_BUDGET, async {
            while entry.snapshot().map(|s| s.value) != Some(value(ScalarValue::Int(7))) {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the reopened PV's value reaches the cache");
        assert_eq!(entry.introspection().as_deref(), Some(&nt(ScalarType::Int)));
    }

    /// R18-28 regression: the monitor SEED declares the whole structure,
    /// whatever the upstream events that built the snapshot marked. pva2pva
    /// hands a starting MonitorUser the merged element with the ROOT bit set
    /// (`moncache.cpp:304-312`, "indicate all changed"); it does NOT replay
    /// the union of the upstream changed bitsets — that rule (`:142`) belongs
    /// to the update path. The R17-32 fix took the update rule for the seed
    /// rule and shipped seeds that could omit `alarm`/`timeStamp`.
    ///
    /// Boundaries: no upstream event (no seed at all); a partially-marked
    /// first event; a delta on top of it; a root-bit event.
    #[test]
    fn r18_28_monitor_seed_declares_the_whole_structure() {
        let desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                ("a".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                ("b".to_string(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        };
        let desc = Arc::new(desc);
        let full = |a: i32, b: i32| {
            let mut s = epics_pva_rs::pvdata::PvStructure::new("");
            s.fields
                .push(("a".to_string(), PvField::Scalar(ScalarValue::Int(a))));
            s.fields
                .push(("b".to_string(), PvField::Scalar(ScalarValue::Int(b))));
            PvField::Structure(s)
        };
        let state = RwLock::new(EntryState::default());

        // No upstream event yet: pva2pva's `!havedata` — no seed element at
        // all, so the downstream monitor's first frame is the first update.
        assert!(monitor_seed(&state.read()).is_none());

        // First event marks only `a`. The seed still declares the whole
        // structure: pva2pva sets the root bit on the merged element.
        apply_monitor_event(
            &state,
            &desc,
            &encode_body(&desc, &full(10, 0), &[1]),
            ByteOrder::Little,
        )
        .expect("decodes");
        let seed = monitor_seed(&state.read()).expect("an upstream event ⟹ a seed");
        assert_eq!(seed.value, full(10, 0));
        assert!(
            seed.marked.is_none(),
            "a seed is whole-structure (root bit), not the upstream's marks"
        );

        // A `b` delta merges onto the snapshot; the seed is still whole.
        apply_monitor_event(
            &state,
            &desc,
            &encode_body(&desc, &full(0, 20), &[2]),
            ByteOrder::Little,
        )
        .expect("decodes");
        let seed = monitor_seed(&state.read()).expect("an upstream event ⟹ a seed");
        assert_eq!(seed.value, full(10, 20));
        assert!(seed.marked.is_none());

        // A root-bit event — the same seed, no special case.
        apply_monitor_event(
            &state,
            &desc,
            &encode_body(&desc, &full(1, 2), &[0, 1, 2]),
            ByteOrder::Little,
        )
        .expect("decodes");
        let seed = monitor_seed(&state.read()).expect("an upstream event ⟹ a seed");
        assert_eq!(seed.value, full(1, 2));
        assert!(seed.marked.is_none());
    }

    /// `apply_monitor_event` flags a descriptor change so
    /// the gateway loop can emit a type-change marker event instead
    /// of forwarding the now-mismatched body. Prior code logged a
    /// warning and forwarded the bytes anyway; the downstream
    /// client decoded garbage under its stale INIT descriptor.
    #[test]
    fn br_r42_apply_monitor_event_flags_descriptor_change() {
        // Start: scalar double, value 1.0.
        let desc1 = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        let state = RwLock::new(EntryState::default());
        let body1 = encode_body(&desc1, &PvField::Scalar(ScalarValue::Double(1.0)), &[0]);
        let o1 = apply_monitor_event(&state, &desc1, &body1, ByteOrder::Little).expect("decodes");
        assert!(
            o1.refilled && !o1.type_changed,
            "first event must NOT report type_changed (no prior descriptor to compare)"
        );

        // Same descriptor, new value — type_changed must stay false.
        let body2 = encode_body(&desc1, &PvField::Scalar(ScalarValue::Double(2.0)), &[0]);
        let o2 = apply_monitor_event(&state, &desc1, &body2, ByteOrder::Little).expect("decodes");
        assert!(
            !o2.refilled && !o2.type_changed,
            "same-descriptor event must NOT flag type_changed"
        );

        // Now upstream reconnects with a different shape — Int
        // instead of Double. The body bytes are encoded for `desc2`,
        // so the apply_monitor_event call MUST flag `type_changed=true`
        // so the gateway loop suppresses fan-out under the old INIT
        // descriptor and emits the marker event instead.
        let desc2 = Arc::new(FieldDesc::Scalar(ScalarType::Int));
        let body3 = encode_body(&desc2, &PvField::Scalar(ScalarValue::Int(42)), &[0]);
        let o3 = apply_monitor_event(&state, &desc2, &body3, ByteOrder::Little)
            .expect("the new-descriptor body still decodes cleanly");
        assert!(
            o3.type_changed,
            "introspection change must be flagged for the marker path"
        );
    }

    fn parked_entry(capacity: usize) -> Arc<UpstreamEntry> {
        let task = crate::test_reactor().spawn(std::future::pending::<()>());
        Arc::new(UpstreamEntry {
            pv_name: "X".into(),
            fanout: Arc::new(Fanout::new(capacity, Arc::default())),
            _monitor_task: AbortOnDrop(task.abort_handle()),
            drop_poke: parking_lot::Mutex::new(false),
        })
    }

    fn publish_double(entry: &UpstreamEntry, cycle: &Arc<FieldDesc>, v: f64) {
        let value = PvField::Scalar(ScalarValue::Double(v));
        let body = bytes::Bytes::from(encode_body(cycle, &value, &[0]));
        let sub = entry.fanout.live_subscription();
        entry
            .fanout
            .publish(sub, "X", cycle, body, ByteOrder::Little);
    }

    fn update_double(u: &MonitorUpdate) -> f64 {
        match &*u.value {
            PvField::Scalar(ScalarValue::Double(v)) => *v,
            other => panic!("unexpected value {other:?}"),
        }
    }

    /// A subscriber that lags resumes at the ring's tail with the snapshot
    /// the re-frame is built from, so the dropped events still in the ring
    /// are never yielded after the newer re-frame.
    #[tokio::test]
    async fn a_lagged_receiver_resumes_after_its_reframe() {
        let entry = parked_entry(4);
        let cycle = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        publish_double(&entry, &cycle, 0.0);
        let (_, mut rx) = entry.subscribe(|| 0);
        for i in 1..=10 {
            publish_double(&entry, &cycle, f64::from(i));
        }
        let Delivery::Resync { seed, .. } = rx.next().await else {
            panic!("a lag must resync");
        };
        assert_eq!(seed.value, PvField::Scalar(ScalarValue::Double(10.0)));
        publish_double(&entry, &cycle, 11.0);
        let Delivery::Event(u) = rx.next().await else {
            panic!("the next event follows the re-frame");
        };
        assert_eq!(update_double(&u), 11.0, "no event older than the re-frame");
    }

    /// A boundary among the dropped events still ends the subscriber, even
    /// when the next subscription has refilled the snapshot since.
    #[tokio::test]
    async fn a_boundary_among_dropped_events_ends_the_receiver() {
        let entry = parked_entry(4);
        let cycle = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        publish_double(&entry, &cycle, 0.0);
        let (_, mut rx) = entry.subscribe(|| 0);
        entry.fanout.end(entry.fanout.live_subscription());
        for i in 1..=10 {
            publish_double(&entry, &cycle, f64::from(i));
        }
        assert!(matches!(rx.next().await, Delivery::Boundary));
    }

    /// Smoke test: we can build an entry standalone (no cache, no
    /// real client) and exercise the subscribe / poke counters.
    #[tokio::test]
    async fn entry_subscribe_returns_fresh_receivers() {
        let task = crate::test_reactor().spawn(async {
            epics_base_rs::runtime::task::sleep(Duration::from_secs(60)).await;
        });
        let entry = Arc::new(UpstreamEntry {
            pv_name: "X".into(),
            fanout: Arc::new(Fanout::new(4, Arc::default())),
            _monitor_task: AbortOnDrop(task.abort_handle()),
            drop_poke: parking_lot::Mutex::new(false),
        });
        assert_eq!(entry.subscriber_count(), 0);
        let _r1 = entry.subscribe(|| 0);
        let _r2 = entry.subscribe(|| 0);
        assert_eq!(entry.subscriber_count(), 2);
        assert!(*entry.drop_poke.lock(), "subscribe must poke");
    }

    /// both eviction paths share `is_retained`. Boundaries — idle &
    /// unsubscribed → evictable; poked → kept (one-tick grace); subscribed
    /// → kept even when `drop_poke == false`.
    #[tokio::test]
    async fn is_retained_keeps_subscribers_and_poked_evicts_idle() {
        fn make(drop_poke: bool) -> UpstreamEntry {
            let task = crate::test_reactor().spawn(std::future::pending::<()>());
            UpstreamEntry {
                pv_name: "X".into(),
                fanout: Arc::new(Fanout::new(4, Arc::default())),
                _monitor_task: AbortOnDrop(task.abort_handle()),
                drop_poke: parking_lot::Mutex::new(drop_poke),
            }
        }

        // Idle: no subscriber, no poke grace → evictable.
        let idle = make(false);
        assert!(
            !idle.is_retained(),
            "idle unsubscribed entry must be evictable"
        );

        // Poked but no subscriber → kept for one tick.
        let poked = make(true);
        assert!(poked.is_retained(), "poked entry keeps its grace");

        // Subscribed, poke cleared to isolate: retained because a downstream
        // is listening.
        let subbed = Arc::new(make(false));
        let _rx = subbed.subscribe(|| 0); // subscribe() also pokes…
        *subbed.drop_poke.lock() = false; // …clear it to prove subscriber-only retention.
        assert_eq!(subbed.subscriber_count(), 1);
        assert!(
            subbed.is_retained(),
            "subscribed entry must survive the cache-full sweep"
        );
    }

    /// A lost connection revokes the snapshot and ends no subscriber: the
    /// downstream channels' close tells each downstream monitor, and a
    /// boundary would end it for good. The reconnect's frames reach the same
    /// subscribers.
    #[test]
    fn a_lost_connection_revokes_the_snapshot_and_ends_no_subscriber() {
        let fanout = Fanout::new(8, Arc::default());
        let sub = fanout.open_subscription();
        let desc = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        let frame = |v: f64| {
            bytes::Bytes::from(encode_body(
                &desc,
                &PvField::Scalar(ScalarValue::Double(v)),
                &[0],
            ))
        };
        fanout.publish(sub, "X", &desc, frame(1.0), ByteOrder::Little);
        let (_, mut rx, _) = fanout.subscribe(|| 0);
        let (_, _, mut rx_raw, _) = fanout.subscribe_raw(|| 0);

        fanout.disconnected(sub);
        assert!(rx.try_recv().is_err(), "no decoded boundary on a loss");
        assert!(rx_raw.try_recv().is_err(), "no raw boundary on a loss");
        assert!(
            fanout.subscribe(|| 0).0.is_none(),
            "nothing is served as live after the loss"
        );

        assert_eq!(
            fanout.publish(sub, "X", &desc, frame(2.0), ByteOrder::Little),
            Published::Folded
        );
        let update = rx.try_recv().expect("the reconnect's frame");
        assert!(!update.type_changed);
        assert_eq!(
            *update.value,
            PvField::Scalar(ScalarValue::Double(2.0)),
            "the subscriber resumes on the reconnect"
        );
        assert!(!rx_raw.try_recv().expect("the raw frame").type_changed);
    }

    /// A retype leaves a snapshot under the new descriptor, served to a
    /// subscriber that attaches after the type-change boundary, so the end of
    /// the subscription right after it revokes that snapshot with a boundary
    /// in the retyped upstream's byte order, on BOTH streams: a field-masked
    /// / pipelined downstream monitor rides the decoded one.
    #[test]
    fn an_end_after_a_retype_revokes_the_retyped_snapshot() {
        let fanout = Fanout::new(8, Arc::default());
        let sub = fanout.open_subscription();
        let double = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        let byte = Arc::new(FieldDesc::Scalar(ScalarType::Byte));
        let body = |desc: &FieldDesc, v: ScalarValue| {
            bytes::Bytes::from(encode_body(desc, &PvField::Scalar(v), &[0]))
        };
        let first = body(&double, ScalarValue::Double(1.0));
        assert_eq!(
            fanout.publish(sub, "X", &double, first, ByteOrder::Little),
            Published::Folded
        );
        // One byte under a one-byte bitset reads the same in either order.
        let retyped = body(&byte, ScalarValue::Byte(2));
        assert_eq!(
            fanout.publish(sub, "X", &byte, retyped, ByteOrder::Big),
            Published::Folded
        );
        let (seed, mut rx, _) = fanout.subscribe(|| 0);
        let (_, order, mut rx_raw, _) = fanout.subscribe_raw(|| 0);
        assert_eq!(
            seed.map(|s| s.value),
            Some(PvField::Scalar(ScalarValue::Byte(2))),
            "the retyped snapshot is served"
        );
        assert_eq!(order, Some(ByteOrder::Big));

        fanout.end(sub);
        assert!(rx.try_recv().expect("decoded boundary").type_changed);
        let raw = rx_raw.try_recv().expect("raw boundary");
        assert!(raw.type_changed && raw.body.is_empty());
        assert_eq!(raw.byte_order, ByteOrder::Big);
        assert!(
            fanout.subscribe(|| 0).0.is_none(),
            "nothing is served as live after the end"
        );
    }

    /// A subscription ends its subscribers once, whether or not a loss took
    /// its snapshot first, as a remote error after a lost connection does;
    /// later callbacks of it are inert.
    #[test]
    fn a_subscription_ends_once() {
        let fanout = Fanout::new(8, Arc::default());
        let sub = fanout.open_subscription();
        let mut rx = fanout.tx.subscribe();
        let mut rx_raw = fanout.tx_raw.subscribe();

        fanout.disconnected(sub);
        fanout.end(sub);
        assert!(rx.try_recv().expect("decoded boundary").type_changed);
        assert!(rx_raw.try_recv().expect("raw boundary").type_changed);

        fanout.end(sub);
        assert!(rx.try_recv().is_err(), "a second end sends nothing");
        assert!(rx_raw.try_recv().is_err(), "a second end sends nothing");
        let desc = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        let frame = encode_body(&desc, &PvField::Scalar(ScalarValue::Double(1.0)), &[0]);
        assert_eq!(
            fanout.publish(sub, "X", &desc, frame.into(), ByteOrder::Little),
            Published::Stale
        );
    }

    /// As the single removal owner, `drop_entry` closes the downstream
    /// channels open on the removed upstream and no other; a drop that
    /// removes nothing closes nothing.
    #[tokio::test]
    async fn drop_entry_closes_the_channels_open_on_the_removed_upstream() {
        let client = Arc::new(PvaClient::builder().build());
        let cache = ChannelCache::new(
            crate::test_reactor(),
            client,
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        let (tx, mut closed) = tokio::sync::mpsc::unbounded_channel();
        let (a, b, other) = (
            ChannelControl::new(1, tx.clone()),
            ChannelControl::new(2, tx.clone()),
            ChannelControl::new(3, tx),
        );
        cache.insert_test_connection("WM:PV").await;
        cache.insert_test_connection("WM:OTHER").await;
        cache.attach_downstream("WM:PV", &a);
        cache.attach_downstream("WM:PV", &b);
        cache.attach_downstream("WM:OTHER", &other);

        assert!(cache.drop_entry("WM:PV").await, "entry was present");
        let mut got = vec![closed.try_recv().unwrap(), closed.try_recv().unwrap()];
        got.sort_by_key(ChannelControl::sid);
        assert_eq!(got, [a.clone(), b.clone()]);
        assert!(closed.try_recv().is_err(), "closed a channel of WM:OTHER");

        cache.detach_downstream(&a);
        cache.detach_downstream(&b);
        assert!(!cache.drop_entry("WM:PV").await, "already gone");
        assert!(closed.try_recv().is_err(), "a no-op drop closed a channel");
    }

    /// `flush` closes every downstream channel open on a removed upstream.
    #[tokio::test]
    async fn flush_closes_every_channel_open_on_a_removed_upstream() {
        let client = Arc::new(PvaClient::builder().build());
        let cache = ChannelCache::new(
            crate::test_reactor(),
            client,
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        let (tx, mut closed) = tokio::sync::mpsc::unbounded_channel();
        let (a, b) = (
            ChannelControl::new(1, tx.clone()),
            ChannelControl::new(2, tx),
        );
        cache.insert_test_connection("A:PV").await;
        cache.insert_test_connection("B:PV").await;
        cache.attach_downstream("A:PV", &a);
        cache.attach_downstream("B:PV", &b);

        assert_eq!(cache.flush().await, 2, "both channels removed");
        let mut got = vec![closed.try_recv().unwrap(), closed.try_recv().unwrap()];
        got.sort_by_key(ChannelControl::sid);
        assert_eq!(got, [a, b]);
        assert!(closed.try_recv().is_err());
    }

    /// One PV asked for under several distinct pvRequests is ONE cached
    /// channel with several unique subscriptions — pva2pva keys the top-level
    /// `ChannelCache::entries` by channel name and nests the per-pvRequest
    /// monitors in `ChannelCacheEntry::mon_entries` (`chancache.h:108-125`).
    /// `cacheSize` (`entry_count`), the admission cap, and `cleanerRemoved`
    /// must therefore count CHANNELS, not monitor variants; the report row
    /// surfaces the variant count separately as pva2pva's `<n>` unique
    /// subscription(s) (`p2pApp/server.cpp:218,228`).
    ///
    /// Pre-fix the flat `(pv_name, pv_request)` map made all three of these
    /// count variants, so this same PV reported `cacheSize=3`, ate three
    /// admission slots, and bumped `cleanerRemoved` by three. By boundary:
    /// one channel / three variants → entry_count==1, status row
    /// subscriptions==3, drop removes the whole channel.
    #[tokio::test]
    async fn monitor_variants_count_as_one_channel() {
        let client = Arc::new(PvaClient::builder().build());
        let cache = ChannelCache::new(
            crate::test_reactor(),
            client,
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        // Same PV name, three distinct serialized-pvRequest keys.
        cache.insert_test_variant("VAR:PV", Vec::new()).await;
        cache.insert_test_variant("VAR:PV", vec![1, 2, 3]).await;
        cache.insert_test_variant("VAR:PV", vec![4, 5, 6]).await;
        // …and an unrelated second channel.
        cache.insert_test_entry("OTHER:PV").await;

        // cacheSize counts channels: 2, not 4 monitor variants.
        assert_eq!(
            cache.entry_count().await,
            2,
            "cacheSize must count channels, not pvRequest variants"
        );

        // The status row for the multi-variant channel reports its three
        // unique subscriptions, while the cache lists two channel rows.
        let status = cache.entry_status(64).await;
        assert_eq!(status.total, 2, "report total counts channels");
        let var = status
            .entries
            .iter()
            .find(|e| e.pv_name == "VAR:PV")
            .expect("VAR:PV channel row present");
        assert_eq!(
            var.subscriptions, 3,
            "channel row reports its unique-subscription (variant) count"
        );

        // Dropping the channel takes all three variants with it.
        assert!(cache.drop_entry("VAR:PV").await, "channel was present");
        assert_eq!(
            cache.entry_count().await,
            1,
            "dropping a channel removes all its variants"
        );
    }

    /// Closing the upstream client ends a hold, whether it is connected or
    /// still retrying a refused upstream: its channel stops, the next ask
    /// replaces it, and an admission waiting on it returns at once instead of
    /// waiting out its window.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_hold_ends_once_its_client_is_closed() {
        use epics_pva_rs::pvdata::PvStructure;
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
        use fact_budget::FACT_BUDGET;
        async fn ends(cache: &ChannelCache, pv_name: &str) -> Arc<HoldLink> {
            let map = cache.entries.lock().await;
            let hold = map[pv_name].upstream.as_ref().expect("held");
            let connect = hold.connect.as_ref().expect("opened");
            tokio::time::timeout(FACT_BUDGET, connect.closed())
                .await
                .expect("the hold's driver stops with its client");
            assert!(!hold.is_driven());
            hold.link.clone()
        }
        async fn replaced(cache: &ChannelCache, pv_name: &str, ended: &Arc<HoldLink>) {
            assert!(!cache.answer_search(pv_name).await);
            let map = cache.entries.lock().await;
            let hold = map[pv_name].upstream.as_ref().expect("held");
            assert!(!Arc::ptr_eq(&hold.link, ended), "the ended hold was kept");
        }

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
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(FACT_BUDGET)
            .build();
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        tokio::time::timeout(FACT_BUDGET, async {
            while !cache.answer_search("US:HELD").await {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the hold connects");
        cache.client().close();
        let link = ends(&cache, "US:HELD").await;
        let down = tokio::time::timeout(FACT_BUDGET, link.wait_for(|l| !matches!(l, Link::Up)))
            .await
            .expect("the connected hold goes down with its client");
        assert!(
            !matches!(down, Link::Ended),
            "its link stays open while it is held"
        );
        replaced(&cache, "US:HELD", &link).await;
        drop((cache, server));

        let refused = std::net::TcpListener::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap();
        let client = PvaClient::builder()
            .server_addr(refused)
            .timeout(FACT_BUDGET)
            .build();
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        let mut admission = std::pin::pin!(cache.admit_connection("US:REFUSED", 2 * FACT_BUDGET));
        let first = std::future::poll_fn(|cx| std::task::Poll::Ready(admission.as_mut().poll(cx)));
        assert!(first.await.is_pending(), "admitted a refused upstream");
        cache.client().close();
        let admitted = tokio::time::timeout(FACT_BUDGET, admission)
            .await
            .expect("the admission returns once its client closes");
        assert!(
            matches!(admitted, Err(GwError::Other(_))),
            "admitted {admitted:?}"
        );
        let link = ends(&cache, "US:REFUSED").await;
        replaced(&cache, "US:REFUSED", &link).await;
    }

    /// An admission waiting on a hold returns once the hold is dropped, rather
    /// than waiting out its window on a link nothing moves any more.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn an_admission_returns_once_its_hold_is_dropped() {
        use fact_budget::FACT_BUDGET;
        let refused = std::net::TcpListener::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap();
        let client = PvaClient::builder()
            .server_addr(refused)
            .timeout(FACT_BUDGET)
            .build();
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        let mut admission = std::pin::pin!(cache.admit_connection("US:DROPPED", 2 * FACT_BUDGET));
        let first = std::future::poll_fn(|cx| std::task::Poll::Ready(admission.as_mut().poll(cx)));
        assert!(first.await.is_pending(), "admitted a refused upstream");
        assert!(cache.drop_entry("US:DROPPED").await, "the hold was cached");
        let admitted = tokio::time::timeout(FACT_BUDGET, admission)
            .await
            .expect("the admission returns once its hold is dropped");
        assert!(
            matches!(admitted, Err(GwError::Other(_))),
            "admitted {admitted:?}"
        );
    }

    /// Holds a search storm opens for names the upstream does not serve fill
    /// the cache; a new name then takes the slot of the one that has waited
    /// longest without connecting, so a served name still connects.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn names_nobody_serves_yield_a_full_cache_to_a_served_name() {
        use epics_pva_rs::pvdata::PvStructure;
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
        use fact_budget::FACT_BUDGET;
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
        upstream.add("US:LIVE", pv);
        let server = PvaServer::start(Arc::new(upstream), PvaServerConfig::isolated()).unwrap();
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(FACT_BUDGET)
            .build();
        let cache = ChannelCache::with_max_entries(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(Duration::from_secs(60)).unwrap(),
            4,
        );
        for i in 0..4 {
            assert!(!cache.answer_search(&format!("US:ABSENT{i}")).await);
        }
        assert_eq!(cache.entry_count().await, 4);

        tokio::time::timeout(FACT_BUDGET, async {
            while !cache.answer_search("US:LIVE").await {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the served name connects");
        let names = cache.names().await;
        assert_eq!(names.len(), 4);
        assert!(names.iter().any(|n| n == "US:LIVE"));
    }

    /// A held upstream that has connected keeps its slot in a full cache.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_connected_hold_keeps_its_slot_in_a_full_cache() {
        let cache = ChannelCache::with_max_entries(
            crate::test_reactor(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
            2,
        );
        cache.insert_test_connection("US:A").await;
        cache.insert_test_connection("US:B").await;
        assert!(!cache.answer_search("US:C").await);
        assert_eq!(cache.names().await, ["US:A", "US:B"]);
    }

    fn channel(sid: u32) -> ChannelControl {
        ChannelControl::new(sid, tokio::sync::mpsc::unbounded_channel().0)
    }

    /// A downstream channel's close detaches it from the upstream it opened
    /// on; the upstream stays in use until its last channel closes.
    #[test]
    fn an_upstream_is_in_use_until_its_last_downstream_channel_closes() {
        let downstream = Downstream::default();
        let (a, b) = (channel(1), channel(1));
        downstream.attach("US:A", &a);
        downstream.attach("US:A", &b);
        downstream.detach(&a);
        assert!(downstream.in_use("US:A"));
        downstream.detach(&b);
        assert!(!downstream.in_use("US:A"));
    }

    /// The cleaner keeps a hold while a downstream channel is open on it,
    /// and ages it out as usual once the channel closes.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn the_cleaner_keeps_a_hold_a_downstream_channel_is_open_on() {
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        cache.insert_test_connection("US:A").await;
        let open = channel(1);
        cache.attach_downstream("US:A", &open);
        for _ in 0..3 {
            cache.cleanup_tick_for_test().await;
        }
        assert_eq!(cache.names().await, ["US:A"]);
        cache.detach_downstream(&open);
        cache.cleanup_tick_for_test().await;
        cache.cleanup_tick_for_test().await;
        assert_eq!(cache.entry_count().await, 0);
    }

    /// A full cache's sweep of idle holds and its yield of the hold waiting
    /// longest to connect both pass over a hold a downstream channel is
    /// open on.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_hold_a_downstream_channel_is_open_on_keeps_its_slot_in_a_full_cache() {
        for poke in [false, true] {
            let cache = ChannelCache::with_max_entries(
                crate::test_reactor(),
                Arc::new(PvaClient::builder().build()),
                Period::new(Duration::from_secs(60)).unwrap(),
                2,
            );
            for name in ["US:A", "US:B"] {
                let mut hold = UpstreamHold::new(
                    HoldLink::new(Link::Opening(Instant::now())),
                    None,
                    name,
                    &cache.downstream,
                );
                hold.poke = poke;
                cache.entries.lock().await.insert(
                    name.to_string(),
                    ChannelEntry {
                        upstream: Some(hold),
                        ..ChannelEntry::new()
                    },
                );
            }
            cache.attach_downstream("US:A", &channel(1));
            assert!(!cache.answer_search("US:C").await);
            assert_eq!(cache.names().await, ["US:A", "US:C"], "poke {poke}");
        }
    }

    /// A connection-only admission (`has_pv`/`pvconnect` routed through the
    /// cache) is counted in `cacheSize`, survives exactly one idle cleanup
    /// tick of grace before ageing out, and is reachable by `drop`/`flush`
    /// — the accounting half that keeps a connectionless probe's channel
    /// visible to the operator surface instead of an untracked client entry.
    #[tokio::test]
    async fn connection_admission_counts_ages_out_and_drops() {
        let client = Arc::new(PvaClient::builder().build());
        let cache = ChannelCache::new(
            crate::test_reactor(),
            client,
            Period::new(Duration::from_secs(60)).unwrap(),
        );

        cache.insert_test_connection("CONN:PV").await;
        assert_eq!(
            cache.entry_count().await,
            1,
            "connection-only admission counts in cacheSize"
        );
        // It is reported as a connected channel with zero subscriptions.
        let status = cache.entry_status(64).await;
        let row = status
            .entries
            .iter()
            .find(|e| e.pv_name == "CONN:PV")
            .expect("connection admission has a status row");
        assert!(row.connected, "a connected probe reports connected");
        assert_eq!(
            row.subscriptions, 0,
            "connection-only channel has no monitors"
        );

        // One grace tick keeps it; the next idle tick ages it out.
        cache.cleanup_tick_for_test().await;
        assert_eq!(
            cache.entry_count().await,
            1,
            "connection admission survives one grace tick"
        );
        cache.cleanup_tick_for_test().await;
        assert_eq!(
            cache.entry_count().await,
            0,
            "idle connection admission ages out on the next tick"
        );

        // Reachable by drop_entry and flush.
        cache.insert_test_connection("CONN:PV").await;
        assert!(
            cache.drop_entry("CONN:PV").await,
            "connection admission is droppable by name"
        );
        cache.insert_test_connection("A:PV").await;
        cache.insert_test_connection("B:PV").await;
        assert_eq!(
            cache.flush().await,
            2,
            "flush removes connection-only admissions"
        );
        assert_eq!(cache.entry_count().await, 0);
    }
}
