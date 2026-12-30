//! Per-PV upstream-channel cache for the PVA gateway.
//!
//! Mirrors `pva2pva/p2pApp/chancache.{h,cpp}` `ChannelCache` /
//! `ChannelCacheEntry` — a deduplicated map keyed by PV name. Each
//! entry owns one upstream connection and one upstream monitor task
//! (spun up on first interest, kept alive for the entry's lifetime),
//! which posts the upstream values into the queue of every downstream
//! monitor on it.
//!
//! The C++ version uses `epicsTimer` to expire entries that have lost
//! all interest; we use a simple periodic sweep (default 30 s) over
//! the map and prune entries whose `drop_poke` is false AND that feed
//! no open downstream monitor queue. Downstream `subscribe()` calls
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

// RTEMS-EXEC-MODEL-ALLOW(7): checked to pass on the exec backend under
// `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p epics-bridge-rs
// --features pva-gateway` (the gateway's spawns/timers ride the runtime::task
// seam; 672 run, 672 passed on this tree). The default exec-backend gate omits
// `pva-gateway`, so re-run that combo when touching this module.

use std::collections::{BTreeMap, HashMap};
use std::num::NonZeroU64;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, OnceLock, Weak};
use std::time::{Duration, Instant};

use parking_lot::RwLock;
use tokio::sync::Notify;

use epics_base_rs::runtime::task::{Period, Reactor, TaskHandle};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::context::ConnectHandle;
use epics_pva_rs::client_native::ops_v2::{
    MonitorConnEvent, MonitorTermination, SubscriptionHandle,
};
use epics_pva_rs::client_native::server_conn::CircuitId;
use epics_pva_rs::pv_request::PvRequest;
use epics_pva_rs::pvdata::{FieldDesc, PvField};
use epics_pva_rs::server_native::source::{ChannelControl, OpError, SourceRead};
use epics_pva_rs::server_native::{
    MonitorOutbox, MonitorRing, MonitorUpdate, RawMonitorEvent, SquashTail,
};

use super::error::{GwError, GwResult};
use super::source::upstream_op_error;

/// Default cache cleanup period — matches p2pApp `cacheClean` 30 s.
pub const DEFAULT_CLEANUP_INTERVAL: Period = Period::from_secs(NonZeroU64::new(30).unwrap());

/// Default ceiling on cached channels, and on idle upstream monitors. A
/// misbehaving client searching random PV names, or opening monitors under
/// made-up pvRequests, would otherwise cause the cache to grow until
/// `cleanup_interval` fires. 50 000 is comfortably above any real IOC's PV
/// count and well below typical heap/socket budgets.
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
/// upstream monitor task → the queues of N downstream monitors.
pub struct UpstreamEntry {
    pub pv_name: String,
    /// Its key among its channel's monitors ([`pv_request_key`]).
    req_key: Vec<u8>,
    /// The cached value and both fan-out streams, shared with the monitor
    /// task so it can publish without a reference to the entry.
    fanout: Arc<Fanout>,
    /// Background upstream monitor task, spawned once the entry is placed
    /// ([`Unplaced`]). Aborted on entry drop.
    monitor_task: OnceLock<AbortOnDrop>,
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
// The port does the same, structurally: the fan-out posts each event into
// every downstream monitor's own queue, sized by the monitor's queueSize
// ([`ChannelCache::subscribe`]), and a slow downstream squashes into that
// queue's tail. That is the overflow element.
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
    /// The cache's rights epoch as of the last rights-change marker this
    /// fan-out sent ([`Fanout::mark_rights_change`]).
    rights: u64,
    /// The id of the upstream subscription whose callbacks act on this
    /// fan-out ([`Fanout::open_subscription`]). Its end ([`Fanout::step`]),
    /// a frame that fails to decode among them, moves it past every id
    /// handed out, so no subscription is live until the monitor task opens
    /// the next, and ends every answered downstream monitor: none takes the
    /// next subscription's frames as the same stream.
    subscription: u64,
    /// Where the live subscription's INIT stands with the downstream
    /// monitors, and the INIT cycle it serves.
    setup: Setup,
    /// INITs accepted so far, so a downstream monitor registered while one
    /// was unanswered tells whether one was accepted since
    /// ([`Fanout::answer`]).
    initializations: u64,
}

/// One accepted upstream INIT of the live subscription: the type it
/// carried, the byte order of the connection it came on and what its frames
/// built. The client hands every frame of one INIT that INIT's type
/// (`pvmonitor_raw_frames_handle`), so a type changes only between cycles,
/// and nothing of a cycle outlives the subscription's end.
struct Cycle {
    introspection: Arc<FieldDesc>,
    order: Option<epics_pva_rs::proto::ByteOrder>,
    snapshot: Option<Snapshot>,
}

/// A cycle's frames folded into one value under the descriptor they carry.
struct Snapshot {
    introspection: Arc<FieldDesc>,
    /// The merge of every frame of the cycle. A delta frame's changed leaves
    /// are decoded into it in place ([`Cycle::fold`]), so this is always a
    /// whole structure.
    ///
    /// It carries no mark set of its own, because a monitor seed built from
    /// it does not declare one: pva2pva's seed is `elem->changedBitSet->set(0)`
    /// — the ROOT bit, "all changed" (`moncache.cpp:304-312`). See
    /// `monitor_seed`, the one owner of that rule.
    value: PvField,
}

impl Cycle {
    fn new(introspection: Arc<FieldDesc>) -> Self {
        Self {
            introspection,
            order: None,
            snapshot: None,
        }
    }

    /// The order a boundary or rights mark of this cycle is posted in:
    /// its frames', little-endian before its first.
    fn order(&self) -> epics_pva_rs::proto::ByteOrder {
        self.order.unwrap_or(epics_pva_rs::proto::ByteOrder::Little)
    }

    /// Decode one upstream raw monitor frame, the wire `changed | value |
    /// overrun` triplet, into the snapshot: its changed leaves in place, the
    /// others keeping their value, and the cycle's first frame onto the
    /// type's defaults. [`Torn`] when it does not decode completely, which
    /// ends the subscription and the cycle with it ([`Fanout::publish`]).
    fn fold(
        &mut self,
        desc: &Arc<FieldDesc>,
        body: &[u8],
        order: epics_pva_rs::proto::ByteOrder,
    ) -> Result<epics_pva_rs::proto::BitSet, Torn> {
        use epics_pva_rs::pvdata::encode::{
            TypeCache, decode_pv_field_with_bitset_into, default_value_for,
        };
        self.order = Some(order);
        let mut cur = std::io::Cursor::new(body);
        let changed = epics_pva_rs::proto::BitSet::decode(&mut cur, order).map_err(|_| Torn)?;
        let snapshot = self.snapshot.get_or_insert_with(|| Snapshot {
            introspection: desc.clone(),
            value: default_value_for(desc),
        });
        decode_pv_field_with_bitset_into(
            &mut snapshot.value,
            desc,
            &changed,
            0,
            &mut cur,
            order,
            &mut TypeCache::without_ceiling(),
        )
        .map_err(|_| Torn)?;
        Ok(changed)
    }
}

/// Why an upstream subscription ended, as [`Setup::step`] weighs it.
enum UpstreamEnd {
    /// The upstream server answered it with an error status, pvxs's
    /// `RemoteError`, or with an INIT it cannot be served under, a NULL
    /// type: the answers a handle monitor ends on with an error.
    Refused(OpError),
    /// It ended without the upstream's answer: the upstream FINISHed it, or
    /// the gateway could not reach or keep it (the connection failed or timed
    /// out, the channel closed, a frame did not decode). A later subscription
    /// may get through, so it never refuses the fan-out.
    Lost(OpError),
    /// The gateway's own client cannot open it: its context closed, it
    /// rejected the name or the request, or it had no thread or socket to
    /// open it with. This process's failure is no upstream's answer, so it
    /// refuses the fan-out at once, and the next lookup opens another.
    Fatal(OpError),
}

impl UpstreamEnd {
    fn of(error: epics_pva_rs::PvaError) -> Self {
        use epics_pva_rs::PvaError as E;
        let cause: fn(OpError) -> Self = match &error {
            E::RemoteError(_) => Self::Refused,
            E::Io(_)
            | E::Timeout
            | E::Interrupted
            | E::ChannelNotFound(_)
            | E::ConnectionRefused
            | E::Decode(_)
            | E::Disconnected
            | E::Finished
            | E::Connected => Self::Lost,
            E::Protocol(_) | E::InvalidValue(_) | E::ResourceExhausted(_) => Self::Fatal,
        };
        cause(upstream_op_error(error))
    }

    /// A subscription whose handle ended with `termination`. A handle ends
    /// on an error only when the upstream answers with one; a clean end of
    /// a live subscription is its channel's, a FINISH having ended it first
    /// ([`UpstreamSubscription::connection`]).
    fn ended(termination: MonitorTermination) -> Self {
        match termination {
            MonitorTermination::Failed(error) => Self::Refused(upstream_op_error(error)),
            MonitorTermination::Ended => {
                Self::Lost(upstream_op_error(epics_pva_rs::PvaError::Disconnected))
            }
        }
    }
}

/// The live upstream subscription's INIT, as a downstream monitor meets it,
/// and the INIT cycle it serves: a snapshot is cached and served only while
/// `Initialized`.
enum Setup {
    /// Unanswered, nothing accepted on the live subscription: a downstream
    /// monitor registers and waits for the answer, as one of p4p's setups
    /// (`pvxs_gw.cpp:777-781`). `on`, the circuit the live subscription
    /// connected on, once it has.
    Pending { on: Option<CircuitId> },
    /// Accepted: a downstream monitor attaches at once, seeded from the
    /// cycle's snapshot once there is one (`pvxs_gw.cpp:783-791`).
    Initialized(Cycle),
    /// Accepted, then the subscription left the cycle's connection, and no
    /// INIT was accepted since: a downstream monitor waits for the next.
    Interrupted(Cycle),
    /// Unanswered, the last subscription having ended with `error` while it
    /// was not serving, and the next is on its way: a lookup whose limit runs
    /// out first ([`Wait::Within`]) errs with `error`.
    Retrying { error: OpError, race: Race },
    /// The upstream declined the last subscription's INIT with this error,
    /// which no later one is taken to outlive: every downstream monitor
    /// waiting on it is refused with it at once, and the fan-out takes no
    /// further subscription (`pvxs_gw.cpp:626-641`, `:697-719`).
    Refused(OpError),
}

impl Default for Setup {
    fn default() -> Self {
        Self::Pending { on: None }
    }
}

impl Setup {
    /// The one transition of the setup, by what happened to the live
    /// subscription, and what the downstream monitors are owed for it.
    ///
    /// A departure stops the serving and decides nothing else, the client
    /// reporting one ahead of every error end. The race budget, one retry of
    /// a pvxs unanswered setup, which a full TX buffer makes of an accepted
    /// INIT (`servermon.cpp:121-131`) and a source declining for good sends
    /// too (an uncreated QSRV group), is held per upstream circuit: a
    /// connection on another circuit than the one it was spent on renews it,
    /// as do every observed loss and accepted INIT. An end refuses when
    /// fatal, or when it declines an unanswered setup past the budget; an end
    /// of an accepted cycle leaves the next subscription to answer, and its
    /// error to the monitors waiting since the cycle stopped serving.
    fn step(self, input: SetupInput) -> (Self, Stepped) {
        use SetupInput as In;
        use UpstreamEnd as End;
        let order = self.order();
        let ended = |setup: Self| {
            let refused = matches!(setup, Self::Refused(_));
            (setup, Stepped::Ended { order, refused })
        };
        match (self, input) {
            (Self::Refused(error), In::Ended(_)) => ended(Self::Refused(error)),
            (Self::Refused(error), In::Connected(_) | In::Disconnected | In::Initialized(_)) => {
                (Self::Refused(error), Stepped::Quiet)
            }
            (Self::Initialized(cycle), In::Disconnected) => {
                (Self::Interrupted(cycle), Stepped::Quiet)
            }
            (Self::Pending { .. }, In::Connected(circuit)) => {
                (Self::Pending { on: Some(circuit) }, Stepped::Quiet)
            }
            (
                setup @ Self::Retrying {
                    race: Race::Spent { on },
                    ..
                },
                In::Connected(circuit),
            ) if on == Some(circuit) => (setup, Stepped::Quiet),
            (Self::Retrying { error, .. }, In::Connected(circuit)) => (
                Self::Retrying {
                    error,
                    race: Race::Unspent { on: Some(circuit) },
                },
                Stepped::Quiet,
            ),
            (setup @ (Self::Initialized(_) | Self::Interrupted(_)), In::Connected(_))
            | (
                setup @ (Self::Pending { .. } | Self::Interrupted(_) | Self::Retrying { .. }),
                In::Disconnected,
            ) => (setup, Stepped::Quiet),
            (earlier, In::Initialized(introspection)) => {
                let retyped = earlier
                    .cycle()
                    .filter(|cycle| *cycle.introspection != *introspection)
                    .map(Cycle::order);
                (
                    Self::Initialized(Cycle::new(introspection)),
                    Stepped::Answered { retyped },
                )
            }
            (_, In::Ended(End::Fatal(error))) => ended(Self::Refused(error)),
            (Self::Initialized(_), In::Ended(_)) => ended(Self::Pending { on: None }),
            (Self::Interrupted(_), In::Ended(End::Refused(error) | End::Lost(error)))
            | (_, In::Ended(End::Lost(error))) => ended(Self::Retrying {
                error,
                race: Race::Unspent { on: None },
            }),
            (
                Self::Pending { on }
                | Self::Retrying {
                    race: Race::Unspent { on },
                    ..
                },
                In::Ended(End::Refused(error)),
            ) if unanswered_setup(&error) => ended(Self::Retrying {
                error,
                race: Race::Spent { on },
            }),
            (Self::Pending { .. } | Self::Retrying { .. }, In::Ended(End::Refused(error))) => {
                ended(Self::Refused(error))
            }
        }
    }

    /// The INIT cycle the live subscription is on, accepted or not since.
    fn cycle(&self) -> Option<&Cycle> {
        match self {
            Self::Initialized(cycle) | Self::Interrupted(cycle) => Some(cycle),
            Self::Pending { .. } | Self::Retrying { .. } | Self::Refused(_) => None,
        }
    }

    /// The snapshot served as the upstream's current value.
    fn snapshot(&self) -> Option<&Snapshot> {
        match self {
            Self::Initialized(cycle) => cycle.snapshot.as_ref(),
            Self::Pending { .. }
            | Self::Interrupted(_)
            | Self::Retrying { .. }
            | Self::Refused(_) => None,
        }
    }

    /// The order a boundary or rights mark is posted in now.
    fn order(&self) -> epics_pva_rs::proto::ByteOrder {
        self.cycle()
            .map_or(epics_pva_rs::proto::ByteOrder::Little, Cycle::order)
    }

    /// When the next subscription opens, the monitor task's backoff running
    /// out at `backed_off`: never once refused, and by `owed`, the earliest
    /// [`Wait::owed`] of the waits no subscription opened for since they
    /// started, so every lookup sees one opened within its limit whatever
    /// ended the last.
    fn resubscribe_at(&self, backed_off: Instant, owed: Option<Instant>) -> Option<Instant> {
        let at = owed.map_or(backed_off, |owed| owed.min(backed_off));
        match self {
            Self::Refused(_) => None,
            Self::Pending { .. }
            | Self::Initialized(_)
            | Self::Interrupted(_)
            | Self::Retrying { .. } => Some(at),
        }
    }
}

/// A pvxs unanswered setup's one retry per upstream circuit
/// ([`unanswered_setup`]), held for the circuit `on`: the live
/// subscription's once it connects, else the last one's, if it connected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Race {
    /// Not taken on `on` since the last observed loss or accepted INIT.
    Unspent { on: Option<CircuitId> },
    /// Taken on `on`.
    Spent { on: Option<CircuitId> },
}

/// What happened to the live upstream subscription, as [`Setup::step`]
/// takes it.
enum SetupInput {
    /// It connected on this circuit and sent its INIT.
    Connected(CircuitId),
    /// It left its connection: lost it, or about to end on an error.
    Disconnected,
    /// The upstream accepted its INIT, which carried this type.
    Initialized(Arc<FieldDesc>),
    /// It ended, never to deliver again.
    Ended(UpstreamEnd),
}

/// What a [`Setup::step`] owes the downstream monitors.
enum Stepped {
    Quiet,
    /// The INIT was taken, and the waiting monitors are answered. Those
    /// answered in the earlier cycle end first, in the order `retyped`
    /// gives, if it carried another type: the new body under a downstream's
    /// original INIT descriptor is undecodable, as pvxs treats a type change
    /// (`ioc/pvalink_channel.cpp:342-351` `onTypeChange()`).
    Answered {
        retyped: Option<epics_pva_rs::proto::ByteOrder>,
    },
    /// The subscription ended: every answered monitor ends in `order`, as
    /// p4p finishes its downstream monitors on an upstream `Finished`
    /// (`pvxs_gw.cpp:626-641`), and the waiting ones are answered if it
    /// `refused` the fan-out.
    Ended {
        order: epics_pva_rs::proto::ByteOrder,
        refused: bool,
    },
}

/// A frame that did not decode completely.
#[cfg_attr(test, derive(Debug))]
struct Torn;

/// An upstream subscription's claim on a [`Fanout`]. Only the live one's
/// frames and connection events act on it, so the late callbacks of a
/// subscription torn down for a restart are inert.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct SubscriptionId(u64);

/// What [`Fanout::publish`] did with one upstream frame.
#[derive(Debug, PartialEq, Eq)]
enum Published {
    /// Folded into the live cycle's snapshot and fanned out.
    Folded,
    /// It did not decode, so its subscription has ended with its cycle, and
    /// every downstream monitor answered in it with a boundary. The caller
    /// restarts the upstream monitor.
    Undecodable,
    /// Its subscription is no longer the live one, or has no accepted INIT.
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
        .setup
        .snapshot()
        .map(|snapshot| SourceRead::from(snapshot.value.clone()))
}

/// How long a lookup waits for its fan-out's INIT answer.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Wait {
    /// This long, and it errs once that is over.
    Within(Duration),
    /// As long as its caller does, which stops it by dropping it: an upstream
    /// that has not answered yet has not refused. It is still owed a
    /// subscription as early as one that waits `Within` this long.
    WhileAwaited(Duration),
}

impl Wait {
    /// When a lookup waiting from `since` errs.
    fn deadline(self, since: Instant) -> Option<Instant> {
        match self {
            Self::Within(limit) => Some(epics_base_rs::runtime::time::deadline_after(since, limit)),
            Self::WhileAwaited(_) => None,
        }
    }

    /// When a lookup waiting from `since` is owed a subscription
    /// ([`Fanout::start_waiting`]).
    fn owed(self, since: Instant) -> Instant {
        let (Self::Within(wait) | Self::WhileAwaited(wait)) = self;
        epics_base_rs::runtime::time::deadline_after(since, wait / 2)
    }
}

/// The lookups waiting for a [`Fanout`]'s INIT answer.
#[derive(Default)]
struct Waiters {
    count: usize,
    started: u64,
    /// Each lookup no subscription opened for since it started waiting.
    owed: std::collections::BTreeSet<Waiter>,
}

/// A lookup waiting for a [`Fanout`]'s INIT answer ([`Fanout::start_waiting`]),
/// ordered by when it is owed a subscription.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Waiter {
    owed: Instant,
    id: u64,
}

/// One upstream monitor's cached value and the queues of the downstream
/// monitors it feeds, under pva2pva's one entry mutex (`moncache.cpp:131` in
/// `monitorEvent`, `:279` in `MonitorUser::start`): an event is cached and
/// posted, and a subscriber registers and takes its seed, each under
/// `publish`, so a subscriber gets every event once — in its seed or in its
/// queue.
struct Fanout {
    publish: parking_lot::Mutex<Monitors>,
    state: RwLock<EntryState>,
    /// Pulsed when an INIT is accepted or the fan-out refused.
    /// [`ChannelCache::attach`] waits on it.
    answered: Notify,
    /// Pulsed when a lookup owed a subscription starts or stops waiting: the
    /// monitor task waiting to subscribe again weighs its delay anew
    /// ([`Fanout::resubscribe`]).
    waiter: Notify,
    /// The lookups of every kind waiting for this fan-out's INIT answer, a
    /// downstream monitor's or one registering none
    /// ([`ChannelCache::attach`]'s `Waiting`).
    waiters: parking_lot::Mutex<Waiters>,
    /// The cache's rights, whose changes this fan-out marks in its
    /// downstream monitors' queues.
    rights: Arc<Rights>,
}

/// A cache's access-rights epoch and the fan-outs that mark its moves: a
/// move is marked in every live fan-out's downstream queues at once
/// ([`Rights::changed`]), so a monitor on an upstream that never posts again
/// is re-checked too.
#[derive(Default)]
struct Rights {
    epoch: AtomicU64,
    /// Every live fan-out, by address: each leaves as it drops.
    fanouts: parking_lot::Mutex<HashMap<usize, std::sync::Weak<Fanout>>>,
}

impl Rights {
    fn now(&self) -> u64 {
        self.epoch.load(Ordering::Acquire)
    }

    /// A fan-out marking this epoch's moves from now on.
    fn fanout(self: &Arc<Self>) -> Arc<Fanout> {
        let fanout = Arc::new(Fanout::unmarked(self.clone()));
        self.fanouts
            .lock()
            .insert(Fanout::key(&fanout), Arc::downgrade(&fanout));
        fanout
    }

    /// The rights moved: every live fan-out marks it in its downstream
    /// monitors' queues now.
    fn changed(&self) {
        self.epoch.fetch_add(1, Ordering::AcqRel);
        let live: Vec<Arc<Fanout>> = self
            .fanouts
            .lock()
            .values()
            .filter_map(std::sync::Weak::upgrade)
            .collect();
        for fanout in live {
            fanout.mark_rights();
        }
    }
}

impl Drop for Fanout {
    fn drop(&mut self) {
        self.rights.fanouts.lock().remove(&Fanout::key(self));
    }
}

impl Fanout {
    /// A fan-out no rights change reaches but through its own publishes.
    #[cfg(test)]
    fn new(rights: Arc<Rights>) -> Self {
        Self::unmarked(rights)
    }

    fn unmarked(rights: Arc<Rights>) -> Self {
        let state = EntryState {
            rights: rights.now(),
            ..EntryState::default()
        };
        Self {
            publish: parking_lot::Mutex::new(Monitors::default()),
            state: RwLock::new(state),
            answered: Notify::new(),
            waiter: Notify::new(),
            waiters: parking_lot::Mutex::new(Waiters::default()),
            rights,
        }
    }

    fn key(fanout: &Fanout) -> usize {
        std::ptr::from_ref(fanout) as usize
    }

    /// Mark the latest rights change in every downstream monitor's queue
    /// now, ordered with the frames posted around it.
    fn mark_rights(&self) {
        let mut monitors = self.publish.lock();
        let order = self.state.read().setup.order();
        self.mark_rights_change(&mut monitors, order);
    }

    /// Make a new upstream subscription the live one, ending the previous.
    fn open_subscription(&self) -> SubscriptionId {
        let _held = self.publish.lock();
        let mut state = self.state.write();
        state.subscription += 1;
        self.waiters.lock().owed.clear();
        SubscriptionId(state.subscription)
    }

    /// A lookup starts waiting for the answer: it is owed a subscription
    /// opened by `owed` ([`Fanout::resubscribe`]), and the monitor task a
    /// wake ([`Self::wake`]).
    fn start_waiting(&self, owed: Instant) -> Waiter {
        let mut waiters = self.waiters.lock();
        waiters.count += 1;
        waiters.started += 1;
        let waiter = Waiter {
            owed,
            id: waiters.started,
        };
        waiters.owed.insert(waiter);
        waiter
    }

    /// `waiter` stops waiting: how many lookups still wait, and whether the
    /// monitor task is owed a wake ([`Self::wake`]), as it is when `waiter`
    /// was owed a subscription.
    fn stop_waiting(&self, waiter: Waiter) -> (usize, bool) {
        let mut waiters = self.waiters.lock();
        waiters.count -= 1;
        (waiters.count, waiters.owed.remove(&waiter))
    }

    /// The monitor task weighs its delay anew ([`Self::resubscribe`]).
    fn wake(&self) {
        self.waiter.notify_waiters();
    }

    /// How many lookups wait for the answer.
    fn waiting(&self) -> usize {
        self.waiters.lock().count
    }

    /// When the next subscription opens, the monitor task's backoff running
    /// out at `backed_off` ([`Setup::resubscribe_at`]).
    fn next_subscription(&self, backed_off: Instant) -> Option<Instant> {
        let owed = self.waiters.lock().owed.first().map(|waiter| waiter.owed);
        self.state.read().setup.resubscribe_at(backed_off, owed)
    }

    /// Register a downstream monitor through `register`, under `publish`, as
    /// p4p registers one under its upstream lock (`pvxs_gw.cpp:767-794`).
    /// Once the live subscription's INIT was accepted the monitor is attached;
    /// before, it waits for the answer, counted from `waiting`
    /// ([`Self::answer`]), and an event or boundary of an accepted
    /// subscription reaches it however soon after the answer it runs.
    fn attach<T>(
        &self,
        register: impl FnOnce(&mut Subscribers, &EntryState) -> T,
    ) -> Result<Registered<T>, OpError> {
        let mut monitors = self.publish.lock();
        let state = self.state.read();
        let answered = match &state.setup {
            Setup::Refused(error) => return Err(error.clone()),
            Setup::Initialized(_) => true,
            Setup::Pending { .. } | Setup::Interrupted(_) | Setup::Retrying { .. } => false,
        };
        if answered {
            return Ok(Registered {
                registration: register(&mut monitors.answered, &state),
                waiting: None,
            });
        }
        let registered = Registered {
            registration: register(&mut monitors.waiting, &state),
            waiting: Some(state.initializations),
        };
        Ok(registered)
    }

    /// The answer to a downstream monitor registered while the INIT counted
    /// `since` was unanswered: `None` until an INIT is accepted after it or
    /// the fan-out is refused.
    fn answer(&self, since: u64) -> Option<Result<(), OpError>> {
        let state = self.state.read();
        if state.initializations > since {
            return Some(Ok(()));
        }
        match &state.setup {
            Setup::Refused(error) => Some(Err(error.clone())),
            Setup::Pending { .. }
            | Setup::Initialized(_)
            | Setup::Interrupted(_)
            | Setup::Retrying { .. } => None,
        }
    }

    /// Whether an unanswered subscription's end refused this fan-out.
    fn refused(&self) -> bool {
        matches!(self.state.read().setup, Setup::Refused(_))
    }

    /// The error a lookup whose limit runs out unanswered errs with, if the
    /// last subscription ended while it was not serving.
    fn refusal(&self) -> Option<OpError> {
        match &self.state.read().setup {
            Setup::Retrying { error, .. } => Some(error.clone()),
            Setup::Pending { .. }
            | Setup::Initialized(_)
            | Setup::Interrupted(_)
            | Setup::Refused(_) => None,
        }
    }

    /// The live subscription of a fan-out that no monitor task drives.
    #[cfg(test)]
    fn live_subscription(&self) -> SubscriptionId {
        SubscriptionId(self.state.read().subscription)
    }

    /// Fold one frame of subscription `sub`'s accepted INIT into its cycle
    /// and post it to every downstream monitor answered in that cycle.
    fn publish(
        &self,
        sub: SubscriptionId,
        desc: &Arc<FieldDesc>,
        body: bytes::Bytes,
        order: epics_pva_rs::proto::ByteOrder,
    ) -> Published {
        let mut monitors = self.publish.lock();
        {
            let state = self.state.read();
            if state.subscription != sub.0 || !matches!(state.setup, Setup::Initialized(_)) {
                return Published::Stale;
            }
        }
        self.mark_rights_change(&mut monitors, order);
        let mut state = self.state.write();
        let Setup::Initialized(cycle) = &mut state.setup else {
            return Published::Stale;
        };
        let Ok(changed) = cycle.fold(desc, &body, order) else {
            // pvxs resets the circuit on a MONITOR frame it cannot decode
            // (clientmon.cpp:601-605) and the reconnect's INIT brings a
            // complete first update. Folding this subscription's next
            // delta frame onto no snapshot would rebuild it from type
            // defaults.
            let ended = Self::step_live(
                &mut monitors,
                &mut state,
                SetupInput::Ended(UpstreamEnd::Lost(OpError::failed(
                    "Upstream monitor update did not decode",
                ))),
            );
            drop(state);
            if let Stepped::Ended { refused: true, .. } = ended {
                self.answered.notify_waiters();
            }
            return Published::Undecodable;
        };
        let subscribers = &mut monitors.answered;
        // A decoded subscriber registers under `publish`, so with none now
        // no one can take this update.
        if subscribers.any_decoded()
            && let Some(snapshot) = &cycle.snapshot
        {
            subscribers.post_decoded(decoded_update(snapshot, desc, &changed));
        }
        drop(state);
        subscribers.post_raw(RawMonitorEvent {
            body_bytes: body,
            byte_order: order,
            type_changed: false,
            rights_changed: false,
            intro: Some(desc.clone()),
        });
        Published::Folded
    }

    /// Put a rights-change marker in every downstream monitor's queue once
    /// the cache's rights epoch moved past the last marker sent, by
    /// [`Rights::changed`] or, should it meet the move first, by the next
    /// publish ahead of its frame: the frames posted before it were posted
    /// under the rights they had, and the downstream monitor re-checks read
    /// access at the marker, after them
    /// ([`epics_pva_rs::server_native::source::RightsChanges::InStream`]).
    fn mark_rights_change(
        &self,
        monitors: &mut Monitors,
        byte_order: epics_pva_rs::proto::ByteOrder,
    ) {
        let now = self.rights.now();
        {
            let mut state = self.state.write();
            if state.rights == now {
                return;
            }
            state.rights = now;
        }
        monitors.answered.rights_changed(byte_order);
        monitors.waiting.rights_changed(byte_order);
    }

    /// [`Subscribers::register`] among the answered monitors, whatever the
    /// live subscription's setup.
    #[cfg(test)]
    fn subscribe(&self) -> Subscribed<MonitorUpdate> {
        let mut monitors = self.publish.lock();
        monitors
            .answered
            .register(&self.state.read(), TEST_QUEUE_SIZE, Some)
    }

    /// [`Subscribers::register_raw`] among the answered monitors, whatever
    /// the live subscription's setup.
    #[cfg(test)]
    fn subscribe_raw(&self) -> Subscribed<RawMonitorEvent> {
        let mut monitors = self.publish.lock();
        monitors
            .answered
            .register_raw(&self.state.read(), TEST_QUEUE_SIZE)
    }
}

/// The queue size of a downstream monitor a test registers.
#[cfg(test)]
const TEST_QUEUE_SIZE: usize = 64;

/// A downstream monitor registered on a [`Fanout`] ([`Fanout::attach`]).
struct Registered<T> {
    registration: T,
    /// The accepted-INIT count it waits past, or `None` when it registered
    /// on an accepted subscription.
    waiting: Option<u64>,
}

/// A downstream monitor registered on an upstream entry
/// ([`ChannelCache::subscribe`], [`ChannelCache::subscribe_raw`]).
pub struct Subscribed<T> {
    /// The cached snapshot, declared whole-structure (`monitor_seed`), or
    /// `None` before the first upstream event. An event is in exactly one of
    /// `seed` and `updates`.
    pub seed: Option<SourceRead>,
    /// The monitor's own queue, into which the entry's fan-out posts each
    /// later event, rights-change marker and boundary as it publishes it.
    pub updates: MonitorRing<T>,
}

/// The downstream monitors of a [`Fanout`], under its `publish` lock. Only
/// `answered` ones, whose INIT an accepted upstream INIT answered, take the
/// live cycle's frames, and the subscription's end. `waiting` ones take
/// rights-change markers alone until an accepted INIT moves them to
/// `answered` ([`Fanout::step`]), so a subscription that ends before
/// its INIT is accepted ends none of them.
#[derive(Default)]
struct Monitors {
    answered: Subscribers,
    waiting: Subscribers,
}

impl Monitors {
    fn answer_waiting(&mut self) {
        let waiting = std::mem::take(&mut self.waiting);
        self.answered.absorb(waiting);
    }

    /// The subscription ended: every monitor answered in it gets the
    /// boundary, in the order of the frames it took.
    fn end_answered(&mut self, order: epics_pva_rs::proto::ByteOrder) {
        self.answered.end(order);
    }

    /// The downstream monitors still reading their queues.
    fn open(&mut self) -> usize {
        self.answered.open() + self.waiting.open()
    }
}

/// The queues of a set of downstream monitors a [`Fanout`] feeds, held under
/// its `publish` lock. Everything is posted into them there, never from a
/// task: a downstream channel may be closed right after a post returns, and
/// its monitor must already hold the item, an end above all, when its server
/// takes the close.
#[derive(Default)]
struct Subscribers {
    decoded: Vec<Box<dyn DecodedQueue>>,
    raw: Vec<MonitorOutbox<RawMonitorEvent>>,
}

impl Subscribers {
    /// A decoded downstream monitor with a queue of `queue_size` carrying
    /// `item` of each update, and its seed.
    fn register<T: SquashTail + Send + 'static>(
        &mut self,
        state: &EntryState,
        queue_size: usize,
        item: fn(MonitorUpdate) -> Option<T>,
    ) -> Subscribed<T> {
        let (outbox, updates) = MonitorRing::bounded(queue_size);
        self.decoded.push(Box::new(Mapped { outbox, item }));
        Subscribed {
            seed: monitor_seed(state),
            updates,
        }
    }

    /// Raw-frame counterpart of [`Self::register`]: upstream MONITOR DATA
    /// bodies verbatim, so the server skips its own `encode_pv_field`.
    fn register_raw(
        &mut self,
        state: &EntryState,
        queue_size: usize,
    ) -> Subscribed<RawMonitorEvent> {
        let (outbox, updates) = MonitorRing::bounded(queue_size);
        self.raw.push(outbox);
        Subscribed {
            seed: monitor_seed(state),
            updates,
        }
    }

    /// Take `other`'s monitors still reading their queues.
    fn absorb(&mut self, other: Subscribers) {
        self.raw
            .extend(other.raw.into_iter().filter(|queue| !queue.is_closed()));
        self.decoded
            .extend(other.decoded.into_iter().filter(|queue| !queue.is_closed()));
    }

    fn any_decoded(&mut self) -> bool {
        self.decoded.retain(|queue| !queue.is_closed());
        !self.decoded.is_empty()
    }

    fn post_decoded(&mut self, update: MonitorUpdate) {
        self.decoded.retain(|queue| queue.post(update.clone()));
    }

    fn post_raw(&mut self, event: RawMonitorEvent) {
        self.raw.retain(|queue| queue.post(event.clone(), false));
    }

    fn rights_changed(&mut self, byte_order: epics_pva_rs::proto::ByteOrder) {
        self.post_raw(RawMonitorEvent {
            body_bytes: bytes::Bytes::new(),
            byte_order,
            type_changed: false,
            rights_changed: true,
            intro: None,
        });
        self.post_decoded(MonitorUpdate::rights_change());
    }

    /// End every downstream monitor with a subscription boundary, on the raw
    /// path a `type_changed` event and on the decoded one
    /// `MonitorUpdate::type_change()`, which the server sends as MONITOR
    /// FINISH, and stop feeding it. The single owner of "a boundary reaches
    /// every downstream monitor": a monitor on either path that missed it
    /// would keep serving values under the stale INIT descriptor.
    fn end(&mut self, byte_order: epics_pva_rs::proto::ByteOrder) {
        let boundary = RawMonitorEvent {
            body_bytes: bytes::Bytes::new(),
            byte_order,
            type_changed: true,
            rights_changed: false,
            intro: None,
        };
        for queue in std::mem::take(&mut self.raw) {
            queue.post(boundary.clone(), false);
        }
        for queue in std::mem::take(&mut self.decoded) {
            queue.post(MonitorUpdate::type_change());
        }
    }

    /// The downstream monitors still reading their queues.
    fn open(&mut self) -> usize {
        self.raw.retain(|queue| !queue.is_closed());
        self.decoded.retain(|queue| !queue.is_closed());
        self.raw.len() + self.decoded.len()
    }
}

/// A decoded downstream monitor's queue.
trait DecodedQueue: Send {
    /// Post what this queue carries of `update`; `false` once its monitor
    /// dropped it.
    fn post(&self, update: MonitorUpdate) -> bool;

    fn is_closed(&self) -> bool;
}

/// A queue of `T`, the part of each update `item` maps it to.
struct Mapped<T> {
    outbox: MonitorOutbox<T>,
    item: fn(MonitorUpdate) -> Option<T>,
}

impl<T: SquashTail + Send + 'static> DecodedQueue for Mapped<T> {
    fn post(&self, update: MonitorUpdate) -> bool {
        match (self.item)(update) {
            Some(item) => self.outbox.post(item, false),
            None => !self.outbox.is_closed(),
        }
    }

    fn is_closed(&self) -> bool {
        self.outbox.is_closed()
    }
}

/// The decoded stream's update for the frame just folded into `snapshot`:
/// the merged value, marked with that frame's own changed leaves, as
/// pva2pva copies the upstream changedBitSet onto each element
/// (`moncache.cpp:142,187`). A set root bit is the whole structure, which
/// has no path: `marked: None`.
fn decoded_update(
    snapshot: &Snapshot,
    desc: &FieldDesc,
    changed: &epics_pva_rs::proto::BitSet,
) -> MonitorUpdate {
    let marked = (!changed.get(0))
        .then(|| epics_pva_rs::pvdata::encode::changed_bitset_paths(desc, changed).into());
    MonitorUpdate {
        value: snapshot.value.clone().into(),
        marked,
        type_changed: false,
        rights_changed: false,
        overrun: Vec::new(),
    }
}

impl Fanout {
    /// Takes `input` for subscription `sub` if it is the live one: the setup
    /// moves by [`Setup::step`] and the downstream monitors get what the step
    /// owes them, as p4p connects its setups in `onInit`
    /// (`pvxs_gw.cpp:737-756`). A departure sends nothing downstream: a
    /// downstream monitor learns of a loss from its channel's close
    /// ([`Downstream::lose`]), on which its client re-creates it, as p4p
    /// masks its upstream monitor's disconnect (`pvxs_gw.cpp:111-123`,
    /// `:692`); a boundary would end it for good, a client taking the MONITOR
    /// FINISH it becomes as end-of-stream (pvxs `clientmon.cpp:743-744`). An
    /// end moves the id on, so no later callback of `sub` acts here. `None`
    /// once `sub` is not live.
    fn step(&self, sub: SubscriptionId, input: SetupInput) -> Option<Stepped> {
        let mut monitors = self.publish.lock();
        let stepped = {
            let mut state = self.state.write();
            if state.subscription != sub.0 {
                return None;
            }
            Self::step_live(&mut monitors, &mut state, input)
        };
        if let Stepped::Answered { .. } = stepped {
            monitors.answer_waiting();
        }
        if let Stepped::Answered { .. } | Stepped::Ended { refused: true, .. } = stepped {
            self.answered.notify_waiters();
        }
        Some(stepped)
    }

    /// [`Self::step`] under `publish` and `state`, the one place the setup
    /// changes: a boundary goes out in the order of the frames each answered
    /// monitor took.
    fn step_live(monitors: &mut Monitors, state: &mut EntryState, input: SetupInput) -> Stepped {
        let (setup, stepped) = std::mem::take(&mut state.setup).step(input);
        state.setup = setup;
        match stepped {
            Stepped::Quiet => {}
            Stepped::Answered { retyped } => {
                if let Some(order) = retyped {
                    monitors.end_answered(order);
                }
                state.initializations += 1;
            }
            Stepped::Ended { order, .. } => {
                state.subscription += 1;
                monitors.end_answered(order);
            }
        }
        stepped
    }

    /// Waits until the next subscription may open after one ended at
    /// `ended`, the monitor task's delay being `backoff`
    /// ([`Fanout::next_subscription`]): `false` if none may.
    async fn resubscribe(&self, ended: Instant, backoff: Duration) -> bool {
        let backed_off = epics_base_rs::runtime::time::deadline_after(ended, backoff);
        loop {
            let waiter = self.waiter.notified();
            tokio::pin!(waiter);
            waiter.as_mut().enable();
            let Some(at) = self.next_subscription(backed_off) else {
                return false;
            };
            let left = at.saturating_duration_since(Instant::now());
            if left.is_zero()
                || epics_base_rs::runtime::task::timeout(left, waiter)
                    .await
                    .is_err()
            {
                return true;
            }
        }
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

    /// The descriptor of the served snapshot.
    pub fn introspection(&self) -> Option<Arc<FieldDesc>> {
        self.fanout
            .state
            .read()
            .setup
            .snapshot()
            .map(|snapshot| snapshot.introspection.clone())
    }

    /// [`Subscribers::register`], counted as a use of this entry.
    fn register<T: SquashTail + Send + 'static>(
        &self,
        subscribers: &mut Subscribers,
        state: &EntryState,
        queue_size: usize,
        item: fn(MonitorUpdate) -> Option<T>,
    ) -> Subscribed<T> {
        self.poke();
        subscribers.register(state, queue_size, item)
    }

    /// [`Subscribers::register_raw`], counted as a use of this entry.
    fn register_raw(
        &self,
        subscribers: &mut Subscribers,
        state: &EntryState,
        queue_size: usize,
    ) -> Subscribed<RawMonitorEvent> {
        self.poke();
        subscribers.register_raw(state, queue_size)
    }

    /// [`Self::register`] among the answered monitors, whatever the live
    /// subscription's setup.
    #[cfg(test)]
    fn subscribe(&self) -> Subscribed<MonitorUpdate> {
        let mut monitors = self.fanout.publish.lock();
        self.register(
            &mut monitors.answered,
            &self.fanout.state.read(),
            TEST_QUEUE_SIZE,
            Some,
        )
    }

    /// Number of downstream monitors, decoded and raw, still reading the
    /// queues this entry posts into.
    pub fn subscriber_count(&self) -> usize {
        self.fanout.publish.lock().open()
    }

    /// The cleaner's keep-predicate: an entry is retained
    /// when it still holds its one-tick `drop_poke` grace (freshly spawned /
    /// recently looked up), has at least one live downstream MONITOR
    /// subscriber, or a lookup is waiting for its INIT answer.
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
    /// every downstream subscriber. Retention is the count of open downstream
    /// monitor queues, which is what "monitor interest" actually is, whatever
    /// else happens to hold an `Arc`.
    fn is_retained(&self) -> bool {
        *self.drop_poke.lock() || self.in_use()
    }

    /// Whether a downstream monitor reads it or a lookup waits on it.
    fn in_use(&self) -> bool {
        self.fanout.waiting() > 0 || self.subscriber_count() > 0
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
/// unique subscriptions, not three cache entries, and increments
/// `cleanerRemoved` by one when it ages out, matching pva2pva. The variants
/// have a bound of their own: `max_subscribers` limits those in use, and the
/// cache keeps at most `max_entries` idle ones ([`Entries::idle`]).
struct ChannelEntry {
    /// The upstream channel a search or channel admission opened, without a
    /// monitor — pva2pva `ChannelCacheEntry::channel`. `None` for a channel
    /// only the MONITOR path has asked for. Declared, so dropped, before
    /// `monitors`: its end closes the downstream channels open on it, and a
    /// monitor queue that ends while its channel is open is a FINISH, which
    /// the client takes for good.
    upstream: Option<UpstreamHold>,
    /// Upstream monitor variants for this channel, keyed by serialized
    /// downstream pvRequest bytes (see [`pv_request_key`]). pva2pva
    /// `ChannelCacheEntry::mon_entries`.
    monitors: HashMap<Vec<u8>, Arc<UpstreamEntry>>,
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
    /// Set by the task that opens the connect, so the hold is stored before
    /// anything awaits; unset while that task lives ([`Opening`]).
    connect: Arc<OnceLock<HoldConnect>>,
    /// The task opening the connect, started before the hold is placed in
    /// the cache; aborted with the hold.
    _opening: AbortOnDrop,
}

/// The task opening a hold's connect. However the task ends — the connect
/// opened or failed, or the task cancelled, even unrun — it leaves the
/// hold's `connect` set.
struct Opening {
    connect: Arc<OnceLock<HoldConnect>>,
    link: Arc<HoldLink>,
    downstream: Arc<Downstream>,
    upstream: String,
}

impl Opening {
    fn start(self, reactor: &Reactor, client: &Arc<PvaClient>) -> TaskHandle<()> {
        let client = client.clone();
        spawn_unlocked(reactor, async move {
            let (up, down) = (self.link.clone(), self.link.clone());
            let (lost, lost_name) = (self.downstream.clone(), self.upstream.clone());
            let opened = client
                .connect(&self.upstream)
                .on_connect(move || {
                    up.update(|_| Some(Link::Up));
                })
                .on_disconnect(move || lost.lose(&lost_name, &down))
                .exec()
                .await;
            match opened {
                Ok(connect) => self.opened(connect),
                Err(e) => tracing::debug!(
                    pv = %self.upstream,
                    error = %e,
                    "pva-gateway: upstream hold failed to open"
                ),
            }
        })
    }

    fn opened(self, connect: ConnectHandle) {
        let _ = self.connect.set(HoldConnect::Open(connect));
    }
}

/// A hold ended without its connect is not driven by the time its link
/// ends, so the next ask replaces it; an admission the end wakes is refused
/// if the hold never connected.
impl Drop for Opening {
    fn drop(&mut self) {
        if self.connect.set(HoldConnect::Failed).is_ok() {
            self.link.update(|link| match link {
                Link::Opening(_) => Some(Link::Failed),
                _ => Some(Link::Ended),
            });
            self.downstream.end(&self.upstream, &self.link);
        }
    }
}

/// How a hold's connect opened.
enum HoldConnect {
    Open(ConnectHandle),
    Failed,
}

/// A held upstream channel's connection state.
#[derive(Clone, Copy, Debug)]
enum Link {
    /// Opened at this instant and never connected since.
    Opening(Instant),
    Up,
    /// Disconnected at this instant.
    Down(Instant),
    /// Its connect failed to open before it ever connected.
    Failed,
    /// The hold was dropped, or its connect failed to open after it connected.
    Ended,
}

/// A hold's [`Link`], which its connect's callbacks move and admission waits
/// on.
pub(super) struct HoldLink {
    link: parking_lot::Mutex<Link>,
    /// Pulsed at each change of `link`.
    changed: Notify,
    /// Recency grace, set by each ask and lowered one cleaner tick at a time
    /// like [`UpstreamEntry::drop_poke`].
    poked: AtomicBool,
    /// The admissions waiting on it, under which a full cache does not
    /// evict it ([`Admitting`]).
    admitting: AtomicUsize,
}

impl HoldLink {
    fn new(link: Link) -> Arc<Self> {
        Arc::new(Self {
            link: parking_lot::Mutex::new(link),
            changed: Notify::new(),
            poked: AtomicBool::new(true),
            admitting: AtomicUsize::new(0),
        })
    }

    fn get(&self) -> Link {
        *self.link.lock()
    }

    fn poke(&self) {
        self.poked.store(true, Ordering::Relaxed);
    }

    /// Lowers the grace; whether it was set.
    fn take_poke(&self) -> bool {
        self.poked.swap(false, Ordering::Relaxed)
    }

    fn admit(&self) {
        self.admitting.fetch_add(1, Ordering::Relaxed);
    }

    /// An admission left; whether it was the last.
    fn leave(&self) -> bool {
        self.admitting.fetch_sub(1, Ordering::Relaxed) == 1
    }

    fn admitted(&self) -> bool {
        self.admitting.load(Ordering::Relaxed) > 0
    }

    /// `to` applied to the link unless the hold has failed or ended, which no
    /// later callback leaves; whether it changed.
    fn update(&self, to: impl FnOnce(Link) -> Option<Link>) -> bool {
        let changed = {
            let mut link = self.link.lock();
            match to(*link) {
                Some(next) if !matches!(*link, Link::Failed | Link::Ended) => {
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

    pub(super) fn is_up(&self) -> bool {
        matches!(self.get(), Link::Up)
    }

    /// Once the hold is connected, or `false` once it never will be.
    pub(super) async fn comes_up(self: Arc<Self>) -> bool {
        let settled = |link| matches!(link, Link::Up | Link::Failed | Link::Ended);
        matches!(self.wait_for(settled).await, Link::Up)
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
/// `:919`). Shared by the holds of every name, and each channel kept with the
/// link of the hold it attached to: the server reports a channel's open and
/// close outside the cache's lock, so a removed hold may end once channels are
/// open on the one that replaced it. Each live hold's link is here too, so a
/// channel attaching reads its upstream's connection as p4p reads
/// `connector->connected()` (`pvxs_gw.cpp:818-823`).
#[derive(Default)]
struct Downstream(parking_lot::Mutex<DownstreamChannels>);

#[derive(Default)]
struct DownstreamChannels {
    /// Each upstream's open downstream channels, with the link each attached
    /// to; an upstream is listed only while one is open.
    by_upstream: HashMap<String, HashMap<ChannelControl, Option<Arc<HoldLink>>>>,
    /// The upstream each open downstream channel attached to, so its close
    /// detaches from that one whatever the pvlist maps its name to by then.
    attached: HashMap<ChannelControl, String>,
    /// The link of each upstream's live hold.
    links: HashMap<String, Arc<HoldLink>>,
}

impl DownstreamChannels {
    /// The channels attached to `link`, a hold's of `upstream`.
    fn open_on(&self, upstream: &str, link: &HoldLink) -> Vec<ChannelControl> {
        let open = self.by_upstream.get(upstream).into_iter().flatten();
        open.filter(|(_, on)| on.as_deref().is_some_and(|on| std::ptr::eq(on, link)))
            .map(|(channel, _)| channel.clone())
            .collect()
    }
}

impl Downstream {
    /// Attaches `channel` to `upstream`'s live hold, and closes it unless that
    /// is connected: a loss or end before the attach closed nothing. Read
    /// after the insert, the link misses neither: one landing later closes
    /// the channel through [`Self::lose`] or [`Self::end`].
    fn attach(&self, upstream: &str, channel: &ChannelControl) {
        let up = {
            let c = &mut *self.0.lock();
            let link = c.links.get(upstream).cloned();
            c.by_upstream
                .entry(upstream.to_owned())
                .or_default()
                .insert(channel.clone(), link.clone());
            c.attached.insert(channel.clone(), upstream.to_owned());
            link.is_some_and(|link| matches!(link.get(), Link::Up))
        };
        if !up {
            channel.close();
        }
    }

    /// Whether `upstream`'s live hold is connected.
    fn connected(&self, upstream: &str) -> bool {
        self.0
            .lock()
            .links
            .get(upstream)
            .is_some_and(|link| matches!(link.get(), Link::Up))
    }

    fn register(&self, upstream: &str, link: &Arc<HoldLink>) {
        self.0
            .lock()
            .links
            .insert(upstream.to_owned(), Arc::clone(link));
    }

    /// The hold of `upstream` on `link` ended, its link already moved:
    /// unregister it unless a newer hold replaced it, and close the channels
    /// attached to it. Its upstream has not gone, so a put or RPC running
    /// there has its answer first: a pvxs client would send it again, and
    /// this repository's would not know whether it ran.
    fn end(&self, upstream: &str, link: &Arc<HoldLink>) {
        let open = {
            let c = &mut *self.0.lock();
            if c.links.get(upstream).is_some_and(|l| Arc::ptr_eq(l, link)) {
                c.links.remove(upstream);
            }
            c.open_on(upstream, link)
        };
        for channel in open {
            channel.close_when_answered();
        }
    }

    /// `link`, a hold's of `upstream`, went from connected to disconnected:
    /// close the channels attached to it.
    fn lose(&self, upstream: &str, link: &HoldLink) {
        if link.update(|link| matches!(link, Link::Up).then(|| Link::Down(Instant::now()))) {
            let open = self.0.lock().open_on(upstream, link);
            for channel in open {
                channel.close();
            }
        }
    }

    /// Detaches `channel`; the upstream it was the last channel open on.
    fn detach(&self, channel: &ChannelControl) -> Option<String> {
        let c = &mut *self.0.lock();
        let upstream = c.attached.remove(channel)?;
        if let Some(open) = c.by_upstream.get_mut(&upstream) {
            open.remove(channel);
            if open.is_empty() {
                c.by_upstream.remove(&upstream);
                return Some(upstream);
            }
        }
        None
    }

    fn in_use(&self, upstream: &str) -> bool {
        self.0.lock().by_upstream.contains_key(upstream)
    }

    /// Whether the cache must keep the hold of `upstream` on `link`: a
    /// downstream channel is open on it, or an admission waits on it.
    fn needs(&self, upstream: &str, link: &HoldLink) -> bool {
        link.admitted() || self.in_use(upstream)
    }
}

impl UpstreamHold {
    /// A hold of `pv_name` whose connect opens on a task on `reactor`, whose
    /// end without it ends the link ([`Opening`]). Registered once placed in
    /// the cache ([`ChannelCache::place_hold`]).
    fn open(
        reactor: &Reactor,
        client: &Arc<PvaClient>,
        pv_name: &str,
        downstream: &Arc<Downstream>,
    ) -> Self {
        let link = HoldLink::new(Link::Opening(Instant::now()));
        let connect = Arc::new(OnceLock::new());
        let opening = Opening {
            connect: Arc::clone(&connect),
            link: Arc::clone(&link),
            downstream: Arc::clone(downstream),
            upstream: pv_name.to_owned(),
        }
        .start(reactor, client);
        Self {
            link,
            downstream: Arc::clone(downstream),
            upstream: pv_name.to_owned(),
            connect,
            _opening: AbortOnDrop(opening.abort_handle()),
        }
    }

    /// Test-only: a hold of `upstream` on `link` with no connect behind it,
    /// as one whose connect failed to open.
    #[cfg(test)]
    fn standing(link: Arc<HoldLink>, upstream: &str, downstream: &Arc<Downstream>) -> Self {
        downstream.register(upstream, &link);
        Self {
            link,
            downstream: Arc::clone(downstream),
            upstream: upstream.to_owned(),
            connect: Arc::new(OnceLock::from(HoldConnect::Failed)),
            _opening: AbortOnDrop(crate::test_reactor().spawn(async {}).abort_handle()),
        }
    }

    /// Whether its channel still searches and reconnects itself, or is still
    /// opening: not once the connect failed to open, nor once its client
    /// closed.
    fn is_driven(&self) -> bool {
        match self.connect.get() {
            None => true,
            Some(HoldConnect::Open(connect)) => std::pin::pin!(connect.closed())
                .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()))
                .is_pending(),
            Some(HoldConnect::Failed) => false,
        }
    }

    /// Whether it has never connected: still opening, or failed to open.
    fn never_connected(&self) -> bool {
        matches!(self.link.get(), Link::Opening(_) | Link::Failed)
    }
}

/// An admission waiting on its hold ([`ChannelCache::admit_hold`]).
struct Admitting<'a> {
    cache: &'a ChannelCache,
    pv_name: &'a str,
    link: Arc<HoldLink>,
}

/// The last admission to leave a hold still opening alone offers it to a
/// full cache again.
impl Drop for Admitting<'_> {
    fn drop(&mut self) {
        if self.link.leave() {
            self.cache.locked(|entries, _| entries.offer(self.pv_name));
        }
    }
}

/// An admission waiting on the link holds the name anew once the hold is gone,
/// and the downstream channels attached to it close.
impl Drop for UpstreamHold {
    fn drop(&mut self) {
        self.link.update(|_| Some(Link::Ended));
        self.downstream.end(&self.upstream, &self.link);
    }
}

/// An open downstream monitor's use of `entry`, owned by its queue, which is
/// closed by the time this drops.
struct Reading {
    cache: Weak<ChannelCache>,
    entry: Weak<UpstreamEntry>,
}

impl Drop for Reading {
    fn drop(&mut self) {
        if let Some(cache) = self.cache.upgrade()
            && let Some(entry) = self.entry.upgrade()
        {
            cache.release(&entry);
        }
    }
}

impl ChannelEntry {
    fn new() -> Self {
        Self {
            upstream: None,
            monitors: HashMap::new(),
        }
    }

    /// Its hold's link, while the hold is alone on it, with no monitor, and
    /// has never connected.
    fn opening_alone(&self) -> Option<&Arc<HoldLink>> {
        let hold = self.upstream.as_ref()?;
        (self.monitors.is_empty() && hold.never_connected()).then_some(&hold.link)
    }
}

/// Keys in the order they were offered for eviction, each once.
struct Offers<K> {
    queue: BTreeMap<u64, K>,
    turns: HashMap<K, u64>,
    offered: u64,
}

impl<K> Default for Offers<K> {
    fn default() -> Self {
        Self {
            queue: BTreeMap::new(),
            turns: HashMap::new(),
            offered: 0,
        }
    }
}

impl<K: Clone + Eq + std::hash::Hash> Offers<K> {
    /// Offer `key`, which keeps its turn if it is offered already.
    fn offer(&mut self, key: K) {
        if let std::collections::hash_map::Entry::Vacant(turn) = self.turns.entry(key.clone()) {
            self.offered += 1;
            turn.insert(self.offered);
            self.queue.insert(self.offered, key);
        }
    }

    fn withdraw<Q>(&mut self, key: &Q)
    where
        K: std::borrow::Borrow<Q>,
        Q: Eq + std::hash::Hash + ?Sized,
    {
        if let Some(turn) = self.turns.remove(key) {
            self.queue.remove(&turn);
        }
    }

    fn oldest(&self) -> Option<&K> {
        self.queue.first_key_value().map(|(_, key)| key)
    }

    fn pop_oldest(&mut self) -> Option<K> {
        let (_, key) = self.queue.pop_first()?;
        self.turns.remove(&key);
        Some(key)
    }

    fn len(&self) -> usize {
        self.queue.len()
    }
}

/// A cached monitor variant, by identity.
#[derive(Clone)]
struct Variant(Arc<UpstreamEntry>);

impl PartialEq for Variant {
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }
}

impl Eq for Variant {}

impl std::hash::Hash for Variant {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        Arc::as_ptr(&self.0).hash(state);
    }
}

/// The cache's channels by name, with the holds a full cache may evict for a
/// new channel and the monitors it may close.
#[derive(Default)]
struct Entries {
    channels: HashMap<String, ChannelEntry>,
    /// The cached monitor variants nobody uses ([`UpstreamEntry::in_use`]),
    /// longest idle first: a variant enters as its last user leaves
    /// ([`Self::release`]) and leaves as it is used again or removed.
    idle: Offers<Variant>,
    /// Channels whose hold was offered at each turn that left it opening alone
    /// on them ([`ChannelEntry::opening_alone`]), oldest offer first. Each
    /// offer is looked at once: a hold it finds no longer so is offered again
    /// when the monitor in its way leaves, one a downstream channel is open
    /// on when that channel closes, and one an admission waits on when the
    /// last admission leaves. A hold offered already keeps its turn, and one
    /// that replaces another starts anew ([`ChannelCache::place_hold`]).
    opening: Offers<String>,
}

impl Entries {
    fn is_cached(&self, entry: &Arc<UpstreamEntry>) -> bool {
        self.channels
            .get(&entry.pv_name)
            .and_then(|channel| channel.monitors.get(&entry.req_key))
            .is_some_and(|cached| Arc::ptr_eq(cached, entry))
    }

    /// Cache `entry` in place of the variant its key had.
    fn place(&mut self, entry: &Arc<UpstreamEntry>, deferred: &mut Deferred) {
        let replaced = self
            .channels
            .entry(entry.pv_name.clone())
            .or_insert_with(ChannelEntry::new)
            .monitors
            .insert(entry.req_key.clone(), Arc::clone(entry));
        if let Some(replaced) = replaced {
            self.idle.withdraw(&Variant(Arc::clone(&replaced)));
            deferred.monitors.push(replaced);
        }
    }

    /// A user left `entry`: unused, it stays for a returning client, and past
    /// `max_idle` such variants the longest idle ones go.
    fn release(&mut self, entry: &Arc<UpstreamEntry>, max_idle: usize, deferred: &mut Deferred) {
        if entry.in_use() || !self.is_cached(entry) {
            return;
        }
        self.idle.offer(Variant(Arc::clone(entry)));
        while self.idle.len() > max_idle
            && let Some(Variant(oldest)) = self.idle.pop_oldest()
        {
            self.remove_variant(&oldest, deferred);
        }
    }

    /// Remove `entry`, if it is still its channel's variant and not one that
    /// replaced it, dropping the channel itself when it has no remaining
    /// variant and holds no upstream channel, so an emptied channel never
    /// lingers as a zero-variant ghost in `cacheSize`.
    fn remove_variant(&mut self, entry: &Arc<UpstreamEntry>, deferred: &mut Deferred) {
        self.idle.withdraw(&Variant(Arc::clone(entry)));
        if !self.is_cached(entry) {
            return;
        }
        let Some(channel) = self.channels.get_mut(&entry.pv_name) else {
            return;
        };
        deferred
            .monitors
            .extend(channel.monitors.remove(&entry.req_key));
        if channel.monitors.is_empty() && channel.upstream.is_none() {
            self.channels.remove(&entry.pv_name);
        } else {
            self.offer(&entry.pv_name);
        }
    }

    /// Remove `name`'s channel with every variant under it.
    fn remove_channel(&mut self, name: &str, deferred: &mut Deferred) -> bool {
        let Some(channel) = self.channels.remove(name) else {
            return false;
        };
        self.opening.withdraw(name);
        for entry in channel.monitors.values() {
            self.idle.withdraw(&Variant(Arc::clone(entry)));
        }
        deferred.channels.push(channel);
        true
    }

    /// Offer `name`'s hold, if it opens alone on its channel.
    fn offer(&mut self, name: &str) {
        if self
            .channels
            .get(name)
            .and_then(ChannelEntry::opening_alone)
            .is_some()
        {
            self.opening.offer(name.to_owned());
        }
    }

    /// Whether the oldest offer is a hold still opening alone on its
    /// channel, with no downstream channel open on it and no admission
    /// waiting on it, dropping the offers before it that no longer are.
    fn evictable(&mut self, downstream: &Downstream) -> bool {
        while let Some(name) = self.opening.oldest() {
            if self
                .channels
                .get(name)
                .and_then(ChannelEntry::opening_alone)
                .is_some_and(|link| !downstream.needs(name, link))
            {
                return true;
            }
            self.opening.pop_oldest();
        }
        false
    }

    /// Evict into `deferred` the channel of the oldest offered hold that is
    /// [`Self::evictable`].
    fn evict_opening(&mut self, downstream: &Downstream, deferred: &mut Deferred) -> bool {
        if self.evictable(downstream)
            && let Some(name) = self.opening.pop_oldest()
        {
            return self.remove_channel(&name, deferred);
        }
        false
    }
}

/// What a pass under the cache's lock leaves for once it is released
/// ([`ChannelCache::locked`]): what it took out of the cache, or did not
/// place, to drop, the monitor tasks of the variants it placed, to spawn,
/// and the monitor tasks owed a wake. Nothing under the lock wakes another
/// thread, which could preempt the holder while every admission and attach
/// waits on the lock, as p4p disposes of its sweep's trash and of an
/// upstream that lost the race to be placed after unlock
/// (`pvxs_gw.cpp:855-870`, `:905-936`).
#[derive(Default)]
struct Deferred {
    channels: Vec<ChannelEntry>,
    monitors: Vec<Arc<UpstreamEntry>>,
    spares: Vec<Unplaced>,
    starts: Vec<Unplaced>,
    holds: Vec<UpstreamHold>,
    wakes: Vec<Arc<Fanout>>,
}

impl Deferred {
    fn run(self, reactor: &Reactor) {
        let Self {
            channels,
            monitors,
            spares,
            starts,
            holds,
            wakes,
        } = self;
        drop((holds, channels, monitors, spares));
        for Unplaced { entry, task } in starts {
            let task = spawn_unlocked(reactor, task);
            let _ = entry.monitor_task.set(AbortOnDrop(task.abort_handle()));
        }
        for fanout in wakes {
            fanout.wake();
        }
    }
}

/// A new monitor variant whose upstream monitor task is not spawned yet:
/// only the one a pass places starts ([`Deferred::run`]), so lookups racing
/// to place it open one upstream subscription between them, as p4p opens
/// one per upstream (`pvxs_gw.cpp:671-700`).
struct Unplaced {
    entry: Arc<UpstreamEntry>,
    task: std::pin::Pin<Box<dyn Future<Output = ()> + Send>>,
}

/// A new upstream monitor task until it first runs. Lost unrun, its spawn
/// dropped by a full executor or a shutdown, it refuses the fan-out as a
/// client with no thread to open a subscription with
/// ([`UpstreamEnd::Fatal`]), so the next lookup opens another.
struct Unrun(Option<Arc<Fanout>>);

impl Unrun {
    fn ran(mut self) {
        self.0 = None;
    }
}

impl Drop for Unrun {
    fn drop(&mut self) {
        if let Some(fanout) = self.0.take() {
            let sub = fanout.open_subscription();
            fanout.step(
                sub,
                SetupInput::Ended(UpstreamEnd::Fatal(OpError::failed(
                    "Upstream monitor task never ran",
                ))),
            );
        }
    }
}

/// Spawns `task` on `reactor`, never in a pass under the cache's lock
/// ([`Deferred`]).
fn spawn_unlocked<F>(reactor: &Reactor, task: F) -> TaskHandle<F::Output>
where
    F: Future + Send + 'static,
    F::Output: Send + 'static,
{
    #[cfg(test)]
    spawning();
    reactor.spawn(task)
}

#[cfg(test)]
thread_local! {
    /// Whether this thread is in a pass under a cache's lock.
    static LOCKED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// The next spawn on this thread reports to the sender, then waits on the
    /// receiver.
    static SPAWN_GATE: std::cell::RefCell<
        Option<(std::sync::mpsc::Sender<()>, std::sync::mpsc::Receiver<()>)>,
    > = const { std::cell::RefCell::new(None) };
    /// Runs once on this thread right after the next pass under the cache's
    /// lock in `hold` or `attach` returns, whether or not it placed anything.
    static AFTER_PLACE: std::cell::RefCell<Option<Box<dyn FnOnce()>>> =
        const { std::cell::RefCell::new(None) };
}

/// Test-only: this thread's hook after a pass in `hold` or `attach`.
#[cfg(test)]
fn after_place() {
    if let Some(hook) = AFTER_PLACE.take() {
        hook();
    }
}

/// Test-only: a spawn is outside every pass under a cache's lock, and first
/// passes this thread's gate, if one is set.
#[cfg(test)]
fn spawning() {
    assert!(!LOCKED.get(), "a task spawned under the cache's lock");
    if let Some((arrived, release)) = SPAWN_GATE.take() {
        arrived.send(()).unwrap();
        release.recv().unwrap();
    }
}

/// A channel as the status report reads it: taken under the cache's lock,
/// read after it.
struct ChannelView {
    pv_name: String,
    link: Option<Arc<HoldLink>>,
    monitors: Vec<Arc<UpstreamEntry>>,
}

impl ChannelView {
    fn of(pv_name: &str, channel: &ChannelEntry) -> Self {
        Self {
            pv_name: pv_name.to_owned(),
            link: channel.upstream.as_ref().map(|hold| Arc::clone(&hold.link)),
            monitors: channel.monitors.values().cloned().collect(),
        }
    }

    /// Live downstream subscribers summed across this channel's monitor
    /// variants (decoded + raw fan-outs of each variant).
    fn subscriber_count(&self) -> usize {
        self.monitors.iter().map(|e| e.subscriber_count()).sum()
    }

    /// `true` while the held upstream channel is connected, or once any
    /// variant's upstream has delivered ≥1 event (its snapshot is populated)
    /// — pva2pva per-channel `haveData`.
    fn connected(&self) -> bool {
        self.link
            .as_ref()
            .is_some_and(|link| matches!(link.get(), Link::Up))
            || self
                .monitors
                .iter()
                .any(|e| e.fanout.state.read().setup.snapshot().is_some())
    }

    /// `true` while any variant still holds its `drop_poke` recency grace.
    fn drop_poke(&self) -> bool {
        self.monitors.iter().any(|e| *e.drop_poke.lock())
    }

    fn status(self) -> EntryStatus {
        EntryStatus {
            // Channel-level aggregates over the monitor variants — pva2pva
            // emits one row per channel with its `<n>` unique
            // subscriptions (`p2pApp/server.cpp:218,228`), not one row per
            // variant.
            connected: self.connected(),
            subscribers: self.subscriber_count(),
            subscriptions: self.monitors.len(),
            drop_poke: self.drop_poke(),
            pv_name: self.pv_name,
        }
    }
}

/// `pv_request`, or `None` when it selects every field and sets no option,
/// as no request does: the Rust default `{}`, pvxs's default `field()`
/// (`clientreq.cpp:297-301`) and an empty `record` all mean the default
/// monitor, so they key one variant and open one upstream monitor.
fn canonical_request(pv_request: Option<&PvRequest>) -> Option<&PvRequest> {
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
/// maps to the empty default-fanout key. A request the upstream monitor
/// could not send has no key.
fn pv_request_key(pv_request: Option<&PvRequest>) -> GwResult<Vec<u8>> {
    match pv_request {
        Some(req) => epics_pva_rs::client_native::ops_v2::encode_pv_request_value(
            req.to_send(),
            epics_pva_rs::proto::ByteOrder::Little,
        )
        .map_err(GwError::Upstream),
        None => Ok(Vec::new()),
    }
}

/// Decide the re-subscribe delay for [`run_upstream_monitor`]'s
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
/// `served` is how long the just-ended subscription served, from its first
/// accepted INIT, or `None` if none was accepted. One that served at least
/// `backoff` re-arms the `floor`: its serving already spaced its open from
/// the next as far as the backoff would. A shorter one keeps doubling it,
/// however much it delivered (a source FINISHes right after its first value
/// too), and the search and connect before its INIT count for nothing.
///
/// Returns `(delay, next_backoff)`: `delay` is slept now; `next_backoff` is
/// the running backoff for the following iteration, doubled toward `max`.
/// The delay is never zero — `floor` and `backoff` are both positive — so a
/// clean FINISH cannot busy-loop.
fn resubscribe_backoff(
    served: Option<Duration>,
    backoff: Duration,
    floor: Duration,
    max: Duration,
) -> (Duration, Duration) {
    let delay = if served.is_some_and(|served| served >= backoff) {
        floor
    } else {
        backoff
    };
    let next_backoff = std::cmp::min(delay * 2, max);
    (delay, next_backoff)
}

/// One upstream subscription of a [`Fanout`], as its monitor callbacks act
/// on it: a frame that does not decode pulses `restart`.
#[derive(Clone)]
struct UpstreamSubscription {
    fanout: Arc<Fanout>,
    sub: SubscriptionId,
    pv_name: String,
    restart: Arc<Notify>,
    /// When its first INIT was accepted.
    accepted: Arc<std::sync::OnceLock<Instant>>,
}

impl UpstreamSubscription {
    fn frame(
        &self,
        desc: &Arc<FieldDesc>,
        body: bytes::Bytes,
        order: epics_pva_rs::proto::ByteOrder,
    ) {
        match self.fanout.publish(self.sub, desc, body, order) {
            Published::Undecodable => self.restart.notify_one(),
            Published::Folded | Published::Stale => {}
        }
    }

    /// The upstream monitor's connection-state stream, not the handle's end,
    /// says the upstream went: the handle re-subscribes internally on a lost
    /// circuit and does not return.
    fn connection(&self, event: MonitorConnEvent) {
        let input = match event {
            MonitorConnEvent::Connected { circuit, .. } => SetupInput::Connected(circuit),
            MonitorConnEvent::Initialized { introspection } => {
                SetupInput::Initialized(introspection)
            }
            MonitorConnEvent::Disconnected => {
                tracing::debug!(
                    pv = %self.pv_name,
                    "pva-gateway: upstream monitor lost its connection — \
                     revoking the cached value"
                );
                SetupInput::Disconnected
            }
            MonitorConnEvent::Finished => {
                tracing::debug!(
                    pv = %self.pv_name,
                    "pva-gateway: upstream monitor finished — \
                     ending the downstream monitors on it"
                );
                SetupInput::Ended(UpstreamEnd::Lost(finished_before_starting()))
            }
            _ => return,
        };
        if let Some(Stepped::Answered { retyped }) = self.fanout.step(self.sub, input) {
            let _ = self.accepted.set(Instant::now());
            if retyped.is_some() {
                tracing::warn!(
                    pv = %self.pv_name,
                    "pva-gateway: upstream introspection changed — \
                     ending the downstream monitors answered under the earlier type"
                );
            }
        }
    }

    /// TRUE wire-bytes forwarding via `pvmonitor_raw_frames_handle`: the
    /// upstream monitor task never decodes the value. The body bytes flow
    /// straight from upstream socket → downstream monitor queues → downstream
    /// socket, and are
    /// decoded only into the cached snapshot.
    ///
    /// The upstream monitor opens with the downstream's forwarded pvRequest
    /// when one was captured (so the upstream server applies the same field
    /// projection / `record._options._filter` chain the client asked for),
    /// else the default all-fields request. pva2pva
    /// `p2pApp/channel.cpp:157-224` forwards the serialized downstream
    /// pvRequest rather than a gateway default.
    async fn open(
        self,
        client: Arc<PvaClient>,
        pv_request: Option<PvRequest>,
    ) -> epics_pva_rs::PvaResult<SubscriptionHandle> {
        let pv_name = self.pv_name.clone();
        let connection = self.clone();
        let on_frame = move |desc: &Arc<FieldDesc>, body, order| self.frame(desc, body, order);
        let on_conn = move |event| connection.connection(event);
        match pv_request {
            Some(req) => {
                let req = req.to_send().clone();
                client
                    .pvmonitor_raw_frames_handle_with_request(&pv_name, req, on_frame, on_conn)
                    .await
            }
            None => {
                client
                    .pvmonitor_raw_frames_handle(&pv_name, on_frame, on_conn)
                    .await
            }
        }
    }
}

/// p4p's error for the downstream monitors waiting on a shared upstream
/// monitor that finished before its INIT was accepted (`pvxs_gw.cpp:639`).
fn finished_before_starting() -> OpError {
    OpError::failed("Shared monitor finished before starting")
}

/// pvxs's status for a monitor setup no source answered (`servermon.cpp:393-395`).
fn unanswered_setup(why: &OpError) -> bool {
    why.status.as_ref().and_then(|status| status.message()) == Some("Monitor Create implied error")
}

/// The delays between the end of one upstream subscription and the next
/// ([`resubscribe_backoff`]), unless a lookup waits ([`Fanout::start_waiting`]).
/// `floor` bounds how often an entry nobody waits on subscribes.
#[derive(Clone, Copy)]
struct Backoff {
    floor: Duration,
    max: Duration,
}

const RESUBSCRIBE: Backoff = Backoff {
    floor: Duration::from_millis(250),
    max: Duration::from_secs(30),
};

/// The upstream monitor task of `fanout`: it opens each upstream
/// subscription through `start` and re-subscribes once one ends, unless its
/// end refused the fan-out ([`Fanout::step`]), after `delays`
/// ([`Fanout::resubscribe`]).
async fn run_upstream_monitor<S, F>(
    fanout: Arc<Fanout>,
    pv_name: String,
    delays: Backoff,
    mut start: S,
) where
    S: FnMut(UpstreamSubscription) -> F,
    F: std::future::Future<Output = epics_pva_rs::PvaResult<SubscriptionHandle>>,
{
    let mut backoff = delays.floor;
    loop {
        let sub = fanout.open_subscription();
        let restart = Arc::new(Notify::new());
        let accepted = Arc::new(std::sync::OnceLock::new());
        let subscription = UpstreamSubscription {
            fanout: fanout.clone(),
            sub,
            pv_name: pv_name.clone(),
            restart: restart.clone(),
            accepted: accepted.clone(),
        };
        // `start` returns immediately with a handle whose internal task
        // drives the monitor loop; we wait for that task to terminate
        // (clean disconnect, channel close, or fatal error).
        // The handle's `pauser()` is deliberately unused: the
        // gateway never throttles a shared upstream (see the
        // invariant above the `UpstreamEntry` fields).
        match start(subscription).await {
            Err(e) => {
                tracing::warn!(
                    pv = %pv_name,
                    error = %e,
                    "pva-gateway: raw upstream monitor failed to start"
                );
                fanout.step(sub, SetupInput::Ended(UpstreamEnd::of(e)));
            }
            Ok(handle) => {
                // Why the subscription ENDED — never why it disconnected.
                // `MonitorTermination` carries no connection state by
                // construction; the disconnect already reached
                // `UpstreamSubscription::connection`, whether or not the loop
                // ended. `None` is a restart for an undecodable frame:
                // dropping the handle tears the subscription down.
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
                match raw_result {
                    Some(termination) => {
                        if let MonitorTermination::Failed(e) = &termination {
                            tracing::warn!(
                                pv = %pv_name,
                                error = %e,
                                "pva-gateway: raw upstream monitor failed"
                            );
                        }
                        fanout.step(sub, SetupInput::Ended(UpstreamEnd::ended(termination)));
                    }
                    // The frame that did not decode ended `sub`
                    // (`Fanout::publish`).
                    None => tracing::warn!(
                        pv = %pv_name,
                        backoff_ms = backoff.as_millis() as u64,
                        "pva-gateway: upstream monitor frame did not decode, \
                         restarting the upstream monitor"
                    ),
                }
            }
        }
        let served = accepted.get().map(Instant::elapsed);
        // Unconditional re-subscribe delay. The loop top re-issues
        // the upstream monitor; sleeping on EVERY iteration — clean
        // FINISH (Ok) and disconnect/error (Err) alike — is what
        // stops a clean MONITOR FINISH from tight-looping
        // INIT→FINISH→resubscribe with zero delay. The channel stays
        // Active after a FINISH (only the IOID is unregistered), so
        // without this a complete-then-finish PV spins at the CPU's
        // mercy. pva2pva treats unlisten as terminal
        // (moncache.cpp:214-236); we reconnect transparently but
        // never with zero delay of our own, matching the ca_gateway
        // and pvalink sibling loops that always sleep before
        // re-opening.
        let (delay, next_backoff) = resubscribe_backoff(served, backoff, delays.floor, delays.max);
        if !fanout.resubscribe(Instant::now(), delay).await {
            return;
        }
        backoff = next_backoff;
    }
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
    entries: parking_lot::Mutex<Entries>,
    /// Cleanup-tick handle. Aborted on `ChannelCache` drop.
    cleanup_task: parking_lot::Mutex<Option<epics_base_rs::runtime::task::TaskHandle<()>>>,
    /// Hard cap on the number of cached *channels* (`entries.len()`) —
    /// defends against probe-storm DoS where a client searches N random
    /// names and forces N upstream channels. A new channel past this limit
    /// returns `GwError::CacheFull`; another pvRequest *variant* of an
    /// already-cached channel is never refused, but the same number of
    /// variants may sit idle ([`Entries::idle`]), so a client cycling through
    /// pvRequests leaves no more upstream monitors than that behind. pva2pva
    /// needs no such bound: it drops a variant with its last user
    /// (`chancache.h:73`, `:124`).
    max_entries: usize,
    /// This cache, for a downstream monitor's queue to report its end to
    /// ([`Reading`]).
    this: Weak<ChannelCache>,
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
    /// Moved by [`Self::rights_changed`], which every live fan-out marks in
    /// its downstream monitors' queues.
    rights: Arc<Rights>,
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
        let cache = Arc::new_cyclic(|this| Self {
            reactor,
            client,
            entries: parking_lot::Mutex::default(),
            cleanup_task: parking_lot::Mutex::new(None),
            max_entries,
            this: this.clone(),
            cleaner_runs: AtomicU64::new(0),
            cleaner_removed: AtomicU64::new(0),
            downstream: Arc::default(),
            rights: Arc::default(),
        });
        let weak = Arc::downgrade(&cache);
        let task = spawn_unlocked(&cache.reactor, async move {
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
        let entries = self.entries.lock();
        // Existence probe by PV name: return any cached monitor variant for
        // the channel — callers here need only the entry, not a specific
        // request variant.
        let existing = entries
            .channels
            .get(pv_name)?
            .monitors
            .values()
            .next()?
            .clone();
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
    /// `pv_request` (`None` = the default-fanout key), once its upstream
    /// monitor's INIT is accepted (`Self::attach`).
    pub async fn lookup_with_request(
        &self,
        pv_name: &str,
        pv_request: Option<&PvRequest>,
        connect_timeout: Duration,
    ) -> GwResult<Arc<UpstreamEntry>> {
        let wait = Wait::Within(connect_timeout);
        self.attach(pv_name, pv_request, wait, |entry, _, _| entry.clone())
            .await
    }

    /// A downstream monitor on `pv_name` under `pv_request`: its seed, and
    /// its own queue of `queue_size`, carrying `item` of each later upstream
    /// update. The queue is sized as pvxs sizes a monitor's by its queueSize
    /// (`servermon.cpp:533-543`): the fan-out never waits on the downstream,
    /// so an overload squashes into that queue's tail and nowhere behind it.
    pub async fn subscribe<T: SquashTail + Send + 'static>(
        &self,
        pv_name: &str,
        pv_request: Option<&PvRequest>,
        connect_timeout: Duration,
        queue_size: usize,
        item: fn(MonitorUpdate) -> Option<T>,
    ) -> GwResult<Subscribed<T>> {
        let wait = Wait::Within(connect_timeout);
        self.subscribe_holding(pv_name, pv_request, wait, queue_size, item, ())
            .await
    }

    /// [`Self::subscribe`] whose queue owns `held` until its monitor drops it.
    pub(crate) async fn subscribe_holding<T: SquashTail + Send + 'static>(
        &self,
        pv_name: &str,
        pv_request: Option<&PvRequest>,
        wait: Wait,
        queue_size: usize,
        item: fn(MonitorUpdate) -> Option<T>,
        held: impl Send + Sync + 'static,
    ) -> GwResult<Subscribed<T>> {
        let (read, subscribed) = self
            .attach(pv_name, pv_request, wait, |entry, subscribers, state| {
                let subscribed = entry.register(subscribers, state, queue_size, item);
                (Arc::downgrade(entry), subscribed)
            })
            .await?;
        Ok(self.reading(read, subscribed, held))
    }

    /// Raw-frame counterpart of [`Self::subscribe`].
    pub async fn subscribe_raw(
        &self,
        pv_name: &str,
        pv_request: Option<&PvRequest>,
        connect_timeout: Duration,
        queue_size: usize,
    ) -> GwResult<Subscribed<RawMonitorEvent>> {
        let wait = Wait::Within(connect_timeout);
        self.subscribe_raw_holding(pv_name, pv_request, wait, queue_size, ())
            .await
    }

    /// [`Self::subscribe_raw`] whose queue owns `held` until its monitor drops
    /// it.
    pub(crate) async fn subscribe_raw_holding(
        &self,
        pv_name: &str,
        pv_request: Option<&PvRequest>,
        wait: Wait,
        queue_size: usize,
        held: impl Send + Sync + 'static,
    ) -> GwResult<Subscribed<RawMonitorEvent>> {
        let (read, subscribed) = self
            .attach(pv_name, pv_request, wait, |entry, subscribers, state| {
                let subscribed = entry.register_raw(subscribers, state, queue_size);
                (Arc::downgrade(entry), subscribed)
            })
            .await?;
        Ok(self.reading(read, subscribed, held))
    }

    /// `subscribed`, telling this cache when its monitor drops its queue.
    fn reading<T>(
        &self,
        entry: Weak<UpstreamEntry>,
        subscribed: Subscribed<T>,
        held: impl Send + Sync + 'static,
    ) -> Subscribed<T> {
        let reading = Reading {
            cache: self.this.clone(),
            entry,
        };
        Subscribed {
            seed: subscribed.seed,
            updates: subscribed.updates.holding((held, reading)),
        }
    }

    /// A user left `entry` ([`Entries::release`]).
    fn release(&self, entry: &Arc<UpstreamEntry>) {
        self.locked(|entries, deferred| entries.release(entry, self.max_entries, deferred));
    }

    /// Look up or create the entry for `pv_name` under the downstream
    /// `pv_request` (`None` = the default-fanout key) and register a
    /// downstream monitor on it through `register`. Each distinct
    /// `(pv_name, serialized pv_request)` shares exactly one upstream
    /// monitor, opened with that request — pva2pva keys its monitor
    /// cache the same way (`p2pApp/moncache.cpp:34-43`,
    /// `p2pApp/channel.cpp:157-224`).
    ///
    /// The registration is the downstream monitor's INIT reply: it returns
    /// once the upstream monitor's INIT is accepted, seeded from the
    /// snapshot if one is cached, and errs with the upstream's refusal, as
    /// p4p answers each setup on its upstream monitor's `onInit` or early
    /// error (`pvxs_gw.cpp:697-756`). It waits for the answer as `wait` says,
    /// through every subscription a [`Setup::Retrying`] fan-out opens
    /// meanwhile, and errs with the last refusal if its limit runs out first.
    ///
    /// Concurrency: lookups racing for a new key may each build a variant
    /// outside the lock, but only the one a pass places starts its upstream
    /// monitor task ([`Unplaced`]). The wait for the upstream INIT's answer
    /// happens AFTER the lock is released so the lock is never held
    /// across the network round-trip.
    ///
    /// **Not-connected handling**: the last lookup to leave an entry
    /// unanswered (refused, timed out or cancelled) removes it when no
    /// monitor holds it and the cache still holds it, not an entry that
    /// replaced it. This prevents a search storm vector where a typo'd PV
    /// name would otherwise pin an upstream-monitor task on every call until
    /// the next 30 s cleanup tick (review §3f). A subsequent lookup for the
    /// same key re-probes upstream — there is no negative-admission TTL that
    /// would keep a now-available PV "not found" (pva2pva parity, see the
    /// module-level note).
    ///
    /// **Cancel safety**: the removal runs from a drop guard, so an awaiting
    /// future being cancelled (`tokio::select!` losing, deadline-exceeded
    /// wrapper, etc.) does not leave the cache pinned.
    async fn attach<T>(
        &self,
        pv_name: &str,
        pv_request: Option<&PvRequest>,
        wait: Wait,
        register: impl FnOnce(&Arc<UpstreamEntry>, &mut Subscribers, &EntryState) -> T,
    ) -> GwResult<T> {
        let pv_request = canonical_request(pv_request);
        let req_key = pv_request_key(pv_request)?;
        // A new variant is built outside the lock and its monitor task
        // spawned once a pass places it; one that lost the race to place it
        // is dropped unstarted after unlock ([`Unplaced`]).
        let mut fresh = None;
        let waiting = loop {
            let placed = self.locked(|entries, deferred| {
                // Existing variant for this (channel, request)? `.cloned()`
                // ends the immutable borrow so the else-branch can mutate
                // `entries`.
                let existing = entries
                    .channels
                    .get(pv_name)
                    .and_then(|ch| ch.monitors.get(&req_key))
                    .filter(|entry| !entry.fanout.refused())
                    .cloned();
                // Only a brand-new channel may be refused by the admission cap;
                // another pvRequest variant of a cached channel counts against
                // it once idle ([`Entries::release`]).
                let new_channel = !entries.channels.contains_key(pv_name);
                let entry = if let Some(existing) = existing {
                    deferred.spares.extend(fresh.take());
                    existing.poke();
                    existing
                } else {
                    let Some(fresh) = fresh.take() else {
                        return (new_channel && !self.has_room(entries))
                            .then_some(Err(GwError::CacheFull(self.max_entries)));
                    };
                    if new_channel && !self.make_room(entries, deferred) {
                        deferred.spares.push(fresh);
                        return Some(Err(GwError::CacheFull(self.max_entries)));
                    }
                    let entry = Arc::clone(&fresh.entry);
                    entry.poke();
                    entries.place(&entry, deferred);
                    deferred.starts.push(fresh);
                    entry
                };
                Some(Ok(Waiting::enter(self, entry, wait, entries, deferred)))
            });
            #[cfg(test)]
            after_place();
            match placed {
                Some(waiting) => break waiting,
                None => fresh = Some(self.upstream_monitor(pv_name, pv_request.cloned(), &req_key)),
            }
        };
        let mut waiting = waiting.inspect_err(|refused| {
            tracing::warn!(
                pv = %pv_name,
                error = %refused,
                "pva-gateway: refusing new channel"
            );
        })?;
        let entry = waiting.entry.clone();

        // This lookup's place among the ones waiting on `entry`, counted in
        // under the entries lock. The last to leave unanswered (refused, timed
        // out or cancelled) removes an entry no monitor holds, if the cache
        // still holds it.
        struct Waiting<'a> {
            cache: &'a ChannelCache,
            entry: Arc<UpstreamEntry>,
            waiter: Waiter,
            deadline: Option<Instant>,
            answered: bool,
        }
        impl<'a> Waiting<'a> {
            fn enter(
                cache: &'a ChannelCache,
                entry: Arc<UpstreamEntry>,
                wait: Wait,
                entries: &mut Entries,
                deferred: &mut Deferred,
            ) -> Self {
                let since = Instant::now();
                let waiter = entry.fanout.start_waiting(wait.owed(since));
                entries.idle.withdraw(&Variant(Arc::clone(&entry)));
                deferred.wakes.push(Arc::clone(&entry.fanout));
                Self {
                    cache,
                    entry,
                    waiter,
                    deadline: wait.deadline(since),
                    answered: false,
                }
            }
        }
        impl Drop for Waiting<'_> {
            fn drop(&mut self) {
                if self.answered {
                    if self.entry.fanout.stop_waiting(self.waiter).1 {
                        self.entry.fanout.wake();
                    }
                    if !self.entry.in_use() {
                        self.cache.release(&self.entry);
                    }
                    return;
                }
                self.cache.locked(|entries, deferred| {
                    let (still, owed) = self.entry.fanout.stop_waiting(self.waiter);
                    if owed {
                        deferred.wakes.push(Arc::clone(&self.entry.fanout));
                    }
                    if still == 0 && self.entry.subscriber_count() == 0 {
                        entries.remove_variant(&self.entry, deferred);
                    }
                });
            }
        }

        let registered = entry
            .fanout
            .attach(|subscribers, state| register(&entry, subscribers, state))
            .map_err(GwError::UpstreamSetup)?;
        if let Some(since) = registered.waiting {
            let deadline = waiting.deadline;
            loop {
                let answered = entry.fanout.answered.notified();
                tokio::pin!(answered);
                answered.as_mut().enable();
                match entry.fanout.answer(since) {
                    Some(Ok(())) => break,
                    Some(Err(error)) => return Err(GwError::UpstreamSetup(error)),
                    None => {}
                }
                let Some(deadline) = deadline else {
                    answered.await;
                    continue;
                };
                let left = deadline.saturating_duration_since(Instant::now());
                if epics_base_rs::runtime::task::timeout(left, answered)
                    .await
                    .is_err()
                {
                    return Err(match entry.fanout.refusal() {
                        Some(error) => GwError::UpstreamSetup(error),
                        None => GwError::UpstreamTimeout(entry.pv_name.clone()),
                    });
                }
            }
        }
        waiting.answered = true;
        Ok(registered.registration)
    }

    /// Free a slot for a new channel if the cache is full; `false` when none
    /// can be freed. The channel whose hold has waited longest without ever
    /// connecting yields, if no monitor or downstream channel is open on it,
    /// so names nobody serves cannot lock out one that is served. Idle
    /// channels are the cleaner's to evict ([`Self::cleanup_tick`]), so a
    /// full cache does no work per new channel beyond the offers it looks at
    /// once each ([`Entries::opening`]). What it evicts goes into `deferred`.
    fn make_room(&self, entries: &mut Entries, deferred: &mut Deferred) -> bool {
        entries.channels.len() < self.max_entries
            || entries.evict_opening(&self.downstream, deferred)
    }

    fn client_closed(&self) -> bool {
        std::pin::pin!(self.client.closed())
            .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()))
            .is_ready()
    }

    /// Whether [`Self::make_room`] would free a slot, evicting nothing: a pass
    /// that has no new channel to place yet leaves the eviction to the pass
    /// that places one, by when the cache may have room of its own.
    fn has_room(&self, entries: &mut Entries) -> bool {
        entries.channels.len() < self.max_entries || entries.evictable(&self.downstream)
    }

    /// Hold `pv_name`'s upstream channel open — opening it on first ask — and
    /// return its connection state. A new hold is
    /// opened outside the lock, its open started, and only then placed
    /// ([`Self::place_hold`]), as p4p builds a new upstream outside its lock
    /// and only emplaces it under it (`pvxs_gw.cpp:855-870`): every hold an
    /// asker finds in the cache is already opening. A closed client opens
    /// none.
    fn hold(&self, pv_name: &str) -> GwResult<Arc<HoldLink>> {
        self.claim_hold(pv_name, |_| {})
    }

    /// [`Self::hold`] for an admission that waits on it, marked under the
    /// lock that finds or places it, so no full cache evicts it before the
    /// admission leaves.
    fn admit_hold<'a>(&'a self, pv_name: &'a str) -> GwResult<Admitting<'a>> {
        self.claim_hold(pv_name, HoldLink::admit)
            .map(|link| Admitting {
                cache: self,
                pv_name,
                link,
            })
    }

    /// [`Self::hold`], `claim` applied to the hold under the lock that finds
    /// or places it.
    fn claim_hold(&self, pv_name: &str, claim: fn(&HoldLink)) -> GwResult<Arc<HoldLink>> {
        if self.client_closed() {
            return Err(GwError::Upstream(epics_pva_rs::PvaError::Protocol(
                "context closed".into(),
            )));
        }
        let mut fresh = None;
        loop {
            let placed = self.locked(|entries, deferred| {
                let placed = self.place_hold(entries, pv_name, &mut fresh, deferred);
                if let Some(Ok(link)) = &placed {
                    claim(link);
                }
                placed
            });
            #[cfg(test)]
            after_place();
            match placed {
                Some(held) => return held,
                None => {
                    fresh = Some(UpstreamHold::open(
                        &self.reactor,
                        &self.client,
                        pv_name,
                        &self.downstream,
                    ));
                }
            }
        }
    }

    /// `pv_name`'s driven hold, else `fresh` placed as its hold, poked under
    /// the lock so no sweep evicts it before the asker uses it; `None` when
    /// there is neither, for the caller to open one outside the lock. Only a
    /// brand-new channel may be refused by the admission cap, when
    /// [`Self::make_room`] frees no slot. What it takes out of the cache — an
    /// evicted channel, the hold it replaces — and a `fresh` it does not
    /// place go into `deferred`.
    fn place_hold(
        &self,
        entries: &mut Entries,
        pv_name: &str,
        fresh: &mut Option<UpstreamHold>,
        deferred: &mut Deferred,
    ) -> Option<GwResult<Arc<HoldLink>>> {
        if let Some(hold) = entries
            .channels
            .get(pv_name)
            .and_then(|channel| channel.upstream.as_ref())
            .filter(|hold| hold.is_driven())
        {
            hold.link.poke();
            deferred.holds.extend(fresh.take());
            return Some(Ok(Arc::clone(&hold.link)));
        }
        let new_channel = !entries.channels.contains_key(pv_name);
        let Some(fresh) = fresh.take() else {
            return (new_channel && !self.has_room(entries))
                .then_some(Err(GwError::CacheFull(self.max_entries)));
        };
        if new_channel && !self.make_room(entries, deferred) {
            deferred.holds.push(fresh);
            return Some(Err(GwError::CacheFull(self.max_entries)));
        }
        let link = Arc::clone(&fresh.link);
        link.poke();
        self.downstream.register(pv_name, &link);
        deferred.holds.extend(
            entries
                .channels
                .entry(pv_name.to_string())
                .or_insert_with(ChannelEntry::new)
                .upstream
                .replace(fresh),
        );
        entries.opening.withdraw(pv_name);
        entries.offer(pv_name);
        Some(Ok(link))
    }

    /// Hold `upstream`'s channel, opening it on first ask, as p4p's
    /// `GWSource::test` creates or unmarks its upstream under its source's
    /// lock and answers its connection state (`pvxs_gw.cpp:849-881`); `None`
    /// when the cache takes no hold.
    pub(super) fn search(&self, upstream: &str) -> Option<Arc<HoldLink>> {
        self.hold(upstream)
            .inspect_err(|refused| {
                tracing::debug!(
                    pv = %upstream,
                    error = %refused,
                    "pva-gateway: not holding a searched name"
                );
            })
            .ok()
    }

    #[cfg(test)]
    fn searched(&self, upstream: &str) -> bool {
        self.search(upstream).is_some_and(|link| link.is_up())
    }

    /// Whether `upstream`'s channel is held and connected now, holding and
    /// poking nothing.
    pub(crate) fn connected(&self, upstream: &str) -> bool {
        self.downstream.connected(upstream)
    }

    /// The server `upstream`'s channel is connected to now, if it is held.
    pub(crate) fn server_of(&self, upstream: &str) -> Option<std::net::SocketAddr> {
        if !self.connected(upstream) {
            return None;
        }
        // A connected channel tells it at the first poll; one just lost would
        // be waited for.
        let asked = std::pin::pin!(self.client.pvconnect(upstream));
        let mut once = std::task::Context::from_waker(std::task::Waker::noop());
        match asked.poll(&mut once) {
            std::task::Poll::Ready(told) => told.ok(),
            std::task::Poll::Pending => None,
        }
    }

    /// Admit a channel by upstream CONNECTION only (no monitor): hold it,
    /// opening it on first ask, and wait for it to connect, until
    /// `connect_timeout` after the upstream was last seen down. Every
    /// admission during one outage shares that one window, so a source asked
    /// again for a name its upstream lacks answers at once instead of waiting
    /// it out per ask. The held channel counts in `cacheSize`, is charged
    /// against the admission cap, is surfaced in the operator status report
    /// and is reachable by `:drop`/`:flush`, after which an admission waiting
    /// on it holds the name anew, for what is left of its window: a hold's end
    /// says nothing of its upstream.
    pub async fn admit_connection(&self, pv_name: &str, connect_timeout: Duration) -> GwResult<()> {
        let closed = || {
            Err(GwError::Other(format!(
                "upstream channel {pv_name:?} closed before it connected"
            )))
        };
        let mut deadline = None;
        loop {
            let admitting = self.admit_hold(pv_name).inspect_err(|refused| {
                tracing::warn!(
                    pv = %pv_name,
                    error = %refused,
                    "pva-gateway: refusing connection admission"
                );
            })?;
            let link = &admitting.link;
            let down_since = match link.get() {
                Link::Up => return Ok(()),
                Link::Opening(since) | Link::Down(since) => since,
                Link::Failed => return closed(),
                Link::Ended => continue,
            };
            let window = deadline
                .get_or_insert_with(|| {
                    epics_base_rs::runtime::time::deadline_after(down_since, connect_timeout)
                })
                .saturating_duration_since(Instant::now());
            // A closed client stops its channels resolving but not the hold,
            // which keeps `link` until it is dropped.
            let settled = async {
                tokio::select! {
                    link = link.wait_for(|l| matches!(l, Link::Up | Link::Failed | Link::Ended)) => {
                        Some(link)
                    }
                    () = self.client.closed() => None,
                }
            };
            match epics_base_rs::runtime::task::timeout(window, settled).await {
                Ok(Some(Link::Up)) => return Ok(()),
                Ok(Some(Link::Ended)) => {}
                Ok(_) => return closed(),
                Err(_) => return Err(GwError::UpstreamTimeout(pv_name.to_string())),
            }
        }
    }

    /// A new entry and its upstream monitor task, which starts once the
    /// entry is placed ([`Unplaced`]). The task feeds the entry's fan-out and
    /// opens the next subscription after each ends ([`run_upstream_monitor`])
    /// until the upstream refuses one, and lives no longer than the entry,
    /// whose drop aborts it (`AbortOnDrop`) when the cleanup tick evicts it.
    /// Lost unrun, it refuses the fan-out ([`Unrun`]).
    fn upstream_monitor(
        &self,
        pv_name: &str,
        pv_request: Option<PvRequest>,
        req_key: &[u8],
    ) -> Unplaced {
        let fanout = self.rights.fanout();
        let client = self.client.clone();
        // The downstream-forwarded pvRequest (if any) is re-cloned per
        // reconnect because each `pvmonitor_raw_frames_handle_with_request`
        // call consumes it; the client re-encodes it per upstream
        // connection.
        let start = move |subscription: UpstreamSubscription| {
            subscription.open(client.clone(), pv_request.clone())
        };
        let unrun = Unrun(Some(fanout.clone()));
        let (fed, name) = (fanout.clone(), pv_name.to_string());
        Unplaced {
            entry: Arc::new(UpstreamEntry {
                pv_name: pv_name.to_string(),
                req_key: req_key.to_vec(),
                fanout,
                monitor_task: OnceLock::new(),
                drop_poke: parking_lot::Mutex::new(true),
            }),
            task: Box::pin(async move {
                unrun.ran();
                // Made here: a captured future would be held a second time.
                run_upstream_monitor(fed, name, RESUBSCRIBE, start).await;
            }),
        }
    }

    /// `pass` under the cache's lock, then what it deferred, once the lock is
    /// released ([`Deferred`]). Every edit of the cache goes through here.
    fn locked<T>(&self, pass: impl FnOnce(&mut Entries, &mut Deferred) -> T) -> T {
        let mut deferred = Deferred::default();
        let passed = {
            let mut entries = self.entries.lock();
            #[cfg(test)]
            LOCKED.set(true);
            let passed = pass(&mut entries, &mut deferred);
            #[cfg(test)]
            LOCKED.set(false);
            passed
        };
        deferred.run(&self.reactor);
        passed
    }

    /// Remove every entry that hasn't been touched since the previous
    /// cleanup tick AND has zero downstream subscribers and no downstream
    /// channel open on its upstream. Mirrors p2pApp `cacheClean::expire`.
    async fn cleanup_tick(&self) {
        self.locked(|entries, deferred| self.sweep(entries, deferred));
    }

    /// The cleaner's pass under the cache's lock. What it evicts goes into
    /// `deferred`, as p4p's sweep disposes of its trash after unlock
    /// (`pvxs_gw.cpp:905-936`).
    fn sweep(&self, entries: &mut Entries, evicted: &mut Deferred) {
        let before = entries.channels.len();
        let Entries {
            channels,
            idle,
            opening,
        } = &mut *entries;
        channels.retain(|name, channel| {
            let had_monitors = !channel.monitors.is_empty();
            // Evict idle monitor variants within the channel, then drop the
            // channel itself once it holds no variant. cacheSize / the
            // cleaner counter are channel-level, so an evicted variant of a
            // still-busy channel does not count as a removed channel.
            evicted.monitors.extend(
                channel
                    .monitors
                    .extract_if(|_, entry| {
                        let retained = entry.is_retained();
                        if retained {
                            // Consume one tick of `drop_poke` grace (pva2pva
                            // resets `dropPoke` on keep, `chancache.cpp:126`),
                            // so a poked-but-idle variant is evicted on the
                            // next tick once it has no subscribers. Harmless
                            // on a subscriber-retained variant whose poke may
                            // already be false.
                            *entry.drop_poke.lock() = false;
                        }
                        !retained
                    })
                    .map(|(_, entry)| {
                        idle.withdraw(&Variant(Arc::clone(&entry)));
                        entry
                    }),
            );
            // Age out the held upstream channel the same one-tick way: a
            // poked hold consumes its grace, an idle one is dropped and
            // releases the upstream channel. A channel with live monitors is
            // retained regardless; a connection-only channel survives
            // exactly one idle tick, unless the downstream side needs it, as
            // p4p's sweep skips an upstream a downstream channel holds
            // (pvxs_gw.cpp:919).
            evicted.holds.extend(channel.upstream.take_if(|hold| {
                !self.downstream.needs(name, &hold.link) && !hold.link.take_poke()
            }));
            if channel.opening_alone().is_none() {
                opening.withdraw(name);
            } else if had_monitors {
                opening.offer(name.clone());
            }
            !channel.monitors.is_empty() || channel.upstream.is_some()
        });
        // pva2pva bumps `cleanerRuns` every sweep and `cleanerDust` by the
        // number of evicted CHANNELS (`chancache.cpp:112-124`,
        // `p2pApp/server.cpp:182-198`); both surface in the operator
        // status report.
        // Relaxed is sufficient — these are monotonic diagnostic counters
        // with no ordering dependency.
        self.cleaner_runs.fetch_add(1, Ordering::Relaxed);
        self.cleaner_removed
            .fetch_add((before - entries.channels.len()) as u64, Ordering::Relaxed);
    }

    /// Snapshot of cached PV names — used by `ChannelSource::list_pvs`.
    /// The top-level cache is keyed by channel name (one entry per PV
    /// regardless of how many pvRequest variants it holds), so the keys are
    /// already unique; just sort for a stable listing.
    pub async fn names(&self) -> Vec<String> {
        let mut names: Vec<String> = self.entries.lock().channels.keys().cloned().collect();
        names.sort_unstable();
        names
    }

    /// Diagnostic: total cached channels (one per PV name, irrespective of
    /// how many pvRequest variants each holds) — pva2pva `entries.size()`.
    pub async fn entry_count(&self) -> usize {
        self.entries.lock().channels.len()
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
        let (total, channels) = {
            let entries = self.entries.lock();
            let channels: Vec<ChannelView> = entries
                .channels
                .iter()
                .take(limit)
                .map(|(pv_name, channel)| ChannelView::of(pv_name, channel))
                .collect();
            (entries.channels.len(), channels)
        };
        let entries: Vec<EntryStatus> = channels.into_iter().map(ChannelView::status).collect();
        CacheStatus {
            total,
            truncated: total.saturating_sub(entries.len()),
            entries,
            cleaner_runs: self.cleaner_runs(),
            cleaner_removed: self.cleaner_removed(),
            max_entries: self.max_entries,
        }
    }

    /// The access rights of a source this cache serves changed: every
    /// fan-out marks the change in its downstream monitors' queues now, so
    /// each monitor re-checks read access whether or not its upstream posts
    /// again.
    pub(crate) fn rights_changed(&self) {
        self.rights.changed();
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
        if let Some(upstream) = self.downstream.detach(channel) {
            self.locked(|entries, _| entries.offer(&upstream));
        }
    }

    /// B6: operator-driven cache flush. Drops every cached channel (and
    /// with it every nested `UpstreamEntry`), then returns the number of
    /// channels removed.
    ///
    /// Every downstream channel open on a removed entry closes, once its puts
    /// and RPCs are answered, and its client's next search opens a fresh
    /// upstream monitor.
    /// pva2pva drops the `ChannelCacheEntry` and `channel->destroy()` fans
    /// `DESTROYED` to every `GWChannel` (chancache.cpp:76-99), so no
    /// downstream channel outlives its entry to bind to the one the next
    /// search creates.
    pub async fn flush(&self) -> usize {
        self.locked(|entries, deferred| {
            let Entries { channels, .. } = std::mem::take(entries);
            deferred.channels.extend(channels.into_values());
            deferred.channels.len()
        })
    }

    /// B6: drop the cached channel for an exact PV name, taking all its
    /// pvRequest monitor variants with it (an operator-driven drop targets
    /// the channel, so every variant under it goes). Returns `true` if the
    /// channel was present and removed.
    ///
    /// The downstream channels open on it close, as in [`Self::flush`].
    pub async fn drop_entry(&self, pv_name: &str) -> bool {
        self.locked(|entries, deferred| entries.remove_channel(pv_name, deferred))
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
        let entry = self.insert_parked(pv_name, req_key);
        // The parked variant's INIT is accepted, so a lookup resolves it at
        // once without a live upstream IOC.
        let nt_double = Arc::new(FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![(
                "value".into(),
                FieldDesc::Scalar(epics_pva_rs::pvdata::ScalarType::Double),
            )]
            .into(),
        });
        entry.fanout.step(
            entry.fanout.live_subscription(),
            SetupInput::Initialized(nt_double),
        );
    }

    /// Test-only: insert a synthetic, parked default-fanout entry for
    /// `pv_name` whose INIT is never answered, so a lookup waits on it.
    #[cfg(test)]
    pub(crate) async fn insert_unanswered_test_entry(&self, pv_name: &str) {
        self.insert_parked(pv_name, Vec::new());
    }

    /// Test-only: the lookups waiting on `pv_name`'s default-fanout INIT.
    #[cfg(test)]
    pub(crate) async fn init_waiters(&self, pv_name: &str) -> usize {
        self.entries
            .lock()
            .channels
            .get(pv_name)
            .and_then(|channel| channel.monitors.get(&Vec::<u8>::new()))
            .map_or(0, |entry| entry.fanout.waiting())
    }

    #[cfg(test)]
    fn insert_parked(&self, pv_name: &str, req_key: Vec<u8>) -> Arc<UpstreamEntry> {
        let task = self.reactor.spawn(std::future::pending::<()>());
        let entry = Arc::new(UpstreamEntry {
            pv_name: pv_name.to_string(),
            req_key: req_key.clone(),
            fanout: self.rights.fanout(),
            monitor_task: OnceLock::from(AbortOnDrop(task.abort_handle())),
            drop_poke: parking_lot::Mutex::new(false),
        });
        self.entries
            .lock()
            .channels
            .entry(pv_name.to_string())
            .or_insert_with(ChannelEntry::new)
            .monitors
            .insert(req_key, entry.clone());
        entry
    }

    /// Test-only: insert a synthetic connected hold (no monitor variant) for
    /// `pv_name`, as `admit_connection` leaves after a successful connect —
    /// lets accounting tests exercise cacheSize / cleanup grace / drop
    /// without a live upstream IOC.
    #[cfg(test)]
    pub(crate) async fn insert_test_connection(&self, pv_name: &str) {
        let hold = UpstreamHold::standing(HoldLink::new(Link::Up), pv_name, &self.downstream);
        self.entries
            .lock()
            .channels
            .entry(pv_name.to_string())
            .or_insert_with(ChannelEntry::new)
            .upstream = Some(hold);
    }

    /// Test-only: `hold` as `pv_name`'s, offered to a full cache as the hold
    /// a search opens is.
    #[cfg(test)]
    fn insert_test_hold(&self, pv_name: &str, hold: UpstreamHold) {
        let mut entries = self.entries.lock();
        entries
            .channels
            .entry(pv_name.to_string())
            .or_insert_with(ChannelEntry::new)
            .upstream = Some(hold);
        entries.offer(pv_name);
    }

    /// Test-only: whether `upstream`'s live hold is connected, without
    /// poking it; `None` while none is held.
    #[cfg(test)]
    pub(crate) fn held_up(&self, upstream: &str) -> Option<bool> {
        let c = self.downstream.0.lock();
        c.links
            .get(upstream)
            .map(|link| matches!(link.get(), Link::Up))
    }

    /// Test-only: the cache's lock, held until the guard drops.
    #[cfg(test)]
    pub(crate) fn lock_for_test(&self) -> impl Sized + '_ {
        self.entries.lock()
    }

    /// Test-only: `pv_name`'s held upstream disconnects.
    #[cfg(all(test, tokio_backend))]
    pub(crate) async fn lose_test_connection(&self, pv_name: &str) {
        let link = Arc::clone(
            &self.entries.lock().channels[pv_name]
                .upstream
                .as_ref()
                .expect("a held upstream")
                .link,
        );
        self.downstream.lose(pv_name, &link);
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
            .channels
            .get(pv_name)
            .and_then(|ch| ch.monitors.get(&Vec::new()).cloned())
            .expect("default test monitor variant must exist");
        let sub = entry.fanout.live_subscription();
        entry.fanout.publish(sub, desc, body, order);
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
    use epics_base_rs::runtime::sync::mpsc::error::TryRecvError;
    use epics_pva_rs::proto::{BitSet, ByteOrder};
    use epics_pva_rs::pvdata::{ScalarType, ScalarValue};
    #[cfg(tokio_backend)]
    use std::sync::atomic::AtomicUsize;

    /// What a monitor's queue holds now.
    fn drain<T>(queue: &mut MonitorRing<T>) -> Vec<T> {
        std::iter::from_fn(|| queue.try_recv().ok()).collect()
    }

    /// The cycle's merged value. What a monitor seed built from it declares
    /// on the wire is asserted by
    /// [`r18_28_monitor_seed_declares_the_whole_structure`].
    fn value_of(cycle: &Cycle) -> Option<PvField> {
        cycle
            .snapshot
            .as_ref()
            .map(|snapshot| snapshot.value.clone())
    }

    /// Fold `body` into the accepted INIT cycle `state` serves.
    fn fold(state: &mut EntryState, desc: &Arc<FieldDesc>, body: &[u8]) {
        let Setup::Initialized(cycle) = &mut state.setup else {
            panic!("an accepted INIT");
        };
        cycle.fold(desc, body, ByteOrder::Little).expect("decodes");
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
        for req in default.map(PvRequest::from) {
            assert!(canonical_request(Some(&req)).is_none(), "{req:?}");
        }
        let selective = [
            st(vec![("field", st(vec![("value", st(vec![]))]))]),
            st(vec![("record", process)]),
        ];
        for req in selective.map(PvRequest::from) {
            assert!(canonical_request(Some(&req)).is_some(), "{req:?}");
        }
    }

    /// The reconnect loop's re-subscribe delay must be applied on EVERY
    /// path — a clean MONITOR FINISH (Ok) as well as an error (Err) — so a
    /// completing upstream PV cannot tight-loop INIT→FINISH→resubscribe with
    /// zero delay (the BRPVAGW-1 busy-loop). Pre-fix the Ok path slept 0 and
    /// reset the floor unconditionally. By invariant boundary:
    /// - served at least the backoff → re-arm the floor;
    /// - served less, or never accepted, grown backoff → keep it and STILL
    ///   sleep it (never 0);
    /// - doubling saturates at `max`.
    #[test]
    fn resubscribe_backoff_never_zero_and_floors_only_after_serving_the_backoff() {
        let floor = Duration::from_millis(250);
        let max = Duration::from_secs(30);

        // Served as long as the grown backoff: it collapses back to the floor.
        let served = Some(Duration::from_secs(8));
        let (delay, next) = resubscribe_backoff(served, Duration::from_secs(8), floor, max);
        assert_eq!(
            delay, floor,
            "a subscription serving its backoff re-arms the floor"
        );
        assert_eq!(
            next,
            Duration::from_millis(500),
            "next backoff doubles the floor"
        );

        // Served less than the grown backoff: keep it.
        let served = Some(Duration::from_secs(7));
        let (delay, _next) = resubscribe_backoff(served, Duration::from_secs(8), floor, max);
        assert_eq!(
            delay,
            Duration::from_secs(8),
            "a short serve keeps the backoff"
        );

        // Never accepted: keep the grown backoff and still sleep it. This is
        // the busy-loop fix — the delay is never zero.
        let (delay, next) = resubscribe_backoff(None, Duration::from_secs(4), floor, max);
        assert_eq!(
            delay,
            Duration::from_secs(4),
            "an unaccepted end keeps the grown backoff"
        );
        assert_ne!(
            delay,
            Duration::ZERO,
            "a clean FINISH must never re-subscribe with zero delay"
        );
        assert_eq!(next, Duration::from_secs(8), "backoff doubles toward max");

        // A first quick end still sleeps the floor (> 0), not zero.
        let (delay, _next) = resubscribe_backoff(Some(Duration::ZERO), floor, floor, max);
        assert_eq!(delay, floor);
        assert!(delay > Duration::ZERO);

        // Doubling saturates at `max`.
        let (delay, next) = resubscribe_backoff(None, Duration::from_secs(20), floor, max);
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
        )
        .unwrap();
        body
    }

    /// A subscriber taken while events are being published gets each later
    /// event exactly once: its seed is event `k` and its queue carries
    /// `k+1..=N`, on both paths.
    #[test]
    fn a_subscriber_gets_each_event_once_in_its_seed_or_its_stream() {
        const N: usize = 500;
        let desc = FieldDesc::Scalar(ScalarType::Double);
        let desc = Arc::new(desc);
        let fanout = Arc::new(Fanout::new(Arc::default()));
        let sub = fanout.open_subscription();
        fanout.step(sub, SetupInput::Initialized(desc.clone()));
        let publisher = {
            let fanout = fanout.clone();
            let desc = desc.clone();
            std::thread::spawn(move || {
                for i in 1..=N {
                    let v = PvField::Scalar(ScalarValue::Double(i as f64));
                    let body = bytes::Bytes::from(encode_body(&desc, &v, &[0]));
                    fanout.publish(sub, &desc, body, ByteOrder::Little);
                }
            })
        };
        let mut subs = Vec::new();
        while !publisher.is_finished() && subs.len() < 200 {
            let decoded = {
                let mut monitors = fanout.publish.lock();
                monitors
                    .answered
                    .register(&fanout.state.read(), N + 1, Some)
            };
            let raw = {
                let mut monitors = fanout.publish.lock();
                monitors.answered.register_raw(&fanout.state.read(), N + 1)
            };
            subs.push((decoded, raw));
        }
        publisher.join().unwrap();
        let seq = |seed: &Option<SourceRead>| match seed.as_ref().map(|r| &r.value) {
            None => 0,
            Some(PvField::Scalar(ScalarValue::Double(v))) => *v as usize,
            Some(other) => panic!("seed {other:?}"),
        };
        for (mut decoded, mut raw) in subs {
            let first = seq(&decoded.seed);
            let updates = drain(&mut decoded.updates);
            assert_eq!(updates.len(), N - first, "decoded after seed {first}");
            if let Some(u) = updates.into_iter().next() {
                assert_eq!(
                    u.value.into_owned(),
                    PvField::Scalar(ScalarValue::Double((first + 1) as f64)),
                    "the stream resumes right after seed {first}"
                );
            }
            let raw_first = seq(&raw.seed);
            assert_eq!(
                drain(&mut raw.updates).len(),
                N - raw_first,
                "raw after seed {raw_first}"
            );
        }
    }

    /// `Cycle::fold` folds every upstream monitor event into the snapshot,
    /// so a monitor attaching later is seeded with the latest value.
    #[test]
    fn the_snapshot_tracks_every_monitor_event() {
        let desc = FieldDesc::Scalar(ScalarType::Double);
        let desc = Arc::new(desc);
        let mut cycle = Cycle::new(desc.clone());

        // First event: value = 1.0.
        let body1 = encode_body(&desc, &PvField::Scalar(ScalarValue::Double(1.0)), &[0]);
        cycle
            .fold(&desc, &body1, ByteOrder::Little)
            .expect("decodes");
        assert_eq!(
            value_of(&cycle),
            Some(PvField::Scalar(ScalarValue::Double(1.0)))
        );

        // Second event: value = 2.0.
        let body2 = encode_body(&desc, &PvField::Scalar(ScalarValue::Double(2.0)), &[0]);
        cycle
            .fold(&desc, &body2, ByteOrder::Little)
            .expect("decodes");
        assert_eq!(
            value_of(&cycle),
            Some(PvField::Scalar(ScalarValue::Double(2.0))),
            "snapshot must reflect the 2nd monitor event, not freeze at the 1st"
        );

        // Third event: value = 3.0.
        let body3 = encode_body(&desc, &PvField::Scalar(ScalarValue::Double(3.0)), &[0]);
        cycle
            .fold(&desc, &body3, ByteOrder::Little)
            .expect("decodes");
        assert_eq!(
            value_of(&cycle),
            Some(PvField::Scalar(ScalarValue::Double(3.0))),
            "snapshot must track the live value across many events"
        );
    }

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
    /// type defaults, and a monitor registering meanwhile waits for the next
    /// subscription's INIT and gets its complete first frame.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_undecodable_frame_serves_nothing_until_a_complete_first_frame() {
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
        let entry = parked_entry();
        let publish = |sub, body: Vec<u8>| {
            entry
                .fanout
                .publish(sub, &desc, body.into(), ByteOrder::Little)
        };
        let seeds = || {
            let seed = entry.fanout.subscribe().seed;
            let raw_seed = entry.fanout.subscribe_raw().seed;
            (seed.map(|s| s.value), raw_seed.map(|s| s.value))
        };
        let sub = entry.fanout.open_subscription();
        entry
            .fanout
            .step(sub, SetupInput::Initialized(desc.clone()));
        let whole = encode_body(&desc, &value(1, "x", 3), &[0]);
        assert_eq!(publish(sub, whole), Published::Folded);
        let mut before = entry.subscribe().updates;

        // `a` decodes, then the body ends inside `b`'s characters.
        let mut torn = encode_body(&desc, &value(9, "a long message", 8), &[1, 2, 3]);
        torn.truncate(torn.len() - 4 - 3);
        assert_eq!(publish(sub, torn), Published::Undecodable);
        assert_eq!(seeds(), (None, None), "no torn snapshot is served");
        assert!(
            matches!(before.try_recv(), Ok(u) if u.type_changed),
            "a subscriber that had the snapshot gets the boundary"
        );

        let waiter = entry
            .fanout
            .attach(|subscribers, state| entry.register(subscribers, state, TEST_QUEUE_SIZE, Some))
            .expect("the entry takes monitors");
        let since = waiter.waiting.expect("the monitor waits for the next INIT");

        let delta = encode_body(&desc, &value(5, "y", 7), &[1]);
        assert_eq!(publish(sub, delta), Published::Stale);
        assert_eq!(
            seeds(),
            (None, None),
            "the delta is not folded onto defaults"
        );
        assert!(entry.fanout.answer(since).is_none(), "still unanswered");

        let next = entry.fanout.open_subscription();
        entry
            .fanout
            .step(next, SetupInput::Initialized(desc.clone()));
        assert!(
            matches!(entry.fanout.answer(since), Some(Ok(()))),
            "the next INIT answers the monitor"
        );
        let Subscribed {
            seed,
            updates: mut after,
            ..
        } = waiter.registration;
        assert!(seed.is_none(), "it registered before any snapshot");
        let first = encode_body(&desc, &value(5, "y", 6), &[0]);
        assert_eq!(publish(next, first), Published::Folded);
        assert_eq!(seeds(), (Some(value(5, "y", 6)), Some(value(5, "y", 6))));
        let Ok(u) = after.try_recv() else {
            panic!("an update follows");
        };
        assert_eq!(
            u.value.into_owned(),
            value(5, "y", 6),
            "the first update is the complete frame"
        );
    }

    /// A frame failing part-way on a subscription with no snapshot yet ends
    /// the monitors attached to it, with the frame's byte order, as one with
    /// a snapshot does: they take nothing of the next subscription.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_undecodable_first_frame_ends_the_monitors_attached_before_it() {
        let desc = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        let entry = parked_entry();
        let sub = entry.fanout.open_subscription();
        entry
            .fanout
            .step(sub, SetupInput::Initialized(desc.clone()));
        let mut decoded = entry.subscribe().updates;
        let mut raw = entry.fanout.subscribe_raw().updates;

        let mut torn = encode_body(&desc, &PvField::Scalar(ScalarValue::Double(1.0)), &[0]);
        torn.truncate(torn.len() - 5);
        assert_eq!(
            entry
                .fanout
                .publish(sub, &desc, torn.into(), ByteOrder::Big),
            Published::Undecodable
        );
        assert!(
            matches!(decoded.try_recv(), Ok(update) if update.type_changed),
            "the decoded monitor gets the boundary"
        );
        assert!(
            matches!(raw.try_recv(), Ok(event) if event.type_changed && event.byte_order == ByteOrder::Big),
            "the raw monitor gets the boundary in the frame's byte order"
        );

        let next = entry.fanout.open_subscription();
        entry
            .fanout
            .step(next, SetupInput::Initialized(desc.clone()));
        assert_eq!(
            entry
                .fanout
                .publish(next, &desc, double_frame(&desc, 2.0), ByteOrder::Little),
            Published::Folded
        );
        assert!(decoded.try_recv().is_err(), "the decoded monitor ended");
        assert!(raw.try_recv().is_err(), "the raw monitor ended");
    }

    /// A rights change during an outage and the end of the subscription
    /// after it reach the raw monitors in the byte order of a big-endian
    /// upstream, though the outage revoked the snapshot.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn events_after_an_outage_keep_the_upstreams_byte_order() {
        let desc = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        let rights = Arc::new(Rights::default());
        let fanout = rights.fanout();
        let sub = fanout.open_subscription();
        fanout.step(sub, SetupInput::Initialized(desc.clone()));
        let mut raw = fanout.subscribe_raw().updates;
        let mut changed = BitSet::new();
        changed.set(0);
        let mut frame = Vec::new();
        changed.write_into(ByteOrder::Big, &mut frame);
        epics_pva_rs::pvdata::encode::encode_pv_field_with_bitset(
            &PvField::Scalar(ScalarValue::Double(1.0)),
            &desc,
            &changed,
            0,
            ByteOrder::Big,
            &mut frame,
        )
        .unwrap();
        assert_eq!(
            fanout.publish(sub, &desc, frame.into(), ByteOrder::Big),
            Published::Folded
        );
        assert!(matches!(raw.try_recv(), Ok(event) if event.byte_order == ByteOrder::Big));

        fanout.step(sub, SetupInput::Disconnected);
        rights.changed();
        assert!(
            matches!(raw.try_recv(), Ok(event) if event.rights_changed && event.byte_order == ByteOrder::Big),
            "the rights mark during the outage is in the upstream's byte order"
        );
        fanout.step(
            sub,
            SetupInput::Ended(UpstreamEnd::Lost(finished_before_starting())),
        );
        assert!(
            matches!(raw.try_recv(), Ok(event) if event.type_changed && event.byte_order == ByteOrder::Big),
            "the boundary after the outage is in the upstream's byte order"
        );
    }

    /// A delta monitor event, only some fields marked changed, is merged
    /// onto the prior snapshot: its unmarked fields keep their value rather
    /// than being zero-filled.
    #[test]
    fn a_delta_event_merges_onto_the_prior_snapshot() {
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
        let mut cycle = Cycle::new(desc.clone());

        // First event: full value a=10, b=20 (whole struct marked).
        let body1 = encode_body(&desc, &full(10, 20), &[0, 1, 2]);
        cycle
            .fold(&desc, &body1, ByteOrder::Little)
            .expect("decodes");
        assert_eq!(value_of(&cycle), Some(full(10, 20)));

        // Delta event: only `a` changed → bit 1. `b` is unmarked and
        // arrives zero-filled; the merge must restore b=20.
        let body2 = encode_body(&desc, &full(99, 0), &[1]);
        cycle
            .fold(&desc, &body2, ByteOrder::Little)
            .expect("decodes");
        assert_eq!(
            value_of(&cycle),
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
        let fanout = Fanout::new(Arc::default());
        let sub = fanout.open_subscription();
        fanout.step(sub, SetupInput::Initialized(desc.clone()));
        let mut rx = fanout.subscribe().updates;
        let mut publish = |value: PvField, bits: &[usize]| {
            let body = encode_body(&desc, &value, bits);
            fanout.publish(sub, &desc, body.into(), ByteOrder::Little);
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

        let fanout = Fanout::new(Arc::default());
        let sub = fanout.open_subscription();
        fanout.step(sub, SetupInput::Initialized(Arc::new(desc_a.clone())));
        let publish = |desc: &Arc<FieldDesc>, value: PvField, bits: &[usize]| {
            let body = encode_body(desc, &value, bits);
            fanout.publish(sub, desc, body.into(), ByteOrder::Little);
        };
        let assert_seeds = |want: PvField, why: &str| {
            let seed = fanout.subscribe().seed;
            let raw_seed = fanout.subscribe_raw().seed;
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

        let mut rx = fanout.subscribe().updates;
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

        fanout.step(sub, SetupInput::Disconnected);
        fanout.step(sub, SetupInput::Connected(CircuitId(0)));
        let cycle = Arc::new(desc_a);
        fanout.step(sub, SetupInput::Initialized(cycle.clone()));
        publish(&cycle, a(3.0, 1, "re", "t3"), &[0]);
        publish(&cycle, a(4.0, 0, "", ""), &[1]);
        assert_seeds(a(4.0, 1, "re", "t3"), "a reconnect of the same type");

        fanout.step(sub, SetupInput::Disconnected);
        fanout.step(sub, SetupInput::Connected(CircuitId(0)));
        let cycle = Arc::new(desc_b);
        fanout.step(sub, SetupInput::Initialized(cycle.clone()));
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
        let cached = |v| {
            let (entry, want) = (entry.clone(), Some(value(v)));
            async move {
                tokio::time::timeout(FACT_BUDGET, async {
                    while entry.snapshot().map(|s| s.value) != want {
                        tokio::time::sleep(Duration::from_millis(5)).await;
                    }
                })
                .await
                .is_ok()
            }
        };
        assert!(cached(ScalarValue::Double(1.0)).await, "the first value");
        assert_eq!(
            entry.introspection().as_deref(),
            Some(&nt(ScalarType::Double))
        );

        pv.close();
        pv.open(nt(ScalarType::Int), value(ScalarValue::Int(7)))
            .unwrap();
        assert!(
            cached(ScalarValue::Int(7)).await,
            "the reopened PV's value reaches the cache"
        );
        assert_eq!(entry.introspection().as_deref(), Some(&nt(ScalarType::Int)));
    }

    /// An entry whose upstream monitor task opens each subscription through
    /// `start`, cached under `pv_name`'s default variant.
    #[cfg(tokio_backend)]
    async fn scripted_entry<S, F>(
        cache: &ChannelCache,
        pv_name: &str,
        start: S,
    ) -> Arc<UpstreamEntry>
    where
        S: FnMut(UpstreamSubscription) -> F + Send + 'static,
        F: std::future::Future<Output = epics_pva_rs::PvaResult<SubscriptionHandle>>
            + Send
            + 'static,
    {
        scripted_entry_delayed(cache, pv_name, RESUBSCRIBE, start).await
    }

    /// A [`scripted_entry`] whose task waits `delays` between subscriptions.
    #[cfg(tokio_backend)]
    async fn scripted_entry_delayed<S, F>(
        cache: &ChannelCache,
        pv_name: &str,
        delays: Backoff,
        start: S,
    ) -> Arc<UpstreamEntry>
    where
        S: FnMut(UpstreamSubscription) -> F + Send + 'static,
        F: std::future::Future<Output = epics_pva_rs::PvaResult<SubscriptionHandle>>
            + Send
            + 'static,
    {
        let fanout = Arc::new(Fanout::new(Arc::default()));
        let task = crate::test_reactor().spawn(run_upstream_monitor(
            fanout.clone(),
            pv_name.into(),
            delays,
            start,
        ));
        let entry = Arc::new(UpstreamEntry {
            pv_name: pv_name.into(),
            req_key: pv_request_key(None).unwrap(),
            fanout,
            monitor_task: OnceLock::from(AbortOnDrop(task.abort_handle())),
            drop_poke: parking_lot::Mutex::new(true),
        });
        cache
            .entries
            .lock()
            .channels
            .entry(pv_name.into())
            .or_insert_with(ChannelEntry::new)
            .monitors
            .insert(pv_request_key(None).unwrap(), entry.clone());
        entry
    }

    /// A cache whose client reaches no server, for scripted entries.
    #[cfg(tokio_backend)]
    fn scripted_cache() -> Arc<ChannelCache> {
        ChannelCache::new(
            crate::test_reactor(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
        )
    }

    /// A start that waits for `release`, then runs `script` on its first
    /// subscription and ends it with `end`; later subscriptions never answer.
    #[cfg(tokio_backend)]
    fn scripted_start(
        release: Arc<Notify>,
        script: impl Fn(&UpstreamSubscription) + Send + Sync + 'static,
        end: epics_pva_rs::proto::Status,
    ) -> impl FnMut(
        UpstreamSubscription,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = epics_pva_rs::PvaResult<SubscriptionHandle>> + Send>,
    > + Send
    + 'static {
        let script = Arc::new(script);
        let mut opened = false;
        move |subscription| {
            let first = !std::mem::replace(&mut opened, true);
            let (release, script, end) = (release.clone(), script.clone(), end.clone());
            Box::pin(async move {
                if !first {
                    return std::future::pending().await;
                }
                release.notified().await;
                script(&subscription);
                Err(epics_pva_rs::PvaError::RemoteError(end))
            })
        }
    }

    fn double_frame(desc: &FieldDesc, v: f64) -> bytes::Bytes {
        encode_body(desc, &PvField::Scalar(ScalarValue::Double(v)), &[0]).into()
    }

    /// An upstream monitor that ends before its INIT is accepted refuses the
    /// downstream monitors waiting on it with its error, as p4p answers the
    /// setups of an upstream monitor's early error (`pvxs_gw.cpp:697-719`),
    /// and a monitor that asks afterwards starts the upstream monitor anew
    /// and gets its values.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_upstream_monitor_refused_at_init_refuses_the_monitors_waiting_on_it() {
        use epics_pva_rs::proto::Status;
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
        use fact_budget::FACT_BUDGET;
        let pv = SharedPV::new();
        pv.open(
            FieldDesc::Scalar(ScalarType::Double),
            PvField::Scalar(ScalarValue::Double(4.0)),
        )
        .unwrap();
        let upstream = SharedSource::new();
        upstream.add("US:LATE", pv.clone());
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
        let refusal = Status::error("monitor refused");
        let release = Arc::new(Notify::new());
        let failing = scripted_entry(
            &cache,
            "US:LATE",
            scripted_start(release.clone(), |_| {}, refusal.clone()),
        )
        .await;

        let mut waiting = [
            Box::pin(cache.subscribe_raw("US:LATE", None, FACT_BUDGET, TEST_QUEUE_SIZE)),
            Box::pin(cache.subscribe_raw("US:LATE", None, FACT_BUDGET, TEST_QUEUE_SIZE)),
        ];
        for monitor in &mut waiting {
            assert!(
                still_pending(monitor).await,
                "the monitor waits for the upstream's INIT"
            );
        }
        release.notify_one();
        for monitor in waiting {
            match tokio::time::timeout(FACT_BUDGET, monitor).await {
                Ok(Err(GwError::UpstreamSetup(error))) => {
                    assert_eq!(error.wire_status(), refusal, "the upstream's own error")
                }
                Ok(Err(other)) => panic!("the waiting monitor got {other}"),
                Ok(Ok(_)) => panic!("the waiting monitor was accepted"),
                Err(_) => panic!("the waiting monitor was not answered"),
            }
        }
        assert!(failing.fanout.refused());

        let Subscribed {
            seed,
            updates: mut later,
            ..
        } = tokio::time::timeout(
            FACT_BUDGET,
            cache.subscribe_raw("US:LATE", None, FACT_BUDGET, TEST_QUEUE_SIZE),
        )
        .await
        .expect("a later monitor is answered")
        .expect("a later monitor starts the upstream monitor anew");
        let attached = cache
            .peek("US:LATE")
            .await
            .expect("the new entry is cached");
        assert!(!Arc::ptr_eq(&attached, &failing));
        let mut next_value = async || {
            let Some(event) = tokio::time::timeout(FACT_BUDGET, later.recv())
                .await
                .expect("an upstream value reaches the later monitor")
            else {
                panic!("the later monitor must get the upstream's values");
            };
            assert!(!event.type_changed, "no FINISH reaches the later monitor");
        };
        if seed.is_none() {
            next_value().await;
        }
        assert!(
            tokio::time::timeout(FACT_BUDGET, async {
                while attached.snapshot().is_none() {
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            })
            .await
            .is_ok()
        );
        pv.try_post(PvField::Scalar(ScalarValue::Double(5.0)));
        next_value().await;
        assert_eq!(
            attached.snapshot().map(|s| s.value),
            Some(PvField::Scalar(ScalarValue::Double(5.0)))
        );
    }

    /// A monitor whose wait ends while the entry retries a pvxs upstream's
    /// unanswered setup is refused with the upstream's own error, as p4p
    /// answers its setups (`pvxs_gw.cpp:697-719`), not with a timeout.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_monitor_whose_wait_ends_on_a_retry_gets_the_upstreams_error() {
        use epics_pva_rs::proto::Status;
        let cache = scripted_cache();
        let refusal = Status::error(UNANSWERED);
        let opens = Arc::new(AtomicUsize::new(0));
        let start = {
            let (refusal, opens) = (refusal.clone(), opens.clone());
            move |_: UpstreamSubscription| -> Opened {
                if opens.fetch_add(1, Ordering::Relaxed) > 0 {
                    return Box::pin(std::future::pending());
                }
                Box::pin(std::future::ready(Err(
                    epics_pva_rs::PvaError::RemoteError(refusal.clone()),
                )))
            }
        };
        let entry = scripted_entry(&cache, "US:REFUSING", start).await;
        opened(&opens, 2).await;
        assert!(entry.fanout.refusal().is_some());
        // not-a-wait: the monitor's own wait, which no accepted INIT ends
        let window = Duration::from_millis(20);
        match cache
            .subscribe_raw("US:REFUSING", None, window, TEST_QUEUE_SIZE)
            .await
        {
            Err(GwError::UpstreamSetup(error)) => {
                assert_eq!(error.wire_status(), refusal, "the upstream's own error")
            }
            Err(other) => panic!("the monitor got {other}"),
            Ok(_) => panic!("the monitor was accepted"),
        }
    }

    /// The status a pvxs server sends for a monitor setup its source did not
    /// answer, as `unanswered_setup` reads it.
    #[cfg(tokio_backend)]
    const UNANSWERED: &str = "Monitor Create implied error";

    /// The future [`run_upstream_monitor`]'s `start` returns in a scripted
    /// test.
    #[cfg(tokio_backend)]
    type Opened = std::pin::Pin<
        Box<dyn std::future::Future<Output = epics_pva_rs::PvaResult<SubscriptionHandle>> + Send>,
    >;

    /// Waits until `opens` counts `count` subscriptions.
    #[cfg(tokio_backend)]
    async fn opened(opens: &AtomicUsize, count: usize) {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while opens.load(Ordering::Relaxed) < count {
            assert!(Instant::now() < deadline, "subscription {count} is opened");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    /// The acceptance of a scripted subscription's INIT, whose frames are
    /// doubles.
    #[cfg(tokio_backend)]
    fn scripted_init() -> MonitorConnEvent {
        MonitorConnEvent::Initialized {
            introspection: Arc::new(FieldDesc::Scalar(ScalarType::Double)),
        }
    }

    /// The address and circuit a scripted subscription connects on.
    #[cfg(tokio_backend)]
    fn scripted_peer() -> MonitorConnEvent {
        MonitorConnEvent::Connected {
            peer: std::net::SocketAddr::from(([127, 0, 0, 1], 5075)),
            circuit: CircuitId(0),
        }
    }

    /// The answer to a monitor registered on `entry` past `since` accepted
    /// INITs.
    #[cfg(tokio_backend)]
    async fn answer_of(entry: &UpstreamEntry, since: u64) -> Result<(), OpError> {
        tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            loop {
                let answered = entry.fanout.answered.notified();
                tokio::pin!(answered);
                answered.as_mut().enable();
                if let Some(answer) = entry.fanout.answer(since) {
                    return answer;
                }
                answered.await;
            }
        })
        .await
        .expect("the monitor is answered")
    }

    /// A lookup's wait, whose middle opens the next subscription of an entry
    /// backing off beyond any wait.
    #[cfg(tokio_backend)]
    const SHORT_WAIT: Duration = Duration::from_millis(100);

    /// Polls `lookup`, of `entry`'s cache, until it waits for the answer,
    /// then hands it back unpolled, so its own deadline cannot end its wait
    /// before the test polls it again: it then takes an accepted INIT first.
    #[cfg(tokio_backend)]
    async fn started_waiting<F: std::future::Future>(
        entry: &UpstreamEntry,
        mut lookup: std::pin::Pin<Box<F>>,
    ) -> std::pin::Pin<Box<F>> {
        let before = entry.fanout.waiting();
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        loop {
            tokio::select! {
                biased;
                _ = &mut lookup => panic!("the lookup is answered before it waits"),
                () = tokio::task::yield_now() => {}
            }
            if entry.fanout.waiting() > before {
                return lookup;
            }
            assert!(Instant::now() < deadline, "the lookup waits");
        }
    }

    /// Waits until `entry` retries a subscription that ended unanswered.
    #[cfg(tokio_backend)]
    async fn retrying(entry: &UpstreamEntry) {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while entry.fanout.refusal().is_none() {
            assert!(Instant::now() < deadline, "the entry retries");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    /// A pvxs upstream answering the INIT of the subscription retrying its
    /// unanswered setup the same way refuses the monitor waiting on the entry
    /// at once and is not subscribed again: a source declining for good, as
    /// an uncreated QSRV group does with that status, costs one retry.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_unanswered_setup_repeated_refuses_the_waiting_monitor_at_once() {
        use epics_pva_rs::proto::Status;
        let cache = scripted_cache();
        let refusal = Status::error(UNANSWERED);
        let opens = Arc::new(AtomicUsize::new(0));
        let release = Arc::new(Notify::new());
        let start = {
            let (refusal, opens, release) = (refusal.clone(), opens.clone(), release.clone());
            move |_: UpstreamSubscription| -> Opened {
                let first = opens.fetch_add(1, Ordering::Relaxed) == 0;
                let (refusal, release) = (refusal.clone(), release.clone());
                Box::pin(async move {
                    if first {
                        release.notified().await;
                    }
                    Err(epics_pva_rs::PvaError::RemoteError(refusal))
                })
            }
        };
        let delays = Backoff {
            floor: Duration::from_millis(1),
            max: Duration::from_millis(1),
        };
        let entry = scripted_entry_delayed(&cache, "US:DECLINED", delays, start).await;
        let waiting = entry
            .fanout
            .attach(|subscribers, state| entry.register(subscribers, state, TEST_QUEUE_SIZE, Some))
            .expect("the entry takes monitors");
        release.notify_one();
        assert_eq!(
            answer_of(&entry, waiting.waiting.unwrap())
                .await
                .map_err(|error| error.wire_status()),
            Err(refusal),
            "with the upstream's own error"
        );
        assert!(entry.fanout.refused());
        // not-a-wait: a span many delays long, over which no subscription opens
        tokio::time::sleep(Duration::from_millis(50)).await;
        assert_eq!(opens.load(Ordering::Relaxed), 2);
    }

    /// Subscriptions FINISHed as soon as their INIT is accepted and their
    /// first value delivered are opened again after a doubling backoff while
    /// no lookup waits.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn subscriptions_finished_after_init_back_off() {
        use epics_pva_rs::proto::Status;
        use fact_budget::FACT_BUDGET;
        let cache = scripted_cache();
        let opens = Arc::new(parking_lot::Mutex::new(Vec::<Instant>::new()));
        let start = {
            let opens = opens.clone();
            move |subscription: UpstreamSubscription| -> Opened {
                opens.lock().push(Instant::now());
                let desc = Arc::new(FieldDesc::Scalar(ScalarType::Double));
                subscription.connection(scripted_peer());
                subscription.connection(scripted_init());
                subscription.frame(&desc, double_frame(&desc, 1.0), ByteOrder::Little);
                subscription.connection(MonitorConnEvent::Finished);
                Box::pin(std::future::ready(Err(
                    epics_pva_rs::PvaError::RemoteError(Status::error("finished")),
                )))
            }
        };
        let delays = Backoff {
            floor: Duration::from_millis(5),
            max: FACT_BUDGET * 60,
        };
        let _entry = scripted_entry_delayed(&cache, "US:FINISHING", delays, start).await;
        let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        while opens.lock().len() < 7 {
            assert!(Instant::now() < deadline, "subscription 7 is opened");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        let opens = opens.lock();
        assert!(
            opens[6] - opens[5] >= Duration::from_millis(160),
            "the sixth end waits out its doubled backoff: {:?}",
            opens[6] - opens[5]
        );
    }

    /// A monitor starting to wait after an accepted subscription delivered a
    /// value and FINISHed, the monitor task's delay before the next grown
    /// beyond the monitor's wait, gets a subscription opened by the middle of
    /// its wait, as it does on a retry.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_monitor_waiting_after_a_finish_gets_a_subscription_within_its_wait() {
        use epics_pva_rs::proto::Status;
        use fact_budget::FACT_BUDGET;
        let cache = scripted_cache();
        let opens = Arc::new(AtomicUsize::new(0));
        let start = {
            let opens = opens.clone();
            move |subscription: UpstreamSubscription| -> Opened {
                let first = opens.fetch_add(1, Ordering::Relaxed) == 0;
                let desc = Arc::new(FieldDesc::Scalar(ScalarType::Double));
                subscription.connection(scripted_peer());
                subscription.connection(scripted_init());
                subscription.frame(&desc, double_frame(&desc, 1.0), ByteOrder::Little);
                if !first {
                    return Box::pin(std::future::pending());
                }
                subscription.connection(MonitorConnEvent::Finished);
                Box::pin(std::future::ready(Err(
                    epics_pva_rs::PvaError::RemoteError(Status::error("finished")),
                )))
            }
        };
        let beyond_any_wait = FACT_BUDGET * 60;
        let delays = Backoff {
            floor: beyond_any_wait,
            max: beyond_any_wait,
        };
        let entry = scripted_entry_delayed(&cache, "US:FINISHED", delays, start).await;
        let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        while !matches!(
            &*entry.fanout.state.read(),
            EntryState {
                setup: Setup::Pending { .. },
                initializations: 1,
                ..
            }
        ) {
            assert!(Instant::now() < deadline, "the first subscription ends");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        let monitor = cache.subscribe_raw("US:FINISHED", None, SHORT_WAIT, TEST_QUEUE_SIZE);
        let monitor = started_waiting(&entry, Box::pin(monitor)).await;
        opened(&opens, 2).await;
        monitor.await.expect("by the next subscription's INIT");
        assert_eq!(opens.load(Ordering::Relaxed), 2);
    }

    /// Subscriptions whose INIT is accepted only after a slow connect, then
    /// FINISHed at once, back off as quick ends: the search and connect
    /// before the INIT are not time served.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn subscriptions_finished_after_a_slow_connect_back_off() {
        use epics_pva_rs::proto::Status;
        use fact_budget::FACT_BUDGET;
        let cache = scripted_cache();
        let opens = Arc::new(parking_lot::Mutex::new(Vec::<Instant>::new()));
        let connect = Duration::from_millis(60);
        let start = {
            let opens = opens.clone();
            move |subscription: UpstreamSubscription| -> Opened {
                opens.lock().push(Instant::now());
                Box::pin(async move {
                    // not-a-wait: the upstream's slow connect, which the test models
                    tokio::time::sleep(connect).await;
                    subscription.connection(scripted_peer());
                    subscription.connection(scripted_init());
                    subscription.connection(MonitorConnEvent::Finished);
                    Err(epics_pva_rs::PvaError::RemoteError(Status::error(
                        "finished",
                    )))
                })
            }
        };
        let delays = Backoff {
            floor: Duration::from_millis(5),
            max: Duration::from_millis(40),
        };
        let _entry = scripted_entry_delayed(&cache, "US:SLOW", delays, start).await;
        let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        while opens.lock().len() < 6 {
            assert!(Instant::now() < deadline, "subscription 6 is opened");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        let opens = opens.lock();
        assert!(
            opens[5] - opens[4] >= connect + delays.max,
            "the fifth end waits out its grown backoff: {:?}",
            opens[5] - opens[4]
        );
    }

    /// An entry retrying, the monitor task's delay before the next
    /// subscription grown beyond any wait, which the upstream, recovered
    /// meanwhile, accepts; and the count of subscriptions opened.
    #[cfg(tokio_backend)]
    async fn retrying_on_a_grown_delay(
        cache: &ChannelCache,
        pv_name: &str,
    ) -> (Arc<UpstreamEntry>, Arc<AtomicUsize>) {
        use epics_pva_rs::proto::Status;
        use fact_budget::FACT_BUDGET;
        let opens = Arc::new(AtomicUsize::new(0));
        let start = {
            let opens = opens.clone();
            move |subscription: UpstreamSubscription| -> Opened {
                if opens.fetch_add(1, Ordering::Relaxed) == 0 {
                    return Box::pin(std::future::ready(Err(
                        epics_pva_rs::PvaError::RemoteError(Status::error(UNANSWERED)),
                    )));
                }
                subscription.connection(scripted_init());
                Box::pin(std::future::pending())
            }
        };
        let beyond_any_wait = FACT_BUDGET * 60;
        let delays = Backoff {
            floor: beyond_any_wait,
            max: beyond_any_wait,
        };
        let entry = scripted_entry_delayed(cache, pv_name, delays, start).await;
        retrying(&entry).await;
        (entry, opens)
    }

    /// A monitor arriving while the entry retries, the monitor task's delay
    /// before the next subscription grown beyond the monitor's wait, gets a
    /// subscription opened by the middle of its wait: the upstream that has
    /// recovered meanwhile.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_monitor_arriving_on_a_grown_retry_delay_gets_the_recovered_upstream() {
        let cache = scripted_cache();
        let (entry, opens) = retrying_on_a_grown_delay(&cache, "US:RECOVERING").await;
        let monitor = cache.subscribe_raw("US:RECOVERING", None, SHORT_WAIT, TEST_QUEUE_SIZE);
        let monitor = started_waiting(&entry, Box::pin(monitor)).await;
        opened(&opens, 2).await;
        monitor.await.expect("by the recovered upstream");
        assert_eq!(opens.load(Ordering::Relaxed), 2);
    }

    /// A lookup registering no monitor, as `PvaGateway::prefetch` makes,
    /// waits as a monitor does: arriving on a grown retry delay, it gets a
    /// subscription opened by the middle of its wait.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_lookup_arriving_on_a_grown_retry_delay_gets_the_recovered_upstream() {
        let cache = scripted_cache();
        let (entry, opens) = retrying_on_a_grown_delay(&cache, "US:PREFETCHED").await;
        let lookup =
            started_waiting(&entry, Box::pin(cache.lookup("US:PREFETCHED", SHORT_WAIT))).await;
        opened(&opens, 2).await;
        lookup.await.expect("by the recovered upstream");
        assert_eq!(opens.load(Ordering::Relaxed), 2);
    }

    /// A lookup served by a subscription opened since it started waiting
    /// pulls no other however that one ends: the next waits out the backoff
    /// until a lookup no subscription opened for starts waiting, so a client
    /// re-creating its monitor in a loop opens at most one subscription per
    /// half of the gateway's connect timeout.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_served_lookup_pulls_no_other_subscription() {
        use epics_pva_rs::proto::Status;
        let cache = scripted_cache();
        let (opened_tx, mut opened_rx) =
            epics_base_rs::runtime::sync::mpsc::unbounded_channel::<(usize, bool)>();
        let start = {
            let (mut opens, mut started) = (0, 0);
            move |subscription: UpstreamSubscription| -> Opened {
                opens += 1;
                let open = opens;
                let now = subscription.fanout.waiters.lock().started;
                opened_tx.send((open, now > started)).unwrap();
                started = now;
                Box::pin(async move {
                    match open {
                        1 => Err(epics_pva_rs::PvaError::RemoteError(Status::error(
                            UNANSWERED,
                        ))),
                        2 => Err(epics_pva_rs::PvaError::Disconnected),
                        _ => {
                            subscription.connection(scripted_init());
                            std::future::pending().await
                        }
                    }
                })
            }
        };
        let beyond_any_wait = fact_budget::FACT_BUDGET * 60;
        let delays = Backoff {
            floor: beyond_any_wait,
            max: beyond_any_wait,
        };
        let entry = scripted_entry_delayed(&cache, "US:LOOPING", delays, start).await;
        retrying(&entry).await;
        let first = cache.subscribe_raw("US:LOOPING", None, SHORT_WAIT, TEST_QUEUE_SIZE);
        let first = started_waiting(&entry, Box::pin(first)).await;
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while opened_rx.len() < 3
            && !matches!(
                entry.fanout.state.read().setup,
                Setup::Retrying {
                    race: Race::Unspent { .. },
                    ..
                }
            )
        {
            assert!(Instant::now() < deadline, "the pulled subscription is lost");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        let second = cache.subscribe_raw("US:LOOPING", None, SHORT_WAIT, TEST_QUEUE_SIZE);
        let second = started_waiting(&entry, Box::pin(second)).await;
        fact_budget::barrier::until_async(
            "a subscription opened with no lookup started waiting since the last",
            |&(open, pulled): &(usize, bool)| open > 1 && !pulled,
            |&(open, _)| open == 3,
            async |left| {
                epics_base_rs::runtime::task::timeout(left, opened_rx.recv())
                    .await
                    .ok()
                    .flatten()
            },
        )
        .await;
        second.await.expect("by the third subscription's INIT");
        first.await.expect("by the third subscription's INIT");
    }

    /// A subscription refused on the one connection it made, after an
    /// earlier subscription of the entry was accepted and ended, refuses the
    /// monitor waiting on it at once, as p4p answers its setups at an early
    /// error (`pvxs_gw.cpp:697-719`): the upstream accepting INITs before
    /// says nothing of whether it will again.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_refusal_after_an_accepted_subscription_ended_is_answered_at_once() {
        use epics_pva_rs::proto::Status;
        use fact_budget::FACT_BUDGET;
        let cache = scripted_cache();
        let denied = Status::error("denied");
        let opens = Arc::new(AtomicUsize::new(0));
        let (finish, refuse) = (Arc::new(Notify::new()), Arc::new(Notify::new()));
        let start = {
            let (opens, denied) = (opens.clone(), denied.clone());
            let (finish, refuse) = (finish.clone(), refuse.clone());
            move |subscription: UpstreamSubscription| -> Opened {
                let first = opens.fetch_add(1, Ordering::Relaxed) == 0;
                let (denied, finish, refuse) = (denied.clone(), finish.clone(), refuse.clone());
                Box::pin(async move {
                    subscription.connection(scripted_peer());
                    if first {
                        subscription.connection(scripted_init());
                        finish.notified().await;
                        subscription.connection(MonitorConnEvent::Finished);
                        return Err(epics_pva_rs::PvaError::RemoteError(Status::error(
                            "finished",
                        )));
                    }
                    refuse.notified().await;
                    subscription.connection(MonitorConnEvent::Disconnected);
                    Err(epics_pva_rs::PvaError::RemoteError(denied))
                })
            }
        };
        let delays = Backoff {
            floor: Duration::from_millis(1),
            max: Duration::from_millis(1),
        };
        let entry = scripted_entry_delayed(&cache, "US:DENIED", delays, start).await;
        tokio::time::timeout(
            FACT_BUDGET,
            cache.subscribe_raw("US:DENIED", None, FACT_BUDGET, TEST_QUEUE_SIZE),
        )
        .await
        .expect("the first subscription answers")
        .expect("by accepting");
        finish.notify_one();
        opened(&opens, 2).await;
        let waiting = entry
            .fanout
            .attach(|subscribers, state| entry.register(subscribers, state, TEST_QUEUE_SIZE, Some))
            .expect("the entry takes monitors");
        refuse.notify_one();
        let answer = tokio::time::timeout(FACT_BUDGET, async {
            loop {
                let answered = entry.fanout.answered.notified();
                tokio::pin!(answered);
                answered.as_mut().enable();
                if let Some(answer) = entry.fanout.answer(waiting.waiting.unwrap()) {
                    return answer;
                }
                answered.await;
            }
        })
        .await
        .expect("the waiting monitor is answered");
        assert_eq!(
            answer.map_err(|error| error.wire_status()),
            Err(denied),
            "with the upstream's own error"
        );
        assert!(entry.fanout.refused());
        assert_eq!(opens.load(Ordering::Relaxed), 2);
    }

    /// An accepted subscription refused on a connection it made after losing
    /// its first leaves the next subscription to answer the monitor waiting
    /// on it: the client reports a departure ahead of the refusal, which
    /// interrupts the cycle as a loss does, and an interrupted cycle's end
    /// refuses nothing.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_refusal_after_a_reconnect_leaves_the_next_subscription_to_answer() {
        use epics_pva_rs::proto::Status;
        let cache = scripted_cache();
        let denied = Status::error("denied");
        let opens = Arc::new(AtomicUsize::new(0));
        let reconnected = Arc::new(Notify::new());
        let refuse = Arc::new(Notify::new());
        let start = {
            let (opens, denied) = (opens.clone(), denied.clone());
            let (reconnected, refuse) = (reconnected.clone(), refuse.clone());
            move |subscription: UpstreamSubscription| -> Opened {
                let open = opens.fetch_add(1, Ordering::Relaxed);
                let (denied, reconnected, refuse) =
                    (denied.clone(), reconnected.clone(), refuse.clone());
                Box::pin(async move {
                    subscription.connection(scripted_peer());
                    if open == 0 {
                        subscription.connection(scripted_init());
                        subscription.connection(MonitorConnEvent::Disconnected);
                        subscription.connection(scripted_peer());
                        reconnected.notify_one();
                        refuse.notified().await;
                    }
                    subscription.connection(MonitorConnEvent::Disconnected);
                    Err(epics_pva_rs::PvaError::RemoteError(denied))
                })
            }
        };
        let delays = Backoff {
            floor: Duration::from_millis(1),
            max: Duration::from_millis(1),
        };
        let entry = scripted_entry_delayed(&cache, "US:RESTARTED", delays, start).await;
        reconnected.notified().await;
        let waiting = entry
            .fanout
            .attach(|subscribers, state| entry.register(subscribers, state, TEST_QUEUE_SIZE, Some))
            .expect("the entry takes monitors");
        refuse.notify_one();
        assert_eq!(
            answer_of(&entry, waiting.waiting.unwrap())
                .await
                .map_err(|error| error.wire_status()),
            Err(denied),
            "with the upstream's own error"
        );
        assert!(entry.fanout.refused());
        assert_eq!(opens.load(Ordering::Relaxed), 2);
    }

    /// The name of a setup's state, for a transition table.
    fn state_of(setup: &Setup) -> &'static str {
        match setup {
            Setup::Pending { .. } => "Pending",
            Setup::Initialized(_) => "Initialized",
            Setup::Interrupted(_) => "Interrupted",
            Setup::Retrying {
                race: Race::Unspent { .. },
                ..
            } => "Retrying",
            Setup::Retrying {
                race: Race::Spent { .. },
                ..
            } => "Retrying raced",
            Setup::Refused(_) => "Refused",
        }
    }

    /// A cycle whose INIT carried a double.
    fn double_cycle() -> Cycle {
        Cycle::new(Arc::new(FieldDesc::Scalar(ScalarType::Double)))
    }

    /// Every setup state, by its [`state_of`] name, an unanswered one on
    /// circuit 0.
    fn every_state() -> Vec<Setup> {
        let failed = finished_before_starting;
        let on = Some(CircuitId(0));
        vec![
            Setup::Pending { on },
            Setup::Initialized(double_cycle()),
            Setup::Interrupted(double_cycle()),
            Setup::Retrying {
                error: failed(),
                race: Race::Unspent { on },
            },
            Setup::Retrying {
                error: failed(),
                race: Race::Spent { on },
            },
            Setup::Refused(failed()),
        ]
    }

    /// [`Setup::step`], every state by every input: a departure stops the
    /// serving; a connection on another circuit than the one a race was
    /// spent on renews it; an accepted INIT starts a cycle; a fatal end
    /// refuses; an accepted cycle's end leaves the next unanswered, keeping
    /// its error if it ended in an outage; a loss is retried with the race
    /// budget renewed; the upstream's refusal of an unanswered INIT refuses,
    /// but for a pvxs unanswered setup, retried once per circuit.
    #[test]
    fn every_input_moves_the_setup_by_the_table() {
        use epics_pva_rs::proto::Status;
        let same = || SetupInput::Connected(CircuitId(0));
        let other = || SetupInput::Connected(CircuitId(1));
        let disconnected = || SetupInput::Disconnected;
        let initialized =
            || SetupInput::Initialized(Arc::new(FieldDesc::Scalar(ScalarType::Double)));
        let lost = || SetupInput::Ended(UpstreamEnd::Lost(finished_before_starting()));
        let raced = || {
            SetupInput::Ended(UpstreamEnd::Refused(OpError::remote(Status::error(
                "Monitor Create implied error",
            ))))
        };
        let declined = || {
            SetupInput::Ended(UpstreamEnd::Refused(OpError::remote(Status::error(
                "denied",
            ))))
        };
        let fatal = || {
            SetupInput::Ended(UpstreamEnd::of(epics_pva_rs::PvaError::Protocol(
                "context closed".into(),
            )))
        };
        let (pending, init, broken) = ("Pending", "Initialized", "Interrupted");
        let (retry, raced_, refused) = ("Retrying", "Retrying raced", "Refused");
        let table = [
            (
                pending,
                [
                    pending, pending, pending, init, retry, raced_, refused, refused,
                ],
            ),
            (
                init,
                [init, init, broken, init, pending, pending, pending, refused],
            ),
            (
                broken,
                [broken, broken, broken, init, retry, retry, retry, refused],
            ),
            (
                retry,
                [retry, retry, retry, init, retry, raced_, refused, refused],
            ),
            (
                raced_,
                [
                    raced_, retry, raced_, init, retry, refused, refused, refused,
                ],
            ),
            (refused, [refused; 8]),
        ];
        let inputs: [(&str, fn() -> SetupInput); 8] = [
            ("connected on the same circuit", same),
            ("connected on another circuit", other),
            ("disconnected", disconnected),
            ("initialized", initialized),
            ("lost", lost),
            ("raced", raced),
            ("declined", declined),
            ("fatal", fatal),
        ];
        for (i, (input, make)) in inputs.iter().enumerate() {
            for (setup, (state, next)) in every_state().into_iter().zip(table) {
                assert_eq!(state_of(&setup), state);
                let (setup, _) = setup.step(make());
                assert_eq!(state_of(&setup), next[i], "{state} on {input}");
            }
        }
    }

    /// [`UpstreamEnd::of`] takes the upstream's status for a refusal, its
    /// client's own failure to open the subscription for a fatal end, and
    /// every failure to reach or keep the upstream for a loss.
    #[test]
    fn an_end_is_classed_by_its_error() {
        use epics_pva_rs::PvaError as E;
        let class = |error: E| match UpstreamEnd::of(error) {
            UpstreamEnd::Refused(_) => "refused",
            UpstreamEnd::Lost(_) => "lost",
            UpstreamEnd::Fatal(_) => "fatal",
        };
        let io = || std::io::Error::from(std::io::ErrorKind::ConnectionReset);
        let cases = [
            (
                E::RemoteError(epics_pva_rs::proto::Status::error("denied")),
                "refused",
            ),
            (E::Io(io()), "lost"),
            (E::Timeout, "lost"),
            (E::Interrupted, "lost"),
            (E::ChannelNotFound("X".into()), "lost"),
            (E::ResourceExhausted("sockets".into()), "fatal"),
            (E::ConnectionRefused, "lost"),
            (E::Decode("short".into()), "lost"),
            (E::Disconnected, "lost"),
            (E::Finished, "lost"),
            (E::Connected, "lost"),
            (E::Protocol("context closed".into()), "fatal"),
            (E::InvalidValue("empty channel name".into()), "fatal"),
        ];
        for (error, want) in cases {
            let shown = error.to_string();
            assert_eq!(class(error), want, "{shown}");
        }
    }

    /// A lookup that waited through an outage is refused, once its wait
    /// ends, with the upstream's refusal of the reconnect's INIT, not with a
    /// timeout, and the next subscription is still opened.
    #[test]
    fn an_outage_ended_by_a_refusal_refuses_its_waiters_with_it() {
        use epics_pva_rs::proto::Status;
        let fanout = Fanout::new(Arc::default());
        let sub = fanout.open_subscription();
        let double = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        fanout.step(sub, SetupInput::Initialized(double));
        fanout.step(sub, SetupInput::Disconnected);
        fanout.step(
            sub,
            SetupInput::Ended(UpstreamEnd::Refused(OpError::remote(Status::error(
                "denied",
            )))),
        );
        let refusal = fanout.refusal().expect("the waiters are refused with it");
        assert!(refusal.to_string().contains("denied"), "{refusal}");
        assert!(
            !fanout.refused(),
            "the fan-out refused the next subscription"
        );
    }

    /// An INIT of a subscription no longer live is not accepted, so it
    /// starts no serving time for the resubscribe backoff
    /// ([`resubscribe_backoff`]).
    #[test]
    fn a_stale_init_marks_no_acceptance() {
        let fanout = Arc::new(Fanout::unmarked(Arc::new(Rights::default())));
        let of = |sub| UpstreamSubscription {
            fanout: fanout.clone(),
            sub,
            pv_name: "X".into(),
            restart: Arc::new(Notify::new()),
            accepted: Arc::new(std::sync::OnceLock::new()),
        };
        let init = || MonitorConnEvent::Initialized {
            introspection: Arc::new(FieldDesc::Scalar(ScalarType::Double)),
        };
        let stale = of(fanout.open_subscription());
        fanout.step(
            stale.sub,
            SetupInput::Ended(UpstreamEnd::Lost(finished_before_starting())),
        );
        let live = of(fanout.open_subscription());
        stale.connection(init());
        assert!(stale.accepted.get().is_none());
        live.connection(init());
        assert!(live.accepted.get().is_some());
    }

    /// [`UpstreamEnd::ended`] takes a handle's error end, a NULL type
    /// included, for the upstream's answer, and its clean end for the
    /// channel's loss, named as such.
    #[test]
    fn a_handle_end_is_classed_by_its_termination() {
        use epics_pva_rs::PvaError as E;
        let shown = |end: UpstreamEnd| match end {
            UpstreamEnd::Refused(error) => format!("refused {}", error.message),
            UpstreamEnd::Lost(error) => format!("lost {}", error.message),
            UpstreamEnd::Fatal(error) => format!("fatal {}", error.message),
        };
        let null = E::Protocol("MONITOR: a NULL type in a successful reply".into());
        let cases = [
            (
                MonitorTermination::Failed(E::RemoteError(epics_pva_rs::proto::Status::error(
                    "denied",
                ))),
                "refused denied",
            ),
            (
                MonitorTermination::Failed(null),
                "refused protocol error: MONITOR: a NULL type in a successful reply",
            ),
            (MonitorTermination::Ended, "lost channel disconnected"),
        ];
        for (termination, want) in cases {
            assert_eq!(shown(UpstreamEnd::ended(termination)), want);
        }
    }

    /// A subscription its own client refuses to open, its context closed,
    /// refuses the monitor waiting on it at once, with that error, and opens
    /// no other.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_start_the_client_rejects_refuses_at_once() {
        let cache = scripted_cache();
        let opens = Arc::new(AtomicUsize::new(0));
        let release = Arc::new(Notify::new());
        let start = {
            let (opens, release) = (opens.clone(), release.clone());
            move |_: UpstreamSubscription| -> Opened {
                opens.fetch_add(1, Ordering::Relaxed);
                let release = release.clone();
                Box::pin(async move {
                    release.notified().await;
                    Err(epics_pva_rs::PvaError::Protocol("context closed".into()))
                })
            }
        };
        let delays = Backoff {
            floor: Duration::from_millis(1),
            max: Duration::from_millis(1),
        };
        let entry = scripted_entry_delayed(&cache, "US:CLOSED", delays, start).await;
        let waiting = entry
            .fanout
            .attach(|subscribers, state| entry.register(subscribers, state, TEST_QUEUE_SIZE, Some))
            .expect("the entry takes monitors");
        release.notify_one();
        let refusal = answer_of(&entry, waiting.waiting.unwrap())
            .await
            .expect_err("the client's rejection refuses the monitor");
        assert!(refusal.to_string().contains("context closed"), "{refusal}");
        assert!(entry.fanout.refused());
        assert_eq!(opens.load(Ordering::Relaxed), 1);
    }

    /// A pvxs unanswered setup after a loss that followed one already
    /// retried, as a restarted upstream's, is retried again: each connection
    /// gets its own retry.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_race_after_an_outage_is_retried_again() {
        use epics_pva_rs::proto::Status;
        let cache = scripted_cache();
        let opens = Arc::new(AtomicUsize::new(0));
        let release = Arc::new(Notify::new());
        let start = {
            let (opens, release) = (opens.clone(), release.clone());
            move |subscription: UpstreamSubscription| -> Opened {
                let open = opens.fetch_add(1, Ordering::Relaxed);
                let release = release.clone();
                Box::pin(async move {
                    if open == 0 {
                        release.notified().await;
                    }
                    match open {
                        0 | 2 => Err(epics_pva_rs::PvaError::RemoteError(Status::error(
                            UNANSWERED,
                        ))),
                        1 => Err(epics_pva_rs::PvaError::Disconnected),
                        _ => {
                            subscription.connection(scripted_init());
                            std::future::pending().await
                        }
                    }
                })
            }
        };
        let delays = Backoff {
            floor: Duration::from_millis(1),
            max: Duration::from_millis(1),
        };
        let entry = scripted_entry_delayed(&cache, "US:RESTARTED", delays, start).await;
        let waiting = entry
            .fanout
            .attach(|subscribers, state| entry.register(subscribers, state, TEST_QUEUE_SIZE, Some))
            .expect("the entry takes monitors");
        release.notify_one();
        assert!(
            answer_of(&entry, waiting.waiting.unwrap()).await.is_ok(),
            "by the fourth subscription's INIT"
        );
        assert_eq!(opens.load(Ordering::Relaxed), 4);
    }

    /// [`Setup::resubscribe_at`], every state: none once refused, else at
    /// the backoff's end, or by the owed middle of a wait if that is sooner.
    #[test]
    fn the_next_subscription_waits_the_backoff_but_once_refused() {
        let after = |secs| {
            epics_base_rs::runtime::time::deadline_after(Instant::now(), Duration::from_secs(secs))
        };
        let (soon, backed_off) = (after(1), after(8));
        for setup in every_state() {
            let open = |at| match setup {
                Setup::Refused(_) => None,
                _ => Some(at),
            };
            let state = state_of(&setup);
            assert_eq!(
                setup.resubscribe_at(backed_off, None),
                open(backed_off),
                "{state}"
            );
            assert_eq!(
                setup.resubscribe_at(backed_off, Some(soon)),
                open(soon),
                "{state}"
            );
            assert_eq!(
                setup.resubscribe_at(soon, Some(backed_off)),
                open(soon),
                "{state}"
            );
        }
    }

    /// The connection events of the live subscription move its setup through
    /// [`Fanout::step`]: a departure interrupts an accepted cycle and keeps
    /// it interrupted through a reconnect, an accepted INIT starts a cycle
    /// from any of them, and neither event moves an unanswered setup.
    #[test]
    fn connection_events_move_the_setup() {
        let fanout = Fanout::new(Arc::default());
        let sub = fanout.open_subscription();
        let state = || state_of(&fanout.state.read().setup);
        let initialized =
            || SetupInput::Initialized(Arc::new(FieldDesc::Scalar(ScalarType::Double)));
        let steps: [(fn() -> SetupInput, &str); 9] = [
            (|| SetupInput::Connected(CircuitId(0)), "Pending"),
            (|| SetupInput::Disconnected, "Pending"),
            (initialized, "Initialized"),
            (|| SetupInput::Connected(CircuitId(0)), "Initialized"),
            (|| SetupInput::Disconnected, "Interrupted"),
            (|| SetupInput::Disconnected, "Interrupted"),
            (|| SetupInput::Connected(CircuitId(0)), "Interrupted"),
            (|| SetupInput::Disconnected, "Interrupted"),
            (initialized, "Initialized"),
        ];
        for (i, (input, want)) in steps.into_iter().enumerate() {
            fanout.step(sub, input());
            assert_eq!(state(), want, "after step {i}");
        }
    }

    /// A monitor answered by the next subscription's INIT after an end takes
    /// that subscription's frames whatever the ended one's type: nothing of
    /// a subscription outlives its end.
    #[test]
    fn a_monitor_answered_after_an_end_takes_the_next_subscriptions_type() {
        let fanout = Fanout::new(Arc::default());
        let double = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        let int = Arc::new(FieldDesc::Scalar(ScalarType::Int));
        let ended = fanout.open_subscription();
        fanout.step(ended, SetupInput::Initialized(double.clone()));
        assert_eq!(
            fanout.publish(
                ended,
                &double,
                double_frame(&double, 1.0),
                ByteOrder::Little
            ),
            Published::Folded
        );
        fanout.step(
            ended,
            SetupInput::Ended(UpstreamEnd::Lost(finished_before_starting())),
        );

        let next = fanout.open_subscription();
        fanout.step(next, SetupInput::Initialized(int.clone()));
        let mut raw = fanout.subscribe_raw().updates;
        let mut decoded = fanout.subscribe().updates;
        let frame = encode_body(&int, &PvField::Scalar(ScalarValue::Int(7)), &[0]);
        assert_eq!(
            fanout.publish(next, &int, frame.into(), ByteOrder::Little),
            Published::Folded
        );
        assert!(
            matches!(raw.try_recv(), Ok(event) if !event.type_changed),
            "the raw monitor takes the frame, not a boundary"
        );
        assert!(
            matches!(decoded.try_recv(), Ok(update) if !update.type_changed && *update.value == PvField::Scalar(ScalarValue::Int(7))),
            "the decoded monitor takes the value, not a boundary"
        );
    }

    /// A reconnect whose INIT brings another type ends the monitors answered
    /// under the earlier one, in that one's byte order, and the monitors
    /// answered at the reconnect's INIT take its frames.
    #[test]
    fn a_reconnect_retype_ends_only_the_monitors_answered_under_the_earlier_type() {
        let fanout = Fanout::new(Arc::default());
        let double = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        let int = Arc::new(FieldDesc::Scalar(ScalarType::Int));
        let sub = fanout.open_subscription();
        fanout.step(sub, SetupInput::Initialized(double.clone()));
        let mut earlier = fanout.subscribe_raw().updates;
        let mut frame = Vec::new();
        let mut changed = BitSet::new();
        changed.set(0);
        changed.write_into(ByteOrder::Big, &mut frame);
        epics_pva_rs::pvdata::encode::encode_pv_field_with_bitset(
            &PvField::Scalar(ScalarValue::Double(1.0)),
            &double,
            &changed,
            0,
            ByteOrder::Big,
            &mut frame,
        )
        .unwrap();
        assert_eq!(
            fanout.publish(sub, &double, frame.into(), ByteOrder::Big),
            Published::Folded
        );
        assert!(matches!(earlier.try_recv(), Ok(event) if !event.type_changed));

        fanout.step(sub, SetupInput::Disconnected);
        fanout.step(sub, SetupInput::Connected(CircuitId(0)));
        fanout.step(sub, SetupInput::Initialized(int.clone()));
        let mut later = fanout.subscribe_raw().updates;
        let frame = encode_body(&int, &PvField::Scalar(ScalarValue::Int(7)), &[0]);
        assert_eq!(
            fanout.publish(sub, &int, frame.into(), ByteOrder::Little),
            Published::Folded
        );
        assert!(
            matches!(earlier.try_recv(), Ok(event) if event.type_changed && event.byte_order == ByteOrder::Big),
            "the monitor answered under the earlier type ends, in its byte order"
        );
        assert!(
            earlier.try_recv().is_err(),
            "and takes no frame of the new type"
        );
        assert!(
            matches!(later.try_recv(), Ok(event) if !event.type_changed),
            "the monitor answered at the reconnect takes its frame"
        );
    }

    /// Monitors answered in a cycle no frame came in are judged at the
    /// reconnect's INIT against the type that cycle's INIT carried: the
    /// same type takes the reconnect's frames, another ends them, in the
    /// connection's byte order.
    #[test]
    fn a_reconnect_judges_the_monitors_of_a_frameless_cycle_by_its_init() {
        let double = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        let int = Arc::new(FieldDesc::Scalar(ScalarType::Int));
        for (retype, kept) in [(double.clone(), true), (int.clone(), false)] {
            let fanout = Fanout::new(Arc::default());
            let sub = fanout.open_subscription();
            fanout.step(sub, SetupInput::Initialized(double.clone()));
            let mut answered = fanout.subscribe_raw().updates;
            fanout.step(sub, SetupInput::Disconnected);
            fanout.step(sub, SetupInput::Connected(CircuitId(0)));
            fanout.step(sub, SetupInput::Initialized(retype.clone()));
            let value = if kept {
                PvField::Scalar(ScalarValue::Double(1.0))
            } else {
                PvField::Scalar(ScalarValue::Int(1))
            };
            let frame = encode_body(&retype, &value, &[0]);
            assert_eq!(
                fanout.publish(sub, &retype, frame.into(), ByteOrder::Little),
                Published::Folded
            );
            let event = answered.try_recv().expect("the frame or the boundary");
            assert_eq!(event.type_changed, !kept, "kept {kept}");
            if !kept {
                assert!(answered.try_recv().is_err(), "no frame of the new type");
            }
        }
    }

    /// A subscription lost after its INIT was accepted, whose next ends
    /// before its INIT without the upstream declining it, as a connect that
    /// fails while the upstream boots, is subscribed again: a loss never
    /// refuses the monitors that waited out the outage.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_loss_after_an_outage_keeps_retrying() {
        let cache = scripted_cache();
        let opens = Arc::new(AtomicUsize::new(0));
        let fail = Arc::new(Notify::new());
        let start = {
            let (opens, fail) = (opens.clone(), fail.clone());
            move |subscription: UpstreamSubscription| -> Opened {
                let open = opens.fetch_add(1, Ordering::Relaxed);
                let fail = fail.clone();
                Box::pin(async move {
                    subscription.connection(scripted_peer());
                    match open {
                        0 => {
                            subscription.connection(scripted_init());
                            subscription.connection(MonitorConnEvent::Disconnected);
                            fail.notified().await;
                            Err(epics_pva_rs::PvaError::Disconnected)
                        }
                        1 => Err(epics_pva_rs::PvaError::Timeout),
                        _ => {
                            subscription.connection(scripted_init());
                            std::future::pending().await
                        }
                    }
                })
            }
        };
        let delays = Backoff {
            floor: Duration::from_millis(1),
            max: Duration::from_millis(1),
        };
        let entry = scripted_entry_delayed(&cache, "US:BOOTING", delays, start).await;
        interrupted(&entry).await;
        let waiting = entry
            .fanout
            .attach(|subscribers, state| entry.register(subscribers, state, TEST_QUEUE_SIZE, Some))
            .expect("the entry takes monitors");
        fail.notify_one();
        assert!(
            answer_of(&entry, waiting.waiting.unwrap()).await.is_ok(),
            "by the third subscription's INIT"
        );
        assert_eq!(opens.load(Ordering::Relaxed), 3);
    }

    /// An error status ending an accepted stream, which the client reports
    /// as a lost connection before the end, leaves the next subscription
    /// unanswered rather than refusing the fan-out: no INIT went out since
    /// the accepted one.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_error_ending_an_accepted_stream_is_no_refusal() {
        use epics_pva_rs::proto::Status;
        let cache = scripted_cache();
        let opens = Arc::new(AtomicUsize::new(0));
        let fail = Arc::new(Notify::new());
        let start = {
            let (opens, fail) = (opens.clone(), fail.clone());
            move |subscription: UpstreamSubscription| -> Opened {
                let first = opens.fetch_add(1, Ordering::Relaxed) == 0;
                let fail = fail.clone();
                Box::pin(async move {
                    subscription.connection(scripted_peer());
                    subscription.connection(scripted_init());
                    if !first {
                        return std::future::pending().await;
                    }
                    fail.notified().await;
                    subscription.connection(MonitorConnEvent::Disconnected);
                    Err(epics_pva_rs::PvaError::RemoteError(Status::error(
                        "stream failed",
                    )))
                })
            }
        };
        let delays = Backoff {
            floor: Duration::from_millis(1),
            max: Duration::from_millis(1),
        };
        let entry = scripted_entry_delayed(&cache, "US:FAILING", delays, start).await;
        fail.notify_one();
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while opens.load(Ordering::Relaxed) < 2 {
            assert!(Instant::now() < deadline, "the next subscription opens");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert!(!entry.fanout.refused());
    }

    /// Waits until `entry`'s accepted subscription has lost its connection.
    #[cfg(tokio_backend)]
    async fn interrupted(entry: &UpstreamEntry) {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !matches!(entry.fanout.state.read().setup, Setup::Interrupted(_)) {
            assert!(
                Instant::now() < deadline,
                "the subscription loses its connection"
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    /// An accepted subscription ending while its connection is lost is
    /// subscribed again, its waiting monitor answered by the next
    /// subscription's INIT, not refused as finished before starting.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_accepted_subscription_ending_during_an_outage_is_retried() {
        use epics_pva_rs::proto::Status;
        let cache = scripted_cache();
        let opens = Arc::new(AtomicUsize::new(0));
        let end = Arc::new(Notify::new());
        let start = {
            let (opens, end) = (opens.clone(), end.clone());
            move |subscription: UpstreamSubscription| -> Opened {
                let first = opens.fetch_add(1, Ordering::Relaxed) == 0;
                let end = end.clone();
                Box::pin(async move {
                    subscription.connection(scripted_peer());
                    subscription.connection(scripted_init());
                    if !first {
                        return std::future::pending().await;
                    }
                    subscription.connection(MonitorConnEvent::Disconnected);
                    end.notified().await;
                    subscription.connection(MonitorConnEvent::Finished);
                    Err(epics_pva_rs::PvaError::RemoteError(Status::error(
                        "finished",
                    )))
                })
            }
        };
        let delays = Backoff {
            floor: Duration::from_millis(1),
            max: Duration::from_millis(1),
        };
        let entry = scripted_entry_delayed(&cache, "US:OUTAGE", delays, start).await;
        interrupted(&entry).await;
        let waiting = entry
            .fanout
            .attach(|subscribers, state| entry.register(subscribers, state, TEST_QUEUE_SIZE, Some))
            .expect("the entry takes monitors");
        end.notify_one();
        assert!(
            answer_of(&entry, waiting.waiting.unwrap()).await.is_ok(),
            "by the next subscription's INIT"
        );
        assert_eq!(opens.load(Ordering::Relaxed), 2);
    }

    /// A subscription refused on a connection it made after losing its first,
    /// before any INIT of it was accepted, refuses the monitor waiting on it
    /// at once: the reconnect's refusal is the upstream's answer to the
    /// setup, as p4p takes its early error (`pvxs_gw.cpp:697-719`).
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_refusal_after_a_reconnect_before_any_init_is_answered_at_once() {
        use epics_pva_rs::proto::Status;
        let cache = scripted_cache();
        let denied = Status::error("denied");
        let opens = Arc::new(AtomicUsize::new(0));
        let refuse = Arc::new(Notify::new());
        let start = {
            let (opens, denied, refuse) = (opens.clone(), denied.clone(), refuse.clone());
            move |subscription: UpstreamSubscription| -> Opened {
                opens.fetch_add(1, Ordering::Relaxed);
                let (denied, refuse) = (denied.clone(), refuse.clone());
                Box::pin(async move {
                    subscription.connection(scripted_peer());
                    subscription.connection(MonitorConnEvent::Disconnected);
                    subscription.connection(scripted_peer());
                    refuse.notified().await;
                    subscription.connection(MonitorConnEvent::Disconnected);
                    Err(epics_pva_rs::PvaError::RemoteError(denied))
                })
            }
        };
        let entry = scripted_entry(&cache, "US:UNSERVED", start).await;
        let waiting = entry
            .fanout
            .attach(|subscribers, state| entry.register(subscribers, state, TEST_QUEUE_SIZE, Some))
            .expect("the entry takes monitors");
        refuse.notify_one();
        assert_eq!(
            answer_of(&entry, waiting.waiting.unwrap())
                .await
                .map_err(|error| error.wire_status()),
            Err(denied),
            "with the upstream's own error"
        );
        assert!(entry.fanout.refused());
        assert_eq!(opens.load(Ordering::Relaxed), 1);
    }

    /// [`Fanout::next_subscription`] opens by the middle of the earliest
    /// wait no subscription opened for since it started, however short the
    /// wait against the backoff's floor, then by the backoff once one opens
    /// or the lookup stops waiting.
    #[test]
    fn the_next_subscription_opens_by_the_middle_of_the_earliest_owed_wait() {
        let fanout = Fanout::unmarked(Arc::new(Rights::default()));
        fanout.state.write().setup = Setup::Retrying {
            error: finished_before_starting(),
            race: Race::Unspent { on: None },
        };
        let since = Instant::now();
        let after = |millis| {
            epics_base_rs::runtime::time::deadline_after(since, Duration::from_millis(millis))
        };
        let backed_off = epics_base_rs::runtime::time::deadline_after(since, RESUBSCRIBE.floor);
        let middle = |wait: u64| after(wait / 2);
        assert_eq!(fanout.next_subscription(backed_off), Some(backed_off));
        let limited = Wait::Within(Duration::from_millis(200));
        let unlimited = Wait::WhileAwaited(Duration::from_millis(100));
        let short = fanout.start_waiting(limited.owed(since));
        let shorter = fanout.start_waiting(unlimited.owed(since));
        assert_eq!(fanout.next_subscription(backed_off), Some(middle(100)));
        assert_eq!(fanout.stop_waiting(shorter), (1, true));
        assert_eq!(fanout.next_subscription(backed_off), Some(middle(200)));
        fanout.open_subscription();
        assert_eq!(fanout.next_subscription(backed_off), Some(backed_off));
        assert_eq!(fanout.waiting(), 1);
        assert_eq!(fanout.stop_waiting(short), (0, false));
    }

    /// A monitor waiting on an upstream monitor is answered by its accepted
    /// INIT, however soon the subscription delivers and ends after it, as p4p
    /// connects its setups in `onInit` before the subscription's events
    /// (`pvxs_gw.cpp:737-756`): it gets the event, then the end (MONITOR
    /// FINISH), as p4p finishes its controls (`:626-641`).
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_waiting_monitor_is_answered_by_the_init_however_soon_the_end_follows() {
        use epics_pva_rs::proto::Status;
        use fact_budget::FACT_BUDGET;
        let desc = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        let cache = scripted_cache();
        let release = Arc::new(Notify::new());
        let frame_desc = desc.clone();
        let entry = scripted_entry(
            &cache,
            "US:QUICK",
            scripted_start(
                release.clone(),
                move |subscription| {
                    subscription.connection(scripted_init());
                    subscription.frame(
                        &frame_desc,
                        double_frame(&frame_desc, 1.0),
                        ByteOrder::Little,
                    );
                    subscription.connection(MonitorConnEvent::Finished);
                },
                Status::error("unused"),
            ),
        )
        .await;

        let mut waiting =
            Box::pin(cache.subscribe_raw("US:QUICK", None, FACT_BUDGET, TEST_QUEUE_SIZE));
        assert!(still_pending(&mut waiting).await);
        release.notify_one();
        let Subscribed {
            seed,
            updates: mut monitor,
            ..
        } = tokio::time::timeout(FACT_BUDGET, waiting)
            .await
            .expect("the waiting monitor is answered")
            .expect("the accepted INIT answers it");
        assert!(seed.is_none(), "it registered before any value");
        let Some(event) = monitor.recv().await else {
            panic!("the event reaches the monitor");
        };
        assert_eq!(event.body_bytes, double_frame(&desc, 1.0));
        let Some(end) = monitor.recv().await else {
            panic!("the end reaches the monitor");
        };
        assert!(end.type_changed, "the subscription's end is its boundary");
        assert!(
            entry.fanout.refusal().is_none(),
            "an accepted subscription leaves no refusal"
        );
    }

    /// A monitor on an accepted subscription ends when the subscription ends
    /// unanswered after a lost connection, whose reopened INIT the upstream
    /// refuses: the refusal never leaves an answered monitor waiting, and
    /// leaves the next subscription to answer, the departure ahead of it
    /// having interrupted the cycle.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_refusal_ends_the_monitors_attached_before_it() {
        use epics_pva_rs::proto::Status;
        use fact_budget::FACT_BUDGET;
        let desc = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        let cache = scripted_cache();
        let release = Arc::new(Notify::new());
        let refusal = Status::error("refused on reconnect");
        let frame_desc = desc.clone();
        let entry = scripted_entry(
            &cache,
            "US:LOST",
            scripted_start(
                release.clone(),
                move |subscription| {
                    subscription.connection(scripted_peer());
                    subscription.connection(scripted_init());
                    subscription.frame(
                        &frame_desc,
                        double_frame(&frame_desc, 1.0),
                        ByteOrder::Little,
                    );
                    subscription.connection(MonitorConnEvent::Disconnected);
                    subscription.connection(scripted_peer());
                    subscription.connection(MonitorConnEvent::Disconnected);
                },
                refusal.clone(),
            ),
        )
        .await;

        let mut waiting =
            Box::pin(cache.subscribe_raw("US:LOST", None, FACT_BUDGET, TEST_QUEUE_SIZE));
        assert!(still_pending(&mut waiting).await);
        release.notify_one();
        let Subscribed {
            updates: mut monitor,
            ..
        } = tokio::time::timeout(FACT_BUDGET, waiting)
            .await
            .expect("the waiting monitor is answered")
            .expect("the accepted INIT answers it");
        let Some(event) = monitor.recv().await else {
            panic!("the event reaches the monitor");
        };
        assert!(!event.type_changed);
        let end = tokio::time::timeout(FACT_BUDGET, monitor.recv())
            .await
            .expect("the refusal ends the monitor");
        assert!(
            matches!(end, Some(end) if end.type_changed),
            "the refusal is the monitor's boundary"
        );
        assert!(
            !entry.fanout.refused(),
            "an interrupted cycle's refusal refuses nothing"
        );
    }

    /// How [`CountedUpstream`] answers a monitor's INIT.
    #[cfg(tokio_backend)]
    enum UpstreamOpen {
        /// Accepts every monitor.
        Accept,
        /// Refuses the first monitor and accepts the others.
        RefuseFirst,
        /// Answers the first monitor as a pvxs server answers a setup its
        /// source did not answer, and accepts the others.
        UnansweredFirst,
        /// Accepts each once `release` is pulsed.
        AfterRelease(Arc<Notify>),
    }

    /// An upstream serving `US:COUNTED` that counts the monitors it opens.
    #[cfg(tokio_backend)]
    struct CountedUpstream {
        open: UpstreamOpen,
        opens: Arc<AtomicUsize>,
        streams: parking_lot::Mutex<Vec<epics_base_rs::runtime::sync::mpsc::Sender<MonitorUpdate>>>,
    }

    #[cfg(tokio_backend)]
    impl epics_pva_rs::server_native::ChannelSource for CountedUpstream {
        fn list_pvs(&self) -> Vec<epics_base_rs::types::RecordName> {
            vec!["US:COUNTED".into()]
        }
        async fn has_pv(&self, name: &[u8]) -> bool {
            name == b"US:COUNTED"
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
        async fn subscribe(
            &self,
            _: &[u8],
        ) -> Option<epics_pva_rs::server_native::MonitorStream<PvField>> {
            None
        }
        async fn subscribe_seeded(
            &self,
            _: epics_pva_rs::server_native::source::AccessChecked,
            _: epics_pva_rs::server_native::source::ChannelContext,
            _: epics_pva_rs::server_native::MonitorOptions,
        ) -> epics_pva_rs::server_native::source::MonitorOpen<MonitorUpdate> {
            let first = self.opens.fetch_add(1, Ordering::Relaxed) == 0;
            match &self.open {
                UpstreamOpen::RefuseFirst if first => {
                    return Err(OpError::remote(epics_pva_rs::proto::Status::error(
                        "first monitor refused",
                    )));
                }
                UpstreamOpen::UnansweredFirst if first => {
                    return Err(OpError::remote(epics_pva_rs::proto::Status::error(
                        UNANSWERED,
                    )));
                }
                UpstreamOpen::Accept
                | UpstreamOpen::RefuseFirst
                | UpstreamOpen::UnansweredFirst => {}
                UpstreamOpen::AfterRelease(release) => release.notified().await,
            }
            let (tx, rx) = epics_base_rs::runtime::sync::mpsc::channel(4);
            self.streams.lock().push(tx);
            Ok(Some(
                epics_pva_rs::server_native::source::SubscriptionSeed {
                    initial: Some(SourceRead::from(PvField::Scalar(ScalarValue::Double(1.0)))),
                    updates: rx.into(),
                    on_start: None,
                    rights: epics_pva_rs::server_native::source::RightsChanges::Polled,
                    judge: None,
                },
            ))
        }
    }

    /// A cache on a [`CountedUpstream`] answering with `open`.
    #[cfg(tokio_backend)]
    fn counted_cache(
        open: UpstreamOpen,
        opens: Arc<AtomicUsize>,
    ) -> (Arc<ChannelCache>, epics_pva_rs::server_native::PvaServer) {
        counted_cache_of(open, opens, DEFAULT_MAX_ENTRIES)
    }

    #[cfg(tokio_backend)]
    fn counted_cache_of(
        open: UpstreamOpen,
        opens: Arc<AtomicUsize>,
        max_entries: usize,
    ) -> (Arc<ChannelCache>, epics_pva_rs::server_native::PvaServer) {
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig};
        let source = CountedUpstream {
            open,
            opens,
            streams: parking_lot::Mutex::default(),
        };
        let server = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).unwrap();
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let cache = ChannelCache::with_max_entries(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(Duration::from_secs(60)).unwrap(),
            max_entries,
        );
        (cache, server)
    }

    /// `US:COUNTED` asked for under the `n`th of a client's pvRequests.
    #[cfg(tokio_backend)]
    async fn counted_monitor(cache: &ChannelCache, n: usize) -> Subscribed<MonitorUpdate> {
        cache
            .subscribe(
                "US:COUNTED",
                Some(&nth_request(n)),
                fact_budget::FACT_BUDGET,
                TEST_QUEUE_SIZE,
                Some,
            )
            .await
            .unwrap_or_else(|error| panic!("monitor {n}: {error}"))
    }

    #[cfg(tokio_backend)]
    fn nth_request(n: usize) -> PvRequest {
        epics_pva_rs::pv_request::PvRequestExpr::parse(&format!("record[made=up{n}]"))
            .unwrap()
            .to_pv_field()
            .into()
    }

    #[cfg(tokio_backend)]
    async fn upstream_monitors(cache: &ChannelCache) -> usize {
        let status = cache.entry_status(usize::MAX).await;
        status.entries.iter().map(|entry| entry.subscriptions).sum()
    }

    /// Monitors and lookups that come and go under ever new pvRequests leave
    /// no more upstream monitors behind than the cache's limit, the last ones
    /// used, and a client returning to one of those shares it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn idle_upstream_monitors_stay_within_the_cache_limit() {
        let opens = Arc::new(AtomicUsize::new(0));
        let (cache, _server) = counted_cache_of(UpstreamOpen::Accept, opens.clone(), 2);
        for n in 0..2 {
            drop(counted_monitor(&cache, n).await);
        }
        assert_eq!(upstream_monitors(&cache).await, 2, "at the limit");
        drop(counted_monitor(&cache, 0).await);
        assert_eq!(opens.load(Ordering::Relaxed), 2, "0 was not reused");
        drop(counted_monitor(&cache, 2).await);
        assert_eq!(upstream_monitors(&cache).await, 2, "one past the limit");
        drop(counted_monitor(&cache, 0).await);
        assert_eq!(opens.load(Ordering::Relaxed), 3, "0 went before 1");
        for n in 3..6 {
            cache
                .lookup_with_request(
                    "US:COUNTED",
                    Some(&nth_request(n)),
                    fact_budget::FACT_BUDGET,
                )
                .await
                .unwrap();
        }
        assert_eq!(upstream_monitors(&cache).await, 2, "after lookups");
        assert_eq!(cache.entry_count().await, 1);
    }

    /// A monitor a client still reads is not one of the idle ones: it keeps
    /// its upstream monitor however many others come and go.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_read_upstream_monitor_outlasts_the_idle_limit() {
        let opens = Arc::new(AtomicUsize::new(0));
        let (cache, _server) = counted_cache_of(UpstreamOpen::Accept, opens.clone(), 1);
        drop(counted_monitor(&cache, 0).await);
        let read = counted_monitor(&cache, 0).await;
        let shared = counted_monitor(&cache, 0).await;
        drop(shared);
        for n in 1..4 {
            drop(counted_monitor(&cache, n).await);
        }
        assert_eq!(
            upstream_monitors(&cache).await,
            2,
            "the read one and an idle"
        );
        assert_eq!(opens.load(Ordering::Relaxed), 4);
        drop(counted_monitor(&cache, 0).await);
        assert_eq!(opens.load(Ordering::Relaxed), 4, "the read one was closed");
        drop(read);
        assert_eq!(upstream_monitors(&cache).await, 1);
    }

    /// A lookup refused by its own entry leaves the entry another lookup
    /// replaced it with: that one stays cached, and the next monitor shares
    /// its upstream monitor rather than opening another.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_refused_lookup_leaves_the_entry_that_replaced_its_own() {
        use fact_budget::FACT_BUDGET;
        let opens = Arc::new(AtomicUsize::new(0));
        let (cache, _server) = counted_cache(UpstreamOpen::RefuseFirst, opens.clone());
        let mut refused =
            Box::pin(cache.subscribe_raw("US:COUNTED", None, FACT_BUDGET, TEST_QUEUE_SIZE));
        assert!(still_pending(&mut refused).await);
        let first = cache
            .peek("US:COUNTED")
            .await
            .expect("the refused lookup's entry");
        tokio::time::timeout(FACT_BUDGET, async {
            while !first.fanout.refused() {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the upstream refuses the first monitor");

        let _replacing = cache
            .subscribe_raw("US:COUNTED", None, FACT_BUDGET, TEST_QUEUE_SIZE)
            .await
            .expect("the next monitor opens an upstream monitor of its own");
        let replacing = cache.peek("US:COUNTED").await.expect("its entry");
        assert!(!Arc::ptr_eq(&replacing, &first));
        assert!(matches!(refused.await, Err(GwError::UpstreamSetup(_))));
        let cached = cache
            .peek("US:COUNTED")
            .await
            .expect("the replacement stays cached");
        assert!(Arc::ptr_eq(&cached, &replacing));

        let _sharing = cache
            .subscribe_raw("US:COUNTED", None, FACT_BUDGET, TEST_QUEUE_SIZE)
            .await
            .expect("a third monitor is answered");
        assert_eq!(replacing.subscriber_count(), 2, "the third shares it");
        assert_eq!(opens.load(Ordering::Relaxed), 2);
    }

    /// A monitor waiting on an upstream monitor whose first INIT a pvxs
    /// upstream answers as a setup its source did not answer is answered by
    /// the subscription after it and gets the upstream's values, and the next
    /// monitor shares that upstream monitor. A pvxs server answers so an INIT
    /// it accepted when a full TX buffer defers the reply past
    /// `~ServerMonitorSetup` (`servermon.cpp:121-131`, `:393-395`).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_monitor_waiting_through_a_refused_init_is_answered_by_the_next() {
        use fact_budget::FACT_BUDGET;
        let opens = Arc::new(AtomicUsize::new(0));
        let (cache, _server) = counted_cache(UpstreamOpen::UnansweredFirst, opens.clone());
        let Subscribed {
            seed,
            updates: mut first,
            ..
        } = tokio::time::timeout(
            FACT_BUDGET,
            cache.subscribe_raw("US:COUNTED", None, FACT_BUDGET, TEST_QUEUE_SIZE),
        )
        .await
        .expect("the waiting monitor is answered")
        .expect("by the subscription after the refused one");
        assert_eq!(opens.load(Ordering::Relaxed), 2);
        assert!(seed.is_none(), "it registered before any value");
        let event = tokio::time::timeout(FACT_BUDGET, first.recv())
            .await
            .expect("the upstream's value reaches it")
            .expect("its queue stays open");
        assert!(!event.type_changed, "no boundary precedes its first value");

        let entry = cache.peek("US:COUNTED").await.expect("its entry");
        let _sharing = cache
            .subscribe_raw("US:COUNTED", None, FACT_BUDGET, TEST_QUEUE_SIZE)
            .await
            .expect("the next monitor is answered");
        assert_eq!(entry.subscriber_count(), 2, "the next monitor shares it");
        assert_eq!(opens.load(Ordering::Relaxed), 2);
    }

    /// A monitor's lookup that times out leaves the entry a prefetch, which
    /// holds no subscription, still waits on: the prefetch is answered on it,
    /// it stays cached, and the next monitor shares its upstream monitor.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_timed_out_lookup_leaves_the_entry_a_prefetch_waits_on() {
        use fact_budget::FACT_BUDGET;
        let opens = Arc::new(AtomicUsize::new(0));
        let release = Arc::new(Notify::new());
        let (cache, _server) =
            counted_cache(UpstreamOpen::AfterRelease(release.clone()), opens.clone());
        let impatient = cache.subscribe_raw(
            "US:COUNTED",
            None,
            Duration::from_millis(50),
            TEST_QUEUE_SIZE,
        );
        let mut impatient = Box::pin(impatient);
        assert!(still_pending(&mut impatient).await);
        let mut prefetch = Box::pin(cache.lookup("US:COUNTED", FACT_BUDGET));
        assert!(still_pending(&mut prefetch).await);
        assert!(matches!(impatient.await, Err(GwError::UpstreamTimeout(_))));
        let entry = cache
            .peek("US:COUNTED")
            .await
            .expect("the entry a prefetch waits on stays cached");

        release.notify_one();
        let answered = tokio::time::timeout(FACT_BUDGET, prefetch)
            .await
            .expect("the prefetch is answered")
            .expect("on the entry it waited on");
        assert!(Arc::ptr_eq(&answered, &entry));
        let _sharing = cache
            .subscribe_raw("US:COUNTED", None, FACT_BUDGET, TEST_QUEUE_SIZE)
            .await
            .expect("the next monitor is answered");
        assert_eq!(entry.subscriber_count(), 1, "the next monitor shares it");
        assert_eq!(opens.load(Ordering::Relaxed), 1);
    }

    /// An upstream that refuses a monitor's request at INIT fails it before its
    /// first frame: the downstream monitor waiting on it gets the upstream's
    /// refusal, and the next one asking the same starts it anew rather than
    /// reusing the failed one.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_upstream_refusing_the_request_answers_the_waiting_monitor() {
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
        use fact_budget::FACT_BUDGET;
        let pv = SharedPV::new();
        pv.open(
            FieldDesc::Scalar(ScalarType::Double),
            PvField::Scalar(ScalarValue::Double(4.0)),
        )
        .unwrap();
        let upstream = SharedSource::new();
        upstream.add("US:FILTER", pv.clone());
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
        let refused = epics_pva_rs::pv_request::PvRequestExpr::parse("record[_filter=notjson]")
            .unwrap()
            .to_pv_field()
            .into();
        let mut failed = Vec::new();
        for _ in 0..2 {
            match tokio::time::timeout(
                FACT_BUDGET,
                cache.lookup_with_request("US:FILTER", Some(&refused), FACT_BUDGET),
            )
            .await
            {
                Ok(Err(GwError::UpstreamSetup(error))) => failed.push(error),
                Ok(Err(other)) => panic!("the waiting monitor got {other}"),
                Ok(Ok(_)) => panic!("the waiting monitor got a value"),
                Err(_) => panic!("the waiting monitor was not answered"),
            }
        }
        assert!(
            failed[0]
                .wire_status()
                .message()
                .is_some_and(|m| m.starts_with("invalid channel filter")),
            "the upstream's refusal: {:?}",
            failed[0]
        );
        assert_eq!(failed[0], failed[1], "each ask is refused by the upstream");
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
        let mut state = EntryState {
            setup: Setup::Initialized(Cycle::new(desc.clone())),
            ..EntryState::default()
        };

        // No upstream event yet: pva2pva's `!havedata` — no seed element at
        // all, so the downstream monitor's first frame is the first update.
        assert!(monitor_seed(&state).is_none());

        // First event marks only `a`. The seed still declares the whole
        // structure: pva2pva sets the root bit on the merged element.
        fold(&mut state, &desc, &encode_body(&desc, &full(10, 0), &[1]));
        let seed = monitor_seed(&state).expect("an upstream event ⟹ a seed");
        assert_eq!(seed.value, full(10, 0));
        assert!(
            seed.marked.is_none(),
            "a seed is whole-structure (root bit), not the upstream's marks"
        );

        // A `b` delta merges onto the snapshot; the seed is still whole.
        fold(&mut state, &desc, &encode_body(&desc, &full(0, 20), &[2]));
        let seed = monitor_seed(&state).expect("an upstream event ⟹ a seed");
        assert_eq!(seed.value, full(10, 20));
        assert!(seed.marked.is_none());

        // A root-bit event — the same seed, no special case.
        fold(
            &mut state,
            &desc,
            &encode_body(&desc, &full(1, 2), &[0, 1, 2]),
        );
        let seed = monitor_seed(&state).expect("an upstream event ⟹ a seed");
        assert_eq!(seed.value, full(1, 2));
        assert!(seed.marked.is_none());
    }

    fn parked_entry() -> Arc<UpstreamEntry> {
        let task = crate::test_reactor().spawn(std::future::pending::<()>());
        Arc::new(UpstreamEntry {
            pv_name: "X".into(),
            req_key: pv_request_key(None).unwrap(),
            fanout: Arc::new(Fanout::new(Arc::default())),
            monitor_task: OnceLock::from(AbortOnDrop(task.abort_handle())),
            drop_poke: parking_lot::Mutex::new(false),
        })
    }

    fn publish_double(entry: &UpstreamEntry, cycle: &Arc<FieldDesc>, v: f64) {
        let value = PvField::Scalar(ScalarValue::Double(v));
        let body = bytes::Bytes::from(encode_body(cycle, &value, &[0]));
        let sub = entry.fanout.live_subscription();
        entry.fanout.publish(sub, cycle, body, ByteOrder::Little);
    }

    fn update_double(u: &MonitorUpdate) -> f64 {
        match &*u.value {
            PvField::Scalar(ScalarValue::Double(v)) => *v,
            other => panic!("unexpected value {other:?}"),
        }
    }

    /// A downstream monitor that falls behind squashes into its own queue's
    /// tail and still gets the end after it: the fan-out neither waits on it
    /// nor drops its boundary, and feeds it nothing past the end.
    #[tokio::test]
    async fn a_monitor_behind_squashes_its_tail_and_still_ends() {
        let entry = parked_entry();
        let sub = entry.fanout.open_subscription();
        let cycle = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        entry
            .fanout
            .step(sub, SetupInput::Initialized(cycle.clone()));
        publish_double(&entry, &cycle, 0.0);
        let mut rx = {
            let mut monitors = entry.fanout.publish.lock();
            monitors
                .answered
                .register(&entry.fanout.state.read(), 2, Some)
                .updates
        };
        for i in 1..=10 {
            publish_double(&entry, &cycle, f64::from(i));
        }
        entry.fanout.step(
            entry.fanout.live_subscription(),
            SetupInput::Ended(UpstreamEnd::Lost(finished_before_starting())),
        );
        let got = drain(&mut rx);
        let values: Vec<f64> = got[..2].iter().map(update_double).collect();
        assert_eq!(values, [1.0, 10.0], "the tail holds the newest value");
        assert!(got[2].type_changed, "the end follows the squashed tail");
        assert_eq!(got.len(), 3);
        assert!(
            matches!(rx.try_recv(), Err(TryRecvError::Disconnected)),
            "nothing follows the end"
        );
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
            req_key: pv_request_key(None).unwrap(),
            fanout: Arc::new(Fanout::new(Arc::default())),
            monitor_task: OnceLock::from(AbortOnDrop(task.abort_handle())),
            drop_poke: parking_lot::Mutex::new(false),
        });
        assert_eq!(entry.subscriber_count(), 0);
        let _r1 = entry.subscribe();
        let _r2 = entry.subscribe();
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
                req_key: pv_request_key(None).unwrap(),
                fanout: Arc::new(Fanout::new(Arc::default())),
                monitor_task: OnceLock::from(AbortOnDrop(task.abort_handle())),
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
        let _rx = subbed.subscribe(); // subscribe() also pokes…
        *subbed.drop_poke.lock() = false; // …clear it to prove subscriber-only retention.
        assert_eq!(subbed.subscriber_count(), 1);
        assert!(
            subbed.is_retained(),
            "subscribed entry must survive the cache-full sweep"
        );

        // Waited on by a lookup, poke cleared: retained until its answer.
        let awaited = make(false);
        let now = Instant::now();
        let _waiting = awaited.fanout.start_waiting(now);
        assert!(
            awaited.is_retained(),
            "an entry a lookup waits on must survive the sweeps"
        );
    }

    /// A lost connection revokes the snapshot and ends no subscriber: the
    /// downstream channels' close tells each downstream monitor, and a
    /// boundary would end it for good. The reconnect's frames reach the same
    /// subscribers.
    #[test]
    fn a_lost_connection_revokes_the_snapshot_and_ends_no_subscriber() {
        let fanout = Fanout::new(Arc::default());
        let sub = fanout.open_subscription();
        let desc = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        fanout.step(sub, SetupInput::Initialized(desc.clone()));
        let frame = |v: f64| {
            bytes::Bytes::from(encode_body(
                &desc,
                &PvField::Scalar(ScalarValue::Double(v)),
                &[0],
            ))
        };
        fanout.publish(sub, &desc, frame(1.0), ByteOrder::Little);
        let mut rx = fanout.subscribe().updates;
        let mut rx_raw = fanout.subscribe_raw().updates;

        fanout.step(sub, SetupInput::Disconnected);
        assert!(rx.try_recv().is_err(), "no decoded boundary on a loss");
        assert!(rx_raw.try_recv().is_err(), "no raw boundary on a loss");
        assert!(
            fanout.subscribe().seed.is_none(),
            "nothing is served as live after the loss"
        );
        fanout.step(sub, SetupInput::Connected(CircuitId(0)));
        fanout.step(sub, SetupInput::Initialized(desc.clone()));

        assert_eq!(
            fanout.publish(sub, &desc, frame(2.0), ByteOrder::Little),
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

    /// A reconnect's retype leaves a snapshot under the new descriptor,
    /// served to a subscriber that attaches after it, so the end of the
    /// subscription right after it revokes that snapshot with a boundary in
    /// the retyped upstream's byte order, on BOTH streams: a field-masked /
    /// pipelined downstream monitor rides the decoded one.
    #[test]
    fn an_end_after_a_retype_revokes_the_retyped_snapshot() {
        let fanout = Fanout::new(Arc::default());
        let sub = fanout.open_subscription();
        let double = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        fanout.step(sub, SetupInput::Initialized(double.clone()));
        let byte = Arc::new(FieldDesc::Scalar(ScalarType::Byte));
        let body = |desc: &FieldDesc, v: ScalarValue| {
            bytes::Bytes::from(encode_body(desc, &PvField::Scalar(v), &[0]))
        };
        let first = body(&double, ScalarValue::Double(1.0));
        assert_eq!(
            fanout.publish(sub, &double, first, ByteOrder::Little),
            Published::Folded
        );
        fanout.step(sub, SetupInput::Disconnected);
        fanout.step(sub, SetupInput::Connected(CircuitId(0)));
        fanout.step(sub, SetupInput::Initialized(byte.clone()));
        // One byte under a one-byte bitset reads the same in either order.
        let retyped = body(&byte, ScalarValue::Byte(2));
        assert_eq!(
            fanout.publish(sub, &byte, retyped, ByteOrder::Big),
            Published::Folded
        );
        let Subscribed {
            seed,
            updates: mut rx,
            ..
        } = fanout.subscribe();
        let mut rx_raw = fanout.subscribe_raw().updates;
        assert_eq!(
            seed.map(|s| s.value),
            Some(PvField::Scalar(ScalarValue::Byte(2))),
            "the retyped snapshot is served"
        );

        fanout.step(
            sub,
            SetupInput::Ended(UpstreamEnd::Lost(finished_before_starting())),
        );
        assert!(rx.try_recv().expect("decoded boundary").type_changed);
        let raw = rx_raw.try_recv().expect("raw boundary");
        assert!(raw.type_changed && raw.body_bytes.is_empty());
        assert_eq!(raw.byte_order, ByteOrder::Big);
        assert!(
            fanout.subscribe().seed.is_none(),
            "nothing is served as live after the end"
        );
    }

    /// A subscription ends its subscribers once, whether or not a loss took
    /// its snapshot first, as a remote error after a lost connection does;
    /// later callbacks of it are inert.
    #[test]
    fn a_subscription_ends_once() {
        let fanout = Fanout::new(Arc::default());
        let sub = fanout.open_subscription();
        let mut rx = fanout.subscribe().updates;
        let mut rx_raw = fanout.subscribe_raw().updates;

        fanout.step(sub, SetupInput::Disconnected);
        fanout.step(
            sub,
            SetupInput::Ended(UpstreamEnd::Lost(finished_before_starting())),
        );
        assert!(rx.try_recv().expect("decoded boundary").type_changed);
        assert!(rx_raw.try_recv().expect("raw boundary").type_changed);

        fanout.step(
            sub,
            SetupInput::Ended(UpstreamEnd::Lost(finished_before_starting())),
        );
        assert!(rx.try_recv().is_err(), "a second end sends nothing");
        assert!(rx_raw.try_recv().is_err(), "a second end sends nothing");
        let desc = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        let frame = encode_body(&desc, &PvField::Scalar(ScalarValue::Double(1.0)), &[0]);
        assert_eq!(
            fanout.publish(sub, &desc, frame.into(), ByteOrder::Little),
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
        let (tx, mut closed) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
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
        let (tx, mut closed) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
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

    /// A removed name's channels close before its monitors' queues end, which
    /// on an open channel is a FINISH its client takes for good.
    #[epics_base_rs::epics_test]
    async fn a_removed_names_channels_close_before_its_monitors_end() {
        /// Whether the channel had closed when its monitor's queue ended.
        struct AtEnd {
            closed: parking_lot::Mutex<
                epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<ChannelControl>,
            >,
            first: OnceLock<bool>,
        }
        impl std::task::Wake for AtEnd {
            fn wake(self: Arc<Self>) {
                self.first
                    .get_or_init(|| self.closed.lock().try_recv().is_ok());
            }
        }
        for flush in [true, false] {
            let cache = ChannelCache::new(
                crate::test_reactor(),
                Arc::new(PvaClient::builder().build()),
                Period::new(Duration::from_secs(60)).unwrap(),
            );
            let (tx, closed) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
            cache.insert_test_connection("US:M").await;
            let mut monitor = cache.insert_parked("US:M", Vec::new()).fanout.subscribe();
            cache.attach_downstream("US:M", &ChannelControl::new(1, tx));
            let at_end = Arc::new(AtEnd {
                closed: closed.into(),
                first: OnceLock::new(),
            });
            let waker = Arc::clone(&at_end).into();
            let cx = &mut std::task::Context::from_waker(&waker);
            let mut next = std::pin::pin!(monitor.updates.recv());
            assert!(next.as_mut().poll(cx).is_pending());

            if flush {
                assert_eq!(cache.flush().await, 1);
            } else {
                assert!(cache.drop_entry("US:M").await);
            }
            assert!(matches!(next.poll(cx), std::task::Poll::Ready(None)));
            assert_eq!(at_end.first.get(), Some(&true), "flush: {flush}");
        }
    }

    /// A removed name's entry ends, or its upstream is lost, once a search has
    /// held the name anew: the channels open on the old hold close, and one
    /// open on the new hold goes on until that ends.
    #[epics_base_rs::epics_test]
    async fn a_removed_hold_closes_no_channel_of_the_one_after_it() {
        for lost in [false, true] {
            let cache = ChannelCache::new(
                crate::test_reactor(),
                Arc::new(PvaClient::builder().build()),
                Period::new(Duration::from_secs(60)).unwrap(),
            );
            let (tx, mut closed) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
            let (old, new) = (
                ChannelControl::new(1, tx.clone()),
                ChannelControl::new(2, tx),
            );
            cache.insert_test_connection("US:A").await;
            cache.attach_downstream("US:A", &old);
            let removed = cache.entries.lock().channels.remove("US:A").unwrap();
            cache.insert_test_connection("US:A").await;
            cache.attach_downstream("US:A", &new);
            if lost {
                let link = Arc::clone(&removed.upstream.as_ref().unwrap().link);
                cache.downstream.lose("US:A", &link);
            } else {
                drop(removed);
            }
            assert_eq!(closed.try_recv().ok(), Some(old), "lost: {lost}");
            assert!(closed.try_recv().is_err(), "lost: {lost}");
            assert!(cache.drop_entry("US:A").await);
            assert_eq!(closed.try_recv().ok(), Some(new), "lost: {lost}");
        }
    }

    /// A channel that attaches to a hold as the cleaner takes it away, its
    /// entry kept for a monitor, closes with the hold.
    #[epics_base_rs::epics_test]
    async fn a_channel_attached_to_a_hold_being_swept_closes() {
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        let (tx, mut closed) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let open = ChannelControl::new(1, tx);
        cache.insert_test_connection("US:A").await;
        let _monitor = cache.insert_parked("US:A", Vec::new()).fanout.subscribe();
        cache.cleanup_tick_for_test().await;
        assert_eq!(cache.held_up("US:A"), Some(true), "poked, it outlives one");
        cache.locked(|entries, deferred| {
            cache.sweep(entries, deferred);
            cache.attach_downstream("US:A", &open);
        });
        assert_eq!(cache.names().await, ["US:A"]);
        assert_eq!(cache.held_up("US:A"), None);
        assert_eq!(closed.try_recv().ok(), Some(open));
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
    /// still retrying a refused upstream: its channel stops, the next ask is
    /// refused without opening another, and an admission waiting on it
    /// returns at once instead of waiting out its window.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_hold_ends_once_its_client_is_closed() {
        use epics_pva_rs::pvdata::PvStructure;
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
        use fact_budget::FACT_BUDGET;
        async fn ends(cache: &ChannelCache, pv_name: &str) -> Arc<HoldLink> {
            let (connect, link) = {
                let entries = cache.entries.lock();
                let hold = entries.channels[pv_name].upstream.as_ref().expect("held");
                (Arc::clone(&hold.connect), hold.link.clone())
            };
            let stopped = async {
                loop {
                    match connect.get() {
                        Some(HoldConnect::Open(connect)) => return connect.closed().await,
                        Some(HoldConnect::Failed) => return,
                        None => tokio::task::yield_now().await,
                    }
                }
            };
            tokio::time::timeout(FACT_BUDGET, stopped)
                .await
                .expect("the hold's driver stops with its client");
            let entries = cache.entries.lock();
            assert!(
                !entries.channels[pv_name]
                    .upstream
                    .as_ref()
                    .expect("held")
                    .is_driven()
            );
            link
        }
        async fn opens_no_other(cache: &ChannelCache, pv_name: &str, ended: &Arc<HoldLink>) {
            assert!(
                cache
                    .admit_connection(pv_name, Duration::ZERO)
                    .await
                    .is_err()
            );
            let entries = cache.entries.lock();
            let hold = entries.channels[pv_name].upstream.as_ref().expect("held");
            assert!(
                Arc::ptr_eq(&hold.link, ended),
                "a closed client opened a hold"
            );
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
        cache
            .admit_connection("US:HELD", FACT_BUDGET)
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
        opens_no_other(&cache, "US:HELD", &link).await;
        drop((cache, server));

        let closed = named_port::HeldPort::closed_tcp();
        let refused = std::net::SocketAddr::from(([127, 0, 0, 1], closed.port));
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
        opens_no_other(&cache, "US:REFUSED", &link).await;
    }

    /// An admission waiting on a hold that `:flush` or `:drop` ends goes on to
    /// the next one, so a name its upstream serves is admitted all the same.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn an_admission_outlives_the_hold_it_waits_on() {
        use epics_pva_rs::server_native::{ChannelSource, MonitorStream, OpError};
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig};
        use fact_budget::FACT_BUDGET;
        /// Has every name, once its gate opens.
        struct Gated(tokio::sync::watch::Receiver<bool>);
        impl ChannelSource for Gated {
            fn list_pvs(&self) -> Vec<epics_base_rs::types::RecordName> {
                Vec::new()
            }
            async fn has_pv(&self, _: &[u8]) -> bool {
                self.0.clone().wait_for(|open| *open).await.is_ok()
            }
            async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
                None
            }
            async fn get_value(&self, _: &[u8]) -> Option<PvField> {
                None
            }
            async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
                Err(OpError::failed("read only"))
            }
            async fn is_writable(&self, _: &[u8]) -> bool {
                false
            }
            async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
                None
            }
        }
        for flush in [true, false] {
            let (gate, gated) = tokio::sync::watch::channel(false);
            let server =
                PvaServer::start(Arc::new(Gated(gated)), PvaServerConfig::isolated()).unwrap();
            let client = PvaClient::builder()
                .server_addr(server.tcp_addr())
                .timeout(FACT_BUDGET)
                .build();
            let cache = ChannelCache::new(
                crate::test_reactor(),
                Arc::new(client),
                Period::new(FACT_BUDGET).unwrap(),
            );
            let mut admission = Box::pin(cache.admit_connection("US:SERVED", FACT_BUDGET));
            assert!(still_pending(&mut admission).await, "admitted at once");
            if flush {
                assert_eq!(cache.flush().await, 1);
            } else {
                assert!(cache.drop_entry("US:SERVED").await);
            }
            assert!(
                still_pending(&mut admission).await,
                "refused with its hold, flush: {flush}"
            );
            gate.send_replace(true);
            let admitted = admission.await;
            assert!(admitted.is_ok(), "{admitted:?}, flush: {flush}");
        }
    }

    /// Holds that end under an admission leave it the window it began with.
    #[epics_base_rs::epics_test]
    async fn an_admission_keeps_its_window_over_the_holds_that_end() {
        use fact_budget::FACT_BUDGET;
        let closed = named_port::HeldPort::closed_tcp();
        let refused = std::net::SocketAddr::from(([127, 0, 0, 1], closed.port));
        let client = PvaClient::builder()
            .server_addr(refused)
            .timeout(FACT_BUDGET)
            .build();
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(FACT_BUDGET).unwrap(),
        );
        let window = Duration::from_millis(200);
        let mut admission = Box::pin(cache.admit_connection("US:ABSENT", window));
        let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        assert!(still_pending(&mut admission).await);
        assert!(
            cache.drop_entry("US:ABSENT").await,
            "no hold ended under the admission"
        );
        let refused = loop {
            assert!(Instant::now() < deadline, "each end gave a new window");
            let step = window / 4;
            match epics_base_rs::runtime::task::timeout(step, &mut admission).await {
                Ok(admitted) => break admitted,
                Err(_) => cache.drop_entry("US:ABSENT").await,
            };
        };
        assert!(
            matches!(refused, Err(GwError::UpstreamTimeout(_))),
            "{refused:?}"
        );
    }

    /// A sweep keeps the hold an admission waits on for as long as it waits,
    /// however many ticks that is, and ages it out once it left.
    #[epics_base_rs::epics_test]
    async fn a_sweep_keeps_the_hold_an_admission_waits_on() {
        use fact_budget::FACT_BUDGET;
        let closed = named_port::HeldPort::closed_tcp();
        let refused = std::net::SocketAddr::from(([127, 0, 0, 1], closed.port));
        let client = PvaClient::builder()
            .server_addr(refused)
            .timeout(FACT_BUDGET)
            .build();
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(FACT_BUDGET).unwrap(),
        );
        let mut admission = Box::pin(cache.admit_connection("US:SLOW", 2 * FACT_BUDGET));
        for tick in 0..4 {
            assert!(
                still_pending(&mut admission).await,
                "the admission ended after {tick} sweeps"
            );
            cache.cleanup_tick_for_test().await;
            assert_eq!(cache.names().await, ["US:SLOW"], "after sweep {tick}");
        }
        drop(admission);
        for _ in 0..2 {
            cache.cleanup_tick_for_test().await;
        }
        assert_eq!(cache.entry_count().await, 0, "an unwanted hold stayed");
    }

    /// A search waiting for its hold to connect does not keep the hold: the
    /// sweeps drop it, and the wait ends.
    #[epics_base_rs::epics_test]
    async fn a_hold_swept_away_never_comes_up() {
        use fact_budget::FACT_BUDGET;
        let closed = named_port::HeldPort::closed_tcp();
        let refused = std::net::SocketAddr::from(([127, 0, 0, 1], closed.port));
        let client = PvaClient::builder()
            .server_addr(refused)
            .timeout(FACT_BUDGET)
            .build();
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(FACT_BUDGET).unwrap(),
        );
        let comes_up = cache.search("US:NONE").expect("held").comes_up();
        for _ in 0..2 {
            cache.cleanup_tick_for_test().await;
        }
        assert_eq!(cache.entry_count().await, 0, "the wait kept the hold");
        let up = epics_base_rs::runtime::task::timeout(FACT_BUDGET, comes_up);
        assert!(!up.await.expect("the wait ends with the hold"));
    }

    /// Nothing under the cache's lock spawns a task: a search's and an
    /// admission's new hold start opening, and a lookup's new upstream
    /// monitor starts, once the lock is released.
    #[epics_base_rs::epics_test]
    async fn nothing_spawns_under_the_cache_lock() {
        use fact_budget::FACT_BUDGET;
        let closed = named_port::HeldPort::closed_tcp();
        let refused = std::net::SocketAddr::from(([127, 0, 0, 1], closed.port));
        let client = PvaClient::builder()
            .server_addr(refused)
            .timeout(FACT_BUDGET)
            .build();
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        assert!(!cache.searched("US:SEARCHED"));
        assert!(
            cache
                .admit_connection("US:ADMITTED", Duration::ZERO)
                .await
                .is_err()
        );
        let mut lookup = std::pin::pin!(cache.lookup("US:MONITORED", FACT_BUDGET));
        let first = std::future::poll_fn(|cx| std::task::Poll::Ready(lookup.as_mut().poll(cx)));
        assert!(first.await.is_pending(), "a refused upstream answered");
        for name in ["US:SEARCHED", "US:ADMITTED"] {
            let connect = Arc::clone(
                &cache.entries.lock().channels[name]
                    .upstream
                    .as_ref()
                    .expect("held")
                    .connect,
            );
            epics_base_rs::runtime::task::timeout(FACT_BUDGET, async {
                while connect.get().is_none() {
                    epics_base_rs::runtime::task::yield_now().await;
                }
            })
            .await
            .expect("the hold's open started");
            assert!(
                matches!(connect.get(), Some(HoldConnect::Open(_))),
                "{name}'s open did not run"
            );
        }
    }

    /// Of the lookups racing to place a new monitor variant, one that finds
    /// another's placed first starts no upstream monitor of its own.
    #[epics_base_rs::epics_test]
    async fn a_variant_that_loses_the_race_to_be_placed_starts_no_monitor() {
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        let (arrived, spawned) = std::sync::mpsc::channel();
        let (release, released) = std::sync::mpsc::channel();
        release.send(()).unwrap();
        AFTER_PLACE.set(Some(Box::new({
            let cache = Arc::clone(&cache);
            move || {
                cache.insert_parked("US:RACED", Vec::new());
                SPAWN_GATE.set(Some((arrived, released)));
            }
        })));
        assert!(cache.lookup("US:RACED", Duration::ZERO).await.is_err());
        SPAWN_GATE.take();
        assert!(
            spawned.try_recv().is_err(),
            "the variant that lost the race started its monitor"
        );
    }

    /// At a full cache, a new name evicts no hold an admission waits on, from
    /// the pass that placed it on: the admission waits its window out rather
    /// than finding its hold gone. Once it leaves, the hold yields again.
    #[epics_base_rs::epics_test]
    async fn a_new_name_evicts_no_hold_an_admission_waits_on() {
        let closed = named_port::HeldPort::closed_tcp();
        let refused = std::net::SocketAddr::from(([127, 0, 0, 1], closed.port));
        let cache = ChannelCache::with_max_entries(
            crate::test_reactor(),
            Arc::new(PvaClient::builder().server_addr(refused).build()),
            Period::new(Duration::from_secs(60)).unwrap(),
            1,
        );
        cache.insert_test_hold(
            "US:OFFERED",
            UpstreamHold::standing(
                HoldLink::new(Link::Opening(Instant::now())),
                "US:OFFERED",
                &cache.downstream,
            ),
        );
        AFTER_PLACE.set(Some(Box::new({
            let cache = Arc::clone(&cache);
            move || {
                AFTER_PLACE.set(Some(Box::new(move || {
                    assert!(!cache.searched("US:NEW"), "a full cache held a new name");
                })));
            }
        })));
        let admitted = cache.admit_connection("US:ADMITTED", Duration::ZERO).await;
        assert!(
            matches!(admitted, Err(GwError::UpstreamTimeout(_))),
            "admitted {admitted:?}"
        );
        assert!(!cache.searched("US:NEXT"));
        let entries = cache.entries.lock();
        assert!(
            entries.channels.contains_key("US:NEXT"),
            "the hold did not yield"
        );
        assert!(!entries.channels.contains_key("US:ADMITTED"));
    }

    /// A search after the gateway's client closed holds nothing and offers
    /// nothing, however often the name is searched.
    #[epics_base_rs::epics_test]
    async fn a_closed_client_opens_no_hold() {
        let client = Arc::new(PvaClient::builder().build());
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::clone(&client),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        client.close();
        for _ in 0..3 {
            assert!(!cache.searched("US:CLOSED"));
        }
        let entries = cache.entries.lock();
        assert!(!entries.channels.contains_key("US:CLOSED"));
        assert_eq!(entries.opening.len(), 0);
    }

    /// A hold an asker finds stays poked from the moment it is found: a sweep
    /// between the find and the asker's use of it leaves it held.
    #[epics_base_rs::epics_test]
    async fn a_sweep_after_an_asker_finds_a_hold_keeps_it() {
        use fact_budget::FACT_BUDGET;
        let closed = named_port::HeldPort::closed_tcp();
        let refused = std::net::SocketAddr::from(([127, 0, 0, 1], closed.port));
        let client = PvaClient::builder()
            .server_addr(refused)
            .timeout(FACT_BUDGET)
            .build();
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        let held = |cache: &ChannelCache| {
            cache
                .entries
                .lock()
                .channels
                .get("US:FOUND")
                .and_then(|channel| channel.upstream.as_ref().map(|hold| Arc::clone(&hold.link)))
        };
        assert!(!cache.searched("US:FOUND"));
        let found = held(&cache).expect("the search holds its name");
        cache.cleanup_tick_for_test().await;
        assert!(held(&cache).is_some(), "a poked hold outlives one tick");
        AFTER_PLACE.set(Some(Box::new({
            let cache = Arc::clone(&cache);
            move || cache.locked(|entries, deferred| cache.sweep(entries, deferred))
        })));
        assert!(!cache.searched("US:FOUND"));
        assert!(
            held(&cache).is_some_and(|link| Arc::ptr_eq(&link, &found)),
            "the sweep evicted the hold the search found"
        );
        assert!(!matches!(found.get(), Link::Ended), "{:?}", found.get());
    }

    /// Asking again and again for a name nobody serves, through admissions,
    /// downstream channels and sweeps, leaves its hold the one offer it had,
    /// in the turn it had.
    #[epics_base_rs::epics_test]
    async fn a_hold_asked_for_again_keeps_its_one_offer() {
        let closed = named_port::HeldPort::closed_tcp();
        let refused = std::net::SocketAddr::from(([127, 0, 0, 1], closed.port));
        let cache = ChannelCache::with_max_entries(
            crate::test_reactor(),
            Arc::new(PvaClient::builder().server_addr(refused).build()),
            Period::new(Duration::from_secs(60)).unwrap(),
            2,
        );
        assert!(!cache.searched("US:A"));
        assert!(!cache.searched("US:B"));
        let open = channel(1);
        for _ in 0..50 {
            for name in ["US:B", "US:A"] {
                let admitted = cache.admit_connection(name, Duration::ZERO).await;
                assert!(
                    matches!(admitted, Err(GwError::UpstreamTimeout(_))),
                    "admitted {admitted:?}"
                );
            }
            cache.attach_downstream("US:B", &open);
            cache.detach_downstream(&open);
            cache.cleanup_tick_for_test().await;
        }
        assert_eq!(cache.entries.lock().opening.len(), 2);
        assert!(!cache.searched("US:C"));
        assert_eq!(cache.names().await, ["US:B", "US:C"]);
    }

    /// A hold opened in place of one that no longer runs takes a turn of its
    /// own, not the one of the hold it replaced.
    #[epics_base_rs::epics_test]
    async fn a_replacing_hold_is_offered_after_those_before_it() {
        let cache = ChannelCache::with_max_entries(
            reactor_losing_spawns(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
            2,
        );
        for name in ["US:A", "US:B"] {
            let link = HoldLink::new(Link::Opening(Instant::now()));
            let hold = UpstreamHold::standing(link, name, &cache.downstream);
            cache.insert_test_hold(name, hold);
        }
        assert!(!cache.searched("US:A"));
        assert!(!cache.searched("US:C"));
        assert_eq!(cache.names().await, ["US:A", "US:C"]);
    }

    /// At a full cache, a new name's first pass, which has no hold or monitor
    /// variant to place yet, evicts nothing: when a slot frees itself before
    /// it places one, the offered hold that pass could have evicted stays.
    #[epics_base_rs::epics_test]
    async fn a_new_name_evicts_nothing_before_it_has_something_to_place() {
        for monitored in [false, true] {
            let cache = ChannelCache::with_max_entries(
                crate::test_reactor(),
                Arc::new(PvaClient::builder().build()),
                Period::new(Duration::from_secs(60)).unwrap(),
                2,
            );
            cache.insert_test_hold(
                "US:OFFERED",
                UpstreamHold::standing(
                    HoldLink::new(Link::Opening(Instant::now())),
                    "US:OFFERED",
                    &cache.downstream,
                ),
            );
            cache.insert_test_connection("US:FREED").await;
            AFTER_PLACE.set(Some(Box::new({
                let cache = Arc::clone(&cache);
                move || {
                    assert!(
                        cache.entries.lock().channels.contains_key("US:OFFERED"),
                        "the first pass evicted the offered hold (monitored: {monitored})"
                    );
                    cache.locked(|entries, deferred| {
                        deferred
                            .channels
                            .extend(entries.channels.remove("US:FREED"));
                    });
                }
            })));
            if monitored {
                assert!(cache.lookup("US:NEW", Duration::ZERO).await.is_err());
            } else {
                assert!(!cache.searched("US:NEW"));
            }
            assert!(
                cache.entries.lock().channels.contains_key("US:OFFERED"),
                "monitored: {monitored}"
            );
        }
    }

    /// A hold an asker finds in the cache is already opening. While a search
    /// that found none is held before it starts its own, an admission of the
    /// same name opens one and connects; the search's hold, which lost the
    /// race, is then dropped and leaves the admitted one connected.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_admission_never_waits_on_a_hold_whose_open_has_not_started() {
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
        upstream.add("US:RACE", pv);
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
        let (arrived_at_gate, arrived) = std::sync::mpsc::channel();
        let (release, released) = std::sync::mpsc::channel();
        let search = std::thread::spawn({
            let cache = Arc::clone(&cache);
            move || {
                SPAWN_GATE.set(Some((arrived_at_gate, released)));
                cache.searched("US:RACE")
            }
        });
        arrived
            .recv_timeout(FACT_BUDGET)
            .expect("the search opens a hold");
        let admitted = cache.admit_connection("US:RACE", FACT_BUDGET).await;
        release.send(()).unwrap();
        let searched = search.join().unwrap();
        admitted.expect("the admission connects without the search's open");
        assert!(searched, "the search answers from the admitted hold");
        assert_eq!(
            cache.held_up("US:RACE"),
            Some(true),
            "the search's hold disturbed the admitted one"
        );
    }

    /// A variant's upstream monitor task takes its future's room once.
    #[epics_base_rs::epics_test]
    async fn an_upstream_monitor_task_keeps_its_future_once() {
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        let key = pv_request_key(None).unwrap();
        let task = cache.upstream_monitor("US:SIZE", None, &key).task;
        let client = cache.client.clone();
        let alone = run_upstream_monitor(
            Fanout::new(Arc::default()).into(),
            String::new(),
            RESUBSCRIBE,
            move |subscription: UpstreamSubscription| subscription.open(client.clone(), None),
        );
        let (task, alone) = (size_of_val(&*task), size_of_val(&alone));
        assert!(
            task < alone + alone / 2,
            "{task} bytes for a future of {alone}"
        );
    }

    /// A lookup whose upstream monitor task was lost unrun is refused at once
    /// rather than waiting out its window on a variant no task answers, and
    /// the next lookup opens a variant of its own.
    #[epics_base_rs::epics_test]
    async fn a_lost_monitor_spawn_is_replaced_by_the_next_lookup() {
        use fact_budget::FACT_BUDGET;
        let cache = ChannelCache::new(
            reactor_losing_spawns(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        for lookup in 0..2 {
            let looked = epics_base_rs::runtime::task::timeout(
                FACT_BUDGET,
                cache.lookup("US:LOST", 2 * FACT_BUDGET),
            )
            .await
            .unwrap_or_else(|_| panic!("lookup {lookup} waited on a variant no task answers"));
            assert!(
                matches!(looked, Err(GwError::UpstreamSetup(_))),
                "lookup {lookup}: {:?}",
                looked.err()
            );
            assert!(
                cache
                    .entries
                    .lock()
                    .channels
                    .get("US:LOST")
                    .is_none_or(|channel| {
                        channel
                            .monitors
                            .values()
                            .all(|entry| entry.fanout.refused())
                    }),
                "lookup {lookup} left a variant a later lookup would wait on"
            );
        }
    }

    /// A hold whose opening task ended without opening its connect — here,
    /// lost unrun — is not driven: its link fails with its connect set, and
    /// the next ask opens a hold in its place.
    #[epics_base_rs::epics_test]
    async fn a_hold_whose_open_was_lost_is_replaced_by_the_next_ask() {
        let cache = ChannelCache::new(
            reactor_losing_spawns(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        let ask = || cache.hold("US:LOST").unwrap();
        let lost = ask();
        assert!(matches!(lost.get(), Link::Failed), "{:?}", lost.get());
        assert!(
            !cache.entries.lock().channels["US:LOST"]
                .upstream
                .as_ref()
                .unwrap()
                .is_driven()
        );
        assert!(!Arc::ptr_eq(&lost, &ask()), "the lost hold was kept");
    }

    /// A SEARCH for a new name at a full cache does constant work. At a cache
    /// as large as the default cap, full of connected holds, a flood of new
    /// names is refused looking at nothing. At one full of offered holds,
    /// half of them connected since, each new name looks at one connected
    /// offer, takes the slot of the next, which never connected, and is
    /// offered itself, its own open failed; a hold a downstream channel was
    /// open on is passed over, and offered again when that channel closes.
    #[epics_base_rs::epics_test]
    async fn a_search_at_a_full_cache_looks_at_each_offered_hold_once() {
        let cache = ChannelCache::new(
            reactor_losing_spawns(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        for i in 0..DEFAULT_MAX_ENTRIES {
            cache.insert_test_connection(&format!("US:UP{i}")).await;
        }
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        for i in 0..DEFAULT_MAX_ENTRIES {
            assert!(!cache.searched(&format!("US:NEW{i}")));
            assert!(Instant::now() < deadline, "{i} searches took the budget");
        }
        assert_eq!(cache.entry_count().await, DEFAULT_MAX_ENTRIES);

        const CAP: usize = 1024;
        let cache = ChannelCache::with_max_entries(
            reactor_losing_spawns(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
            CAP,
        );
        let links: Vec<Arc<HoldLink>> = (0..CAP)
            .map(|i| {
                let link = HoldLink::new(Link::Opening(Instant::now()));
                let name = format!("US:OPEN{i}");
                cache.insert_test_hold(
                    &name,
                    UpstreamHold::standing(link.clone(), &name, &cache.downstream),
                );
                link
            })
            .collect();
        for link in links.iter().step_by(2) {
            link.update(|_| Some(Link::Up));
        }
        let offers = || cache.entries.lock().opening.len();
        assert_eq!(offers(), CAP);
        for i in 0..CAP / 2 {
            assert!(!cache.searched(&format!("US:NEW{i}")));
            assert_eq!(offers(), CAP - (i + 1));
            assert!(
                !cache
                    .entries
                    .lock()
                    .channels
                    .contains_key(&format!("US:OPEN{}", 2 * i + 1))
            );
        }
        assert_eq!(cache.entry_count().await, CAP);
        assert!(!cache.searched("US:NEXT"));
        assert!(!cache.entries.lock().channels.contains_key("US:NEW0"));

        let cache = ChannelCache::with_max_entries(
            reactor_losing_spawns(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
            1,
        );
        let offers = || cache.entries.lock().opening.len();
        let open = channel(1);
        let link = HoldLink::new(Link::Opening(Instant::now()));
        cache.insert_test_hold(
            "US:USED",
            UpstreamHold::standing(link, "US:USED", &cache.downstream),
        );
        cache.attach_downstream("US:USED", &open);
        assert!(!cache.searched("US:PASSED"));
        assert!(!cache.entries.lock().channels.contains_key("US:PASSED"));
        assert_eq!(offers(), 0, "the hold in use kept its offer");
        cache.detach_downstream(&open);
        assert_eq!(offers(), 1);
        assert!(!cache.searched("US:TAKES"));
        assert!(!cache.entries.lock().channels.contains_key("US:USED"));
    }

    /// The status report reads each channel after releasing the cache's
    /// lock: while a channel's link is held elsewhere, the report waits on
    /// that alone, and the lock is free meanwhile.
    #[epics_base_rs::epics_test]
    async fn the_status_report_reads_its_channels_outside_the_cache_lock() {
        let cache = ChannelCache::new(
            reactor_losing_spawns(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        cache.insert_test_connection("US:A").await;
        let link = Arc::clone(
            &cache.entries.lock().channels["US:A"]
                .upstream
                .as_ref()
                .unwrap()
                .link,
        );
        let held = link.link.lock();
        let unread = Arc::strong_count(&link);
        let report = std::thread::spawn({
            let cache = Arc::clone(&cache);
            move || {
                let report = std::pin::pin!(cache.entry_status(usize::MAX));
                match report.poll(&mut std::task::Context::from_waker(std::task::Waker::noop())) {
                    std::task::Poll::Ready(status) => status,
                    std::task::Poll::Pending => unreachable!("the report awaits nothing"),
                }
            }
        });
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while Arc::strong_count(&link) == unread {
            assert!(Instant::now() < deadline, "the report took no snapshot");
            std::thread::yield_now();
        }
        assert!(
            cache
                .entries
                .try_lock_for(fact_budget::FACT_BUDGET)
                .is_some(),
            "the report held the cache's lock while it waited on a channel"
        );
        drop(held);
        let status = report.join().unwrap();
        assert_eq!(status.total, 1);
        assert!(status.entries[0].connected);
    }

    /// The cleaner drops what it evicted after releasing the cache's lock:
    /// while an evicted hold's drop waits on its link, the lock is free and
    /// the channel already gone.
    #[epics_base_rs::epics_test]
    async fn the_cleaner_drops_what_it_evicted_outside_the_cache_lock() {
        let cache = ChannelCache::new(
            reactor_losing_spawns(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        cache.insert_test_connection("US:A").await;
        cache.cleanup_tick().await;
        let link = Arc::clone(
            &cache.entries.lock().channels["US:A"]
                .upstream
                .as_ref()
                .expect("one tick of grace")
                .link,
        );
        let held = link.link.lock();
        let cleaner = std::thread::spawn({
            let cache = Arc::clone(&cache);
            move || {
                let tick = std::pin::pin!(cache.cleanup_tick());
                assert!(
                    tick.poll(&mut std::task::Context::from_waker(std::task::Waker::noop()))
                        .is_ready(),
                    "the cleaner awaits nothing"
                );
            }
        });
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while cache
            .entries
            .try_lock_for(fact_budget::FACT_BUDGET)
            .expect("the cleaner held the cache's lock while it dropped what it evicted")
            .channels
            .contains_key("US:A")
        {
            assert!(Instant::now() < deadline, "the cleaner evicted nothing");
            std::thread::yield_now();
        }
        drop(held);
        cleaner.join().unwrap();
        assert!(matches!(link.get(), Link::Ended), "{:?}", link.get());
    }

    /// A full cache with nothing to evict refuses a flood of searched names
    /// with no warning per name, and logs every refusal — of a searched
    /// name, a connection admission or a monitor — with its lock released.
    #[epics_base_rs::epics_test]
    async fn a_full_cache_refuses_a_search_flood_warning_nothing_under_its_lock() {
        use tracing_subscriber::layer::SubscriberExt;
        type Logged = Arc<parking_lot::Mutex<Vec<(tracing::Level, bool)>>>;
        struct Recorder {
            cache: Arc<ChannelCache>,
            logged: Logged,
        }
        impl<S: tracing::Subscriber> tracing_subscriber::Layer<S> for Recorder {
            fn on_event(
                &self,
                event: &tracing::Event<'_>,
                _: tracing_subscriber::layer::Context<'_, S>,
            ) {
                let locked = self.cache.entries.is_locked();
                self.logged.lock().push((*event.metadata().level(), locked));
            }
        }
        fn refused<T>(ask: impl std::future::Future<Output = GwResult<T>>) -> bool {
            let ask = std::pin::pin!(ask);
            matches!(
                ask.poll(&mut std::task::Context::from_waker(std::task::Waker::noop())),
                std::task::Poll::Ready(Err(GwError::CacheFull(CAP)))
            )
        }
        const CAP: usize = 16;
        const FLOOD: usize = 256;
        let cache = ChannelCache::with_max_entries(
            reactor_losing_spawns(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
            CAP,
        );
        for i in 0..CAP {
            cache.insert_test_connection(&format!("US:UP{i}")).await;
        }
        let logged = Logged::default();
        let recorder = Recorder {
            cache: Arc::clone(&cache),
            logged: Arc::clone(&logged),
        };
        tracing::subscriber::with_default(tracing_subscriber::registry().with(recorder), || {
            for i in 0..FLOOD {
                assert!(!cache.searched(&format!("US:NEW{i}")));
            }
            assert!(refused(
                cache.admit_connection("US:ADMIT", fact_budget::FACT_BUDGET)
            ));
            assert!(refused(
                cache.lookup("US:MONITOR", fact_budget::FACT_BUDGET)
            ));
        });
        let logged = logged.lock();
        let at = |level| logged.iter().filter(|&&(at, _)| at == level).count();
        let locked = logged.iter().filter(|&&(_, locked)| locked).count();
        assert_eq!(
            locked,
            0,
            "{locked} of {} logged under the lock",
            logged.len()
        );
        assert_eq!(
            (
                at(tracing::Level::WARN),
                at(tracing::Level::DEBUG),
                logged.len()
            ),
            (2, FLOOD, FLOOD + 2),
            "a warning for the admission and the monitor alone"
        );
        assert_eq!(cache.entries.lock().channels.len(), CAP);
    }

    /// A hold whose connect failed to open never connected, so a full cache
    /// of them still admits new names: holds that failed as they opened, and
    /// holds that failed after they were offered, yield in the order offered.
    #[epics_base_rs::epics_test]
    async fn a_full_cache_of_failed_holds_still_admits_new_names() {
        const CAP: usize = 16;
        let cache = ChannelCache::with_max_entries(
            reactor_losing_spawns(),
            Arc::new(PvaClient::builder().build()),
            Period::new(Duration::from_secs(60)).unwrap(),
            CAP,
        );
        for i in 0..CAP / 2 {
            assert!(!cache.searched(&format!("US:LOST{i}")));
        }
        for i in 0..CAP / 2 {
            let name = format!("US:FAILED{i}");
            let link = HoldLink::new(Link::Opening(Instant::now()));
            cache.insert_test_hold(
                &name,
                UpstreamHold::standing(link.clone(), &name, &cache.downstream),
            );
            link.update(|_| Some(Link::Failed));
        }
        assert_eq!(cache.entry_count().await, CAP);
        let new: Vec<String> = (0..CAP).map(|i| format!("US:NEW{i:02}")).collect();
        for name in &new {
            assert!(!cache.searched(name));
        }
        assert_eq!(cache.names().await, new);
    }

    /// What an operator's drop of a channel, or a search replacing a hold
    /// that no longer drives its channel, takes out of the cache is dropped
    /// once the cache's lock is released: while the old hold's drop waits on
    /// its link, the lock is free and the hold already out of the cache.
    #[epics_base_rs::epics_test]
    async fn a_hold_taken_out_of_the_cache_is_dropped_outside_its_lock() {
        fn dropped(cache: &ChannelCache) {
            let dropping = std::pin::pin!(cache.drop_entry("US:A"));
            assert!(matches!(
                dropping.poll(&mut std::task::Context::from_waker(std::task::Waker::noop())),
                std::task::Poll::Ready(true)
            ));
        }
        fn replaced(cache: &ChannelCache) {
            assert!(!cache.searched("US:A"));
        }
        let teardowns: [(&str, fn(&ChannelCache)); 2] =
            [("drop_entry", dropped), ("replacement", replaced)];
        for (teardown, take_out) in teardowns {
            let cache = ChannelCache::new(
                reactor_losing_spawns(),
                Arc::new(PvaClient::builder().build()),
                Period::new(Duration::from_secs(60)).unwrap(),
            );
            let link = HoldLink::new(Link::Up);
            cache.insert_test_hold(
                "US:A",
                UpstreamHold::standing(link.clone(), "US:A", &cache.downstream),
            );
            let held = link.link.lock();
            let taking = std::thread::spawn({
                let cache = Arc::clone(&cache);
                move || take_out(&cache)
            });
            let deadline =
                epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while cache
                .entries
                .try_lock_for(fact_budget::FACT_BUDGET)
                .unwrap_or_else(|| panic!("{teardown} dropped the hold under the cache's lock"))
                .channels
                .get("US:A")
                .and_then(|channel| channel.upstream.as_ref())
                .is_some_and(|hold| Arc::ptr_eq(&hold.link, &link))
            {
                assert!(Instant::now() < deadline, "{teardown} took nothing out");
                std::thread::yield_now();
            }
            drop(held);
            taking.join().unwrap();
            assert!(
                matches!(link.get(), Link::Ended),
                "{teardown}: {:?}",
                link.get()
            );
        }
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
            let absent = format!("US:ABSENT{i}");
            assert!(
                cache
                    .admit_connection(&absent, Duration::ZERO)
                    .await
                    .is_err()
            );
        }
        assert_eq!(cache.entry_count().await, 4);

        cache
            .admit_connection("US:LIVE", FACT_BUDGET)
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
        assert!(
            cache
                .admit_connection("US:C", Duration::ZERO)
                .await
                .is_err()
        );
        assert_eq!(cache.names().await, ["US:A", "US:B"]);
    }

    fn channel(sid: u32) -> ChannelControl {
        ChannelControl::new(
            sid,
            epics_base_rs::runtime::sync::mpsc::unbounded_channel().0,
        )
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

    /// A full cache's yield of the hold waiting longest to connect passes
    /// over a hold a downstream channel is open on, poked or not.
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
                let hold = UpstreamHold::standing(
                    HoldLink::new(Link::Opening(Instant::now())),
                    name,
                    &cache.downstream,
                );
                if !poke {
                    hold.link.take_poke();
                }
                cache.insert_test_hold(name, hold);
            }
            cache.attach_downstream("US:A", &channel(1));
            assert!(
                cache
                    .admit_connection("US:C", Duration::ZERO)
                    .await
                    .is_err()
            );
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

    /// The setup rules as a reference model, written apart from [`Setup`],
    /// against which a proptest drives a fan-out through the gateway's own
    /// entry points with random upstream histories.
    mod setup_model {
        use super::*;
        use proptest::prelude::*;

        const RACE: &str = "Monitor Create implied error";

        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        enum Ty {
            Double,
            Int,
        }

        impl Ty {
            fn desc(self) -> Arc<FieldDesc> {
                Arc::new(FieldDesc::Scalar(match self {
                    Ty::Double => ScalarType::Double,
                    Ty::Int => ScalarType::Int,
                }))
            }
        }

        /// What the upstream and its client do to the live subscription.
        #[derive(Clone, Debug)]
        enum Event {
            /// It connected on this circuit.
            Connected(u64),
            Disconnected,
            Initialized(Ty),
            /// The upstream FINISHed it.
            Finished,
            /// Its handle ended on this answer of the upstream's.
            Failed(Answer),
            /// Its handle ended cleanly, its channel closed.
            Closed,
            /// A frame of it did not decode.
            Torn,
            /// It failed to start, before any event of its own.
            StartFailed(Start),
            /// A callback of the subscription that ended before the live one.
            Stale(Box<Event>),
        }

        #[derive(Clone, Copy, Debug)]
        enum Answer {
            Raced,
            Denied,
            NullType,
        }

        #[derive(Clone, Copy, Debug)]
        enum Start {
            ContextClosed,
            NoThread,
            EmptyName,
            Timeout,
            Denied,
        }

        fn event() -> impl Strategy<Value = Event> {
            let ty = prop_oneof![Just(Ty::Double), Just(Ty::Int)];
            let answer = prop_oneof![
                Just(Answer::Raced),
                Just(Answer::Denied),
                Just(Answer::NullType)
            ];
            let start = prop_oneof![
                Just(Start::ContextClosed),
                Just(Start::NoThread),
                Just(Start::EmptyName),
                Just(Start::Timeout),
                Just(Start::Denied)
            ];
            let live = prop_oneof![
                4 => (0..3u64).prop_map(Event::Connected),
                4 => Just(Event::Disconnected),
                3 => ty.prop_map(Event::Initialized),
                1 => Just(Event::Finished),
                3 => answer.prop_map(Event::Failed),
                1 => Just(Event::Closed),
                1 => Just(Event::Torn),
                1 => start.prop_map(Event::StartFailed),
            ];
            live.prop_flat_map(|event| {
                prop_oneof![
                    9 => Just(event.clone()),
                    1 => Just(Event::Stale(Box::new(event))),
                ]
            })
        }

        /// How an end weighs, with the error a waiter is refused with.
        enum Cause {
            Refused(&'static str),
            Lost(&'static str),
            Fatal(&'static str),
        }

        /// Only the client's own failure to start one is fatal, and every end
        /// is named by what ended it.
        fn cause(event: &Event) -> Option<Cause> {
            Some(match event {
                Event::Finished => Cause::Lost("Shared monitor finished before starting"),
                Event::Closed => Cause::Lost("channel disconnected"),
                Event::Torn => Cause::Lost("Upstream monitor update did not decode"),
                Event::Failed(Answer::Raced) => Cause::Refused(RACE),
                Event::Failed(Answer::Denied) => Cause::Refused("denied"),
                Event::Failed(Answer::NullType) => {
                    Cause::Refused("protocol error: MONITOR: a NULL type in a successful reply")
                }
                Event::StartFailed(Start::ContextClosed) => {
                    Cause::Fatal("protocol error: context closed")
                }
                Event::StartFailed(Start::NoThread) => {
                    Cause::Fatal("resource exhausted: cannot start thread PVAC-cb")
                }
                Event::StartFailed(Start::EmptyName) => {
                    Cause::Fatal("invalid value: empty channel name")
                }
                Event::StartFailed(Start::Timeout) => Cause::Lost("timeout waiting for response"),
                Event::StartFailed(Start::Denied) => Cause::Refused("denied"),
                Event::Connected(_)
                | Event::Disconnected
                | Event::Initialized(_)
                | Event::Stale(_) => return None,
            })
        }

        /// The model.
        #[derive(Debug, Default)]
        struct Spec {
            /// Final once set.
            refused: Option<&'static str>,
            /// The accepted cycle's type, and whether it is still served.
            cycle: Option<(Ty, bool)>,
            /// What a waiter is refused with while unanswered.
            error: Option<&'static str>,
            /// The circuit the live subscription connected on.
            circuit: Option<u64>,
            /// The circuit the race was taken on, if it was since the last
            /// loss, accepted INIT, or connection on another circuit.
            raced_on: Option<Option<u64>>,
            initializations: u64,
            /// An INIT of the live subscription was accepted.
            accepted: bool,
        }

        impl Spec {
            /// Whether `event` ended the live subscription.
            fn take(&mut self, event: &Event) -> bool {
                if self.refused.is_some() {
                    return false;
                }
                match event {
                    Event::Connected(circuit) => {
                        self.circuit = Some(*circuit);
                        if self.raced_on.is_some_and(|on| on != self.circuit) {
                            self.raced_on = None;
                        }
                    }
                    Event::Disconnected => {
                        if let Some((_, serving)) = &mut self.cycle {
                            *serving = false;
                        }
                    }
                    Event::Initialized(ty) => {
                        self.cycle = Some((*ty, true));
                        self.error = None;
                        self.raced_on = None;
                        self.initializations += 1;
                        self.accepted = true;
                    }
                    Event::Torn if !matches!(self.cycle, Some((_, true))) => {}
                    Event::Stale(_) => {}
                    _ => {
                        let cause = cause(event).expect("an end");
                        let circuit = self.circuit.take();
                        self.accepted = false;
                        let cycle = self.cycle.take();
                        match cause {
                            Cause::Fatal(error) => self.refused = Some(error),
                            Cause::Lost(error) => {
                                self.raced_on = None;
                                self.error = match cycle {
                                    Some((_, true)) => None,
                                    _ => Some(error),
                                };
                            }
                            Cause::Refused(error) if cycle.is_some() => {
                                self.error = match cycle {
                                    Some((_, true)) => None,
                                    _ => Some(error),
                                };
                            }
                            Cause::Refused(error) if error == RACE && self.raced_on.is_none() => {
                                self.raced_on = Some(circuit);
                                self.error = Some(error);
                            }
                            Cause::Refused(error) => self.refused = Some(error),
                        }
                        return true;
                    }
                }
                false
            }

            fn seen(&self) -> Seen {
                match (self.refused, self.cycle) {
                    (Some(error), _) => Seen::Refused(error.into()),
                    (None, Some((ty, true))) => Seen::Serving(ty),
                    (None, Some((ty, false))) => Seen::Interrupted(ty),
                    (None, None) => Seen::Unanswered {
                        error: self.error.map(String::from),
                        raced: self.raced_on.is_some(),
                    },
                }
            }
        }

        /// What a downstream monitor can tell of a setup.
        #[derive(Clone, Debug, PartialEq, Eq)]
        enum Seen {
            Refused(String),
            Serving(Ty),
            Interrupted(Ty),
            /// `raced`: a pvxs unanswered setup now would refuse.
            Unanswered {
                error: Option<String>,
                raced: bool,
            },
        }

        fn seen(setup: &Setup) -> Seen {
            let text = |error: &OpError| {
                error
                    .wire_status()
                    .message()
                    .unwrap_or_default()
                    .to_string()
            };
            let ty = |cycle: &Cycle| match *cycle.introspection {
                FieldDesc::Scalar(ScalarType::Double) => Ty::Double,
                _ => Ty::Int,
            };
            match setup {
                Setup::Refused(error) => Seen::Refused(text(error)),
                Setup::Initialized(cycle) => Seen::Serving(ty(cycle)),
                Setup::Interrupted(cycle) => Seen::Interrupted(ty(cycle)),
                Setup::Pending { .. } => Seen::Unanswered {
                    error: None,
                    raced: false,
                },
                Setup::Retrying { error, race } => Seen::Unanswered {
                    error: Some(text(error)),
                    raced: matches!(race, Race::Spent { .. }),
                },
            }
        }

        /// The gateway's entry points for `event` on `subscription`: the
        /// connection callback, the handle's end, a frame.
        fn deliver(subscription: &UpstreamSubscription, event: &Event) {
            use epics_pva_rs::PvaError as E;
            let fanout = &subscription.fanout;
            let sub = subscription.sub;
            let ended = |termination| {
                fanout.step(sub, SetupInput::Ended(UpstreamEnd::ended(termination)));
            };
            let start = |error| {
                fanout.step(sub, SetupInput::Ended(UpstreamEnd::of(error)));
            };
            match event {
                Event::Connected(circuit) => subscription.connection(MonitorConnEvent::Connected {
                    peer: std::net::SocketAddr::from(([127, 0, 0, 1], 5075)),
                    circuit: CircuitId(*circuit),
                }),
                Event::Disconnected => subscription.connection(MonitorConnEvent::Disconnected),
                Event::Initialized(ty) => subscription.connection(MonitorConnEvent::Initialized {
                    introspection: ty.desc(),
                }),
                Event::Finished => subscription.connection(MonitorConnEvent::Finished),
                Event::Failed(answer) => ended(MonitorTermination::Failed(match answer {
                    Answer::Raced => E::RemoteError(epics_pva_rs::proto::Status::error(RACE)),
                    Answer::Denied => E::RemoteError(epics_pva_rs::proto::Status::error("denied")),
                    Answer::NullType => {
                        E::Protocol("MONITOR: a NULL type in a successful reply".into())
                    }
                })),
                Event::Closed => ended(MonitorTermination::Ended),
                Event::Torn => {
                    fanout.publish(
                        sub,
                        &Ty::Double.desc(),
                        bytes::Bytes::new(),
                        ByteOrder::Little,
                    );
                }
                Event::StartFailed(why) => start(match why {
                    Start::ContextClosed => E::Protocol("context closed".into()),
                    Start::NoThread => E::ResourceExhausted("cannot start thread PVAC-cb".into()),
                    Start::EmptyName => E::InvalidValue("empty channel name".into()),
                    Start::Timeout => E::Timeout,
                    Start::Denied => E::RemoteError(epics_pva_rs::proto::Status::error("denied")),
                }),
                Event::Stale(event) => deliver(subscription, event),
            }
        }

        fn subscription(fanout: &Arc<Fanout>, sub: SubscriptionId) -> UpstreamSubscription {
            UpstreamSubscription {
                fanout: fanout.clone(),
                sub,
                pv_name: "MODEL".into(),
                restart: Arc::new(Notify::new()),
                accepted: Arc::new(std::sync::OnceLock::new()),
            }
        }

        /// Runs `events` against a fresh fan-out and the model, as the
        /// monitor task opens subscriptions: the next once one ends, unless
        /// it refused. The setup it ends at.
        fn check(events: &[Event]) -> Result<Seen, TestCaseError> {
            let fanout = Arc::new(Fanout::unmarked(Arc::new(Rights::default())));
            let mut spec = Spec::default();
            let mut live = subscription(&fanout, fanout.open_subscription());
            let mut earlier: Option<UpstreamSubscription> = None;
            let mut fresh = true;
            for (i, event) in events.iter().enumerate() {
                match event {
                    Event::StartFailed(_) if !fresh => continue,
                    Event::Stale(inner) => {
                        if let Some(earlier) = &earlier {
                            deliver(earlier, inner);
                        }
                        spec.take(event);
                    }
                    _ => {
                        let was_live = fanout.live_subscription() == live.sub;
                        deliver(&live, event);
                        let ended = spec.take(event);
                        prop_assert_eq!(
                            was_live && fanout.live_subscription() != live.sub,
                            ended,
                            "event {} {:?} ended the subscription",
                            i,
                            event
                        );
                        fresh = false;
                        if ended && !fanout.refused() {
                            let next = subscription(&fanout, fanout.open_subscription());
                            earlier = Some(std::mem::replace(&mut live, next));
                            fresh = true;
                        }
                    }
                }
                let state = fanout.state.read();
                prop_assert_eq!(
                    seen(&state.setup),
                    spec.seen(),
                    "after event {} {:?}",
                    i,
                    event
                );
                prop_assert_eq!(state.initializations, spec.initializations);
                prop_assert_eq!(live.accepted.get().is_some(), spec.accepted);
            }
            Ok(spec.seen())
        }

        proptest! {
            #![proptest_config(ProptestConfig::with_cases(2048))]
            #[test]
            fn the_setup_follows_the_model(events in proptest::collection::vec(event(), 0..48)) {
                check(&events)?;
            }
        }

        /// The race retry belongs to the circuit it was spent on: a race on
        /// another circuit, the next subscription's or the one a
        /// subscription reconnected on, is retried, as when the circuit
        /// died in the backoff; a race on the spent circuit refuses.
        #[test]
        fn a_race_on_another_circuit_is_retried() {
            use Event::*;
            let raced = |on| vec![Connected(on), Disconnected, Failed(Answer::Raced)];
            let reconnected = |on| {
                vec![
                    Connected(0),
                    Disconnected,
                    Connected(on),
                    Disconnected,
                    Failed(Answer::Raced),
                ]
            };
            let retried = Seen::Unanswered {
                error: Some(RACE.into()),
                raced: true,
            };
            let refused = Seen::Refused(RACE.into());
            let cases = [
                ("the next on another circuit", raced(1), retried.clone()),
                ("a reconnect on another circuit", reconnected(1), retried),
                ("the next on the same circuit", raced(0), refused.clone()),
                ("a reconnect on the same circuit", reconnected(0), refused),
            ];
            for (case, then, want) in cases {
                let events = [raced(0), then].concat();
                assert_eq!(check(&events).unwrap(), want, "{case}");
            }
        }
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): the tokio twin of the exec_backend
    // `reactor_losing_spawns` below; the tests using them pass under
    // `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p epics-bridge-rs --features pva-gateway`.
    /// A reactor that loses every spawn: each future is dropped unrun.
    #[cfg(tokio_backend)]
    fn reactor_losing_spawns() -> Reactor {
        let runtime = tokio::runtime::Builder::new_current_thread()
            .build()
            .unwrap();
        let reactor = {
            let _entered = runtime.enter();
            Reactor::current().unwrap()
        };
        runtime.shutdown_background();
        reactor
    }

    /// A reactor that loses every spawn: each future is dropped unrun.
    #[cfg(exec_backend)]
    fn reactor_losing_spawns() -> Reactor {
        let exec = epics_base_rs::runtime::background::DedicatedExecutor::new(
            "GWLOST",
            epics_base_rs::runtime::task::ThreadPriority::Medium,
            1,
        )
        .unwrap();
        let reactor = Reactor::default().with_executor(&exec);
        drop(exec);
        reactor
    }
}
