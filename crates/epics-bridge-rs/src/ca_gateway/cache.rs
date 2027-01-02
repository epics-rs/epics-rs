//! PV cache for the CA gateway.
//!
//! Corresponds to C++ `gateServer` PV cache (`pv_list`, `pv_con_list`,
//! `vc_list`) plus the per-PV state machine in `gatePvData`.
//!
//! ## State machine
//!
//! ```text
//!   ┌──────┐  upstream search  ┌────────────┐  connect callback  ┌──────────┐
//!   │ Dead ├──────────────────►│ Connecting ├───────────────────►│ Inactive │
//!   └──────┘                   └─────┬──────┘                    └────┬─────┘
//!      ▲                             │                                │
//!      │                             │ timeout                first subscriber
//!      │                             ▼                                │
//!      │                       ┌──────────┐                           ▼
//!      └───────────────────────┤   Dead   │                      ┌────────┐
//!                              └──────────┘                      │ Active │
//!                                                                └────┬───┘
//!      ┌────────────┐                                                 │
//!      │ Disconnect │◄──── upstream disconnect (Inactive)             │
//!      └─────┬──────┘                                                 │
//!            │                                                        │
//!            │ timeout                                                │
//!            ▼                                                        │
//!      ┌──────────┐                                                   │
//!      │   Dead   │                last subscriber leaves             │
//!      └──────────┘◄──────────────────────────────────────────────────┘

// RTEMS-EXEC-MODEL-ALLOW(2): checked - these run and pass in the exec-backend
// suite.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::server::pv::{Attach, AttachHook, Attached};
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::RecordName;
use epics_ca_rs::protocol::{DBE_LOG, DBE_PROPERTY};
use tokio::sync::RwLock;

/// State of a cached PV in the gateway.
///
/// Corresponds to C++ `gatePvData` states:
/// `gatePvDead`, `gatePvConnect`, `gatePvInactive`, `gatePvActive`,
/// `gatePvDisconnect`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PvState {
    /// No upstream connection, no clients.
    Dead,
    /// Upstream connect in progress.
    Connecting,
    /// Upstream connected, no downstream channel open.
    Inactive,
    /// Upstream connected, ≥1 downstream channel open.
    Active,
    /// Upstream connection lost, cleanup pending.
    Disconnect,
}

impl PvState {
    /// Whether the gateway considers this PV "exists" for downstream search.
    pub fn is_existent(self) -> bool {
        matches!(self, Self::Inactive | Self::Active)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum UpstreamState {
    Dead,
    Connecting,
    Connected,
    Disconnect,
}

/// What downstream clients have open on a PV, across its shadow lives, as
/// the server's attach hook counts it: C counts a vc's channels as the
/// server creates and destroys them (gateVc.cc `addChan` / `removeChan`), so
/// a PV is `Active` exactly while one is open (gatePv.cc:384-405, 433-447).
/// No-cache, the open monitors hold the upstream value and property monitors
/// (gatePv.cc:1737-1753); archiving, those selecting `DBE_LOG` hold the log
/// monitor (gatePv.cc:1707-1712).
#[derive(Debug, Default)]
pub struct Attachments {
    open: parking_lot::Mutex<Open>,
    changed: tokio::sync::Notify,
    told: std::sync::OnceLock<UseTold>,
}

/// Told, with no attach or close landing until it returns, that the first
/// channel opened (`true`) or the last one closed.
struct UseTold(Box<dyn Fn(&Attachments, bool) + Send + Sync>);

impl std::fmt::Debug for UseTold {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("UseTold")
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Open {
    pub channels: usize,
    pub monitors: usize,
    /// Monitors selecting `DBE_PROPERTY`.
    pub property: usize,
    /// Monitors selecting `DBE_LOG` but not `DBE_PROPERTY`: C takes a mask
    /// with both as property-only (gateVc.cc:1219-1223) and opens the log
    /// monitor only for a log client (gatePv.cc:1707-1712).
    pub log: usize,
    /// Monitors selecting both: not log monitors to C, but each log post
    /// reaches them as it reaches those.
    pub log_property: usize,
    /// When the last channel closed.
    pub idle_since: Option<Instant>,
}

impl Attachments {
    pub fn open(&self) -> Open {
        *self.open.lock()
    }

    /// Count `what` open until the result drops.
    pub fn attach(self: &Arc<Self>, what: Attach) -> Attached {
        let counted = Counted::of(what);
        self.apply(counted, Open::add);
        Box::new(Detach {
            from: self.clone(),
            counted,
        })
    }

    /// The hook a shadow PV counts its channels and monitors into.
    pub fn hook(self: &Arc<Self>) -> AttachHook {
        let attachments = self.clone();
        Arc::new(move |what| attachments.attach(what))
    }

    /// `f` of the counts, with no attach or close landing until it returns.
    pub(crate) fn hold<T>(&self, f: impl FnOnce(&Open) -> T) -> T {
        f(&self.open.lock())
    }

    /// Tell `told` from now on whether a channel is open, each time that
    /// changes. The first one given stays.
    #[cfg(tokio_backend)]
    pub(crate) fn tell_use(&self, told: impl Fn(&Self, bool) + Send + Sync + 'static) {
        let _ = self.told.set(UseTold(Box::new(told)));
    }

    /// Resolves at the next change of whether monitors, property monitors or
    /// log monitors are open, or at once for one since the last wait.
    pub async fn interest_changed(&self) {
        self.changed.notified().await
    }

    fn apply(&self, counted: Counted, step: fn(&mut Open, Counted)) {
        let mut open = self.open.lock();
        let before = open.interest();
        let used = open.channels > 0;
        step(&mut open, counted);
        if open.interest() != before {
            self.changed.notify_one();
        }
        if used != (open.channels > 0)
            && let Some(UseTold(told)) = self.told.get()
        {
            told(self, !used);
        }
    }
}

/// What one attachment added to the counts.
#[derive(Debug, Clone, Copy)]
struct Counted {
    channel: bool,
    monitor: bool,
    property: bool,
    log: bool,
    log_property: bool,
}

impl Counted {
    fn of(what: Attach) -> Self {
        match what {
            Attach::Channel => Self {
                channel: true,
                monitor: false,
                property: false,
                log: false,
                log_property: false,
            },
            Attach::Monitor { mask } => Self {
                channel: false,
                monitor: true,
                property: mask & DBE_PROPERTY != 0,
                log: mask & DBE_LOG != 0 && mask & DBE_PROPERTY == 0,
                log_property: mask & DBE_LOG != 0 && mask & DBE_PROPERTY != 0,
            },
        }
    }
}

impl Open {
    /// Monitors a `DBE_LOG` post reaches.
    pub fn log_selecting(&self) -> usize {
        self.log + self.log_property
    }

    fn interest(&self) -> [bool; 3] {
        [self.monitors > 0, self.property > 0, self.log > 0]
    }

    fn add(&mut self, c: Counted) {
        self.channels += usize::from(c.channel);
        self.monitors += usize::from(c.monitor);
        self.property += usize::from(c.property);
        self.log += usize::from(c.log);
        self.log_property += usize::from(c.log_property);
    }

    fn remove(&mut self, c: Counted) {
        self.channels -= usize::from(c.channel);
        self.monitors -= usize::from(c.monitor);
        self.property -= usize::from(c.property);
        self.log -= usize::from(c.log);
        self.log_property -= usize::from(c.log_property);
        if c.channel && self.channels == 0 {
            self.idle_since = Some(Instant::now());
        }
    }
}

struct Detach {
    from: Arc<Attachments>,
    counted: Counted,
}

impl Drop for Detach {
    fn drop(&mut self) {
        self.from.apply(self.counted, Open::remove);
    }
}

/// What a PV's events leave in its entry, under a lock of its own that
/// nothing waits under: an event is stored where waiting for the entry's lock
/// would hold up the events of every other PV.
#[derive(Debug, Clone, Default)]
pub(crate) struct EventData(Arc<parking_lot::Mutex<Stored>>);

#[derive(Debug, Default)]
struct Stored {
    last: Option<Snapshot>,
    count: u64,
}

impl EventData {
    /// [`GwPvEntry::update`].
    pub(crate) fn update(&self, snap: Snapshot) -> bool {
        self.store(snap, 1)
    }

    /// [`GwPvEntry::set_event_data`].
    pub(crate) fn set(&self, snap: Snapshot) -> bool {
        self.store(snap, 0)
    }

    fn store(&self, snap: Snapshot, events: u64) -> bool {
        let alarm = |s: &Snapshot| (s.alarm.status, s.alarm.severity);
        let new = alarm(&snap);
        let mut stored = self.0.lock();
        stored.count += events;
        let old = stored.last.replace(snap);
        drop(stored);
        old.is_none_or(|old| alarm(&old) != new)
    }

    /// The event data, `first` made it while there is none.
    pub(crate) fn get_or_set(&self, first: impl FnOnce() -> Snapshot) {
        self.0.lock().last.get_or_insert_with(first);
    }

    fn clear(&self) {
        let old = self.0.lock().last.take();
        drop(old);
    }

    fn end_life(&self) {
        drop(std::mem::take(&mut *self.0.lock()));
    }
}

/// One PV in the gateway cache.
///
/// Tracks the upstream connection state, the most recent value snapshot
/// (for serving cached reads), what downstream clients have open on it,
/// and timing information for cleanup heuristics.
#[derive(Debug)]
pub struct GwPvEntry {
    /// Upstream PV name (after alias resolution).
    pub name: RecordName,
    upstream: UpstreamState,
    /// Whether the name is served from one of the gateway's own PVs, so there
    /// is no PV upstream: no statistic counts it and no report lists it, as C
    /// keeps its stats out of its `pv_list`.
    pub(crate) follows_own: bool,
    pub attachments: Arc<Attachments>,
    data: EventData,
    /// When the current state was entered. Used by cleanup to evict
    /// PVs that have been Inactive/Dead/Disconnect for too long.
    pub state_since: Instant,
    /// cumulative time spent in any "upstream alive" state
    /// (Inactive or Active). Updated by `set_upstream` whenever the
    /// previous state was alive and we transition out.
    pub total_alive: Duration,
    /// Cumulative time spent in any "upstream not alive" state
    /// (Connecting / Dead / Disconnect). Updated symmetrically.
    pub total_dead: Duration,
}

impl GwPvEntry {
    /// Create a new entry in the `Connecting` state.
    pub fn new_connecting(name: impl Into<RecordName>) -> Self {
        Self {
            name: name.into(),
            upstream: UpstreamState::Connecting,
            follows_own: false,
            attachments: Arc::default(),
            data: EventData::default(),
            state_since: Instant::now(),
            total_alive: Duration::ZERO,
            total_dead: Duration::ZERO,
        }
    }

    /// The lifecycle state: the upstream's, with a connected PV `Active`
    /// while a downstream channel is open on it.
    pub fn state(&self) -> PvState {
        self.state_with(&self.attachments.open())
    }

    fn state_with(&self, open: &Open) -> PvState {
        match self.upstream {
            UpstreamState::Dead => PvState::Dead,
            UpstreamState::Connecting => PvState::Connecting,
            UpstreamState::Disconnect => PvState::Disconnect,
            UpstreamState::Connected if open.channels > 0 => PvState::Active,
            UpstreamState::Connected => PvState::Inactive,
        }
    }

    pub fn upstream(&self) -> UpstreamState {
        self.upstream
    }

    /// Move the upstream half to `new` and reset the state timestamp.
    /// also accumulate the elapsed time into `total_alive`
    /// or `total_dead` based on the previous state, so operators
    /// can read per-PV uptime histograms via gateway stats.
    pub fn set_upstream(&mut self, new: UpstreamState) {
        if self.upstream != new {
            let elapsed = self.state_since.elapsed();
            if self.upstream == UpstreamState::Connected {
                self.total_alive = self.total_alive.saturating_add(elapsed);
            } else {
                self.total_dead = self.total_dead.saturating_add(elapsed);
            }
            self.upstream = new;
            self.state_since = Instant::now();
        }
    }

    /// How many downstream channels are open on the PV.
    pub fn subscriber_count(&self) -> usize {
        self.attachments.open().channels
    }

    /// Store an upstream value event as the event data, counted: whether
    /// its status or severity differ from the stored one's, as C
    /// `setEventData` returns `stat_sevr_changed` (gateVc.cc:572-666) —
    /// true with none stored.
    pub fn update(&mut self, snap: Snapshot) -> bool {
        self.data.update(snap)
    }

    /// [`Self::update`] for a read, which is no event: C `getTimeCB`
    /// stores its value the same way (gatePv.cc:1789-1794).
    pub fn set_event_data(&mut self, snap: Snapshot) -> bool {
        self.data.set(snap)
    }

    /// The event data, C vc `event_data`: the current life's last value
    /// event, or the no-cache connect read before one. `None` before
    /// either, and from the life's death.
    pub fn cached(&self) -> Option<Snapshot> {
        self.data.0.lock().last.clone()
    }

    /// The events received from upstream in this life.
    pub fn event_count(&self) -> u64 {
        self.data.0.lock().count
    }

    pub(crate) fn event_data(&self) -> EventData {
        self.data.clone()
    }

    /// End the event data with the life it belongs to, as C `death` deletes
    /// the vc holding it (gatePv.cc:599-601).
    pub fn clear_event_data(&mut self) {
        self.data.clear();
    }

    /// C `gatePvData::life` on the entry: connected, its event count the new
    /// life's (gatePv.cc:467).
    pub(crate) fn life(&mut self) {
        self.set_upstream(UpstreamState::Connected);
        self.data.0.lock().count = 0;
    }

    /// C `gatePvData::death` on the entry: disconnected, with neither the
    /// dead life's event data nor its event count (gatePv.cc:577, 599-601).
    pub(crate) fn death(&mut self) {
        self.set_upstream(UpstreamState::Disconnect);
        self.data.end_life();
    }

    /// Time elapsed in the current state: an `Inactive` PV's from the later
    /// of its connect and its last channel closing, as C `setInactiveTime`
    /// runs at both (gatePv.cc:446).
    pub fn time_in_state(&self) -> Duration {
        self.time_in_state_with(&self.attachments.open())
    }

    fn time_in_state_with(&self, open: &Open) -> Duration {
        let since = match self.state_with(open) {
            PvState::Inactive => open
                .idle_since
                .map_or(self.state_since, |idle| idle.max(self.state_since)),
            _ => self.state_since,
        };
        since.elapsed()
    }

    /// Whether the entry is past its state's timeout, C `connectCleanup` +
    /// `inactiveDeadCleanup`; an `Active` PV never is. A create that misses
    /// makes its entry `Dead` itself, so an expired `Connecting` one has its
    /// create still running or ended without a miss. Decided on `open`, the
    /// counts held ([`Attachments::hold`]) while what it decides is done.
    pub(crate) fn expired(&self, open: &Open, timeouts: &CacheTimeouts) -> bool {
        let timeout = match self.state_with(open) {
            PvState::Connecting => timeouts.connect_timeout,
            PvState::Inactive => timeouts.inactive_timeout,
            PvState::Dead => timeouts.dead_timeout,
            PvState::Disconnect => timeouts.disconnect_timeout,
            PvState::Active => return false,
        };
        self.time_in_state_with(open) > timeout
    }
}

/// Timeout configuration for cache cleanup.
///
/// Defaults match C++ ca-gateway:
/// - `connect_timeout`: 1s — drop Connecting PVs that don't reach Inactive
/// - `inactive_timeout`: 2h — drop Inactive PVs with no subscribers
/// - `dead_timeout`: 2min — drop Dead PVs after this delay
/// - `disconnect_timeout`: 2h — drop Disconnect PVs after this delay
#[derive(Debug, Clone, Copy)]
pub struct CacheTimeouts {
    pub connect_timeout: Duration,
    pub inactive_timeout: Duration,
    pub dead_timeout: Duration,
    pub disconnect_timeout: Duration,
}

impl Default for CacheTimeouts {
    fn default() -> Self {
        Self {
            connect_timeout: Duration::from_secs(1),
            inactive_timeout: Duration::from_secs(60 * 60 * 2),
            dead_timeout: Duration::from_secs(60 * 2),
            disconnect_timeout: Duration::from_secs(60 * 60 * 2),
        }
    }
}

/// Gateway PV cache.
///
/// Maps upstream PV name → cache entry. Each entry is wrapped in
/// `Arc<RwLock>` so multiple downstream client tasks and the upstream
/// event handler can share access.
///
/// Corresponds to C++ `gateServer::pv_list` (HashMap of `gatePvData`).
#[derive(Debug, Default)]
pub struct PvCache {
    entries: HashMap<RecordName, Arc<RwLock<GwPvEntry>>>,
}

impl PvCache {
    pub fn new() -> Self {
        Self::default()
    }

    /// Number of entries currently in the cache.
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Look up an entry by upstream name.
    pub fn get(&self, name: impl AsRef<[u8]>) -> Option<Arc<RwLock<GwPvEntry>>> {
        self.entries.get(name.as_ref()).cloned()
    }

    /// Insert a new entry, replacing any existing one with the same name.
    /// Returns the inserted Arc.
    pub fn insert(&mut self, entry: GwPvEntry) -> Arc<RwLock<GwPvEntry>> {
        let name = entry.name.clone();
        let arc = Arc::new(RwLock::new(entry));
        self.entries.insert(name, arc.clone());
        arc
    }

    /// Get an existing entry or create a new one in the `Connecting` state.
    pub fn get_or_create(&mut self, name: impl AsRef<[u8]>) -> Arc<RwLock<GwPvEntry>> {
        let name = name.as_ref();
        if let Some(arc) = self.entries.get(name) {
            return arc.clone();
        }
        self.insert(GwPvEntry::new_connecting(name))
    }

    /// Remove an entry by name: the upstream manager's, which takes the
    /// name's subscription with it.
    pub(crate) fn remove(&mut self, name: impl AsRef<[u8]>) -> Option<Arc<RwLock<GwPvEntry>>> {
        self.entries.remove(name.as_ref())
    }

    /// Every entry, by name.
    pub(crate) fn entries(&self) -> Vec<(RecordName, Arc<RwLock<GwPvEntry>>)> {
        self.entries
            .iter()
            .map(|(name, entry)| (name.clone(), entry.clone()))
            .collect()
    }

    /// All entry names (for stats / introspection).
    pub fn names(&self) -> Vec<RecordName> {
        self.entries.keys().cloned().collect()
    }

    /// Count entries by state, but for the ones serving a PV of the gateway's
    /// own.
    ///
    /// snapshots the per-entry Arcs first so the outer cache
    /// `&self` borrow (and therefore any caller-held outer
    /// `RwLock<PvCache>` read guard) is released before we begin
    /// awaiting per-entry RwLocks. Without the snapshot, every
    /// `entry.read().await` yield kept the outer borrow alive,
    /// blocking the cache resolver's writes for the duration of a
    /// large stats refresh.
    pub async fn count_by_state(&self, state: PvState) -> usize {
        let entries: Vec<Arc<RwLock<GwPvEntry>>> = self.entries.values().cloned().collect();
        let mut count = 0;
        for entry in entries {
            let entry = entry.read().await;
            if !entry.follows_own && entry.state() == state {
                count += 1;
            }
        }
        count
    }

    /// Like [`Self::count_by_state`] but returns counts for ALL
    /// states in a single pass — saves N×Vec_clone iterations when
    /// the caller wants a full breakdown (the typical Stats refresh
    /// case). Order: (Connecting, Active, Inactive, Dead, Disconnect).
    /// Returns `(connecting, active, inactive, dead, disconnect, vc)`.
    ///
    /// `vc` is the virtual-channel count: cache entries that currently
    /// have ≥1 attached downstream subscriber, regardless of upstream
    /// state. C ca-gateway's `total_vc` (`gateVc.cc:406,472`) is bumped
    /// per `gateVcData` create/destroy — i.e. per PV served to a
    /// downstream client — and is distinct from `total_pv` (cache size).
    /// A subscriber can be attached while the upstream is `Connecting` or
    /// `Disconnect`, so this is NOT the same as the `Active` count.
    pub async fn count_states(&self) -> (usize, usize, usize, usize, usize, usize) {
        let entries: Vec<Arc<RwLock<GwPvEntry>>> = self.entries.values().cloned().collect();
        let mut connecting = 0;
        let mut active = 0;
        let mut inactive = 0;
        let mut dead = 0;
        let mut disconnect = 0;
        let mut vc = 0;
        for entry in entries {
            let guard = entry.read().await;
            if guard.follows_own {
                continue;
            }
            if guard.subscriber_count() > 0 {
                vc += 1;
            }
            match guard.state() {
                PvState::Connecting => connecting += 1,
                PvState::Active => active += 1,
                PvState::Inactive => inactive += 1,
                PvState::Dead => dead += 1,
                PvState::Disconnect => disconnect += 1,
            }
        }
        (connecting, active, inactive, dead, disconnect, vc)
    }

    /// How many entries [`Self::count_states`] counts.
    pub(crate) async fn count_pvs(&self) -> usize {
        let (connecting, active, inactive, dead, disconnect, _) = self.count_states().await;
        connecting + active + inactive + dead + disconnect
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use epics_base_rs::types::EpicsValue;
    use epics_ca_rs::protocol::DBE_VALUE;
    use std::time::SystemTime;

    fn dummy_snapshot(v: f64) -> Snapshot {
        Snapshot::new(EpicsValue::Double(v), 0, 0, SystemTime::now())
    }

    #[test]
    fn pv_state_is_existent() {
        assert!(PvState::Inactive.is_existent());
        assert!(PvState::Active.is_existent());
        assert!(!PvState::Dead.is_existent());
        assert!(!PvState::Connecting.is_existent());
        assert!(!PvState::Disconnect.is_existent());
    }

    /// A connected PV is `Active` exactly while a channel is open on it: the
    /// first opens it, one of two closing leaves it, the last closes it.
    #[test]
    fn a_connected_pv_is_active_while_a_channel_is_open() {
        let mut e = GwPvEntry::new_connecting("TEMP");
        let first = e.attachments.attach(Attach::Channel);
        assert_eq!(e.state(), PvState::Connecting, "connecting stays so");
        e.set_upstream(UpstreamState::Connected);
        assert_eq!(e.state(), PvState::Active);
        let second = e.attachments.attach(Attach::Channel);
        drop(first);
        assert_eq!(e.state(), PvState::Active, "one of two closed");
        drop(second);
        assert_eq!(e.state(), PvState::Inactive, "the last closed");
        assert_eq!(e.subscriber_count(), 0);
    }

    /// A monitor counts as a monitor, and as a property or log monitor by
    /// the classes its mask selects, one selecting both only as a property
    /// monitor; a channel is no monitor.
    #[test]
    fn a_monitor_counts_by_the_classes_it_selects() {
        let a = Arc::new(Attachments::default());
        let held = [
            a.attach(Attach::Channel),
            a.attach(Attach::Monitor { mask: DBE_VALUE }),
            a.attach(Attach::Monitor {
                mask: DBE_VALUE | DBE_PROPERTY,
            }),
            a.attach(Attach::Monitor {
                mask: DBE_LOG | DBE_PROPERTY,
            }),
            a.attach(Attach::Monitor {
                mask: DBE_LOG | DBE_VALUE,
            }),
        ];
        let open = a.open();
        assert_eq!(
            (
                open.channels,
                open.monitors,
                open.property,
                open.log,
                open.log_property
            ),
            (1, 4, 2, 1, 1)
        );
        drop(held);
        let open = a.open();
        assert_eq!(
            (
                open.channels,
                open.monitors,
                open.property,
                open.log,
                open.log_property
            ),
            (0, 0, 0, 0, 0)
        );
    }

    /// The task following the monitors is woken when the first monitor of a
    /// class opens and when the last closes, and not between.
    #[test]
    fn interest_changes_only_at_the_first_and_the_last_monitor() {
        use std::future::Future;
        use std::task::{Context, Poll, Waker};
        let a = Arc::new(Attachments::default());
        let woken = |a: &Attachments| {
            let wait = std::pin::pin!(a.interest_changed());
            wait.poll(&mut Context::from_waker(Waker::noop())) == Poll::Ready(())
        };
        let value = |a: &Arc<Attachments>| a.attach(Attach::Monitor { mask: DBE_VALUE });
        let first = value(&a);
        assert!(woken(&a), "the first monitor");
        let second = value(&a);
        let channel = a.attach(Attach::Channel);
        drop(first);
        assert!(
            !woken(&a),
            "a second monitor, a channel, one of two closing"
        );
        drop(second);
        assert!(woken(&a), "the last monitor");
        drop(channel);
        assert!(!woken(&a), "a channel closing");
    }

    /// An `Inactive` PV's time in its state runs from its last channel's
    /// close, not from its connect.
    #[test]
    fn an_inactive_pv_is_idle_from_its_last_channel() {
        let mut e = GwPvEntry::new_connecting("TEMP");
        e.set_upstream(UpstreamState::Connected);
        let connected = e.state_since;
        drop(e.attachments.attach(Attach::Channel));
        let idle = e.attachments.open().idle_since.expect("closed");
        assert!(idle >= connected);
        assert!(e.time_in_state() <= idle.elapsed());
    }

    #[test]
    fn entry_update_increments_event_count() {
        let mut e = GwPvEntry::new_connecting("TEMP");
        assert_eq!(e.event_count(), 0);
        assert!(e.cached().is_none());

        e.update(dummy_snapshot(1.0));
        assert_eq!(e.event_count(), 1);
        assert!(e.cached().is_some());

        e.update(dummy_snapshot(2.0));
        assert_eq!(e.event_count(), 2);
    }

    #[tokio::test]
    async fn cache_get_or_create() {
        let mut cache = PvCache::new();
        assert!(cache.is_empty());

        let arc1 = cache.get_or_create("TEMP");
        assert_eq!(cache.len(), 1);
        assert_eq!(arc1.read().await.state(), PvState::Connecting);

        // Repeated call returns same Arc
        let arc2 = cache.get_or_create("TEMP");
        assert!(Arc::ptr_eq(&arc1, &arc2));
        assert_eq!(cache.len(), 1);

        // Different name → new entry
        cache.get_or_create("PRESSURE");
        assert_eq!(cache.len(), 2);
    }

    #[tokio::test]
    async fn cache_count_by_state() {
        let mut cache = PvCache::new();
        let a = cache.insert(GwPvEntry::new_connecting("A"));
        let b = cache.insert(GwPvEntry::new_connecting("B"));
        let _c = cache.insert(GwPvEntry::new_connecting("C"));

        let mut a = a.write().await;
        a.set_upstream(UpstreamState::Connected);
        let _channel = a.attachments.attach(Attach::Channel);
        drop(a);
        b.write().await.set_upstream(UpstreamState::Connected);

        assert_eq!(cache.count_by_state(PvState::Connecting).await, 1);
        assert_eq!(cache.count_by_state(PvState::Inactive).await, 1);
        assert_eq!(cache.count_by_state(PvState::Active).await, 1);
        assert_eq!(cache.count_by_state(PvState::Dead).await, 0);
    }

    /// A `Dead` entry past `dead_timeout` is evicted; an `Active` one,
    /// with a channel open, never is.
    #[test]
    fn an_entry_past_its_state_timeout_is_evicted_unless_active() {
        let mut dead = GwPvEntry::new_connecting("DEAD");
        dead.set_upstream(UpstreamState::Dead);
        let mut active = GwPvEntry::new_connecting("ALIVE");
        active.set_upstream(UpstreamState::Connected);
        let _channel = active.attachments.attach(Attach::Channel);
        let timeouts = CacheTimeouts {
            dead_timeout: Duration::ZERO,
            inactive_timeout: Duration::ZERO,
            ..CacheTimeouts::default()
        };
        let expired = |e: &GwPvEntry| e.attachments.hold(|open| e.expired(open, &timeouts));
        assert!(expired(&dead));
        assert!(!expired(&active));
    }

    #[test]
    fn a_connecting_entry_expires_past_its_timeout() {
        let stuck = GwPvEntry::new_connecting("STUCK");
        let past = CacheTimeouts {
            connect_timeout: Duration::ZERO,
            ..CacheTimeouts::default()
        };
        let open = stuck.attachments.open();
        assert!(stuck.expired(&open, &past));
        assert!(!stuck.expired(&open, &CacheTimeouts::default()));
    }
}
