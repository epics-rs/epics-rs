//! Gateway statistics.
//!
//! Tracks runtime metrics and exposes them as PVs hosted by the gateway's
//! own shadow [`PvDatabase`]. Downstream clients can read these PVs to
//! monitor the gateway itself (`gateway:totalPvs`, `gateway:vcCount`, etc.).
//!
//! Corresponds to C++ `gateStat`.
//!
//! ## Exposed PVs
//!
//! All names use the configurable prefix (default `"gateway:"`). Each has its
//! description in a string PV of its own, `<prefix><name>.DESC`, as C's do.
//!
//! Native names:
//!
//! | PV | Type | Description |
//! |----|------|-------------|
//! | `<prefix>totalPvs` | Long | Total entries in the cache (all states) |
//! | `<prefix>upstreamCount` | Long | Active upstream subscriptions |
//! | `<prefix>connectingCount` | Long | PVs in Connecting state |
//! | `<prefix>activeCount` | Long | PVs in Active state |
//! | `<prefix>inactiveCount` | Long | PVs in Inactive state |
//! | `<prefix>deadCount` | Long | PVs in Dead state |
//! | `<prefix>eventRate` | Double | Events/sec averaged over stats interval |
//! | `<prefix>totalEvents` | Long | Cumulative event count |
//! | `<prefix>heartbeat` | Long | Incrementing heartbeat counter |
//! | `<prefix>putCount` | Long | Cumulative put count (for putlog) |
//! | `<prefix>readOnlyRejects` | Long | Puts the access check refused after the client was granted the write (all of them under `--putlog-all`) |
//! | `<prefix>perHostConnections` | Long | Distinct downstream client hosts |
//!
//! C++ ca-gateway compatibility aliases — kept so dashboards
//! and scripts written against the C source's `gateServer.cc:1903-1965`
//! names keep working against the Rust gateway:
//!
//! All C gateStat PVs are served as DBR_DOUBLE (`gateStat.cc:27`
//! `#define STAT_DOUBLE`), so these C-name aliases are Double even for
//! integer counts, matching the native type a C-compat client sees.
//!
//! | PV | Type | Maps to |
//! |----|------|---------|
//! | `<prefix>vctotal` | Double | total_vc — entries with ≥1 downstream client |
//! | `<prefix>pvtotal` | Double | total_pv — cache size (all real PVs) |
//! | `<prefix>connected` | Double | active + inactive (upstream-alive) |
//! | `<prefix>active` | Double | activeCount |
//! | `<prefix>inactive` | Double | inactiveCount |
//! | `<prefix>unconnected` | Double | connecting + dead + disconnect (statUnconnected) |
//! | `<prefix>dead` | Double | deadCount |
//! | `<prefix>connecting` | Double | connectingCount |
//! | `<prefix>disconnected` | Double | disconnect-state count (statDisconnected) |
//! | `<prefix>clientEventRate` | Double | eventRate |
//! | `<prefix>clientPostRate` | Double | postEventCount rate — monitor posts fanned downstream/sec |
//! | `<prefix>existTestRate` | Double | pvExistTest (search) resolutions/sec — separate from eventRate |
//! | `<prefix>loopRate` | Double | loopCount rate — maintenance-tick iterations/sec |
//! | `<prefix>cpuFract` | Double | Process CPU fraction over the interval (Linux `/proc/self/stat`; left at last value where procfs is absent) |
//! | `<prefix>load` | Double | 1-minute system load average (Linux `/proc/loadavg`; left at last value where procfs is absent) |
//! | `<prefix>serverEventRate` | Double | Downstream CA-server `subscription_events_processed` rate (0.0 until a `CaServer` stats handle is installed) |
//! | `<prefix>serverPostRate` | Double | Downstream CA-server `subscription_events_posted` rate (0.0 until a `CaServer` stats handle is installed) |
//!
//! C ca-gateway compiles `RATE_STATS` and `CAS_DIAGNOSTICS` on by
//! default (`configure/CONFIG_SITE:60,69`), so its `initStats`
//! (`gateServer.cc:1976-2028`) always registers all eight rate/diag
//! names above. `clientEventRate`/`clientPostRate`/`existTestRate`/
//! `loopRate` map onto live tokio-side counters. `cpuFract`/`load`
//! map onto the same kernel sources the C gateway reads — process
//! CPU jiffies from `/proc/<pid>/stat` (C `linuxCpuTimeDiff`,
//! `gateServer.cc:2335`) and the 1-minute load average (C
//! `getloadavg`, `gateServer.cc:2231`) — and fall back to leaving the
//! PV at its last value on a platform without procfs (mirroring the
//! `fd` PV). `serverEventRate`/`serverPostRate` derive from the CAS
//! server's `subscriptionEventsProcessed`/`Posted` counters
//! (`gateServer.cc:2147-2148`), which in the Rust split live in the
//! downstream `epics-ca-rs` `CaServer`. The gateway snapshots that
//! server's [`ServerStats`] `Arc` before `run` consumes the server and
//! installs it via [`Stats::install_server_stats`]; `refresh` then posts
//! the per-interval delta of each counter. Until a handle is installed
//! (e.g. a stats-only unit test) both are served as a constant `0.0`
//! (resolved, not does-not-exist).
//!
//! RATE_STATS internals (B5) — tokio-model equivalents of the C++
//! ca-gateway `gateServer` RATE_STATS counters from `gateServer.cc`.
//! The C source increments these inside its event-driven main loop;
//! the Rust port increments atomic counters at the equivalent points
//! (events received from upstream, monitor posts fanned out
//! downstream, run-loop iterations):
//!
//! | PV | Type | Maps to |
//! |----|------|---------|
//! | `<prefix>fd` | Double | Current open file-descriptor count (Rust-native; C serves `statFd` only under the non-default `USE_FDS` build) |
//! | `<prefix>clientEventCount` | Long | Cumulative upstream events received (Rust-native, no C name) |
//! | `<prefix>postEventCount` | Long | Cumulative monitor posts fanned downstream |
//! | `<prefix>loopCount` | Long | Cumulative gateway run-loop iterations |

// RTEMS-EXEC-MODEL-ALLOW(11): checked - these run and pass in the exec-backend
// suite.

use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, OnceLock};
use std::time::Instant;

use epics_base_rs::error::DbStatus;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::pv::{ProcessVariable, PvMetadata, WriteForward, WriteHook};
use epics_base_rs::server::snapshot::DisplayInfo;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::server::ServerStats;
use tokio::sync::{Mutex, RwLock};

use super::cache::PvCache;

/// What one of the gateway's own PVs serves besides its value, an entry of
/// C's stat table (`gateServer::initStats`, gateServer.cc:1900-2095).
#[derive(Clone, Copy)]
pub(super) struct OwnPvInfo {
    pub(super) desc: &'static str,
    pub(super) units: &'static str,
    pub(super) precision: i16,
}

impl OwnPvInfo {
    pub(super) const fn count(desc: &'static str) -> Self {
        Self {
            desc,
            units: "",
            precision: 0,
        }
    }

    const fn rate(desc: &'static str) -> Self {
        Self {
            desc,
            units: "Hz",
            precision: 2,
        }
    }

    const fn fraction(desc: &'static str) -> Self {
        Self {
            desc,
            units: "",
            precision: 3,
        }
    }
}

/// Refuse a client's write to a PV the gateway alone sets, as
/// `gateServer::processStat` answers one to a stat `S_casApp_noSupport`
/// (gateServer.cc:1864-1866). C has posted the written value by then
/// (gateStat.cc:261-264); here it is never stored.
fn refuse_write() -> WriteHook {
    Arc::new(|_write, _ctx| {
        Box::pin(async { Err::<WriteForward, _>(DbStatus::CAS_APP_NO_SUPPORT) })
    })
}

/// Host the gateway's own PV `name`, whose client writes go to `write`, and
/// its description as `<name>.DESC` (gateServer.cc:2097-2101).
pub(super) fn publish_own_pv(
    db: &PvDatabase,
    name: &str,
    init: EpicsValue,
    info: OwnPvInfo,
    write: WriteHook,
) {
    let pv = ProcessVariable::new(name, init);
    pv.set_metadata(PvMetadata {
        display: Some(DisplayInfo {
            units: info.units.into(),
            precision: info.precision,
            ..Default::default()
        }),
        ..Default::default()
    });
    pv.set_write_hook(write);
    let desc = ProcessVariable::new(format!("{name}.DESC"), EpicsValue::String(info.desc.into()));
    desc.set_write_hook(refuse_write());
    for pv in [pv, desc] {
        let name = pv.name.clone();
        if let Err(e) = db.add_simple_pv(pv) {
            tracing::warn!(
                pv = %name,
                error = %e,
                "ca_gateway: own PV not published (name already in use)"
            );
        }
    }
}

/// Insert the C stat-PV namespace separator.
///
/// C ca-gateway builds every stat/control PV name as
/// `sprintf("%s:%s", stat_prefix, name)` (`gateServer.cc:2097-2101`): the
/// configured `-prefix` is the bare namespace and the `:` is inserted at
/// publish time. Rust previously baked the separator into the prefix
/// string, so `--stats-prefix gateway` produced `gatewayvctotal` instead
/// of `gateway:vctotal`. Normalise once here (the single owner consumed by
/// both [`Stats`] and the control-PV publisher) so the bare prefix
/// contract is uniform. The empty string is the "stats disabled" sentinel
/// and is returned unchanged.
pub(crate) fn prefix_with_separator(bare: &str) -> String {
    if bare.is_empty() {
        String::new()
    } else {
        format!("{bare}:")
    }
}

/// The default stats-PV prefix when none is supplied on the command line.
///
/// C ca-gateway defaults `-prefix` to the host name, falling back to
/// `gateway` when the name is unavailable (`gateServer.cc:1877-1891`).
/// Returned as the bare namespace; the `:` separator is added by
/// `prefix_with_separator` at publish time.
pub fn default_stats_prefix() -> String {
    // C takes `uname().nodename` (gateResources.cc:125-128); the stats PV
    // names here are text, so a non-UTF-8 name is replaced.
    match epics_base_rs::runtime::env::hostname() {
        Some(host) if !host.is_empty() => String::from_utf8_lossy(&host).into_owned(),
        _ => "gateway".to_string(),
    }
}

/// Gateway runtime statistics.
pub struct Stats {
    prefix: String,
    /// Cumulative event count from upstream (incremented in cache updater).
    pub total_events: AtomicU64,
    /// Cumulative put count.
    pub put_count: AtomicU64,
    /// Puts [`Self::record_readonly_reject`] counted.
    pub read_only_rejects: AtomicU64,
    /// Heartbeat counter.
    pub heartbeat: AtomicU64,
    /// B5 RATE_STATS: cumulative monitor posts fanned out to the
    /// downstream shadow database. Incremented once per
    /// `put_pv_and_post` in the upstream forwarding task. Mirrors C++
    /// ca-gateway `gateServer::postEventCount`.
    pub post_event_count: AtomicU64,
    /// B5 RATE_STATS: cumulative gateway run-loop iterations. The C++
    /// gateway increments this per fdManager event-loop pass; the
    /// tokio port has no single event loop, so it is incremented once
    /// per periodic maintenance tick (cleanup / stats / heartbeat
    /// timers each call `record_loop`). Mirrors `gateServer::loopCount`.
    pub loop_count: AtomicU64,
    /// The circuits open from each downstream client host.
    per_host: Mutex<HashMap<String, usize>>,
    /// Cumulative `pvExistTest` count: one per downstream search, whatever
    /// it answers.
    /// C ca-gateway tracks this separately as `exist_count` and exposes
    /// it as the `existTestRate` stat (`gateServer.cc:1497,1991`); it is
    /// NOT an upstream event and must not feed `total_events` /
    /// `clientEventCount` / `eventRate`.
    pub exist_count: AtomicU64,
    /// Last refresh timestamp for event rate calculation.
    last_refresh: Mutex<Instant>,
    /// Last total_events value at refresh time, for delta calculation.
    last_total_events: AtomicU64,
    /// Last exist_count value at refresh time, for existTestRate delta.
    last_exist_count: AtomicU64,
    /// Last post_event_count at refresh time, for clientPostRate delta
    /// (C `statPostEventRate`, gateServer.cc:2189-2195).
    last_post_event_count: AtomicU64,
    /// Last loop_count at refresh time, for loopRate delta
    /// (C `statLoopRate`, gateServer.cc:2204-2205).
    last_loop_count: AtomicU64,
    /// Total process CPU jiffies (utime + stime from `/proc/self/stat`)
    /// at the last refresh, for the cpuFract delta (C `linuxCpuTimeDiff`
    /// keeps `prevutime`/`prevstime` statics, gateServer.cc:2337-2338).
    /// Seeded with the process's current jiffies at construction so the
    /// first refresh reports CPU used since startup, not since boot.
    last_cpu_jiffies: AtomicU64,
    /// Last `subscription_events_processed` value at refresh time, for
    /// the serverEventRate delta (C `statServerEventRate`, sampled from
    /// `subscriptionEventsProcessed`, gateServer.cc:2147,2238-2240).
    last_server_events_processed: AtomicU64,
    /// Last `subscription_events_posted` value at refresh time, for the
    /// serverPostRate delta (C `statServerEventRequestRate`, sampled from
    /// `subscriptionEventsPosted`, gateServer.cc:2148,2243-2245).
    last_server_events_posted: AtomicU64,
    /// Cumulative subscription-event counters of the gateway's downstream
    /// CA server (epics-ca-rs `ServerStats`). Installed once via
    /// [`Self::install_server_stats`] after the `CaServer` is built;
    /// `serverEventRate`/`serverPostRate` stay 0.0 until then (e.g. a
    /// stats-only unit test with no downstream server). The `Arc` keeps
    /// the counters alive after `CaServer::run` consumes the server.
    server_stats: OnceLock<Arc<ServerStats>>,
}

impl Stats {
    pub fn new(prefix: String) -> Self {
        Self {
            prefix,
            total_events: AtomicU64::new(0),
            put_count: AtomicU64::new(0),
            read_only_rejects: AtomicU64::new(0),
            heartbeat: AtomicU64::new(0),
            post_event_count: AtomicU64::new(0),
            loop_count: AtomicU64::new(0),
            exist_count: AtomicU64::new(0),
            per_host: Mutex::new(HashMap::new()),
            last_refresh: Mutex::new(Instant::now()),
            last_total_events: AtomicU64::new(0),
            last_exist_count: AtomicU64::new(0),
            last_post_event_count: AtomicU64::new(0),
            last_loop_count: AtomicU64::new(0),
            // Seed with the current process CPU jiffies so the first
            // cpuFract delta is "since gateway start", mirroring the C
            // timer's first-tick capture of cpuPrevCount
            // (gateServer.cc:2161). 0 on a platform without procfs.
            last_cpu_jiffies: AtomicU64::new(proc_self_cpu_jiffies().unwrap_or(0)),
            last_server_events_processed: AtomicU64::new(0),
            last_server_events_posted: AtomicU64::new(0),
            server_stats: OnceLock::new(),
        }
    }

    /// Install the gateway's downstream CA-server cumulative
    /// subscription-event counters so [`Self::refresh`] can derive
    /// `serverEventRate`/`serverPostRate` from their per-interval delta.
    ///
    /// Called once after the downstream `CaServer` is built and before
    /// `CaServer::run` consumes it (the `Arc` keeps the counters alive
    /// afterwards). Idempotent: a second call is ignored. Until set, both
    /// server-rate PVs are posted as a constant 0.0.
    pub fn install_server_stats(&self, server_stats: Arc<ServerStats>) {
        let _ = self.server_stats.set(server_stats);
    }

    /// Record an upstream event. Only the upstream CA monitor callback
    /// (`upstream.rs`) calls this — a `pvExistTest` search resolution is
    /// NOT an upstream event (use [`Self::record_exist_test`]).
    pub fn record_event(&self) {
        self.total_events.fetch_add(1, Ordering::Relaxed);
    }

    /// Record a downstream search. C ca-gateway bumps a separate
    /// `exist_count` first thing in `pvExistTest` (`gateServer.cc:1497`),
    /// feeding the `existTestRate` stat — it does not touch the upstream
    /// event counters.
    pub fn record_exist_test(&self) {
        self.exist_count.fetch_add(1, Ordering::Relaxed);
    }

    /// Record a put operation.
    pub fn record_put(&self) {
        self.put_count.fetch_add(1, Ordering::Relaxed);
    }

    /// B5: record a monitor post fanned out to the downstream shadow
    /// database. Called once per `put_pv_and_post` in the upstream
    /// forwarding task.
    pub fn record_post_event(&self) {
        self.post_event_count.fetch_add(1, Ordering::Relaxed);
    }

    /// B5: record one gateway run-loop iteration. Called from each
    /// periodic maintenance tick (cleanup / stats / heartbeat).
    pub fn record_loop(&self) {
        self.loop_count.fetch_add(1, Ordering::Relaxed);
    }

    /// Record a put the access check refused: under a put log of every write
    /// each one, else only one a reload refuses before its client has been
    /// told of the change, as the CA server answers the others itself.
    pub fn record_readonly_reject(&self) {
        self.read_only_rejects.fetch_add(1, Ordering::Relaxed);
    }

    /// Count a circuit opened from downstream client `host`.
    pub async fn record_host(&self, host: &str) {
        *self
            .per_host
            .lock()
            .await
            .entry(host.to_string())
            .or_default() += 1;
    }

    /// Count a circuit from `host` closed, forgetting the host with its
    /// last one.
    pub async fn forget_host(&self, host: &str) {
        let mut per_host = self.per_host.lock().await;
        if let Some(open) = per_host.get_mut(host) {
            *open -= 1;
            if *open == 0 {
                per_host.remove(host);
            }
        }
    }

    /// Downstream client hosts with a circuit open.
    pub async fn host_count(&self) -> usize {
        self.per_host.lock().await.len()
    }

    /// Pre-register all stats PVs in the shadow database with placeholder values.
    /// Called once during gateway build.
    pub async fn publish_initial(&self, db: &PvDatabase) {
        let p = &self.prefix;
        if p.is_empty() {
            return;
        }
        let (count, rate, fraction) = (OwnPvInfo::count, OwnPvInfo::rate, OwnPvInfo::fraction);
        for (suffix, init, info) in [
            ("totalPvs", EpicsValue::Long(0), count("Cached PVs")),
            (
                "upstreamCount",
                EpicsValue::Long(0),
                count("Upstream Subscriptions"),
            ),
            (
                "connectingCount",
                EpicsValue::Long(0),
                count("Connecting PVs"),
            ),
            ("activeCount", EpicsValue::Long(0), count("Active PVs")),
            ("inactiveCount", EpicsValue::Long(0), count("Inactive PVs")),
            ("deadCount", EpicsValue::Long(0), count("Dead PVs")),
            ("eventRate", EpicsValue::Double(0.0), rate("Event Rate")),
            ("totalEvents", EpicsValue::Long(0), count("Total Events")),
            ("heartbeat", EpicsValue::Long(0), count("Gateway heartbeat")),
            ("putCount", EpicsValue::Long(0), count("Total Puts")),
            (
                "readOnlyRejects",
                EpicsValue::Long(0),
                count("Rejected Puts"),
            ),
            (
                "perHostConnections",
                EpicsValue::Long(0),
                count("Client Hosts"),
            ),
            // aliases matching C++ ca-gateway (gateServer.cc:
            // 1903-1965) so dashboards/scripts written against the C
            // names keep working. Connected = active + inactive
            // (both are "upstream is alive"). pvtotal = total_pv (cache
            // size); vctotal = total_vc (entries with a downstream
            // client) — these are distinct counters in the C source.
            // C ca-gateway serves every gateStat PV as DBR_DOUBLE
            // (gateStat.cc:27 `#define STAT_DOUBLE` → bestExternalType()
            // = aitEnumFloat64, gateStat.cc:235-238). The C-name compat
            // aliases must therefore be Double, not Long, or a downstream
            // client sees a divergent native type at CREATE_CHANNEL.
            ("vctotal", EpicsValue::Double(0.0), count("Total VCs")),
            ("pvtotal", EpicsValue::Double(0.0), count("Total PVs")),
            ("connected", EpicsValue::Double(0.0), count("Connected PVs")),
            ("active", EpicsValue::Double(0.0), count("Active PVs")),
            ("inactive", EpicsValue::Double(0.0), count("Inactive PVs")),
            (
                "unconnected",
                EpicsValue::Double(0.0),
                count("Unconnected PVs"),
            ),
            ("dead", EpicsValue::Double(0.0), count("Dead PVs")),
            (
                "connecting",
                EpicsValue::Double(0.0),
                count("Connecting PVs"),
            ),
            (
                "disconnected",
                EpicsValue::Double(0.0),
                count("Disconnected PVs"),
            ),
            (
                "clientEventRate",
                EpicsValue::Double(0.0),
                rate("Client Event Rate"),
            ),
            // Downstream search-resolution rate. C ca-gateway exposes
            // `existTestRate` (gateServer.cc:1991) from a counter
            // separate from the upstream event counters.
            (
                "existTestRate",
                EpicsValue::Double(0.0),
                rate("Exist Test Rate"),
            ),
            // The remaining C RATE_STATS / CAS_DIAGNOSTICS rate names.
            // Both build macros are default-on (CONFIG_SITE:60,69), so a
            // default C build's initStats (gateServer.cc:1976-2028)
            // registers all eight rate/diag names; omitting these six
            // made a C-compat dashboard camonitoring them get
            // does-not-exist. These are pre-registered at 0.0 and
            // overwritten by refresh: clientPostRate/loopRate map onto the
            // post_event_count/loop_count counters, cpuFract/load onto the
            // procfs CPU/load sources (left at last value where procfs is
            // absent). serverEventRate/serverPostRate map onto the
            // downstream epics-ca-rs CaServer subscription-event counters
            // once a stats handle is installed, and stay 0.0 until then
            // (served, not absent). All are DBR_DOUBLE to match gateStat
            // STAT_DOUBLE.
            (
                "clientPostRate",
                EpicsValue::Double(0.0),
                rate("Client Post Rate"),
            ),
            ("loopRate", EpicsValue::Double(0.0), rate("Loop Rate")),
            (
                "cpuFract",
                EpicsValue::Double(0.0),
                fraction("CPU Fraction"),
            ),
            ("load", EpicsValue::Double(0.0), fraction("Load")),
            (
                "serverEventRate",
                EpicsValue::Double(0.0),
                rate("Server Event Rate"),
            ),
            (
                "serverPostRate",
                EpicsValue::Double(0.0),
                rate("Server Post Rate"),
            ),
            // B5: RATE_STATS internals — tokio-model equivalents of
            // the C++ ca-gateway gateServer counters. `fd` is Rust-native:
            // C's `statFd` is compiled in only under the non-default
            // `USE_FDS` build (gateServer.h:15 `//#define USE_FDS`,
            // statFd at h:106 under `#ifdef USE_FDS`; CONFIG_SITE never
            // defines it), so a default C build serves no fd PV. We serve
            // it as DBR_DOUBLE for consistency with the gateStat values.
            // clientEventCount/postEventCount/loopCount have no C-name
            // counterpart (C exposes rates, not raw counts), so they
            // stay Long as a Rust-native API surface.
            ("fd", EpicsValue::Double(0.0), count("FDs")),
            (
                "clientEventCount",
                EpicsValue::Long(0),
                count("Total Client Events"),
            ),
            (
                "postEventCount",
                EpicsValue::Long(0),
                count("Total Client Posts"),
            ),
            ("loopCount", EpicsValue::Long(0), count("Total Loops")),
        ] {
            publish_own_pv(db, &format!("{p}{suffix}"), init, info, refuse_write());
        }
    }

    /// Refresh stats PVs in the database from current cache + counters.
    /// Called periodically by the stats timer in the main event loop.
    pub async fn refresh(
        &self,
        cache: &RwLock<PvCache>,
        db: &PvDatabase,
        cache_size: usize,
        upstream_count: usize,
    ) {
        if self.prefix.is_empty() {
            return;
        }

        // Compute counts by state via the single-pass count_states
        // helper. Snapshot inside count_states releases the
        // per-entry Arc borrows once collected, so the outer
        // `cache.read().await` doesn't span the per-entry awaits.
        let cache_guard = cache.read().await;
        let (connecting, active, inactive, dead, disconnect, vc) = cache_guard.count_states().await;
        drop(cache_guard);

        // Compute event rate over the interval since last refresh
        let now = Instant::now();
        let mut last = self.last_refresh.lock().await;
        let elapsed = now.duration_since(*last).as_secs_f64();
        *last = now;
        drop(last);

        let total_events = self.total_events.load(Ordering::Relaxed);
        let last_events = self.last_total_events.swap(total_events, Ordering::Relaxed);
        let delta = total_events.saturating_sub(last_events);
        let event_rate = if elapsed > 0.0 {
            delta as f64 / elapsed
        } else {
            0.0
        };

        // Exist-test rate from its own counter (C `existTestRate`,
        // gateServer.cc:1991) — independent of the upstream event rate.
        let exist_count = self.exist_count.load(Ordering::Relaxed);
        let last_exist = self.last_exist_count.swap(exist_count, Ordering::Relaxed);
        let exist_delta = exist_count.saturating_sub(last_exist);
        let exist_test_rate = if elapsed > 0.0 {
            exist_delta as f64 / elapsed
        } else {
            0.0
        };

        let put_count = self.put_count.load(Ordering::Relaxed);
        let readonly = self.read_only_rejects.load(Ordering::Relaxed);
        let heartbeat = self.heartbeat.load(Ordering::Relaxed);
        let host_count = self.host_count().await;

        // B5 RATE_STATS internals.
        let post_event_count = self.post_event_count.load(Ordering::Relaxed);
        let loop_count = self.loop_count.load(Ordering::Relaxed);
        // clientPostRate (C `statPostEventRate`) and loopRate (C
        // `statLoopRate`) are the delta-over-elapsed rates of the same
        // post_event_count / loop_count counters, computed exactly like
        // event_rate / exist_test_rate above (gateServer.cc:2189-2205).
        let last_post = self
            .last_post_event_count
            .swap(post_event_count, Ordering::Relaxed);
        let client_post_rate = if elapsed > 0.0 {
            post_event_count.saturating_sub(last_post) as f64 / elapsed
        } else {
            0.0
        };
        let last_loop = self.last_loop_count.swap(loop_count, Ordering::Relaxed);
        let loop_rate = if elapsed > 0.0 {
            loop_count.saturating_sub(last_loop) as f64 / elapsed
        } else {
            0.0
        };
        // `clientEventCount` is the same upstream-event source as
        // `total_events` — the C++ gateway exposes both the rate PV
        // (`clientEventRate`) and the raw count (`clientEventCount`)
        // from one counter.
        let client_event_count = total_events;

        // cpuFract (C `statCPUFract`, gateServer.cc:2207-2224): the
        // process CPU time consumed since the last refresh, expressed as
        // a fraction of the available CPU-seconds in that interval
        // (`delTime * NO_OF_CPUS`). The C default build accumulates
        // `clock()` from its single main loop; the tokio port has no such
        // loop, so it mirrors C's `USE_LINUX_PROC_FOR_CPU` path
        // (`linuxCpuTimeDiff`, gateServer.cc:2335-2393): read the same
        // utime+stime jiffies from `/proc/self/stat` and scale by
        // `SEC_PER_JIFFIE`. `NO_OF_CPUS` is `sysconf(_SC_NPROCESSORS_ONLN)`
        // (gateServer.cc:63), i.e. `available_parallelism`. Where procfs
        // is absent the source is unavailable (`None`); the PV is then
        // left at its last value rather than posting a bogus 0.0, exactly
        // as the `fd` PV does.
        let cpu_fract = proc_self_cpu_jiffies().map(|cur| {
            let prev = self.last_cpu_jiffies.swap(cur, Ordering::Relaxed);
            let cpu_secs = cur.saturating_sub(prev) as f64 * SEC_PER_JIFFIE;
            let n_cpus = std::thread::available_parallelism()
                .map(|n| n.get())
                .unwrap_or(1) as f64;
            if elapsed > 0.0 {
                cpu_secs / (elapsed * n_cpus)
            } else {
                0.0
            }
        });
        // load (C `statLoad`, gateServer.cc:2226-2233): the 1-minute
        // system load average. C calls `getloadavg(load, N_LOAD)` with
        // `N_LOAD == 1` (gateServer.cc:85) and reports `load[0]`, which is
        // the first field of `/proc/loadavg`. Same leave-at-last fallback
        // where procfs is absent.
        let load_avg = load_average_1min();

        // serverEventRate (C `statServerEventRate`, gateServer.cc:2238-2240)
        // and serverPostRate (C `statServerEventRequestRate`, :2243-2245)
        // are the delta-over-elapsed rates of the downstream CA server's
        // cumulative subscription-event counters, sampled exactly like the
        // client rates above (gateServer.cc:2147-2148): serverEventRate
        // from `subscriptionEventsProcessed` (events written to clients),
        // serverPostRate from `subscriptionEventsPosted` (events dequeued
        // for delivery — `posted >= processed`, so serverPostRate trails
        // upward when read access denies or a client write fails). The
        // counters live in the downstream epics-ca-rs `CaServer`, installed
        // via `install_server_stats`; until present (e.g. a stats-only unit
        // test) both rates are 0.0.
        let (server_event_rate, server_post_rate) = match self.server_stats.get() {
            Some(ss) => {
                let processed = ss.subscription_events_processed.load(Ordering::Relaxed);
                let posted = ss.subscription_events_posted.load(Ordering::Relaxed);
                let last_processed = self
                    .last_server_events_processed
                    .swap(processed, Ordering::Relaxed);
                let last_posted = self
                    .last_server_events_posted
                    .swap(posted, Ordering::Relaxed);
                if elapsed > 0.0 {
                    (
                        processed.saturating_sub(last_processed) as f64 / elapsed,
                        posted.saturating_sub(last_posted) as f64 / elapsed,
                    )
                } else {
                    (0.0, 0.0)
                }
            }
            None => (0.0, 0.0),
        };

        // Fan all stats PV writes out concurrently. Each
        // `put_pv_and_post` is independent (no shared lock between them
        // beyond the per-PV `RwLock`), so a single `tokio::join!` cuts
        // refresh latency from `N × put_latency` to `max(put_latency)`.
        let p = &self.prefix;
        // Bind names to locals so the futures inside `join!` borrow them
        // for long enough; bare `&format!(...)` would be dropped at the
        // end of the macro line.
        let n_total = format!("{p}totalPvs");
        let n_upstream = format!("{p}upstreamCount");
        let n_connecting = format!("{p}connectingCount");
        let n_active = format!("{p}activeCount");
        let n_inactive = format!("{p}inactiveCount");
        let n_dead = format!("{p}deadCount");
        let n_rate = format!("{p}eventRate");
        let n_events = format!("{p}totalEvents");
        let n_heartbeat = format!("{p}heartbeat");
        let n_put = format!("{p}putCount");
        let n_readonly = format!("{p}readOnlyRejects");
        let n_hosts = format!("{p}perHostConnections");
        // C++ ca-gateway aliases.
        let n_vctotal = format!("{p}vctotal");
        let n_pvtotal = format!("{p}pvtotal");
        let n_connected = format!("{p}connected");
        let n_active_alias = format!("{p}active");
        let n_inactive_alias = format!("{p}inactive");
        let n_unconnected = format!("{p}unconnected");
        let n_dead_alias = format!("{p}dead");
        let n_connecting_alias = format!("{p}connecting");
        let n_disconnected = format!("{p}disconnected");
        let n_client_event_rate = format!("{p}clientEventRate");
        let n_exist_test_rate = format!("{p}existTestRate");
        // B5 RATE_STATS PV names.
        let n_fd = format!("{p}fd");
        let n_client_event_count = format!("{p}clientEventCount");
        let n_post_event_count = format!("{p}postEventCount");
        let n_loop_count = format!("{p}loopCount");
        // Remaining C RATE_STATS / CAS_DIAGNOSTICS rate names.
        let n_client_post_rate = format!("{p}clientPostRate");
        let n_loop_rate = format!("{p}loopRate");
        let n_cpu_fract = format!("{p}cpuFract");
        let n_load = format!("{p}load");
        let n_server_event_rate = format!("{p}serverEventRate");
        let n_server_post_rate = format!("{p}serverPostRate");
        // C `connected` = statAlive = active + inactive (gatePv.cc bumps
        // total_alive only for those two states). `unconnected` =
        // statUnconnected, which C increments for Connecting, Dead AND
        // Disconnect (gatePv.cc:315,328,608,617) — the Disconnect state
        // must be counted here, not dropped.
        let connected = (active + inactive) as i32;
        let unconnected = (connecting + dead + disconnect) as i32;
        // Sample the live open-fd count. `open_fd_count` reads a kernel
        // directory; on the rare platform where neither exists, keep
        // the PV at its previous value rather than posting a bogus 0.
        let fd_count = open_fd_count();
        let _ = tokio::join!(
            db.put_pv_and_post(&n_total, EpicsValue::Long(cache_size as i32)),
            db.put_pv_and_post(&n_upstream, EpicsValue::Long(upstream_count as i32)),
            db.put_pv_and_post(&n_connecting, EpicsValue::Long(connecting as i32)),
            db.put_pv_and_post(&n_active, EpicsValue::Long(active as i32)),
            db.put_pv_and_post(&n_inactive, EpicsValue::Long(inactive as i32)),
            db.put_pv_and_post(&n_dead, EpicsValue::Long(dead as i32)),
            db.put_pv_and_post(&n_rate, EpicsValue::Double(event_rate)),
            db.put_pv_and_post(&n_events, counted(total_events)),
            db.put_pv_and_post(&n_heartbeat, counted(heartbeat)),
            db.put_pv_and_post(&n_put, counted(put_count)),
            db.put_pv_and_post(&n_readonly, counted(readonly)),
            db.put_pv_and_post(&n_hosts, EpicsValue::Long(host_count as i32)),
            // C-name compat aliases are served as DBR_DOUBLE to match C
            // ca-gateway (gateStat STAT_DOUBLE). `vctotal` counts only
            // entries with an attached downstream client (C `total_vc`,
            // gateVc.cc:406,472), distinct from the `pvtotal` cache size
            // (C `total_pv`, gatePv.cc:183).
            db.put_pv_and_post(&n_vctotal, EpicsValue::Double(vc as f64)),
            db.put_pv_and_post(&n_pvtotal, EpicsValue::Double(cache_size as f64)),
            db.put_pv_and_post(&n_connected, EpicsValue::Double(connected as f64)),
            db.put_pv_and_post(&n_active_alias, EpicsValue::Double(active as f64)),
            db.put_pv_and_post(&n_inactive_alias, EpicsValue::Double(inactive as f64)),
            db.put_pv_and_post(&n_unconnected, EpicsValue::Double(unconnected as f64)),
            db.put_pv_and_post(&n_dead_alias, EpicsValue::Double(dead as f64)),
            db.put_pv_and_post(&n_connecting_alias, EpicsValue::Double(connecting as f64)),
            // C `disconnected` = statDisconnected = the Disconnect-state
            // count (gatePv.cc:607,616), NOT the Dead count.
            db.put_pv_and_post(&n_disconnected, EpicsValue::Double(disconnect as f64)),
            db.put_pv_and_post(&n_client_event_rate, EpicsValue::Double(event_rate)),
            db.put_pv_and_post(&n_exist_test_rate, EpicsValue::Double(exist_test_rate)),
            // B5 RATE_STATS internals.
            db.put_pv_and_post(&n_client_event_count, counted(client_event_count),),
            db.put_pv_and_post(&n_post_event_count, counted(post_event_count),),
            db.put_pv_and_post(&n_loop_count, counted(loop_count)),
            // C RATE_STATS / CAS_DIAGNOSTICS rate PVs. clientPostRate and
            // loopRate carry the live rates computed above. cpuFract/load
            // are posted separately below (their procfs source can be
            // absent → leave-at-last, like fd). serverEventRate/
            // serverPostRate carry the downstream CA-server subscription-
            // event rates when a `CaServer` stats handle is installed, and
            // 0.0 otherwise (served, not absent) for C-name resolution.
            db.put_pv_and_post(&n_client_post_rate, EpicsValue::Double(client_post_rate)),
            db.put_pv_and_post(&n_loop_rate, EpicsValue::Double(loop_rate)),
            db.put_pv_and_post(&n_server_event_rate, EpicsValue::Double(server_event_rate)),
            db.put_pv_and_post(&n_server_post_rate, EpicsValue::Double(server_post_rate)),
        );

        // `fd` is posted separately because it is only available when
        // the kernel fd directory could be read; on an unsupported
        // platform we leave the PV at its last value rather than
        // posting a misleading 0.
        if let Some(fd) = fd_count {
            // `fd` is Rust-native (C's statFd is non-default USE_FDS only);
            // served as DBR_DOUBLE for consistency with the gateStat values.
            let _ = db
                .put_pv_and_post(&n_fd, EpicsValue::Double(fd as f64))
                .await;
        }

        // `cpuFract` / `load` are posted separately for the same reason as
        // `fd`: their procfs source is absent on non-Linux platforms, so a
        // `None` means leave the PV at its last value rather than posting a
        // misleading 0.0.
        if let Some(cf) = cpu_fract {
            let _ = db
                .put_pv_and_post(&n_cpu_fract, EpicsValue::Double(cf))
                .await;
        }
        if let Some(la) = load_avg {
            let _ = db.put_pv_and_post(&n_load, EpicsValue::Double(la)).await;
        }
    }

    /// Increment the heartbeat counter and post to the heartbeat PV.
    pub async fn heartbeat_tick(&self, db: &PvDatabase) {
        let n = self.heartbeat.fetch_add(1, Ordering::Relaxed) + 1;
        if !self.prefix.is_empty() {
            let _ = db
                .put_pv_and_post(&format!("{}heartbeat", self.prefix), counted(n))
                .await;
        }
    }

    pub fn prefix(&self) -> &str {
        &self.prefix
    }
}

/// A counter as its `DBR_LONG` PV serves it: past `i32::MAX` it starts
/// again at 0, never negative. The reports give the whole count.
fn counted(n: u64) -> EpicsValue {
    EpicsValue::Long((n & i32::MAX as u64) as i32)
}

/// Seconds per scheduler jiffy used to scale `/proc/<pid>/stat`
/// utime+stime jiffies into CPU seconds.
///
/// C ca-gateway hardcodes `SEC_PER_JIFFIE .01` (gateServer.cc:2334),
/// i.e. USER_HZ = 100, when computing the cpuFract from its procfs CPU
/// path. The constant is matched here for parity with that source.
const SEC_PER_JIFFIE: f64 = 0.01;

/// Total CPU jiffies (utime + stime) this process has consumed,
/// read from Linux `/proc/self/stat`.
///
/// Mirrors the kernel fields C ca-gateway reads in `linuxCpuTimeDiff`
/// (gateServer.cc:2335-2393): it scans `/proc/<pid>/stat` for `utime`
/// (field 14) and `stime` (field 15) and sums them. The 2nd field
/// (`comm`) is wrapped in parentheses and may itself contain spaces and
/// `)`, so the remaining fields are taken after the LAST `)` rather than
/// by naive whitespace split. After that `)` the whitespace-separated
/// fields are, 0-based: state(0), ppid(1), pgrp(2), session(3),
/// tty_nr(4), tpgid(5), flags(6), minflt(7), cminflt(8), majflt(9),
/// cmajflt(10), utime(11), stime(12), ...
///
/// Returns `None` on a platform without procfs or on any parse failure,
/// so the caller can leave the cpuFract PV at its last value rather than
/// posting a bogus reading (matching the `fd` PV's platform handling).
fn proc_self_cpu_jiffies() -> Option<u64> {
    let stat = std::fs::read_to_string("/proc/self/stat").ok()?;
    let after_comm = stat.rsplit_once(')')?.1;
    let mut fields = after_comm.split_whitespace();
    let utime: u64 = fields.nth(11)?.parse().ok()?;
    let stime: u64 = fields.next()?.parse().ok()?;
    Some(utime + stime)
}

/// The 1-minute system load average from Linux `/proc/loadavg`.
///
/// C ca-gateway reports `getloadavg(load, N_LOAD)` with `N_LOAD == 1`
/// (gateServer.cc:85,2231-2232), i.e. `load[0]` — the 1-minute average,
/// which is the first whitespace-separated field of `/proc/loadavg`.
/// Returns `None` on a platform without procfs or on a parse failure,
/// with the same leave-at-last semantics as [`proc_self_cpu_jiffies`].
fn load_average_1min() -> Option<f64> {
    let loadavg = std::fs::read_to_string("/proc/loadavg").ok()?;
    loadavg.split_whitespace().next()?.parse().ok()
}

/// B5: count the process's currently open file descriptors.
///
/// The C++ ca-gateway publishes `statFd` from `fdManager`'s registered
/// descriptor table only under the non-default `USE_FDS` build
/// (gateServer.h:15 `//#define USE_FDS`); a default build serves no fd
/// PV. This `fd` PV is therefore a Rust-native diagnostic. The tokio
/// port has no `fdManager` table, so the count is derived from the
/// kernel's per-process fd directory:
///
/// - Linux: `/proc/self/fd`
/// - macOS / *BSD: `/dev/fd`
///
/// Both directories list one entry per open descriptor. The reader
/// handle that `read_dir` itself opens is subtracted so the reported
/// count reflects the steady-state fd usage rather than transiently
/// counting the enumeration handle. Returns `None` on platforms
/// where neither directory is present (the stat PV is then left at
/// its last value rather than reporting a misleading zero).
pub fn open_fd_count() -> Option<u64> {
    // `/proc/self/fd` is authoritative on Linux. `/dev/fd` works on
    // macOS and the BSDs (it is an fdescfs mount). Try the Linux path
    // first since on Linux `/dev/fd` is a symlink into procfs anyway.
    for dir in ["/proc/self/fd", "/dev/fd"] {
        match std::fs::read_dir(dir) {
            Ok(entries) => {
                let n = entries.filter(|e| e.is_ok()).count() as u64;
                // `read_dir` itself holds one descriptor open for the
                // duration of the iteration; it is included in the
                // listing on Linux/procfs. Subtract it so the count
                // is the steady-state value. Saturate at 0 in the
                // (impossible) case of an empty directory.
                return Some(n.saturating_sub(1));
            }
            Err(_) => continue,
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn prefix_separator_inserted_for_bare_prefix() {
        // C builds names as "%s:%s" — a bare prefix gets one separator,
        // so `--stats-prefix gateway` publishes `gateway:vctotal`, not
        // `gatewayvctotal`.
        assert_eq!(prefix_with_separator("gateway"), "gateway:");
        // The empty (stats-disabled) sentinel is preserved verbatim.
        assert_eq!(prefix_with_separator(""), "");
        // C treats the prefix as bare and always appends `:`, so a prefix
        // that already ends in `:` doubles — callers pass the bare name.
        assert_eq!(prefix_with_separator("gw:"), "gw::");
    }

    #[test]
    fn default_stats_prefix_is_non_empty_bare_namespace() {
        // Defaults to the host name (fallback `gateway`); never empty (an
        // empty prefix is the disable sentinel) and never pre-separated.
        let p = default_stats_prefix();
        assert!(!p.is_empty());
        assert!(!p.ends_with(':'));
    }

    #[test]
    fn counters_increment() {
        let stats = Stats::new("g:".into());
        assert_eq!(stats.total_events.load(Ordering::Relaxed), 0);
        stats.record_event();
        stats.record_event();
        assert_eq!(stats.total_events.load(Ordering::Relaxed), 2);

        stats.record_put();
        assert_eq!(stats.put_count.load(Ordering::Relaxed), 1);

        stats.record_readonly_reject();
        assert_eq!(stats.read_only_rejects.load(Ordering::Relaxed), 1);
    }

    /// a `pvExistTest` (search resolution) must bump only the
    /// separate `exist_count` (C `existTestRate`), never the upstream
    /// event counters. Pre-fix the resolver called `record_event()`,
    /// inflating total_events / eventRate / clientEventCount with search
    /// traffic.
    #[test]
    fn exist_test_does_not_inflate_event_counters() {
        let stats = Stats::new("g:".into());
        stats.record_exist_test();
        stats.record_exist_test();
        stats.record_exist_test();
        assert_eq!(
            stats.exist_count.load(Ordering::Relaxed),
            3,
            "exist_count tracks pvExistTest resolutions"
        );
        assert_eq!(
            stats.total_events.load(Ordering::Relaxed),
            0,
            "pvExistTest must NOT touch total_events (clientEventCount/eventRate source)"
        );

        // And an upstream event bumps only total_events, not exist_count.
        stats.record_event();
        assert_eq!(stats.total_events.load(Ordering::Relaxed), 1);
        assert_eq!(stats.exist_count.load(Ordering::Relaxed), 3);
    }

    /// A host stays counted until the last of its circuits closes.
    #[tokio::test]
    async fn a_host_is_counted_until_its_last_circuit_closes() {
        let stats = Stats::new("g:".into());
        assert_eq!(stats.host_count().await, 0);

        stats.record_host("host1").await;
        stats.record_host("host2").await;
        stats.record_host("host1").await;
        assert_eq!(stats.host_count().await, 2);

        stats.forget_host("host1").await;
        assert_eq!(stats.host_count().await, 2, "host1 has a circuit open");
        stats.forget_host("host1").await;
        assert_eq!(stats.host_count().await, 1);
    }

    #[tokio::test]
    async fn publish_initial_creates_pvs() {
        let stats = Stats::new("g:".into());
        let db = PvDatabase::new();
        stats.publish_initial(&db).await;

        assert!(db.has_name("g:totalPvs").await);
        assert!(db.has_name("g:heartbeat").await);
        assert!(db.has_name("g:eventRate").await);
        assert!(db.has_name("g:existTestRate").await);
    }

    /// A stat PV is the gateway's to set: a client's caput fails with
    /// `ECA_PUTFAIL` and leaves the value as it was.
    // An in-process async `CaServer` needs the tokio reactor.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_caput_to_a_stat_pv_fails_and_leaves_its_value() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        use epics_base_rs::error::CaError;
        use epics_ca_rs::client::CaClient;
        use epics_ca_rs::protocol::ECA_PUTFAIL;
        use epics_ca_rs::server::CaServer;
        use std::time::Duration;

        let bound = Duration::from_secs(10);
        let db = Arc::new(PvDatabase::new());
        Stats::new("gw:".into()).publish_initial(&db).await;
        let server = Arc::new(
            CaServer::from_parts(db.clone(), port, Some(0), None, None)
                .await
                .expect("CA server"),
        );
        let serving = tokio::spawn({
            let server = server.clone();
            async move {
                let _ = server.run().await;
            }
        });
        let client = CaClient::new().await.expect("CA client");

        let names = db.all_simple_pv_names();
        assert!(names.len() > 20, "the stat PVs are published: {names:?}");
        for name in names {
            let channel = client.create_channel(name.as_bytes());
            channel.wait_connected(bound).await.expect("connects");
            let (_, before) = channel.get_with_timeout(bound).await.expect("get");

            let put = channel
                .put_with_timeout(&EpicsValue::Double(42.0), bound)
                .await;
            assert!(
                matches!(put, Err(CaError::WriteFailed(ECA_PUTFAIL))),
                "{name}: caput -c answered {put:?}"
            );
            channel
                .put_no_callback(&EpicsValue::Double(43.0))
                .expect("sent");
            let (_, after) = channel.get_with_timeout(bound).await.expect("get");
            assert_eq!(after, before, "{name}: a caput changed it");
        }
        serving.abort();
    }

    #[tokio::test]
    async fn empty_prefix_skips_publish() {
        let stats = Stats::new("".into());
        let db = PvDatabase::new();
        stats.publish_initial(&db).await;
        assert!(!db.has_name("totalPvs").await);
    }

    // --- B5: fd / RATE_STATS counters ---

    #[test]
    fn rate_stats_counters_increment() {
        let stats = Stats::new("g:".into());
        assert_eq!(stats.post_event_count.load(Ordering::Relaxed), 0);
        assert_eq!(stats.loop_count.load(Ordering::Relaxed), 0);

        stats.record_post_event();
        stats.record_post_event();
        stats.record_post_event();
        assert_eq!(stats.post_event_count.load(Ordering::Relaxed), 3);

        stats.record_loop();
        assert_eq!(stats.loop_count.load(Ordering::Relaxed), 1);
    }

    /// The test process always has at least stdin/stdout/stderr open, so the
    /// count is owed and must be plausible. Linux (`/proc/self/fd`) and macOS
    /// (`/dev/fd`) are the platforms with an fd directory; there it must read.
    #[cfg(any(target_os = "linux", target_os = "macos"))]
    #[test]
    fn open_fd_count_is_plausible() {
        let n = open_fd_count().expect("an fd directory reads, so open_fd_count must answer");
        assert!(n >= 3, "expected at least 3 open fds, got {n}");
    }

    /// [`open_fd_count`] samples the process-wide fd table, which this
    /// binary's other tests churn on concurrent threads under plain `cargo
    /// test`: only a process of its own has a quiet one.
    #[cfg(any(target_os = "linux", target_os = "macos"))]
    #[test]
    fn open_fd_count_tracks_new_descriptors() {
        if own_process::rerun_on_loopback() {
            return;
        }
        let before = open_fd_count().expect("an fd directory reads, so open_fd_count must answer");
        // In the isolated child no other thread touches the fd
        // table, so holding BATCH new files open must raise the
        // count by the full batch (anything the harness itself
        // opens only raises it further).
        const BATCH: usize = 32;
        let dir = std::env::temp_dir();
        let mut _held = Vec::with_capacity(BATCH);
        let mut paths = Vec::with_capacity(BATCH);
        for i in 0..BATCH {
            let p = dir.join(format!("ca_gw_stats_fd_probe_{}_{i}", std::process::id()));
            _held.push(std::fs::File::create(&p).expect("create temp file"));
            paths.push(p);
        }
        let during = open_fd_count().expect("fd count available");
        assert!(
            during >= before + BATCH as u64,
            "open fd count did not rise by the batch: before={before} during={during}"
        );
        drop(_held);
        for p in paths {
            let _ = std::fs::remove_file(p);
        }
    }

    #[tokio::test]
    async fn publish_initial_creates_rate_stats_pvs() {
        let stats = Stats::new("g:".into());
        let db = PvDatabase::new();
        stats.publish_initial(&db).await;

        assert!(db.has_name("g:fd").await);
        assert!(db.has_name("g:clientEventCount").await);
        assert!(db.has_name("g:postEventCount").await);
        assert!(db.has_name("g:loopCount").await);
    }

    /// C ca-gateway ships RATE_STATS and CAS_DIAGNOSTICS on by default
    /// (CONFIG_SITE:60,69), so its initStats (gateServer.cc:1976-2028)
    /// registers all eight rate/diag names. Pre-fix only clientEventRate
    /// and existTestRate were served — the other six cache-missed at
    /// CREATE_CHANNEL, so a C-compat dashboard camonitoring the full set
    /// got does-not-exist. This asserts every default-build rate/diag
    /// name now resolves.
    #[tokio::test]
    async fn publish_initial_serves_all_c_rate_diag_names() {
        let stats = Stats::new("g:".into());
        let db = PvDatabase::new();
        stats.publish_initial(&db).await;

        for name in [
            "g:clientEventRate",
            "g:clientPostRate",
            "g:existTestRate",
            "g:loopRate",
            "g:cpuFract",
            "g:load",
            "g:serverEventRate",
            "g:serverPostRate",
        ] {
            assert!(
                db.has_name(name).await,
                "{name} must be served (C default RATE_STATS/CAS_DIAGNOSTICS name)"
            );
        }
    }

    /// A counter that outgrew its `DBR_LONG` starts again at 0, and none
    /// reads negative.
    #[tokio::test]
    async fn a_counter_past_a_long_is_never_negative() {
        let stats = Stats::new("g:".into());
        let db = PvDatabase::new();
        stats.publish_initial(&db).await;
        let cache = RwLock::new(PvCache::new());
        const LAST: u64 = i32::MAX as u64;
        for (count, served) in [
            (LAST, i32::MAX),
            (LAST + 1, 0),
            (LAST + 8, 7),
            (2 * LAST + 2, 0),
        ] {
            for counter in [
                &stats.total_events,
                &stats.heartbeat,
                &stats.put_count,
                &stats.read_only_rejects,
                &stats.post_event_count,
                &stats.loop_count,
            ] {
                counter.store(count, Ordering::Relaxed);
            }
            stats.refresh(&cache, &db, 0, 0).await;
            for name in [
                "g:totalEvents",
                "g:heartbeat",
                "g:putCount",
                "g:readOnlyRejects",
                "g:clientEventCount",
                "g:postEventCount",
                "g:loopCount",
            ] {
                assert_eq!(
                    db.get_pv(name).unwrap(),
                    EpicsValue::Long(served),
                    "{name} at {count}"
                );
            }
        }
        stats.heartbeat.store(LAST, Ordering::Relaxed);
        stats.heartbeat_tick(&db).await;
        assert_eq!(db.get_pv("g:heartbeat").unwrap(), EpicsValue::Long(0));
    }

    #[tokio::test]
    async fn refresh_publishes_rate_stats() {
        let stats = Stats::new("g:".into());
        let db = PvDatabase::new();
        stats.publish_initial(&db).await;

        // Drive the counters, then refresh and confirm the PVs reflect
        // the new values.
        stats.record_event(); // clientEventCount source
        stats.record_event();
        stats.record_post_event();
        stats.record_loop();
        stats.record_loop();
        stats.record_loop();

        let cache = RwLock::new(PvCache::new());
        stats.refresh(&cache, &db, 0, 0).await;

        assert_eq!(
            db.get_pv("g:clientEventCount").unwrap(),
            EpicsValue::Long(2)
        );
        assert_eq!(db.get_pv("g:postEventCount").unwrap(), EpicsValue::Long(1));
        assert_eq!(db.get_pv("g:loopCount").unwrap(), EpicsValue::Long(3));
        // `fd` should have been posted with a plausible value on any
        // supported platform. It is a C gateStat PV → DBR_DOUBLE.
        if let Ok(EpicsValue::Double(fd)) = db.get_pv("g:fd") {
            assert!(fd >= 0.0);
        }

        // clientPostRate / loopRate carry the delta-over-elapsed rate of
        // the post_event_count / loop_count counters driven above. On the
        // first refresh the previous-count baseline is 0, so the deltas
        // are 1 and 3 over a tiny but positive elapsed → strictly > 0.
        match db.get_pv("g:clientPostRate").unwrap() {
            EpicsValue::Double(r) => assert!(r > 0.0, "clientPostRate should be > 0, got {r}"),
            other => panic!("clientPostRate must be DBR_DOUBLE, got {other:?}"),
        }
        match db.get_pv("g:loopRate").unwrap() {
            EpicsValue::Double(r) => assert!(r > 0.0, "loopRate should be > 0, got {r}"),
            other => panic!("loopRate must be DBR_DOUBLE, got {other:?}"),
        }
        // serverEventRate / serverPostRate stay 0.0 here because this
        // stats-only test installs no downstream CaServer stats handle
        // (the `None` branch in refresh). The installed-handle path is
        // covered by `refresh_server_rates_track_installed_ca_server_counters`.
        for name in ["g:serverEventRate", "g:serverPostRate"] {
            assert_eq!(
                db.get_pv(name).unwrap(),
                EpicsValue::Double(0.0),
                "{name} is 0.0 when no downstream CaServer stats handle is installed"
            );
        }
        // cpuFract / load carry live procfs-derived values on Linux and
        // are left at their initial 0.0 where procfs is absent — either
        // way DBR_DOUBLE and never negative (the -1.0 error sentinel was
        // replaced by leave-at-last, like the fd PV).
        for name in ["g:cpuFract", "g:load"] {
            match db.get_pv(name).unwrap() {
                EpicsValue::Double(v) => {
                    assert!(v >= 0.0, "{name} must be >= 0.0, got {v}")
                }
                other => panic!("{name} must be DBR_DOUBLE, got {other:?}"),
            }
        }
    }

    /// With a downstream `CaServer` stats handle installed, serverEventRate
    /// tracks the `subscription_events_processed` delta and serverPostRate
    /// the `subscription_events_posted` delta (C samples the same two
    /// counters at gateServer.cc:2147-2148). A first refresh with non-zero
    /// counters posts a strictly-positive rate; a second refresh with no
    /// new events decays both back to 0.0.
    #[tokio::test]
    async fn refresh_server_rates_track_installed_ca_server_counters() {
        let stats = Stats::new("g:".into());
        let db = PvDatabase::new();
        stats.publish_initial(&db).await;

        // Mirror the downstream CaServer's monitor-delivery owner advancing
        // its cumulative counters: posted >= processed (some dequeued events
        // suppressed before the wire), so serverPostRate >= serverEventRate.
        let server_stats = Arc::new(ServerStats::default());
        server_stats
            .subscription_events_processed
            .store(40, Ordering::Relaxed);
        server_stats
            .subscription_events_posted
            .store(50, Ordering::Relaxed);
        stats.install_server_stats(server_stats.clone());

        let cache = RwLock::new(PvCache::new());
        stats.refresh(&cache, &db, 0, 0).await;

        // First refresh: previous baseline 0, deltas 40 / 50 over a tiny
        // but positive elapsed → strictly > 0. DBR_DOUBLE per STAT_DOUBLE.
        let first_event = match db.get_pv("g:serverEventRate").unwrap() {
            EpicsValue::Double(r) => {
                assert!(r > 0.0, "serverEventRate should be > 0, got {r}");
                r
            }
            other => panic!("serverEventRate must be DBR_DOUBLE, got {other:?}"),
        };
        match db.get_pv("g:serverPostRate").unwrap() {
            EpicsValue::Double(r) => {
                assert!(r > 0.0, "serverPostRate should be > 0, got {r}");
                // posted (50) >= processed (40) over the same interval.
                assert!(
                    r >= first_event,
                    "serverPostRate ({r}) should be >= serverEventRate ({first_event})"
                );
            }
            other => panic!("serverPostRate must be DBR_DOUBLE, got {other:?}"),
        }

        // Second refresh with no new events → delta 0 → both rates 0.0.
        stats.refresh(&cache, &db, 0, 0).await;
        assert_eq!(
            db.get_pv("g:serverEventRate").unwrap(),
            EpicsValue::Double(0.0),
            "no new processed events → serverEventRate decays to 0"
        );
        assert_eq!(
            db.get_pv("g:serverPostRate").unwrap(),
            EpicsValue::Double(0.0),
            "no new posted events → serverPostRate decays to 0"
        );
    }

    /// `proc_self_cpu_jiffies` reports a monotonically non-decreasing
    /// total of process CPU jiffies on a procfs platform. Two reads
    /// bracketing a busy loop must not go backwards.
    ///
    /// Linux-only, and there `/proc/self/stat` must read: a `None` from
    /// `proc_self_cpu_jiffies()` is a parser regression (`rsplit_once(')')`,
    /// the field-11 index, the two `parse()`s), never a reason to return.
    #[cfg(target_os = "linux")]
    #[test]
    fn proc_self_cpu_jiffies_is_monotonic_on_procfs() {
        let first = proc_self_cpu_jiffies()
            .expect("/proc/self/stat reads, so the field walk and parse must succeed");
        // Burn a little CPU so a second read can advance.
        let mut acc: u64 = 0;
        for i in 0..5_000_000u64 {
            acc = acc.wrapping_add(i ^ acc);
        }
        std::hint::black_box(acc);
        let second = proc_self_cpu_jiffies().expect("procfs available on second read");
        assert!(
            second >= first,
            "process CPU jiffies went backwards: first={first} second={second}"
        );
    }

    /// `load_average_1min` returns a non-negative load on a procfs
    /// platform (the 1-minute field of `/proc/loadavg`).
    ///
    /// Linux-only; a parse failure is the one outcome worth failing on.
    #[cfg(target_os = "linux")]
    #[test]
    fn load_average_1min_is_non_negative_on_procfs() {
        let load = load_average_1min().expect("/proc/loadavg reads, so the first field must parse");
        assert!(
            load >= 0.0,
            "1-minute load average must be >= 0.0, got {load}"
        );
    }

    /// `vctotal` must count only cache entries with an attached
    /// downstream client (C `total_vc`, gateVc.cc:406,472), NOT the
    /// whole cache. `pvtotal` (C `total_pv`, gatePv.cc:183) remains the
    /// cache size. Pre-fix both were posted from `cache_size`, so a
    /// gateway caching unsubscribed PVs over-reported its virtual
    /// channels.
    #[tokio::test]
    async fn refresh_vctotal_counts_only_subscribed_entries() {
        use super::super::cache::{GwPvEntry, UpstreamState};
        use epics_base_rs::server::pv::Attach;

        let stats = Stats::new("g:".into());
        let db = PvDatabase::new();
        stats.publish_initial(&db).await;

        let mut cache = PvCache::new();

        // Active entry with downstream subscribers → a virtual channel.
        let mut a = GwPvEntry::new_connecting("pvA");
        a.set_upstream(UpstreamState::Connected);
        let _channels = [
            a.attachments.attach(Attach::Channel),
            a.attachments.attach(Attach::Channel),
        ];
        cache.insert(a);

        // Connecting entry that already has a downstream client attached
        // → still a VC even though the upstream is not yet active.
        let b = GwPvEntry::new_connecting("pvB");
        let _channel = b.attachments.attach(Attach::Channel);
        cache.insert(b);

        // Inactive entry with no downstream client → NOT a VC, but still
        // a cached PV counted by pvtotal.
        let mut c = GwPvEntry::new_connecting("pvC");
        c.set_upstream(UpstreamState::Connected);
        cache.insert(c);

        let cache_size = cache.len();
        let cache = RwLock::new(cache);
        stats.refresh(&cache, &db, cache_size, 0).await;

        // pvtotal = all cached PVs (3); vctotal = only the 2 with a
        // downstream client. Both served as DBR_DOUBLE (C STAT_DOUBLE).
        assert_eq!(db.get_pv("g:pvtotal").unwrap(), EpicsValue::Double(3.0));
        assert_eq!(db.get_pv("g:vctotal").unwrap(), EpicsValue::Double(2.0));
    }

    /// the `disconnected` alias must report the Disconnect-state
    /// count (C `statDisconnected`, gatePv.cc:607,616), NOT the Dead
    /// count; and `unconnected` (C `statUnconnected`) must include
    /// Disconnect alongside Connecting and Dead (gatePv.cc:315,328,608,
    /// 617). Pre-fix `disconnected` posted `dead` and `unconnected`
    /// dropped the Disconnect state entirely.
    #[tokio::test]
    async fn refresh_disconnected_and_unconnected_map_disconnect_state() {
        use super::super::cache::{GwPvEntry, UpstreamState};
        use epics_base_rs::server::pv::Attach;

        let stats = Stats::new("g:".into());
        let db = PvDatabase::new();
        stats.publish_initial(&db).await;

        let mut cache = PvCache::new();
        let mut add = |name: &str, state: UpstreamState| {
            let mut e = GwPvEntry::new_connecting(name);
            e.set_upstream(state);
            cache.insert(e)
        };
        let active = add("a", UpstreamState::Connected);
        let _channel = active.read().await.attachments.attach(Attach::Channel);
        add("b", UpstreamState::Connected);
        add("c", UpstreamState::Connecting);
        add("d", UpstreamState::Dead);
        add("e", UpstreamState::Disconnect);
        add("f", UpstreamState::Disconnect);

        let cache_size = cache.len();
        let cache = RwLock::new(cache);
        stats.refresh(&cache, &db, cache_size, 0).await;

        // disconnected = Disconnect-state count (2), distinct from dead (1).
        // C-name aliases are served as DBR_DOUBLE (C STAT_DOUBLE).
        assert_eq!(
            db.get_pv("g:disconnected").unwrap(),
            EpicsValue::Double(2.0)
        );
        assert_eq!(db.get_pv("g:dead").unwrap(), EpicsValue::Double(1.0));
        // unconnected = connecting(1) + dead(1) + disconnect(2) = 4.
        assert_eq!(db.get_pv("g:unconnected").unwrap(), EpicsValue::Double(4.0));
        // connected = active(1) + inactive(1) = 2 (unchanged by this fix).
        assert_eq!(db.get_pv("g:connected").unwrap(), EpicsValue::Double(2.0));
    }

    /// every C-name compat-alias stat PV must be served as
    /// DBR_DOUBLE (C ca-gateway `gateStat.cc:27` `#define STAT_DOUBLE` →
    /// `bestExternalType()` = aitEnumFloat64, gateStat.cc:235-238).
    /// Pre-fix they were registered as DBR_LONG, so a downstream client
    /// connecting against the Rust gateway saw a divergent native type
    /// at CREATE_CHANNEL. The native type is fixed at registration, so a
    /// client connecting before the first refresh already sees Double.
    /// Rust-native names (totalPvs, activeCount, …) keep DBR_LONG — they
    /// have no C-name counterpart.
    #[tokio::test]
    async fn compat_alias_stats_are_double_native_type() {
        let stats = Stats::new("g:".into());
        let db = PvDatabase::new();
        stats.publish_initial(&db).await;

        for name in [
            "g:vctotal",
            "g:pvtotal",
            "g:connected",
            "g:active",
            "g:inactive",
            "g:unconnected",
            "g:dead",
            "g:connecting",
            "g:disconnected",
            "g:fd",
            // C RATE_STATS / CAS_DIAGNOSTICS rate names — all gateStat
            // STAT_DOUBLE, including the four served as 0.0 placeholders.
            "g:clientPostRate",
            "g:loopRate",
            "g:cpuFract",
            "g:load",
            "g:serverEventRate",
            "g:serverPostRate",
        ] {
            assert!(
                matches!(db.get_pv(name).unwrap(), EpicsValue::Double(_)),
                "{name} must be DBR_DOUBLE to match C gateStat"
            );
        }

        // Rust-native names have no C counterpart and stay DBR_LONG.
        for name in [
            "g:totalPvs",
            "g:activeCount",
            "g:deadCount",
            "g:clientEventCount",
        ] {
            assert!(
                matches!(db.get_pv(name).unwrap(), EpicsValue::Long(_)),
                "{name} is Rust-native and must stay DBR_LONG"
            );
        }
    }
}
