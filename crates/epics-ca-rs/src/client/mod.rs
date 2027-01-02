// The beacon monitor is a UDP listener on the CA beacon port, fed by the
// repeater. `client-core` has no UDP client socket at all (the target's
// search reaches servers over `EPICS_CA_NAME_SERVERS`, §4.1), so there are
// no beacons to monitor and the module is not compiled. What it buys — a
// faster rescan after a server restart than the search retry cadence alone —
// is an optimisation over a transport that does not exist there.
//
// `ca_beacon_monitor` is `feature = "client"` AND `tokio_backend`, emitted as
// one name by `build.rs` because it is one fact — "this build has a UDP beacon
// listener" — and the sites below would otherwise each restate a two-term
// conjunction. That one fact is also its whole meaning: it says nothing about
// whether the client has a repeater port, a name-server list or an address
// list, and a site that needs one of those takes `feature = "client"` instead.
// The second term is not redundant: the monitor's socket
// (a `tokio::net::UdpSocket`) and its repeater registration
// (`repeater::try_register`, a `tokio::net::UdpSocket`) both need a reactor,
// and `run_beacon_monitor` is started through `runtime::task::spawn`, which on
// `exec_backend` lands it on a callback-pool worker that has none. A hosted
// `EPICS_RS_BUILD_EXEC_BACKEND=thread` build had `feature = "client"` on and
// panicked on both of those sockets at `realtime-ca-ioc` boot, measured.
// RTEMS-EXEC-MODEL-ALLOW(9): the flavored tests drive the full CA client over
// tokio::net or pin a specific tokio runtime flavor. These run and pass in the
// exec-backend suite on the tokio driver.
#[cfg(ca_beacon_monitor)]
mod beacon_monitor;
mod callbacks;
mod circuit_breaker;
#[cfg(exec_backend)]
pub(crate) mod context;
#[doc(hidden)]
pub mod in_order;
mod link_sets;
mod search;
mod search_dests;
mod state;
mod subscription;
pub(crate) use subscription::SubscribeType;
mod sync_group;
mod transport;
mod types;

pub use sync_group::{SyncGroup, SyncGroupResults, SyncGroupStat, SyncGroupStatus};

/// BRING-UP PROBE: the CA client's dial attempts, for `realtime-ca-ioc`'s
/// console reporter. `transport` is private, and a bin target is a separate
/// crate, so the rig's one accessor is re-exported here rather than the module
/// being opened up for it.
#[cfg(all(feature = "bringup-probes", any(exec_backend, ca_blocking_client)))]
pub use transport::dial_attempts;

pub use circuit_breaker::{BreakerConfig, BreakerState};

use std::borrow::Cow;
use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4};
use std::num::NonZeroU64;

use std::time::Duration;

use epics_base_rs::runtime::offload::{OffloadPool, Offloaded};
use epics_base_rs::runtime::stdlib::{c_isspace, strtod, strtoull, strtoull_errno};
use epics_base_rs::runtime::sync::{broadcast, mpsc, oneshot};
use epics_base_rs::runtime::task::{HELPER_BAND, join_all};
use futures_util::FutureExt;
use parking_lot::Mutex;

// `channel` is `pub(crate)`, but `CaChannel::info` and `CaClient::cainfo`
// hand both of these back across the crate boundary. Re-exported here, beside
// the methods that return them, so a caller can name what they were given.
pub use crate::channel::{AccessRights, ChannelInfo};
use crate::protocol::*;
#[cfg(ca_beacon_monitor)]
use crate::repeater;
use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::database::LinkPutOp;
use epics_base_rs::server::snapshot::{DbrClass, Snapshot};
use epics_base_rs::types::{
    DBR_GR_ENUM, DBR_STRING, DBR_TIME_INT, DBR_TIME_STRING, DbFieldType, EpicsValue, PvString,
    decode_dbr,
};

pub(crate) use state::ConnState;
pub use state::{ChannelState, ConnectionEvent};

/// DBR type code to request for an ENUM field's *default* readback,
/// mirroring the C CLI tools (`caget.c:177-182`, `camonitor.c:156-160`,
/// `caput.c:147-151`): with `enum_as_string` set (the tool default for
/// ENUM fields, off under `-n` and for the native library API), an ENUM
/// field is read back in its STRING form so the value renders as the
/// state label rather than the numeric index. `want_time` selects the
/// TIME-class string (`DBR_TIME_STRING`, carrying timestamp + alarm, for
/// `caget -a` / `camonitor` / `caput -l`) over the plain string
/// (`DBR_STRING`, value only).
///
/// Returns `None` for non-ENUM fields and when `enum_as_string` is unset
/// — the caller then keeps its native-type path (the plain library
/// subscribe, and any field that already renders meaningfully).
pub fn enum_string_readback_dbr(
    native: DbFieldType,
    want_time: bool,
    enum_as_string: bool,
) -> Option<u16> {
    if enum_as_string && matches!(native, DbFieldType::Enum) {
        Some(if want_time {
            DBR_TIME_STRING
        } else {
            DBR_STRING
        })
    } else {
        None
    }
}

/// Readback DBR type for a `caget -s` / `camonitor -s` (`floatAsString`)
/// request on a native FLOAT/DOUBLE field.
///
/// C `caget`/`camonitor` set `dbrType = DBR_TIME_STRING` when `floatAsString`
/// is set and the native type is FLOAT or DOUBLE (`caget.c:183-187`,
/// `camonitor.c:162-166`), so the SERVER performs the float→string
/// conversion — honoring record/server precision — instead of the client
/// formatting a numeric value locally. C always selects the TIME-class
/// string here (it starts from `dbf_type_to_DBR_TIME`), so this returns
/// `DBR_TIME_STRING` regardless of output mode; a plain readback simply
/// ignores the carried timestamp/alarm.
///
/// Returns `None` for every non-FLOAT/DOUBLE field (ENUM is handled by
/// [`enum_string_readback_dbr`], which takes precedence per C's `if/else if`).
pub fn float_as_string_readback_dbr(native: DbFieldType) -> Option<u16> {
    matches!(native, DbFieldType::Float | DbFieldType::Double).then_some(DBR_TIME_STRING)
}

/// ENUM readback DBR type for the `caget`/`camonitor` GET/monitor path.
///
/// C `caget.c:174-181` and `camonitor.c:155-162` start from
/// `dbf_type_to_DBR_TIME(dbfType)` and then, for an ENUM field, ALWAYS
/// replace the type — they never read an ENUM back as native
/// `DBR_TIME_ENUM`: `enumAsNr` (`-n`) selects `DBR_TIME_INT` (the numeric
/// index), otherwise `DBR_TIME_STRING` (the state label). Both branches
/// stay in the TIME class, so the request type is identical across plain,
/// terse, and wide output (the value-only modes simply ignore the carried
/// timestamp/alarm). Returns `None` for non-ENUM fields so the caller keeps
/// its native path.
///
/// Distinct from [`enum_string_readback_dbr`], which models only the
/// label-vs-native decision shared with `caput` and deliberately returns
/// `None` for the numeric case (caput keeps a native numeric readback
/// there). This owner is the caget/camonitor chain, where `-n` maps to an
/// integer DBR instead of falling through to native ENUM.
pub fn enum_cli_readback_dbr(native: DbFieldType, enum_as_number: bool) -> Option<u16> {
    matches!(native, DbFieldType::Enum).then(|| {
        if enum_as_number {
            DBR_TIME_INT
        } else {
            DBR_TIME_STRING
        }
    })
}

/// How a subscription requests an ENUM field's readback type.
///
/// Models the three mutually-exclusive ENUM readback modes as one sum type
/// instead of an `enum_as_string: bool` that meant different things on
/// different paths. The bool collapsed three intents into two values: the
/// plain library/gateway subscribe and `camonitor -n` BOTH passed `false`,
/// yet the former must keep the native ENUM index while the latter must
/// request `DBR_TIME_INT`. Disambiguating them by a runtime flag was the
/// dual-meaning defect; a sum type
/// makes the three modes explicit at every call site and the illegal
/// "native-vs-numeric on the same `false`" combination unrepresentable:
///
/// - `Native`  — keep the field's native TIME type. ENUM stays
///   `DBR_TIME_ENUM` (numeric index + label set); the plain
///   `subscribe_with_mask` and the CA gateway/pvalink rely on this (no
///   silent behaviour change for existing library consumers).
/// - `Label`   — `camonitor` default: an ENUM is requested as
///   `DBR_TIME_STRING` so values arrive as state labels
///   (C `camonitor.c:156-160`).
/// - `Numeric` — `camonitor -n`: an ENUM is requested as `DBR_TIME_INT`
///   so values arrive as the numeric index
///   (C `camonitor.c:158` `if (enumAsNr) ppv->dbrType = DBR_TIME_INT`).
///
/// `Label`/`Numeric` only ever substitute ENUM fields; for a non-ENUM field
/// all three modes fall through to the float/native chain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnumReadback {
    /// Native TIME type (ENUM stays `DBR_TIME_ENUM`): the library/gateway
    /// subscribe default.
    Native,
    /// `camonitor` default — ENUM as `DBR_TIME_STRING` (state label).
    Label,
    /// `camonitor -n` — ENUM as `DBR_TIME_INT` (numeric index).
    Numeric,
}

impl EnumReadback {
    /// The ENUM substitution DBR type for this mode, or `None` when the
    /// caller should keep its native path (mode `Native`, or any non-ENUM
    /// field). `Label`/`Numeric` reuse [`enum_cli_readback_dbr`] — the same
    /// owner the `caget`/`camonitor` GET path uses — so the monitor and GET
    /// ENUM substitutions cannot drift.
    fn enum_substitution(self, native: DbFieldType) -> Option<u16> {
        match self {
            EnumReadback::Native => None,
            EnumReadback::Label => enum_cli_readback_dbr(native, false),
            EnumReadback::Numeric => enum_cli_readback_dbr(native, true),
        }
    }
}

/// TIME-class readback DBR type for a *subscription*, applying the C CLI
/// substitution chain in source order (`camonitor.c:155-166`): an ENUM
/// field is substituted per [`EnumReadback`] (`Label` → `DBR_TIME_STRING`,
/// `Numeric` → `DBR_TIME_INT`, `Native` → keep native); otherwise a
/// FLOAT/DOUBLE under `-s` becomes `DBR_TIME_STRING` via
/// [`float_as_string_readback_dbr`]; otherwise the field's native TIME-class
/// type. C tests the ENUM case first and the float case in the `else if`, so
/// the ENUM substitution takes precedence — preserved here by
/// `enum_substitution(..).or_else(..)`.
///
/// Single owner of the subscribe-time derivation so the initial
/// `Subscribe` and the `NativeTypeChanged` restore stay in agreement.
pub fn subscription_readback_dbr(
    native: DbFieldType,
    enum_readback: EnumReadback,
    float_as_string: bool,
) -> u16 {
    enum_readback
        .enum_substitution(native)
        .or_else(|| {
            float_as_string
                .then(|| float_as_string_readback_dbr(native))
                .flatten()
        })
        .unwrap_or_else(|| native.time_dbr_type())
}

use link_sets::LinkSets;
use state::{ChannelInner, Link};

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

/// Type of diagnostic event recorded in the event history.
#[derive(Debug, Clone)]
pub enum DiagEvent {
    Connected {
        pv: String,
        server: SocketAddr,
    },
    Disconnected {
        server: SocketAddr,
        channels: usize,
    },
    Reconnected {
        pv: String,
        restored: u32,
        stale: u32,
    },
    Unresponsive {
        server: SocketAddr,
    },
    Responsive {
        server: SocketAddr,
    },
    BeaconAnomaly {
        server: SocketAddr,
    },
}

impl std::fmt::Display for DiagEvent {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Connected { pv, server } => write!(f, "Connected {pv} @ {server}"),
            Self::Disconnected { server, channels } => {
                write!(f, "Disconnected {server} ({channels} channels)")
            }
            Self::Reconnected {
                pv,
                restored,
                stale,
            } => write!(f, "Reconnected {pv} (restored={restored}, stale={stale})"),
            Self::Unresponsive { server } => write!(f, "Unresponsive {server}"),
            Self::Responsive { server } => write!(f, "Responsive {server}"),
            Self::BeaconAnomaly { server } => write!(f, "Beacon anomaly {server}"),
        }
    }
}

/// Timestamped diagnostic event.
#[derive(Debug, Clone)]
pub struct DiagRecord {
    pub time: std::time::Instant,
    pub event: DiagEvent,
}

const EVENT_HISTORY_CAPACITY: usize = 256;
const ONE_SHOT_CHANNEL_CACHE_CAPACITY: usize = 4096;
/// The by-name one-shots' `caTimeout`: C `caget`/`caput` give the connect's
/// `ca_pend_io` and each read's the same bound (`tool_lib.c:628`,
/// `caget.c:234`, `caput.c:460`).
const ONE_SHOT_TIMEOUT: Duration = Duration::from_secs(3);

#[derive(Default)]
struct OneShotChannelCache {
    channels: HashMap<PvString, CaChannel>,
    order: VecDeque<PvString>,
}

impl OneShotChannelCache {
    fn get_or_create(&mut self, client: &CaClient, pv_name: PvString) -> CaChannel {
        if let Some(channel) = self.channels.get(&pv_name) {
            return channel.clone();
        }

        // Legacy one-shot API has no priority knob — default (0).
        let channel = client
            .create_channel_expanded(pv_name.clone(), 0, SearchReason::Initial, None, None)
            .0;
        self.channels.insert(pv_name.clone(), channel.clone());
        self.order.push_back(pv_name);

        while self.channels.len() > ONE_SHOT_CHANNEL_CACHE_CAPACITY {
            let Some(oldest) = self.order.pop_front() else {
                break;
            };
            self.channels.remove(&oldest);
        }

        channel
    }
}

/// Diagnostic counters for CA client health monitoring.
pub struct CaDiagnostics {
    pub connections: AtomicU64,
    pub disconnections: AtomicU64,
    pub reconnections: AtomicU64,
    pub unresponsive_events: AtomicU64,
    pub subscriptions_restored: AtomicU64,
    pub subscriptions_stale: AtomicU64,
    pub beacon_anomalies: AtomicU64,
    pub search_requests: AtomicU64,
    /// Ring buffer of recent events for post-mortem analysis.
    history: std::sync::Mutex<Vec<DiagRecord>>,
}

impl Default for CaDiagnostics {
    fn default() -> Self {
        Self {
            connections: AtomicU64::new(0),
            disconnections: AtomicU64::new(0),
            reconnections: AtomicU64::new(0),
            unresponsive_events: AtomicU64::new(0),
            subscriptions_restored: AtomicU64::new(0),
            subscriptions_stale: AtomicU64::new(0),
            beacon_anomalies: AtomicU64::new(0),
            search_requests: AtomicU64::new(0),
            history: std::sync::Mutex::new(Vec::with_capacity(EVENT_HISTORY_CAPACITY)),
        }
    }
}

impl CaDiagnostics {
    /// Record a diagnostic event with the current timestamp.
    pub fn record(&self, event: DiagEvent) {
        let record = DiagRecord {
            time: std::time::Instant::now(),
            event,
        };
        if let Ok(mut history) = self.history.lock() {
            if history.len() >= EVENT_HISTORY_CAPACITY {
                history.remove(0);
            }
            history.push(record);
        }
    }

    /// Get a snapshot of counters + recent event history.
    pub fn snapshot(&self) -> DiagnosticsSnapshot {
        let history = self.history.lock().map(|h| h.clone()).unwrap_or_default();
        DiagnosticsSnapshot {
            connections: self.connections.load(Ordering::Relaxed),
            disconnections: self.disconnections.load(Ordering::Relaxed),
            reconnections: self.reconnections.load(Ordering::Relaxed),
            unresponsive_events: self.unresponsive_events.load(Ordering::Relaxed),
            subscriptions_restored: self.subscriptions_restored.load(Ordering::Relaxed),
            subscriptions_stale: self.subscriptions_stale.load(Ordering::Relaxed),
            beacon_anomalies: self.beacon_anomalies.load(Ordering::Relaxed),
            search_requests: self.search_requests.load(Ordering::Relaxed),
            history,
        }
    }
}

/// Point-in-time snapshot of diagnostic counters + event history.
#[derive(Debug, Clone)]
pub struct DiagnosticsSnapshot {
    pub connections: u64,
    pub disconnections: u64,
    pub reconnections: u64,
    pub unresponsive_events: u64,
    pub subscriptions_restored: u64,
    pub subscriptions_stale: u64,
    pub beacon_anomalies: u64,
    pub search_requests: u64,
    pub history: Vec<DiagRecord>,
}

impl std::fmt::Display for DiagnosticsSnapshot {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        writeln!(f, "Connections:            {}", self.connections)?;
        writeln!(f, "Disconnections:         {}", self.disconnections)?;
        writeln!(f, "Reconnections:          {}", self.reconnections)?;
        writeln!(f, "Unresponsive events:    {}", self.unresponsive_events)?;
        writeln!(f, "Subscriptions restored: {}", self.subscriptions_restored)?;
        writeln!(f, "Subscriptions stale:    {}", self.subscriptions_stale)?;
        writeln!(f, "Beacon anomalies:       {}", self.beacon_anomalies)?;
        writeln!(f, "Search requests:        {}", self.search_requests)?;
        if !self.history.is_empty() {
            writeln!(f, "Recent events ({}):", self.history.len())?;
            let start = self
                .history
                .first()
                .map(|r| r.time)
                .unwrap_or_else(std::time::Instant::now);
            for rec in &self.history {
                let elapsed = rec.time.duration_since(start);
                writeln!(f, "  +{:.1}s  {}", CFloat(elapsed.as_secs_f64()), rec.event)?;
            }
        }
        Ok(())
    }
}
use epics_libcom_rs::cfmt::CFloat;
use subscription::SubscriptionRegistry;
use types::*;

// Public re-exports for the CA-130 exception-handler API. Mirror the
// pattern already used for DiagnosticsSnapshot.
pub use types::{CaException, CaExceptionHandler, CaExceptionKind, CaOp, ExceptionSite};

/// CA client with persistent channels and auto-reconnection.
pub struct CaClient {
    search_tx: mpsc::UnboundedSender<SearchRequest>,
    coord_tx: mpsc::UnboundedSender<CoordRequest>,
    /// Bounded cache used by by-name one-shot bulk reads.
    ///
    /// `create_channel` remains uncached so persistent user channels
    /// keep independent lifecycle/subscription state. This cache only
    /// prevents repeated `caget_many([...])` calls from paying
    /// create/search/connect on every invocation.
    one_shot_channels: Mutex<OneShotChannelCache>,
    /// Shared registry of in-flight one-shot reads and writes
    /// (Option C, Phase A). Channel handles insert reply oneshots
    /// here directly; the per-server read loop removes and fulfils
    /// them on response arrival without a coordinator round-trip.
    in_flight: InFlightOps,
    /// cid allocator with a live-set. `create_channel`
    /// reserves; the coordinator releases at `DropChannel`. Shared
    /// (cloned) into the coordinator task so both sides draw from /
    /// retire to one id space.
    cid_alloc: IdAllocator,
    subids: Subids,
    /// Per-channel snapshot sidecar (Option C, Phase B). Coordinator
    /// publishes channel state on every lifecycle change; CaChannel
    /// hot paths read directly without a `GetChannelInfo` round-trip.
    snapshots: ChannelSnapshots,
    diagnostics: Arc<CaDiagnostics>,
    /// Per-channel SEARCH attempt counter — see CA-035
    /// `ca_search_attempts`. Counts every fanout call (immediate
    /// first SEARCH AND each bucket-tick retransmit). Search engine
    /// writes; CaChannel reads via [`CaChannel::search_attempts`].
    search_attempts: types::SearchAttempts,
    /// Per-client exception handler slot (CA-130
    /// `ca_add_exception_event`). Scope is this CaClient instance —
    /// each client owns its own slot. Internal sites call
    /// [`types::dispatch_exception`] for OOB / unrecoverable errors;
    /// callers register via [`CaClient::set_exception_handler`].
    exception_slot: types::CaExceptionSlot,
    /// The reactor this client was created on, bound on the exec backend to
    /// its context's thread.
    ///
    /// Every task the client owns — search engine, transport manager,
    /// coordinator, beacon monitor, the graceful drain in `Drop` — opens a
    /// socket or arms a timer, and several of them are started from plain
    /// `fn`s (`Drop::drop`) where no
    /// runtime is entered. Carrying the capability is what makes those sites
    /// legal by construction instead of by the caller happening to be on a
    /// runtime thread.
    reactor: epics_base_rs::runtime::task::Reactor,
    /// The thread `reactor` runs this client's tasks on (exec backend).
    /// `Drop` keeps it until the transport manager has ended.
    #[cfg(exec_backend)]
    context_thread: Option<Arc<context::ContextThread>>,
    /// Runtime-mutable client identity (user + host) advertised on every
    /// CA virtual-circuit handshake. Cloned into the transport manager so
    /// new circuits handshake with the current value;
    /// [`CaClient::set_user_name`] / [`CaClient::set_host_name`] mutate it
    /// and notify already-connected circuits out of band.
    client_identity: types::ClientIdentitySlot,
    /// Where this client's subscription callbacks, ordered gets and
    /// exception handler run.
    callbacks: callbacks::CallbackLane,
    // The spawned client background tasks. Typed as the `runtime::task` seam
    // handle (not a bare `tokio::JoinHandle`) because they are spawned
    // through `runtime::task::spawn`; under the hosted default this alias IS
    // `tokio::task::JoinHandle`, and under `exec_backend` it is
    // the executor's `JoinFuture`, so the field type follows the seam.
    _search_task: epics_base_rs::runtime::task::TaskHandle<()>,
    /// Closed once the transport manager has ended, and every circuit with it.
    circuits: tokio::sync::watch::Receiver<()>,
    /// The `EPICS_CA_CONN_TMO` its circuits run on.
    conn_tmo: std::time::Duration,
    #[cfg(ca_beacon_monitor)]
    _beacon_task: epics_base_rs::runtime::task::TaskHandle<()>,
    /// Discovery backends retained for the client's lifetime: one in
    /// `CaClientConfig::extra_backends` may own what feeds its `subscribe()`
    /// stream.
    #[cfg(all(feature = "client", tokio_backend))]
    _discovery_backends: Vec<Box<dyn crate::discovery::Backend>>,
    /// Per-backend forwarder tasks: drain each backend's
    /// `subscribe()` stream and feed `DiscoveryEvent`s into the
    /// search engine. Aborted on drop so they don't outlive the client.
    #[cfg(all(feature = "client", tokio_backend))]
    _discovery_forwarders: Vec<epics_base_rs::runtime::task::TaskHandle<()>>,
}

/// Internal coordinator requests from CaChannel / public API
#[allow(dead_code)]
enum CoordRequest {
    RegisterChannel {
        cid: u32,
        pv_name: PvString,
        /// CA priority the channel was created at; stored on
        /// the coordinator's `ChannelInner` and threaded into every
        /// `TransportCommand` the coordinator builds for this channel.
        priority: u8,
        /// Where its first search goes.
        search: SearchReason,
        /// The pass that opens it with a database's other links.
        pass: Option<u64>,
        conn_tx: state::ConnEvents,
    },
    /// `pass` opens no more links.
    EndLinkPass {
        pass: u64,
    },
    WaitConnected {
        cid: u32,
        reply: oneshot::Sender<()>,
    },
    Subscribe(subscription::NewSubscription),
    Unsubscribe {
        subid: u32,
    },
    DropChannel {
        cid: u32,
    },
    /// Beacon anomaly classified by `beacon_monitor`. Coordinator
    /// rescans all disconnected/searching channels regardless of
    /// `kind`. The transport watchdog is updated through the
    /// separate `BeaconArrival` path — this variant intentionally
    /// no longer carries an EchoProbe-style side effect, mirroring
    /// libca's split between `udpiiu::beaconAnomalyNotify` (which
    /// only wakes searches) and `tcpRecvWatchdog::beaconAnomalyNotify`
    /// (which only flips a per-circuit flag).
    #[cfg(ca_beacon_monitor)]
    ForceRescanServer {
        server_addr: SocketAddr,
        kind: beacon_monitor::BeaconAnomalyKind,
    },
    /// Beacon arrival notification for the per-circuit receive
    /// watchdog. `anomaly = false` for healthy beacons (libca
    /// `beaconArrivalNotify` — refresh watchdog deadline);
    /// `anomaly = true` for `IdMismatch` and for the two libca period
    /// bands (`LongPeriod` / `ShortPeriod`, `bhe.cpp:226-262`) — libca
    /// `beaconAnomalyNotify`: set sticky flag, no immediate echo.
    /// `FirstSighting` deliberately does NOT generate this message:
    /// either we don't yet have a virtual circuit to the server, in
    /// which case the watchdog is irrelevant, or we do (we just
    /// pruned the BHE) and the next healthy beacon will refresh it
    /// naturally.
    #[cfg(ca_beacon_monitor)]
    BeaconArrival {
        server_addr: SocketAddr,
        anomaly: bool,
    },
    /// Time left before this channel's circuit's receive watchdog acts,
    /// `None` if the channel isn't operational or the watchdog is cancelled.
    /// Mirrors libca `ca_receive_watchdog_delay`.
    GetWatchdogDelay {
        cid: u32,
        reply: oneshot::Sender<Option<Duration>>,
    },
    /// Number of distinct operational virtual circuits — keyed by
    /// `(address, CA priority)` like libca's circuit table, so two
    /// priorities to one IOC count as two circuits. Mirrors libca
    /// `ca_get_ioc_connection_count`.
    GetIocConnectionCount {
        reply: oneshot::Sender<usize>,
    },
    /// Server's CA minor protocol version for the channel's circuit.
    /// `None` if disconnected or no VERSION reply yet. Mirrors libca
    /// `ca_host_minor_protocol` (d763541).
    GetHostMinorProtocol {
        cid: u32,
        reply: oneshot::Sender<Option<u16>>,
    },
    /// End the coordinator, and with it the transport manager, which first
    /// sends what the client queued.
    Shutdown,
}

/// Optional configuration knobs for `CaClient::new_with_config`.
/// All fields default to the same behaviour as the no-arg
/// `CaClient::new()`, so callers only need to set what they want
/// to override.
#[derive(Default)]
pub struct CaClientConfig {
    /// Enable CA-over-TLS. When `Some`, every TCP virtual circuit
    /// negotiated by the transport manager is wrapped in a
    /// `tokio_rustls::TlsStream` before the CA handshake. UDP search
    /// remains plaintext. Requires the `experimental-rust-tls` cargo feature.
    /// A server's `TlsConfig` is an error.
    #[cfg(feature = "experimental-rust-tls")]
    pub tls: Option<crate::tls::TlsConfig>,

    /// Override SNI / cert-hostname-verification name for TLS
    /// connections. When `None`, the client falls back to the server's
    /// IP address (which only works for IP-bound certs / wildcard
    /// fallbacks). Set this to the DNS name embedded in the server
    /// certificate when verifying hostname-bound certs. Picked up
    /// from `EPICS_CA_TLS_SERVER_NAME` by default. A name that is no DNS
    /// name or IP address, or one given without `tls`, is an error.
    #[cfg(feature = "experimental-rust-tls")]
    pub tls_server_name: Option<String>,

    /// Service-discovery configuration. When `Some`, the client
    /// merges the addresses returned by every active backend into
    /// its `EPICS_CA_ADDR_LIST` at startup. Falls back to the
    /// `EPICS_CA_DISCOVERY` env var when `None`.
    #[cfg(all(feature = "client", tokio_backend))]
    pub discovery: Option<crate::discovery::DiscoveryConfig>,

    /// Pre-built discovery backends to consult in addition to whatever
    /// `discovery` resolves to. Lets applications plug in custom
    /// `Backend` implementations (HTTP API, Consul, etcd, site CMDB,
    /// ...) without having to extend `DiscoveryConfig`. Each backend's
    /// `discover()` is called once at startup; addresses are deduped
    /// against `EPICS_CA_ADDR_LIST` and `discovery`-provided sources.
    #[cfg(all(feature = "client", tokio_backend))]
    pub extra_backends: Vec<Box<dyn crate::discovery::Backend>>,
}

impl CaClient {
    /// A client configured by the environment. It is an error when a socket
    /// cannot be opened, or when the `EPICS_CA_TLS_*` files or server name
    /// cannot be used, as by a build without `experimental-rust-tls`: a
    /// client asked for TLS dials only name servers in plaintext.
    pub async fn new() -> CaResult<Self> {
        Self::new_with_config(Self::env_config()?).await
    }

    /// [`Self::new`] on `context`'s thread rather than one of its own.
    #[cfg(exec_backend)]
    pub(crate) async fn new_in(context: Arc<context::ContextThread>) -> CaResult<Self> {
        Self::start(Self::env_config()?, Some(context)).await
    }

    /// `new_with_config(CaClientConfig::default())` skips this.
    fn env_config() -> CaResult<CaClientConfig> {
        #[cfg(not(feature = "experimental-rust-tls"))]
        no_tls_from_env()?;
        Ok(CaClientConfig {
            #[cfg(feature = "experimental-rust-tls")]
            tls: crate::tls::client_from_env().map_err(tls_setup_error)?,
            #[cfg(feature = "experimental-rust-tls")]
            tls_server_name: epics_base_rs::runtime::env::get_lossy("EPICS_CA_TLS_SERVER_NAME"),
            #[cfg(all(feature = "client", tokio_backend))]
            discovery: None,
            #[cfg(all(feature = "client", tokio_backend))]
            extra_backends: Vec::new(),
        })
    }

    /// Create a client with explicit configuration. Currently the only
    /// knob is `tls`; future fields will follow the same pattern.
    pub async fn new_with_config(config: CaClientConfig) -> CaResult<Self> {
        Self::start(
            config,
            #[cfg(exec_backend)]
            None,
        )
        .await
    }

    async fn start(
        config: CaClientConfig,
        #[cfg(exec_backend)] context: Option<Arc<context::ContextThread>>,
    ) -> CaResult<Self> {
        // Every field of this struct belongs to a configuration (the
        // discovery pair, which needs `client` AND a reactor to await its
        // backends on; `experimental-rust-tls`'s two), so a `client-core`
        // build with TLS off — or a reactor-free one — has none left.
        // Destructured rather than ignored: a field added unconditionally
        // later fails to compile here until someone states which
        // configuration reads it. The predicate is the disjunction of the
        // field gates, so it has to move whenever one of them does.
        #[cfg(not(any(
            all(feature = "client", tokio_backend),
            feature = "experimental-rust-tls"
        )))]
        let CaClientConfig {} = config;
        #[cfg(feature = "experimental-rust-tls")]
        let tls = client_tls(&config)?;
        #[cfg(feature = "experimental-rust-tls")]
        if tls.is_some() {
            tracing::warn!(
                "═══════════════════════════════════════════════════════════════════════\n  \
                 CA client TLS ENABLED — non-standard, Rust-only extension.\n  \
                 Cannot connect to C softIoc, EDM, MEDM, CSS, or pyepics-based tools.\n  \
                 ═══════════════════════════════════════════════════════════════════════"
            );
        }
        // C `cac::cac` resolves EPICS_CA_CONN_TMO while constructing the
        // context (`cac.cpp:188-194`), so a rejected value is diagnosed at
        // startup even when no circuit ever forms. Resolve it here for the
        // same reason — lazily resolving on the first circuit would swallow
        // the diagnostic for a client that never connects to anything.
        let conn_tmo = transport::resolve_connection_timeout();
        #[cfg(feature = "experimental-rust-tls")]
        let tls_handshake_tmo = transport::resolve_tls_handshake_timeout();

        // The one mint on the client side. `new_with_config` is `async`, so
        // the caller has already entered the runtime whose reactor every task
        // below needs; from here the capability is carried, not re-read.
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("CaClient::new_with_config is awaited on the runtime its sockets bind to");
        // On the exec backend every task below runs on the context's thread
        // (`context`), none on the IOC's callback bands.
        #[cfg(exec_backend)]
        let context_thread = match context {
            Some(context) => context,
            None => context::ContextThread::start(&reactor)?,
        };
        #[cfg(exec_backend)]
        let reactor = context_thread.reactor().clone();

        // Bound before any task starts, so a client whose socket cannot be
        // made is an error here, as C's `noSocket` is (`cac.cpp:156`), and
        // not one whose every operation finds its tasks gone.
        let search_transport =
            search::SearchTransport::bind_udp(search_dests::SearchDests::from_env())
                .map_err(|e| no_udp_socket("SEARCH", e))?;
        #[cfg(ca_beacon_monitor)]
        let beacon_socket = beacon_monitor::bind_beacon_socket()
            .await
            .map_err(|e| no_udp_socket("beacon", e))?;

        // C `udpiiu` resolves EPICS_CA_REPEATER_PORT once, in its constructor
        // (`udpiiu.cpp:168`), and hands the stored `repeaterPort` to every
        // registration it later sends. One resolution per client here too:
        // the registration helper and the beacon monitor's 1 s retry loop both
        // take this value, so a misconfigured port is diagnosed once — not on
        // every attempt.
        //
        // Both are the beacon path, so both belong to the full `client`: the
        // repeater exists to fan beacons out to every client on the host, and
        // `client-core` binds no UDP socket to receive them on.
        //
        // `feature = "client"`, not `ca_beacon_monitor`: the resolution and
        // the registration are two facts, and gating the first on the second
        // made the second stand in for it. `ca_beacon_monitor` additionally
        // says "this build can open a `tokio::net` UDP socket", which is a
        // statement about the executor, not about whether an operator
        // configured a repeater port — so an exec-backend client resolved
        // nothing and C's rejected-value diagnostic went missing on the one
        // target where a misconfigured port is hardest to notice.
        #[cfg(feature = "client")]
        let repeater_port = crate::protocol::repeater_port();

        // Run repeater registration in background — don't block client startup.
        #[cfg(ca_beacon_monitor)]
        reactor.spawn(async move { repeater::ensure_repeater(repeater_port).await });

        // No UDP beacon socket on this build, so nothing registers; the port
        // was resolved above for its diagnostic alone, as C's `udpiiu`
        // constructor resolves it before any registration is attempted.
        #[cfg(all(feature = "client", not(ca_beacon_monitor)))]
        let _ = repeater_port;

        let (search_tx, search_rx) = mpsc::unbounded_channel();

        // Service discovery: explicit config wins; otherwise honour
        // EPICS_CA_DISCOVERY env var. Custom `extra_backends` are then
        // appended. Results are merged with the SEARCH destinations.
        #[cfg(all(feature = "client", tokio_backend))]
        let discovery_cfg = config.discovery.clone().or_else(crate::discovery::from_env);
        #[cfg(all(feature = "client", tokio_backend))]
        let mut backends: Vec<Box<dyn crate::discovery::Backend>> = match discovery_cfg {
            Some(cfg) => crate::discovery::build_backends(cfg),
            None => Vec::new(),
        };
        #[cfg(all(feature = "client", tokio_backend))]
        backends.extend(config.extra_backends);
        // The one-shot scan merges into the UDP SEARCH destinations by the
        // request the `subscribe()` wiring below sends, and carries the same
        // gate — it names `backends` and `DiscoveryEvent`, so it cannot
        // outlive the module. What it does *not* carry is the TRANSPORT
        // predicate: the search engine absorbs its requests on either
        // transport (`SearchTransport::scanned` logs and drops them once,
        // through `log_dropped_udp_mutation`, when no UDP socket is bound).
        #[cfg(all(feature = "client", tokio_backend))]
        for (backend, scan) in backends.iter().enumerate() {
            let addrs = scan.discover().await;
            if !addrs.is_empty() {
                tracing::info!(
                    count = addrs.len(),
                    "discovered IOCs via service discovery: {:?}",
                    addrs
                );
                let _ = search_tx.send(SearchRequest::Scanned { backend, addrs });
            }
        }

        let nameserver_entries = parse_nameserver_list();
        // Build the per-address SNI registry. Two sources:
        // 1. EPICS_CA_NAME_SERVERS hostnames — live rows, re-keyed by
        //    each entry's own `poll_lookup` so a nameserver that moves
        //    behind a stable DNS name keeps its SNI override
        //    (epics-base#488 residual).
        // 2. EPICS_CA_TLS_SNI_MAP for IPs reached via UDP search
        //   . The CA SEARCH wire protocol carries no
        //    hostname, so a UDP-discovered TLS IOC otherwise has to
        //    fall back to the IP literal. Operators populate this map
        //    with `EPICS_CA_TLS_SNI_MAP="10.0.0.1=ioc1.lab.example.com 10.0.0.2:5064=ioc2.lab.example.com"`
        //    — the addr token may include or omit `:port`; the
        //    matching `connect_server(addr)` looks up the addr first,
        //    then the addr-with-port-zero (wildcard port) form.
        // Per-address overrides win over the global
        // EPICS_CA_TLS_SERVER_NAME (config.tls_server_name).
        #[cfg(feature = "experimental-rust-tls")]
        let sni_overrides = std::sync::Arc::new(SniOverrides::new(
            epics_base_rs::runtime::env::get_lossy("EPICS_CA_TLS_SNI_MAP")
                .map(|list| parse_tls_sni_map(&list).into_iter().collect())
                .unwrap_or_default(),
            nameserver_entries
                .iter()
                .filter_map(|e| e.hostname.clone().map(|h| (h, e.sock))),
        ));
        #[cfg(feature = "experimental-rust-tls")]
        let nameserver_entries: Vec<AddrEntry> = nameserver_entries
            .into_iter()
            .map(|e| e.with_sni(sni_overrides.clone()))
            .collect();

        let (search_resp_tx, search_resp_rx) = mpsc::unbounded_channel();

        let (transport_tx, transport_rx) = mpsc::unbounded_channel();
        let (transport_evt_tx, transport_evt_rx) = mpsc::unbounded_channel();

        let (coord_tx, coord_rx) = mpsc::unbounded_channel();

        let search_attempts: types::SearchAttempts = Arc::new(dashmap::DashMap::new());
        let client_identity: types::ClientIdentitySlot =
            Arc::new(parking_lot::RwLock::new(types::ClientIdentity::from_os()));
        // Which search engine this client gets is a property of its
        // *configuration*, and of nothing else. The ordinary engine has the
        // UDP SEARCH socket and *additionally* uses any
        // `EPICS_CA_NAME_SERVERS` circuits; C's documented UDP-free mode
        // (`modules/ca/src/client/CAref.html:515-520`) stays an explicit entry
        // point — `search::name_servers_only_search_engine` — for the reason
        // stated there: deriving it from an empty `EPICS_CA_ADDR_LIST` would
        // silently drop UDP search for a client that starts with no
        // destinations and expects a later `AddAddress` or discovery event to
        // give it some.
        //
        // This used to be `#[cfg(tokio_backend)]` against `#[cfg(exec_backend)]`
        // — the embedded targets took the TCP-only engine whatever their
        // configuration said, because `AsyncUdpV4` did not compile for them. A
        // PV reachable only by broadcast then never resolved and said nothing:
        // an IOC that was itself discoverable but could not discover.
        // `epics_base_rs::net::search_udp` removed the reason, and with it the
        // gate — a target IOC's CA links now resolve the way a C IOC's do.
        let search_task = reactor.spawn(search::run_search_engine(
            reactor.clone(),
            search_transport,
            search::NameServers::new(nameserver_entries, client_identity.clone(), conn_tmo),
            search_rx,
            search_resp_tx,
            search_attempts.clone(),
        ));

        // Wire each discovery backend's live-update stream into the
        // search engine. `discover()` above was a one-shot scan;
        // `subscribe()` pushes IOCs that come and go *after* startup.
        // Without this, post-startup IOCs are never discovered.
        #[cfg(all(feature = "client", tokio_backend))]
        let mut discovery_forwarders: Vec<epics_base_rs::runtime::task::TaskHandle<()>> =
            Vec::new();
        #[cfg(all(feature = "client", tokio_backend))]
        for (backend, live) in backends.iter().enumerate() {
            if let Some(mut rx) = live.subscribe() {
                let fwd_search_tx = search_tx.clone();
                discovery_forwarders.push(reactor.spawn(async move {
                    while let Some(event) = rx.recv().await {
                        let update = SearchRequest::Discovery { backend, event };
                        if fwd_search_tx.send(update).is_err() {
                            break;
                        }
                    }
                }));
            }
        }

        let in_flight = InFlightOps::new();
        let cid_alloc = IdAllocator::new();
        let snapshots: ChannelSnapshots = Arc::new(dashmap::DashMap::new());
        // The coordinator owns the thread, so its lane ends only after the
        // last callback the coordinator queues.
        let callback_thread = callbacks::CallbackThread::start(&reactor)?;
        let lane = callback_thread.lane().clone();
        let exception_slot: types::CaExceptionSlot =
            Arc::new(types::ExceptionHook::new(lane.clone()));

        let (circuits_live, circuits) = tokio::sync::watch::channel(());
        let transport = {
            #[cfg(feature = "experimental-rust-tls")]
            {
                transport::run_transport_manager(
                    reactor.clone(),
                    transport_rx,
                    transport_evt_tx,
                    lane.clone(),
                    client_identity.clone(),
                    tls,
                    config.tls_server_name.clone(),
                    sni_overrides,
                    conn_tmo,
                    tls_handshake_tmo,
                )
            }
            #[cfg(not(feature = "experimental-rust-tls"))]
            {
                transport::run_transport_manager(
                    reactor.clone(),
                    transport_rx,
                    transport_evt_tx,
                    lane.clone(),
                    client_identity.clone(),
                    conn_tmo,
                )
            }
        };
        reactor.spawn(async move {
            let _circuits_live = circuits_live;
            transport.await
        });

        let diagnostics = Arc::new(CaDiagnostics::default());

        #[cfg(ca_beacon_monitor)]
        let (beacon_ctrl_tx, beacon_ctrl_rx) =
            mpsc::unbounded_channel::<beacon_monitor::BeaconControl>();

        let subids = Subids::new();
        reactor.spawn(run_coordinator(
            coord_rx,
            search_resp_rx,
            transport_evt_rx,
            search_tx.clone(),
            transport_tx,
            in_flight.clone(),
            cid_alloc.clone(),
            subids.begun().clone(),
            snapshots.clone(),
            diagnostics.clone(),
            exception_slot.clone(),
            search_attempts.clone(),
            callback_thread,
            #[cfg(ca_beacon_monitor)]
            beacon_ctrl_tx,
        ));

        #[cfg(ca_beacon_monitor)]
        let beacon_task = reactor.spawn(beacon_monitor::run_beacon_monitor(
            beacon_socket,
            coord_tx.clone(),
            beacon_ctrl_rx,
            repeater_port,
        ));

        Ok(Self {
            search_tx,
            coord_tx,
            one_shot_channels: Mutex::new(OneShotChannelCache::default()),
            in_flight,
            cid_alloc,
            subids,
            snapshots,
            diagnostics,
            search_attempts,
            exception_slot,
            client_identity,
            reactor,
            #[cfg(exec_backend)]
            context_thread: Some(context_thread),
            callbacks: lane,
            _search_task: search_task,
            circuits,
            conn_tmo,
            #[cfg(ca_beacon_monitor)]
            _beacon_task: beacon_task,
            #[cfg(all(feature = "client", tokio_backend))]
            _discovery_backends: backends,
            #[cfg(all(feature = "client", tokio_backend))]
            _discovery_forwarders: discovery_forwarders,
        })
    }

    /// Get a snapshot of diagnostic counters.
    pub fn diagnostics(&self) -> DiagnosticsSnapshot {
        self.diagnostics.snapshot()
    }

    /// Register a per-client handler for out-of-band errors —
    /// the Rust analog of libca `ca_add_exception_event` (cadef.h:617).
    /// Scope is the calling [`CaClient`] instance; each client owns
    /// its own slot.
    ///
    /// Currently dispatches on:
    /// - `CaExceptionKind::ServerError` — server emitted
    ///   `CA_PROTO_ERROR` (cmd=11) for an op not routed to a callback.
    /// - `CaExceptionKind::ServerDisconnect` — server emitted
    ///   `CA_PROTO_SERVER_DISCONN` for a known channel.
    /// - `CaExceptionKind::PutNotSent` — a put that
    ///   [`CaChannel::put_no_callback`] had taken was not sent.
    ///
    /// Routine per-operation errors (timeouts, type mismatches) are
    /// returned through the operation's `Result` and do **not** fire
    /// the handler. Startup config / TLS errors surface through
    /// [`CaClient::new`]'s `Result` since the slot does not yet exist.
    ///
    /// At most one handler is registered at a time; calling again
    /// replaces. Returns the previous handler if present so callers
    /// can chain.
    pub fn set_exception_handler<F>(&self, f: F) -> Option<types::CaExceptionHandler>
    where
        F: Fn(&types::CaException) + Send + Sync + 'static,
    {
        self.exception_slot.replace(Arc::new(f))
    }

    /// Drop the registered handler. Subsequent OOB errors will only
    /// surface through `tracing::error!` (the default behaviour).
    pub fn clear_exception_handler(&self) -> Option<types::CaExceptionHandler> {
        self.exception_slot.take()
    }

    /// Override the user name this client advertises to servers
    /// (`CA_PROTO_CLIENT_NAME`). libca takes the user name from
    /// `osiGetUserName` at context creation; this lets it be changed at
    /// runtime.
    ///
    /// Applies to circuits opened **after** this call: the shared
    /// identity slot is read when each new circuit handshakes (before its
    /// first channel), so the server accepts the name. Circuits already
    /// established keep their original user name — the EPICS server
    /// rejects `CA_PROTO_CLIENT_NAME` once a circuit has created any
    /// channel (`rsrv/camessage.c` `client_name_action`: `chanCount != 0`
    /// → `ECA_INTERNAL`, name ignored), so there is no in-band way to
    /// rename a live circuit.
    pub fn set_user_name(&self, user: impl Into<Vec<u8>>) {
        self.client_identity.write().user = user.into();
    }

    /// Override the host name this client advertises to servers
    /// (`CA_PROTO_HOST_NAME`). Same scope as [`CaClient::set_user_name`]:
    /// new circuits read the updated slot at handshake time; existing
    /// circuits keep their host name (the EPICS server ignores
    /// `CA_PROTO_HOST_NAME` after the first channel — `host_name_action`,
    /// `chanCount != 0` → `ECA_INTERNAL`).
    pub fn set_host_name(&self, host: impl Into<Vec<u8>>) {
        self.client_identity.write().host = host.into();
    }

    /// Number of distinct operational CA virtual circuits this client
    /// currently holds. libca keys its circuit table on
    /// `(address, CA priority)` (`caServerID::operator==`,
    /// `caServerID.h:47-55`), so two channels to the same IOC at
    /// different priorities are two circuits. Mirrors libca
    /// `ca_get_ioc_connection_count()` (`cac::circuitCount` returns
    /// `circuitList.count`, `cac.cpp:401-406` / `access.cpp:671`) — a
    /// circuit-level (not channel-level) count, useful for sizing
    /// reconnect storms after an IOC restart.
    pub async fn ioc_connection_count(&self) -> usize {
        let (tx, rx) = oneshot::channel();
        if self
            .coord_tx
            .send(CoordRequest::GetIocConnectionCount { reply: tx })
            .is_err()
        {
            return 0;
        }
        rx.await.unwrap_or(0)
    }

    /// End the client, and return once its circuits are gone. Each first sends
    /// every put accepted on it, one that waits for its channel's states
    /// included, then closes its sending side and waits up to 30 s for the
    /// server to close the other. One whose server takes no more
    /// is given up, one already unresponsive at once:
    /// [`Self::shutdown_bound`]. Requests made from now on fail.
    pub async fn shutdown(&self) {
        self.subids.end();
        let _ = self.coord_tx.send(CoordRequest::Shutdown);
        let _ = self.circuits.clone().changed().await;
    }

    /// The longest [`Self::shutdown`] waits for servers that take no more data
    /// or never close. One that goes on taking queued puts has the client's
    /// `EPICS_CA_CONN_TMO` for each 16 KiB of them, and this counts from the
    /// start of the last or, when that is later, of the last wait for an ENUM
    /// channel's states ([`CaChannel::put_with_timeout`]).
    pub fn shutdown_bound(&self) -> std::time::Duration {
        transport::finish_bound(self.conn_tmo)
    }

    /// Create a persistent channel. Returns immediately (starts searching in background).
    ///
    /// Uses CA `priorityDefault` (0). To request a specific virtual-circuit
    /// priority, use [`Self::create_channel_with_priority`].
    pub fn create_channel(&self, name: impl AsRef<[u8]>) -> CaChannel {
        self.create_channel_with_priority(name, 0)
    }

    /// [`Self::create_channel_with_priority`] plus a
    /// [`CaChannel::connection_events`] receiver that exists before the
    /// search starts — libca's `ca_create_channel` connection callback. A
    /// receiver taken after the channel is created misses a connect that wins
    /// the race, together with the access rights it carries.
    pub fn create_channel_with_events(
        &self,
        name: impl AsRef<[u8]>,
        priority: u8,
    ) -> (CaChannel, broadcast::Receiver<ConnectionEvent>) {
        self.create_channel_expanded(
            expand_pv_name(name.as_ref()),
            priority.min(99),
            SearchReason::Initial,
            None,
            None,
        )
    }

    /// The channel of one of a database's links, opened by `pass`. `observer`
    /// is there before the search starts, and is called with every state the
    /// channel takes (see [`state::ConnObserver`]).
    pub(crate) fn create_link_channel(
        &self,
        name: impl AsRef<[u8]>,
        priority: u8,
        pass: Option<u64>,
        observer: state::ConnObserver,
    ) -> CaChannel {
        self.create_channel_expanded(
            expand_pv_name(name.as_ref()),
            priority,
            SearchReason::Link,
            pass,
            Some(observer),
        )
        .0
    }

    pub(crate) fn end_link_pass(&self, pass: u64) {
        let _ = self.coord_tx.send(CoordRequest::EndLinkPass { pass });
    }

    /// A channel a record opened itself ([`Self::create_channel`]), its
    /// `observer` as [`Self::create_link_channel`]'s.
    pub(crate) fn create_context_channel(
        &self,
        name: &[u8],
        observer: state::ConnObserver,
    ) -> CaChannel {
        let name = expand_pv_name(name);
        self.create_channel_expanded(name, 0, SearchReason::Initial, None, Some(observer))
            .0
    }

    /// Create a persistent channel at a specific CA priority (`0..=99`,
    /// libca `cacChannel::priorityMax`).
    ///
    /// priority is part of the virtual-circuit identity. Two
    /// channels to the same IOC at different priorities open independent
    /// TCP circuits (libca `ca_create_channel` priority parameter,
    /// `cadef.h:498-508`), so bulk and latency-sensitive traffic can be
    /// isolated. The priority is sent to the server in the
    /// `CA_PROTO_VERSION` message's data-type field. Values above 99 are
    /// clamped to 99 to match libca's range check
    /// (`cac.cpp:512-520`).
    pub fn create_channel_with_priority(&self, name: impl AsRef<[u8]>, priority: u8) -> CaChannel {
        self.create_channel_with_events(name, priority).0
    }

    fn create_channel_expanded(
        &self,
        pv_name: PvString,
        priority: u8,
        search: SearchReason,
        pass: Option<u64>,
        observer: Option<state::ConnObserver>,
    ) -> (CaChannel, broadcast::Receiver<ConnectionEvent>) {
        // reserve the cid against the live-set. Released by the
        // coordinator at `DropChannel` (the single channel-removal site).
        let cid = self.cid_alloc.allocate();
        let (mut conn_tx, conn_rx) =
            state::ConnEvents::new(16, monitor_queue_size(), self.callbacks.clone());
        conn_tx.observer = observer;
        let conn_view = conn_tx.view();

        // A name `ca_create_channel` refuses never reaches the wire. The
        // channel is still registered, as `Link::Refused`, so its drop
        // releases the cid, and it answers every request with the refusal.
        let refused = !channel_name_is_creatable(pv_name.as_bytes());
        if refused {
            tracing::warn!(
                cid,
                pv_name = %pv_name,
                len = pv_name.len(),
                "create_channel: invalid PV name refused (ECA_BADSTR)"
            );
            metrics::counter!("ca_client_create_channel_rejects_total").increment(1);
        }

        let _ = self.coord_tx.send(CoordRequest::RegisterChannel {
            cid,
            pv_name: pv_name.clone(),
            priority,
            search,
            pass,
            conn_tx,
        });

        let lifecycle = Arc::new(ChannelLifecycle {
            cid,
            coord_tx: self.coord_tx.clone(),
        });
        let channel_pv_name: Arc<[u8]> = Arc::from(pv_name.as_bytes());
        let channel = CaChannel {
            cid,
            pv_name: channel_pv_name,
            coord_tx: self.coord_tx.clone(),
            subids: self.subids.clone(),
            in_flight: self.in_flight.clone(),
            snapshots: self.snapshots.clone(),
            conn_tx: conn_view,
            cached_read: Arc::new(Mutex::new(None)),
            search_attempts: self.search_attempts.clone(),
            user_data: Arc::new(Mutex::new(None)),
            _lifecycle: lifecycle,
            reactor: self.reactor.clone(),
            exceptions: self.exception_slot.clone(),
            conn_tmo: self.conn_tmo,
            refused,
        };
        (channel, conn_rx)
    }

    fn cached_one_shot_channel(&self, name: &[u8]) -> CaChannel {
        let pv_name = expand_pv_name(name);
        self.one_shot_channels.lock().get_or_create(self, pv_name)
    }

    // --- Legacy one-shot API (backwards-compatible) ---

    /// The capability every task the client or one of its channels starts
    /// is spawned through: on the exec backend, its context's thread.
    pub(crate) fn reactor(&self) -> &epics_base_rs::runtime::task::Reactor {
        &self.reactor
    }

    /// The thread this client's tasks run on; `None` only once dropping.
    #[cfg(exec_backend)]
    pub(crate) fn context_thread(&self) -> Option<&Arc<context::ContextThread>> {
        self.context_thread.as_ref()
    }

    /// Append `addr` to the search engine's working address list at
    /// runtime. Mirrors libca `addAddrToChannelAccessAddressList`
    /// (iocinf.cpp:45) — the new entry is consulted on the next
    /// scheduled search round. Use when the application learns of
    /// a new IOC after `CaClient::new()` (e.g., service-discovery
    /// callback). Idempotent; duplicates are skipped.
    pub fn add_address(&self, addr: SocketAddr) {
        let _ = self.search_tx.send(SearchRequest::AddAddress(addr));
    }

    /// Replace the search engine's working address list. Mirrors
    /// libca `configureChannelAccessAddressList` (iocinf.cpp:166).
    /// Use when the application has authoritative knowledge of the
    /// IOC topology and wants to override env-derived state.
    pub fn set_address_list(&self, list: Vec<SocketAddr>) {
        let _ = self.search_tx.send(SearchRequest::SetAddressList(list));
    }

    pub async fn caget(&self, pv_name: impl AsRef<[u8]>) -> CaResult<(DbFieldType, EpicsValue)> {
        let ch = self.create_channel(pv_name);
        ch.wait_connected(ONE_SHOT_TIMEOUT).await?;
        let result = ch.get_with_timeout(ONE_SHOT_TIMEOUT).await;
        let _ = self
            .coord_tx
            .send(CoordRequest::DropChannel { cid: ch.cid });
        result
    }

    /// Bulk read for many PV names.
    ///
    /// Channels are cached by expanded PV name, so repeated calls avoid
    /// create/search/connect overhead and go straight through
    /// [`Self::get_many_with_timeout`], which coalesces same-server
    /// `READ_NOTIFY` requests into a single writer enqueue. Cold or
    /// disconnected cached channels are connected and retried once.
    /// Results are returned in input order.
    pub async fn caget_many<S>(&self, pv_names: &[S]) -> Vec<CaResult<(DbFieldType, EpicsValue)>>
    where
        S: AsRef<[u8]> + Sync,
    {
        self.caget_many_with_timeout(pv_names, Duration::from_secs(30))
            .await
    }

    /// Bulk by-name read with a caller-supplied connect/read timeout.
    pub async fn caget_many_with_timeout<S>(
        &self,
        pv_names: &[S],
        timeout: Duration,
    ) -> Vec<CaResult<(DbFieldType, EpicsValue)>>
    where
        S: AsRef<[u8]> + Sync,
    {
        let channels: Vec<CaChannel> = pv_names
            .iter()
            .map(|name| self.cached_one_shot_channel(name.as_ref()))
            .collect();

        let mut results = self.get_many_with_timeout(&channels, timeout).await;

        let retry_indices: Vec<usize> = results
            .iter()
            .enumerate()
            .filter_map(|(idx, result)| {
                if matches!(
                    result,
                    Err(CaError::Disconnected) | Err(CaError::ChannelNotFound(_))
                ) {
                    Some(idx)
                } else {
                    None
                }
            })
            .collect();

        if retry_indices.is_empty() {
            return results;
        }

        let connected = join_all(retry_indices.iter().map(|&idx| {
            let channel = channels[idx].clone();
            async move { (idx, channel.wait_connected(timeout).await) }
        }))
        .await;

        let mut ready_indices = Vec::new();
        let mut ready_channels = Vec::new();
        for (idx, result) in connected {
            match result {
                Ok(()) => {
                    ready_indices.push(idx);
                    ready_channels.push(channels[idx].clone());
                }
                Err(e) => results[idx] = Err(e),
            }
        }

        let read_results = self.get_many_with_timeout(&ready_channels, timeout).await;
        for (idx, result) in ready_indices.into_iter().zip(read_results) {
            results[idx] = result;
        }

        results
    }

    /// Bulk read for already-created channels under one
    /// `ca_pend_io(timeout)`.
    ///
    /// Unlike spawning `ch.get_with_timeout()` N times, this path constructs
    /// every request up front, groups requests by server, and enqueues one
    /// concatenated CA frame per server. That matches libca's bulk
    /// flush model more closely and avoids per-PV task scheduling.
    /// Results are returned in channel order.
    pub async fn get_many_with_timeout(
        &self,
        channels: &[CaChannel],
        timeout: Duration,
    ) -> Vec<CaResult<(DbFieldType, EpicsValue)>> {
        CaChannel::get_many_with_timeout(channels, timeout).await
    }

    /// Fire-and-forget write (CA_PROTO_WRITE). Matches C `caput` behavior:
    /// the channel is read back before it is dropped (`caput.c:579-583`), so
    /// a write the server rejects raises its exception before this returns,
    /// as libca raises a plain write's only while its channel is open
    /// (`cac.cpp:1050-1060`). A failed readback does not fail the write.
    pub async fn caput(&self, pv_name: impl AsRef<[u8]>, value_str: &str) -> CaResult<()> {
        let ch = self.create_channel(pv_name);
        ch.wait_connected(ONE_SHOT_TIMEOUT).await?;

        let (dbr_type, value) = caput_wire_value(&ch, value_str, ONE_SHOT_TIMEOUT).await?;
        ch.put_as_dbr_nowait(dbr_type, &value).await?;
        let _ = ch.get_with_timeout(ONE_SHOT_TIMEOUT).await;
        let _ = self
            .coord_tx
            .send(CoordRequest::DropChannel { cid: ch.cid });
        Ok(())
    }

    /// Write with completion callback (CA_PROTO_WRITE_NOTIFY). Matches C `caput -c`.
    pub async fn caput_callback(
        &self,
        pv_name: impl AsRef<[u8]>,
        value_str: &str,
        timeout_secs: f64,
    ) -> CaResult<()> {
        let ch = self.create_channel(pv_name);
        // Caller-supplied seconds: a non-finite or negative value is a
        // panic for `Duration::from_secs_f64`, so go through the same
        // saturating conversion the env-derived timeouts use.
        let timeout = crate::estdlib::duration_from_secs(timeout_secs);
        ch.wait_connected(timeout).await?;

        let (dbr_type, value) = caput_wire_value(&ch, value_str, timeout).await?;
        ch.put_as_dbr_with_timeout(dbr_type, &value, timeout)
            .await?;
        let _ = self
            .coord_tx
            .send(CoordRequest::DropChannel { cid: ch.cid });
        Ok(())
    }

    pub async fn cainfo(&self, pv_name: impl AsRef<[u8]>) -> CaResult<ChannelInfo> {
        let ch = self.create_channel(pv_name);
        ch.wait_connected(Duration::from_secs(3)).await?;

        let info = ch.info().await;
        let _ = self
            .coord_tx
            .send(CoordRequest::DropChannel { cid: ch.cid });
        info
    }

    /// Hand every value of a PV to `callback` until the client is shut
    /// down, across the PV's disconnects, which the callback is not told of
    /// ([`CaChannel::subscribe`] reports them). Any other subscription error
    /// ends it and is returned.
    pub async fn camonitor<F>(&self, pv_name: impl AsRef<[u8]>, mut callback: F) -> CaResult<()>
    where
        F: FnMut(EpicsValue),
    {
        let ch = self.create_channel(pv_name);
        let mut monitor = ch.subscribe().await?;

        while let Some(result) = monitor.recv().await {
            match result {
                Ok(snap) => callback(snap.value),
                Err(CaError::Disconnected) => {}
                Err(e) => return Err(e),
            }
        }

        Ok(())
    }
}

/// Ends the client as [`CaClient::shutdown`] does, without waiting: its tasks
/// go on sending what was queued, for as long as the runtime they were
/// spawned on runs. A caller about to end the runtime or the process awaits
/// `shutdown` first.
impl Drop for CaClient {
    fn drop(&mut self) {
        self.subids.end();
        let _ = self.coord_tx.send(CoordRequest::Shutdown);
        self._search_task.abort();
        #[cfg(ca_beacon_monitor)]
        self._beacon_task.abort();
        // Discovery forwarders hold a `search_tx` clone — abort them
        // so they don't outlive the client.
        #[cfg(all(feature = "client", tokio_backend))]
        for fwd in &self._discovery_forwarders {
            fwd.abort();
        }

        // Dropped on its own thread, which it does not join; when this is
        // its last owner, the tasks still parked on it are cancelled then.
        #[cfg(exec_backend)]
        {
            let context_thread = self.context_thread.take();
            let mut circuits = self.circuits.clone();
            self.reactor.spawn(async move {
                let _ = circuits.changed().await;
                drop(context_thread);
            });
        }
    }
}

/// A persistent CA channel with auto-reconnection.
/// Per-channel lifecycle guard. Holds the coordinator sender so a
/// `DropChannel` request fires exactly once — when the last
/// [`CaChannel`] clone is dropped. Pulled into its own type so that
/// `CaChannel: Clone` does NOT trigger a tear-down on every clone.
struct ChannelLifecycle {
    cid: u32,
    coord_tx: mpsc::UnboundedSender<CoordRequest>,
}

impl Drop for ChannelLifecycle {
    fn drop(&mut self) {
        let _ = self
            .coord_tx
            .send(CoordRequest::DropChannel { cid: self.cid });
    }
}

/// Warm READ_NOTIFY cache: persistent ioid and waiter used
/// by `get_many_with_timeout` to skip per-call `alloc_ioid` + DashMap
/// insert/remove. The first successful default GET on a channel
/// populates this; subsequent calls reuse `(ioid, sid)` and only
/// pay the actual `READ_NOTIFY` frame send + response decode.
///
/// Mirrors `epics-pva-rs` `CachedGet` — see `pvget_many` in
/// `client_native/context.rs` for the original design.
///
/// Invalidation: before each warm call the channel-side caller compares
/// `(io, sid, data_type, element_count)` against the circuit its requests
/// now go out on and the current snapshot. On mismatch (reconnect / DBR
/// change / element-count change) the cached entry is dropped and its
/// waiter removed; the next call falls back to the cold path.
///
/// On disconnect, the circuit's table drops the entry and fails the call
/// it is armed for. The channel-side `Option<CachedRead>` stays until the
/// next call takes it: a reconnected channel's new circuit no longer
/// matches `io`, even where the server hands back the same sid, and the
/// closed circuit refuses to arm it.
pub(crate) struct CachedRead {
    pub(crate) ioid: u32,
    /// The circuit whose table holds the warm waiter.
    pub(crate) io: Arc<CircuitIo>,
    pub(crate) sid: u32,
    pub(crate) data_type: u16,
    pub(crate) element_count: u32,
}

/// One READ_NOTIFY in flight. A get has no deadline of its own, so its
/// caller's (`ca_pend_io`'s) is the future being dropped: the drop takes the
/// waiter out of the registry, as an answered or disconnected read is.
struct PendingRead {
    io: Arc<CircuitIo>,
    ioid: u32,
    reply_rx: oneshot::Receiver<types::Answer<ReadReply>>,
}

impl PendingRead {
    /// The answer, or the disconnect's error.
    async fn reply(mut self) -> CaResult<ReadReply> {
        (&mut self.reply_rx)
            .await
            .map_err(|_| CaError::Shutdown)?
            .settle()
            .await
    }

    /// [`Self::reply`] for the client's own use, which no callback waits on.
    async fn unsettled(&mut self) -> CaResult<ReadReply> {
        (&mut self.reply_rx)
            .await
            .map_err(|_| CaError::Shutdown)?
            .unsettled()
    }
}

impl Drop for PendingRead {
    fn drop(&mut self) {
        self.io.remove_read(self.ioid);
    }
}

/// A get or a put no future waits on, until it is sent: dropped before, it
/// takes the waiter out, for `dropped` to end.
struct Unsent<'a, W> {
    io: Arc<CircuitIo>,
    ioid: Option<u32>,
    claim: fn(&CircuitIo, u32) -> Option<W>,
    dropped: fn(W),
    settling: types::Settling<'a>,
}

impl<W> Unsent<'_, W> {
    fn new(
        io: &Arc<CircuitIo>,
        ioid: u32,
        claim: fn(&CircuitIo, u32) -> Option<W>,
        dropped: fn(W),
    ) -> Self {
        Self {
            io: io.clone(),
            ioid: Some(ioid),
            claim,
            dropped,
            settling: types::Settling::default(),
        }
    }

    fn take(&mut self) -> Option<W> {
        (self.claim)(&self.io, self.ioid.take()?)
    }

    /// One whose turn in the line does not come has its `waiter` back, unless
    /// its circuit's end has answered it.
    async fn sent(mut self, waiter: &mut Option<W>) -> CaResult<()> {
        if let Some(line) = &mut self.settling.line
            && let Err(refused) = line.reached().await
        {
            *waiter = self.take();
            return Err(refused.into());
        }
        self.ioid = None;
        Ok(())
    }
}

impl<W> Drop for Unsent<'_, W> {
    fn drop(&mut self) {
        let mut settling = std::mem::take(&mut self.settling);
        let waiter = match &mut settling.line {
            Some(line) => line.leave(|| self.take()).flatten(),
            None => self.take(),
        };
        if let Some(waiter) = waiter {
            (self.dropped)(waiter);
        }
    }
}

/// One WRITE_NOTIFY in flight, as [`PendingRead`] is one READ_NOTIFY: the
/// drop takes the waiter out of the registry.
pub(crate) struct PendingWrite {
    io: Arc<CircuitIo>,
    ioid: u32,
    reply_rx: oneshot::Receiver<types::Answer<()>>,
}

impl PendingWrite {
    /// The server's completion, or the disconnect's error.
    pub(crate) async fn reply(mut self) -> CaResult<()> {
        (&mut self.reply_rx)
            .await
            .map_err(|_| CaError::Shutdown)?
            .settle()
            .await
    }
}

impl Drop for PendingWrite {
    fn drop(&mut self) {
        // The table holds the only sender, so a receiver that has finished
        // was answered or dropped by the table, which let go of the entry.
        if !self.reply_rx.is_terminated() {
            self.io.remove_write(self.ioid);
        }
    }
}

/// A native-typed put callback in flight. One held back waits for its task,
/// which starts once the admission it was issued under is released.
struct IssuedPut {
    write: PendingWrite,
    held: Option<Box<HeldPut>>,
}

impl IssuedPut {
    /// The completion of a put its caller has handed over: it is sent whether
    /// this is awaited or dropped.
    fn accepted(self) -> impl std::future::Future<Output = CaResult<()>> + Send + 'static {
        if let Some(held) = self.held {
            held.start(HeldPutReport::Completion);
        }
        self.write.reply()
    }

    /// The completion, awaited by the put's own caller: a put still held as
    /// this is dropped is not sent.
    fn awaited(self) -> impl std::future::Future<Output = CaResult<()>> + Send + 'static {
        let back = self.held.map(|held| {
            let back = held.take_back();
            held.start(HeldPutReport::Completion);
            back
        });
        let reply = self.write.reply();
        async move {
            let _back = back;
            reply.await
        }
    }
}

/// A put whose frame waits for its channel's states ([`StateText`]), read for
/// it alone: it has its place among the channel's requests, and is sent there
/// or, when the states do not come or have none for it, fails with the reason.
struct HeldPut {
    place: types::HeldPlace,
    states: PendingRead,
    text: StateText,
    /// `CA_PROTO_WRITE_NOTIFY` and its waiter's ioid, or `CA_PROTO_WRITE` and
    /// the channel's cid.
    cmd: u16,
    id: u32,
    sid: u32,
    server_minor: u16,
    server_addr: SocketAddr,
    /// Last, so the channel's clear follows the put.
    channel: CaChannel,
}

/// Where a held put's failure goes.
enum HeldPutReport {
    /// To its waiter.
    Completion,
    /// To the caller, which waits until the put is sent.
    Caller(oneshot::Sender<CaResult<()>>),
    /// To the client's exception handler: the caller has gone on.
    Exception,
}

/// Takes a [`HeldPut`] back as it drops: with the read of the states gone, the
/// put gives up its place.
struct TakeBack {
    io: Arc<CircuitIo>,
    states: u32,
}

impl Drop for TakeBack {
    fn drop(&mut self) {
        self.io.remove_read(self.states);
    }
}

impl HeldPut {
    fn take_back(&self) -> TakeBack {
        TakeBack {
            io: self.states.io.clone(),
            states: self.states.ioid,
        }
    }

    /// Send it once its states are read, on a task of its own: a caller that
    /// does not poll its completion would hold up the channel. Not to be
    /// called under the admission, which its place takes as a runtime that has
    /// ended drops the task here.
    fn start(self: Box<Self>, report: HeldPutReport) {
        let reactor = self.channel.reactor.clone();
        reactor.spawn(self.run(report));
    }

    /// Send it, for a caller that waits until it is sent: dropped before, it
    /// is not sent.
    fn sent(self: Box<Self>) -> impl std::future::Future<Output = CaResult<()>> + Send {
        let back = self.take_back();
        let (tx, rx) = oneshot::channel();
        self.start(HeldPutReport::Caller(tx));
        async move {
            let _back = back;
            rx.await.unwrap_or(Err(CaError::Shutdown))
        }
    }

    async fn run(mut self: Box<Self>, report: HeldPutReport) {
        let frame = self.frame().await;
        let HeldPut {
            place,
            states,
            id,
            server_addr,
            channel,
            ..
        } = *self;
        let sent = match frame {
            Ok(frame) => place.fill(frame),
            Err(e) => {
                drop(place);
                Err(e)
            }
        };
        match (report, sent) {
            (HeldPutReport::Caller(tx), sent) => {
                let _ = tx.send(sent);
            }
            (_, Ok(())) | (HeldPutReport::Exception, Err(CaError::Disconnected)) => {}
            (HeldPutReport::Exception, Err(e)) => types::dispatch_exception(
                &channel.exceptions,
                types::put_not_sent_exception(
                    PvString::from_bytes(&channel.pv_name[..]),
                    server_addr,
                    &e,
                ),
            ),
            (HeldPutReport::Completion, Err(e)) => {
                if let Some(waiter) = states.io.claim_write(id) {
                    waiter.send(types::Answer::local(Err(e)));
                }
            }
        }
    }

    /// Its frame, by the states the channel has now.
    async fn frame(&mut self) -> CaResult<Vec<u8>> {
        self.place.read_queued().await?;
        let conn_tmo = self.channel.conn_tmo;
        let reply = epics_base_rs::runtime::task::timeout(conn_tmo, self.states.unsettled())
            .await
            .unwrap_or(Err(CaError::Timeout));
        let states = match reply.and_then(CaChannel::decode_raw_read_reply) {
            Ok(read) => Ok(read.enums.map(|enums| enums.strings).unwrap_or_default()),
            // Taken back, or the circuit is gone.
            Err(CaError::Shutdown | CaError::Disconnected) => return Err(CaError::Disconnected),
            Err(e) => Err(e),
        };
        let (dbr_type, value) = match states {
            Ok(states) => self.text.resolve(&states).ok_or_else(|| {
                CaError::InvalidValue(format!(
                    "{}: {:?} is neither a state nor the number of one",
                    String::from_utf8_lossy(&self.channel.pv_name),
                    self.text.text.as_str_lossy()
                ))
            }),
            Err(e) => (self.text.more.then(|| self.text.as_text()).flatten())
                .ok_or_else(|| self.text.states_unread(&self.channel, &e)),
        }?;
        CaChannel::build_write_frame(
            self.cmd,
            self.sid,
            dbr_type,
            1,
            Some(self.id),
            value.to_bytes(),
            self.server_minor,
        )
    }
}

/// A channel's snapshot on the circuit whose send queue admitted the request
/// being queued: the request senders take one, so no request reaches a
/// circuit's queue except through its admission.
struct Admitted<'a> {
    snap: &'a ChannelSnapshotPublic,
    cid: u32,
    admission: &'a types::Admission<'a>,
}

impl Admitted<'_> {
    /// Queue a request of the channel, behind what it holds back.
    #[inline]
    fn send(&self, frame: Vec<u8>) -> CaResult<()> {
        self.admission.send(&self.snap.writer, self.cid, frame)
    }
}

impl std::ops::Deref for Admitted<'_> {
    type Target = ChannelSnapshotPublic;

    fn deref(&self) -> &ChannelSnapshotPublic {
        self.snap
    }
}

/// One read [`CaChannel::get_many_with_timeout`] registered on its circuit.
/// The waiter is this read's own until its answer settles it: dropped
/// before that — unsent, timed out, or with the call cancelled — it takes
/// the waiter back out of the table. A warm one goes too rather than back
/// to the cache, since its answer may still come and would answer the next
/// call that armed it.
struct BulkRead {
    index: usize,
    io: Arc<CircuitIo>,
    ioid: u32,
    reply_rx: oneshot::Receiver<types::Answer<ReadReply>>,
    /// `None` once the answer has settled the waiter.
    kind: Option<BulkReadKind>,
}

enum BulkReadKind {
    /// A one-shot waiter, whose first success fills the channel's cache.
    Cold {
        in_flight: InFlightOps,
        cid: u32,
        cache: Arc<Mutex<Option<CachedRead>>>,
        sid: u32,
        data_type: u16,
        element_count: u32,
    },
    /// The channel's cached waiter, taken out of `cache` for this call.
    Warm {
        cache: Arc<Mutex<Option<CachedRead>>>,
        cached: CachedRead,
    },
}

impl BulkRead {
    /// The answer by `deadline`.
    async fn settle(
        mut self,
        deadline: epics_base_rs::runtime::task::Instant,
    ) -> CaResult<(DbFieldType, EpicsValue)> {
        let reply_rx = &mut self.reply_rx;
        let result = epics_base_rs::runtime::task::timeout_at(deadline, async {
            match reply_rx.await {
                Ok(answer) => Some(answer.settle().await),
                Err(_) => None,
            }
        })
        .await;
        let decoded = match result {
            Ok(Some(Ok(reply))) => CaChannel::decode_plain_read_reply(reply),
            Ok(Some(Err(e))) => Err(e),
            Ok(None) => return Err(CaError::Shutdown),
            Err(_) => return Err(CaError::Timeout),
        };
        match self.kind.take() {
            // The first success installs a persistent warm waiter on the
            // circuit that answered; the read loop already took the one-shot.
            Some(BulkReadKind::Cold {
                in_flight,
                cid,
                cache,
                sid,
                data_type,
                element_count,
            }) if decoded.is_ok() => {
                let warm = ReadWaiter::Warm {
                    cid,
                    mode: ReadReplyMode::Plain,
                    reply_tx: None,
                };
                if let Ok(ioid) = self.io.register_read(&in_flight, warm) {
                    Self::keep(
                        &cache,
                        CachedRead {
                            ioid,
                            io: self.io.clone(),
                            sid,
                            data_type,
                            element_count,
                        },
                    );
                }
            }
            // Kept whatever the answer: one a disconnect took out of the
            // table is not armed again, and the next call goes cold.
            Some(BulkReadKind::Warm { cache, cached }) => Self::keep(&cache, cached),
            Some(BulkReadKind::Cold { .. }) | None => {}
        }
        decoded
    }

    /// Put `cached` in the channel's cache, or take its waiter out when
    /// another call filled the cache first.
    fn keep(cache: &Mutex<Option<CachedRead>>, cached: CachedRead) {
        let mut slot = cache.lock();
        if slot.is_none() {
            *slot = Some(cached);
        } else {
            drop(slot);
            cached.io.remove_read(cached.ioid);
        }
    }
}

impl Drop for BulkRead {
    fn drop(&mut self) {
        if self.kind.take().is_some() {
            self.io.remove_read(self.ioid);
        }
    }
}

/// The fields of [`ReadAdmit`] and [`WriteAdmit`] are private to this
/// module, so outside it only `admit_read` / `admit_write` can make one, and
/// the READ_NOTIFY / WRITE / WRITE_NOTIFY senders and their
/// `TransportCommand`s take one.
mod admission {
    use super::*;

    /// A READ_NOTIFY that passed [`admit_read`]: its DBR type and the element
    /// count it carries on the wire.
    pub(crate) struct ReadAdmit {
        data_type: u16,
        count: u32,
    }

    impl ReadAdmit {
        pub(crate) fn data_type(&self) -> u16 {
            self.data_type
        }

        pub(crate) fn count(&self) -> u32 {
            self.count
        }
    }

    /// A write that passed [`admit_write`], with the bytes it was admitted for.
    pub(crate) struct WriteAdmit {
        count: u32,
        payload: Vec<u8>,
    }

    impl WriteAdmit {
        pub(crate) fn count(&self) -> u32 {
            self.count
        }

        pub(crate) fn into_parts(self) -> (u32, Vec<u8>) {
            (self.count, self.payload)
        }
    }

    /// libca `nciu::read`'s gate ahead of queueing, in its order: the read
    /// right, then `countIn > this->count` as `ECA_BADCOUNT`
    /// (`nciu.cpp:282-287`), then `tcpiiu::readNotifyRequest`'s
    /// (`tcpiiu.cpp:1463-1478`): the type, the bound of what the circuit can
    /// carry (ECA_TOLARGE), and the native count for a zero (autosize)
    /// request to a peer before CA_V413, which would read `m_count == 0` as
    /// "no elements". Every read passes it before its waiter exists.
    pub(super) fn admit_read(
        snap: &ChannelSnapshotPublic,
        data_type: u16,
        count: u32,
    ) -> CaResult<ReadAdmit> {
        snap.permit_read()?;
        validate_count(snap, count)?;
        let count = crate::protocol::read_notify_wire_count(
            count,
            snap.element_count,
            data_type,
            snap.server_minor,
        )?;
        Ok(ReadAdmit { data_type, count })
    }

    /// libca `nciu::write`'s gate, both overloads, in their order: the write
    /// right, the count, then each string (`nciu.cpp:329-337,350-358`).
    pub(super) fn admit_write(
        snap: &ChannelSnapshotPublic,
        value: &EpicsValue,
    ) -> CaResult<WriteAdmit> {
        snap.permit_write()?;
        let count = value.count();
        validate_count(snap, count)?;
        validate_put_strings(value)?;
        Ok(WriteAdmit {
            count,
            payload: value.to_bytes(),
        })
    }
}
use admission::{ReadAdmit, WriteAdmit, admit_read, admit_write};

/// `countIn > this->count` is `outOfBounds`, `ECA_BADCOUNT`.
fn validate_count(snap: &ChannelSnapshotPublic, count: u32) -> CaResult<()> {
    if count > snap.element_count {
        return Err(CaError::BadCount);
    }
    Ok(())
}

/// C `nciu::stringVerify` rejects DBR_STRING elements that
/// exceed `MAX_STRING_SIZE` (40 bytes including the NUL terminator)
/// with `badString`, which `oldChannelNotify.cpp:445-447,502-504` answer
/// `ECA_BADSTR`. Pre-fix Rust silently truncated long strings
/// to 39 bytes + NUL inside `EpicsValue::to_bytes()`, so a
/// `put_string()` could write a different value than the caller
/// supplied. Validate up front so the call fails synchronously.
const MAX_STRING_SIZE: usize = 40;
/// What a DBR_GR_ENUM carries: this many states, each cut to this many bytes
/// with the NUL.
const MAX_ENUM_STATES: usize = 16;
const MAX_ENUM_STRING_SIZE: usize = 26;
fn validate_string_length(s: impl AsRef<[u8]>) -> CaResult<()> {
    // The CA cap is a byte cap (DBR_STRING is a fixed 40-byte field, 39 + NUL),
    // so measure the raw bytes — a lossy text view would mis-count non-UTF-8.
    // C requires room for the trailing NUL: payload >= len + 1.
    let len = s.as_ref().len();
    if len >= MAX_STRING_SIZE {
        return Err(CaError::WriteFailed(ECA_BADSTR));
    }
    Ok(())
}

/// The number `text` spells, units after it dropped, in plain decimal digits:
/// the one spelling every type of field reads whole. An integer field reads
/// digits alone, so 1 in "1.5e3", and by `dbConvertBase` 0 or 8 in "0x10" and
/// "010".
fn plain_decimal(text: &[u8]) -> Option<String> {
    let space = text.iter().take_while(|&&b| c_isspace(b.into())).count();
    let text = &text[space..];
    let read = strtod(text);
    // "inf" is a number; an overflow only reads as one.
    if read.len == 0 || (read.erange && read.value.is_infinite()) {
        return None;
    }
    let signed = usize::from(matches!(text[0], b'-' | b'+'));
    let (number, rest) = (&text[signed..read.len], &text[signed..]);
    // "0x10" and "0b11", which base 10 leaves at the 0.
    let end = strtoull(rest, 0).1;
    let prefixed = end >= number.len() && end > strtoull(rest, 10).1;
    let magnitude = match strtoull_errno(rest, 0) {
        Some((n, _)) if prefixed => n.to_string(),
        // Past 64 bits, and a double's reading stops short of it.
        None if prefixed && end > number.len() => return None,
        // Digits past a double's 53 bits stay as they are.
        _ if number.iter().all(|b| matches!(b, b'0'..=b'9' | b'.')) => {
            let digits = String::from_utf8_lossy(number);
            let digits = digits.trim_start_matches('0');
            let digits = if digits.contains('.') {
                digits.trim_end_matches('0').trim_end_matches('.')
            } else {
                digits
            };
            let zero = if digits.starts_with(|c: char| c.is_ascii_digit()) {
                ""
            } else {
                "0"
            };
            format!("{zero}{digits}")
        }
        _ => decimal_digits(read.value.abs()),
    };
    let sign = if text[0] == b'-' { "-" } else { "" };
    Some(format!("{sign}{magnitude}"))
}

/// The most texts that fit in a message of 16 KiB, the smallest limit of a
/// server. None tells its own, and the version does not either: R3.14.12, with
/// 16 KiB by default, speaks CA 4.13 as R7.0 does, with none.
const MAX_SURE_TEXTS: u32 =
    ((crate::protocol::MAX_TCP - crate::protocol::CaHeader::SIZE) / MAX_STRING_SIZE) as u32;

/// Whether `v`, the double nearest to the plain decimal `digits`, has another
/// whole part, which a 64-bit integer field stores of the digits.
fn rounds_whole_part(digits: &str, v: f64) -> bool {
    let magnitude = digits.trim_start_matches('-');
    let whole = magnitude.split('.').next().unwrap_or(magnitude);
    whole
        .parse::<u64>()
        .is_ok_and(|n| v.abs() as u128 != n.into())
}

/// `number` in plain decimal digits, which `strtod` reads back as it.
fn decimal_digits(number: f64) -> String {
    // Every digit of an integer, whose shortest ones are padded with zeros.
    if number.fract() == 0.0 {
        format!("{:.0}", number)
    } else {
        number.to_string()
    }
}

/// What a native-typed put sends.
enum NativePut<'v> {
    /// This value, as this type.
    Value(DbFieldType, Cow<'v, EpicsValue>),
    /// What the ENUM channel's states make of a text.
    ByStates(StateText),
}

impl NativePut<'_> {
    /// The numbers of `value` in the `native` type. The error is one that this
    /// does not carry.
    fn fitted(value: &EpicsValue, native: DbFieldType) -> Result<Self, Number> {
        Number::try_each(value, |n| n.fit(native).is_some())?;
        let numbers = native_numbers(value, native);
        Ok(Self::Value(native, Cow::Owned(numbers)))
    }
}

/// Whether the number `text` starts with is signed, its digits, and what is
/// after them. "inf" and "nan" are no state's number on any reading.
fn number_in(text: &[u8]) -> Option<(bool, &[u8], &[u8])> {
    let space = text.iter().take_while(|&&b| c_isspace(b.into())).count();
    let text = &text[space..];
    let signed = matches!(text.first(), Some(b'-' | b'+'));
    let (number, rest) = text.split_at(strtod(text).len);
    let number = number.get(usize::from(signed)..)?;
    matches!(number.first(), Some(b'0'..=b'9' | b'.')).then_some((signed, number, rest))
}

/// A text that spells a number otherwise than its server reads it: a server
/// takes a text for a state's string, then for a number by
/// `epicsParseUInt16(…, dbConvertBase, …)` (`dbConvert.c:1149-1230`), which
/// reads 8 in "010", 1 in "1.2e1" and, on a menu, nothing in "1.0" or "5 mm".
/// "010" is as good a state string as any, so only the states tell which it
/// is.
struct StateText {
    text: PvString,
    number: f64,
    /// More than the number is there, as in "10 second": where the states do
    /// not tell, it goes as it is, a state's string or refused by the server.
    more: bool,
}

impl StateText {
    /// `None` for a text its server reads as it is meant: a plain decimal, or
    /// one that is no number and can only be a state's string.
    fn new(text: &PvString) -> Option<Self> {
        let (signed, number, rest) = number_in(text.as_bytes())?;
        let plain = plain_decimal(text.as_bytes());
        let more = !rest.iter().all(|&b| c_isspace(b.into()));
        let as_meant = !signed
            && plain.as_deref().map(str::as_bytes) == Some(number)
            && number.iter().all(u8::is_ascii_digit)
            && !more;
        (!as_meant).then(|| StateText {
            text: text.clone(),
            number: plain.map_or(f64::INFINITY, |n| strtod(n.as_bytes()).value),
            more,
        })
    }

    fn as_text(&self) -> Option<(u16, EpicsValue)> {
        validate_string_length(self.text.as_bytes()).ok()?;
        Some((DBR_STRING, EpicsValue::String(self.text.clone())))
    }

    /// The DBR type and value it is sent as to a channel of these states, as
    /// `caput` finds them (`caput.c:491-509`), but that its warning for a
    /// number past them is the server's refusal here. A record of no states, as
    /// an mbbo with its values alone or a waveform, has none to be past, and
    /// stores any. `None` when no server takes it.
    fn resolve(&self, states: &[PvString]) -> Option<(u16, EpicsValue)> {
        let is_state = |text: &[u8]| states.iter().any(|s| s.as_bytes() == text);
        // A menu may have more states than a read carries, and longer ones.
        let is_cut = |state: &PvString| {
            state.as_bytes().len() >= MAX_ENUM_STRING_SIZE - 1
                && self.text.as_bytes().starts_with(state.as_bytes())
        };
        if is_state(self.text.as_bytes()) || states.iter().any(is_cut) {
            return self.as_text();
        }
        let n = self.number.trunc();
        let n = (0.0..=f64::from(u16::MAX)).contains(&n).then_some(n as u16);
        if let Some(n) = n
            && (states.is_empty() || usize::from(n) < states.len())
        {
            return Some((DbFieldType::Enum as u16, EpicsValue::Enum(n)));
        }
        // The server knows the states a read leaves out, and stores a
        // DBR_ENUM of any number.
        if self.more && states.len() >= MAX_ENUM_STATES {
            return self.as_text();
        }
        let decimal = n?.to_string();
        (!is_state(decimal.as_bytes()))
            .then(|| (DBR_STRING, EpicsValue::String(decimal.as_str().into())))
    }

    fn states_unread(&self, channel: &CaChannel, e: &CaError) -> CaError {
        CaError::InvalidValue(format!(
            "{}: whether {:?} is a state or a number is not known, as reading the states failed: {e}",
            String::from_utf8_lossy(&channel.pv_name),
            self.text.as_str_lossy()
        ))
    }
}

/// How sure it is that a number sent in a channel's CA type is stored as it
/// is: the type does not name the field's, and a server casts what the field
/// cannot hold. A number goes in the CA type if that carries it, as libca's
/// caller sends it; a text only if every field stores it.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Fit {
    /// Every type of field behind the CA type stores it.
    Every,
    /// Some do, and the CA type carries it, a DOUBLE as the nearest double.
    Some,
}

/// The least and the largest integer that every type of field behind a channel
/// of type `native` stores, as it does all between them and zero. An unsigned
/// field takes "-1" for its largest number, and so each down to that number's
/// negative (`epicsParseUInt32`).
fn every_field(native: DbFieldType) -> (i64, i64) {
    match native {
        // CHAR or UCHAR.
        DbFieldType::Char => (-128, 127),
        DbFieldType::Short => (-0x8000, 0x7fff),
        // ENUM; LONG or USHORT.
        DbFieldType::Enum | DbFieldType::Long => (-0xffff, 0xffff),
        // DOUBLE, ULONG, INT64 or UINT64.
        DbFieldType::Double => (-0xffff_ffff, 0xffff_ffff),
        _ => (i64::MIN, i64::MAX),
    }
}

/// A number given to a native-typed put.
#[derive(Clone, Copy)]
enum Number {
    Int(i128),
    Real(f64),
}

impl Number {
    /// Whether an integer field of this range, which has zero in it, stores it:
    /// one drops the fraction.
    fn within(self, (least, largest): (i64, i64)) -> bool {
        match self {
            Self::Int(n) => i128::from(least) <= n && n <= i128::from(largest),
            Self::Real(v) => least as f64 - 1.0 < v && v < largest as f64 + 1.0,
        }
    }

    /// Its [`Fit`] for a channel of type `native`, `None` when no field behind
    /// that stores it.
    fn fit(self, native: DbFieldType) -> Option<Fit> {
        if self.within(every_field(native)) {
            return Some(Fit::Every);
        }
        match native {
            // A UCHAR reads "-255" as 1, which is its byte. A CHAR is given the
            // same byte, as by a `ca_put` of a LONG: an old gateway stores a
            // text as characters.
            DbFieldType::Char => self.within((-255, 255)).then_some(Fit::Some),
            DbFieldType::Short | DbFieldType::Enum => None,
            DbFieldType::Long => self
                .within((i32::MIN.into(), i32::MAX.into()))
                .then_some(Fit::Some),
            DbFieldType::Double => Some(Fit::Some),
            DbFieldType::Float => {
                let v = self.as_f64();
                ((v as f32).is_finite() || !v.is_finite()).then_some(Fit::Every)
            }
            _ => Some(Fit::Every),
        }
    }

    fn as_f64(self) -> f64 {
        match self {
            Self::Int(n) => n as f64,
            Self::Real(v) => v,
        }
    }

    /// `f` of each number of `value` up to the first it refuses, which is the
    /// error; a text has none.
    fn try_each(value: &EpicsValue, mut f: impl FnMut(Self) -> bool) -> Result<(), Self> {
        fn each<T: Copy>(
            numbers: &[T],
            number: impl Fn(T) -> Number,
            f: &mut impl FnMut(Number) -> bool,
        ) -> Result<(), Number> {
            numbers.iter().try_for_each(|&n| {
                let n = number(n);
                if f(n) { Ok(()) } else { Err(n) }
            })
        }
        let f = &mut f;
        // `Char` is C's signed epicsInt8, as in every conversion of it.
        let signed = |n: u8| Self::Int((n as i8).into());
        let double = |v: f32| Self::Real(v.into());
        match value {
            EpicsValue::Char(n) => each(&[*n], signed, f),
            EpicsValue::CharArray(a) => each(a, signed, f),
            EpicsValue::UChar(n) => each(&[*n], |n| Self::Int(n.into()), f),
            EpicsValue::UCharArray(a) => each(a, |n| Self::Int(n.into()), f),
            EpicsValue::Short(n) => each(&[*n], |n| Self::Int(n.into()), f),
            EpicsValue::ShortArray(a) => each(a, |n| Self::Int(n.into()), f),
            EpicsValue::UShort(n)
            | EpicsValue::Enum(n)
            | EpicsValue::EnumWithChoices { index: n, .. } => {
                each(&[*n], |n| Self::Int(n.into()), f)
            }
            EpicsValue::UShortArray(a) | EpicsValue::EnumArray(a) => {
                each(a, |n| Self::Int(n.into()), f)
            }
            EpicsValue::Long(n) => each(&[*n], |n| Self::Int(n.into()), f),
            EpicsValue::LongArray(a) => each(a, |n| Self::Int(n.into()), f),
            EpicsValue::ULong(n) => each(&[*n], |n| Self::Int(n.into()), f),
            EpicsValue::ULongArray(a) => each(a, |n| Self::Int(n.into()), f),
            EpicsValue::Int64(n) => each(&[*n], |n| Self::Int(n.into()), f),
            EpicsValue::Int64Array(a) => each(a, |n| Self::Int(n.into()), f),
            EpicsValue::UInt64(n) => each(&[*n], |n| Self::Int(n.into()), f),
            EpicsValue::UInt64Array(a) => each(a, |n| Self::Int(n.into()), f),
            EpicsValue::Float(v) => each(&[*v], double, f),
            EpicsValue::FloatArray(a) => each(a, double, f),
            EpicsValue::Double(v) => each(&[*v], Self::Real, f),
            EpicsValue::DoubleArray(a) => each(a, Self::Real, f),
            EpicsValue::String(_) | EpicsValue::StringArray(_) => Ok(()),
        }
    }
}

impl std::fmt::Display for Number {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Int(n) => write!(f, "{n}"),
            Self::Real(v) => f.write_str(&fit_dbr_string(decimal_digits(*v))),
        }
    }
}

/// The number of the plain decimal `digits` in the length a DBR_STRING takes,
/// so that a DOUBLE field still reads it, and an integer one its whole part or
/// more digits than it takes.
fn fit_dbr_string(digits: String) -> String {
    const ROOM: usize = MAX_STRING_SIZE - 1;
    if digits.len() <= ROOM {
        return digits;
    }
    let (sign, magnitude) = match digits.strip_prefix('-') {
        Some(magnitude) => ("-", magnitude),
        None => ("", digits.as_str()),
    };
    let whole = magnitude.find('.').unwrap_or(magnitude.len());
    if whole > 30 {
        return format!("{sign}{}e{}", &magnitude[..30], whole - 30);
    }
    let Some(fraction) = magnitude.strip_prefix("0.") else {
        return digits[..ROOM].to_string();
    };
    let digits = fraction.trim_start_matches('0');
    let zeros = fraction.len() - digits.len();
    format!("{sign}0.{}e-{zeros}", &digits[..digits.len().min(30)])
}

/// `value`, whose numbers fit a channel of type `native`, in that type.
fn native_numbers(value: &EpicsValue, native: DbFieldType) -> EpicsValue {
    match value {
        // C's narrowing stores FLT_MIN for all that is smaller.
        EpicsValue::Double(v) if native == DbFieldType::Float => EpicsValue::Float(*v as f32),
        EpicsValue::DoubleArray(a) if native == DbFieldType::Float => {
            EpicsValue::FloatArray(a.iter().map(|&v| v as f32).collect())
        }
        _ => value.convert_to(native),
    }
}

/// Reject any DBR_STRING / DBR_STRING_ARRAY element in `value` that
/// exceeds the libca string cap. Scalar / numeric variants pass
/// through unchanged.
fn validate_put_strings(value: &EpicsValue) -> CaResult<()> {
    match value {
        EpicsValue::String(s) => validate_string_length(s),
        EpicsValue::StringArray(arr) => {
            for s in arr {
                validate_string_length(s)?;
            }
            Ok(())
        }
        _ => Ok(()),
    }
}

#[derive(Clone)]
pub struct CaChannel {
    cid: u32,
    pv_name: Arc<[u8]>,
    coord_tx: mpsc::UnboundedSender<CoordRequest>,
    subids: Subids,
    /// Shared in-flight registry for reads and writes (Option C
    /// Phase A). The gets and puts insert their reply oneshots
    /// directly here, bypassing the coordinator's `tokio::select!`
    /// loop. The transport's per-server read loop fulfils them on
    /// `ReadResponse` / `WriteResponse` arrival.
    in_flight: InFlightOps,
    /// Per-channel snapshot sidecar (Option C, Phase B). Read by hot
    /// paths in lieu of `CoordRequest::GetChannelInfo`.
    snapshots: ChannelSnapshots,
    conn_tx: state::ConnEventsView,
    /// Warm-read fast path. `None` until the first successful default
    /// GET; refilled (with a fresh Sender) on every subsequent
    /// `get_many_with_timeout` call. See `CachedRead`.
    ///
    /// `Arc<Mutex<...>>` so all clones of a `CaChannel` share the same
    /// cache slot — otherwise two clones would each pay the cold-path
    /// once on first use.
    cached_read: Arc<Mutex<Option<CachedRead>>>,
    /// Shared per-channel SEARCH attempt count (CA-035). Same map
    /// the SearchEngine bumps on every fanout (immediate + retransmit);
    /// cleared when the channel transitions to Connected.
    search_attempts: types::SearchAttempts,
    /// Opaque per-channel user data — Rust analog of libca
    /// `ca_set_puser`/`ca_puser` `void *` (cadef.h:243/251). Wrapped
    /// in an `Arc<Mutex<>>` so independent clones of the same channel
    /// see the same slot (the libca contract is "one PUSER per chid").
    user_data: Arc<Mutex<Option<Arc<dyn std::any::Any + Send + Sync>>>>,
    /// Refcounted lifecycle guard — see [`ChannelLifecycle`].
    _lifecycle: Arc<ChannelLifecycle>,
    /// The reactor the owning [`CaClient`] was created on, carried so a
    /// channel's own tasks (`sync_group`) start from a thread that has
    /// entered no runtime.
    reactor: epics_base_rs::runtime::task::Reactor,
    /// Where a put that [`Self::put_no_callback`] took and could not send is
    /// reported.
    exceptions: types::CaExceptionSlot,
    /// `EPICS_CA_CONN_TMO`, the longest a put waits for its channel's states.
    conn_tmo: Duration,
    /// Its name is one `ca_create_channel` refuses: every request answers
    /// ECA_BADSTR at once.
    refused: bool,
}

/// The value C `caput` puts for one scalar token (`caput.c:455-552`): every
/// non-ENUM type goes out as the escape-decoded `DBR_STRING`, so the server's
/// `putString*` (`epicsParse*`) decides what it means and refuses what does
/// not fit; an ENUM goes by menu name as a string, else as a `DBR_DOUBLE`
/// number, each under its own wire type. The client never parses a number into
/// the field's width. The menu read is `ca_pend_io(timeout)`'s
/// (`caput.c:458-460`).
async fn caput_wire_value(
    ch: &CaChannel,
    token: &str,
    timeout: Duration,
) -> CaResult<(u16, EpicsValue)> {
    // C `EpicsStr`: one `DBR_STRING` is at most 39 bytes plus the NUL.
    const DBR_STRING_PAYLOAD_MAX: usize = 39;
    let native = ch.with_snapshot(|s| Ok(s.native_type))?;
    let mut escaped = epics_base_rs::runtime::epics_string::raw_from_escaped(token);
    escaped.truncate(DBR_STRING_PAYLOAD_MAX);
    if native == DbFieldType::Enum {
        let menu = ch
            .get_with_metadata(DbrClass::Gr, timeout)
            .await?
            .enums
            .map(|e| e.strings)
            .unwrap_or_default();
        if menu
            .iter()
            .any(|name| name.as_bytes() == escaped.as_slice())
        {
            return Ok((
                DbFieldType::String as u16,
                EpicsValue::String(PvString::from_bytes(escaped)),
            ));
        }
        let text = String::from_utf8_lossy(&escaped);
        return match text.trim().parse::<f64>() {
            Ok(index) => Ok((DbFieldType::Double as u16, EpicsValue::Double(index))),
            Err(_) => Err(CaError::InvalidValue(format!(
                "Enum string value '{text}' invalid."
            ))),
        };
    }
    Ok((
        DbFieldType::String as u16,
        EpicsValue::String(PvString::from_bytes(escaped)),
    ))
}

#[cfg(test)]
impl CaChannel {
    /// Minimal throwaway channel for unit tests that need a
    /// [`MonitorHandle::channel`] field but never exercise the channel
    /// itself. Wires the provided `coord_tx` (so the lifecycle guard
    /// targets a live receiver) and leaves every sidecar empty.
    fn for_test(coord_tx: mpsc::UnboundedSender<CoordRequest>) -> Self {
        let conn_tx = state::ConnEvents::new(1, 256, callbacks::CallbackLane::inline())
            .0
            .view();
        let cid = 0;
        let lifecycle = Arc::new(ChannelLifecycle {
            cid,
            coord_tx: coord_tx.clone(),
        });
        CaChannel {
            cid,
            pv_name: Arc::from(b"test:pv".as_slice()),
            coord_tx,
            subids: Subids::new(),
            in_flight: InFlightOps::new(),
            snapshots: ChannelSnapshots::default(),
            conn_tx,
            cached_read: Arc::new(Mutex::new(None)),
            search_attempts: types::SearchAttempts::default(),
            user_data: Arc::new(Mutex::new(None)),
            _lifecycle: lifecycle,
            // Every real `CaChannel` is built on the executor its
            // subscription and put-callback tasks will run on, so the
            // fixture reads one too: a `CaChannel` that holds no executor
            // is not a shape production can produce, and a test built on
            // one would be testing an object that cannot exist.
            reactor: epics_base_rs::runtime::task::Reactor::current()
                .expect("`CaChannel::for_test` must be called from an async test body"),
            exceptions: Default::default(),
            conn_tmo: Duration::from_secs(30),
            refused: false,
        }
    }
}

/// How a CA GET resolves its on-the-wire READ_NOTIFY element count.
///
/// `caget` issues its request in one of two modes, and C resolves the
/// user's `-#` element count differently in each (`caget.c:197-218`):
///
/// - [`ReqCount::Fixed`] mirrors the synchronous `ca_array_get` branch
///   (`caget.c:208`): `reqElems && reqElems < nElems ? reqElems : nElems`.
///   A `0` (no `-#`, or `-# 0`) means "the channel's current native
///   element count", so the request always carries a concrete count.
/// - [`ReqCount::Autosize`] mirrors the `ca_array_get_callback` branch
///   (`caget.c:200-205`): `reqElems > nElems ? nElems : reqElems`. A `0`
///   (no positive `-#`) is sent **verbatim** as the CA autosize request,
///   so the IOC reports each response with the record's *current* element
///   count — a dynamic waveform with `NORD < NELM` returns only `NORD`
///   elements instead of the full `NELM`.
///
/// `From<u32>` maps a bare count to [`ReqCount::Fixed`], so existing
/// callers that pass `0` keep the "0 = native count" contract unchanged;
/// only the callback tool front-end constructs [`ReqCount::Autosize`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReqCount {
    /// Request exactly this many elements; `0` is resolved to the native
    /// element count (synchronous `ca_array_get`, `caget.c:208`).
    Fixed(u32),
    /// Send this count verbatim, including `0` (CA autosize); callback
    /// `ca_array_get_callback`, `caget.c:200`.
    Autosize(u32),
}

impl From<u32> for ReqCount {
    /// A bare element count is a [`ReqCount::Fixed`] request — preserving
    /// the long-standing "0 = full native count" convention for every
    /// caller that has not opted into autosize.
    fn from(count: u32) -> Self {
        ReqCount::Fixed(count)
    }
}

impl ReqCount {
    /// The concrete element count to put on the wire, given the channel's
    /// `native` element count. `Fixed(0)` resolves to `native`; every
    /// other value (including `Autosize(0)`) is passed through. The GET
    /// paths still apply libca's `ECA_BADCOUNT` guard, so a resolved count
    /// greater than `native` is rejected rather than silently clamped.
    pub fn resolve(self, native: u32) -> u32 {
        match self {
            ReqCount::Fixed(0) => native,
            ReqCount::Fixed(n) | ReqCount::Autosize(n) => n,
        }
    }
}

/// A DBR type a subscription names, `0..=LAST_BUFFER_TYPE`. Its own type,
/// so a mask or a count cannot be passed in its place.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DbrType(u16);

impl DbrType {
    /// `code` as a request type; past `LAST_BUFFER_TYPE` it is
    /// `CaError::UnsupportedType`, libca's `ECA_BADTYPE`
    /// (`oldChannelNotify.cpp:551`).
    pub fn new(code: u16) -> CaResult<Self> {
        if code > epics_base_rs::types::LAST_BUFFER_TYPE {
            return Err(CaError::UnsupportedType(code));
        }
        Ok(Self(code))
    }

    /// The type code on the wire.
    pub fn code(self) -> u16 {
        self.0
    }
}

impl CaChannel {
    /// Resolved once the channel is connected and its connection events
    /// were sent, or with `ChannelNotFound` after `timeout`.
    ///
    /// From a callback, which would wait behind itself, it answers at once
    /// from the events this client's callbacks were sent: `Ok` when they
    /// left the channel connected, else ECA_EVDISALLOW, as libca's
    /// `ca_pend_io` refuses a callback (`ca_client_context.cpp:530-533`).
    pub async fn wait_connected(&self, timeout: Duration) -> CaResult<()> {
        if self.refused {
            return Err(self.not_connected());
        }
        if callbacks::in_callback() {
            return if self.conn_tx.fold().connected {
                Ok(())
            } else {
                Err(CaError::ServerError(
                    epics_base_rs::error::eca::ECA_EVDISALLOW,
                ))
            };
        }
        let (reply_tx, reply_rx) = oneshot::channel();
        let _ = self.coord_tx.send(CoordRequest::WaitConnected {
            cid: self.cid,
            reply: reply_tx,
        });
        epics_base_rs::runtime::task::timeout(timeout, reply_rx)
            .await
            .map_err(|_| {
                // Display text only: `CaError` carries `String`, and libca has
                // no counterpart message whose bytes this would have to match.
                CaError::ChannelNotFound(String::from_utf8_lossy(&self.pv_name).into_owned())
            })?
            .map_err(|_| CaError::Shutdown)
    }

    /// Get channel-level metadata (native type, element count, host, access rights)
    /// without performing a CA read.
    pub async fn info(&self) -> CaResult<ChannelInfo> {
        self.with_installed(|snap| Ok(self.info_of(snap)))
    }

    fn info_of(&self, snap: &ChannelSnapshotPublic) -> ChannelInfo {
        ChannelInfo {
            pv_name: PvString::from(&*self.pv_name),
            server_addr: snap.server_addr,
            native_type: snap.native_type,
            element_count: snap.element_count,
            access_rights: snap.access_rights,
        }
    }

    /// Number of SEARCH attempts the engine has emitted on behalf of
    /// this channel since it was last connected. Counts the immediate
    /// first SEARCH (fired at Schedule time) AND every subsequent
    /// bucket-tick retransmit. One attempt == one fanout call
    /// regardless of how many UDP datagrams the addr_list /
    /// nameserver duplication produces, matching libca
    /// `ca_search_attempts(chid)` semantics (cadef.h:1907).
    ///
    /// Returns 0 for an already-connected channel (the counter is
    /// cleared on successful CREATE_CHANNEL).
    pub fn search_attempts(&self) -> u32 {
        self.search_attempts
            .get(&self.cid)
            .map(|e| e.load(std::sync::atomic::Ordering::Relaxed))
            .unwrap_or(0)
    }

    /// Phase B fast-path: run `f` on the channel's published snapshot
    /// without touching the coordinator. Returns `Disconnected` if either
    /// no snapshot is published yet (channel is searching/connecting/
    /// failed-to-resolve native type) or the channel's circuit is
    /// unresponsive.
    ///
    /// `f` reads the entry in place, under its shard's read lock, and
    /// cannot await, so the coordinator's next write to the entry waits
    /// for one request's framing at most.
    pub(crate) fn with_snapshot<R>(
        &self,
        f: impl FnOnce(&ChannelSnapshotPublic) -> CaResult<R>,
    ) -> CaResult<R> {
        let snap = self
            .snapshots
            .get(&self.cid)
            .filter(|s| s.state.is_operational())
            .ok_or_else(|| self.not_connected())?;
        f(&snap)
    }

    /// C `ca_client_context::eliminateExcessiveSendBacklog` for a
    /// subscription, whose wait libca makes before it subscribes
    /// (`oldChannelNotify.cpp:568-578`).
    async fn send_backlog_drained(&self) -> CaResult<()> {
        let io = self.with_snapshot(|snap| Ok(snap.writer.io.clone()))?;
        Ok(io.send_backlog_drained().await?)
    }

    /// The request `issue` sends, and its answer, under
    /// `ca_pend_io(timeout)`. The wait for the circuit's send backlog counts
    /// against the bound, so a request still waiting when it runs out is
    /// never sent; a [`PendingRead`] or [`PendingWrite`] the bound drops is
    /// withdrawn.
    async fn within<T, F>(
        &self,
        timeout: Duration,
        issue: impl FnOnce(&Admitted<'_>) -> CaResult<F>,
    ) -> CaResult<T>
    where
        F: std::future::Future<Output = CaResult<T>>,
    {
        let answered = async {
            let mut line = None;
            let answer = self.taken(&mut line, issue)?;
            LinePlace::queued(line).await?;
            answer.await
        };
        epics_base_rs::runtime::task::timeout(timeout, answered)
            .await
            .unwrap_or(Err(CaError::Timeout))
    }

    /// The request `send` queues, taken by the channel's circuit
    /// ([`CircuitIo::take`]).
    #[inline]
    fn taken<R>(
        &self,
        line: &mut Option<LinePlace>,
        send: impl FnOnce(&Admitted<'_>) -> CaResult<R>,
    ) -> CaResult<R> {
        let io = self.with_snapshot(|snap| Ok(snap.writer.io.clone()))?;
        io.take(line, |admission| self.on_circuit(&io, admission, send))?
    }

    /// [`Self::taken`], once it is queued.
    async fn admitted<R>(&self, send: impl FnOnce(&Admitted<'_>) -> CaResult<R>) -> CaResult<R> {
        let mut line = None;
        let request = self.taken(&mut line, send)?;
        LinePlace::queued(line).await?;
        Ok(request)
    }

    /// [`Self::admitted`] for a caller that cannot await
    /// ([`CircuitIo::admit_and_queue_blocking`]).
    fn admitted_blocking<R>(&self, send: impl FnOnce(&Admitted<'_>) -> CaResult<R>) -> CaResult<R> {
        let io = self.with_snapshot(|snap| Ok(snap.writer.io.clone()))?;
        io.admit_and_queue_blocking(|admission| self.on_circuit(&io, admission, send))?
    }

    /// `send` on the channel's snapshot, under `io`'s `admission`. A channel
    /// whose requests have moved to another circuit since is refused, as
    /// libca's wait fails on a circuit gone (`tcpiiu.cpp:1733-1736`).
    fn on_circuit<R>(
        &self,
        io: &Arc<CircuitIo>,
        admission: &types::Admission<'_>,
        send: impl FnOnce(&Admitted<'_>) -> CaResult<R>,
    ) -> CaResult<R> {
        self.with_snapshot(|snap| {
            if !Arc::ptr_eq(&snap.writer.io, io) {
                return Err(CaError::Disconnected);
            }
            send(&Admitted {
                snap,
                cid: self.cid,
                admission,
            })
        })
    }

    /// What a request finds on a channel that is not connected.
    fn not_connected(&self) -> CaError {
        if self.refused {
            CaError::ServerError(epics_base_rs::error::eca::ECA_BADSTR)
        } else {
            CaError::Disconnected
        }
    }

    /// [`Self::with_snapshot`] for what a channel installed in its server
    /// answers on an unresponsive circuit too, as `ca_field_type` and
    /// `ca_element_count` do.
    fn with_installed<R>(
        &self,
        f: impl FnOnce(&ChannelSnapshotPublic) -> CaResult<R>,
    ) -> CaResult<R> {
        let snap = self
            .snapshots
            .get(&self.cid)
            .ok_or_else(|| self.not_connected())?;
        f(&snap)
    }

    fn build_read_notify_frame(
        snap: &ChannelSnapshotPublic,
        admit: &ReadAdmit,
        ioid: u32,
    ) -> CaResult<Vec<u8>> {
        let count = admit.count();
        let peer_minor = snap.server_minor;
        let mut hdr = CaHeader::new(CA_PROTO_READ_NOTIFY);
        hdr.data_type = admit.data_type();
        hdr.cid = snap.sid;
        hdr.available = ioid;
        // C parity (`comQueSend.cpp:285`): extended form is needed for
        // `nElem >= 0xffff`, not just `> 0xffff`. Routing 0xFFFF
        // through the normal branch would wedge `count = 0xFFFF` into
        // `m_count` — which a strict peer interprets as an extended
        // marker with missing annex bytes. `set_payload_size` refuses
        // the extended form for a pre-V49 peer (`comQueSend.cpp:299`
        // `throw cacChannel::outOfBounds()` → ECA_BADCOUNT,
        // `oldChannelNotify.cpp:309`) without a byte reaching the wire.
        // In practice the caller's element bound (ECA_TOLARGE,
        // `tcpiiu.cpp:1470`) fires first on a pre-V49 circuit: MAX_TCP
        // caps the count far below 0xffff.
        if count >= 0xFFFF {
            hdr.set_payload_size(0, count, peer_minor)
                .map_err(|_| CaError::BadCount)?;
        } else {
            hdr.count = count as u16;
        }
        Ok(hdr.to_bytes_extended().to_vec())
    }

    fn decode_plain_read_reply(reply: ReadReply) -> CaResult<(DbFieldType, EpicsValue)> {
        match reply {
            ReadReply::Plain { dbr_type, value } => Ok((dbr_type, value)),
            ReadReply::Raw {
                data_type,
                count,
                data,
            } => {
                // The array/`count != 1` half of the same READ_NOTIFY
                // decode `make_read_reply` does for scalars — same wire
                // carrier, or a CHAR waveform would answer differently from
                // a CHAR scalar on one channel.
                let dbr_type = DbFieldType::from_u16(data_type)?.wire_carrier();
                EpicsValue::from_bytes_array(dbr_type, &data, count as usize)
                    .map(|value| (dbr_type, value))
            }
        }
    }

    fn decode_raw_read_reply(reply: ReadReply) -> CaResult<Snapshot> {
        match reply {
            ReadReply::Raw {
                data_type,
                count,
                data,
            } => decode_dbr(data_type, &data, count as usize),
            ReadReply::Plain { .. } => Err(CaError::Protocol(
                "metadata read returned a plain scalar reply".into(),
            )),
        }
    }

    /// Thin alias for the crate's put-framing owner,
    /// [`crate::protocol::build_put_frame`] (C
    /// `comQueSend::insertRequestWithPayLoad`).
    fn build_write_frame(
        cmd: u16,
        sid: u32,
        data_type: u16,
        count: u32,
        ioid: Option<u32>,
        payload: Vec<u8>,
        peer_minor: u16,
    ) -> CaResult<Vec<u8>> {
        crate::protocol::build_put_frame(cmd, sid, data_type, count, ioid, payload, peer_minor)
    }

    /// Send the admitted value as a fire-and-forget `CA_PROTO_WRITE`. See
    /// [`Self::send_write_notify`] for the `data_type` contract.
    fn send_write_nowait_fast(
        &self,
        snap: &Admitted<'_>,
        data_type: u16,
        admit: WriteAdmit,
    ) -> CaResult<()> {
        // Same pre-queue type and element bounds as `send_write_notify` — a
        // fire-and-forget put goes through the identical
        // `comQueSend::insertRequestWithPayLoad`, so `ca_array_put` returns
        // ECA_BADTYPE / ECA_BADCOUNT synchronously rather than sending.
        crate::protocol::check_write_request(admit.count(), data_type, snap.server_minor)?;
        let (count, payload) = admit.into_parts();
        snap.send(Self::build_write_frame(
            CA_PROTO_WRITE,
            snap.sid,
            data_type,
            count,
            Some(self.cid),
            payload,
            snap.server_minor,
        )?)
    }

    /// [`Self::get_with_timeout`] of each channel under one
    /// `ca_pend_io(timeout)`: a read not answered by then gives
    /// `CaError::Timeout`.
    pub async fn get_many_with_timeout(
        channels: &[CaChannel],
        timeout: Duration,
    ) -> Vec<CaResult<(DbFieldType, EpicsValue)>> {
        // Cold path = first call on a channel; allocates a fresh ioid +
        // ReadWaiter::OneShot. Warm path = subsequent calls reuse the
        // channel's CachedRead (persistent ioid + ReadWaiter::Warm, armed per
        // call) — no `alloc_ioid`, no DashMap insert, dispatcher uses a
        // read-locked `get` instead of a write-locked `remove`. Mirrors PVA
        // `pvget_many` (epics-pva-rs `client_native/context.rs`).
        struct BulkReadGroup<'a> {
            writer: DirectServerWriter,
            channels: Vec<(usize, &'a CaChannel)>,
        }

        let deadline = epics_base_rs::runtime::task::deadline_from_now(timeout);
        // `None` is a read not sent before the bound ran out.
        let mut results: Vec<Option<CaResult<(DbFieldType, EpicsValue)>>> =
            (0..channels.len()).map(|_| None).collect();
        // One group per circuit, told apart by the circuit itself: channels
        // to one IOC at different priorities ride independent circuits, and
        // so do channels of two clients, so their READ_NOTIFY frames must not
        // be coalesced onto one. A group holds its circuit's `Arc`, so the
        // address keying it cannot be reused while the map lives.
        let mut groups: HashMap<usize, BulkReadGroup<'_>> = HashMap::new();
        for (index, ch) in channels.iter().enumerate() {
            match ch.with_snapshot(|snap| Ok(snap.writer.clone())) {
                Ok(writer) => groups
                    .entry(Arc::as_ptr(&writer.io) as usize)
                    .or_insert_with(|| BulkReadGroup {
                        writer,
                        channels: Vec::new(),
                    })
                    .channels
                    .push((index, ch)),
                Err(e) => results[index] = Some(Err(e)),
            }
        }

        // Each circuit admits its reads on its own send backlog, under the
        // bound, and registers and sends them the moment it does: a
        // congested circuit holds up only its own reads, which have neither
        // waiter nor frame once the bound has run out.
        let circuits = groups.into_values().map(|group| async move {
            let BulkReadGroup { writer, channels } = group;
            let io = &writer.io;
            let queued = epics_base_rs::runtime::task::timeout_at(
                deadline,
                io.admit_and_queue(|admission| {
                    let mut frame = Vec::new();
                    let mut reads = Vec::with_capacity(channels.len());
                    let mut settled = Vec::new();
                    for &(index, ch) in &channels {
                        match ch.on_circuit(io, admission, |snap| ch.bulk_read(index, snap)) {
                            Ok((read, bytes)) => {
                                let queued = if admission.sends_apart(ch.cid) {
                                    admission.send(&writer, ch.cid, bytes)
                                } else {
                                    frame.extend_from_slice(&bytes);
                                    Ok(())
                                };
                                match queued {
                                    Ok(()) => reads.push(read),
                                    Err(e) => settled.push((index, Some(Err(e)))),
                                }
                            }
                            Err(e) => settled.push((index, Some(Err(e)))),
                        }
                    }
                    if !frame.is_empty() && writer.send_frame(frame).is_err() {
                        settled.extend(
                            reads
                                .drain(..)
                                .map(|read| (read.index, Some(Err(CaError::Disconnected)))),
                        );
                    }
                    (reads, settled)
                }),
            )
            .await;
            let (reads, mut settled) = match queued {
                Ok(Ok(queued)) => queued,
                Ok(Err(refused)) => {
                    return channels
                        .iter()
                        .map(|&(index, _)| (index, Some(Err(refused.into()))))
                        .collect();
                }
                Err(_) => return channels.iter().map(|&(index, _)| (index, None)).collect(),
            };
            // Sequential drain (mirrors PVA `pvget_many`): the read_loop
            // dispatches the circuit's responses back-to-back as the burst
            // arrives, so most rx's are already ready by the time we reach
            // them, and CA answers a circuit's requests in order.
            for read in reads {
                let index = read.index;
                settled.push((index, Some(read.settle(deadline).await)));
            }
            settled
        });
        for (index, result) in join_all(circuits).await.into_iter().flatten() {
            results[index] = result;
        }

        results
            .into_iter()
            .map(|r| r.unwrap_or(Err(CaError::Timeout)))
            .collect()
    }

    /// Register this channel's read `index` of a
    /// [`Self::get_many_with_timeout`] on its admitted circuit, and frame it.
    fn bulk_read(&self, index: usize, snap: &Admitted<'_>) -> CaResult<(BulkRead, Vec<u8>)> {
        let admit = admit_read(snap, snap.native_type as u16, snap.element_count)?;

        let writer = &snap.writer;

        // Warm-path attempt: take the cached entry iff its waiter sits
        // in the table of the circuit this read goes out on, for the
        // live sid, type and count. A mismatch (reconnect ⇒ new
        // circuit, or DB record edit ⇒ new native type / count) evicts
        // both the channel-side cached_read and the circuit-side
        // waiter; the next call falls through to cold and re-populates
        // from scratch.
        let warm_taken: Option<CachedRead> = {
            let mut guard = self.cached_read.lock();
            let matches = matches!(guard.as_ref(), Some(c)
                if Arc::ptr_eq(&c.io, &writer.io)
                    && c.sid == snap.sid
                    && c.data_type == snap.native_type as u16
                    && c.element_count == snap.element_count);
            if matches {
                guard.take()
            } else if let Some(stale) = guard.take() {
                stale.io.remove_read(stale.ioid);
                None
            } else {
                None
            }
        };

        // The dispatcher takes an armed waiter's answer without
        // removing the table entry. One a disconnect has taken out
        // since the cache was filled is not armed again: the read goes
        // cold, as libca issues a new IO after a recovery
        // (`cac.cpp:689-697`).
        let warm =
            warm_taken.and_then(|cached| Some((cached.io.arm_warm_read(cached.ioid)?, cached)));
        let read = if let Some((reply_rx, cached)) = warm {
            BulkRead {
                index,
                io: cached.io.clone(),
                ioid: cached.ioid,
                reply_rx,
                kind: Some(BulkReadKind::Warm {
                    cache: self.cached_read.clone(),
                    cached,
                }),
            }
        } else {
            let (reply_tx, reply_rx) = oneshot::channel();
            let ioid = writer
                .io
                .register_read(
                    &self.in_flight,
                    ReadWaiter::OneShot {
                        cid: self.cid,
                        mode: ReadReplyMode::Plain,
                        reply_tx,
                    },
                )
                .map_err(|_| CaError::Disconnected)?;
            BulkRead {
                index,
                io: writer.io.clone(),
                ioid,
                reply_rx,
                kind: Some(BulkReadKind::Cold {
                    in_flight: self.in_flight.clone(),
                    cid: self.cid,
                    cache: self.cached_read.clone(),
                    sid: snap.sid,
                    data_type: snap.native_type as u16,
                    element_count: snap.element_count,
                }),
            }
        };
        // Unframeable for this peer: fails locally without touching
        // the wire, and the drop takes the waiter out.
        let frame = Self::build_read_notify_frame(snap, &admit, read.ioid)?;
        Ok((read, frame))
    }

    /// The rights the channel's last `AccessRightsChanged` reported, read
    /// from the coordinator's state rather than a receiver, so never older
    /// than the event a receiver is handling. An unresponsive channel
    /// answers the no-rights its down edge reported (`nciu.cpp:170-177`),
    /// not its held permits as `ca_write_access` would, until a rights
    /// frame or the recovery reports others. The coordinator stores a
    /// frame's rights before it dispatches the frames after it, so a monitor
    /// event never sees older rights here than the stream carried ahead of
    /// it.
    pub fn access_rights(&self) -> AccessRights {
        self.snapshots
            .get(&self.cid)
            .map_or(AccessRights::from_u32(0), |s| s.access_rights)
    }

    /// Where the connected channel's last time without the read right, lost
    /// or absent from the connect, began among its monitors' updates and its
    /// gets' answers: one with a lower [`Arrival`] was read off the circuit
    /// before it. `None` when it always had the right; an outage does not
    /// count.
    pub fn read_lost(&self) -> Option<Arrival> {
        self.conn_tx.lane().read_lost().map(Arrival)
    }

    /// The channel's native field type, known once connected. Mirrors
    /// libca `ca_field_type(chid)` — the CLI tools read it after connect
    /// to decide the readback DBR type (e.g. ENUM → STRING by default,
    /// see [`enum_string_readback_dbr`]). Returns `Err(Disconnected)`
    /// unless the channel is installed in its server.
    pub fn native_field_type(&self) -> CaResult<DbFieldType> {
        self.with_installed(|s| Ok(s.native_type))
    }

    /// The channel's native element count, known once connected. Mirrors
    /// libca `ca_element_count(chid)` — the CLI tools read it after connect
    /// to clamp a `-#` requested element count to the array bound before
    /// issuing the request (C `caget.c:200` / `camonitor.c:169`). Returns
    /// `Err(Disconnected)` unless the channel is installed in its server.
    pub fn element_count(&self) -> CaResult<u32> {
        self.with_installed(|s| Ok(s.element_count))
    }

    /// The native type and count a put issued now would go out for, and the
    /// rights it would meet: the state [`Self::put_link`] issues from, which
    /// is ahead of the connection events still to be delivered.
    pub(crate) fn put_target(&self) -> CaResult<(DbFieldType, u32, AccessRights)> {
        self.with_snapshot(|s| Ok((s.native_type, s.element_count, s.access_rights)))
    }

    /// The connection a put admitted now is for, `None` when it is not
    /// admitted. [`Self::put_link`] tells `take` the one it issues on.
    pub(crate) fn put_connection(&self) -> Option<NonZeroU64> {
        self.with_snapshot(|s| s.permit_write().map(|()| s.connection))
            .ok()?
    }

    /// The circuit a request issued now goes out on.
    pub(crate) fn circuit(&self) -> CaResult<Arc<types::CircuitIo>> {
        self.with_snapshot(|snap| Ok(snap.writer.io.clone()))
    }

    /// `ca_array_get` of the native type under `ca_pend_io(timeout)`: an
    /// answer not in by then gives `CaError::Timeout`. Every awaitable get
    /// takes its bound; [`Self::get_callback`] is the one without.
    pub async fn get_with_timeout(&self, timeout: Duration) -> CaResult<(DbFieldType, EpicsValue)> {
        self.get_with_timeout_count(timeout, 0).await
    }

    /// Plain (no-metadata) GET requesting `count` array elements, under
    /// `ca_pend_io(timeout)`. `count` accepts a bare `u32`
    /// ([`ReqCount::Fixed`], where `0` resolves to the full native count) or
    /// [`ReqCount::Autosize`] (callback mode, where `0` is sent verbatim as
    /// the CA autosize request). The count-aware sibling of
    /// [`Self::get_with_timeout`], mirroring the metadata/exact-type GET
    /// paths ([`Self::get_with_metadata_count`], [`Self::get_with_dbr_type`])
    /// so `caget -# N` bounds the CA payload at the request boundary instead
    /// of transferring the whole array and truncating in rendering (C
    /// `caget.c:200-215` applies `reqElems` to the wire request count).
    ///
    /// A resolved count greater than the channel element count is rejected
    /// as `ECA_BADCOUNT`, matching libca `nciu::read`; the tool front-end
    /// clamps to the native count first (C `caget.c:200`
    /// `reqElems > nElems ? nElems : reqElems`), so this guards only
    /// programmatic misuse.
    pub async fn get_with_timeout_count(
        &self,
        timeout: Duration,
        count: impl Into<ReqCount>,
    ) -> CaResult<(DbFieldType, EpicsValue)> {
        let count = count.into();
        self.within(timeout, |snap| self.issue_plain(snap, count))
            .await
    }

    /// The plain READ_NOTIFY of the native type, sent when this resolves once
    /// the send backlog allows, its answer with no deadline: the sync
    /// group's, whose bound is `ca_sg_block`'s.
    pub(super) async fn read_plain(
        &self,
        count: ReqCount,
    ) -> CaResult<
        impl std::future::Future<Output = CaResult<(DbFieldType, EpicsValue)>> + Send + 'static,
    > {
        self.admitted(|snap| self.issue_plain(snap, count)).await
    }

    /// [`Self::read_plain`] sent at once.
    fn issue_plain(
        &self,
        snap: &Admitted<'_>,
        count: ReqCount,
    ) -> CaResult<
        impl std::future::Future<Output = CaResult<(DbFieldType, EpicsValue)>> + Send + 'static + use<>,
    > {
        let read =
            self.issue_read_notify(snap, snap.native_type as u16, count, ReadReplyMode::Plain)?;
        Ok(async move { Self::decode_plain_read_reply(read.reply().await?) })
    }

    /// Get a PV value with metadata. Use `DbrClass::Time` for timestamp + alarm,
    /// or `DbrClass::Ctrl` for full control metadata (units, limits, precision).
    pub async fn get_with_metadata(
        &self,
        class: DbrClass,
        timeout: Duration,
    ) -> CaResult<Snapshot> {
        self.get_with_metadata_count(class, 0, timeout).await
    }

    /// Get a PV value with metadata, requesting at most `count` elements,
    /// under `ca_pend_io(timeout)`. Pass 0 for the full element count.
    ///
    /// The wire request type is the `*_<native>` member of `class` —
    /// e.g. `DbrClass::Time` on a DOUBLE PV requests `DBR_TIME_DOUBLE`.
    /// This is the right behaviour for monitors and `caget -a`, where C
    /// re-derives the value type from the channel's native type
    /// (`caget.c:175`, `format != specifiedDbr`). For `caget -d`'s
    /// *exact* type request, use [`Self::get_with_dbr_type`] instead.
    pub async fn get_with_metadata_count(
        &self,
        class: DbrClass,
        count: impl Into<ReqCount>,
        timeout: Duration,
    ) -> CaResult<Snapshot> {
        let count = count.into();
        self.within(timeout, |snap| {
            {
                let native = DbFieldType::from_u16(snap.native_type as u16)?;
                // `from_u16` only yields the six CA wire types (0..6), so `native`
                // is never `Int64` on this path; every arm below is therefore
                // correct as written. The `Sts/Time/Ctrl/Gr` helpers route
                // through `ca_wire_type()` (which would remap an `Int64` to the
                // `*_DOUBLE` family); the `Plain` arm's `to_dbr_type()` is an
                // identity map and relies solely on `native` being wire-bounded.
                // The helpers are used for consistency, not for Int64 safety.
                let request_type = match class {
                    DbrClass::Time => native.time_dbr_type(),
                    DbrClass::Ctrl => native.ctrl_dbr_type(),
                    DbrClass::Sts => native.sts_dbr_type(),
                    DbrClass::Gr => native.gr_dbr_type(),
                    DbrClass::Plain => native.to_dbr_type() as u16,
                };

                self.read_raw(snap, request_type, count)
            }
        })
        .await
    }

    /// Get a PV value requesting an **exact** DBR type code (`0..=38`),
    /// sent verbatim over the wire without re-deriving the value type
    /// from the channel's native type, under `ca_pend_io(timeout)`.
    ///
    /// This mirrors C `caget -d`'s `pvs[n].dbrType = dbrType`
    /// (`caget.c:172`): `-d DBR_TIME_FLOAT` on a DOUBLE PV requests
    /// `DBR_TIME_FLOAT` (16) — the server converts and returns a float —
    /// rather than the native `DBR_TIME_DOUBLE` (20) that the class-based
    /// [`Self::get_with_metadata_count`] would derive. It also reaches
    /// the type codes that have no value-class analogue, e.g.
    /// `DBR_STSACK_STRING` (37) and `DBR_CLASS_NAME` (38).
    ///
    /// A code past `LAST_BUFFER_TYPE` is refused here with
    /// `CaError::UnsupportedType` (`ECA_BADTYPE`) and never reaches the
    /// wire, as libca's `nciu::read` (`nciu.cpp:292`) does — the server
    /// treats such a type as a protocol violation and drops the circuit,
    /// so the request must not leave the client.
    pub async fn get_with_dbr_type(
        &self,
        dbr_type: u16,
        count: impl Into<ReqCount>,
        timeout: Duration,
    ) -> CaResult<Snapshot> {
        let count = count.into();
        self.within(timeout, |snap| self.read_raw(snap, dbr_type, count))
            .await
    }

    /// `ca_array_get_callback` of exactly `dbr_type`, as
    /// [`Self::get_with_dbr_type`] sends it: the request is sent when this
    /// returns, and the returned future resolves with the server's answer —
    /// with no deadline, as libca has none; a disconnect resolves it with
    /// `CaError::Disconnected`. Past the circuit's send-backlog limit it
    /// first blocks the calling thread until the circuit drains, failing
    /// with `Disconnected` if the circuit turns unresponsive, as libca's
    /// does; a client callback, and a thread whose executor cannot hand its
    /// tasks over, sends at once. [`Self::get_with_completion`] is its form
    /// for a caller that can await.
    pub fn get_callback(
        &self,
        dbr_type: u16,
        count: impl Into<ReqCount>,
    ) -> CaResult<impl std::future::Future<Output = CaResult<Snapshot>> + Send + 'static> {
        let count = count.into();
        self.admitted_blocking(|snap| self.read_raw(snap, dbr_type, count))
    }

    /// [`Self::get_callback`] for a caller that can await: it waits for the
    /// circuit's send backlog, as libca's `ca_array_get_callback` does
    /// (`ca_client_context.cpp:798-820`), then sends, and the returned
    /// future resolves with the server's answer, with no deadline.
    pub async fn get_with_completion(
        &self,
        dbr_type: u16,
        count: impl Into<ReqCount>,
    ) -> CaResult<impl std::future::Future<Output = CaResult<Snapshot>> + Send + 'static> {
        let count = count.into();
        self.admitted(|snap| self.read_raw(snap, dbr_type, count))
            .await
    }

    /// [`Self::get_callback`] answered on the client's callback thread, in
    /// order among this channel's connection events and the updates its
    /// callback subscriptions ([`Self::subscribe_callback`]) take there:
    /// `done` runs after the callback of every update of this channel read
    /// before the answer and before any read after it. Another channel's
    /// updates, on the same circuit included, are not ordered against it.
    /// Called exactly once, with the refusal when nothing was sent and
    /// `Disconnected` when the get ends unanswered. The get is sent when this
    /// resolves, once the send backlog allows, as
    /// [`Self::get_with_completion`] waits for it.
    pub async fn get_ordered(
        &self,
        dbr_type: u16,
        count: impl Into<ReqCount>,
        done: impl FnOnce(CaResult<Snapshot>) + Send + 'static,
    ) {
        let done = types::OrderedRead::new(&self.conn_tx, move |reply: CaResult<ReadReply>| {
            done(reply.and_then(Self::decode_raw_read_reply))
        });
        let mut waiter = Some(self.ordered(done));
        let sent = self.read_ordered(dbr_type, count.into(), &mut waiter, drop);
        if let (Err(e), Some(waiter)) = (sent.await, waiter) {
            waiter.send(types::Answer::local(Err(e)));
        }
    }

    /// [`Self::get_ordered`] with `done` called by the circuit's read loop,
    /// as [`Self::subscribe_direct`]'s sink is, in the place of the answer
    /// among everything the circuit delivers. `Err` is a get never sent, of
    /// which `done` hears nothing, as of one dropped before it is.
    pub(crate) async fn get_direct(
        &self,
        dbr_type: u16,
        count: u32,
        done: impl FnOnce(CaResult<Snapshot>) + Send + 'static,
    ) -> CaResult<()> {
        let done = types::OrderedRead::direct(move |reply: CaResult<ReadReply>| {
            done(reply.and_then(Self::decode_raw_read_reply))
        });
        let mut waiter = Some(self.ordered(done));
        let sent = self.read_ordered(dbr_type, count.into(), &mut waiter, ReadWaiter::refuse);
        if let (Err(e), Some(waiter)) = (sent.await, waiter) {
            waiter.refuse();
            return Err(e);
        }
        Ok(())
    }

    /// [`Self::get_with_completion`] whose answer has its [`Arrival`] among
    /// this channel's monitor deliveries, as
    /// [`MonitorHandle::recv_arrival`] gives theirs: the lower one was read
    /// off the circuit first. `done` is called exactly once, by the circuit's
    /// read loop, so it must neither block nor wait; with `Disconnected` when
    /// the get ends unanswered. Only of a get that is never sent does it hear
    /// elsewhere: of a refusal in the task that polls this, and of this being
    /// dropped on the thread that drops it, so never drop it under a lock
    /// `done` takes. The request has its place in the circuit's send order
    /// from the first poll, and is sent when this resolves.
    pub async fn get_arrival(
        &self,
        dbr_type: u16,
        count: impl Into<ReqCount>,
        done: impl FnOnce(Arrival, CaResult<RawGet>) + Send + 'static,
    ) {
        let lane = self.conn_tx.lane().clone();
        let done = types::OrderedRead::direct(move |reply: CaResult<ReadReply>| {
            done(Arrival(lane.next_arrival()), reply.map(RawGet))
        });
        let mut waiter = Some(self.ordered(done));
        let sent = self.read_ordered(dbr_type, count.into(), &mut waiter, drop);
        if let (Err(e), Some(waiter)) = (sent.await, waiter) {
            waiter.send(types::Answer::local(Err(e)));
        }
    }

    fn ordered(&self, done: types::OrderedRead) -> ReadWaiter {
        ReadWaiter::Ordered {
            cid: self.cid,
            done,
        }
    }

    /// A get that was not sent has its `waiter` back, out of the admission,
    /// as `done` may send on the same circuit; one its circuit's end has
    /// answered has not. One dropped before it is sent goes to `dropped`.
    async fn read_ordered(
        &self,
        dbr_type: u16,
        count: ReqCount,
        waiter: &mut Option<ReadWaiter>,
        dropped: fn(ReadWaiter),
    ) -> CaResult<()> {
        let mut line = None;
        let mut read = self.taken(&mut line, |snap| {
            let admit = admit_read(snap, dbr_type, count.resolve(snap.element_count))?;
            let io = &snap.writer.io;
            let read = waiter.take().ok_or(CaError::Disconnected)?;
            let ioid = (io.register_read(&self.in_flight, read)).map_err(|refused| {
                *waiter = Some(refused.0);
                CaError::Disconnected
            })?;
            Self::build_read_notify_frame(snap, &admit, ioid)
                .and_then(|frame| snap.send(frame))
                .inspect_err(|_| *waiter = io.take_read(ioid))?;
            Ok(Unsent::new(io, ioid, CircuitIo::take_read, dropped))
        })?;
        read.settling.line = line;
        read.sent(waiter).await
    }

    /// The raw READ_NOTIFY of `request_type`, sent before this returns.
    fn read_raw(
        &self,
        snap: &Admitted<'_>,
        request_type: u16,
        count: ReqCount,
    ) -> CaResult<impl std::future::Future<Output = CaResult<Snapshot>> + Send + 'static + use<>>
    {
        let read = self.issue_read_notify(snap, request_type, count, ReadReplyMode::Raw)?;
        Ok(async move { Self::decode_raw_read_reply(read.reply().await?) })
    }

    /// Validate the requested element count, register a read waiter and
    /// send `request_type` verbatim as a `CA_PROTO_READ_NOTIFY`.
    fn issue_read_notify(
        &self,
        snap: &Admitted<'_>,
        request_type: u16,
        count: ReqCount,
        mode: ReadReplyMode,
    ) -> CaResult<PendingRead> {
        // Resolve the request mode (`Fixed(0)` → native count; `Autosize`
        // passes its count through, including the `0` autosize request).
        let admit = admit_read(snap, request_type, count.resolve(snap.element_count))?;
        let cid = self.cid;
        let waiter = |reply_tx| ReadWaiter::OneShot {
            cid,
            mode,
            reply_tx,
        };
        let (read, frame) = self.register_read_notify(snap, &admit, waiter)?;
        snap.send(frame)?;
        Ok(read)
    }

    /// Register `admit`'s read waiter, and frame it.
    fn register_read_notify(
        &self,
        snap: &Admitted<'_>,
        admit: &ReadAdmit,
        waiter: impl FnOnce(ReadReplyTx) -> ReadWaiter,
    ) -> CaResult<(PendingRead, Vec<u8>)> {
        // The get registers in the table of the circuit that carries it, so
        // that circuit's death is what fails it — and one already gone
        // refuses it here rather than leaving it to its caller's timeout.
        let writer = &snap.writer;
        let (reply_tx, reply_rx) = oneshot::channel();
        let ioid = writer
            .io
            .register_read(&self.in_flight, waiter(reply_tx))
            .map_err(|_| CaError::Disconnected)?;
        let read = PendingRead {
            io: writer.io.clone(),
            ioid,
            reply_rx,
        };
        let frame = Self::build_read_notify_frame(snap, admit, ioid)?;
        Ok((read, frame))
    }

    /// `ca_array_put_callback` of the native type, its completion awaited
    /// under the caller's `timeout` as C `caput -c` awaits it under
    /// `caTimeout` (`caput.c:546`, `:565`). [`Self::put_callback`] and
    /// [`Self::put_with_completion`] hand over the completion with no
    /// deadline.
    ///
    /// `value` is converted to the channel's type. A number that this carries
    /// and the record's field does not hold is cast by the server, as from any
    /// libca client: 70000 to a USHORT, whose channel is a LONG, stores 4464.
    /// An integer goes to a DOUBLE channel, which an INT64 field's is too, as
    /// the nearest double: past 2^53 only a string keeps every digit, and
    /// `i64::MAX`, rounded up to 2^63, an INT64 field stores as `i64::MIN`.
    /// One that neither takes is an error. A string stores the number
    /// it spells: "1.5e3" is 1500 and "0x10" is 16 on an integer field too,
    /// where [`Self::put_string`] leaves the reading to the server. One that is
    /// no number of the channel's type is an error at once; an empty one is 0
    /// on a scalar and fails the put on an array. One string on a CHAR array is
    /// instead a long string's text.
    ///
    /// On an ENUM a string is a state's label first, then its number, and a
    /// record that has no such state refuses it: one with no states at all, as
    /// an mbbo with its values alone or a waveform, takes 5 and not "5". For a
    /// number that is no plain decimal, as "010", "1.0" or "5 mm", the
    /// channel's states are read first, as `caput` does, since it may as well
    /// be a label, and where there are none it is stored. The put and the
    /// channel's later requests wait for them, at most `EPICS_CA_CONN_TMO`;
    /// when they cannot be read, the put fails. A text with more in it than the
    /// number, as "10 second", is then left to the server.
    pub async fn put_with_timeout(&self, value: &EpicsValue, timeout: Duration) -> CaResult<()> {
        let put = async {
            let mut line = None;
            let put = self.taken(&mut line, |snap| self.issue_write_notify(snap, value))?;
            let completion = put.awaited();
            LinePlace::queued(line).await?;
            completion.await
        };
        epics_base_rs::runtime::task::timeout(timeout, put)
            .await
            .unwrap_or(Err(CaError::Timeout))
    }

    /// `ca_array_put_callback`: the request is sent when this returns, and
    /// the returned future resolves with the server's completion — with no
    /// deadline, as libca has none; a disconnect resolves it with
    /// `CaError::Disconnected`. It waits out the send backlog as
    /// [`Self::get_callback`] does; [`Self::put_with_completion`] awaits it.
    /// It does not wait for an ENUM's states where [`Self::put_with_timeout`]
    /// reads them: the request is then sent, or fails, once they are there.
    pub fn put_callback(
        &self,
        value: &EpicsValue,
    ) -> CaResult<impl std::future::Future<Output = CaResult<()>> + Send + 'static> {
        let put = self.admitted_blocking(|snap| self.issue_write_notify(snap, value))?;
        Ok(put.accepted())
    }

    /// [`Self::put_callback`] for a caller that can await: it waits for the
    /// circuit's send backlog, as libca's `ca_put_callback` does
    /// (`ca_client_context.cpp:798-820`), then sends, and the returned
    /// future resolves with the server's completion, with no deadline.
    pub async fn put_with_completion(
        &self,
        value: &EpicsValue,
    ) -> CaResult<impl std::future::Future<Output = CaResult<()>> + Send + 'static> {
        let mut line = None;
        let put = self.taken(&mut line, |snap| self.issue_write_notify(snap, value))?;
        let completion = put.accepted();
        LinePlace::queued(line).await?;
        Ok(completion)
    }

    /// [`Self::put_callback`] under an explicit DBR wire type, as
    /// [`Self::put_as_dbr_with_timeout`] sends it.
    pub fn put_as_dbr_callback(
        &self,
        dbr_type: u16,
        value: &EpicsValue,
    ) -> CaResult<impl std::future::Future<Output = CaResult<()>> + Send + 'static> {
        self.admitted_blocking(|snap| Ok(self.send_write_notify(snap, dbr_type, value)?.reply()))
    }

    /// [`Self::put_as_dbr_callback`] for a caller that can await, as
    /// [`Self::put_with_completion`] is [`Self::put_callback`]'s.
    pub async fn put_as_dbr_with_completion(
        &self,
        dbr_type: u16,
        value: &EpicsValue,
    ) -> CaResult<impl std::future::Future<Output = CaResult<()>> + Send + 'static> {
        self.admitted(|snap| Ok(self.send_write_notify(snap, dbr_type, value)?.reply()))
            .await
    }

    /// `ca_array_put_callback` of `value` under `dbr_type`, `None` for the
    /// channel's own, with `done` called as [`Self::get_direct`]'s is: in the
    /// place of the completion among everything the circuit delivers. `Ok` is
    /// a put its circuit took, of which `done` hears the end; `Err` is one
    /// never sent, of which it hears nothing, as of one dropped before it is.
    /// `sent` is as [`Self::put_in_order_unstable`]'s.
    pub(crate) async fn put_direct(
        &self,
        dbr_type: Option<u16>,
        value: &EpicsValue,
        sent: Option<&AtomicBool>,
        done: impl FnOnce(CaResult<()>) + Send + 'static,
    ) -> CaResult<()> {
        let mut waiter = Some(WriteWaiter::ordered(types::OrderedReply::direct(done)));
        let mut line = None;
        let taken = self.taken(&mut line, |snap| {
            let (ioid, held) = match dbr_type {
                Some(dbr_type) => {
                    let ioid = self.queue_write_notify(snap, dbr_type, value, &mut waiter)?;
                    (ioid, None)
                }
                None => self.queue_native_put(snap, value, &mut waiter)?,
            };
            let io = &snap.writer.io;
            let put = Unsent::new(io, ioid, CircuitIo::claim_write, WriteWaiter::refuse);
            Ok((put, held))
        });
        let sent = match taken {
            Ok((mut put, held)) => {
                // What goes now for a held one is the read of its states.
                let sent = sent.filter(|_| held.is_none());
                if let Some(held) = held {
                    held.start(HeldPutReport::Completion);
                }
                put.settling = types::Settling { line, sent };
                put.sent(&mut waiter).await
            }
            Err(e) => Err(e),
        };
        if let (Err(e), Some(waiter)) = (sent, waiter) {
            waiter.refuse();
            return Err(e);
        }
        Ok(())
    }

    /// [`Self::queue_write_notify`], its completion awaited.
    fn send_write_notify(
        &self,
        snap: &Admitted<'_>,
        dbr_type: u16,
        value: &EpicsValue,
    ) -> CaResult<PendingWrite> {
        let (reply_tx, reply_rx) = oneshot::channel();
        let mut waiter = Some(reply_tx.into());
        let ioid = self.queue_write_notify(snap, dbr_type, value, &mut waiter)?;
        Ok(PendingWrite {
            io: snap.writer.io.clone(),
            ioid,
            reply_rx,
        })
    }

    /// Register `waiter` in the table of the circuit that carries the put, as
    /// a get's is ([`Self::register_read_notify`]), and send `value` as a
    /// `dbr_type` `CA_PROTO_WRITE_NOTIFY`. `dbr_type` is the over-the-wire
    /// DBR type — usually the channel native type, but the typed string-put
    /// path passes `DBR_STRING` (0) regardless of native type so the server
    /// resolves the value (e.g. ENUM menu strings). A put that fails here has
    /// its `waiter` back, unless its circuit's end has answered it.
    fn queue_write_notify(
        &self,
        snap: &Admitted<'_>,
        dbr_type: u16,
        value: &EpicsValue,
        waiter: &mut Option<WriteWaiter>,
    ) -> CaResult<u32> {
        let admit = admit_write(snap, value)?;
        // C `comQueSend::insertRequestWithPayLoad` refuses a DBR type past
        // `INVALID_DB_REQ` (`comQueSend.cpp:323`, → ECA_BADTYPE) and an array
        // past the peer's message-body limit (`:352-364`, → ECA_BADCOUNT),
        // both before a byte is queued — so a caller-chosen type from
        // `put_as_dbr_*` is answered locally instead of costing the circuit
        // the server would drop it on.
        crate::protocol::check_write_request(admit.count(), dbr_type, snap.server_minor)?;
        let (count, payload) = admit.into_parts();
        let io = &snap.writer.io;
        let ioid = io.register_write(&self.in_flight, self.cid, waiter)?;
        let frame = Self::build_write_frame(
            CA_PROTO_WRITE_NOTIFY,
            snap.sid,
            dbr_type,
            count,
            Some(ioid),
            payload,
            snap.server_minor,
        );
        frame
            .and_then(|frame| snap.send(frame))
            .inspect_err(|_| *waiter = io.claim_write(ioid))?;
        Ok(ioid)
    }

    /// [`Self::queue_native_put`], its completion awaited.
    fn issue_write_notify(&self, snap: &Admitted<'_>, value: &EpicsValue) -> CaResult<IssuedPut> {
        let (reply_tx, reply_rx) = oneshot::channel();
        let (ioid, held) = self.queue_native_put(snap, value, &mut Some(reply_tx.into()))?;
        Ok(IssuedPut {
            write: PendingWrite {
                io: snap.writer.io.clone(),
                ioid,
                reply_rx,
            },
            held,
        })
    }

    /// Send `value` as a native-typed `CA_PROTO_WRITE_NOTIFY`, as
    /// [`Self::queue_write_notify`] does; one held back is started once the
    /// admission is released. The gate counts the converted value, whose
    /// count conversion can change (a string on a CHAR channel).
    fn queue_native_put(
        &self,
        snap: &Admitted<'_>,
        value: &EpicsValue,
        waiter: &mut Option<WriteWaiter>,
    ) -> CaResult<(u32, Option<Box<HeldPut>>)> {
        let mut as_number = |text: Option<&PvString>| {
            if let (Some(waiter), Some(text)) = (waiter.as_mut(), text) {
                waiter.number = Some(Box::new(types::NumberText {
                    pv_name: self.pv_name.clone(),
                    text: text.clone(),
                }));
            }
        };
        match self.native_put(snap, value)? {
            NativePut::Value(as_type, value) => {
                let text = match &*value {
                    _ if snap.native_type != DbFieldType::Enum => None,
                    EpicsValue::String(text) => Some(text),
                    EpicsValue::StringArray(texts) => texts.first(),
                    _ => None,
                };
                as_number(text.filter(|text| number_in(text.as_bytes()).is_some()));
                let ioid = self.queue_write_notify(snap, as_type as u16, &value, waiter)?;
                Ok((ioid, None))
            }
            NativePut::ByStates(text) => {
                snap.permit_write()?;
                as_number(Some(&text.text));
                let io = &snap.writer.io;
                let ioid = io.register_write(&self.in_flight, self.cid, waiter)?;
                let held = (self.hold_put(snap, text, CA_PROTO_WRITE_NOTIFY, ioid))
                    .inspect_err(|_| *waiter = io.claim_write(ioid))?;
                Ok((ioid, Some(held)))
            }
        }
    }

    /// Give a put of `text` its place among the channel's requests, and read
    /// the states it is resolved by. That read goes out at once: everything it
    /// is to follow is on the circuit or of this channel, and no put to an
    /// ENUM channel changes the channel's states.
    fn hold_put(
        &self,
        snap: &Admitted<'_>,
        text: StateText,
        cmd: u16,
        id: u32,
    ) -> CaResult<Box<HeldPut>> {
        let admit = admit_read(snap, DBR_GR_ENUM, 1).map_err(|e| text.states_unread(self, &e))?;
        let cid = self.cid;
        let waiter = |reply_tx| ReadWaiter::States { cid, reply_tx };
        let (states, frame) = self.register_read_notify(snap, &admit, waiter)?;
        Ok(Box::new(HeldPut {
            place: snap.admission.hold(&snap.writer, self.cid, frame)?,
            states,
            text,
            cmd,
            id,
            sid: snap.sid,
            server_minor: snap.server_minor,
            server_addr: snap.server_addr,
            channel: self.clone(),
        }))
    }

    /// The DBR type and value a native-typed put sends for `value`, the one
    /// conversion every such put goes through: the server decodes strictly
    /// against the type, so the value must be in it.
    ///
    /// The CA type does not name the field's: a DOUBLE channel may be an INT64
    /// and a LONG one a USHORT. A number that the CA type carries goes in it, as
    /// from any libca client, and what a narrower field makes of it is the
    /// server's; a CHAR channel's is its byte, down to the -255 that a UCHAR
    /// takes for 1. An integer of which a double loses digits goes as the
    /// nearest one, and as text only where it is given as text. Any other is
    /// refused here.
    ///
    /// A text is the number it spells ([`plain_decimal`]), stored as that or
    /// refused. On a channel of one element it goes as DBR_STRING whenever that
    /// has room for it, but to a FLOAT field, which stores FLT_MAX from a number
    /// and refuses it as text; in an array, only when not every field behind
    /// the CA type stores its numbers, as the field refuses what it cannot hold.
    /// One of more texts than every server takes ([`MAX_SURE_TEXTS`]) goes as
    /// text only when that keeps digits that a number loses.
    ///
    /// An ENUM's text goes as it is, for the server to find the state, but one
    /// that the server would misread by its states ([`StateText`]). Only the
    /// field knows what the empty string is: 0 on a scalar and refused on an
    /// array, of which one element may be either. One string on a CHAR array is
    /// a long string's bytes.
    #[inline(always)]
    fn native_put<'v>(
        &self,
        snap: &ChannelSnapshotPublic,
        value: &'v EpicsValue,
    ) -> CaResult<NativePut<'v>> {
        if value.db_field_type() == snap.native_type {
            return Ok(NativePut::Value(snap.native_type, Cow::Borrowed(value)));
        }
        self.native_put_checked(snap, value)
    }

    /// [`Self::native_put`] of a value of another type than the channel's.
    #[inline(never)]
    fn native_put_checked<'v>(
        &self,
        snap: &ChannelSnapshotPublic,
        value: &'v EpicsValue,
    ) -> CaResult<NativePut<'v>> {
        let native = snap.native_type;
        let array = snap.element_count > 1;
        let refused = |number: &dyn std::fmt::Debug| {
            CaError::InvalidValue(format!(
                "{}: {number:?} is no number a {native:?} channel takes",
                String::from_utf8_lossy(&self.pv_name),
            ))
        };
        let strings = match value {
            EpicsValue::String(_) if native == DbFieldType::Char && array => None,
            EpicsValue::String(s) => Some(std::slice::from_ref(s)),
            EpicsValue::StringArray(a) => Some(&a[..]),
            _ => None,
        };
        let Some(strings) = strings else {
            return NativePut::fitted(value, native).map_err(|n| refused(&n.to_string()));
        };
        // A C server stores the first state that has no string.
        if native == DbFieldType::Enum && !array && strings.is_empty() {
            snap.permit_write()?;
            return Err(CaError::BadCount);
        }
        if native == DbFieldType::Enum
            && !array
            && let [text] = strings
            && let Some(text) = StateText::new(text)
            && !(text.more && snap.permit_read().is_err())
        {
            return Ok(NativePut::ByStates(text));
        }
        if native == DbFieldType::String || (native == DbFieldType::Enum && !array) {
            return Ok(NativePut::Value(DbFieldType::String, Cow::Borrowed(value)));
        }
        let mut numbers = Vec::with_capacity(strings.len());
        let mut worst = Fit::Every;
        // As text, a server refuses it for the underflow.
        let mut subnormal = false;
        let mut rounded = false;
        for s in strings {
            if s.as_bytes().is_empty() && !array {
                numbers.push(String::new());
                continue;
            }
            let number = plain_decimal(s.as_bytes()).and_then(|n| {
                let v = strtod(n.as_bytes()).value;
                // `epicsParseFloat` has none below zero.
                let underflow =
                    native == DbFieldType::Float && v > 0.0 && v < f32::MIN_POSITIVE.into();
                let number = n.parse().map_or(Number::Real(v), Number::Int);
                worst = worst.max(number.fit(native)?);
                subnormal |= v.is_subnormal();
                rounded |= rounds_whole_part(&n, v);
                (!underflow).then_some(n)
            });
            numbers.push(number.ok_or_else(|| refused(&s.as_str_lossy()))?);
        }
        let has_room = |n: &String| {
            n.is_empty() || (n.len() < MAX_STRING_SIZE && native != DbFieldType::Float)
        };
        let texts = numbers.len() as u32;
        let sure = texts <= MAX_SURE_TEXTS
            && crate::protocol::check_write_request(texts, DBR_STRING, snap.server_minor).is_ok();
        let as_text = match worst {
            Fit::Every => !array && numbers.iter().all(has_room),
            Fit::Some => (sure || rounded) && !(subnormal && native == DbFieldType::Double),
        };
        if as_text {
            let texts = numbers.into_iter().map(|n| fit_dbr_string(n).into());
            let texts = Cow::Owned(EpicsValue::StringArray(texts.collect()));
            return Ok(NativePut::Value(DbFieldType::String, texts));
        }
        let values: Vec<f64> = numbers.iter().map(|n| strtod(n.as_bytes()).value).collect();
        let values = native_numbers(&EpicsValue::DoubleArray(values.into()), native);
        Ok(NativePut::Value(native, Cow::Owned(values)))
    }

    /// Put with no completion (CA_PROTO_WRITE): waits out the circuit's
    /// send backlog, as libca's `ca_put` does, and an ENUM's states where
    /// [`Self::put_with_timeout`] reads them, and never for the server's
    /// acknowledgement. Used by ophyd's EpicsMotor.set(), which monitors
    /// DMOV for completion instead.
    ///
    /// A string that [`Self::put_with_timeout`] refuses at once is an error
    /// here. One that only the server refuses, as an ENUM channel's that names
    /// no state, is reported only as a server exception
    /// ([`CaClient::set_exception_handler`]).
    pub async fn put_nowait(&self, value: &EpicsValue) -> CaResult<()> {
        let mut line = None;
        let held = self.taken(&mut line, |snap| self.write_native(snap, value))?;
        let sent = held.map(HeldPut::sent);
        LinePlace::queued(line).await?;
        match sent {
            Some(sent) => sent.await,
            None => Ok(()),
        }
    }

    /// [`Self::put_nowait`] under `dbr_type`, `None` for the channel's own, for
    /// a caller that may drop it and must know whether the put goes all the
    /// same. `sent`, given as false, is final once this has returned or has
    /// been dropped: true if the put is queued on its circuit, to be sent, and
    /// false if it never is. It tells nothing of a drop while the put waits for
    /// an ENUM's states, as only text under `None` does.
    #[doc(hidden)]
    pub async fn put_nowait_unstable(
        &self,
        dbr_type: Option<u16>,
        value: &EpicsValue,
        sent: &AtomicBool,
    ) -> CaResult<()> {
        let mut line = None;
        let held = self.taken(&mut line, |snap| match dbr_type {
            Some(dbr_type) => self
                .send_write_nowait_fast(snap, dbr_type, admit_write(snap, value)?)
                .map(|()| None),
            None => self.write_native(snap, value),
        })?;
        let mut settling = types::Settling {
            line,
            sent: held.is_none().then_some(sent),
        };
        let held = held.map(HeldPut::sent);
        if let Some(line) = &mut settling.line {
            line.reached().await?;
        }
        if let Some(held) = held {
            held.await?;
            sent.store(true, Ordering::Relaxed);
        }
        Ok(())
    }

    /// `ca_array_put`: the request is sent when this returns, and nothing
    /// reports its completion. It waits out the send backlog as
    /// [`Self::get_callback`] does (`oldChannelNotify.cpp:498`);
    /// [`Self::put_nowait`] awaits it, and reports what this does. One that
    /// waits for an ENUM's states, as in [`Self::put_callback`], and fails
    /// raises [`CaExceptionKind::PutNotSent`].
    pub fn put_no_callback(&self, value: &EpicsValue) -> CaResult<()> {
        let held = self.admitted_blocking(|snap| self.write_native(snap, value))?;
        if let Some(held) = held {
            held.start(HeldPutReport::Exception);
        }
        Ok(())
    }

    /// A native-typed `CA_PROTO_WRITE`, sent at once unless it is held.
    fn write_native(
        &self,
        snap: &Admitted<'_>,
        value: &EpicsValue,
    ) -> CaResult<Option<Box<HeldPut>>> {
        match self.native_put(snap, value)? {
            NativePut::Value(as_type, value) => self
                .send_write_nowait_fast(snap, as_type as u16, admit_write(snap, &value)?)
                .map(|()| None),
            NativePut::ByStates(text) => {
                snap.permit_write()?;
                self.hold_put(snap, text, CA_PROTO_WRITE, self.cid)
                    .map(Some)
            }
        }
    }

    /// Write `value`'s payload under an explicit DBR wire type
    /// (`dbr_type`) rather than the channel's native type, waiting for the
    /// completion callback with `timeout`.
    ///
    /// This is the C `caput` write model: the tool — not the channel —
    /// selects `dbrType` (`DBR_STRING` for CLI string/number conversion,
    /// `DBR_CHAR` for `-S` long strings) and hands the matching buffer to
    /// `ca_array_put_callback(dbrType, count, chid, pbuf)`
    /// (`caput.c:556-563`); the server then converts to the native field
    /// type. `count` and the payload come from `value`, so an
    /// `EpicsValue::String` writes one 40-byte `DBR_STRING` and an
    /// `EpicsValue::CharArray` writes `bytes.len()` `DBR_CHAR`.
    ///
    /// Distinct from [`Self::put_with_timeout`], which converts `value` to
    /// the channel's native type and is the programmatic write API. Use
    /// this only for C-tool-parity paths that must control the wire type.
    ///
    /// A `dbr_type` past `LAST_BUFFER_TYPE` is refused here with
    /// `CaError::UnsupportedType` (`ECA_BADTYPE`) and never reaches the
    /// wire, matching `comQueSend::insertRequestWithPayLoad`
    /// (`comQueSend.cpp:323`).
    pub async fn put_as_dbr_with_timeout(
        &self,
        dbr_type: u16,
        value: &EpicsValue,
        timeout: Duration,
    ) -> CaResult<()> {
        self.within(timeout, |snap| {
            Ok(self.send_write_notify(snap, dbr_type, value)?.reply())
        })
        .await
    }

    /// [`Self::put_as_dbr_with_timeout`] with no completion — sends the
    /// payload under `dbr_type` via `CA_PROTO_WRITE`, waiting out the send
    /// backlog as [`Self::put_nowait`] does and never for the server's
    /// acknowledgement.
    pub async fn put_as_dbr_nowait(&self, dbr_type: u16, value: &EpicsValue) -> CaResult<()> {
        self.admitted(|snap| self.write_as(snap, dbr_type, value))
            .await
    }

    /// [`Self::put_as_dbr_nowait`] for a caller that cannot await, waiting
    /// out the send backlog as [`Self::put_no_callback`] does:
    /// `ca_array_put`'s status is known once the request is queued.
    pub fn put_as_dbr_no_callback(&self, dbr_type: u16, value: &EpicsValue) -> CaResult<()> {
        self.admitted_blocking(|snap| self.write_as(snap, dbr_type, value))
    }

    /// The put of a database link on `io`, the channel's [`Self::circuit`]:
    /// `take` gives its value as the circuit queues it, for the channel's name
    /// and the state the put is issued from, and it goes out under its own
    /// type, the native one or `DBR_STRING` for a string put to an enum
    /// channel. `Some` awaits a put callback's completion.
    pub(crate) async fn put_link<E: Send + 'static>(
        &self,
        io: Arc<types::CircuitIo>,
        take: impl FnOnce(&[u8], &ChannelSnapshotPublic) -> Result<(EpicsValue, LinkPutOp), E>
        + Send
        + 'static,
    ) -> CaResult<Result<Option<PendingWrite>, E>> {
        let mut left = Some(take);
        let mut put = |admission: &types::Admission<'_>| {
            let take = left.take().expect("a put is issued once");
            self.on_circuit(&io, admission, |snap| self.issue_link(snap, take))
        };
        if let Ok(issued) = io.admit_new(&mut put) {
            return issued;
        }
        let take = left.expect("a put not admitted keeps its value");
        let (channel, circuit) = (self.clone(), io.clone());
        io.take_late(move |admission| {
            channel.on_circuit(&circuit, admission, |snap| channel.issue_link(snap, take))
        })
        .await?
    }

    fn issue_link<E>(
        &self,
        snap: &Admitted<'_>,
        take: impl FnOnce(&[u8], &ChannelSnapshotPublic) -> Result<(EpicsValue, LinkPutOp), E>,
    ) -> CaResult<Result<Option<PendingWrite>, E>> {
        let (value, op) = match take(&self.pv_name, snap) {
            Ok(put) => put,
            Err(unsent) => return Ok(Err(unsent)),
        };
        let dbr_type = value.dbr_type() as u16;
        Ok(Ok(match op {
            LinkPutOp::Plain => {
                self.write_as(snap, dbr_type, &value)?;
                None
            }
            LinkPutOp::Async => Some(self.send_write_notify(snap, dbr_type, &value)?),
        }))
    }

    /// A `CA_PROTO_WRITE` under `dbr_type`, sent at once.
    fn write_as(&self, snap: &Admitted<'_>, dbr_type: u16, value: &EpicsValue) -> CaResult<()> {
        self.send_write_nowait_fast(snap, dbr_type, admit_write(snap, value)?)
    }

    /// Write a string value to the channel as `DBR_STRING` (DBR type 0)
    /// regardless of the channel's native type, and wait for the
    /// completion callback under `timeout`.
    ///
    /// This mirrors C `caput`'s ENUM handling (`caput.c:486-510`): a
    /// `DBR_ENUM` channel is written with the value as a `DBR_STRING`
    /// and the **server** resolves the menu string. That is the only
    /// way to write a site-custom ENUM by name — the client has no
    /// access to the IOC's menu definitions. Plain integer ENUM
    /// indices should still go through [`Self::put_with_timeout`] with
    /// [`EpicsValue::Enum`].
    ///
    /// Note: a CA `DBR_STRING` is a fixed 40-byte field, so a `value` of 40
    /// bytes or more is REJECTED (`ECA_BADSTR`), not truncated — libca
    /// `nciu::stringVerify` refuses it before the request is queued (R6-29).
    /// ENUM menu names are well within the 39-byte cap.
    pub async fn put_string(&self, value: &str, timeout: Duration) -> CaResult<()> {
        // DBR_STRING = 0; count 1. The server interprets the bytes
        // against its own field type (e.g. ENUM menu resolution).
        let value = EpicsValue::String(value.into());
        self.within(timeout, |snap| {
            Ok(self.send_write_notify(snap, 0, &value)?.reply())
        })
        .await
    }

    /// [`Self::put_string`] with no completion — sends the value as
    /// `DBR_STRING` via `CA_PROTO_WRITE`, waiting out the send backlog as
    /// [`Self::put_nowait`] does and never for the server's acknowledgement.
    pub async fn put_string_nowait(&self, value: &str) -> CaResult<()> {
        let value = EpicsValue::String(value.into());
        self.admitted(|snap| self.send_write_nowait_fast(snap, 0, admit_write(snap, &value)?))
            .await
    }

    /// Array variant of [`Self::put_string`] — writes `values` as a
    /// `DBR_STRING` array (`count = values.len()`) regardless of the
    /// channel's native type, and waits for the completion callback under
    /// `timeout`.
    ///
    /// This is the ENUM-waveform-by-name path: C `caput -a` on a
    /// `DBR_ENUM` waveform writes each element as a `DBR_STRING` and the
    /// **server** resolves each menu string. Each element is subject to the
    /// same 39-byte cap as [`Self::put_string`]: an over-long element is
    /// rejected with `ECA_BADSTR`, not truncated.
    pub async fn put_string_array(&self, values: &[String], timeout: Duration) -> CaResult<()> {
        let value = EpicsValue::StringArray(values.iter().map(PvString::from).collect());
        // DBR_STRING = 0. The server interprets each 40-byte element
        // against its own field type (e.g. ENUM menu resolution).
        self.within(timeout, |snap| {
            Ok(self.send_write_notify(snap, 0, &value)?.reply())
        })
        .await
    }

    /// [`Self::put_string_array`] with no completion, waiting out the send
    /// backlog as [`Self::put_nowait`] does and never for the server's
    /// acknowledgement.
    pub async fn put_string_array_nowait(&self, values: &[String]) -> CaResult<()> {
        let value = EpicsValue::StringArray(values.iter().map(PvString::from).collect());
        self.admitted(|snap| self.send_write_nowait_fast(snap, 0, admit_write(snap, &value)?))
            .await
    }

    pub async fn subscribe(&self) -> CaResult<MonitorHandle> {
        self.subscribe_with_deadband(0.0).await
    }

    /// Subscribe with client-side deadband filtering.
    /// Events where |new - old| < deadband are suppressed (scalar values only).
    pub async fn subscribe_with_deadband(&self, deadband: f64) -> CaResult<MonitorHandle> {
        self.subscribe_with_mask(deadband, DBE_VALUE | DBE_LOG | DBE_ALARM)
            .await
    }

    /// Subscribe with an explicit `DBE_*` event mask (`camonitor
    /// -m`). The server queues an EVENT only when `mask & post_select`
    /// is non-zero, so e.g. `DBE_ALARM` alone delivers only alarm
    /// transitions. `deadband` applies client-side deadband filtering as
    /// in [`Self::subscribe_with_deadband`].
    ///
    /// No element-count cap is given, so the wire request uses CA autosize
    /// (`count = 0`): the server reports each event at the record's current
    /// element count rather than its native capacity — the standard CA-tool
    /// default (`camonitor.c:168-169`). For an explicit `-#` cap use
    /// [`Self::subscribe_with_mask_readback_count`].
    ///
    /// ENUM fields are monitored in their native type (numeric index).
    /// For the `camonitor` state-label default use
    /// [`Self::subscribe_with_mask_enum_as_string`].
    pub async fn subscribe_with_mask(&self, deadband: f64, mask: u16) -> CaResult<MonitorHandle> {
        self.subscribe_with_mask_enum_as_string(deadband, mask, false)
            .await
    }

    /// Subscribe with an explicit `DBE_*` event mask and CA *autosize*
    /// element count (`count = 0` on the wire), the count-zero subscription
    /// standard CA tools and ca-gateway use (`gatePv.cc:765-774`
    /// `ca_create_subscription(eventType(), 0, chID, GR->eventMask(), ...)`).
    ///
    /// The server reports the record's CURRENT element count in every
    /// event's response header and sends only that many elements
    /// (`rsrv/camessage.c:504-509,563-573`), so a dynamic waveform
    /// (`NORD < NELM`) delivers `NORD` elements per event instead of a
    /// max-capacity array with a padded/stale tail. Identical wire
    /// behaviour to [`Self::subscribe_with_mask`] (which also requests no
    /// cap); this is the intent-revealing entry for callers — like the CA
    /// gateway — whose correctness depends on autosize, so the count-zero
    /// contract is explicit at the call site and a future edit cannot
    /// silently introduce a fixed-capacity cap.
    pub async fn subscribe_with_mask_autosize(
        &self,
        deadband: f64,
        mask: u16,
    ) -> CaResult<MonitorHandle> {
        self.subscribe_with_mask_readback_count(deadband, mask, EnumReadback::Native, false, None)
            .await
    }

    /// Like [`Self::subscribe_with_mask`], but when `enum_as_string` is
    /// set an ENUM field is monitored in its `DBR_TIME_STRING` form so
    /// values arrive as state labels — the `camonitor` default (C
    /// `camonitor.c:156-160`, which requests `DBR_TIME_STRING` for enums
    /// unless `-n`). The substitution is applied by the coordinator at
    /// connect-time type derivation (and re-applied on reconnect), so it
    /// holds even though the subscribe is issued before connect.
    pub async fn subscribe_with_mask_enum_as_string(
        &self,
        deadband: f64,
        mask: u16,
        enum_as_string: bool,
    ) -> CaResult<MonitorHandle> {
        self.subscribe_with_mask_readback(deadband, mask, enum_as_string, false)
            .await
    }

    /// Like [`Self::subscribe_with_mask_enum_as_string`], but also honours
    /// `float_as_string`: when set, a FLOAT/DOUBLE field is monitored in
    /// its `DBR_TIME_STRING` form so the server renders the value to a
    /// string at record precision (`camonitor -s` / `floatAsString`; C
    /// `camonitor.c:162-166`). The ENUM substitution takes precedence over
    /// the float one, matching C's `if (ENUM) … else if (floatAsString …)`.
    pub async fn subscribe_with_mask_readback(
        &self,
        deadband: f64,
        mask: u16,
        enum_as_string: bool,
        float_as_string: bool,
    ) -> CaResult<MonitorHandle> {
        // The library convenience API only distinguishes label-vs-native for
        // ENUM (it has no numeric mode — only `camonitor -n` does, via the
        // [`EnumReadback`]-typed `subscribe_with_mask_readback_count`): set →
        // `Label` (state labels), unset → `Native` (numeric index, the
        // existing library/gateway default).
        let enum_readback = if enum_as_string {
            EnumReadback::Label
        } else {
            EnumReadback::Native
        };
        self.subscribe_with_mask_readback_count(
            deadband,
            mask,
            enum_readback,
            float_as_string,
            None,
        )
        .await
    }

    /// Like [`Self::subscribe_with_mask_readback`], but bounds the monitor
    /// to at most `req_count` array elements (`camonitor -#`); `None`
    /// requests the full native count. The cap is clamped to the channel's
    /// native element count at the first connect — `reqElems > nElems`
    /// requests `nElems`, mirroring C `camonitor.c:169` — so a large-waveform
    /// monitor transfers and decodes only the requested slice on every event
    /// instead of the whole array (C `camonitor.c:168-180` applies `reqElems`
    /// to the `ca_create_subscription` count). As in C it is clamped again
    /// only for a PV that returns with another native type: one that returns
    /// with more elements goes on sending as many as before.
    pub async fn subscribe_with_mask_readback_count(
        &self,
        deadband: f64,
        mask: u16,
        enum_readback: EnumReadback,
        float_as_string: bool,
        req_count: Option<u32>,
    ) -> CaResult<MonitorHandle> {
        self.subscribe_handle(
            deadband,
            mask,
            subscription::SubscribeType::derived(enum_readback, float_as_string, req_count),
        )
        .await
    }

    async fn subscribe_handle(
        &self,
        deadband: f64,
        mask: u16,
        kind: subscription::SubscribeType,
    ) -> CaResult<MonitorHandle> {
        let (tx, queue) = subscription::MonitorQueue::on(&self.conn_tx, monitor_queue_size());
        let consumer = subscription::Consumer::Handle(tx);
        let subid = self
            .subscribe_consumer(deadband, mask, kind, consumer, subscription::Asker::Caller)
            .await?;
        Ok(MonitorHandle {
            subid,
            queue,
            coord_tx: self.coord_tx.clone(),
            channel: self.clone(),
        })
    }

    /// Subscribe with `callback` called for each update, error and
    /// disconnect (`Err(CaError::Disconnected)`) of the native type at CA
    /// autosize, as `ca_create_subscription` calls its handler.
    ///
    /// The callback runs on the client's own callback thread, where its
    /// ordered gets, connection events and exception handler also run, so
    /// the callbacks of this channel's subscriptions run in wire order with
    /// its connection events and ordered gets, and a get or put reply read
    /// after an update settles after its callback has returned — libca's
    /// order (`tcpiiu.cpp:1263`). While it runs it holds up the
    /// client's other callbacks and those replies, never another client, so
    /// it must return promptly: hand the update off, never block on this
    /// client.
    pub async fn subscribe_callback<F>(&self, mask: u16, callback: F) -> CaResult<CallbackMonitor>
    where
        F: FnMut(CaResult<Snapshot>) + Send + 'static,
    {
        let kind = subscription::SubscribeType::derived(EnumReadback::Native, false, None);
        self.subscribe_callback_as(mask, kind, Box::new(callback))
            .await
    }

    /// [`Self::subscribe_callback`] in `dbr_type` for `count` elements, as
    /// [`Self::subscribe_with_mask_dbr_type`] requests them.
    pub async fn subscribe_callback_dbr_type<F>(
        &self,
        mask: u16,
        dbr_type: DbrType,
        count: u32,
        callback: F,
    ) -> CaResult<CallbackMonitor>
    where
        F: FnMut(CaResult<Snapshot>) + Send + 'static,
    {
        let kind = subscription::SubscribeType::Fixed { dbr_type, count };
        self.subscribe_callback_as(mask, kind, Box::new(callback))
            .await
    }

    async fn subscribe_callback_as(
        &self,
        mask: u16,
        kind: subscription::SubscribeType,
        callback: Box<dyn FnMut(CaResult<Snapshot>) + Send>,
    ) -> CaResult<CallbackMonitor> {
        let (channel, capacity) = (&self.conn_tx, monitor_queue_size());
        self.subscribe_calling(mask, kind, subscription::Asker::Caller, |gone| {
            subscription::Consumer::callback(callback, gone, channel, capacity)
        })
        .await
    }

    /// Subscribe a record link's `sink`, called by the circuit's read loop
    /// with each update in the place the circuit carries it, among every other
    /// subscription's on the circuit: before anything read after it is
    /// delivered. Holds the circuit while it runs, so it must neither block nor
    /// panic. One that `processes_record` waits for the links opened or lost
    /// with this one ([`link_sets`]). What a circuit cannot carry is no error:
    /// the next connect asks again.
    pub(crate) async fn subscribe_direct(
        &self,
        mask: u16,
        kind: SubscribeType,
        processes_record: bool,
        sink: subscription::DirectSink,
    ) -> CaResult<CallbackMonitor> {
        self.subscribe_calling(
            mask,
            kind,
            subscription::Asker::Link { processes_record },
            |gone| subscription::Consumer::Direct(sink, gone),
        )
        .await
    }

    /// [`Self::subscribe_direct`] in `dbr_type` for `count` elements, as
    /// [`Self::subscribe_with_mask_dbr_type`] requests them.
    pub(crate) async fn subscribe_direct_dbr_type(
        &self,
        mask: u16,
        dbr_type: DbrType,
        count: u32,
        sink: subscription::DirectSink,
    ) -> CaResult<CallbackMonitor> {
        let kind = subscription::SubscribeType::Fixed { dbr_type, count };
        self.subscribe_calling(mask, kind, subscription::Asker::Caller, |gone| {
            subscription::Consumer::Direct(sink, gone)
        })
        .await
    }

    async fn subscribe_calling(
        &self,
        mask: u16,
        kind: subscription::SubscribeType,
        asker: subscription::Asker,
        consumer: impl FnOnce(std::sync::Arc<std::sync::atomic::AtomicBool>) -> subscription::Consumer,
    ) -> CaResult<CallbackMonitor> {
        let mut monitor = CallbackMonitor {
            subid: 0,
            gone: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
            coord_tx: self.coord_tx.clone(),
            _channel: self.clone(),
        };
        let consumer = consumer(monitor.gone.clone());
        monitor.subid = self
            .subscribe_consumer(0.0, mask, kind, consumer, asker)
            .await?;
        Ok(monitor)
    }

    /// Subscribe in `dbr_type` for `count` elements, as
    /// `ca_create_subscription(type, count, ...)` does: the server converts
    /// each event to that type, and the pair is kept across reconnects and
    /// native-type changes. `count` 0 is CA autosize; a count past the
    /// native one is clamped per request (`netIO.h:241-251`).
    ///
    /// ```no_run
    /// # async fn f(ch: epics_ca_rs::client::CaChannel) -> epics_ca_rs::CaResult<()> {
    /// use epics_base_rs::types::DBR_TIME_DOUBLE;
    /// use epics_ca_rs::client::DbrType;
    /// use epics_ca_rs::protocol::DBE_VALUE;
    /// let monitor = ch
    ///     .subscribe_with_mask_dbr_type(DBE_VALUE, DbrType::new(DBR_TIME_DOUBLE)?, 0)
    ///     .await?;
    /// # Ok(()) }
    /// ```
    ///
    /// The type and the mask cannot be swapped:
    ///
    /// ```compile_fail,E0308
    /// # async fn f(ch: epics_ca_rs::client::CaChannel) {
    /// use epics_base_rs::types::DBR_TIME_DOUBLE;
    /// use epics_ca_rs::protocol::DBE_VALUE;
    /// let _ = ch.subscribe_with_mask_dbr_type(DBR_TIME_DOUBLE, DBE_VALUE, 0).await;
    /// # }
    /// ```
    pub async fn subscribe_with_mask_dbr_type(
        &self,
        mask: u16,
        dbr_type: DbrType,
        count: u32,
    ) -> CaResult<MonitorHandle> {
        self.subscribe_handle(
            0.0,
            mask,
            subscription::SubscribeType::Fixed { dbr_type, count },
        )
        .await
    }

    async fn subscribe_consumer(
        &self,
        deadband: f64,
        mask: u16,
        kind: subscription::SubscribeType,
        consumer: subscription::Consumer,
        asker: subscription::Asker,
    ) -> CaResult<u32> {
        if self.refused {
            return Err(self.not_connected());
        }
        // C `ca_create_subscription` subscribes whatever the wait answers
        // (`oldChannelNotify.cpp:568-578`).
        let _ = self.send_backlog_drained().await;
        // Nothing below waits for the coordinator: a caller may hold a lock
        // that a callback on the coordinator's thread takes.
        let subid = self.subids.take()?;
        let id = subid.get();
        let sink = subscription::OwnedSink::new(consumer, deadband);
        let begun = self.subids.begun().add(self.cid, &subid, &sink);
        let asked = || self.ask_events(&subid, mask, kind, &sink, &begun);
        let processes_record = match asker {
            subscription::Asker::Caller => {
                asked()?;
                false
            }
            subscription::Asker::Link { processes_record } => {
                // The rest is the coordinator's to ask: what processes a record
                // when its link set lets it, and what this circuit cannot
                // carry at each later connect.
                if !processes_record {
                    let _ = asked();
                }
                processes_record
            }
        };
        self.coord_tx
            .send(CoordRequest::Subscribe(subscription::NewSubscription {
                subid,
                cid: self.cid,
                kind,
                mask,
                sink,
                processes_record,
                begun: Some(begun),
            }))
            .map_err(|_| CaError::Shutdown)?;
        Ok(id)
    }

    /// Queue the EVENT_ADD of a channel installed in its server on its
    /// circuit, behind what was asked there before, as `nciu::subscribe` does
    /// (`nciu.h:370-377`): an unresponsive circuit's too, whose server answers
    /// when it recovers. Without a word in `begun` the coordinator is to send
    /// it, at the connect.
    fn ask_events(
        &self,
        subid: &types::Subid,
        mask: u16,
        mut kind: subscription::SubscribeType,
        sink: &subscription::OwnedSink,
        begun: &subscription::Beginning,
    ) -> CaResult<()> {
        let Some(snap) = self.snapshots.get(&self.cid) else {
            return Ok(());
        };
        let peer_minor = snap.writer.io.server_minor();
        // C `tcpiiu::subscriptionRequest` (`tcpiiu.cpp:1572-1585`): past what
        // the circuit can carry, `ca_create_subscription` returns ECA_TOLARGE.
        let Some(request) = kind.connect(sink, snap.native_type, snap.element_count, false) else {
            return Ok(());
        };
        let (data_type, count) = request.wire(snap.element_count, peer_minor)?;
        let frame =
            transport::event_add_frame(snap.sid, data_type, count, subid.get(), mask, peer_minor)
                .ok_or(CaError::BadCount)?;
        let Some(installed) = sink.install_on(&snap.writer.io, subid) else {
            return Ok(());
        };
        if begun.asks(subscription::Asked { kind, installed }) {
            // Lost with its circuit, whose close has the coordinator ask again.
            let _ = snap.writer.send_frame(frame);
        }
        Ok(())
    }

    /// Subscribe to per-channel lifecycle events:
    /// `Connected` / `Disconnected` / `Unresponsive` and
    /// `AccessRightsChanged { access }`. Mirrors libca's
    /// `ca_create_channel(... connection_callback ...)` plus
    /// `ca_replace_access_rights_event` at a single broadcast
    /// surface — a `tokio::sync::broadcast::Receiver` so multiple
    /// subscribers per channel are cheap.
    ///
    /// The receiver is bounded (16); slow consumers see
    /// `RecvError::Lagged` and should re-subscribe after polling
    /// the current state via [`Self::info`] — its `access_rights` field
    /// carries the current rights, and its `Err(CaError::Disconnected)` IS
    /// the disconnected state.
    pub fn connection_events(&self) -> broadcast::Receiver<ConnectionEvent> {
        self.conn_tx.subscribe()
    }

    /// Takes the snapshot back, as a lost circuit does ahead of what it
    /// tells the channel's receivers.
    #[cfg(test)]
    pub(crate) fn unpublish(&self) {
        self.snapshots.remove(&self.cid);
    }

    /// Publishes a DOUBLE scalar's snapshot, as its connect does ahead of
    /// what it tells the channel's receivers.
    #[cfg(test)]
    pub(crate) fn publish_double(&self, access_rights: AccessRights) {
        self.publish_on(&TestCircuit::new(0), 1, ChannelState::Connected);
        let mut published = self.snapshots.get_mut(&self.cid).expect("published");
        published.access_rights = access_rights;
    }

    /// The channel's `connection`th, with every right, on `circuit`.
    #[cfg(test)]
    pub(crate) fn publish_on(&self, circuit: &TestCircuit, connection: u64, state: ChannelState) {
        self.snapshots.insert(
            self.cid,
            ChannelSnapshotPublic {
                sid: 1,
                native_type: DbFieldType::Double,
                element_count: 1,
                server_addr: "127.0.0.1:5064".parse().unwrap(),
                access_rights: AccessRights::from_u32(3),
                state,
                connection: NonZeroU64::new(connection),
                writer: circuit.writer.clone(),
                server_minor: 13,
            },
        );
    }

    /// The owning client's reactor.
    pub(crate) fn reactor(&self) -> &epics_base_rs::runtime::task::Reactor {
        &self.reactor
    }

    /// The server's host name, as libca `ca_host_name(chid)`
    /// (`oldChannelNotify.cpp:189` → `tcpiiu::getHostName` → `hostNameCache`)
    /// reports it: reverse-resolved, with the port appended
    /// (`"ioc1.lab:5064"`), and the dotted IP when the address has no PTR
    /// record.
    ///
    /// It never waits for the resolver. The lookup begins with the circuit,
    /// and until it has answered this is the dotted IP, for as long as no DNS
    /// server answers.
    ///
    /// Returns `Err` if the channel is not connected, where libca returns
    /// `"<disconnected>"`.
    pub async fn host_name(&self) -> CaResult<Vec<u8>> {
        self.with_installed(|snap| Ok(snap.writer.io.host.get()))
    }

    /// [`Self::info`], and the [`Self::host_name`] of that same server once its
    /// lookup has answered, or as it stands at `deadline`. For `cainfo-rs`,
    /// which asks as soon as it has connected.
    #[doc(hidden)]
    pub fn info_and_host_by(
        &self,
        deadline: epics_base_rs::runtime::task::Instant,
    ) -> CaResult<(ChannelInfo, impl Future<Output = Vec<u8>> + use<>)> {
        self.with_installed(|snap| {
            let circuit = snap.writer.io.clone();
            let host = async move {
                let answered = circuit.host.answered();
                let _ = epics_base_rs::runtime::task::timeout_at(deadline, answered).await;
                circuit.host.get()
            };
            Ok((self.info_of(snap), host))
        })
    }

    /// Server's CA minor protocol version: its `CA_PROTO_VERSION` reply on the
    /// channel's circuit, or before that reply the minor of the search reply
    /// that found the server. Returns `None` when the channel isn't
    /// operational. Mirrors libca `ca_host_minor_protocol(chid)`
    /// (oldChannelNotify.cpp, d763541).
    pub async fn host_minor_protocol(&self) -> Option<u16> {
        let (reply_tx, reply_rx) = oneshot::channel();
        let _ = self.coord_tx.send(CoordRequest::GetHostMinorProtocol {
            cid: self.cid,
            reply: reply_tx,
        });
        reply_rx.await.ok().flatten()
    }

    /// Server supports CA v4.2+ features (notably asynchronous
    /// `ACCESS_RIGHTS` events delivered without a request from the
    /// client). Mirrors libca `ca_v42_ok(chid)` (cadef.h:1853).
    /// Returns `false` when the channel is still searching/connecting
    /// or the server's minor protocol version is below 2.
    pub async fn v42_ok(&self) -> bool {
        matches!(self.host_minor_protocol().await, Some(v) if v >= 2)
    }

    /// Stash an arbitrary `Arc<T: Any+Send+Sync>` on this channel —
    /// Rust analog of libca `ca_set_puser(chid, void*)` (cadef.h:243).
    /// All clones of the same channel share one slot.
    pub fn set_user_data<T: std::any::Any + Send + Sync>(&self, data: Arc<T>) {
        *self.user_data.lock() = Some(data);
    }

    /// Retrieve the user-data slot if present, downcast to `T`.
    /// Returns `None` if the slot is empty or the stored type does
    /// not match. Mirrors libca `ca_puser(chid)` (cadef.h:251) modulo
    /// the type-tag.
    pub fn user_data<T: std::any::Any + Send + Sync>(&self) -> Option<Arc<T>> {
        self.user_data
            .lock()
            .as_ref()
            .and_then(|any| Arc::clone(any).downcast::<T>().ok())
    }

    /// Clear the user-data slot. Returns the previous contents (if any).
    pub fn clear_user_data(&self) -> Option<Arc<dyn std::any::Any + Send + Sync>> {
        self.user_data.lock().take()
    }

    /// Time left before the receive watchdog of the channel's circuit acts
    /// on a quiet server (probes it, then calls it unresponsive); zero once
    /// due. Mirrors libca `ca_receive_watchdog_delay(chid)`
    /// (oldChannelNotify.cpp:703), which reads the circuit's
    /// `tcpRecvWatchdog` timer. `None` where C returns `-DBL_MAX`: the
    /// channel is not connected, or its circuit is unresponsive and the
    /// watchdog cancelled.
    pub async fn receive_watchdog_delay(&self) -> Option<Duration> {
        let (reply_tx, reply_rx) = oneshot::channel();
        let _ = self.coord_tx.send(CoordRequest::GetWatchdogDelay {
            cid: self.cid,
            reply: reply_tx,
        });
        reply_rx.await.ok().flatten()
    }
}

/// libca `ca_version()` (`cadef.h`) — re-exported from its one owner,
/// [`crate::protocol::ca_version`]. C returns the wire protocol revision
/// (`"4.13"`); a caller comparing against it gets that, not a library banner.
pub use crate::protocol::ca_version;

/// Where a monitor update stands among the updates of every subscription of
/// its channel: of two, the one read off the circuit first compares less, as
/// libca runs their callbacks in that order. An update merged into a queued
/// one under flow control stands where it arrived. A get's answer has its
/// place among them with [`CaChannel::get_arrival`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Arrival(pub(crate) u64);

/// The answer of [`CaChannel::get_arrival`] as it came off the wire, so that
/// a large array is decoded by who takes it and not by the circuit's read
/// loop.
pub struct RawGet(types::ReadReply);

impl RawGet {
    pub fn decode(self) -> CaResult<Snapshot> {
        CaChannel::decode_raw_read_reply(self.0)
    }
}

/// Handle for a monitor subscription. Dropping it cancels the subscription.
/// It keeps the order of its own updates only: of two handles on one circuit
/// either may bring its update first.
pub struct MonitorHandle {
    subid: u32,
    /// The bounded FIFO and its coalesce cells, so the latest
    /// under-pressure snapshot is always delivered. See
    /// [`subscription::MonitorQueue`].
    queue: subscription::QueueRx,
    coord_tx: mpsc::UnboundedSender<CoordRequest>,
    /// Parent channel — kept so [`MonitorHandle::channel`] can return
    /// the same handle libca's `ca_evid_to_chid(evid)` would. Cheap to
    /// clone (CaChannel is Arc-internally).
    channel: CaChannel,
}

impl MonitorHandle {
    /// Recover the channel handle this subscription is attached to.
    /// Mirrors libca `ca_evid_to_chid(evid)` (cadef.h:1220).
    pub fn channel(&self) -> CaChannel {
        self.channel.clone()
    }

    /// Subscription identifier (matches the libca `evid` opaque).
    /// Useful for logging / diagnostic correlation across reconnects.
    pub fn subid(&self) -> u32 {
        self.subid
    }

    /// Receive the next monitor update.
    ///
    /// Values and errors come in arrival order. Once the queue is full,
    /// values and errors merge into the newest entry until the queue has
    /// drained, so the latest state wins; a lost circuit's disconnect is
    /// never merged. A disconnect is [`CaError::Disconnected`], and the
    /// subscription resumes with the channel.
    /// With nothing queued this blocks until the producer writes. A value
    /// read after a connection change waits until the channel's connection
    /// events were sent, so it never comes ahead of the outage or reconnect
    /// a [`CaChannel::connection_events`] receiver is sent before it.
    ///
    /// `None` means the producer side closed (subscription cancelled
    /// or coordinator shut down).
    ///
    /// While the subscription is [paused](Self::pause) the queued
    /// backlog (pre-pause values) and any bypassing errors
    /// (e.g. [`CaError::Disconnected`]) are still delivered, but the held latest
    /// value is withheld until [`Self::resume`].
    pub async fn recv(&mut self) -> Option<CaResult<Snapshot>> {
        self.queue.recv().await
    }

    /// [`Self::recv`], with the update's [`Arrival`], so the updates of two
    /// subscriptions of one channel can be taken in the order they arrived.
    /// Every update of the other subscription that arrived before this one
    /// is already queued there.
    pub async fn recv_arrival(&mut self) -> Option<(Arrival, CaResult<Snapshot>)> {
        self.queue.recv_arrival().await
    }

    /// Pause value-monitor delivery — client-side only, **no CA wire
    /// message** (so wire compatibility is preserved). While paused:
    ///
    /// - new value updates coalesce into the latest slot and are NOT
    ///   yielded by [`Self::recv`] (semantic 2a);
    /// - the queued backlog captured before the pause stays
    ///   readable and drains normally on `recv` (semantic 3a);
    /// - connection/terminal errors (`ECA_DISCONN`, monitor status
    ///   errors) bypass the pause and are delivered immediately.
    ///
    /// On [`Self::resume`] the queued backlog drains first, then the
    /// single held latest value is delivered.
    ///
    /// This is the option-1 virtual pause. A wire-level
    /// `EVENT_CANCEL`/`EVENT_ADD` pause (option 2) has different
    /// semantics — round-trip, re-subscribe, event gap, subid
    /// lifecycle — and is intentionally NOT folded into this method;
    /// it would be a separate `pause_server`-style API.
    pub fn pause(&self) {
        self.queue.set_paused(true);
    }

    /// Resume a [paused](Self::pause) subscription. Wakes a parked
    /// [`Self::recv`] so the held latest value is flushed after the
    /// channel backlog. No-op (and no wake) if not currently paused.
    pub fn resume(&self) {
        self.queue.set_paused(false);
    }

    /// Whether the subscription is currently paused.
    pub fn is_paused(&self) -> bool {
        self.queue.is_paused()
    }
}

impl Drop for MonitorHandle {
    fn drop(&mut self) {
        let _ = self
            .coord_tx
            .send(CoordRequest::Unsubscribe { subid: self.subid });
    }
}

/// A subscription made with [`CaChannel::subscribe_callback`]. Dropping it
/// cancels the subscription; a call already begun on the client's callback
/// thread when it dropped may still run.
pub struct CallbackMonitor {
    /// 0 until it is subscribed; never a live subid.
    subid: u32,
    gone: std::sync::Arc<std::sync::atomic::AtomicBool>,
    coord_tx: mpsc::UnboundedSender<CoordRequest>,
    /// Keeps the channel, and so the subscription, alive.
    _channel: CaChannel,
}

impl CallbackMonitor {
    /// Subscription identifier (matches the libca `evid` opaque).
    pub fn subid(&self) -> u32 {
        self.subid
    }
}

impl Drop for CallbackMonitor {
    fn drop(&mut self) {
        self.gone.store(true, std::sync::atomic::Ordering::Release);
        if self.subid != 0 {
            let _ = self
                .coord_tx
                .send(CoordRequest::Unsubscribe { subid: self.subid });
        }
    }
}

// --- Coordinator ---

/// Floor for the per-subscription bounded monitor channel. A queue this
/// small coalesces almost everything into the slot; keep a little headroom
/// so short bursts arrive as discrete updates.
const MIN_MONITOR_QUEUE_SIZE: usize = 10;

/// Resolve the per-subscription bounded-queue size from the optional
/// `EPICS_CA_MONITOR_QUEUE` value. Defaults to 256, floored at
/// [`MIN_MONITOR_QUEUE_SIZE`].
fn resolve_monitor_queue_size(env: Option<usize>) -> usize {
    env.unwrap_or(256).max(MIN_MONITOR_QUEUE_SIZE)
}

/// [`resolve_monitor_queue_size`] of the environment's
/// `EPICS_CA_MONITOR_QUEUE`: a subscription's queue, and the entries below
/// which a channel's rights changes keep their place.
fn monitor_queue_size() -> usize {
    let env = epics_base_rs::runtime::env::get_lossy("EPICS_CA_MONITOR_QUEUE")
        .and_then(|s| s.parse::<usize>().ok());
    resolve_monitor_queue_size(env)
}

/// The client's channels by cid, so every walk over them is in the order they
/// were made, as over C's lists. The search asks in the order it is told, so
/// channels made one after the other, as a record's links, come back together
/// from a lost circuit.
type Channels = BTreeMap<u32, ChannelInner>;

/// Whether links may have been heard of that the coordinator does not know yet.
fn any_unread(
    requests: &mpsc::UnboundedReceiver<CoordRequest>,
    searches: &mpsc::UnboundedReceiver<SearchResponse>,
    circuits: &mpsc::UnboundedReceiver<TransportEvent>,
) -> bool {
    !(requests.is_empty() && searches.is_empty() && circuits.is_empty())
}

#[allow(clippy::too_many_arguments)]
async fn run_coordinator(
    mut coord_rx: mpsc::UnboundedReceiver<CoordRequest>,
    mut search_rx: mpsc::UnboundedReceiver<SearchResponse>,
    mut transport_rx: mpsc::UnboundedReceiver<TransportEvent>,
    search_tx: mpsc::UnboundedSender<SearchRequest>,
    transport_tx: mpsc::UnboundedSender<TransportCommand>,
    in_flight: types::InFlightOps,
    cid_alloc: types::IdAllocator,
    begun: subscription::Begun,
    snapshots: ChannelSnapshots,
    diag: Arc<CaDiagnostics>,
    exception_slot: types::CaExceptionSlot,
    search_attempts: types::SearchAttempts,
    callback_thread: callbacks::CallbackThread,
    #[cfg(ca_beacon_monitor)] beacon_ctrl_tx: mpsc::UnboundedSender<beacon_monitor::BeaconControl>,
) {
    let lane = callback_thread.lane();
    let mut channels = Channels::new();
    let mut subscriptions = SubscriptionRegistry::new(begun);
    let mut link_sets = LinkSets::default();
    // Channels whose set stopped holding them in the last turn.
    let mut released = Vec::new();

    loop {
        for cid in released.drain(..) {
            subscribe_released(cid, &channels, &mut subscriptions, &transport_tx);
        }
        tokio::select! {
            _ = search::sleep_until_due(
                link_sets.deadline(any_unread(&coord_rx, &search_rx, &transport_rx)),
            ) => {
                // Asked again: the wait may have been long.
                let unread = any_unread(&coord_rx, &search_rx, &transport_rx);
                released = link_sets.expire(std::time::Instant::now(), unread);
            }
            req = coord_rx.recv() => {
                let Some(req) = req else { return };
                match req {
                    CoordRequest::RegisterChannel { cid, pv_name, priority, search, pass, conn_tx } => {
                        // Searched for from here, after which its replies
                        // find it registered; one that finds no channel is
                        // of a channel dropped since.
                        let link = if channel_name_is_creatable(pv_name.as_bytes()) {
                            let _ = search_tx.send(SearchRequest::Schedule {
                                cid,
                                pv_name: pv_name.clone(),
                                reason: search,
                            });
                            if search == SearchReason::Link {
                                link_sets.opened(cid, pass, std::time::Instant::now());
                            }
                            Link::Searching
                        } else {
                            Link::Refused
                        };
                        channels.insert(cid, ChannelInner {
                            cid,
                            pv_name,
                            priority,
                            link,
                            sid: 0,
                            last_native: None,
                            element_count: 0,
                            server_addr: None,
                            access_rights: AccessRights::from_u32(0),
                            conn_tx,
                            connections: 0,
                            last_connected_at: None,
                        });
                    }
                    CoordRequest::EndLinkPass { pass } => {
                        let (held, ask) = link_sets.end_pass(pass);
                        released = held;
                        seek(ask, &search_tx);
                    }
                    CoordRequest::WaitConnected { cid, reply } => {
                        if let Some(ch) = channels.get(&cid) {
                            // Answered once its receivers hold the connect,
                            // as libca's `ca_pend_io` wakes from the connect
                            // callback's path (`oldChannelNotify.cpp:80-97`).
                            ch.conn_tx.wait_connected(reply);
                        }
                    }
                    CoordRequest::Subscribe(new) => {
                        keep_subscription(
                            new,
                            &mut subscriptions,
                            &channels,
                            &link_sets,
                            &in_flight,
                            &transport_tx,
                        );
                    }
                    CoordRequest::Unsubscribe { subid } => {
                        cancel_subscription(
                            subid,
                            &mut subscriptions,
                            &channels,
                            &transport_tx,
                        );
                    }
                    CoordRequest::DropChannel { cid } => {
                        // Cancel all subscriptions for this channel
                        for subid in subscriptions.for_cid(cid) {
                            cancel_subscription(
                                subid,
                                &mut subscriptions,
                                &channels,
                                &transport_tx,
                            );
                        }
                        released = link_sets.dropped(cid);

                        // Clear channel on server + clean reverse index
                        if let Some(ch) = channels.get(&cid) {
                            if let Some(circuit) = ch.link.circuit() {
                                let _ = transport_tx.send(TransportCommand::ClearChannel {
                                    cid,
                                    sid: ch.sid,
                                    server_addr: ch.server_addr.unwrap(),
                                    priority: ch.priority,
                                    circuit: circuit.clone(),
                                });
                            }
                            // Cancel search for any non-connected state
                            match ch.state() {
                                ChannelState::Searching
                                | ChannelState::Connecting
                                | ChannelState::Disconnected => {
                                    let _ = search_tx.send(SearchRequest::Cancel { cid });
                                }
                                _ => {}
                            }
                        }
                        let removed = channels.remove(&cid);
                        // release the cid back to the allocator at
                        // the single channel-removal site, in lockstep with
                        // `channels.remove`, so the live-set never lags the
                        // authoritative table.
                        cid_alloc.release(cid);
                        snapshots.remove(&cid);
                        // Drop any in-flight read/write entries for this
                        // cid. Normally the op future's own drop already
                        // cleans up; this catches the case where a caller
                        // drops the future (cancel) and the channel together
                        // before either the response arrives or a
                        // disconnect drain runs, and the warm read a bulk
                        // get left on the channel's circuit.
                        let mut affected = HashSet::with_capacity(1);
                        affected.insert(cid);
                        if let Some(ch) = removed.as_ref()
                            && let Some(circuit) = ch.link.circuit()
                        {
                            let view = ch.conn_tx.view();
                            let point = lane.point_of(circuit.queue(), [view.lane()]);
                            circuit.end_io_of(&affected, point);
                        }
                    }
                    CoordRequest::GetWatchdogDelay { cid, reply } => {
                        let delay = channels
                            .get(&cid)
                            .and_then(|ch| ch.link.circuit())
                            .and_then(|circuit| circuit.watchdog_delay());
                        let _ = reply.send(delay);
                    }
                    CoordRequest::GetHostMinorProtocol { cid, reply } => {
                        let v = channels
                            .get(&cid)
                            .and_then(|ch| ch.link.circuit())
                            .map(|circuit| circuit.server_minor());
                        let _ = reply.send(v);
                    }
                    CoordRequest::GetIocConnectionCount { reply } => {
                        // libca counts virtual circuits, not channels,
                        // and keys each circuit on (address, priority)
                        // — so two priorities to one IOC are two
                        // circuits. The dedup lives in
                        // `operational_circuit_count` so it is
                        // unit-testable without the coordinator.
                        let states = channels
                            .values()
                            .map(|ch| (ch.state(), ch.server_addr, ch.priority));
                        let _ = reply.send(operational_circuit_count(states));
                    }
                    CoordRequest::Shutdown => return,
                    #[cfg(ca_beacon_monitor)]
                    CoordRequest::ForceRescanServer { server_addr, kind } => {
                        // FirstSighting is a per-client bookkeeping
                        // event (our beacon map was empty for this
                        // server), not a server-side anomaly. Logging
                        // it as a warning every time a fresh CaClient
                        // hears its first beacon was misleading and
                        // would over-promote a benign condition.
                        // Reserve the warn-level message for the
                        // classifications libca counts as anomalies
                        // (`cac.cpp:497` `beaconAnomalyCount++`).
                        let anomaly_msg = match kind {
                            beacon_monitor::BeaconAnomalyKind::FirstSighting => None,
                            beacon_monitor::BeaconAnomalyKind::IdMismatch => {
                                Some("beacon sequence restarted — IOC may have restarted")
                            }
                            beacon_monitor::BeaconAnomalyKind::ShortPeriod => Some(
                                "beacon period collapsed below 0.80x of the running average \
                                 — IOC may have restarted",
                            ),
                            beacon_monitor::BeaconAnomalyKind::LongPeriod => Some(
                                "beacon period exceeded 3.25x of the running average \
                                 — server was unreachable and is back",
                            ),
                        };
                        if let Some(msg) = anomaly_msg {
                            diag.beacon_anomalies.fetch_add(1, Ordering::Relaxed);
                            diag.record(DiagEvent::BeaconAnomaly { server: server_addr });
                            tracing::warn!(
                                server = %server_addr,
                                ?kind,
                                "{msg}"
                            );
                            metrics::counter!(
                                "ca_client_beacon_anomalies_total",
                                "server" => server_addr.to_string()
                            )
                            .increment(1);
                        } else {
                            tracing::debug!(
                                server = %server_addr,
                                "first sighting of beacon source — waking pending searches"
                            );
                            metrics::counter!(
                                "ca_client_beacon_first_sighting_total",
                                "server" => server_addr.to_string()
                            )
                            .increment(1);
                        }

                        // Every search, whatever server it is for: the
                        // beacon's announced address may use INADDR_ANY.
                        // Circuits hear of the beacon through
                        // `BeaconArrival`, as libca splits udpiiu (search
                        // wake) from tcpRecvWatchdog (lazy probe).
                        let _ = search_tx.send(SearchRequest::BeaconAnomaly);
                    }
                    #[cfg(ca_beacon_monitor)]
                    CoordRequest::BeaconArrival { server_addr, anomaly } => {
                        // Pure transport-watchdog signal. The
                        // routing decision (exact match vs.
                        // port-only fallback for INADDR_ANY /
                        // multi-homed IOCs) lives in
                        // `beacon_arrival_targets` so it can be
                        // unit-tested without standing up the full
                        // coordinator. See the function's doc
                        // comment for the full rationale.
                        let states = channels.values().map(|ch| (ch.state(), ch.server_addr));
                        for target in beacon_arrival_targets(states, server_addr) {
                            let _ = transport_tx.send(
                                TransportCommand::BeaconArrivalNotify {
                                    server_addr: target,
                                    anomaly,
                                },
                            );
                        }
                    }
                }
            }
            resp = search_rx.recv() => {
                let Some(resp) = resp else { return };
                match resp {
                    SearchResponse::Found { cid, server_addr, set_up } => {
                        if let Some(ch) = channels.get_mut(&cid) {
                            create_found(ch, server_addr, set_up, &transport_tx);
                        }
                        seek(link_sets.found(cid, std::time::Instant::now()), &search_tx);
                    }
                    SearchResponse::Unanswered { cid } => link_sets.unanswered(cid),
                    // deliver ECA_DBLCHNL via the registered
                    // exception handler so library users see the
                    // multiply-defined-PV condition the same way they
                    // see it under libca (`pvMultiplyDefinedNotify`
                    // → `this->exception(... ECA_DBLCHNL, ...)`).
                    // The search-side already logs and metrics.
                    SearchResponse::MultiplyDefined {
                        pv_name,
                        prev_addr,
                        new_addr,
                        under_way,
                    } => {
                        types::dispatch_report(
                            &exception_slot,
                            types::multiply_defined_pv_exception(pv_name, prev_addr, new_addr),
                            under_way,
                        );
                    }
                }
            }
            evt = transport_rx.recv() => {
                let Some(mut evt) = evt else { return };
                // C queues the claim, then connects the channel
                // (`tcpiiu.cpp:117-132`).
                if let TransportEvent::ChannelCreated(ev) = &mut evt
                    && let Some(claim) = ev.claim.take()
                {
                    let _ = ev.writer.send_frame(claim);
                }
                match evt {
                    // The circuit carrying the create closed before this
                    // was read: C's `disconnectAllChannels` would find the
                    // channel on that iiu's create-pending list and send it
                    // back to search (`tcpiiu.cpp:1822-1833`).
                    TransportEvent::CreateQueued { cid, circuit } => {
                        if let Some(ch) = channels.get_mut(&cid)
                            && matches!(ch.link, Link::Creating)
                        {
                            if circuit.is_open() {
                                ch.link = Link::Connecting(circuit);
                            } else {
                                requeue_create(ch, &search_tx, circuit.resume());
                                released = link_sets.left(cid);
                            }
                        }
                    }
                    // Read before its circuit's close but handled after it:
                    // the close already sent the channel back to search, and
                    // nothing installs on a closed circuit (`cac::destroyIIU`
                    // is the receive thread's last act).
                    TransportEvent::ChannelCreated(ev) if !ev.writer.io.is_open() => {}
                    // C ignores a reply for a channel that is not on the
                    // replying iiu's create-pending list as a duplicate
                    // (`tcpiiu::connectNotify`, `cac.cpp:1145-1149`).
                    TransportEvent::ChannelCreated(ev)
                        if channels
                            .get(&ev.cid)
                            .is_some_and(|ch| !ch.link.awaits_reply_on(&ev.writer.io)) =>
                    {
                        tracing::debug!(cid = ev.cid, "ignored duplicate CREATE_CHAN response");
                    }
                    TransportEvent::ChannelCreated(ev) => {
                        let types::ChannelCreated { cid, sid, native_type, element_count, access, server_addr, priority, writer, claim: _, applied } = *ev;
                        if let Some(ch) = channels.get_mut(&cid) {
                            let reconnected = ch.last_connected_at.is_some();
                            // epics-base `16877577` parity: detect native
                            // DBR type change across reconnects so consumers
                            // (camonitor, archiver) can rebuild their
                            // per-type decoders / display metadata before
                            // the next event flows.
                            let previous_native = ch.last_native;
                            let native_changed = previous_native != Some(native_type);
                            // The circuit's VERSION frame came ahead of the
                            // CREATE_CHAN reply behind this event, so a
                            // compliant server's minor is already set; one
                            // that sent none is framed for as pre-V49.
                            let circuit = writer.io.clone();
                            let server_minor = circuit.server_minor();
                            let sid = sid.unwrap_or(ch.sid);
                            ch.link = Link::connected(native_type, circuit.clone());
                            ch.sid = sid;
                            ch.last_native = Some(native_type);
                            ch.element_count = element_count;
                            ch.server_addr = Some(server_addr);
                            ch.access_rights = access;
                            ch.last_connected_at = Some(std::time::Instant::now());

                            // Phase B: the snapshot fast-path readers take,
                            // published with the rights it announces.
                            let fresh = types::ChannelSnapshotPublic {
                                sid,
                                native_type,
                                element_count,
                                server_addr,
                                access_rights: access,
                                state: ChannelState::Connected,
                                connection: None,
                                writer,
                                server_minor,
                            };

                            if reconnected {
                                tracing::info!(pv = %ch.pv_name, cid, sid, server = %server_addr, "channel reconnected");
                            } else {
                                tracing::info!(pv = %ch.pv_name, cid, sid, server = %server_addr, "channel connected");
                            }
                            metrics::counter!("ca_client_connections_total", "server" => server_addr.to_string()).increment(1);

                            // Clear the diagnostic counter SYNCHRONOUSLY here,
                            // before any waiter wakes or Connected fires. The
                            // search task also clears via SearchRequest::Connected
                            // below, but that's an async hop — without this
                            // synchronous remove, a caller awakened by the
                            // Connected event and immediately calling
                            // CaChannel::search_attempts() can briefly observe
                            // the pre-connect non-zero count, contradicting the
                            // documented "0 once connected" contract. The map
                            // is Arc-shared so this remove races nothing the
                            // search task hasn't already accepted as in-flight
                            // for cleanup.
                            search_attempts.remove(&cid);

                            // Rights, then Connected: rsrv sends ACCESS_RIGHTS
                            // before the CREATE_CHAN reply (`camessage.c:1149`,
                            // `:1170`) and `nciu::connect` notifies in that order
                            // (`nciu.cpp:145-158`), so dbCa's rights handler sees
                            // the channel unconnected and dispatches nothing.
                            // `NativeTypeChanged` follows `Connected` when the
                            // type differs from the last connect's: a first
                            // connect discovers the type, it does not change it
                            // (epics-base `16877577`).
                            ch.announce_connected(&snapshots, Some(fresh));
                            if native_changed && previous_native.is_some() {
                                tracing::info!(
                                    pv = %ch.pv_name,
                                    previous = ?previous_native,
                                    current = ?native_type,
                                    "channel native DBR type changed"
                                );
                            }

                            released = link_sets.connected(cid, std::time::Instant::now());
                            subscriptions.channel_is(ch);
                            // Restore subscriptions
                            let (restored, stale) = subscriptions.restore_for_channel(
                                cid,
                                sid,
                                native_type,
                                element_count,
                                native_changed,
                                server_addr,
                                &circuit,
                                link_sets.holds(cid),
                                &transport_tx,
                            );
                            diag.connections.fetch_add(1, Ordering::Relaxed);
                            diag.record(DiagEvent::Connected { pv: ch.pv_name.to_string(), server: server_addr });
                            if reconnected {
                                diag.reconnections.fetch_add(1, Ordering::Relaxed);
                                diag.subscriptions_restored.fetch_add(restored as u64, Ordering::Relaxed);
                                diag.subscriptions_stale.fetch_add(stale as u64, Ordering::Relaxed);
                                diag.record(DiagEvent::Reconnected { pv: ch.pv_name.to_string(), restored, stale });
                                tracing::debug!(
                                    pv = %ch.pv_name,
                                    restored,
                                    stale,
                                    "CA reconnect: subscriptions restored"
                                );
                            }

                            // Notify search engine of successful connect (clears penalty).
                            let _ = search_tx.send(SearchRequest::Connected { cid, server_addr });
                        } else if let Some(sid) = sid {
                            // Below CA 4.4 the reply names no sid to clear
                            // (`cac.cpp:1164-1168`).
                            //
                            // CREATE_CHAN response arrived for
                            // an unknown CID — the user dropped the
                            // channel after CREATE_CHAN went out but
                            // before the server reply landed. C
                            // `libca/cac.cpp::createChannelRespAction`
                            // immediately sends
                            // `tcpiiu::clearChannelRequest(sid, cid)`
                            // to free the server SID it just learned;
                            // pre-fix Rust ignored the response, so
                            // the server-side channel sat allocated
                            // until the TCP circuit closed. Forward
                            // a CLEAR_CHANNEL to the transport
                            // manager so it can drain the leaked
                            // server-side state.
                            tracing::debug!(
                                cid,
                                sid,
                                server = %server_addr,
                                "late CREATE_CHAN response for unknown CID; sending CLEAR_CHANNEL (libca parity)"
                            );
                            let _ = transport_tx.send(TransportCommand::ClearChannel {
                                cid,
                                sid,
                                server_addr,
                                priority,
                                circuit: writer.io,
                            });
                        }
                        applied.done();
                    }
                    // libca throws from `nciu::connect` and drops the whole
                    // circuit with every channel on it (`tcpiiu.cpp:588`);
                    // only the refused channel is cleared here, and it
                    // searches again on the search engine's disconnect
                    // governor tick.
                    TransportEvent::ChannelRefused(refused) => {
                        let types::ChannelRefused { cid, sid, data_type, server_addr, priority, circuit, applied } = *refused;
                        let answers = channels
                            .get(&cid)
                            .is_some_and(|ch| ch.link.awaits_reply_on(&circuit));
                        let kept = channels.get(&cid).filter(|_| answers).map(|ch| ch.sid);
                        if let Some(sid) = sid.or(kept) {
                            let _ = transport_tx.send(TransportCommand::ClearChannel {
                                cid,
                                sid,
                                server_addr,
                                priority,
                                circuit,
                            });
                        }
                        if let Some(ch) = channels.get_mut(&cid).filter(|_| answers) {
                            epics_libcom_rs::stderr_println!(
                                "CA client library: Ignored conn resp with bad native data type {data_type} for \"{}\"",
                                ch.pv_name
                            );
                            ch.link = searching_again(ch);
                            let _ = search_tx.send(SearchRequest::Schedule {
                                cid,
                                pv_name: ch.pv_name.clone(),
                                reason: SearchReason::Refused,
                            });
                            released = link_sets.left(cid);
                        }
                        applied.done();
                    }
                    TransportEvent::SubscriptionGone { subid } => {
                        cancel_subscription(subid, &mut subscriptions, &channels, &transport_tx);
                    }
                    TransportEvent::ServerException {
                        exception,
                        channel,
                        delivery,
                        ticket,
                        applied,
                    } => {
                        raise_server_exception(&channels, &exception_slot, *exception, channel, ticket, delivery.queue());
                        lane.release(delivery);
                        applied.done();
                    }
                    TransportEvent::AccessRightsChanged(update) => {
                        let types::AccessRightsUpdate { cid, access, circuit, applied } = *update;
                        if let Some(ch) = channels
                            .get_mut(&cid)
                            .filter(|ch| ch.link.installed_on(&circuit))
                        {
                            ch.access_rights = access;
                            ch.announce(&snapshots, state::Announce::Rights(access));
                            subscriptions.rights_are(cid, access);
                        }
                        applied.done();
                    }
                    // The dial's close already sent the channel back to
                    // search; the server goes in the penalty box.
                    TransportEvent::DialFailed { server_addr } => {
                        let _ = search_tx.send(SearchRequest::DialFailed { server_addr });
                    }
                    TransportEvent::CreateChFail { cid, circuit } => {
                        if handle_create_ch_fail(&mut channels, &search_tx, cid, &circuit, &snapshots) {
                            released = link_sets.left(cid);
                        }
                    }
                    TransportEvent::TcpClosed { server_addr, priority, circuit: closed } => {
                        let circuit = (server_addr, priority);
                        metrics::counter!("ca_client_tcp_closed_total", "server" => server_addr.to_string()).increment(1);
                        let lost = handle_disconnect(&mut channels, &mut subscriptions, &search_tx, circuit, closed.io(), &diag, &snapshots, &exception_slot);
                        released = link_sets.lost(&lost);
                    }
                    TransportEvent::ServerDisconnect { cid, server_addr, circuit, applied } => {
                        if handle_server_disconnect(
                            &mut channels,
                            &mut subscriptions,
                            &search_tx,
                            cid,
                            server_addr,
                            &circuit,
                            &snapshots,
                            &exception_slot,
                        ) {
                            released = link_sets.left(cid);
                        }
                        applied.done();
                    }
                    TransportEvent::CircuitUnresponsive { server_addr, priority, circuit, applied } => {
                        diag.unresponsive_events.fetch_add(1, Ordering::Relaxed);
                        diag.record(DiagEvent::Unresponsive { server: server_addr });
                        tracing::warn!(server = %server_addr, priority, "circuit unresponsive (echo timeout)");
                        metrics::counter!("ca_client_unresponsive_total", "server" => server_addr.to_string()).increment(1);
                        // C `tcpiiu::unresponsiveCircuitNotify`
                        // (`tcpiiu.cpp:899-941`) fires the global exception
                        // hook with ECA_UNRESPTMO — gated, like the
                        // circuit-gone raise, on the circuit still having
                        // connected channels (`tcpiiu.cpp:922`
                        // `connectedList.count()`) — and then walks each of
                        // them through `nciu::unresponsiveCircuitNotify`.
                        let connected_on =
                            |ch: &ChannelInner| matches!(ch.link, Link::Connected(_)) && ch.link.installed_on(&circuit);
                        if channels.values().any(connected_on) {
                            types::dispatch_circuit_exception(
                                &exception_slot,
                                circuit.queue(),
                                types::unresponsive_circuit_exception(server_addr, &circuit.host.get()),
                            );
                        }
                        // Same owner as the two circuit-gone paths: the
                        // ECA_DISCONN fan-out to in-flight reads / writes /
                        // subscriptions and the no-rights transition are the
                        // shared part; only the terminal state and the
                        // connection event differ.
                        disconnect_channels(
                            &mut channels,
                            &mut subscriptions,
                            &snapshots,
                            lane,
                            DisconnectKind::Unresponsive,
                            connected_on,
                        );
                        applied.done();
                    }
                    TransportEvent::CircuitResponsive { server_addr, priority, circuit: io, applied } => {
                        diag.record(DiagEvent::Responsive { server: server_addr });
                        tracing::info!(server = %server_addr, priority, "circuit responsive again");
                        // C `tcpiiu::responsiveCircuitNotify`
                        // (`libca/tcpiiu.cpp:861-877`) walks every
                        // formerly-unresponsive channel, calls
                        // `pChan->connect()` to move it through
                        // `subscripUpdateReqPend`, and the send thread
                        // then issues a fresh `READ_NOTIFY` per active
                        // subscription (`tcpiiu.cpp:1610-1644`
                        // `subscriptionUpdateRequest`) so the
                        // subscriber sees the post-recovery value.
                        // Pre-fix Rust only flipped state; values
                        // changed during the gap remained invisible.
                        let mut recovered_cids: Vec<u32> = Vec::new();
                        for ch in channels.values_mut() {
                            if ch.link.respond_on(&io) {
                                // The down edge told the receiver no-rights;
                                // C's connect handlers re-read the held
                                // permits (`dbCa.c:875-876`,
                                // `gatePv.cc:395-396`), a receiver has only
                                // this event to read them from. Ahead of
                                // `Connected`, as on a first connect; a
                                // `wait_connected` begun in the window
                                // returns here too.
                                ch.announce_connected(&snapshots, None);
                                recovered_cids.push(ch.cid);
                            }
                        }
                        for cid in recovered_cids {
                            let Some(ch) = channels.get(&cid) else {
                                continue;
                            };
                            subscriptions.channel_is(ch);
                            for sub_id in subscriptions.for_cid(cid) {
                                let Some(rec) = subscriptions.get(sub_id) else {
                                    continue;
                                };
                                if rec.installed.is_none() && rec.sink.is_in_order() {
                                    if let Some(on) = ch.ask_on(false) {
                                        subscriptions.ask_for(sub_id, &on, &transport_tx);
                                    }
                                } else {
                                    read_again(rec, ch, &in_flight, &transport_tx);
                                }
                            }
                        }
                        applied.done();
                    }
                    #[cfg(ca_beacon_monitor)]
                    TransportEvent::ServerConnected { server_addr } => {
                        // libca bhe-on-connect parity: tell the beacon
                        // monitor to drop its per-server EMA so the
                        // next beacon reseeds `period_estimate` from
                        // the live cadence. Without this, an archiver
                        // that reconnects to a server in the middle of
                        // its `online_notify_task` ramp-up would log a
                        // short-period anomaly cascade against its stale
                        // steady-state estimate.
                        let _ = beacon_ctrl_tx.send(
                            beacon_monitor::BeaconControl::ResetServer { server_addr },
                        );
                    }
                }
            }
        }
    }
}

/// Which way a channel leaves the connected set. The two variants differ
/// only in the terminal [`ChannelState`], the snapshot treatment and the
/// cached rights — i.e. in how the channel *recovers*. The events are identical
/// and deliberately so: C reaches `nciu::disconnectNotify` (`CA_OP_CONN_DOWN`)
/// from both, so [`ConnectionEvent::Disconnected`] is the only event either
/// path can emit.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum DisconnectKind {
    /// The circuit is gone: the socket closed (`TcpClosed`,
    /// C `tcpiiu::disconnectAllChannels`) or the server retired this cid
    /// (`CA_PROTO_SERVER_DISCONN`, C `cac::disconnectChannel`). Recovery is
    /// a fresh search.
    CircuitGone,
    /// Echo timeout: the socket is still up but the peer is silent.
    /// C `tcpiiu::unresponsiveCircuitNotify`. Recovery is
    /// `tcpiiu::responsiveCircuitNotify` on the same socket — no re-search.
    Unresponsive,
}

impl DisconnectKind {
    fn leave(self, link: Link) -> Link {
        match (self, link) {
            (Self::Unresponsive, Link::Connected(on)) => Link::Unresponsive(on),
            (Self::Unresponsive, other) => other,
            (Self::CircuitGone, _) => Link::Disconnected,
        }
    }
}

/// THE owner of every "channel leaves the connected set" transition.
///
/// **Invariant (MUST):** a channel that leaves the connected set — by TCP
/// close, by `CA_PROTO_SERVER_DISCONN`, or by echo timeout — has its
/// pending get/put IOs and its subscriptions failed with `ECA_DISCONN`,
/// and emits the connection event followed by
/// `AccessRightsChanged { read: false, write: false }`.
/// **MUST NOT:** any of those steps happen on one path and not another.
/// The cached rights are the one difference, and it is C's: only a channel
/// that leaves its circuit is reset to no-rights.
///
/// In C all three paths converge on `nciu::unresponsiveCircuitNotify`
/// (`nciu.cpp:161-182`), reached from `tcpiiu::disconnectAllChannels`
/// (`tcpiiu.cpp:1848-1854`), from `cac::disconnectChannel`
/// (`cac.cpp:1183-1193`) and from the echo-timeout path — so they cannot
/// disagree. Rust hand-rolled the transition three times and did disagree:
/// only the echo-timeout path reset access rights, so after a socket close
/// the cached rights stayed at their last value (possibly read+write) until
/// reconnect (R8-17).
///
/// `select` picks the channels this transition covers. Returns their cids;
/// a caller whose channels left their circuit searches for them again.
fn disconnect_channels(
    channels: &mut Channels,
    subscriptions: &mut SubscriptionRegistry,
    snapshots: &ChannelSnapshots,
    lane: &callbacks::CallbackLane,
    kind: DisconnectKind,
    select: impl Fn(&ChannelInner) -> bool,
) -> Vec<u32> {
    let affected: Vec<u32> = channels
        .values()
        .filter(|ch| select(ch))
        .map(|ch| ch.cid)
        .collect();
    if affected.is_empty() {
        return affected;
    }

    const NO_RIGHTS: AccessRights = AccessRights {
        read: false,
        write: false,
    };

    // A channel's IO sits in the table of the circuit it is installed on.
    let mut circuits: Vec<Arc<CircuitIo>> = Vec::new();
    let mut views = Vec::with_capacity(affected.len());
    // The channel leaves its circuit before anything is told of it, as
    // `tcpiiu::disconnectAllChannels` installs it on the disconnected iiu
    // before `unresponsiveCircuitNotify` (`tcpiiu.cpp:1840-1853`): what is
    // asked of the circuit from here on is not the lost installation's.
    for cid in &affected {
        let Some(ch) = channels.get_mut(cid) else {
            continue;
        };
        if let Some(circuit) = ch.link.circuit()
            && !circuits.iter().any(|seen| Arc::ptr_eq(seen, circuit))
        {
            circuits.push(circuit.clone());
        }
        views.push(ch.conn_tx.view());
        ch.link = kind.leave(std::mem::replace(&mut ch.link, Link::Disconnected));
        // C `nciu::setServerAddressUnknown` (`nciu.cpp:184-195`)
        // clears both permits as the channel leaves the circuit, before any
        // callback runs, so a handler that reads the rights sees no-rights.
        // An unresponsive channel stays on its circuit
        // (`tcpiiu.cpp:929-937` only moves it to `unrespCircuit`), so the
        // permits its server granted are held for the recovery; callers read
        // none meanwhile, as the event below tells them.
        if kind == DisconnectKind::CircuitGone {
            ch.access_rights = NO_RIGHTS;
        }
        ch.publish(snapshots, None);
    }

    // Step 1 — `disconnectAllIO` (`nciu.cpp:168`), ahead of the channel's
    // event: every pending get/put IO of the channel fails with ECA_DISCONN and
    // the subscriptions park the same status, all of it *before* the
    // connection callback runs (`nciu.cpp:168-170` — disconnectAllIO, then
    // disconnectNotify). libca hands the user the per-IO failures before it
    // says "the channel is down", so a handler that reacts to the
    // connection event never observes an IO of the dead channel still
    // pending.
    subscriptions.mark_disconnected(&affected);
    if kind == DisconnectKind::CircuitGone {
        subscriptions.leave_circuit(&affected);
    }
    let affected_set: HashSet<u32> = affected.iter().copied().collect();
    for circuit in circuits {
        let point = lane.point_of(circuit.queue(), views.iter().map(|view| view.lane()));
        match kind {
            DisconnectKind::CircuitGone => circuit.end_io_of(&affected_set, point),
            DisconnectKind::Unresponsive => circuit.fail_io_of(&affected_set, point),
        }
    }

    for cid in &affected {
        let Some(ch) = channels.get_mut(cid) else {
            continue;
        };
        subscriptions.channel_is(ch);
        // Steps 2 and 3 — C `disconnectNotify` then
        // `accessRightsNotify(noRights)` (`nciu.cpp:170-177`), in that
        // order. Both kinds emit `Disconnected`: C has no third connection
        // state, and an event only the port can emit is an event no
        // consumer handles.
        ch.announce(snapshots, state::Announce::Disconnected);
        ch.announce(snapshots, state::Announce::Rights(NO_RIGHTS));
    }

    affected
}

/// Raise a `CA_PROTO_ERROR`'s exception. A plain write's is raised only
/// for a channel the client still has, named by it: `cac::writeExcep` looks
/// the echoed cid up and raises nothing when it misses (`cac.cpp:1050-1060`).
fn raise_server_exception(
    channels: &Channels,
    slot: &types::CaExceptionSlot,
    mut exception: types::CaException,
    channel: Option<u32>,
    ticket: types::ExceptionTicket,
    queue: &Arc<callbacks::LaneQueue>,
) {
    if let Some(cid) = channel {
        let Some(ch) = channels.get(&cid) else {
            return;
        };
        exception.pv_name = Some(ch.pv_name.clone());
    }
    types::dispatch_server_exception(slot, queue, exception, ticket);
}

/// `CA_PROTO_SERVER_DISCONN`: the server retired one cid.
///
/// C `cac::verifyAndDisconnectChan` → `cac::disconnectChannel`
/// (`cac.cpp:1170-1193`) runs the SAME transition as a circuit close —
/// `disconnectAllIO`, no-rights, `disconnectNotify`, `accessRightsNotify` —
/// only scoped to one channel. It therefore crosses the same owner
/// ([`disconnect_channels`]) as `TcpClosed` and the echo timeout.
#[allow(clippy::too_many_arguments)]
fn handle_server_disconnect(
    channels: &mut Channels,
    subscriptions: &mut SubscriptionRegistry,
    search_tx: &mpsc::UnboundedSender<SearchRequest>,
    cid: u32,
    server_addr: SocketAddr,
    circuit: &Arc<CircuitIo>,
    snapshots: &ChannelSnapshots,
    exception_slot: &types::CaExceptionSlot,
) -> bool {
    let affected = disconnect_channels(
        channels,
        subscriptions,
        snapshots,
        exception_slot.lane(),
        DisconnectKind::CircuitGone,
        |ch| ch.cid == cid && ch.link.installed_on(circuit),
    );
    let Some(ch) = affected.first().and_then(|cid| channels.get(cid)) else {
        return false;
    };
    let pv_name = ch.pv_name.clone();
    schedule_search_again(ch, search_tx, types::Resume::Search);
    // CA-130: surface to per-client handler.
    types::dispatch_circuit_exception(
        exception_slot,
        circuit.queue(),
        types::CaException {
            kind: types::CaExceptionKind::ServerDisconnect,
            message: b"server-initiated channel close".to_vec(),
            server_addr: Some(server_addr),
            pv_name: Some(pv_name),
            status: None,
            op: types::CaOp::Other,
            data_type: None,
            count: None,
            // No C site to name: `CA_PROTO_SERVER_DISCONN` never reaches
            // `vSignal` at all (`cac::verifyAndDisconnectChan` takes it out
            // through the channel's connection callback), so this kind renders
            // to nothing. The field is unread here.
            source: types::ExceptionSite::NullFile,
        },
    );
    true
}

/// The search found `ch`'s server: its CREATE_CHAN goes to the transport,
/// if the search is for it.
fn create_found(
    ch: &mut ChannelInner,
    server_addr: SocketAddr,
    set_up: types::ReplySetUp,
    transport_tx: &mpsc::UnboundedSender<TransportCommand>,
) {
    if !matches!(
        ch.state(),
        ChannelState::Searching | ChannelState::Disconnected
    ) {
        return;
    }
    ch.link = Link::Creating;
    ch.server_addr = Some(server_addr);
    ch.sid = set_up.sid;
    let _ = transport_tx.send(TransportCommand::CreateChannel {
        cid: ch.cid,
        pv_name: ch.pv_name.clone(),
        server_addr,
        priority: ch.priority,
        set_up,
    });
}

/// Back to search with no callback, as C's `tcpiiu::disconnectAllChannels`
/// hands a channel still waiting on its create reply to
/// `installDisconnectedChannel` alone (`tcpiiu.cpp:1822-1833`).
fn requeue_create(
    ch: &mut ChannelInner,
    search_tx: &mpsc::UnboundedSender<SearchRequest>,
    resume: types::Resume,
) {
    ch.link = searching_again(ch);
    schedule_search_again(ch, search_tx, resume);
}

/// The link of a channel whose create was lost or refused: `Disconnected`
/// only for one that has been connected.
fn searching_again(ch: &ChannelInner) -> Link {
    if ch.last_connected_at.is_some() {
        Link::Disconnected
    } else {
        Link::Searching
    }
}

/// C `cac::verifyAndDisconnectChan` (`cac.cpp:1173-1196`): only this channel
/// leaves, for the disconnect governor; the server's other channels and their
/// searches are untouched.
fn handle_create_ch_fail(
    channels: &mut Channels,
    search_tx: &mpsc::UnboundedSender<SearchRequest>,
    cid: u32,
    circuit: &Arc<CircuitIo>,
    snapshots: &ChannelSnapshots,
) -> bool {
    let Some(ch) = channels
        .get_mut(&cid)
        .filter(|ch| ch.link.awaits_reply_on(circuit))
    else {
        return false;
    };
    ch.link = searching_again(ch);
    ch.announce(snapshots, state::Announce::Disconnected);
    let _ = search_tx.send(SearchRequest::Schedule {
        cid,
        pv_name: ch.pv_name.clone(),
        reason: SearchReason::Refused,
    });
    true
}

fn schedule_search_again(
    ch: &ChannelInner,
    search_tx: &mpsc::UnboundedSender<SearchRequest>,
    resume: types::Resume,
) {
    // A `Reconnect` starts on the search engine's first early rung and
    // joins its 30-bucket ring only if the early rungs go unanswered.
    let _ = search_tx.send(SearchRequest::Schedule {
        cid: ch.cid,
        pv_name: ch.pv_name.clone(),
        reason: match resume {
            types::Resume::Search => SearchReason::Reconnect,
            types::Resume::Govern => SearchReason::Undialable,
        },
    });
}

#[allow(clippy::too_many_arguments)]
fn handle_disconnect(
    channels: &mut Channels,
    subscriptions: &mut SubscriptionRegistry,
    search_tx: &mpsc::UnboundedSender<SearchRequest>,
    circuit: types::CircuitKey,
    io: &Arc<CircuitIo>,
    diag: &CaDiagnostics,
    snapshots: &ChannelSnapshots,
    exception_slot: &types::CaExceptionSlot,
) -> Vec<u32> {
    let (server_addr, priority) = circuit;

    // Only this circuit's channels are touched, as `destroyIIU` takes only
    // the dying iiu's: a channel rides a circuit from the CreateChannel
    // routed onto it, so another circuit at the same address never selects
    // it.
    let carried = channels
        .values()
        .filter(|ch| ch.link.carrier().is_some_and(|on| Arc::ptr_eq(on, io)))
        .count();
    tracing::warn!(server = %server_addr, priority, channels = carried, "TCP circuit closed");

    // C `cac::destroyIIU` (`cac.cpp:1236-1240`): a circuit that still carried
    // channels when it died raises ECA_DISCONN on the global exception hook —
    // and raises it *before* `disconnectAllChannels` (`cac.cpp:1250`), so a
    // handler learns the circuit is gone ahead of the per-channel callbacks.
    // It belongs here, in the circuit-gone owner, not at one call site: every
    // path that destroys a circuit is a path C raises this on.
    if carried > 0 {
        types::dispatch_circuit_exception(
            exception_slot,
            io.queue(),
            types::circuit_disconnect_exception(server_addr, &io.host.get()),
        );
    }

    // The circuit's own IO fails next, after the exception and ahead of its
    // channels' connection callbacks, and none registers on it after (C
    // `tcpiiu::disconnectAllIO` under `cac::destroyIIU`).
    io.close(exception_slot.lane().point(io.queue()));

    let affected_cids = disconnect_channels(
        channels,
        subscriptions,
        snapshots,
        exception_slot.lane(),
        DisconnectKind::CircuitGone,
        |ch| ch.link.circuit().is_some_and(|on| Arc::ptr_eq(on, io)),
    );
    let resume = io.resume();
    let mut lost = Vec::with_capacity(carried);
    for ch in channels.values_mut() {
        if matches!(&ch.link, Link::Connecting(on) if Arc::ptr_eq(on, io)) {
            requeue_create(ch, search_tx, resume);
        } else if affected_cids.binary_search(&ch.cid).is_ok() {
            schedule_search_again(ch, search_tx, resume);
        } else {
            continue;
        }
        lost.push(ch.cid);
    }
    if !affected_cids.is_empty() {
        diag.disconnections.fetch_add(1, Ordering::Relaxed);
        diag.record(DiagEvent::Disconnected {
            server: server_addr,
            channels: affected_cids.len(),
        });
        tracing::warn!(
            server = %server_addr,
            affected = affected_cids.len(),
            "disconnect: scheduling reconnect for affected channels"
        );
        metrics::counter!("ca_client_disconnections_total", "server" => server_addr.to_string())
            .increment(1);
    }
    lost
}

/// Decide which operational circuits should receive a
/// `BeaconArrivalNotify` for a beacon announced from `beacon_addr`.
///
/// Common (and cheapest) path: the beacon's announced address
/// matches an operational circuit's stored `server_addr` exactly,
/// in which case we deliver to just that circuit.
///
/// Two fallbacks share a single port-only matching path:
///   * INADDR_ANY (`beacon_addr.ip().is_unspecified()`) — the IOC
///     sent `available = 0` and the upstream repeater didn't
///     rewrite it. There's no exact match to find.
///   * Multi-homed IOC — the beacon arrived through NIC A and the
///     search-reply that established the circuit came from NIC B.
///     The announced address is `A:port`, the circuit's stored
///     address is `B:port`, so exact-match silently misses; we
///     match by port instead.
///
/// Cross-host port collisions (two unrelated IOCs both on port
/// 5064 across different machines, both with operational
/// circuits) cause a benign false-refresh: the wrong circuit's
/// deadline gets pushed by 30 s, but its own watchdog still
/// detects death within 30 + 5 s if it actually died. We accept
/// that trade to recover correct behaviour on the multi-homed
/// case, which is real and was previously a silent regression.
///
/// The returned `Vec` is what the coordinator forwards to the
/// transport manager — one `BeaconArrivalNotify` per element.
#[cfg(ca_beacon_monitor)]
fn beacon_arrival_targets<I>(channel_states: I, beacon_addr: SocketAddr) -> Vec<SocketAddr>
where
    I: IntoIterator<Item = (ChannelState, Option<SocketAddr>)>,
{
    let beacon_unspec = beacon_addr.ip().is_unspecified();
    let mut found_exact = false;
    let mut port_targets: HashSet<SocketAddr> = HashSet::new();

    for (state, addr_opt) in channel_states {
        if !state.is_installed() {
            continue;
        }
        let Some(addr) = addr_opt else { continue };
        if !beacon_unspec && addr == beacon_addr {
            // Exact match dominates — don't bother collecting
            // port matches we'd discard. Order of HashMap
            // iteration is non-deterministic but this break is
            // safe regardless: when we know the exact circuit
            // exists, we never look at the fallback set.
            found_exact = true;
            break;
        }
        if addr.port() == beacon_addr.port() {
            port_targets.insert(addr);
        }
    }

    if found_exact {
        vec![beacon_addr]
    } else {
        port_targets.into_iter().collect()
    }
}

/// Count distinct operational virtual circuits for
/// `ca_get_ioc_connection_count`. libca keys its circuit table on
/// `(address, CA priority)` (`caServerID::operator==`,
/// `caServerID.h:47-55`) and the count is `circuitList.count`
/// (`cac::circuitCount`, `cac.cpp:401-406`), i.e. the number of `tcpiiu`
/// circuits — so two channels to the same IOC at different CA
/// priorities are two circuits. We therefore dedup on the full
/// [`types::CircuitKey`] `(addr, priority)`, not the address alone
/// (which under-counted once circuits are split by priority).
/// Extracted as a free function so the count is unit-testable without
/// standing up the coordinator (mirrors `beacon_arrival_targets`).
fn operational_circuit_count<I>(channel_states: I) -> usize
where
    I: IntoIterator<Item = (ChannelState, Option<SocketAddr>, u8)>,
{
    let mut circuits = HashSet::<types::CircuitKey>::new();
    for (state, addr_opt, priority) in channel_states {
        if !state.is_installed() {
            continue;
        }
        let Some(addr) = addr_opt else { continue };
        circuits.insert((addr, priority));
    }
    circuits.len()
}

/// Read a subscription's value on a circuit that answers again, as C
/// `tcpiiu::subscriptionUpdateRequest` does (`tcpiiu.cpp:1610-1644`).
fn read_again(
    rec: &subscription::SubscriptionRecord,
    ch: &ChannelInner,
    in_flight: &types::InFlightOps,
    transport_tx: &mpsc::UnboundedSender<TransportCommand>,
) {
    let (Some(request), Some(server_addr), Some(circuit)) =
        (rec.kind.request(), ch.server_addr, ch.link.circuit())
    else {
        return;
    };
    let (data_type, count) = match request.wire(ch.element_count, circuit.server_minor()) {
        Ok(wire) => wire,
        Err(e) => {
            tracing::error!(
                pv = %ch.pv_name,
                error = %e,
                "skipping post-recovery re-read: request exceeds what this circuit can carry"
            );
            return;
        }
    };
    // C issues this READ_NOTIFY under the subscription's own id
    // (`tcpiiu.cpp:1636-1641`) so the reply reaches the monitor callback.
    // The port's ioid space is separate, so the circuit's table records the
    // reply's owner.
    let Ok(ioid) = circuit.register_sub_update(in_flight, rec.cid, rec.subid.get()) else {
        return;
    };
    let _ = transport_tx.send(TransportCommand::SubscriptionUpdate {
        sid: ch.sid,
        data_type,
        count,
        ioid,
        server_addr,
        priority: ch.priority,
        circuit: circuit.clone(),
    });
}

/// Keep a subscription its caller has asked for, or ask for it here when the
/// caller did not or the channel has left the circuit since.
fn keep_subscription(
    new: subscription::NewSubscription,
    subscriptions: &mut SubscriptionRegistry,
    channels: &Channels,
    link_sets: &LinkSets,
    in_flight: &types::InFlightOps,
    transport_tx: &mpsc::UnboundedSender<TransportCommand>,
) {
    let Some(ch) = channels.get(&new.cid) else {
        return;
    };
    let (cid, subid) = (new.cid, new.subid.get());
    let mut rec = subscription::SubscriptionRecord {
        subid: new.subid,
        cid,
        kind: new.kind,
        mask: new.mask,
        server_addr: ch
            .server_addr
            .unwrap_or_else(|| SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, 0))),
        priority: ch.priority,
        sink: new.sink,
        installed: None,
        processes_record: new.processes_record,
        needs_restore: true,
        held: false,
    };
    if let Some(begun) = new.begun.as_ref().and_then(subscription::Beginning::take)
        && let Some(asked) = begun.asked
    {
        rec.kind = asked.kind;
        rec.installed = Some(asked.installed);
        // Its circuit did not answer for a while.
        rec.needs_restore = begun.told;
        if rec.needs_restore && matches!(ch.link, Link::Connected(_)) {
            read_again(&rec, ch, in_flight, transport_tx);
        }
        subscriptions.add(rec);
        return;
    }
    let in_order = rec.sink.is_in_order();
    if in_order {
        rec.sink.channel_is(ch.connection());
        if rec.sink.is_gone() {
            return;
        }
    }
    subscriptions.add(rec);
    // An in-order key is asked behind its `Connected`, which a circuit that
    // does not answer owes until it does.
    if in_order && !matches!(ch.link, Link::Connected(_)) {
        return;
    }
    if let Some(on) = ch.ask_on(link_sets.holds(cid)) {
        subscriptions.ask_for(subid, &on, transport_tx);
    }
}

/// Forget a subscription and send its EVENT_CANCEL, if its EVENT_ADD went out
/// on the channel's circuit (`netSubscription::unsubscribeIfRequired`): rsrv
/// closes the circuit over an id it does not know. A later event for `subid`
/// then finds no subscription and is ignored, as libca ignores an event for a
/// cleared one (`cac.cpp:961`).
fn cancel_subscription(
    subid: u32,
    subscriptions: &mut SubscriptionRegistry,
    channels: &Channels,
    transport_tx: &mpsc::UnboundedSender<TransportCommand>,
) {
    let Some(rec) = subscriptions.remove(subid) else {
        return;
    };
    if rec.installed.is_some()
        && let Some(ch) = channels.get(&rec.cid)
        && let Some(circuit) = ch.link.circuit()
        && let Some(request) = rec.kind.request()
    {
        let server_addr = ch.server_addr.unwrap();
        let (data_type, count) = request.wire_cancel(ch.element_count, circuit.server_minor());
        let _ = transport_tx.send(TransportCommand::Unsubscribe {
            sid: ch.sid,
            subid,
            data_type,
            count,
            server_addr,
            priority: ch.priority,
            circuit: circuit.clone(),
        });
    }
}

/// The subscriptions of `cid` that its set held go out.
fn subscribe_released(
    cid: u32,
    channels: &Channels,
    subscriptions: &mut SubscriptionRegistry,
    transport_tx: &mpsc::UnboundedSender<TransportCommand>,
) {
    if let Some(ch) = channels.get(&cid)
        && let Some(on) = ch.ask_on(false)
    {
        subscriptions.ask_held(cid, &on, transport_tx);
    }
}

fn seek(ask: link_sets::Ask, search_tx: &mpsc::UnboundedSender<SearchRequest>) {
    if ask != link_sets::Ask::default() {
        let _ = search_tx.send(SearchRequest::Seek(ask));
    }
}

fn no_udp_socket(which: &str, e: std::io::Error) -> CaError {
    std::io::Error::new(
        e.kind(),
        format!("CA client: cannot open its UDP {which} socket: {e}"),
    )
    .into()
}

/// Runs the lookups of configured host names: one blocks its thread until the
/// resolver gives up, which takes as long as the site's DNS is silent.
static HOST_LOOKUPS: OffloadPool = OffloadPool::new("CAC-DNS", HELPER_BAND);

/// How long the redial of a name server waits for its host name's address
/// before it dials the last one.
const HOST_LOOKUP_TIMEOUT: Duration = Duration::from_secs(5);

/// One entry of `EPICS_CA_ADDR_LIST` or `EPICS_CA_NAME_SERVERS`. It keeps the
/// host name it was given by, so that a peer which moves is followed
/// (epics-base#488, #862, #863).
pub(crate) struct AddrEntry {
    /// The last address the host name had, or the literal.
    pub sock: SocketAddr,
    /// `None` for an IP literal.
    pub hostname: Option<String>,
    pub port: u16,
    /// TLS-only: SNI registry this entry publishes fresh resolutions
    /// into. Attached ([`AddrEntry::with_sni`]) only to
    /// `EPICS_CA_NAME_SERVERS` entries; `None` for addr-list entries.
    #[cfg(feature = "experimental-rust-tls")]
    sni: Option<std::sync::Arc<SniOverrides>>,
    resolve: fn(&str) -> std::io::Result<Ipv4Addr>,
    /// One at a time, so that a name whose server is silent holds one thread
    /// and not one per attempt.
    lookup: Option<Offloaded<std::io::Result<Ipv4Addr>>>,
}

impl std::fmt::Debug for AddrEntry {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.sock)?;
        match &self.hostname {
            Some(host) => write!(f, " ({host})"),
            None => Ok(()),
        }
    }
}

impl AddrEntry {
    pub fn new(sock: SocketAddr, hostname: Option<String>, port: u16) -> Self {
        Self {
            sock,
            hostname,
            port,
            #[cfg(feature = "experimental-rust-tls")]
            sni: None,
            resolve: epics_libcom_rs::runtime::socket::host_to_ip_addr,
            lookup: None,
        }
    }

    /// Publish this entry's later resolutions into `sni`, so a TLS data
    /// circuit to the re-resolved address still finds the operator-supplied
    /// hostname.
    #[cfg(feature = "experimental-rust-tls")]
    pub fn with_sni(mut self, sni: std::sync::Arc<SniOverrides>) -> Self {
        self.sni = Some(sni);
        self
    }

    /// Look the host name up again, unless that is still under way. Returns
    /// whether [`Self::poll_lookup`] has an answer to wait for.
    pub fn look_up(&mut self) -> bool {
        let Some(host) = &self.hostname else {
            return false;
        };
        if self.lookup.is_some() {
            tracing::debug!(entry = ?self, "ca-rs: host name still being looked up; keeping its address");
            return true;
        }
        let (host, resolve) = (host.clone(), self.resolve);
        match HOST_LOOKUPS.run(move || resolve(&host)) {
            Ok(lookup) => self.lookup = Some(lookup),
            Err(e) => {
                tracing::debug!(entry = ?self, error = %e, "ca-rs: no thread to look a host name up; keeping its address");
            }
        }
        self.lookup.is_some()
    }

    /// Ready when the lookup under way has ended, its answer now
    /// [`Self::sock`]; a failed one leaves the last address. Pending while
    /// none is under way.
    pub fn poll_lookup(&mut self, cx: &mut std::task::Context<'_>) -> std::task::Poll<()> {
        let (Some(host), Some(lookup)) = (&self.hostname, &mut self.lookup) else {
            return std::task::Poll::Pending;
        };
        let answer = std::task::ready!(std::pin::Pin::new(lookup).poll(cx));
        self.lookup = None;
        match answer {
            Ok(ip) => {
                let (old, new) = (self.sock, SocketAddr::from((ip, self.port)));
                self.sock = new;
                // The one place a tracked hostname gets a new address, so the
                // SNI registry row can never lag the one being dialed.
                #[cfg(feature = "experimental-rust-tls")]
                if let Some(sni) = &self.sni {
                    sni.record_resolution(host, new);
                }
                if new != old {
                    tracing::info!(host, %old, %new, "ca-rs: host name has a new address");
                }
            }
            Err(e) => {
                tracing::debug!(entry = ?self, error = %e, "ca-rs: host name lookup failed; keeping its address");
            }
        }
        std::task::Poll::Ready(())
    }

    /// The address to dial now: the host name's present one, or its last when
    /// the lookup fails or takes longer than [`HOST_LOOKUP_TIMEOUT`].
    pub async fn dial_addr(&mut self) -> SocketAddr {
        // An answer that came after the last call stopped waiting: the last
        // good address, but as old as that call.
        let _ = std::future::poll_fn(|cx| self.poll_lookup(cx)).now_or_never();
        if self.look_up() {
            let answered = std::future::poll_fn(|cx| self.poll_lookup(cx));
            let _ = epics_base_rs::runtime::task::timeout(HOST_LOOKUP_TIMEOUT, answered).await;
        }
        self.sock
    }
}

/// A resolver that answers when the test says so.
#[cfg(test)]
pub(crate) struct HeldResolver {
    /// Lookups begun, and the answer once there is one.
    state: Mutex<(usize, Option<Ipv4Addr>)>,
    changed: parking_lot::Condvar,
}

#[cfg(test)]
impl HeldResolver {
    pub(crate) const fn new() -> Self {
        Self {
            state: Mutex::new((0, None)),
            changed: parking_lot::Condvar::new(),
        }
    }

    pub(crate) fn resolve(&self) -> std::io::Result<Ipv4Addr> {
        let mut state = self.state.lock();
        state.0 += 1;
        self.changed.notify_all();
        self.changed
            .wait_while_for(&mut state, |s| s.1.is_none(), fact_budget::FACT_BUDGET);
        state.1.ok_or_else(|| std::io::ErrorKind::TimedOut.into())
    }

    /// Lookups begun.
    #[cfg(tokio_backend)]
    pub(crate) fn begun(&self) -> usize {
        self.state.lock().0
    }

    #[cfg(tokio_backend)]
    pub(crate) fn wait_begun(&self) {
        let mut state = self.state.lock();
        self.changed
            .wait_while_for(&mut state, |s| s.0 == 0, fact_budget::FACT_BUDGET);
        assert_ne!(state.0, 0, "no lookup began");
    }

    pub(crate) fn answer(&self, ip: Ipv4Addr) {
        self.state.lock().1 = Some(ip);
        self.changed.notify_all();
    }
}

#[cfg(test)]
impl AddrEntry {
    /// The host name `name` at `ip`, looked up by `resolve` from here on.
    pub(crate) fn host(
        name: &str,
        ip: Ipv4Addr,
        port: u16,
        resolve: fn(&str) -> std::io::Result<Ipv4Addr>,
    ) -> Self {
        Self {
            resolve,
            ..Self::new(SocketAddr::from((ip, port)), Some(name.into()), port)
        }
    }
}

/// A circuit without a transport.
#[cfg(test)]
pub(crate) struct TestCircuit {
    writer: DirectServerWriter,
    frames: mpsc::UnboundedReceiver<Vec<u8>>,
}

#[cfg(test)]
impl TestCircuit {
    /// With `queued` bytes not sent yet.
    pub(crate) fn new(queued: usize) -> Self {
        Self::of(types::CircuitIo::new(), queued)
    }

    fn of(io: Arc<types::CircuitIo>, queued: usize) -> Self {
        let (write_tx, mut frames) = mpsc::unbounded_channel();
        let writer = DirectServerWriter::new(write_tx, io);
        if queued > 0 {
            writer.send_frame(vec![0; queued]).expect("queued");
            frames.try_recv().expect("the backlog");
        }
        Self { writer, frames }
    }

    /// Queued past what a request is sent at once behind.
    pub(crate) fn full() -> Self {
        Self::new(SEND_BACKLOG_WAIT_ABOVE + 1)
    }

    pub(crate) fn drain(&self) {
        self.writer.io.sent(SEND_BACKLOG_WAIT_ABOVE + 1);
    }

    /// The DOUBLE scalars written since it was asked last.
    pub(crate) fn written(&mut self) -> Vec<f64> {
        std::iter::from_fn(|| self.frames.try_recv().ok())
            .filter(|frame| frame[..2] == CA_PROTO_WRITE.to_be_bytes())
            .map(|frame| f64::from_be_bytes(frame[16..24].try_into().expect("a DOUBLE")))
            .collect()
    }
}

/// `CaChannel::host_name` before and after its circuit's lookup has answered.
#[cfg(all(test, feature = "client"))]
mod host_name_tests {
    use super::*;
    use crate::hostname::{Engine, test_dns::Dns};
    use epics_base_rs::runtime::task::{Instant, deadline_from_now};
    use std::future::Future;
    use std::task::{Context, Poll, Waker};

    fn connected_on(io: &Arc<types::CircuitIo>) -> CaChannel {
        let (coord_tx, _coord_rx) = mpsc::unbounded_channel();
        let ch = CaChannel::for_test(coord_tx);
        ch.publish_on(&TestCircuit::of(io.clone(), 0), 1, ChannelState::Connected);
        ch
    }

    fn circuit(engine: &'static Engine) -> Arc<types::CircuitIo> {
        let host = engine.look_up("192.0.2.1:5064".parse().unwrap());
        types::CircuitIo::on_lane(&callbacks::CallbackLane::inline(), 13, host)
    }

    /// Its answer to one poll, so a wait of any length fails.
    fn at_once(ch: &CaChannel) -> Vec<u8> {
        let asked = std::pin::pin!(ch.host_name());
        match asked.poll(&mut Context::from_waker(Waker::noop())) {
            Poll::Ready(name) => name.expect("connected"),
            Poll::Pending => panic!("host_name waits for the resolver"),
        }
    }

    #[epics_macros_rs::epics_test]
    async fn no_caller_waits_and_two_channels_share_their_circuits_lookup() {
        static DNS: Dns = Dns::new();
        let io = circuit(Engine::leaked(|a| DNS.resolve(a)));
        let channels = [connected_on(&io), connected_on(&io)];
        DNS.asked(1);
        for ch in &channels {
            assert_eq!(at_once(ch), b"192.0.2.1:5064");
        }
        DNS.answer("ioc.lab:5064");
        for ch in &channels {
            let by = deadline_from_now(fact_budget::FACT_BUDGET);
            let (_, name) = ch.info_and_host_by(by).expect("connected");
            assert_eq!(name.await, b"ioc.lab:5064");
            assert_eq!(at_once(ch), b"ioc.lab:5064");
        }
        assert_eq!(DNS.asked(1).len(), 1);
    }

    #[epics_macros_rs::epics_test]
    async fn a_silent_resolver_is_waited_for_until_the_deadline() {
        static DNS: Dns = Dns::new();
        let ch = connected_on(&circuit(Engine::leaked(|a| DNS.resolve(a))));
        for wait in [Duration::ZERO, Duration::from_millis(50)] {
            let by = deadline_from_now(wait);
            let (_, name) = ch.info_and_host_by(by).expect("connected");
            let name = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, name);
            let name = name.await.expect("the wait ends at its deadline");
            assert_eq!(name, b"192.0.2.1:5064");
            assert!(Instant::now() >= by);
        }
    }

    #[epics_macros_rs::epics_test]
    async fn a_server_lost_in_the_wait_is_the_one_that_is_named() {
        static DNS: Dns = Dns::new();
        let engine = Engine::leaked(|a| DNS.resolve(a));
        for replaced in [false, true] {
            let ch = connected_on(&circuit(engine));
            let by = deadline_from_now(fact_budget::FACT_BUDGET);
            let (_, name) = ch.info_and_host_by(by).expect("connected");
            let mut name = std::pin::pin!(name);
            let first = name.as_mut().poll(&mut Context::from_waker(Waker::noop()));
            assert!(first.is_pending(), "no answer yet");
            ch.unpublish();
            if replaced {
                let next = engine.look_up("192.0.2.2:5064".parse().unwrap());
                let next = types::CircuitIo::on_lane(&callbacks::CallbackLane::inline(), 13, next);
                ch.publish_on(&TestCircuit::of(next, 0), 2, ChannelState::Connected);
            }
            DNS.answer("lost.lab:5064");
            assert_eq!(name.await, b"lost.lab:5064", "{replaced}");
        }
    }
}

#[cfg(test)]
mod enum_readback_tests {
    use super::*;

    // the readback-type rule for the CLI tools. Covered by
    // invariant boundary (ENUM vs not × want_time × enum_as_string),
    // not by per-tool scenario.
    #[test]
    fn enum_string_when_opted_in() {
        // ENUM + opt-in → STRING form; TIME class iff want_time.
        assert_eq!(
            enum_string_readback_dbr(DbFieldType::Enum, true, true),
            Some(DBR_TIME_STRING)
        );
        assert_eq!(
            enum_string_readback_dbr(DbFieldType::Enum, false, true),
            Some(DBR_STRING)
        );
    }

    #[test]
    fn native_when_opted_out_or_not_enum() {
        // ENUM but `-n` / library default → keep native (None).
        assert_eq!(
            enum_string_readback_dbr(DbFieldType::Enum, true, false),
            None
        );
        assert_eq!(
            enum_string_readback_dbr(DbFieldType::Enum, false, false),
            None
        );
        // Non-ENUM fields are never substituted, even when opted in.
        assert_eq!(
            enum_string_readback_dbr(DbFieldType::Double, true, true),
            None
        );
        assert_eq!(
            enum_string_readback_dbr(DbFieldType::Long, false, true),
            None
        );
    }

    // `-s` (floatAsString) readback substitution. Boundary axes:
    // FLOAT/DOUBLE vs other native types (C only substitutes the two
    // float kinds, caget.c:183-187 / camonitor.c:162-166).
    #[test]
    fn float_as_string_only_for_float_and_double() {
        assert_eq!(
            float_as_string_readback_dbr(DbFieldType::Float),
            Some(DBR_TIME_STRING)
        );
        assert_eq!(
            float_as_string_readback_dbr(DbFieldType::Double),
            Some(DBR_TIME_STRING)
        );
        // Every non-float native type keeps its native path.
        for t in [
            DbFieldType::String,
            DbFieldType::Short,
            DbFieldType::Enum,
            DbFieldType::Char,
            DbFieldType::Long,
        ] {
            assert_eq!(float_as_string_readback_dbr(t), None, "{t:?}");
        }
    }

    // The caget/camonitor
    // ENUM substitution always replaces native ENUM (C `caget.c:177-181` /
    // `camonitor.c:156-162`): `-n` → DBR_TIME_INT, otherwise DBR_TIME_STRING.
    // Both branches are TIME class regardless of output mode; non-ENUM is
    // None so the caller keeps its native path.
    #[test]
    fn enum_cli_readback_substitutes_int_or_string() {
        // `-n` (enum_as_number) → DBR_TIME_INT, never native DBR_TIME_ENUM.
        assert_eq!(
            enum_cli_readback_dbr(DbFieldType::Enum, true),
            Some(DBR_TIME_INT)
        );
        // Default (labels) → DBR_TIME_STRING.
        assert_eq!(
            enum_cli_readback_dbr(DbFieldType::Enum, false),
            Some(DBR_TIME_STRING)
        );
        // Non-ENUM fields are never substituted here (caller keeps native).
        for t in [
            DbFieldType::String,
            DbFieldType::Short,
            DbFieldType::Float,
            DbFieldType::Double,
            DbFieldType::Char,
            DbFieldType::Long,
        ] {
            assert_eq!(enum_cli_readback_dbr(t, true), None, "{t:?} -n");
            assert_eq!(enum_cli_readback_dbr(t, false), None, "{t:?} default");
        }
    }

    // The unified subscribe-time chain, by invariant boundary:
    // EnumReadback {Native, Label, Numeric} × float-substitution × native
    // fallback, mirroring C `if (ENUM) … else if (float …) … else native`.
    #[test]
    fn subscription_readback_chain_precedence() {
        // ENUM + Label (camonitor default) wins even when float_as_string is
        // also set (C tests the ENUM case before the float `else if`).
        assert_eq!(
            subscription_readback_dbr(DbFieldType::Enum, EnumReadback::Label, true),
            DBR_TIME_STRING
        );
        // ENUM + Numeric (`camonitor -n`) → DBR_TIME_INT (numeric index),
        // regardless of float_as_string (ENUM is not a float kind). C
        // `camonitor.c:158` `if (enumAsNr) ppv->dbrType = DBR_TIME_INT` — an
        // ENUM is never left on the native DBR_TIME_ENUM type under `-n`.
        assert_eq!(
            subscription_readback_dbr(DbFieldType::Enum, EnumReadback::Numeric, true),
            DBR_TIME_INT
        );
        // ENUM + Native (the plain library/gateway subscribe) keeps the
        // native ENUM TIME type — NOT substituted to INT/STRING — even when
        // float_as_string is set. This is the library contract the bool
        // `enum_as_string=false` conflated with `-n`: a sum type keeps
        // Native distinct from Numeric.
        assert_eq!(
            subscription_readback_dbr(DbFieldType::Enum, EnumReadback::Native, true),
            DbFieldType::Enum.time_dbr_type()
        );
        // FLOAT/DOUBLE under `-s` → DBR_TIME_STRING (ENUM mode is Native, so
        // it does not pre-empt the float substitution).
        assert_eq!(
            subscription_readback_dbr(DbFieldType::Float, EnumReadback::Native, true),
            DBR_TIME_STRING
        );
        assert_eq!(
            subscription_readback_dbr(DbFieldType::Double, EnumReadback::Native, true),
            DBR_TIME_STRING
        );
        // FLOAT without `-s` → native TIME type (no substitution).
        assert_eq!(
            subscription_readback_dbr(DbFieldType::Double, EnumReadback::Native, false),
            DbFieldType::Double.time_dbr_type()
        );
        // Non-float, non-enum native type is untouched by any ENUM mode —
        // Label/Numeric only substitute ENUM fields.
        assert_eq!(
            subscription_readback_dbr(DbFieldType::Long, EnumReadback::Label, true),
            DbFieldType::Long.time_dbr_type()
        );
        assert_eq!(
            subscription_readback_dbr(DbFieldType::Long, EnumReadback::Numeric, false),
            DbFieldType::Long.time_dbr_type()
        );
    }
}

#[cfg(all(test, unix))]
mod expand_shell_vars_tests {
    use super::*;
    use std::os::unix::ffi::OsStrExt;

    #[test]
    fn a_value_is_spliced_in_as_bytes() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let key = "EPICS_RS_TEST_SHELL_VAR_BYTES";
        // SAFETY: the only other thread is libtest's, waiting for this test.
        unsafe { own_process::set_in_own_process(key, std::ffi::OsStr::from_bytes(b"\xffb")) };
        let out = expand_shell_vars(format!("é:${{{key}}}:$({key})").as_bytes());
        assert_eq!(out, b"\xc3\xa9:\xffb:\xffb");
    }

    #[test]
    fn a_non_utf8_name_and_variable_name_expand_as_bytes() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let key = std::ffi::OsStr::from_bytes(b"EPICS_RS_TEST_SHELL_VAR_\xff");
        // SAFETY: the only other thread is libtest's, waiting for this test.
        unsafe { own_process::set_in_own_process(key, "v") };
        let out = expand_shell_vars(b"a\xfe:${EPICS_RS_TEST_SHELL_VAR_\xff}");
        assert_eq!(out, b"a\xfe:v");
    }
}

#[cfg(test)]
mod fitted_tests {
    use super::{DbFieldType, EpicsValue, NativePut};

    /// The type and value `value` goes as, `None` when it is refused.
    fn sent(value: EpicsValue, native: DbFieldType) -> Option<(DbFieldType, EpicsValue)> {
        match NativePut::fitted(&value, native).ok()? {
            NativePut::Value(as_type, value) => Some((as_type, value.into_owned())),
            NativePut::ByStates(_) => unreachable!("a number waits for no state"),
        }
    }

    /// 70000 to a LONG channel, whose field may be a USHORT, is in range too.
    #[test]
    fn an_integer_goes_in_the_ca_type_up_to_its_limits_and_is_refused_past_them() {
        for (native, least, largest) in [
            (DbFieldType::Char, -255, 255),
            (DbFieldType::Short, -0x8000, 0x7fff),
            (DbFieldType::Enum, -0xffff, 0xffff),
            (DbFieldType::Long, i32::MIN.into(), i32::MAX.into()),
        ] {
            for (end, out) in [(least, -1), (largest, 1)] {
                let end: i64 = end;
                let as_sent = Some((native, EpicsValue::Int64(end).convert_to(native)));
                assert_eq!(sent(EpicsValue::Int64(end), native), as_sent, "{end}");
                let real = end as f64 + 0.9 * out as f64;
                assert_eq!(sent(EpicsValue::Double(real), native), as_sent, "{real}");

                let past = end + out;
                let array = EpicsValue::Int64Array(vec![0, past, 0].into());
                for refused in [
                    EpicsValue::Int64(past),
                    EpicsValue::Double(past as f64),
                    array,
                ] {
                    assert_eq!(sent(refused, native), None, "{native:?} {past}");
                }
            }
            for v in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                assert_eq!(sent(EpicsValue::Double(v), native), None, "{native:?} {v}");
            }
        }
    }

    #[test]
    fn an_integer_goes_to_a_double_channel_as_the_nearest_double() {
        const TWO_53: i64 = 1 << 53;
        let native = DbFieldType::Double;
        let two_53 = TWO_53 as f64;
        let two_63 = -(i64::MIN as f64);
        for (n, nearest) in [
            (0xffff_ffff, 4_294_967_295.0),
            (TWO_53 - 1, two_53 - 1.0),
            (TWO_53, two_53),
            (TWO_53 + 1, two_53),
            (TWO_53 + 2, two_53 + 2.0),
            (i64::MAX, two_63),
        ] {
            for (n, nearest) in [(n, nearest), (-n, -nearest)] {
                let as_sent = Some((native, EpicsValue::Double(nearest)));
                assert_eq!(sent(EpicsValue::Int64(n), native), as_sent, "{n}");
                let array = EpicsValue::Int64Array(vec![-1, n, 0].into());
                let as_sent = EpicsValue::DoubleArray(vec![-1.0, nearest, 0.0].into());
                assert_eq!(sent(array, native), Some((native, as_sent)), "[{n}]");
            }
        }
        let least = sent(EpicsValue::Int64(i64::MIN), native);
        assert_eq!(least, Some((native, EpicsValue::Double(-two_63))));
        let largest = sent(EpicsValue::UInt64(u64::MAX), native);
        assert_eq!(largest, Some((native, EpicsValue::Double(2.0 * two_63))));
        let array = sent(EpicsValue::UInt64Array(vec![u64::MAX, 0].into()), native);
        let as_sent = EpicsValue::DoubleArray(vec![2.0 * two_63, 0.0].into());
        assert_eq!(array, Some((native, as_sent)));
    }

    #[test]
    fn a_float_channel_takes_what_a_float_rounds() {
        let native = DbFieldType::Float;
        let max = f64::from(f32::MAX);
        for (v, as_f32) in [(max, f32::MAX), (-max, -f32::MAX), (1e-46, 0.0)] {
            let as_sent = Some((native, EpicsValue::Float(as_f32)));
            assert_eq!(sent(EpicsValue::Double(v), native), as_sent, "{v}");
        }
        assert_eq!(sent(EpicsValue::Double(3.5e38), native), None);
        let infinite = sent(EpicsValue::Double(f64::INFINITY), native);
        assert_eq!(infinite, Some((native, EpicsValue::Float(f32::INFINITY))));
    }
}

#[cfg(test)]
mod ignore_servers_tests {
    use super::*;

    #[test]
    fn empty_when_unset() {
        if own_process::rerun_with_env(&[("EPICS_RS_CLIENT_IGNORE", None)]) {
            return;
        }
        assert!(epics_rs_client_ignore().is_empty());
    }

    #[test]
    fn parses_ip_literals() {
        if own_process::rerun_with_env(&[("EPICS_RS_CLIENT_IGNORE", "10.0.0.1 192.168.1.42")]) {
            return;
        }
        let v = epics_rs_client_ignore();
        assert_eq!(v.len(), 2);
        assert!(v.contains(&Ipv4Addr::new(10, 0, 0, 1)));
        assert!(v.contains(&Ipv4Addr::new(192, 168, 1, 42)));
    }

    #[test]
    fn strips_port_suffix() {
        if own_process::rerun_with_env(&[("EPICS_RS_CLIENT_IGNORE", "10.0.0.1:5064")]) {
            return;
        }
        let v = epics_rs_client_ignore();
        assert_eq!(v.len(), 1);
        assert_eq!(v[0], Ipv4Addr::new(10, 0, 0, 1));
    }

    #[test]
    fn silently_drops_garbage_entries() {
        if own_process::rerun_with_env(&[(
            "EPICS_RS_CLIENT_IGNORE",
            "1.2.3.4 not-an-ip-or-host-that-resolves.invalid 5.6.7.8",
        )]) {
            return;
        }
        let v = epics_rs_client_ignore();
        // The middle entry must be dropped (DNS resolution fails for
        // `.invalid` TLD per RFC 6761 — every resolver returns NXDOMAIN).
        assert!(v.contains(&Ipv4Addr::new(1, 2, 3, 4)));
        assert!(v.contains(&Ipv4Addr::new(5, 6, 7, 8)));
        assert_eq!(v.len(), 2);
    }
}

// `tokio_backend`: `AddrEntry` is the UDP SEARCH destination type, compiled
// out on `exec_backend`.
#[cfg(all(test, tokio_backend))]
mod addr_entry_tests {
    use super::*;

    #[test]
    fn ip_literal_has_no_hostname() {
        let entry = AddrEntry::new(
            SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::new(10, 0, 0, 1), 5064)),
            None,
            5064,
        );
        assert!(entry.hostname.is_none());
    }

    #[test]
    fn a_literal_has_nothing_to_look_up() {
        let sock = SocketAddr::from(([10, 0, 0, 1], 5064));
        let mut entry = AddrEntry::new(sock, None, 5064);
        assert!(!entry.look_up());
        assert_eq!(entry.dial_addr().now_or_never(), Some(sock));
    }

    /// The name server's redial does not wait out a silent DNS server, and
    /// takes the answer that came after it stopped waiting.
    #[tokio::test(start_paused = true)]
    async fn a_dial_waits_a_bounded_time_for_its_host_name() {
        static DNS: HeldResolver = HeldResolver::new();
        let last = Ipv4Addr::new(192, 0, 2, 1);
        let moved = Ipv4Addr::new(192, 0, 2, 2);
        let mut entry = AddrEntry::host("ns", last, 5064, |_| DNS.resolve());

        assert_eq!(entry.dial_addr().await, SocketAddr::from((last, 5064)));
        assert_eq!(entry.dial_addr().await, SocketAddr::from((last, 5064)));
        DNS.wait_begun();
        assert_eq!(DNS.begun(), 1, "one name has one lookup at a time");

        DNS.answer(moved);
        std::future::poll_fn(|cx| entry.poll_lookup(cx)).await;
        assert_eq!(entry.sock, SocketAddr::from((moved, 5064)));
    }

    #[tokio::test]
    async fn a_failed_lookup_keeps_the_last_address() {
        let last = Ipv4Addr::new(192, 0, 2, 1);
        let mut entry = AddrEntry::host("ns", last, 5064, |_| {
            Err(std::io::ErrorKind::NotFound.into())
        });
        assert_eq!(entry.dial_addr().await, SocketAddr::from((last, 5064)));
        assert!(entry.look_up(), "the next dial looks it up again");
    }

    /// The redial of a name server waits for its host name.
    #[cfg(all(tokio_backend, target_os = "linux"))]
    #[test]
    fn a_lookup_runs_above_the_workers() {
        use epics_base_rs::runtime::task::{current_thread_id, ioc_runtime_builder, thread_by_id};
        fn band() -> u32 {
            let row = thread_by_id(current_thread_id());
            row.expect("the thread is listed").epics_priority()
        }
        let last = Ipv4Addr::new(192, 0, 2, 1);
        let mut entry = AddrEntry::host("ns", last, 5064, |_| Ok(band().into()));
        let rt = ioc_runtime_builder().worker_threads(1).build().unwrap();
        let dialled = rt.spawn(async move { (band(), entry.dial_addr().await) });
        let (workers, dialled) = rt.block_on(dialled).unwrap();
        let SocketAddr::V4(dialled) = dialled else {
            panic!("{dialled}");
        };
        let lookup = u32::from(*dialled.ip());
        assert!(lookup > workers, "at {lookup}, the workers at {workers}");
    }
}

/// C `MAX_UDP_SEND - sizeof(caHdr)` (`caProto.h:66` = 1024, minus the
/// 16-byte header): the largest `strlen(name) + 1` a search datagram can
/// carry, and the bound `nciu`'s constructor tests (`nciu.cpp:56`).
const MAX_CHANNEL_NAME_BYTES: usize = 1024 - 16;

/// Whether `ca_create_channel` takes `name`: not empty (`cac.cpp:523-525`)
/// and, with its NUL, within a search datagram's room (`nciu.cpp:53-58`).
/// C refuses either with ECA_BADSTR.
pub fn channel_name_is_creatable(name: &[u8]) -> bool {
    // C tests `strlen(name) + 1 > bound` because the NUL travels on the
    // wire with the name; the same bound without the NUL is `len < bound`.
    !name.is_empty() && name.len() < MAX_CHANNEL_NAME_BYTES
}

/// Apply PV-name expansion when `EPICS_CA_USE_SHELL_VARS=YES`. libca has no
/// such variable; the name stays the caller's bytes either way.
fn expand_pv_name(name: &[u8]) -> PvString {
    // Not an EPICS Base `ENV_PARAM` — it is in no `envDefs.h`, so there is no
    // compiled default and the caller owns the fallback (`getenv`-shaped).
    if epics_base_rs::runtime::env::get("EPICS_CA_USE_SHELL_VARS")
        .is_some_and(|v| v.eq_ignore_ascii_case("YES"))
    {
        expand_shell_vars(name).into()
    } else {
        name.into()
    }
}

/// Expand shell-style `${VAR}` and `$(VAR)` references in `bytes` against
/// the process environment. Unknown variables expand to the empty string.
/// Plain `$` and unmatched braces/parens are left intact. A value is
/// `getenv`'s bytes, spliced in unchecked.
fn expand_shell_vars(bytes: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'$' && i + 1 < bytes.len() {
            let close = match bytes[i + 1] {
                b'{' => Some(b'}'),
                b'(' => Some(b')'),
                _ => None,
            };
            if let Some(end) = close {
                if let Some(j) = bytes[i + 2..].iter().position(|&b| b == end) {
                    if let Some(value) = env_var_bytes(&bytes[i + 2..i + 2 + j]) {
                        out.extend_from_slice(&value);
                    }
                    i += 3 + j;
                    continue;
                }
            }
        }
        out.push(bytes[i]);
        i += 1;
    }
    out
}

/// `getenv` on a variable name given as bytes.
fn env_var_bytes(name: &[u8]) -> Option<Vec<u8>> {
    #[cfg(unix)]
    let name = <std::ffi::OsStr as std::os::unix::ffi::OsStrExt>::from_bytes(name);
    #[cfg(not(unix))]
    let name = std::str::from_utf8(name).ok()?;
    epics_base_rs::runtime::env::get(name).map(|v| v.into_encoded_bytes())
}

/// The variables a TLS build does not start plaintext with.
#[cfg(not(feature = "experimental-rust-tls"))]
fn no_tls_from_env() -> CaResult<()> {
    for var in [
        "EPICS_CA_TLS_ROOTS_FILE",
        "EPICS_CA_TLS_CLIENT_CERT",
        "EPICS_CA_TLS_CLIENT_KEY",
        "EPICS_CA_TLS_SERVER_NAME",
    ] {
        if epics_base_rs::runtime::env::get(var).is_some_and(|value| !value.is_empty()) {
            return Err(tls_setup_error(format!(
                "{var} is set, but this build has no TLS (cargo feature experimental-rust-tls)"
            )));
        }
    }
    Ok(())
}

fn tls_setup_error(why: impl std::fmt::Display) -> CaError {
    CaError::InvalidValue(format!("CA client TLS setup: {why}"))
}

/// The TLS `config` asks for, or an error where no circuit could be made
/// with it.
#[cfg(feature = "experimental-rust-tls")]
fn client_tls(
    config: &CaClientConfig,
) -> CaResult<Option<Arc<tokio_rustls::rustls::ClientConfig>>> {
    use crate::tls::TlsConfig;
    use tokio_rustls::rustls::pki_types::ServerName;

    let name = config.tls_server_name.as_deref().filter(|n| !n.is_empty());
    if let Some(name) = name {
        ServerName::try_from(name)
            .map_err(|e| tls_setup_error(format!("server name {name:?}: {e}")))?;
    }
    match (&config.tls, name) {
        (Some(TlsConfig::Client(tls)), _) => Ok(Some(tls.clone())),
        (Some(TlsConfig::Server(_)), _) => {
            Err(tls_setup_error("a server TlsConfig was given to a client"))
        }
        (None, Some(name)) => Err(tls_setup_error(format!(
            "server name {name:?} is set, but not the roots (EPICS_CA_TLS_ROOTS_FILE)"
        ))),
        (None, None) => Ok(None),
    }
}

/// Live SNI / cert-verification-name registry, shared between the
/// transport manager (reader, one [`SniOverrides::lookup`] per TLS
/// connect) and every nameserver [`AddrEntry::poll_lookup`] (writer,
/// one [`SniOverrides::record_resolution`] per successful re-resolve).
///
/// Two layers, one meaning each:
/// - `static_map` — operator-pinned `EPICS_CA_TLS_SNI_MAP` rows,
///   immutable for the client's lifetime (exact `ip:port` keys plus
///   `port == 0` wildcard rows).
/// - `nameservers` — hostname → *current* DNS resolution, one row per
///   `EPICS_CA_NAME_SERVERS` entry given by name. Keyed by hostname,
///   not by resolved address, so a nameserver that moves behind a
///   stable DNS name cannot leave a stale address key behind: the same
///   lookup that gives the redial its new address rewrites the row.
///   (Replaces the startup-frozen `SocketAddr`-keyed snapshot — the
///   epics-base#488 residual that lost a moved nameserver's SNI
///   override until client restart.)
#[cfg(feature = "experimental-rust-tls")]
#[derive(Debug, Default)]
pub(crate) struct SniOverrides {
    static_map: std::collections::HashMap<SocketAddr, String>,
    nameservers: parking_lot::Mutex<std::collections::HashMap<String, SocketAddr>>,
}

#[cfg(feature = "experimental-rust-tls")]
impl SniOverrides {
    fn new(
        static_map: std::collections::HashMap<SocketAddr, String>,
        nameservers: impl IntoIterator<Item = (String, SocketAddr)>,
    ) -> Self {
        Self {
            static_map,
            nameservers: parking_lot::Mutex::new(nameservers.into_iter().collect()),
        }
    }

    /// Resolve the SNI name for `addr`. Precedence is that of the
    /// snapshot map this replaces: exact `EPICS_CA_TLS_SNI_MAP` row,
    /// then a nameserver whose current resolution is `addr`, then the
    /// wildcard (`port == 0`) map row.
    pub(crate) fn lookup(&self, addr: SocketAddr) -> Option<String> {
        if let Some(h) = self.map_row(addr) {
            return Some(h.clone());
        }
        if let Some((host, _)) = self
            .nameservers
            .lock()
            .iter()
            .find(|(_, sock)| **sock == addr)
        {
            return Some(host.clone());
        }
        let mut any_port = addr;
        any_port.set_port(0);
        self.map_row(any_port).cloned()
    }

    /// The map row for `addr`: the one that names its scope, else the one
    /// that names none, which holds on every interface.
    fn map_row(&self, addr: SocketAddr) -> Option<&String> {
        self.static_map.get(&addr).or_else(|| {
            self.static_map
                .get(&SocketAddr::new(addr.ip(), addr.port()))
        })
    }

    fn record_resolution(&self, hostname: &str, sock: SocketAddr) {
        self.nameservers.lock().insert(hostname.to_string(), sock);
    }
}

/// Parse `EPICS_CA_TLS_SNI_MAP` — whitespace-separated `IP[:port]=hostname`
/// entries. Returns a vec of `(SocketAddr, hostname)` pairs ready to
/// merge into the per-server SNI override map.
///
/// The CA SEARCH wire protocol carries no hostname information, so a
/// UDP-discovered TLS IOC at e.g. `10.0.0.1:5064` cannot be reached
/// with a hostname-bound cert unless operators provide an explicit
/// IP→hostname mapping. This env (added April 2026) lets multi-IOC
/// TLS deployments work for both EPICS_CA_NAME_SERVERS-listed IOCs
/// and UDP-broadcast-discovered IOCs.
///
/// Entry syntax:
///
///   `10.0.0.1=ioc1.lab.example.com`               (any port)
///   `10.0.0.1:5064=ioc1.lab.example.com`          (specific port)
///   `192.168.1.10:5064=ioc.example.com 10.0.0.2=other.example.com`
///   `[fe80::1%eth0]:0=ioc.example.com`            (one interface, any port)
///
/// An IPv6 scope is an interface's index or its name, looked up as the
/// client starts.
///
/// Bad entries (missing `=`, unparseable IP) are silently skipped
/// with a tracing warn — start-time misconfiguration shouldn't kill
/// the client.
#[cfg(feature = "experimental-rust-tls")]
fn parse_tls_sni_map(list: &str) -> Vec<(SocketAddr, String)> {
    let mut out = Vec::new();
    for entry in list.split_whitespace() {
        let Some((addr_part, host)) = entry.split_once('=') else {
            tracing::warn!(entry = %entry,
                "EPICS_CA_TLS_SNI_MAP entry missing '=', skipping");
            continue;
        };
        if host.is_empty() {
            tracing::warn!(entry = %entry,
                "EPICS_CA_TLS_SNI_MAP entry has empty hostname, skipping");
            continue;
        }
        let addr = if addr_part.contains(':') {
            match parse_scoped_addr(addr_part) {
                Some(a) => a,
                None => {
                    tracing::warn!(entry = %entry,
                        "EPICS_CA_TLS_SNI_MAP entry has unparseable IP:port or no such interface, skipping");
                    continue;
                }
            }
        } else {
            // Bare IP — match any port via the wildcard port=0 form.
            // The transport manager's pick_sni() falls back to port-0
            // lookup when the exact (ip, port) isn't found.
            match addr_part.parse::<std::net::IpAddr>() {
                Ok(ip) => SocketAddr::new(ip, 0),
                Err(_) => {
                    tracing::warn!(entry = %entry,
                        "EPICS_CA_TLS_SNI_MAP entry has unparseable IP, skipping");
                    continue;
                }
            }
        };
        out.push((addr, host.to_string()));
    }
    out
}

/// `ip:port`, where an IPv6 scope may also be an interface's name, which
/// `SocketAddr` does not parse.
#[cfg(feature = "experimental-rust-tls")]
fn parse_scoped_addr(text: &str) -> Option<SocketAddr> {
    text.parse().ok().or_else(|| {
        let (ip, rest) = text.split_once('%')?;
        let (iface, port) = rest.rsplit_once("]:")?;
        let index = interface_index(iface)?;
        format!("{ip}%{index}]:{port}").parse().ok()
    })
}

#[cfg(feature = "experimental-rust-tls")]
fn interface_index(name: &str) -> Option<u32> {
    let name = std::ffi::CString::new(name).ok()?;
    // SAFETY: a NUL-terminated string that outlives the call.
    #[cfg(unix)]
    let index = unsafe { libc::if_nametoindex(name.as_ptr()) };
    // SAFETY: as above.
    #[cfg(windows)]
    let index = unsafe {
        windows_sys::Win32::NetworkManagement::IpHelper::if_nametoindex(name.as_ptr().cast())
    };
    (index != 0).then_some(index)
}

/// Parse `EPICS_CA_NAME_SERVERS` — whitespace-separated `host[:port]` entries
/// reachable over TCP. Returns each entry's resolved [`SocketAddr`] alongside
/// the operator-supplied hostname when one was given (None for raw-IP
/// entries). The hostname is later threaded into the TLS handshake as the
/// SNI / cert-verification name for that specific server, so multi-IOC TLS
/// deployments with hostname-bound certs work without a single global
/// `EPICS_CA_TLS_SERVER_NAME` override.
pub(crate) fn parse_nameserver_list() -> Vec<AddrEntry> {
    let Some(list) = epics_base_rs::runtime::env_table::EPICS_CA_NAME_SERVERS.get() else {
        return Vec::new();
    };
    // C `cac.cpp:259` defaults bare-hostname entries to
    // `_serverPort` (from `EPICS_CA_SERVER_PORT`, default 5064),
    // not the hardcoded protocol constant. Pre-fix Rust used
    // `CA_SERVER_PORT` (compile-time 5064) for the bare-hostname
    // branch, diverging from C when sites set
    // `EPICS_CA_SERVER_PORT=5066` to coexist with parallel C
    // deployments. The `host:port` branch already honours the
    // explicit port; only the bare-hostname default changes here.
    let default_server_port: u16 = epics_base_rs::runtime::net::ca_server_port();
    // C `cac.cpp:259` — the SAME tokenizer the client address list is built
    // with, which is why a bad token here is reported in exactly the same two
    // lines, naming this variable.
    // `AddrEntry`, not a bare `SocketAddr`: the hostname must survive to
    // the per-nameserver circuit so its redial path can re-resolve DNS
    // (the same Launchpad-#488 family `EPICS_CA_ADDR_LIST` already
    // handles via `AddrEntry::look_up`). The resolved port carries
    // over — explicit `host:port` entries keep it, bare hostnames got
    // `default_server_port` above.
    let out: Vec<AddrEntry> = crate::iocinf::add_addr_to_channel_access_address_list(
        &list,
        "EPICS_CA_NAME_SERVERS",
        default_server_port,
    )
    .into_iter()
    .map(|tok| AddrEntry::new(tok.sock, tok.hostname, tok.sock.port()))
    .collect();
    // C `cac.cpp:260`: `removeDuplicateAddresses ( &dest, &tmpList, 0 )` — the
    // name-server list is deduped by the SAME helper as `EPICS_CA_ADDR_LIST`,
    // and warns about what it drops for the same reason: a repeated entry
    // otherwise buys a second TCP circuit to that name server.
    crate::iocinf::remove_duplicate_addresses(out, |e| e.sock)
}

/// Parse `EPICS_RS_CLIENT_IGNORE` — whitespace-separated IPv4
/// literals or hostnames whose resolved addresses should be ignored
/// by the CA **client**.
///
/// ## Naming note (Rust extension — not C parity)
///
/// Earlier revisions of this function read
/// `EPICS_IOC_IGNORE_SERVERS`, the env var added by epics-base
/// commit `6efe2924` (2017). But that variable has a different
/// meaning in C — `src/ioc/db/dbServer.c::dbRegisterServer` reads
/// it on the **server** side and refuses to register a server
/// (`rsrv`, `qsrv`, …) whose **name** appears in the list. It is
/// not an IP / hostname list and it does not affect client
/// behaviour. Conflating the two broke C IOC startup scripts that
/// set `EPICS_IOC_IGNORE_SERVERS=rsrv` expecting the CA server to
/// stay disabled.
///
/// The Rust client-side quarantine feature is real and useful, just
/// not the same thing — so it now lives under `EPICS_RS_CLIENT_IGNORE`
/// (a Rust-only extension; no C counterpart). The C-parity
/// `EPICS_IOC_IGNORE_SERVERS` semantic (refuse-to-register on the
/// server side) is a separate, not-yet-implemented item — tracked in
/// the upstream-features backlog.
///
/// Returns an empty `Vec` when the env var is unset or contains only
/// unparseable entries. Reads at every call site so tests that mutate
/// the env see the updated list without a process restart.
pub(crate) fn epics_rs_client_ignore() -> Vec<Ipv4Addr> {
    let Some(list) = epics_base_rs::runtime::env::get_lossy("EPICS_RS_CLIENT_IGNORE") else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for entry in list.split_whitespace() {
        // Strip optional `:port` — the protocol uses one IP for the
        // entire IOC, so we filter on IP only.
        let host = entry.rsplit_once(':').map(|(h, _)| h).unwrap_or(entry);
        if let Ok(ip) = host.parse::<Ipv4Addr>() {
            out.push(ip);
            continue;
        }
        // Fall back to DNS so hostnames work the same as in
        // EPICS_CA_ADDR_LIST.
        use std::net::ToSocketAddrs;
        if let Ok(mut iter) = format!("{host}:0").to_socket_addrs() {
            if let Some(SocketAddr::V4(v4)) = iter.find(|sa: &SocketAddr| sa.is_ipv4()) {
                out.push(*v4.ip());
            } else {
                tracing::debug!(
                    target: "epics_ca_rs::client",
                    entry = %entry,
                    "EPICS_RS_CLIENT_IGNORE: dropped unresolvable entry"
                );
            }
        }
    }
    out
}

#[cfg(all(test, ca_beacon_monitor))]
mod beacon_arrival_routing_tests {
    use super::*;

    fn addr(s: &str) -> SocketAddr {
        s.parse().unwrap()
    }

    /// Common path: announced address matches an operational
    /// circuit exactly. Result is a single-element vec containing
    /// that address — port-only fallback is NOT consulted.
    #[test]
    fn exact_match_dominates() {
        let states = vec![
            (ChannelState::Connected, Some(addr("10.0.0.1:5064"))),
            (ChannelState::Connected, Some(addr("10.0.0.2:5064"))),
        ];
        let targets = beacon_arrival_targets(states, addr("10.0.0.1:5064"));
        assert_eq!(targets, vec![addr("10.0.0.1:5064")]);
    }

    /// INADDR_ANY beacon (e.g. `0.0.0.0:5064`) — exact-match is
    /// impossible, so we fall back to port-only across operational
    /// circuits. Both 10.0.0.1:5064 and 10.0.0.2:5064 should
    /// receive the notify.
    #[test]
    fn unspecified_addr_falls_back_to_port_match() {
        let states = vec![
            (ChannelState::Connected, Some(addr("10.0.0.1:5064"))),
            (ChannelState::Connected, Some(addr("10.0.0.2:5064"))),
            (ChannelState::Connected, Some(addr("10.0.0.3:6000"))),
        ];
        let mut targets = beacon_arrival_targets(states, addr("0.0.0.0:5064"));
        targets.sort();
        assert_eq!(
            targets,
            vec![addr("10.0.0.1:5064"), addr("10.0.0.2:5064")],
            ":6000 must NOT be a target for a :5064 beacon"
        );
    }

    /// Multi-homed IOC: beacon announces NIC A but the circuit was
    /// established via NIC B. Exact match misses, port-only
    /// fallback matches B's address.
    #[test]
    fn multi_homed_falls_back_to_port_match() {
        let states = vec![
            // Circuit was established via NIC B (10.0.0.2).
            (ChannelState::Connected, Some(addr("10.0.0.2:5064"))),
        ];
        // Beacon arrives via NIC A (10.0.0.1) — different IP, same port.
        let targets = beacon_arrival_targets(states, addr("10.0.0.1:5064"));
        assert_eq!(
            targets,
            vec![addr("10.0.0.2:5064")],
            "multi-homed IOC must be reachable via port-only fallback"
        );
    }

    /// Non-operational channels (Searching, Disconnected, etc.)
    /// never match — the watchdog only exists for operational
    /// circuits.
    #[test]
    fn non_operational_channels_do_not_match() {
        let states = vec![
            (ChannelState::Searching, Some(addr("10.0.0.1:5064"))),
            (ChannelState::Disconnected, Some(addr("10.0.0.2:5064"))),
        ];
        let targets = beacon_arrival_targets(states, addr("10.0.0.1:5064"));
        assert!(
            targets.is_empty(),
            "non-operational channels must not generate watchdog notifies"
        );
    }

    /// No matching circuit at all — empty vec, no spurious sends.
    #[test]
    fn no_match_returns_empty() {
        let states = vec![(ChannelState::Connected, Some(addr("10.0.0.1:5064")))];
        let targets = beacon_arrival_targets(states, addr("10.0.0.99:5065"));
        assert!(targets.is_empty());
    }

    /// Multiple circuits to the same exact address (rare but
    /// possible during state transitions) — `vec![beacon_addr]`
    /// is a single notify regardless. Transport's per-circuit
    /// keying handles dedup downstream.
    #[test]
    fn exact_match_emits_single_notify() {
        let states = vec![
            (ChannelState::Connected, Some(addr("10.0.0.1:5064"))),
            (ChannelState::Connected, Some(addr("10.0.0.1:5064"))),
        ];
        let targets = beacon_arrival_targets(states, addr("10.0.0.1:5064"));
        assert_eq!(targets, vec![addr("10.0.0.1:5064")]);
    }
}

#[cfg(test)]
mod ioc_connection_count_tests {
    use super::*;

    fn addr(s: &str) -> SocketAddr {
        s.parse().unwrap()
    }

    /// The defect this fix closes: two channels to the SAME IOC at
    /// DIFFERENT CA priorities are two virtual circuits in libca
    /// (`caServerID` keys on `(addr, priority)`), so the count must be 2.
    /// Address-only dedup reported 1.
    #[test]
    fn two_priorities_to_one_ioc_count_as_two_circuits() {
        let states = vec![
            (ChannelState::Connected, Some(addr("10.0.0.1:5064")), 0u8),
            (ChannelState::Connected, Some(addr("10.0.0.1:5064")), 1u8),
        ];
        assert_eq!(operational_circuit_count(states), 2);
    }

    /// Same `(addr, priority)` shared by many channels is one circuit —
    /// channels multiplex onto a circuit, the count is circuit-level.
    #[test]
    fn many_channels_one_circuit_count_as_one() {
        let states = vec![
            (ChannelState::Connected, Some(addr("10.0.0.1:5064")), 0u8),
            (ChannelState::Connected, Some(addr("10.0.0.1:5064")), 0u8),
            (ChannelState::Connected, Some(addr("10.0.0.1:5064")), 0u8),
        ];
        assert_eq!(operational_circuit_count(states), 1);
    }

    /// Distinct server addresses at the same priority are distinct
    /// circuits.
    #[test]
    fn distinct_addresses_count_separately() {
        let states = vec![
            (ChannelState::Connected, Some(addr("10.0.0.1:5064")), 0u8),
            (ChannelState::Connected, Some(addr("10.0.0.2:5064")), 0u8),
        ];
        assert_eq!(operational_circuit_count(states), 2);
    }

    /// Non-operational channels hold no live circuit and are excluded.
    #[test]
    fn non_operational_channels_excluded() {
        let states = vec![
            (ChannelState::Searching, Some(addr("10.0.0.1:5064")), 0u8),
            (ChannelState::Disconnected, Some(addr("10.0.0.2:5064")), 1u8),
        ];
        assert_eq!(operational_circuit_count(states), 0);
    }

    /// An operational channel that has not yet bound a server address
    /// contributes no circuit.
    #[test]
    fn missing_server_addr_excluded() {
        let states = vec![(ChannelState::Connected, None, 0u8)];
        assert_eq!(operational_circuit_count(states), 0);
    }
}

#[cfg(test)]
mod tls_sni_config_tests {
    #[cfg(feature = "experimental-rust-tls")]
    use super::*;

    /// `tls_server_name` defaults to `None` and accepts `Some(...)` so
    /// callers can pin the SNI / cert-hostname-verification name when
    /// the server cert is hostname-bound.
    #[cfg(feature = "experimental-rust-tls")]
    #[test]
    fn tls_server_name_round_trip() {
        let mut cfg = CaClientConfig::default();
        assert!(cfg.tls_server_name.is_none(), "default must be None");
        cfg.tls_server_name = Some("ioc.example.com".into());
        assert_eq!(cfg.tls_server_name.as_deref(), Some("ioc.example.com"));
    }

    /// epics-base#488 residual: the SNI row must follow the hostname,
    /// not the address it resolved to at startup. `poll_lookup` — the
    /// one place a tracked hostname gets a new address — rewrites the row, so
    /// a TLS circuit to the moved nameserver's new address still gets
    /// its hostname and the stale address stops matching.
    #[cfg(feature = "experimental-rust-tls")]
    #[epics_macros_rs::epics_test]
    async fn a_moved_nameserver_keeps_its_sni_override() {
        let stale: SocketAddr = "192.0.2.1:5064".parse().unwrap();
        let sni = std::sync::Arc::new(SniOverrides::new(
            std::collections::HashMap::new(),
            [("localhost".to_string(), stale)],
        ));
        assert_eq!(sni.lookup(stale).as_deref(), Some("localhost"));

        // The nameserver task's redial path: refresh through the entry.
        let mut entry = AddrEntry::new(stale, Some("localhost".into()), 5064).with_sni(sni.clone());
        let fresh = entry.dial_addr().await;
        assert_ne!(fresh, stale, "precondition: the resolution moved");
        assert_eq!(sni.lookup(fresh).as_deref(), Some("localhost"));
        assert_eq!(
            sni.lookup(stale),
            None,
            "hostname-keyed row must not leave the startup address behind"
        );
    }

    /// Precedence of the snapshot map this registry replaces: exact
    /// static row, then live nameserver binding, then wildcard row.
    #[cfg(feature = "experimental-rust-tls")]
    #[test]
    fn static_sni_rows_win_and_wildcard_comes_last() {
        let pinned: SocketAddr = "10.0.0.1:5064".parse().unwrap();
        let sni = SniOverrides::new(
            [
                (pinned, "pin.example.com".to_string()),
                (
                    "10.0.0.1:0".parse().unwrap(),
                    "wild.example.com".to_string(),
                ),
            ]
            .into(),
            [("ns.example.com".to_string(), pinned)],
        );
        // Exact static row beats the nameserver binding for the same addr.
        assert_eq!(sni.lookup(pinned).as_deref(), Some("pin.example.com"));
        // No exact row, no binding at this port → wildcard row.
        assert_eq!(
            sni.lookup("10.0.0.1:5065".parse().unwrap()).as_deref(),
            Some("wild.example.com")
        );
        assert_eq!(sni.lookup("10.0.0.2:5064".parse().unwrap()), None);
    }

    #[cfg(feature = "experimental-rust-tls")]
    fn sni_map(list: &str) -> SniOverrides {
        SniOverrides::new(parse_tls_sni_map(list).into_iter().collect(), [])
    }

    /// A row that names a scope holds on that interface alone, at its port
    /// or at any; one that names none holds on every interface, after it.
    #[cfg(feature = "experimental-rust-tls")]
    #[test]
    fn an_sni_row_holds_in_the_scope_it_names() {
        let name = |map: &SniOverrides, addr: &str| map.lookup(addr.parse().unwrap());

        for row in ["[fe80::1%2]:0=two", "[fe80::1%2]:5064=two"] {
            let map = sni_map(row);
            assert_eq!(name(&map, "[fe80::1%2]:5064").as_deref(), Some("two"));
            assert_eq!(name(&map, "[fe80::1%3]:5064"), None, "{row}");
            assert_eq!(name(&map, "[fe80::1]:5064"), None, "{row}");
        }
        for port in [0, 5064] {
            let map = sni_map(&format!("[fe80::1]:{port}=any [fe80::1%2]:{port}=two"));
            assert_eq!(name(&map, "[fe80::1%2]:5064").as_deref(), Some("two"));
            assert_eq!(name(&map, "[fe80::1%3]:5064").as_deref(), Some("any"));
            assert_eq!(name(&map, "[fe80::1]:5064").as_deref(), Some("any"));
        }
    }

    /// A scope given as an interface's name is that interface's index.
    #[cfg(all(unix, feature = "experimental-rust-tls"))]
    #[test]
    fn an_sni_row_names_its_scope_by_interface() {
        let (lo, index) = ["lo", "lo0"]
            .into_iter()
            .find_map(|lo| Some((lo, interface_index(lo)?)))
            .expect("a loopback interface");
        let at = |scope: u32| format!("[fe80::1%{scope}]:5064").parse().unwrap();

        for port in [0, 5064] {
            let map = sni_map(&format!("[fe80::1%{lo}]:{port}=here"));
            assert_eq!(map.lookup(at(index)).as_deref(), Some("here"));
            assert_eq!(map.lookup(at(index + 1)), None);
        }
        let bad = "[fe80::1%no-such-if]:0=a [fe80::1%]:0=b [fe80::1%lo:0=c [fe80::1%lo]=d";
        assert_eq!(parse_tls_sni_map(bad), []);
    }
}

#[cfg(test)]
mod waiter_drain_tests {
    use super::*;
    use std::collections::HashSet;
    use tokio::sync::oneshot;

    /// A disconnect must wake every blocked read/write future whose cid
    /// is in the provided set with `Err(CaError::Disconnected)`, through
    /// their circuit's table. This is the wake path that SERVER_DISCONN
    /// (cmd 27) and bulk TcpClosed both rely on so a blocked
    /// `caget`/`caput` future surfaces the disconnect instead of stalling
    /// on its outer timeout.
    #[tokio::test(flavor = "current_thread")]
    async fn drain_wakes_matching_cid_only() {
        let in_flight = types::InFlightOps::new();
        let io = types::CircuitIo::new();

        // ioid 1001 / 1002 belong to cid=42 (will be disconnected).
        // ioid 2001 / 2002 belong to cid=99 (must survive).
        let (rtx_42, rrx_42) = oneshot::channel();
        let (rtx_99, rrx_99) = oneshot::channel();
        let (wtx_42, wrx_42) = oneshot::channel();
        let (wtx_99, wrx_99) = oneshot::channel();
        io.insert_read(
            1001,
            types::ReadWaiter::OneShot {
                cid: 42,
                mode: types::ReadReplyMode::Raw,
                reply_tx: rtx_42,
            },
        );
        io.insert_read(
            2001,
            types::ReadWaiter::OneShot {
                cid: 99,
                mode: types::ReadReplyMode::Raw,
                reply_tx: rtx_99,
            },
        );
        io.insert_write(1002, 42, wtx_42);
        io.insert_write(2002, 99, wtx_99);
        // A recovery re-read of each channel's subscription: cid=42's is
        // never answered and leaves with the channel.
        let sub_42 = io.register_sub_update(&in_flight, 42, 1).unwrap();
        let sub_99 = io.register_sub_update(&in_flight, 99, 2).unwrap();

        let mut affected = HashSet::new();
        affected.insert(42u32);
        io.fail_io_of(&affected, FencePoint::none());
        assert_eq!(io.pending_sub_updates(), vec![sub_99]);
        assert_ne!(sub_42, sub_99);

        // cid=42 waiters: ioids removed from maps + Senders fired with Disconnected.
        assert!(!io.pending_reads().contains(&1001));
        assert!(!io.pending_writes().contains(&1002));
        assert!(matches!(
            rrx_42.await.expect("answered").settle().await,
            Err(CaError::Disconnected)
        ));
        assert!(matches!(
            wrx_42.await.expect("answered").settle().await,
            Err(CaError::Disconnected)
        ));

        // cid=99 waiters: untouched.
        assert!(io.pending_reads().contains(&2001));
        assert!(io.pending_writes().contains(&2002));
        // Drop the registries to release Senders so the rx awaits don't hang.
        drop(in_flight);
        drop(io);
        assert!(rrx_99.await.is_err()); // sender dropped
        assert!(wrx_99.await.is_err());
    }

    #[tokio::test(flavor = "current_thread")]
    async fn drain_with_empty_cid_set_is_noop() {
        let io = types::CircuitIo::new();
        let (rtx, rrx) = oneshot::channel();
        let (wtx, wrx) = oneshot::channel();
        io.insert_read(
            10,
            types::ReadWaiter::OneShot {
                cid: 1,
                mode: types::ReadReplyMode::Raw,
                reply_tx: rtx,
            },
        );
        io.insert_write(20, 2, wtx);

        let affected: HashSet<u32> = HashSet::new();
        io.fail_io_of(&affected, FencePoint::none());

        assert!(io.pending_reads().contains(&10));
        assert!(io.pending_writes().contains(&20));
        // Drop the table so the rx awaits don't hang in CI.
        drop(io);
        assert!(rrx.await.is_err());
        assert!(wrx.await.is_err());
    }

    /// The response-vs-disconnect race must NOT produce a spurious
    /// `Disconnected` error after the response was already delivered:
    /// the read loop's claim and the disconnect's drain both take the
    /// entry out of the circuit's table, and whichever runs second finds
    /// nothing.
    #[tokio::test(flavor = "current_thread")]
    async fn response_arrives_before_disconnect_drain() {
        let io = types::CircuitIo::new();
        let (rtx, rrx) = oneshot::channel();
        io.insert_read(
            100,
            types::ReadWaiter::OneShot {
                cid: 7,
                mode: types::ReadReplyMode::Raw,
                reply_tx: rtx,
            },
        );

        // Transport delivers the response first.
        if let Some(types::ReadClaim::Get(_, tx)) = io.claim_read(100) {
            let _ = tx.send(types::Answer::local(Ok(types::ReadReply::Raw {
                data_type: 6,
                count: 1,
                data: vec![1, 0, 0, 0],
            })));
        }

        // Disconnect runs immediately after — should find nothing
        // and leave the receiver's Ok intact.
        let mut affected = HashSet::new();
        affected.insert(7u32);
        io.fail_io_of(&affected, FencePoint::none());
        io.close(FencePoint::none());

        let result = rrx.await.expect("oneshot still alive").settle().await;
        assert!(matches!(
            result,
            Ok(types::ReadReply::Raw {
                data_type: 6,
                count: 1,
                ..
            })
        ));
    }

    /// Closing a circuit fails its pending gets, and a get that reaches
    /// the circuit after the close fails at once instead of waiting for a
    /// reply the dead circuit can never carry.
    #[epics_macros_rs::epics_test]
    async fn a_closed_circuit_fails_pending_and_later_gets() {
        let in_flight = types::InFlightOps::new();
        let io = types::CircuitIo::new();
        let (tx, pending) = oneshot::channel();
        io.register_read(
            &in_flight,
            types::ReadWaiter::OneShot {
                cid: 1,
                mode: types::ReadReplyMode::Raw,
                reply_tx: tx,
            },
        )
        .expect("an open circuit takes the get");

        io.close(FencePoint::none());
        assert!(matches!(
            pending.await.expect("answered").settle().await,
            Err(CaError::Disconnected)
        ));

        let (tx, _late) = oneshot::channel();
        let late = io.register_read(
            &in_flight,
            types::ReadWaiter::OneShot {
                cid: 1,
                mode: types::ReadReplyMode::Raw,
                reply_tx: tx,
            },
        );
        assert!(matches!(late, Err(types::Unregistered(_))));
        assert!(io.pending_reads().is_empty());
    }
}

#[cfg(test)]
mod typed_string_put_tests {
    use super::*;

    /// The typed string-put path (`CaChannel::put_string` /
    /// `put_string_nowait`) must put the value on the wire as
    /// `DBR_STRING` (DBR type code 0) regardless of the channel's
    /// native type, so the server resolves it (e.g. ENUM menu
    /// strings). This drives the shared `build_write_frame` builder
    /// the way `put_string_nowait` does and asserts the header field.
    #[test]
    fn put_string_frame_uses_dbr_string_type() {
        let payload = EpicsValue::String("Running".into()).to_bytes();
        let frame = CaChannel::build_write_frame(
            CA_PROTO_WRITE,
            /* sid */ 77,
            /* data_type — forced DBR_STRING */ 0,
            /* count */ 1,
            /* ioid */ None,
            payload,
            CA_MINOR_VERSION,
        )
        .expect("modern peer accepts the frame");
        let (hdr, _consumed) =
            CaHeader::from_bytes_extended(&frame).expect("frame header must parse");
        assert_eq!(hdr.cmmd, CA_PROTO_WRITE, "command must be CA_PROTO_WRITE");
        assert_eq!(
            hdr.data_type, 0,
            "typed string-put must wire DBR_STRING (0), not the native type"
        );
        assert_eq!(hdr.cid, 77, "sid echoed in cid field");
    }

    /// Contrast: a native-typed put of a non-string channel carries
    /// the native DBR type, NOT 0. Proves the string-put choice of 0
    /// is a deliberate override, not the default.
    #[test]
    fn native_typed_put_frame_keeps_native_type() {
        let payload = EpicsValue::Double(1.5).to_bytes();
        let native_double = DbFieldType::Double as u16; // 6
        let frame = CaChannel::build_write_frame(
            CA_PROTO_WRITE_NOTIFY,
            /* sid */ 5,
            native_double,
            /* count */ 1,
            /* ioid */ Some(42),
            payload,
            CA_MINOR_VERSION,
        )
        .expect("modern peer accepts the frame");
        let (hdr, _consumed) =
            CaHeader::from_bytes_extended(&frame).expect("frame header must parse");
        assert_eq!(hdr.data_type, native_double);
        assert_ne!(
            hdr.data_type, 0,
            "native Double put must not collapse to DBR_STRING"
        );
        assert_eq!(hdr.available, 42, "ioid echoed in available field");
    }

    /// The ENUM-waveform-by-name path (`put_string_array`) must wire a
    /// `DBR_STRING` array: data_type 0, count = element count, and a
    /// 40-byte-per-element payload, so the server resolves each menu
    /// string. Drives the same `build_write_frame` builder.
    #[test]
    fn put_string_array_frame_uses_dbr_string_type_and_count() {
        let values = [
            "Running".to_string(),
            "Stopped".to_string(),
            "Paused".to_string(),
        ];
        let payload =
            EpicsValue::StringArray(values.iter().map(|s| s.clone().into()).collect()).to_bytes();
        assert_eq!(
            payload.len(),
            values.len() * 40,
            "DBR_STRING array is 40 bytes per element"
        );
        let frame = CaChannel::build_write_frame(
            CA_PROTO_WRITE_NOTIFY,
            /* sid */ 9,
            /* data_type — forced DBR_STRING */ 0,
            /* count */ values.len() as u32,
            /* ioid */ Some(7),
            payload,
            CA_MINOR_VERSION,
        )
        .expect("modern peer accepts the frame");
        let (hdr, _consumed) =
            CaHeader::from_bytes_extended(&frame).expect("frame header must parse");
        assert_eq!(
            hdr.data_type, 0,
            "string-array put must wire DBR_STRING (0)"
        );
        assert_eq!(hdr.count, 3, "count must be the element count");
    }
}

#[cfg(test)]
mod user_data_tests {
    use super::*;

    // `async` only because `CaChannel::for_test` now reads the executor the
    // channel will spawn on; the `user_data` slot itself is synchronous.
    #[epics_macros_rs::epics_test]
    async fn set_get_downcast_clone_share_and_clear() {
        let (coord_tx, _rx) = mpsc::unbounded_channel();
        let ch = CaChannel::for_test(coord_tx);

        // Empty slot to start.
        assert!(ch.user_data::<u32>().is_none());

        // Store, then read back with the matching type.
        ch.set_user_data(Arc::new(42u32));
        assert_eq!(ch.user_data::<u32>().as_deref(), Some(&42u32));

        // A wrong-type downcast misses rather than panicking.
        assert!(ch.user_data::<String>().is_none());

        // Clones share the one slot (libca "one PUSER per chid").
        let ch2 = ch.clone();
        assert_eq!(ch2.user_data::<u32>().as_deref(), Some(&42u32));

        // Clear returns the previous contents and empties the shared slot.
        assert!(ch.clear_user_data().is_some());
        assert!(ch.user_data::<u32>().is_none());
        assert!(ch2.user_data::<u32>().is_none());
    }
}

#[cfg(test)]
mod wait_connected_tests {
    use super::*;
    use std::future::Future;
    use std::task::Poll;

    /// A callback that waits for its channel to connect would wait behind
    /// itself; it is refused at once, as libca's `ca_pend_io` is.
    #[epics_macros_rs::epics_test]
    async fn a_callback_waiting_for_a_channel_not_connected_is_refused_at_once() {
        let (coord_tx, _coord_rx) = mpsc::unbounded_channel();
        let ch = CaChannel::for_test(coord_tx);
        let (done, answered) = std::sync::mpsc::channel();
        callbacks::CallbackLane::inline().run(move || {
            let mut wait = std::pin::pin!(ch.wait_connected(fact_budget::FACT_BUDGET));
            let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
            let _ = done.send(wait.as_mut().poll(&mut cx));
        });
        assert!(matches!(
            answered.recv().unwrap(),
            Poll::Ready(Err(CaError::ServerError(
                epics_base_rs::error::eca::ECA_EVDISALLOW
            )))
        ));
    }
}

#[cfg(test)]
mod monitor_pause_tests {
    use super::*;
    use epics_base_rs::server::snapshot::Snapshot;
    use epics_base_rs::types::EpicsValue;
    use std::time::{Duration, SystemTime};

    fn snap(v: i32) -> Snapshot {
        Snapshot::new(EpicsValue::Long(v), 0, 0, SystemTime::now())
    }

    /// A′ end-to-end recv-side gate:
    /// 1. pre-pause channel backlog is delivered even while paused (3a);
    /// 2. a value arriving during pause is held — `recv` blocks (2a);
    /// 3. `resume` releases the held latest, in order after the backlog.
    #[epics_macros_rs::epics_test]
    async fn pause_holds_value_resume_releases_after_backlog() {
        let (tx, queue) = subscription::MonitorQueue::pair(4);
        let (coord_tx, _coord_rx) = mpsc::unbounded_channel();
        let mut handle = MonitorHandle {
            subid: 1,
            queue,
            channel: CaChannel::for_test(coord_tx.clone()),
            coord_tx,
        };

        // Pre-pause backlog: value 1 already in the FIFO.
        assert!(matches!(
            tx.value(snap(1)),
            subscription::MonitorDeliveryOutcome::Delivered
        ));

        handle.pause();

        // A value arrives DURING pause → producer holds it in the `gated`
        // cell.
        assert!(matches!(
            tx.value(snap(2)),
            subscription::MonitorDeliveryOutcome::Slotted
        ));

        // (3a) The pre-pause backlog is still delivered while paused.
        let v1 = epics_base_rs::runtime::task::timeout(Duration::from_millis(200), handle.recv())
            .await
            .expect("backlog should deliver promptly")
            .expect("Some")
            .expect("Ok");
        assert_eq!(v1.value, EpicsValue::Long(1), "pre-pause backlog (1)");

        // (2a) The held value (2) must NOT be delivered while paused.
        // Everything `recv` does before it can park is synchronous — one
        // locked take of the (now empty) FIFO and the cells, which by I3
        // has no `gated` branch to read — so ONE poll reaches
        // the `notified()` park, and `Pending` is the observation itself: a
        // leak would have completed this very poll with value 2. No real
        // time is involved, so there is no window for a slow machine to
        // widen or a fast producer to slip through, which is what the
        // 150 ms drain this replaces was really measuring.
        let mut held = std::pin::pin!(handle.recv());
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        assert!(
            std::future::Future::poll(held.as_mut(), &mut cx).is_pending(),
            "held value must stay withheld while paused (recv-side gate)"
        );

        // resume → the held latest is released. Driven through the
        // producer end's queue because `handle` is mutably borrowed by
        // the parked `recv` above; `MonitorHandle::resume` is exactly this
        // `set_paused(false)` call. Awaiting the SAME future is what makes
        // the release observable: `set_paused` notifies the `Notified` that
        // poll registered, so the next poll returns the value with no wait.
        tx.queue().set_paused(false);
        let v2 = held.await.expect("Some").expect("Ok");
        assert_eq!(v2.value, EpicsValue::Long(2), "held latest after resume");
    }

    /// a configured queue smaller than MIN_MONITOR_QUEUE_SIZE is
    /// clamped up so a lone subscription's full channel can still reach
    /// the threshold and trip EVENTS_OFF (slot overflow is out of flow
    /// control, so an unclamped small queue would coalesce forever).
    #[test]
    fn monitor_queue_clamped_to_min_size() {
        // Below threshold → clamped up.
        assert_eq!(resolve_monitor_queue_size(Some(5)), MIN_MONITOR_QUEUE_SIZE);
        assert_eq!(resolve_monitor_queue_size(Some(9)), MIN_MONITOR_QUEUE_SIZE);
        // At/above threshold → unchanged.
        assert_eq!(
            resolve_monitor_queue_size(Some(MIN_MONITOR_QUEUE_SIZE)),
            MIN_MONITOR_QUEUE_SIZE
        );
        assert_eq!(resolve_monitor_queue_size(Some(1000)), 1000);
        // Unset → default 256 (well above the threshold).
        assert_eq!(resolve_monitor_queue_size(None), 256);
    }

    /// A′ error policy end-to-end: an error arriving during pause is
    /// delivered immediately (bypasses the gate), without waiting for
    /// resume.
    #[epics_macros_rs::epics_test]
    async fn pause_does_not_hide_errors() {
        let (tx, queue) = subscription::MonitorQueue::pair(4);
        let (coord_tx, _coord_rx) = mpsc::unbounded_channel();
        let mut handle = MonitorHandle {
            subid: 1,
            queue,
            channel: CaChannel::for_test(coord_tx.clone()),
            coord_tx,
        };

        handle.pause();

        // An error reaches the FIFO (errors bypass pause; they do not go
        // through the value-only gate).
        assert!(matches!(
            tx.error(CaError::Disconnected),
            subscription::MonitorDeliveryOutcome::Delivered
        ));

        let got = epics_base_rs::runtime::task::timeout(Duration::from_millis(200), handle.recv())
            .await
            .expect("error must deliver while paused")
            .expect("Some");
        assert!(
            matches!(got, Err(CaError::Disconnected)),
            "the disconnect must bypass pause"
        );
    }
}

/// The search a channel's registration schedules, which its replies follow.
#[cfg(test)]
async fn first_search(search_rx: &mut mpsc::UnboundedReceiver<SearchRequest>) {
    assert!(matches!(
        search_rx.recv().await,
        Some(SearchRequest::Schedule {
            reason: SearchReason::Initial,
            ..
        })
    ));
}

#[cfg(all(test, tokio_backend))]
mod receive_watchdog_delay_tests {
    //! `ca_receive_watchdog_delay` answers from the receive watchdog of the
    //! channel's own circuit, and has no answer (C `-DBL_MAX`) off one.
    use super::*;

    #[tokio::test(flavor = "current_thread")]
    async fn the_delay_is_the_time_left_on_the_channels_circuit() {
        let addr: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let (coord_tx, coord_rx) = mpsc::unbounded_channel();
        let (found_tx, found_rx) = mpsc::unbounded_channel();
        let (event_tx, event_rx) = mpsc::unbounded_channel();
        let (search_tx, mut search_rx) = mpsc::unbounded_channel();
        let (transport_tx, mut commands) = mpsc::unbounded_channel();
        #[cfg(ca_beacon_monitor)]
        let (beacon_ctrl_tx, _beacon_ctrl_rx) = mpsc::unbounded_channel();
        let _coordinator = tokio::spawn(run_coordinator(
            coord_rx,
            found_rx,
            event_rx,
            search_tx,
            transport_tx,
            types::InFlightOps::new(),
            types::IdAllocator::new(),
            subscription::Begun::default(),
            Arc::new(dashmap::DashMap::new()),
            Arc::new(CaDiagnostics::default()),
            types::CaExceptionSlot::default(),
            Arc::new(dashmap::DashMap::new()),
            callbacks::CallbackThread::inline(),
            #[cfg(ca_beacon_monitor)]
            beacon_ctrl_tx,
        ));
        let ch = CaChannel::for_test(coord_tx.clone());
        let (conn_tx, mut conn_rx) =
            state::ConnEvents::new(16, 256, callbacks::CallbackLane::inline());
        coord_tx
            .send(CoordRequest::RegisterChannel {
                cid: ch.cid,
                pv_name: "WD:PV".into(),
                priority: 0,
                search: SearchReason::Initial,
                pass: None,
                conn_tx,
            })
            .unwrap();
        first_search(&mut search_rx).await;
        assert_eq!(ch.receive_watchdog_delay().await, None, "not connected");

        found_tx
            .send(SearchResponse::Found {
                cid: ch.cid,
                server_addr: addr,
                set_up: types::ReplySetUp::CURRENT,
            })
            .unwrap();
        assert!(matches!(
            commands.recv().await,
            Some(TransportCommand::CreateChannel { .. })
        ));
        let circuit = types::CircuitIo::new();
        event_tx
            .send(TransportEvent::ChannelCreated(Box::new(
                types::ChannelCreated {
                    cid: ch.cid,
                    sid: Some(9),
                    native_type: DbFieldType::Double,
                    element_count: 1,
                    access: AccessRights::from_u32(3),
                    server_addr: addr,
                    priority: 0,
                    writer: DirectServerWriter::new(mpsc::unbounded_channel().0, circuit.clone()),
                    claim: None,
                    applied: types::applying().0,
                },
            )))
            .unwrap();
        while conn_rx.recv().await.expect("connection events") != ConnectionEvent::Connected {}

        let left = Duration::from_secs(7);
        circuit.show_watchdog(Some(epics_base_rs::runtime::task::deadline_from_now(left)));
        let delay = ch
            .receive_watchdog_delay()
            .await
            .expect("an armed watchdog");
        assert!(
            delay <= left && delay > left - Duration::from_secs(1),
            "{delay:?}"
        );
        circuit.show_watchdog(None);
        assert_eq!(ch.receive_watchdog_delay().await, None, "cancelled");

        circuit.show_watchdog(Some(epics_base_rs::runtime::task::deadline_from_now(left)));
        event_tx
            .send(TransportEvent::TcpClosed {
                server_addr: addr,
                priority: 0,
                circuit: transport::close::Owner::forged(circuit),
            })
            .unwrap();
        while conn_rx.recv().await.expect("connection events") != ConnectionEvent::Disconnected {}
        assert_eq!(ch.receive_watchdog_delay().await, None, "disconnected");
    }
}

#[cfg(test)]
mod disconnect_transition_tests {
    //! R8-17 / R8-20: the three paths that take a channel out of the
    //! connected set — TCP close, `CA_PROTO_SERVER_DISCONN`, echo timeout —
    //! all run the same transition in C, because all three converge on
    //! `nciu::unresponsiveCircuitNotify` (`nciu.cpp:161-182`):
    //! `disconnectAllIO` → no-rights → `disconnectNotify` →
    //! `accessRightsNotify(noRights)`. Rust hand-rolled it three times and
    //! only the echo-timeout path reset the access rights. These tests pin
    //! the invariant on the owner, once per path.
    use super::*;
    use epics_base_rs::runtime::sync::broadcast;
    use tokio::sync::oneshot;

    fn addr() -> SocketAddr {
        "127.0.0.1:5064".parse().unwrap()
    }

    /// A Connected channel holding read+write rights — the pre-condition
    /// that makes the missing no-rights transition observable.
    fn connected_channel(
        cid: u32,
        priority: u8,
    ) -> (ChannelInner, broadcast::Receiver<ConnectionEvent>) {
        let (conn_tx, _) = state::ConnEvents::new(16, 256, callbacks::CallbackLane::inline());
        let mut ch = ChannelInner {
            cid,
            pv_name: format!("TEST:PV{cid}").into(),
            priority,
            link: Link::connected(DbFieldType::Double, types::CircuitIo::new()),
            sid: 7,
            last_native: Some(DbFieldType::Double),
            element_count: 1,
            server_addr: Some(addr()),
            access_rights: AccessRights {
                read: true,
                write: true,
            },
            conn_tx,
            connections: 0,
            last_connected_at: None,
        };
        // Its receivers hold the connect, so a disconnect is an edge.
        ch.announce_connected(&ChannelSnapshots::default(), None);
        let conn_rx = ch.conn_tx.view().subscribe();
        (ch, conn_rx)
    }

    /// A refused create leaves a channel that never connected searching, and
    /// one that has connected before disconnected.
    #[test]
    fn a_refused_create_is_disconnected_only_for_a_channel_that_connected() {
        let snapshots = ChannelSnapshots::default();
        let (search_tx, _search_rx) = mpsc::unbounded_channel();
        for (connected_before, after) in [
            (false, ChannelState::Searching),
            (true, ChannelState::Disconnected),
        ] {
            let (mut ch, _conn_rx) = connected_channel(42, 0);
            let circuit = types::CircuitIo::new();
            ch.link = Link::Connecting(circuit.clone());
            ch.last_connected_at = connected_before.then(std::time::Instant::now);
            let mut channels = Channels::from([(42u32, ch)]);
            handle_create_ch_fail(&mut channels, &search_tx, 42, &circuit, &snapshots);
            assert_eq!(
                channels[&42].state(),
                after,
                "connected before: {connected_before}"
            );
        }
    }

    fn drain_events(rx: &mut broadcast::Receiver<ConnectionEvent>) -> Vec<ConnectionEvent> {
        let mut out = Vec::new();
        while let Ok(ev) = rx.try_recv() {
            out.push(ev);
        }
        out
    }

    /// A plain write's server exception is raised only while its channel is
    /// open, and named by it: `cac::writeExcep` looks the echoed cid up and
    /// raises nothing when it misses (`cac.cpp:1050-1060`). Any other
    /// command's goes to `cac::defaultExcep`, which raises it whatever.
    #[epics_macros_rs::epics_test]
    async fn a_write_exception_is_raised_only_for_an_open_channel() {
        let raised: Arc<parking_lot::Mutex<Vec<Option<Vec<u8>>>>> = Arc::default();
        let sink = raised.clone();
        let slot = types::CaExceptionSlot::default();
        slot.replace(Arc::new(move |exc: &types::CaException| {
            sink.lock()
                .push(exc.pv_name.as_ref().map(|n| n.as_bytes().to_vec()));
        }));
        let gate = types::ExceptionGate::new(addr());
        let queue = callbacks::LaneQueue::new();
        let mut channels = Channels::new();
        channels.insert(42u32, connected_channel(42, 0).0);
        let exception = |op| types::CaException {
            kind: types::CaExceptionKind::ServerError,
            message: b"ctx".to_vec(),
            server_addr: Some(addr()),
            pv_name: None,
            status: Some(crate::protocol::ECA_PUTFAIL),
            op,
            data_type: None,
            count: None,
            source: types::ExceptionSite::NullFile,
        };

        let admit = || gate.admit().expect("within the circuit's bound").0;
        let open = exception(CaOp::Put);
        raise_server_exception(&channels, &slot, open, Some(42), admit(), &queue);
        let gone = exception(CaOp::Put);
        raise_server_exception(&channels, &slot, gone, Some(43), admit(), &queue);
        let other = exception(CaOp::Other);
        raise_server_exception(&channels, &slot, other, None, admit(), &queue);

        assert_eq!(*raised.lock(), [Some(b"TEST:PV42".to_vec()), None]);
    }

    /// R18-19: a circuit that dies with channels on it raises ECA_DISCONN on
    /// the global exception hook — C `cac::destroyIIU` (`cac.cpp:1236-1240`),
    /// gated on `iiu.channelCount()`. Pre-fix the circuit-gone path dispatched
    /// no exception at all, so a handler installed the way C library users do
    /// it (to log IOC loss) saw nothing. An empty circuit raises nothing, same
    /// gate as C.
    #[tokio::test(flavor = "current_thread")]
    async fn r18_19_circuit_death_raises_eca_disconn() {
        for (channels_on_circuit, want) in [(1usize, 1usize), (0, 0)] {
            let mut channels = Channels::new();
            if channels_on_circuit > 0 {
                let (ch, _rx) = connected_channel(42, 0);
                channels.insert(42u32, ch);
            }
            let mut subscriptions = SubscriptionRegistry::new(subscription::Begun::default());
            let (search_tx, _search_rx) = mpsc::unbounded_channel();
            let diag = CaDiagnostics::default();
            let snapshots: ChannelSnapshots = Arc::new(dashmap::DashMap::new());

            let raised: Arc<parking_lot::Mutex<Vec<(u32, Vec<u8>, types::ExceptionSite)>>> =
                Arc::new(parking_lot::Mutex::new(Vec::new()));
            let sink = raised.clone();
            let slot = types::CaExceptionSlot::default();
            slot.replace(Arc::new(move |exc: &types::CaException| {
                sink.lock()
                    .push((exc.status.unwrap_or(0), exc.message.clone(), exc.source));
            }));
            // The close names the circuit the channel is on.
            let circuit = channels
                .get(&42)
                .and_then(|ch| ch.link.circuit().cloned())
                .unwrap_or_else(types::CircuitIo::new);

            handle_disconnect(
                &mut channels,
                &mut subscriptions,
                &search_tx,
                (addr(), 0),
                &circuit,
                &diag,
                &snapshots,
                &slot,
            );

            let got = raised.lock().clone();
            assert_eq!(
                got.len(),
                want,
                "channels on circuit = {channels_on_circuit}: C gates the \
                 genLocalExcep on `iiu.channelCount()`"
            );
            if let Some((status, ctx, source)) = got.first() {
                assert_eq!(*status, crate::protocol::ECA_DISCONN);
                // Context is the circuit's name of its server, not a
                // port-invented sentence; `Source File:` is present because
                // `genLocalExcep` always passes `__FILE__`/`__LINE__`.
                assert_eq!(*ctx, circuit.host.get());
                assert_eq!(*source, types::LIBCA_CIRCUIT_DISCONNECT_SITE);
            }
        }
    }

    /// TCP circuit close (C `tcpiiu::disconnectAllChannels`,
    /// `tcpiiu.cpp:1848-1854`): the channel must drop to no-rights and the
    /// subscriber must see `AccessRightsChanged { false, false }` after
    /// `Disconnected`. Pre-fix the cached rights stayed read+write until
    /// reconnect and no rights event was emitted at all.
    #[tokio::test(flavor = "current_thread")]
    async fn r8_17_tcp_close_drops_the_channel_to_no_rights() {
        let mut channels = Channels::new();
        let (ch, mut conn_rx) = connected_channel(42, 0);
        let circuit = ch.link.circuit().cloned().expect("connected");
        channels.insert(42u32, ch);
        let mut subscriptions = SubscriptionRegistry::new(subscription::Begun::default());
        let (search_tx, _search_rx) = mpsc::unbounded_channel();
        let diag = CaDiagnostics::default();
        let snapshots: ChannelSnapshots = Arc::new(dashmap::DashMap::new());

        handle_disconnect(
            &mut channels,
            &mut subscriptions,
            &search_tx,
            (addr(), 0),
            &circuit,
            &diag,
            &snapshots,
            &types::CaExceptionSlot::default(),
        );

        let ch = channels.get(&42).expect("channel stays registered");
        assert_eq!(ch.state(), ChannelState::Disconnected);
        assert!(
            !ch.access_rights.read && !ch.access_rights.write,
            "C `setServerAddressUnknown` clears both permits on circuit close"
        );
        assert_eq!(
            drain_events(&mut conn_rx),
            vec![
                ConnectionEvent::Disconnected,
                ConnectionEvent::AccessRightsChanged {
                    read: false,
                    write: false
                },
            ],
            "C fires disconnectNotify then accessRightsNotify(noRights)"
        );
    }

    /// A lost circuit's channels go back to search in the order they were
    /// made, whether each was connected or its create was still unanswered.
    #[test]
    fn a_lost_circuits_channels_search_again_in_the_order_they_were_made() {
        for connecting in [
            |_: u32| false,
            |cid: u32| cid.is_multiple_of(3),
            |_: u32| true,
        ] {
            let circuit = types::CircuitIo::new();
            let mut channels = Channels::new();
            for cid in (1..=60u32).rev() {
                let (mut ch, _conn_rx) = connected_channel(cid, 0);
                ch.link = if connecting(cid) {
                    Link::Connecting(circuit.clone())
                } else {
                    Link::connected(DbFieldType::Double, circuit.clone())
                };
                channels.insert(cid, ch);
            }
            let (search_tx, mut search_rx) = mpsc::unbounded_channel();

            handle_disconnect(
                &mut channels,
                &mut SubscriptionRegistry::new(subscription::Begun::default()),
                &search_tx,
                (addr(), 0),
                &circuit,
                &CaDiagnostics::default(),
                &ChannelSnapshots::default(),
                &types::CaExceptionSlot::default(),
            );

            let searched: Vec<u32> = std::iter::from_fn(|| search_rx.try_recv().ok())
                .map(|request| match request {
                    SearchRequest::Schedule { cid, .. } => cid,
                    _ => panic!("a lost circuit only schedules searches"),
                })
                .collect();
            assert_eq!(searched, (1..=60).collect::<Vec<_>>());
        }
    }

    /// C `cac::destroyIIU` acts on the dying tcpiiu itself
    /// (`cac.cpp:1232-1263`), and a server carries one circuit per priority:
    /// A's close must leave B's channels, its creates and IO, and the
    /// exception hook alone.
    #[test]
    fn a_close_of_a_leaves_the_servers_other_priority_alone() {
        let a = types::CircuitIo::new();
        let b = types::CircuitIo::new();
        let mut channels = Channels::new();
        let (mut on_b, _rx_b) = connected_channel(42, 1);
        on_b.link = Link::connected(DbFieldType::Double, b.clone());
        channels.insert(42u32, on_b);
        let (mut creating, _rx_c) = connected_channel(43, 1);
        creating.link = Link::Connecting(b.clone());
        channels.insert(43u32, creating);
        let (tx, mut rx) = oneshot::channel();
        b.register_read(
            &types::InFlightOps::new(),
            ReadWaiter::OneShot {
                cid: 42,
                mode: ReadReplyMode::Plain,
                reply_tx: tx,
            },
        )
        .unwrap();
        let raised = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let sink = raised.clone();
        let slot = types::CaExceptionSlot::default();
        slot.replace(Arc::new(move |_: &types::CaException| {
            sink.fetch_add(1, Ordering::Relaxed);
        }));
        let mut subscriptions = SubscriptionRegistry::new(subscription::Begun::default());
        let (search_tx, _search_rx) = mpsc::unbounded_channel();
        let snapshots: ChannelSnapshots = Arc::new(dashmap::DashMap::new());

        handle_disconnect(
            &mut channels,
            &mut subscriptions,
            &search_tx,
            (addr(), 0),
            &a,
            &CaDiagnostics::default(),
            &snapshots,
            &slot,
        );

        assert!(
            matches!(rx.try_recv(), Err(oneshot::error::TryRecvError::Empty)),
            "A's close failed a get pending on B"
        );
        assert_eq!(channels[&42].state(), ChannelState::Connected);
        assert!(channels[&43].link.awaits_reply_on(&b));
        assert_eq!(raised.load(Ordering::Relaxed), 0, "spurious ECA_DISCONN");
    }

    /// A's read pump and its close owner feed one event queue, and retiring A
    /// does not stop a pump mid-dispatch, so A's CREATE_CHAN reply can be
    /// read after A's close sent the channel back to search. It must
    /// not connect the channel on dead A, where no later close of A would
    /// find it; the channel connects once, on B.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_create_reply_read_after_its_circuits_close_connects_nothing() {
        let (coord_tx, coord_rx) = mpsc::unbounded_channel();
        let (found_tx, found_rx) = mpsc::unbounded_channel();
        let (event_tx, event_rx) = mpsc::unbounded_channel();
        let (search_tx, mut search_rx) = mpsc::unbounded_channel();
        let (transport_tx, mut commands) = mpsc::unbounded_channel();
        let snapshots: ChannelSnapshots = Arc::new(dashmap::DashMap::new());
        #[cfg(ca_beacon_monitor)]
        let (beacon_ctrl_tx, _beacon_ctrl_rx) = mpsc::unbounded_channel();
        let _coordinator = tokio::spawn(run_coordinator(
            coord_rx,
            found_rx,
            event_rx,
            search_tx,
            transport_tx,
            types::InFlightOps::new(),
            types::IdAllocator::new(),
            subscription::Begun::default(),
            snapshots.clone(),
            Arc::new(CaDiagnostics::default()),
            types::CaExceptionSlot::default(),
            Arc::new(dashmap::DashMap::new()),
            callbacks::CallbackThread::inline(),
            #[cfg(ca_beacon_monitor)]
            beacon_ctrl_tx,
        ));
        let (conn_tx, mut conn_rx) =
            state::ConnEvents::new(16, 256, callbacks::CallbackLane::inline());
        coord_tx
            .send(CoordRequest::RegisterChannel {
                cid: 1,
                pv_name: "XR:PV".into(),
                priority: 0,
                search: SearchReason::Initial,
                pass: None,
                conn_tx,
            })
            .unwrap();
        first_search(&mut search_rx).await;
        found_tx
            .send(SearchResponse::Found {
                cid: 1,
                server_addr: addr(),
                set_up: types::ReplySetUp::CURRENT,
            })
            .unwrap();
        assert!(matches!(
            commands.recv().await,
            Some(TransportCommand::CreateChannel { .. })
        ));

        let created = |io: &Arc<CircuitIo>| {
            TransportEvent::ChannelCreated(Box::new(types::ChannelCreated {
                cid: 1,
                sid: Some(9),
                native_type: DbFieldType::Double,
                element_count: 1,
                access: AccessRights::from_u32(3),
                server_addr: addr(),
                priority: 0,
                writer: DirectServerWriter::new(mpsc::unbounded_channel().0, io.clone()),
                claim: None,
                applied: types::applying().0,
            }))
        };
        let a = types::CircuitIo::new();
        let b = types::CircuitIo::new();
        event_tx
            .send(TransportEvent::CreateQueued {
                cid: 1,
                circuit: a.clone(),
            })
            .unwrap();
        event_tx
            .send(TransportEvent::TcpClosed {
                server_addr: addr(),
                priority: 0,
                circuit: transport::close::Owner::forged(a.clone()),
            })
            .unwrap();
        event_tx.send(created(&a)).unwrap();
        while !matches!(
            search_rx.recv().await,
            Some(SearchRequest::Schedule {
                cid: 1,
                reason: SearchReason::Reconnect,
                ..
            })
        ) {}
        found_tx
            .send(SearchResponse::Found {
                cid: 1,
                server_addr: addr(),
                set_up: types::ReplySetUp::CURRENT,
            })
            .unwrap();
        assert!(matches!(
            commands.recv().await,
            Some(TransportCommand::CreateChannel { .. })
        ));
        event_tx
            .send(TransportEvent::CreateQueued {
                cid: 1,
                circuit: b.clone(),
            })
            .unwrap();
        event_tx.send(created(&b)).unwrap();

        // The queue is handled in order: once the channel is on B, A's reply
        // has been handled too.
        while !snapshots
            .get(&1)
            .is_some_and(|s| Arc::ptr_eq(&s.writer.io, &b))
        {
            tokio::task::yield_now().await;
        }
        let connects = drain_events(&mut conn_rx)
            .into_iter()
            .filter(|ev| *ev == ConnectionEvent::Connected)
            .count();
        assert_eq!(
            connects, 1,
            "A's late CREATE_CHAN reply connected the channel"
        );
    }

    /// `CA_PROTO_SERVER_DISCONN` (C `cac::disconnectChannel`,
    /// `cac.cpp:1183-1193`) runs the identical transition, scoped to one
    /// cid — and must not touch a sibling channel on the same circuit.
    #[tokio::test(flavor = "current_thread")]
    async fn r8_17_server_disconnect_drops_only_that_channel_to_no_rights() {
        let mut channels = Channels::new();
        let (ch, mut conn_rx) = connected_channel(42, 0);
        let (mut other, mut other_rx) = connected_channel(43, 0);
        let io = ch.link.circuit().unwrap().clone();
        other.link = Link::connected(DbFieldType::Double, io.clone());
        channels.insert(42u32, ch);
        channels.insert(43u32, other);
        let mut subscriptions = SubscriptionRegistry::new(subscription::Begun::default());
        let snapshots: ChannelSnapshots = Arc::new(dashmap::DashMap::new());
        let (search_tx, mut search_rx) = mpsc::unbounded_channel();
        let exception_slot: types::CaExceptionSlot = Default::default();

        handle_server_disconnect(
            &mut channels,
            &mut subscriptions,
            &search_tx,
            42,
            addr(),
            &io,
            &snapshots,
            &exception_slot,
        );
        assert!(
            matches!(
                search_rx.try_recv(),
                Ok(SearchRequest::Schedule { cid: 42, .. })
            ),
            "SERVER_DISCONN re-searches the retired channel"
        );

        let ch = channels.get(&42).unwrap();
        assert_eq!(ch.state(), ChannelState::Disconnected);
        assert!(
            !ch.access_rights.read && !ch.access_rights.write,
            "SERVER_DISCONN must reset access rights (C disconnectChannel)"
        );
        assert_eq!(
            drain_events(&mut conn_rx),
            vec![
                ConnectionEvent::Disconnected,
                ConnectionEvent::AccessRightsChanged {
                    read: false,
                    write: false
                },
            ]
        );

        let other = channels.get(&43).unwrap();
        assert_eq!(other.state(), ChannelState::Connected);
        assert!(
            other.access_rights.read && other.access_rights.write,
            "a sibling cid on the same circuit is untouched"
        );
        assert!(drain_events(&mut other_rx).is_empty());
    }

    /// R18-18: the echo-timeout path keeps its own *internal* terminal state
    /// (`Unresponsive` selects the re-subscribe-on-the-live-socket recovery),
    /// but the application sees the ordinary `Disconnected`: C's
    /// `nciu::unresponsiveCircuitNotify` (`nciu.cpp:170`) calls the same
    /// `disconnectNotify()` — `CA_OP_CONN_DOWN` — as a socket close.
    #[tokio::test(flavor = "current_thread")]
    async fn r18_18_unresponsive_is_a_disconnect_for_the_application() {
        let mut channels = Channels::new();
        let (ch, mut conn_rx) = connected_channel(42, 0);
        channels.insert(42u32, ch);
        let mut subscriptions = SubscriptionRegistry::new(subscription::Begun::default());
        let snapshots: ChannelSnapshots = Arc::new(dashmap::DashMap::new());

        disconnect_channels(
            &mut channels,
            &mut subscriptions,
            &snapshots,
            &callbacks::CallbackLane::inline(),
            DisconnectKind::Unresponsive,
            |ch| ch.state() == ChannelState::Connected,
        );

        let ch = channels.get(&42).unwrap();
        assert_eq!(ch.state(), ChannelState::Unresponsive);
        assert!(
            ch.access_rights.read && ch.access_rights.write,
            "an unresponsive channel keeps its permits (no setServerAddressUnknown)"
        );
        assert_eq!(
            drain_events(&mut conn_rx),
            vec![
                ConnectionEvent::Disconnected,
                ConnectionEvent::AccessRightsChanged {
                    read: false,
                    write: false
                },
            ]
        );
    }

    /// R8-20: the IO failures must be delivered BEFORE the connection
    /// event. C `nciu::unresponsiveCircuitNotify` (`nciu.cpp:168-170`) calls
    /// `disconnectAllIO` and only then `disconnectNotify`, so an application
    /// reacting to "channel down" never finds an IO of that channel still
    /// pending.
    ///
    /// Observing the order: both consumers park on their channels before the
    /// transition runs, and the transition runs on the `block_on` future of a
    /// `current_thread` runtime — so the two wakes land on the scheduler's
    /// injection queue in send order and the tasks run in that order. The
    /// recorded sequence is therefore the send sequence.
    #[tokio::test(flavor = "current_thread")]
    async fn r8_20_io_failures_are_delivered_before_the_disconnect_event() {
        let mut channels = Channels::new();
        let (ch, mut conn_rx) = connected_channel(42, 0);
        channels.insert(42u32, ch);
        let mut subscriptions = SubscriptionRegistry::new(subscription::Begun::default());
        let snapshots: ChannelSnapshots = Arc::new(dashmap::DashMap::new());

        let (rtx, rrx) = oneshot::channel();
        // The get sits in the table of the circuit the channel is on.
        let circuit = channels[&42].link.circuit().expect("connected").clone();
        circuit.insert_read(
            1,
            types::ReadWaiter::OneShot {
                cid: 42,
                mode: types::ReadReplyMode::Raw,
                reply_tx: rtx,
            },
        );

        let order: Arc<std::sync::Mutex<Vec<&'static str>>> =
            Arc::new(std::sync::Mutex::new(Vec::new()));

        let io_order = order.clone();
        let io_task = tokio::spawn(async move {
            let got = rrx.await.expect("read waiter must be woken").settle().await;
            assert!(matches!(got, Err(CaError::Disconnected)));
            io_order.lock().unwrap().push("io");
        });
        let conn_order = order.clone();
        let conn_task = tokio::spawn(async move {
            let ev = conn_rx.recv().await.expect("connection event");
            assert_eq!(ev, ConnectionEvent::Disconnected);
            conn_order.lock().unwrap().push("conn");
        });

        // Let both consumers park on their awaits.
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        assert!(
            order.lock().unwrap().is_empty(),
            "nothing may be delivered before the transition runs"
        );

        disconnect_channels(
            &mut channels,
            &mut subscriptions,
            &snapshots,
            &callbacks::CallbackLane::inline(),
            DisconnectKind::CircuitGone,
            |ch| ch.cid == 42,
        );

        io_task.await.unwrap();
        conn_task.await.unwrap();
        assert_eq!(
            *order.lock().unwrap(),
            vec!["io", "conn"],
            "C fails the channel's pending IOs (disconnectAllIO) before it \
             signals the disconnect (disconnectNotify)"
        );
    }

    /// Pending IOs still fail with `Disconnected` on every path through the
    /// owner — the fan-out must not be lost in the refactor.
    #[tokio::test(flavor = "current_thread")]
    async fn owner_fails_pending_ios_on_every_path() {
        for kind in [DisconnectKind::CircuitGone, DisconnectKind::Unresponsive] {
            let mut channels = Channels::new();
            let (ch, _rx) = connected_channel(42, 0);
            channels.insert(42u32, ch);
            let mut subscriptions = SubscriptionRegistry::new(subscription::Begun::default());
            let snapshots: ChannelSnapshots = Arc::new(dashmap::DashMap::new());

            let (rtx, rrx) = oneshot::channel();
            let (wtx, wrx) = oneshot::channel();
            let circuit = channels[&42].link.circuit().expect("connected").clone();
            circuit.insert_read(
                1,
                types::ReadWaiter::OneShot {
                    cid: 42,
                    mode: types::ReadReplyMode::Raw,
                    reply_tx: rtx,
                },
            );
            circuit.insert_write(2, 42, wtx);

            disconnect_channels(
                &mut channels,
                &mut subscriptions,
                &snapshots,
                &callbacks::CallbackLane::inline(),
                kind,
                |ch| ch.cid == 42,
            );

            assert!(
                matches!(
                    rrx.await.expect("answered").settle().await,
                    Err(CaError::Disconnected)
                ),
                "{kind:?}: pending read must fail with Disconnected"
            );
            assert!(
                matches!(
                    wrx.await.expect("answered").settle().await,
                    Err(CaError::Disconnected)
                ),
                "{kind:?}: pending write must fail with Disconnected"
            );
        }
    }
}

// Host/tokio-only, as `transport.rs`'s `read_loop_tests` are: these compress
// minutes of waiting with `start_paused`, which moves tokio's clock and not
// the exec backend's `std::time` one.
#[cfg(all(test, tokio_backend))]
mod deadline_tests {
    //! Every awaitable get or put carries its caller's bound; the callback
    //! forms (`ca_array_get_callback`, `ca_array_put_callback`) and the sync
    //! group's ops have none and end on the answer or a disconnect. A
    //! dropped get or put withdraws its waiter.
    use super::*;
    use epics_base_rs::runtime::task;
    use std::collections::HashSet;

    const DBR_TIME_DOUBLE: u16 = 20;

    /// A connected DOUBLE channel on a live circuit whose frames go to the
    /// returned receiver and are never answered unless the test answers
    /// them.
    fn connected() -> (CaChannel, mpsc::UnboundedReceiver<Vec<u8>>) {
        let (coord_tx, _coord_rx) = mpsc::unbounded_channel();
        let ch = CaChannel::for_test(coord_tx);
        let (write_tx, frames) = mpsc::unbounded_channel();
        ch.snapshots.insert(
            ch.cid,
            ChannelSnapshotPublic {
                sid: 1,
                native_type: DbFieldType::Double,
                element_count: 1,
                server_addr: "127.0.0.1:5064".parse().unwrap(),
                access_rights: AccessRights::from_u32(3),
                state: ChannelState::Connected,
                connection: NonZeroU64::new(1),
                writer: DirectServerWriter::new(write_tx, types::CircuitIo::new()),
                server_minor: 13,
            },
        );
        (ch, frames)
    }

    /// The circuit the channel's requests go out on.
    fn circuit(ch: &CaChannel) -> Arc<types::CircuitIo> {
        ch.with_snapshot(|s| Ok(s.writer.io.clone()))
            .expect("a circuit")
    }

    /// The command of the next frame sent, if any.
    fn next_command(frames: &mut mpsc::UnboundedReceiver<Vec<u8>>) -> Option<u16> {
        let frame = frames.try_recv().ok()?;
        Some(u16::from_be_bytes([frame[0], frame[1]]))
    }

    /// The one waiter's reply sender, taken as the read loop takes it.
    fn take_waiter(ch: &CaChannel) -> ReadReplyTx {
        let io = circuit(ch);
        let ioid = io.pending_reads().into_iter().next().expect("a waiter");
        match io.take_read(ioid).expect("the waiter") {
            ReadWaiter::OneShot { reply_tx, .. } => reply_tx,
            _ => panic!("a one-shot get"),
        }
    }

    const AN_HOUR: Duration = Duration::from_secs(3600);

    const BOUND: Duration = Duration::from_secs(2);

    /// Each ends `Timeout` at its bound, not at an hour, and leaves no waiter.
    #[tokio::test(start_paused = true)]
    async fn every_awaitable_get_ends_at_its_bound() {
        async fn ends<T: std::fmt::Debug>(
            ch: &CaChannel,
            what: &str,
            get: impl std::future::Future<Output = CaResult<T>>,
        ) {
            let got = task::timeout(AN_HOUR, get).await;
            assert!(matches!(got, Ok(Err(CaError::Timeout))), "{what}: {got:?}");
            assert!(
                circuit(ch).pending_reads().is_empty(),
                "{what} left its waiter"
            );
        }
        let (ch, _rx) = connected();
        ends(&ch, "get_with_timeout", ch.get_with_timeout(BOUND)).await;
        ends(
            &ch,
            "get_with_timeout_count",
            ch.get_with_timeout_count(BOUND, 1),
        )
        .await;
        ends(
            &ch,
            "get_with_metadata",
            ch.get_with_metadata(DbrClass::Time, BOUND),
        )
        .await;
        ends(
            &ch,
            "get_with_metadata_count",
            ch.get_with_metadata_count(DbrClass::Time, 1, BOUND),
        )
        .await;
        ends(
            &ch,
            "get_with_dbr_type",
            ch.get_with_dbr_type(DBR_TIME_DOUBLE, 1, BOUND),
        )
        .await;
        let many = task::timeout(
            AN_HOUR,
            CaChannel::get_many_with_timeout(std::slice::from_ref(&ch), BOUND),
        )
        .await
        .expect("get_many_with_timeout ended");
        assert!(matches!(many[..], [Err(CaError::Timeout)]), "{many:?}");
        assert!(
            circuit(&ch).pending_reads().is_empty(),
            "get_many_with_timeout left its waiter"
        );
    }

    /// A get that reaches its circuit after the circuit's IO failed — the
    /// race with a disconnect whose drain already ran — fails at once
    /// instead of waiting for an answer the dead circuit cannot carry.
    #[tokio::test(start_paused = true)]
    async fn a_get_racing_a_disconnect_fails_instead_of_timing_out() {
        let (ch, _frames) = connected();
        circuit(&ch).close(FencePoint::none());
        let got = task::timeout(BOUND, ch.get_with_timeout(AN_HOUR)).await;
        assert!(matches!(got, Ok(Err(CaError::Disconnected))), "{got:?}");
        let many = task::timeout(
            BOUND,
            CaChannel::get_many_with_timeout(std::slice::from_ref(&ch), AN_HOUR),
        )
        .await
        .expect("get_many_with_timeout ended");
        assert!(matches!(many[..], [Err(CaError::Disconnected)]), "{many:?}");
    }

    /// One circuit's send backlog holds up only its own reads: a read on a
    /// free circuit is sent and answered while a congested circuit's wait
    /// outlasts the bound, and only the congested read ends `Timeout`, unsent.
    #[tokio::test(start_paused = true)]
    async fn a_congested_circuit_holds_up_only_its_own_reads_in_get_many() {
        let (congested, mut congested_frames) = connected();
        congested
            .with_snapshot(|s| {
                s.writer
                    .send_frame(vec![0; types::SEND_BACKLOG_WAIT_ABOVE + 1])
            })
            .expect("the backlog");
        congested_frames.try_recv().expect("the backlog");
        let (free, mut free_frames) = connected();

        let channels = [congested.clone(), free.clone()];
        let many =
            tokio::spawn(async move { CaChannel::get_many_with_timeout(&channels, BOUND).await });
        let sent = task::timeout(AN_HOUR, free_frames.recv()).await;
        assert!(
            matches!(sent, Ok(Some(_))),
            "the free circuit's read is sent before the bound"
        );
        let reply = ReadReply::Plain {
            dbr_type: DbFieldType::Double,
            value: EpicsValue::Double(4.5),
        };
        assert!(
            take_waiter(&free)
                .send(types::Answer::local(Ok(reply)))
                .is_ok(),
            "the free read waits for its answer"
        );
        let got = many.await.expect("get_many_with_timeout ran");
        assert!(matches!(got[0], Err(CaError::Timeout)), "{got:?}");
        assert!(
            matches!(&got[1], Ok((DbFieldType::Double, EpicsValue::Double(v))) if *v == 4.5),
            "{got:?}"
        );
        assert!(
            congested_frames.try_recv().is_err(),
            "the congested read is never sent"
        );
        assert!(circuit(&congested).pending_reads().is_empty());
    }

    /// `get_many_with_timeout` of `ch` alone, answered `value` once sent.
    async fn get_one_answered(
        ch: &CaChannel,
        frames: &mut mpsc::UnboundedReceiver<Vec<u8>>,
        value: f64,
    ) -> Vec<CaResult<(DbFieldType, EpicsValue)>> {
        let chans = [ch.clone()];
        let many =
            tokio::spawn(async move { CaChannel::get_many_with_timeout(&chans, BOUND).await });
        let sent = task::timeout(BOUND, frames.recv()).await;
        let Ok(Some(frame)) = sent else {
            panic!("the read is not sent: {sent:?}");
        };
        // Off the queue as the write loop hands it to the socket.
        circuit(ch).sent(frame.len());
        let ioid = u32::from_be_bytes(frame[12..16].try_into().unwrap());
        let reply = ReadReply::Plain {
            dbr_type: DbFieldType::Double,
            value: EpicsValue::Double(value),
        };
        match circuit(ch).claim_read(ioid) {
            Some(types::ReadClaim::Get(_, tx)) => {
                let _ = tx.send(types::Answer::local(Ok(reply)));
            }
            _ => panic!("an armed get"),
        }
        many.await.expect("get_many_with_timeout ran")
    }

    /// A disconnect that failed a channel's cached read leaves the channel's
    /// next `get_many_with_timeout` after recovery to go out cold and be
    /// answered, not to fail `Disconnected` with nothing sent.
    #[tokio::test(start_paused = true)]
    async fn a_cached_read_a_disconnect_failed_goes_cold_after_recovery() {
        let (ch, mut frames) = connected();
        let first = get_one_answered(&ch, &mut frames, 1.5).await;
        assert!(matches!(first[..], [Ok(_)]), "{first:?}");
        assert!(ch.cached_read.lock().is_some(), "the read is cached");

        circuit(&ch).fail_io_of(&HashSet::from([ch.cid]), FencePoint::none());

        let next = get_one_answered(&ch, &mut frames, 2.5).await;
        assert!(
            matches!(&next[..], [Ok((DbFieldType::Double, EpicsValue::Double(v)))] if *v == 2.5),
            "{next:?}"
        );
    }

    /// A server's ECA_DISCONN answer to a warm read leaves its waiter in the
    /// table, still the channel's: the cache keeps it rather than orphan it.
    #[tokio::test(start_paused = true)]
    async fn a_warm_read_a_server_answers_disconnected_stays_cached() {
        let (ch, mut frames) = connected();
        let first = get_one_answered(&ch, &mut frames, 1.0).await;
        assert!(matches!(first[..], [Ok(_)]), "{first:?}");
        let cached = ch.cached_read.lock().as_ref().map(|c| c.ioid);
        let cached = cached.expect("the read is cached");

        let chans = [ch.clone()];
        let many =
            tokio::spawn(async move { CaChannel::get_many_with_timeout(&chans, BOUND).await });
        let sent = task::timeout(BOUND, frames.recv()).await;
        assert!(matches!(sent, Ok(Some(_))), "the warm read is sent");
        let refused = types::server_failure(crate::protocol::ECA_DISCONN, CaError::ServerError);
        match circuit(&ch).claim_read(cached) {
            Some(types::ReadClaim::Get(_, tx)) => {
                let _ = tx.send(types::Answer::local(Err(refused)));
            }
            _ => panic!("the warm read is armed"),
        }
        let got = many.await.expect("get_many_with_timeout ran");
        assert!(matches!(got[..], [Err(CaError::Disconnected)]), "{got:?}");
        assert_eq!(
            ch.cached_read.lock().as_ref().map(|c| c.ioid),
            Some(cached),
            "the waiter stays cached"
        );
        assert_eq!(circuit(&ch).pending_reads(), vec![cached]);
    }

    /// A `get_many_with_timeout` that cannot wait, refused past its
    /// circuit's cap, ends each read with that refusal, not a disconnect its
    /// channels did not have.
    #[tokio::test(start_paused = true)]
    async fn a_get_many_refused_past_the_cap_ends_with_eca_allocmem() {
        let (ch, mut frames) = connected();
        let io = circuit(&ch);
        while io.queued_bytes() <= io.send_cap() {
            let frame = vec![0; types::SEND_BACKLOG_WAIT_ABOVE];
            ch.with_snapshot(|s| s.writer.send_frame(frame))
                .expect("the backlog");
            frames.try_recv().expect("the backlog");
        }
        let (tx, got) = std::sync::mpsc::channel();
        let chans = [ch.clone()];
        callbacks::CallbackLane::inline().run(move || {
            let many = std::pin::pin!(CaChannel::get_many_with_timeout(&chans, BOUND));
            let cx = &mut std::task::Context::from_waker(std::task::Waker::noop());
            let _ = tx.send(many.poll(cx));
        });
        let got = got.recv().expect("the callback ran");
        let std::task::Poll::Ready(got) = got else {
            panic!("a request that cannot wait waited");
        };
        assert!(
            matches!(
                got[..],
                [Err(CaError::ServerError(crate::protocol::ECA_ALLOCMEM))]
            ),
            "{got:?}"
        );
    }

    /// Queue more than the send-backlog limit on `ch`'s circuit.
    fn congest(ch: &CaChannel, frames: &mut mpsc::UnboundedReceiver<Vec<u8>>) {
        ch.with_snapshot(|s| {
            s.writer
                .send_frame(vec![0; types::SEND_BACKLOG_WAIT_ABOVE + 1])
        })
        .expect("the backlog");
        frames.try_recv().expect("the backlog");
    }

    /// `call` polled once, which leaves it in its backlog wait.
    fn in_its_backlog_wait<F: std::future::Future + ?Sized>(call: std::pin::Pin<&mut F>) {
        let cx = &mut std::task::Context::from_waker(std::task::Waker::noop());
        assert!(call.poll(cx).is_pending(), "the call waits for the backlog");
    }

    type Timed = for<'a> fn(
        &'a CaChannel,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = CaResult<()>> + 'a>,
    >;

    const TIMED: [(&str, Timed); 10] = [
        ("get_with_timeout", |ch| {
            Box::pin(async move { ch.get_with_timeout(BOUND).await.map(drop) })
        }),
        ("get_with_timeout_count", |ch| {
            Box::pin(async move { ch.get_with_timeout_count(BOUND, 1).await.map(drop) })
        }),
        ("get_with_metadata", |ch| {
            Box::pin(async move { ch.get_with_metadata(DbrClass::Time, BOUND).await.map(drop) })
        }),
        ("get_with_metadata_count", |ch| {
            Box::pin(async move {
                let got = ch.get_with_metadata_count(DbrClass::Time, 1, BOUND);
                got.await.map(drop)
            })
        }),
        ("get_with_dbr_type", |ch| {
            Box::pin(async move {
                let got = ch.get_with_dbr_type(DBR_TIME_DOUBLE, 1, BOUND);
                got.await.map(drop)
            })
        }),
        ("get_many_with_timeout", |ch| {
            Box::pin(async move {
                let many = CaChannel::get_many_with_timeout(std::slice::from_ref(ch), BOUND);
                many.await.remove(0).map(drop)
            })
        }),
        ("put_with_timeout", |ch| {
            Box::pin(async move { ch.put_with_timeout(&EpicsValue::Double(1.0), BOUND).await })
        }),
        ("put_as_dbr_with_timeout", |ch| {
            Box::pin(async move {
                let one = EpicsValue::Double(1.0);
                ch.put_as_dbr_with_timeout(6, &one, BOUND).await
            })
        }),
        ("put_string", |ch| Box::pin(ch.put_string("1", BOUND))),
        ("put_string_array", |ch| {
            Box::pin(async move { ch.put_string_array(&["1".to_string()], BOUND).await })
        }),
    ];

    /// One whose bound ends in its backlog wait is not sent, and the request
    /// behind it is.
    #[tokio::test(start_paused = true)]
    async fn a_bound_that_ends_in_the_backlog_wait_takes_the_request_out_of_the_line() {
        for (what, form) in TIMED {
            let (ch, mut frames) = connected();
            congest(&ch, &mut frames);
            let io = circuit(&ch);
            let mut timed = form(&ch);
            in_its_backlog_wait(timed.as_mut());
            let two = EpicsValue::Double(2.0);
            let mut behind = std::pin::pin!(ch.put_nowait(&two));
            in_its_backlog_wait(behind.as_mut());

            let got = task::timeout(AN_HOUR, timed).await;
            assert!(matches!(got, Ok(Err(CaError::Timeout))), "{what}: {got:?}");
            assert_eq!(io.waiting(), 1, "{what}");
            assert!(io.pending_reads().is_empty(), "{what} left its waiter");
            assert!(io.pending_writes().is_empty(), "{what} left its waiter");

            io.sent(types::SEND_BACKLOG_WAIT_ABOVE + 1);
            assert!(behind.await.is_ok(), "the put behind {what}");
            let sent: Vec<_> = std::iter::from_fn(|| frames.try_recv().ok()).collect();
            let command = |frame: &Vec<u8>| u16::from_be_bytes([frame[0], frame[1]]);
            let sent: Vec<_> = sent.iter().map(command).collect();
            assert_eq!(sent, [crate::protocol::CA_PROTO_WRITE], "behind {what}");
        }
    }

    /// A `get_many_with_timeout` cancelled while its circuits are congested
    /// leaves no waiter behind, cached or cold.
    #[tokio::test(start_paused = true)]
    async fn a_get_many_cancelled_in_its_backlog_wait_leaves_no_waiter() {
        let (cached, mut cached_frames) = connected();
        let first = get_one_answered(&cached, &mut cached_frames, 1.0).await;
        assert!(matches!(first[..], [Ok(_)]), "{first:?}");
        let (cold, mut cold_frames) = connected();
        congest(&cached, &mut cached_frames);
        congest(&cold, &mut cold_frames);
        let cached_waiters = circuit(&cached).pending_reads();

        let chans = [cached.clone(), cold.clone()];
        let mut many = Box::pin(CaChannel::get_many_with_timeout(&chans, AN_HOUR));
        in_its_backlog_wait(many.as_mut());
        drop(many);

        assert!(cached_frames.try_recv().is_err() && cold_frames.try_recv().is_err());
        assert!(circuit(&cold).pending_reads().is_empty());
        let left = circuit(&cached).pending_reads();
        assert!(
            left.is_empty() || (left == cached_waiters && cached.cached_read.lock().is_some()),
            "the cached waiter is cached or gone, not orphaned: {left:?}"
        );
    }

    /// A `get_many_with_timeout` cancelled after its read went out takes
    /// the cached waiter with it: the answer still coming must not answer
    /// the channel's next call.
    #[tokio::test(start_paused = true)]
    async fn a_get_many_cancelled_after_sending_takes_its_cached_waiter() {
        let (ch, mut frames) = connected();
        let first = get_one_answered(&ch, &mut frames, 1.0).await;
        assert!(matches!(first[..], [Ok(_)]), "{first:?}");

        let chans = [ch.clone()];
        let many =
            tokio::spawn(async move { CaChannel::get_many_with_timeout(&chans, AN_HOUR).await });
        let sent = task::timeout(BOUND, frames.recv()).await;
        assert!(matches!(sent, Ok(Some(_))), "the read is sent");
        many.abort();
        let _ = many.await;

        assert!(circuit(&ch).pending_reads().is_empty());
        assert!(ch.cached_read.lock().is_none());
    }

    /// A call that ends without its answer takes out only its own waiter:
    /// the cache another call filled meanwhile stays.
    #[tokio::test(start_paused = true)]
    async fn a_get_many_that_times_out_keeps_the_cache_another_call_filled() {
        let (ch, mut frames) = connected();
        let first = get_one_answered(&ch, &mut frames, 1.0).await;
        assert!(matches!(first[..], [Ok(_)]), "{first:?}");
        congest(&ch, &mut frames);

        let chans = [ch.clone()];
        let mut other = Box::pin(get_one_answered(&ch, &mut frames, 2.0));
        in_its_backlog_wait(other.as_mut());
        task::yield_now().await;
        let mut waiting = Box::pin(CaChannel::get_many_with_timeout(&chans, BOUND));
        in_its_backlog_wait(waiting.as_mut());
        // The drain sends the call that waited first; what is queued before
        // the second resumes keeps that one waiting.
        circuit(&ch).sent(types::SEND_BACKLOG_WAIT_ABOVE + 1 - types::SEND_BACKLOG_RESUME_AT);
        let other = other.await;
        assert!(matches!(other[..], [Ok(_)]), "{other:?}");
        ch.with_snapshot(|s| s.writer.send_frame(vec![0]))
            .expect("the backlog");
        let timed_out = waiting.await;
        assert!(
            matches!(timed_out[..], [Err(CaError::Timeout)]),
            "{timed_out:?}"
        );

        let cached = ch.cached_read.lock().as_ref().map(|c| c.ioid);
        let cached = cached.expect("the other call's cache stays");
        assert_eq!(circuit(&ch).pending_reads(), vec![cached]);
    }

    /// The put-callback counterpart: no completion can come on a dead
    /// circuit, and `put_callback` has no deadline to end the wait.
    #[tokio::test(start_paused = true)]
    async fn a_put_racing_a_disconnect_fails_instead_of_timing_out() {
        let (ch, _frames) = connected();
        circuit(&ch).close(FencePoint::none());
        let one = EpicsValue::Double(1.0);
        let put = task::timeout(BOUND, ch.put_with_timeout(&one, AN_HOUR)).await;
        assert!(matches!(put, Ok(Err(CaError::Disconnected))), "{put:?}");
        let put = match ch.put_callback(&one) {
            Ok(completion) => task::timeout(BOUND, completion).await,
            Err(e) => Ok(Err(e)),
        };
        assert!(matches!(put, Ok(Err(CaError::Disconnected))), "{put:?}");
    }

    /// An ordered get answers exactly once however it fails: a circuit that
    /// closes under it, one closed before it, and one retired before it.
    #[tokio::test(start_paused = true)]
    async fn an_ordered_get_answers_once_however_it_fails() {
        type Answers = Arc<std::sync::Mutex<Vec<Option<CaError>>>>;
        async fn ask(ch: &CaChannel) -> Answers {
            let answers = Answers::default();
            let to = answers.clone();
            ch.get_ordered(epics_base_rs::types::DBR_TIME_DOUBLE, 1, move |got| {
                to.lock().unwrap().push(got.err())
            })
            .await;
            answers
        }
        fn once(answers: &Answers, how: &str) {
            let answers = answers.lock().unwrap();
            assert!(
                matches!(answers[..], [Some(CaError::Disconnected)]),
                "{how}: {answers:?}"
            );
        }

        let (ch, mut frames) = connected();
        let closed_under = ask(&ch).await;
        assert_eq!(next_command(&mut frames), Some(CA_PROTO_READ_NOTIFY));
        assert!(closed_under.lock().unwrap().is_empty());
        circuit(&ch).close(FencePoint::none());
        circuit(&ch).close(FencePoint::none());
        once(&closed_under, "closed under it");

        let (ch, _frames) = connected();
        circuit(&ch).close(FencePoint::none());
        once(&ask(&ch).await, "closed before it");

        let (ch, frames) = connected();
        drop(frames);
        once(&ask(&ch).await, "retired before it");
        assert!(circuit(&ch).pending_reads().is_empty());
    }

    /// An ordered get that ends while it waits for its circuit to drain
    /// answers once and leaves no waiter.
    #[tokio::test(start_paused = true)]
    async fn an_ordered_get_answers_once_when_its_backlog_wait_ends() {
        type End = fn(&types::CircuitIo);
        let ends: [(&str, Option<End>); 3] = [
            ("dropped", None),
            ("closed", Some(|io| io.close(FencePoint::none()))),
            ("unresponsive", Some(|io| io.set_unresponsive(true))),
        ];
        for (how, end) in ends {
            let (ch, mut frames) = connected();
            congest(&ch, &mut frames);
            let (tx, answers) = std::sync::mpsc::channel();
            let mut get = Box::pin(ch.get_ordered(DBR_TIME_DOUBLE, 1, move |got| {
                let _ = tx.send(got.err());
            }));
            in_its_backlog_wait(get.as_mut());
            assert!(answers.try_recv().is_err(), "{how}");
            match end {
                None => drop(get),
                Some(end) => {
                    end(&circuit(&ch));
                    get.await;
                }
            }
            let got: Vec<_> = answers.try_iter().collect();
            assert!(
                matches!(got[..], [Some(CaError::Disconnected)]),
                "{how}: {got:?}"
            );
            assert!(circuit(&ch).pending_reads().is_empty(), "{how}");
        }
    }

    /// A get or a put answered on the read loop that ends while it waits for
    /// its circuit to drain is told of once: by `done`, or by its `Err` or its
    /// drop with `done` uncalled.
    #[tokio::test(start_paused = true)]
    async fn a_direct_request_in_its_backlog_wait_ends_by_its_caller_or_by_done() {
        type Ended = std::sync::mpsc::Sender<Option<CaError>>;
        type Ask = fn(CaChannel, Ended) -> futures_util::future::BoxFuture<'static, CaResult<()>>;
        let asks: [(&str, Ask); 3] = [
            ("get", |ch, tx| {
                let done = move |got: CaResult<Snapshot>| tx.send(got.err()).unwrap();
                Box::pin(async move { ch.get_direct(DBR_TIME_DOUBLE, 1, done).await })
            }),
            ("native put", |ch, tx| {
                let done = move |got: CaResult<()>| tx.send(got.err()).unwrap();
                let value = EpicsValue::Double(1.0);
                Box::pin(async move {
                    ch.put_in_order_unstable(None, &value, &AtomicBool::default(), done)
                        .await
                })
            }),
            ("typed put", |ch, tx| {
                let done = move |got: CaResult<()>| tx.send(got.err()).unwrap();
                let value = EpicsValue::Double(1.0);
                Box::pin(async move {
                    ch.put_in_order_unstable(Some(6), &value, &AtomicBool::default(), done)
                        .await
                })
            }),
        ];
        type End = fn(&types::CircuitIo);
        let ends: [(&str, End); 2] = [
            ("closed", |io| io.close(FencePoint::none())),
            ("unresponsive", |io| io.set_unresponsive(true)),
        ];
        for (what, ask) in asks {
            let begin = || {
                let (ch, mut frames) = connected();
                congest(&ch, &mut frames);
                let (tx, ended) = std::sync::mpsc::channel();
                let mut call = ask(ch.clone(), tx);
                in_its_backlog_wait(call.as_mut());
                (ch, frames, call, ended)
            };

            let (ch, mut frames, call, ended) = begin();
            drop(call);
            let uncalled = std::sync::mpsc::TryRecvError::Disconnected;
            assert_eq!(ended.try_recv().unwrap_err(), uncalled, "{what}");
            let io = circuit(&ch);
            io.sent(types::SEND_BACKLOG_WAIT_ABOVE + 1);
            assert_eq!(next_command(&mut frames), None, "{what}");
            assert!(io.pending_reads().is_empty() && io.pending_writes().is_empty());

            for (how, end) in ends {
                let (ch, _frames, call, ended) = begin();
                end(&circuit(&ch));
                let told = call.await.err().into_iter();
                let told: Vec<_> = told.chain(ended.try_iter().flatten()).collect();
                assert!(
                    matches!(told[..], [CaError::Disconnected]),
                    "{what} {how}: {told:?}"
                );
            }

            let (ch, mut frames, call, ended) = begin();
            circuit(&ch).sent(types::SEND_BACKLOG_WAIT_ABOVE + 1);
            assert!(next_command(&mut frames).is_some(), "{what}");
            drop(call);
            let owed = std::sync::mpsc::TryRecvError::Empty;
            assert_eq!(ended.try_recv().unwrap_err(), owed, "{what}");
            circuit(&ch).close(FencePoint::none());
            let told: Vec<_> = ended.try_iter().collect();
            assert!(
                matches!(told[..], [Some(CaError::Disconnected)]),
                "{what}: {told:?}"
            );
        }
    }

    type Telling = fn(CaChannel, Arc<AtomicBool>) -> Waiting;
    type Waiting = futures_util::future::BoxFuture<'static, CaResult<()>>;

    /// The puts that tell whether they are sent.
    const TELLING: [(&str, Telling); 4] = [
        ("native", |ch, sent| ordered_put(ch, None, sent)),
        ("typed", |ch, sent| ordered_put(ch, Some(6), sent)),
        ("native nowait", |ch, sent| nowait_put(ch, None, sent)),
        ("typed nowait", |ch, sent| nowait_put(ch, Some(6), sent)),
    ];

    fn ordered_put(ch: CaChannel, dbr_type: Option<u16>, sent: Arc<AtomicBool>) -> Waiting {
        let value = EpicsValue::Double(1.0);
        Box::pin(async move {
            ch.put_in_order_unstable(dbr_type, &value, &sent, drop)
                .await
        })
    }

    fn nowait_put(ch: CaChannel, dbr_type: Option<u16>, sent: Arc<AtomicBool>) -> Waiting {
        let value = EpicsValue::Double(1.0);
        Box::pin(async move { ch.put_nowait_unstable(dbr_type, &value, &sent).await })
    }

    /// However a put ends, its caller is told whether it is on its circuit:
    /// dropped on either side of the drain, returned, or lost in the line.
    #[tokio::test(start_paused = true)]
    async fn a_put_tells_whether_it_is_sent_however_it_ends() {
        type End = fn(&types::CircuitIo);
        let drains: End = |io| io.sent(types::SEND_BACKLOG_WAIT_ABOVE + 1);
        let ends: [(&str, Option<End>, bool); 4] = [
            ("waits", None, false),
            ("drained", Some(drains), true),
            ("closed", Some(|io| io.close(FencePoint::none())), false),
            ("unresponsive", Some(|io| io.set_unresponsive(true)), false),
        ];
        for (what, put) in TELLING {
            for (how, end, goes) in ends {
                for dropped in [true, false] {
                    if end.is_none() && !dropped {
                        continue;
                    }
                    let (ch, mut frames) = connected();
                    congest(&ch, &mut frames);
                    let sent = Arc::new(AtomicBool::new(false));
                    let mut call = put(ch.clone(), sent.clone());
                    in_its_backlog_wait(call.as_mut());
                    assert!(!sent.load(Ordering::Relaxed), "{what} {how}");
                    if let Some(end) = end {
                        end(&circuit(&ch));
                    }
                    match dropped {
                        true => drop(call),
                        false => assert!(call.await.is_ok() >= goes, "{what} {how}"),
                    }
                    drains(&circuit(&ch));
                    let told = sent.load(Ordering::Relaxed);
                    let queued = next_command(&mut frames).is_some();
                    assert_eq!((told, queued), (goes, goes), "{what} {how} {dropped}");
                }
            }

            let (ch, mut frames) = connected();
            let sent = Arc::new(AtomicBool::new(false));
            drop(put(ch.clone(), sent.clone()));
            assert!(!sent.load(Ordering::Relaxed), "{what} never begun");
            put(ch.clone(), sent.clone()).await.unwrap();
            assert!(next_command(&mut frames).is_some(), "{what} at once");
            assert!(sent.swap(false, Ordering::Relaxed), "{what} at once");
            circuit(&ch).close(FencePoint::none());
            put(ch, sent.clone()).await.unwrap_err();
            assert!(!sent.load(Ordering::Relaxed), "{what} refused");
        }
    }

    /// A put dropped as another thread drains the circuit tells what the
    /// circuit did with it.
    #[tokio::test]
    async fn a_put_dropped_against_the_drain_tells_what_the_circuit_did() {
        for round in 0..2000 {
            let (what, put) = TELLING[round % TELLING.len()];
            let (ch, mut frames) = connected();
            congest(&ch, &mut frames);
            let sent = Arc::new(AtomicBool::new(false));
            let mut call = put(ch.clone(), sent.clone());
            in_its_backlog_wait(call.as_mut());
            let io = circuit(&ch);
            let met = std::sync::Barrier::new(2);
            std::thread::scope(|s| {
                s.spawn(|| {
                    met.wait();
                    io.sent(types::SEND_BACKLOG_WAIT_ABOVE + 1);
                });
                met.wait();
                drop(call);
            });
            let queued = next_command(&mut frames).is_some();
            assert_eq!(sent.load(Ordering::Relaxed), queued, "{what}");
        }
    }

    /// An ordered get the drain sent before its caller was polled again is
    /// answered by the server alone, its caller dropped or not.
    #[tokio::test(start_paused = true)]
    async fn an_ordered_get_the_drain_sent_is_answered_by_the_server() {
        for dropped in [false, true] {
            let (ch, mut frames) = connected();
            congest(&ch, &mut frames);
            let (tx, answers) = std::sync::mpsc::channel();
            let mut get = Some(Box::pin(ch.get_ordered(DBR_TIME_DOUBLE, 1, move |got| {
                let _ = tx.send(got.is_ok());
            })));
            in_its_backlog_wait(get.as_mut().expect("asked").as_mut());
            let io = circuit(&ch);
            io.sent(types::SEND_BACKLOG_WAIT_ABOVE + 1);
            assert_eq!(next_command(&mut frames), Some(CA_PROTO_READ_NOTIFY));
            if dropped {
                get = None;
            }
            assert!(answers.try_recv().is_err(), "dropped {dropped}");
            let ioid = io.pending_reads()[0];
            let Some(ReadClaim::Ordered(done)) = io.claim_read(ioid) else {
                panic!("the server's answer is owed, dropped {dropped}");
            };
            done.answer(Ok(ReadReply::Raw {
                data_type: DBR_TIME_DOUBLE,
                count: 1,
                data: vec![0; 24],
            }));
            if let Some(get) = get {
                get.await;
            }
            let got: Vec<_> = answers.try_iter().collect();
            assert_eq!(got, [true], "dropped {dropped}");
        }
    }

    /// An ordered get refused on its circuit answers `done` after the
    /// circuit's admission is released: a `done` run inline, as an ended
    /// lane runs it, that sends on the same circuit is not hung.
    #[tokio::test]
    async fn an_ordered_get_answers_out_of_its_circuits_admission() {
        let (ch, _frames) = connected();
        circuit(&ch).close(FencePoint::none());
        let (tx, answered) = std::sync::mpsc::channel();
        let again = ch.clone();
        std::thread::spawn(move || {
            let get = ch.get_ordered(epics_base_rs::types::DBR_TIME_DOUBLE, 1, move |got| {
                let _ = again.put_no_callback(&EpicsValue::Double(1.0));
                let _ = tx.send(got.err());
            });
            epics_base_rs::runtime::task::block_on_sync(get).expect("a plain thread blocks");
        });
        let got = answered.recv_timeout(fact_budget::FACT_BUDGET);
        assert!(matches!(got, Ok(Some(CaError::Disconnected))), "{got:?}");
    }

    /// The transport retired the channel's circuit before the coordinator
    /// handled its close, and may have dialed the server again. A request
    /// still goes to the channel's own circuit (`nciu.cpp:326-328`), so it
    /// fails at once and leaves no waiter.
    #[tokio::test(start_paused = true)]
    async fn a_request_on_a_retired_circuit_fails_at_once() {
        let (ch, frames) = connected();
        drop(frames);
        let got = task::timeout(BOUND, ch.get_with_timeout(AN_HOUR)).await;
        assert!(
            matches!(got, Ok(Err(CaError::Disconnected))),
            "get: {got:?}"
        );
        let many = task::timeout(
            BOUND,
            CaChannel::get_many_with_timeout(std::slice::from_ref(&ch), AN_HOUR),
        )
        .await
        .expect("get_many_with_timeout ended");
        assert!(matches!(many[..], [Err(CaError::Disconnected)]), "{many:?}");
        let one = EpicsValue::Double(1.0);
        let put = task::timeout(BOUND, ch.put_with_timeout(&one, AN_HOUR)).await;
        assert!(
            matches!(put, Ok(Err(CaError::Disconnected))),
            "put: {put:?}"
        );
        let nowait = ch.put_nowait(&one).await;
        assert!(
            matches!(nowait, Err(CaError::Disconnected)),
            "put_nowait: {nowait:?}"
        );
        let io = circuit(&ch);
        assert!(
            io.pending_reads().is_empty() && io.pending_writes().is_empty(),
            "a failed send left its waiter"
        );
    }

    /// Answer the next READ_NOTIFY `frames` carries from `io`'s table, as
    /// that circuit's read loop would.
    async fn answer_read(io: &types::CircuitIo, frames: &mut mpsc::UnboundedReceiver<Vec<u8>>) {
        let frame = frames.recv().await.expect("a READ_NOTIFY");
        let ioid = u32::from_be_bytes(frame[12..16].try_into().unwrap());
        let Some(types::ReadClaim::Get(_, reply_tx)) = io.claim_read(ioid) else {
            panic!("the frame's ioid in its circuit's table");
        };
        let reply = types::ReadReply::Plain {
            dbr_type: DbFieldType::Double,
            value: EpicsValue::Double(1.5),
        };
        let _ = reply_tx.send(types::Answer::local(Ok(reply)));
    }

    /// A warm get_many is the same get: its waiter stays in the circuit's
    /// table between calls, and a call after that circuit's IO failed fails
    /// at once.
    #[tokio::test(start_paused = true)]
    async fn a_warm_get_many_racing_a_disconnect_fails_instead_of_timing_out() {
        let (ch, mut frames) = connected();
        let chans = std::slice::from_ref(&ch);
        let io = circuit(&ch);
        let (many, ()) = tokio::join!(
            CaChannel::get_many_with_timeout(chans, BOUND),
            answer_read(&io, &mut frames)
        );
        assert!(matches!(many[..], [Ok(_)]), "{many:?}");
        io.close(FencePoint::none());
        let many = task::timeout(BOUND, CaChannel::get_many_with_timeout(chans, AN_HOUR))
            .await
            .expect("get_many_with_timeout ended");
        assert!(matches!(many[..], [Err(CaError::Disconnected)]), "{many:?}");
    }

    /// A warm read belongs to the circuit that registered it: after a
    /// reconnect to the same server, even one that hands back the same sid,
    /// get_many reads through a waiter in the new circuit's table.
    #[tokio::test(start_paused = true)]
    async fn get_many_reads_through_the_new_circuit_after_a_reconnect() {
        let (ch, mut frames) = connected();
        let chans = std::slice::from_ref(&ch);
        let old = circuit(&ch);
        let (many, ()) = tokio::join!(
            CaChannel::get_many_with_timeout(chans, BOUND),
            answer_read(&old, &mut frames)
        );
        assert!(matches!(many[..], [Ok(_)]), "{many:?}");

        old.close(FencePoint::none());
        let (write_tx, mut frames) = mpsc::unbounded_channel();
        let new = types::CircuitIo::new();
        ch.snapshots.get_mut(&ch.cid).unwrap().writer =
            DirectServerWriter::new(write_tx, new.clone());
        let (many, ()) = tokio::join!(
            CaChannel::get_many_with_timeout(chans, BOUND),
            answer_read(&new, &mut frames)
        );
        assert!(
            matches!(many[..], [Ok((DbFieldType::Double, EpicsValue::Double(v)))] if v == 1.5),
            "{many:?}"
        );
    }

    #[tokio::test(start_paused = true)]
    async fn the_callback_get_waits_until_a_disconnect() {
        let (ch, _rx) = connected();
        let mut get = Box::pin(ch.get_callback(DBR_TIME_DOUBLE, 1).expect("sent"));
        assert!(task::timeout(AN_HOUR, &mut get).await.is_err());
        circuit(&ch).fail_io_of(&HashSet::from([ch.cid]), FencePoint::none());
        assert!(matches!(get.await, Err(CaError::Disconnected)));
    }

    /// `ca_sg_array_put` and `ca_sg_array_get` queue their request when
    /// called (`CASG.cpp:212-232`); `ca_sg_delete` and `ca_sg_reset` drop
    /// only the completions (`CASG.cpp:44-45`, `cac.cpp:746-756`).
    #[tokio::test]
    async fn a_sync_group_sends_each_request_when_it_is_scheduled() {
        let (ch, mut frames) = connected();
        for end in ["drop", "reset"] {
            let mut group = SyncGroup::new();
            group.put(&ch, EpicsValue::Double(1.0)).await;
            group.get(&ch).await;
            if end == "drop" {
                drop(group);
            } else {
                group.reset();
            }
            assert_eq!(
                next_command(&mut frames),
                Some(CA_PROTO_WRITE_NOTIFY),
                "{end}: the put was never sent"
            );
            assert_eq!(
                next_command(&mut frames),
                Some(CA_PROTO_READ_NOTIFY),
                "{end}: the get was never sent"
            );
        }
    }

    #[tokio::test(start_paused = true)]
    async fn an_answer_an_hour_late_still_ends_the_sync_group_get() {
        let (ch, _rx) = connected();
        let get = tokio::spawn(ch.read_plain(ReqCount::Fixed(0)).await.expect("sent"));
        tokio::time::sleep(AN_HOUR).await;
        let reply = ReadReply::Plain {
            dbr_type: DbFieldType::Double,
            value: EpicsValue::Double(4.5),
        };
        assert!(
            take_waiter(&ch)
                .send(types::Answer::local(Ok(reply)))
                .is_ok(),
            "the get waits"
        );
        let (_, value) = get.await.unwrap().expect("the answer");
        assert_eq!(value, EpicsValue::Double(4.5));
    }

    /// Each ends `Timeout` at its bound, not at an hour, and leaves no waiter.
    #[tokio::test(start_paused = true)]
    async fn every_awaitable_put_ends_at_its_bound() {
        async fn ends(
            ch: &CaChannel,
            what: &str,
            put: impl std::future::Future<Output = CaResult<()>>,
        ) {
            let put = task::timeout(AN_HOUR, put).await;
            assert!(matches!(put, Ok(Err(CaError::Timeout))), "{what}: {put:?}");
            assert!(
                circuit(ch).pending_writes().is_empty(),
                "{what} left its waiter"
            );
        }
        let (ch, _rx) = connected();
        let one = EpicsValue::Double(1.0);
        ends(&ch, "put_with_timeout", ch.put_with_timeout(&one, BOUND)).await;
        ends(
            &ch,
            "put_as_dbr_with_timeout",
            ch.put_as_dbr_with_timeout(6, &one, BOUND),
        )
        .await;
        ends(&ch, "put_string", ch.put_string("1", BOUND)).await;
        ends(
            &ch,
            "put_string_array",
            ch.put_string_array(&["1".to_string()], BOUND),
        )
        .await;
    }

    /// `ca_sg_array_put` has no deadline of its own (`CASG.cpp:212`), so
    /// only `block`'s bound ends a sync-group put.
    #[tokio::test(start_paused = true)]
    async fn an_answer_an_hour_late_still_ends_the_sync_group_put() {
        let (ch, _rx) = connected();
        let mut group = SyncGroup::new();
        group.put(&ch, EpicsValue::Double(1.0)).await;
        let block = tokio::spawn(async move { group.block(2 * AN_HOUR).await });
        tokio::time::sleep(AN_HOUR).await;
        let ioid = *circuit(&ch)
            .pending_writes()
            .first()
            .expect("the put waits");
        let reply_tx = circuit(&ch).claim_write(ioid).expect("the waiter");
        reply_tx.send(types::Answer::local(Ok(())));
        let results = block.await.unwrap();
        assert!(results.status.is_ok(), "{:?}", results.status);
        assert!(matches!(results.puts[..], [Ok(())]), "{:?}", results.puts);
    }

    #[tokio::test(start_paused = true)]
    async fn a_dropped_get_withdraws_its_waiter() {
        let (ch, _rx) = connected();
        let get = ch.get_callback(DBR_TIME_DOUBLE, 1).expect("sent");
        assert_eq!(circuit(&ch).pending_reads().len(), 1);
        drop(get);
        assert!(circuit(&ch).pending_reads().is_empty());
    }

    /// Whatever drops a put — its caller, or a bound around it — takes its
    /// waiter out of the registry, as the drop of a get does, and leaves
    /// the write sent.
    #[tokio::test(start_paused = true)]
    async fn a_dropped_put_withdraws_its_waiter() {
        let (ch, mut frames) = connected();
        let mut sent = |what: &str| {
            assert_eq!(
                next_command(&mut frames),
                Some(CA_PROTO_WRITE_NOTIFY),
                "{what}: the drop took back the write"
            );
        };
        let put = ch.put_callback(&EpicsValue::Double(1.0)).expect("sent");
        assert_eq!(circuit(&ch).pending_writes().len(), 1);
        drop(put);
        assert!(circuit(&ch).pending_writes().is_empty(), "put_callback");
        sent("put_callback");

        async fn dropped(ch: &CaChannel, what: &str, put: impl std::future::Future) {
            assert!(task::timeout(BOUND, put).await.is_err(), "{what} ended");
            assert!(
                circuit(ch).pending_writes().is_empty(),
                "{what} left its waiter"
            );
        }
        let one = EpicsValue::Double(1.0);
        dropped(&ch, "put_with_timeout", ch.put_with_timeout(&one, AN_HOUR)).await;
        sent("put_with_timeout");
        dropped(
            &ch,
            "put_as_dbr_with_timeout",
            ch.put_as_dbr_with_timeout(6, &one, AN_HOUR),
        )
        .await;
        sent("put_as_dbr_with_timeout");
        dropped(&ch, "put_string", ch.put_string("1", AN_HOUR)).await;
        sent("put_string");
        dropped(
            &ch,
            "put_string_array",
            ch.put_string_array(&["1".to_string()], AN_HOUR),
        )
        .await;
        sent("put_string_array");
    }
}

// Tokio-only for the paused clock, as `deadline_tests` is.
#[cfg(all(test, tokio_backend))]
mod held_put_tests {
    //! A put of "010" to an ENUM channel waits for the channel's states, and
    //! the channel's later requests wait behind it.
    use super::*;
    use epics_base_rs::error::CaOp;
    use epics_base_rs::runtime::task;

    type Frames = mpsc::UnboundedReceiver<Vec<u8>>;
    type Put = futures_util::future::BoxFuture<'static, CaResult<()>>;

    const PATHS: [&str; 5] = [
        "put_with_timeout",
        "put_callback",
        "put_with_completion",
        "put_nowait",
        "put_no_callback",
    ];

    fn put_on(path: &str, ch: &CaChannel, text: &str) -> Put {
        put_value_on(path, ch, EpicsValue::String(text.into()))
    }

    fn put_value_on(path: &str, ch: &CaChannel, value: EpicsValue) -> Put {
        let ch = ch.clone();
        match path {
            "put_with_timeout" => {
                Box::pin(async move { ch.put_with_timeout(&value, fact_budget::FACT_BUDGET).await })
            }
            "put_callback" => match ch.put_callback(&value) {
                Ok(put) => Box::pin(put),
                Err(e) => Box::pin(async { Err(e) }),
            },
            "put_with_completion" => {
                Box::pin(async move { ch.put_with_completion(&value).await?.await })
            }
            "put_nowait" => Box::pin(async move { ch.put_nowait(&value).await }),
            "put_no_callback" => {
                let put = ch.put_no_callback(&value);
                Box::pin(async { put })
            }
            other => unreachable!("{other}"),
        }
    }

    /// Start `put`: it has made its requests as this returns.
    fn start(put: &mut Put) -> std::task::Poll<CaResult<()>> {
        let cx = &mut std::task::Context::from_waker(std::task::Waker::noop());
        put.as_mut().poll(cx)
    }

    fn connect(ch: &CaChannel, rights: u32) -> Frames {
        let (write_tx, frames) = mpsc::unbounded_channel();
        let writer = DirectServerWriter::new(write_tx, types::CircuitIo::new());
        connect_to(ch, rights, writer);
        frames
    }

    fn connect_to(ch: &CaChannel, rights: u32, writer: DirectServerWriter) {
        ch.snapshots.insert(
            ch.cid,
            ChannelSnapshotPublic {
                sid: 1,
                native_type: DbFieldType::Enum,
                element_count: 1,
                server_addr: "127.0.0.1:5064".parse().unwrap(),
                access_rights: AccessRights::from_u32(rights),
                state: ChannelState::Connected,
                connection: NonZeroU64::new(1),
                writer,
                server_minor: 13,
            },
        );
    }

    /// A connected ENUM channel, and what goes out on its circuit.
    fn connected() -> (CaChannel, Frames) {
        let ch = CaChannel::for_test(mpsc::unbounded_channel().0);
        let frames = connect(&ch, 3);
        (ch, frames)
    }

    fn circuit(ch: &CaChannel) -> Arc<types::CircuitIo> {
        ch.with_snapshot(|s| Ok(s.writer.io.clone()))
            .expect("a circuit")
    }

    fn word(frame: &[u8], at: usize) -> u16 {
        u16::from_be_bytes([frame[at], frame[at + 1]])
    }

    /// The ioids of the reads of states sent, with nothing else between them.
    fn states_reads(frames: &mut Frames) -> Vec<u32> {
        std::iter::from_fn(|| frames.try_recv().ok())
            .map(|frame| {
                let what = (word(&frame, 0), word(&frame, 4), word(&frame, 6));
                assert_eq!(what, (CA_PROTO_READ_NOTIFY, DBR_GR_ENUM, 1), "{frame:?}");
                u32::from_be_bytes(frame[12..16].try_into().unwrap())
            })
            .collect()
    }

    fn answer(ch: &CaChannel, ioid: u32, reply: CaResult<ReadReply>) {
        let Some(types::ReadClaim::Get(_, reply_tx)) = circuit(ch).claim_read(ioid) else {
            panic!("no read waits for {ioid}");
        };
        let _ = reply_tx.send(types::Answer::local(reply));
    }

    /// The states S0 to S11.
    fn states() -> CaResult<ReadReply> {
        states_of((0..12).map(|state| format!("S{state}")))
    }

    fn states_of(texts: impl ExactSizeIterator<Item = String>) -> CaResult<ReadReply> {
        let mut data = vec![0; 6 + 16 * 26 + 2];
        data[5] = texts.len() as u8;
        for (state, text) in texts.enumerate() {
            data[6 + 26 * state..][..text.len()].copy_from_slice(text.as_bytes());
        }
        Ok(ReadReply::Raw {
            data_type: DBR_GR_ENUM,
            count: 1,
            data,
        })
    }

    /// The next request sent: a put's value or the command of a read.
    async fn next_sent(frames: &mut Frames) -> String {
        let frame = task::timeout(fact_budget::FACT_BUDGET, frames.recv())
            .await
            .expect("a request is sent")
            .expect("the circuit is there");
        match (word(&frame, 0), word(&frame, 4)) {
            (CA_PROTO_READ_NOTIFY, _) => "get".into(),
            (CA_PROTO_WRITE | CA_PROTO_WRITE_NOTIFY, DBR_STRING) => {
                let text = frame[16..].split(|&b| b == 0).next().unwrap();
                format!("string {}", String::from_utf8_lossy(text))
            }
            (CA_PROTO_WRITE | CA_PROTO_WRITE_NOTIFY, 3) => format!("state {}", word(&frame, 16)),
            other => panic!("{other:?}"),
        }
    }

    /// A read that is made as this returns, by either way a get has.
    fn get(ch: &CaChannel, many: bool) -> futures_util::future::BoxFuture<'static, ()> {
        let ch = ch.clone();
        let mut get: futures_util::future::BoxFuture<'static, ()> = if many {
            Box::pin(async move {
                CaChannel::get_many_with_timeout(&[ch], fact_budget::FACT_BUDGET).await;
            })
        } else {
            Box::pin(async move {
                let _ = ch.get_with_timeout(fact_budget::FACT_BUDGET).await;
            })
        };
        let cx = &mut std::task::Context::from_waker(std::task::Waker::noop());
        assert!(get.as_mut().poll(cx).is_pending());
        get
    }

    #[tokio::test(start_paused = true)]
    async fn a_channels_requests_go_out_in_the_order_they_were_made() {
        for path in PATHS {
            let (ch, mut frames) = connected();
            let mut first = put_on(path, &ch, "010");
            let _ = start(&mut first);
            ch.put_no_callback(&EpicsValue::String("5".into())).unwrap();
            ch.put_no_callback(&EpicsValue::Enum(6)).unwrap();
            let one = get(&ch, false);
            let mut third = put_on(path, &ch, "0xb");
            let _ = start(&mut third);
            let many = get(&ch, true);

            let reads = states_reads(&mut frames);
            assert_eq!(reads.len(), 2, "{path}");
            answer(&ch, reads[1], states());
            // The later one has its states, and waits for the first's.
            task::yield_now().await;
            assert!(frames.try_recv().is_err(), "{path}");
            answer(&ch, reads[0], states());
            for sent in ["state 10", "string 5", "state 6", "get", "state 11", "get"] {
                assert_eq!(next_sent(&mut frames).await, sent, "{path}");
            }
            // With none left to wait for, a put goes out at once.
            ch.put_no_callback(&EpicsValue::Enum(7)).unwrap();
            assert!(frames.try_recv().is_ok(), "{path}");
            drop((first, one, third, many));
        }
    }

    /// Another channel of the circuit does not wait.
    #[tokio::test(start_paused = true)]
    async fn a_held_put_holds_its_own_channel_only() {
        let (ch, mut frames) = connected();
        ch.put_no_callback(&EpicsValue::String("010".into()))
            .unwrap();
        let mut other = CaChannel::for_test(mpsc::unbounded_channel().0);
        other.cid = 1;
        let writer = ch.with_snapshot(|s| Ok(s.writer.clone())).unwrap();
        connect_to(&other, 3, writer);
        assert_eq!(states_reads(&mut frames).len(), 1);
        other.put_no_callback(&EpicsValue::Enum(6)).unwrap();
        assert_eq!(next_sent(&mut frames).await, "state 6");
    }

    /// Made on a congested circuit and then only kept, a held put is sent once
    /// its states are there, and so is what was made after it.
    #[tokio::test(start_paused = true)]
    async fn a_held_put_kept_unpolled_on_a_congested_circuit_holds_up_none_behind_it() {
        for path in ["put_with_timeout", "put_with_completion", "put_nowait"] {
            let (ch, mut frames) = connected();
            let backlog = types::SEND_BACKLOG_WAIT_ABOVE + 1;
            ch.with_snapshot(|s| s.writer.send_frame(vec![0; backlog]))
                .expect("the backlog");
            frames.try_recv().expect("the backlog");
            let mut kept = put_on(path, &ch, "010");
            assert!(start(&mut kept).is_pending(), "{path}");
            let mut behind = put_on("put_nowait", &ch, "5");
            assert!(start(&mut behind).is_pending(), "{path}");
            task::yield_now().await;
            assert!(frames.try_recv().is_err(), "{path}");

            circuit(&ch).sent(backlog);
            let reads = states_reads(&mut frames);
            assert_eq!(reads.len(), 1, "{path}");
            answer(&ch, reads[0], states());
            for sent in ["state 10", "string 5"] {
                assert_eq!(next_sent(&mut frames).await, sent, "{path}");
            }
            assert!(matches!(start(&mut behind), std::task::Poll::Ready(Ok(()))));
        }
    }

    /// Dropped or timed out before its states are there, a put is not sent;
    /// what was made after it is.
    #[tokio::test(start_paused = true)]
    async fn a_cancelled_put_is_not_sent() {
        for path in ["put_with_timeout", "put_nowait"] {
            let (ch, mut frames) = connected();
            let started = task::Instant::now();
            let mut put = put_on(path, &ch, "010");
            assert!(start(&mut put).is_pending(), "{path}");
            ch.put_no_callback(&EpicsValue::Enum(6)).unwrap();
            assert_eq!(states_reads(&mut frames).len(), 1, "{path}");
            drop(put);
            assert_eq!(next_sent(&mut frames).await, "state 6", "{path}");
            assert_eq!(started.elapsed(), Duration::ZERO, "{path}");
            assert!(circuit(&ch).pending_reads().is_empty(), "{path}");
            assert!(circuit(&ch).pending_writes().is_empty(), "{path}");
        }
        let (ch, mut frames) = connected();
        let text = EpicsValue::String("010".into());
        // not-a-wait: the value under test, on the paused clock.
        let put = ch.put_with_timeout(&text, Duration::from_secs(1)).await;
        assert!(matches!(put, Err(CaError::Timeout)), "{put:?}");
        assert_eq!(states_reads(&mut frames).len(), 1);
        let started = task::Instant::now();
        ch.put_no_callback(&EpicsValue::Enum(6)).unwrap();
        assert_eq!(next_sent(&mut frames).await, "state 6");
        assert_eq!(started.elapsed(), Duration::ZERO);
    }

    /// A put whose completion the read loop calls, dropped while the read of
    /// its states waits for the backlog, is not sent and its completion not
    /// called.
    #[tokio::test(start_paused = true)]
    async fn a_held_put_dropped_in_its_backlog_wait_hears_nothing() {
        let (ch, mut frames) = connected();
        let backlog = types::SEND_BACKLOG_WAIT_ABOVE + 1;
        ch.with_snapshot(|s| s.writer.send_frame(vec![0; backlog]))
            .expect("the backlog");
        frames.try_recv().expect("the backlog");
        let (tx, ended) = std::sync::mpsc::channel();
        let text = EpicsValue::String("010".into());
        let (asked, sent) = (ch.clone(), Arc::new(AtomicBool::new(false)));
        let tells = sent.clone();
        let mut put: Put = Box::pin(async move {
            let done = move |got: CaResult<()>| tx.send(got.err()).unwrap();
            asked.put_in_order_unstable(None, &text, &tells, done).await
        });
        assert!(start(&mut put).is_pending());
        drop(put);
        let uncalled = std::sync::mpsc::TryRecvError::Disconnected;
        assert_eq!(ended.try_recv().unwrap_err(), uncalled);
        circuit(&ch).sent(backlog);
        task::yield_now().await;
        assert!(frames.try_recv().is_err() && !sent.load(Ordering::Relaxed));
        ch.put_no_callback(&EpicsValue::Enum(6)).unwrap();
        assert_eq!(next_sent(&mut frames).await, "state 6");
        assert!(circuit(&ch).pending_writes().is_empty());
    }

    /// The read of an ENUM's states is not the put: a put that returned tells
    /// of its value alone.
    #[tokio::test(start_paused = true)]
    async fn a_held_put_is_not_told_as_sent_for_the_read_of_its_states() {
        for ordered in [false, true] {
            let (ch, mut frames) = connected();
            let text = EpicsValue::String("010".into());
            let sent = Arc::new(AtomicBool::new(false));
            let (asked, tells) = (ch.clone(), sent.clone());
            let mut put: Put = Box::pin(async move {
                match ordered {
                    true => asked.put_in_order_unstable(None, &text, &tells, drop).await,
                    false => asked.put_nowait_unstable(None, &text, &tells).await,
                }
            });
            assert_eq!(start(&mut put).is_ready(), ordered);
            let reads = states_reads(&mut frames);
            assert!(!sent.load(Ordering::Relaxed), "ordered {ordered}");
            answer(&ch, reads[0], states());
            assert_eq!(next_sent(&mut frames).await, "state 10");
            if !ordered {
                put.await.unwrap();
            }
            assert_eq!(sent.load(Ordering::Relaxed), !ordered);
        }
    }

    /// A completion handed over is dropped without taking the put back.
    #[tokio::test(start_paused = true)]
    async fn a_put_callback_is_sent_though_its_completion_is_dropped() {
        let (ch, mut frames) = connected();
        drop(ch.put_callback(&EpicsValue::String("010".into())).unwrap());
        let reads = states_reads(&mut frames);
        answer(&ch, reads[0], states());
        assert_eq!(next_sent(&mut frames).await, "state 10");
    }

    /// A disconnect between the read of the states and the put takes both the
    /// put and what waits behind it; the channel's next circuit starts anew.
    #[tokio::test(start_paused = true)]
    async fn a_disconnect_ends_a_held_put_and_what_waits_behind_it() {
        for path in PATHS {
            for whole_circuit in [false, true] {
                let what = format!("{path}, whole circuit: {whole_circuit}");
                let (ch, mut frames) = connected();
                let mut put = put_on(path, &ch, "010");
                let _ = start(&mut put);
                let mut behind = put_on("put_callback", &ch, "5");
                assert_eq!(states_reads(&mut frames).len(), 1, "{what}");
                let io = circuit(&ch);
                if whole_circuit {
                    io.close(FencePoint::none());
                } else {
                    io.end_io_of(&HashSet::from([ch.cid]), FencePoint::none());
                }
                let mut next = connect(&ch, 3);
                ch.put_no_callback(&EpicsValue::Enum(6)).unwrap();
                assert_eq!(next_sent(&mut next).await, "state 6", "{what}");

                if path != "put_no_callback" {
                    let end = put.await;
                    assert!(matches!(end, Err(CaError::Disconnected)), "{what}: {end:?}");
                }
                assert!(start(&mut behind).is_ready(), "{what}");
                task::yield_now().await;
                assert!(frames.try_recv().is_err(), "{what}");
                assert!(next.try_recv().is_err(), "{what}");
                // The read of the states, which nothing here takes off.
                assert_eq!(io.queued_bytes(), 16, "{what}");
            }
        }
    }

    /// A circuit that does not answer for a while sends, once it does, what it
    /// has taken: a held put, unless its caller has been told that it failed,
    /// and what waits behind it.
    #[tokio::test(start_paused = true)]
    async fn an_unresponsive_circuit_keeps_a_held_put_and_what_waits_behind_it() {
        for path in PATHS {
            let (ch, mut frames) = connected();
            let mut put = put_on(path, &ch, "010");
            let _ = start(&mut put);
            ch.put_no_callback(&EpicsValue::Enum(6)).unwrap();
            let mut behind = put_on("put_callback", &ch, "5");
            let reads = states_reads(&mut frames);

            let (conn_tx, _) = state::ConnEvents::new(16, 256, callbacks::CallbackLane::inline());
            let mut channels = Channels::from([(
                ch.cid,
                ChannelInner {
                    cid: ch.cid,
                    pv_name: "ENUM".into(),
                    priority: 0,
                    link: Link::connected(DbFieldType::Enum, circuit(&ch)),
                    sid: 1,
                    last_native: Some(DbFieldType::Enum),
                    element_count: 1,
                    server_addr: None,
                    access_rights: AccessRights::from_u32(3),
                    conn_tx,
                    connections: 0,
                    last_connected_at: None,
                },
            )]);
            let io = circuit(&ch);
            disconnect_channels(
                &mut channels,
                &mut SubscriptionRegistry::new(subscription::Begun::default()),
                &ch.snapshots,
                &callbacks::CallbackLane::inline(),
                DisconnectKind::Unresponsive,
                |_| true,
            );
            let end = start(&mut behind);
            assert!(
                matches!(end, std::task::Poll::Ready(Err(CaError::Disconnected))),
                "{path}: {end:?}"
            );
            if path == "put_with_timeout" {
                let end = put.await;
                assert!(matches!(end, Err(CaError::Disconnected)), "{path}: {end:?}");
            } else {
                let Some(types::ReadClaim::Get(_, reply_tx)) = io.claim_read(reads[0]) else {
                    panic!("{path}: the read of the states is gone");
                };
                let _ = reply_tx.send(types::Answer::local(states()));
                assert_eq!(next_sent(&mut frames).await, "state 10", "{path}");
            }
            for sent in ["state 6", "string 5"] {
                assert_eq!(next_sent(&mut frames).await, sent, "{path}");
            }
        }
    }

    /// The put fails with the reason, on the path it has for it, and nothing
    /// is stored.
    async fn is_refused(path: &str, ch: &CaChannel, put: Put, reason: &str) {
        let raised = ch.exceptions.clone();
        let (raised_tx, mut raised_rx) = mpsc::unbounded_channel();
        raised.replace(Arc::new(move |exc: &types::CaException| {
            let _ = raised_tx.send((exc.kind, exc.message.clone()));
        }));
        let said = match put.await {
            Err(CaError::InvalidValue(said)) if path != "put_no_callback" => said,
            Ok(()) if path == "put_no_callback" => {
                let (kind, said) = task::timeout(fact_budget::FACT_BUDGET, raised_rx.recv())
                    .await
                    .expect("an exception")
                    .unwrap();
                assert_eq!(kind, types::CaExceptionKind::PutNotSent);
                String::from_utf8(said).unwrap()
            }
            other => panic!("{path}: {other:?}"),
        };
        assert!(said.contains("test:pv") && said.contains(reason), "{said}");
    }

    #[tokio::test(start_paused = true)]
    async fn a_put_whose_states_cannot_be_read_fails_and_says_why() {
        for path in PATHS {
            // No answer within EPICS_CA_CONN_TMO.
            let (ch, mut frames) = connected();
            let mut put = put_on(path, &ch, "010");
            if path != "put_no_callback" {
                assert!(start(&mut put).is_pending(), "{path}");
            }
            ch.put_no_callback(&EpicsValue::Enum(6)).unwrap();
            assert_eq!(states_reads(&mut frames).len(), 1, "{path}");
            is_refused(path, &ch, put, "timeout waiting").await;
            assert_eq!(next_sent(&mut frames).await, "state 6", "{path}");
            assert!(circuit(&ch).pending_reads().is_empty(), "{path}");
            assert!(circuit(&ch).pending_writes().is_empty(), "{path}");

            // The server's refusal.
            let mut put = put_on(path, &ch, "010");
            if path != "put_no_callback" {
                assert!(start(&mut put).is_pending(), "{path}");
            }
            let reads = states_reads(&mut frames);
            answer(&ch, reads[0], Err(CaError::ServerError(ECA_GETFAIL)));
            is_refused(path, &ch, put, "").await;

            // No read access: every path knows it at once.
            let mut frames = connect(&ch, 2);
            let put = put_on(path, &ch, "010").await;
            assert!(matches!(put, Err(CaError::InvalidValue(_))), "{put:?}");
            assert!(frames.try_recv().is_err(), "{path}");
            assert!(circuit(&ch).pending_writes().is_empty(), "{path}");
            // What the server reads as it is meant does not need the states.
            ch.put_no_callback(&EpicsValue::String("5".into())).unwrap();
            assert_eq!(next_sent(&mut frames).await, "string 5", "{path}");
        }
    }

    /// A read of the states leaves out a menu's 17th and cuts a long one, and
    /// a write-only channel has none: the server knows them.
    #[tokio::test(start_paused = true)]
    async fn a_text_the_states_read_do_not_tell_is_left_to_the_server() {
        let sixteen = || states_of((0..16).map(|state| format!("S{state}")));
        let long = "00 a state of twenty-five";
        let digits = "0000000000000000000000001";
        let one = |state: &str| states_of(std::iter::once(state.to_string()));
        for path in PATHS {
            for (text, states, sent) in [
                ("17 mm", sixteen(), "string 17 mm"),
                ("5.0", sixteen(), "state 5"),
                ("5 mm", states(), "state 5"),
                ("5 mm", sixteen(), "state 5"),
                ("65536 mm", sixteen(), "string 65536 mm"),
                (
                    "00 a state of twenty-five and more",
                    one(long),
                    "string 00 a state of twenty-five and more",
                ),
                (
                    "00000000000000000000000012",
                    one(digits),
                    "string 00000000000000000000000012",
                ),
                (
                    "10 second",
                    Err(CaError::ServerError(ECA_GETFAIL)),
                    "string 10 second",
                ),
            ] {
                let (ch, mut frames) = connected();
                let mut put = put_on(path, &ch, text);
                let _ = start(&mut put);
                let reads = states_reads(&mut frames);
                answer(&ch, reads[0], states);
                assert_eq!(next_sent(&mut frames).await, sent, "{path}");
            }

            let (ch, mut frames) = connected();
            let mut put = put_on(path, &ch, "10 second");
            let _ = start(&mut put);
            assert_eq!(states_reads(&mut frames).len(), 1, "{path}");
            assert_eq!(next_sent(&mut frames).await, "string 10 second", "{path}");

            let mut frames = connect(&ch, 2);
            let mut put = put_on(path, &ch, "10 second");
            let _ = start(&mut put);
            assert_eq!(next_sent(&mut frames).await, "string 10 second", "{path}");
        }
        // One that no DBR_STRING carries.
        let text = format!("17 {}", "m".repeat(40));
        for path in PATHS {
            let (ch, mut frames) = connected();
            let mut put = put_on(path, &ch, &text);
            if path != "put_no_callback" {
                assert!(start(&mut put).is_pending(), "{path}");
            }
            let reads = states_reads(&mut frames);
            answer(&ch, reads[0], sixteen());
            is_refused(path, &ch, put, &text).await;
            assert!(frames.try_recv().is_err(), "{path}");
        }
    }

    /// An mbbo with its values alone and a waveform of ENUM store any number.
    #[tokio::test(start_paused = true)]
    async fn a_number_is_stored_where_there_are_no_states() {
        for path in PATHS {
            for (text, sent) in [
                ("5.0", "state 5"),
                ("010", "state 10"),
                ("0x5", "state 5"),
                ("5 mm", "state 5"),
                ("65535.0", "state 65535"),
            ] {
                let (ch, mut frames) = connected();
                let mut put = put_on(path, &ch, text);
                let _ = start(&mut put);
                let reads = states_reads(&mut frames);
                answer(&ch, reads[0], states_of(std::iter::empty()));
                assert_eq!(next_sent(&mut frames).await, sent, "{path} {text}");
            }
        }
    }

    /// The server says only that the put failed; the client knows that it was
    /// given a number as text. Another text or status is the server's to name.
    #[tokio::test(start_paused = true)]
    async fn a_number_as_text_that_the_server_refuses_says_so() {
        for path in ["put_with_timeout", "put_callback", "put_with_completion"] {
            for (text, held, status, said) in [
                ("5", false, ECA_PUTFAIL, true),
                (" 5 ", false, ECA_PUTFAIL, true),
                ("20.0", true, ECA_PUTFAIL, true),
                ("5", false, ECA_NOWTACCESS, false),
                ("20.0", true, ECA_NOWTACCESS, false),
                ("Bogus", false, ECA_PUTFAIL, false),
            ] {
                let (ch, mut frames) = connected();
                let mut put = put_on(path, &ch, text);
                assert!(start(&mut put).is_pending(), "{path}");
                if held {
                    let reads = states_reads(&mut frames);
                    answer(&ch, reads[0], states());
                }
                assert!(next_sent(&mut frames).await.starts_with("string "));
                let io = circuit(&ch);
                let [ioid] = io.pending_writes()[..] else {
                    panic!("{path}: one put is in flight");
                };
                let refusal = Err(CaError::WriteFailed(status));
                (io.claim_write(ioid).unwrap()).send(types::Answer::local(refusal));
                let end = put.await.unwrap_err();
                assert_eq!(end.to_eca_status(CaOp::Write), status, "{path} {text}");
                let hint = format!("test:pv: the record has no state {text:?}");
                assert_eq!(end.to_string().contains(&hint), said, "{path}: {end}");
                assert_eq!(matches!(end, CaError::InvalidValue(_)), said, "{path}");
            }
        }
    }

    /// A server of 16 KiB takes 409 texts in one message, and libca sends one
    /// before CA 4.9 at most 407.
    #[tokio::test(start_paused = true)]
    async fn more_texts_than_every_server_takes_go_as_the_numbers_they_hold() {
        const DOUBLE: u16 = DbFieldType::Double as u16;
        const TOO_MANY: CaResult<u16> = Err(CaError::BadCount);
        for path in PATHS {
            for (minor, count, text, sent) in [
                (13, 409, "4294967296", Ok(DBR_STRING)),
                (13, 410, "4294967296", Ok(DOUBLE)),
                (13, 410, "9007199254740993", Ok(DBR_STRING)),
                (8, 407, "4294967296", Ok(DBR_STRING)),
                (8, 408, "4294967296", Ok(DOUBLE)),
                (8, 407, "9007199254740993", Ok(DBR_STRING)),
                (8, 408, "9007199254740993", TOO_MANY),
            ] {
                let (ch, mut frames) = connected();
                {
                    let mut snap = ch.snapshots.get_mut(&ch.cid).unwrap();
                    snap.native_type = DbFieldType::Double;
                    snap.element_count = 1000;
                    snap.server_minor = minor;
                }
                let mut texts = vec!["1".into(); count];
                texts[count / 2] = text.into();
                let mut put = put_value_on(path, &ch, EpicsValue::StringArray(texts.into()));
                let end = start(&mut put);
                let case = format!("{path}: {count} of {text} to 4.{minor}: {end:?}");
                let frame = frames.try_recv();
                assert_eq!(
                    frame.as_deref().ok().map(|f| word(f, 4)),
                    sent.as_ref().ok().copied(),
                    "{case}"
                );
                if sent.is_err() {
                    assert!(
                        matches!(end, std::task::Poll::Ready(Err(CaError::BadCount))),
                        "{case}"
                    );
                }
            }
        }
    }

    #[test]
    fn a_double_rounds_a_whole_part_of_more_than_53_bits() {
        for (digits, rounds) in [
            ("9007199254740992", false),
            ("9007199254740993", true),
            ("-9007199254740993", true),
            ("9007199254740993.5", true),
            ("9007199254740992.5", false),
            ("0.1", false),
            ("0.99999999999999999999", true),
            ("18446744073709549568", false),
            ("18446744073709551615", true),
            // No integer field takes it, and a DOUBLE one rounds it itself.
            ("18446744073709551617", false),
        ] {
            let v = strtod(digits.as_bytes()).value;
            assert_eq!(rounds_whole_part(digits, v), rounds, "{digits}");
        }
    }

    #[tokio::test(start_paused = true)]
    async fn an_empty_array_of_texts_is_refused_unsent() {
        for path in PATHS {
            let (ch, mut frames) = connected();
            let none = || EpicsValue::StringArray(Vec::new().into());
            let end = put_value_on(path, &ch, none()).await;
            assert!(matches!(end, Err(CaError::BadCount)), "{path}: {end:?}");
            assert!(frames.try_recv().is_err(), "{path}");
            assert!(circuit(&ch).pending_writes().is_empty(), "{path}");

            let mut frames = connect(&ch, 1);
            let end = put_value_on(path, &ch, none()).await;
            let denied: CaResult<()> = Err(CaError::WriteFailed(ECA_NOWTACCESS));
            assert_eq!(format!("{end:?}"), format!("{denied:?}"), "{path}");
            assert!(frames.try_recv().is_err(), "{path}");
        }
    }

    /// A number no server takes for a state is refused with the reason too.
    #[tokio::test(start_paused = true)]
    async fn a_number_that_is_no_state_index_is_refused() {
        for text in ["-1", "65536.0", "1e999"] {
            for path in PATHS {
                let (ch, mut frames) = connected();
                let mut put = put_on(path, &ch, text);
                if path != "put_no_callback" {
                    assert!(start(&mut put).is_pending(), "{path}");
                }
                let reads = states_reads(&mut frames);
                answer(&ch, reads[0], states());
                is_refused(path, &ch, put, text).await;
                assert!(frames.try_recv().is_err(), "{path}");
            }
        }
    }
}

#[cfg(all(test, tokio_backend))]
mod refused_before_queueing_tests {
    //! libca refuses a request before queueing it — denied by the cached
    //! `CA_PROTO_ACCESS_RIGHTS` bits (`nciu.cpp:282,329,350`), a count above
    //! the channel's, or a string past `MAX_STRING_SIZE` — and answers the
    //! status `oldChannelNotify.cpp:301-315,370-384,445-459,502-516` maps
    //! the refusal to.
    use super::*;
    use epics_base_rs::error::CaOp;

    const READ_ONLY: u32 = 1;
    const WRITE_ONLY: u32 = 2;
    const READ_WRITE: u32 = 3;
    const BOUND: Duration = Duration::from_secs(2);
    const DBR_TIME_DOUBLE: u16 = 20;

    /// What reached the server: the frames sent on the channel's circuit.
    struct Wire {
        direct: mpsc::UnboundedReceiver<Vec<u8>>,
    }

    impl Wire {
        fn assert_silent(&mut self, route: &str) {
            assert!(
                self.direct.try_recv().is_err(),
                "{route}: a frame reached the circuit"
            );
        }
    }

    /// A connected DOUBLE channel granted `rights`.
    fn connected(rights: u32) -> (CaChannel, Wire) {
        let (coord_tx, _coord_rx) = mpsc::unbounded_channel();
        let ch = CaChannel::for_test(coord_tx);
        let (write_tx, direct) = mpsc::unbounded_channel();
        ch.snapshots.insert(
            ch.cid,
            ChannelSnapshotPublic {
                sid: 1,
                native_type: DbFieldType::Double,
                element_count: 1,
                server_addr: "127.0.0.1:5064".parse().unwrap(),
                access_rights: AccessRights::from_u32(rights),
                state: ChannelState::Connected,
                connection: NonZeroU64::new(1),
                writer: DirectServerWriter::new(write_tx, types::CircuitIo::new()),
                server_minor: 13,
            },
        );
        (ch, Wire { direct })
    }

    fn status<T>(op: CaOp, result: CaResult<T>) -> Option<u32> {
        result.err().map(|e| e.to_eca_status(op))
    }

    #[tokio::test(start_paused = true)]
    async fn a_read_the_cached_rights_deny_answers_no_read_access() {
        let (ch, mut wire) = connected(WRITE_ONLY);
        let denied = Some(ECA_NORDACCESS);
        assert_eq!(
            status(CaOp::Read, ch.get_with_timeout(BOUND).await),
            denied,
            "get"
        );
        assert_eq!(
            status(
                CaOp::Read,
                ch.get_with_metadata(DbrClass::Time, BOUND).await
            ),
            denied,
            "get_with_metadata"
        );
        assert_eq!(
            status(CaOp::Read, ch.get_callback(DBR_TIME_DOUBLE, 1).map(drop)),
            denied,
            "get_callback"
        );
        let many = CaChannel::get_many_with_timeout(std::slice::from_ref(&ch), BOUND).await;
        assert_eq!(
            status(CaOp::Read, many.into_iter().next().expect("one result")),
            denied,
            "get_many_with_timeout"
        );
        wire.assert_silent("read");
    }

    #[tokio::test(start_paused = true)]
    async fn a_write_the_cached_rights_deny_answers_no_write_access() {
        let (ch, mut wire) = connected(READ_ONLY);
        let denied = Some(ECA_NOWTACCESS);
        let one = EpicsValue::Double(1.0);
        assert_eq!(
            status(CaOp::Write, ch.put_with_timeout(&one, BOUND).await),
            denied,
            "put"
        );
        assert_eq!(
            status(CaOp::Write, ch.put_callback(&one).map(drop)),
            denied,
            "put_callback"
        );
        assert_eq!(
            status(CaOp::Write, ch.put_nowait(&one).await),
            denied,
            "put_nowait"
        );
        assert_eq!(
            status(CaOp::Write, ch.put_string("1", BOUND).await),
            denied,
            "put_string"
        );
        assert_eq!(
            status(CaOp::Write, ch.put_string_nowait("1").await),
            denied,
            "put_string_nowait"
        );
        wire.assert_silent("write");
    }

    /// `nciu::read` and `nciu::write` test the right before the count and the
    /// strings (`nciu.cpp:282-287,329-337`), so a denied request answers the
    /// denial whatever else is wrong with it.
    #[tokio::test(start_paused = true)]
    async fn a_denial_outranks_a_bad_count_or_string() {
        let (ch, mut wire) = connected(WRITE_ONLY);
        assert_eq!(
            status(CaOp::Read, ch.get_callback(DBR_TIME_DOUBLE, 2).map(drop)),
            Some(ECA_NORDACCESS),
            "get_callback of 2"
        );
        wire.assert_silent("read");

        let (ch, mut wire) = connected(READ_ONLY);
        let denied = Some(ECA_NOWTACCESS);
        let two = EpicsValue::DoubleArray(vec![1.0, 2.0].into());
        let long = "x".repeat(40);
        assert_eq!(
            status(CaOp::Write, ch.put_with_timeout(&two, BOUND).await),
            denied,
            "put of 2"
        );
        assert_eq!(
            status(CaOp::Write, ch.put_nowait(&two).await),
            denied,
            "put_nowait of 2"
        );
        let strings = ["1".to_string(), "2".to_string()];
        assert_eq!(
            status(CaOp::Write, ch.put_string_array(&strings, BOUND).await),
            denied,
            "put_string_array of 2"
        );
        assert_eq!(
            status(CaOp::Write, ch.put_string(&long, BOUND).await),
            denied,
            "put_string of 40 bytes"
        );
        assert_eq!(
            status(CaOp::Write, ch.put_string_nowait(&long).await),
            denied,
            "put_string_nowait of 40 bytes"
        );
        assert_eq!(
            status(
                CaOp::Write,
                ch.put_as_dbr_nowait(0, &EpicsValue::String(long.as_str().into()))
                    .await
            ),
            denied,
            "put_as_dbr_nowait of 40 bytes"
        );
        wire.assert_silent("write");
    }

    #[tokio::test(start_paused = true)]
    async fn a_status_the_client_decides_prints_as_ca_message() {
        let (ch, _wire) = connected(WRITE_ONLY);
        let err = ch.get_with_timeout(BOUND).await.expect_err("denied");
        assert_eq!(err.to_string(), "Read access denied");
    }

    #[tokio::test(start_paused = true)]
    async fn a_count_above_the_channels_answers_bad_count() {
        let (ch, mut wire) = connected(READ_WRITE);
        let bad = Some(ECA_BADCOUNT);
        let two = EpicsValue::DoubleArray(vec![1.0, 2.0].into());
        assert_eq!(
            status(CaOp::Read, ch.get_callback(DBR_TIME_DOUBLE, 2).map(drop)),
            bad,
            "get_callback"
        );
        assert_eq!(
            status(CaOp::Write, ch.put_with_timeout(&two, BOUND).await),
            bad,
            "put"
        );
        assert_eq!(
            status(CaOp::Write, ch.put_nowait(&two).await),
            bad,
            "put_nowait"
        );
        let strings = ["1".to_string(), "2".to_string()];
        assert_eq!(
            status(CaOp::Write, ch.put_string_array(&strings, BOUND).await),
            bad,
            "put_string_array"
        );
        wire.assert_silent("count");
    }

    #[tokio::test(start_paused = true)]
    async fn a_string_past_39_bytes_answers_bad_string() {
        let (ch, mut wire) = connected(READ_WRITE);
        let bad = Some(ECA_BADSTR);
        let long = "x".repeat(40);
        assert_eq!(
            status(CaOp::Write, ch.put_string(&long, BOUND).await),
            bad,
            "put_string"
        );
        assert_eq!(
            status(CaOp::Write, ch.put_string_nowait(&long).await),
            bad,
            "put_string_nowait"
        );
        assert_eq!(
            status(
                CaOp::Write,
                ch.put_as_dbr_nowait(0, &EpicsValue::String(long.as_str().into()))
                    .await
            ),
            bad,
            "put_as_dbr_nowait"
        );
        wire.assert_silent("string");
        ch.put_string_nowait(&long[..39])
            .await
            .expect("39 bytes leave room for the NUL");
        assert!(wire.direct.try_recv().is_ok(), "the 39-byte put is sent");
    }
}

#[cfg(test)]
mod blocking_backlog_tests {
    //! A request its caller cannot await waits out its circuit's send backlog
    //! by blocking its thread, as libca's do (`oldChannelNotify.cpp:498`,
    //! `tcpiiu.cpp:1710-1744`), and one it can await without its thread, by
    //! the boundaries of that wait: the queued bytes against the limit, the
    //! circuit lost under the wait, the drain that ends it, and a request
    //! from a client callback.
    use super::*;
    use epics_base_rs::types::DBR_DOUBLE;
    use fact_budget::FACT_BUDGET;
    use types::{SEND_BACKLOG_RESUME_AT, SEND_BACKLOG_WAIT_ABOVE};

    const DBR_TIME_DOUBLE: u16 = 20;

    type Form = fn(&CaChannel) -> CaResult<()>;

    /// Every form a caller cannot await.
    const FORMS: [(&str, Form); 5] = [
        ("put_no_callback", |ch| {
            ch.put_no_callback(&EpicsValue::Double(1.0))
        }),
        ("put_as_dbr_no_callback", |ch| {
            ch.put_as_dbr_no_callback(DBR_DOUBLE, &EpicsValue::Double(1.0))
        }),
        ("put_callback", |ch| {
            ch.put_callback(&EpicsValue::Double(1.0)).map(drop)
        }),
        ("put_as_dbr_callback", |ch| {
            ch.put_as_dbr_callback(DBR_DOUBLE, &EpicsValue::Double(1.0))
                .map(drop)
        }),
        ("get_callback", |ch| {
            ch.get_callback(DBR_TIME_DOUBLE, 1).map(drop)
        }),
    ];

    type AsyncForm = for<'a> fn(
        &'a CaChannel,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = CaResult<()>> + 'a>,
    >;

    /// Every form a caller awaits, the sync group's and the ordered read's
    /// included.
    const ASYNC_FORMS: [(&str, AsyncForm); 7] = [
        ("put_nowait", |ch| {
            Box::pin(async move { ch.put_nowait(&EpicsValue::Double(1.0)).await })
        }),
        ("put_as_dbr_nowait", |ch| {
            Box::pin(async move {
                ch.put_as_dbr_nowait(DBR_DOUBLE, &EpicsValue::Double(1.0))
                    .await
            })
        }),
        ("put_with_completion", |ch| {
            Box::pin(async move {
                ch.put_with_completion(&EpicsValue::Double(1.0))
                    .await
                    .map(drop)
            })
        }),
        ("put_as_dbr_with_completion", |ch| {
            Box::pin(async move {
                ch.put_as_dbr_with_completion(DBR_DOUBLE, &EpicsValue::Double(1.0))
                    .await
                    .map(drop)
            })
        }),
        ("get_with_completion", |ch| {
            Box::pin(async move { ch.get_with_completion(DBR_TIME_DOUBLE, 1).await.map(drop) })
        }),
        ("read_plain", |ch| {
            Box::pin(async move { ch.read_plain(ReqCount::Fixed(0)).await.map(drop) })
        }),
        ("get_ordered", |ch| {
            Box::pin(async move {
                let (tx, refused) = std::sync::mpsc::channel();
                ch.get_ordered(DBR_TIME_DOUBLE, 1, move |got| {
                    let _ = tx.send(got.map(drop));
                })
                .await;
                refused.try_recv().unwrap_or(Ok(()))
            })
        }),
    ];

    /// A connected DOUBLE channel whose circuit holds `queued` bytes, and the
    /// frames sent after them.
    fn backlogged(
        queued: usize,
    ) -> (
        CaChannel,
        Arc<types::CircuitIo>,
        mpsc::UnboundedReceiver<Vec<u8>>,
    ) {
        let (coord_tx, _coord_rx) = mpsc::unbounded_channel();
        let ch = CaChannel::for_test(coord_tx);
        let (io, frames) = connect(&ch, queued);
        (ch, io, frames)
    }

    /// `ch` connected on a circuit of its own, as [`backlogged`].
    fn connect(
        ch: &CaChannel,
        queued: usize,
    ) -> (Arc<types::CircuitIo>, mpsc::UnboundedReceiver<Vec<u8>>) {
        let circuit = TestCircuit::new(queued);
        ch.publish_on(&circuit, 1, ChannelState::Connected);
        (circuit.writer.io.clone(), circuit.frames)
    }

    /// `form` called from a thread no executor runs on.
    fn on_plain_thread(ch: &CaChannel, form: Form) -> CaResult<()> {
        std::thread::scope(|s| s.spawn(|| form(ch)).join().expect("no panic"))
    }

    /// At the limit a request is sent at once. A circuit that has turned
    /// unresponsive takes none, below the limit or past it: each fails as
    /// libca's `notConnected` does and sends nothing.
    #[epics_macros_rs::epics_test]
    async fn an_unresponsive_circuit_refuses_a_request_whatever_it_holds() {
        for (what, form) in FORMS {
            let (ch, _io, mut frames) = backlogged(SEND_BACKLOG_WAIT_ABOVE);
            assert!(on_plain_thread(&ch, form).is_ok(), "{what} at the limit");
            assert!(frames.try_recv().is_ok(), "{what} at the limit is sent");

            for queued in [0, SEND_BACKLOG_WAIT_ABOVE + 1] {
                let (ch, io, mut frames) = backlogged(queued);
                io.set_unresponsive(true);
                let got = on_plain_thread(&ch, form);
                assert!(
                    matches!(got, Err(CaError::Disconnected)),
                    "{what} behind {queued}: {got:?}"
                );
                assert!(frames.try_recv().is_err(), "{what} behind {queued} is sent");
            }
        }
    }

    /// Past the limit a request is sent once the circuit has drained to
    /// `SEND_BACKLOG_RESUME_AT`.
    #[epics_macros_rs::epics_test]
    async fn past_the_limit_a_request_is_sent_once_its_circuit_drains() {
        for (what, form) in FORMS {
            let (ch, io, mut frames) = backlogged(SEND_BACKLOG_WAIT_ABOVE + 1);
            let got = std::thread::scope(|s| {
                let request = s.spawn(|| form(&ch));
                io.sent(SEND_BACKLOG_WAIT_ABOVE + 1 - SEND_BACKLOG_RESUME_AT);
                request.join().expect("no panic")
            });
            assert!(got.is_ok(), "{what}: {got:?}");
            assert!(frames.try_recv().is_ok(), "{what} is sent");
        }
    }

    /// A request its caller awaits is sent at once at the limit; past it,
    /// it waits without its thread, which a blocking form would hold, and is
    /// sent once the circuit drains to `SEND_BACKLOG_RESUME_AT`.
    #[epics_macros_rs::epics_test]
    async fn past_the_limit_an_async_form_waits_without_its_thread() {
        use std::task::{Context, Poll, Waker};
        let cx = &mut Context::from_waker(Waker::noop());
        for (what, form) in ASYNC_FORMS {
            let (ch, _io, mut frames) = backlogged(SEND_BACKLOG_WAIT_ABOVE);
            let got = form(&ch).as_mut().poll(cx);
            assert!(
                matches!(got, Poll::Ready(Ok(()))),
                "{what} at the limit: {got:?}"
            );
            assert!(frames.try_recv().is_ok(), "{what} at the limit is sent");

            let (ch, io, mut frames) = backlogged(SEND_BACKLOG_WAIT_ABOVE + 1);
            let mut request = form(&ch);
            assert!(
                request.as_mut().poll(cx).is_pending(),
                "{what} past the limit"
            );
            assert!(frames.try_recv().is_err(), "{what} past the limit is sent");
            io.sent(SEND_BACKLOG_WAIT_ABOVE + 1 - SEND_BACKLOG_RESUME_AT);
            let got = request.as_mut().poll(cx);
            assert!(matches!(got, Poll::Ready(Ok(()))), "{what}: {got:?}");
            assert!(frames.try_recv().is_ok(), "{what} is sent");
        }
    }

    /// Past the limit a request started and then only kept, as a task keeps a
    /// read it stored, is sent when the circuit drains, and so is every form
    /// made after it: its caller may be waiting for that one.
    #[epics_macros_rs::epics_test]
    async fn past_the_limit_a_request_kept_unpolled_holds_up_none_behind_it() {
        use std::task::{Context, Poll, Waker};
        let cx = &mut Context::from_waker(Waker::noop());
        let backlog = SEND_BACKLOG_WAIT_ABOVE + 1;
        for (kept, keep) in ASYNC_FORMS {
            let (ch, io, mut frames) = backlogged(backlog);
            let mut stored = keep(&ch);
            assert!(stored.as_mut().poll(cx).is_pending(), "{kept}");
            let mut subscribes = std::pin::pin!(ch.send_backlog_drained());
            assert!(subscribes.as_mut().poll(cx).is_pending(), "{kept}");
            let mut behind = ASYNC_FORMS.map(|(what, form)| (what, form(&ch)));
            for (what, request) in &mut behind {
                assert!(
                    request.as_mut().poll(cx).is_pending(),
                    "{what} after {kept}"
                );
            }
            let mut waiting = io.waiting();
            std::thread::scope(|s| {
                let blocked = FORMS.map(|(what, form)| {
                    let ch = &ch;
                    let caller = s.spawn(move || form(ch));
                    waiting += 1;
                    while io.waiting() < waiting {
                        std::thread::yield_now();
                    }
                    (what, caller)
                });
                io.sent(backlog);
                for (what, caller) in blocked {
                    let got = caller.join().expect("no panic");
                    assert!(got.is_ok(), "{what} after {kept}: {got:?}");
                }
            });
            let got = subscribes.poll(cx);
            assert!(
                matches!(got, Poll::Ready(Ok(()))),
                "a subscribe after {kept}: {got:?}"
            );
            for (what, request) in &mut behind {
                let got = request.as_mut().poll(cx);
                assert!(
                    matches!(got, Poll::Ready(Ok(()))),
                    "{what} after {kept}: {got:?}"
                );
            }
            let sent = std::iter::from_fn(|| frames.try_recv().ok()).count();
            assert_eq!(sent, 1 + ASYNC_FORMS.len() + FORMS.len(), "{kept}");
            assert!(
                matches!(stored.as_mut().poll(cx), Poll::Ready(Ok(()))),
                "{kept}"
            );
        }
    }

    /// Dropped while it waits past the limit, a request is not sent and leaves
    /// no waiter.
    #[epics_macros_rs::epics_test]
    async fn past_the_limit_a_dropped_request_leaves_nothing() {
        let cx = &mut std::task::Context::from_waker(std::task::Waker::noop());
        for (what, form) in ASYNC_FORMS {
            let (ch, io, mut frames) = backlogged(SEND_BACKLOG_WAIT_ABOVE + 1);
            let mut request = form(&ch);
            assert!(request.as_mut().poll(cx).is_pending(), "{what}");
            drop(request);
            assert_eq!(io.waiting(), 0, "{what}");
            assert!(io.pending_reads().is_empty(), "{what}");
            assert!(io.pending_writes().is_empty(), "{what}");
            io.sent(SEND_BACKLOG_WAIT_ABOVE + 1);
            assert!(frames.try_recv().is_err(), "{what}");
        }
    }

    /// Each request that waits as its circuit is lost fails, and the channel's
    /// next circuit is sent none of them.
    #[epics_macros_rs::epics_test]
    async fn past_the_limit_a_lost_circuit_fails_each_request_and_the_next_sends_none() {
        use std::task::{Context, Poll, Waker};
        let cx = &mut Context::from_waker(Waker::noop());
        let backlog = SEND_BACKLOG_WAIT_ABOVE + 1;
        let (ch, io, mut frames) = backlogged(backlog);
        let mut awaited = ASYNC_FORMS.map(|(what, form)| (what, form(&ch)));
        for (what, request) in &mut awaited {
            assert!(request.as_mut().poll(cx).is_pending(), "{what}");
        }
        let (next, mut next_frames) = std::thread::scope(|s| {
            let ch = &ch;
            let blocked = FORMS.map(|(what, form)| (what, s.spawn(move || form(ch))));
            while io.waiting() < awaited.len() + blocked.len() {
                std::thread::yield_now();
            }
            io.close(types::FencePoint::none());
            let next = connect(ch, 0);
            for (what, caller) in blocked {
                let got = caller.join().expect("no panic");
                assert!(matches!(got, Err(CaError::Disconnected)), "{what}: {got:?}");
            }
            next
        });
        for (what, request) in &mut awaited {
            let got = request.as_mut().poll(cx);
            let lost = matches!(got, Poll::Ready(Err(CaError::Disconnected)));
            assert!(lost, "{what}: {got:?}");
        }
        drop(awaited);
        io.sent(backlog);
        assert!(frames.try_recv().is_err() && next_frames.try_recv().is_err());
        for io in [io, next] {
            assert_eq!(io.waiting(), 0);
            assert!(io.pending_reads().is_empty() && io.pending_writes().is_empty());
        }
    }

    /// A link's put asks for its value as the circuit queues it: at once up to
    /// the limit, past it as the circuit drains, and never when it is dropped
    /// or the circuit lost before.
    #[epics_macros_rs::epics_test]
    async fn past_the_limit_a_link_put_takes_its_value_as_it_is_sent() {
        use std::task::{Context, Poll, Waker};
        let cx = &mut Context::from_waker(Waker::noop());
        let backlog = SEND_BACKLOG_WAIT_ABOVE + 1;
        type Ends = fn(&types::CircuitIo);
        let ends: [(usize, bool, Option<Ends>, Option<f64>); 4] = [
            (SEND_BACKLOG_WAIT_ABOVE, false, None, Some(1.0)),
            (
                backlog,
                false,
                Some(|io| io.sent(SEND_BACKLOG_WAIT_ABOVE + 1)),
                Some(2.0),
            ),
            (
                backlog,
                false,
                Some(|io| io.close(types::FencePoint::none())),
                None,
            ),
            (backlog, true, None, None),
        ];
        for (queued, dropped, end, sent) in ends {
            let (ch, io, mut frames) = backlogged(queued);
            let link = Arc::new(parking_lot::Mutex::new(vec![1.0]));
            let held = link.clone();
            let mut put = Box::pin(ch.put_link(ch.circuit().unwrap(), move |_, _| {
                let newest = held.lock().drain(..).next_back().expect("a value");
                Ok::<_, ()>((EpicsValue::Double(newest), LinkPutOp::Plain))
            }));
            let first = put.as_mut().poll(cx);
            assert_eq!(first.is_ready(), end.is_none() && !dropped);
            link.lock().push(2.0);
            if dropped {
                drop(put);
                io.sent(backlog);
            } else if let Some(end) = end {
                end(&io);
                link.lock().push(3.0);
                let got = put.as_mut().poll(cx);
                let as_told = match sent {
                    Some(_) => matches!(got, Poll::Ready(Ok(Ok(None)))),
                    None => matches!(got, Poll::Ready(Err(CaError::Disconnected))),
                };
                assert!(as_told, "{sent:?}");
            }
            let value = |frame: Vec<u8>| f64::from_be_bytes(frame[16..24].try_into().unwrap());
            assert_eq!(frames.try_recv().ok().map(value), sent);
            assert!(frames.try_recv().is_err());
            let kept = match (sent, dropped) {
                (Some(1.0), _) => vec![2.0],
                (Some(_), _) => vec![3.0],
                (None, true) => vec![1.0, 2.0],
                (None, false) => vec![1.0, 2.0, 3.0],
            };
            assert_eq!(*link.lock(), kept);
        }
    }

    /// A client callback never waits, as on libca's callback thread: its
    /// request is sent at once past the limit.
    #[epics_macros_rs::epics_test]
    async fn a_client_callback_sends_at_once_past_the_limit() {
        for (what, form) in FORMS {
            let (ch, _io, mut frames) = backlogged(SEND_BACKLOG_WAIT_ABOVE + 1);
            let (tx, got) = std::sync::mpsc::channel();
            std::thread::spawn(move || {
                callbacks::CallbackLane::inline().run(move || {
                    let _ = tx.send(form(&ch));
                })
            });
            let got = got.recv_timeout(FACT_BUDGET).expect("never waits");
            assert!(got.is_ok(), "{what}: {got:?}");
            assert!(frames.try_recv().is_ok(), "{what} is sent");
        }
    }
}

#[cfg(test)]
mod review_race_tests {
    // A dead circuit A's close is read after the channel's CreateChannel
    // went to a new circuit B at the same address, and B's CREATE_CHAN reply
    // after it; then the boundaries of the circuit a create rides.
    use super::*;

    fn addr() -> SocketAddr {
        "127.0.0.1:5064".parse().unwrap()
    }

    struct Rig {
        coord_tx: mpsc::UnboundedSender<CoordRequest>,
        found_tx: mpsc::UnboundedSender<SearchResponse>,
        event_tx: mpsc::UnboundedSender<TransportEvent>,
        commands: mpsc::UnboundedReceiver<TransportCommand>,
        subids: Subids,
        snapshots: ChannelSnapshots,
        raised: Arc<parking_lot::Mutex<Vec<u32>>>,
        search_rx: mpsc::UnboundedReceiver<SearchRequest>,
        probed: mpsc::UnboundedReceiver<()>,
        read_past: std::collections::VecDeque<TransportCommand>,
        _coordinator: Box<dyn std::any::Any>,
    }

    const PROBE: u32 = 0xBA77_1E00;
    const PROBE_PV: &str = "RIG:PROBE";

    /// A command the coordinator sent; `TransportCommand` has no `Debug`.
    struct Sent(TransportCommand);

    impl std::fmt::Debug for Sent {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            std::mem::discriminant(&self.0).fmt(f)
        }
    }

    impl Rig {
        /// The coordinator takes each input to its end before the next, so
        /// its answers to probes sent behind the test's `found_tx` and
        /// `event_tx` sends come after everything those sends caused.
        async fn settle(&mut self) {
            self.found_tx
                .send(SearchResponse::MultiplyDefined {
                    pv_name: PROBE_PV.into(),
                    prev_addr: addr(),
                    new_addr: addr(),
                    under_way: types::ReportsUnderWay::default().start(PROBE).unwrap(),
                })
                .unwrap();
            self.event_tx
                .send(channel_created(PROBE, &types::CircuitIo::new(), PROBE))
                .unwrap();
            assert!(
                matches!(
                    epics_base_rs::runtime::task::timeout(
                        fact_budget::FACT_BUDGET,
                        self.probed.recv()
                    )
                    .await,
                    Ok(Some(()))
                ),
                "the coordinator never answered the search-side probe"
            );
            self.cleared().await;
        }

        /// The coordinator has read what was sent on `coord_tx` before.
        async fn read_requests(&self) {
            let (reply, read) = oneshot::channel();
            self.coord_tx
                .send(CoordRequest::GetIocConnectionCount { reply })
                .unwrap();
            read.await.unwrap();
        }

        /// A reader posts its frames in stream order, so a create reply
        /// written behind `server`'s frames is answered after them.
        async fn settle_reader(&mut self, server: &mut tokio::io::DuplexStream) {
            use tokio::io::AsyncWriteExt;
            server
                .write_all(&transport::versioned_create_reply(PROBE))
                .await
                .unwrap();
            self.cleared().await;
        }

        /// Read the commands up to the probe's `ClearChannel`, keeping the
        /// ones before it for the test.
        async fn cleared(&mut self) {
            let answer =
                |s: &Sent| matches!(s.0, TransportCommand::ClearChannel { cid: PROBE, .. });
            let commands = &mut self.commands;
            let seen = fact_budget::barrier::until_async(
                "the coordinator answers its probe",
                |_: &Sent| false,
                answer,
                async |remaining| {
                    epics_base_rs::runtime::task::timeout(remaining, commands.recv())
                        .await
                        .ok()?
                        .map(Sent)
                },
            )
            .await;
            self.read_past
                .extend(seen.into_iter().filter(|s| !answer(s)).map(|s| s.0));
        }

        async fn command(&mut self) -> Option<TransportCommand> {
            if let Some(sent) = self.read_past.pop_front() {
                return Some(sent);
            }
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, self.commands.recv())
                .await
                .ok()
                .flatten()
        }

        fn try_command(&mut self) -> Option<TransportCommand> {
            self.read_past
                .pop_front()
                .or_else(|| self.commands.try_recv().ok())
        }
    }

    fn rig() -> Rig {
        let (mut r, coordinator) = unstarted();
        let coordinator = epics_base_rs::runtime::task::Reactor::current()
            .expect("reactor")
            .spawn(coordinator);
        r._coordinator = Box::new(coordinator);
        r
    }

    /// A rig and its coordinator, which nothing runs yet.
    fn unstarted() -> (Rig, impl Future<Output = ()> + Send + 'static) {
        let (coord_tx, coord_rx) = mpsc::unbounded_channel();
        let (found_tx, found_rx) = mpsc::unbounded_channel();
        let (event_tx, event_rx) = mpsc::unbounded_channel();
        let (search_tx, search_rx) = mpsc::unbounded_channel();
        let (transport_tx, commands) = mpsc::unbounded_channel();
        let snapshots: ChannelSnapshots = Arc::new(dashmap::DashMap::new());
        let subids = Subids::new();
        let raised: Arc<parking_lot::Mutex<Vec<u32>>> = Arc::default();
        let sink = raised.clone();
        let (probed_tx, probed) = mpsc::unbounded_channel();
        let slot = types::CaExceptionSlot::default();
        slot.replace(Arc::new(move |exc: &types::CaException| {
            if exc
                .pv_name
                .as_ref()
                .is_some_and(|n| n.as_bytes() == PROBE_PV.as_bytes())
            {
                let _ = probed_tx.send(());
            } else {
                sink.lock().push(exc.status.unwrap_or(0));
            }
        }));
        #[cfg(ca_beacon_monitor)]
        let (beacon_ctrl_tx, beacon_ctrl_rx) = mpsc::unbounded_channel();
        #[cfg(ca_beacon_monitor)]
        std::mem::forget(beacon_ctrl_rx);
        let coordinator = run_coordinator(
            coord_rx,
            found_rx,
            event_rx,
            search_tx,
            transport_tx,
            types::InFlightOps::new(),
            types::IdAllocator::new(),
            subids.begun().clone(),
            snapshots.clone(),
            Arc::new(CaDiagnostics::default()),
            slot,
            Arc::new(dashmap::DashMap::new()),
            callbacks::CallbackThread::inline(),
            #[cfg(ca_beacon_monitor)]
            beacon_ctrl_tx,
        );
        let rig = Rig {
            coord_tx,
            subids,
            found_tx,
            event_tx,
            commands,
            snapshots,
            raised,
            search_rx,
            probed,
            read_past: Default::default(),
            _coordinator: Box::new(()),
        };
        (rig, coordinator)
    }

    /// How many are in the queue before the last one.
    const BEFORE: usize = 32;

    /// End `coordinator`, which has its `Shutdown`, while the send of `last`
    /// on `queue` is under way: it is stalled as it gets the memory for it.
    fn end_during_a_send<M: Send + 'static>(
        coordinator: impl Future<Output = ()>,
        queue: &mpsc::UnboundedSender<M>,
        last: M,
    ) {
        use alloc_count::stall::{Gate, wait_for};

        let gate = Gate::leaked();
        let sender = queue.clone();
        let sends = std::thread::spawn(move || {
            gate.arm_this_thread(size_of::<M>());
            sender.send(last).is_ok()
        });
        gate.wait_stalled("the send allocated nothing");
        let sender = queue.clone();
        let releases = std::thread::spawn(move || {
            wait_for(|| sender.is_closed(), "the coordinator never ended");
            gate.release();
        });
        assert!(coordinator.now_or_never().is_some());
        releases.join().unwrap();
        assert!(!sends.join().unwrap(), "the end refuses the message");
    }

    /// A caller holds a sender itself, so a request the channel kept past
    /// the coordinator would leave it waiting for good.
    #[test]
    fn a_request_sent_as_the_coordinator_ends_is_answered() {
        let (r, coordinator) = unstarted();
        for _ in 1..BEFORE {
            let (reply, _) = oneshot::channel();
            let count = CoordRequest::GetIocConnectionCount { reply };
            assert!(r.coord_tx.send(count).is_ok());
        }
        assert!(r.coord_tx.send(CoordRequest::Shutdown).is_ok());
        let (reply, mut answer) = oneshot::channel();
        end_during_a_send(
            coordinator,
            &r.coord_tx,
            CoordRequest::GetIocConnectionCount { reply },
        );
        assert_eq!(answer.try_recv(), Err(oneshot::error::TryRecvError::Closed));
    }

    /// The read loop waits for its event to be applied, holding a sender.
    #[test]
    fn an_event_sent_as_the_coordinator_ends_is_applied() {
        let (r, coordinator) = unstarted();
        for _ in 0..BEFORE {
            let failed = TransportEvent::DialFailed {
                server_addr: addr(),
            };
            assert!(r.event_tx.send(failed).is_ok());
        }
        assert!(r.coord_tx.send(CoordRequest::Shutdown).is_ok());
        let (applied, applying) = types::applying();
        let last = TransportEvent::ServerDisconnect {
            cid: 1,
            server_addr: addr(),
            circuit: types::CircuitIo::new(),
            applied,
        };
        end_during_a_send(coordinator, &r.event_tx, last);
        assert!(applying.wait().now_or_never().is_some());
    }

    fn created(io: &Arc<CircuitIo>, sid: u32) -> TransportEvent {
        channel_created(1, io, sid)
    }

    fn channel_created(cid: u32, io: &Arc<CircuitIo>, sid: u32) -> TransportEvent {
        TransportEvent::ChannelCreated(Box::new(types::ChannelCreated {
            cid,
            sid: Some(sid),
            native_type: DbFieldType::Double,
            element_count: 1,
            access: AccessRights::from_u32(3),
            server_addr: addr(),
            priority: 0,
            writer: DirectServerWriter::new(mpsc::unbounded_channel().0, io.clone()),
            claim: None,
            applied: types::applying().0,
        }))
    }

    fn closed(io: &Arc<CircuitIo>) -> TransportEvent {
        TransportEvent::TcpClosed {
            server_addr: addr(),
            priority: 0,
            circuit: transport::close::Owner::forged(io.clone()),
        }
    }

    async fn register_and_find(r: &mut Rig) {
        let (conn_tx, _conn_rx) =
            state::ConnEvents::new(16, 256, callbacks::CallbackLane::inline());
        std::mem::forget(_conn_rx);
        r.coord_tx
            .send(CoordRequest::RegisterChannel {
                cid: 1,
                pv_name: "RACE:PV".into(),
                priority: 0,
                search: SearchReason::Initial,
                pass: None,
                conn_tx,
            })
            .unwrap();
        first_search(&mut r.search_rx).await;
        r.found_tx
            .send(SearchResponse::Found {
                cid: 1,
                server_addr: addr(),
                set_up: types::ReplySetUp::CURRENT,
            })
            .unwrap();
        assert!(matches!(
            r.command().await,
            Some(TransportCommand::CreateChannel { cid: 1, .. })
        ));
    }

    /// C `cac::destroyIIU` raises ECA_DISCONN for a circuit that dies with a
    /// channel on it (`cac.cpp:1238-1242`). The channel here connected on B,
    /// so B's close must raise it.
    #[epics_macros_rs::epics_test]
    async fn a_channel_connected_on_b_after_as_close_raises_eca_disconn_when_b_dies() {
        let mut r = rig();
        register_and_find(&mut r).await;
        let a = types::CircuitIo::new();
        let b = types::CircuitIo::new();
        r.event_tx.send(closed(&a)).unwrap();
        r.event_tx.send(created(&b, 9)).unwrap();
        r.settle().await;
        assert!(
            r.snapshots
                .get(&1)
                .is_some_and(|s| Arc::ptr_eq(&s.writer.io, &b)),
            "the channel connected on B"
        );
        r.raised.lock().clear();
        r.event_tx.send(closed(&b)).unwrap();
        r.settle().await;
        assert_eq!(
            r.raised.lock().clone(),
            vec![crate::protocol::ECA_DISCONN],
            "B died with the channel on it"
        );
    }

    /// One create per channel at a time: C installs a channel on one iiu
    /// (`cac::transferChanToVirtCircuit`), and a second search reply while it
    /// is there is a duplicate (`cac.cpp:620-641`).
    #[epics_macros_rs::epics_test]
    async fn as_close_does_not_put_a_second_create_on_the_circuit_carrying_the_first() {
        let mut r = rig();
        register_and_find(&mut r).await;
        let a = types::CircuitIo::new();
        r.event_tx.send(closed(&a)).unwrap();
        r.settle().await;
        // The reconnect search A's close scheduled answers before B's
        // CREATE_CHAN reply does.
        r.found_tx
            .send(SearchResponse::Found {
                cid: 1,
                server_addr: addr(),
                set_up: types::ReplySetUp::CURRENT,
            })
            .unwrap();
        r.settle().await;
        let mut creates = 0;
        while let Some(cmd) = r.try_command() {
            if matches!(cmd, TransportCommand::CreateChannel { cid: 1, .. }) {
                creates += 1;
            }
        }
        assert_eq!(
            creates, 0,
            "a second CreateChannel went out while the first is in flight on B"
        );
    }

    /// C hands a channel still waiting on its create reply back to search
    /// with no callback (`tcpiiu::disconnectAllChannels`, `tcpiiu.cpp:1822-
    /// 1833`: `installDisconnectedChannel` only); a channel that never
    /// connected hears no disconnect.
    #[epics_macros_rs::epics_test]
    async fn as_close_tells_a_channel_that_never_connected_nothing() {
        let mut r = rig();
        let (conn_tx, mut conn_rx) =
            state::ConnEvents::new(16, 256, callbacks::CallbackLane::inline());
        r.coord_tx
            .send(CoordRequest::RegisterChannel {
                cid: 1,
                pv_name: "RACE:PV".into(),
                priority: 0,
                search: SearchReason::Initial,
                pass: None,
                conn_tx,
            })
            .unwrap();
        first_search(&mut r.search_rx).await;
        r.found_tx
            .send(SearchResponse::Found {
                cid: 1,
                server_addr: addr(),
                set_up: types::ReplySetUp::CURRENT,
            })
            .unwrap();
        assert!(matches!(
            r.command().await,
            Some(TransportCommand::CreateChannel { cid: 1, .. })
        ));
        while conn_rx.try_recv().is_ok() {}
        let a = types::CircuitIo::new();
        r.event_tx.send(closed(&a)).unwrap();
        r.settle().await;
        let mut heard = Vec::new();
        while let Ok(ev) = conn_rx.try_recv() {
            heard.push(format!("{ev:?}"));
        }
        assert!(
            heard.is_empty(),
            "a never-connected channel heard {heard:?}"
        );
    }

    fn queued(io: &Arc<CircuitIo>) -> TransportEvent {
        TransportEvent::CreateQueued {
            cid: 1,
            circuit: io.clone(),
        }
    }

    fn dial_failed() -> TransportEvent {
        TransportEvent::DialFailed {
            server_addr: addr(),
        }
    }

    fn create_ch_fail(io: &Arc<CircuitIo>) -> TransportEvent {
        TransportEvent::CreateChFail {
            cid: 1,
            circuit: io.clone(),
        }
    }

    async fn register_found(r: &mut Rig) -> broadcast::Receiver<ConnectionEvent> {
        let (conn_tx, mut conn_rx) =
            state::ConnEvents::new(16, 256, callbacks::CallbackLane::inline());
        r.coord_tx
            .send(CoordRequest::RegisterChannel {
                cid: 1,
                pv_name: "RACE:PV".into(),
                priority: 0,
                search: SearchReason::Initial,
                pass: None,
                conn_tx,
            })
            .unwrap();
        first_search(&mut r.search_rx).await;
        find_again(r).await;
        while conn_rx.try_recv().is_ok() {}
        conn_rx
    }

    /// A search reply that sends a fresh create: the channel was searching.
    async fn find_again(r: &mut Rig) {
        r.found_tx
            .send(SearchResponse::Found {
                cid: 1,
                server_addr: addr(),
                set_up: types::ReplySetUp::CURRENT,
            })
            .unwrap();
        assert!(matches!(
            r.command().await,
            Some(TransportCommand::CreateChannel { cid: 1, .. })
        ));
    }

    fn heard(conn_rx: &mut broadcast::Receiver<ConnectionEvent>) -> Vec<ConnectionEvent> {
        let mut out = Vec::new();
        while let Ok(ev) = conn_rx.try_recv() {
            out.push(ev);
        }
        out
    }

    /// `(searches scheduled for cid 1, failed-dial penalties)`.
    fn searches(r: &mut Rig) -> (usize, usize) {
        let (mut scheduled, mut penalties) = (0, 0);
        while let Ok(req) = r.search_rx.try_recv() {
            match req {
                SearchRequest::Schedule { cid: 1, .. } => scheduled += 1,
                SearchRequest::DialFailed { .. } => penalties += 1,
                _ => {}
            }
        }
        (scheduled, penalties)
    }

    /// C counts a create-pending channel in `tcpiiu::channelCount`, so
    /// `cac::destroyIIU` raises ECA_DISCONN for it (`cac.cpp:1238-1242`), and
    /// `disconnectAllChannels` sends it back to search with no callback
    /// (`tcpiiu.cpp:1822-1833`).
    #[epics_macros_rs::epics_test]
    async fn the_close_of_the_circuit_carrying_a_create_searches_again_silently() {
        let mut r = rig();
        let mut conn_rx = register_found(&mut r).await;
        let b = types::CircuitIo::new();
        r.event_tx.send(queued(&b)).unwrap();
        r.event_tx.send(closed(&b)).unwrap();
        r.settle().await;
        assert_eq!(r.raised.lock().clone(), vec![crate::protocol::ECA_DISCONN]);
        assert_eq!(heard(&mut conn_rx), vec![]);
        assert_eq!(searches(&mut r), (1, 0));
        find_again(&mut r).await;
    }

    /// The circuit a create was routed onto closed before the coordinator
    /// read the routing: the create is lost with it, so the channel searches
    /// again.
    #[epics_macros_rs::epics_test]
    async fn a_create_routed_onto_a_closed_circuit_searches_again() {
        let mut r = rig();
        let mut conn_rx = register_found(&mut r).await;
        let a = types::CircuitIo::new();
        r.event_tx.send(closed(&a)).unwrap();
        r.event_tx.send(queued(&a)).unwrap();
        r.settle().await;
        assert!(
            r.raised.lock().is_empty(),
            "A carried nothing when it closed"
        );
        assert_eq!(heard(&mut conn_rx), vec![]);
        assert_eq!(searches(&mut r), (1, 0));
        find_again(&mut r).await;
    }

    /// A failed dial is a circuit death (`tcpiiu.cpp:436-450` runs
    /// `cac::destroyIIU`); the create failure after it only puts the server
    /// in the penalty box.
    #[epics_macros_rs::epics_test]
    async fn a_failed_dial_raises_eca_disconn_and_penalises_the_server_once() {
        let mut r = rig();
        let mut conn_rx = register_found(&mut r).await;
        let a = types::CircuitIo::new();
        r.event_tx.send(queued(&a)).unwrap();
        r.event_tx.send(closed(&a)).unwrap();
        r.event_tx.send(dial_failed()).unwrap();
        r.settle().await;
        assert_eq!(r.raised.lock().clone(), vec![crate::protocol::ECA_DISCONN]);
        assert_eq!(heard(&mut conn_rx), vec![]);
        assert_eq!(searches(&mut r), (1, 1));
    }

    /// A circuit this process could not build sends its creates to the
    /// disconnect governor, whether the coordinator reads the create before
    /// the close or after it.
    #[epics_macros_rs::epics_test]
    async fn an_unbuilt_circuits_creates_wait_for_the_governor() {
        for create_first in [true, false] {
            let mut r = rig();
            let _conn_rx = register_found(&mut r).await;
            while r.search_rx.try_recv().is_ok() {}
            let a = types::CircuitIo::new();
            a.govern_on_close();
            if create_first {
                r.event_tx.send(queued(&a)).unwrap();
                r.event_tx.send(closed(&a)).unwrap();
            } else {
                r.event_tx.send(closed(&a)).unwrap();
                r.event_tx.send(queued(&a)).unwrap();
            }
            r.settle().await;
            let mut reasons = Vec::new();
            while let Ok(req) = r.search_rx.try_recv() {
                if let SearchRequest::Schedule { cid: 1, reason, .. } = req {
                    reasons.push(reason);
                }
            }
            assert_eq!(
                reasons,
                [SearchReason::Undialable],
                "create first: {create_first}"
            );
        }
    }

    /// The failed dial's server is penalised, not the one the channel found
    /// again before the failure was read.
    #[epics_macros_rs::epics_test]
    async fn a_failed_dial_penalises_the_server_it_dialed() {
        let mut r = rig();
        let _conn_rx = register_found(&mut r).await;
        let a = types::CircuitIo::new();
        r.event_tx.send(queued(&a)).unwrap();
        r.event_tx.send(closed(&a)).unwrap();
        r.settle().await;
        let elsewhere: SocketAddr = "127.0.0.2:5064".parse().unwrap();
        r.found_tx
            .send(SearchResponse::Found {
                cid: 1,
                server_addr: elsewhere,
                set_up: types::ReplySetUp::CURRENT,
            })
            .unwrap();
        assert!(matches!(
            r.command().await,
            Some(TransportCommand::CreateChannel { cid: 1, server_addr, .. }) if server_addr == elsewhere
        ));
        r.event_tx.send(dial_failed()).unwrap();
        r.settle().await;
        let mut penalised = Vec::new();
        while let Ok(req) = r.search_rx.try_recv() {
            if let SearchRequest::DialFailed { server_addr } = req {
                penalised.push(server_addr);
            }
        }
        assert_eq!(penalised, [addr()]);
    }

    /// A failed dial penalises its server even when the channel whose create
    /// it carried was dropped first.
    #[epics_macros_rs::epics_test]
    async fn a_failed_dial_penalises_its_server_after_the_channel_is_dropped() {
        let mut r = rig();
        let _conn_rx = register_found(&mut r).await;
        r.coord_tx
            .send(CoordRequest::DropChannel { cid: 1 })
            .unwrap();
        r.settle().await;
        while r.search_rx.try_recv().is_ok() {}
        r.event_tx.send(dial_failed()).unwrap();
        r.settle().await;
        let mut penalised = Vec::new();
        while let Ok(req) = r.search_rx.try_recv() {
            if let SearchRequest::DialFailed { server_addr } = req {
                penalised.push(server_addr);
            }
        }
        assert_eq!(penalised, [addr()]);
    }

    /// A server's CREATE_CH_FAIL is one channel's (`cac::verifyAndDisconnectChan`,
    /// `cac.cpp:1173-1196`): that channel goes to the disconnect governor, and
    /// the server is not reported failed, so another channel's search reply
    /// from it still creates.
    #[epics_macros_rs::epics_test]
    async fn a_refused_create_governs_its_channel_and_leaves_the_server_open() {
        let mut r = rig();
        let _conn_rx = register_found(&mut r).await;
        let (conn_tx, _conn_rx2) =
            state::ConnEvents::new(16, 256, callbacks::CallbackLane::inline());
        r.coord_tx
            .send(CoordRequest::RegisterChannel {
                cid: 2,
                pv_name: "RACE:PV".into(),
                priority: 0,
                search: SearchReason::Initial,
                pass: None,
                conn_tx,
            })
            .unwrap();
        first_search(&mut r.search_rx).await;
        let a = types::CircuitIo::new();
        r.event_tx.send(queued(&a)).unwrap();
        r.event_tx.send(create_ch_fail(&a)).unwrap();
        r.settle().await;
        let mut sent = Vec::new();
        while let Ok(req) = r.search_rx.try_recv() {
            sent.push(match req {
                SearchRequest::Schedule { cid, reason, .. } => format!("schedule {cid} {reason:?}"),
                SearchRequest::Connected { cid, .. } => format!("connected {cid}"),
                SearchRequest::DialFailed { server_addr } => format!("dial failed {server_addr}"),
                _ => continue,
            });
        }
        assert_eq!(sent, ["schedule 1 Refused"]);

        r.found_tx
            .send(SearchResponse::Found {
                cid: 2,
                server_addr: addr(),
                set_up: types::ReplySetUp::CURRENT,
            })
            .unwrap();
        assert!(matches!(
            r.command().await,
            Some(TransportCommand::CreateChannel { cid: 2, .. })
        ));
    }

    /// Only the circuit carrying the create answers it (C
    /// `tcpiiu::connectNotify`): a reply, or a refusal by either side, read on
    /// another open circuit leaves the channel waiting for its own.
    #[epics_macros_rs::epics_test]
    async fn only_the_circuit_carrying_a_create_answers_it() {
        let mut r = rig();
        let mut conn_rx = register_found(&mut r).await;
        let (a, b) = (types::CircuitIo::new(), types::CircuitIo::new());
        r.event_tx.send(queued(&b)).unwrap();
        r.event_tx.send(create_ch_fail(&a)).unwrap();
        r.event_tx
            .send(TransportEvent::ChannelRefused(Box::new(
                types::ChannelRefused {
                    cid: 1,
                    sid: Some(5),
                    data_type: 0xffff,
                    server_addr: addr(),
                    priority: 0,
                    circuit: a.clone(),
                    applied: types::applying().0,
                },
            )))
            .unwrap();
        r.event_tx.send(created(&a, 5)).unwrap();
        r.settle().await;
        assert_eq!(heard(&mut conn_rx), vec![]);
        assert_eq!(searches(&mut r), (0, 0));
        assert!(r.snapshots.get(&1).is_none(), "connected on A");
        r.event_tx.send(created(&b, 9)).unwrap();
        r.settle().await;
        assert!(
            r.snapshots
                .get(&1)
                .is_some_and(|s| Arc::ptr_eq(&s.writer.io, &b))
        );
    }

    /// The channel connected on A, A closed, and it connected again on B, a
    /// newer circuit to the same server and priority. What it hears, the
    /// searches and the raises are drained.
    async fn connected_on_b_after_a(
        r: &mut Rig,
    ) -> (
        broadcast::Receiver<ConnectionEvent>,
        Arc<CircuitIo>,
        Arc<CircuitIo>,
    ) {
        let mut conn_rx = register_found(r).await;
        let (a, b) = (types::CircuitIo::new(), types::CircuitIo::new());
        r.event_tx.send(created(&a, 5)).unwrap();
        r.settle().await;
        r.event_tx.send(closed(&a)).unwrap();
        r.settle().await;
        find_again(r).await;
        r.event_tx.send(created(&b, 9)).unwrap();
        r.settle().await;
        assert!(
            r.snapshots
                .get(&1)
                .is_some_and(|s| Arc::ptr_eq(&s.writer.io, &b)),
            "the channel connected on B"
        );
        heard(&mut conn_rx);
        searches(r);
        r.raised.lock().clear();
        (conn_rx, a, b)
    }

    fn unresponsive(io: &Arc<CircuitIo>) -> TransportEvent {
        TransportEvent::CircuitUnresponsive {
            server_addr: addr(),
            priority: 0,
            circuit: io.clone(),
            applied: types::applying().0,
        }
    }

    fn responsive(io: &Arc<CircuitIo>) -> TransportEvent {
        TransportEvent::CircuitResponsive {
            server_addr: addr(),
            priority: 0,
            circuit: io.clone(),
            applied: types::applying().0,
        }
    }

    fn server_disconnect(io: &Arc<CircuitIo>) -> TransportEvent {
        TransportEvent::ServerDisconnect {
            cid: 1,
            server_addr: addr(),
            circuit: io.clone(),
            applied: types::applying().0,
        }
    }

    fn rights(io: &Arc<CircuitIo>, bits: u32) -> TransportEvent {
        TransportEvent::AccessRightsChanged(Box::new(types::AccessRightsUpdate {
            cid: 1,
            access: AccessRights::from_u32(bits),
            circuit: io.clone(),
            applied: types::applying().0,
        }))
    }

    const DOWN: [ConnectionEvent; 2] = [
        ConnectionEvent::Disconnected,
        ConnectionEvent::AccessRightsChanged {
            read: false,
            write: false,
        },
    ];

    /// C marks only the stalled iiu's channels unresponsive
    /// (`tcpiiu::unresponsiveCircuitNotify`, `tcpiiu.cpp:899-941`).
    #[epics_macros_rs::epics_test]
    async fn a_closed_circuits_stall_leaves_the_channel_on_its_successor() {
        let mut r = rig();
        let (mut conn_rx, a, b) = connected_on_b_after_a(&mut r).await;
        r.event_tx.send(unresponsive(&a)).unwrap();
        r.settle().await;
        assert_eq!(
            r.raised.lock().clone(),
            Vec::<u32>::new(),
            "A's stall raised for B"
        );
        assert_eq!(heard(&mut conn_rx), vec![]);
        r.event_tx.send(unresponsive(&b)).unwrap();
        r.settle().await;
        assert_eq!(
            r.raised.lock().clone(),
            vec![crate::protocol::ECA_UNRESPTMO]
        );
        assert_eq!(heard(&mut conn_rx), DOWN);
    }

    /// C's `tcpiiu::responsiveCircuitNotify` reconnects only that iiu's
    /// unresponsive channels (`tcpiiu.cpp:861-877`).
    #[epics_macros_rs::epics_test]
    async fn a_closed_circuits_recovery_leaves_its_successors_stall() {
        let mut r = rig();
        let (mut conn_rx, a, b) = connected_on_b_after_a(&mut r).await;
        r.event_tx.send(unresponsive(&b)).unwrap();
        r.settle().await;
        assert_eq!(heard(&mut conn_rx), DOWN);
        r.event_tx.send(responsive(&a)).unwrap();
        r.settle().await;
        assert_eq!(
            heard(&mut conn_rx),
            vec![],
            "A's recovery reconnected the channel stalled on B"
        );
        r.event_tx.send(responsive(&b)).unwrap();
        r.settle().await;
        assert!(heard(&mut conn_rx).contains(&ConnectionEvent::Connected));
    }

    /// A SERVER_DISCONN is the retirement of a cid by the server it was
    /// created on (`cac::verifyAndDisconnectChan`, `cac.cpp:1170-1193`).
    #[epics_macros_rs::epics_test]
    async fn a_closed_circuits_server_disconnect_leaves_the_channel_on_its_successor() {
        let mut r = rig();
        let (mut conn_rx, a, b) = connected_on_b_after_a(&mut r).await;
        r.event_tx.send(server_disconnect(&a)).unwrap();
        r.settle().await;
        assert_eq!(heard(&mut conn_rx), vec![], "A retired the channel on B");
        assert_eq!(searches(&mut r), (0, 0));
        r.event_tx.send(server_disconnect(&b)).unwrap();
        r.settle().await;
        assert_eq!(heard(&mut conn_rx), DOWN);
        assert_eq!(searches(&mut r), (1, 0));
    }

    /// The rights a channel holds are the ones its own server granted
    /// (`cac::accessRightsRespAction`, `cac.cpp:1122-1137`).
    #[epics_macros_rs::epics_test]
    async fn a_closed_circuits_access_rights_leave_the_channel_on_its_successor() {
        let mut r = rig();
        let (mut conn_rx, a, b) = connected_on_b_after_a(&mut r).await;
        r.event_tx.send(rights(&a, 0)).unwrap();
        r.settle().await;
        assert_eq!(heard(&mut conn_rx), vec![], "A set the rights on B");
        r.event_tx.send(rights(&b, 0)).unwrap();
        r.settle().await;
        assert_eq!(heard(&mut conn_rx), DOWN[1..]);
    }

    /// What a subscription's callback was handed.
    type Updates = Arc<parking_lot::Mutex<Vec<String>>>;

    /// The circuit the next `Subscribe` command rides, for `subid`.
    async fn subscribed_on(r: &mut Rig, subid: u32) -> Arc<CircuitIo> {
        match r.command().await {
            Some(TransportCommand::Subscribe {
                subid: sent,
                circuit,
                ..
            }) if sent == subid => circuit,
            _ => panic!("no Subscribe for {subid}"),
        }
    }

    /// A subscription made on circuit A.
    async fn subscribed_on_a(r: &mut Rig) -> (Updates, u32, Arc<CircuitIo>) {
        register_found(r).await;
        let a = types::CircuitIo::new();
        r.event_tx.send(created(&a, 5)).unwrap();
        r.settle().await;
        let (updates, subid) = subscribe(r, 1, false).await;
        assert!(Arc::ptr_eq(&subscribed_on(r, subid).await, &a));
        (updates, subid, a)
    }

    async fn subscribe(r: &Rig, cid: u32, processes_record: bool) -> (Updates, u32) {
        let updates = Updates::default();
        let sink = updates.clone();
        let consumer = subscription::Consumer::callback(
            Box::new(move |update: CaResult<Snapshot>| {
                sink.lock().push(match update {
                    Ok(s) => format!("{:?}", s.value),
                    Err(e) => format!("{e:?}"),
                })
            }),
            Arc::default(),
            &state::ConnEvents::new(16, 256, callbacks::CallbackLane::inline())
                .0
                .view(),
            4,
        );
        let subid = r.subids.take().unwrap();
        let id = subid.get();
        let sink = subscription::OwnedSink::new(consumer, 0.0);
        let begun = r.subids.begun().add(cid, &subid, &sink);
        r.coord_tx
            .send(CoordRequest::Subscribe(subscription::NewSubscription {
                subid,
                cid,
                kind: subscription::SubscribeType::Fixed {
                    dbr_type: DbrType::new(epics_base_rs::types::DBR_DOUBLE).unwrap(),
                    count: 1,
                },
                mask: DBE_VALUE,
                sink,
                processes_record,
                begun: Some(begun),
            }))
            .unwrap();
        r.read_requests().await;
        (updates, id)
    }

    /// A subscription made on A, whose reader reads `status` and `value` for
    /// it in the very poll that retires A, then re-created on B, a newer
    /// circuit to the same server and priority.
    async fn subscribed_on_b_after_a(
        r: &mut Rig,
        status: u32,
        value: f64,
    ) -> (Updates, u32, Arc<CircuitIo>) {
        let (updates, subid, a) = subscribed_on_a(r).await;
        transport::spawn_retiring_circuit(
            a,
            r.event_tx.clone(),
            transport::monitor_frame(subid, status, value),
        );
        let search_rx = &mut r.search_rx;
        let rescheduled = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while let Some(req) = search_rx.recv().await {
                if matches!(
                    req,
                    SearchRequest::Schedule {
                        cid: 1,
                        reason: SearchReason::Reconnect,
                        ..
                    }
                ) {
                    return true;
                }
            }
            false
        })
        .await;
        assert!(
            matches!(rescheduled, Ok(true)),
            "A's close never reached the channel"
        );
        r.settle().await;
        find_again(r).await;
        let b = types::CircuitIo::new();
        r.event_tx.send(created(&b, 9)).unwrap();
        assert!(
            Arc::ptr_eq(&subscribed_on(r, subid).await, &b),
            "re-created on B"
        );
        r.settle().await;
        (updates, subid, b)
    }

    /// C's send thread waits for the receive thread to exit before
    /// `cac::destroyIIU` disconnects the circuit's channels
    /// (`tcpiiu.cpp:205-229`), so what a closed circuit read reaches its
    /// subscription ahead of the disconnect, never on its successor.
    #[epics_macros_rs::epics_test]
    async fn a_closed_circuits_monitor_update_does_not_reach_the_subscription_on_its_successor() {
        use epics_base_rs::error::eca::ECA_NORMAL;
        use tokio::io::AsyncWriteExt;
        let mut r = rig();
        let (updates, subid, b) = subscribed_on_b_after_a(&mut r, ECA_NORMAL, 1.0).await;
        let (mut on_b, _b) = transport::spawn_reader(b, r.event_tx.clone());
        on_b.write_all(&transport::monitor_frame(subid, ECA_NORMAL, 2.0))
            .await
            .unwrap();
        r.settle_reader(&mut on_b).await;
        assert_eq!(
            updates.lock().clone(),
            [
                "Double(1.0)".to_string(),
                format!("{:?}", CaError::Disconnected),
                "Double(2.0)".to_string(),
            ],
            "A's update reached the subscription after A's close"
        );
    }

    /// The status sibling: `cac::eventAddRespAction` hands a non-NORMAL
    /// update to the subscription's exception callback (`cac.cpp:971-975`).
    #[epics_macros_rs::epics_test]
    async fn a_closed_circuits_monitor_status_does_not_reach_the_subscription_on_its_successor() {
        use epics_base_rs::error::eca::ECA_NORDACCESS;
        use tokio::io::AsyncWriteExt;
        let mut r = rig();
        let (updates, subid, b) = subscribed_on_b_after_a(&mut r, ECA_NORDACCESS, 0.0).await;
        let (mut on_b, _b) = transport::spawn_reader(b, r.event_tx.clone());
        on_b.write_all(&transport::monitor_frame(subid, ECA_NORDACCESS, 0.0))
            .await
            .unwrap();
        r.settle_reader(&mut on_b).await;
        let denied = format!("{:?}", CaError::ServerError(ECA_NORDACCESS));
        assert_eq!(
            updates.lock().clone(),
            [
                denied.clone(),
                format!("{:?}", CaError::Disconnected),
                denied,
            ],
            "A's status reached the subscription after A's close"
        );
    }

    /// The other side of that boundary: C's unresponsive path runs
    /// `disconnectAllIO` (`nciu.cpp:168-169`), which leaves a subscription
    /// in `ioTable` (`cac.cpp:693-695`) on a circuit the channel never left,
    /// so the server's next update still reaches it.
    #[epics_macros_rs::epics_test]
    async fn an_unresponsive_circuits_subscription_takes_its_updates_after_recovery() {
        use epics_base_rs::error::eca::ECA_NORMAL;
        use tokio::io::AsyncWriteExt;
        let mut r = rig();
        let (updates, subid, a) = subscribed_on_a(&mut r).await;
        r.event_tx.send(unresponsive(&a)).unwrap();
        r.event_tx.send(responsive(&a)).unwrap();
        r.settle().await;
        updates.lock().clear();
        let (mut on_a, _a) = transport::spawn_reader(a, r.event_tx.clone());
        on_a.write_all(&transport::monitor_frame(subid, ECA_NORMAL, 3.0))
            .await
            .unwrap();
        r.settle_reader(&mut on_a).await;
        assert_eq!(updates.lock().clone(), ["Double(3.0)"]);
    }

    /// A request the coordinator sent the search engine; `SearchRequest`
    /// has no `Debug`.
    #[cfg(ca_beacon_monitor)]
    struct Searched(SearchRequest);

    #[cfg(ca_beacon_monitor)]
    impl std::fmt::Debug for Searched {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            match &self.0 {
                SearchRequest::Schedule { cid, .. } => write!(f, "Schedule({cid})"),
                SearchRequest::Cancel { cid } => write!(f, "Cancel({cid})"),
                other => std::mem::discriminant(other).fmt(f),
            }
        }
    }

    fn register(r: &Rig, cid: u32, name: &str) {
        let (conn_tx, conn_rx) = state::ConnEvents::new(16, 256, callbacks::CallbackLane::inline());
        std::mem::forget(conn_rx);
        r.coord_tx
            .send(CoordRequest::RegisterChannel {
                cid,
                pv_name: name.into(),
                priority: 0,
                search: SearchReason::Initial,
                pass: None,
                conn_tx,
            })
            .unwrap();
    }

    fn open_link(r: &Rig, cid: u32, pass: Option<u64>) {
        let (conn_tx, conn_rx) = state::ConnEvents::new(16, 256, callbacks::CallbackLane::inline());
        std::mem::forget(conn_rx);
        r.coord_tx
            .send(CoordRequest::RegisterChannel {
                cid,
                pv_name: format!("SET:{cid}").as_str().into(),
                priority: 0,
                search: SearchReason::Link,
                pass,
                conn_tx,
            })
            .unwrap();
    }

    /// The links `cids`, opened in one pass.
    async fn open_pass(r: &Rig, cids: std::ops::RangeInclusive<u32>) {
        for cid in cids {
            open_link(r, cid, Some(7));
        }
        r.coord_tx
            .send(CoordRequest::EndLinkPass { pass: 7 })
            .unwrap();
        settle_requests(r).await;
    }

    /// So many links beside a set's that the client may hold it for eleven
    /// seconds: no slow machine lets it go before the test does.
    async fn open_many(r: &Rig) {
        (100_000..140_000).for_each(|cid| open_link(r, cid, None));
        settle_requests(r).await;
    }

    async fn create(r: &mut Rig, cid: u32, io: &Arc<CircuitIo>) {
        r.found_tx.send(found(cid)).unwrap();
        r.settle().await;
        r.event_tx
            .send(channel_created(cid, io, 100 + cid))
            .unwrap();
        r.settle().await;
    }

    /// The channels whose EVENT_ADD the coordinator has sent by now.
    async fn event_adds(r: &mut Rig) -> Vec<u32> {
        settle_requests(r).await;
        r.settle().await;
        std::iter::from_fn(|| r.try_command())
            .filter_map(|command| match command {
                TransportCommand::Subscribe { sid, .. } => Some(sid - 100),
                TransportCommand::Unsubscribe { .. } => panic!("an EVENT_CANCEL"),
                _ => None,
            })
            .collect()
    }

    /// [`event_adds`] by cid: a link's own goes ahead of those held for it
    /// only if its set still waits by then.
    async fn released(r: &mut Rig) -> Vec<u32> {
        let mut cids = event_adds(r).await;
        cids.sort_unstable();
        cids
    }

    /// The names the coordinator has the search engine ask for at once.
    fn sought(r: &mut Rig) -> Vec<u32> {
        std::iter::from_fn(|| r.search_rx.try_recv().ok())
            .filter_map(|request| match request {
                SearchRequest::Seek(ask) => Some([ask.awaited, ask.rest].concat()),
                _ => None,
            })
            .flatten()
            .collect()
    }

    #[epics_macros_rs::epics_test]
    async fn a_link_that_processes_its_record_waits_for_its_set() {
        let mut r = rig();
        let io = types::CircuitIo::new();
        open_pass(&r, 1..=4).await;
        open_many(&r).await;
        subscribe(&r, 1, true).await;
        subscribe(&r, 2, false).await;
        create(&mut r, 1, &io).await;
        assert_eq!(sought(&mut r), [2, 3, 4]);
        create(&mut r, 2, &io).await;
        assert_eq!(event_adds(&mut r).await, [2], "a plain input waits");
        // Subscribed once its channel is up, as a link's monitor is.
        create(&mut r, 3, &io).await;
        subscribe(&r, 3, true).await;
        assert_eq!(event_adds(&mut r).await, Vec::<u32>::new());
        create(&mut r, 4, &io).await;
        assert_eq!(event_adds(&mut r).await, [1, 3]);
        assert_eq!(sought(&mut r), Vec::<u32>::new());
    }

    /// What goes out when link 2, the last that link 1's set waits for,
    /// leaves by `leave`.
    async fn released_as_2_leaves(leave: impl AsyncFnOnce(&mut Rig, &Arc<CircuitIo>)) -> Vec<u32> {
        let mut r = rig();
        let io = types::CircuitIo::new();
        open_pass(&r, 1..=2).await;
        open_many(&r).await;
        subscribe(&r, 1, true).await;
        create(&mut r, 1, &io).await;
        assert_eq!(event_adds(&mut r).await, Vec::<u32>::new());
        leave(&mut r, &io).await;
        event_adds(&mut r).await
    }

    async fn find_2(r: &mut Rig) {
        r.found_tx.send(found(2)).unwrap();
        r.settle().await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_link_that_leaves_its_set_counts_as_answered() {
        assert_eq!(
            released_as_2_leaves(async |r, _| {
                r.coord_tx
                    .send(CoordRequest::DropChannel { cid: 2 })
                    .unwrap();
            })
            .await,
            [1],
            "removed while searched"
        );
        assert_eq!(
            released_as_2_leaves(async |r, _| {
                find_2(r).await;
                r.coord_tx
                    .send(CoordRequest::DropChannel { cid: 2 })
                    .unwrap();
            })
            .await,
            [1],
            "removed while created"
        );
        assert_eq!(
            released_as_2_leaves(async |r, io| {
                find_2(r).await;
                r.event_tx
                    .send(TransportEvent::CreateQueued {
                        cid: 2,
                        circuit: io.clone(),
                    })
                    .unwrap();
                r.event_tx
                    .send(TransportEvent::CreateChFail {
                        cid: 2,
                        circuit: io.clone(),
                    })
                    .unwrap();
            })
            .await,
            [1],
            "refused by the server"
        );
        assert_eq!(
            released_as_2_leaves(async |r, io| {
                find_2(r).await;
                r.event_tx
                    .send(TransportEvent::CreateQueued {
                        cid: 2,
                        circuit: io.clone(),
                    })
                    .unwrap();
                r.event_tx
                    .send(TransportEvent::ChannelRefused(Box::new(
                        types::ChannelRefused {
                            cid: 2,
                            sid: Some(102),
                            data_type: 99,
                            server_addr: addr(),
                            priority: 0,
                            circuit: io.clone(),
                            applied: types::applying().0,
                        },
                    )))
                    .unwrap();
            })
            .await,
            [1],
            "refused by the client"
        );
        assert_eq!(
            released_as_2_leaves(async |r, _| {
                let other = types::CircuitIo::new();
                find_2(r).await;
                r.event_tx
                    .send(TransportEvent::CreateQueued {
                        cid: 2,
                        circuit: other.clone(),
                    })
                    .unwrap();
                r.event_tx.send(closed(&other)).unwrap();
            })
            .await,
            [1],
            "its circuit lost"
        );
    }

    #[epics_macros_rs::epics_test]
    async fn a_set_holds_a_link_one_second_in_silence() {
        let mut r = rig();
        let io = types::CircuitIo::new();
        open_pass(&r, 1..=2).await;
        let (_, subid) = subscribe(&r, 1, true).await;
        let before = std::time::Instant::now();
        r.found_tx.send(found(1)).unwrap();
        r.settle().await;
        assert_eq!(creates(&mut r), [1]);
        r.event_tx.send(channel_created(1, &io, 101)).unwrap();
        assert!(Arc::ptr_eq(&subscribed_on(&mut r, subid).await, &io));
        assert!(before.elapsed() >= std::time::Duration::from_secs(1));
    }

    #[epics_macros_rs::epics_test]
    async fn a_set_holds_an_unanswered_link_for_a_short_silence() {
        let mut r = rig();
        let io = types::CircuitIo::new();
        open_pass(&r, 1..=2).await;
        open_many(&r).await;
        let (_, subid) = subscribe(&r, 1, true).await;
        create(&mut r, 1, &io).await;
        assert_eq!(event_adds(&mut r).await, Vec::<u32>::new());
        let before = std::time::Instant::now();
        r.found_tx
            .send(SearchResponse::Unanswered { cid: 2 })
            .unwrap();
        assert!(Arc::ptr_eq(&subscribed_on(&mut r, subid).await, &io));
        assert!(before.elapsed() < std::time::Duration::from_secs(8));
    }

    /// The coordinator is back late, to a link created in the meantime. Only
    /// on tokio does it share the thread this test blocks.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_set_waits_for_an_answer_not_read_yet() {
        let mut r = rig();
        let io = types::CircuitIo::new();
        open_pass(&r, 1..=2).await;
        open_many(&r).await;
        subscribe(&r, 1, true).await;
        subscribe(&r, 2, true).await;
        create(&mut r, 1, &io).await;
        r.found_tx.send(found(2)).unwrap();
        r.settle().await;
        // not-a-wait: the coordinator's stall, longer than a set's second.
        std::thread::sleep(std::time::Duration::from_millis(1010));
        r.event_tx.send(channel_created(2, &io, 102)).unwrap();
        assert_eq!(event_adds(&mut r).await, [2, 1], "1 was let go before 2");
    }

    #[epics_macros_rs::epics_test]
    async fn a_set_takes_no_link_opened_after_it() {
        let mut r = rig();
        let io = types::CircuitIo::new();
        open_pass(&r, 1..=2).await;
        subscribe(&r, 1, true).await;
        create(&mut r, 1, &io).await;
        open_link(&r, 3, None);
        settle_requests(&r).await;
        create(&mut r, 2, &io).await;
        assert_eq!(event_adds(&mut r).await, [1]);
        subscribe(&r, 3, true).await;
        create(&mut r, 3, &io).await;
        assert_eq!(event_adds(&mut r).await, [3]);
    }

    #[epics_macros_rs::epics_test]
    async fn links_lost_with_one_circuit_wait_for_each_other() {
        let mut r = rig();
        let lost = types::CircuitIo::new();
        let stays = types::CircuitIo::new();
        open_pass(&r, 1..=3).await;
        open_many(&r).await;
        for cid in 1..=3 {
            subscribe(&r, cid, true).await;
        }
        create(&mut r, 1, &lost).await;
        create(&mut r, 2, &lost).await;
        assert_eq!(event_adds(&mut r).await, Vec::<u32>::new());
        create(&mut r, 3, &stays).await;
        assert_eq!(released(&mut r).await, [1, 2, 3]);
        assert_eq!(sought(&mut r), [2, 3]);

        r.event_tx.send(closed(&lost)).unwrap();
        r.settle().await;
        subscribe(&r, 3, true).await;
        assert_eq!(event_adds(&mut r).await, [3], "a circuit that stays up");
        let next = types::CircuitIo::new();
        create(&mut r, 1, &next).await;
        assert_eq!(sought(&mut r), [2]);
        assert_eq!(event_adds(&mut r).await, Vec::<u32>::new());
        create(&mut r, 2, &next).await;
        assert_eq!(released(&mut r).await, [1, 2]);
    }

    /// Two servers behind one address: an answer speaks for the circuit its
    /// channel was lost with, once, and not for the address it came from.
    #[epics_macros_rs::epics_test]
    async fn an_answer_asks_for_the_rest_of_the_lost_circuit() {
        let mut r = rig();
        let [one, two] = [(); 2].map(|()| types::CircuitIo::new());
        for cid in 1..=6 {
            register(&r, cid, &format!("LOST:{cid}"));
        }
        settle_requests(&r).await;
        for cid in 1..=6 {
            create(&mut r, cid, if cid < 4 { &one } else { &two }).await;
        }
        assert_eq!(sought(&mut r), Vec::<u32>::new());
        r.event_tx.send(closed(&one)).unwrap();
        r.event_tx.send(closed(&two)).unwrap();
        r.settle().await;

        let next = types::CircuitIo::new();
        create(&mut r, 2, &next).await;
        assert_eq!(sought(&mut r), [1, 3]);
        create(&mut r, 3, &next).await;
        assert_eq!(sought(&mut r), Vec::<u32>::new());

        r.coord_tx
            .send(CoordRequest::DropChannel { cid: 5 })
            .unwrap();
        settle_requests(&r).await;
        r.event_tx.send(closed(&next)).unwrap();
        r.settle().await;
        create(&mut r, 6, &two).await;
        assert_eq!(sought(&mut r), [4]);
        create(&mut r, 3, &two).await;
        assert_eq!(sought(&mut r), [2], "1 was not on the circuit lost last");
    }

    #[epics_macros_rs::epics_test]
    async fn a_held_subscription_that_is_cancelled_sends_nothing() {
        let mut r = rig();
        let io = types::CircuitIo::new();
        open_pass(&r, 1..=2).await;
        open_many(&r).await;
        create(&mut r, 1, &io).await;
        let (_, subid) = subscribe(&r, 1, true).await;
        r.coord_tx
            .send(CoordRequest::Unsubscribe { subid })
            .unwrap();
        assert_eq!(event_adds(&mut r).await, Vec::<u32>::new());
        create(&mut r, 2, &io).await;
        assert_eq!(event_adds(&mut r).await, Vec::<u32>::new());
    }

    #[epics_macros_rs::epics_test]
    async fn a_set_lets_go_only_what_it_held() {
        let mut r = rig();
        let io = types::CircuitIo::new();
        open_pass(&r, 1..=2).await;
        open_many(&r).await;
        subscribe(&r, 1, true).await;
        subscribe(&r, 1, false).await;
        create(&mut r, 1, &io).await;
        assert_eq!(event_adds(&mut r).await, [1], "the plain input");
        r.event_tx.send(unresponsive(&io)).unwrap();
        r.event_tx.send(responsive(&io)).unwrap();
        assert_eq!(event_adds(&mut r).await, Vec::<u32>::new());
        create(&mut r, 2, &io).await;
        assert_eq!(event_adds(&mut r).await, [1], "the one held");
    }

    fn found(cid: u32) -> SearchResponse {
        SearchResponse::Found {
            cid,
            server_addr: addr(),
            set_up: types::ReplySetUp::CURRENT,
        }
    }

    /// The coordinator answers this after everything the `coord_tx` sends
    /// before it caused.
    async fn settle_requests(r: &Rig) {
        let (reply, answered) = oneshot::channel();
        r.coord_tx
            .send(CoordRequest::GetIocConnectionCount { reply })
            .unwrap();
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, answered)
            .await
            .expect("the coordinator answers")
            .unwrap();
    }

    /// A beacon's first sighting reaches the search engine as one anomaly
    /// and schedules no channel, so none whose name `create_channel` refused.
    #[cfg(ca_beacon_monitor)]
    #[epics_macros_rs::epics_test]
    async fn a_first_sighting_rescan_searches_no_refused_name() {
        let mut r = rig();
        register(&r, 10, "");
        register(&r, 11, &"L".repeat(2000));
        register(&r, 12, "RESCAN:SENTINEL");
        r.coord_tx
            .send(CoordRequest::ForceRescanServer {
                server_addr: addr(),
                kind: beacon_monitor::BeaconAnomalyKind::FirstSighting,
            })
            .unwrap();
        // Its drop cancels the sentinel's search after all the rescan sent.
        r.coord_tx
            .send(CoordRequest::DropChannel { cid: 12 })
            .unwrap();
        let search_rx = &mut r.search_rx;
        let seen = fact_budget::barrier::until_async(
            "a rescan searches no refused name",
            |s: &Searched| matches!(s.0, SearchRequest::Schedule { cid: 10 | 11, .. }),
            |s: &Searched| matches!(s.0, SearchRequest::Cancel { cid: 12 }),
            async |remaining| {
                epics_base_rs::runtime::task::timeout(remaining, search_rx.recv())
                    .await
                    .ok()?
                    .map(Searched)
            },
        )
        .await;
        assert!(
            seen.iter()
                .any(|s| matches!(s.0, SearchRequest::BeaconAnomaly)),
            "the rescan ran: {seen:?}"
        );
    }

    /// The cids whose CREATE_CHAN the coordinator has sent since the last call.
    fn creates(r: &mut Rig) -> Vec<u32> {
        std::iter::from_fn(|| r.try_command())
            .filter_map(|sent| match sent {
                TransportCommand::CreateChannel { cid, .. } => Some(cid),
                _ => None,
            })
            .collect()
    }

    /// No search reply moves a refused channel toward its server.
    #[epics_macros_rs::epics_test]
    async fn a_found_reply_creates_no_refused_channel() {
        let mut r = rig();
        register(&r, 20, "");
        register(&r, 21, &"L".repeat(2000));
        register(&r, 22, "FOUND:SENTINEL");
        settle_requests(&r).await;
        for cid in 20..=22 {
            r.found_tx.send(found(cid)).unwrap();
        }
        r.settle().await;
        assert_eq!(creates(&mut r), [22]);
    }

    /// A search reply read after its channel was dropped is forgotten, as C
    /// looks its cid up and finds none (`cac.cpp:611-618`): the next channel
    /// of that cid is created where its own reply says.
    #[epics_macros_rs::epics_test]
    async fn a_found_reply_of_a_dropped_channel_creates_none() {
        let mut r = rig();
        register(&r, 1, "DROPPED:PV");
        r.coord_tx
            .send(CoordRequest::DropChannel { cid: 1 })
            .unwrap();
        settle_requests(&r).await;
        r.found_tx.send(found(1)).unwrap();
        r.settle().await;
        register(&r, 1, "NEXT:PV");
        settle_requests(&r).await;
        assert!(creates(&mut r).is_empty());
        r.found_tx.send(found(1)).unwrap();
        r.settle().await;
        assert_eq!(creates(&mut r), [1]);
    }

    /// A subscriber on channel 1 queues its EVENT_ADD itself; the coordinator
    /// takes the subscription over later, here when the test says so.
    mod a_subscriber_asks {
        use super::*;
        use epics_base_rs::error::eca::ECA_NORMAL;
        use tokio::io::AsyncWriteExt;

        struct Subscriber {
            ch: CaChannel,
            held: mpsc::UnboundedReceiver<CoordRequest>,
        }

        impl Subscriber {
            fn new(r: &Rig) -> Self {
                let (coord_tx, held) = mpsc::unbounded_channel();
                let mut ch = CaChannel::for_test(coord_tx);
                ch.cid = 1;
                ch.subids = r.subids.clone();
                ch.snapshots = r.snapshots.clone();
                Self { ch, held }
            }

            fn subscribe(&self) -> CaResult<MonitorHandle> {
                at_once(self.ch.subscribe_with_mask_dbr_type(DBE_VALUE, double(), 0))
            }

            /// The coordinator has taken what this one asked it.
            async fn hand_over(&mut self, r: &mut Rig) {
                while let Ok(request) = self.held.try_recv() {
                    r.coord_tx.send(request).unwrap();
                }
                r.read_requests().await;
                r.settle().await;
            }
        }

        fn double() -> DbrType {
            DbrType::new(epics_base_rs::types::DBR_DOUBLE).unwrap()
        }

        /// What `subscribe` returns at its first poll, what it asks the
        /// coordinator being held.
        fn at_once<T>(subscribe: impl std::future::Future<Output = T>) -> T {
            let subscribe = std::pin::pin!(subscribe);
            let cx = &mut std::task::Context::from_waker(std::task::Waker::noop());
            match subscribe.poll(cx) {
                std::task::Poll::Ready(made) => made,
                std::task::Poll::Pending => panic!("a subscribe waits for the coordinator"),
            }
        }

        type Frames = mpsc::UnboundedReceiver<Vec<u8>>;

        /// Channel 1 created on `io` with `sid`, and what is queued there.
        async fn create_on(r: &mut Rig, io: &Arc<CircuitIo>, sid: u32, count: u32) -> Frames {
            let (write_tx, frames) = mpsc::unbounded_channel();
            let TransportEvent::ChannelCreated(mut created) = created(io, sid) else {
                unreachable!()
            };
            created.writer = DirectServerWriter::new(write_tx, io.clone());
            created.element_count = count;
            r.event_tx
                .send(TransportEvent::ChannelCreated(created))
                .unwrap();
            r.settle().await;
            frames
        }

        async fn connected(r: &mut Rig) -> (Arc<CircuitIo>, Frames) {
            register_found(r).await;
            let io = types::CircuitIo::new();
            let frames = create_on(r, &io, 5, 1).await;
            (io, frames)
        }

        /// The `(command, sid, subid)` of each frame queued.
        fn queued(frames: &mut Frames) -> Vec<(u16, u32, u32)> {
            std::iter::from_fn(|| frames.try_recv().ok())
                .map(|frame| {
                    let (hdr, _) = CaHeader::from_bytes_extended(&frame).unwrap();
                    (hdr.cmmd, hdr.cid, hdr.available)
                })
                .collect()
        }

        /// What the coordinator had sent of channel 1's subscriptions.
        fn sent(r: &mut Rig) -> Vec<(&'static str, u32, u32, Arc<CircuitIo>)> {
            std::iter::from_fn(|| r.try_command())
                .filter_map(|command| match command {
                    TransportCommand::Subscribe {
                        sid,
                        subid,
                        circuit,
                        ..
                    } => Some(("add", sid, subid, circuit)),
                    TransportCommand::Unsubscribe {
                        sid,
                        subid,
                        circuit,
                        ..
                    } => Some(("cancel", sid, subid, circuit)),
                    TransportCommand::SubscriptionUpdate { sid, circuit, .. } => {
                        Some(("read", sid, 0, circuit))
                    }
                    _ => None,
                })
                .collect()
        }

        fn is_sent(
            sent: &[(&'static str, u32, u32, Arc<CircuitIo>)],
            want: &[(&'static str, u32, u32, &Arc<CircuitIo>)],
        ) {
            let same = sent.len() == want.len()
                && sent
                    .iter()
                    .zip(want)
                    .all(|(s, w)| (s.0, s.1, s.2) == (w.0, w.1, w.2) && Arc::ptr_eq(&s.3, w.3));
            let shown: Vec<_> = sent.iter().map(|s| (s.0, s.1, s.2)).collect();
            assert!(same, "sent {shown:?}");
        }

        /// What `monitor` has been told by now.
        fn told(monitor: &mut MonitorHandle) -> Vec<String> {
            use futures_util::FutureExt;
            std::iter::from_fn(|| monitor.recv().now_or_never().flatten())
                .map(|update| match update {
                    Ok(s) => format!("{:?}", s.value),
                    Err(e) => format!("{e:?}"),
                })
                .collect()
        }

        fn lost() -> String {
            format!("{:?}", CaError::Disconnected)
        }

        #[epics_macros_rs::epics_test]
        async fn an_event_ahead_of_the_take_over_is_the_subscribers() {
            let mut r = rig();
            let (io, mut frames) = connected(&mut r).await;
            let mut s = Subscriber::new(&r);
            let mut monitor = s.subscribe().unwrap();
            let subid = monitor.subid;
            assert_eq!(queued(&mut frames), [(CA_PROTO_EVENT_ADD, 5, subid)]);

            let (mut server, _reader) = transport::spawn_reader(io.clone(), r.event_tx.clone());
            for (value, take_over) in [(1.0, false), (2.0, true)] {
                if take_over {
                    s.hand_over(&mut r).await;
                }
                server
                    .write_all(&transport::monitor_frame(subid, ECA_NORMAL, value))
                    .await
                    .unwrap();
                r.settle_reader(&mut server).await;
                assert_eq!(told(&mut monitor), [format!("Double({value:?})")]);
            }
            is_sent(&sent(&mut r), &[]);
        }

        fn put_answer(ioid: u32, status: u32) -> Vec<u8> {
            let mut answer = CaHeader::new(CA_PROTO_WRITE_NOTIFY);
            answer.data_type = epics_base_rs::types::DBR_DOUBLE;
            answer.count = 1;
            answer.cid = status;
            answer.available = ioid;
            answer.to_bytes().to_vec()
        }

        #[epics_macros_rs::epics_test]
        async fn an_in_order_puts_answer_keeps_its_place_among_the_updates() {
            let mut r = rig();
            let (io, mut frames) = connected(&mut r).await;
            let mut s = Subscriber::new(&r);
            let seen: Arc<parking_lot::Mutex<Vec<String>>> = Arc::default();
            let sees = seen.clone();
            let _monitor = at_once(s.ch.subscribe_direct_dbr_type(
                DBE_VALUE,
                double(),
                0,
                Box::new(move |got: CaResult<Snapshot>| {
                    sees.lock().push(match got {
                        Ok(s) => format!("{:?}", s.value),
                        Err(e) => format!("{e:?}"),
                    });
                }),
            ))
            .unwrap();
            s.hand_over(&mut r).await;
            let subid = queued(&mut frames)[0].2;

            let put = |dbr_type, name: &'static str| {
                let sees = seen.clone();
                let done = move |ended| sees.lock().push(format!("{name} {ended:?}"));
                let value = EpicsValue::Double(7.0);
                at_once(s.ch.put_in_order_unstable(dbr_type, &value, &AtomicBool::default(), done))
            };
            put(None, "native").unwrap();
            put(Some(epics_base_rs::types::DBR_DOUBLE), "typed").unwrap();
            put(None, "lost").unwrap();
            let puts = queued(&mut frames);
            assert!(
                puts.iter()
                    .all(|put| (put.0, put.1) == (CA_PROTO_WRITE_NOTIFY, 5))
            );

            let (mut server, _reader) = transport::spawn_reader(io.clone(), r.event_tx.clone());
            let value = |value| transport::monitor_frame(subid, ECA_NORMAL, value);
            let read = [
                value(1.0),
                put_answer(puts[0].2, ECA_NORMAL),
                value(2.0),
                put_answer(puts[1].2, epics_base_rs::error::eca::ECA_PUTFAIL),
                value(3.0),
            ];
            server.write_all(&read.concat()).await.unwrap();
            r.settle_reader(&mut server).await;
            let refused = CaError::WriteFailed(epics_base_rs::error::eca::ECA_PUTFAIL);
            assert_eq!(
                std::mem::take(&mut *seen.lock()),
                [
                    "Double(1.0)".to_string(),
                    "native Ok(())".into(),
                    "Double(2.0)".into(),
                    format!("typed Err({refused:?})"),
                    "Double(3.0)".into(),
                ]
            );

            r.event_tx.send(closed(&io)).unwrap();
            r.settle().await;
            let ended = "lost Err(Disconnected)".to_string();
            assert!(seen.lock().contains(&ended), "{:?}", seen.lock());
            seen.lock().clear();
            assert!(matches!(put(None, "unsent"), Err(CaError::Disconnected)));
            assert!(seen.lock().is_empty());
        }

        #[epics_macros_rs::epics_test]
        async fn a_monitor_dropped_ahead_of_the_take_over_is_cancelled_once() {
            let mut r = rig();
            let (io, mut frames) = connected(&mut r).await;
            let mut s = Subscriber::new(&r);
            let subid = s.subscribe().unwrap().subid;
            assert_eq!(queued(&mut frames), [(CA_PROTO_EVENT_ADD, 5, subid)]);
            assert_eq!((r.subids.live_len(), r.subids.begun().len()), (1, 1));
            s.hand_over(&mut r).await;
            is_sent(&sent(&mut r), &[("cancel", 5, subid, &io)]);
            assert_eq!((r.subids.live_len(), r.subids.begun().len()), (0, 0));
        }

        #[epics_macros_rs::epics_test]
        async fn a_channel_not_created_yet_is_asked_at_its_connect() {
            let mut r = rig();
            register_found(&mut r).await;
            let mut s = Subscriber::new(&r);
            let mut before = s.subscribe().unwrap();
            s.hand_over(&mut r).await;
            let mut between = s.subscribe().unwrap();
            let io = types::CircuitIo::new();
            let mut frames = create_on(&mut r, &io, 5, 1).await;
            is_sent(&sent(&mut r), &[("add", 5, before.subid, &io)]);
            s.hand_over(&mut r).await;
            is_sent(&sent(&mut r), &[("add", 5, between.subid, &io)]);
            assert_eq!(queued(&mut frames), []);
            assert!(told(&mut before).is_empty() && told(&mut between).is_empty());
        }

        /// Each way the channel leaves the installation that was asked for,
        /// and whether it is back in a server at the take-over.
        #[epics_macros_rs::epics_test]
        async fn a_channel_lost_ahead_of_the_take_over_is_asked_once_more() {
            for (disconnected_by_server, back_first) in
                [(false, false), (false, true), (true, false), (true, true)]
            {
                let mut r = rig();
                let (a, _frames) = connected(&mut r).await;
                let mut s = Subscriber::new(&r);
                let mut monitor = s.subscribe().unwrap();
                let subid = monitor.subid;
                let b = if disconnected_by_server {
                    r.event_tx.send(server_disconnect(&a)).unwrap();
                    a
                } else {
                    r.event_tx.send(closed(&a)).unwrap();
                    types::CircuitIo::new()
                };
                r.settle().await;
                assert_eq!(told(&mut monitor), [lost()]);
                if !back_first {
                    s.hand_over(&mut r).await;
                    is_sent(&sent(&mut r), &[]);
                }
                find_again(&mut r).await;
                let mut frames = create_on(&mut r, &b, 5, 1).await;
                if back_first {
                    is_sent(&sent(&mut r), &[]);
                    s.hand_over(&mut r).await;
                }
                is_sent(&sent(&mut r), &[("add", 5, subid, &b)]);
                assert_eq!(queued(&mut frames), []);
                assert!(told(&mut monitor).is_empty());
                drop(monitor);
                s.hand_over(&mut r).await;
                is_sent(&sent(&mut r), &[("cancel", 5, subid, &b)]);
            }
        }

        /// C fails a channel's subscriptions ahead of its connection handler
        /// (`nciu.cpp:168-170`).
        #[epics_macros_rs::epics_test]
        async fn a_loss_ahead_of_the_take_over_is_told_before_the_channels_event() {
            for unresponsive_first in [true, false] {
                let mut r = rig();
                let mut events = register_found(&mut r).await;
                let mut probe = events.resubscribe();
                let io = types::CircuitIo::new();
                let _frames = create_on(&mut r, &io, 5, 1).await;
                while probe.try_recv().is_ok() {}
                let s = Subscriber::new(&r);
                let (seen_tx, mut seen) = mpsc::unbounded_channel();
                let sink = Box::new(move |update: CaResult<Snapshot>| {
                    let _ = seen_tx.send((update.is_err(), probe.try_recv().is_ok()));
                });
                let _monitor =
                    at_once(s.ch.subscribe_direct_dbr_type(DBE_VALUE, double(), 0, sink)).unwrap();
                let loss = if unresponsive_first {
                    unresponsive(&io)
                } else {
                    closed(&io)
                };
                r.event_tx.send(loss).unwrap();
                r.settle().await;
                assert_eq!(seen.try_recv(), Ok((true, false)));
                assert!(seen.try_recv().is_err());
                assert!(
                    std::iter::from_fn(|| events.try_recv().ok())
                        .any(|event| event == ConnectionEvent::Disconnected)
                );
            }
        }

        /// A subscription told of the loss makes another, ahead of the
        /// channel's event.
        #[epics_macros_rs::epics_test]
        async fn a_subscribe_amid_the_loss_asks_nothing_of_the_lost_installation() {
            for (loss_of, taken_over) in [
                (closed as fn(&_) -> _, false),
                (closed, true),
                (server_disconnect, false),
                (server_disconnect, true),
            ] {
                let mut r = rig();
                let (a, mut frames) = connected(&mut r).await;
                let mut first = Subscriber::new(&r);
                let mut second = Some(Subscriber::new(&r));
                let (made_tx, mut made) = mpsc::unbounded_channel();
                let sink = Box::new(move |update: CaResult<Snapshot>| {
                    assert!(update.is_err());
                    let second = second.take().expect("one loss is told once");
                    let monitor = second.subscribe().unwrap();
                    let _ = made_tx.send((second, monitor));
                });
                let kept = at_once(first.ch.subscribe_direct_dbr_type(
                    DBE_VALUE,
                    double(),
                    0,
                    sink,
                ))
                .unwrap();
                assert_eq!(queued(&mut frames).len(), 1);
                if taken_over {
                    first.hand_over(&mut r).await;
                }
                r.event_tx.send(loss_of(&a)).unwrap();
                r.settle().await;
                let (mut second, mut monitor) = made.try_recv().unwrap();
                assert_eq!(queued(&mut frames), []);
                assert!(told(&mut monitor).is_empty());
                find_again(&mut r).await;
                let b = types::CircuitIo::new();
                let _frames = create_on(&mut r, &b, 6, 1).await;
                second.hand_over(&mut r).await;
                let adds = [("add", 6, kept.subid, &b), ("add", 6, monitor.subid, &b)];
                is_sent(&sent(&mut r), &adds[usize::from(!taken_over)..]);
                assert!(told(&mut monitor).is_empty());
            }
        }

        /// The circuit lives on when its server ends one channel.
        #[epics_macros_rs::epics_test]
        async fn a_channel_ended_ahead_of_the_take_over_hears_no_more_of_its_circuit() {
            let mut r = rig();
            let (io, _frames) = connected(&mut r).await;
            let s = Subscriber::new(&r);
            let mut monitor = s.subscribe().unwrap();
            r.event_tx.send(server_disconnect(&io)).unwrap();
            r.settle().await;
            assert_eq!(told(&mut monitor), [lost()]);
            let (mut server, _reader) = transport::spawn_reader(io, r.event_tx.clone());
            server
                .write_all(&transport::monitor_frame(monitor.subid, ECA_NORMAL, 1.0))
                .await
                .unwrap();
            r.settle_reader(&mut server).await;
            assert!(told(&mut monitor).is_empty());
        }

        /// The channel is lost between a caller's look at its snapshot and
        /// its EVENT_ADD.
        #[epics_macros_rs::epics_test]
        async fn a_caller_overtaken_by_the_loss_is_not_installed() {
            let mut r = rig();
            let (io, _frames) = connected(&mut r).await;
            let consumer = subscription::Consumer::callback(
                Box::new(|_| {}),
                Arc::default(),
                &state::ConnEvents::new(16, 256, callbacks::CallbackLane::inline())
                    .0
                    .view(),
                4,
            );
            let subid = r.subids.take().unwrap();
            let sink = subscription::OwnedSink::new(consumer, 0.0);
            let begun = r.subids.begun().add(1, &subid, &sink);
            r.event_tx.send(server_disconnect(&io)).unwrap();
            r.settle().await;
            let asked = subscription::Asked {
                kind: subscription::SubscribeType::Fixed {
                    dbr_type: double(),
                    count: 1,
                },
                installed: sink.install_on(&io, &subid).unwrap(),
            };
            assert!(!begun.asks(asked));
            assert!(io.subscription(subid.get()).is_none());
        }

        /// C leaves it uninstalled (`nciu.cpp:535-541`) and cancels only what
        /// is installed (`netSubscription.cpp:155-163`).
        #[epics_macros_rs::epics_test]
        async fn a_subscribe_too_large_at_the_connect_is_not_cancelled() {
            for taken_over_first in [true, false] {
                let mut r = rig();
                register_found(&mut r).await;
                let mut s = Subscriber::new(&r);
                let monitor = s.subscribe().unwrap();
                if taken_over_first {
                    s.hand_over(&mut r).await;
                }
                let old = types::CircuitIo::new();
                old.set_server_minor(8);
                let mut frames = create_on(&mut r, &old, 5, 100_000).await;
                s.hand_over(&mut r).await;
                is_sent(&sent(&mut r), &[]);
                drop(monitor);
                s.hand_over(&mut r).await;
                is_sent(&sent(&mut r), &[]);
                assert_eq!(queued(&mut frames), []);
                assert_eq!((r.subids.live_len(), r.subids.begun().len()), (0, 0));
            }
        }

        #[epics_macros_rs::epics_test]
        async fn a_channel_connected_and_lost_ahead_of_the_take_over_tells_the_loss() {
            let mut r = rig();
            register_found(&mut r).await;
            let mut s = Subscriber::new(&r);
            let mut monitor = s.subscribe().unwrap();
            let a = types::CircuitIo::new();
            let _frames = create_on(&mut r, &a, 5, 1).await;
            r.event_tx.send(closed(&a)).unwrap();
            r.settle().await;
            assert_eq!(told(&mut monitor), [lost()]);
            s.hand_over(&mut r).await;
            assert!(told(&mut monitor).is_empty());
            is_sent(&sent(&mut r), &[]);
            find_again(&mut r).await;
            let b = types::CircuitIo::new();
            let _frames = create_on(&mut r, &b, 5, 1).await;
            is_sent(&sent(&mut r), &[("add", 5, monitor.subid, &b)]);
        }

        /// The server answers what it was asked when it recovers, so nothing
        /// is asked again (`nciu.h:370-377`); a subscription told of the
        /// silence has its value read then (`tcpiiu.cpp:1610-1644`).
        #[epics_macros_rs::epics_test]
        async fn an_unresponsive_circuit_is_asked_once() {
            for (asked_before, back_first) in
                [(false, false), (false, true), (true, false), (true, true)]
            {
                let mut r = rig();
                let (io, mut frames) = connected(&mut r).await;
                let mut s = Subscriber::new(&r);
                let early = asked_before.then(|| s.subscribe().unwrap());
                r.event_tx.send(unresponsive(&io)).unwrap();
                r.settle().await;
                let mut monitor = early.unwrap_or_else(|| s.subscribe().unwrap());
                let subid = monitor.subid;
                assert_eq!(queued(&mut frames), [(CA_PROTO_EVENT_ADD, 5, subid)]);
                let want = if asked_before { vec![lost()] } else { vec![] };
                assert_eq!(told(&mut monitor), want);
                if !back_first {
                    s.hand_over(&mut r).await;
                    is_sent(&sent(&mut r), &[]);
                }
                r.event_tx.send(responsive(&io)).unwrap();
                r.settle().await;
                if back_first {
                    is_sent(&sent(&mut r), &[]);
                    s.hand_over(&mut r).await;
                }
                let read = [("read", 5, 0, &io)];
                let answered_anyway = !asked_before && back_first;
                is_sent(&sent(&mut r), if answered_anyway { &[] } else { &read });
                assert!(told(&mut monitor).is_empty());
                let (mut server, _reader) = transport::spawn_reader(io, r.event_tx.clone());
                server
                    .write_all(&transport::monitor_frame(subid, ECA_NORMAL, 1.0))
                    .await
                    .unwrap();
                r.settle_reader(&mut server).await;
                assert_eq!(told(&mut monitor), ["Double(1.0)"]);
            }
        }

        #[epics_macros_rs::epics_test]
        async fn requests_are_queued_in_the_order_of_the_calls() {
            let mut r = rig();
            let (_io, mut frames) = connected(&mut r).await;
            let s = Subscriber::new(&r);
            let value = EpicsValue::Double(1.0);
            s.ch.put_no_callback(&value).unwrap();
            let _monitor = s.subscribe().unwrap();
            s.ch.put_no_callback(&value).unwrap();
            let commands: Vec<u16> = queued(&mut frames).iter().map(|f| f.0).collect();
            assert_eq!(
                commands,
                [CA_PROTO_WRITE, CA_PROTO_EVENT_ADD, CA_PROTO_WRITE]
            );
        }

        /// Below CA 4.2, whose server is not to be asked of a channel it has
        /// not been claimed for.
        #[epics_macros_rs::epics_test]
        async fn a_subscribe_at_the_connect_follows_the_claim() {
            let mut r = rig();
            let (mut conn_tx, _events) =
                state::ConnEvents::new(16, 256, callbacks::CallbackLane::inline());
            let s = Subscriber::new(&r);
            let (made_tx, mut made) = mpsc::unbounded_channel();
            conn_tx.observer = Some(Box::new(move |state, _| {
                if state.fold.connected {
                    let _ = made_tx.send(s.subscribe().unwrap());
                }
            }));
            r.coord_tx
                .send(CoordRequest::RegisterChannel {
                    cid: 1,
                    pv_name: "RACE:PV".into(),
                    priority: 0,
                    search: SearchReason::Initial,
                    pass: None,
                    conn_tx,
                })
                .unwrap();
            first_search(&mut r.search_rx).await;
            find_again(&mut r).await;
            let io = types::CircuitIo::new();
            let (write_tx, mut frames) = mpsc::unbounded_channel();
            let TransportEvent::ChannelCreated(mut created) = created(&io, 5) else {
                unreachable!()
            };
            created.writer = DirectServerWriter::new(write_tx, io);
            let mut claim = CaHeader::new(CA_PROTO_CREATE_CHAN);
            claim.cid = 5;
            claim.available = 1;
            created.claim = Some(claim.to_bytes().to_vec());
            r.event_tx
                .send(TransportEvent::ChannelCreated(created))
                .unwrap();
            r.settle().await;
            let monitor = made.try_recv().unwrap();
            assert_eq!(
                queued(&mut frames),
                [
                    (CA_PROTO_CREATE_CHAN, 5, 1),
                    (CA_PROTO_EVENT_ADD, 5, monitor.subid)
                ]
            );
        }

        #[epics_macros_rs::epics_test]
        async fn a_refused_subscribe_leaves_nothing_behind() {
            let mut r = rig();
            register_found(&mut r).await;
            let old = types::CircuitIo::new();
            old.set_server_minor(8);
            let mut frames = create_on(&mut r, &old, 5, 100_000).await;
            let mut s = Subscriber::new(&r);
            assert!(matches!(s.subscribe(), Err(CaError::TooLarge)));
            s.ch.refused = true;
            use epics_base_rs::error::eca::ECA_BADSTR;
            assert!(matches!(
                s.subscribe(),
                Err(CaError::ServerError(ECA_BADSTR))
            ));
            s.ch.refused = false;
            r.subids.end();
            assert!(matches!(s.subscribe(), Err(CaError::Shutdown)));
            assert_eq!(queued(&mut frames), []);
            assert_eq!((r.subids.live_len(), r.subids.begun().len()), (0, 0));
            assert!(s.held.try_recv().is_err());
        }

        /// Each connect asks once for a record link's subscription, if its
        /// circuit carries it, and the link's end cancels what was asked.
        #[epics_macros_rs::epics_test]
        async fn a_link_is_asked_at_each_connect_that_carries_it() {
            // Minor version, element count, and whether 4.9's absence stops it.
            let big = (8, 100_000, false);
            let newer = (13, 100_000, true);
            let small = (8, 10, true);
            for (processes_record, before_connect, connects) in
                [(false, false), (false, true), (true, false), (true, true)]
                    .into_iter()
                    .flat_map(|(cp, before)| {
                        [
                            vec![big],
                            vec![big, big, newer],
                            vec![big, small, big],
                            vec![newer, big],
                            vec![small, big, small],
                        ]
                        .map(|connects| (cp, before, connects))
                    })
            {
                let mut r = rig();
                register_found(&mut r).await;
                let mut s = Subscriber::new(&r);
                let mut link = None;
                let mut last = None;
                for (at, &(minor, count, carried)) in connects.iter().enumerate() {
                    if let Some(lost) = last.take() {
                        r.event_tx.send(closed(&lost)).unwrap();
                        r.settle().await;
                        find_again(&mut r).await;
                    }
                    let io = types::CircuitIo::new();
                    io.set_server_minor(minor);
                    let subscribe = |s: &Subscriber| {
                        at_once(s.ch.subscribe_direct(
                            DBE_VALUE,
                            SubscribeType::derived(EnumReadback::Native, false, None),
                            processes_record,
                            Box::new(|_| {}),
                        ))
                        .unwrap()
                    };
                    if at == 0 && before_connect {
                        link = Some(subscribe(&s));
                        s.hand_over(&mut r).await;
                    }
                    let mut frames = create_on(&mut r, &io, 5, count).await;
                    let link = link.get_or_insert_with(|| subscribe(&s));
                    s.hand_over(&mut r).await;
                    let mut asked: Vec<_> = queued(&mut frames);
                    asked.extend(sent(&mut r).into_iter().map(|(what, sid, subid, on)| {
                        assert!(what == "add" && Arc::ptr_eq(&on, &io), "{what}");
                        (CA_PROTO_EVENT_ADD, sid, subid)
                    }));
                    let want = [(CA_PROTO_EVENT_ADD, 5, link.subid)];
                    assert_eq!(asked, &want[..usize::from(carried)]);
                    last = Some(io);
                }
                let (io, link) = (last.unwrap(), link.unwrap());
                let cancel = [("cancel", 5, link.subid, &io)];
                drop(link);
                s.hand_over(&mut r).await;
                let carried = connects.last().unwrap().2;
                is_sent(&sent(&mut r), &cancel[..usize::from(carried)]);
                assert_eq!((r.subids.live_len(), r.subids.begun().len()), (0, 0));
            }
        }

        /// [`CaChannel::subscribe_in_order_unstable`].
        mod one_sink {
            use super::super::super::in_order::{Event, Form, OnConnect, Subscription, Values};
            use super::*;
            use crate::protocol::{
                CA_PROTO_ACCESS_RIGHTS, CA_PROTO_READ_NOTIFY, CA_PROTO_WRITE_NOTIFY,
            };
            use epics_base_rs::error::eca::ECA_BADSTR;
            use epics_base_rs::runtime::task::TaskHandle;
            use epics_base_rs::types::{DBR_DOUBLE, DBR_TIME_DOUBLE, DBR_TIME_LONG};

            type Seen = Arc<parking_lot::Mutex<Vec<String>>>;

            fn line(event: Event) -> String {
                let may = |rights: AccessRights| (rights.read, rights.write);
                match event {
                    Event::Value(s) => format!("{:?}", s.value),
                    Event::Error(e) => format!("{e:?}"),
                    Event::Connected {
                        native,
                        count,
                        rights,
                    } => format!("Connected {native:?} {count} {:?}", may(rights)),
                    Event::Rights(rights) => format!("Rights {:?}", may(rights)),
                    end => format!("{end:?}"),
                }
            }

            fn sink(seen: &Seen, key: &str) -> impl FnMut(Event) + Send + 'static {
                let (seen, key) = (seen.clone(), key.to_string());
                move |event| seen.lock().push(format!("{key}{}", line(event)))
            }

            fn take(seen: &Seen) -> Vec<String> {
                std::mem::take(&mut *seen.lock())
            }

            fn channel(r: &Rig, cid: u32) -> CaChannel {
                let mut ch = CaChannel::for_test(r.coord_tx.clone());
                ch.cid = cid;
                ch.subids = r.subids.clone();
                ch.snapshots = r.snapshots.clone();
                ch._lifecycle = Arc::new(ChannelLifecycle {
                    cid,
                    coord_tx: r.coord_tx.clone(),
                });
                ch
            }

            fn derived(deadband: f64) -> Option<Values> {
                Some(Values {
                    form: Form::Derived {
                        enum_readback: EnumReadback::Native,
                        float_as_string: false,
                        max_count: None,
                    },
                    mask: DBE_VALUE,
                    deadband,
                })
            }

            fn on_connect(ask: OnConnect) -> Option<Values> {
                Some(Values {
                    form: Form::OnConnect(ask),
                    mask: DBE_VALUE,
                    deadband: 0.0,
                })
            }

            fn subscribe(
                ch: &CaChannel,
                values: Option<Values>,
                sink: impl FnMut(Event) + Send + 'static,
            ) -> Subscription {
                at_once(ch.subscribe_in_order_unstable(values, sink)).unwrap()
            }

            /// A circuit whose server the test is.
            struct Circuit {
                io: Arc<CircuitIo>,
                minor: u16,
                server: tokio::io::DuplexStream,
                reader: TaskHandle<()>,
                frames: Frames,
            }

            impl Circuit {
                fn new(r: &Rig, minor: u16) -> Self {
                    let io = CircuitIo::with_minor(minor);
                    let (write_tx, frames) = mpsc::unbounded_channel();
                    let (server, reader) =
                        transport::spawn_reader_of(io.clone(), write_tx, r.event_tx.clone());
                    Self {
                        io,
                        minor,
                        server,
                        reader,
                        frames,
                    }
                }

                async fn send(&mut self, r: &mut Rig, frames: &[Vec<u8>]) {
                    let mut probe = transport::versioned_create_reply(PROBE);
                    probe[6..8].copy_from_slice(&self.minor.to_be_bytes());
                    let bytes = [frames.concat(), probe].concat();
                    self.server.write_all(&bytes).await.unwrap();
                    r.cleared().await;
                }

                /// What the server makes of channel `cid`, its sid `10 + cid`.
                async fn create(&mut self, r: &mut Rig, cid: u32, what: (DbFieldType, u16, u32)) {
                    let (native, count, rights) = what;
                    let mut reply = frame(CA_PROTO_CREATE_CHAN, cid, 10 + cid);
                    reply[4..6].copy_from_slice(&(native as u16).to_be_bytes());
                    reply[6..8].copy_from_slice(&count.to_be_bytes());
                    let rights = frame(CA_PROTO_ACCESS_RIGHTS, cid, rights);
                    self.send(r, &[rights, reply]).await;
                }

                async fn lose(&self, r: &mut Rig) {
                    r.event_tx.send(closed(&self.io)).unwrap();
                    r.settle().await;
                }
            }

            const PLAIN: (DbFieldType, u16, u32) = (DbFieldType::Double, 1, 3);

            async fn find(r: &mut Rig, cid: u32) {
                let (conn_tx, conn_rx) =
                    state::ConnEvents::new(16, 256, callbacks::CallbackLane::inline());
                std::mem::forget(conn_rx);
                r.coord_tx
                    .send(CoordRequest::RegisterChannel {
                        cid,
                        pv_name: format!("RACE:PV{cid}").into(),
                        priority: 0,
                        search: SearchReason::Initial,
                        pass: None,
                        conn_tx,
                    })
                    .unwrap();
                while !matches!(
                    r.search_rx.recv().await,
                    Some(SearchRequest::Schedule { cid: searched, .. }) if searched == cid
                ) {}
                found_again(r, cid).await;
            }

            async fn found_again(r: &mut Rig, cid: u32) {
                r.found_tx
                    .send(SearchResponse::Found {
                        cid,
                        server_addr: addr(),
                        set_up: types::ReplySetUp::CURRENT,
                    })
                    .unwrap();
                r.settle().await;
            }

            /// The coordinator has registered what was asked of it.
            async fn registered(r: &mut Rig) {
                r.read_requests().await;
                r.settle().await;
            }

            /// `(subid, sid, type, count)` of each EVENT_ADD sent.
            fn asked(r: &mut Rig) -> Vec<(u32, u32, u16, u32)> {
                std::iter::from_fn(|| r.try_command())
                    .filter_map(|command| match command {
                        TransportCommand::Subscribe {
                            subid,
                            sid,
                            data_type,
                            count,
                            ..
                        } => Some((subid, sid, data_type, count)),
                        _ => None,
                    })
                    .collect()
            }

            fn frame(cmmd: u16, cid: u32, available: u32) -> Vec<u8> {
                let mut hdr = CaHeader::new(cmmd);
                hdr.data_type = DBR_DOUBLE;
                hdr.count = 1;
                hdr.cid = cid;
                hdr.available = available;
                hdr.to_bytes().to_vec()
            }

            fn read_answer(ioid: u32, value: f64) -> Vec<u8> {
                let mut frame = frame(CA_PROTO_READ_NOTIFY, ECA_NORMAL, ioid);
                frame[2..4].copy_from_slice(&8u16.to_be_bytes());
                frame.extend_from_slice(&value.to_be_bytes());
                frame
            }

            /// A DBR_TIME_DOUBLE or DBR_TIME_LONG update.
            fn update(subid: u32, value: f64, long: bool) -> Vec<u8> {
                let bytes = if long {
                    (value as i32).to_be_bytes().to_vec()
                } else {
                    [&[0; 4][..], &value.to_be_bytes()].concat()
                };
                let mut frame = frame(CA_PROTO_EVENT_ADD, ECA_NORMAL, subid);
                frame[2..4].copy_from_slice(&(12 + bytes.len() as u16).to_be_bytes());
                let dbr_type = if long { DBR_TIME_LONG } else { DBR_TIME_DOUBLE };
                frame[4..6].copy_from_slice(&dbr_type.to_be_bytes());
                frame.extend_from_slice(&[0; 12]);
                frame.extend_from_slice(&bytes);
                frame
            }

            /// Channel 1 found, connected on a circuit with a reader, and its
            /// one subscription of `values` registered.
            struct One {
                r: Rig,
                circuit: Circuit,
                seen: Seen,
                ch: CaChannel,
                subscription: Option<Subscription>,
                subid: u32,
            }

            impl One {
                async fn new(values: Option<Values>) -> Self {
                    let mut r = rig();
                    find(&mut r, 1).await;
                    let mut circuit = Circuit::new(&r, CA_MINOR_VERSION);
                    circuit.create(&mut r, 1, PLAIN).await;
                    let seen = Seen::default();
                    let ch = channel(&r, 1);
                    let subscription = Some(subscribe(&ch, values, sink(&seen, "")));
                    registered(&mut r).await;
                    assert_eq!(take(&seen), ["Connected Double 1 (true, true)"]);
                    let subid = asked(&mut r).first().map_or(0, |asked| asked.0);
                    Self {
                        r,
                        circuit,
                        seen,
                        ch,
                        subscription,
                        subid,
                    }
                }

                async fn send(&mut self, frames: &[Vec<u8>]) -> Vec<String> {
                    self.circuit.send(&mut self.r, frames).await;
                    take(&self.seen)
                }

                async fn update(&mut self, value: f64) -> Vec<String> {
                    self.send(&[update(self.subid, value, false)]).await
                }

                async fn hear(&mut self, event: TransportEvent) -> Vec<String> {
                    self.r.event_tx.send(event).unwrap();
                    self.r.settle().await;
                    take(&self.seen)
                }

                /// The channel's next connect, on a circuit of its own.
                async fn reconnect(&mut self) -> Vec<String> {
                    found_again(&mut self.r, 1).await;
                    self.circuit = Circuit::new(&self.r, CA_MINOR_VERSION);
                    self.circuit.create(&mut self.r, 1, PLAIN).await;
                    take(&self.seen)
                }
            }

            /// Two keys with values, one with none and one without the right
            /// to read, on three channels of one circuit.
            #[epics_macros_rs::epics_test]
            async fn what_one_circuit_brings_keeps_its_order_whatever_the_channel() {
                let mut r = rig();
                let mut circuit = Circuit::new(&r, CA_MINOR_VERSION);
                let seen = Seen::default();
                let mut channels = Vec::new();
                for (cid, rights) in [(1, 3), (2, 3), (3, 0)] {
                    find(&mut r, cid).await;
                    let what = (DbFieldType::Double, 1, rights);
                    circuit.create(&mut r, cid, what).await;
                    channels.push(channel(&r, cid));
                }
                let _subscriptions = [
                    subscribe(&channels[0], derived(0.0), sink(&seen, "a ")),
                    subscribe(&channels[1], derived(0.0), sink(&seen, "b ")),
                    subscribe(&channels[1], None, sink(&seen, "n ")),
                    subscribe(&channels[2], derived(0.0), sink(&seen, "u ")),
                ];
                registered(&mut r).await;
                assert_eq!(
                    take(&seen),
                    [
                        "a Connected Double 1 (true, true)",
                        "b Connected Double 1 (true, true)",
                        "n Connected Double 1 (true, true)",
                        "u Connected Double 1 (false, false)",
                    ]
                );
                let asked = asked(&mut r);
                let sids: Vec<u32> = asked.iter().map(|asked| asked.1).collect();
                assert_eq!(sids, [11, 12, 13]);
                let (a, b) = (asked[0].0, asked[1].0);

                let done = |name: &'static str| {
                    let seen = seen.clone();
                    move |failed: Option<CaError>| seen.lock().push(format!("{name} {failed:?}"))
                };
                let get = |name| {
                    let done = done(name);
                    let done = move |got: CaResult<Snapshot>| done(got.err());
                    at_once(channels[0].get_direct(DBR_DOUBLE, 1, done)).unwrap();
                };
                let put = |name| {
                    let done = done(name);
                    let done = move |put: CaResult<()>| done(put.err());
                    let value = EpicsValue::Double(0.0);
                    at_once(channels[1].put_in_order_unstable(
                        None,
                        &value,
                        &AtomicBool::default(),
                        done,
                    ))
                    .unwrap();
                };
                get("get");
                put("put");
                get("get2");
                put("put2");
                let sent = queued(&mut circuit.frames);
                let of = |cmmd| sent.iter().find(|sent| sent.0 == cmmd).unwrap().2;
                let (get, put) = (of(CA_PROTO_READ_NOTIFY), of(CA_PROTO_WRITE_NOTIFY));

                let brought = [
                    update(a, 1.0, false),
                    update(b, 1.0, false),
                    update(a, 2.0, false),
                    frame(CA_PROTO_ACCESS_RIGHTS, 2, 1),
                    update(b, 2.0, false),
                    read_answer(get, 9.0),
                    update(a, 3.0, false),
                    put_answer(put, ECA_NORMAL),
                    update(b, 3.0, false),
                    transport::monitor_frame(a, ECA_BADSTR, 0.0),
                    frame(CA_PROTO_ACCESS_RIGHTS, 3, 3),
                    update(a, 4.0, false),
                ];
                circuit.send(&mut r, &brought).await;
                assert_eq!(
                    take(&seen),
                    [
                        "a Double(1.0)".to_string(),
                        "b Double(1.0)".into(),
                        "a Double(2.0)".into(),
                        "b Rights (true, false)".into(),
                        "n Rights (true, false)".into(),
                        "b Double(2.0)".into(),
                        "get None".into(),
                        "a Double(3.0)".into(),
                        "put None".into(),
                        "b Double(3.0)".into(),
                        format!("a {:?}", CaError::ServerError(ECA_BADSTR)),
                        "u Rights (true, true)".into(),
                        "a Double(4.0)".into(),
                    ]
                );

                circuit.lose(&mut r).await;
                let mut told = take(&seen);
                told[..2].sort();
                told[2..].sort();
                assert_eq!(
                    told,
                    [
                        "get2 Some(Disconnected)",
                        "put2 Some(Disconnected)",
                        "a Disconnected",
                        "b Disconnected",
                        "n Disconnected",
                        "u Disconnected",
                    ]
                );
            }

            /// A change between the owner's look at its channel and the
            /// registration is not missed.
            #[epics_macros_rs::epics_test]
            async fn the_first_event_is_what_the_channel_is_at_the_registration() {
                for values in [|| None, || derived(0.0)] {
                    for lost in [true, false] {
                        let mut r = rig();
                        find(&mut r, 1).await;
                        let mut circuit = Circuit::new(&r, CA_MINOR_VERSION);
                        if lost {
                            circuit.create(&mut r, 1, PLAIN).await;
                        }
                        let mut s = Subscriber::new(&r);
                        let seen = Seen::default();
                        let _subscription = subscribe(&s.ch, values(), sink(&seen, ""));
                        if lost {
                            circuit.lose(&mut r).await;
                        } else {
                            circuit.create(&mut r, 1, PLAIN).await;
                        }
                        assert_eq!(take(&seen), [""; 0]);
                        s.hand_over(&mut r).await;
                        let first = if lost {
                            "Disconnected"
                        } else {
                            "Connected Double 1 (true, true)"
                        };
                        assert_eq!(take(&seen), [first]);
                        let monitors = usize::from(!lost && values().is_some());
                        assert_eq!(asked(&mut r).len(), monitors);
                    }
                }
            }

            #[epics_macros_rs::epics_test]
            async fn a_monitor_the_circuit_cannot_carry_is_an_error_at_every_connect() {
                let mut r = rig();
                find(&mut r, 1).await;
                let seen = Seen::default();
                let ch = channel(&r, 1);
                let _subscription = subscribe(&ch, derived(0.0), sink(&seen, ""));
                registered(&mut r).await;
                assert_eq!(take(&seen), ["Disconnected"]);
                for _ in 0..2 {
                    let mut old = Circuit::new(&r, 8);
                    let large = (DbFieldType::Double, 50_000, 3);
                    old.create(&mut r, 1, large).await;
                    let refused = [
                        "Connected Double 50000 (true, true)".to_string(),
                        format!("{:?}", CaError::TooLarge),
                    ];
                    assert_eq!(take(&seen), refused);
                    for event in [unresponsive(&old.io), responsive(&old.io)] {
                        r.event_tx.send(event).unwrap();
                        r.settle().await;
                    }
                    assert_eq!(take(&seen)[1..], refused);
                    old.lose(&mut r).await;
                    assert_eq!(take(&seen), ["Disconnected"]);
                    assert_eq!(asked(&mut r), []);
                    found_again(&mut r, 1).await;
                }
                let mut current = Circuit::new(&r, CA_MINOR_VERSION);
                current.create(&mut r, 1, PLAIN).await;
                assert_eq!(take(&seen), ["Connected Double 1 (true, true)"]);
                assert_eq!(asked(&mut r).len(), 1);
            }

            type Answers = std::collections::VecDeque<Option<(u16, ReqCount)>>;

            /// Answers in turn, a panic when none is left, and notes each
            /// question.
            fn answering(seen: &Seen, answers: impl Into<Answers>) -> Option<Values> {
                let (seen, mut answers) = (seen.clone(), answers.into());
                on_connect(Box::new(move |native, count| {
                    seen.lock().push(format!("asked {native:?} {count}"));
                    let (code, count) = answers.pop_front().expect("an answer left")?;
                    Some((DbrType::new(code).unwrap(), count))
                }))
            }

            #[epics_macros_rs::epics_test]
            async fn a_key_registered_on_a_silent_circuit_is_asked_at_its_recovery() {
                let mut r = rig();
                find(&mut r, 1).await;
                let mut circuit = Circuit::new(&r, CA_MINOR_VERSION);
                circuit.create(&mut r, 1, PLAIN).await;
                let io = circuit.io.clone();
                r.event_tx.send(unresponsive(&io)).unwrap();
                r.settle().await;
                let seen = Seen::default();
                let ch = channel(&r, 1);
                let values = answering(&seen, [Some((DBR_DOUBLE, ReqCount::Autosize(0)))]);
                let _subscriptions = [
                    subscribe(&ch, values, sink(&seen, "")),
                    subscribe(&ch, None, sink(&seen, "n ")),
                ];
                registered(&mut r).await;
                assert_eq!(take(&seen), ["Disconnected", "n Disconnected"]);
                assert_eq!(asked(&mut r), []);

                r.event_tx.send(responsive(&io)).unwrap();
                r.settle().await;
                let connected = "Connected Double 1 (true, true)";
                let n_connected = format!("n {connected}");
                assert_eq!(
                    take(&seen),
                    [connected, n_connected.as_str(), "asked Double 1"]
                );
                let sent = asked(&mut r);
                assert_eq!(sent[0], (sent[0].0, 11, DBR_DOUBLE, 0));
                assert_eq!(sent.len(), 1);

                // Its monitor is there: read again as it was asked for.
                r.event_tx.send(unresponsive(&io)).unwrap();
                r.event_tx.send(responsive(&io)).unwrap();
                r.settle().await;
                assert_eq!(
                    take(&seen),
                    [
                        "Disconnected",
                        "n Disconnected",
                        connected,
                        n_connected.as_str()
                    ]
                );
                let read: Vec<_> = std::iter::from_fn(|| r.try_command())
                    .filter_map(|command| match command {
                        TransportCommand::Subscribe { .. } => Some(("add", 0, 0)),
                        TransportCommand::SubscriptionUpdate {
                            data_type, count, ..
                        } => Some(("read", data_type, count)),
                        _ => None,
                    })
                    .collect();
                assert_eq!(read, [("read", DBR_DOUBLE, 0)]);
            }

            #[epics_macros_rs::epics_test]
            async fn a_loss_is_told_once_behind_what_was_read_before_it() {
                let mut one = One::new(derived(10.0)).await;
                let error = transport::monitor_frame(one.subid, ECA_BADSTR, 0.0);
                let first = update(one.subid, 1.0, false);
                let within = update(one.subid, 2.0, false);
                assert_eq!(
                    one.send(&[first, within, error]).await,
                    [
                        "Double(1.0)".to_string(),
                        format!("{:?}", CaError::ServerError(ECA_BADSTR))
                    ]
                );
                let io = one.circuit.io.clone();
                assert_eq!(one.hear(unresponsive(&io)).await, ["Disconnected"]);
                let connected = "Connected Double 1 (true, true)";
                assert_eq!(one.hear(responsive(&io)).await, [connected]);
                // The deadband has no value from before the outage.
                assert_eq!(one.update(1.0).await, ["Double(1.0)"]);

                assert_eq!(one.hear(unresponsive(&io)).await, ["Disconnected"]);
                assert_eq!(one.hear(closed(&io)).await, [""; 0]);
                assert_eq!(one.reconnect().await, [connected]);
                assert_eq!(one.update(1.0).await, ["Double(1.0)"]);
                assert_eq!(one.update(2.0).await, [""; 0]);

                let io = one.circuit.io.clone();
                assert_eq!(one.hear(server_disconnect(&io)).await, ["Disconnected"]);
                assert_eq!(one.hear(closed(&io)).await, [""; 0]);
            }

            #[epics_macros_rs::epics_test]
            async fn the_type_is_asked_at_each_connect_behind_its_connected() {
                let seen = Seen::default();
                let answers = [
                    Some((DBR_TIME_DOUBLE, ReqCount::Fixed(0))),
                    None,
                    Some((DBR_TIME_LONG, ReqCount::Autosize(0))),
                ];
                let mut r = rig();
                find(&mut r, 1).await;
                let ch = channel(&r, 1);
                let values = answering(&seen, answers);
                let _subscription = subscribe(&ch, values, sink(&seen, ""));
                registered(&mut r).await;
                assert_eq!(take(&seen), ["Disconnected"]);

                let (double, long) = (DbFieldType::Double, DbFieldType::Long);
                let mut old: Option<(Circuit, u32)> = None;
                for (native, count, sent) in [
                    (double, 2, Some((DBR_TIME_DOUBLE, 2))),
                    (double, 2, None),
                    (long, 5, Some((DBR_TIME_LONG, 0))),
                    (long, 5, None),
                ] {
                    let mut circuit = Circuit::new(&r, CA_MINOR_VERSION);
                    circuit.create(&mut r, 1, (native, count, 3)).await;
                    // What the circuit before still had is of the old type.
                    if let Some((
                        Circuit {
                            mut server, reader, ..
                        },
                        subid,
                    )) = old.take()
                    {
                        let late = update(subid, 7.0, false);
                        server.write_all(&late).await.unwrap();
                        drop(server);
                        reader.await.unwrap();
                    }
                    let mut told = vec![
                        format!("Connected {native:?} {count} (true, true)"),
                        format!("asked {native:?} {count}"),
                    ];
                    let asked = asked(&mut r);
                    let types: Vec<_> = asked.iter().map(|asked| (asked.2, asked.3)).collect();
                    assert_eq!(types, Vec::from_iter(sent));
                    if let Some(&(subid, ..)) = asked.first() {
                        let is_long = native == long;
                        let value = update(subid, 3.0, is_long);
                        circuit.send(&mut r, &[value]).await;
                        told.push(if is_long { "Long(3)" } else { "Double(3.0)" }.into());
                    } else if native == long {
                        let panicked = "no type to ask for: OnConnect panicked".into();
                        told.push(format!("{:?}", CaError::InvalidValue(panicked)));
                    }
                    assert_eq!(take(&seen), told);
                    circuit.lose(&mut r).await;
                    assert_eq!(take(&seen), ["Disconnected"]);
                    old = asked.first().map(|asked| (circuit, asked.0));
                    found_again(&mut r, 1).await;
                }
            }

            #[epics_macros_rs::epics_test]
            async fn a_sink_that_panics_is_ended_and_its_circuit_goes_on() {
                for at in ["Connected", "Double", "Rights", "Disconnected"] {
                    let mut one = One::new(derived(0.0)).await;
                    let seen = Seen::default();
                    let mut sees = sink(&seen, "");
                    let _bad = subscribe(&one.ch, derived(0.0), move |event| {
                        let panics = format!("{event:?}").starts_with(at)
                            || at == "Double" && matches!(event, Event::Value(_));
                        sees(event);
                        assert!(!panics, "a panic the test wants");
                    });
                    registered(&mut one.r).await;
                    let bad = asked(&mut one.r).first().map(|asked| asked.0);
                    assert_eq!(bad.is_none(), at == "Connected");
                    let mut frames = vec![
                        frame(CA_PROTO_ACCESS_RIGHTS, 1, 1),
                        update(one.subid, 1.0, false),
                    ];
                    if let Some(bad) = bad {
                        frames.insert(0, update(bad, 1.0, false));
                        frames.push(update(bad, 2.0, false));
                    }
                    let good = ["Rights (true, false)", "Double(1.0)"];
                    assert_eq!(one.send(&frames).await, good);
                    let io = one.circuit.io.clone();
                    assert_eq!(one.hear(closed(&io)).await, ["Disconnected"]);
                    let told = take(&seen);
                    let all = [
                        "Connected Double 1 (true, true)",
                        "Double(1.0)",
                        "Rights (true, false)",
                        "Double(2.0)",
                        "Disconnected",
                    ];
                    let last = all.iter().position(|told| told.starts_with(at)).unwrap();
                    assert_eq!(told[..=last], all[..=last]);
                    assert_eq!(told[last + 1..], ["End"]);
                }
            }

            /// The owner drops under a lock at which a call of its sink
            /// stands, from the read loop and from the coordinator.
            #[epics_macros_rs::epics_test]
            async fn a_drop_waits_for_no_call_of_the_sink_under_way() {
                for loss in [false, true] {
                    let mut one = One::new(derived(0.0)).await;
                    one.subscription = None;
                    let seen = Seen::default();
                    let (at_lock, stands) = std::sync::mpsc::channel();
                    let takes = seen.clone();
                    let subscription = subscribe(&one.ch, derived(0.0), move |event| {
                        let _ = at_lock.send(());
                        if let Some(mut seen) = takes.try_lock_for(fact_budget::FACT_BUDGET) {
                            seen.push(line(event));
                        }
                    });
                    registered(&mut one.r).await;
                    let subid = asked(&mut one.r)[0].0;
                    take(&seen);
                    while stands.try_recv().is_ok() {}

                    let (holds_tx, holds) = std::sync::mpsc::channel();
                    let held = seen.clone();
                    let owner = std::thread::spawn(move || {
                        let mut seen = held.lock();
                        holds_tx.send(()).unwrap();
                        stands.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
                        drop(subscription);
                        seen.push("dropped".into());
                    });
                    holds.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
                    let io = one.circuit.io.clone();
                    if loss {
                        one.hear(closed(&io)).await;
                    } else {
                        one.send(&[update(subid, 1.0, false), update(subid, 2.0, false)])
                            .await;
                        one.hear(closed(&io)).await;
                    }
                    owner.join().unwrap();
                    let under_way = if loss { "Disconnected" } else { "Double(1.0)" };
                    assert_eq!(take(&seen), ["dropped", under_way]);
                    one.r.read_requests().await;
                    assert_eq!(one.r.subids.live_len(), 0);
                }
            }

            #[epics_macros_rs::epics_test]
            async fn a_client_that_is_shut_down_is_the_end_and_a_drop_is_none() {
                let mut one = One::new(derived(0.0)).await;
                let (of_dropped, of_none) = (Seen::default(), Seen::default());
                let dropped = subscribe(&one.ch, None, sink(&of_dropped, ""));
                let _none = subscribe(&one.ch, None, sink(&of_none, ""));
                registered(&mut one.r).await;
                drop(dropped);
                registered(&mut one.r).await;
                one.r.coord_tx.send(CoordRequest::Shutdown).unwrap();
                fact_budget::barrier::until_async(
                    "the coordinator ends",
                    |_: &bool| false,
                    |ended: &bool| *ended,
                    async |_| {
                        epics_base_rs::runtime::task::yield_now().await;
                        Some(one.r.coord_tx.is_closed())
                    },
                )
                .await;
                assert_eq!(take(&one.seen), ["End"]);
                let connected = "Connected Double 1 (true, true)";
                assert_eq!(take(&of_none), [connected, "End"]);
                assert_eq!(take(&of_dropped), [connected]);

                let late = Seen::default();
                let refused = at_once(
                    one.ch
                        .subscribe_in_order_unstable(derived(0.0), sink(&late, "")),
                );
                assert!(matches!(refused, Err(CaError::Shutdown)));
                assert_eq!(take(&late), [""; 0]);
            }

            #[epics_macros_rs::epics_test]
            async fn a_subscription_keeps_its_channel_and_its_drop_cancels_it() {
                fn is_send_and_sync(_: &(impl Send + Sync)) {}
                let mut one = One::new(derived(0.0)).await;
                is_send_and_sync(&one.subscription);
                let other = CaChannel::for_test(one.r.coord_tx.clone());
                drop(std::mem::replace(&mut one.ch, other));
                registered(&mut one.r).await;
                assert_eq!(one.update(1.0).await, ["Double(1.0)"]);

                one.subscription = None;
                registered(&mut one.r).await;
                let ended: Vec<_> = std::iter::from_fn(|| one.r.try_command())
                    .filter_map(|command| match command {
                        TransportCommand::Unsubscribe { sid, subid, .. } => Some((sid, subid)),
                        TransportCommand::ClearChannel { cid: 1, sid, .. } => Some((sid, 0)),
                        _ => None,
                    })
                    .collect();
                assert_eq!(ended, [(11, one.subid), (11, 0)]);
                assert_eq!(take(&one.seen), [""; 0]);
            }
        }
    }
}
