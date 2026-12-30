//! Background search engine.
//!
//! Owns:
//!
//! - A **search socket** (ephemeral UDP) used to broadcast SEARCH requests
//!   and receive SEARCH_RESPONSE messages.
//! - A **beacon socket** (UDP bound to 5076 with `SO_REUSEPORT`) used to
//!   listen for unsolicited server BEACON messages.
//!
//! The engine drives:
//!
//! - Per-PV search retry using a 30-bucket ring at 1 s/tick (pvxs
//!   `client.cpp` `searchBuckets`/`tickSearch`). Each retry advances the
//!   channel by `min(nSearch, 30)` buckets, giving 1 s, 2 s, 3 s, …,
//!   ~29 s cap (pvxs `nBuckets = 30`). See `cascade_smoothed_next`.
//! - Beacon-driven fast reconnect: when a beacon arrives for a server we
//!   have a disconnected channel against, the engine re-issues SEARCH for
//!   that channel immediately.
//! - Beacon anomaly throttling via [`super::beacon_throttle::BeaconTracker`].

// The engine binds a `SearchUdpSocket` on every backend, so a mock UDP
// responder receives a live engine's SEARCH on the exec backend as it does on
// the host.

// RTEMS-EXEC-MODEL-ALLOW(8): checked - these run and pass in the exec-backend
// suite.
use std::collections::{HashMap, HashSet};
use std::io::Cursor;
use std::net::{IpAddr, Ipv4Addr, SocketAddr, SocketAddrV4, SocketAddrV6};
use std::pin::Pin;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, OnceLock};
use std::task::Poll;
use std::time::Duration;

// The v4 UDP SEARCH/beacon transport is bound on **every** backend, through
// `SearchUdpSocket` — one type whose `exec_backend` arm is a single wildcard
// socket with a receive-pump thread, because there is no reactor to register
// a `tokio::net::UdpSocket` with there: this engine runs on a callback-pool
// worker (`runtime::task::spawn`), where `tokio::net::UdpSocket` panics with
// "there is no reactor running" even when the process has a runtime elsewhere.
// The IPv6 half binds through `SearchUdpSocketV6` on both backends, over the
// same receive pump.
use crate::config::Endpoint;
use epics_base_rs::net::search_udp::{SearchDatagram, SearchUdpSocket, SearchUdpSocketV6};
use tokio::io::AsyncWriteExt;
use tokio::sync::{mpsc, oneshot};
// The periodic/one-shot timers come from the `runtime::task` seam, NOT from
// `tokio::time`: this loop is spawned through `runtime::task::spawn`, which on
// the RTEMS target lands it on the callback pool where no tokio timer wheel
// exists. Measured on target: a direct `tokio::time::interval` panics the
// `cbMedium` worker with *"there is no reactor running"* the moment the engine
// starts, and the pvalink monitor never connects.
// Deadlines here are computed with `Instant::now() + window` and then waited
// on with a held `Sleep`, so they must be stamped in the clock the seam's timer
// actually runs on — hosted that is tokio's, which is virtual under
// `start_paused`. Taking `Instant` from the seam alongside the timer is what
// keeps the two from being different timelines.
use epics_base_rs::runtime::restart::RestartPause;
use epics_base_rs::runtime::sync::mpsc as our_mpsc;
use epics_base_rs::runtime::task::{
    Instant, Period, Sleep, deadline_after, deadline_from_now, interval, sleep,
};
use tracing::debug;
use tracing::warn;

use crate::codec::{PvaCodec, SearchFrame};
use crate::error::{PvaError, PvaResult};
use crate::proto::{
    Command, ControlCommand, PVA_VERSION, PvaHeader, ReadExt, decode_size, decode_string,
    ip_from_bytes_allow_unspec,
};

use super::beacon_throttle::{BeaconAction, BeaconTracker};
use super::decode::{
    PeerRole, SearchResponse, SegmentAssembler, decode_search_response, try_parse_frame_role,
};
use super::login::Login;
use super::server_conn::{
    Dialed, ReadSide, Stalled, WriteSide, accept_connection_validated,
    answer_connection_validation, dial_circuit, heartbeat_timeout, read_handshake_init,
    wait_for_validated, within_progress,
};
use super::transport::{accepted, dial_with, offered};
use crate::auth::{ClientTls, TlsClientConfig};
use crate::frame_rx::FrameRx;
use crate::liveness_clock::LivenessClock;

/// Search retry intervals in seconds.
///
/// this constant is NOT used by the engine — actual retry scheduling
/// uses the 30-bucket ring in `run_engine`/`cascade_smoothed_next`
/// (pvxs `client.cpp::tickSearch`), which caps at ~29 s. The values here
/// do not appear in pvxs; the previous doc "matching pvxs clientdiscover.cpp"
/// was incorrect (no such sequence exists there). Retained as public API;
/// do NOT use this to predict channel retry timing.
pub const BACKOFF_SECS: &[u64] = &[1, 1, 2, 5, 10, 15, 30, 60, 120, 210];

/// Default UDP broadcast port for SEARCH/BEACON messages (5076).
pub const DEFAULT_BROADCAST_PORT: u16 = 5076;

/// pvxs `maxSearchPayload` (`src/client.cpp:43-52`): keep one SEARCH
/// datagram under ~MTU so it is not fragmented. A bucket (or a coalesced
/// initial burst) is packed into as few datagrams as fit under this
/// limit rather than one datagram per channel name.
const MAX_SEARCH_PAYLOAD: usize = 1400;

/// pvxs gates each TCP name-server SEARCH write on the connection's live
/// output-buffer byte length: `if(evbuffer_get_length(tx) > 64*1024)` it
/// skips that name server for the tick and relies on the normal retry
/// cadence (`src/client.cpp:1229-1232`). The backpressure signal is queued
/// bytes, not a frame count — 64 near-MTU frames already exceed this — so
/// the engine tracks bytes queued-but-not-yet-written per name server and
/// skips an over-budget one rather than treating a full fixed-count channel
/// as the limit.
const NS_TX_MAX_QUEUED_BYTES: usize = 64 * 1024;

/// pvxs `initialSearchDelay` (`src/client.cpp:43`): the first SEARCH for a
/// freshly created channel is deferred by this window so a burst of
/// channel creation coalesces into one batched datagram instead of one
/// datagram per channel. Mirrors `ContextImpl::scheduleInitialSearch`
/// (`src/client.cpp:761-771`).
const INITIAL_SEARCH_DELAY: Duration = Duration::from_millis(10);

/// pvxs `onSearchS`'s bound (`src/client.cpp:1026-1030`): how many datagrams
/// one socket is read for before the engine turns to anything else.
const SEARCH_RX_BATCH: usize = 40;

/// How old the interface sample behind the SEARCH destinations may grow
/// before a burst samples the host again: pvxs's `IfMapDaemon` period
/// (`evhelper.cpp:766`), whose latest snapshot resolves a multicast
/// destination's `@iface` (`evhelper.cpp:581`). pvxs works out the rest of
/// `searchDest` once, at context setup.
const IFACE_RECHECK: Duration = Duration::from_secs(15);

/// Command sent into the engine.
/// Why a search is being initiated — controls bucket placement and
/// whether the first SEARCH packet fires immediately.
///
/// Mirrors pvxs `client.cpp` (Channel::disconnect / tickSearch):
///
/// - `Initial` is a fresh resolve: the first broadcast leaves with the
///   coalesced initial-search burst, which then places the search in
///   `current_bucket` (pvxs `tickSearch(SearchKind::initial)`), so the
///   next tick retransmits it.
///
/// - `Reconnect` follows pvxs `Channel::disconnect` (src/client.cpp:213)
///   semantics: the search is placed at `current_bucket` with no
///   immediate broadcast, and the next 1 Hz tick fires it. The
///   per-channel retry escalation (`tickSearch` line 1193:
///   `nSearch+1` bucket forward push, capped at `nBuckets`) handles
///   subsequent retransmits at 1 s, 2 s, 3 s, ..., 30 s. Cascade-
///   spread for mass-disconnects is achieved by the natural
///   one-bucket-per-tick rate-limit plus a smoothing rule that
///   defers to `next+1` when the chosen retry bucket is overloaded
///   by 100+ entries (`tickSearch` line 1199).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SearchReason {
    /// Brand-new resolve; channel has never been Active.
    Initial,
    /// Channel was Active and the underlying ServerConn died (or the
    /// server sent CMD_DESTROY_CHANNEL). pvxs-equivalent recovery
    /// path — see the type-level comment.
    Reconnect,
    /// The server answered the SEARCH and then refused CREATE_CHANNEL.
    /// The refusal will often recur on retry (a QSRV field that cannot
    /// be served, an ACL deny), so the re-search is parked in the
    /// furthest future bucket — one full ring revolution, ~30 s — rather
    /// than the current one (pvxs 084336bb, `clientconn.cpp:376-381`).
    /// Riding the current bucket would loop SEARCH → CREATE → refuse
    /// against the same server every ~1 s, forever.
    CreateRefused,
}

pub enum SearchCommand {
    /// Resolve `pv_name` → first [`SearchHit`]. Reply via `responder`
    /// once a SEARCH_RESPONSE comes in.
    Find {
        pv_name: String,
        responder: oneshot::Sender<SearchHit>,
        reason: SearchReason,
    },
    /// Resolve `pv_name` and collect *all* responses received within
    /// the next [`MULTI_SERVER_WINDOW`]. The reply contains every
    /// server [`SearchHit`] that claimed the PV; the caller can fan-out /
    /// fail over.
    FindAll {
        pv_name: String,
        responder: oneshot::Sender<Vec<SearchHit>>,
        reason: SearchReason,
    },
    /// Drop the searches for `pv_name` whose requester dropped its `find()`
    /// (channel dropped or closed); one still awaited is kept.
    Cancel { pv_name: String },
    /// Notify the engine that we observed a beacon — used by external code
    /// (e.g. when running an embedded server in the same process) to feed
    /// beacons into the throttle without binding the multicast port.
    BeaconObserved { server: SocketAddr, guid: [u8; 12] },
    /// Subscribe to discovery events. The returned receiver yields a
    /// `Discovered` for every beacon that observation logic regards as a
    /// new server (first-seen GUID) or a re-observed-after-restart GUID.
    Subscribe {
        responder: oneshot::Sender<mpsc::UnboundedReceiver<Discovered>>,
    },
    /// Force the engine into fast-tick mode for one revolution and
    /// bring every pending search's retry deadline forward. Mirrors
    /// pvxs `Context::hurryUp` — same behaviour as a fresh beacon
    /// from a new server, but driven externally (e.g. an app that
    /// learned via OOB channel that an IOC restarted).
    HurryUp,
    /// Drop the searches for a PV name, or every name when it is empty,
    /// that no requester awaits any more. pvxs `Context::cacheClear` keeps
    /// every channel still in use searching likewise.
    CacheClear { pv_name: String },
    /// Send a "discover" SEARCH (no PV names; flags bit
    /// SEARCH_DISCOVER set) to broadcast targets so any reachable
    /// server replies with a SEARCH_RESPONSE we can convert into
    /// `Discovered::Online`. Mirrors pvxs
    /// `DiscoverBuilder::pingAll(true)` exec path. Effective when the
    /// caller is set up for active discovery rather than passive
    /// beacon listening.
    DiscoverPing,
}

/// Discovery event delivered to subscribers of [`SearchEngine::discover`].
#[derive(Debug, Clone)]
pub enum Discovered {
    /// A beacon arrived for a (server, guid) pair we hadn't seen before,
    /// or a known server reported a different GUID (i.e. restarted).
    ///
    /// `peer` is the UDP source address (origin of the beacon datagram)
    /// while `server` is the advertised TCP endpoint. They differ when
    /// the server binds 0.0.0.0 — the beacon's payload `server` slot is
    /// 0.0.0.0:port and we rewrite it to the peer's IP. `proto` carries
    /// the advertised protocol string ("tcp" / "tls"). pvxs
    /// `Discovered` exposes the same four fields (client.h:967).
    Online {
        server: SocketAddr,
        guid: [u8; 12],
        peer: SocketAddr,
        proto: String,
    },
    /// A server we were tracking has stopped sending beacons for at
    /// least `BEACON_TIMEOUT`, or a known `(server, proto)` reported a new
    /// GUID/peerVersion (the old incarnation timed out). Mirrors pvxs
    /// `Discovered::Timeout` (src/client.cpp:1272), which carries the full
    /// beacon identity — including `proto` and `peer_version` — so a
    /// consumer can retire the exact `(server, proto)` it tracked. Without
    /// `proto`, a server advertising both `tcp` and `tls` at one endpoint
    /// produces two indistinguishable timeouts and the consumer cannot tell
    /// which protocol went away. `peer_version` is the PVA header version
    /// of the *expired* incarnation (pvxs `cur.peerVersion`).
    Timeout {
        server: SocketAddr,
        guid: [u8; 12],
        proto: String,
        peer_version: u8,
    },
}

/// A resolved `SEARCH_RESPONSE` hit: the full server identity decoded from
/// the reply that claimed the PV, not just its address.
///
/// pvxs decodes `{guid, server, proto, peerVersion}` from every
/// `SEARCH_RESPONSE` and, while the channel is still `Searching`, stores
/// the reply GUID directly on the channel (`chan->guid = guid`,
/// src/client.cpp:925-927), so a later duplicate reply is told from the GUID
/// that *actually resolved the channel*.
#[derive(Debug, Clone)]
pub struct SearchHit {
    /// Advertised TCP server endpoint (loopback-rewritten to the UDP peer
    /// when the payload advertised `0.0.0.0`).
    pub server: SocketAddr,
    /// Server GUID decoded from this `SEARCH_RESPONSE`.
    pub guid: [u8; 12],
    /// The protocol of the reply, one the client takes: `"tcp"`, or `"tls"` for
    /// a client that uses TLS.
    pub proto: String,
    /// PVA header version of the reply frame (pvxs `peerVersion`).
    pub peer_version: u8,
}

/// Maximum age of a beacon before the server is treated as offline: pvxs
/// `2*beaconCleanInterval`, 360 s (`client.cpp:1290`).
pub const BEACON_TIMEOUT: Duration = Duration::from_secs(360);

/// Period of the beacon-cleanup tick. pvxs runs `tickBeaconClean` from its
/// 10 s channel-cache cleaner as well as its 180 s beacon cleaner
/// (`client.cpp:1379`, `:1312`), so a server times out within 10 s of
/// [`BEACON_TIMEOUT`].
pub const BEACON_CLEAN_INTERVAL: Period = Period::from_secs(std::num::NonZeroU64::new(10).unwrap());

/// How long the engine collects extra SEARCH_RESPONSE entries after the
/// first one for a given pv name (used by [`SearchCommand::FindAll`]).
pub const MULTI_SERVER_WINDOW: Duration = Duration::from_millis(200);

/// Per-client UDP SEARCH configuration — the address-list / port knobs a
/// caller can override per `PvaClient` instead of inheriting the process
/// environment. Mirrors the UDP-discovery fields of `pvxs::client::Config`
/// (`addressList` client.h:1011-1017, `autoAddrList` client.h:1035-1036,
/// `udp_port` client.h:1029-1030, `tcp_port` client.h:1031-1033; env mapping
/// in `config.cpp`).
///
/// A client's `addressList` is "addresses to which search requests will be
/// sent" (client.h:1011) — UDP SEARCH **targets**, datagrams sent to each
/// address on the broadcast port — NOT TCP name servers (those are a separate
/// `Config::nameServers`, client.h:1024-1027 → [`crate::client_native::context::PvaClientBuilder::name_servers`]).
/// An entry keeps its multicast modifiers ([`crate::config::Endpoint`]) so a
/// `224.0.2.3@iface` target joins the right group.
#[derive(Debug, Clone)]
pub struct ClientSearchConfig {
    /// `EPICS_PVA_ADDR_LIST` — explicit UDP SEARCH destinations. Sent on
    /// [`Self::broadcast_port`]; multicast entries are also joined for
    /// beacon receive.
    pub addr_list: Vec<crate::config::Endpoint>,
    /// `EPICS_PVA_AUTO_ADDR_LIST` — when true, per-NIC directed broadcasts
    /// are added to the SEARCH targets (pvxs `autoAddrList`).
    pub auto_addr_list: bool,
    /// `EPICS_PVA_BROADCAST_PORT` — UDP SEARCH / beacon port (pvxs
    /// `udp_port`). The port SEARCH datagrams are sent to and beacons are
    /// received on.
    pub broadcast_port: u16,
    /// `EPICS_PVA_SERVER_PORT` — the server TCP port (pvxs `tcp_port`). The
    /// engine does not read it; it is what `PvaClient::config` reports.
    pub server_port: u16,
    /// `EPICS_PVA_INTF_ADDR_LIST` (pvxs `interfaces`): the interfaces the
    /// auto address list expands over and the address-list groups join on.
    pub interfaces: Vec<crate::config::Endpoint>,
    /// Receive beacons through the process's shared collectors instead of
    /// sockets of this engine's own, pvxs `Config::overrideShareUDP`
    /// (client.h:1085). Only beacon receive is shared. On by default, as
    /// pvxs's `Config::UDP` (client.h:1044).
    pub share_udp: bool,
}

impl ClientSearchConfig {
    /// Seed from the `EPICS_PVA_*` environment — the default a
    /// [`crate::client_native::context::PvaClientBuilder`] starts from. The address list is parsed against
    /// the broadcast port (pvxs `split_addr_into(..., udp_port)`).
    pub fn from_env() -> Self {
        Self::from_config(&crate::config::env::Config::from_client_env())
    }

    /// The UDP-search half of a client `cfg`.
    pub fn from_config(cfg: &crate::config::env::Config) -> Self {
        Self {
            addr_list: cfg.address_list.clone(),
            auto_addr_list: cfg.auto_addr_list,
            broadcast_port: cfg.udp_port,
            server_port: cfg.tcp_port,
            interfaces: cfg.interfaces.clone(),
            share_udp: true,
        }
    }
}

impl Default for ClientSearchConfig {
    fn default() -> Self {
        Self::from_env()
    }
}

/// The UDP half of the search transport: the sockets, plus the destination
/// policy and response ports that only mean anything while those sockets
/// exist.
///
/// Bundled into one value so a socket and the targets it would transmit to
/// cannot be configured independently, and so the per-client
/// `EPICS_PVA_*` UDP knobs are resolved once at bind time rather than
/// re-read from the process environment each tick.
struct UdpTransport {
    search_sockets: Rebinding<SearchSockets>,
    /// Where beacons on the broadcast port arrive from.
    beacons: Beacons,
    destinations: SearchDestinations,
}

/// The address-list knobs the SEARCH destinations are worked out from,
/// fixed at bind time.
struct SearchAddrList {
    /// Explicit `addr_list` UDP SEARCH targets (already merged with any
    /// programmatic extras) — every datagram is sent to each of these, a
    /// multicast one with its own `,ttl`/`@iface`.
    extra_targets: Vec<Endpoint>,
    /// `EPICS_PVA_INTF_ADDR_LIST` (v4): constrains the auto-broadcast
    /// expansion. Empty = every interface.
    client_interfaces: Vec<Ipv4Addr>,
    /// `EPICS_PVA_BROADCAST_PORT` — the port SEARCH datagrams are sent to
    /// and beacons are received on (pvxs `udp_port`).
    broadcast_port: u16,
    /// `EPICS_PVA_AUTO_ADDR_LIST` — when true, per-NIC directed broadcasts
    /// are added to the SEARCH targets (pvxs `autoAddrList`).
    auto_addr_list: bool,
}

/// The host's interfaces as the SEARCH destinations read them.
#[derive(PartialEq)]
struct HostIfaces {
    v4: Vec<epics_base_rs::net::iface_v4::IfaceV4>,
    /// [`read_ifaces`] of the listed entries.
    names: Option<crate::config::IfaceMap>,
}

impl HostIfaces {
    fn sample(list: &SearchAddrList) -> std::io::Result<Self> {
        Ok(Self {
            v4: epics_base_rs::net::iface_v4::enumerate()?,
            names: read_ifaces(&list.extra_targets),
        })
    }
}

/// pvxs `searchDest` (`client.cpp:601-619`): every UDP SEARCH destination,
/// worked out from the address list and the host's interfaces at bind time
/// as pvxs does at context setup. Before a burst the interfaces are sampled
/// again once the last sample is [`IFACE_RECHECK`] old, and the destinations
/// are worked out again only when they differ.
struct SearchDestinations {
    list: SearchAddrList,
    host: HostIfaces,
    /// When all of `host` was last read; `None` until it is.
    sampled: Option<Instant>,
    targets: Vec<SearchTarget>,
}

impl SearchDestinations {
    fn new(list: SearchAddrList, host: std::io::Result<HostIfaces>) -> Self {
        let mut destinations = Self {
            host: HostIfaces {
                v4: Vec::new(),
                names: None,
            },
            targets: search_targets(&list, &[]),
            list,
            sampled: None,
        };
        destinations.refresh_from(host);
        destinations
    }

    fn due(&self) -> bool {
        self.sampled
            .is_none_or(|sampled| sampled.elapsed() >= IFACE_RECHECK)
    }

    fn refresh(&mut self) {
        if self.due() {
            self.refresh_from(HostIfaces::sample(&self.list));
        }
    }

    /// Takes `host` as read now; returns whether the destinations changed.
    /// What could not be read stays as last read, and the next burst reads
    /// again.
    fn refresh_from(&mut self, host: std::io::Result<HostIfaces>) -> bool {
        let Ok(mut host) = host else {
            return false;
        };
        if host.names.is_some() {
            self.sampled = Some(Instant::now());
        } else {
            host.names = self.host.names.clone();
        }
        if host == self.host {
            return false;
        }
        let mut targets = search_targets(&self.list, &host.v4);
        for st in &mut targets {
            st.failing = self
                .targets
                .iter()
                .any(|old| old.failing && old.ep == st.ep);
        }
        self.targets = targets;
        self.host = host;
        true
    }
}

impl UdpTransport {
    fn burst(&mut self) -> UdpBurst<'_> {
        UdpBurst {
            sockets: self.search_sockets.serving(),
            port_v4: self.response_port(),
            port_v6: self.response_port_v6(),
            destinations: &mut self.destinations,
        }
    }

    /// Response port stamped into every v4 SEARCH frame: the search
    /// socket's, as bound now.
    fn response_port(&self) -> u16 {
        let sockets = self.search_sockets.current();
        sockets.v4.local_addrs().first().map_or(0, |a| a.port())
    }

    /// Response port stamped into v6 SEARCH frames. A SEARCH frame must
    /// advertise the response port of the socket it is transmitted on (pvxs
    /// honours the advertised `response_port`, `udp_collector.cpp:380
    /// setPort`), and the v6 one has another than the v4 one where a stranger
    /// holds that on IPv6.
    fn response_port_v6(&self) -> u16 {
        let sockets = self.search_sockets.current();
        let v6 = sockets.v6.get().and_then(local_port_v6);
        v6.unwrap_or_else(|| self.response_port())
    }
}

/// The beacons on the broadcast port, of both families, from the process's
/// collectors, or from collectors of this client's own without `share_udp`.
struct Beacons {
    /// Read only by the engine loop; the lock is never contended.
    rx: tokio::sync::Mutex<our_mpsc::Receiver<crate::udp_collector::Beacon>>,
    /// Empty where no family could bind: beacon-driven fast reconnect is
    /// best-effort.
    _listeners: Vec<crate::udp_collector::Listener>,
}

#[cfg(test)]
impl Beacons {
    fn none() -> Self {
        let (_, rx) = our_mpsc::channel(1);
        Self {
            rx: tokio::sync::Mutex::new(rx),
            _listeners: Vec::new(),
        }
    }
}

/// Beacons the engine's queue holds; the collector drops the rest for it,
/// as a full socket buffer would.
const BEACON_BACKLOG: usize = 256;

impl Beacons {
    fn bind(config: &ClientSearchConfig) -> Self {
        use crate::udp_collector::{Family, McastGroup, UdpManager};
        let manager = UdpManager::instance(config.share_udp);
        let (tx, rx) = our_mpsc::channel(BEACON_BACKLOG);
        // pvxs `Config::expand` (`config.cpp:640-643`): the address list's
        // groups join only under `autoAddrList`.
        let groups =
            McastGroup::asked(&config.interfaces, &config.addr_list, config.auto_addr_list);
        let port = config.broadcast_port;
        // pvxs `client.cpp:640-651`: the wildcard of each family.
        let listeners = [Family::V4, Family::V6]
            .into_iter()
            .filter_map(|family| {
                manager
                    .on_beacon_of(family, port, &groups, tx.clone())
                    .inspect_err(|e| debug!("{family:?} beacon receive on {port}: {e}"))
                    .ok()
            })
            .collect();
        Self {
            rx: tokio::sync::Mutex::new(rx),
            _listeners: listeners,
        }
    }
}

/// How the engine reaches servers with SEARCH.
///
/// These are two transports, not "a socket, optionally". Every UDP-only
/// piece of state lives inside the variant that owns the sockets, and each
/// UDP `select!` arm is a method on this type — so "a UDP socket is bound"
/// and "the arm that reads it is armed" are the same match rather than two
/// facts that can disagree. An `Option<SearchUdpSocket>` plus an `if let` per
/// arm would leave them able to disagree.
enum SearchTransport {
    /// UDP SEARCH and beacon receive, alongside any TCP name servers.
    ///
    /// Built on every backend.
    Udp(Box<UdpTransport>),
    /// No UDP socket is bound at all. Every SEARCH goes out over the
    /// configured TCP name servers (`ns_task`), and every UDP arm parks
    /// forever.
    NameServersOnly,
}

impl SearchTransport {
    /// Bind the UDP search and beacon sockets and resolve this client's
    /// SEARCH destination policy — the whole of the UDP transport, so that
    /// binding a socket and deciding where it transmits are one step.
    ///
    /// `extra` are the programmatic SEARCH targets; the config's
    /// `addr_list` is merged into them here (pva2pva client-config
    /// semantics: address-list entries are UDP SEARCH destinations on
    /// `broadcast_port`, never TCP name servers).
    async fn bind_udp(config: &ClientSearchConfig, extra: Vec<SocketAddr>) -> PvaResult<Self> {
        // `EPICS_PVA_INTF_ADDR_LIST` (v4 entries) constrains the
        // auto-broadcast address expansion (in `search_targets`) to the
        // listed interfaces, not the search socket, as pvxs applies
        // `client::Config::interfaces` only to `expandAddrList` / `addGroups`
        // (`config.cpp:624-651`) and beacon receive: an explicit
        // `EPICS_PVA_ADDR_LIST` target goes where the OS routes it.
        let mut client_interfaces: Vec<Ipv4Addr> = Vec::new();
        for ep in &config.interfaces {
            if let IpAddr::V4(v4) = ep.addr.ip()
                && !client_interfaces.contains(&v4)
            {
                client_interfaces.push(v4);
            }
        }

        let search_sockets = SearchSockets::bind().await?;
        let v6_available = search_sockets.v6.get().is_some();
        let search_sockets = Rebinding::new("search socket pair", search_sockets, || async {
            SearchSockets::bind().await.ok()
        });
        let beacons = Beacons::bind(config);

        // The programmatic extras, then the per-client address list. The
        // list was parsed once (DNS-resolved, `$(VAR)`-expanded) at
        // config-build time via the shared `parse_endpoints_with_port`, so
        // `IP`, `IP:port`, `hostname`, and `hostname:port` all work.
        //
        // v6 entries are routable only when
        // the v6 search socket bound. On a host with no v6 stack, drop them
        // (avoiding the InvalidInput retry storm on the v4 socket) with a
        // one-shot warning rather than silently.
        let (dropped_v6, listed): (Vec<Endpoint>, Vec<Endpoint>) = extra
            .into_iter()
            .map(Endpoint::from)
            .chain(config.addr_list.iter().cloned())
            .partition(|ep| ep.addr.is_ipv6() && !v6_available);
        let extra_targets = crate::config::env::dedup_endpoints(listed);
        if !dropped_v6.is_empty() {
            warn!(
                dropped = ?dropped_v6.iter().map(|e| e.addr).collect::<Vec<_>>(),
                "client addr_list contained IPv6 entries but no usable v6 \
                 socket could be bound on this host. Dropping these entries; \
                 the rest of the search remains IPv4-only."
            );
        }

        let list = SearchAddrList {
            extra_targets,
            client_interfaces,
            broadcast_port: config.broadcast_port,
            auto_addr_list: config.auto_addr_list,
        };
        let host = HostIfaces::sample(&list);
        Ok(Self::Udp(Box::new(UdpTransport {
            search_sockets,
            beacons,
            destinations: SearchDestinations::new(list, host),
        })))
    }

    /// True when this transport has no UDP SEARCH destination to transmit
    /// to. pvxs pairs exactly this with an empty name-server list before
    /// warning that the context can reach nothing (`src/client.cpp:633`).
    fn has_no_udp_destinations(&self) -> bool {
        match self {
            Self::NameServersOnly => true,
            Self::Udp(u) => {
                let list = &u.destinations.list;
                list.extra_targets.is_empty() && !list.auto_addr_list
            }
        }
    }

    /// Every UDP address this transport bound. Empty for
    /// [`Self::NameServersOnly`] because that variant holds no socket —
    /// the "bound no UDP socket" property is a fact about the type, and
    /// this is the runtime read of it.
    ///
    /// Test-only: nothing in the engine needs to know its own bound
    /// addresses, so this exists for the stage-1 gate
    /// (`stage1_name_servers_only_resolves_without_binding_udp`) rather
    /// than being production surface that happens to be tested.
    #[cfg(test)]
    fn bound_udp_addrs(&self) -> Vec<SocketAddr> {
        match self {
            Self::NameServersOnly => Vec::new(),
            Self::Udp(u) => {
                let sockets = u.search_sockets.current();
                let mut addrs = sockets.v4.local_addrs();
                if let Some(s) = sockets.v6.get() {
                    addrs.extend(local_port_v6(s).map(|p| {
                        SocketAddr::V6(std::net::SocketAddrV6::new(
                            std::net::Ipv6Addr::UNSPECIFIED,
                            p,
                            0,
                            0,
                        ))
                    }));
                }
                addrs.extend(
                    u.beacons
                        ._listeners
                        .iter()
                        .map(|l| SocketAddr::from((Ipv4Addr::UNSPECIFIED, l.port()))),
                );
                addrs
            }
        }
    }

    /// `select!` arm: the next v4 SEARCH_RESPONSE datagram. Parks forever
    /// without a UDP transport — the degradation shape the optional beacon
    /// socket already used.
    async fn recv_search(&self, buf: &mut [u8]) -> std::io::Result<(usize, SocketAddr)> {
        match self {
            Self::Udp(u) => loop {
                let sockets = u.search_sockets.current();
                let received = sockets.v4.recv(buf).await.map(|d| (d.n, d.src));
                if let Some(received) = u.search_sockets.received(&sockets, received).await {
                    return received;
                }
            },
            Self::NameServersOnly => {
                let _ = buf;
                std::future::pending().await
            }
        }
    }

    /// `select!` arm: the next v6 SEARCH_RESPONSE datagram. Parks forever
    /// without a UDP transport, and equally when v6 is unavailable.
    async fn recv_search_v6(&self, buf: &mut [u8]) -> std::io::Result<(usize, SocketAddr)> {
        match self {
            Self::Udp(u) => loop {
                let sockets = u.search_sockets.current();
                let Some(v6) = sockets.v6.get() else {
                    return std::future::pending().await;
                };
                let received = v6.recv(buf).await.map(|d| (d.n, d.src));
                if let Some(received) = u.search_sockets.received(&sockets, received).await {
                    return received;
                }
            },
            Self::NameServersOnly => {
                let _ = buf;
                std::future::pending().await
            }
        }
    }

    /// pvxs `onSearchS` (`src/client.cpp:1019-1036`): the datagram the v4
    /// receive arm woke for, `n` bytes from `peer` in `replies.buf`, then the
    /// ones queued behind it on that socket, [`SEARCH_RX_BATCH`] in all at
    /// most, before the loop waits again. Returns how many it applied.
    fn read_batch_v4(&self, replies: &mut Replies<'_>, n: usize, peer: SocketAddr) -> usize {
        replies.apply(n, peer);
        1 + match self {
            Self::Udp(u) => {
                let sockets = u.search_sockets.current();
                replies.drain(SEARCH_RX_BATCH - 1, |buf| sockets.v4.try_recv(buf))
            }
            Self::NameServersOnly => 0,
        }
    }

    /// [`Self::read_batch_v4`] for the v6 receive arm.
    fn read_batch_v6(&self, replies: &mut Replies<'_>, n: usize, peer: SocketAddr) -> usize {
        replies.apply(n, peer);
        1 + match self {
            Self::Udp(u) => u.search_sockets.current().v6.get().map_or(0, |v6| {
                replies.drain(SEARCH_RX_BATCH - 1, |buf| v6.try_recv(buf))
            }),
            Self::NameServersOnly => 0,
        }
    }

    /// `select!` arm: the next BEACON datagram, of either family.
    async fn recv_beacon(&self, buf: &mut [u8]) -> (usize, SocketAddr) {
        let Self::Udp(u) = self else {
            let _ = buf;
            return std::future::pending().await;
        };
        match u.beacons.rx.lock().await.recv().await {
            Some(d) => {
                let n = d.bytes.len().min(buf.len());
                buf[..n].copy_from_slice(&d.bytes[..n]);
                (n, d.from)
            }
            None => std::future::pending().await,
        }
    }

    /// What a burst sends from, the destinations refreshed for it; `None`
    /// without UDP. The response ports these datagrams advertise exist only
    /// inside `UdpTransport`.
    async fn udp_burst(&mut self) -> Option<UdpBurst<'_>> {
        let Self::Udp(u) = self else {
            return None;
        };
        u.destinations.refresh();
        let to_v6 = |st: &SearchTarget| st.ep.addr.is_ipv6();
        if u.destinations.targets.iter().any(to_v6)
            && let Some(sockets) = u.search_sockets.serving()
        {
            sockets.bind_v6().await;
        }
        Some(u.burst())
    }

    /// pvxs `DiscoverBuilder::pingAll` wire format (`src/client.cpp:1054-1074`):
    /// an empty SEARCH with the `MustReply` flag, zero protocols and zero
    /// channels, which every reachable PVA server answers. UDP-only by
    /// nature — discovery has no name-server equivalent.
    async fn broadcast_discover(&mut self, frame: &mut SearchFrame) {
        if let Some(mut udp) = self.udp_burst().await {
            // Stamp the fixed pvxs `search_seq` ("find") rather than a fresh
            // randomized id: the discovery-pong receive path gates on this
            // exact value (src/client.cpp:889) so an unrelated found=false reply
            // is not promoted to a fake beacon.
            frame.begin_discover(SEARCH_SEQ);
            frame.finish();
            udp.send(frame).await;
        }
    }
}

/// Public handle to the engine. Cheap to clone (it's just a sender).
#[derive(Clone)]
pub struct SearchEngine {
    cmd_tx: our_mpsc::Sender<SearchCommand>,
    /// Unbounded, so a channel can enter the ring from a lock it holds.
    watch_tx: our_mpsc::UnboundedSender<Watch>,
    pub beacons: Arc<BeaconTracker>,
    closed: tokio_util::sync::CancellationToken,
    ignore_guids: IgnoreGuids,
}

/// Takes a channel's search answer on the reply, as pvxs `procSearchReply`
/// moves the channel on (`client.cpp:921-936`). Called on the engine's task,
/// so it must not wait.
pub(crate) trait SearchWaiter: Send + Sync {
    fn found(&self, hit: SearchHit);
}

/// A search whose answer goes to its waiter, which it lasts as long as.
pub(crate) struct Watch {
    pv_name: String,
    waiter: std::sync::Weak<dyn SearchWaiter>,
    entry: Entry,
}

/// Where a search enters the ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Entry {
    Reason(SearchReason),
    /// [`HOLDOFF_BUCKETS`] on, after a connect failure.
    Holdoff,
}

/// pvxs `Channel::disconnect` puts a channel whose connect failed this many
/// buckets on, to slow its reconnect loop (`client.cpp:156-165`, `:213`).
const HOLDOFF_BUCKETS: usize = 10;

/// [`HOLDOFF_BUCKETS`] of the ring's 1 s ticks.
pub(super) const RING_HOLDOFF: Duration = Duration::from_secs(HOLDOFF_BUCKETS as u64);

impl SearchEngine {
    /// Spawn the engine. Returns a handle that channels use to issue
    /// `find()` requests.
    /// Spawn a search engine without TCP name-server credentials: name-server
    /// handshakes still select `"ca"` if the server offers it but send empty
    /// user/host. The public entry point for discovery-only callers that
    /// configure no name servers (`name_servers` empty → no NS handshake runs).
    pub async fn spawn(
        reactor: &epics_base_rs::runtime::task::Reactor,
        extra_targets: Vec<SocketAddr>,
        name_servers: Vec<SocketAddr>,
    ) -> PvaResult<Self> {
        Self::spawn_inner(
            reactor,
            Self::env_transport(extra_targets).await?,
            NameServerConfig {
                addrs: name_servers,
                login: Arc::new(Login::own("", "")),
                tcp_timeout: heartbeat_timeout(),
            },
            ClientTls::Off,
            IgnoreGuids::default(),
        )
        .await
    }

    /// Build the SEARCH transport from the process environment: a bound UDP
    /// SEARCH socket plus the optional beacon listener, on every backend. The
    /// single place that choice is made, so the three UDP-config spawn entry
    /// points cannot drift apart.
    async fn env_transport(extra_targets: Vec<SocketAddr>) -> PvaResult<SearchTransport> {
        SearchTransport::bind_udp(&ClientSearchConfig::from_env(), extra_targets).await
    }

    /// Spawn with an explicit per-client UDP SEARCH config (address list /
    /// auto-addr / broadcast & server ports) instead of the process
    /// environment, plus the client's CA credentials for TCP name servers.
    /// The config's `addr_list` is sent on its `broadcast_port` as UDP
    /// SEARCH targets (pva2pva client-config semantics; see
    /// [`ClientSearchConfig`]).
    pub async fn spawn_with_config(
        reactor: &epics_base_rs::runtime::task::Reactor,
        config: ClientSearchConfig,
        extra_targets: Vec<SocketAddr>,
        name_servers: Vec<SocketAddr>,
        ns_user: epics_base_rs::types::PvString,
        ns_host: epics_base_rs::types::PvString,
        ns_tcp_timeout: Duration,
    ) -> PvaResult<Self> {
        Self::spawn_inner(
            reactor,
            Self::config_transport(config, extra_targets).await?,
            NameServerConfig {
                addrs: name_servers,
                login: Arc::new(Login::own(ns_user, ns_host)),
                tcp_timeout: ns_tcp_timeout,
            },
            ClientTls::Off,
            IgnoreGuids::default(),
        )
        .await
    }

    /// [`Self::spawn_with_config`] for a client, searching for the servers
    /// `tls` lets it use and dropping the replies of those its `ignore_guids`
    /// names. The other constructors search as a client without TLS.
    pub(super) async fn spawn_for_client(
        reactor: &epics_base_rs::runtime::task::Reactor,
        config: ClientSearchConfig,
        name_servers: NameServerConfig,
        tls: ClientTls,
        ignore_guids: IgnoreGuids,
    ) -> PvaResult<Self> {
        Self::spawn_inner(
            reactor,
            Self::config_transport(config, Vec::new()).await?,
            name_servers,
            tls,
            ignore_guids,
        )
        .await
    }

    /// Build the SEARCH transport from an explicit per-client
    /// [`ClientSearchConfig`] rather than the process environment. Its UDP
    /// knobs (address list, ports, auto-addr) apply on every backend.
    async fn config_transport(
        config: ClientSearchConfig,
        extra_targets: Vec<SocketAddr>,
    ) -> PvaResult<SearchTransport> {
        SearchTransport::bind_udp(&config, extra_targets).await
    }

    /// Spawn with the client's CA credentials for TCP name-server connections,
    /// so a name-server handshake authenticates as the same user/host as a
    /// normal server connection. pvxs builds name-server peers with the same
    /// `Connection::build()` and auth negotiation as ordinary TCP servers and
    /// only flips `nameserver = true` afterward (src/client.cpp:674-685); there is
    /// no separate name-server auth policy.
    pub async fn spawn_with_auth(
        reactor: &epics_base_rs::runtime::task::Reactor,
        extra_targets: Vec<SocketAddr>,
        name_servers: Vec<SocketAddr>,
        ns_user: epics_base_rs::types::PvString,
        ns_host: epics_base_rs::types::PvString,
        ns_tcp_timeout: Duration,
    ) -> PvaResult<Self> {
        Self::spawn_inner(
            reactor,
            Self::env_transport(extra_targets).await?,
            NameServerConfig {
                addrs: name_servers,
                login: Arc::new(Login::own(ns_user, ns_host)),
                tcp_timeout: ns_tcp_timeout,
            },
            ClientTls::Off,
            IgnoreGuids::default(),
        )
        .await
    }

    /// Spawn an engine that binds **no UDP socket at all** and reaches every
    /// server over the TCP name servers alone (`EPICS_PVA_NAME_SERVERS`).
    ///
    /// An explicit configuration choice, not a target's capability: every
    /// backend can bind the UDP transport, and [`Self::spawn`] does. This is
    /// for a client that must not emit broadcast at all — a locked-down
    /// subnet, or a gateway reached only through `EPICS_PVA_NAME_SERVERS`.
    ///
    /// It is a deliberate deviation from pvxs, which always binds its search
    /// and beacon sockets (`src/client.cpp:578-590`, `:640-652`) regardless of
    /// configuration. The cost is UDP discovery: no beacons, so no
    /// beacon-driven fast reconnect and no `discover()` events. SEARCH retry
    /// still runs on the 1 Hz bucket ring, over the name-server connections.
    pub async fn spawn_name_servers_only(
        reactor: &epics_base_rs::runtime::task::Reactor,
        name_servers: Vec<SocketAddr>,
        ns_user: epics_base_rs::types::PvString,
        ns_host: epics_base_rs::types::PvString,
        ns_tcp_timeout: Duration,
    ) -> PvaResult<Self> {
        Self::spawn_inner(
            reactor,
            SearchTransport::NameServersOnly,
            NameServerConfig {
                addrs: name_servers,
                login: Arc::new(Login::own(ns_user, ns_host)),
                tcp_timeout: ns_tcp_timeout,
            },
            ClientTls::Off,
            IgnoreGuids::default(),
        )
        .await
    }

    async fn spawn_inner(
        reactor: &epics_base_rs::runtime::task::Reactor,
        transport: SearchTransport,
        name_servers: NameServerConfig,
        tls: ClientTls,
        ignore_guids: IgnoreGuids,
    ) -> PvaResult<Self> {
        let beacons = BeaconTracker::new();
        let (cmd_tx, cmd_rx) = our_mpsc::channel::<SearchCommand>(256);
        let (watch_tx, watch_rx) = our_mpsc::unbounded_channel::<Watch>();
        let closed = tokio_util::sync::CancellationToken::new();

        // pvxs warns when a Context can reach nothing, as the user otherwise
        // sees only timeouts, and only when `searchDest` and `nameServers`
        // are both empty (src/client.cpp:633): a name-servers-only client
        // resolves every search over TCP.
        if transport.has_no_udp_destinations() && name_servers.addrs.is_empty() {
            crate::pvxs_log::log(
                crate::pvxs_log::CLIENT_SETUP,
                crate::pvxs_log::Level::Err,
                format_args!(
                    "Client context created with no search destinations.  \
                     Nothing much will happen now"
                ),
            );
        }

        reactor.spawn(run_engine(
            reactor.clone(),
            cmd_rx,
            watch_rx,
            transport,
            name_servers,
            tls,
            Shared {
                beacons: beacons.clone(),
                ignore_guids: ignore_guids.clone(),
                closed: closed.clone(),
            },
        ));

        Ok(Self {
            cmd_tx,
            watch_tx,
            beacons,
            closed,
            ignore_guids,
        })
    }

    /// Stops the engine: no search goes out from now on, as pvxs
    /// `ContextImpl::close` cancels its search timer (`client.cpp:693-725`).
    /// Searches in flight end unanswered.
    pub fn close(&self) {
        self.closed.cancel();
    }

    /// Issue a search for `pv_name`. Future resolves to the resolving
    /// [`SearchHit`] (server identity decoded from the SEARCH_RESPONSE)
    /// once a response arrives. `reason` controls whether the first
    /// SEARCH packet fires immediately (`Initial`) or is bucket-spread
    /// (`Reconnect`).
    pub async fn find(&self, pv_name: &str, reason: SearchReason) -> PvaResult<SearchHit> {
        let (tx, rx) = oneshot::channel();
        self.cmd_tx
            .send(SearchCommand::Find {
                pv_name: pv_name.to_string(),
                responder: tx,
                reason,
            })
            .await
            .map_err(|_| PvaError::Protocol("search engine closed".into()))?;
        rx.await
            .map_err(|_| PvaError::Protocol("search request cancelled".into()))
    }

    /// Puts `pv_name` in the search ring at `entry`, its answer going to
    /// `waiter`. The search and its backoff last as long as the waiter,
    /// whether or not anyone waits on it. False once the engine is gone.
    pub(crate) fn watch(
        &self,
        pv_name: &str,
        waiter: std::sync::Weak<dyn SearchWaiter>,
        entry: Entry,
    ) -> bool {
        self.watch_tx
            .send(Watch {
                pv_name: pv_name.to_string(),
                waiter,
                entry,
            })
            .is_ok()
    }

    /// Collect every SEARCH_RESPONSE for `pv_name` within
    /// [`MULTI_SERVER_WINDOW`]. Returns a ranked list — first is the
    /// fastest responder. Empty list means the search timed out.
    pub async fn find_all(&self, pv_name: &str, reason: SearchReason) -> PvaResult<Vec<SearchHit>> {
        let (tx, rx) = oneshot::channel();
        self.cmd_tx
            .send(SearchCommand::FindAll {
                pv_name: pv_name.to_string(),
                responder: tx,
                reason,
            })
            .await
            .map_err(|_| PvaError::Protocol("search engine closed".into()))?;
        rx.await
            .map_err(|_| PvaError::Protocol("search request cancelled".into()))
    }

    pub async fn cancel(&self, pv_name: &str) {
        let _ = self
            .cmd_tx
            .send(SearchCommand::Cancel {
                pv_name: pv_name.to_string(),
            })
            .await;
    }

    pub async fn observe_beacon(&self, server: SocketAddr, guid: [u8; 12]) {
        let _ = self
            .cmd_tx
            .send(SearchCommand::BeaconObserved { server, guid })
            .await;
    }

    /// Most recent GUID this engine heard in a beacon from `addr`; see
    /// [`BeaconTracker::guid_for`].
    pub fn beacon_guid_for(&self, addr: SocketAddr) -> Option<[u8; 12]> {
        self.beacons.guid_for(addr)
    }

    /// Force the engine into fast-tick mode (200 ms × 30 ticks ≈ 6 s)
    /// and reset every pending search's retry deadline. Equivalent to
    /// pvxs `Context::hurryUp`: lets an application kick all pending
    /// searches when it has out-of-band evidence the network changed
    /// (link bounce, new IOC announced over a side channel, etc.).
    pub async fn hurry_up(&self) {
        let _ = self.cmd_tx.send(SearchCommand::HurryUp).await;
    }

    /// Drop the searches for `pv_name` (every name when empty) that no
    /// requester awaits any more; one still awaited is kept, as pvxs
    /// `cacheClear` keeps a channel in use searching.
    pub async fn cache_clear(&self, pv_name: &str) {
        let _ = self
            .cmd_tx
            .send(SearchCommand::CacheClear {
                pv_name: pv_name.to_string(),
            })
            .await;
    }

    /// Set the server-GUID blocklist. SEARCH_RESPONSE frames (including
    /// discovery pongs) from a server whose GUID is on this list are
    /// silently dropped; BEACONs from that server still flow into the
    /// tracker and `discover()` stream. Mirrors pvxs
    /// `Context::ignoreServerGUIDs` — "Ignore any search replies with
    /// these GUIDs" (client.h:593-595), consulted only in procSearchReply.
    /// Every reply read after this returns is judged by the new list, as
    /// pvxs's `loop().call` returns once the list is stored (src/client.cpp:454-462).
    pub fn ignore_server_guids(&self, guids: Vec<[u8; 12]>) {
        *self.ignore_guids.write() = guids.into_iter().collect();
    }

    /// Send a discover ping to broadcast targets — actively solicit
    /// SEARCH_RESPONSE from every reachable server. Pair with
    /// [`Self::discover`] to get `Discovered::Online` events without
    /// waiting for the next beacon. Mirrors pvxs
    /// `DiscoverBuilder::pingAll`.
    pub async fn ping_all(&self) {
        let _ = self.cmd_tx.send(SearchCommand::DiscoverPing).await;
    }

    /// Subscribe to beacon-driven discovery events. The receiver yields a
    /// [`Discovered::Online`] for every (server, guid) pair the
    /// [`BeaconTracker`] regards as new or restarted. Mirrors pvxs's
    /// `client::Context::discover()` callback API.
    ///
    /// The receiver is unbounded, so delivery is lossless: every
    /// `Online`/`Timeout` transition reaches a live consumer even under a
    /// discovery burst, mirroring pvxs's inline-callback delivery
    /// (`ContextImpl::serverEvent`), which has no bounded queue and never
    /// drops an event. A slow consumer's backlog grows rather than losing
    /// events. pvxs keeps each discovery operation until the caller cancels
    /// it (clientdiscover.cpp:103-112); here the subscription ends only when
    /// the receiver is dropped.
    pub async fn discover(&self) -> PvaResult<mpsc::UnboundedReceiver<Discovered>> {
        let (tx, rx) = oneshot::channel();
        self.cmd_tx
            .send(SearchCommand::Subscribe { responder: tx })
            .await
            .map_err(|_| PvaError::Protocol("search engine closed".into()))?;
        rx.await
            .map_err(|_| PvaError::Protocol("subscribe cancelled".into()))
    }
}

// ── The SEARCH sockets ──────────────────────────────────────────────────

/// The client's SEARCH sockets, the IPv6 one beside the IPv4 one. They are
/// bound, and bound again, as one: a stopped one still holds its number, so
/// the other's successor could not take it.
struct SearchSockets {
    /// Bound to the wildcard: the routing table picks the source of each
    /// SEARCH, and the unicast SEARCH_RESPONSE is taken on any address of the
    /// host, at the port [`UdpTransport::response_port`] advertises.
    v4: SearchUdpSocket,
    /// Empty on a host or target with no usable IPv6 stack; the engine then
    /// runs IPv4-only.
    v6: OnceLock<SearchUdpSocketV6>,
}

impl SearchSockets {
    async fn bind() -> PvaResult<Self> {
        let refused = |e: std::io::Error| {
            PvaError::ResourceExhausted(format!("cannot bind the SEARCH socket: {e}"))
        };
        // The wildcard, as pvxs `searchTx4` (`src/client.cpp:578-590`), whatever
        // `EPICS_PVA_INTF_ADDR_LIST` says: that list is `search_targets`'s.
        #[cfg(all(exec_backend, unix))]
        let v4 = {
            let poller = super::server_conn::client_poller().await.map_err(refused)?;
            SearchUdpSocket::bind_ephemeral_on(true, &poller)
        };
        #[cfg(not(all(exec_backend, unix)))]
        let v4 = SearchUdpSocket::bind_ephemeral(true, "PVAC-UDP", PVA_SEARCH_UDP_PRIORITY);
        let sockets = Self {
            v4: v4.map_err(refused)?,
            v6: OnceLock::new(),
        };
        sockets.bind_v6().await;
        Ok(sockets)
    }

    /// Binds the IPv6 socket where there is none. Each burst to an IPv6
    /// destination asks again: a pair bound again keeps its IPv4 socket when
    /// the IPv6 one is refused, and that refusal may pass.
    async fn bind_v6(&self) {
        if self.v6.get().is_some() {
            return;
        }
        #[cfg(all(exec_backend, unix))]
        let bound = match super::server_conn::client_poller().await {
            Ok(poller) => SearchUdpSocketV6::bind_search_on(&self.v4, &poller),
            Err(e) => Err(e),
        };
        #[cfg(not(all(exec_backend, unix)))]
        let bound = SearchUdpSocketV6::bind_search(&self.v4, "PVAC-UDP6", PVA_SEARCH_UDP_PRIORITY);
        match bound {
            Ok(v6) => drop(self.v6.set(v6)),
            Err(e) => debug!("IPv6 SEARCH socket: {e}; v6 disabled"),
        }
    }
}

/// The ephemeral port a bound v6 socket holds, for the SEARCH frame's
/// advertised `response_port`.
fn local_port_v6(sock: &SearchUdpSocketV6) -> Option<u16> {
    sock.local_addrs().first().map(|a| a.port())
}

// ── UDP socket helpers ──────────────────────────────────────────────────

/// The band a SEARCH-receive pump runs at, where the build still has one
/// (`exec_backend` off unix; the host arm ignores it).
///
/// pvxs receives SEARCH replies on the context's worker, with its TCP traffic
/// (`client.cpp:552-555`), so the pump takes that worker's band.
#[cfg(not(all(exec_backend, unix)))]
const PVA_SEARCH_UDP_PRIORITY: epics_base_rs::runtime::task::ThreadPriority =
    super::server_conn::PVA_CLIENT_PRIORITY;

/// A UDP socket kept bound. When its receive stops for good (`BrokenPipe`:
/// the poller or pump that served it is gone) it is bound again, through the
/// client poller where it was bound on one, which replaces a stopped poller,
/// and at most once per [`RestartPause`], so one that keeps stopping is not
/// rebound in a loop. Until then its receive waits, and the engine searches
/// on over its other sockets and name servers, as pvxs carries on after a
/// UDP receive error (`client.cpp:961-970`).
struct Rebinding<S> {
    /// What the socket is, for the log.
    what: &'static str,
    state: parking_lot::Mutex<Bound<S>>,
    /// Held by the receive that binds again; the others wait for its outcome.
    binding: tokio::sync::Mutex<()>,
    bind: Box<dyn Fn() -> BindFuture<S> + Send + Sync>,
}

type BindFuture<S> = std::pin::Pin<Box<dyn std::future::Future<Output = Option<S>> + Send>>;

struct Bound<S> {
    socket: Arc<S>,
    pause: RestartPause,
    serving: Serving,
}

enum Serving {
    Yes,
    /// `socket` stopped. `ran` is how long the last start's socket served,
    /// `None` when that start failed to bind.
    No {
        ran: Option<Duration>,
    },
}

impl<S: Send + Sync + 'static> Rebinding<S> {
    fn new<F>(what: &'static str, socket: S, bind: impl Fn() -> F + Send + Sync + 'static) -> Self
    where
        F: std::future::Future<Output = Option<S>> + Send + 'static,
    {
        let mut pause = RestartPause::new();
        pause.start(None);
        Self {
            what,
            state: parking_lot::Mutex::new(Bound {
                socket: Arc::new(socket),
                pause,
                serving: Serving::Yes,
            }),
            binding: tokio::sync::Mutex::new(()),
            bind: Box::new(move || Box::pin(bind())),
        }
    }

    fn current(&self) -> Arc<S> {
        Arc::clone(&self.state.lock().socket)
    }

    /// The socket while it serves: a reply to a stopped one's port reaches
    /// no reader, so nothing is sent from it until it is bound again.
    fn serving(&self) -> Option<Arc<S>> {
        let bound = self.state.lock();
        match bound.serving {
            Serving::Yes => Some(Arc::clone(&bound.socket)),
            Serving::No { .. } => None,
        }
    }

    /// Binds again if `received` says `socket` stopped for good, and
    /// returns once it is replaced; hands any other result back. Every
    /// receive goes through here, so none of them is left on a dead socket.
    async fn received<T>(
        &self,
        socket: &Arc<S>,
        received: std::io::Result<T>,
    ) -> Option<std::io::Result<T>> {
        match received {
            Err(e) if e.kind() == std::io::ErrorKind::BrokenPipe => {
                self.rebind(socket, &e).await;
                None
            }
            received => Some(received),
        }
    }

    /// Returns once `stopped` is replaced. A start is recorded only with its
    /// bind's outcome, so a receive dropped meanwhile costs no start.
    async fn rebind(&self, stopped: &Arc<S>, why: &std::io::Error) {
        let _binding = self.binding.lock().await;
        loop {
            let (left, ran) = {
                let mut bound = self.state.lock();
                if !Arc::ptr_eq(&bound.socket, stopped) {
                    return;
                }
                let ran = match bound.serving {
                    Serving::Yes => {
                        let ran = bound.pause.started_at().map(|at| at.elapsed());
                        bound.serving = Serving::No { ran };
                        warn!(
                            "PVA search engine: the {} stopped ({why}); binding it again",
                            self.what
                        );
                        ran
                    }
                    Serving::No { ran } => ran,
                };
                (bound.pause.left(), ran)
            };
            if !left.is_zero() {
                sleep(left).await;
                continue;
            }
            let rebound = (self.bind)().await;
            let mut bound = self.state.lock();
            if !Arc::ptr_eq(&bound.socket, stopped) {
                return;
            }
            let pause = bound.pause.start(ran);
            let Some(socket) = rebound else {
                bound.serving = Serving::No { ran: None };
                warn!(
                    "PVA search engine: the {} cannot bind again; the next try no sooner than \
                     {pause:?} after this one",
                    self.what
                );
                continue;
            };
            bound.socket = Arc::new(socket);
            bound.serving = Serving::Yes;
            drop(bound);
            warn!(
                "PVA search engine: the {} is bound again; the next no sooner than {pause:?} \
                 after it",
                self.what
            );
            return;
        }
    }
}

// ── Engine main loop ────────────────────────────────────────────────────

enum Responder {
    Single(Once),
    Multi {
        responder: oneshot::Sender<Vec<SearchHit>>,
        accumulated: Vec<SearchHit>,
        /// End of the reply window; `None` until the first broadcast,
        /// which opens it.
        deadline: Option<Instant>,
    },
}

impl Responder {
    fn is_closed(&self) -> bool {
        match self {
            Responder::Single(tx) => tx.is_closed(),
            Responder::Multi { responder, .. } => responder.is_closed(),
        }
    }
}

/// The open FindAll reply windows, in the order they opened: every window
/// lasts [`MULTI_SERVER_WINDOW`], so that is also the order they end, and
/// the earliest end is at the front without a pass over `pending`.
#[derive(Default)]
struct ReplyWindows(std::collections::VecDeque<(Instant, u32)>);

impl ReplyWindows {
    /// Opens the window of search `sid` at its first broadcast; a later
    /// broadcast leaves it as it is.
    fn open(&mut self, sid: u32, responder: &mut Responder, now: Instant) {
        if let Responder::Multi {
            deadline: end @ None,
            ..
        } = responder
        {
            let at = deadline_after(now, MULTI_SERVER_WINDOW);
            *end = Some(at);
            self.0.push_back((at, sid));
        }
    }

    /// The end of the earliest window whose search is still pending.
    fn next_end(&mut self, pending: &HashMap<u32, Pending>) -> Option<Instant> {
        while let Some(&(at, sid)) = self.0.front() {
            let open = pending.get(&sid).is_some_and(|p| {
                matches!(p.responder, Responder::Multi { deadline: Some(end), .. } if end == at)
            });
            if open {
                return Some(at);
            }
            self.0.pop_front();
        }
        None
    }
}

/// Where a search's first hit goes: a `find()` caller or a [`Watch`]er.
enum Once {
    Find(oneshot::Sender<SearchHit>),
    Waiter(std::sync::Weak<dyn SearchWaiter>),
}

impl Once {
    fn is_closed(&self) -> bool {
        match self {
            Once::Find(tx) => tx.is_closed(),
            Once::Waiter(w) => w.strong_count() == 0,
        }
    }

    fn send(self, hit: SearchHit) {
        match self {
            Once::Find(tx) => {
                let _ = tx.send(hit);
            }
            Once::Waiter(w) => {
                if let Some(w) = w.upgrade() {
                    w.found(hit);
                }
            }
        }
    }
}

impl From<oneshot::Sender<SearchHit>> for Once {
    fn from(tx: oneshot::Sender<SearchHit>) -> Self {
        Once::Find(tx)
    }
}

/// Puts search `sid` at `entry`, returning its ring bucket, or `None` while
/// it waits in the initial-search window.
fn enter_ring(
    sid: u32,
    entry: Entry,
    current_bucket: usize,
    search_buckets: &mut [Vec<u32>],
    initial_pending: &mut Vec<u32>,
    initial_deadline: &mut Option<Instant>,
) -> Option<usize> {
    let b = match entry {
        Entry::Reason(SearchReason::Initial) => {
            // Defer the first broadcast into the coalescing window instead of
            // sending one datagram now — a burst of channel creation is
            // packed into one batched SEARCH on flush (pvxs initialSearcher).
            initial_pending.push(sid);
            initial_deadline.get_or_insert_with(|| deadline_from_now(INITIAL_SEARCH_DELAY));
            return None;
        }
        Entry::Reason(reason) => placement_bucket(current_bucket, reason),
        Entry::Holdoff => (current_bucket + HOLDOFF_BUCKETS) % N_SEARCH_BUCKETS,
    };
    search_buckets[b].push(sid);
    Some(b)
}

/// Enters a search for `pv_name` in `pending` under the next search ID no
/// pending search holds, as pvxs skips the live CIDs it searches by
/// (`client.cpp:369-371`): inserting under a reused ID drops a live search.
fn claim_search<'a>(
    next: &mut u32,
    pending: &'a mut HashMap<u32, Pending>,
    pv_name: String,
    responder: Responder,
) -> (u32, &'a mut Pending) {
    let sid = loop {
        let sid = *next;
        *next = next.wrapping_add(1);
        if !pending.contains_key(&sid) {
            break sid;
        }
    };
    let p = pending.entry(sid).or_insert(Pending {
        pv_name,
        responder,
        n_search: 0,
        bucket: None,
    });
    (sid, p)
}

/// Ends the pending searches for `pv_name` (every name when `None`) whose
/// requester dropped its `find()`. A search still awaited ends only when it
/// is answered or dropped, so no command can cancel another caller's.
fn drop_abandoned(
    pending: &mut HashMap<u32, Pending>,
    search_buckets: &mut [Vec<u32>],
    pv_name: Option<&str>,
) {
    pending.retain(|sid, p| {
        let keep = pv_name.is_some_and(|n| n != p.pv_name) || !p.responder.is_closed();
        if !keep && let Some(b) = p.bucket {
            search_buckets[b].retain(|x| x != sid);
        }
        keep
    });
}

struct Pending {
    pv_name: String,
    responder: Responder,
    /// pvxs `Channel::nSearch`: bumped only by an unpoked bucket tick, so
    /// each retry pushes the search `min(n_search, nBuckets)` buckets on,
    /// giving the 1 s, 2 s, 3 s, ..., 30 s pattern.
    n_search: u32,
    /// The ring bucket this search waits in; `None` while it waits in the
    /// initial-search window (pvxs `initialSearchBucket`).
    bucket: Option<usize>,
}

/// pvxs `client.cpp::nBuckets`. 30 buckets at 1 s normal interval gives
/// each pending search a 30-second slot rotation — cooperative tick
/// caps UDP search traffic at roughly `pending.len() / 30` packets per
/// second instead of letting every channel fire on its own backoff.
const N_SEARCH_BUCKETS: usize = 30;

/// pvxs `bucketInterval` and `bucketIntervalFast` (src/client.cpp:40-41):
/// the search tick period, and the period during a poke revolution.
const BUCKET_INTERVAL: Duration = Duration::from_secs(1);
const BUCKET_INTERVAL_FAST: Duration = Duration::from_millis(200);

/// pvxs `pokeHoldoff` (src/client.cpp:60): global minimum interval between two
/// fast-search pokes. A beacon-driven poke is ignored unless at least this
/// long has elapsed since the last granted poke, so a site-wide IOC reboot
/// (many fresh `(server, guid)` beacons at once) cannot drive a sustained
/// amplified UDP search-broadcast storm.
const POKE_HOLDOFF: Duration = Duration::from_secs(30);

/// pvxs fixed SEARCH sequence id `search_seq` (src/client.cpp:71-73): the
/// ASCII bytes `"find"` (0x66 0x69 0x6e 0x64). pvxs stamps this single
/// value into EVERY outgoing SEARCH — regular and discovery alike — via
/// the shared `tickSearch` emit loop (src/client.cpp:1072), with the comment
/// "searchSequenceID in CMD_SEARCH is redundant. So we use a static
/// value". It also only treats a `found=false`, zero-channel UDP
/// SEARCH_RESPONSE as a discovery pong when its decoded sequence equals
/// `search_seq` (src/client.cpp:889). Using a fixed, recognizable value lets
/// the pong path reject stray/unrelated `found=false` replies instead of
/// promoting any of them to a fake beacon.
const SEARCH_SEQ: u32 = 0x6669_6e64;

/// Decide which bucket to drop a fresh search into based on the
/// caller's intent. Pure function so the production handlers and
/// the unit tests share the formula and can't drift apart.
///
/// - `Reconnect`: `current_bucket`. Mirrors pvxs `Channel::disconnect`
///   (src/client.cpp:213) which pushes the channel into
///   `searchBuckets[currentBucket + holdoff]` with `holdoff = 0` for
///   the typical Active→disconnect case. The next 1 Hz tick takes
///   the current bucket and broadcasts; latency ≤ 1 s.
///
/// Cascade-spread (5000 channels disconnecting simultaneously) is
/// handled by the natural O(N / nBuckets) per-tick rate-limit and
/// the runtime-side smoothing in `cascade_smoothed_next` — no
/// per-channel sid hashing needed.
fn placement_bucket(current_bucket: usize, reason: SearchReason) -> usize {
    match reason {
        SearchReason::Initial | SearchReason::Reconnect => current_bucket,
        // pvxs 084336bb: `laterBucket = currentBucket ? currentBucket - 1
        // : nBuckets - 1` — the furthest future bucket, so a refusal that
        // will recur is retried once per ring revolution (~30 s), not
        // once per tick.
        SearchReason::CreateRefused => (current_bucket + N_SEARCH_BUCKETS - 1) % N_SEARCH_BUCKETS,
    }
}

/// Compute the next-retry bucket for a search that just transmitted.
/// Mirrors pvxs `tickSearch` (src/client.cpp:1147-1154):
///
///   `next = (idx + nSearch) % nBuckets`, where `nSearch` is the
///   per-channel attempt counter, capped at `nBuckets`. Each retry
///   pushes the search forward by one more bucket, which gives a
///   gradually-escalating backoff: 1 s, 2 s, 3 s, ..., capping at
///   the 30 s ring period.
///
/// Cascade smoothing (pvxs `src/client.cpp:1147-1154`): when the chosen
/// `next` bucket is overloaded relative to the bucket immediately
/// after it (>100 entries more), defer to that one. Distributes a
/// mass-disconnect across two ticks instead of one. The asymmetry
/// matters only at runtime when the bucket sizes are observable;
/// the placement formula stays a pure function of bucket counts.
///
/// `ninc` is pvxs's: 0 for a search that keeps its bucket, else the
/// search's `nSearch` after the bump.
fn cascade_smoothed_next(
    current_bucket: usize,
    ninc: u32,
    bucket_sizes: impl Fn(usize) -> usize,
) -> usize {
    let ninc = (ninc as usize).min(N_SEARCH_BUCKETS);
    let next = (current_bucket + ninc) % N_SEARCH_BUCKETS;
    let nextnext = (next + 1) % N_SEARCH_BUCKETS;
    let next_n = bucket_sizes(next);
    let nextnext_n = bucket_sizes(nextnext);
    // pvxs only smooths when `nextN > nextnextN AND difference > 100`
    // — i.e. the imbalance is large enough that one tick of deferral
    // visibly evens things out. With the difference < 100 it's fine
    // to leave the work in `next`.
    if next_n > nextnext_n && next_n - nextnext_n > 100 {
        nextnext
    } else {
        next
    }
}

/// Single owner of where every sent search waits for its next send, the
/// initial burst's included: returns the `(next_bucket, next_n_search)` to
/// requeue it with.
///
/// pvxs `tickSearch` (src/client.cpp:1141-1160): an unpoked bucket tick
/// (`backoff`) bumps `nSearch` and pushes the search that many buckets on;
/// the initial burst and a poked tick keep `nSearch` and requeue it in the
/// bucket it was sent from (`ninc = 0`) — after a poked tick that bucket
/// comes round again only when the fast revolution wraps. Every requeue is
/// cascade-smoothed, so one name sent alone past 100 spills into the bucket
/// after; [`requeue_sent`] decides for a run.
fn rearm_after_send(
    backoff: bool,
    current_bucket: usize,
    n_search: u32,
    bucket_sizes: impl Fn(usize) -> usize,
) -> (usize, u32) {
    let next_n_search = if backoff {
        n_search.saturating_add(1)
    } else {
        n_search
    };
    let ninc = if backoff { next_n_search } else { 0 };
    (
        cascade_smoothed_next(current_bucket, ninc, bucket_sizes),
        next_n_search,
    )
}

/// The searches one tick may hold before a requeued run is cut: 64 datagrams
/// of 40-character names, the most libca sends in one pass (`framesPerTry`).
const WHOLE_RUN_MAX: usize = 2000;

/// Requeues the searches just `sent`, in that order. A run of one `nSearch`
/// stays in one bucket up to [`WHOLE_RUN_MAX`]: of names lost together, one
/// found a tick late misses what a link found before it makes its record
/// write. Above that each bucket gets as many as [`rearm_after_send`] puts
/// there one by one, but the run is cut once instead of dealt out in turns.
fn requeue_sent(
    sent: &[u32],
    backoff: bool,
    current_bucket: usize,
    pending: &mut HashMap<u32, Pending>,
    search_buckets: &mut [Vec<u32>],
) {
    let live: Vec<(u32, u32)> = sent
        .iter()
        .filter_map(|sid| Some((*sid, pending.get(sid)?.n_search)))
        .collect();
    for run in live.chunk_by(|a, b| a.1 == b.1) {
        let sent_with = run[0].1;
        let (next, n_search) = rearm_after_send(backoff, current_bucket, sent_with, |_| 0);
        let after = (next + 1) % N_SEARCH_BUCKETS;
        // A found search leaves its id behind until its bucket is drained.
        let waiting = |b: usize| {
            let held = |sid: &&u32| pending.get(*sid).is_some_and(|p| p.bucket == Some(b));
            search_buckets[b].iter().filter(held).count()
        };
        let already = waiting(next);
        let kept = if already + run.len() <= WHOLE_RUN_MAX {
            run.len()
        } else {
            let (mut at_next, mut at_after) = (already, waiting(after));
            for _ in run {
                let sizes = |i| if i == next { at_next } else { at_after };
                if rearm_after_send(backoff, current_bucket, sent_with, sizes).0 == next {
                    at_next += 1;
                } else {
                    at_after += 1;
                }
            }
            at_next - already
        };
        for (i, (sid, _)) in run.iter().enumerate() {
            let bucket = if i < kept { next } else { after };
            search_buckets[bucket].push(*sid);
            if let Some(p) = pending.get_mut(sid) {
                p.n_search = n_search;
                p.bucket = Some(bucket);
            }
        }
    }
}

/// Deduplicate name-server targets, preserving first-seen order.
///
/// pvxs parses `EPICS_PVA_NAME_SERVERS` through `split_addr_into`
/// (config.cpp:151-183), which resolves hostnames, re-prints each as a
/// canonical address, then `std::sort`s and `std::unique`s the list — so a
/// duplicate token (`"host:5075 host:5075"`) collapses to ONE entry and
/// `startNS` (src/client.cpp:651-667) opens exactly one persistent TCP
/// connection per unique target. The parsed env list keeps a duplicate,
/// which would spawn two `ns_task`s and forward every SEARCH twice;
/// deduplicating at the spawn gate, the single owner of the
/// list→connections transition, keeps one connection per unique target for
/// both env-derived and programmatic `PvaClientBuilder::name_servers()`
/// lists. Order is preserved rather than
/// sorted: name servers are queried in parallel, so pvxs's canonical sort is
/// not observable, and first-seen order keeps the config's intent.
fn dedup_name_servers(name_servers: Vec<SocketAddr>) -> Vec<SocketAddr> {
    let mut seen = std::collections::HashSet::with_capacity(name_servers.len());
    name_servers
        .into_iter()
        .filter(|a| seen.insert(*a))
        .collect()
}

/// The TCP name servers, and the login and timeout of their circuits.
pub(super) struct NameServerConfig {
    pub(super) addrs: Vec<SocketAddr>,
    pub(super) login: Arc<Login>,
    pub(super) tcp_timeout: Duration,
}

async fn run_engine(
    reactor: epics_base_rs::runtime::task::Reactor,
    mut cmd_rx: our_mpsc::Receiver<SearchCommand>,
    mut watch_rx: our_mpsc::UnboundedReceiver<Watch>,
    // Either a bound UDP socket plus its destination policy, or
    // `NameServersOnly` — in which case every UDP arm below parks forever
    // and SEARCH leaves only over the TCP name-server connections.
    mut transport: SearchTransport,
    name_servers: NameServerConfig,
    tls: ClientTls,
    shared: Shared,
) {
    let Shared {
        beacons,
        ignore_guids,
        closed,
    } = shared;
    let offers = offered(&tls);
    let taken = TakenReplies {
        protocols: accepted(&tls),
        ignore_guids,
    };
    // pvxs has no separate search counter: it reuses each channel's CID as
    // its searchID (`clientimpl.h:184`). The port keeps searchInstanceID a
    // distinct namespace, so — in the spirit of pvxs 3b641bed — seed it from
    // its own distinct non-zero base (port-specific, not a pvxs constant) so
    // a searchID can never silently alias a CID/SID/IOID.
    let mut next_search_id: u32 = 0x5EA5_0000;

    let codec = PvaCodec { big_endian: false };
    // The SEARCH response ports live on the transport: they are read back
    // from the sockets at bind time, so they exist only where the sockets
    // do (`UdpTransport::response_port`, `::response_port_v6`).

    let mut pending: HashMap<u32, Pending> = HashMap::new(); // by search_id
    let mut reply_windows = ReplyWindows::default();
    let mut subscribers: Vec<mpsc::UnboundedSender<Discovered>> = Vec::new();
    // Each ends as a subscriber's reader goes.
    let mut readers: Vec<Pin<Box<dyn Future<Output = ()> + Send>>> = Vec::new();
    // Search bucket ring (pvxs client.cpp searchBuckets[30]). Each
    // bucket holds the search_ids whose retry slot is "this bucket"
    // on the rotating cursor. Tick advances the cursor and processes
    // exactly one bucket — so steady-state UDP search load = O(1) per
    // tick regardless of how many channels are pending.
    let mut search_buckets: Vec<Vec<u32>> = vec![Vec::new(); N_SEARCH_BUCKETS];
    let mut current_bucket: usize = 0;
    // Initial-search coalescing window (pvxs `initialSearchBucket` +
    // `scheduleInitialSearch`, src/client.cpp:761-771). Freshly created
    // channels accrue here for INITIAL_SEARCH_DELAY, then their first
    // SEARCH goes out as one batched datagram instead of one per PV.
    // `initial_deadline` is the instant the window flushes; `None` means
    // no window is armed. A sid here is in no ring bucket until the flush
    // places it.
    let mut initial_pending: Vec<u32> = Vec::new();
    let mut initial_deadline: Option<Instant> = None;
    // After a `poke()` (fresh server identity discovered) we run one
    // 30-bucket revolution at fast 200 ms cadence so all pending
    // searches retry within 6 s instead of up to 30 s. Counter
    // decrements per fast tick; reaches 0 → revert to 1 s cadence.
    let mut fast_ticks_remaining: u32 = 0;
    // Wall-clock of the last GRANTED poke (pvxs `lastPoke`, src/client.cpp:750).
    // `None` = never poked, so the first poke is always allowed. Gates the
    // `POKE_HOLDOFF` rate limit inside `maybe_poke`.
    let mut last_poke: Option<Instant> = None;
    // Beacon-identity de-duplication is owned by `beacons` (BeaconTracker):
    // `observe()` returns New/Changed/Update so there is no separate
    // "already announced" set to keep in sync (pvxs drives discover()
    // emission off the same beaconTrack New/Change/Update classification,
    // src/client.cpp:784-847).

    // pvxs src/client.cpp:651-667 startNS(): one persistent TCP connection per
    // EPICS_PVA_NAME_SERVERS entry. Each ns_task handles connect/reconnect;
    // ns_senders receives SEARCH frame bytes to forward over the connection.
    // Collapse duplicate name-server targets to one TCP connection each, matching
    // pvxs `split_addr_into` sort+unique (config.cpp:180-182). See
    // `dedup_name_servers`.
    let ns_addrs = dedup_name_servers(name_servers.addrs);
    let (ns_response_tx, mut ns_response_rx) = our_mpsc::channel::<NsReply>(64);
    let (ns_login_tx, mut ns_login_rx) = our_mpsc::channel::<NsLogin>(1);
    let mut ns_senders: Vec<NsHandle> = Vec::with_capacity(ns_addrs.len());
    for ns_addr in ns_addrs {
        let (search_tx, search_rx) = our_mpsc::channel::<Vec<u8>>(64);
        // Per-NS readiness gate. pvxs (src/client.cpp:1221-1225) skips a name
        // server during a search tick unless `serv->ready && serv->connection()`
        // are both true, and keeps no disconnected-side queue (src/client.cpp:1227-1235).
        // The flag is owned by `ns_task`: false until CONNECTION_VALIDATED, false
        // again the instant the connection drops. Without it, the bounded channel
        // would buffer up to 64 stale SEARCH frames while the NS is offline or
        // handshaking and replay them as a burst on reconnect.
        let ready = Arc::new(AtomicBool::new(false));
        let queued_bytes = Arc::new(AtomicUsize::new(0));
        ns_senders.push(NsHandle {
            tx: search_tx,
            ready: Arc::clone(&ready),
            queued_bytes: Arc::clone(&queued_bytes),
        });
        let resp_tx = ns_response_tx.clone();
        reactor.spawn(ns_task(
            ns_addr,
            search_rx,
            resp_tx,
            ns_login_tx.clone(),
            ready,
            queued_bytes,
            NsConnParams {
                login: name_servers.login.clone(),
                tcp_timeout: name_servers.tcp_timeout,
                tls: dial_with(&tls, false),
                taken: taken.clone(),
            },
        ));
    }

    // One-shot search timer, re-armed by each tick and pulled in by a poke.
    // Its first tick is one period after start, as pvxs arms `searchTimer`
    // (src/client.cpp:658).
    let mut next_tick = deadline_from_now(BUCKET_INTERVAL);
    // The loop's sleeps, held across passes so one that moves no deadline
    // arms no timer. `hold_until` brings each to its deadline before the
    // `select!`; with no deadline none is held and its arm parks.
    let mut tick_sleep: Option<Sleep> = None;
    let mut initial_sleep: Option<Sleep> = None;
    let mut multi_sleep: Option<Sleep> = None;
    // Periodic beacon-tracker cleanup: every BEACON_CLEAN_INTERVAL we
    // walk the map and forget servers whose beacons have been silent
    // longer than BEACON_TIMEOUT. Each pruned entry fires a
    // `Discovered::Timeout`. Mirrors pvxs tickBeaconClean.
    let mut beacon_clean_tick = interval(BEACON_CLEAN_INTERVAL);
    beacon_clean_tick.tick().await; // skip immediate fire
    // 64 KB UDP receive buffers — IPv4 maximum. Search responses
    // can be chained (multiple SEARCH replies per datagram) and
    // beacons can include large server-hello payloads on TLS-aware
    // servers; the previous 4 KB cap silently truncated either case.
    // Matches the new server-side recv buffer (server_native/udp.rs).
    let mut search_buf = vec![0u8; 64 * 1024];
    let mut search_buf_v6 = vec![0u8; 64 * 1024];
    let mut beacon_buf = vec![0u8; 64 * 1024];
    let mut search_frame = SearchFrame::new(&codec);

    loop {
        // Earliest unfired `Multi` (FindAll) deadline. Without this,
        // the only place deadlines get flushed is the 1 Hz `tick`
        // arm, so a SEARCH_RESPONSE that arrives at e.g. 5 ms still
        // makes the caller wait the rest of the second for the next
        // tick before `find_all` returns. Sleep precisely until the
        // earliest deadline so the common single-server case
        // resolves in `MULTI_SERVER_WINDOW` (200 ms) — not in
        // whatever fraction of the 1 s tick remains.
        hold_until(&mut multi_sleep, reply_windows.next_end(&pending));
        // Fire when the coalescing window for buffered initial searches
        // elapses (pvxs `initialSearcher` timer). `None` ⟹ no window
        // armed, so this arm parks forever.
        hold_until(&mut initial_sleep, initial_deadline);
        hold_until(&mut tick_sleep, Some(next_tick));

        tokio::select! {
            () = closed.cancelled() => break,
            cmd = cmd_rx.recv() => match cmd {
                Some(SearchCommand::Find { pv_name, responder, reason }) => {
                    // A search of its own per request, even for a name
                    // already pending: a request must not cancel another
                    // caller's, which may be another client's on the shared
                    // engine. A dropped request is reaped on the next tick.
                    let (sid, p) = claim_search(
                        &mut next_search_id,
                        &mut pending,
                        pv_name,
                        Responder::Single(responder.into()),
                    );
                    p.bucket = enter_ring(
                        sid,
                        Entry::Reason(reason),
                        current_bucket,
                        &mut search_buckets,
                        &mut initial_pending,
                        &mut initial_deadline,
                    );
                }
                Some(SearchCommand::FindAll { pv_name, responder, reason }) => {
                    // A search of its own, as for Find.
                    let (sid, p) = claim_search(
                        &mut next_search_id,
                        &mut pending,
                        pv_name,
                        Responder::Multi {
                            responder,
                            accumulated: Vec::new(),
                            deadline: None,
                        },
                    );
                    p.bucket = enter_ring(
                        sid,
                        Entry::Reason(reason),
                        current_bucket,
                        &mut search_buckets,
                        &mut initial_pending,
                        &mut initial_deadline,
                    );
                }
                Some(SearchCommand::Cancel { pv_name }) => {
                    drop_abandoned(&mut pending, &mut search_buckets, Some(&pv_name));
                }
                Some(SearchCommand::BeaconObserved { server, guid }) => {
                    // pvxs `ignoreServerGUIDs` is a SEARCH_RESPONSE-only
                    // filter (src/client.cpp:880, in procSearchReply): a beacon
                    // from an ignored GUID still runs through `onBeacon()`,
                    // enters the tracker, fires `Discovered::Online`, and
                    // pokes pending searches (src/client.cpp:773-847 has no
                    // ignore check). So this in-process beacon injection
                    // does NOT consult the blocklist.
                    // BeaconObserved is the in-process injection path (e.g.
                    // a co-located server) — there's no UDP datagram, so
                    // peer == server, proto defaults to "tcp", and the peer
                    // version is our own protocol version. The tracker
                    // classifies New/Changed/Update and `emit_beacon_action`
                    // turns that into the right Discovered events.
                    // No datagram, hence no change counter: 0, the same value
                    // pvxs's synthesised beacons carry.
                    let action = beacons.observe(server, "tcp", guid, PVA_VERSION, 0);
                    let should_poke = emit_beacon_action(
                        action,
                        server,
                        guid,
                        server,
                        "tcp".into(),
                        &mut subscribers,
                    );
                    if should_poke {
                        // pvxs `poke()` (src/client.cpp:736-759): a fresh/changed
                        // server identity starts the 200 ms fast search
                        // revolution and records the poke time — it does NOT
                        // touch per-channel `nSearch`. The fast cadence sweeps
                        // the ring so every parked search retransmits within
                        // one revolution while keeping its accumulated backoff.
                        // `maybe_poke` enforces the 30 s holdoff + one-active
                        // -revolution guard.
                        maybe_poke(&mut next_tick, &mut fast_ticks_remaining, &mut last_poke);
                    }
                }
                Some(SearchCommand::Subscribe { responder }) => {
                    let (tx, rx) = mpsc::unbounded_channel::<Discovered>();
                    let reader = tx.clone();
                    readers.push(Box::pin(async move { reader.closed().await }));
                    subscribers.push(tx);
                    let _ = responder.send(rx);
                }
                Some(SearchCommand::HurryUp) => {
                    // pvxs `hurryUp()` routes through the same rate-limited
                    // `poke()` (src/client.cpp:736-759): it is equally subject to the
                    // 30 s holdoff and the skip-while-active guard. Start the fast
                    // revolution WITHOUT resetting per-PV backoff: the fast cadence
                    // retransmits every pending search within ~6 s while preserving
                    // its `nSearch` state (the tick handler's poked branch skips
                    // the increment and requeues into the same bucket). The prior
                    // `attempt = 0` reset was more aggressive than pvxs's poked
                    // semantic.
                    maybe_poke(&mut next_tick, &mut fast_ticks_remaining, &mut last_poke);
                }
                Some(SearchCommand::CacheClear { pv_name }) => {
                    // An empty name is a wildcard, pvxs cacheClean's
                    // `name.empty()` rule (src/client.cpp:1341-1348).
                    let name = (!pv_name.is_empty()).then_some(pv_name.as_str());
                    drop_abandoned(&mut pending, &mut search_buckets, name);
                }
                Some(SearchCommand::DiscoverPing) => {
                    // Every reachable PVA server replies regardless of
                    // whether it claims any specific PV name. The earlier
                    // `build_search("")` call produced a single-channel
                    // SEARCH with empty name, which most servers correctly
                    // ignored as malformed — `ping_all()` was effectively a
                    // silent op. Wire format and the fixed `search_seq` are
                    // in `SearchTransport::broadcast_discover`; a
                    // name-servers-only engine emits nothing, discovery
                    // being UDP-only.
                    transport.broadcast_discover(&mut search_frame).await;
                }
                None => break,
            },

            () = one_gone(&mut readers) => subscribers.retain(|tx| !tx.is_closed()),

            Some(Watch { pv_name, waiter, entry }) = watch_rx.recv() => {
                // A search of its own, as for Find.
                let (sid, p) = claim_search(
                    &mut next_search_id,
                    &mut pending,
                    pv_name,
                    Responder::Single(Once::Waiter(waiter)),
                );
                p.bucket = enter_ring(
                    sid,
                    entry,
                    current_bucket,
                    &mut search_buckets,
                    &mut initial_pending,
                    &mut initial_deadline,
                );
            }

            res = transport.recv_search(&mut search_buf) => {
                if let Ok((n, peer)) = res {
                    let mut replies = Replies {
                        buf: &mut search_buf,
                        pending: &mut pending,
                        beacons: &beacons,
                        taken: &taken,
                        subscribers: &mut subscribers,
                        poke: false,
                    };
                    transport.read_batch_v4(&mut replies, n, peer);
                    if replies.poke {
                        // pvxs `poke()` (src/client.cpp:736-759): rate-limited.
                        // Never extends a revolution already in flight.
                        maybe_poke(&mut next_tick, &mut fast_ticks_remaining, &mut last_poke);
                    }
                }
            }

            res = transport.recv_search_v6(&mut search_buf_v6) => {
                // A v6 SEARCH_RESPONSE arrives
                // unicast back to this v6 socket. Decode reuses the
                // same family-agnostic handler.
                if let Ok((n, peer)) = res {
                    let mut replies = Replies {
                        buf: &mut search_buf_v6,
                        pending: &mut pending,
                        beacons: &beacons,
                        taken: &taken,
                        subscribers: &mut subscribers,
                        poke: false,
                    };
                    transport.read_batch_v6(&mut replies, n, peer);
                    if replies.poke {
                        // pvxs `poke()` (src/client.cpp:736-759): rate-limited.
                        // Never extends a revolution already in flight.
                        maybe_poke(&mut next_tick, &mut fast_ticks_remaining, &mut last_poke);
                    }
                }
            }

            (n, from) = transport.recv_beacon(&mut beacon_buf) => {
                {
                    let mut poke = false;
                    // Multi-message drain: same rationale as
                    // search responses — beacons can be chained.
                    let mut pos = 0usize;
                    while pos < n {
                        let consumed = handle_beacon(
                            &beacon_buf[pos..n], &beacons,
                            &mut subscribers, &mut poke,
                            from,
                        );
                        if consumed == 0 {
                            break;
                        }
                        pos = pos.saturating_add(consumed);
                    }
                    if poke {
                        // pvxs `poke()` (src/client.cpp:736-759): rate-limited.
                        // Never extends a revolution already in flight.
                        maybe_poke(&mut next_tick, &mut fast_ticks_remaining, &mut last_poke);
                    }
                }
            }

            _ = beacon_clean_tick.tick() => {
                for (server, proto, guid, peer_version) in beacons.prune_stale(BEACON_TIMEOUT) {
                    let evt = Discovered::Timeout { server, guid, proto, peer_version };
                    publish_discovery(&mut subscribers, evt);
                }
            }

            Some(NsLogin { ready, owed }) = ns_login_rx.recv() => {
                // From here on [`ns_forward`] sends to it, so each search
                // reaches it by one of the two ways, never by both.
                ready.store(true, Ordering::SeqCst);
                let _ = owed.send(pack_waiting(&pending, &mut search_frame, offers));
                maybe_poke(&mut next_tick, &mut fast_ticks_remaining, &mut last_poke);
            }

            ns_rsp = ns_response_rx.recv() => {
                // pvxs `Connection::handle_SEARCH_RESPONSE` (src/client.cpp:1007-1018):
                // procSearchReply with istcp=true, so no discovery pong fires here.
                if let Some(NsReply { resp, version, from }) = ns_rsp {
                    let mut poke = false;
                    apply_search_response(
                        resp, version, &mut pending, &beacons,
                        &mut subscribers, &mut poke, ReplyVia::NameServer(from),
                    );
                }
            }

            _ = held(&mut multi_sleep) => {
                // The earliest unfired `Multi` deadline elapsed —
                // flush it (and any others now past).
                flush_expired_pending(&mut pending, &mut search_buckets);
            }

            _ = held(&mut initial_sleep) => {
                // The initial-search coalescing window elapsed: send the
                // burst as one batched SEARCH (broadcast + name-server
                // forward), then disarm until the next initial Find.
                let entries = flush_initial_searches(
                    &mut initial_pending,
                    &mut pending,
                    &mut search_buckets,
                    &mut reply_windows,
                    current_bucket,
                );
                if !entries.is_empty() {
                    // UDP broadcast and TCP name-server forward are
                    // independent: a name-servers-only engine packs no UDP
                    // frame at all but still forwards the burst to every
                    // name server.
                    let mut replies = Replies {
                        buf: &mut search_buf,
                        pending: &mut pending,
                        beacons: &beacons,
                        taken: &taken,
                        subscribers: &mut subscribers,
                        poke: false,
                    };
                    send_searches(
                        &mut transport,
                        &mut search_frame,
                        offers,
                        &entries,
                        &ns_senders,
                        &mut replies,
                    )
                    .await;
                    if replies.poke {
                        maybe_poke(&mut next_tick, &mut fast_ticks_remaining, &mut last_poke);
                    }
                }
                initial_deadline = None;
            }

            _ = held(&mut tick_sleep) => {
                let now = Instant::now();

                // 1. Flush expired FindAll multi-window responders.
                //    Same logic the deadline arm runs — covers the
                //    case where the multi-deadline arm was racing against a
                //    just-armed entry and missed it on this iteration.
                //
                //    Closed Single responders (caller dropped the
                //    find() future via outer timeout / abort) are
                //    cleaned up in the same pass to keep pending
                //    bounded.
                flush_expired_pending(&mut pending, &mut search_buckets);

                // 2. Process exactly one search bucket per tick. Each
                //    pending in this bucket gets one UDP retransmit
                //    and is then re-armed into a future bucket using
                //    pvxs's `nSearch+1` escalation (`tickSearch`,
                //    src/client.cpp:1141-1143):
                //
                //      next = (idx + min(nSearch, nBuckets)) % nBuckets
                //
                //    `n_search` is bumped immediately after the send
                //    so the first retry lands at idx+1 (1 s later),
                //    the second at idx+2 (2 s after that), the
                //    third at idx+3 (4 s total), …, capping at
                //    idx+30 (one full ring = 30 s steady-state). The
                //    earlier `holdoff_cycles=10` design conflated
                //    pvxs's pre-CREATE_CHANNEL holdoff with the
                //    Active-disconnect retry path; pvxs only uses
                //    the 10-bucket holdoff for `Channel::Connecting`
                //    drops, never for the steady reconnect cadence.
                //
                //    Cascade smoothing: when the chosen `next` bucket
                //    is overloaded vs `next+1` by 100+ entries, defer
                //    to `next+1` (mirrors pvxs `src/client.cpp:1147-1154`).
                //    Lets a mass-disconnect spread across two ticks
                //    instead of one.
                // pvxs `tickSearch(..., poked)` (src/client.cpp:1141-1160): a tick
                // during the fast poke revolution skips the `nSearch++` backoff
                // increment and requeues each channel into the SAME bucket. Since
                // `current_bucket` has already advanced, the channel waits for the
                // fast revolution to wrap rather than becoming a fresh 1-bucket
                // retry. Preserving `n_search` keeps each search's accumulated
                // backoff across the poke.
                let poked = fast_ticks_remaining > 0;
                let bucket_ids = std::mem::take(&mut search_buckets[current_bucket]);
                // Phase 1: prune dead responders, open the FindAll reply
                // window on a first broadcast, and collect the live (sid, name)
                // entries so the whole bucket goes out as ONE batched
                // SEARCH rather than one datagram per channel per
                // destination.
                let mut to_send: Vec<(u32, String)> = Vec::with_capacity(bucket_ids.len());
                let mut rearm_ids: Vec<u32> = Vec::with_capacity(bucket_ids.len());
                for sid in bucket_ids {
                    let responder_dead = match pending.get(&sid) {
                        // drop searches whose oneshot responder
                        // was already closed (caller cancelled their
                        // find() future via outer timeout / abort).
                        // Without this the bucket loop keeps
                        // re-broadcasting dead searches forever.
                        Some(p) => match &p.responder {
                            Responder::Single(tx) => tx.is_closed(),
                            Responder::Multi { responder, .. } => responder.is_closed(),
                        },
                        // Search was deduped or cancelled out from
                        // under us before we got here — nothing to
                        // do.
                        None => true,
                    };
                    if responder_dead {
                        pending.remove(&sid);
                        continue;
                    }

                    if let Some(p) = pending.get_mut(&sid) {
                        reply_windows.open(sid, &mut p.responder, now);
                        to_send.push((sid, p.pv_name.clone()));
                        rearm_ids.push(sid);
                    }
                }

                // Phase 2: pack the bucket into ≤MAX_SEARCH_PAYLOAD
                // datagrams (channel count once per datagram) and
                // broadcast each; reuse the packed names for name-server
                // forwarding with the response port zeroed.
                // A poke a reply read meanwhile asks for is made once this
                // tick has set the timer, as pvxs reads it after `tickSearch`.
                let mut poked_by_replies = false;
                if !to_send.is_empty() {
                    // UDP broadcast (nothing at all without a UDP
                    // transport) and TCP name-server forward are
                    // independent: an engine with no UDP still retries
                    // every bucket over its name servers.
                    let mut replies = Replies {
                        buf: &mut search_buf,
                        pending: &mut pending,
                        beacons: &beacons,
                        taken: &taken,
                        subscribers: &mut subscribers,
                        poke: false,
                    };
                    send_searches(
                        &mut transport,
                        &mut search_frame,
                        offers,
                        &to_send,
                        &ns_senders,
                        &mut replies,
                    )
                    .await;
                    poked_by_replies = replies.poke;
                }

                // Phase 3: every tick counts, sent or not, as in pvxs.
                requeue_sent(
                    &rearm_ids,
                    !poked,
                    current_bucket,
                    &mut pending,
                    &mut search_buckets,
                );
                current_bucket = (current_bucket + 1) % N_SEARCH_BUCKETS;

                // 3. pvxs `tickSearchS` (src/client.cpp:1248-1268): re-arm
                //    from the end of this tick, at the fast period if it was
                //    poked, the revolution's last poked tick included.
                if poked {
                    fast_ticks_remaining -= 1;
                }
                next_tick =
                    deadline_from_now(if poked { BUCKET_INTERVAL_FAST } else { BUCKET_INTERVAL });
                if poked_by_replies {
                    maybe_poke(&mut next_tick, &mut fast_ticks_remaining, &mut last_poke);
                }
            }
        }
    }
}

/// Bring a held loop sleep to `deadline`. Only a moved deadline touches the
/// timer; `None` drops the sleep, cancelling its entry.
fn hold_until(held: &mut Option<Sleep>, deadline: Option<Instant>) {
    match (held.as_mut(), deadline) {
        (Some(s), Some(d)) if s.deadline() == d => {}
        (Some(s), Some(d)) => s.reset(d),
        (None, Some(d)) => *held = Some(Sleep::until(d)),
        (_, None) => *held = None,
    }
}

/// `select!` arm over a held sleep: its deadline, or never with none held.
async fn held(sleep: &mut Option<Sleep>) {
    match sleep {
        Some(s) => s.await,
        None => std::future::pending().await,
    }
}

/// pvxs `ContextImpl::poke()` (src/client.cpp:736-759): the single, rate-limited
/// gate for the fast search revolution. Every poke trigger (fresh-server
/// beacon, `HurryUp`, or a `poke`-flagged SEARCH_RESPONSE / beacon datagram)
/// routes through here, so the two pvxs guards hold by construction:
///
/// - **skip-while-active** (`if(nPoked) return`): if a fast revolution is
///   still running (`*fast_ticks_remaining > 0`) the poke is declined — the
///   current revolution is never re-armed or extended mid-flight.
/// - **30 s holdoff** (`age < pokeHoldoff`): the poke is declined unless at
///   least [`POKE_HOLDOFF`] has elapsed since the last GRANTED poke.
///
/// Returns `true` iff the poke was granted, in which case it has already
/// recorded the poke time, pulled `next_tick` in to now, and
/// armed one full revolution; the caller may then bring pending searches
/// forward. Returns `false` (no side effects) when either guard declines —
/// this is what stops a site-wide IOC reboot from amplifying into a sustained
/// UDP search-broadcast storm.
fn maybe_poke(
    next_tick: &mut Instant,
    fast_ticks_remaining: &mut u32,
    last_poke: &mut Option<Instant>,
) -> bool {
    if *fast_ticks_remaining != 0 {
        // A revolution is in flight — let it finish (pvxs `if(nPoked) return`).
        return false;
    }
    let now = Instant::now();
    if let Some(prev) = *last_poke {
        if now.duration_since(prev) < POKE_HOLDOFF {
            // Inside the global holdoff window — ignore (pvxs `age < pokeHoldoff`).
            return false;
        }
    }
    *last_poke = Some(now);
    // pvxs schedules the poked search timer with `immediate{0,0}`
    // (src/client.cpp:757-758).
    *next_tick = now;
    *fast_ticks_remaining = N_SEARCH_BUCKETS as u32;
    true
}

/// A resolved SEARCH destination tagged with pvxs's per-destination Unicast
/// classification (`src/client.cpp:608-616`: `isucast = !isMCast()`, cleared for a
/// known interface broadcast address). `unicast == true` means the SEARCH
/// flags octet's Unicast bit (`0x80`) is set for this destination (a genuine
/// unicast target); `false` for broadcast / multicast.
/// [`UdpBurst::send`] sets the frame's Unicast bit from it per destination.
#[derive(Clone, Debug)]
struct SearchTarget {
    ep: Endpoint,
    unicast: bool,
    /// Whether its last SEARCH failed: one group on two interfaces is two
    /// destinations, each with its own outage.
    failing: bool,
}

impl SearchTarget {
    /// Record a send; a failure warns once per outage.
    fn sent(&mut self, result: std::io::Result<()>) {
        let Err(e) = result else {
            self.failing = false;
            return;
        };
        let to = match &self.ep.iface {
            Some(iface) => format!("{}@{iface}", self.ep.addr),
            None => self.ep.addr.to_string(),
        };
        if std::mem::replace(&mut self.failing, true) {
            debug!("search broadcast to {to} failed: {e}");
        } else {
            warn!("search broadcast to {to} failed: {e}");
        }
    }
}

/// [`IfaceMap::read_for`] the entries `eps`, `None` when the interfaces could
/// not be read.
///
/// [`IfaceMap::read_for`]: crate::config::IfaceMap::read_for
pub(super) fn read_ifaces(eps: &[Endpoint]) -> Option<crate::config::IfaceMap> {
    let read = crate::config::IfaceMap::read_for(eps.iter());
    read.inspect_err(|e| debug!("interface enumeration failed: {e}"))
        .ok()
}

/// Where a SEARCH goes, a group with the interface it leaves by.
#[derive(Debug, PartialEq)]
pub(super) enum Egress {
    /// The interface holds the address; `0.0.0.0` leaves it to the routing
    /// table.
    GroupV4(SocketAddrV4, Ipv4Addr),
    /// The interface has the index; 0 leaves it to the routing table.
    GroupV6(SocketAddrV6, u32),
    Routed(SocketAddr),
}

/// Where the SEARCH to `ep` goes: a group leaves by the endpoint's interface,
/// as pvxs `evsocket::mcast_prep_sendto` has it (`evhelper.cpp:573-609`), and
/// a link-local address takes that interface as its scope.
///
/// An interface that is not up, or not known because none could be read, is
/// an error. pvxs asks for none then, and the SEARCH leaves by whichever one
/// the routing table has first.
pub(super) fn egress(
    ep: &Endpoint,
    read: Option<&crate::config::IfaceMap>,
) -> std::io::Result<Egress> {
    let unread = crate::config::IfaceMap::default();
    let ifmap = read.unwrap_or(&unread);
    let to = match ep.addr {
        SocketAddr::V4(v4) if v4.ip().is_multicast() => ep
            .mcast_iface_v4(ifmap)
            .map(|iface| Egress::GroupV4(v4, iface)),
        SocketAddr::V6(v6) if v6.ip().is_multicast() => ep
            .mcast_iface_v6(ifmap)
            .map(|index| Egress::GroupV6(v6, index)),
        _ => ep.scoped_addr(ifmap).map(Egress::Routed),
    };
    to.map_err(|e| match (&ep.iface, read) {
        (Some(iface), None) => std::io::Error::new(
            e.kind(),
            format!("{iface} is not known: the interfaces could not be read"),
        ),
        _ => e,
    })
}

/// Build the deduplicated UDP SEARCH destination list over `host`'s
/// interfaces.
///
/// pvxs sends SEARCH only to the effective address list: the configured
/// `addressList` (here `extra_targets`, parsed and DNS-resolved once at
/// `SearchEngine::spawn`) plus auto-added broadcast destinations ONLY when
/// `EPICS_PVA_AUTO_ADDR_LIST` is enabled. pvxs skips `expandAddrList()`
/// entirely when `autoAddrList` is false (config.cpp:640-644) and sends
/// only to `effective.addressList` (src/client.cpp:601-619) — there is NO
/// unconditional `255.255.255.255` fallback. So with `AUTO_ADDR_LIST=NO`
/// and an empty address list this returns an EMPTY list and no SEARCH is
/// emitted, instead of leaking limited-broadcast traffic onto a LAN the
/// operator intentionally restricted.
fn search_targets(
    list: &SearchAddrList,
    host: &[epics_base_rs::net::iface_v4::IfaceV4],
) -> Vec<SearchTarget> {
    let wildcard = [Ipv4Addr::UNSPECIFIED];
    let mut eps: Vec<Endpoint> = list.extra_targets.to_vec();
    // pvxs `expandAddrList` over the client's interfaces, the wildcard when
    // none are listed, appended after the configured list
    // (`config.cpp:637-643`): each NIC's directed broadcast, `127.0.0.1`
    // itself for a listed loopback, and no limited broadcast.
    if list.auto_addr_list {
        let ifaces = if list.client_interfaces.is_empty() {
            &wildcard[..]
        } else {
            &list.client_interfaces[..]
        };
        eps.extend(
            crate::config::env::expand_addr_list_over(host, ifaces, list.broadcast_port)
                .into_iter()
                .map(Endpoint::from),
        );
    }

    // An entry is unicast unless it is multicast or a NIC's broadcast
    // (`client.cpp:612-615`) — a loopback or `255.255.255.255` entry included.
    let bcasts = nic_broadcasts(host);

    // First sighting of an `(address, interface)` wins, as `removeDups`.
    let mut seen = std::collections::HashSet::new();
    eps.into_iter()
        .filter(|ep| seen.insert((ep.addr, ep.iface.clone())))
        .map(|ep| {
            let ip = ep.addr.ip();
            let unicast = !ip.is_multicast() && !bcasts.contains(&ip);
            SearchTarget {
                ep,
                unicast,
                failing: false,
            }
        })
        .collect()
}

/// pvxs's `bcasts`: every NIC's broadcast, whatever the interface list
/// (`client.cpp:570-574`).
pub(super) fn nic_broadcasts(
    host: &[epics_base_rs::net::iface_v4::IfaceV4],
) -> std::collections::HashSet<IpAddr> {
    crate::config::env::expand_addr_list_over(host, &[Ipv4Addr::UNSPECIFIED], 0)
        .into_iter()
        .map(|sa| sa.ip())
        .collect()
}

/// What one burst sends from: its destinations, the sockets, and the
/// response ports they advertise.
struct UdpBurst<'a> {
    destinations: &'a mut SearchDestinations,
    /// `None` while they are stopped: nothing is sent until they are bound
    /// again.
    sockets: Option<Arc<SearchSockets>>,
    port_v4: u16,
    port_v6: u16,
}

impl UdpBurst<'_> {
    /// Sends `frame` to every destination. pvxs sends the one SEARCH to each
    /// with the Unicast flag set or clear for it (`src/client.cpp:1180-1187`);
    /// the response port is written per family too.
    async fn send(&mut self, frame: &mut SearchFrame) {
        let Some(sockets) = &self.sockets else {
            return;
        };
        let SearchDestinations { host, targets, .. } = &mut *self.destinations;
        for st in targets {
            let is_v4 = st.ep.addr.is_ipv4();
            let port = if is_v4 { self.port_v4 } else { self.port_v6 };
            let pkt = frame.addressed(st.unicast, port);
            let ttl = st.ep.mcast_ttl();
            let result = match (egress(&st.ep, host.names.as_ref()), sockets.v6.get()) {
                (Err(e), _) => Err(e),
                (Ok(Egress::GroupV4(to, iface)), _) => {
                    sockets.v4.send_multicast_v4(pkt, to, ttl, iface).await
                }
                (Ok(Egress::GroupV6(to, index)), Some(s6)) => {
                    s6.send_multicast_v6(pkt, to, ttl, index).await
                }
                (Ok(Egress::Routed(to)), _) if is_v4 => sockets.v4.send_to(pkt, to).await,
                (Ok(Egress::Routed(to)), Some(s6)) => s6.send_to(pkt, to).await,
                // A programmatic list may hold a v6 destination without there
                // being a v6 socket.
                (Ok(_), ..) => Err(std::io::Error::new(
                    std::io::ErrorKind::AddrNotAvailable,
                    "no IPv6 search socket",
                )),
            };
            st.sent(result.map(|_| ()));
        }
    }
}

impl UdpBurst<'_> {
    /// The replies already queued on either socket, as many from each as
    /// pvxs reads per wakeup.
    fn drain(&self, replies: &mut Replies<'_>) {
        let Some(sockets) = &self.sockets else {
            return;
        };
        replies.drain(SEARCH_RX_BATCH, |buf| sockets.v4.try_recv(buf));
        if let Some(v6) = sockets.v6.get() {
            replies.drain(SEARCH_RX_BATCH, |buf| v6.try_recv(buf));
        }
    }
}

/// What a SEARCH_RESPONSE datagram updates, and the buffer it is read into.
struct Replies<'a> {
    buf: &'a mut [u8],
    pending: &'a mut HashMap<u32, Pending>,
    beacons: &'a Arc<BeaconTracker>,
    taken: &'a TakenReplies,
    subscribers: &'a mut Vec<mpsc::UnboundedSender<Discovered>>,
    /// A reply asked for a poke, which the owner of the search timer makes.
    poke: bool,
}

impl Replies<'_> {
    /// Every message in the first `n` bytes of `buf`: pvxs packs many
    /// SEARCH_RESPONSE messages into one datagram.
    fn apply(&mut self, n: usize, peer: SocketAddr) {
        let mut pos = 0usize;
        while pos < n {
            let consumed = handle_search_response(
                &self.buf[pos..n],
                self.pending,
                self.beacons,
                self.taken,
                self.subscribers,
                &mut self.poke,
                peer,
            );
            if consumed == 0 {
                break;
            }
            pos = pos.saturating_add(consumed);
        }
    }

    /// Reads by `try_recv`, `limit` times at most, until `WouldBlock`, and
    /// applies every datagram read. Any other error was the read's to report
    /// and went with it, as an ICMP error does, so the datagrams queued
    /// behind it are read too. Returns how many it applied.
    fn drain(
        &mut self,
        limit: usize,
        try_recv: impl Fn(&mut [u8]) -> std::io::Result<SearchDatagram>,
    ) -> usize {
        let mut applied = 0;
        for _ in 0..limit {
            match try_recv(&mut *self.buf) {
                Ok(d) => {
                    self.apply(d.n, d.src);
                    applied += 1;
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(_) => {}
            }
        }
        applied
    }
}

/// pvxs `tickSearch`'s send loop (`src/client.cpp:1063-1240`): `entries` go
/// out in as few datagrams as fit [`MAX_SEARCH_PAYLOAD`], each packed once
/// into `frame` and sent to every UDP destination, then to every name
/// server. The replies already queued are read after each datagram, so a
/// long burst does not leave them to overflow the socket.
async fn send_searches(
    transport: &mut SearchTransport,
    frame: &mut SearchFrame,
    offers: &[&str],
    entries: &[(u32, String)],
    name_servers: &[NsHandle],
    replies: &mut Replies<'_>,
) {
    let mut udp = transport.udp_burst().await;
    let mut rest = entries;
    while !rest.is_empty() {
        rest = pack_search(frame, offers, rest);
        if let Some(udp) = &mut udp {
            udp.send(frame).await;
        }
        ns_forward(name_servers, frame);
        if let Some(udp) = &udp {
            udp.drain(replies);
        }
    }
}

/// Packs the next SEARCH of `entries` into `frame`; returns those left.
fn pack_search<'e, S: AsRef<str>>(
    frame: &mut SearchFrame,
    offers: &[&str],
    entries: &'e [(u32, S)],
) -> &'e [(u32, S)] {
    // pvxs stamps the fixed `search_seq` ("find") into every SEARCH
    // (src/client.cpp:1072); the searchSequenceID is redundant but must
    // match the contract.
    frame.begin(SEARCH_SEQ, offers);
    let packed = entries
        .iter()
        .take_while(|(cid, name)| frame.push(*cid, name.as_ref(), MAX_SEARCH_PAYLOAD))
        .count();
    frame.finish();
    &entries[packed..]
}

/// Every search in the ring, packed for a name server that has just logged
/// in. One still in the [`INITIAL_SEARCH_DELAY`] window has its burst ahead.
fn pack_waiting(
    pending: &HashMap<u32, Pending>,
    frame: &mut SearchFrame,
    offers: &[&str],
) -> Vec<Vec<u8>> {
    let waiting: Vec<(u32, &str)> = pending
        .iter()
        .filter(|(_, p)| p.bucket.is_some() && !p.responder.is_closed())
        .map(|(sid, p)| (*sid, p.pv_name.as_str()))
        .collect();
    let mut rest = &waiting[..];
    let mut packed = Vec::new();
    while !rest.is_empty() {
        rest = pack_search(frame, offers, rest);
        packed.push(frame.addressed(true, 0).to_vec());
    }
    packed
}

/// Move the coalesced initial-search burst into the ring and return the
/// `(sid, name)` entries to send as its one batched SEARCH.
///
/// pvxs `tickSearch(SearchKind::initial)` (`src/client.cpp:1053-1170`): the
/// channels that accrued during the [`INITIAL_SEARCH_DELAY`] window are
/// broadcast once and requeued through [`requeue_sent`] with `nSearch`
/// still 0, so the next tick or the one after retransmits them. A sid that was
/// deduped/cancelled, or whose caller dropped the responder during the
/// window, is neither returned nor placed (its `pending` entry is gone, or
/// its closed responder is left for `flush_expired_pending`), so no SEARCH
/// leaks for a channel that no longer exists.
fn flush_initial_searches(
    initial_pending: &mut Vec<u32>,
    pending: &mut HashMap<u32, Pending>,
    search_buckets: &mut [Vec<u32>],
    reply_windows: &mut ReplyWindows,
    current_bucket: usize,
) -> Vec<(u32, String)> {
    let now = Instant::now();
    let mut entries: Vec<(u32, String)> = Vec::with_capacity(initial_pending.len());
    for sid in initial_pending.drain(..) {
        let Some(p) = pending.get_mut(&sid) else {
            continue;
        };
        if p.responder.is_closed() {
            continue;
        }
        reply_windows.open(sid, &mut p.responder, now);
        entries.push((sid, p.pv_name.clone()));
    }
    let sent: Vec<u32> = entries.iter().map(|(sid, _)| *sid).collect();
    requeue_sent(&sent, false, current_bucket, pending, search_buckets);
    entries
}

/// Flush any pending entries whose Multi deadline has elapsed (deliver
/// the accumulated server list to the caller's oneshot) AND drop any
/// Single entries whose responder has been closed by the caller.
/// Idempotent — safe to call from both the precise deadline-arm path
/// and the fallback 1 Hz tick.
fn flush_expired_pending(pending: &mut HashMap<u32, Pending>, search_buckets: &mut [Vec<u32>]) {
    let now = Instant::now();
    let mut to_flush_multi = Vec::new();
    let mut to_drop_single = Vec::new();
    for (sid, p) in pending.iter() {
        match &p.responder {
            Responder::Multi {
                deadline,
                responder,
                ..
            } => {
                if responder.is_closed() {
                    to_drop_single.push(*sid);
                } else if deadline.is_some_and(|d| now >= d) {
                    // No deadline until the first broadcast went out — a
                    // search still waiting for it would otherwise flush
                    // prematurely with empty results.
                    to_flush_multi.push(*sid);
                }
            }
            Responder::Single(tx) => {
                if tx.is_closed() {
                    to_drop_single.push(*sid);
                }
            }
        }
    }
    for sid in to_flush_multi {
        if let Some(p) = pending.remove(&sid) {
            if let Some(b) = p.bucket {
                search_buckets[b].retain(|x| *x != sid);
            }
            if let Responder::Multi {
                responder,
                accumulated,
                ..
            } = p.responder
            {
                let _ = responder.send(accumulated);
            }
        }
    }
    for sid in to_drop_single {
        if let Some(p) = pending.remove(&sid) {
            if let Some(b) = p.bucket {
                search_buckets[b].retain(|x| *x != sid);
            }
            // Sender drops at end of scope; that's the signal to the
            // caller (already-cancelled).
        }
    }
}

/// Waits until one of `readers` ended, and takes out those that did.
async fn one_gone(readers: &mut Vec<Pin<Box<dyn Future<Output = ()> + Send>>>) {
    std::future::poll_fn(|cx| {
        let before = readers.len();
        readers.retain_mut(|reader| reader.as_mut().poll(cx).is_pending());
        if readers.len() < before {
            Poll::Ready(())
        } else {
            Poll::Pending
        }
    })
    .await
}

/// Deliver a discovery event to every live subscriber.
///
/// pvxs runs each discovery callback inline on the client loop and never
/// drops an event: `ContextImpl::serverEvent` (client.cpp) calls every live
/// discoverer's callback synchronously, and a discovery operation is removed
/// only when the caller cancels it (clientdiscover.cpp:83-112) — a slow
/// consumer is never reinterpreted as cancellation or as a reason to skip an
/// event.
///
/// Each subscriber owns an unbounded queue, so this delivery is lossless
/// by construction: there is no "queue full" state to drop on, a slow
/// consumer's backlog grows rather than losing Online/Timeout transitions,
/// and `send` fails only once the receiver has been dropped — which is
/// exactly the caller cancelling, so that subscriber is removed; between
/// events [`run_engine`] removes it. This is the structural analog of the
/// inline pvxs callback: no bounded queue, no overflow branch, removal only
/// on cancellation.
fn publish_discovery(subscribers: &mut Vec<mpsc::UnboundedSender<Discovered>>, evt: Discovered) {
    // `send` on an unbounded channel never blocks and never drops; it errors
    // only when the receiver is gone (the discovery operation was cancelled).
    subscribers.retain(|tx| tx.send(evt.clone()).is_ok());
}

/// Emit the `Discovered` events implied by a beacon classification and
/// report whether pending searches should be poked. Mirrors pvxs
/// `onBeacon` (src/client.cpp:807-847): a `Change` emits `Timeout` for the old
/// GUID then `Online` for the new identity; a `New` emits `Online`; both
/// poke. `Update`/`CapDropped` emit nothing and do not poke. This is the
/// single place beacon identity transitions turn into discovery events.
fn emit_beacon_action(
    action: BeaconAction,
    server: SocketAddr,
    guid: [u8; 12],
    peer: SocketAddr,
    proto: String,
    subscribers: &mut Vec<mpsc::UnboundedSender<Discovered>>,
) -> bool {
    match action {
        BeaconAction::New => {
            publish_discovery(
                subscribers,
                Discovered::Online {
                    server,
                    guid,
                    peer,
                    proto,
                },
            );
            true
        }
        BeaconAction::Changed {
            old_guid,
            old_peer_version,
        } => {
            // pvxs emits a Timeout for the prior incarnation before the
            // Online for the new one (src/client.cpp:814-844). The Timeout
            // carries the SAME proto as the new beacon (this is one
            // `(server, proto)` identity changing GUID/version) and the
            // *old* peerVersion (pvxs `cur.peerVersion`); `proto` is cloned
            // because the Online below takes ownership of it.
            publish_discovery(
                subscribers,
                Discovered::Timeout {
                    server,
                    guid: old_guid,
                    proto: proto.clone(),
                    peer_version: old_peer_version,
                },
            );
            publish_discovery(
                subscribers,
                Discovered::Online {
                    server,
                    guid,
                    peer,
                    proto,
                },
            );
            true
        }
        BeaconAction::Update | BeaconAction::CapDropped => false,
    }
}

/// Returns bytes consumed from `bytes` so the caller can advance to
/// the next chained message in the same datagram.
fn handle_search_response(
    bytes: &[u8],
    pending: &mut HashMap<u32, Pending>,
    beacons: &Arc<BeaconTracker>,
    taken: &TakenReplies,
    subscribers: &mut Vec<mpsc::UnboundedSender<Discovered>>,
    poke_request: &mut bool,
    peer: SocketAddr,
) -> usize {
    // Server-originated UDP — enforce direction bit (pvxs `conn.cpp:160`).
    let Ok(Some((frame, consumed))) = try_parse_frame_role(bytes, PeerRole::Client) else {
        return 0;
    };
    // A UDP SEARCH_RESPONSE must not be segmented — segment bits are a TCP
    // reassembly feature only, so pvxs drops a segmented UDP datagram
    // before processing (src/client.cpp:973-982).
    if !frame.header.flags.unsegmented() {
        return consumed;
    }
    // An invalid datagram is dropped (src/client.cpp:998-1004), after the ids
    // read before a cut channel-id list are used; a name-server circuit
    // decodes its own and is reset instead (`ns_run_once`).
    if let Ok(resp) = decode_search_response(&frame)
        && taken.takes(&resp)
    {
        apply_search_response(
            resp,
            frame.header.version,
            pending,
            beacons,
            subscribers,
            poke_request,
            ReplyVia::Udp(peer),
        );
    }
    consumed
}

/// The path a SEARCH_RESPONSE came in on, and its sender.
#[derive(Clone, Copy)]
enum ReplyVia {
    Udp(SocketAddr),
    /// A name-server circuit, which takes the port-0 rule
    /// (src/client.cpp:868) and never a discovery pong (:889).
    NameServer(SocketAddr),
}

impl ReplyVia {
    fn peer(self) -> SocketAddr {
        match self {
            Self::Udp(peer) | Self::NameServer(peer) => peer,
        }
    }
}

/// pvxs `procSearchReply` (src/client.cpp:851-946) on a decoded reply that
/// [`TakenReplies::takes`].
fn apply_search_response(
    resp: SearchResponse,
    peer_version: u8,
    pending: &mut HashMap<u32, Pending>,
    beacons: &Arc<BeaconTracker>,
    subscribers: &mut Vec<mpsc::UnboundedSender<Discovered>>,
    poke_request: &mut bool,
    via: ReplyVia,
) {
    // pvxs src/client.cpp:889 — when a UDP SEARCH_RESPONSE arrives with
    // found=false and no channel IDs it is a discovery pong: the server
    // acknowledged a DiscoverPing (MustReply SEARCH with zero channels).
    // Treat it as a fake beacon so the server enters the tracker and
    // Discovered::Online fires for subscribers — mirrors pvxs's
    // `self.onBeacon(fakebeacon)` path.
    //
    // The discovery-pong branch MUST only fire when a discovery is actually
    // outstanding. pvxs gates it on `!self.discoverers.empty()` (src/client.cpp:889);
    // the analog here is `!subscribers.is_empty()` (subscribers are the active
    // `discover()` operations, populated by SearchCommand::Subscribe). Without
    // this guard an ordinary not-found reply (any server that simply doesn't
    // host the searched PV, or a stale/duplicate reply) would spuriously feed
    // the beacon tracker, announce the server, and poke every pending search's
    // backoff — fabricating discovery activity nobody requested.
    //
    // pvxs additionally gates on `seq==search_seq` (src/client.cpp:889): the
    // discovery pong must echo the fixed `SEARCH_SEQ` we stamped into the
    // outgoing discovery SEARCH. A `found=false`/zero-cid reply carrying any
    // other sequence is some other server's SEARCH_RESPONSE, not a reply to
    // our DiscoverPing, and must NOT be promoted to a fake beacon.
    if !resp.found {
        if let ReplyVia::Udp(peer) = via
            && !subscribers.is_empty()
            && resp.count == 0
            && resp.seq == SEARCH_SEQ
        {
            let server = advertised_server(resp.server_addr, peer);
            // pvxs converts the pong into a fake beacon and runs it through
            // onBeacon (src/client.cpp:889-899); the tracker classifies it and
            // emit_beacon_action produces Online (or Timeout+Online on a
            // changed identity). peerVersion is the reply frame's header
            // version, matching pvxs `peerVersion=head.version`.
            // pvxs's fake beacon leaves `beaconChange` at its default 0
            // (src/client.cpp:892-897 sets proto/server/guid/peerVersion and
            // nothing else), so a pong interleaved with real beacons carrying a
            // non-zero counter reads as a Change in both directions. Mirrored
            // rather than corrected: the `Discovered` event stream a discoverer
            // sees is observable behaviour, and this is what pvxs produces.
            let action = beacons.observe(server, &resp.protocol, resp.guid, peer_version, 0);
            let should_poke = emit_beacon_action(
                action,
                server,
                resp.guid,
                peer,
                resp.protocol.clone(),
                subscribers,
            );
            if should_poke {
                // pvxs `poke()` (src/client.cpp:736-759) only records `lastPoke`,
                // arms `nPoked`, and reschedules the search timer — it never
                // iterates channels or resets `nSearch`. The fast revolution's
                // poked ticks then keep each search's accumulated backoff
                // (`tickSearch(..., poked=true)` skips the `nSearch++`
                // increment, src/client.cpp:1141-1143, and requeues into the same
                // bucket). So this handler only signals the poke; the run
                // loop's single `maybe_poke()` + `rearm_after_send()` owner
                // decides cadence and retry. Resetting per-search backoff here
                // would turn every pending search into a fresh first retry,
                // amplifying UDP search load on a mass beacon/discovery event.
                *poke_request = true;
            }
        }
        return;
    }
    for cid in resp.cids {
        let mut server = advertised_server(resp.server_addr, via.peer());
        // pvxs src/client.cpp:828-846: TCP NS with port=0 → use the NS connection port.
        // Covers the gateway self-serve case where the NS IS the data server.
        if let ReplyVia::NameServer(ns) = via
            && server.port() == 0
        {
            server.set_port(ns.port());
        }
        // The full server identity decoded from this reply — pvxs stores
        // exactly this on the channel while Searching (src/client.cpp:925-927).
        let hit = SearchHit {
            server,
            guid: resp.guid,
            proto: resp.protocol.clone(),
            peer_version,
        };
        let Some(entry) = pending.get_mut(&cid) else {
            continue;
        };
        match &mut entry.responder {
            Responder::Single(_) => {
                // Single responder: deliver the resolving hit and remove.
                // pvxs likewise moves the channel to Connecting on the first
                // reply (src/client.cpp:921-933); subsequent same-round replies
                // are only diagnostic.
                let p = pending.remove(&cid).unwrap();
                if let Responder::Single(once) = p.responder {
                    once.send(hit);
                }
            }
            Responder::Multi { accumulated, .. } => {
                // pvxs logs `Duplicate PV name %s from %s and %s` when two
                // servers with *different* GUIDs both claim one PV
                // (src/client.cpp:934-940). The multi-collector is the only
                // place that holds more than one reply for a name, so the
                // diagnostic lives here.
                if let Some(other) = accumulated.iter().find(|h| h.guid != hit.guid) {
                    crate::pvxs_log::log(
                        crate::pvxs_log::CLIENT_DUP,
                        crate::pvxs_log::Level::Err,
                        format_args!(
                            "Duplicate PV name {} from {} and {}",
                            entry.pv_name, other.server, hit.server
                        ),
                    );
                }
                if !accumulated.iter().any(|h| h.server == hit.server) {
                    accumulated.push(hit);
                }
                // Don't deliver yet — wait for the deadline tick to flush.
            }
        }
    }
}

/// Returns bytes consumed from `bytes` so the caller can advance to
/// the next chained beacon in the same datagram.
fn handle_beacon(
    bytes: &[u8],
    beacons: &Arc<BeaconTracker>,
    subscribers: &mut Vec<mpsc::UnboundedSender<Discovered>>,
    poke_request: &mut bool,
    peer: SocketAddr,
) -> usize {
    // Beacons are server-originated — enforce direction bit
    // (pvxs `conn.cpp:160`).
    let Ok(Some((frame, consumed))) = try_parse_frame_role(bytes, PeerRole::Client) else {
        return 0;
    };
    // Beacons arrive only over UDP, which can carry neither control
    // messages nor segmentation; a segmented datagram is malformed and
    // dropped (pvxs udp_collector.cpp:329-340).
    if !frame.header.flags.unsegmented() {
        return consumed;
    }
    if frame.header.command != Command::Beacon.code() {
        return consumed;
    }
    let order = frame.header.flags.byte_order();
    let mut cur = Cursor::new(&frame.payload[..]);
    let Ok(guid) = cur.get_bytes(12) else {
        return consumed;
    };
    // pvxs udp_collector.cpp::CMD_BEACON reads flags(u8) + seq(u8) and then
    // the server's change counter (`from_wire(M, beaconMsg.beaconChange)`,
    // `b63700c`); it skipped all four bytes before that commit.
    // server.cpp::doBeacons emits exactly this layout.
    let Ok(_flags) = cur.get_u8() else {
        return consumed;
    };
    let Ok(_seq) = cur.get_u8() else {
        return consumed;
    };
    let Ok(beacon_change) = cur.get_u16(order) else {
        return consumed;
    };
    let Ok(addr_bytes) = cur.get_bytes(16) else {
        return consumed;
    };
    let Ok(port) = cur.get_u16(order) else {
        return consumed;
    };
    // pvxs decodes the BEACON protocol with `from_wire(M, beaconMsg.proto)`
    // and only invokes the beacon callbacks when the decode buffer is
    // still good afterward (udp_collector.cpp:478-488). pvxs's
    // `from_wire(Buffer&, std::string&)` faults the buffer ONLY when the
    // claimed length runs past the datagram (`!buf.ensure(len)`,
    // pvaproto.h:399-400); it copies the bytes verbatim with no UTF-8
    // validation otherwise (pvaproto.h:403). So a *truncated* protocol
    // string is the malformed case that must drop the beacon, whereas an
    // *invalid-UTF8 but length-complete* string is well-formed — pvxs
    // keeps M good and `onBeacon` announces it (the tracker keys on
    // (server, proto) with no `proto=="tcp"` filter, src/client.cpp:780).
    // `decode_string` mirrors this exactly: a short read is `Err` (drop);
    // a complete run decodes lossily (label path, PVA-89) and proceeds.
    // The empty/null-marker case stays good and decodes to "".
    let proto = match decode_string(&mut cur, order) {
        Ok(Some(p)) => p,
        Ok(None) => String::new(),
        Err(_) => return consumed,
    };
    let _status_size = decode_size(&mut cur, order).ok();

    let mut guid_arr = [0u8; 12];
    guid_arr.copy_from_slice(&guid);
    let mut addr_arr = [0u8; 16];
    addr_arr.copy_from_slice(&addr_bytes);
    // accept all-zero (IPv6 unspecified) too — pvxs
    // `udp_collector.cpp:471-476` substitutes the UDP source for any
    // wildcard BEACON, which an IPv6-capable server sends as raw zeros.
    let ip = ip_from_bytes_allow_unspec(&addr_arr);
    let server = advertised_server(SocketAddr::new(ip, port), peer);

    // NOTE: pvxs `ignoreServerGUIDs` does NOT filter beacons. `onBeacon()`
    // (src/client.cpp:773-847) keys the tracker by (server, proto), fires
    // Discovered events, and pokes regardless of the ignore list; the list
    // is only consulted in procSearchReply (src/client.cpp:880). So a beacon
    // from an ignored GUID still flows through here — it just won't resolve
    // a searched channel when its SEARCH_RESPONSE is later dropped.
    //
    // peerVersion is the beacon frame's header version, matching pvxs
    // `beaconMsg.peerVersion = head.version` (udp_collector.cpp:465). The
    // tracker classifies New/Changed/Update keyed by (server, proto), so a
    // tcp and a tls beacon for the same server/GUID are distinct identities
    // and a peerVersion bump on the same GUID is a Change (src/client.cpp:807).
    let action = beacons.observe(
        server,
        &proto,
        guid_arr,
        frame.header.version,
        beacon_change,
    );
    // pvxs poke()/event emission fires only on New or Change (not a steady
    // Update) — mirror of the SearchCommand::BeaconObserved path. Set the
    // poke_request flag so the main loop can flip the tick cadence to fast
    // (200 ms × 30) for one revolution.
    let should_poke = emit_beacon_action(action, server, guid_arr, peer, proto, subscribers);
    if should_poke {
        // pvxs `onBeacon()` routes a New/Changed identity through `poke()`
        // (src/client.cpp:773-847 → 736-759), which only records `lastPoke`,
        // arms `nPoked`, and reschedules the search timer. It does NOT
        // touch any channel's `nSearch`. The fast revolution then retransmits
        // every parked search while preserving its accumulated backoff: the
        // poked tick skips the `nSearch++` increment and requeues into the
        // same bucket (src/client.cpp:1141-1143). So this handler only signals
        // the poke; the run loop's single `maybe_poke()` + `rearm_after_send()`
        // owner decides cadence and retry. Resetting per-search backoff here
        // turned every pending search into a fresh first-retry, amplifying
        // UDP search broadcast on a mass beacon event.
        *poke_request = true;
    }
    consumed
}

/// The server a SEARCH_RESPONSE or BEACON names: `addr` as advertised, or
/// for the wildcard the whole `peer`, IPv6 scope included, at `addr`'s port.
/// pvxs `if(serv.isAny()) serv = src; serv.setPort(port)`
/// (`client.cpp:865-869`, `udp_collector.cpp:474-477`).
pub(crate) fn advertised_server(addr: SocketAddr, peer: SocketAddr) -> SocketAddr {
    if !addr.ip().is_unspecified() {
        return addr;
    }
    let mut server = peer;
    server.set_port(addr.port());
    server
}

// ── TCP name-server tasks ───────────────────────────────────────────────

/// Engine-side handle for one TCP name-server connection.
///
/// `ready` is the per-NS readiness gate owned by [`ns_task`]: it is `false`
/// until the connection reaches CONNECTION_VALIDATED and flips back to `false`
/// the instant the connection drops. The engine consults it before forwarding
/// a SEARCH so frames are never buffered across a disconnected/handshaking NS.
struct NsHandle {
    tx: our_mpsc::Sender<Vec<u8>>,
    ready: Arc<AtomicBool>,
    /// Bytes queued to this name server's writer but not yet written to the
    /// socket. [`ns_forward`] skips the NS for each datagram while this
    /// exceeds [`NS_TX_MAX_QUEUED_BYTES`], mirroring pvxs's
    /// `evbuffer_get_length(tx) > 64*1024` gate (src/client.cpp:1229-1232).
    /// [`ns_forward`] adds on a successful enqueue; [`ns_run_once`]
    /// subtracts once each frame is actually written, and zeroes it after
    /// draining the disconnected-side backlog.
    queued_bytes: Arc<AtomicUsize>,
}

/// A name server's login. The engine sets `ready` as it answers `owed` with
/// the searches that went out before the name server could be asked.
struct NsLogin {
    ready: Arc<AtomicBool>,
    owed: oneshot::Sender<Vec<Vec<u8>>>,
}

/// Forward the SEARCH datagram to every *ready* name-server connection.
/// pvxs reuses the same packed `searchMsg` for name-server forwarding with
/// the Unicast bit set and the UDP response port zeroed, so the name server
/// replies on the same TCP connection (`src/client.cpp:1213-1234`). A
/// not-ready NS is skipped (no replayed backlog).
///
/// Backpressure is byte-aware, mirroring pvxs's
/// `evbuffer_get_length(tx) > 64*1024` skip (src/client.cpp:1229-1232): an NS
/// whose queued-but-unwritten backlog already exceeds
/// [`NS_TX_MAX_QUEUED_BYTES`] is skipped for this datagram and retried later
/// by the bucket cadence. A frame-count gate would let 64
/// near-MTU frames (~89 KiB) queue past pvxs's 64 KiB threshold, or pass a
/// single oversized frame. The bounded channel remains a hard backstop:
/// `Full`/closed drops the frame (and does not bump the byte counter)
/// rather than growing an unbounded backlog.
fn ns_forward(handles: &[NsHandle], frame: &mut SearchFrame) {
    if handles.is_empty() {
        return;
    }
    let datagram = frame.addressed(true, 0);
    for ns in handles {
        // pvxs skips a name server when its output buffer already holds
        // > 64 KiB; the queued byte backlog (not a frame count) is the
        // signal. ns_run_once subtracts from this once each frame is
        // written, so it tracks the real socket-side backlog.
        if !ns.ready.load(Ordering::SeqCst)
            || ns.queued_bytes.load(Ordering::SeqCst) > NS_TX_MAX_QUEUED_BYTES
        {
            continue;
        }
        // Channel full or closed: dropped without counting it; the search
        // is retried on a later ready tick.
        if ns.tx.try_send(datagram.to_vec()).is_ok() {
            ns.queued_bytes.fetch_add(datagram.len(), Ordering::SeqCst);
        }
    }
}

/// pvxs `ignoreServerGUIDs`: the servers whose SEARCH_RESPONSEs (discovery
/// pongs included) are dropped, their BEACONs still tracked, as pvxs
/// `onBeacon` checks no list.
pub(crate) type IgnoreGuids = Arc<parking_lot::RwLock<HashSet<[u8; 12]>>>;

/// Which SEARCH_RESPONSEs count, as pvxs `procSearchReply` drops the rest
/// whole before it reads a channel id (src/client.cpp:879-904). A name-server
/// circuit judges a reply by it before the engine sees it.
#[derive(Clone)]
struct TakenReplies {
    /// The protocols the client has a use for.
    protocols: &'static [&'static str],
    ignore_guids: IgnoreGuids,
}

impl TakenReplies {
    /// A found reply must name one of `protocols`, to the letter: the client
    /// dials what the reply names, and an empty or unknown name is no
    /// transport it has. A discovery pong may name any.
    fn takes(&self, resp: &SearchResponse) -> bool {
        (!resp.found || self.protocols.contains(&resp.protocol.as_str()))
            && !self.ignore_guids.read().contains(&resp.guid)
    }
}

/// What a [`SearchEngine`] handle shares with its task.
struct Shared {
    beacons: Arc<BeaconTracker>,
    ignore_guids: IgnoreGuids,
    closed: tokio_util::sync::CancellationToken,
}

/// What one name-server connection is made with,
/// grouped so the long-lived connect/handshake task signatures stay readable.
struct NsConnParams {
    login: Arc<Login>,
    tcp_timeout: Duration,
    tls: Option<Arc<TlsClientConfig>>,
    taken: TakenReplies,
}

/// Long-running task for one EPICS_PVA_NAME_SERVERS entry.
/// Loops until the engine is gone: connect, handshake, forward SEARCHes /
/// receive responses, reconnect after 10 s on any failure.
/// pvxs src/client.cpp:651-667 + 1295-1305.
///
/// The engine dropping `search_tx` is the shutdown signal, and it must
/// *terminate* the task, not just the current connection: `Ok(())` from
/// [`ns_run_once`] means exactly that, and treating it like a disconnect sent
/// every `ns_task` of a dropped client into a reconnect loop for the life of
/// the process — one fresh dial (and, on the blocking transport, one dial
/// thread and two pump threads) per `RECONNECT_INTERVAL`, forever, per name
/// server, per dropped client. The `is_closed` check covers the paths that
/// never reach a `recv` on the channel — an unreachable NS whose dial or
/// handshake keeps failing — so a dead engine's task exits within one
/// reconnect cycle instead of never noticing.
async fn ns_task(
    ns_addr: SocketAddr,
    mut search_rx: our_mpsc::Receiver<Vec<u8>>,
    response_tx: our_mpsc::Sender<NsReply>,
    login_tx: our_mpsc::Sender<NsLogin>,
    ready: Arc<AtomicBool>,
    queued_bytes: Arc<AtomicUsize>,
    params: NsConnParams,
) {
    // pvxs src/client.cpp:68: tcpNSCheckInterval = 10s.
    const RECONNECT_INTERVAL: Duration = Duration::from_secs(10);
    loop {
        let res = ns_run_once(
            ns_addr,
            &mut search_rx,
            &response_tx,
            &login_tx,
            &ready,
            &queued_bytes,
            &params,
        )
        .await;
        // Connection is gone: clear readiness immediately so the engine skips
        // this NS for every tick until the next CONNECTION_VALIDATED, rather
        // than enqueuing frames into a channel nobody is draining.
        ready.store(false, Ordering::SeqCst);
        match res {
            // The engine dropped the sender — shut down for good.
            Ok(()) => return,
            Err(e) => {
                debug!(
                    target: "epics_pva_rs::client",
                    "NS {ns_addr} disconnected: {e}; reconnecting in {RECONNECT_INTERVAL:?}"
                );
            }
        }
        sleep(RECONNECT_INTERVAL).await;
        // The engine can also go away while this NS is unreachable: the
        // failing dial/handshake path above never touches the channel, so
        // closure is checked here rather than waited for on a `recv` that a
        // dead NS never lets us reach.
        if search_rx.is_closed() {
            return;
        }
    }
}

/// One whole frame onto an NS circuit, under that circuit's own write
/// bound: `tcp_timeout` without a byte leaving, as on every other circuit.
///
/// Every write in [`ns_run_once`] goes through here, and that is the point
/// rather than the brevity. This circuit is the one PVA connection that has
/// no writer task: it writes inline, from the arms of the same `select!`
/// that holds its read deadline. A `write_all` parked against a peer that
/// accepts the connection and then stops reading therefore stops the loop
/// being polled at all, which switches off the very check that exists to
/// catch a black-holed peer — the deadline disabled by exactly the
/// condition it is for.
///
/// The same defect on the server side is `tcp.rs`'s inactivity deadline,
/// which is answered the other way — there a writer task already existed,
/// so the deadline moved to it.
///
/// Flushed, as `ServerConn`'s writes are: TLS may keep ciphertext its write
/// took the plaintext for until a flush sends it.
async fn ns_write_all<W: AsyncWriteExt + Unpin>(
    writer: &mut W,
    written: &AtomicU64,
    bytes: &[u8],
    stall_after: Option<Duration>,
) -> std::io::Result<()> {
    let write = async {
        writer.write_all(bytes).await?;
        writer.flush().await
    };
    match within_progress(&LivenessClock::System, written, stall_after, write).await {
        Ok(res) => res,
        // A partial frame may be on the wire. That is survivable only
        // because this error ends the circuit: `ns_task` re-dials and the
        // engine re-sends from its bucket ring.
        Err(Stalled) => Err(std::io::Error::new(
            std::io::ErrorKind::TimedOut,
            "name-server write stalled",
        )),
    }
}

/// A SEARCH_RESPONSE a name-server circuit decoded, with the circuit's
/// protocol version and peer.
#[derive(Debug)]
struct NsReply {
    resp: SearchResponse,
    version: u8,
    from: SocketAddr,
}

/// One connection attempt to `ns_addr`: TCP connect → PVA handshake → forward
/// SEARCH frames and route decoded SEARCH_RESPONSEs back to the engine.
async fn ns_run_once(
    ns_addr: SocketAddr,
    search_rx: &mut our_mpsc::Receiver<Vec<u8>>,
    response_tx: &our_mpsc::Sender<NsReply>,
    login_tx: &our_mpsc::Sender<NsLogin>,
    ready: &Arc<AtomicBool>,
    queued_bytes: &AtomicUsize,
    params: &NsConnParams,
) -> std::io::Result<()> {
    let NsConnParams {
        login,
        tcp_timeout,
        tls,
        taken,
    } = params;
    let tcp_timeout = *tcp_timeout;
    // The same dial every `ServerConn` starts with. A name-server connection
    // is an ordinary PVA circuit (pvxs only flips `nameserver = true` after
    // `Connection::build()`), so it has no business choosing its own
    // transport: on RTEMS it must be the blocking pump, and a second
    // `TcpStream::connect` here would be a second place to remember that.
    //
    // `tcp_timeout` bounds the dial, the handshake and the idle circuit, as
    // pvxs's one `tcpTimeout` does for every connection.
    let clock = LivenessClock::System;
    let Dialed { read, write, .. } = dial_circuit(ns_addr, tls.as_deref(), tcp_timeout, &clock)
        .await
        .map_err(std::io::Error::other)?;
    let ReadSide {
        mut reader,
        last_rx: arrived,
        ..
    } = read;
    let WriteSide {
        mut writer,
        written,
        owns_stall,
    } = write;
    let stall_after = owns_stall.then_some(tcp_timeout);

    // `None` message cap = pvxs-parity unbounded; the handshake read is
    // deadlined by `tcp_timeout`.
    let mut rx = FrameRx::new(PeerRole::Client, None);

    // CONNECTION_VALIDATION handshake. pvxs builds name-server peers with the
    // same Connection::build()/auth negotiation as ordinary TCP servers and
    // only flips `nameserver = true` afterward (src/client.cpp:674-685); there is
    // no name-server auth exception (clientconn.cpp:215-263). Reuse the normal
    // client handshake helpers so the NS sees the same login a regular server
    // connection presents, instead of forced anonymous.
    let (mut byte_order, validation) =
        read_handshake_init(&mut reader, &mut rx, &clock, &arrived, tcp_timeout)
            .await
            .map_err(std::io::Error::other)?;
    let reply = answer_connection_validation(ns_addr, &validation, byte_order, login)
        .map_err(std::io::Error::other)?;
    ns_write_all(&mut writer, &written, &reply, stall_after).await?;
    wait_for_validated(ns_addr, &mut reader, &mut rx, &clock, &arrived, tcp_timeout)
        .await
        .map_err(std::io::Error::other)?;

    // Discard any SEARCH frames that the engine enqueued while this connection
    // was down or handshaking. pvxs keeps no disconnected-side queue to replay
    // (src/client.cpp:1227-1235); the engine answers the login with the
    // searches still pending, so replaying a stale backlog would only generate
    // load for CIDs whose callers may already be gone. Only after draining is
    // the engine told, so it never races a frame into the about-to-be-drained
    // window.
    while search_rx.try_recv().is_ok() {}
    // The drained frames were counted in `queued_bytes`; zero the accounting
    // so the new connection starts with an empty output backlog (the byte
    // gate must not stay tripped by frames that were discarded, not written).
    queued_bytes.store(0, Ordering::SeqCst);
    let (owed, answer) = oneshot::channel();
    let ready = Arc::clone(ready);
    if login_tx.send(NsLogin { ready, owed }).await.is_err() {
        return Ok(());
    }
    let Ok(owed) = answer.await else {
        return Ok(());
    };
    let mut owed = owed.into_iter();

    // A name-server circuit is an ORDINARY PVA connection and must keep the
    // same heartbeat as one. pvxs builds it through `Connection::build()` and
    // only flips `nameserver = true` afterwards (src/client.cpp:674-685), so it
    // gets `clientconn.cpp:160-165`'s echo timer — CMD_ECHO every
    // `max(1, min(15, tcpTimeout*3/8))` s — and `:71-72`'s `tcpTimeout`
    // socket inactivity bound, exactly like a data connection.
    //
    // Without the echo this circuit is SILENT whenever no search is pending,
    // and a pvxs server closes a silent client at its own `tcpTimeout`.
    // Measured on the RTEMS stage-5 target against `softIocPVX`: once both
    // links had resolved, the name-server connection died every ~40 s and was
    // re-dialled 10 s later
    // (`ss -tn` on the host, `127.0.0.1:15076` peer port walking
    // 38346 → 59766 → 37802 → 44726). Each cycle re-creates the two blocking
    // pump threads — on RTEMS every `std::thread` leaks 128 B of TLS-key
    // bookkeeping — and leaves a ≥10 s window in which no PV can be resolved
    // at all. The host never showed it: a tokio-side NS circuit is just as
    // silent, but the churn only costs a reconnect there.
    let mut echo_tick = interval(crate::config::env::echo_period(tcp_timeout));
    echo_tick.tick().await; // `interval` fires immediately; skip that one
    let mut reassembly = SegmentAssembler::default();
    // The read deadline, on the same rule the data connection uses: nothing
    // inbound for a whole `tcpTimeout` means the peer is gone, and `ns_task`
    // re-dials. Without it, the echo would trade a 40 s churn for a circuit
    // that can wedge forever against a black-holed peer. Any inbound byte (a
    // SEARCH_RESPONSE, the echo reply, a control frame) moves `arrived`, which
    // is read only when the deadline expires.
    let tcp_nanos = crate::liveness_clock::nanos(tcp_timeout);
    let due = || arrived.load(Ordering::SeqCst).saturating_add(tcp_nanos);
    let mut deadline = std::pin::pin!(clock.sleep_until(due()));

    // ── Main loop: forward SEARCH frames out; route SEARCH_RESPONSE back ────
    loop {
        tokio::select! {
            () = deadline.as_mut() => {
                let due = due();
                if clock.now_nanos() >= due {
                    return Err(std::io::Error::new(
                        std::io::ErrorKind::TimedOut,
                        "NS idle",
                    ));
                }
                deadline.set(clock.sleep_until(due));
            }
            _ = echo_tick.tick() => {
                // Application CMD_ECHO with an empty payload — pvxs
                // `Header{CMD_ECHO, 0u, 0u}` (clientconn.cpp:494). A *control*
                // EchoRequest would be drained and ignored by a pvxs peer
                // (conn.cpp:180-194), so it would not refresh `last_rx`.
                // `byte_order` is the order the last SetEndian latched, the
                // same one every other frame this circuit writes uses.
                let h = PvaHeader::application(false, byte_order, Command::Echo.code(), 0);
                let mut bytes = Vec::with_capacity(PvaHeader::SIZE);
                h.write_into(&mut bytes);
                ns_write_all(&mut writer, &written, &bytes, stall_after).await?;
            }
            // One at a time, so that its replies are read in between.
            Some(bytes) = async { owed.next() } => {
                ns_write_all(&mut writer, &written, &bytes, stall_after).await?;
            }
            pkt = search_rx.recv() => {
                match pkt {
                    Some(bytes) => {
                        let len = bytes.len();
                        ns_write_all(&mut writer, &written, &bytes, stall_after).await?;
                        // Frame is now on the socket: release its share of the
                        // queued-byte backlog so the engine's tick gate frees up.
                        queued_bytes.fetch_sub(len, Ordering::SeqCst);
                    }
                    // Engine dropped the sender — shut down cleanly.
                    None => return Ok(()),
                }
            }
            res = rx.read_from(&mut reader) => {
                if res.map_err(std::io::Error::other)?.is_none() {
                    return Err(std::io::Error::new(
                        std::io::ErrorKind::UnexpectedEof,
                        "NS closed",
                    ));
                }
                // The same frame rules as every other circuit (pvxs
                // `ConnBase::bevRead`): direction bit, 8-byte control frames,
                // a SetEndian re-latching the send order, segment reassembly.
                while let Some(frame) = rx.next_frame().map_err(std::io::Error::other)? {
                    if frame.header.flags.is_control() {
                        if frame.header.command == ControlCommand::SetByteOrder.code() {
                            byte_order = frame.order();
                        }
                        continue;
                    }
                    let Some(frame) =
                        reassembly.push(frame, None).map_err(std::io::Error::other)?
                    else {
                        continue;
                    };
                    if frame.header.command == Command::SearchResponse.code() {
                        // pvxs `Connection::handle_SEARCH_RESPONSE` (src/client.cpp:1007-1018):
                        // one that does not count is dropped whole (:879-904),
                        // and a cut channel-id list resets the circuit after the
                        // ids before the cut are used.
                        let fault = match decode_search_response(&frame) {
                            Ok(resp) if !taken.takes(&resp) => None,
                            Ok(resp) => {
                                let cut_short = resp.ids_cut_short();
                                // Waited for, not tried: a full queue would
                                // drop the reply and leave its channel to its
                                // next bucket. The engine never waits on this
                                // circuit, so the wait always ends.
                                let reply = NsReply {
                                    resp,
                                    version: frame.header.version,
                                    from: ns_addr,
                                };
                                if response_tx.send(reply).await.is_err() {
                                    // The engine is gone.
                                    return Ok(());
                                }
                                cut_short.then(|| {
                                    PvaError::Decode("channel id list cut short".into())
                                })
                            }
                            Err(e) => Some(e),
                        };
                        if let Some(e) = fault {
                            crate::pvxs_log::log(
                                crate::pvxs_log::CLIENT_IO,
                                crate::pvxs_log::Level::Crit,
                                format_args!(
                                    "Server {ns_addr} sends invalid SEARCH_RESPONSE.  Disconnecting..."
                                ),
                            );
                            return Err(std::io::Error::other(e));
                        }
                    } else if frame.header.command == Command::ConnectionValidation.code() {
                        // A name server is an ordinary circuit: pvxs answers
                        // a re-validation on it too (clientconn.cpp:215-288).
                        let reply =
                            answer_connection_validation(ns_addr, &frame, byte_order, login)
                                .map_err(std::io::Error::other)?;
                        ns_write_all(&mut writer, &written, &reply, stall_after).await?;
                    } else if frame.header.command == Command::ConnectionValidated.code() {
                        accept_connection_validated(ns_addr, &frame)
                            .map_err(std::io::Error::other)?;
                    }
                }
            }
        }
    }
}

/// The names searched for at `sink`, a client's only destination, each at its
/// first SEARCH, once there are `wanted`.
#[cfg(test)]
pub(crate) async fn searched_names(sink: &std::net::UdpSocket, wanted: usize) -> Vec<String> {
    use epics_base_rs::runtime::time::deadline_from_now;
    sink.set_nonblocking(true).unwrap();
    let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
    let mut names = Vec::new();
    let mut buf = [0u8; 2048];
    while names.len() < wanted {
        let Ok(n) = sink.recv(&mut buf) else {
            assert!(
                std::time::Instant::now() < deadline,
                "searched only {names:?}"
            );
            epics_base_rs::runtime::task::sleep(Duration::from_millis(10)).await;
            continue;
        };
        let request = crate::server_native::search::parse_search_request(&buf[..n]);
        for (_, name) in request.map(|r| r.queries).unwrap_or_default() {
            let name = name.to_string();
            if !names.contains(&name) {
                names.push(name);
            }
        }
    }
    names
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::decode::Frame;
    use crate::proto::HeaderFlags;
    use crate::proto::{ByteOrder, WriteExt, encode_string_into};
    use epics_base_rs::net::iface_v4::{IfaceV4, flags};
    use tokio::io::AsyncReadExt;

    /// A silence limit past every wait of a test here: a circuit that ends is
    /// then ended by what the test does, not by the time it takes.
    const PAST_THE_TEST: Duration = fact_budget::FACT_BUDGET.saturating_mul(2);

    /// Destinations of just `addr`, worked out over a host with no
    /// interfaces, so it is unicast.
    #[cfg(any(feature = "tls", all(exec_backend, unix)))]
    fn unicast_to(addr: SocketAddr) -> SearchDestinations {
        SearchDestinations::new(
            SearchAddrList {
                extra_targets: vec![Endpoint::from(addr)],
                client_interfaces: Vec::new(),
                broadcast_port: 0,
                auto_addr_list: false,
            },
            Ok(HostIfaces {
                v4: Vec::new(),
                names: Some(Default::default()),
            }),
        )
    }

    fn no_name_servers() -> NameServerConfig {
        NameServerConfig {
            addrs: Vec::new(),
            login: Arc::new(Login::own("", "")),
            tcp_timeout: heartbeat_timeout(),
        }
    }

    /// The replies a client without TLS takes from any server but `ignored`.
    fn over_tcp(ignored: &[[u8; 12]]) -> TakenReplies {
        TakenReplies {
            protocols: accepted(&ClientTls::Off),
            ignore_guids: Arc::new(parking_lot::RwLock::new(ignored.iter().copied().collect())),
        }
    }

    /// The engine state [`Replies`] updates, owned by a test.
    struct ReplyState {
        buf: Vec<u8>,
        pending: HashMap<u32, Pending>,
        beacons: Arc<BeaconTracker>,
        taken: TakenReplies,
        subscribers: Vec<mpsc::UnboundedSender<Discovered>>,
    }

    impl ReplyState {
        fn new() -> Self {
            Self {
                buf: vec![0u8; 64 * 1024],
                pending: HashMap::new(),
                beacons: BeaconTracker::new(),
                taken: over_tcp(&[]),
                subscribers: Vec::new(),
            }
        }

        fn replies(&mut self) -> Replies<'_> {
            Replies {
                buf: &mut self.buf,
                pending: &mut self.pending,
                beacons: &self.beacons,
                taken: &self.taken,
                subscribers: &mut self.subscribers,
                poke: false,
            }
        }
    }

    fn broadcast_nic(ip: Ipv4Addr, bcast: Ipv4Addr) -> IfaceV4 {
        IfaceV4 {
            name: format!("fake-{ip}"),
            ip,
            netmask: Some(Ipv4Addr::new(255, 255, 255, 0)),
            dest: Some(bcast),
            flags: flags::IFF_UP | flags::IFF_BROADCAST,
        }
    }

    /// A SEARCH offers `tcp` always, and `tls` first where the client has it. A
    /// reply for what the client does not dial finds nothing.
    #[cfg(feature = "tls")]
    #[epics_macros_rs::epics_test]
    async fn a_client_searches_and_takes_replies_as_its_tls_state_says() {
        use crate::server_native::search::{build_search_response_proto, parse_search_request};
        let config = Arc::new(crate::client_native::server_conn::tests::localhost_tls().1);
        let both = &["tls", "tcp"][..];
        for (tls, offers, takes) in [
            (ClientTls::Off, &["tcp"][..], &["tcp"][..]),
            (ClientTls::Offered(config.clone()), both, both),
            (ClientTls::Required(config), both, &["tls"]),
        ] {
            let server = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("server");
            server
                .set_read_timeout(Some(fact_budget::FACT_BUDGET))
                .expect("read timeout");
            let mut transport = SearchTransport::Udp(Box::new(UdpTransport {
                search_sockets: unreplaced_sockets().await,
                beacons: Beacons::none(),
                destinations: unicast_to(server.local_addr().expect("server addr")),
            }));
            let mut state = ReplyState::new();
            state.taken.protocols = accepted(&tls);
            send_searches(
                &mut transport,
                &mut SearchFrame::new(&PvaCodec::new()),
                offered(&tls),
                &[(1, "OFFERED:PV".into())],
                &[],
                &mut state.replies(),
            )
            .await;
            let mut buf = [0u8; 2048];
            let n = server.recv(&mut buf).expect("a SEARCH datagram");
            let request = parse_search_request(&buf[..n]).expect("a SEARCH");
            let named: Vec<&[u8]> = offers.iter().map(|p| p.as_bytes()).collect();
            assert_eq!(request.protocols, named);

            for protocol in ["tcp", "tls"] {
                let (tx, mut rx) = oneshot::channel::<SearchHit>();
                state.pending.insert(
                    1,
                    Pending {
                        pv_name: "OFFERED:PV".into(),
                        responder: Responder::Single(tx.into()),
                        n_search: 1,
                        bucket: None,
                    },
                );
                let reply = build_search_response_proto(
                    [0x42; 12],
                    SEARCH_SEQ,
                    5075,
                    &[1],
                    ByteOrder::Little,
                    protocol,
                );
                handle_search_response(
                    &reply,
                    &mut state.pending,
                    &state.beacons,
                    &state.taken,
                    &mut state.subscribers,
                    &mut false,
                    SocketAddr::from((Ipv4Addr::LOCALHOST, 5076)),
                );
                let found = rx.try_recv().ok().map(|hit| hit.proto);
                assert_eq!(
                    found.as_deref(),
                    takes.contains(&protocol).then_some(protocol)
                );
            }
        }
    }

    /// The SEARCH destinations follow the interfaces: a sample like the last
    /// leaves them as they are, one with another broadcast address replaces
    /// them.
    #[test]
    fn the_search_destinations_change_only_with_the_interfaces() {
        let host = |bcast| HostIfaces {
            v4: vec![broadcast_nic(Ipv4Addr::new(192, 0, 2, 1), bcast)],
            names: Some(Default::default()),
        };
        let mut dests = SearchDestinations::new(
            SearchAddrList {
                extra_targets: Vec::new(),
                client_interfaces: Vec::new(),
                broadcast_port: 5076,
                auto_addr_list: true,
            },
            Ok(host(Ipv4Addr::new(192, 0, 2, 255))),
        );
        let addrs =
            |d: &SearchDestinations| d.targets.iter().map(|t| t.ep.addr).collect::<Vec<_>>();
        assert_eq!(addrs(&dests), [SocketAddr::from(([192, 0, 2, 255], 5076))]);
        assert!(!dests.refresh_from(Ok(host(Ipv4Addr::new(192, 0, 2, 255)))));
        assert_eq!(addrs(&dests), [SocketAddr::from(([192, 0, 2, 255], 5076))]);
        assert!(dests.refresh_from(Ok(host(Ipv4Addr::new(198, 51, 100, 255)))));
        assert_eq!(
            addrs(&dests),
            [SocketAddr::from(([198, 51, 100, 255], 5076))]
        );
    }

    /// A failed read of the interfaces keeps the destinations of the last
    /// read, and the next burst reads them again; a bind that could not read
    /// them reads them at its first burst.
    #[test]
    fn a_failed_interface_read_keeps_the_last_destinations() {
        let list = || SearchAddrList {
            extra_targets: Vec::new(),
            client_interfaces: Vec::new(),
            broadcast_port: 5076,
            auto_addr_list: true,
        };
        let host = Ok(HostIfaces {
            v4: vec![broadcast_nic(
                Ipv4Addr::new(192, 0, 2, 1),
                Ipv4Addr::new(192, 0, 2, 255),
            )],
            names: Some(Default::default()),
        });
        let failed = || Err(std::io::Error::other("getifaddrs failed"));
        let mut dests = SearchDestinations::new(list(), host);
        dests.sampled = Instant::now().checked_sub(IFACE_RECHECK);
        assert!(dests.due());
        assert!(!dests.refresh_from(failed()));
        assert_eq!(
            dests.targets.iter().map(|t| t.ep.addr).collect::<Vec<_>>(),
            [SocketAddr::from(([192, 0, 2, 255], 5076))]
        );
        assert!(dests.due(), "the next burst reads the interfaces again");

        let unread = SearchDestinations::new(list(), failed());
        assert!(unread.due());
    }

    /// A burst goes to the destinations worked out before it, datagram after
    /// datagram: an address the sampled interfaces made a broadcast gets
    /// every datagram with the Unicast bit clear, where this host's own
    /// interfaces would make it unicast.
    #[epics_macros_rs::epics_test]
    async fn a_burst_sends_to_the_destinations_worked_out_before_it() {
        let target = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("target");
        target
            .set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("read timeout");
        let list = SearchAddrList {
            extra_targets: vec![Endpoint::from(target.local_addr().expect("target addr"))],
            client_interfaces: Vec::new(),
            broadcast_port: 0,
            auto_addr_list: false,
        };
        let host = HostIfaces {
            v4: vec![broadcast_nic(
                Ipv4Addr::new(192, 0, 2, 1),
                Ipv4Addr::LOCALHOST,
            )],
            names: Some(Default::default()),
        };
        let mut transport = SearchTransport::Udp(Box::new(UdpTransport {
            search_sockets: unreplaced_sockets().await,
            beacons: Beacons::none(),
            destinations: SearchDestinations::new(list, Ok(host)),
        }));
        let entries: Vec<(u32, String)> = (0..120)
            .map(|i| (i, format!("BURST:DESTINATIONS:{i:04}")))
            .collect();
        send_searches(
            &mut transport,
            &mut SearchFrame::new(&PvaCodec::new()),
            offered(&ClientTls::Off),
            &entries,
            &[],
            &mut ReplyState::new().replies(),
        )
        .await;
        let (mut datagrams, mut names) = (0usize, 0usize);
        let mut buf = [0u8; 2048];
        while names < entries.len() {
            target.recv(&mut buf).expect("a SEARCH datagram");
            assert_eq!(buf[12] & 0x80, 0, "datagram {datagrams} went out unicast");
            names += usize::from(u16::from_le_bytes([buf[39], buf[40]]));
            datagrams += 1;
        }
        assert!(datagrams > 1, "the burst fit one datagram");
    }

    /// Search sockets that are not bound again.
    async fn unreplaced_sockets() -> Rebinding<SearchSockets> {
        let sockets = SearchSockets::bind().await.expect("search sockets");
        Rebinding::new("test search socket pair", sockets, || async { None })
    }

    #[cfg(all(exec_backend, unix))]
    fn sockets_on(
        poller: &Arc<epics_base_rs::runtime::readiness::Poller>,
    ) -> std::io::Result<SearchSockets> {
        let v4 = SearchUdpSocket::bind_ephemeral_on(true, poller)?;
        let v6 = SearchUdpSocketV6::bind_search_on(&v4, poller).map(OnceLock::from);
        let v6 = v6.unwrap_or_default();
        Ok(SearchSockets { v4, v6 })
    }

    /// The numbers of the transport's IPv4 and IPv6 search sockets.
    fn search_ports(transport: &SearchTransport) -> [u16; 2] {
        let addrs = transport.bound_udp_addrs();
        let v6 = addrs.iter().find(|a| a.is_ipv6()).expect("an IPv6 stack");
        [addrs[0].port(), v6.port()]
    }

    /// The IPv6 search socket sits beside the IPv4 one, on one number. Alone
    /// on another it lets the kernel hand that to a pvxs client's IPv4
    /// socket, and the client ends.
    #[epics_macros_rs::epics_test]
    async fn the_search_sockets_of_both_families_share_a_number() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }
        let transport = SearchTransport::bind_udp(&ClientSearchConfig::from_env(), Vec::new())
            .await
            .expect("the search sockets");
        let [v4, v6] = search_ports(&transport);
        crate::server_native::beacon::tests::assert_beside(v4, v6);
    }

    /// Both stop with the poller that served them, and are bound again on one
    /// number. Shutting the process's poller down is this test's alone to do.
    #[cfg(all(exec_backend, unix))]
    #[epics_macros_rs::epics_test]
    async fn the_search_sockets_bound_again_share_a_number() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }
        let transport = SearchTransport::bind_udp(&ClientSearchConfig::from_env(), Vec::new())
            .await
            .expect("the search sockets");
        let old = search_ports(&transport);
        let poller = super::super::server_conn::client_poller().await;
        poller.expect("the poller").shutdown();
        let until = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let [v4, v6] = loop {
            assert!(Instant::now() < until, "still on {old:?}");
            let (mut buf4, mut buf6) = ([0; 64], [0; 64]);
            tokio::select! {
                got = transport.recv_search(&mut buf4) => panic!("IPv4: {got:?}"),
                got = transport.recv_search_v6(&mut buf6) => panic!("IPv6: {got:?}"),
                () = sleep(Duration::from_millis(20)) => {}
            }
            let now = search_ports(&transport);
            if now[0] != old[0] && now[1] != old[1] {
                break now;
            }
        };
        crate::server_native::beacon::tests::assert_beside(v4, v6);
    }

    /// An engine whose UDP poller stopped binds its search sockets again: a
    /// search it is handed afterwards advertises the new socket, and the
    /// reply there answers it.
    #[cfg(all(exec_backend, unix))]
    #[epics_macros_rs::epics_test]
    async fn an_engine_whose_udp_poller_stopped_binds_its_socket_again() {
        a_search_is_answered_at_the_socket_bound_again(false).await;
    }

    /// One already sent from the stopped socket is sent again from the new.
    #[cfg(all(exec_backend, unix))]
    #[epics_macros_rs::epics_test]
    async fn a_search_under_way_is_sent_again_from_the_socket_bound_again() {
        a_search_is_answered_at_the_socket_bound_again(true).await;
    }

    #[cfg(all(exec_backend, unix))]
    async fn a_search_is_answered_at_the_socket_bound_again(sent_before_the_stop: bool) {
        use epics_base_rs::runtime::readiness::Poller;
        use epics_base_rs::runtime::task::ThreadPriority;
        struct Found(std::sync::mpsc::Sender<SearchHit>);
        impl SearchWaiter for Found {
            fn found(&self, hit: SearchHit) {
                let _ = self.0.send(hit);
            }
        }
        let target = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("target");
        target
            .set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("read timeout");
        let stopping = Poller::new("TPOLL", ThreadPriority::Medium).expect("poller");
        let next = Poller::new("TPOLL2", ThreadPriority::Medium).expect("poller");
        let sockets = sockets_on(&stopping).expect("search sockets");
        let old_port = sockets.v4.local_addrs()[0].port();
        let rebind = move || {
            let next = Arc::clone(&next);
            async move { sockets_on(&next).ok() }
        };
        let transport = SearchTransport::Udp(Box::new(UdpTransport {
            search_sockets: Rebinding::new("test search socket pair", sockets, rebind),
            beacons: Beacons::none(),
            destinations: unicast_to(target.local_addr().expect("target addr")),
        }));
        // A thread of its own, never joined: an engine that does not yield
        // would hold the test's.
        let exec = Box::leak(Box::new(
            epics_base_rs::runtime::background::DedicatedExecutor::new(
                "TENGINE",
                ThreadPriority::Medium,
                1,
            )
            .expect("engine thread"),
        ));
        let reactor = epics_base_rs::runtime::task::Reactor::default().with_executor(exec);
        let engine = SearchEngine::spawn_inner(
            &reactor,
            transport,
            no_name_servers(),
            ClientTls::Off,
            IgnoreGuids::default(),
        )
        .await
        .expect("engine");
        if !sent_before_the_stop {
            stopping.shutdown();
        }
        let (found_tx, found_rx) = std::sync::mpsc::channel();
        let waiter: Arc<dyn SearchWaiter> = Arc::new(Found(found_tx));
        assert!(engine.watch(
            "across:poller:stop",
            Arc::downgrade(&waiter),
            Entry::Reason(SearchReason::Initial),
        ));
        // The ring sends it again until it is answered, so one of its sends
        // advertises the socket bound again.
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let mut buf = [0u8; 2048];
        let (request, reply_to) = loop {
            assert!(
                std::time::Instant::now() < deadline,
                "no search advertised a socket bound again"
            );
            let (n, from) = target.recv_from(&mut buf).expect("the search goes out");
            let Some(request) = crate::server_native::search::parse_search_request(&buf[..n])
            else {
                continue;
            };
            let asked = |(_, name): &(u32, _)| AsRef::<[u8]>::as_ref(name) == b"across:poller:stop";
            if !request.queries.iter().any(asked) {
                continue;
            }
            if request.reply_port != old_port {
                let reply_to = SocketAddr::new(from.ip(), request.reply_port);
                break (request, reply_to);
            }
            assert!(sent_before_the_stop, "a stopped socket sends nothing");
            stopping.shutdown();
        };
        let cids: Vec<u32> = request.queries.iter().map(|(cid, _)| *cid).collect();
        let reply = crate::server_native::search::build_search_response_proto(
            [0x42u8; 12],
            request.seq,
            5075,
            &cids,
            request.byte_order,
            "tcp",
        );
        target.send_to(&reply, reply_to).expect("reply");
        found_rx
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the reply to the socket bound again answers the search");
    }

    /// A pair that got no IPv6 socket when it was bound again keeps its IPv4
    /// one, and the next burst to an IPv6 destination binds the other beside
    /// it: IPv6 is not lost for the rest of the process.
    #[epics_macros_rs::epics_test]
    async fn an_ipv6_socket_refused_once_is_bound_by_the_next_burst() {
        let server = std::net::UdpSocket::bind("[::1]:0").expect("server");
        let patience = Some(fact_budget::FACT_BUDGET);
        server.set_read_timeout(patience).expect("read timeout");
        let mut u = sends_to(vec![server.local_addr().unwrap().into()]).await;
        let SearchSockets { v4, .. } = SearchSockets::bind().await.expect("search sockets");
        let v4_port = v4.local_addrs()[0].port();
        let without_v6 = SearchSockets {
            v4,
            v6: OnceLock::new(),
        };
        u.search_sockets = Rebinding::new("test search socket pair", without_v6, || async { None });
        let mut transport = SearchTransport::Udp(Box::new(u));
        transport.broadcast_discover(&mut discover()).await;
        let mut buf = [0u8; 2048];
        let (_, from) = server.recv_from(&mut buf).expect("the search");
        crate::server_native::beacon::tests::assert_beside(v4_port, from.port());
        server.send_to(b"reply", from).expect("a reply");
        let received = epics_base_rs::runtime::task::timeout(
            fact_budget::FACT_BUDGET,
            transport.recv_search_v6(&mut buf),
        );
        let (n, _) = received.await.expect("a receive").expect("the reply");
        assert_eq!(&buf[..n], b"reply");
    }

    /// The sockets of a pair have different numbers where a stranger holds the
    /// IPv4 one's on IPv6: a frame carries that of the socket it leaves from.
    #[epics_macros_rs::epics_test]
    async fn a_search_advertises_the_port_it_leaves_from() {
        let receivers = ["127.0.0.1:0", "[::1]:0"].map(|at| {
            let receiver = std::net::UdpSocket::bind(at).expect("receiver");
            let patience = Some(fact_budget::FACT_BUDGET);
            receiver.set_read_timeout(patience).expect("read timeout");
            receiver
        });
        let [one, other] = [
            SearchSockets::bind().await.expect("search sockets"),
            SearchSockets::bind().await.expect("search sockets"),
        ];
        let sockets = SearchSockets {
            v4: one.v4,
            v6: other.v6,
        };
        let mut u = UdpTransport {
            search_sockets: Rebinding::new("test search socket pair", sockets, || async { None }),
            beacons: Beacons::none(),
            destinations: SearchDestinations::new(
                SearchAddrList {
                    extra_targets: receivers
                        .iter()
                        .map(|r| r.local_addr().unwrap().into())
                        .collect(),
                    client_interfaces: Vec::new(),
                    broadcast_port: 0,
                    auto_addr_list: false,
                },
                Ok(HostIfaces {
                    v4: Vec::new(),
                    names: Some(Default::default()),
                }),
            ),
        };
        let mut frame = SearchFrame::new(&PvaCodec { big_endian: false });
        frame.begin_discover(SEARCH_SEQ);
        frame.finish();
        u.burst().send(&mut frame).await;
        let ports = receivers.map(|receiver| {
            let mut buf = [0u8; 2048];
            let (_, from) = receiver.recv_from(&mut buf).expect("the search");
            let advertised = u16::from_le_bytes([buf[32], buf[33]]);
            assert_eq!(advertised, from.port(), "the port it leaves from");
            advertised
        });
        assert_ne!(ports[0], ports[1], "the test needs two numbers");
    }

    /// Both receives of a pair that stopped find it stopped: it is bound again
    /// once.
    #[epics_macros_rs::epics_test]
    async fn two_receives_of_a_stopped_pair_bind_it_again_once() {
        let binds = Arc::new(AtomicUsize::new(0));
        let pair = {
            let binds = Arc::clone(&binds);
            Rebinding::new("test pair", 0, move || {
                let nth = binds.fetch_add(1, Ordering::SeqCst) + 1;
                async move {
                    tokio::task::yield_now().await;
                    Some(nth)
                }
            })
        };
        let stopped = pair.current();
        let receive = || {
            pair.received(
                &stopped,
                Err::<(), _>(std::io::ErrorKind::BrokenPipe.into()),
            )
        };
        let (one, other) = tokio::join!(receive(), receive());
        assert!(one.is_none() && other.is_none());
        assert_eq!(*pair.current(), 1);
        assert_eq!(binds.load(Ordering::SeqCst), 1);
    }

    /// A search socket that stopped sends nothing until it is bound again,
    /// so no search advertises a port nobody reads: the first one the target
    /// sees comes from the socket bound again.
    #[cfg(all(exec_backend, unix))]
    #[epics_macros_rs::epics_test]
    async fn a_stopped_search_socket_sends_nothing_until_bound_again() {
        use epics_base_rs::runtime::readiness::Poller;
        use epics_base_rs::runtime::task::ThreadPriority;
        let target = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("target");
        target
            .set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("read timeout");
        let stopping = Poller::new("TPOLL", ThreadPriority::Medium).expect("poller");
        let next = Poller::new("TPOLL2", ThreadPriority::Medium).expect("poller");
        let bind_again = Arc::new(tokio::sync::Notify::new());
        let rebind = {
            let bind_again = Arc::clone(&bind_again);
            move || {
                let (next, bind_again) = (Arc::clone(&next), Arc::clone(&bind_again));
                async move {
                    bind_again.notified().await;
                    sockets_on(&next).ok()
                }
            }
        };
        let search_sockets = Rebinding::new(
            "test search socket pair",
            sockets_on(&stopping).expect("search sockets"),
            rebind,
        );
        let mut destinations = unicast_to(target.local_addr().expect("target addr"));
        stopping.shutdown();
        let stopped = search_sockets.current();
        let mut burst = UdpBurst {
            destinations: &mut destinations,
            sockets: None,
            port_v4: 0,
            port_v6: 0,
        };
        let mut rebinding = std::pin::pin!(search_sockets.received(
            &stopped,
            Err::<(), _>(std::io::ErrorKind::BrokenPipe.into())
        ));
        assert!(
            std::future::poll_fn(|cx| std::task::Poll::Ready(rebinding.as_mut().poll(cx)))
                .await
                .is_pending(),
            "the rebind waits for `bind_again`"
        );
        let mut frame = SearchFrame::new(&PvaCodec { big_endian: false });
        frame.begin_discover(SEARCH_SEQ);
        frame.finish();
        burst.sockets = search_sockets.serving();
        burst.send(&mut frame).await;
        bind_again.notify_one();
        assert!(rebinding.await.is_none());
        let bound_again = search_sockets.current();
        assert!(!Arc::ptr_eq(&bound_again, &stopped));
        burst.sockets = search_sockets.serving();
        burst.send(&mut frame).await;
        let mut buf = [0u8; 2048];
        let (_, from) = target.recv_from(&mut buf).expect("the search goes out");
        assert_eq!(
            from.port(),
            bound_again.v4.local_addrs()[0].port(),
            "the first search comes from the socket bound again"
        );
    }

    // ---- name-server dedup (pvxs split_addr_into sort+unique) ----
    //
    // A duplicate
    // `EPICS_PVA_NAME_SERVERS` token must collapse to one connection target,
    // matching pvxs `split_addr_into` (config.cpp:180-182). One case per
    // boundary: an exact duplicate is dropped; distinct targets are kept in
    // first-seen order (not sorted); an already-unique list is unchanged.
    #[test]
    fn dedup_name_servers_collapses_duplicates_preserving_order() {
        let a: SocketAddr = "127.0.0.1:5075".parse().unwrap();
        let b: SocketAddr = "127.0.0.1:5076".parse().unwrap();
        let c: SocketAddr = "10.0.0.1:5075".parse().unwrap();

        // Exact duplicate token → one entry.
        assert_eq!(dedup_name_servers(vec![a, a]), vec![a]);

        // Distinct targets preserved in first-seen order (pvxs sorts, but the
        // sort is unobservable since name servers are queried in parallel).
        assert_eq!(dedup_name_servers(vec![c, a, b]), vec![c, a, b]);

        // Interleaved duplicates: keep the first occurrence of each.
        assert_eq!(dedup_name_servers(vec![a, b, a, c, b]), vec![a, b, c]);

        // Already-unique list is returned unchanged.
        assert_eq!(dedup_name_servers(vec![a, b, c]), vec![a, b, c]);

        // Empty list stays empty.
        assert_eq!(dedup_name_servers(Vec::new()), Vec::<SocketAddr>::new());
    }

    // ---- maybe_poke rate-limit invariant (pvxs pokeHoldoff) ----
    //
    // One case per invariant boundary of the single poke gate, asserting
    // both the grant decision and the resulting state, so a regression in
    // either guard (skip-while-active, 30 s holdoff) is caught. These are
    // unit tests of the gate; the end-to-end fast-tick behaviour is covered
    // by `hurry_up_kicks_pending_searches_at_fast_tick_cadence`.

    #[tokio::test(flavor = "current_thread")]
    async fn maybe_poke_first_poke_granted_arms_revolution() {
        // last_poke == None, no active revolution → granted.
        let mut next_tick = epics_libcom_rs::runtime::task::deadline_from_now(BUCKET_INTERVAL);
        let mut ftr = 0u32;
        let mut last = None;
        assert!(maybe_poke(&mut next_tick, &mut ftr, &mut last));
        assert_eq!(ftr, N_SEARCH_BUCKETS as u32);
        assert!(last.is_some(), "granted poke must record a poke time");
    }

    #[tokio::test(flavor = "current_thread")]
    async fn a_granted_poke_ticks_at_once() {
        let mut next_tick = epics_libcom_rs::runtime::task::deadline_from_now(BUCKET_INTERVAL);
        let (mut ftr, mut last) = (0u32, None);
        assert!(maybe_poke(&mut next_tick, &mut ftr, &mut last));
        assert!(
            next_tick <= Instant::now(),
            "the first poked tick waited a period"
        );
    }

    #[tokio::test(flavor = "current_thread")]
    async fn maybe_poke_declines_while_revolution_active() {
        // fast_ticks_remaining > 0 → skip-while-active, no re-arm/extend.
        let mut next_tick = epics_libcom_rs::runtime::task::deadline_from_now(BUCKET_INTERVAL);
        let mut ftr = 5u32;
        let mut last = None;
        assert!(!maybe_poke(&mut next_tick, &mut ftr, &mut last));
        assert_eq!(ftr, 5, "active revolution must not be re-armed or extended");
        assert!(last.is_none(), "declined poke must not record a poke time");
    }

    #[tokio::test(flavor = "current_thread")]
    async fn maybe_poke_declines_within_holdoff_window() {
        // last_poke just now, no active revolution → inside 30 s holdoff.
        let mut next_tick = epics_libcom_rs::runtime::task::deadline_from_now(BUCKET_INTERVAL);
        let mut ftr = 0u32;
        let mut last = Some(Instant::now());
        assert!(!maybe_poke(&mut next_tick, &mut ftr, &mut last));
        assert_eq!(
            ftr, 0,
            "poke inside the holdoff window must not arm a revolution"
        );
    }

    #[tokio::test(flavor = "current_thread")]
    async fn maybe_poke_granted_once_holdoff_elapsed() {
        // last_poke older than POKE_HOLDOFF, no active revolution → granted.
        let mut next_tick = epics_libcom_rs::runtime::task::deadline_from_now(BUCKET_INTERVAL);
        let mut ftr = 0u32;
        let prev = Instant::now() - (POKE_HOLDOFF + Duration::from_secs(1));
        let mut last = Some(prev);
        assert!(maybe_poke(&mut next_tick, &mut ftr, &mut last));
        assert_eq!(ftr, N_SEARCH_BUCKETS as u32);
        assert!(last.unwrap() > prev, "granted poke must advance last_poke");
    }

    #[cfg(tokio_backend)]
    /// A UDP port no PVA speaker on this host or its LAN is sending to.
    ///
    /// The engine's beacon listener binds `EPICS_PVA_BROADCAST_PORT` on every
    /// non-loopback NIC with `SO_REUSEPORT`, so left at the default 5076 it
    /// receives every PVA datagram that reaches this machine — sibling tests,
    /// other IOCs, other *machines*. Measured over one 70 s workspace test
    /// run: 75 datagrams on 5076 from nine peers, three of them other hosts.
    ///
    /// That matters to a test that measures SEARCH cadence, because a BEACON
    /// from a server the tracker has not seen is a `poke`. `maybe_poke` then
    /// either spends the 30 s `POKE_HOLDOFF` the test's own `hurry_up()` was
    /// going to use, or starts a 200 ms revolution that compresses the gaps
    /// the test is measuring. Both guards are pvxs's and both are correct —
    /// `maybe_poke_declines_within_holdoff_window` and
    /// `maybe_poke_declines_while_revolution_active` pin them — so the test
    /// is what has to stop sharing the port with the rest of the world.
    fn quiet_beacon_port() -> named_port::HeldPort {
        named_port::HeldPort::udp()
    }

    /// Step tokio's paused clock 1 ms at a time for the rest of the test.
    ///
    /// Under `start_paused` the engine's ticks land on exact virtual instants
    /// however late the thread runs them, which is what a schedule test
    /// needs. But auto-advance jumps to the next timer even while a datagram
    /// waits in the sniffer's socket, so the arrival would be stamped at that
    /// timer, not at its send; a 1 ms timer caps the jump at 1 ms.
    #[cfg(tokio_backend)]
    fn step_the_paused_clock() {
        tokio::spawn(async {
            let mut step = tokio::time::interval(Duration::from_millis(1));
            loop {
                step.tick().await;
            }
        });
    }

    #[test]
    fn backoff_caps_at_last_value() {
        let max = *BACKOFF_SECS.last().unwrap();
        for i in 0..50 {
            let v = BACKOFF_SECS[i.min(BACKOFF_SECS.len() - 1)];
            assert!(v <= max);
        }
    }

    /// A search ID still pending is not claimed again when the counter comes
    /// round to it, and the search holding it keeps its entry.
    #[test]
    fn a_search_id_still_pending_is_not_claimed_again() {
        let find = || Responder::Single(Once::Find(oneshot::channel().0));
        let mut pending = HashMap::new();
        let mut next = u32::MAX;
        let (last, _) = claim_search(&mut next, &mut pending, "LIVE:A".into(), find());
        let (first, _) = claim_search(&mut next, &mut pending, "LIVE:B".into(), find());
        assert_eq!((last, first), (u32::MAX, 0));

        next = u32::MAX;
        let (sid, _) = claim_search(&mut next, &mut pending, "NEW".into(), find());
        assert_eq!(sid, 1);
        assert_eq!(pending[&u32::MAX].pv_name, "LIVE:A");
        assert_eq!(pending[&0].pv_name, "LIVE:B");
        assert_eq!(pending[&1].pv_name, "NEW");
    }

    #[test]
    fn advertised_server_keeps_an_explicit_address() {
        let a = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 1)), 5075);
        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 2)), 5076);
        assert_eq!(advertised_server(a, peer), a);
    }

    #[test]
    fn advertised_server_takes_a_wildcard_from_a_remote_peer() {
        let a = SocketAddr::new(IpAddr::V4(Ipv4Addr::UNSPECIFIED), 5075);
        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 2)), 5076);
        assert_eq!(
            advertised_server(a, peer),
            SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 2)), 5075)
        );
    }

    // pvxs `procSearchReply` rewrites ONLY
    // `isAny()` (wildcard/unspecified) — never an explicit address. An
    // explicit `127.0.0.1` advertised in a SEARCH_RESPONSE that arrives
    // from a non-loopback peer must be PRESERVED, not rewritten to the
    // packet source; rewriting it would dial a remote endpoint pvxs
    // would not.
    #[test]
    fn advertised_server_keeps_an_explicit_loopback_from_a_remote_peer() {
        let a = SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), 5075);
        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 2)), 5076);
        assert_eq!(
            advertised_server(a, peer),
            a,
            "an explicit loopback advertisement must be used verbatim (pvxs parity)"
        );
    }

    #[test]
    fn advertised_server_keeps_an_explicit_loopback_from_a_loopback_peer() {
        let a = SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), 5075);
        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), 5076);
        assert_eq!(advertised_server(a, peer), a);
    }

    /// A wildcard reply or beacon names its peer whole, as pvxs
    /// `serv = src; serv.setPort(port)`: a loopback peer other than
    /// 127.0.0.1, and a link-local IPv6 peer with its scope.
    #[test]
    fn a_wildcard_reply_or_beacon_names_its_peer_whole() {
        let peers = [
            SocketAddr::new(IpAddr::V4(Ipv4Addr::new(127, 0, 0, 2)), 5076),
            SocketAddr::V6(std::net::SocketAddrV6::new(
                "fe80::1".parse().expect("link-local"),
                5076,
                0,
                2,
            )),
        ];
        for peer in peers {
            let mut server = peer;
            server.set_port(5075);

            let frame = crate::server_native::search::build_search_response_proto(
                [0x42u8; 12],
                1,
                5075,
                &[7],
                ByteOrder::Little,
                "tcp",
            );
            let (tx, mut rx) = oneshot::channel();
            let mut pending: HashMap<u32, Pending> = HashMap::new();
            pending.insert(
                7,
                Pending {
                    pv_name: "pv".into(),
                    responder: Responder::Single(Once::Find(tx)),
                    n_search: 0,
                    bucket: None,
                },
            );
            handle_search_response(
                &frame,
                &mut pending,
                &BeaconTracker::new(),
                &over_tcp(&[]),
                &mut Vec::new(),
                &mut false,
                peer,
            );
            assert_eq!(rx.try_recv().expect("the reply answers").server, server);

            let beacons = BeaconTracker::new();
            let beacon =
                crate::server_native::beacon::build_beacon([0x43u8; 12], 5075, 0, 0, "tcp");
            handle_beacon(&beacon, &beacons, &mut Vec::new(), &mut false, peer);
            assert_eq!(beacons.guid_for(server), Some([0x43u8; 12]), "{peer}");
        }
    }

    #[cfg(tokio_backend)]
    /// Build a server→client `SEARCH_RESPONSE` frame with `found=false`
    /// and zero channel IDs — the on-wire shape of a discovery pong
    /// (the reply to a `DiscoverPing`). The sequence echoes the fixed
    /// `SEARCH_SEQ` we stamp into the discovery SEARCH, which the pong
    /// path requires (pvxs src/client.cpp:889).
    fn found_false_response() -> Vec<u8> {
        crate::server_native::search::build_search_response_proto(
            [0x42u8; 12],
            SEARCH_SEQ,
            5075,
            &[], // empty cids ⇒ found byte encodes false
            ByteOrder::Little,
            "tcp",
        )
    }

    #[cfg(tokio_backend)]
    /// A `found=false` UDP `SEARCH_RESPONSE` must NOT be
    /// treated as a discovery pong when no `discover()` is outstanding.
    /// pvxs gates the fake-beacon branch on `!self.discoverers.empty()`
    /// (src/client.cpp:889); the analog here is `!subscribers.is_empty()`.
    /// Without an active subscriber the reply must be inert — no beacon
    /// observation, no announce, no poke.
    #[test]
    fn discovery_pong_inert_without_active_discover() {
        let frame = found_false_response();
        let beacons = BeaconTracker::new();
        let mut pending: HashMap<u32, Pending> = HashMap::new();
        let ignore_guids = over_tcp(&[]);
        let mut subscribers: Vec<mpsc::UnboundedSender<Discovered>> = Vec::new(); // no discover() active
        let mut poke = false;
        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 50)), 5076);

        let consumed = handle_search_response(
            &frame,
            &mut pending,
            &beacons,
            &ignore_guids,
            &mut subscribers,
            &mut poke,
            peer,
        );

        assert!(consumed > 0, "frame must still be consumed/advanced");
        assert!(
            !poke,
            "no discover() outstanding ⇒ discovery-pong poke must NOT fire"
        );
        // No subscriber ⇒ the pong never reaches the tracker.
        let server = SocketAddr::new(peer.ip(), 5075);
        assert!(
            beacons.guid_for(server).is_none(),
            "no discover() outstanding ⇒ server must NOT enter the beacon tracker"
        );
    }

    #[cfg(tokio_backend)]
    /// Discovery must still work: with an active `discover()` subscriber, a
    /// `found=false`/zero-cid UDP reply IS a discovery pong — fake-beacon
    /// processing fires (announce + poke) and `Discovered::Online` is
    /// delivered to the subscriber.
    #[test]
    fn discovery_pong_fires_with_active_discover() {
        let frame = found_false_response();
        let beacons = BeaconTracker::new();
        let mut pending: HashMap<u32, Pending> = HashMap::new();
        let ignore_guids = over_tcp(&[]);
        let (tx, mut rx) = mpsc::unbounded_channel::<Discovered>();
        let mut subscribers: Vec<mpsc::UnboundedSender<Discovered>> = vec![tx]; // discover() active
        let mut poke = false;
        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 50)), 5076);

        let consumed = handle_search_response(
            &frame,
            &mut pending,
            &beacons,
            &ignore_guids,
            &mut subscribers,
            &mut poke,
            peer,
        );

        assert!(consumed > 0, "frame must be consumed");
        assert!(
            poke,
            "fresh server via discovery pong must poke pending searches"
        );
        // The fake beacon enters the tracker (the de-dup owner) exactly once.
        let server = SocketAddr::new(peer.ip(), 5075);
        assert_eq!(
            beacons.guid_for(server),
            Some([0x42u8; 12]),
            "server must be tracked exactly once via the fake-beacon path"
        );
        match rx.try_recv() {
            Ok(Discovered::Online { guid, .. }) => assert_eq!(guid, [0x42u8; 12]),
            other => panic!("expected Discovered::Online for discovery pong, got {other:?}"),
        }
    }

    #[cfg(tokio_backend)]
    /// pvxs gates the discovery-pong fake-beacon branch on
    /// `seq==search_seq` (src/client.cpp:889). A `found=false`/zero-cid UDP
    /// reply whose sequence is NOT our `SEARCH_SEQ` is some other
    /// server's not-found reply, not a reply to our DiscoverPing, and
    /// must not be promoted to a fake beacon — even with an active
    /// `discover()` subscriber.
    #[test]
    fn discovery_pong_rejected_on_wrong_sequence() {
        // Same shape as found_false_response() but with a stray sequence.
        let frame = crate::server_native::search::build_search_response_proto(
            [0x42u8; 12],
            SEARCH_SEQ ^ 0x1,
            5075,
            &[],
            ByteOrder::Little,
            "tcp",
        );
        let beacons = BeaconTracker::new();
        let mut pending: HashMap<u32, Pending> = HashMap::new();
        let ignore_guids = over_tcp(&[]);
        let (tx, mut rx) = mpsc::unbounded_channel::<Discovered>();
        let mut subscribers: Vec<mpsc::UnboundedSender<Discovered>> = vec![tx]; // discover() active
        let mut poke = false;
        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 50)), 5076);

        let consumed = handle_search_response(
            &frame,
            &mut pending,
            &beacons,
            &ignore_guids,
            &mut subscribers,
            &mut poke,
            peer,
        );

        assert!(consumed > 0, "frame must still be consumed/advanced");
        assert!(!poke, "wrong-sequence reply must not poke");
        let server = SocketAddr::new(peer.ip(), 5075);
        assert!(
            beacons.guid_for(server).is_none(),
            "wrong-sequence found=false reply must NOT be promoted to a fake beacon"
        );
        assert!(
            rx.try_recv().is_err(),
            "no Discovered event for a non-matching sequence"
        );
    }

    #[cfg(tokio_backend)]
    /// `ignore_server_guids` is a SEARCH_RESPONSE-only filter, matching
    /// pvxs (consulted in procSearchReply src/client.cpp:880, never in
    /// onBeacon src/client.cpp:773-847). A found SEARCH_RESPONSE and a
    /// discovery pong from an ignored GUID are dropped, but a BEACON from
    /// the same GUID still announces the server and fires
    /// `Discovered::Online`.
    /// Boundary: the server's own change counter, with GUID and peerVersion
    /// held constant. A bump means the server's PV set changed without a
    /// restart — the one signal that a name a client failed to resolve may now
    /// exist — so it must poke pending searches. pvxs skipped those two bytes
    /// until `b63700c`, and this port discarded them into `_change`.
    #[epics_macros_rs::epics_test]
    async fn a_bumped_beacon_change_counter_pokes_pending_searches() {
        const G: [u8; 12] = [3u8; 12];
        let order = ByteOrder::Little;
        let peer: SocketAddr = "127.0.0.1:5076".parse().expect("peer");

        fn beacon_frame(guid: [u8; 12], change: u16, order: ByteOrder) -> Vec<u8> {
            let mut payload = Vec::new();
            payload.extend_from_slice(&guid);
            payload.put_u8(0); // flags
            payload.put_u8(0); // seq
            payload.put_u16(change, order);
            payload.extend_from_slice(&[0u8; 16]); // wildcard addr → peer
            payload.put_u16(5075, order);
            encode_string_into("tcp", order, &mut payload);
            let header =
                PvaHeader::application(true, order, Command::Beacon.code(), payload.len() as u32);
            let mut frame = Vec::new();
            header.write_into(&mut frame);
            frame.extend_from_slice(&payload);
            frame
        }

        let beacons = BeaconTracker::new();
        let (tx, mut rx) = mpsc::unbounded_channel::<Discovered>();
        let mut subs = vec![tx];

        // Case 1: first beacon — New, pokes.
        let mut poke = false;
        handle_beacon(
            &beacon_frame(G, 7, order),
            &beacons,
            &mut subs,
            &mut poke,
            peer,
        );
        assert!(poke, "a new server pokes");
        assert!(matches!(rx.try_recv(), Ok(Discovered::Online { .. })));

        // Case 2: identical beacon, same counter — Update, no poke, no event.
        let mut poke = false;
        handle_beacon(
            &beacon_frame(G, 7, order),
            &beacons,
            &mut subs,
            &mut poke,
            peer,
        );
        assert!(!poke, "a steady beacon must not poke");
        assert!(rx.try_recv().is_err(), "and must emit no event");

        // Case 3: same GUID and version, counter bumped — Change, pokes.
        let mut poke = false;
        handle_beacon(
            &beacon_frame(G, 8, order),
            &beacons,
            &mut subs,
            &mut poke,
            peer,
        );
        assert!(poke, "a bumped change counter pokes pending searches");
        assert!(
            matches!(rx.try_recv(), Ok(Discovered::Timeout { .. })),
            "the old identity times out first"
        );
        assert!(matches!(rx.try_recv(), Ok(Discovered::Online { .. })));

        // Case 4: the counter wraps (the server emits it as a u16). A wrap is
        // still a change, not a return to a known state.
        let mut poke = false;
        handle_beacon(
            &beacon_frame(G, u16::MAX, order),
            &beacons,
            &mut subs,
            &mut poke,
            peer,
        );
        assert!(poke);
        let _ = rx.try_recv();
        let _ = rx.try_recv();
        let mut poke = false;
        handle_beacon(
            &beacon_frame(G, 0, order),
            &beacons,
            &mut subs,
            &mut poke,
            peer,
        );
        assert!(poke, "wrapping past u16::MAX is a change like any other");
    }

    #[test]
    fn ignore_guids_drops_search_replies_not_beacons() {
        use tokio::sync::oneshot;
        const IG: [u8; 12] = [0x42u8; 12];
        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 50)), 5076);
        let ignore = over_tcp(&[IG]);

        // (1) found=true SEARCH_RESPONSE with an ignored GUID must NOT
        // resolve the pending channel.
        let (tx, _rx) = oneshot::channel::<SearchHit>();
        let mut pending: HashMap<u32, Pending> = HashMap::new();
        pending.insert(
            1,
            Pending {
                pv_name: "dut".into(),
                responder: Responder::Single(tx.into()),
                n_search: 1,
                bucket: Some(0),
            },
        );
        let beacons = BeaconTracker::new();
        let mut subs: Vec<mpsc::UnboundedSender<Discovered>> = Vec::new();
        let mut poke = false;
        let found_true = crate::server_native::search::build_search_response_proto(
            IG,
            0,
            5075,
            &[1],
            ByteOrder::Little,
            "tcp",
        );
        handle_search_response(
            &found_true,
            &mut pending,
            &beacons,
            &ignore,
            &mut subs,
            &mut poke,
            peer,
        );
        assert!(
            pending.contains_key(&1),
            "ignored-GUID found SEARCH_RESPONSE must be dropped, not resolved"
        );

        // (2) found=false discovery pong with an ignored GUID, even with an
        // active discover() subscriber, must NOT announce.
        let (txd, mut rxd) = mpsc::unbounded_channel::<Discovered>();
        let mut subs2: Vec<mpsc::UnboundedSender<Discovered>> = vec![txd];
        let mut poke2 = false;
        let pong = crate::server_native::search::build_search_response_proto(
            IG,
            SEARCH_SEQ,
            5075,
            &[],
            ByteOrder::Little,
            "tcp",
        );
        handle_search_response(
            &pong,
            &mut pending,
            &beacons,
            &ignore,
            &mut subs2,
            &mut poke2,
            peer,
        );
        let server = SocketAddr::new(peer.ip(), 5075);
        assert!(
            beacons.guid_for(server).is_none(),
            "ignored-GUID discovery pong must be dropped, not tracked"
        );
        assert!(
            rxd.try_recv().is_err(),
            "ignored-GUID discovery pong must emit no Discovered event"
        );

        // (3) BEACON with the ignored GUID still announces + emits Online.
        // handle_beacon takes no ignore set — the filter cannot reach it.
        let order = ByteOrder::Little;
        let mut payload = Vec::new();
        payload.extend_from_slice(&IG); // guid
        payload.put_u8(0); // flags
        payload.put_u8(0); // seq
        payload.put_u16(0, order); // change
        payload.extend_from_slice(&[0u8; 16]); // addr wildcard → peer
        payload.put_u16(5075, order); // port
        encode_string_into("tcp", order, &mut payload);
        let header =
            PvaHeader::application(true, order, Command::Beacon.code(), payload.len() as u32);
        let mut frame = Vec::new();
        header.write_into(&mut frame);
        frame.extend_from_slice(&payload);

        let (txb, mut rxb) = mpsc::unbounded_channel::<Discovered>();
        let mut subs3: Vec<mpsc::UnboundedSender<Discovered>> = vec![txb];
        let mut poke3 = false;
        handle_beacon(&frame, &beacons, &mut subs3, &mut poke3, peer);
        assert_eq!(
            beacons.guid_for(server),
            Some(IG),
            "ignored-GUID BEACON must still track the server (pvxs onBeacon has no ignore check)"
        );
        assert!(
            matches!(rxb.try_recv(), Ok(Discovered::Online { guid, .. }) if guid == IG),
            "ignored-GUID BEACON must still emit Discovered::Online"
        );
    }

    /// pvxs `procSearchReply` uses each channel id it reads before a cut id
    /// list faults the reply (src/client.cpp:905-912).
    #[test]
    fn a_cut_udp_id_list_still_resolves_the_ids_before_the_cut() {
        let (tx, mut rx) = oneshot::channel::<SearchHit>();
        let mut pending: HashMap<u32, Pending> = HashMap::new();
        pending.insert(
            1,
            Pending {
                pv_name: "dut".into(),
                responder: Responder::Single(tx.into()),
                n_search: 1,
                bucket: Some(0),
            },
        );
        // Ids 1 and 2 declared, the body ending halfway through id 2.
        let mut frame = crate::server_native::search::build_search_response_proto(
            [0x42; 12],
            0,
            5075,
            &[1, 2],
            ByteOrder::Little,
            "tcp",
        );
        frame.truncate(frame.len() - 2);
        let body_len = (frame.len() - PvaHeader::SIZE) as u32;
        frame[4..8].copy_from_slice(&body_len.to_le_bytes());
        let consumed = handle_search_response(
            &frame,
            &mut pending,
            &BeaconTracker::new(),
            &over_tcp(&[]),
            &mut Vec::new(),
            &mut false,
            SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 50)), 5076),
        );
        assert_eq!(consumed, frame.len());
        assert_eq!(
            rx.try_recv().map(|hit| hit.server.port()),
            Ok(5075),
            "id 1 must resolve"
        );
    }

    #[cfg(tokio_backend)]
    /// Segment bits are a TCP reassembly feature; a UDP SEARCH_RESPONSE
    /// must never carry them. pvxs drops a segmented UDP datagram before
    /// processing (src/client.cpp:973-982). A segmented found=true reply must
    /// NOT resolve the pending channel, while the same frame un-segmented
    /// does — proving the rejection is the segment bits, not the payload.
    #[test]
    fn segmented_udp_search_response_does_not_resolve() {
        use crate::proto::header::HeaderFlags;
        use tokio::sync::oneshot;
        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 50)), 5076);
        let base = crate::server_native::search::build_search_response_proto(
            [0x42u8; 12],
            0,
            5075,
            &[1],
            ByteOrder::Little,
            "tcp",
        );

        // Segmented (any segment bit) UDP reply: dropped, pending kept.
        for seg in [
            HeaderFlags::SEGMENT_FIRST,
            HeaderFlags::SEGMENT_LAST,
            HeaderFlags::SEGMENT_MASK,
        ] {
            let mut frame = base.clone();
            frame[2] |= seg; // flags byte
            let (tx, _rx) = oneshot::channel::<SearchHit>();
            let mut pending: HashMap<u32, Pending> = HashMap::new();
            pending.insert(
                1,
                Pending {
                    pv_name: "dut".into(),
                    responder: Responder::Single(tx.into()),
                    n_search: 1,
                    bucket: Some(0),
                },
            );
            let beacons = BeaconTracker::new();
            let ignore = over_tcp(&[]);
            let mut subs: Vec<mpsc::UnboundedSender<Discovered>> = Vec::new();
            let mut poke = false;
            let consumed = handle_search_response(
                &frame,
                &mut pending,
                &beacons,
                &ignore,
                &mut subs,
                &mut poke,
                peer,
            );
            assert!(consumed > 0, "segmented frame must still be advanced");
            assert!(
                pending.contains_key(&1),
                "segmented UDP SEARCH_RESPONSE (bits {seg:#04x}) must not resolve the pending channel"
            );
        }

        // Control: the same frame un-segmented DOES resolve.
        let (tx, mut rx) = oneshot::channel::<SearchHit>();
        let mut pending: HashMap<u32, Pending> = HashMap::new();
        pending.insert(
            1,
            Pending {
                pv_name: "dut".into(),
                responder: Responder::Single(tx.into()),
                n_search: 1,
                bucket: Some(0),
            },
        );
        let beacons = BeaconTracker::new();
        let ignore = over_tcp(&[]);
        let mut subs: Vec<mpsc::UnboundedSender<Discovered>> = Vec::new();
        let mut poke = false;
        handle_search_response(
            &base,
            &mut pending,
            &beacons,
            &ignore,
            &mut subs,
            &mut poke,
            peer,
        );
        assert!(
            !pending.contains_key(&1),
            "un-segmented found SEARCH_RESPONSE must resolve the pending channel"
        );
        assert!(
            rx.try_recv().is_ok(),
            "resolved channel must receive a server addr"
        );
    }

    #[cfg(tokio_backend)]
    /// Point 1: a found=true
    /// `SEARCH_RESPONSE` resolves the single-responder channel with the GUID
    /// decoded from *that reply*, even when no beacon has ever been observed
    /// for the server. pvxs stores `chan->guid = guid` straight off the reply
    /// (src/client.cpp:925-927); the Rust engine hands the resolving `SearchHit`
    /// (carrying `resp.guid`) to `find()`.
    #[test]
    fn found_reply_delivers_search_hit_guid_without_beacon() {
        use tokio::sync::oneshot;
        const G: [u8; 12] = [0xABu8; 12];
        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 60)), 5076);
        let server = SocketAddr::new(peer.ip(), 5075);

        let (tx, mut rx) = oneshot::channel::<SearchHit>();
        let mut pending: HashMap<u32, Pending> = HashMap::new();
        pending.insert(
            1,
            Pending {
                pv_name: "dut".into(),
                responder: Responder::Single(tx.into()),
                n_search: 1,
                bucket: Some(0),
            },
        );
        // Empty tracker: no beacon has ever been seen for this server.
        let beacons = BeaconTracker::new();
        assert!(
            beacons.guid_for(server).is_none(),
            "precondition: no beacon GUID for the server"
        );
        let ignore = over_tcp(&[]);
        let mut subs: Vec<mpsc::UnboundedSender<Discovered>> = Vec::new();
        let mut poke = false;
        let frame = crate::server_native::search::build_search_response_proto(
            G,
            0,
            5075,
            &[1],
            ByteOrder::Little,
            "tcp",
        );
        handle_search_response(
            &frame,
            &mut pending,
            &beacons,
            &ignore,
            &mut subs,
            &mut poke,
            peer,
        );
        let hit = rx
            .try_recv()
            .expect("found=true reply must resolve the single responder");
        assert_eq!(
            hit.guid, G,
            "resolving SearchHit must carry the SEARCH_RESPONSE GUID, \
             not a beacon-derived one"
        );
        assert_eq!(hit.proto, "tcp");
        assert_eq!(hit.server, server);
    }

    #[cfg(tokio_backend)]
    /// Point 3: a transient
    /// `tls` beacon recorded for the *same server address* with a different
    /// GUID must NOT influence the GUID a `tcp` `SEARCH_RESPONSE` resolves
    /// with: the resolving `SearchHit` carries the reply's own GUID.
    #[test]
    fn found_tcp_reply_guid_unaffected_by_tls_beacon_same_addr() {
        use tokio::sync::oneshot;
        const G_TLS: [u8; 12] = [0x11u8; 12];
        const G_TCP: [u8; 12] = [0x22u8; 12];
        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 70)), 5076);
        let server = SocketAddr::new(peer.ip(), 5075);

        let beacons = BeaconTracker::new();
        // A tls beacon for the same endpoint carries a different transient GUID.
        beacons.observe(server, "tls", G_TLS, 2, 0);
        assert_eq!(
            beacons.guid_for(server),
            Some(G_TLS),
            "precondition: address-only beacon lookup yields the tls GUID — \
             a source the resolving GUID must not come from"
        );

        let (tx, mut rx) = oneshot::channel::<SearchHit>();
        let mut pending: HashMap<u32, Pending> = HashMap::new();
        pending.insert(
            1,
            Pending {
                pv_name: "dut".into(),
                responder: Responder::Single(tx.into()),
                n_search: 1,
                bucket: Some(0),
            },
        );
        let ignore = over_tcp(&[]);
        let mut subs: Vec<mpsc::UnboundedSender<Discovered>> = Vec::new();
        let mut poke = false;
        let frame = crate::server_native::search::build_search_response_proto(
            G_TCP,
            0,
            5075,
            &[1],
            ByteOrder::Little,
            "tcp",
        );
        handle_search_response(
            &frame,
            &mut pending,
            &beacons,
            &ignore,
            &mut subs,
            &mut poke,
            peer,
        );
        let hit = rx.try_recv().expect("tcp reply must resolve the channel");
        assert_eq!(
            hit.guid, G_TCP,
            "channel GUID must come from the tcp SEARCH_RESPONSE, \
             not the tls beacon at the same address"
        );
        assert_ne!(hit.guid, G_TLS);
    }

    #[cfg(tokio_backend)]
    /// Point 2: when two
    /// servers with *different* GUIDs both claim one PV name, the multi-server
    /// collector logs the pvxs duplicate-PV diagnostic (`procSearchReply`,
    /// src/client.cpp:934-940) instead of silently dropping the second reply. The
    /// first reply seeds `accumulated`; the second with a mismatched GUID must
    /// emit an ERROR-level event.
    ///
    /// FAIL-proof: removing the
    /// `accumulated.iter().find(|h| h.guid != hit.guid)` diagnostic block in
    /// `handle_search_response` drops the ERROR event and fails this test.
    #[test]
    fn duplicate_pv_different_guid_logs_diagnostic() {
        use tokio::sync::oneshot;

        const G_A: [u8; 12] = [0xA1u8; 12];
        const G_B: [u8; 12] = [0xB2u8; 12];
        let peer_a = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(10, 0, 0, 1)), 5076);
        let peer_b = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(10, 0, 0, 2)), 5076);
        // Errlog is the process's: the name picks this test's line out.
        const PV: &str = "dup_guid_diagnostic";

        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        {
            let (tx, _rx) = oneshot::channel::<Vec<SearchHit>>();
            // First reply (GUID A from server A) already accumulated.
            let seed = SearchHit {
                server: SocketAddr::new(peer_a.ip(), 5075),
                guid: G_A,
                proto: "tcp".into(),
                peer_version: 2,
            };
            let mut pending: HashMap<u32, Pending> = HashMap::new();
            pending.insert(
                1,
                Pending {
                    pv_name: PV.into(),
                    responder: Responder::Multi {
                        responder: tx,
                        accumulated: vec![seed],
                        deadline: Some(Instant::now()),
                    },
                    n_search: 1,
                    bucket: Some(0),
                },
            );
            let beacons = BeaconTracker::new();
            let ignore = over_tcp(&[]);
            let mut subs: Vec<mpsc::UnboundedSender<Discovered>> = Vec::new();
            let mut poke = false;
            // Second reply: same cid, different GUID B, from server B.
            let frame = crate::server_native::search::build_search_response_proto(
                G_B,
                0,
                5075,
                &[1],
                ByteOrder::Little,
                "tcp",
            );
            handle_search_response(
                &frame,
                &mut pending,
                &beacons,
                &ignore,
                &mut subs,
                &mut poke,
                peer_b,
            );
        }
        let heard: String = errlog
            .finish()
            .iter()
            .filter_map(|m| m.split_once(' ').map(|(_time, line)| line))
            .filter(|line| line.contains(&format!(" Duplicate PV name {PV} ")))
            .collect();
        assert_eq!(
            heard,
            format!(
                "ERR pvxs.client.dup Duplicate PV name {PV} from 10.0.0.1:5075 and 10.0.0.2:5075\n"
            )
        );
    }

    /// A segmented UDP BEACON datagram must be dropped — segment bits are
    /// TCP-only (pvxs udp_collector.cpp:329-340) — producing no discovery
    /// event and no tracker entry, while the un-segmented beacon does.
    #[test]
    fn segmented_udp_beacon_emits_no_event() {
        use crate::proto::header::HeaderFlags;
        const G: [u8; 12] = [0x77u8; 12];
        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 50)), 5076);
        let server = SocketAddr::new(peer.ip(), 5075);
        let order = ByteOrder::Little;
        let mut payload = Vec::new();
        payload.extend_from_slice(&G); // guid
        payload.put_u8(0); // flags
        payload.put_u8(0); // seq
        payload.put_u16(0, order); // change
        payload.extend_from_slice(&[0u8; 16]); // addr wildcard → peer
        payload.put_u16(5075, order); // port
        encode_string_into("tcp", order, &mut payload);
        let header =
            PvaHeader::application(true, order, Command::Beacon.code(), payload.len() as u32);
        let mut base = Vec::new();
        header.write_into(&mut base);
        base.extend_from_slice(&payload);

        // Segmented (any segment bit): dropped — no event, not tracked.
        for seg in [
            HeaderFlags::SEGMENT_FIRST,
            HeaderFlags::SEGMENT_LAST,
            HeaderFlags::SEGMENT_MASK,
        ] {
            let mut frame = base.clone();
            frame[2] |= seg;
            let beacons = BeaconTracker::new();
            let (tx, mut rx) = mpsc::unbounded_channel::<Discovered>();
            let mut subs: Vec<mpsc::UnboundedSender<Discovered>> = vec![tx];
            let mut poke = false;
            let consumed = handle_beacon(&frame, &beacons, &mut subs, &mut poke, peer);
            assert!(
                consumed > 0,
                "segmented beacon frame must still be advanced"
            );
            assert!(
                beacons.guid_for(server).is_none(),
                "segmented UDP BEACON (bits {seg:#04x}) must not enter the tracker"
            );
            assert!(
                rx.try_recv().is_err(),
                "segmented UDP BEACON (bits {seg:#04x}) must emit no Discovered event"
            );
        }

        // Control: the un-segmented beacon tracks + emits Online.
        let beacons = BeaconTracker::new();
        let (tx, mut rx) = mpsc::unbounded_channel::<Discovered>();
        let mut subs: Vec<mpsc::UnboundedSender<Discovered>> = vec![tx];
        let mut poke = false;
        handle_beacon(&base, &beacons, &mut subs, &mut poke, peer);
        assert_eq!(
            beacons.guid_for(server),
            Some(G),
            "un-segmented BEACON must enter the tracker"
        );
        assert!(
            matches!(rx.try_recv(), Ok(Discovered::Online { guid, .. }) if guid == G),
            "un-segmented BEACON must emit Discovered::Online"
        );
    }

    /// Discovery delivery is lossless. pvxs `ContextImpl::serverEvent`
    /// (client.cpp) calls every live discoverer's callback inline and never
    /// drops an event; a discovery operation is removed only when the caller
    /// cancels it (clientdiscover.cpp:103-112), never because a consumer is
    /// slow. The unbounded per-subscriber queue gives the same guarantee: a
    /// burst is delivered in full and in publish order without draining, and
    /// the subscriber is removed only when its receiver is dropped
    /// (`Closed`).
    #[test]
    fn unbounded_discovery_delivers_every_event_then_closed_removes_subscriber() {
        let sa = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(10, 0, 0, 1)), 5075);
        let mk = |n: u8| Discovered::Online {
            server: sa,
            guid: [n; 12],
            peer: sa,
            proto: "tcp".into(),
        };
        let (tx, mut rx) = mpsc::unbounded_channel::<Discovered>();
        let mut subs: Vec<mpsc::UnboundedSender<Discovered>> = vec![tx];

        // Publish the whole burst WITHOUT draining: every event is kept and
        // the subscriber stays live throughout.
        const BURST: u8 = 200;
        for n in 1..=BURST {
            publish_discovery(&mut subs, mk(n));
            assert_eq!(subs.len(), 1, "live subscriber retained across the burst");
        }

        // Every event is delivered, in publish order, none lost.
        for n in 1..=BURST {
            match rx.try_recv() {
                Ok(Discovered::Online { guid, .. }) => {
                    assert_eq!(guid, [n; 12], "events delivered in order, none dropped");
                }
                other => panic!("expected Online #{n}, got {other:?}"),
            }
        }
        assert!(
            rx.try_recv().is_err(),
            "exactly the published events were delivered"
        );

        // Dropping the receiver closes the channel → subscriber removed.
        // Caller cancellation is the only removal trigger.
        drop(rx);
        publish_discovery(&mut subs, mk(1));
        assert!(
            subs.is_empty(),
            "a closed receiver must unsubscribe the discovery operation"
        );
    }

    /// A GUID/peerVersion change on the `tls` identity must emit
    /// `Timeout{proto:"tls", ..}` carrying the OLD GUID + peerVersion, then
    /// `Online{proto:"tls", ..}` for the new incarnation — mirroring pvxs
    /// `onBeacon` (src/client.cpp:814-844), so a consumer can tell which
    /// protocol's incarnation expired.
    #[test]
    fn changed_emits_proto_scoped_timeout_then_online() {
        let server = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(10, 1, 2, 3)), 5075);
        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(10, 1, 2, 9)), 5076);
        let (tx, mut rx) = mpsc::unbounded_channel::<Discovered>();
        let mut subs: Vec<mpsc::UnboundedSender<Discovered>> = vec![tx];

        let poke = emit_beacon_action(
            BeaconAction::Changed {
                old_guid: [1u8; 12],
                old_peer_version: 2,
            },
            server,
            [2u8; 12], // new GUID
            peer,
            "tls".to_string(),
            &mut subs,
        );
        assert!(poke, "a Change must poke pending searches");

        // First event: Timeout for the OLD tls incarnation.
        match rx.try_recv() {
            Ok(Discovered::Timeout {
                server: s,
                guid,
                proto,
                peer_version,
            }) => {
                assert_eq!(s, server);
                assert_eq!(guid, [1u8; 12], "Timeout carries the OLD guid");
                assert_eq!(proto, "tls", "Timeout is scoped to the tls identity");
                assert_eq!(peer_version, 2, "Timeout carries the OLD peerVersion");
            }
            other => panic!("expected Timeout{{proto:\"tls\"}} first, got {other:?}"),
        }

        // Second event: Online for the NEW tls incarnation, same proto.
        match rx.try_recv() {
            Ok(Discovered::Online { guid, proto, .. }) => {
                assert_eq!(guid, [2u8; 12], "Online carries the NEW guid");
                assert_eq!(proto, "tls");
            }
            other => panic!("expected Online{{proto:\"tls\"}} second, got {other:?}"),
        }

        assert!(rx.try_recv().is_err(), "exactly two events emitted");
    }

    #[cfg(tokio_backend)]
    /// A found=true SEARCH_RESPONSE is resolved
    /// only when its transport protocol is exactly `"tcp"`. pvxs drops
    /// any other found reply — including an empty/null-marker protocol —
    /// and keeps searching (src/client.cpp:872-904). An empty protocol used
    /// to be tolerated as a back-compat exception, which let a malformed
    /// or legacy responder satisfy a search and make the client dial a
    /// plain TCP circuit to an endpoint that never advertised `"tcp"`.
    #[test]
    fn found_true_requires_exact_tcp_protocol() {
        use tokio::sync::oneshot;

        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 50)), 5076);

        let make_pending = || -> (HashMap<u32, Pending>, oneshot::Receiver<SearchHit>) {
            let (tx, rx) = oneshot::channel::<SearchHit>();
            let mut pending: HashMap<u32, Pending> = HashMap::new();
            pending.insert(
                1,
                Pending {
                    pv_name: "dut".into(),
                    responder: Responder::Single(tx.into()),
                    n_search: 1,
                    bucket: Some(0),
                },
            );
            (pending, rx)
        };

        let found_true = |proto: &str| -> Vec<u8> {
            crate::server_native::search::build_search_response_proto(
                [0x42u8; 12],
                0,
                5075,
                &[1], // non-empty cids ⇒ found byte encodes true
                ByteOrder::Little,
                proto,
            )
        };

        // `""` here also stands in for the null-string-marker case: the
        // decoder maps a null marker to an empty protocol, which must
        // fail the exact `== "tcp"` gate just like a literal empty field.
        for proto in ["", "tls", "TCP", "udp"] {
            let (mut pending, _rx) = make_pending();
            let beacons = BeaconTracker::new();
            let ignore = over_tcp(&[]);
            let mut subs: Vec<mpsc::UnboundedSender<Discovered>> = Vec::new();
            let mut poke = false;
            handle_search_response(
                &found_true(proto),
                &mut pending,
                &beacons,
                &ignore,
                &mut subs,
                &mut poke,
                peer,
            );
            assert!(
                pending.contains_key(&1),
                "found=true with protocol {proto:?} must be ignored, not resolved"
            );
        }

        // Exactly "tcp" resolves the pending channel.
        let (mut pending, mut rx) = make_pending();
        let beacons = BeaconTracker::new();
        let ignore = over_tcp(&[]);
        let mut subs: Vec<mpsc::UnboundedSender<Discovered>> = Vec::new();
        let mut poke = false;
        handle_search_response(
            &found_true("tcp"),
            &mut pending,
            &beacons,
            &ignore,
            &mut subs,
            &mut poke,
            peer,
        );
        assert!(
            !pending.contains_key(&1),
            "found=true with protocol \"tcp\" must resolve the pending channel"
        );
        assert!(
            rx.try_recv().is_ok(),
            "the resolver must receive the server address"
        );
    }

    /// A BEACON whose protocol string is *truncated* (claimed length runs
    /// past the datagram) is malformed and must be dropped — it must NOT
    /// enter the beacon tracker, announce the server, or emit
    /// `Discovered::Online`. pvxs faults the decode buffer only on that
    /// truncation (`!buf.ensure(len)`, pvaproto.h:399-400) and invokes the
    /// beacon callbacks only while the buffer is good
    /// (udp_collector.cpp:478-488).
    ///
    /// An *invalid-UTF8 but length-complete* protocol string is, by
    /// contrast, well-formed on the wire: pvxs copies the raw bytes with no
    /// UTF-8 validation (pvaproto.h:403), the buffer stays good, and the
    /// beacon announces (the tracker keys on (server, proto) with no
    /// `proto=="tcp"` filter, src/client.cpp:780). PVA-89 made `decode_string`
    /// lossy to match, so this case must announce — not drop.
    #[test]
    fn malformed_beacon_protocol_is_dropped() {
        use crate::proto::{WriteExt, encode_size_into, encode_string_into};

        let order = ByteOrder::Little;
        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 50)), 5076);

        // proto_writer appends the protocol-string region of the payload.
        let build_beacon = |proto_writer: &dyn Fn(&mut Vec<u8>)| -> Vec<u8> {
            let mut payload = Vec::new();
            payload.extend_from_slice(&[0x42u8; 12]); // guid
            payload.put_u8(0); // flags
            payload.put_u8(0); // seq
            payload.put_u16(0, order); // change
            payload.extend_from_slice(&[0u8; 16]); // addr (wildcard → peer)
            payload.put_u16(5075, order); // port
            proto_writer(&mut payload);
            let header =
                PvaHeader::application(true, order, Command::Beacon.code(), payload.len() as u32);
            let mut frame = Vec::new();
            header.write_into(&mut frame);
            frame.extend_from_slice(&payload);
            frame
        };

        // Returns (Discovered::Online fired, server entered the tracker).
        let run = |frame: &[u8]| -> (bool, bool) {
            let beacons = BeaconTracker::new();
            let (tx, mut rx) = mpsc::unbounded_channel::<Discovered>();
            let mut subs: Vec<mpsc::UnboundedSender<Discovered>> = vec![tx];
            let mut poke = false;
            handle_beacon(frame, &beacons, &mut subs, &mut poke, peer);
            let server = SocketAddr::new(peer.ip(), 5075);
            (rx.try_recv().is_ok(), beacons.guid_for(server).is_some())
        };

        // Valid "tcp" beacon → tracked + Discovered::Online fires.
        let valid = build_beacon(&|p| encode_string_into("tcp", order, p));
        let (online, tracked) = run(&valid);
        assert!(online, "valid BEACON must emit Discovered::Online");
        assert!(tracked, "valid BEACON must enter the tracker once");

        // Truncated protocol: size claims 5 bytes, none follow.
        let truncated = build_beacon(&|p| encode_size_into(5, order, p));
        let (online, tracked) = run(&truncated);
        assert!(!online, "truncated-protocol BEACON must not announce");
        assert!(!tracked, "truncated-protocol BEACON must be dropped");

        // Invalid UTF-8 protocol payload (0xC3 0x28 is not valid UTF-8) but
        // length-complete: pvxs copies the raw bytes (pvaproto.h:403), the
        // buffer stays good, and onBeacon announces with no "tcp" filter
        // (src/client.cpp:780). PVA-89's lossy `decode_string` matches — the
        // beacon must announce and enter the tracker, NOT be dropped.
        let bad_utf8 = build_beacon(&|p| {
            encode_size_into(2, order, p);
            p.extend_from_slice(&[0xC3, 0x28]);
        });
        let (online, tracked) = run(&bad_utf8);
        assert!(
            online,
            "length-complete invalid-UTF8-protocol BEACON must announce (pvxs parity)"
        );
        assert!(
            tracked,
            "length-complete invalid-UTF8-protocol BEACON must enter the tracker"
        );
    }

    /// pvxs `Channel::disconnect` (src/client.cpp:213) parity: a
    /// `Reconnect` SEARCH lands in the CURRENT bucket — not a
    /// sid-hashed slot. Cascade-spread on first reconnect is
    /// achieved naturally by the one-bucket-per-tick rate-limit;
    /// the per-channel `nSearch`-bucket forward push handles
    /// retry escalation. See decision
    /// `bc7a1203-cac5-4ba1-a5b6-194e1a564482`.
    #[test]
    fn placement_reconnect_uses_current_bucket() {
        for current in 0..N_SEARCH_BUCKETS {
            assert_eq!(
                placement_bucket(current, SearchReason::Reconnect),
                current,
                "Reconnect must drop in current bucket (got {current})"
            );
        }
    }

    /// pvxs `tickSearch(SearchKind::initial)` requeues the burst at `idx`
    /// with `nSearch` still 0 (src/client.cpp:1141-1160). Up to
    /// `WHOLE_RUN_MAX` names stay together for the next tick, where pvxs deals
    /// them out from 100 on; above it that tick gets at most 100 more than the
    /// one after.
    #[test]
    fn the_initial_burst_spills_past_the_bound_into_the_next_bucket() {
        let bound = WHOLE_RUN_MAX as u32;
        for (n, kept) in [(300, 300), (bound, bound), (bound + 100, bound / 2 + 100)] {
            initial_burst(n, kept);
        }
    }

    fn initial_burst(n: u32, kept: u32) {
        let current = N_SEARCH_BUCKETS - 1;
        let mut awaiting = Vec::new();
        let mut pending: HashMap<u32, Pending> = (0..n)
            .map(|sid| {
                let (tx, rx) = oneshot::channel::<SearchHit>();
                awaiting.push(rx);
                let p = Pending {
                    pv_name: format!("PV{sid}"),
                    responder: Responder::Single(tx.into()),
                    n_search: 0,
                    bucket: None,
                };
                (sid, p)
            })
            .collect();
        let mut initial: Vec<u32> = (0..n).collect();
        let mut buckets = vec![Vec::new(); N_SEARCH_BUCKETS];
        let sent = flush_initial_searches(
            &mut initial,
            &mut pending,
            &mut buckets,
            &mut ReplyWindows::default(),
            current,
        );
        assert_eq!(sent.len(), n as usize);
        assert_eq!(buckets[current], (0..kept).collect::<Vec<_>>());
        assert_eq!(buckets[0], (kept..n).collect::<Vec<_>>());
        for (b, sids) in buckets.iter().enumerate() {
            for sid in sids {
                assert_eq!((pending[sid].bucket, pending[sid].n_search), (Some(b), 0));
            }
        }
    }

    /// What a name server's login is owed: each search in the ring once, in
    /// filled frames. A search still in the initial window and one nobody
    /// waits for are not in it.
    #[test]
    fn a_login_is_owed_each_search_in_the_ring_once_in_filled_frames() {
        let mut awaiting = Vec::new();
        let mut pending = HashMap::new();
        let mut add = |sid: u32, bucket: Option<usize>, waited: bool| {
            let (tx, rx) = oneshot::channel::<SearchHit>();
            awaiting.extend(waited.then_some(rx));
            let p = Pending {
                pv_name: format!("TEST:Station{:03}:Value{sid:05}", sid % 1000),
                responder: Responder::Single(tx.into()),
                n_search: 3,
                bucket,
            };
            pending.insert(sid, p);
        };
        for sid in 0..10_000 {
            add(sid, Some(sid as usize % N_SEARCH_BUCKETS), true);
        }
        add(10_000, None, true);
        add(10_001, Some(0), false);

        let mut frame = SearchFrame::new(&PvaCodec::new());
        let frames = pack_waiting(&pending, &mut frame, &["tcp"]);
        let mut asked: Vec<u32> = Vec::new();
        for (i, frame) in frames.iter().enumerate() {
            let request = crate::server_native::search::parse_search_request(frame).unwrap();
            assert_eq!(request.consumed, frame.len());
            let room = MAX_SEARCH_PAYLOAD + PvaHeader::SIZE - frame.len();
            let one_more = frame.len() / request.queries.len() + 4;
            assert!(
                room < one_more || i + 1 == frames.len(),
                "frame {i}: {room} B free"
            );
            asked.extend(request.queries.iter().map(|(cid, _)| cid));
        }
        asked.sort_unstable();
        assert_eq!(asked, (0..10_000).collect::<Vec<_>>());
        assert!(pack_waiting(&HashMap::new(), &mut frame, &["tcp"]).is_empty());
    }

    /// A requeued run stays whole while its bucket holds `WHOLE_RUN_MAX` or
    /// less. Above that it is cut in two at the most, and each bucket gets as
    /// many searches as pvxs's rule gives it one by one
    /// (`client.cpp:1147-1160`). A search answered since its bucket was filled
    /// takes no place there.
    #[test]
    fn a_requeued_run_is_cut_once_and_only_above_the_bound() {
        const MAX: usize = WHOLE_RUN_MAX;
        let run = |n: u32, n_search: u32| std::iter::repeat_n(n_search, n as usize);
        for current in [0, 7, N_SEARCH_BUCKETS - 1] {
            for backoff in [false, true] {
                for (ahead, behind, found) in [
                    (0, 0, 0),
                    (MAX - 100, 0, 0),
                    (MAX - 100, MAX, 0),
                    (0, 150, 0),
                    (0, 0, MAX),
                    (MAX - 100, 0, 150),
                ] {
                    for sent_with in [
                        run(1, 1).collect::<Vec<_>>(),
                        run(100, 1).collect(),
                        run(101, 1).collect(),
                        run(MAX as u32, 0).collect(),
                        run(MAX as u32 + 1, 0).collect(),
                        run(120, 1).chain(run(130, 2)).chain(run(120, 1)).collect(),
                    ] {
                        let next = rearm_after_send(backoff, current, sent_with[0], |_| 0).0;
                        let after = (next + 1) % N_SEARCH_BUCKETS;
                        let waiting = std::iter::repeat_n(next, ahead)
                            .chain(std::iter::repeat_n(after, behind))
                            .zip(5000..);

                        let mut one_by_one = vec![0; N_SEARCH_BUCKETS];
                        one_by_one[next] = ahead;
                        one_by_one[after] = behind;
                        let mut counts = Vec::new();
                        for run in sent_with.chunk_by(|a, b| a == b) {
                            let first = rearm_after_send(backoff, current, run[0], |_| 0).0;
                            let whole = one_by_one[first] + run.len() <= MAX;
                            for n in run {
                                let sizes = |i: usize| if whole { 0 } else { one_by_one[i] };
                                let (b, n) = rearm_after_send(backoff, current, *n, sizes);
                                one_by_one[b] += 1;
                                counts.push(n);
                            }
                        }

                        let mut awaiting = Vec::new();
                        let mut search = |sid: u32, n_search: u32, bucket: Option<usize>| {
                            let (tx, rx) = oneshot::channel::<SearchHit>();
                            awaiting.push(rx);
                            let p = Pending {
                                pv_name: format!("PV{sid}"),
                                responder: Responder::Single(tx.into()),
                                n_search,
                                bucket,
                            };
                            (sid, p)
                        };
                        let mut buckets = vec![Vec::new(); N_SEARCH_BUCKETS];
                        buckets[next].extend((10_000..).take(found));
                        let mut pending = HashMap::new();
                        for (bucket, sid) in waiting {
                            buckets[bucket].push(sid);
                            pending.extend([search(sid, 1, Some(bucket))]);
                        }
                        let sent: Vec<u32> = (0..sent_with.len() as u32).collect();
                        for sid in &sent {
                            pending.extend([search(*sid, sent_with[*sid as usize], None)]);
                        }
                        requeue_sent(&sent, backoff, current, &mut pending, &mut buckets);

                        let mut sizes = vec![0; N_SEARCH_BUCKETS];
                        for p in pending.values() {
                            sizes[p.bucket.unwrap()] += 1;
                        }
                        assert_eq!(sizes, one_by_one);
                        let placed = |sid: &u32| pending[sid].bucket.unwrap();
                        for sid in &sent {
                            assert!(buckets[placed(sid)].contains(sid));
                            assert_eq!(pending[sid].n_search, counts[*sid as usize]);
                        }
                        let runs =
                            sent.chunk_by(|a, b| sent_with[*a as usize] == sent_with[*b as usize]);
                        for run in runs {
                            let cuts = run.windows(2).filter(|w| placed(&w[0]) != placed(&w[1]));
                            assert!(cuts.count() <= 1);
                        }
                    }
                }
            }
        }
    }

    /// pvxs 084336bb: a refused CREATE_CHANNEL parks the re-search in
    /// the furthest future bucket (`currentBucket ? currentBucket - 1 :
    /// nBuckets - 1`) — a full ring revolution, ~30 s — so a refusal
    /// that recurs is not re-asked once per tick. Wrap-around at
    /// bucket 0 is the boundary the pvxs ternary exists for.
    #[test]
    fn placement_create_refused_is_the_furthest_bucket_with_wraparound() {
        assert_eq!(
            placement_bucket(0, SearchReason::CreateRefused),
            N_SEARCH_BUCKETS - 1,
            "wrap-around at ring boundary"
        );
        for current in 1..N_SEARCH_BUCKETS {
            assert_eq!(
                placement_bucket(current, SearchReason::CreateRefused),
                current - 1,
                "CreateRefused must park one full revolution out (got {current})"
            );
        }
    }

    /// A search after a connect failure waits ten buckets, wrapping past the
    /// ring's end, as pvxs `Channel::disconnect` places it
    /// (`client.cpp:156-165`, `:213`).
    #[test]
    fn a_holdoff_search_enters_ten_buckets_on() {
        for (current, expected) in [(0, 10), (19, 29), (20, 0), (29, 9)] {
            let mut buckets = vec![Vec::new(); N_SEARCH_BUCKETS];
            let (mut initial, mut deadline) = (Vec::new(), None);
            let got = enter_ring(
                7,
                Entry::Holdoff,
                current,
                &mut buckets,
                &mut initial,
                &mut deadline,
            );
            assert_eq!(got, Some(expected), "from bucket {current}");
            assert_eq!(buckets[expected], [7]);
            assert!(initial.is_empty() && deadline.is_none());
        }
    }

    /// pvxs `tickSearch` (src/client.cpp:1141-1143) escalates the retry
    /// bucket by `nSearch+1` after each transmit. We verify the
    /// pattern bucket-by-bucket: 1, 2, 3, 4, … capping at
    /// `N_SEARCH_BUCKETS`. Wrap-around plays into the cap behaviour
    /// because we don't go past the ring; once `attempt` hits
    /// `N_SEARCH_BUCKETS`, the increment lands on the SAME index
    /// (full ring), which is the steady-state 30-tick retry cadence.
    #[test]
    fn cascade_next_implements_pvxs_nsearch_escalation() {
        let no_imbalance = |_| 0usize;
        let current = 7;

        // attempt=1: idx + 1
        assert_eq!(
            cascade_smoothed_next(current, 1, no_imbalance),
            (current + 1) % N_SEARCH_BUCKETS,
        );
        // attempt=2: idx + 2
        assert_eq!(
            cascade_smoothed_next(current, 2, no_imbalance),
            (current + 2) % N_SEARCH_BUCKETS,
        );
        // attempt=10: idx + 10
        assert_eq!(
            cascade_smoothed_next(current, 10, no_imbalance),
            (current + 10) % N_SEARCH_BUCKETS,
        );
        // attempt=N_SEARCH_BUCKETS: wraps to current (full ring).
        assert_eq!(
            cascade_smoothed_next(current, N_SEARCH_BUCKETS as u32, no_imbalance),
            current,
        );
        // attempt > N_SEARCH_BUCKETS: still capped, same behaviour.
        assert_eq!(
            cascade_smoothed_next(current, 1_000_000, no_imbalance),
            current,
        );
    }

    /// pvxs `src/client.cpp:1147-1154` smoothing: when the chosen `next`
    /// bucket is overloaded versus `next+1` by 100+ entries, defer
    /// to `next+1`. Crosses two ticks instead of one, evening out
    /// the burst. Below the 100-entry delta the smoothing must NOT
    /// trigger — even moderate imbalance is acceptable in exchange
    /// for keeping the retry latency tight.
    #[test]
    fn cascade_smoothing_defers_when_next_is_overloaded() {
        let current = 5;
        let attempt = 1; // → next = 6, nextnext = 7

        // 200 entries at 6, 0 at 7: defer → 7.
        let sizes_overloaded = |idx: usize| match idx {
            6 => 200,
            _ => 0,
        };
        assert_eq!(
            cascade_smoothed_next(current, attempt, sizes_overloaded),
            7,
            "imbalance > 100 must defer to nextnext"
        );

        // 90 entries at 6, 0 at 7: NOT enough to trigger smoothing.
        let sizes_below_threshold = |idx: usize| match idx {
            6 => 90,
            _ => 0,
        };
        assert_eq!(
            cascade_smoothed_next(current, attempt, sizes_below_threshold),
            6,
            "imbalance ≤ 100 stays in next"
        );

        // 200 at next AND 200 at nextnext: no asymmetry → stay in next.
        let sizes_balanced = |idx: usize| match idx {
            6 | 7 => 200,
            _ => 0,
        };
        assert_eq!(cascade_smoothed_next(current, attempt, sizes_balanced), 6,);

        // Overload at nextnext (not next): smoothing only defers
        // FORWARD, never backward — stays in next.
        let sizes_reverse_overload = |idx: usize| match idx {
            7 => 200,
            _ => 0,
        };
        assert_eq!(
            cascade_smoothed_next(current, attempt, sizes_reverse_overload),
            6,
        );
    }

    /// pvxs poke preserves per-channel `nSearch` (src/client.cpp:1141-1160): a poked
    /// tick must NOT escalate the backoff. An aged search at `attempt = 7`,
    /// after a HurryUp/beacon poke, must requeue into the SAME bucket with its
    /// attempt unchanged — not restart as a fresh 1-bucket retry at attempt 1.
    #[test]
    fn rearm_poked_preserves_backoff_and_requeues_same_bucket() {
        let no_imbalance = |_| 0usize;
        let current = 5;

        // Poked tick: attempt preserved, requeued into the same bucket
        // regardless of how large the accumulated backoff is.
        assert_eq!(
            rearm_after_send(false, current, 7, no_imbalance),
            (current, 7),
            "a poked tick keeps nSearch and requeues into the same bucket"
        );
        assert_eq!(
            rearm_after_send(false, current, 1, no_imbalance),
            (current, 1),
            "poked requeue is independent of attempt value"
        );
        let overloaded = |idx: usize| if idx == current { 101 } else { 0 };
        assert_eq!(
            rearm_after_send(false, current, 7, overloaded),
            (current + 1, 7),
            "a poked requeue is smoothed like any other"
        );

        // Normal tick: nSearch increments first, then escalates forward by the
        // incremented count.
        assert_eq!(
            rearm_after_send(true, current, 7, no_imbalance),
            ((current + 8) % N_SEARCH_BUCKETS, 8),
            "a normal tick increments nSearch and escalates the bucket"
        );
        assert_eq!(
            rearm_after_send(true, current, 0, no_imbalance),
            ((current + 1) % N_SEARCH_BUCKETS, 1),
            "first normal retry escalates one bucket forward"
        );
    }

    #[cfg(tokio_backend)]
    /// pvxs `poke()` (src/client.cpp:736-759) and the discovery-pong path
    /// (src/client.cpp:889-899) only arm the fast search revolution — they
    /// never iterate channels or reset `nSearch`. The revolution's poked
    /// ticks then preserve each search's accumulated backoff
    /// (`tickSearch(..., poked=true)` skips the `nSearch++` increment,
    /// src/client.cpp:1141-1143). A real discovery pong must therefore leave a
    /// pending search's `n_search`/`bucket` untouched and only signal the
    /// poke; resetting it would turn an escalated backoff into a fresh
    /// 1-bucket retry on each beacon, a search-broadcast amplifier on a mass
    /// IOC restart.
    #[test]
    fn discovery_pong_preserves_pending_search_backoff() {
        use tokio::sync::oneshot;
        let peer = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 50)), 5076);
        let (tx, _rx) = oneshot::channel::<SearchHit>();
        let mut pending: HashMap<u32, Pending> = HashMap::new();
        pending.insert(
            1,
            Pending {
                pv_name: "dut".into(),
                responder: Responder::Single(tx.into()),
                n_search: 3,
                bucket: Some(2),
            },
        );
        let beacons = BeaconTracker::new();
        // An active discover() subscriber — required for the discovery-pong
        // branch to fire at all (pvxs `!discoverers.empty()`,
        // src/client.cpp:889). Keep `_rxd` alive so the channel stays open.
        let (txd, _rxd) = mpsc::unbounded_channel::<Discovered>();
        let mut subs: Vec<mpsc::UnboundedSender<Discovered>> = vec![txd];
        let mut poke = false;
        // found=false (empty cids), seq == SEARCH_SEQ, fresh GUID → a New
        // beacon identity → should_poke.
        let pong = crate::server_native::search::build_search_response_proto(
            [0x99u8; 12],
            SEARCH_SEQ,
            5075,
            &[],
            ByteOrder::Little,
            "tcp",
        );
        handle_search_response(
            &pong,
            &mut pending,
            &beacons,
            &over_tcp(&[]),
            &mut subs,
            &mut poke,
            peer,
        );
        assert!(poke, "a New discovery-pong identity must signal a poke");
        let p = pending.get(&1).expect("pending search must survive a poke");
        assert_eq!(
            p.n_search, 3,
            "discovery pong must NOT reset the pending search's accumulated backoff"
        );
        assert_eq!(
            p.bucket,
            Some(2),
            "discovery pong must NOT move the pending search to a fresh bucket"
        );
    }

    /// `find_all` must NOT hang indefinitely when no server claims the
    /// PV: the tick handler flushes
    /// the Multi responder at deadline even with empty `accumulated`,
    /// so the user-visible future resolves to `Vec::new()` and any
    /// outer `PvaClient::timeout` gets a chance to apply.
    // `tokio::test` for the flavor, not for the transport: the engine binds a
    // `SearchUdpSocket` on either backend, and this runs in the exec-backend
    // suite (counted by the file's census marker).
    #[tokio::test(flavor = "current_thread")]
    async fn find_all_returns_empty_when_no_responder() {
        // Suppress UDP fan-out — we don't want the engine bound to
        // 5076 in CI / racing with a real PVA server.
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }

        let engine = SearchEngine::spawn(&crate::test_reactor(), Vec::new(), Vec::new())
            .await
            .expect("spawn engine");

        let started = std::time::Instant::now();
        let res = tokio::time::timeout(
            Duration::from_secs(5),
            engine.find_all("MISSING:PV", SearchReason::Initial),
        )
        .await
        .expect("find_all must complete (not hang)")
        .expect("find_all should not error");
        let elapsed = started.elapsed();

        // With Initial: immediate broadcast, deadline at find_all
        // time + MULTI_SERVER_WINDOW (200 ms). The next 1-s tick
        // boundary after deadline triggers the empty-flush path.
        assert!(res.is_empty(), "no servers should be discovered");
        assert!(
            elapsed < Duration::from_secs(3),
            "must flush within a few ticks; took {elapsed:?}"
        );
    }

    /// The earliest reply window still open is the next to end; a window
    /// whose search has ended no longer counts.
    #[test]
    fn the_next_window_end_skips_ended_searches() {
        fn multi() -> Pending {
            Pending {
                pv_name: "PV".into(),
                responder: Responder::Multi {
                    responder: oneshot::channel().0,
                    accumulated: Vec::new(),
                    deadline: None,
                },
                n_search: 0,
                bucket: None,
            }
        }
        let mut pending: HashMap<u32, Pending> = [(1, multi()), (2, multi())].into();
        let mut windows = ReplyWindows::default();
        let t0 = Instant::now();
        let t1 = deadline_after(t0, Duration::from_millis(50));
        windows.open(1, &mut pending.get_mut(&1).unwrap().responder, t0);
        windows.open(2, &mut pending.get_mut(&2).unwrap().responder, t1);
        windows.open(1, &mut pending.get_mut(&1).unwrap().responder, t1);
        assert_eq!(
            windows.next_end(&pending),
            Some(deadline_after(t0, MULTI_SERVER_WINDOW))
        );
        pending.remove(&1);
        assert_eq!(
            windows.next_end(&pending),
            Some(deadline_after(t1, MULTI_SERVER_WINDOW))
        );
        pending.remove(&2);
        assert_eq!(windows.next_end(&pending), None);
    }

    /// End-to-end Reconnect bucket-fire test. Boots a real
    /// `SearchEngine`, binds a sniffer socket on localhost as the
    /// only broadcast destination, submits a `Find(Reconnect)`, and
    /// asserts that a SEARCH packet for the right PV name lands on
    /// the sniffer within ~1.1 s — i.e. the next tick after `Find`
    /// arrival, mirroring pvxs `Channel::disconnect` recovery
    /// timing.
    // `tokio::test` for the flavor, not for the transport: the engine binds a
    // `SearchUdpSocket` on either backend. What is `tokio_backend` is the
    // sniffer this test reads the wire through — `AsyncUdpV4` — so the test
    // leaves the exec-backend suite and the file's census marker does not
    // vouch for it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn reconnect_search_broadcasts_within_one_tick() {
        #[cfg(tokio_backend)]
        use epics_base_rs::net::AsyncUdpV4;
        use std::net::Ipv4Addr;

        // Suppress real broadcast targets so the only destination
        // is our sniffer below.
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }

        step_the_paused_clock();

        // Sniffer on loopback ephemeral. The engine will be told
        // about it via `extra_targets`.
        let sniffer = AsyncUdpV4::bind_single(
            Ipv4Addr::LOCALHOST,
            0,
            epics_base_rs::net::PortUse::Exclusive,
            false,
        )
        .expect("bind sniffer");
        let sniffer_addr = sniffer
            .local_addrs()
            .first()
            .copied()
            .expect("sniffer local_addr");

        let engine = SearchEngine::spawn(&crate::test_reactor(), vec![sniffer_addr], Vec::new())
            .await
            .expect("spawn engine");

        // Issue a Reconnect find. The engine places it in
        // `current_bucket`; the next 1-Hz tick fires the broadcast.
        // We poll the sniffer until a packet shows up. Cap the
        // wait at 3 s — pvxs-equivalent timing is ≤ 1.1 s; the
        // extra ~2 s is jitter slack so the test isn't flaky on a
        // loaded CI runner.
        let pv = "TEST:RECONNECT:PV";
        let started = tokio::time::Instant::now();
        let find_handle = tokio::spawn({
            let engine = engine.clone();
            let pv = pv.to_string();
            async move { engine.find(&pv, SearchReason::Reconnect).await }
        });

        let mut buf = vec![0u8; 4096];
        let recv_result = tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                let (n, _from) = sniffer.recv_from(&mut buf).await?;
                // The CMD_SEARCH frame includes the PV name as a
                // C-string somewhere in the payload. We don't need
                // a full decoder for this test — substring match
                // is conclusive enough since random ephemeral UDP
                // traffic on loopback isn't going to spell out
                // our chosen PV name by accident.
                if buf[..n].windows(pv.len()).any(|w| w == pv.as_bytes()) {
                    return Ok::<usize, std::io::Error>(n);
                }
                // Not our packet (unlikely on isolated loopback
                // sniffer, but defensive). Loop back and read
                // again.
            }
        })
        .await;

        let elapsed = started.elapsed();
        find_handle.abort();

        let n = recv_result
            .expect("Reconnect SEARCH must arrive within 3 s")
            .expect("recv_from must not error");
        assert!(
            n > 0,
            "received an empty datagram — Reconnect SEARCH path is broken"
        );
        // 2.5 s gives a loaded CI runner ~1.5 s of slack on top of
        // the ≤ 1.1 s pvxs-parity target.
        assert!(
            elapsed < Duration::from_millis(2500),
            "Reconnect should broadcast within ~1.1 s (one tick); \
             took {elapsed:?}"
        );
    }

    /// The engine's `find(Reconnect)` future must NOT resolve early
    /// when no server is responding. It must stay pending until
    /// either (a) a SEARCH_RESPONSE arrives, (b) the caller drops
    /// the future.
    // `tokio::test` for the flavor, not for the transport: the engine binds a
    // `SearchUdpSocket` on either backend, and this runs in the exec-backend
    // suite (counted by the file's census marker).
    #[tokio::test(flavor = "current_thread")]
    async fn reconnect_find_does_not_complete_without_response() {
        // Suppress real broadcast so no actual SEARCH leaves the
        // process to potentially get answered by some other PVA
        // server on the LAN.
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }

        let engine = SearchEngine::spawn(&crate::test_reactor(), Vec::new(), Vec::new())
            .await
            .expect("spawn engine");

        // Race the find against a 1.5 s sleep. The bucket fire is
        // expected at ~1 s (one tick after the Find lands), but no
        // server replies, so the find() future should still be
        // pending after the bucket fire. 1.5 s > 1.1 s ensures the
        // bucket has fired (so we know the test isn't passing for
        // the wrong reason — i.e. the engine never even got to
        // process the Find). After the sleep wins, we drop the
        // find future.
        let timed_out = tokio::select! {
            biased;
            _ = engine.find("MISSING:RECONNECT:PV", SearchReason::Reconnect) => false,
            _ = tokio::time::sleep(Duration::from_millis(1500)) => true,
        };
        assert!(
            timed_out,
            "Reconnect find() resolved early (no server is responding); \
             a caller-side timeout has been reintroduced — see \
             channel.rs::ensure_active. find() must stay pending until \
             SEARCH_RESPONSE arrives or the caller drops the future."
        );
    }

    /// Smoothing boundary cases — pvxs's threshold is strictly
    /// `delta > 100`. Tests one entry below (delta=100, stays in
    /// `next`) and one above (delta=101, defers to `nextnext`).
    /// Catches the easy-to-introduce off-by-one (`>= 100`).
    #[test]
    fn cascade_smoothing_boundary_at_delta_100() {
        let current = 5;
        let attempt = 1; // → next = 6, nextnext = 7

        // delta = 100 (100 vs 0): NOT enough to trigger.
        let exactly_100 = |idx: usize| match idx {
            6 => 100,
            _ => 0,
        };
        assert_eq!(
            cascade_smoothed_next(current, attempt, exactly_100),
            6,
            "delta == 100 must NOT trigger smoothing (strict > 100)"
        );

        // delta = 101: triggers.
        let just_over_100 = |idx: usize| match idx {
            6 => 101,
            _ => 0,
        };
        assert_eq!(
            cascade_smoothed_next(current, attempt, just_over_100),
            7,
            "delta == 101 must trigger smoothing"
        );
    }

    /// `HurryUp` (and equivalently `BeaconObserved` for fresh GUID)
    /// must:
    ///   1. Switch the engine into 200 ms fast-tick cadence.
    ///   2. Reset all pending searches' attempt counters so the
    ///      kicked retries cascade from the 1-bucket forward push.
    ///   3. Make the next SEARCH for an existing pending fire
    ///      within ~250 ms (one fast tick), not the next 1 s tick.
    ///
    /// We observe the BEHAVIOUR (SEARCH packet timing on a sniffer),
    /// not internal state, because internal fields aren't part of
    /// the engine's public contract.
    // `tokio::test` for the flavor, not for the transport: the engine binds a
    // `SearchUdpSocket` on either backend. What is `tokio_backend` is the
    // sniffer this test reads the wire through — `AsyncUdpV4` — so the test
    // leaves the exec-backend suite and the file's census marker does not
    // vouch for it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn hurry_up_kicks_pending_searches_at_fast_tick_cadence() {
        #[cfg(tokio_backend)]
        use epics_base_rs::net::AsyncUdpV4;
        use std::net::Ipv4Addr;

        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }

        step_the_paused_clock();
        // See `quiet_beacon_port`: on 5076 a stranger's BEACON can spend
        // this test's poke before `hurry_up()` asks for it.
        let beacon = quiet_beacon_port();
        // SAFETY: no other thread of the child reads the environment.
        unsafe {
            own_process::set_in_own_process("EPICS_PVA_BROADCAST_PORT", beacon.port.to_string())
        };
        let sniffer = AsyncUdpV4::bind_single(
            Ipv4Addr::LOCALHOST,
            0,
            epics_base_rs::net::PortUse::Exclusive,
            false,
        )
        .expect("bind sniffer");
        let sniffer_addr = sniffer
            .local_addrs()
            .first()
            .copied()
            .expect("sniffer local_addr");

        let engine = SearchEngine::spawn(&crate::test_reactor(), vec![sniffer_addr], Vec::new())
            .await
            .expect("spawn engine");
        let pv = "TEST:HURRYUP:PV";

        // Submit Reconnect find — placed at current_bucket, will
        // fire at next 1 s tick.
        let _find_handle = tokio::spawn({
            let engine = engine.clone();
            let pv = pv.to_string();
            async move { engine.find(&pv, SearchReason::Reconnect).await }
        });

        // Drain the FIRST SEARCH (the one fired by the normal
        // 1-Hz tick after Find arrives). This puts the search
        // into `attempt=1` state, parked in some retry bucket.
        let mut buf = vec![0u8; 4096];
        tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                let (n, _) = sniffer.recv_from(&mut buf).await.expect("first recv");
                if buf[..n].windows(pv.len()).any(|w| w == pv.as_bytes()) {
                    return;
                }
            }
        })
        .await
        .expect("first SEARCH must arrive");

        // Now hit HurryUp. This switches to 200 ms cadence and
        // resets attempt — the kicked retry should fire on the
        // FAST tick, not the slow 1 s tick.
        engine.hurry_up().await;
        let started = tokio::time::Instant::now();

        // Look for the SECOND SEARCH packet for the same PV.
        // Bound at 1 s — much shorter than the slow 1 s tick that
        // would be next without fast-tick mode. (We just consumed
        // the slow tick's broadcast above; the next slow tick is
        // ~1 s away. If HurryUp doesn't activate fast-tick, this
        // test fails.)
        let elapsed = tokio::time::timeout(Duration::from_secs(1), async {
            loop {
                let (n, _) = sniffer.recv_from(&mut buf).await.expect("second recv");
                if buf[..n].windows(pv.len()).any(|w| w == pv.as_bytes()) {
                    return started.elapsed();
                }
            }
        })
        .await
        .expect("HurryUp-kicked SEARCH must arrive within 1 s");

        // A fast tick (200 ms) plus jitter is well under 700 ms even on a
        // loaded CI runner; a slow tick takes ~1 s.
        assert!(
            elapsed < Duration::from_millis(700),
            "HurryUp should fire next SEARCH within one fast tick (~200 ms); \
             took {elapsed:?}"
        );
    }

    /// End-to-end retry escalation timing test. Verifies that the
    /// production engine loop reproduces pvxs's `nSearch+1`
    /// pattern at the actual scheduler level — unit tests of
    /// `cascade_smoothed_next` cover the formula in isolation, but
    /// only this test catches an accumulator drift between the
    /// pure fn and the live `current_bucket`-advancing tick loop.
    ///
    /// Expected SEARCH arrival times (relative to find submission):
    ///   #1 at ~1 s   (first tick after Find lands)
    ///   #2 at ~2 s   (idx+1, +1 cycle)
    ///   #3 at ~4 s   (idx+(1+2)=idx+3, +2 cycles)
    ///
    /// Slack: ±500 ms per gap to absorb scheduler / mio jitter on
    /// loaded CI. Total runtime ~4 s.
    // `tokio::test` for the flavor, not for the transport: the engine binds a
    // `SearchUdpSocket` on either backend. What is `tokio_backend` is the
    // sniffer this test reads the wire through — `AsyncUdpV4` — so the test
    // leaves the exec-backend suite and the file's census marker does not
    // vouch for it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn retry_escalation_pvxs_pattern() {
        #[cfg(tokio_backend)]
        use epics_base_rs::net::AsyncUdpV4;
        use std::net::Ipv4Addr;

        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }

        step_the_paused_clock();
        // See `quiet_beacon_port`: on 5076 a stranger's BEACON can put the
        // engine on the 200 ms cadence and collapse the gaps measured here.
        let beacon = quiet_beacon_port();
        // SAFETY: no other thread of the child reads the environment.
        unsafe {
            own_process::set_in_own_process("EPICS_PVA_BROADCAST_PORT", beacon.port.to_string())
        };
        let sniffer = AsyncUdpV4::bind_single(
            Ipv4Addr::LOCALHOST,
            0,
            epics_base_rs::net::PortUse::Exclusive,
            false,
        )
        .expect("bind sniffer");
        let sniffer_addr = sniffer
            .local_addrs()
            .first()
            .copied()
            .expect("sniffer addr");
        let engine = SearchEngine::spawn(&crate::test_reactor(), vec![sniffer_addr], Vec::new())
            .await
            .expect("spawn");

        let pv = "ESCALATION:PVA";
        let started = tokio::time::Instant::now();
        let _find_handle = tokio::spawn({
            let engine = engine.clone();
            let pv = pv.to_string();
            async move { engine.find(&pv, SearchReason::Reconnect).await }
        });

        let mut buf = vec![0u8; 4096];
        let mut packet_times = Vec::new();
        for i in 0..3 {
            let t = tokio::time::timeout(Duration::from_secs(8), async {
                loop {
                    let (n, _) = sniffer.recv_from(&mut buf).await.expect("recv");
                    if buf[..n].windows(pv.len()).any(|w| w == pv.as_bytes()) {
                        return started.elapsed();
                    }
                }
            })
            .await
            .unwrap_or_else(|_| panic!("SEARCH #{} did not arrive within 8 s", i + 1));
            packet_times.push(t);
        }

        // Gap assertions. T#1 at ~1 s; T#2 at ~T#1+1 s; T#3 at ~T#2+2 s.
        assert!(
            packet_times[0] < Duration::from_millis(1500),
            "first SEARCH should arrive ~1 s after Find; got {:?}",
            packet_times[0]
        );
        let gap_12 = packet_times[1].saturating_sub(packet_times[0]);
        let gap_23 = packet_times[2].saturating_sub(packet_times[1]);
        assert!(
            (700..=1500).contains(&(gap_12.as_millis() as u64)),
            "gap #1→#2 should be ~1 s (nSearch=1); got {gap_12:?}. \
             Production retry escalation may have regressed."
        );
        assert!(
            (1500..=2700).contains(&(gap_23.as_millis() as u64)),
            "gap #2→#3 should be ~2 s (nSearch=2); got {gap_23:?}. \
             Production retry escalation may have regressed."
        );
    }

    /// pvxs `tickSearch(SearchKind::initial)` (src/client.cpp:1053-1063,
    /// 1146-1148) moves a new channel into `searchBuckets[currentBucket]`
    /// with `nSearch` still 0, and the search timer first fires one
    /// `bucketInterval` after start (src/client.cpp:658). So the retries
    /// after the initial SEARCH come at that first tick, then 1 s and 2 s
    /// apart.
    // `tokio_backend` for the `AsyncUdpV4` sniffer, as above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn initial_search_retries_pvxs_pattern() {
        #[cfg(tokio_backend)]
        use epics_base_rs::net::AsyncUdpV4;
        use std::net::Ipv4Addr;

        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }

        step_the_paused_clock();
        let beacon = quiet_beacon_port();
        // SAFETY: no other thread of the child reads the environment.
        unsafe {
            own_process::set_in_own_process("EPICS_PVA_BROADCAST_PORT", beacon.port.to_string())
        };
        let sniffer = AsyncUdpV4::bind_single(
            Ipv4Addr::LOCALHOST,
            0,
            epics_base_rs::net::PortUse::Exclusive,
            false,
        )
        .expect("bind sniffer");
        let sniffer_addr = sniffer
            .local_addrs()
            .first()
            .copied()
            .expect("sniffer addr");
        let engine = SearchEngine::spawn(&crate::test_reactor(), vec![sniffer_addr], Vec::new())
            .await
            .expect("spawn");

        let pv = "INITIAL:ESCALATION:PVA";
        let started = tokio::time::Instant::now();
        let _find_handle = tokio::spawn({
            let engine = engine.clone();
            let pv = pv.to_string();
            async move { engine.find(&pv, SearchReason::Initial).await }
        });

        let mut buf = vec![0u8; 4096];
        let mut t = Vec::new();
        for i in 0..4 {
            let at = tokio::time::timeout(Duration::from_secs(8), async {
                loop {
                    let (n, _) = sniffer.recv_from(&mut buf).await.expect("recv");
                    if buf[..n].windows(pv.len()).any(|w| w == pv.as_bytes()) {
                        return started.elapsed();
                    }
                }
            })
            .await
            .unwrap_or_else(|_| panic!("SEARCH #{} did not arrive within 8 s", i + 1));
            t.push(at);
        }

        assert!(
            t[0] < Duration::from_millis(300),
            "initial SEARCH should leave after the 10 ms window; got {:?}",
            t[0]
        );
        assert!(
            t[1] < Duration::from_millis(1500),
            "first retry should come at the engine's first tick, 1 s after start; got {:?}",
            t[1]
        );
        let gap_23 = t[2].saturating_sub(t[1]);
        let gap_34 = t[3].saturating_sub(t[2]);
        assert!(
            (700..=1500).contains(&(gap_23.as_millis() as u64)),
            "gap #2→#3 should be ~1 s (nSearch=1); got {gap_23:?}"
        );
        assert!(
            (1500..=2700).contains(&(gap_34.as_millis() as u64)),
            "gap #3→#4 should be ~2 s (nSearch=2); got {gap_34:?}"
        );
    }

    /// pvxs `tickSearchS` (src/client.cpp:1248-1268) re-arms every poked tick
    /// at `bucketIntervalFast`, the revolution's last one included, so a
    /// search the poke requeued comes round again on the first unpoked tick,
    /// 30 × 200 ms = 6 s after the poke.
    // `tokio_backend` for the `AsyncUdpV4` sniffer, as above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn poked_search_comes_round_one_revolution_after_the_poke() {
        #[cfg(tokio_backend)]
        use epics_base_rs::net::AsyncUdpV4;
        use std::net::Ipv4Addr;

        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }

        step_the_paused_clock();
        let beacon = quiet_beacon_port();
        // SAFETY: no other thread of the child reads the environment.
        unsafe {
            own_process::set_in_own_process("EPICS_PVA_BROADCAST_PORT", beacon.port.to_string())
        };
        let sniffer = AsyncUdpV4::bind_single(
            Ipv4Addr::LOCALHOST,
            0,
            epics_base_rs::net::PortUse::Exclusive,
            false,
        )
        .expect("bind sniffer");
        let sniffer_addr = sniffer
            .local_addrs()
            .first()
            .copied()
            .expect("sniffer addr");
        let engine = SearchEngine::spawn(&crate::test_reactor(), vec![sniffer_addr], Vec::new())
            .await
            .expect("spawn");

        let pv = "POKED:REVOLUTION:PVA";
        let _find_handle = tokio::spawn({
            let engine = engine.clone();
            let pv = pv.to_string();
            async move { engine.find(&pv, SearchReason::Initial).await }
        });

        let mut buf = vec![0u8; 4096];
        let mut next_search = async |within: Duration| {
            tokio::time::timeout(within, async {
                loop {
                    let (n, _) = sniffer.recv_from(&mut buf).await.expect("recv");
                    if buf[..n].windows(pv.len()).any(|w| w == pv.as_bytes()) {
                        return tokio::time::Instant::now();
                    }
                }
            })
            .await
        };
        next_search(Duration::from_secs(1))
            .await
            .expect("initial SEARCH must arrive");

        // The initial flush left the search in the current bucket, which the
        // granted poke's immediate tick sends and requeues in place.
        engine.hurry_up().await;
        let poked_at = tokio::time::Instant::now();
        let second = next_search(Duration::from_secs(1))
            .await
            .expect("the poked tick must send the search");
        assert!(
            second - poked_at < Duration::from_millis(150),
            "the poke's immediate tick should send the search; took {:?}",
            second - poked_at
        );
        let third = next_search(Duration::from_secs(8))
            .await
            .expect("the search must come round after the revolution");
        assert!(
            (5600..=6400).contains(&((third - poked_at).as_millis() as u64)),
            "the search should come round 30 fast ticks (~6 s) after the poke; took {:?}",
            third - poked_at
        );
    }

    /// Client SEARCH must reach a v6 server. Sets up a v6-bound PVA
    /// server, spawns a SearchEngine with the server's v6 UDP address in
    /// `extra_targets`, and verifies `find()` resolves to the server's
    /// TCP endpoint through the v6 send path and the v6 recv arm.
    // Gated to `tokio_backend` because this arm drives a whole PVA *server*
    // over the reactor, not because the client's v6 socket is unavailable:
    // `SearchUdpSocketV6` binds on both backends. The exec arm's v6 socket
    // is covered at the primitive instead, by `search_udp`'s own tests.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn client_search_resolves_over_ipv6() {
        use crate::nt::typed::TypedNT;
        use crate::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
        use std::net::Ipv6Addr;

        // Suppress NIC broadcast so accidental v4 traffic to a sibling
        // pva-rs server on this host can't resolve the PV name.
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }

        let pv = SharedPV::new();
        pv.open(f64::descriptor(), f64::to_pv_field(&2.5)).unwrap();
        let source = Arc::new(SharedSource::new());
        source.add("V6:SEARCH:PV", pv);

        // Ask for an ephemeral search port and read the number back off the
        // running server: the v6 collector claims `[::]:udp_port` from the
        // same stamped config, so the probe this replaces was handing both
        // listeners a number it had already released.
        let config = PvaServerConfig {
            tcp_port: 0,
            udp_port: 0,
            bind_ip: IpAddr::V6(Ipv6Addr::LOCALHOST),
            auto_beacon: false,
            beacon_destinations: Vec::new(),
            interfaces: ["127.0.0.1", "[::1]"]
                .map(|t| crate::config::Endpoint::parse(t, 0).unwrap())
                .to_vec(),
            ..Default::default()
        };
        let server = PvaServer::start(source, config).expect("test server must start");
        let server_tcp_port = server.report().tcp_port;
        let udp_port = server.report().udp_port;
        tokio::time::sleep(Duration::from_millis(50)).await;
        assert!(
            server.report().udp_v6_alive,
            "udp_v6 responder must be alive"
        );

        let v6_target = SocketAddr::V6(std::net::SocketAddrV6::new(
            Ipv6Addr::LOCALHOST,
            udp_port,
            0,
            0,
        ));
        let engine = SearchEngine::spawn(&crate::test_reactor(), vec![v6_target], Vec::new())
            .await
            .expect("spawn engine");

        let resolved = tokio::time::timeout(
            Duration::from_secs(5),
            engine.find("V6:SEARCH:PV", SearchReason::Initial),
        )
        .await
        .expect("SEARCH over IPv6 timed out")
        .expect("SEARCH must resolve over IPv6");

        assert_eq!(
            resolved.server.port(),
            server_tcp_port,
            "resolved TCP port must match v6 server's listener"
        );
        assert!(
            matches!(resolved.server.ip(), IpAddr::V6(_)),
            "resolved server address must be IPv6; got {resolved:?}"
        );
        drop(server);
    }

    /// Client half:
    /// the v6 SEARCH frame must advertise the v6 search socket's own port
    /// — the port it actually receives SEARCH_RESPONSE on — not the v4
    /// search socket's port. A pvxs-compatible server honours the
    /// advertised `response_port` (`udp_collector.cpp:380 setPort`), so
    /// advertising the wrong (v4) port routes the reply to a port nothing
    /// listens on over IPv6.
    ///
    /// The test captures the discover SEARCH the engine emits to a v6
    /// target: the datagram's source port is the engine's live v6 socket
    /// port, and the advertised `response_port` inside the frame must
    /// equal it.
    // Gated to `tokio_backend` because this arm drives a whole PVA *server*
    // over the reactor, not because the client's v6 socket is unavailable:
    // `SearchUdpSocketV6` binds on both backends. The exec arm's v6 socket
    // is covered at the primitive instead, by `search_udp`'s own tests.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn v6_search_advertises_v6_socket_port() {
        use std::net::{Ipv6Addr, SocketAddrV6};

        // No auto broadcast / no addr-list: the engine sends only to our
        // explicit v6 sniffer target.
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }

        // v6 sniffer the engine will broadcast its discover SEARCH to.
        let sniffer = tokio::net::UdpSocket::bind("[::1]:0")
            .await
            .expect("bind v6 sniffer");
        let sniffer_port = sniffer.local_addr().expect("sniffer addr").port();
        let v6_target = SocketAddr::V6(SocketAddrV6::new(Ipv6Addr::LOCALHOST, sniffer_port, 0, 0));

        let engine = SearchEngine::spawn(&crate::test_reactor(), vec![v6_target], Vec::new())
            .await
            .expect("spawn engine");

        // DiscoverPing fires one discover SEARCH immediately to every
        // target (no initial-search coalescing window to wait out).
        engine.ping_all().await;

        let mut buf = vec![0u8; 1024];
        let (n, src) = tokio::time::timeout(Duration::from_secs(5), sniffer.recv_from(&mut buf))
            .await
            .expect("v6 discover SEARCH did not arrive (is IPv6 loopback available?)")
            .expect("recv_from");

        // The datagram's source port IS the engine's live v6 search socket
        // port — the port it will receive SEARCH_RESPONSE on.
        let v6_socket_port = match src {
            SocketAddr::V6(v6) => v6.port(),
            other => panic!("v6 sniffer received non-v6 source {other}"),
        };

        // Decode the advertised `response_port`. `run_engine` builds
        // little-endian frames: 8-byte PVA header + payload {seq(4) +
        // flags(1) + reserved(3) + reply addr(16) + response_port(2) + …},
        // so the port sits at frame offset 8+4+1+3+16 = 32.
        assert!(n >= 34, "discover SEARCH too short to hold response_port");
        let advertised = u16::from_le_bytes([buf[32], buf[33]]);

        assert_eq!(
            advertised, v6_socket_port,
            "v6 SEARCH must advertise its own v6 socket port ({v6_socket_port}), \
             not a different (v4) port ({advertised})"
        );

        drop(engine);
    }

    /// A leased number free on `[::]`, where the beacon socket binds it.
    #[cfg(tokio_backend)]
    fn lease_v6_beacon_port() -> named_port::HeldPort {
        use socket2::{Domain, Protocol, Socket, Type};
        use std::net::{Ipv6Addr, SocketAddrV6};
        named_port::on_a_named_port_from(named_port::HeldPort::udp, |port| {
            let s = Socket::new(Domain::IPV6, Type::DGRAM, Some(Protocol::UDP)).expect("UDP6");
            s.set_only_v6(true).expect("IPV6_V6ONLY");
            s.bind(&SocketAddrV6::new(Ipv6Addr::UNSPECIFIED, port, 0, 0).into())
                .map_err(|e| assert!(epics_base_rs::net::port_held(&e), "probe [::]:{port}: {e}"))
                .ok()
        })
        .0
    }

    /// End to end: spawn a SearchEngine and emit
    /// a synthetic v6 beacon to its v6 beacon socket. The engine's
    /// recv arm decodes the beacon, the BeaconTracker observes the
    /// (server_addr, guid) pair, and `beacon_guid_for(addr)` returns
    /// the GUID we sent. Guards the full recv-decode-track chain.
    // Gated to `tokio_backend` because this arm drives a whole PVA *server*
    // over the reactor, not because the client's v6 socket is unavailable:
    // `SearchUdpSocketV6` binds on both backends. The exec arm's v6 socket
    // is covered at the primitive instead, by `search_udp`'s own tests.
    #[cfg(tokio_backend)]
    #[test]
    fn v6_beacon_arriving_at_engine_is_observed_by_tracker() {
        use crate::proto::{ByteOrder, Command, PvaHeader, WriteExt};
        use std::net::Ipv6Addr;

        // Suppress v4 search destinations so the engine's broadcast
        // loop has nothing useful to fire.
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }

        // The engine's v6 beacon socket and our sender both target this
        // port, named before the runtime starts any thread.
        let lease = lease_v6_beacon_port();
        let port = lease.port;
        // SAFETY: the only other thread is libtest's, waiting for this test.
        unsafe { own_process::set_in_own_process("EPICS_PVA_BROADCAST_PORT", port.to_string()) };
        tokio::runtime::Builder::new_multi_thread()
            .worker_threads(4)
            .enable_all()
            .build()
            .expect("test runtime")
            .block_on(async move {
                let engine = SearchEngine::spawn(&crate::test_reactor(), Vec::new(), Vec::new())
                    .await
                    .expect("spawn engine");
                // Give the engine a moment to bind sockets and enter its
                // select loop.
                tokio::time::sleep(Duration::from_millis(50)).await;

                // Hand-roll a beacon frame: PVA header + 12B GUID + flags +
                // seq + change_count + 16B server addr (IPv4-mapped ::FFFF:0)
                // + tcp_port + protocol("tcp") + 0xFF status marker.
                let guid: [u8; 12] = [0x42; 12];
                let tcp_port: u16 = 5099;
                let order = ByteOrder::Little;
                let mut payload = Vec::new();
                payload.extend_from_slice(&guid);
                payload.put_u8(0); // flags
                payload.put_u8(7); // seq
                payload.put_u16(0, order); // change_count
                // 16-byte server addr = ::FFFF:0.0.0.0 (unspecified)
                payload.extend_from_slice(&[0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xFF, 0xFF, 0, 0, 0, 0]);
                payload.put_u16(tcp_port, order);
                // protocol string "tcp" (size-prefixed)
                crate::proto::encode_string_into("tcp", order, &mut payload);
                payload.put_u8(0xFF); // null serverStatus marker
                let header = PvaHeader::application(
                    true,
                    order,
                    Command::Beacon.code(),
                    payload.len() as u32,
                );
                let mut frame = Vec::new();
                header.write_into(&mut frame);
                frame.extend_from_slice(&payload);

                // Send the beacon from an ephemeral v6 socket to the
                // engine's listener on `[::1]:port`.
                let tx = tokio::net::UdpSocket::bind("[::1]:0")
                    .await
                    .expect("tx bind");
                let dest =
                    SocketAddr::V6(std::net::SocketAddrV6::new(Ipv6Addr::LOCALHOST, port, 0, 0));

                // Poll the tracker for up to ~2s — the engine processes the
                // beacon asynchronously. The tracker keys on the resolved
                // server addr (peer IP + advertised tcp_port). For an
                // unspecified wire address with a loopback peer, rewriter
                // logic resolves to `[::1]:tcp_port`.
                let resolved_server = SocketAddr::V6(std::net::SocketAddrV6::new(
                    Ipv6Addr::LOCALHOST,
                    tcp_port,
                    0,
                    0,
                ));
                // Re-transmit the beacon on every poll iteration instead of once up
                // front. A single UDP datagram over the v6 loopback is not
                // guaranteed to arrive: CI runners drop occasional v6 loopback
                // packets even when bind + multicast-group-join succeed (the sibling
                // v6_beacon_socket_binds_and_joins_default_group test passes on the
                // same runner where a one-shot send here timed out). Periodic re-send
                // mirrors the real PVA beacon cadence and makes the recv-decode-track
                // chain this test guards deterministic without masking a recv bug —
                // if the v6 arm were broken, no number of re-sends would be observed.
                let deadline =
                    epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(2));
                let found_guid = loop {
                    tx.send_to(&frame, dest).await.expect("send beacon");
                    if let Some(g) = engine.beacon_guid_for(resolved_server) {
                        break Some(g);
                    }
                    if std::time::Instant::now() >= deadline {
                        break None;
                    }
                    tokio::time::sleep(Duration::from_millis(20)).await;
                };

                let observed = found_guid.expect(
                    "BeaconTracker must observe a beacon arriving on the v6 beacon socket; \
                 v6 recv arm in run_engine may be broken",
                );
                assert_eq!(observed, guid, "tracker must record the exact GUID");
            });
    }

    /// A mock TCP name server: performs the full PVA handshake
    /// (SET_BYTE_ORDER → CONNECTION_VALIDATION → CONNECTION_VALIDATED) on the
    /// first accepted connection, then answers the first SEARCH frame with a
    /// SEARCH_RESPONSE carrying the matching search_id and `ns_addr`'s port.
    ///
    /// Shared by every test that needs a name server to resolve against, so
    /// the handshake byte layout is written once. The caller owns the returned
    /// handle and is expected to `abort()` it.
    // Every caller is a gated TCP-name-server test, so it carries the same
    // predicate — otherwise dead code on the exec backend.
    #[cfg(tokio_backend)]
    fn spawn_mock_name_server(
        ns_listener: tokio::net::TcpListener,
        ns_addr: SocketAddr,
    ) -> tokio::task::JoinHandle<()> {
        spawn_mock_name_server_watch(ns_listener, ns_addr, None)
    }

    /// [`spawn_mock_name_server`] plus a one-shot that fires on the first
    /// **application** CMD_ECHO the client sends — the heartbeat a pvxs
    /// `Connection` puts on every circuit, name-server ones included
    /// (clientconn.cpp:160-165, 494).
    // Same predicate as its wrapper: every caller is a gated
    // TCP-name-server test — otherwise dead code on the exec backend.
    #[cfg(tokio_backend)]
    fn spawn_mock_name_server_watch(
        ns_listener: tokio::net::TcpListener,
        ns_addr: SocketAddr,
        mut echo_tx: Option<oneshot::Sender<()>>,
    ) -> tokio::task::JoinHandle<()> {
        use std::io::Cursor as IoCursor;

        tokio::spawn(async move {
            let (mut stream, _peer) = ns_listener.accept().await.expect("mock NS: accept");
            let order = ByteOrder::Little;

            // ── Step 1: SET_BYTE_ORDER ─────────────────────────────────────────
            {
                let mut buf = Vec::with_capacity(PvaHeader::SIZE);
                PvaHeader::control(true, order, ControlCommand::SetByteOrder.code(), 0)
                    .write_into(&mut buf);
                stream.write_all(&buf).await.expect("mock NS: write SBO");
            }

            // ── Step 2: CONNECTION_VALIDATION request (server→client) ──────────
            {
                let mut payload = Vec::new();
                payload.put_u32(0x10000, order); // buffer_size (match pvxs 0x10000)
                payload.put_u16(32_767, order); // registry_size
                payload.push(1u8); // auth_methods count (size-encoded, 1 < 254)
                encode_string_into("anonymous", order, &mut payload);
                let h = PvaHeader::application(
                    true,
                    order,
                    Command::ConnectionValidation.code(),
                    payload.len() as u32,
                );
                let mut frame = Vec::new();
                h.write_into(&mut frame);
                frame.extend_from_slice(&payload);
                stream
                    .write_all(&frame)
                    .await
                    .expect("mock NS: write val req");
            }

            // ── Step 3: drain client CONNECTION_VALIDATION reply ───────────────
            {
                let mut buf = Vec::<u8>::new();
                let mut tmp = [0u8; 4096];
                'drain_val: loop {
                    let n = stream
                        .read(&mut tmp)
                        .await
                        .expect("mock NS: read val reply");
                    assert!(n > 0, "mock NS: client closed before validation");
                    buf.extend_from_slice(&tmp[..n]);
                    let mut pos = 0usize;
                    while buf.len().saturating_sub(pos) >= PvaHeader::SIZE {
                        let Ok(hdr) = PvaHeader::decode(&mut IoCursor::new(&buf[pos..])) else {
                            break;
                        };
                        let frame_end = pos + PvaHeader::SIZE + hdr.payload_length as usize;
                        if buf.len() < frame_end {
                            break;
                        }
                        if !hdr.flags.is_control()
                            && hdr.command == Command::ConnectionValidation.code()
                        {
                            break 'drain_val;
                        }
                        pos = frame_end;
                    }
                }
            }

            // ── Step 4: CONNECTION_VALIDATED ───────────────────────────────────
            {
                // Status::OkNoMsg wire encoding = 0xFF (proto/status.rs:143-144).
                let payload = vec![0xFFu8];
                let h = PvaHeader::application(
                    true,
                    order,
                    Command::ConnectionValidated.code(),
                    payload.len() as u32,
                );
                let mut frame = Vec::new();
                h.write_into(&mut frame);
                frame.extend_from_slice(&payload);
                stream
                    .write_all(&frame)
                    .await
                    .expect("mock NS: write validated");
            }

            // ── Step 5: read SEARCH frames, reply with SEARCH_RESPONSE ─────────
            // SEARCH payload offsets (codec.rs:88-102, LE byte order):
            //   seq(4) + flags(1) + reserved(3) + addr(16) + port(2)
            //   + proto_count(1) + "tcp"(1+3) + ch_count(2) = 33 bytes
            //   → search_id at payload[33..37].
            let mut buf = Vec::<u8>::new();
            let mut tmp = [0u8; 4096];
            let mut responded = false;
            loop {
                let n = stream.read(&mut tmp).await.unwrap_or(0);
                if n == 0 {
                    break;
                }
                buf.extend_from_slice(&tmp[..n]);
                let mut pos = 0usize;
                while buf.len().saturating_sub(pos) >= PvaHeader::SIZE {
                    let Ok(hdr) = PvaHeader::decode(&mut IoCursor::new(&buf[pos..])) else {
                        break;
                    };
                    let frame_end = pos + PvaHeader::SIZE + hdr.payload_length as usize;
                    if buf.len() < frame_end {
                        break;
                    }
                    if !hdr.flags.is_control() && hdr.command == Command::Echo.code() {
                        if let Some(tx) = echo_tx.take() {
                            let _ = tx.send(());
                        }
                    }
                    if !hdr.flags.is_control()
                        && hdr.command == Command::Search.code()
                        && !responded
                    {
                        let pl = &buf[pos + PvaHeader::SIZE..frame_end];
                        if pl.len() >= 37 {
                            let search_id = u32::from_le_bytes(pl[33..37].try_into().unwrap());
                            let guid = [0x42u8; 12];
                            let resp = crate::server_native::search::build_search_response_proto(
                                guid,
                                0,
                                ns_addr.port(),
                                &[search_id],
                                order,
                                "tcp",
                            );
                            stream
                                .write_all(&resp)
                                .await
                                .expect("mock NS: write SEARCH_RESPONSE");
                            responded = true;
                        }
                    }
                    pos = frame_end;
                }
                buf.drain(..pos);
            }
        })
    }

    /// A name-server circuit must send the same heartbeat as any other
    /// connection, with no search traffic to carry it.
    ///
    /// pvxs builds the NS connection through `Connection::build()` and only
    /// flips `nameserver = true` afterwards (src/client.cpp:674-685), so it runs
    /// `clientconn.cpp:160-165`'s echo timer like a data connection. Ours was
    /// hand-rolled and silent: with every channel resolved it wrote nothing at
    /// all, and a pvxs server drops a client that has been silent for its
    /// `tcpTimeout`.
    ///
    /// Measured on the RTEMS stage-5 target against `softIocPVX`: the
    /// name-server connection died every ~40 s and was re-dialled 10 s later
    /// (host `ss -tn`, peer port walking 38346 → 59766 → 37802 → 44726), which
    /// on that target re-creates two blocking pump threads per cycle and
    /// leaves a ≥10 s hole in which no PV can be resolved.
    ///
    /// `EPICS_PVA_CONN_TMO=2` pulls the pvxs-derived echo period
    /// (`max(1, min(15, tcpTimeout*3/8))`) down to its 1 s floor so the
    /// assertion does not have to wait out the 15 s default.
    // Reactor-dependent: `interval`/`sleep` inside `ns_task` land on the
    // reactor-less callback pool on the exec backend. Gated out on the exec
    // backend.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn ns_circuit_echoes_like_an_ordinary_connection() {
        use tokio::net::TcpListener;

        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
            ("EPICS_PVA_CONN_TMO", "2"),
        ]) {
            return;
        }

        let ns_listener = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("mock NS listener bind");
        let ns_addr = ns_listener.local_addr().unwrap();

        let (echo_tx, echo_rx) = oneshot::channel();
        let ns_handle = spawn_mock_name_server_watch(ns_listener, ns_addr, Some(echo_tx));

        let engine = SearchEngine::spawn_name_servers_only(
            &crate::test_reactor(),
            vec![ns_addr],
            Default::default(),
            Default::default(),
            heartbeat_timeout(),
        )
        .await
        .expect("spawn name-servers-only engine");

        // No `find()` — the circuit is deliberately idle, which is exactly the
        // state the target sat in once both pvalink channels had resolved.
        let got_echo = tokio::time::timeout(Duration::from_secs(5), echo_rx).await;

        ns_handle.abort();
        drop(engine);

        got_echo
            .expect(
                "an idle name-server circuit must send an application CMD_ECHO \
                 within the pvxs-derived echo period; a silent one is closed by \
                 the server at its tcpTimeout",
            )
            .expect("mock NS dropped the echo notifier");
    }

    /// Shutdown: when the engine drops its `search_tx`, `ns_task` must
    /// terminate — not treat the closed channel like a disconnect and
    /// re-dial every `RECONNECT_INTERVAL` forever, which would leak one
    /// re-dialling task per configured name server for every dropped client.
    ///
    /// Exit is observed at the task's own boundary: `ns_task` holds the only
    /// `response_tx`, so `response_rx` yielding `None` *is* the task having
    /// returned. A looping task keeps the sender alive through its 10 s
    /// sleep, so the recv times out instead.
    // Reactor-dependent: `dial_pva`'s tokio arm and `sleep` inside `ns_task`
    // land on the reactor-less callback pool on the exec backend. Gated out
    // on the exec backend.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn ns_task_exits_when_the_engine_is_gone() {
        use tokio::net::TcpListener;

        let ns_listener = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("mock NS listener bind");
        let ns_addr = ns_listener.local_addr().unwrap();
        let _ns_handle = spawn_mock_name_server(ns_listener, ns_addr);

        let (search_tx, search_rx) = our_mpsc::channel::<Vec<u8>>(64);
        let (response_tx, mut response_rx) = our_mpsc::channel::<NsReply>(64);
        let (login_tx, mut login_rx) = our_mpsc::channel::<NsLogin>(1);
        let task = tokio::spawn(ns_task(
            ns_addr,
            search_rx,
            response_tx,
            login_tx,
            Arc::new(AtomicBool::new(false)),
            Arc::new(AtomicUsize::new(0)),
            NsConnParams {
                login: Arc::new(Login::own("", "")),
                tcp_timeout: PAST_THE_TEST,
                tls: None,
                taken: over_tcp(&[]),
            },
        ));

        let login = tokio::time::timeout(fact_budget::FACT_BUDGET, login_rx.recv())
            .await
            .expect("NS circuit must validate against the mock name server")
            .unwrap();
        login.owed.send(Vec::new()).unwrap();

        // The engine goes away.
        drop(search_tx);

        // The task must shut down for good, promptly (well under the 10 s
        // reconnect interval a mis-classified shutdown would sleep through).
        let end = tokio::time::timeout(Duration::from_secs(5), response_rx.recv()).await;
        assert!(
            matches!(end, Ok(None)),
            "ns_task must drop its response sender by returning; anything else \
             means it is still looping after the engine dropped the channel: {end:?}"
        );
        tokio::time::timeout(Duration::from_secs(2), task)
            .await
            .expect("ns_task future must complete")
            .expect("ns_task must not panic");
    }

    /// A name server that logs its client in once `log_in` is sent and passes
    /// on the names of each SEARCH. It answers none.
    #[cfg(tokio_backend)]
    struct HeldNameServer {
        addr: SocketAddr,
        log_in: oneshot::Sender<()>,
        asked: mpsc::UnboundedReceiver<Vec<String>>,
    }

    #[cfg(tokio_backend)]
    impl HeldNameServer {
        async fn start() -> Self {
            use crate::client_native::server_conn::tests::*;
            let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
            let addr = listener.local_addr().unwrap();
            let (log_in, held) = oneshot::channel();
            let (asked_tx, asked) = mpsc::unbounded_channel();
            tokio::spawn(async move {
                let (mut sock, _) = listener.accept().await.unwrap();
                held.await.unwrap();
                let methods = validation_request(&["anonymous"]);
                sock.write_all(&methods).await.unwrap();
                read_validation_reply(&mut sock).await;
                sock.write_all(&validated(&[0xFF])).await.unwrap();
                let mut buf = Vec::new();
                while sock.read_buf(&mut buf).await.is_ok_and(|n| n > 0) {
                    while let Ok(Some((_, n))) = try_parse_frame_role(&buf, PeerRole::Server) {
                        let frame: Vec<u8> = buf.drain(..n).collect();
                        let _ = searched(&frame).is_none_or(|names| asked_tx.send(names).is_ok());
                    }
                }
            });
            Self {
                addr,
                log_in,
                asked,
            }
        }
    }

    /// The names `frame` searches for, `None` for another frame.
    #[cfg(tokio_backend)]
    fn searched(frame: &[u8]) -> Option<Vec<String>> {
        let request = crate::server_native::search::parse_search_request(frame)?;
        Some(request.queries.iter().map(|(_, n)| n.to_string()).collect())
    }

    /// An engine that searches at `udp` and on `name_servers`.
    #[cfg(tokio_backend)]
    async fn engine_asking(
        udp: &tokio::net::UdpSocket,
        name_servers: Vec<SocketAddr>,
    ) -> SearchEngine {
        SearchEngine::spawn_with_config(
            &crate::test_reactor(),
            ClientSearchConfig {
                addr_list: vec![udp.local_addr().unwrap().into()],
                auto_addr_list: false,
                broadcast_port: 0,
                server_port: 5075,
                interfaces: Vec::new(),
                share_udp: false,
            },
            Vec::new(),
            name_servers,
            Default::default(),
            Default::default(),
            PAST_THE_TEST,
        )
        .await
        .unwrap()
    }

    /// A search that went out while a second name server was still logging in,
    /// with the fast revolution of the first one's login under way, is sent to
    /// the second at its login: not with the next round 6 s later, not to the
    /// first or by UDP, and once.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_name_server_logging_in_late_alone_gets_the_waiting_searches_once() {
        for hurried in [false, true] {
            let (mut first, mut late) =
                (HeldNameServer::start().await, HeldNameServer::start().await);
            let udp = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
            let engine = engine_asking(&udp, vec![first.addr, late.addr]).await;
            first.log_in.send(()).unwrap();
            if hurried {
                engine.hurry_up().await;
            }

            let script = async {
                for _ in 0..2 {
                    assert_eq!(first.asked.recv().await.unwrap(), ["TEST:WAITING"]);
                }
                late.log_in.send(()).unwrap();
                tokio::select! {
                    names = late.asked.recv() => assert_eq!(names.unwrap(), ["TEST:WAITING"]),
                    _ = first.asked.recv() => panic!("asked with the next round only"),
                }
                // The next search on its way shows what the login sent before.
                let next = engine.find("TEST:NEXT", SearchReason::Initial);
                let seen = async {
                    assert_eq!(first.asked.recv().await.unwrap(), ["TEST:NEXT"]);
                    assert_eq!(late.asked.recv().await.unwrap(), ["TEST:NEXT"]);
                    let (mut datagram, mut waiting) = ([0; 1500], 0);
                    loop {
                        let n = udp.recv(&mut datagram).await.unwrap();
                        match searched(&datagram[..n]).unwrap().as_slice() {
                            [name] if name == "TEST:WAITING" => waiting += 1,
                            [name] if name == "TEST:NEXT" => break waiting,
                            names => panic!("{names:?} by UDP"),
                        }
                    }
                };
                tokio::select! {
                    by_udp = seen => assert_eq!(by_udp, 2, "UDP searches"),
                    hit = next => panic!("nobody answers, found {hit:?}"),
                }
            };
            let waiting = engine.find("TEST:WAITING", SearchReason::Initial);
            let run = async {
                tokio::select! {
                    () = script => (),
                    hit = waiting => panic!("nobody answers, found {hit:?}"),
                }
            };
            tokio::time::timeout(fact_budget::FACT_BUDGET, run)
                .await
                .expect("the searches did not arrive");
        }
    }

    /// A login owes nothing for a search given up before it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_name_server_logging_in_with_no_search_waiting_is_asked_nothing() {
        let mut server = HeldNameServer::start().await;
        let udp = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let engine = engine_asking(&udp, vec![server.addr]).await;
        let run = async {
            let mut datagram = [0; 1500];
            tokio::select! {
                n = udp.recv(&mut datagram) => assert_ne!(n.unwrap(), 0),
                hit = engine.find("TEST:GONE", SearchReason::Initial) => panic!("{hit:?}"),
            }
            server.log_in.send(()).unwrap();
            tokio::select! {
                names = server.asked.recv() => assert_eq!(names.unwrap(), ["TEST:NEXT"]),
                hit = engine.find("TEST:NEXT", SearchReason::Initial) => panic!("{hit:?}"),
            }
        };
        tokio::time::timeout(fact_budget::FACT_BUDGET, run)
            .await
            .expect("the next search did not arrive");
    }

    /// The owner of a channel, a name server that logs in while the searches
    /// it was not asked are between two rounds, serves GET and PUT at once.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_get_and_a_put_find_their_channel_on_a_name_server_logging_in_late() {
        use crate::nt::typed::TypedNT;
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::build_mailbox();
        pv.open(f64::descriptor(), f64::to_pv_field(&1.5)).unwrap();
        let source = SharedSource::new();
        source.add("TEST:LATE", pv.clone());
        let server = PvaServer::isolated(Arc::new(source)).unwrap();
        for put in [false, true] {
            let mut first = HeldNameServer::start().await;
            let relay = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
            let client = crate::client_native::context::PvaClient::builder()
                .name_servers(vec![first.addr, relay.local_addr().unwrap()])
                .addr_list(Vec::new())
                .auto_addr_list(false)
                .timeout(fact_budget::FACT_BUDGET)
                .tcp_timeout(PAST_THE_TEST)
                .build();
            first.log_in.send(()).unwrap();
            let access = async {
                match put {
                    false => client.pvget("TEST:LATE").await.map(|_| ()),
                    true => client.pvput("TEST:LATE", "2.5").await,
                }
            };
            let late = async {
                let (mut client_side, _) = relay.accept().await.unwrap();
                for _ in 0..2 {
                    first.asked.recv().await.unwrap();
                }
                let mut server_side = tokio::net::TcpStream::connect(server.tcp_addr())
                    .await
                    .unwrap();
                let relayed = tokio::io::copy_bidirectional(&mut client_side, &mut server_side);
                tokio::select! {
                    end = relayed => panic!("the circuit ended: {end:?}"),
                    _ = first.asked.recv() => panic!("asked with the next round only"),
                }
            };
            tokio::select! {
                done = access => done.unwrap(),
                () = late => (),
            }
            let value = f64::from_pv_field(&pv.current().unwrap()).unwrap();
            assert_eq!(value, if put { 2.5 } else { 1.5 });
        }
    }

    /// The searches owed to a name server that stops reading wait on its own
    /// circuit, for it to read again: the engine goes on searching by UDP.
    #[cfg(all(tokio_backend, target_os = "linux"))]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_name_server_that_reads_nothing_after_its_login_holds_no_other_search() {
        use crate::client_native::server_conn::tests::*;
        const WAITING: usize = 300;

        let stuck = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        // The kernel then takes a part of the 300 kB only.
        let small = socket2::SockRef::from(&stuck);
        small.set_recv_buffer_size(4096).unwrap();
        small.set_mss(1000).unwrap();
        let udp = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let engine = engine_asking(&udp, vec![stuck.local_addr().unwrap()]).await;
        let mut finds = tokio::task::JoinSet::new();
        let run = async {
            let mut datagram = [0; 1500];
            let mut asked = std::collections::HashSet::new();
            for i in 1..=WAITING {
                let engine = engine.clone();
                finds.spawn(async move {
                    let name = format!("TEST:{i:01000}");
                    engine.find(&name, SearchReason::Initial).await
                });
                // 25 at a time: a search the socket has no room for is lost,
                // and comes again rounds later only.
                while i % 25 == 0 && asked.len() < i {
                    let n = udp.recv(&mut datagram).await.unwrap();
                    asked.extend(searched(&datagram[..n]).unwrap());
                }
            }
            let (mut sock, _) = stuck.accept().await.unwrap();
            let methods = validation_request(&["anonymous"]);
            sock.write_all(&methods).await.unwrap();
            read_validation_reply(&mut sock).await;
            sock.write_all(&validated(&[0xFF])).await.unwrap();
            sock.readable().await.unwrap();
            let next = engine.find("TEST:NEXT", SearchReason::Initial);
            let seen = async {
                loop {
                    let n = udp.recv(&mut datagram).await.unwrap();
                    let names = searched(&datagram[..n]).unwrap();
                    if names.iter().any(|name| name == "TEST:NEXT") {
                        break;
                    }
                }
            };
            tokio::select! {
                () = seen => (),
                hit = next => panic!("nobody answers, found {hit:?}"),
            }
            let mut buf = Vec::new();
            while !asked.is_empty() {
                assert_ne!(sock.read_buf(&mut buf).await.unwrap(), 0);
                while let Ok(Some((_, n))) = try_parse_frame_role(&buf, PeerRole::Server) {
                    let frame: Vec<u8> = buf.drain(..n).collect();
                    for name in searched(&frame).into_iter().flatten() {
                        asked.remove(&name);
                    }
                }
            }
        };
        tokio::time::timeout(fact_budget::FACT_BUDGET, run)
            .await
            .expect("the search by UDP or one that was owed did not arrive");
    }

    /// TCP name servers must resolve PVs via persistent
    /// SEARCH/SEARCH_RESPONSE, not merely as direct-connect fallbacks.
    ///
    /// With EPICS_PVA_AUTO_ADDR_LIST=NO the only resolution path is the TCP
    /// NS, so `find()` resolves within the timeout only through it.
    // `tokio::test` for the flavor, not for the transport: the engine binds a
    // `SearchUdpSocket` on either backend. What is `tokio_backend` is the mock
    // name server this test stands up — a `tokio::net::TcpListener` — so the
    // test leaves the exec-backend suite and the file's census marker does not
    // vouch for it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn pva_r4_tcp_nameserver_persistent_peer() {
        use tokio::net::TcpListener;

        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }

        // Bind mock NS before spawning engine so the port is known.
        let ns_listener = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("mock NS listener bind");
        let ns_addr = ns_listener.local_addr().unwrap();

        let ns_handle = spawn_mock_name_server(ns_listener, ns_addr);

        // Engine with only this NS — no UDP broadcast.
        let engine = SearchEngine::spawn(&crate::test_reactor(), Vec::new(), vec![ns_addr])
            .await
            .expect("spawn engine");

        // find() must resolve via the TCP NS within 5 s.
        let result = tokio::time::timeout(
            Duration::from_secs(5),
            engine.find("TEST:NS:PV", SearchReason::Initial),
        )
        .await;

        ns_handle.abort();

        let resolved = result
            .expect("find() must complete within 5 s; TCP NS search path may be broken")
            .expect("find() must succeed; handle_search_response may not route TCP responses");
        assert_eq!(
            resolved.server.port(),
            ns_addr.port(),
            "resolved port must match what the NS advertised in SEARCH_RESPONSE"
        );
        assert_eq!(
            resolved.server.ip(),
            IpAddr::V4(Ipv4Addr::LOCALHOST),
            "resolved IP must be 127.0.0.1 (advertised_server from unspecified)"
        );
    }

    /// An engine must resolve a PV with `EPICS_PVA_ADDR_LIST`
    /// empty and auto-address-list OFF, reaching the server **only** through
    /// `EPICS_PVA_NAME_SERVERS`, having bound **no UDP socket at all**.
    ///
    /// The "no UDP socket" half is asserted twice, deliberately:
    ///
    /// * **structurally** — [`SearchTransport::NameServersOnly`] is a variant
    ///   with no fields, so there is no socket for the engine to hold and no
    ///   `select!` arm that could read one. That is the property the sum type
    ///   exists to provide; an `Option<AsyncUdpV4>` would leave "bound" and
    ///   "armed" free to disagree.
    /// * **at runtime** — [`SearchTransport::bound_udp_addrs`] reads back every
    ///   address the transport actually bound, and it must be empty. A future
    ///   change that gives `NameServersOnly` a socket fails here even if it
    ///   still type-checks.
    ///
    /// The resolution half is what proves the degradation is not merely inert:
    /// SEARCH still goes out (over TCP) and the response still lands.
    // `tokio::test` for the flavor, not for the transport: the engine binds a
    // `SearchUdpSocket` on either backend. What is `tokio_backend` is the mock
    // name server this test stands up — a `tokio::net::TcpListener` — so the
    // test leaves the exec-backend suite and the file's census marker does not
    // vouch for it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn stage1_name_servers_only_resolves_without_binding_udp() {
        use tokio::net::TcpListener;

        // The stage-1 configuration: no UDP SEARCH destinations whatsoever.
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }

        let ns_listener = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("mock NS listener bind");
        let ns_addr = ns_listener.local_addr().unwrap();

        // Runtime observation, and the reason this is not a tautology: the
        // UDP transport built from the very same environment DOES bind
        // sockets, so an empty list below is a property of the variant rather
        // than of the test's configuration.
        let udp = SearchTransport::bind_udp(&ClientSearchConfig::from_env(), Vec::new())
            .await
            .expect("bind_udp must succeed on the host");
        assert!(
            !udp.bound_udp_addrs().is_empty(),
            "control: the UDP transport must bind at least the search socket, \
             otherwise the NameServersOnly assertion below proves nothing"
        );
        assert!(
            SearchTransport::NameServersOnly
                .bound_udp_addrs()
                .is_empty(),
            "NameServersOnly must bind no UDP socket"
        );
        drop(udp);

        let ns_handle = spawn_mock_name_server(ns_listener, ns_addr);

        let engine = SearchEngine::spawn_name_servers_only(
            &crate::test_reactor(),
            vec![ns_addr],
            Default::default(),
            Default::default(),
            heartbeat_timeout(),
        )
        .await
        .expect("spawn name-servers-only engine");

        let result = tokio::time::timeout(
            Duration::from_secs(5),
            engine.find("TEST:NSONLY:PV", SearchReason::Initial),
        )
        .await;

        ns_handle.abort();

        let resolved = result
            .expect("find() must complete within 5 s with no UDP socket bound")
            .expect("find() must succeed over the TCP name server alone");
        assert_eq!(
            resolved.server.port(),
            ns_addr.port(),
            "resolved port must match what the NS advertised in SEARCH_RESPONSE"
        );
        assert_eq!(
            resolved.server.ip(),
            IpAddr::V4(Ipv4Addr::LOCALHOST),
            "resolved IP must be 127.0.0.1 (advertised_server from unspecified)"
        );
    }

    /// A TCP name server that advertises `anonymous, ca` must see the client
    /// select `ca` and send the configured user/host — pvxs negotiates CA on
    /// name-server connections exactly as on normal servers (clientconn.cpp:215-263),
    /// rather than forcing anonymous. Captures the client's CONNECTION_VALIDATION
    /// reply on the mock NS and asserts the negotiated method + credentials.
    // `tokio::test` for the flavor, not for the transport: the engine binds a
    // `SearchUdpSocket` on either backend, and this runs in the exec-backend
    // suite (counted by the file's census marker).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn pva_rs_51_tcp_nameserver_selects_ca_with_credentials() {
        use std::io::Cursor as IoCursor;
        use tokio::net::TcpListener;

        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }

        let ns_listener = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("mock NS listener bind");
        let ns_addr = ns_listener.local_addr().unwrap();

        let (reply_tx, reply_rx) = tokio::sync::oneshot::channel::<Vec<u8>>();

        let ns_handle = tokio::spawn(async move {
            let (mut stream, _peer) = ns_listener.accept().await.expect("mock NS: accept");
            let order = ByteOrder::Little;

            // SET_BYTE_ORDER
            let mut sbo = Vec::with_capacity(PvaHeader::SIZE);
            PvaHeader::control(true, order, ControlCommand::SetByteOrder.code(), 0)
                .write_into(&mut sbo);
            stream.write_all(&sbo).await.expect("mock NS: write SBO");

            // CONNECTION_VALIDATION request advertising both methods.
            {
                let mut payload = Vec::new();
                payload.put_u32(0x10000, order);
                payload.put_u16(32_767, order);
                payload.push(2u8); // auth_methods count (size-encoded, < 254)
                encode_string_into("anonymous", order, &mut payload);
                encode_string_into("ca", order, &mut payload);
                let h = PvaHeader::application(
                    true,
                    order,
                    Command::ConnectionValidation.code(),
                    payload.len() as u32,
                );
                let mut frame = Vec::new();
                h.write_into(&mut frame);
                frame.extend_from_slice(&payload);
                stream
                    .write_all(&frame)
                    .await
                    .expect("mock NS: write val req");
            }

            // Capture the client's CONNECTION_VALIDATION reply payload.
            let mut buf = Vec::<u8>::new();
            let mut tmp = [0u8; 4096];
            let reply_payload = 'capture: loop {
                let n = stream
                    .read(&mut tmp)
                    .await
                    .expect("mock NS: read val reply");
                assert!(n > 0, "mock NS: client closed before validation");
                buf.extend_from_slice(&tmp[..n]);
                let mut pos = 0usize;
                while buf.len().saturating_sub(pos) >= PvaHeader::SIZE {
                    let Ok(hdr) = PvaHeader::decode(&mut IoCursor::new(&buf[pos..])) else {
                        break;
                    };
                    let frame_end = pos + PvaHeader::SIZE + hdr.payload_length as usize;
                    if buf.len() < frame_end {
                        break;
                    }
                    if !hdr.flags.is_control()
                        && hdr.command == Command::ConnectionValidation.code()
                    {
                        break 'capture buf[pos + PvaHeader::SIZE..frame_end].to_vec();
                    }
                    pos = frame_end;
                }
            };
            let _ = reply_tx.send(reply_payload);
        });

        let _engine = SearchEngine::spawn_with_auth(
            &crate::test_reactor(),
            Vec::new(),
            vec![ns_addr],
            "operator".into(),
            "myhost".into(),
            Duration::from_secs(5),
        )
        .await
        .expect("spawn engine");

        let payload = tokio::time::timeout(Duration::from_secs(5), reply_rx)
            .await
            .expect("client must send CONNECTION_VALIDATION reply within 5 s")
            .expect("mock NS captured the reply");
        ns_handle.abort();

        // Reply layout: buffer_size(4) + registry_size(2) + qos(2) + auth(string).
        let auth = decode_string(&mut Cursor::new(&payload[8..]), ByteOrder::Little)
            .expect("decode negotiated auth method")
            .expect("auth method string present");
        assert_eq!(
            auth, "ca",
            "client must select ca when the NS advertises anonymous, ca"
        );
        // The CA variant carries the user/host as string values; assert the
        // configured credentials appear (distinct from the b\"user\"/b\"host\"
        // field-name descriptors).
        assert!(
            payload.windows(b"operator".len()).any(|w| w == b"operator"),
            "CA reply must carry the configured user"
        );
        assert!(
            payload.windows(b"myhost".len()).any(|w| w == b"myhost"),
            "CA reply must carry the configured host"
        );
    }

    /// `find_all` returns every server that answered within its reply
    /// window.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite.
    #[tokio::test(flavor = "current_thread")]
    async fn find_all_returns_every_server_answering_within_its_window() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }
        let servers: Vec<(std::net::UdpSocket, u16)> = [5101u16, 5102]
            .into_iter()
            .map(|tcp_port| {
                let s = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("server");
                s.set_read_timeout(Some(fact_budget::FACT_BUDGET))
                    .expect("read timeout");
                (s, tcp_port)
            })
            .collect();
        let targets = servers
            .iter()
            .map(|(s, _)| s.local_addr().expect("server addr"))
            .collect();
        let engine = SearchEngine::spawn(&crate::test_reactor(), targets, Vec::new())
            .await
            .expect("spawn engine");
        for (s, tcp_port) in servers {
            std::thread::spawn(move || {
                let mut buf = [0u8; 2048];
                while let Ok((n, from)) = s.recv_from(&mut buf) {
                    let request = crate::server_native::search::parse_search_request(&buf[..n])
                        .expect("a SEARCH");
                    let cids: Vec<u32> = request.queries.iter().map(|(cid, _)| *cid).collect();
                    let reply = crate::server_native::search::build_search_response_proto(
                        [tcp_port as u8; 12],
                        request.seq,
                        tcp_port,
                        &cids,
                        request.byte_order,
                        "tcp",
                    );
                    s.send_to(&reply, SocketAddr::new(from.ip(), request.reply_port))
                        .expect("reply");
                }
            });
        }
        // The window is 200 ms of real time, which a busy machine can keep a
        // server from meeting: the search is repeated until one window held both.
        let mut ports: Vec<u16> = Vec::new();
        let both = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            while ports != [5101, 5102] {
                let called = std::time::Instant::now();
                let hits = engine
                    .find_all("TWO:SERVERS", SearchReason::Initial)
                    .await
                    .expect("find_all succeeds");
                let lasted = called.elapsed();
                assert!(lasted >= MULTI_SERVER_WINDOW, "ended after {lasted:?}");
                ports = hits.iter().map(|h| h.server.port()).collect();
                ports.sort_unstable();
            }
        })
        .await;
        assert!(both.is_ok(), "the last answer: {ports:?}");
    }

    /// A name-server circuit is an ordinary pvxs Connection: a mid-stream
    /// CONNECTION_VALIDATION is answered (clientconn.cpp:215-288), and the
    /// CONNECTION_VALIDATED after it is no new login: the searches pending
    /// are owed once per circuit.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP name server).
    #[tokio::test]
    async fn a_name_server_answers_a_mid_stream_validation_and_logs_in_once() {
        use crate::client_native::server_conn::tests::{
            read_validation_reply, validated, validation_request,
        };
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let ns_addr = listener.local_addr().unwrap();
        let (_search_tx, mut search_rx) = our_mpsc::channel(4);
        let (response_tx, _response_rx) = our_mpsc::channel(4);
        let (login_tx, mut login_rx) = our_mpsc::channel::<NsLogin>(1);
        let (ready, queued) = (Arc::new(AtomicBool::new(false)), AtomicUsize::new(0));
        let params = NsConnParams {
            login: Arc::new(Login::own("op", "box")),
            tcp_timeout: PAST_THE_TEST,
            tls: None,
            taken: over_tcp(&[]),
        };
        let client = ns_run_once(
            ns_addr,
            &mut search_rx,
            &response_tx,
            &login_tx,
            &ready,
            &queued,
            &params,
        );
        let server = async {
            let (mut sock, _) = listener.accept().await.unwrap();
            let mut first = Vec::new();
            PvaHeader::control(
                true,
                ByteOrder::Little,
                ControlCommand::SetByteOrder.code(),
                0,
            )
            .write_into(&mut first);
            first.extend_from_slice(&validation_request(&["anonymous"]));
            sock.write_all(&first).await.unwrap();
            assert_eq!(read_validation_reply(&mut sock).await, "anonymous");
            sock.write_all(&validated(&[0xFF])).await.unwrap();
            let login = login_rx.recv().await.unwrap();
            login.owed.send(Vec::new()).unwrap();
            let mut auths = Vec::new();
            for _ in 0..2 {
                sock.write_all(&validation_request(&["ca"])).await.unwrap();
                auths.push(read_validation_reply(&mut sock).await);
                sock.write_all(&validated(&[0xFF])).await.unwrap();
            }
            (auths, login_rx.try_recv().is_ok())
        };
        let (auths, again) = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            tokio::select! {
                r = server => r,
                r = client => panic!("the name-server circuit ended: {r:?}"),
            }
        })
        .await
        .expect("no reply to a mid-stream CONNECTION_VALIDATION");
        assert_eq!((auths, again), (vec!["ca".to_string(); 2], false));
    }

    /// Runs `script` as a name server whose circuit has finished its first
    /// handshake (LE), against a live [`ns_run_once`]. Ends with whichever
    /// side finishes first.
    async fn drive_ns_circuit<F, Fut, T>(script: F) -> Result<T, std::io::Result<()>>
    where
        F: FnOnce(tokio::net::TcpStream, our_mpsc::Receiver<NsReply>) -> Fut,
        Fut: std::future::Future<Output = T>,
    {
        drive_ns_circuit_ignoring(&[], script).await
    }

    /// [`drive_ns_circuit`] with the servers `ignored` on the ignore list.
    async fn drive_ns_circuit_ignoring<F, Fut, T>(
        ignored: &[[u8; 12]],
        script: F,
    ) -> Result<T, std::io::Result<()>>
    where
        F: FnOnce(tokio::net::TcpStream, our_mpsc::Receiver<NsReply>) -> Fut,
        Fut: std::future::Future<Output = T>,
    {
        use crate::client_native::server_conn::tests::{
            read_validation_reply, validated, validation_request,
        };
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let ns_addr = listener.local_addr().unwrap();
        let (_search_tx, mut search_rx) = our_mpsc::channel(4);
        let (response_tx, response_rx) = our_mpsc::channel(4);
        let (login_tx, mut login_rx) = our_mpsc::channel::<NsLogin>(1);
        let (ready, queued) = (Arc::new(AtomicBool::new(false)), AtomicUsize::new(0));
        let params = NsConnParams {
            login: Arc::new(Login::own("op", "box")),
            tcp_timeout: PAST_THE_TEST,
            tls: None,
            taken: over_tcp(ignored),
        };
        let client = ns_run_once(
            ns_addr,
            &mut search_rx,
            &response_tx,
            &login_tx,
            &ready,
            &queued,
            &params,
        );
        let server = async {
            let (mut sock, _) = listener.accept().await.unwrap();
            let mut first = Vec::new();
            PvaHeader::control(
                true,
                ByteOrder::Little,
                ControlCommand::SetByteOrder.code(),
                0,
            )
            .write_into(&mut first);
            first.extend_from_slice(&validation_request(&["anonymous"]));
            sock.write_all(&first).await.unwrap();
            assert_eq!(read_validation_reply(&mut sock).await, "anonymous");
            sock.write_all(&validated(&[0xFF])).await.unwrap();
            let login = login_rx.recv().await.unwrap();
            login.owed.send(Vec::new()).unwrap();
            script(sock, response_rx).await
        };
        tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            tokio::select! {
                r = server => Ok(r),
                r = client => Err(r),
            }
        })
        .await
        .expect("neither the name server script nor the circuit finished")
    }

    /// Frames that come in the read that brings CONNECTION_VALIDATED are
    /// handled with the name server silent after them: here a staging
    /// buffer's worth of frames ending in a SEARCH_RESPONSE, which reaches
    /// the engine while the circuit stays open.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn frames_read_with_connection_validated_reach_the_engine_at_once() {
        use crate::client_native::server_conn::tests::{
            read_validation_reply, validated, validation_request,
        };
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let ns_addr = listener.local_addr().unwrap();
        let guid = [0x42u8; 12];
        let resp = crate::server_native::search::build_search_response_proto(
            guid,
            0,
            ns_addr.port(),
            &[7],
            ByteOrder::Little,
            "tcp",
        );
        let mut tail = validated(&[0xFF]);
        let rest = crate::frame_rx::STAGING - tail.len() - PvaHeader::SIZE - resp.len();
        let pad = rest % PvaHeader::SIZE;
        // An application ECHO, which the circuit ignores, pads the write to
        // the buffer's size.
        PvaHeader::application(true, ByteOrder::Little, Command::Echo.code(), pad as u32)
            .write_into(&mut tail);
        tail.resize(tail.len() + pad, 0);
        for _ in 0..rest / PvaHeader::SIZE {
            PvaHeader::control(
                true,
                ByteOrder::Little,
                ControlCommand::SetByteOrder.code(),
                0,
            )
            .write_into(&mut tail);
        }
        tail.extend_from_slice(&resp);
        assert_eq!(tail.len(), crate::frame_rx::STAGING);

        let (_search_tx, mut search_rx) = our_mpsc::channel(4);
        let (response_tx, mut response_rx) = our_mpsc::channel(4);
        let (login_tx, mut login_rx) = our_mpsc::channel::<NsLogin>(1);
        let (ready, queued) = (Arc::new(AtomicBool::new(false)), AtomicUsize::new(0));
        let params = NsConnParams {
            login: Arc::new(Login::own("op", "box")),
            tcp_timeout: PAST_THE_TEST,
            tls: None,
            taken: over_tcp(&[]),
        };
        let client = ns_run_once(
            ns_addr,
            &mut search_rx,
            &response_tx,
            &login_tx,
            &ready,
            &queued,
            &params,
        );
        let server = async {
            let (mut sock, _) = listener.accept().await.unwrap();
            let mut first = Vec::new();
            PvaHeader::control(
                true,
                ByteOrder::Little,
                ControlCommand::SetByteOrder.code(),
                0,
            )
            .write_into(&mut first);
            first.extend_from_slice(&validation_request(&["anonymous"]));
            sock.write_all(&first).await.unwrap();
            read_validation_reply(&mut sock).await;
            sock.write_all(&tail).await.unwrap();
            let login = login_rx.recv().await.unwrap();
            login.owed.send(Vec::new()).unwrap();
            let reply = response_rx.recv().await.expect("the engine's receiver");
            (sock, reply)
        };
        let (_sock, reply) = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            tokio::select! {
                r = server => r,
                r = client => panic!("the name-server circuit ended: {r:?}"),
            }
        })
        .await
        .expect("the SEARCH_RESPONSE read with CONNECTION_VALIDATED never reached the engine");
        assert_eq!(reply.resp.guid, guid);
    }

    /// `frame` (one whole LE application frame) re-cut into a FIRST and a
    /// LAST segment, the body split at `cut`.
    fn ns_segmented(frame: &[u8], cut: usize) -> Vec<u8> {
        let (head, body) = frame.split_at(PvaHeader::SIZE);
        let mut out = Vec::new();
        for (seg, part) in [
            (HeaderFlags::SEGMENT_FIRST, &body[..cut]),
            (HeaderFlags::SEGMENT_LAST, &body[cut..]),
        ] {
            out.extend_from_slice(&[head[0], head[1], head[2] | seg, head[3]]);
            out.extend_from_slice(&(part.len() as u32).to_le_bytes());
            out.extend_from_slice(part);
        }
        out
    }

    /// The client's next CONNECTION_VALIDATION frame off `sock`.
    async fn ns_next_validation_reply(sock: &mut tokio::net::TcpStream) -> Frame {
        let mut buf = Vec::new();
        let mut tmp = [0u8; 4096];
        loop {
            while let Ok(Some((frame, n))) = try_parse_frame_role(&buf, PeerRole::Server) {
                buf.drain(..n);
                if !frame.header.flags.is_control()
                    && frame.header.command == Command::ConnectionValidation.code()
                {
                    return frame;
                }
            }
            let n = sock.read(&mut tmp).await.unwrap();
            assert!(n > 0, "client closed before a CONNECTION_VALIDATION");
            buf.extend_from_slice(&tmp[..n]);
        }
    }

    /// The name-server circuit reads frames as pvxs `ConnBase::bevRead`
    /// does for every circuit (conn.cpp:147-244): a mid-stream SetEndian
    /// re-latches the send order, and a control frame is 8 bytes whatever
    /// its data word says. Here a SetEndian(BE) carrying a nonzero data
    /// word precedes a re-validation, whose reply must then be BE.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP name server).
    #[tokio::test]
    async fn a_name_server_set_byte_order_mid_stream_relatches_the_send_order() {
        use crate::client_native::server_conn::tests::validation_request;
        let reply = drive_ns_circuit(|mut sock, _| async move {
            let mut bytes = Vec::new();
            PvaHeader::control(
                true,
                ByteOrder::Big,
                ControlCommand::SetByteOrder.code(),
                0x100,
            )
            .write_into(&mut bytes);
            bytes.extend_from_slice(&validation_request(&["ca"]));
            sock.write_all(&bytes).await.unwrap();
            ns_next_validation_reply(&mut sock).await
        })
        .await
        .expect("the name-server circuit ended");
        assert_eq!(reply.order(), ByteOrder::Big);
        let auth = decode_string(&mut Cursor::new(&reply.payload[8..]), ByteOrder::Big)
            .unwrap()
            .unwrap();
        assert_eq!(auth, "ca");
    }

    /// Segments are reassembled before dispatch (conn.cpp:228-244): a
    /// re-validation is answered, and a SEARCH_RESPONSE reaches the engine
    /// as one decoded reply.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP name server).
    #[tokio::test]
    async fn a_name_server_reassembles_segmented_messages() {
        use crate::client_native::server_conn::tests::validation_request;
        let response = crate::server_native::search::build_search_response_proto(
            [0x42; 12],
            7,
            5075,
            &[1, 2],
            ByteOrder::Little,
            "tcp",
        );
        let sent = response.clone();
        let (auth, forwarded) = drive_ns_circuit(|mut sock, mut response_rx| async move {
            sock.write_all(&ns_segmented(&validation_request(&["ca"]), 3))
                .await
                .unwrap();
            let reply = ns_next_validation_reply(&mut sock).await;
            let auth = decode_string(&mut Cursor::new(&reply.payload[8..]), reply.order())
                .unwrap()
                .unwrap();
            sock.write_all(&ns_segmented(&sent, 5)).await.unwrap();
            (auth, response_rx.recv().await.unwrap())
        })
        .await
        .expect("the name-server circuit ended");
        assert_eq!(auth, "ca");
        let NsReply { resp, version, .. } = forwarded;
        assert_eq!(
            (resp.guid, resp.seq, resp.found, resp.cids, version),
            ([0x42; 12], 7, true, vec![1, 2], response[1])
        );
    }

    /// More SEARCH_RESPONSEs in one read than the engine's queue holds all
    /// reach the engine, as pvxs handles each one as it reads it
    /// (client.cpp:1007-1018); the circuit waits for room rather than
    /// dropping them.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP name server).
    #[tokio::test]
    async fn a_name_server_burst_past_the_reply_queue_reaches_the_engine_whole() {
        const BURST: u32 = 16;
        let burst: Vec<u8> = (0..BURST)
            .flat_map(|seq| {
                crate::server_native::search::build_search_response_proto(
                    [0x42; 12],
                    seq,
                    5075,
                    &[seq],
                    ByteOrder::Little,
                    "tcp",
                )
            })
            .collect();
        let seqs = drive_ns_circuit(|mut sock, mut response_rx| async move {
            sock.write_all(&burst).await.unwrap();
            let mut seqs = Vec::new();
            while seqs.len() < BURST as usize {
                seqs.push(response_rx.recv().await.unwrap().resp.seq);
            }
            seqs
        })
        .await
        .expect("the name-server circuit ended");
        assert_eq!(seqs, (0..BURST).collect::<Vec<_>>());
    }

    /// Every fault pvxs answers with a forced disconnect (conn.cpp:157-165,
    /// 230-236) ends the name-server circuit too.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP name server).
    #[tokio::test]
    async fn a_name_server_header_or_segment_fault_closes_the_circuit() {
        use crate::client_native::server_conn::tests::validated;
        let mut wrong_direction = validated(&[0xFF]);
        wrong_direction[2] &= !HeaderFlags::SERVER;
        let mut bad_magic = validated(&[0xFF]);
        bad_magic[0] = 0xCB;
        let mut stray_last = validated(&[0xFF]);
        stray_last[2] |= HeaderFlags::SEGMENT_LAST;
        let mut first_then_other = ns_segmented(&validated(&[0xFF, 0xFF]), 1);
        first_then_other[PvaHeader::SIZE + 1 + 3] = Command::SearchResponse.code();
        for (case, bytes) in [
            ("Server bit clear", wrong_direction),
            ("bad magic", bad_magic),
            ("continuation with no first segment", stray_last),
            ("continuation of another command", first_then_other),
        ] {
            let end = drive_ns_circuit(|mut sock, _| async move {
                sock.write_all(&bytes).await.unwrap();
                std::future::pending::<()>().await
            })
            .await;
            assert!(matches!(end, Err(Err(_))), "{case}: {end:?}");
        }
    }

    /// pvxs disconnects a name server whose SEARCH_RESPONSE does not decode
    /// (client.cpp:1007-1018).
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP name server).
    #[tokio::test]
    async fn a_name_server_search_response_that_does_not_decode_closes_the_circuit() {
        // GUID and sequence only: the server address is cut short.
        let body = [0u8; 16];
        let mut response = Vec::new();
        PvaHeader::application(
            true,
            ByteOrder::Little,
            Command::SearchResponse.code(),
            body.len() as u32,
        )
        .write_into(&mut response);
        response.extend_from_slice(&body);
        let end = drive_ns_circuit(|mut sock, _response_rx| async move {
            sock.write_all(&response).await.unwrap();
            std::future::pending::<()>().await
        })
        .await;
        assert!(matches!(end, Err(Err(_))), "{end:?}");
    }

    /// pvxs reads a SEARCH_RESPONSE's channel ids only from a found "tcp"
    /// reply of a server it does not ignore (src/client.cpp:879-912), so only
    /// there is a cut id list a fault: the ids before the cut are used, then
    /// the circuit is reset (:1011-1017).
    // RTEMS-EXEC-MODEL-ALLOW(1): mock TCP name server on a hand-built test
    // runtime, as the tests above.
    #[tokio::test]
    async fn a_name_server_cut_id_list_is_a_fault_only_where_pvxs_reads_ids() {
        use crate::client_native::server_conn::tests::validation_request;
        const IGNORED: [u8; 12] = [0x99; 12];
        // Ids 1 and 2 declared, the body ending halfway through id 2.
        let cut = |guid: [u8; 12], found: bool, proto: &str| {
            let mut frame = crate::server_native::search::build_search_response_proto(
                guid,
                7,
                5075,
                &[1, 2],
                ByteOrder::Little,
                proto,
            );
            // found, count, id 1, id 2
            let found_at = frame.len() - (1 + 2 + 4 + 4);
            frame[found_at] = u8::from(found);
            frame.truncate(frame.len() - 2);
            let body_len = (frame.len() - PvaHeader::SIZE) as u32;
            frame[4..8].copy_from_slice(&body_len.to_le_bytes());
            frame
        };
        for (case, reply) in [
            ("not found", cut([0x42; 12], false, "tcp")),
            ("not tcp", cut([0x42; 12], true, "tls")),
            ("ignored server", cut(IGNORED, true, "tcp")),
        ] {
            let end =
                drive_ns_circuit_ignoring(&[IGNORED], |mut sock, mut response_rx| async move {
                    sock.write_all(&reply).await.unwrap();
                    // Answered only if the circuit reads on past the reply.
                    sock.write_all(&validation_request(&["ca"])).await.unwrap();
                    ns_next_validation_reply(&mut sock).await;
                    response_rx
                        .try_recv()
                        .map(|r| r.resp.cids)
                        .unwrap_or_default()
                })
                .await;
            assert!(
                matches!(&end, Ok(cids) if cids.is_empty()),
                "{case}: {end:?}"
            );
        }

        let (rx_out, rx_in) = std::sync::mpsc::channel();
        let reply = cut([0x42; 12], true, "tcp");
        let end = drive_ns_circuit_ignoring(&[IGNORED], |mut sock, response_rx| async move {
            rx_out.send(response_rx).unwrap();
            sock.write_all(&reply).await.unwrap();
            std::future::pending::<()>().await
        })
        .await;
        assert!(matches!(end, Err(Err(_))), "found tcp: {end:?}");
        let forwarded = rx_in.recv().unwrap().try_recv().map(|r| r.resp.cids);
        assert_eq!(forwarded.ok(), Some(vec![1]), "id 1 must reach the engine");
    }

    // ---- search_targets: AUTO_ADDR_LIST gating (pvxs expandAddrList) ----

    /// [`search_targets`] over this host's interfaces as they are now.
    #[cfg(tokio_backend)]
    fn targets_on_this_host(
        broadcast_port: u16,
        auto_addr_list: bool,
        extra_targets: &[Endpoint],
        client_interfaces: &[Ipv4Addr],
    ) -> Vec<SearchTarget> {
        let list = SearchAddrList {
            extra_targets: extra_targets.to_vec(),
            client_interfaces: client_interfaces.to_vec(),
            broadcast_port,
            auto_addr_list,
        };
        search_targets(&list, &HostIfaces::sample(&list).expect("interfaces").v4)
    }

    /// Test helper: the address set of a target list (drops the per-target
    /// unicast classification).
    #[cfg(tokio_backend)]
    fn target_addrs(targets: &[SearchTarget]) -> Vec<SocketAddr> {
        targets.iter().map(|t| t.ep.addr).collect()
    }

    /// AUTO_ADDR_LIST=NO with an empty configured address list must yield
    /// NO destinations — pvxs skips expandAddrList and sends only to the
    /// (empty) addressList, so no SEARCH is emitted at all, not even to
    /// 255.255.255.255 on a LAN the operator restricted.
    #[cfg(tokio_backend)]
    #[test]
    fn search_targets_empty_when_auto_off_and_no_extras() {
        let targets = targets_on_this_host(5076, false, &[], &[]);
        assert!(
            targets.is_empty(),
            "AUTO_ADDR_LIST=NO + empty list must emit no broadcast; got {targets:?}"
        );
    }

    /// A reply is taken on an address of the host that no interface listed
    /// when the search socket was bound, as one an interface gains later.
    #[cfg(target_os = "linux")]
    #[epics_macros_rs::epics_test]
    async fn a_reply_to_an_address_no_interface_listed_is_taken() {
        // Linux takes all of 127/8 as the host's; `lo` lists 127.0.0.1.
        let gained = Ipv4Addr::new(127, 0, 0, 2);
        let socket = SearchSockets::bind().await.expect("search sockets").v4;
        let port = socket.local_addrs()[0].port();
        let server = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("server");
        server.send_to(b"reply", (gained, port)).expect("reply");
        let mut buf = [0u8; 16];
        let got =
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, socket.recv(&mut buf))
                .await
                .expect("the reply was not taken")
                .expect("recv");
        assert_eq!(&buf[..got.n], b"reply");
    }

    /// EPICS_PVA_INTF_ADDR_LIST=127.0.0.1 with AUTO_ADDR_LIST=YES expands to
    /// `127.0.0.1` alone, which is not among pvxs's `bcasts` and so goes with
    /// the Unicast bit set (`client.cpp:570-574, 612-615`).
    #[cfg(tokio_backend)]
    #[test]
    fn search_targets_loopback_only_interface_list_no_broadcast() {
        let targets = targets_on_this_host(5076, true, &[], &[Ipv4Addr::LOCALHOST]);
        assert!(
            !targets.iter().any(|t| match t.ep.addr {
                SocketAddr::V4(v4) => !v4.ip().is_loopback(),
                SocketAddr::V6(_) => true,
            }),
            "loopback-only interface list produced a non-loopback target: {targets:?}"
        );
        assert!(
            !targets
                .iter()
                .any(|t| matches!(t.ep.addr, SocketAddr::V4(v4) if v4.ip().is_broadcast())),
            "loopback-only interface list must not emit limited broadcast: {targets:?}"
        );
        let lo = SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), 5076);
        assert!(
            targets.iter().any(|t| t.ep.addr == lo && t.unicast),
            "loopback is the listed interface's expansion: {targets:?}"
        );
    }

    /// AUTO_ADDR_LIST=NO sends only to the explicitly configured targets,
    /// never the limited broadcast.
    #[cfg(tokio_backend)]
    #[test]
    fn search_targets_auto_off_sends_only_configured_extras() {
        let extra: SocketAddr = "10.0.0.5:5076".parse().unwrap();
        let targets = targets_on_this_host(5076, false, &[extra.into()], &[]);
        assert_eq!(target_addrs(&targets), vec![extra]);
        // A plain addr-list host is a unicast destination (pvxs sets the
        // Unicast flag bit for it; PVX-81).
        assert!(
            targets.iter().all(|t| t.unicast),
            "an explicit non-broadcast addr-list entry must be classified unicast"
        );
        assert!(
            !targets
                .iter()
                .any(|t| matches!(t.ep.addr, SocketAddr::V4(v4) if v4.ip().is_broadcast())),
            "no limited broadcast may be added when AUTO_ADDR_LIST is off"
        );
    }

    fn on_iface(addr: &str, ttl: i32, iface: &str) -> Endpoint {
        Endpoint {
            addr: addr.parse().expect("an address"),
            ttl,
            iface: Some(iface.to_owned()),
            scoped: false,
        }
    }

    /// A transport that sends to `extra_targets` alone, on a host whose one
    /// interface is a `lo` with the index 7.
    async fn sends_to(extra_targets: Vec<Endpoint>) -> UdpTransport {
        let list = SearchAddrList {
            extra_targets,
            client_interfaces: Vec::new(),
            broadcast_port: 0,
            auto_addr_list: false,
        };
        let host = HostIfaces {
            v4: Vec::new(),
            names: Some(only_lo()),
        };
        UdpTransport {
            search_sockets: unreplaced_sockets().await,
            beacons: Beacons::none(),
            destinations: SearchDestinations::new(list, Ok(host)),
        }
    }

    fn only_lo() -> crate::config::IfaceMap {
        crate::config::IfaceMap::from_ifaces(vec![crate::config::iface::Iface {
            name: "lo".to_owned(),
            index: 7,
            v4: vec![Ipv4Addr::LOCALHOST],
            bcast: Vec::new(),
            v6: Vec::new(),
        }])
    }

    /// The WARN messages logged on this thread while `f` runs.
    fn warnings(f: impl FnOnce()) -> Vec<String> {
        use tracing_subscriber::layer::{Context, Layer, SubscriberExt};

        struct Message(String);
        impl tracing::field::Visit for Message {
            fn record_debug(&mut self, field: &tracing::field::Field, value: &dyn std::fmt::Debug) {
                if field.name() == "message" {
                    self.0 = format!("{value:?}");
                }
            }
        }
        struct Warnings(std::sync::mpsc::Sender<String>);
        impl<S: tracing::Subscriber> Layer<S> for Warnings {
            fn on_event(&self, event: &tracing::Event<'_>, _: Context<'_, S>) {
                if *event.metadata().level() == tracing::Level::WARN {
                    let mut message = Message(String::new());
                    event.record(&mut message);
                    let _ = self.0.send(message.0);
                }
            }
        }

        let (tx, seen) = std::sync::mpsc::channel();
        let subscriber = tracing_subscriber::registry().with(Warnings(tx));
        tracing::subscriber::with_default(subscriber, f);
        seen.try_iter().collect()
    }

    fn discover() -> SearchFrame {
        let mut frame = SearchFrame::new(&PvaCodec { big_endian: false });
        frame.begin_discover(SEARCH_SEQ);
        frame.finish();
        frame
    }

    fn warnings_of_a_burst(u: &mut UdpTransport) -> Vec<String> {
        use futures_util::FutureExt;
        warnings(|| {
            u.burst()
                .send(&mut discover())
                .now_or_never()
                .expect("nothing is sent")
        })
    }

    /// One group on two interfaces is two destinations: each has its own
    /// outage, which warns once and names its interface, whatever the other
    /// does and however often the list is worked out again.
    #[epics_macros_rs::epics_test]
    async fn an_outage_on_one_interface_is_not_the_others() {
        let group = "224.0.0.1:9";
        let mut u = sends_to(vec![on_iface(group, 0, "a"), on_iface(group, 0, "b")]).await;
        let first = warnings_of_a_burst(&mut u);
        assert_eq!(first.len(), 2, "{first:?}");
        assert!(first[0].contains("224.0.0.1:9@a"), "{first:?}");
        assert!(first[1].contains("224.0.0.1:9@b"), "{first:?}");

        let changed = HostIfaces {
            v4: vec![broadcast_nic(
                Ipv4Addr::new(192, 0, 2, 1),
                Ipv4Addr::new(192, 0, 2, 255),
            )],
            names: Some(only_lo()),
        };
        assert!(u.destinations.refresh_from(Ok(changed)));
        u.destinations.targets[1].sent(Ok(()));
        let second = warnings_of_a_burst(&mut u);
        assert_eq!(second.len(), 1, "{second:?}");
        assert!(second[0].contains("224.0.0.1:9@b"), "{second:?}");
    }

    /// An interface that is listed and that the system then refuses for the
    /// send is an outage of its destination, warned once.
    #[epics_macros_rs::epics_test]
    async fn an_interface_the_system_refuses_is_an_outage() {
        let mut u = sends_to(vec![
            on_iface("224.0.0.1:9", 0, "gone0"),
            on_iface("[ff02::1]:9", 0, "gone0"),
        ])
        .await;
        assert!(
            u.search_sockets.current().v6.get().is_some(),
            "an IPv6 stack"
        );
        let gone = crate::config::iface::Iface {
            name: "gone0".to_owned(),
            index: i32::MAX as u32,
            v4: vec![Ipv4Addr::new(203, 0, 113, 99)],
            bcast: Vec::new(),
            v6: Vec::new(),
        };
        u.destinations.host.names = Some(crate::config::IfaceMap::from_ifaces(vec![gone]));
        let first = warnings_of_a_burst(&mut u);
        assert_eq!(first.len(), 2, "{first:?}");
        assert!(first[0].contains("224.0.0.1:9@gone0"), "{first:?}");
        assert!(first[1].contains("[ff02::1]:9@gone0"), "{first:?}");
        assert_eq!(warnings_of_a_burst(&mut u), [""; 0]);
    }

    /// Every host has joined 224.0.0.1 on every interface, so the test's
    /// socket takes a SEARCH sent by any of them; a TTL of 0 keeps it here.
    #[cfg(target_os = "linux")]
    #[epics_macros_rs::epics_test]
    async fn a_group_on_an_interface_that_is_down_is_not_sent_by_another() {
        let rx = std::net::UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).expect("receiver");
        rx.set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("read timeout");
        let port = rx.local_addr().expect("addr").port();
        let group = format!("224.0.0.1:{port}");
        let mut u = sends_to(vec![
            on_iface(&group, 0, "gone0"),
            on_iface(&group, 0, "lo"),
            Endpoint::from(SocketAddr::from((Ipv4Addr::LOCALHOST, port))),
        ])
        .await;
        u.burst().send(&mut discover()).await;
        let mut buf = [0u8; 2048];
        let mut unicast = [0, 1].map(|_| {
            rx.recv(&mut buf).expect("a SEARCH");
            buf[12] & 0x80 != 0
        });
        unicast.sort();
        assert_eq!(unicast, [false, true]);
        rx.set_nonblocking(true).expect("nonblocking");
        assert!(rx.recv(&mut buf).is_err(), "a SEARCH by another interface");
    }

    /// A read of the interfaces that failed says of none that it is down: the
    /// SEARCH goes on by the last read, and the next burst reads again.
    #[cfg(target_os = "linux")]
    #[epics_macros_rs::epics_test]
    async fn a_group_is_still_sent_after_a_failed_read_of_its_interface() {
        let rx = std::net::UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).expect("receiver");
        rx.set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("read timeout");
        let port = rx.local_addr().expect("addr").port();
        let mut u = sends_to(vec![on_iface(&format!("224.0.0.1:{port}"), 0, "lo")]).await;
        u.destinations.sampled = None;
        let unread = HostIfaces {
            v4: vec![broadcast_nic(
                Ipv4Addr::new(192, 0, 2, 1),
                Ipv4Addr::new(192, 0, 2, 255),
            )],
            names: None,
        };
        assert!(
            u.destinations.refresh_from(Ok(unread)),
            "the v4 half is taken"
        );
        let sender = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("sender");
        u.burst().send(&mut discover()).await;
        sender
            .send_to(b"end", (Ipv4Addr::LOCALHOST, port))
            .expect("the end");
        let mut buf = [0u8; 2048];
        let n = rx.recv(&mut buf).expect("a datagram");
        assert_ne!(&buf[..n], b"end", "no SEARCH went out");
        assert!(u.destinations.due());
    }

    /// Until the interfaces are read, a group on a named one is refused for
    /// that reason and not as one that is down; others go out.
    #[test]
    fn an_interface_not_yet_read_is_not_called_down() {
        let e = egress(&on_iface("224.0.0.1:9", 0, "lo"), None).expect_err("unknown");
        assert!(e.to_string().contains("could not be read"), "{e}");
        let addr = SocketAddr::from(([192, 0, 2, 1], 9));
        for ep in [on_iface("192.0.2.1:9", -1, "lo"), addr.into()] {
            assert_eq!(egress(&ep, None).expect("routed"), Egress::Routed(addr));
        }
    }

    /// A process out of file descriptors cannot read its interfaces.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_failed_read_of_the_interfaces_is_not_an_empty_host() {
        if own_process::rerun_with_env(&[("EPICS_PVA_ADDR_LIST", None::<&str>)]) {
            return;
        }
        let named = [on_iface("224.0.0.1:9", 0, "lo")];
        assert!(read_ifaces(&named).is_some());
        let none = libc::rlimit {
            rlim_cur: 0,
            rlim_max: 0,
        };
        // SAFETY: `none` outlives the call; the limit is this child's own.
        assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_NOFILE, &none) }, 0);
        assert_eq!(read_ifaces(&named), None);
        assert!(read_ifaces(&[]).is_some(), "nothing to read");
    }

    /// Only a destination that needs the interface it names, a group or a
    /// link-local address, is refused while that one is not up.
    #[test]
    fn a_destination_leaves_by_the_interface_it_names() {
        let ifmap = only_lo();
        let to = |addr: &str, iface: &str| egress(&on_iface(addr, -1, iface), Some(&ifmap));
        for addr in ["239.255.7.7:5076", "[ff02::1]:5076", "[fe80::1]:5076"] {
            for gone in ["gone0", "192.0.2.7"] {
                let refused = to(addr, gone).expect_err(addr);
                assert!(refused.to_string().contains(gone), "{refused}");
            }
        }
        let v4: SocketAddrV4 = "239.255.7.7:5076".parse().unwrap();
        let v6: SocketAddrV6 = "[ff02::1]:5076".parse().unwrap();
        for lo in ["lo", "127.0.0.1"] {
            assert_eq!(
                to("239.255.7.7:5076", lo).unwrap(),
                Egress::GroupV4(v4, Ipv4Addr::LOCALHOST)
            );
            assert_eq!(to("[ff02::1]:5076", lo).unwrap(), Egress::GroupV6(v6, 7));
            assert_eq!(
                to("[fe80::1]:5076", lo).unwrap(),
                Egress::Routed("[fe80::1%7]:5076".parse().unwrap())
            );
        }
        for addr in ["192.0.2.1:5076", "[2001:db8::1]:5076"] {
            assert_eq!(
                to(addr, "gone0").expect(addr),
                Egress::Routed(addr.parse().unwrap())
            );
        }
        let routed = |addr: &str| {
            let mut ep = on_iface(addr, -1, "");
            ep.iface = None;
            egress(&ep, Some(&ifmap)).expect(addr)
        };
        assert_eq!(
            routed("239.255.7.7:5076"),
            Egress::GroupV4(v4, Ipv4Addr::UNSPECIFIED)
        );
        assert_eq!(routed("[ff02::1]:5076"), Egress::GroupV6(v6, 0));
        assert_eq!(
            routed("[fe80::1]:5076"),
            Egress::Routed("[fe80::1]:5076".parse().unwrap())
        );
        assert_eq!(
            routed("[fe80::1%3]:5076"),
            Egress::Routed("[fe80::1%3]:5076".parse().unwrap())
        );
    }

    /// PVX-81 classification edge: a multicast address in EPICS_PVA_ADDR_LIST
    /// is NOT a unicast destination (pvxs `isucast = !isMCast()`), so its
    /// SEARCH keeps the Unicast bit clear; a plain host alongside it is
    /// unicast.
    #[cfg(tokio_backend)]
    #[test]
    fn search_targets_multicast_extra_is_not_unicast() {
        let mcast: SocketAddr = "224.0.2.3:5076".parse().unwrap();
        let host: SocketAddr = "10.0.0.7:5076".parse().unwrap();
        let targets = targets_on_this_host(5076, false, &[mcast.into(), host.into()], &[]);
        assert!(
            targets.iter().any(|t| t.ep.addr == mcast && !t.unicast),
            "a multicast addr-list entry must be classified non-unicast"
        );
        assert!(
            targets.iter().any(|t| t.ep.addr == host && t.unicast),
            "a plain host addr-list entry must be classified unicast"
        );
    }

    /// AUTO_ADDR_LIST=YES (the default) adds each NIC's directed broadcast,
    /// never the limited broadcast pvxs's `expandAddrList` has no part in,
    /// and the configured extras are appended.
    #[cfg(tokio_backend)]
    #[test]
    fn search_targets_auto_on_is_expand_addr_list_and_extras() {
        let extra: SocketAddr = "10.0.0.5:5076".parse().unwrap();
        let targets = targets_on_this_host(5076, true, &[extra.into()], &[]);
        // pvxs `removeDups` (`config.cpp:636`): two addresses in one subnet
        // give one broadcast address twice.
        let mut want = vec![extra];
        for addr in crate::config::env::expand_addr_list(&[Ipv4Addr::UNSPECIFIED], 5076) {
            if !want.contains(&addr) {
                want.push(addr);
            }
        }
        assert_eq!(target_addrs(&targets), want);
        assert!(
            targets.iter().all(|t| t.unicast == (t.ep.addr == extra)),
            "auto entries go bit-clear, the host extra unicast: {targets:?}"
        );
        assert!(
            targets.iter().any(|t| t.ep.addr == extra && t.unicast),
            "configured extras are always included and classified unicast"
        );
    }

    /// PVA parity: the default auto-address path (AUTO_ADDR_LIST=YES, no
    /// EPICS_PVA_INTF_ADDR_LIST) must NOT inject an implicit 127.0.0.1
    /// unicast target. pvxs's expandAddrList returns only discovered
    /// broadcast addresses (`config.cpp:624-651` → `evhelper.cpp:625-661`);
    /// loopback-only discovery requires an explicit address-list entry,
    /// which arrives via `extra_targets`, not the auto path.
    #[cfg(tokio_backend)]
    #[test]
    fn search_targets_default_auto_path_has_no_implicit_loopback() {
        let lo = SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), 5076);
        let targets = targets_on_this_host(5076, true, &[], &[]);
        assert!(
            !target_addrs(&targets).contains(&lo),
            "default auto-address path must not inject an implicit loopback target: {targets:?}"
        );
        // An explicit EPICS_PVA_ADDR_LIST=127.0.0.1 entry (carried in
        // extra_targets) still reaches loopback — the parity-correct path.
        let with_explicit = targets_on_this_host(5076, true, &[lo.into()], &[]);
        assert!(
            target_addrs(&with_explicit).contains(&lo),
            "explicit addr-list loopback entry must still target loopback: {with_explicit:?}"
        );
    }

    /// Each `fromEnv` owner logs an invalid port once, at pvxs's level and
    /// logger: WARN on `pvxs.client.setup`, ERR on `pvxs.server.setup`.
    #[test]
    fn invalid_ports_log_once_per_from_env() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_BROADCAST_PORT", "0"),
            ("EPICS_PVA_SERVER_PORT", "[::1"),
        ]) {
            return;
        }

        let logged = |f: &dyn Fn()| {
            let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
            f();
            errlog
                .finish()
                .iter()
                .filter_map(|m| m.split_once(' ').map(|(_time, line)| line))
                .collect::<String>()
        };
        let client = logged(&|| {
            let cfg = ClientSearchConfig::from_env();
            assert_eq!((cfg.broadcast_port, cfg.server_port), (5076, 5075));
        });
        assert_eq!(
            client,
            "WARN pvxs.client.setup\n     ignoring EPICS_PVA_BROADCAST_PORT=0\n\
             WARN pvxs.client.setup\n     EPICS_PVA_SERVER_PORT invalid integer : \
             Invalid input : \"[::1\"\n"
        );
        let server = logged(&|| {
            let cfg = crate::server_native::PvaServerConfig::isolated()
                .with_env()
                .unwrap();
            assert_eq!(cfg.udp_port, 0);
        });
        assert_eq!(
            server,
            "ERR pvxs.server.setup\n     EPICS_PVA_SERVER_PORT invalid integer : \
             Invalid input : \"[::1\"\n"
        );
    }

    /// A client builder reads the environment once, in pvxs `_fromDefs` order
    /// (`config.cpp:552-599`): ports, lists, the bool, then `CONN_TMO`.
    #[test]
    fn a_builder_logs_the_client_env_once_in_from_defs_order() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_BROADCAST_PORT", "0x"),
            ("EPICS_PVA_AUTO_ADDR_LIST", "maybe"),
            ("EPICS_PVA_CONN_TMO", "abc"),
        ]) {
            return;
        }

        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let client = crate::client_native::context::PvaClient::builder().build();
        let heard: String = errlog
            .finish()
            .iter()
            .filter_map(|m| m.split_once(' ').map(|(_time, line)| line))
            .collect();
        assert_eq!(client.config().udp_port, 5076);
        assert_eq!(
            heard,
            "WARN pvxs.client.setup\n     EPICS_PVA_BROADCAST_PORT invalid integer : \
             Extraneous characters after integer: \"0x\"\n\
             ERR pvxs.config EPICS_PVA_AUTO_ADDR_LIST invalid bool value (YES/NO) : 'maybe'\n\
             ERR pvxs.server.setup\n     EPICS_PVA_CONN_TMO invalid double value : 'abc'\n"
        );
    }

    /// `ClientSearchConfig::from_env` seeds every UDP-discovery field from
    /// the `EPICS_PVA_*` environment — the default a `PvaClientBuilder`
    /// starts from (pvxs `Config::fromEnv`, `config.cpp`). The address list
    /// is parsed against the configured broadcast port, not 5076.
    #[test]
    fn client_search_config_from_env_reads_pva_vars() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_BROADCAST_PORT", "5099"),
            ("EPICS_PVA_SERVER_PORT", "5098"),
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", "10.0.0.7 192.168.1.9:5080"),
            ("EPICS_PVA_INTF_ADDR_LIST", "127.0.0.1"),
        ]) {
            return;
        }

        let cfg = ClientSearchConfig::from_env();
        assert_eq!(
            cfg.interfaces,
            vec![crate::config::Endpoint::from(
                "127.0.0.1:0".parse::<SocketAddr>().unwrap()
            )]
        );
        assert_eq!(cfg.broadcast_port, 5099, "broadcast_port from env");
        assert_eq!(cfg.server_port, 5098, "server_port from env");
        assert!(!cfg.auto_addr_list, "AUTO_ADDR_LIST=NO disables auto");
        // The port-less entry inherits the broadcast port; the explicit
        // `:5080` entry keeps its own (pvxs `split_addr_into(.., udp_port)`).
        assert!(
            cfg.addr_list
                .iter()
                .any(|e| e.addr == "10.0.0.7:5099".parse().unwrap()),
            "port-less addr-list entry must inherit broadcast_port 5099: {:?}",
            cfg.addr_list
        );
        assert!(
            cfg.addr_list
                .iter()
                .any(|e| e.addr == "192.168.1.9:5080".parse().unwrap()),
            "explicit-port addr-list entry must keep its port: {:?}",
            cfg.addr_list
        );
    }

    // ── TCP name-server readiness gate (no replayed backlog) ────────────────

    /// One-name helper mirroring the production single-PV NS forward:
    /// pack the name into one datagram and forward it to ready connections.
    fn ns_forward_one(handles: &[NsHandle], codec: &PvaCodec, sid: u32, pv_name: &str) {
        let mut frame = SearchFrame::new(codec);
        frame.begin(SEARCH_SEQ, &["tcp"]);
        frame.push(sid, pv_name, MAX_SEARCH_PAYLOAD);
        frame.finish();
        ns_forward(handles, &mut frame);
    }

    #[test]
    fn ns_search_to_ready_skips_not_ready_and_keeps_no_backlog() {
        let codec = PvaCodec { big_endian: false };
        let (tx, mut rx) = our_mpsc::channel::<Vec<u8>>(64);
        let ready = Arc::new(AtomicBool::new(false));
        let handles = vec![NsHandle {
            tx,
            ready: Arc::clone(&ready),
            queued_bytes: Arc::new(AtomicUsize::new(0)),
        }];

        // NS offline/handshaking: ticks far exceeding the channel capacity must
        // not buffer a single frame, so there is nothing to burst on reconnect.
        for sid in 0..200u32 {
            ns_forward_one(&handles, &codec, sid, "PV:NS");
        }
        assert!(
            rx.try_recv().is_err(),
            "no SEARCH may be queued while the NS is not ready"
        );

        // NS validated: only the current tick is written, once.
        ready.store(true, Ordering::SeqCst);
        ns_forward_one(&handles, &codec, 42, "PV:NS");
        assert!(
            rx.try_recv().is_ok(),
            "the current-tick SEARCH is delivered once the NS is ready"
        );
        assert!(
            rx.try_recv().is_err(),
            "exactly one current-tick frame, no replayed stale backlog"
        );
    }

    #[test]
    fn ns_search_to_ready_targets_only_ready_connections() {
        let codec = PvaCodec { big_endian: false };
        let (tx_a, mut rx_a) = our_mpsc::channel::<Vec<u8>>(64);
        let (tx_b, mut rx_b) = our_mpsc::channel::<Vec<u8>>(64);
        let handles = vec![
            NsHandle {
                tx: tx_a,
                ready: Arc::new(AtomicBool::new(true)),
                queued_bytes: Arc::new(AtomicUsize::new(0)),
            },
            NsHandle {
                tx: tx_b,
                ready: Arc::new(AtomicBool::new(false)),
                queued_bytes: Arc::new(AtomicUsize::new(0)),
            },
        ];
        ns_forward_one(&handles, &codec, 7, "PV:X");
        assert!(rx_a.try_recv().is_ok(), "ready NS receives the SEARCH");
        assert!(
            rx_b.try_recv().is_err(),
            "not-ready NS is skipped this tick"
        );
    }

    /// pvxs skips a name server for a tick once its TCP output buffer exceeds
    /// 64 KiB (`evbuffer_get_length(tx) > 64*1024`, src/client.cpp:1229-1232). The
    /// engine's gate must be byte-aware, not a frame count: an empty channel
    /// (zero frames queued) with an over-threshold byte backlog is still
    /// skipped, and a delivered frame adds its own byte length to the backlog.
    #[test]
    fn ns_forward_gate_is_byte_based_not_frame_count() {
        let codec = PvaCodec { big_endian: false };
        let (tx, mut rx) = our_mpsc::channel::<Vec<u8>>(64);
        let ready = Arc::new(AtomicBool::new(true));
        let queued_bytes = Arc::new(AtomicUsize::new(0));
        let handles = vec![NsHandle {
            tx,
            ready: Arc::clone(&ready),
            queued_bytes: Arc::clone(&queued_bytes),
        }];

        // Channel is empty (0 frames), but the byte backlog already exceeds the
        // 64 KiB gate: pvxs skips the NS for the tick on queued bytes alone, so
        // a frame-count gate (which would see an empty channel) is wrong here.
        queued_bytes.store(NS_TX_MAX_QUEUED_BYTES + 1, Ordering::SeqCst);
        ns_forward_one(&handles, &codec, 1, "PV:GATE");
        assert!(
            rx.try_recv().is_err(),
            "over-budget queued bytes must skip the tick even with an empty channel"
        );

        // Drained back under the threshold: the next tick is delivered and the
        // frame's own length is tracked in the backlog (bytes, not a count).
        queued_bytes.store(0, Ordering::SeqCst);
        ns_forward_one(&handles, &codec, 2, "PV:GATE");
        let frame = rx.try_recv().expect("under-budget tick is delivered");
        assert_eq!(
            queued_bytes.load(Ordering::SeqCst),
            frame.len(),
            "the delivered frame's byte length is added to the queued-byte backlog"
        );
    }

    /// A burst packs each datagram once and sends every destination the
    /// same datagrams: as few as fit MAX_SEARCH_PAYLOAD, every name once in
    /// order, stamped with `search_seq`, and differing only in what was
    /// written for the destination — the Unicast bit and, for a name
    /// server, no response port.
    #[epics_macros_rs::epics_test]
    async fn a_burst_sends_every_destination_the_same_datagrams() {
        let target = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("target");
        target
            .set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("read timeout");
        let list = SearchAddrList {
            extra_targets: vec![Endpoint::from(target.local_addr().expect("target addr"))],
            client_interfaces: Vec::new(),
            broadcast_port: 0,
            auto_addr_list: false,
        };
        let host = HostIfaces {
            v4: vec![broadcast_nic(
                Ipv4Addr::new(192, 0, 2, 1),
                Ipv4Addr::LOCALHOST,
            )],
            names: Some(Default::default()),
        };
        let mut transport = SearchTransport::Udp(Box::new(UdpTransport {
            search_sockets: unreplaced_sockets().await,
            beacons: Beacons::none(),
            destinations: SearchDestinations::new(list, Ok(host)),
        }));
        let port = match &transport {
            SearchTransport::Udp(u) => u.response_port(),
            SearchTransport::NameServersOnly => unreachable!(),
        };
        let (tx, mut ns_rx) = our_mpsc::channel::<Vec<u8>>(64);
        let name_server = NsHandle {
            tx,
            ready: Arc::new(AtomicBool::new(true)),
            queued_bytes: Arc::new(AtomicUsize::new(0)),
        };
        let entries: Vec<(u32, String)> = (0..400)
            .map(|i| (i, format!("PV:LONGISH:NAME:NUMBER:{i:05}")))
            .collect();
        let codec = PvaCodec::new();
        send_searches(
            &mut transport,
            &mut SearchFrame::new(&codec),
            offered(&ClientTls::Off),
            &entries,
            std::slice::from_ref(&name_server),
            &mut ReplyState::new().replies(),
        )
        .await;

        let mut rest = &entries[..];
        let mut datagrams = 0;
        let mut buf = [0u8; 2048];
        while let Ok(to_ns) = ns_rx.try_recv() {
            datagrams += 1;
            let n = target.recv(&mut buf).expect("the UDP datagram");
            let to_udp = &buf[..n];
            assert!(to_udp.len() <= MAX_SEARCH_PAYLOAD);
            let count = usize::from(u16::from_le_bytes([to_udp[39], to_udp[40]]));
            let names: Vec<(u32, &str)> = rest[..count]
                .iter()
                .map(|(cid, name)| (*cid, name.as_str()))
                .collect();
            assert_eq!(
                to_udp,
                codec.build_search_batch(SEARCH_SEQ, &names, [0; 4], port, false)
            );
            assert_eq!(
                to_ns,
                codec.build_search_batch(SEARCH_SEQ, &names, [0; 4], 0, true)
            );
            rest = &rest[count..];
        }
        assert!(rest.is_empty(), "{} names never went out", rest.len());
        assert!(datagrams > 1, "the burst fit one datagram");
    }

    /// A read that fails, as one does once for an ICMP error, does not end
    /// a drain: the reply queued behind it is applied, and only `WouldBlock`
    /// or the read limit stops it.
    #[test]
    fn a_failed_read_leaves_the_replies_behind_it_to_the_drain() {
        let mut state = ReplyState::new();
        let (tx, mut answered) = oneshot::channel::<SearchHit>();
        state.pending.insert(
            1,
            Pending {
                pv_name: "PV1".into(),
                responder: Responder::Single(tx.into()),
                n_search: 1,
                bucket: Some(0),
            },
        );
        let reply = crate::server_native::search::build_search_response_proto(
            [0xAB; 12],
            SEARCH_SEQ,
            5075,
            &[1],
            ByteOrder::Little,
            "tcp",
        );
        let reads = std::cell::RefCell::new(std::collections::VecDeque::from([
            Err(std::io::ErrorKind::ConnectionRefused),
            Ok(reply),
        ]));
        let applied = state.replies().drain(SEARCH_RX_BATCH, |buf| {
            match reads.borrow_mut().pop_front() {
                Some(Ok(bytes)) => {
                    buf[..bytes.len()].copy_from_slice(&bytes);
                    Ok(SearchDatagram {
                        n: bytes.len(),
                        src: SocketAddr::from((Ipv4Addr::LOCALHOST, 5076)),
                        iface_ip: None,
                        pktinfo: None,
                        drops: 0,
                    })
                }
                Some(Err(kind)) => Err(kind.into()),
                None => Err(std::io::ErrorKind::WouldBlock.into()),
            }
        });
        assert_eq!(applied, 1);
        assert!(answered.try_recv().is_ok(), "the reply was not applied");

        let failed = std::cell::Cell::new(0);
        let applied = state.replies().drain(SEARCH_RX_BATCH, |_| {
            failed.set(failed.get() + 1);
            Err(std::io::ErrorKind::ConnectionRefused.into())
        });
        assert_eq!((applied, failed.get()), (0, SEARCH_RX_BATCH));
    }

    /// A burst reads the replies queued while it sends: more than one read
    /// takes are all applied by the time it ends, with no receive between.
    #[epics_macros_rs::epics_test]
    async fn a_burst_reads_the_replies_that_arrive_while_it_sends() {
        let server = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("server");
        let mut transport = SearchTransport::Udp(Box::new(UdpTransport {
            search_sockets: unreplaced_sockets().await,
            beacons: Beacons::none(),
            destinations: SearchDestinations::new(
                SearchAddrList {
                    extra_targets: vec![Endpoint::from(server.local_addr().expect("server addr"))],
                    client_interfaces: Vec::new(),
                    broadcast_port: 0,
                    auto_addr_list: false,
                },
                Ok(HostIfaces {
                    v4: Vec::new(),
                    names: Some(Default::default()),
                }),
            ),
        }));
        let reply_to = match &transport {
            SearchTransport::Udp(u) => SocketAddr::from((Ipv4Addr::LOCALHOST, u.response_port())),
            SearchTransport::NameServersOnly => unreachable!(),
        };
        let queued = 3 * SEARCH_RX_BATCH;
        let mut state = ReplyState::new();
        let mut awaiting = Vec::new();
        for sid in 0..queued as u32 {
            let (tx, rx) = oneshot::channel::<SearchHit>();
            awaiting.push(rx);
            state.pending.insert(
                sid,
                Pending {
                    pv_name: format!("PV{sid}"),
                    responder: Responder::Single(tx.into()),
                    n_search: 1,
                    bucket: Some(0),
                },
            );
            let reply = crate::server_native::search::build_search_response_proto(
                [0xAB; 12],
                SEARCH_SEQ,
                5075,
                &[sid],
                ByteOrder::Little,
                "tcp",
            );
            server.send_to(&reply, reply_to).expect("queue a reply");
        }
        let entries: Vec<(u32, String)> = (0..400)
            .map(|i| (1000 + i, format!("PV:LONGISH:NAME:NUMBER:{i:05}")))
            .collect();
        send_searches(
            &mut transport,
            &mut SearchFrame::new(&PvaCodec::new()),
            offered(&ClientTls::Off),
            &entries,
            &[],
            &mut state.replies(),
        )
        .await;
        let answered = awaiting
            .iter_mut()
            .filter_map(|rx| rx.try_recv().ok())
            .count();
        assert_eq!(answered, queued, "replies left unread by the burst");
        assert!(state.pending.is_empty());
    }

    /// The receive arm reads the datagrams queued behind the one it woke
    /// for, up to pvxs's 40 a wakeup, and leaves the rest for its next.
    #[epics_macros_rs::epics_test]
    async fn the_receive_arm_reads_a_batch_per_wakeup() {
        let server = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("server");
        let transport = SearchTransport::Udp(Box::new(UdpTransport {
            search_sockets: unreplaced_sockets().await,
            beacons: Beacons::none(),
            destinations: SearchDestinations::new(
                SearchAddrList {
                    extra_targets: Vec::new(),
                    client_interfaces: Vec::new(),
                    broadcast_port: 0,
                    auto_addr_list: false,
                },
                Ok(HostIfaces {
                    v4: Vec::new(),
                    names: Some(Default::default()),
                }),
            ),
        }));
        let reply_to = match &transport {
            SearchTransport::Udp(u) => SocketAddr::from((Ipv4Addr::LOCALHOST, u.response_port())),
            SearchTransport::NameServersOnly => unreachable!(),
        };
        let queued = SEARCH_RX_BATCH + SEARCH_RX_BATCH / 4;
        let mut state = ReplyState::new();
        for sid in 0..queued as u32 {
            let (tx, _) = oneshot::channel::<SearchHit>();
            state.pending.insert(
                sid,
                Pending {
                    pv_name: format!("PV{sid}"),
                    responder: Responder::Single(tx.into()),
                    n_search: 1,
                    bucket: Some(0),
                },
            );
            let reply = crate::server_native::search::build_search_response_proto(
                [0xAB; 12],
                SEARCH_SEQ,
                5075,
                &[sid],
                ByteOrder::Little,
                "tcp",
            );
            server.send_to(&reply, reply_to).expect("queue a reply");
        }
        let mut wakeups = Vec::new();
        let mut left = queued;
        while left > 0 {
            let (n, peer) = transport
                .recv_search(&mut state.buf)
                .await
                .expect("a queued reply");
            let applied = transport.read_batch_v4(&mut state.replies(), n, peer);
            wakeups.push(applied);
            left -= applied;
            assert_eq!(state.pending.len(), left);
        }
        assert_eq!(wakeups, [SEARCH_RX_BATCH, queued - SEARCH_RX_BATCH]);
    }

    /// How a SEARCH reached the local server's socket.
    #[cfg(not(epics_embedded_target))]
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum Via {
        Direct,
        /// Through the ORIGIN_TAG group, under this tag.
        Forward(Option<Ipv4Addr>),
    }

    /// The SEARCHES copies, `(cid, how)`, that a local server's SEARCH socket
    /// co-bound with the engine's beacon listener receives when one SEARCH
    /// per cid, `unicast`-flagged or not, is sent to `dest(nic)` on its port
    /// from its own source port (spreading the kernel's 4-tuple hash). Reads
    /// until `done(nic, copies)` holds or 3 s pass; returns the destination. `nic` is an up non-loopback interface,
    /// which both backends' listeners bind (the host arm skips loopback).
    #[cfg(not(epics_embedded_target))]
    async fn search_copies_at_a_cobound_server(
        dest: impl Fn(&epics_base_rs::net::IfaceV4) -> Option<Ipv4Addr>,
        unicast: bool,
        done: impl Fn(Ipv4Addr, &[(u32, Via)]) -> bool,
    ) -> (Ipv4Addr, Vec<(u32, Via)>) {
        use socket2::{Domain, Protocol, Socket, Type};

        let (nic, dest) = epics_base_rs::net::iface_v4::enumerate()
            .expect("enumerate interfaces")
            .into_iter()
            .filter(|i| i.is_up() && !i.is_loopback())
            .find_map(|i| Some((i.ip, dest(&i)?)))
            .expect("this test needs one up non-loopback IPv4 interface with that destination");
        // A local server's SEARCH socket as pvxs and both rs drivers bind it:
        // wildcard, port-shared, a member of the loopback ORIGIN_TAG group.
        // Its own number is picked before the reuse options, as `bind_fanout`
        // does, so it is nobody else's group.
        let server = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP)).unwrap();
        server
            .bind(&SocketAddr::from((Ipv4Addr::UNSPECIFIED, 0)).into())
            .unwrap();
        server.set_reuse_address(true).unwrap();
        #[cfg(unix)]
        server.set_reuse_port(true).unwrap();
        epics_base_rs::net::enable_loopback_mcast(socket2::SockRef::from(&server));
        let server: std::net::UdpSocket = server.into();
        server.set_nonblocking(true).unwrap();
        let port = server.local_addr().unwrap().port();

        let _engine = SearchEngine::spawn_with_config(
            &crate::test_reactor(),
            ClientSearchConfig {
                addr_list: Vec::new(),
                auto_addr_list: false,
                broadcast_port: port,
                server_port: 5075,
                interfaces: Vec::new(),
                share_udp: false,
            },
            Vec::new(),
            Vec::new(),
            epics_base_rs::types::PvString::default(),
            epics_base_rs::types::PvString::default(),
            Duration::from_secs(1),
        )
        .await
        .expect("spawn engine");

        let codec = PvaCodec { big_endian: false };
        let senders: Vec<std::net::UdpSocket> = (0..SEARCHES)
            .map(|_| {
                let tx = std::net::UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).unwrap();
                tx.set_broadcast(true).unwrap();
                tx
            })
            .collect();
        for (cid, tx) in (0..SEARCHES).zip(&senders) {
            let frame = codec.build_search_batch(cid, &[(cid, "X")], [0; 4], 5076, unicast);
            tx.send_to(&frame, (dest, port)).unwrap();
        }

        let mut copies = Vec::new();
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(Duration::from_secs(3));
        let mut buf = [0u8; 1500];
        while !done(nic, &copies) && Instant::now() < deadline {
            match server.recv_from(&mut buf) {
                Ok((n, _)) => {
                    let (via, frame) = match PvaCodec::try_peel_origin_tag(&buf[..n]) {
                        Some((tag, inner)) => (Via::Forward(tag), inner),
                        None => (Via::Direct, &buf[..n]),
                    };
                    if let Some(req) = crate::server_native::search::parse_search_request(frame) {
                        copies.extend(req.queries.iter().map(|(cid, _)| (*cid, via)));
                    }
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    sleep(Duration::from_millis(10)).await;
                }
                Err(e) => panic!("server recv: {e}"),
            }
        }
        (dest, copies)
    }

    #[cfg(not(epics_embedded_target))]
    const SEARCHES: u32 = 16;

    /// The cids of `copies` a server listening on `nic` takes: direct, or
    /// forwarded under a tag naming it (`udp_collector.cpp:451`).
    #[cfg(not(epics_embedded_target))]
    fn taken_at(nic: Ipv4Addr, copies: &[(u32, Via)]) -> HashSet<u32> {
        copies
            .iter()
            .filter(|(_, via)| matches!(via, Via::Direct) || *via == Via::Forward(Some(nic)))
            .map(|&(cid, _)| cid)
            .collect()
    }

    /// The engine's beacon listener co-binds the SEARCH port in a local
    /// server's `SO_REUSEPORT` group, so the kernel hands it a share of the
    /// SEARCHes sent to this host's address. Each must still reach the
    /// server — directly, or through the ORIGIN_TAG group the listener
    /// forwards it to, tagged with that destination, as every pvxs collector
    /// does — whether or not it carries the unicast flag: pvxs forwards by
    /// destination (`udp_collector.cpp:286-306`, `:385-396`).
    #[cfg(not(epics_embedded_target))]
    #[epics_macros_rs::epics_test]
    async fn a_search_to_this_host_the_beacon_listener_takes_still_reaches_the_server() {
        for unicast in [true, false] {
            let (nic, copies) = search_copies_at_a_cobound_server(
                |i| Some(i.ip),
                unicast,
                |nic, c| taken_at(nic, c).len() == SEARCHES as usize,
            )
            .await;
            let reached = taken_at(nic, &copies);
            assert_eq!(
                reached.len(),
                SEARCHES as usize,
                "SEARCHes (unicast flag {unicast}) to {nic} the server never saw: {:?}",
                (0..SEARCHES)
                    .filter(|c| !reached.contains(c))
                    .collect::<Vec<_>>()
            );
        }
    }

    /// A SEARCH to the subnet broadcast reaches every socket on the port, the
    /// server's among them, so the beacon listener MUST NOT forward it even
    /// when it is unicast-flagged: pvxs classifies it `Broadcast` by
    /// destination, and a forward would have the server answer it twice.
    #[cfg(not(epics_embedded_target))]
    #[epics_macros_rs::epics_test]
    async fn a_flagged_search_to_the_subnet_broadcast_is_not_forwarded() {
        let (bcast, copies) = search_copies_at_a_cobound_server(
            |i| i.dest.filter(|_| i.is_broadcast()),
            true,
            |_, _| false,
        )
        .await;
        let forwarded: Vec<_> = copies
            .iter()
            .filter(|(_, via)| *via != Via::Direct)
            .collect();
        assert!(
            forwarded.is_empty(),
            "SEARCHes to {bcast} forwarded: {forwarded:?}"
        );
        let direct: HashSet<u32> = copies.iter().map(|&(cid, _)| cid).collect();
        assert_eq!(
            direct.len(),
            SEARCHES as usize,
            "the server's own socket takes every broadcast: {copies:?}"
        );
    }

    /// `run_engine` with no transport and no name servers, driven on a plain
    /// thread with no runtime, so every sleep lands on the background timer.
    /// `on_thread` runs on that thread first.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (the runtime only mints the tokio Reactor and is cfg(tokio_backend)).
    fn idle_engine(
        on_thread: impl FnOnce() + Send + 'static,
    ) -> (our_mpsc::Sender<SearchCommand>, std::thread::JoinHandle<()>) {
        idle_engine_until(Default::default(), on_thread)
    }

    fn idle_engine_until(
        closed: tokio_util::sync::CancellationToken,
        on_thread: impl FnOnce() + Send + 'static,
    ) -> (our_mpsc::Sender<SearchCommand>, std::thread::JoinHandle<()>) {
        #[cfg(tokio_backend)]
        let rt = tokio::runtime::Builder::new_current_thread()
            .build()
            .unwrap();
        #[cfg(tokio_backend)]
        let reactor = {
            let _entered = rt.enter();
            crate::test_reactor()
        };
        #[cfg(exec_backend)]
        let reactor = crate::test_reactor();
        let (cmd_tx, cmd_rx) = our_mpsc::channel(256);
        let engine = std::thread::spawn(move || {
            #[cfg(tokio_backend)]
            let _rt = rt;
            on_thread();
            epics_base_rs::runtime::task::block_on_sync(run_engine(
                reactor,
                cmd_rx,
                our_mpsc::unbounded_channel().1,
                SearchTransport::NameServersOnly,
                no_name_servers(),
                ClientTls::Off,
                Shared {
                    beacons: BeaconTracker::new(),
                    ignore_guids: IgnoreGuids::default(),
                    closed,
                },
            ))
            .expect("a plain thread parks")
        });
        (cmd_tx, engine)
    }

    fn tell(cmd_tx: &our_mpsc::Sender<SearchCommand>, command: SearchCommand) {
        epics_base_rs::runtime::task::block_on_sync(cmd_tx.send(command))
            .expect("a plain thread parks")
            .expect("the engine runs")
    }

    /// The send of the last search is under way when the engine ends: it is
    /// stalled as it gets the memory for its message, with the others still in
    /// the queue.
    #[test]
    fn a_search_asked_for_as_the_engine_ends_is_answered() {
        const BEFORE: usize = 32;

        let closed = tokio_util::sync::CancellationToken::new();
        let (go, held) = std::sync::mpsc::channel::<()>();
        let (cmd_tx, engine) = idle_engine_until(closed.clone(), move || {
            let _ = held.recv_timeout(fact_budget::FACT_BUDGET);
        });
        let gate = alloc_count::stall::Gate::leaked();
        let asker = {
            let cmd_tx = cmd_tx.clone();
            std::thread::spawn(move || {
                let ask = |n| {
                    let (responder, answer) = oneshot::channel();
                    let find = SearchCommand::Find {
                        pv_name: "dut".into(),
                        responder,
                        reason: SearchReason::Reconnect,
                    };
                    if n == BEFORE {
                        gate.arm_this_thread(size_of::<SearchCommand>());
                    }
                    let _ = epics_base_rs::runtime::task::block_on_sync(cmd_tx.send(find))
                        .expect("a plain thread parks");
                    answer
                };
                (0..=BEFORE).map(ask).collect::<Vec<_>>()
            })
        };
        gate.wait_stalled("the search allocated nothing");
        closed.cancel();
        drop(go);
        alloc_count::stall::wait_for(|| cmd_tx.is_closed(), "the engine never ended");
        gate.release();
        engine.join().unwrap();
        for (n, mut answer) in asker.join().unwrap().into_iter().enumerate() {
            assert!(
                matches!(answer.try_recv(), Err(oneshot::error::TryRecvError::Closed)),
                "search {n} was never answered"
            );
        }
    }

    /// A loop pass that moves no deadline arms no timer: each engine sleep is
    /// held across passes and re-armed only when its deadline moves, and the
    /// background timer counts the arms.
    #[test]
    fn a_pass_that_moves_no_deadline_arms_no_timer() {
        // The arm count is the process's background timer's.
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (cmd_tx, engine) = idle_engine(|| {});
        let round_trip = || {
            let (responder, rx) = oneshot::channel();
            tell(&cmd_tx, SearchCommand::Subscribe { responder });
            rx.blocking_recv().unwrap();
        };
        round_trip();
        // The search tick and the beacon clean are armed by the first pass
        // that polls them, which one answering a command first is not.
        let armed = std::time::Instant::now();
        while epics_base_rs::runtime::task::background_timer_scheduled_total() < 2 {
            assert!(
                armed.elapsed() < fact_budget::FACT_BUDGET,
                "standing timers never armed"
            );
            std::thread::yield_now();
        }
        let before = epics_base_rs::runtime::task::background_timer_scheduled_total();
        for _ in 0..8 {
            tell(
                &cmd_tx,
                SearchCommand::Cancel {
                    pv_name: "absent".into(),
                },
            );
        }
        round_trip();
        assert_eq!(
            epics_base_rs::runtime::task::background_timer_scheduled_total() - before,
            0,
            "timers armed by nine passes that moved no deadline"
        );
        drop(cmd_tx);
        engine.join().unwrap();
    }

    /// A subscriber goes with its reader, without an event to find it gone.
    /// Closing a receiver is to its senders what dropping it is.
    #[test]
    fn a_discover_subscriber_goes_with_its_reader() {
        let (cmd_tx, engine) = idle_engine(|| {});
        let subscribe = || {
            let (responder, rx) = oneshot::channel();
            tell(&cmd_tx, SearchCommand::Subscribe { responder });
            rx.blocking_recv().unwrap()
        };
        let mut kept = subscribe();
        let mut gone = subscribe();
        gone.close();
        let start = std::time::Instant::now();
        while gone.sender_strong_count() > 0 {
            assert!(
                start.elapsed() < fact_budget::FACT_BUDGET,
                "the engine kept a subscriber nobody reads"
            );
            std::thread::yield_now();
        }
        let server = SocketAddr::from(([127, 0, 0, 1], 1));
        tell(
            &cmd_tx,
            SearchCommand::BeaconObserved {
                server,
                guid: [7; 12],
            },
        );
        assert!(matches!(
            kept.blocking_recv(),
            Some(Discovered::Online { server: s, .. }) if s == server
        ));
        drop(cmd_tx);
        engine.join().unwrap();
    }

    /// A search still awaited survives another search for its name and a
    /// cache clear or cancel of it: on the shared engine either may come from
    /// another client. Only a dropped request is reaped.
    #[test]
    fn a_search_still_awaited_is_never_cancelled_by_another_command() {
        use tokio::sync::oneshot::error::TryRecvError;

        let (cmd_tx, engine) = idle_engine(|| {});
        let find = || {
            let (responder, rx) = oneshot::channel();
            tell(
                &cmd_tx,
                SearchCommand::Find {
                    pv_name: "dut".into(),
                    responder,
                    reason: SearchReason::Reconnect,
                },
            );
            rx
        };
        let round_trip = || {
            let (responder, rx) = oneshot::channel();
            tell(&cmd_tx, SearchCommand::Subscribe { responder });
            rx.blocking_recv().unwrap();
        };
        let mut first = find();
        let mut second = find();
        let dropped = find();
        drop(dropped);
        tell(
            &cmd_tx,
            SearchCommand::CacheClear {
                pv_name: "dut".into(),
            },
        );
        tell(
            &cmd_tx,
            SearchCommand::CacheClear {
                pv_name: String::new(),
            },
        );
        tell(
            &cmd_tx,
            SearchCommand::Cancel {
                pv_name: "dut".into(),
            },
        );
        round_trip();
        assert!(matches!(first.try_recv(), Err(TryRecvError::Empty)));
        assert!(matches!(second.try_recv(), Err(TryRecvError::Empty)));
        drop(cmd_tx);
        engine.join().unwrap();
    }

    /// A deadline gone drops its held sleep. Kept, a fired sleep stays ready
    /// and its `select!` arm wins every pass.
    #[test]
    fn a_gone_deadline_drops_the_held_sleep() {
        let mut held = Some(Sleep::until(
            epics_libcom_rs::runtime::task::deadline_from_now(Duration::from_secs(3600)),
        ));
        hold_until(&mut held, None);
        assert!(held.is_none());
    }

    /// Once the initial-search window has flushed, nothing is due before the
    /// next search tick and the engine parks. Read from the engine thread's
    /// CPU time in USER_HZ ticks, 10 ms on Linux.
    #[cfg(target_os = "linux")]
    #[test]
    fn the_engine_parks_after_the_initial_window() {
        let (stat_tx, stat_rx) = std::sync::mpsc::channel();
        let (cmd_tx, engine) = idle_engine(move || {
            let me = std::fs::read_link("/proc/thread-self").unwrap();
            stat_tx
                .send(format!("/proc/{}/stat", me.display()))
                .unwrap();
        });
        let stat = stat_rx.recv().unwrap();
        let cpu_ticks = || -> u64 {
            let line = std::fs::read_to_string(&stat).unwrap();
            // utime and stime, fields 14 and 15, after the parenthesised comm.
            let after_comm = &line[line.rfind(')').unwrap() + 2..];
            let f: Vec<&str> = after_comm.split_whitespace().collect();
            f[11].parse::<u64>().unwrap() + f[12].parse::<u64>().unwrap()
        };
        let (responder, _unanswered) = oneshot::channel();
        tell(
            &cmd_tx,
            SearchCommand::Find {
                pv_name: "absent".into(),
                responder,
                reason: SearchReason::Initial,
            },
        );
        std::thread::sleep(10 * INITIAL_SEARCH_DELAY);
        let before = cpu_ticks();
        std::thread::sleep(Duration::from_millis(500));
        let spent = cpu_ticks() - before;
        assert!(
            spent < 15,
            "the engine ran {spent} ticks of a 50-tick idle window"
        );
        drop(cmd_tx);
        engine.join().unwrap();
    }
}
