//! [`PvaServerConfig`] — the server's configuration record.
//!
//! Target-neutral, and deliberately its own module rather than part of
//! `super::runtime`. The config is named in the signature of eight
//! production functions in [`super::tcp`], which is protocol code with no
//! socket in it and therefore has to compile for RTEMS; `runtime` is the
//! host-only async driver that binds the listeners. Leaving the config in
//! `runtime` made the whole protocol layer inherit the host gate through one
//! type reference.
//!
//! Nothing here touches the network. The fields describe *what* to bind and
//! *how* to behave once bound; `runtime` (host) and the blocking driver
//! (RTEMS) each read the same record.
//!
//! `super::runtime` also re-exports `PvaServerConfig`, so every existing
//! `server_native::runtime::PvaServerConfig` path still resolves on a hosted
//! build. The short `server_native::PvaServerConfig` comes from HERE, not
//! from `runtime`: routing it through the host-only module deleted the name
//! on every embedded target even though this module compiles for all of them.

use std::net::{IpAddr, Ipv4Addr, SocketAddr};
use std::time::Duration;

use super::search_engine::ServerInterfaces;
use super::serv_iface::TcpRequests;
use crate::liveness_clock::LivenessClock;
use crate::pvxs_log;

/// Default ceiling on a single inbound message
/// ([`PvaServerConfig::max_message_size`]): **16 MiB**.
///
/// The number is not chosen here — it is the one this workspace already gives
/// as its answer to "the largest body we will allocate because a remote header
/// said so". `epics_ca_rs::protocol::MAX_FRAME_BODY_BYTES` is the same 16 MiB,
/// documented there as a Tier 2 deviation standing in for C's *no limit* (C's
/// CA server is genuinely unbounded by default — `casExpandBuffer`
/// `rsrv/caservertask.c:1326-1358` only consults `rsrvSizeofLargeBufTCP` when
/// `EPICS_CA_AUTO_ARRAY_BYTES` is off, and it defaults on). Two protocols
/// answering that question with two different numbers would mean two
/// resource policies to reason about on one IOC, so PVA takes CA's.
///
/// Deliberately not derived from `MAX_FRAME_BODY_BYTES` by import: the crates
/// do not depend on each other, and a PVA server has to be configurable
/// without a CA server present. The coupling is a documented intent, not a
/// build-time one.
pub const DEFAULT_MAX_MESSAGE_SIZE: usize = 16 * 1024 * 1024;

/// Runtime configuration for `runtime::run_pva_server`.
#[derive(Clone)]
pub struct PvaServerConfig {
    pub tcp_port: u16,
    pub udp_port: u16,
    /// The port that serves TLS on every interface, named as the `"tls"`
    /// endpoint in UDP / TCP-circuit SEARCH replies. Only consulted when
    /// [`Self::tls`] is `Some`. An interface whose plaintext listener has this
    /// port serves both there, by a client's first byte; each other one has a
    /// second listener for it, as in pvxs (`src/server.cpp:580-594,835-844`,
    /// `serverchan.cpp:195,250`, `tls` `b3a10bf0`).
    ///
    /// `0` requests an OS-ephemeral TLS port (the bound value is stamped
    /// back here at `start()`, like [`Self::tcp_port`]). A port that is taken
    /// on any interface gives way to a free one on all of them, and a warning
    /// names it. Default
    /// `5076` (pvxs `netcommon.h:133`); parsed from
    /// `EPICS_PVAS_TLS_PORT` / `EPICS_PVA_TLS_PORT` by [`Self::with_env`].
    pub tls_port: u16,
    /// Server identity, propagated into the TCP-circuit `Command::Search`
    /// reply (`pvxs serverchan.cpp:238`); the UDP SEARCH_RESPONSE and the
    /// beacons carry the same 12 bytes.
    ///
    /// **Whatever you put here is not what gets served.** Every server
    /// constructor — `PvaServer::start`
    /// and `BlockingPvaServer::bind` — overwrites this field with
    /// `search_engine::random_guid()` before any thread or task can read it,
    /// or **fails to construct** if the platform has no entropy source. So
    /// this field is not an input a caller supplies; it is where the server
    /// records the identity it drew, and the [`Default`] zeros are a value no
    /// running server ever advertises.
    ///
    /// (An earlier version of this comment said "the runtime fills this",
    /// which read as an assumption about one code path rather than a rule. It
    /// stopped being true the moment a second server constructor existed.)
    ///
    /// The one exception is the low-level
    /// `run_tcp_server_on_listener`
    /// family, which serves the config verbatim because it is one listener of
    /// several and re-randomizing per listener would give a single server
    /// several identities. A caller driving those directly owns the GUID and
    /// must fill it.
    pub guid: [u8; 12],
    /// Per-frame read timeout. The server *also* applies the heartbeat-
    /// based idle timeout below — `op_timeout` is just the upper bound on
    /// how long the peer may go without completing a frame. Enforced
    /// coarsely by the connection loop's deadline ticker (period
    /// `op_timeout / 2`, capped at 15 s) rather than a per-read timer,
    /// so a stall is detected within one tick past the bound.
    pub op_timeout: Duration,
    /// Bind address for the TCP listener (default `0.0.0.0`).
    ///
    /// Accepts both IPv4 and IPv6 (epics-base PR #205 IPv6 Stage 1).
    /// For pure-IPv6 listening pass `IpAddr::V6(Ipv6Addr::UNSPECIFIED)`
    /// (`[::]`) or `IpAddr::V6(Ipv6Addr::LOCALHOST)` (`[::1]`). On
    /// Linux the kernel default is `IPV6_V6ONLY=0` so a `[::]` socket
    /// also accepts IPv4-mapped connections, giving dual-stack
    /// behaviour automatically. On BSD / macOS the default is
    /// `IPV6_V6ONLY=1`; users who need dual-stack on those platforms
    /// must run a second PVA server instance bound to IPv4.
    ///
    /// CA wire format restricts CA channels to IPv4 (4-byte address
    /// field in SEARCH_REPLY); this knob only affects the PVA TCP
    /// listener.
    pub bind_ip: IpAddr,
    /// Maximum number of concurrent client connections. Excess incoming
    /// connections are accepted then immediately closed.
    ///
    /// This is the only admission cap. There is deliberately no cap on
    /// channels per connection or on operations per channel: pvxs has
    /// neither (`ServerConn::chanBySID`, serverconn.h:142, and
    /// `ServerChan::opByIOID`, serverconn.h:122, are unbounded maps); its
    /// only capacity refusal of a CREATE_CHANNEL is SID exhaustion
    /// (serverchan.cpp:285-288, "Too many Server channels"), which this
    /// server mirrors. A pvxs/p4p client multiplexes every channel over one
    /// connection and keys channels by PV name, so such caps failed
    /// ordinary large clients: the former `max_channels_per_connection`
    /// failed the next PV of a client past the cap, and the former
    /// `max_ops_per_channel` refused the 65th monitor of one PV. The
    /// per-connection CREATE_CHANNEL work is bounded by the read loop
    /// instead: it stops reading the socket while its resolution queue
    /// (`CREATE_CHANNEL_QUEUE_DEPTH`, served by
    /// `CREATE_CHANNEL_RESOLVE_CONCURRENCY` workers) is full.
    pub max_connections: usize,
    /// Idle timeout — server closes connections that haven't received
    /// anything in this window. Applied even if `op_timeout` is longer.
    /// pvxs's `tcpTimeout`: 40 s, or the effective `EPICS_PVA_CONN_TMO`
    /// under `with_env`.
    pub idle_timeout: Duration,
    /// The queue limit each MONITOR operation STARTS with, before the
    /// client's `record._options.queueSize` gets a say. When the queue is
    /// full the back-pressure policy kicks in (squash into the last
    /// value).
    ///
    /// This is pvxs `MonitorOp::limit` (`servermon.cpp:66`, `limit=4u`)
    /// made configurable — a per-operation initializer, NOT a server-wide
    /// capacity. pvxs has no server knob here, so
    /// [`crate::server_native::source::DEFAULT_MONITOR_QUEUE_LIMIT`] (4)
    /// is the default; a deployment may raise it, which is the same
    /// deviation as building pvxs with a different `limit` initializer.
    /// A valid client `queueSize >= 2` always wins over it
    /// (`servermon.cpp:533-543`), pipelined or not, and the resolved
    /// value is the single per-op depth: the squash threshold, the base
    /// of the `ackAny` arithmetic, and the reported queue limit
    /// (`MonitorOptions::queue_size`).
    pub monitor_queue_depth: usize,
    /// Require TLS — refuse plaintext sessions (anti-downgrade). Parsed
    /// from `disable_plaintext=true` in `EPICS_PVAS_TLS_OPTIONS` /
    /// `EPICS_PVA_TLS_OPTIONS` by [`Self::with_env`]; default `false`.
    ///
    /// Upstream pvxs has no such option: at `origin/tls` `b3a10bf0` the
    /// client accepts whichever of `"tcp"` / `"tls"` the server offers
    /// (`src/client.cpp:979-989`).  `tls_disable_plaintext` exists only on the
    /// personal fork branch `fork/fix/tls-peer-identity-and-downgrade`,
    /// which carries it in the shared `ConfigCommon` (`netcommon.h:172`)
    /// and enforces the downgrade refusal on the CLIENT — it drops a
    /// plaintext (`"tcp"`) SEARCH reply (`src/client.cpp:944`). Because the
    /// Rust server unifies TLS and plaintext on each listener via the
    /// first-byte peek
    /// (`run_tcp_server_on_listener`), the equivalent server-side
    /// guarantee is to refuse a non-TLS peer at accept time so a
    /// stripped/downgraded connection can never reach the plain code
    /// path. A server that has no TLS to serve, for whatever reason, does
    /// not start with this set.
    pub disable_plaintext: bool,
    /// Optional TLS server config. When `Some`, the accept loop peeks
    /// the first byte of each incoming connection with a 100 ms window:
    /// a TLS ClientHello (byte `0x16`, sent immediately by the TLS
    /// client stack) is upgraded via `tokio_rustls::TlsAcceptor`; a
    /// peek timeout means a plain PVA client (server sends first, so
    /// client never sends the first byte) and is served as plain PVA.
    /// This mixed-mode dispatch lets a single port serve both TLS and
    /// plain clients, resolving the name-server collision. The native
    /// drivers serve plain TCP only and do not start with this set, unless
    /// it is [`Self::shared_tls`]. TLS sessions are not resumed, even if
    /// this keeps some or has a ticketer, so a certificate that has expired
    /// or was revoked is refused by the next circuit.
    pub tls: Option<std::sync::Arc<crate::auth::TlsServerConfig>>,
    /// What [`Self::with_tls_env`] got from the `EPICS_PVA_TLS_KEYCHAIN` a
    /// host's clients and servers share, where no option asks for client
    /// certificates: the `tls` it set, or why there is none. A driver that
    /// serves plain TCP only starts without it; one that serves TLS refuses to
    /// start on an `Err`, unless `tls` is set by hand. An `Ok` set by hand
    /// says the same of `tls` when both are the same `Arc`.
    pub shared_tls: Option<
        Result<
            std::sync::Arc<crate::auth::TlsServerConfig>,
            std::sync::Arc<crate::auth::TlsConfigError>,
        >,
    >,
    /// Optional override for the server's top-level access gate.
    /// When `Some`, the user source's default open gate is
    /// replaced with this gate for every wire op (GET, PUT,
    /// MONITOR, RPC, PROCESS). Use with
    /// `AccessGate::required(acf, resolver)` to load a real
    /// `.acf` policy from disk and enforce it against pvxs (or
    /// any) clients. Default `None` preserves the historical
    /// open-gate behavior so existing users see no behavior
    /// change.
    pub access_gate_override: Option<epics_base_rs::server::access_security::AccessGate>,
    /// Wire byte order the server sends in its SET_BYTE_ORDER control
    /// message. Clients adopt whatever the server picks. pvxs's
    /// `Config::overrideSendBE` exposes the same knob; defaults to LE.
    pub wire_byte_order: crate::proto::ByteOrder,
    /// Beacon emit period in seconds during the initial burst (default
    /// 15s). pvxs `server.cpp::beaconIntervalShort` parity. Override via
    /// `EPICS_PVAS_BEACON_PERIOD` — note this controls the *short*
    /// burst interval; the long steady-state interval is derived from
    /// [`Self::beacon_period_long`]. After
    /// [`Self::beacon_burst_count`] bursts the cadence drops to the
    /// long interval until a topology change (change_count tick) is
    /// emitted.
    pub beacon_period: Duration,
    /// Long-interval beacon period after the initial burst (pvxs
    /// `beaconIntervalLong` = 180s). Defaults to `12 × beacon_period`
    /// to preserve the pvxs 15s/180s ratio for the default config but
    /// scale automatically when operators tune the burst rate. Operators
    /// at sites with strict UDP bandwidth budgets can lower this; the
    /// only correctness constraint is `> beacon_period`.
    pub beacon_period_long: Duration,
    /// Number of `beacon_period` waits after the first beacon before the
    /// cadence drops to `beacon_period_long`. Default 10, pvxs's hardcoded
    /// `beaconCnt<10u` (`src/server.cpp:813-817`): 11 beacons at the short
    /// period. After those every receiver in earshot has had multiple
    /// chances to notice the new server.
    pub beacon_burst_count: u8,
    /// Explicit beacon destinations, each carrying optional pvxs multicast
    /// modifiers (TTL / outgoing interface; see [`crate::config::Endpoint`]).
    /// When empty (and `auto_beacon` is true), emit per-NIC limited broadcast.
    /// From `EPICS_PVAS_BEACON_ADDR_LIST`. A plain `SocketAddr` converts via
    /// `.into()` (no modifiers).
    pub beacon_destinations: Vec<crate::config::Endpoint>,
    /// Auto-discover per-NIC broadcast addresses for beacons. From
    /// `EPICS_PVAS_AUTO_BEACON_ADDR_LIST` (default true).
    pub auto_beacon: bool,
    /// Interfaces to bind the TCP listeners and UDP responder on. When empty,
    /// bind `bind_ip`. Each TCP listener binds its own entry's port; a port
    /// of 0 takes `tcp_port`, then the first listener's bound port
    /// (`server.cpp:476-486`). A multicast entry is a search group, joined on
    /// its `@iface` (else the default route), and adds that interface's
    /// address (else the wildcard) as pvxs `Config::expand` does
    /// (`config.cpp:497-509`). From `EPICS_PVAS_INTF_ADDR_LIST`; a plain
    /// `SocketAddr` converts via `.into()`.
    pub interfaces: Vec<crate::config::Endpoint>,
    /// Emit `0xFD` / `0xFE` type-cache markers in INIT and RPC responses
    /// so repeated compound descriptors collapse to a 3-byte reference
    /// (saves 100-500 bytes per repeat for NTScalar / NTTable channels).
    /// pvxs and pvAccessJava both understand the markers; pvAccessCPP
    /// (EPICS Base 7.x) does NOT — leave this off when interop with old
    /// `pvmonitor` / `pvget` is required. Default: `false` for maximum
    /// compatibility.
    pub emit_type_cache: bool,
    /// Outbound queue depth (number of pending PVA frames) per
    /// connection. The dedicated writer task drains this; producers
    /// `await` when the queue is full, propagating backpressure to the
    /// monitor subscribers / read loop instead of letting memory grow
    /// unbounded for slow clients. Default: 1024.
    pub write_queue_depth: usize,
    /// The write timeout: a connection ends once a write takes no byte
    /// for this long, so a peer that stopped reading cannot hold the
    /// heartbeat and the read-side dispatcher behind it. pvxs arms its
    /// bufferevent write timeout with the same `tcpTimeout` as the read
    /// one (serverconn.cpp:84-85), so this defaults to `idle_timeout`'s
    /// 40 s and `with_env` takes it from `EPICS_PVA_CONN_TMO` with it;
    /// `EPICS_PVAS_SEND_TMO` overrides it alone.
    pub send_timeout: Duration,
    /// Cap on the TLS handshake duration. Without this the
    /// `TlsAcceptor::accept` future is awaited bare, so a peer that
    /// completes the TCP handshake but never delivers (or only partially
    /// delivers) a `ClientHello` keeps a slot in `max_connections` until
    /// the OS-level keepalive (15s/5s probes) drops the half-open TCP.
    /// A coordinated burst of such peers can exhaust the connection
    /// limit (slowloris-style). pvxs avoids the equivalent issue via
    /// libevent `bufferevent_set_timeouts`; we do it explicitly here.
    /// Default: 10 s, override via `EPICS_PVAS_TLS_HANDSHAKE_TMO`.
    pub tls_handshake_timeout: Duration,
    /// Hard cap on a single inbound message's payload length. Defaults to
    /// [`DEFAULT_MAX_MESSAGE_SIZE`]; `None` means unbounded.
    ///
    /// **This default is a deliberate deviation from pvxs, which keeps no RX
    /// message-size limit** so PVA can carry arbitrarily large structures (the
    /// design point that replaced CA's `EPICS_CA_MAX_ARRAY_BYTES`). Two
    /// reasons to cap anyway:
    ///
    /// * pvxs can afford to be uncapped because a failed allocation there is
    ///   a `bad_alloc` caught per connection (`conn.cpp:307-335`). Ours is now
    ///   fallible too (`try_reserve_or_shed`), but a cap refuses a doomed
    ///   message *before* the IOC spends the memory and the bandwidth, and
    ///   answers with a reason instead of an allocator failure.
    /// * On RTEMS the whole heap is a few hundred MiB, so "unbounded" and
    ///   "the machine" are the same number.
    ///
    /// Set `None` for pvxs-exact behaviour, or `Some(n)` to pick your own
    /// ceiling. The reassembly and receive paths stay bounded regardless —
    /// the receive side reserves memory only in step with the bytes that
    /// arrive, under the `op_timeout` deadline — so this cap is a resource
    /// policy rather than the only thing standing between a peer and the heap.
    pub max_message_size: Option<usize>,
    /// UDP-SEARCH ignore list: SEARCH datagrams from an entry's address are
    /// silently dropped before admission. A port of 0 matches any port from
    /// that IP, and a link-local IP with an interface only its own. Mirrors
    /// pvxs `Config::ignoreAddrs`, which is consulted ONLY from the UDP
    /// search path (`Server::Pvt::onSearch`, src/server.cpp:654-670) and NOT
    /// from the TCP accept callback (serverconn.cpp:461-467): a noisy
    /// host's discovery traffic can be suppressed while its direct TCP
    /// clients still connect. Empty = allow all (default).
    pub ignore_addrs: Vec<crate::config::Endpoint>,
    /// Per-monitor "low" watermark, currently
    /// unused (pvxs notes the `onLowMark` callback isn't fully
    /// implemented either). Reserved for future flow-control logic.
    pub monitor_low_watermark: usize,
    /// Optional post-handshake hook. Fires for each
    /// `CONNECTION_VALIDATION` of a client, a later one included, when
    /// the groups of its account have been looked up and before anything
    /// the client sends next is handled. `CONNECTION_VALIDATED` was sent
    /// before the lookup: the client may have seen it already, and one
    /// that leaves during the lookup never reaches the hook. Receives
    /// the peer address and the [`ClientCredentials`] now in force.
    /// Mirrors pvxs `auth_complete` server-side hook
    /// (serverconn.cpp:181). Use this to integrate per-peer ACF
    /// state — e.g., look up `cred.account` + `cred.roles` against a
    /// rule database and stash the decision somewhere the per-op
    /// path can consult. It holds its client while it runs, as an
    /// [`OnRpcFn`](super::shared_pv::OnRpcFn) does.
    ///
    /// Stored as `Arc<dyn Fn>` so the closure can be cloned across
    /// per-connection tasks. Default: `None` (no-op).
    pub auth_complete:
        Option<std::sync::Arc<dyn Fn(std::net::SocketAddr, &ClientCredentials) + Send + Sync>>,
    /// What [`Self::idle_timeout`] runs on, for a test that drives it.
    #[cfg(test)]
    pub(crate) liveness_clock: LivenessClock,
}

impl PvaServerConfig {
    /// [`Self::monitor_queue_depth`] as the `u32` the MONITOR INIT
    /// negotiation works in — the value a fresh `MonitorOp::limit` starts
    /// at. Saturating (a `usize` above `u32::MAX` is not a wire-legal
    /// queueSize) and floored at 1, so the negotiated limit a monitor ends
    /// up with is never 0 and the squash comparison always admits a first
    /// event.
    pub fn monitor_queue_limit(&self) -> u32 {
        u32::try_from(self.monitor_queue_depth)
            .unwrap_or(u32::MAX)
            .max(1)
    }

    /// True when `peer` matches an entry in `ignore_addrs`. Port 0 in
    /// the entry is a wildcard. O(n) over the list; n is expected to
    /// be small (single-digit) in practice.
    ///
    /// This predicate is the UDP-SEARCH ignore policy and is NOT applied
    /// to TCP accepts (pvxs parity — see [`Self::ignore_addrs`]). It is
    /// exposed so a deployment that wants a separate Rust-only TCP ACL
    /// can opt into one explicitly rather than having the discovery
    /// filter silently double as a transport gate.
    pub fn is_ignored_peer(&self, peer: std::net::SocketAddr) -> bool {
        let of_its_ip = |entry: &&crate::config::Endpoint| entry.addr.ip() == peer.ip();
        let named = self.ignore_addrs.iter().filter(of_its_ip).cloned();
        crate::config::env::IgnoreList::new(named.collect())
            .current()
            .iter()
            .any(|entry| entry.is_peer(peer))
    }
}

impl Default for PvaServerConfig {
    fn default() -> Self {
        let tcp_timeout = crate::config::env::default_tcp_timeout();
        Self {
            tcp_port: 5075,
            udp_port: 5076,
            tls_port: 5076,
            guid: [0u8; 12],
            op_timeout: Duration::from_secs(64_000),
            bind_ip: IpAddr::V4(Ipv4Addr::UNSPECIFIED),
            max_connections: 1024,
            idle_timeout: tcp_timeout,
            monitor_queue_depth: super::source::DEFAULT_MONITOR_QUEUE_LIMIT as usize,
            disable_plaintext: false,
            tls: None,
            shared_tls: None,
            access_gate_override: None,
            wire_byte_order: crate::proto::ByteOrder::Little,
            beacon_period: Duration::from_secs(15),
            beacon_period_long: Duration::from_secs(180),
            beacon_burst_count: 10,
            beacon_destinations: Vec::new(),
            auto_beacon: true,
            interfaces: Vec::new(),
            emit_type_cache: false,
            write_queue_depth: 1024,
            ignore_addrs: Vec::new(),
            monitor_low_watermark: 0,
            auth_complete: None,
            #[cfg(test)]
            liveness_clock: LivenessClock::System,
            send_timeout: tcp_timeout,
            tls_handshake_timeout: Duration::from_secs(10),
            max_message_size: Some(DEFAULT_MAX_MESSAGE_SIZE),
        }
    }
}

impl PvaServerConfig {
    /// Loopback-only configuration with random ports — pvxs
    /// `Config::isolated()` (config.cpp:445). The OS picks free TCP
    /// and UDP ports; auto-beacon is disabled so the server doesn't
    /// leak datagrams onto the LAN. Matching client side: point a
    /// `client_native::PvaClient` at the returned loopback
    /// address via `client_native::PvaClientBuilder::server_addr`.
    pub fn isolated() -> Self {
        Self {
            tcp_port: 0,
            udp_port: 0,
            tls_port: 0,
            bind_ip: IpAddr::V4(Ipv4Addr::LOCALHOST),
            auto_beacon: false,
            beacon_destinations: Vec::new(),
            ..Default::default()
        }
    }

    /// The addresses a server started on this configuration asks to listen on:
    /// a plaintext one per interface, then with `tls` one on `tls_port` per
    /// interface that has no plaintext address on that port, where both are
    /// served. The interfaces are as this host expands them. No socket is
    /// opened.
    ///
    /// A port of 0 stays 0, for the system to pick. A first plaintext address
    /// that is taken falls back to a port the system picks too, and so do all
    /// the TLS ones together, which is not foreseen here. `disable_plaintext`
    /// changes nothing: the plaintext addresses serve TLS then.
    pub fn tcp_listeners(&self) -> std::io::Result<Vec<SocketAddr>> {
        let interfaces = ServerInterfaces::resolve(
            &self.interfaces,
            &self.beacon_destinations,
            self.auto_beacon,
        )?;
        Ok(self.tcp_requests(&interfaces).addresses())
    }

    pub(crate) fn liveness_clock(&self) -> LivenessClock {
        #[cfg(test)]
        return self.liveness_clock.clone();
        #[cfg(not(test))]
        LivenessClock::System
    }

    pub(crate) fn tcp_requests(&self, interfaces: &ServerInterfaces) -> TcpRequests {
        TcpRequests::new(
            interfaces,
            SocketAddr::new(self.bind_ip, self.tcp_port),
            self.tls.is_some().then_some(self.tls_port),
        )
    }

    /// Refuses TLS settings that a server would not serve; every server start
    /// runs it too. `driver_serves_tls` is true for `PvaServer`. A driver
    /// without TLS takes a [`Self::shared_tls`], and serves plaintext.
    pub fn check_tls_is_served(&self, driver_serves_tls: bool) -> std::io::Result<()> {
        let asked = if driver_serves_tls && self.tls.is_some() {
            return Ok(());
        } else if driver_serves_tls && let Some(Err(e)) = &self.shared_tls {
            return Err(tls_error(e));
        } else if self.disable_plaintext {
            "disable_plaintext=true refuses every client without TLS"
        } else if self.tls.is_some() && !self.tls_is_shared() {
            "the server has a certificate"
        } else {
            return Ok(());
        };
        let missing = if driver_serves_tls {
            "the server has no certificate to serve TLS with"
        } else {
            "this server driver serves plain TCP only"
        };
        Err(tls_error(format_args!("{asked}, but {missing}")))
    }

    fn tls_is_shared(&self) -> bool {
        match (&self.tls, &self.shared_tls) {
            (Some(tls), Some(Ok(shared))) => std::sync::Arc::ptr_eq(tls, shared),
            _ => false,
        }
    }

    /// [`Self::check_tls_is_served`] for the start of a driver that serves
    /// plain TCP only. It leaves no `tls`, which searches and beacons would
    /// offer.
    pub(crate) fn settle_without_tls(&mut self) -> std::io::Result<()> {
        self.check_tls_is_served(false)?;
        if self.tls.take().is_some() || matches!(self.shared_tls, Some(Err(_))) {
            pvxs_log::log(
                pvxs_log::SERVER_SETUP,
                pvxs_log::Level::Warn,
                format_args!(
                    "Unable to setup TLS.  Disabled for server : {}: \
                     this server driver serves plain TCP only",
                    crate::config::env::SHARED_TLS_KEYCHAIN
                ),
            );
        }
        Ok(())
    }

    /// Apply standard EPICS_PVAS_* / EPICS_PVA_* env vars on top of an
    /// existing config. Only fields backed by a **present** env var are
    /// touched — every other field keeps its existing value.
    ///
    /// Each `env::*_opt()` helper returns `None` when none of the variables
    /// that back its field is set, so an absent variable never overwrites a
    /// caller-supplied value with a compiled default. This mirrors pvxs
    /// `Config::applyEnv` → `PickOne` (`config.cpp:397-437`/:439-443), where
    /// every field is assigned only inside `if(pickone(...))`. It keeps
    /// `PvaServerConfig::isolated().with_env()` isolated in an empty
    /// environment (ports stay ephemeral, `auto_beacon` stays off) instead
    /// of silently reverting to the LAN-facing defaults.
    ///
    /// An address list is appended to the caller's, as `split_addr_into`
    /// appends to the `Config` it fills (`config.cpp:151-183`).
    ///
    /// An invalid interface or ignore entry fails it with pvxs's `what()`,
    /// as `required=true` throws out of `Config::fromEnv`
    /// (`config.cpp:172-173`), so no server binds a configuration pvxs
    /// refuses. So does a TLS keychain ([`Self::with_tls_env`]).
    pub fn with_env(mut self) -> std::io::Result<Self> {
        use crate::config::env;
        let invalid = |what| std::io::Error::new(std::io::ErrorKind::InvalidInput, what);
        env::server_port_logged(env::SERVER_PORT_VARS, &mut self.tcp_port);
        env::server_port_logged(env::SERVER_BROADCAST_PORT_VARS, &mut self.udp_port);
        self = self.with_tls_env()?;
        if let Some(v) = env::max_connections_opt() {
            self.max_connections = v;
        }
        // Beacon periods: keep the pvxs short:long = 15:180 = 1:12 ratio
        // when only the short period is tuned; an explicit
        // `EPICS_PVAS_BEACON_PERIOD_LONG` wins. Floor the long path at
        // `beacon_period + 1s` (beacon_loop assumes long > short). A short
        // override re-derives the long unless the long is also set; if
        // neither var is present both fields keep their caller values.
        let short_set = if let Some(v) = env::beacon_period_opt() {
            self.beacon_period = v;
            true
        } else {
            false
        };
        if let Some(long) = env::beacon_period_long() {
            self.beacon_period_long = long.max(self.beacon_period + Duration::from_secs(1));
        } else if short_set {
            self.beacon_period_long = self
                .beacon_period
                .saturating_mul(12)
                .max(self.beacon_period + Duration::from_secs(1));
        }
        // pvxs reads the interfaces, the ignore list, then the beacons
        // (`config.cpp:418-432`), each appended to the caller's list, keyed
        // by this config's ports.
        if let Some(v) = env::server_intf_addr_list_opt().map_err(invalid)? {
            env::split_addr_into(&mut self.interfaces, v, self.tcp_port);
        }
        if let Some(v) = env::server_ignore_addr_list_opt().map_err(invalid)? {
            env::split_addr_into(&mut self.ignore_addrs, v, 0);
        }
        if let Some(v) = env::server_beacon_endpoints_on(self.udp_port) {
            env::split_addr_into(&mut self.beacon_destinations, v, self.udp_port);
        }
        if let Some(v) = env::auto_beacon_addr_list_enabled_opt() {
            self.auto_beacon = v;
        }
        // Effective inactivity timeout = configured CONN_TMO × 4/3, then
        // pvxs `enforceTimeout` — BOTH bounds, via the single owner
        // `env::effective_tcp_timeout_secs`. The scaling gives a client
        // sending ECHO every CONN_TMO/2 (the protocol convention) a margin
        // against scheduling jitter; the 2 s floor and the
        // `>= double(time_t::max)` → 40 s reset are the `enforceTimeout`
        // halves the server must not reproduce partially.
        //
        // That one timeout bounds the write too, as pvxs arms both
        // bufferevent timeouts with it (serverconn.cpp:84-85);
        // `EPICS_PVAS_SEND_TMO`, read after it, overrides the write alone.
        if let Some(c) = env::conn_timeout_secs_opt() {
            let tcp_timeout = epics_base_rs::runtime::time::duration_from_secs(
                env::effective_tcp_timeout_secs(c),
            );
            self.idle_timeout = tcp_timeout;
            self.send_timeout = tcp_timeout;
        }
        if let Some(v) = env::send_timeout_secs_opt() {
            self.send_timeout = epics_base_rs::runtime::time::duration_from_secs(v);
        }
        Ok(self)
    }

    /// The TLS part of [`Self::with_env`] alone: the keychain, the TLS port,
    /// the TLS options and the handshake timeout. For a server whose other
    /// settings come from elsewhere, such as a gateway's.
    ///
    /// A keychain that is named but cannot be loaded is an error, where pvxs
    /// goes on in plaintext. So do we only on a shared
    /// `EPICS_PVA_TLS_KEYCHAIN` that is fit for clients alone, with a warning,
    /// and, with an error on the console, on a certificate that has expired and
    /// on `client_cert=require` where the keychain has no root CA, or none is
    /// named ([`crate::auth::load_server_config`]). A TLS option whose value
    /// cannot be read is an error too.
    ///
    /// A shared keychain that cannot be loaded is an error here only where the
    /// options, or a `tls` set by hand, ask for TLS. Else it is one of the start
    /// of a server that serves TLS, and not of a driver without it, which would
    /// not use the file ([`Self::shared_tls`]).
    ///
    /// Each setting the environment leaves unsaid stays as the program set it.
    /// A `tls` that requires client certificates still does under a keychain
    /// from the environment, until the options say `client_cert=optional`. The
    /// keychain replaces the certificate and, if it holds a root CA, whom
    /// clients are verified against. A warning says where that, or
    /// `client_cert`, changes how a `tls` set in code verifies clients. It is an
    /// error if that would lose something rustls does not let us copy: a
    /// verifier of the program's own, such as one with revocation lists, its TLS
    /// versions, `max_tls13_tickets` or `require_ems`.
    pub fn with_tls_env(mut self) -> std::io::Result<Self> {
        use crate::config::env;
        let said = env::ServerTlsOptions::from_env().map_err(tls_error)?;
        let options = said.or(env::ServerTlsOptions {
            require_client_cert: self.tls.as_ref().map(|tls| tls.requires_client_cert()),
            disable_plaintext: Some(self.disable_plaintext),
        });
        self.disable_plaintext = options.disable_plaintext == Some(true);
        let set_by_hand = self.tls.is_some() && !self.tls_is_shared();
        let may_be_left_out = !set_by_hand
            && said.require_client_cert != Some(true)
            && env::server_tls_keychain_and_variable()
                .is_none_or(|(_, variable)| variable == env::SHARED_TLS_KEYCHAIN);
        let loaded = crate::auth::load_server_config_with(self.tls.as_deref(), said, options);
        if let Some(loaded) = loaded.transpose() {
            let loaded = loaded.map(std::sync::Arc::new).map_err(std::sync::Arc::new);
            if let Err(e) = &loaded
                && (!may_be_left_out || self.disable_plaintext)
            {
                return Err(tls_error(e));
            }
            self.tls = loaded.as_ref().ok().cloned();
            self.shared_tls = may_be_left_out.then_some(loaded);
        }
        // Server TLS listen port: EPICS_PVAS_TLS_PORT first, then the shared
        // EPICS_PVA_TLS_PORT (pvxs config.cpp:495-501 PickOne, `tls`
        // `b3a10bf0`). Only takes effect when `tls` is configured (see
        // `tls_port`).
        if let Some(v) = env::pvas_tls_port_opt() {
            self.tls_port = v;
        }
        if let Some(v) = env::tls_handshake_timeout_secs_opt() {
            self.tls_handshake_timeout = epics_base_rs::runtime::time::duration_from_secs(v);
        }
        Ok(self)
    }

    /// Whether `other` makes the same server, as far as [`Self::with_env`] can
    /// tell two apart: `guid`, the gate and the hook are not its to set, and a
    /// loaded TLS identity cannot be compared, only what it was loaded from
    /// ([`ServerTlsEnv`](crate::config::env::ServerTlsEnv)).
    pub(crate) fn same_but_for_tls_identity(&self, other: &Self) -> bool {
        let Self {
            tcp_port,
            udp_port,
            tls_port,
            guid: _,
            op_timeout,
            bind_ip,
            max_connections,
            idle_timeout,
            monitor_queue_depth,
            disable_plaintext,
            tls: _,
            shared_tls: _,
            access_gate_override: _,
            wire_byte_order,
            beacon_period,
            beacon_period_long,
            beacon_burst_count,
            beacon_destinations,
            auto_beacon,
            interfaces,
            emit_type_cache,
            write_queue_depth,
            send_timeout,
            tls_handshake_timeout,
            max_message_size,
            ignore_addrs,
            monitor_low_watermark,
            auth_complete: _,
            #[cfg(test)]
                liveness_clock: _,
        } = self;
        *tcp_port == other.tcp_port
            && *udp_port == other.udp_port
            && *tls_port == other.tls_port
            && *op_timeout == other.op_timeout
            && *bind_ip == other.bind_ip
            && *max_connections == other.max_connections
            && *idle_timeout == other.idle_timeout
            && *monitor_queue_depth == other.monitor_queue_depth
            && *disable_plaintext == other.disable_plaintext
            && *wire_byte_order == other.wire_byte_order
            && *beacon_period == other.beacon_period
            && *beacon_period_long == other.beacon_period_long
            && *beacon_burst_count == other.beacon_burst_count
            && *beacon_destinations == other.beacon_destinations
            && *auto_beacon == other.auto_beacon
            && *interfaces == other.interfaces
            && *emit_type_cache == other.emit_type_cache
            && *write_queue_depth == other.write_queue_depth
            && *send_timeout == other.send_timeout
            && *tls_handshake_timeout == other.tls_handshake_timeout
            && *max_message_size == other.max_message_size
            && *ignore_addrs == other.ignore_addrs
            && *monitor_low_watermark == other.monitor_low_watermark
    }
}

fn tls_error(what: impl std::fmt::Display) -> std::io::Error {
    std::io::Error::new(
        std::io::ErrorKind::InvalidInput,
        format!("TLS configuration: {what}"),
    )
}

/// Identity used for per-connection authorisation.
///
/// Mirrors pvxs `server::ClientCredentials` (serverconn.cpp:73-234).
/// Two population paths feed it:
///
/// - **`ca` / `anonymous`** — parsed off the CONNECTION_VALIDATION reply
///   (`parse_client_credentials`).
/// - **`x509`** — derived from the *verified* TLS peer certificate chain
///   after the handshake (pvxs `SSLContext::fill_credentials`). The TLS
///   identity is authoritative: it overrides whatever the client claims
///   in CONNECTION_VALIDATION, because the chain was cryptographically
///   verified against the configured root CA.
///
/// The structured form is consumed by the server's ACF access gate
/// (`AccessGate::check`) and lands in `tracing` for audit.
#[derive(Debug, Clone)]
pub struct ClientCredentials {
    /// Selected auth method ("anonymous" / "ca" / "x509" / ...).
    pub method: String,
    /// Account name (e.g., the `ca` auth's `user` field, or the x509
    /// leaf cert subject CommonName). Empty when the auth method does
    /// not carry one.
    pub account: epics_base_rs::types::PvString,
    /// Host identity of the peer, as the ACF `HAG(...)` gate matches it:
    /// the connection's peer address in numeric form, port stripped and
    /// IPv4-mapped IPv6 collapsed to IPv4 (QSRV `ioc/credentials.cpp:27-29`).
    ///
    /// SECURITY: this is NEVER populated from the wire. A client MAY
    /// advertise a `host` field in CONNECTION_VALIDATION, and this server
    /// ignores it — trusting it would let any client type the string its
    /// `HAG` rules are matched against and grant itself every host-scoped
    /// rule, including the `unresolved:<name>` sentinel a failed ACF-load
    /// DNS lookup leaves behind. pvxs makes this impossible by having no
    /// host field at all (`src/pvxs/srvcommon.h:36-56`); we make it
    /// impossible by deriving the value in `with_server_derived` from the
    /// peer socket, and by leaving the CONNECTION_VALIDATION parser no arm that can write
    /// here.
    pub host: String,
    /// Certificate authority for the `x509` method: the root CA's
    /// subject CommonName (pvxs `PeerCredentials::authority`). Empty for
    /// non-TLS methods. ACF `RULE(... ){ AUTHORITY("...") }` scopes
    /// match against this.
    pub authority: String,
    /// Group / role memberships of [`Self::account`], re-derived
    /// SERVER-SIDE from the local passwd/group DB by
    /// `tcp::settle_identity` (pvxs `ClientCredentials::roles()` →
    /// `osdGetRoles`, serverconn.cpp:33-37). ACF rules of the form
    /// `R member group:operators` match against this set.
    ///
    /// SECURITY: this is NEVER populated from the wire. A client
    /// advertises a `groups`/`roles` field in CONNECTION_VALIDATION, but
    /// trusting it would let `account="nobody", roles=["admin"]` satisfy
    /// any group-gated rule — an ACL bypass. Every constructor funnels
    /// through `with_server_derived`, which leaves this empty, so a wire
    /// value can never reach here.
    pub roles: Vec<epics_base_rs::types::PvString>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    use crate::server_native::{SharedSource, blocking::BlockingPvaServer, serving::BoundPva};
    #[cfg(feature = "tls")]
    use crate::server_native::{search_engine::Transports, serv_iface::ServListeners};

    /// `EPICS_PVAS_IGNORE_ADDR_LIST` to the predicate and the filter the
    /// searches go through: the entry's interface, and no other.
    #[cfg(target_os = "linux")]
    #[test]
    fn with_env_ignores_a_link_local_peer_on_the_entrys_interface_alone() {
        if own_process::rerun_with_env(&[("EPICS_PVAS_IGNORE_ADDR_LIST", "[fe80::1]@lo")]) {
            return;
        }
        let mut config = PvaServerConfig::isolated().with_env().unwrap();
        let lo = crate::config::IfaceMap::current().index_of("lo").unwrap();
        let peer = |scope, port| {
            let ip = "fe80::1".parse().unwrap();
            SocketAddr::from(std::net::SocketAddrV6::new(ip, port, 0, scope))
        };
        for (scope, ignored) in [(lo, true), (lo + 1, false)] {
            assert_eq!(config.is_ignored_peer(peer(scope, 7)), ignored);
            let mut list = crate::config::env::IgnoreList::new(config.ignore_addrs.clone());
            let kept = super::super::search_engine::filter_inbound(peer(scope, 7), list.current());
            assert_eq!(kept, !ignored);
        }

        // The interface was made anew since the configuration was read.
        config.ignore_addrs[0].addr = peer(lo + 1, 0);
        assert!(config.is_ignored_peer(peer(lo, 7)));
        assert!(!config.is_ignored_peer(peer(lo + 1, 7)));

        // Nor may a server that cannot read its interfaces answer the peer.
        config.ignore_addrs[0].addr = peer(0, 0);
        let _held = own_process::NoFdLeft::hold();
        assert!(config.is_ignored_peer(peer(lo, 7)));
    }

    #[test]
    fn a_named_keychain_that_cannot_be_loaded_is_an_error() {
        let missing = "/no-such-dir/server.p12";
        if own_process::rerun_with_env(&[("EPICS_PVAS_TLS_KEYCHAIN", missing)]) {
            return;
        }
        for load in [PvaServerConfig::with_env, PvaServerConfig::with_tls_env] {
            let refused = load(PvaServerConfig::isolated()).err().unwrap();
            assert_eq!(refused.kind(), std::io::ErrorKind::InvalidInput);
            let what = refused.to_string();
            assert!(what.contains("TLS configuration"), "{what}");
            assert!(what.contains(missing), "{what}");
        }
    }

    #[test]
    fn a_tls_option_that_cannot_be_read_is_an_error() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_OPTIONS", Some("")),
            ("EPICS_PVAS_TLS_KEYCHAIN", None),
            ("EPICS_PVA_TLS_KEYCHAIN", None),
        ]) {
            return;
        }
        for option in [
            "disable_plaintext=on",
            "no_plaintext=true",
            "client_cert=requre",
            "client_cert:require",
            "disable_plaintext:true",
            "disable_plaintext",
            "clientcert=require",
        ] {
            // SAFETY: no other thread of the child reads the environment.
            unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", option) };
            for load in [PvaServerConfig::with_env, PvaServerConfig::with_tls_env] {
                let refused = load(PvaServerConfig::isolated()).err().unwrap();
                assert_eq!(refused.kind(), std::io::ErrorKind::InvalidInput);
                let what = refused.to_string();
                assert!(what.contains(&format!("`{option}`")), "{what}");
            }
        }
    }

    #[test]
    fn with_tls_env_takes_the_tls_settings_and_no_other() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_KEYCHAIN", ""),
            ("EPICS_PVAS_TLS_PORT", "15076"),
            ("EPICS_PVAS_TLS_OPTIONS", "disable_plaintext=true"),
            ("EPICS_PVAS_TLS_HANDSHAKE_TMO", "3"),
            ("EPICS_PVAS_SERVER_PORT", "15075"),
            ("EPICS_PVAS_BROADCAST_PORT", "15077"),
            ("EPICS_PVAS_INTF_ADDR_LIST", "127.0.0.1"),
            ("EPICS_PVA_CONN_TMO", "7"),
        ]) {
            return;
        }
        let tls_settings =
            |c: &PvaServerConfig| (c.tls_port, c.disable_plaintext, c.tls_handshake_timeout);
        let others = |c: &PvaServerConfig| {
            let ports = (c.tcp_port, c.udp_port);
            (ports, c.interfaces.clone(), c.idle_timeout)
        };
        let before = PvaServerConfig::isolated();
        let tls = before.clone().with_tls_env().unwrap();
        let all = before.clone().with_env().unwrap();
        let named = (15076, true, Duration::from_secs(3));
        assert_eq!(tls_settings(&tls), named);
        assert_eq!(tls_settings(&all), named);
        assert_eq!(others(&tls), others(&before));
        assert_eq!(all.tcp_port, 15075);
    }

    /// A server's interface list of `entries`, in their order, which
    /// `EPICS_PVAS_INTF_ADDR_LIST` would sort.
    #[cfg(target_os = "linux")]
    fn listening_for(entries: &str) -> PvaServerConfig {
        let entries = entries.split(' ');
        PvaServerConfig {
            interfaces: entries
                .map(|e| crate::config::Endpoint::parse(e, 0).unwrap())
                .collect(),
            ..PvaServerConfig::isolated()
        }
    }

    /// Lists of a group on `lo`, whose address is `127.0.0.1`, with what they
    /// listen on. The group is joined there and adds an address of its own only
    /// where no other entry accepts it.
    #[cfg(target_os = "linux")]
    const GROUP_LISTENERS: [(&str, &str); 14] = [
        ("224.0.2.3@lo", "127.0.0.1:0"),
        ("[ff02::42:1]@lo", "127.0.0.1:0"),
        ("[ff02::42:1%lo]", "[::]:0"),
        ("0.0.0.0 224.0.2.3@lo", "[::]:0"),
        ("0.0.0.0 [ff02::42:1]@lo", "[::]:0"),
        ("0.0.0.0 [ff02::42:1%lo]", "[::]:0"),
        ("[::] 224.0.2.3@lo", "[::]:0"),
        ("[::] [ff02::42:1]@lo", "[::]:0"),
        ("[::] [ff02::42:1%lo]", "[::]:0"),
        ("224.0.2.4 224.0.2.3@lo", "[::]:0"),
        ("[ff02::42:1%lo] 224.0.2.3@lo", "[::]:0"),
        ("127.0.0.1 224.0.2.3@lo", "127.0.0.1:0"),
        ("127.0.0.2 224.0.2.3@lo", "127.0.0.2:0 127.0.0.1:0"),
        ("[::1] [ff02::42:1]@lo", "[::1]:0 127.0.0.1:0"),
    ];

    /// Every list of [`GROUP_LISTENERS`] in both orders: `start` succeeds, and
    /// each address is listened on `times`.
    #[cfg(target_os = "linux")]
    fn groups_add_listeners(
        tls: &PvaServerConfig,
        times: usize,
        start: impl Fn(&PvaServerConfig) -> Started,
    ) {
        for (entries, want) in GROUP_LISTENERS {
            let (first, last) = entries.split_once(' ').unwrap_or((entries, ""));
            let want: Vec<SocketAddr> = want.split(' ').map(|a| a.parse().unwrap()).collect();
            for entries in [entries, format!("{last} {first}").trim()] {
                let config = PvaServerConfig {
                    tls: tls.tls.clone(),
                    ..listening_for(entries)
                };
                let mut got = config.tcp_listeners().unwrap();
                got.sort();
                let mut want = want.repeat(times);
                want.sort();
                assert_eq!(got, want, "{entries}");
                for (way, started) in start(&config) {
                    assert_eq!(started, Ok(()), "{entries}: {way}");
                }
            }
        }
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn a_group_adds_a_listener_only_where_no_other_entry_accepts() {
        let plain = PvaServerConfig::isolated();
        groups_add_listeners(&plain, 1, |config| {
            [start_plain(config), start_tokio(config)].concat()
        });
    }

    #[cfg(all(target_os = "linux", feature = "tls"))]
    #[test]
    fn a_group_adds_a_tls_listener_only_where_no_other_entry_accepts() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let tls = with_keychain(&dir, &server_identity(), "EPICS_PVAS_TLS_KEYCHAIN");
        groups_add_listeners(&tls, 2, start_tokio);
    }

    /// An entry that names the server's own port listens where the group does.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_group_adds_no_listener_beside_an_entry_on_the_servers_port() {
        let mut config = listening_for("127.0.0.1:15075 224.0.2.3@lo");
        config.tcp_port = 15075;
        let on = |port| SocketAddr::from((Ipv4Addr::LOCALHOST, port));
        assert_eq!(config.tcp_listeners().unwrap(), [on(15075)]);
        config.tcp_port = 15076;
        assert_eq!(config.tcp_listeners().unwrap(), [on(15075), on(15076)]);
    }

    /// An address that no interface holds does not stop the server, and it is
    /// the join that says so; a name that no interface has does stop it.
    #[test]
    fn a_group_interface_at_an_unheld_address_listens_on_every_interface() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_INTF_ADDR_LIST", "224.0.2.3@192.0.2.7"),
            ("EPICS_PVAS_SERVER_PORT", "15075"),
        ]) {
            return;
        }
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let mut config = PvaServerConfig::isolated().with_env().unwrap();
        let listeners = config.tcp_listeners().unwrap();
        let said = errlog.finish();
        let entry = std::mem::replace(
            &mut config.interfaces,
            vec![SocketAddr::from((Ipv4Addr::UNSPECIFIED, 0)).into()],
        );
        assert_eq!(listeners, config.tcp_listeners().unwrap(), "{entry:?}");
        assert!(said.is_empty(), "{said:?}");

        config.interfaces = vec![crate::config::Endpoint::parse("224.0.2.3@nosuch", 0).unwrap()];
        config.tcp_listeners().unwrap_err();
    }

    /// The start itself says it, as the address may have gone since the list
    /// was read, and only of a group that nothing else in the list outdoes.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_start_says_once_which_group_opens_it_on_every_interface() {
        if own_process::rerun_with_env(&[("EPICS_PVAS_INTF_ADDR_LIST", "")]) {
            return;
        }
        for (entries, groups) in [
            ("224.0.2.3@192.0.2.7", &["224.0.2.3"][..]),
            ("[ff02::42:1]@2001:db8::7", &["[ff02::42:1]"]),
            (
                "224.0.2.3@192.0.2.7 224.0.2.4@192.0.2.8",
                &["224.0.2.3", "224.0.2.4"],
            ),
            ("127.0.0.1 224.0.2.3@192.0.2.7", &["224.0.2.3"]),
            ("224.0.2.3@192.0.2.7 224.0.2.4", &[]),
            ("0.0.0.0 224.0.2.3@192.0.2.7", &[]),
            ("224.0.2.3@127.0.0.1", &[]),
        ] {
            let config = listening_for(entries);
            let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
            config.tcp_listeners().unwrap();
            let mut started = [start_plain(&config), start_tokio(&config)].concat();
            let said = errlog.finish();
            // It listens on the address it is given, not on the list.
            started.retain(|(way, _)| *way != "run_tcp_server");
            let starts = started.len();
            match entries.starts_with("127.0.0.1 ") {
                true => all_refuse(started, "Address already in use"),
                false => all_serve(started),
            }
            let opened = |line: &&String| line.contains("the server is to listen on every");
            assert_eq!(
                said.iter().filter(opened).count(),
                starts * groups.len(),
                "{entries}: {said:?}"
            );
            for group in groups {
                let named = format!("given for the group {group}:");
                let lines = said.iter().filter(|line| line.contains(&named));
                assert_eq!(lines.count(), starts, "{entries}: {said:?}");
            }
        }
    }

    type Started = Vec<(&'static str, Result<(), String>)>;

    fn no_pvs() -> Arc<SharedSource> {
        Arc::new(SharedSource::new())
    }

    /// Every way to start a server that serves plain TCP only.
    fn start_plain(config: &PvaServerConfig) -> Started {
        let any = (Ipv4Addr::LOCALHOST, 0);
        Vec::from([
            (
                "blocking",
                BlockingPvaServer::bind(any, no_pvs(), config.clone())
                    .map(drop)
                    .map_err(|e| e.to_string()),
            ),
            (
                "native",
                BoundPva::bind(no_pvs(), config.clone())
                    .map(drop)
                    .map_err(|e| e.to_string()),
            ),
            #[cfg(unix)]
            (
                "reactor",
                crate::server_native::reactor::ReactorPvaServer::bind(
                    any,
                    no_pvs(),
                    config.clone(),
                )
                .map(drop)
                .map_err(|e| e.to_string()),
            ),
        ])
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): not built on the exec backend, which has none
    // of the servers it starts; the tests calling it run and pass there.
    /// Every way to start a server that serves TLS too, where there is one.
    #[cfg(tokio_backend)]
    fn start_tokio(config: &PvaServerConfig) -> Started {
        use crate::server_native::{accept::run_tcp_server, runtime::PvaServer};
        let any = (Ipv4Addr::LOCALHOST, 0).into();
        let runtime = tokio::runtime::Runtime::new().unwrap();
        runtime.block_on(async {
            let listening = run_tcp_server(no_pvs(), any, config.clone());
            vec![
                (
                    "PvaServer",
                    PvaServer::start(no_pvs(), config.clone())
                        .map(drop)
                        .map_err(|e| e.to_string()),
                ),
                (
                    "run_tcp_server",
                    // It ends at once only when it is refused.
                    futures_util::FutureExt::now_or_never(listening)
                        .unwrap_or(Ok(()))
                        .map_err(|e| e.to_string()),
                ),
            ]
        })
    }

    #[cfg(exec_backend)]
    fn start_tokio(_: &PvaServerConfig) -> Started {
        Vec::new()
    }

    fn all_serve(started: Started) {
        for (way, started) in started {
            assert_eq!(started, Ok(()), "{way}");
        }
    }

    fn all_refuse(started: Started, names: &str) {
        for (way, started) in started {
            let what = started.expect_err(way);
            assert!(what.contains(names), "{way}: {what}");
        }
    }

    fn no_server_starts(config: &PvaServerConfig) {
        assert!(config.disable_plaintext && config.tls.is_none());
        all_refuse(start_tokio(config), "disable_plaintext=true");
        all_refuse(start_plain(config), "disable_plaintext=true");
    }

    #[test]
    fn disable_plaintext_set_by_hand_needs_tls_to_serve() {
        let plain = PvaServerConfig::isolated();
        all_serve(start_tokio(&plain));
        all_serve(start_plain(&plain));
        no_server_starts(&PvaServerConfig {
            disable_plaintext: true,
            ..plain
        });
    }

    #[test]
    fn disable_plaintext_without_a_keychain_starts_no_server() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_OPTIONS", Some("disable_plaintext=true")),
            ("EPICS_PVAS_TLS_KEYCHAIN", None),
            ("EPICS_PVA_TLS_KEYCHAIN", None),
        ]) {
            return;
        }
        no_server_starts(&PvaServerConfig::isolated().with_env().unwrap());
    }

    #[test]
    fn disable_plaintext_with_tls_disabled_starts_no_server() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_OPTIONS", "disable_plaintext=true"),
            ("EPICS_PVAS_TLS_KEYCHAIN", "/no-such-dir/server.p12"),
            ("EPICS_PVA_TLS_DISABLE", "YES"),
        ]) {
            return;
        }
        no_server_starts(&PvaServerConfig::isolated().with_env().unwrap());
    }

    /// [`PvaServerConfig::with_env`] where `variable` names a keychain of
    /// `pems`, in a process of its own.
    #[cfg(feature = "tls")]
    fn with_keychain(dir: &std::path::Path, pems: &[String], variable: &str) -> PvaServerConfig {
        let path = dir.join("keychain.pem");
        std::fs::write(&path, pems.concat()).unwrap();
        // SAFETY: no other thread of this process reads the environment.
        unsafe { own_process::set_in_own_process(variable, &path) };
        PvaServerConfig::isolated().with_env().unwrap()
    }

    #[cfg(feature = "tls")]
    fn server_identity() -> [String; 2] {
        let cert = rcgen::generate_simple_self_signed(vec!["127.0.0.1".into()]).unwrap();
        [cert.cert.pem(), cert.key_pair.serialize_pem()]
    }

    #[cfg(feature = "tls")]
    fn ca_only() -> [String; 1] {
        let mut params = rcgen::CertificateParams::new(Vec::new()).unwrap();
        params.is_ca = rcgen::IsCa::Ca(rcgen::BasicConstraints::Unconstrained);
        let key = rcgen::KeyPair::generate().unwrap();
        [params.self_signed(&key).unwrap().pem()]
    }

    #[cfg(feature = "tls")]
    #[test]
    fn a_keychain_is_served_or_refused_never_dropped() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let named = with_keychain(&dir, &server_identity(), "EPICS_PVAS_TLS_KEYCHAIN");
        assert!(named.tls.is_some());
        let by_hand = PvaServerConfig {
            tls: named.tls.clone(),
            ..PvaServerConfig::isolated()
        };
        for config in [named, by_hand] {
            all_serve(start_tokio(&config));
            all_refuse(start_plain(&config), "plain TCP only");
        }
    }

    #[cfg(feature = "tls")]
    #[test]
    fn disable_plaintext_with_a_keychain_needs_a_driver_that_serves_it() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        // SAFETY: no other thread of this process reads the environment.
        unsafe {
            own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", "disable_plaintext=true");
        }
        let config = with_keychain(&dir, &server_identity(), "EPICS_PVAS_TLS_KEYCHAIN");
        assert!(config.disable_plaintext && config.tls.is_some());
        all_serve(start_tokio(&config));
        all_refuse(start_plain(&config), "disable_plaintext=true");
    }

    #[cfg(feature = "tls")]
    #[test]
    fn disable_plaintext_on_a_shared_keychain_of_cas_only_starts_no_server() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        // SAFETY: no other thread of this process reads the environment.
        unsafe {
            own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", "disable_plaintext=true");
        }
        no_server_starts(&with_keychain(&dir, &ca_only(), "EPICS_PVA_TLS_KEYCHAIN"));
    }

    /// [`server_identity`], valid for the one year from `year`.
    #[cfg(feature = "tls")]
    fn server_identity_of(year: i32) -> [String; 2] {
        let mut params = rcgen::CertificateParams::new(vec!["127.0.0.1".into()]).unwrap();
        params.not_before = rcgen::date_time_ymd(year, 1, 1);
        params.not_after = rcgen::date_time_ymd(year + 1, 1, 1);
        let key = rcgen::KeyPair::generate().unwrap();
        [params.self_signed(&key).unwrap().pem(), key.serialize_pem()]
    }

    #[cfg(feature = "tls")]
    fn an_expired_certificate_is_not_served(variable: &str) {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let said = epics_base_rs::runtime::log::ErrlogCapture::start();
        let plain = with_keychain(&dir, &server_identity_of(2020), variable);
        let said = said.finish();
        let why = |what: &str| {
            what.contains(&format!("{variable}: keychain"))
                && what.contains("keychain.pem")
                && what.contains("expired on Fri, 01 Jan 2021")
        };
        assert!(plain.tls.is_none());
        assert_eq!(said.len(), 1, "{said:?}");
        assert!(said[0].contains("Disabled for server"), "{said:?}");
        assert!(why(&said[0]), "{said:?}");

        let tls_only = || PvaServerConfig {
            disable_plaintext: true,
            ..PvaServerConfig::isolated()
        };
        let mut refused = vec![tls_only().with_env()];
        for (options, config) in [
            ("disable_plaintext=true", PvaServerConfig::isolated()),
            ("client_cert=require", PvaServerConfig::isolated()),
            ("client_cert=require disable_plaintext=false", tls_only()),
        ] {
            // SAFETY: no other thread of this process reads the environment.
            unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", options) };
            refused.push(config.with_env());
        }
        for refused in refused {
            let what = refused.err().unwrap().to_string();
            assert!(why(&what), "{what}");
        }
        // SAFETY: as above.
        unsafe {
            own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", "disable_plaintext=no");
        }
        let allowed = tls_only().with_env().unwrap();
        for config in [plain, allowed] {
            assert!(config.tls.is_none() && !config.disable_plaintext);
            all_serve(start_tokio(&config));
            all_serve(start_plain(&config));
        }
    }

    #[cfg(feature = "tls")]
    #[test]
    fn an_expired_certificate_of_the_servers_is_not_served() {
        an_expired_certificate_is_not_served("EPICS_PVAS_TLS_KEYCHAIN");
    }

    #[cfg(feature = "tls")]
    #[test]
    fn an_expired_certificate_of_the_host_is_not_served() {
        an_expired_certificate_is_not_served("EPICS_PVA_TLS_KEYCHAIN");
    }

    /// `client_cert=require` that cannot be kept: the server starts without
    /// TLS and says so, or not at all where nobody gets in without TLS.
    #[cfg(feature = "tls")]
    fn required_in_vain(why: &str) {
        for options in [
            "client_cert=require",
            "client_cert=require disable_plaintext=no",
        ] {
            // SAFETY: no other thread of this process reads the environment.
            unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", options) };
            let said = epics_base_rs::runtime::log::ErrlogCapture::start();
            let config = PvaServerConfig::isolated().with_env().unwrap();
            let said = said.finish();
            let [line] = &said[..] else {
                panic!("{said:?}")
            };
            assert!(line.contains("Disabled for server"), "{line}");
            assert!(line.contains("no client is asked for a certificate"));
            assert!(line.contains("client_cert=require, but "), "{line}");
            assert!(line.contains(why), "{line}");
            assert!(config.tls.is_none());
            all_serve(start_tokio(&config));
            all_serve(start_plain(&config));
        }
        // SAFETY: as above.
        let set = |options| unsafe {
            own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", options);
        };
        for (options, disable_plaintext) in [
            ("client_cert=require disable_plaintext=true", false),
            ("client_cert=require", true),
        ] {
            set(options);
            let said = epics_base_rs::runtime::log::ErrlogCapture::start();
            let tls_only = PvaServerConfig {
                disable_plaintext,
                ..PvaServerConfig::isolated()
            };
            match tls_only.with_env() {
                Ok(config) => no_server_starts(&config),
                Err(e) => assert!(e.to_string().contains(why), "{e}"),
            }
            assert_eq!(said.finish(), [""; 0]);
        }
    }

    #[cfg(feature = "tls")]
    #[test]
    fn requiring_client_certificates_without_a_keychain_is_an_error_on_the_console() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_KEYCHAIN", None::<&str>),
            ("EPICS_PVA_TLS_KEYCHAIN", None),
            ("EPICS_PVA_TLS_DISABLE", None),
        ]) {
            return;
        }
        required_in_vain("no keychain is named");
        // SAFETY: no other thread of this process reads the environment.
        let set = |variable, value| unsafe { own_process::set_in_own_process(variable, value) };
        set("EPICS_PVA_TLS_KEYCHAIN", "/no-such-dir/host.p12");
        set("EPICS_PVAS_TLS_KEYCHAIN", "");
        required_in_vain("no keychain is named");
        set("EPICS_PVA_TLS_DISABLE", "YES");
        required_in_vain("EPICS_PVA_TLS_DISABLE");
    }

    #[cfg(feature = "tls")]
    #[test]
    fn requiring_client_certificates_without_a_root_ca_serves_no_tls() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        for variable in ["EPICS_PVA_TLS_KEYCHAIN", "EPICS_PVAS_TLS_KEYCHAIN"] {
            with_keychain(&dir, &server_identity(), variable);
            required_in_vain("keychain.pem\" has no root CA certificate");
            // SAFETY: no other thread of this process reads the environment.
            unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", "") };
        }
    }

    #[cfg(feature = "tls")]
    #[test]
    fn a_keychain_without_a_root_ca_is_served_and_asks_no_client() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let site = Party::root("Site Root");
        let pems = keychain_of(&site.leaf("ioc"), &[]);
        for variable in ["EPICS_PVA_TLS_KEYCHAIN", "EPICS_PVAS_TLS_KEYCHAIN"] {
            for options in ["", "client_cert=optional", "disable_plaintext=true"] {
                // SAFETY: no other thread of this process reads the environment.
                unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", options) };
                let said = epics_base_rs::runtime::log::ErrlogCapture::start();
                let config = with_keychain(&dir, &pems, variable);
                let said = said.finish();
                let [line] = &said[..] else {
                    panic!("{said:?}")
                };
                assert!(line.contains("No client is asked for a certificate"));
                assert!(line.contains("keychain.pem\" has no root CA certificate"));
                assert!(takes(config.tls.as_deref().unwrap(), &site, None));
                all_serve(start_tokio(&config));
            }
        }
    }

    /// As on a board that starts before its clock is set.
    #[cfg(feature = "tls")]
    #[test]
    fn a_certificate_that_is_not_valid_yet_is_served() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let pems = [&server_identity_of(2200)[..], &ca_only()].concat();
        for variable in ["EPICS_PVA_TLS_KEYCHAIN", "EPICS_PVAS_TLS_KEYCHAIN"] {
            for options in ["", "client_cert=require", "disable_plaintext=true"] {
                // SAFETY: no other thread of this process reads the environment.
                unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", options) };
                let said = epics_base_rs::runtime::log::ErrlogCapture::start();
                let config = with_keychain(&dir, &pems, variable);
                let said = said.finish();
                assert!(config.tls.is_some(), "{variable} {options}");
                assert_eq!(said.len(), 1, "{said:?}");
                assert!(said[0].contains(&format!("{variable}: keychain")));
                assert!(said[0].contains("not valid before Wed, 01 Jan 2200"));
                all_serve(start_tokio(&config));
            }
        }
    }

    #[cfg(feature = "tls")]
    #[test]
    fn a_shared_keychain_of_cas_only_starts_a_server_without_tls() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let config = with_keychain(&dir, &ca_only(), "EPICS_PVA_TLS_KEYCHAIN");
        assert!(config.tls.is_none());
        all_serve(start_tokio(&config));
        all_serve(start_plain(&config));
    }

    /// A server the tests start by [`start_plain`] serves without the shared
    /// keychain, offers plaintext alone, and says once why.
    #[cfg(feature = "tls")]
    #[test]
    fn a_shared_keychain_is_left_out_by_a_driver_without_tls() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let config = with_keychain(&dir, &server_identity(), "EPICS_PVA_TLS_KEYCHAIN");
        assert!(config.tls.is_some());
        all_serve(start_tokio(&config));
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let started = start_plain(&config);
        let said = errlog.finish();
        assert_eq!(said.len(), started.len(), "{said:?}");
        for line in said {
            assert!(line.contains("Disabled for server : EPICS_PVA_TLS_KEYCHAIN"));
            assert!(line.contains("plain TCP only"), "{line}");
        }
        all_serve(started);

        let mut served = config.clone();
        ServListeners::bind((Ipv4Addr::LOCALHOST, 0), &mut served).unwrap();
        assert_eq!(Transports::of(&served, 1), Transports::Tcp(1));

        let other = with_keychain(&dir, &server_identity(), "EPICS_PVA_TLS_KEYCHAIN");
        all_refuse(
            start_plain(&PvaServerConfig {
                tls: other.tls,
                ..config.clone()
            }),
            "plain TCP only",
        );
        all_refuse(
            start_plain(&PvaServerConfig {
                disable_plaintext: true,
                ..config
            }),
            "disable_plaintext=true",
        );
    }

    /// Keychain variables' values that cannot be loaded, each with a part of
    /// why.
    #[cfg(feature = "tls")]
    fn unloadable(dir: &std::path::Path) -> Vec<(String, &'static str)> {
        let file = |name: &str, text: &str| {
            let path = dir.join(name);
            std::fs::write(&path, text).unwrap();
            path.to_str().unwrap().to_owned()
        };
        let at = |path: &str| dir.join(path).to_str().unwrap().to_owned();
        let [cert, key] = server_identity();
        vec![
            (at("no-such-file.pem"), "I/O error reading"),
            (at(""), "I/O error reading"),
            (file("empty.pem", ""), "PKCS#12"),
            (file("text.p12", "not a keychain"), "PKCS#12"),
            (file("cut.pem", &cert[..cert.len() / 2]), "PEM parse error"),
            (
                file("two.pem", &[&server_identity()[0], &key[..]].concat()),
                "no valid leaf certificate",
            ),
            #[cfg(feature = "pkcs12")]
            (
                format!(
                    "{}/tests/fixtures/pkcs12/aes-sha384.p12;notThePassword",
                    env!("CARGO_MANIFEST_DIR")
                ),
                "MAC verification failed",
            ),
        ]
    }

    #[cfg(feature = "tls")]
    #[test]
    fn a_shared_keychain_that_cannot_be_loaded_stops_only_a_driver_with_tls() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let by_hand = with_keychain(&dir, &server_identity(), "EPICS_PVA_TLS_KEYCHAIN").tls;
        for (keychain, why) in unloadable(&dir) {
            // SAFETY: no other thread of this process reads the environment.
            unsafe { own_process::set_in_own_process("EPICS_PVA_TLS_KEYCHAIN", &keychain) };
            let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
            let config = PvaServerConfig::isolated().with_env().unwrap();
            let started = start_plain(&config);
            let said = errlog.finish();
            assert_eq!(said.len(), started.len(), "{keychain}: {said:?}");
            for line in said {
                assert!(line.contains("Disabled for server : EPICS_PVA_TLS_KEYCHAIN"));
                assert!(line.contains("plain TCP only"), "{line}");
            }
            all_serve(started);
            let path = keychain.split(';').next().unwrap();
            for (way, refused) in start_tokio(&config) {
                let what = refused.expect_err(&keychain);
                assert!(what.contains(path) && what.contains(why), "{way}: {what}");
                assert!(!what.contains("notThePassword"), "{way}: {what}");
            }

            let mut served = config.clone();
            ServListeners::bind((Ipv4Addr::LOCALHOST, 0), &mut served).unwrap();
            assert_eq!(Transports::of(&served, 1), Transports::Tcp(1));

            let tls_only = PvaServerConfig {
                disable_plaintext: true,
                ..config.clone()
            };
            all_refuse(start_tokio(&tls_only), path);
            all_refuse(start_plain(&tls_only), "disable_plaintext=true");
            let with_tls = PvaServerConfig {
                tls: by_hand.clone(),
                ..config
            };
            all_serve(start_tokio(&with_tls));
            all_refuse(start_plain(&with_tls), "plain TCP only");
        }
    }

    #[cfg(feature = "tls")]
    #[test]
    fn a_shared_keychain_over_a_tls_set_by_hand_is_not_left_out() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let shared = with_keychain(&dir, &server_identity(), "EPICS_PVA_TLS_KEYCHAIN");
        let by_hand = PvaServerConfig {
            tls: shared.tls.clone(),
            ..PvaServerConfig::isolated()
        };
        let config = by_hand.clone().with_env().unwrap();
        all_serve(start_tokio(&config));
        all_refuse(start_plain(&config), "plain TCP only");
        // A second read of the environment is not a `tls` set by hand.
        all_serve(start_plain(&shared.with_env().unwrap()));

        for (keychain, why) in unloadable(&dir) {
            // SAFETY: no other thread of this process reads the environment.
            unsafe { own_process::set_in_own_process("EPICS_PVA_TLS_KEYCHAIN", &keychain) };
            let refused = by_hand.clone().with_env().err();
            let what = refused.expect(&keychain).to_string();
            assert!(what.contains(why), "{what}");
        }
    }

    #[cfg(feature = "tls")]
    #[test]
    fn a_keychain_that_cannot_be_loaded_is_an_error_where_tls_is_asked_for() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        // Once named, the server's own variable is the one that is read.
        for (variable, options) in [
            ("EPICS_PVA_TLS_KEYCHAIN", "client_cert=require"),
            ("EPICS_PVA_TLS_KEYCHAIN", "disable_plaintext=true"),
            ("EPICS_PVAS_TLS_KEYCHAIN", ""),
        ] {
            for (keychain, why) in unloadable(&dir) {
                // SAFETY: no other thread of this process reads the environment.
                unsafe {
                    own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", options);
                    own_process::set_in_own_process(variable, &keychain);
                }
                let refused = PvaServerConfig::isolated().with_env().err();
                let what = refused.expect(&keychain).to_string();
                let path = keychain.split(';').next().unwrap();
                assert!(what.contains(why) && what.contains(path), "{what}");
            }
        }
    }

    #[cfg(feature = "tls")]
    #[test]
    fn a_shared_keychain_with_options_that_ask_for_tls_is_not_left_out() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let with_root = [&server_identity()[..], &ca_only()].concat();
        for options in ["client_cert=require", "disable_plaintext=true"] {
            // SAFETY: no other thread of this process reads the environment.
            unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", options) };
            let config = with_keychain(&dir, &with_root, "EPICS_PVA_TLS_KEYCHAIN");
            all_serve(start_tokio(&config));
            all_refuse(start_plain(&config), "plain TCP only");
        }
    }

    #[cfg(feature = "tls")]
    use crate::auth::{
        TlsServerConfig,
        tls::tests::{Party, client_of, handshake},
    };

    /// A `tls` as a program sets it: a certificate from `site`, and clients
    /// verified against `site`.
    #[cfg(feature = "tls")]
    fn tls_in_code(
        site: &Party,
        require_client_cert: bool,
        provider: rustls::crypto::CryptoProvider,
        revoked: &[&Party],
    ) -> TlsServerConfig {
        let mut trust_roots = rustls::RootCertStore::empty();
        trust_roots.add(site.der()).unwrap();
        let (trust_roots, provider) = (Arc::new(trust_roots), Arc::new(provider));
        let mut verifier = rustls::server::WebPkiClientVerifier::builder_with_provider(
            trust_roots.clone(),
            provider.clone(),
        );
        if !require_client_cert {
            verifier = verifier.allow_unauthenticated();
        }
        if !revoked.is_empty() {
            verifier = verifier.with_crls([site.revocation_list(revoked)]);
        }
        let server = site.leaf("in-code");
        let config = rustls::ServerConfig::builder_with_provider(provider)
            .with_safe_default_protocol_versions()
            .unwrap()
            .with_client_cert_verifier(verifier.build().unwrap())
            .with_single_cert(vec![server.der()], server.private_key())
            .unwrap();
        TlsServerConfig {
            config: Arc::new(config),
            require_client_cert,
            trust_roots,
        }
    }

    #[cfg(feature = "tls")]
    fn keychain_of(server: &Party, roots: &[&Party]) -> Vec<String> {
        let mut pems = vec![server.cert.pem(), server.key.serialize_pem()];
        pems.extend(roots.iter().map(|root| root.cert.pem()));
        pems
    }

    /// Whether `tls`, with a certificate from `site`, takes this client.
    #[cfg(feature = "tls")]
    fn takes(tls: &TlsServerConfig, site: &Party, client: Option<&Party>) -> bool {
        let client = match client {
            Some(client) => client_of(site, client, &[]),
            None => {
                let mut roots = rustls::RootCertStore::empty();
                roots.add(site.der()).unwrap();
                rustls::ClientConfig::builder()
                    .with_root_certificates(roots)
                    .with_no_client_auth()
            }
        };
        match handshake(&tls.config, client) {
            Ok(_) => true,
            Err(rustls::Error::NoCertificatesPresented | rustls::Error::InvalidCertificate(_)) => {
                false
            }
            Err(e) => panic!("{e}"),
        }
    }

    #[cfg(feature = "tls")]
    #[test]
    fn each_tls_option_is_the_environments_else_the_codes_else_off() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let [code, named] = ["Code Root", "Named Root"].map(Party::root);
        let ring = rustls::crypto::ring::default_provider;
        let in_code =
            [false, true].map(|require| Arc::new(tls_in_code(&code, require, ring(), &[])));
        let in_code = [None, Some(&in_code[0]), Some(&in_code[1])];
        let pems = keychain_of(&named.leaf("named"), &[&named]);
        let path = dir.join("keychain.pem");
        std::fs::write(&path, pems.concat()).unwrap();

        let cert_said = [
            (None, ""),
            (Some(false), "client_cert=optional"),
            (Some(true), "client_cert=require"),
        ];
        let plain_said = [
            (None, ""),
            (Some(false), " disable_plaintext=false"),
            (Some(true), " disable_plaintext=true"),
        ];
        // Once named, the server's own variable is the one that is read.
        for variable in ["", "EPICS_PVA_TLS_KEYCHAIN", "EPICS_PVAS_TLS_KEYCHAIN"] {
            let site = if variable.is_empty() { &code } else { &named };
            let known = site.leaf("client");
            if !variable.is_empty() {
                // SAFETY: no other thread of this process reads the environment.
                unsafe { own_process::set_in_own_process(variable, &path) };
            }
            for ((cert, cert_said), (plain, plain_said)) in cert_said
                .into_iter()
                .flat_map(|cert| plain_said.map(|plain| (cert, plain)))
            {
                let options = [cert_said, plain_said].concat();
                // SAFETY: as above.
                unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", &options) };
                for (tls, disable_plaintext) in in_code
                    .into_iter()
                    .flat_map(|tls| [false, true].map(|plain| (tls, plain)))
                {
                    let set = tls.map(|tls| tls.require_client_cert);
                    let what = format!(
                        "keychain `{variable}`, said `{options}`, set {set:?} {disable_plaintext}"
                    );
                    let once = PvaServerConfig {
                        tls: tls.cloned(),
                        disable_plaintext,
                        ..PvaServerConfig::isolated()
                    }
                    .with_env()
                    .unwrap();
                    let twice = once.clone().with_env().unwrap();
                    for config in [once, twice] {
                        let plain = plain.unwrap_or(disable_plaintext);
                        assert_eq!(config.disable_plaintext, plain, "{what}");
                        let Some(tls) = config.tls else {
                            assert!(variable.is_empty() && set.is_none(), "{what}");
                            continue;
                        };
                        let require = cert.or(set).unwrap_or(false);
                        assert_eq!(takes(&tls, site, None), !require, "{what}");
                        assert_eq!(tls.require_client_cert, require, "{what}");
                        assert!(takes(&tls, site, Some(&known)), "{what}");
                    }
                }
            }
        }
    }

    /// Each start reads the text of the one config, whose locks read
    /// differently while the other thread is at it.
    #[cfg(feature = "tls")]
    #[test]
    fn two_threads_start_servers_from_one_tls_set_by_hand() {
        if own_process::rerun_with_env(&[("EPICS_PVAS_TLS_OPTIONS", "client_cert=require")]) {
            return;
        }
        let ring = rustls::crypto::ring::default_provider();
        let tls = tls_in_code(&Party::root("Code Root"), false, ring, &[]);
        let by_hand = PvaServerConfig {
            tls: Some(Arc::new(tls)),
            ..PvaServerConfig::isolated()
        };
        let _errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let refused = || {
            let starts = (0..1000).map(|_| by_hand.clone().with_env());
            starts.filter_map(Result::err).collect::<Vec<_>>()
        };
        let refused = std::thread::scope(|scope| {
            let other = scope.spawn(refused);
            let mut all = refused();
            all.extend(other.join().unwrap());
            all
        });
        assert!(refused.is_empty(), "{} of 2000: {refused:?}", refused.len());
    }

    /// A keychain names a certificate and, if it holds a root CA, whom clients
    /// are verified against. The rest is as the program set it.
    #[cfg(feature = "tls")]
    #[test]
    fn a_keychain_over_a_tls_set_by_hand_replaces_what_it_holds() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let [code, named] = ["Code Root", "Named Root"].map(Party::root);
        let mut provider = rustls::crypto::ring::default_provider();
        provider.cipher_suites.truncate(1);
        let suite = provider.cipher_suites[0];
        let mut tls = tls_in_code(&code, true, provider, &[]);
        let config = Arc::get_mut(&mut tls.config).unwrap();
        config.alpn_protocols = vec![b"pva".to_vec()];
        config.max_fragment_size = Some(1024);
        let by_hand = PvaServerConfig {
            tls: Some(Arc::new(tls)),
            ..PvaServerConfig::isolated()
        };
        let server = named.leaf("named");
        for (roots, clients, others) in [(&[][..], &code, &named), (&[&named][..], &named, &code)] {
            let path = dir.join("keychain.pem");
            std::fs::write(&path, keychain_of(&server, roots).concat()).unwrap();
            // SAFETY: no other thread of this process reads the environment.
            unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_KEYCHAIN", &path) };
            let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
            let once = by_hand.clone().with_env().unwrap();
            let twice = once.clone().with_env().unwrap();
            let said = errlog.finish();
            for config in [once, twice] {
                let tls = config.tls.unwrap();
                assert!(tls.require_client_cert);
                assert!(!takes(&tls, &named, None));
                assert!(takes(&tls, &named, Some(&clients.leaf("known"))));
                assert!(!takes(&tls, &named, Some(&others.leaf("unknown"))));
                assert_eq!(tls.config.crypto_provider().cipher_suites, [suite]);
                assert_eq!(tls.config.alpn_protocols, [b"pva"]);
                assert_eq!(tls.config.max_fragment_size, Some(1024));
            }
            // Only a new way to verify clients can lose something.
            assert_eq!(said.len(), roots.len(), "{said:?}");
            for line in said {
                assert!(line.contains("client_cert=require,"), "{line}");
            }
        }
    }

    /// The keychain a server cannot use leaves the `tls` it was given, and
    /// what that asks of clients.
    #[cfg(feature = "tls")]
    #[test]
    fn a_keychain_that_is_not_served_leaves_the_tls_set_by_hand() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let code = Party::root("Code Root");
        let ring = rustls::crypto::ring::default_provider();
        let by_hand = PvaServerConfig {
            tls: Some(Arc::new(tls_in_code(&code, true, ring, &[]))),
            ..PvaServerConfig::isolated()
        };
        for pems in [&ca_only()[..], &server_identity_of(2020)] {
            let path = dir.join("keychain.pem");
            std::fs::write(&path, pems.concat()).unwrap();
            for (options, require) in [("", true), ("client_cert=optional", false)] {
                // SAFETY: no other thread of this process reads the environment.
                unsafe {
                    own_process::set_in_own_process("EPICS_PVA_TLS_KEYCHAIN", &path);
                    own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", options);
                }
                let tls = by_hand.clone().with_env().unwrap().tls.unwrap();
                assert_eq!(tls.require_client_cert, require, "{options}");
                assert_eq!(takes(&tls, &code, None), !require, "{options}");
                assert!(takes(&tls, &code, Some(&code.leaf("client"))));
            }
        }
    }

    /// Without a root CA to verify clients with, `client_cert` cannot be
    /// changed: `optional` would ask no client for a certificate.
    #[cfg(feature = "tls")]
    #[test]
    fn client_cert_over_a_tls_set_by_hand_needs_a_root_ca() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let code = Party::root("Code Root");
        let path = dir.join("keychain.pem");
        let named = Party::root("Named Root").leaf("named");
        std::fs::write(&path, keychain_of(&named, &[]).concat()).unwrap();
        for (keychain, names) in [
            ("", "`trust_roots`"),
            (path.to_str().unwrap(), "keychain.pem"),
        ] {
            for (option, set) in [
                ("client_cert=optional", true),
                ("client_cert=require", false),
            ] {
                let ring = rustls::crypto::ring::default_provider();
                let mut tls = tls_in_code(&code, set, ring, &[]);
                tls.trust_roots = Arc::new(rustls::RootCertStore::empty());
                let by_hand = PvaServerConfig {
                    tls: Some(Arc::new(tls)),
                    ..PvaServerConfig::isolated()
                };
                // SAFETY: no other thread of this process reads the environment.
                unsafe {
                    own_process::set_in_own_process("EPICS_PVAS_TLS_KEYCHAIN", keychain);
                    own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", option);
                }
                let what = by_hand.with_env().err().unwrap().to_string();
                assert!(what.contains(option) && what.contains(names), "{what}");
                assert!(what.contains("no root CA certificate"), "{what}");
            }
        }
    }

    /// What cannot be made again is not given up for a keychain or an option.
    #[cfg(feature = "tls")]
    #[test]
    fn revocation_lists_over_which_a_keychain_is_named_are_kept_or_an_error() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let [code, named] = ["Code Root", "Named Root"].map(Party::root);
        let [known, revoked] = ["known", "revoked"].map(|cn| code.leaf(cn));
        let ring = rustls::crypto::ring::default_provider();
        let by_hand = PvaServerConfig {
            tls: Some(Arc::new(tls_in_code(&code, true, ring, &[&revoked]))),
            ..PvaServerConfig::isolated()
        };
        let path = dir.join("keychain.pem");
        let server = named.leaf("named");
        // Once named, the server's own variable is the one that is read.
        for variable in ["EPICS_PVA_TLS_KEYCHAIN", "EPICS_PVAS_TLS_KEYCHAIN"] {
            for (roots, options, kept) in [
                (&[][..], "", true),
                (&[&code], "", true),
                (&[], "client_cert=optional", false),
                (&[&named], "", false),
            ] {
                std::fs::write(&path, keychain_of(&server, roots).concat()).unwrap();
                // SAFETY: no other thread of this process reads the environment.
                unsafe {
                    own_process::set_in_own_process(variable, &path);
                    own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", options);
                }
                match by_hand.clone().with_env() {
                    Ok(config) => {
                        assert!(kept, "{variable} {options}");
                        let tls = config.tls.unwrap();
                        assert!(takes(&tls, &named, Some(&known)));
                        assert!(!takes(&tls, &named, Some(&revoked)));
                        assert!(!takes(&tls, &named, None));
                    }
                    Err(e) => assert!(!kept && e.to_string().contains("revocation lists"), "{e}"),
                }
            }
        }
    }

    #[cfg(feature = "tls")]
    #[test]
    fn a_rustls_setting_that_cannot_be_copied_is_kept_or_an_error() {
        let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
            return;
        };
        let [code, named] = ["Code Root", "Named Root"].map(Party::root);
        let ring = rustls::crypto::ring::default_provider();
        let mut tls = tls_in_code(&code, true, ring, &[]);
        Arc::get_mut(&mut tls.config).unwrap().max_tls13_tickets = 4;
        let by_hand = PvaServerConfig {
            tls: Some(Arc::new(tls)),
            ..PvaServerConfig::isolated()
        };
        let path = dir.join("keychain.pem");
        let server = named.leaf("named");
        // SAFETY: no other thread of this process reads the environment.
        unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_KEYCHAIN", &path) };

        std::fs::write(&path, keychain_of(&server, &[]).concat()).unwrap();
        let config = by_hand.clone().with_env().unwrap();
        assert_eq!(config.tls.unwrap().config.max_tls13_tickets, 4);

        std::fs::write(&path, keychain_of(&server, &[&named]).concat()).unwrap();
        let e = by_hand.with_env().err().unwrap().to_string();
        assert!(e.contains("max_tls13_tickets"), "{e}");
    }

    /// A driver without TLS still leaves it out.
    #[cfg(feature = "tls")]
    #[test]
    fn a_shared_tls_that_an_option_changes_stays_shared() {
        if own_process::rerun_with_env(&[("EPICS_PVA_TLS_OPTIONS", "client_cert=optional")]) {
            return;
        }
        let code = Party::root("Code Root");
        let ring = rustls::crypto::ring::default_provider();
        let tls = Arc::new(tls_in_code(&code, true, ring, &[]));
        let shared = PvaServerConfig {
            tls: Some(tls.clone()),
            shared_tls: Some(Ok(tls)),
            ..PvaServerConfig::isolated()
        };
        let config = shared.with_env().unwrap();
        assert!(config.tls_is_shared());
        assert!(takes(&config.tls.unwrap(), &code, None));
    }
}
