//! Channel Access server — CaServer and CaServerBuilder.
//!
//! CaServerBuilder delegates all IOC-level bootstrap logic to
//! [`epics_base_rs::server::ioc_builder::IocBuilder`] and adds only
//! CA-specific configuration (port, access security).

// RTEMS-EXEC-MODEL-ALLOW(3): this file does not build on the exec backend —
// `server/mod.rs` gates it on `tokio_backend`.
#[cfg(feature = "experimental-rust-tls")]
use std::path::PathBuf;
use std::sync::Arc;

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::net::cas_server_port;
use epics_base_rs::runtime::task::BlockingBridge;
use epics_base_rs::server::record::Record;
use epics_base_rs::types::EpicsValue;
use parking_lot::Mutex;

use super::acf_reload::{AcfReload, Load};
#[cfg(feature = "experimental-rust-tls")]
use super::server_tls::{ServerTls, TlsSlot};
use super::stats::ServerStats;
use super::{addr_list, beacon, tcp, udp};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::{access_security, autosave, device_support, ioc_builder, iocsh};

/// Builder for CaServer configuration.
///
/// IOC-level methods (`pv`, `record`, `db_file`, `register_device_support`,
/// etc.) delegate to the inner [`ioc_builder::IocBuilder`].  Only `port()`,
/// `acf()`, and `acf_file()` are CA-specific.
pub struct CaServerBuilder {
    ioc: ioc_builder::IocBuilder,
    /// The database this server will serve when someone else already
    /// built it — see [`AdoptedDatabase`]. `None` builds one from `ioc`.
    served: Option<AdoptedDatabase>,
    /// UDP discovery port — clients send SEARCH packets here. Defaults
    /// to `EPICS_CA_SERVER_PORT` or 5064.
    port: u16,
    /// Explicit TCP listen port override. When `None`, resolved at
    /// `build()` time from `EPICS_CAS_SERVER_PORT`, falling back to
    /// `port`. Lets the canonical UDP port stay at 5064 while each
    /// IOC binds a unique TCP port (epics-base PR #69).
    tcp_port: Option<u16>,
    /// The policy, and the file it came from when `acf_file` gave it.
    acf: Option<(Option<String>, access_security::AccessSecurityConfig)>,
    /// The error of a config [`Self::with_tls`] cannot use is
    /// [`Self::build`]'s to return.
    #[cfg(feature = "experimental-rust-tls")]
    tls: CaResult<ServerTls>,
    /// Optional mDNS instance name for service discovery. When set
    /// (and `discovery` feature is enabled), the server announces
    /// itself as `<instance>._epics-ca._tcp.local.` on the link-local
    /// segment.
    mdns_instance: Option<String>,
    /// Extra TXT key=value pairs attached to the mDNS announce.
    mdns_txt: Vec<(String, String)>,
    /// Optional RFC 2136 Dynamic DNS UPDATE registration.
    #[cfg(feature = "discovery-dns-update")]
    dns_update: Option<crate::discovery::DnsRegistration>,
    /// Optional audit logger. When set, security-relevant events
    /// (connect, caput, ACF deny, ...) land in the configured sink.
    audit: Option<crate::audit::AuditLogger>,
    /// Optional bind address for the HTTP introspection listener.
    introspection_addr: Option<std::net::SocketAddr>,
    /// Grace (seconds) of the opt-in SIGTERM drain; `None` when
    /// `EPICS_CAS_DRAIN_GRACE_SECS` is unset and SIGTERM has no drain.
    drain_grace_secs: Option<u64>,
    /// Optional capability-token verifier. When set, the CLIENT_NAME
    /// payload is treated as a `cap:<token>` and verified before its
    /// resolved subject is used for ACF matching. Unset, such a payload
    /// is the user `unverified`; a plain name is trusted either way.
    #[cfg(feature = "cap-tokens")]
    cap_token_verifier: Option<Arc<crate::cap_token::TokenVerifier>>,
    /// Sockets `iocInit` already bound ([`Self::bound`]); `None` binds in
    /// [`Self::build`].
    bound: Option<RsrvSockets>,
}

/// RSRV's sockets, bound by `iocInit` at C's `dbInitServers()` point
/// (`rsrv_init`) and served by the runner from `iocRun`.
pub struct RsrvSockets {
    tcp: tcp::BoundTcp,
    udp: udp::BoundUdp,
}

impl RsrvSockets {
    /// C `rsrv_init` on this backend; [`crate::server::rsrv_init`].
    pub(crate) async fn bind(
        args: epics_base_rs::server::ioc_app::ServerInitArgs,
    ) -> CaResult<Self> {
        let (tcp, udp) = bind_sockets(args.port, args.tcp_port.unwrap_or(args.port)).await?;
        Ok(Self { tcp, udp })
    }
}

/// A database a lifecycle already loaded and carried through `iocInit`,
/// with the live cells that lifecycle owns.
///
/// C separates `iocBuild` from `iocRun`, so an application may load its
/// records, run its `st.cmd` against them and only then hand the finished
/// database to a server. This port expressed that as a second CONSTRUCTOR
/// rather than a second SOURCE: `CaServer::from_parts` wrote its own
/// `CaServer` literal, which is why TLS, mDNS and DNS-UPDATE were absent
/// from it — not by decision, but because that literal never mentioned them
/// — and why `softioc-rs` had to refuse those flags by name as soon as a
/// startup script was given. Absent from the builder, the database is built
/// from the builder's own [`ioc_builder::IocBuilder`] instead; either way
/// there is one constructor, so a server option cannot go missing on one
/// route again.
struct AdoptedDatabase {
    db: Arc<PvDatabase>,
    autosave_config: Option<(autosave::SaveSetConfig, autosave::SaveStrategy)>,
    autosave_manager: Option<Arc<autosave::AutosaveManager>>,
}

impl CaServerBuilder {
    pub fn new() -> Self {
        Self {
            ioc: ioc_builder::IocBuilder::new(),
            served: None,
            // SERVER-side port reader honours EPICS_CAS_SERVER_PORT >
            // EPICS_CA_SERVER_PORT > 5064 (caservertask.c:492-499).
            port: cas_server_port(),
            tcp_port: None,
            acf: None,
            #[cfg(feature = "experimental-rust-tls")]
            tls: Ok(ServerTls::from_env()),
            mdns_instance: None,
            mdns_txt: Vec::new(),
            #[cfg(feature = "discovery-dns-update")]
            dns_update: None,
            // Resolved in `build`, not here: constructing the logger starts
            // its writer task, and `CaServerBuilder::new` is a plain `fn` that
            // a caller may run before any runtime exists. An explicit
            // `.audit(..)` still wins over the environment.
            audit: None,
            introspection_addr: introspection_from_env(),
            drain_grace_secs: drain_grace_from_env(),
            #[cfg(feature = "cap-tokens")]
            cap_token_verifier: None,
            bound: None,
        }
    }

    /// Serve on the sockets RSRV's init bound at `iocInit`
    /// ([`take_rsrv_sockets`](crate::server::take_rsrv_sockets)); the port
    /// settings are then the ones it bound with.
    pub fn bound(mut self, sockets: RsrvSockets) -> Self {
        self.bound = Some(sockets);
        self
    }

    /// Bind an HTTP introspection endpoint exposing
    /// `/healthz`, `/info`, `/clients`, `/queues`. Plain JSON, no
    /// authentication — bind to `127.0.0.1:<port>` for IOC-local
    /// probes or to a private interface for facility tooling.
    pub fn with_introspection(mut self, addr: std::net::SocketAddr) -> Self {
        self.introspection_addr = Some(addr);
        self
    }

    /// Wire a structured audit log. Every connection lifecycle event
    /// and every `caput` lands as one JSON line in the supplied sink.
    /// Useful for compliance and forensic review; cost is one
    /// `Option::is_some()` check per event when omitted.
    pub fn audit(mut self, logger: crate::audit::AuditLogger) -> Self {
        self.audit = Some(logger);
        self
    }

    /// Announce this IOC via mDNS as
    /// `<instance>._epics-ca._tcp.local.`. Requires the `discovery`
    /// cargo feature; without it the call still compiles but emits a
    /// warning at startup and announces nothing.
    pub fn announce_mdns(mut self, instance: impl Into<String>) -> Self {
        self.mdns_instance = Some(instance.into());
        self
    }

    /// Attach a key=value pair to the mDNS announce TXT record.
    /// Useful for site-wide metadata: `version`, `asg`, `owner`.
    pub fn announce_txt(mut self, key: impl Into<String>, value: impl Into<String>) -> Self {
        self.mdns_txt.push((key.into(), value.into()));
        self
    }

    /// Self-register with a unicast DNS server via RFC 2136 Dynamic
    /// DNS UPDATE. The server adds SRV/PTR/TXT records on startup,
    /// refreshes them periodically (`reg.keepalive`), and removes
    /// them when it stops: at SIGTERM, SIGINT or the exit callbacks, or
    /// when its `run` future is dropped. The process then waits for the
    /// DNS server, for up to 2 seconds. Requires the
    /// `discovery-dns-update` cargo feature.
    #[cfg(feature = "discovery-dns-update")]
    pub fn register_dns_update(mut self, reg: crate::discovery::DnsRegistration) -> Self {
        self.dns_update = Some(reg);
        self
    }

    /// Enable CA over TLS using the supplied server-side configuration;
    /// the `EPICS_CAS_TLS_*` variables are then not read. Built with the
    /// `experimental-rust-tls` cargo feature.
    #[cfg(feature = "experimental-rust-tls")]
    pub fn with_tls(mut self, tls: crate::tls::TlsConfig) -> Self {
        self.tls = ServerTls::config(tls);
        self
    }

    /// Take the files given over those of the environment, which supplies
    /// each one not given ([`TlsPaths::or_env`]). They are read when the
    /// server starts serving, so a startup script may still set a variable,
    /// and again by [`CaServer::reload_tls`].
    #[cfg(feature = "experimental-rust-tls")]
    pub fn with_tls_files(
        mut self,
        cert: Option<PathBuf>,
        key: Option<PathBuf>,
        client_ca: Option<PathBuf>,
    ) -> Self {
        self.tls = Ok(ServerTls::files(cert, key, client_ca));
        self
    }

    // ── CA-specific methods ──────────────────────────────────────────

    /// Set the UDP discovery port (default: `EPICS_CA_SERVER_PORT` or 5064).
    ///
    /// When no [`Self::tcp_port`] override is provided, the TCP listener
    /// inherits this port — preserving the historical
    /// "one port for both" behaviour for callers that don't need a
    /// split-port deployment.
    pub fn port(mut self, port: u16) -> Self {
        self.port = port;
        self
    }

    /// Set the TCP listen port independently from the UDP search port.
    ///
    /// Mirrors epics-base PR #69 (`EPICS_CAS_SERVER_PORT`): multiple
    /// IOCs on one host can each bind a unique TCP port while every
    /// IOC keeps the canonical UDP search port (5064). The UDP search
    /// responder advertises this TCP port back in SEARCH_REPLY so
    /// clients connect to the correct listener.
    ///
    /// When unset, the TCP port is resolved at `build()` time from
    /// `EPICS_CAS_SERVER_PORT`; if that env var is also unset, the TCP
    /// port falls back to [`Self::port`].
    pub fn tcp_port(mut self, port: u16) -> Self {
        self.tcp_port = Some(port);
        self
    }

    /// Load an access security configuration file. The path is
    /// retained so `CaServer::reload_acf()` can later re-read it.
    pub fn acf_file(mut self, path: &str) -> CaResult<Self> {
        let content = std::fs::read(path).map_err(CaError::Io)?;
        self.acf = Some((Some(path.into()), access_security::parse_acf(&content)?));
        Ok(self)
    }

    /// Set access security configuration directly.
    pub fn acf(mut self, config: access_security::AccessSecurityConfig) -> Self {
        self.acf = Some((None, config));
        self
    }

    // ── IOC-delegated methods ────────────────────────────────────────

    /// Add a simple PV to be created on server start.
    pub fn pv(mut self, name: &str, initial: EpicsValue) -> Self {
        self.ioc = self.ioc.pv(name, initial);
        self
    }

    /// Add a record to be created on server start.
    pub fn record(mut self, name: &str, record: impl Record) -> Self {
        self.ioc = self.ioc.record(name, record);
        self
    }

    /// Add a pre-boxed record to be created on server start.
    pub fn record_boxed(mut self, name: &str, record: Box<dyn Record>) -> Self {
        self.ioc = self.ioc.record_boxed(name, record);
        self
    }

    /// Load records from a .db file.
    pub fn db_file(
        mut self,
        path: &str,
        macros: &std::collections::HashMap<String, String>,
    ) -> CaResult<Self> {
        self.ioc = self.ioc.db_file(path, macros)?;
        Ok(self)
    }

    /// Load records from a .db string.
    pub fn db_string(
        mut self,
        content: &str,
        macros: &std::collections::HashMap<String, String>,
    ) -> CaResult<Self> {
        self.ioc = self.ioc.db_string(content, macros)?;
        Ok(self)
    }

    /// Register a device support: its factory under `devsup.choice`, and
    /// `devsup` as a row of `record_type`'s device menu.
    pub fn register_device_support<F>(
        mut self,
        record_type: &str,
        devsup: &'static epics_base_rs::server::record::DevSup,
        factory: F,
    ) -> Self
    where
        F: Fn() -> Box<dyn device_support::DeviceSupport> + Send + Sync + 'static,
    {
        self.ioc = self
            .ioc
            .register_device_support(record_type, devsup, factory);
        self
    }

    /// Register an external record type factory.
    pub fn register_record_type<F>(mut self, type_name: &str, factory: F) -> Self
    where
        F: Fn() -> Box<dyn Record> + Send + Sync + 'static,
    {
        self.ioc = self.ioc.register_record_type(type_name, factory);
        self
    }

    /// Register a subroutine function by name (for sub/aSub records).
    ///
    /// The closure returns the C `long` status: `Ok(0)` for the normal
    /// path, `Ok(n)` with `n < 0` to raise `SOFT_ALARM` at `BRSV` (and, for
    /// `aSub`, publish the status as `VAL`). See `SubroutineFn`.
    pub fn register_subroutine<F>(mut self, name: &str, func: F) -> Self
    where
        F: Fn(&mut dyn Record) -> CaResult<i64> + Send + Sync + 'static,
    {
        self.ioc = self.ioc.register_subroutine(name, func);
        self
    }

    /// Configure autosave with one save set and its save method.
    pub fn autosave(
        mut self,
        config: autosave::SaveSetConfig,
        method: autosave::SaveStrategy,
    ) -> Self {
        self.ioc = self.ioc.autosave(config, method);
        self
    }

    /// Build the server.
    ///
    /// The TCP listeners and UDP search-responder sockets are bound
    /// here, so a returned `CaServer` is already listening: a client
    /// may connect (or SEARCH) the instant `build()` returns, before
    /// [`CaServer::run`] has been spawned or polled. Callers therefore
    /// never need to sleep for a startup window — see
    /// [`CaServer::tcp_port`] for the port actually bound.
    pub async fn build(self) -> CaResult<CaServer> {
        // The audit logger owns a writer task, so building one needs the
        // reactor. `build` is `async`; `CaServerBuilder::new` is not, which is
        // why the environment default moved down here.
        let build_reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("CaServerBuilder::build is awaited on a runtime");
        #[cfg(feature = "experimental-rust-tls")]
        let tls = Arc::new(self.tls?);
        // The one place a database becomes a served database, whichever
        // side it came from.
        let (db, autosave_config, autosave_manager) = match self.served {
            None => {
                let (db, autosave_config) = self.ioc.build_served().await?;
                (db, autosave_config, None)
            }
            Some(AdoptedDatabase {
                db,
                autosave_config,
                autosave_manager,
            }) => (db, autosave_config, autosave_manager),
        };
        let (conn_tx, _) = tokio::sync::broadcast::channel(64);
        let (acf_reload_tx, _) = tokio::sync::broadcast::channel(16);
        // C parity (caservertask.c:492-500): `ca_udp_port =
        // ca_server_port` — UDP and TCP bind the same value unless
        // the Rust-extension `.tcp_port(...)` was used to split. The
        // `self.port` field already incorporates the
        // `EPICS_CAS_SERVER_PORT > EPICS_CA_SERVER_PORT` precedence
        // via cas_server_port() at builder construction.
        let (tcp, udp) = match self.bound {
            Some(RsrvSockets { tcp, udp }) => (tcp, udp),
            None => bind_sockets(self.port, self.tcp_port.unwrap_or(self.port)).await?,
        };
        // After the last failure: an adopted database's cell is shared, and a
        // server that does not start leaves its policy alone.
        let (path, policy) = self.acf.unzip();
        let last = path.flatten().zip(policy.clone());
        access_security::serve_acf(&db, policy);
        let acf_reload = AcfReload::new(
            db.clone(),
            BlockingBridge::capture(),
            acf_reload_tx.clone(),
            last.map(|(path, policy)| Load { path, policy }),
        );
        let server = CaServer {
            db,
            port: udp.port(),
            tcp_port: tcp.port(),
            tcp,
            udp,
            stats: Arc::new(ServerStats::default()),
            acf_reload,
            acf_reload_tx,
            autosave_config,
            autosave_manager,
            conn_events: Some(conn_tx),
            #[cfg(feature = "experimental-rust-tls")]
            tls,
            mdns_instance: self.mdns_instance,
            mdns_txt: self.mdns_txt,
            #[cfg(feature = "discovery-dns-update")]
            dns_update: self.dns_update,
            audit: self.audit.or_else(|| audit_from_env(&build_reactor)),
            introspection_addr: self.introspection_addr,
            drain_grace_secs: self.drain_grace_secs,
            #[cfg(feature = "cap-tokens")]
            cap_token_verifier: self.cap_token_verifier,
            beacon_reset: Arc::new(tokio::sync::Notify::new()),
        };
        // C `rsrv_init` fills the statics `casr` reads at the moment RSRV's
        // sockets are bound (`caservertask.c:1519-1560`), not when a shell is
        // started. Here for the same reason: the dual-protocol runner stands
        // its CA server up with a bare `run()` and puts the iocsh on the PVA
        // side, so a publication inside `run_with_shell` left `casr` and the
        // `dbsr` layer report empty on every `scope-ioc`-shaped IOC.
        crate::server::iocsh::publish_casr_source(
            server.stats(),
            crate::server::casr_addrs(
                server.udp.responders(),
                server.port,
                server.tcp_port,
                &addr_list::from_env()?,
            ),
        );
        Ok(server)
    }

    /// Install a capability-token verifier. When set, CLIENT_NAME
    /// payloads beginning with `cap:` are passed to
    /// [`crate::cap_token::TokenVerifier::verify`]; the resolved
    /// `sub` claim becomes the ACF-matched username. Unprefixed
    /// CLIENT_NAME values still pass through unchanged.
    #[cfg(feature = "cap-tokens")]
    pub fn with_cap_token_verifier(
        mut self,
        verifier: Arc<crate::cap_token::TokenVerifier>,
    ) -> Self {
        self.cap_token_verifier = Some(verifier);
        self
    }

    /// A builder that serves a database someone else already built —
    /// `IocApplication`'s, after its startup script and its `iocInit`.
    ///
    /// It enforces `db`'s own policy cell ([`PvDatabase::acf`]), so this
    /// server, the sibling PVA/QSRV servers and the iocsh `asInit` command
    /// all gate on one cell; [`Self::acf`] and [`Self::acf_file`] replace the
    /// policy in it. The database-building methods (`pv`, `record`, `db_file`,
    /// `register_*`) belong to [`Self::new`]'s route and do nothing here;
    /// every SERVER-side option — port, access security, TLS, mDNS,
    /// DNS-UPDATE, audit, introspection, drain — applies to both.
    pub fn serving(
        db: Arc<PvDatabase>,
        autosave_config: Option<(autosave::SaveSetConfig, autosave::SaveStrategy)>,
        autosave_manager: Option<Arc<autosave::AutosaveManager>>,
    ) -> Self {
        Self {
            served: Some(AdoptedDatabase {
                db,
                autosave_config,
                autosave_manager,
            }),
            ..Self::new()
        }
    }
}

/// A cloneable, detachable handle that triggers `CA_PROTO_ACCESS_RIGHTS`
/// re-evaluation for every connected client, equivalent to
/// [`CaServer::notify_access_change`] but usable after [`CaServer::run`]
/// has taken ownership of the server value.
///
/// Obtain one via [`CaServer::access_rights_notifier`]. It wraps a clone of
/// the server's ACF-reload broadcast sender; firing [`Self::notify`] prompts
/// each client's TCP task to re-run its per-channel access computation
/// (including any installed `PvDatabase` access hook) and re-push
/// `CA_PROTO_ACCESS_RIGHTS` only for channels whose computed level changed
/// (libca `oldaccess != access` filter, asLibRoutines.c:1047-1051).
#[derive(Clone)]
pub struct AccessRightsNotifier {
    tx: tokio::sync::broadcast::Sender<()>,
}

impl AccessRightsNotifier {
    /// Prompt every connected client to re-evaluate and re-push
    /// `CA_PROTO_ACCESS_RIGHTS` for its open channels. A send error (no live
    /// subscribers) is a normal transient state and is ignored.
    pub fn notify(&self) {
        let _ = self.tx.send(());
    }
}

/// Bind every socket the server serves on: the TCP listeners and the
/// UDP search responders.
///
/// The single place a `CaServer`'s sockets come into existence — both
/// construction paths ([`CaServerBuilder::build`] and
/// [`CaServer::from_parts`]) go through it, so "a `CaServer` exists"
/// implies "its ports are bound and listening". Binding is what makes
/// a client's `connect()` / SEARCH succeed; `run()` only services what
/// the kernel has already accepted or queued. There is consequently no
/// window between construction and `run()` in which a client is
/// refused, and no readiness sleep for a caller to guess at.
async fn bind_sockets(
    udp_port: u16,
    tcp_port: u16,
) -> CaResult<(crate::server::tcp::BoundTcp, crate::server::udp::BoundUdp)> {
    // `rsrv_init` reports its sizing variables first (`caservertask.c:510-530`).
    epics_base_rs::server::event_queue::configure_events_per_que();
    // deliberate deviation (user-signed-off 2026-10-14), for a bind nothing
    // can recover. C's `tryBind` returns -1 silently on EADDRINUSE and
    // `rsrv_init` drops that interface alone (`caservertask.c:136`, `:630`,
    // `:745-750`), which `bind_udp_responders` does too — for the broadcast
    // socket's `tryBind` as well (`:703`). On any other error
    // `tryBind` prints `CAS: <name> bind ERROR: <why>` and calls
    // `epicsThreadSuspendSelf()` (`:135-141`), and with no interface left
    // `rsrv_init` ends in `cantProceed("CAS: No TCP server started")` (`:752`):
    // `iocInit` hangs on its own thread. Here those two cases return `Err`;
    // under `iocInit` (`RsrvSockets::bind`) it fails the build at the same
    // `dbInitServers()` point and the IOC returns it.
    let mut tcp = crate::server::tcp::bind_tcp_listeners(tcp_port).await?;
    // The TCP set owns the interface list: it has already dropped any address
    // that is no interface of this host (`caservertask.c:225-226`).
    let cfg = addr_list::from_env()?;
    let udp = crate::server::udp::bind_udp_responders_with(
        udp_port,
        tcp.interfaces(),
        &cfg.mcast_addrs,
        tcp.port(),
        &crate::server::udp::responder_broadcast_for,
    )?;
    // An interface whose UDP bind failed is dropped whole, TCP socket
    // included (`caservertask.c:744-749`).
    tcp.retain_interfaces(&udp.interfaces());
    // Here, where the ports become final, so it precedes the shell: from
    // `run()` it raced the shell's EOF exit and was lost when the shell won.
    crate::server::udp::announce_requested_ephemeral(
        (udp_port, udp.port()),
        (tcp_port, tcp.port()),
        cfg.beacon_addrs.len(),
    );
    Ok((tcp, udp))
}

pub struct CaServer {
    db: Arc<PvDatabase>,
    /// UDP discovery port actually bound by the search responders in
    /// `udp` — the port clients SEARCH on. Equal to the configured port,
    /// or the kernel-assigned one when 0 was requested.
    port: u16,
    /// TCP port actually bound by the listeners in `tcp` — the value
    /// SEARCH replies and beacons advertise. Equal to the configured
    /// port unless it was split via [`CaServerBuilder::tcp_port`] /
    /// `EPICS_CAS_SERVER_PORT` (epics-base PR #69), or the configured
    /// port was in use and the ephemeral fallback fired.
    tcp_port: u16,
    /// TCP listeners, bound at construction. See [`tcp::BoundTcp`].
    tcp: crate::server::tcp::BoundTcp,
    /// UDP search responders, bound at construction. See
    /// [`udp::BoundUdp`].
    udp: crate::server::udp::BoundUdp,
    /// Counted by each client's `ServedClient`. Surfaced via
    /// [`Self::stats`] and the `casr` iocsh command.
    stats: Arc<ServerStats>,
    acf_reload: AcfReload,
    /// Fan-out for ACF reload notifications. Each accepted TCP client
    /// subscribes; on `reload_acf*()` we send `()` so every active
    /// connection re-evaluates and re-pushes `CA_PROTO_ACCESS_RIGHTS`
    /// for its open channels. Mirrors RSRV `sendAllUpdateAS`
    /// (caservertask.c:1225) — the broadcast that keeps already-open
    /// channels in sync with rule changes. Fired by `reload_acf*()`
    /// after a config swap and by [`Self::notify_access_change`] for
    /// programmatic access-state changes the server cannot detect.
    acf_reload_tx: tokio::sync::broadcast::Sender<()>,
    autosave_config: Option<(autosave::SaveSetConfig, autosave::SaveStrategy)>,
    autosave_manager: Option<Arc<autosave::AutosaveManager>>,
    /// Optional broadcast channel for connection lifecycle events.
    /// Subscribers (e.g. ca-gateway) get one event per accept/disconnect.
    conn_events: Option<tokio::sync::broadcast::Sender<crate::server::tcp::ServerConnectionEvent>>,
    /// Shared with the `POST /reload-tls` hook. A TLS connection is wrapped
    /// in a `tokio_rustls::server::TlsStream` before the CA handshake runs,
    /// and mTLS gives it a verified peer identity for ACF rule matching.
    #[cfg(feature = "experimental-rust-tls")]
    tls: Arc<ServerTls>,
    /// mDNS instance name to announce as. None disables announce.
    mdns_instance: Option<String>,
    /// Extra TXT key=value pairs for the mDNS announce.
    #[cfg_attr(not(feature = "discovery"), allow(dead_code))]
    mdns_txt: Vec<(String, String)>,
    /// RFC 2136 dynamic DNS UPDATE registration. None disables it.
    #[cfg(feature = "discovery-dns-update")]
    dns_update: Option<crate::discovery::DnsRegistration>,
    /// Optional structured audit logger.
    audit: Option<crate::audit::AuditLogger>,
    /// Optional HTTP introspection bind address.
    introspection_addr: Option<std::net::SocketAddr>,
    /// Grace (seconds) of the opt-in SIGTERM drain, `None` without
    /// EPICS_CAS_DRAIN_GRACE_SECS. Only consumed by the Unix signal
    /// task — kept on the struct for both cfgs so the constructor
    /// signature stays stable across platforms.
    #[cfg_attr(not(unix), allow(dead_code))]
    drain_grace_secs: Option<u64>,
    /// Optional capability-token verifier; threaded into per-client
    /// state at accept time so CLIENT_NAME `cap:<token>` payloads
    /// resolve to a verified subject before ACF lookup.
    #[cfg(feature = "cap-tokens")]
    cap_token_verifier: Option<Arc<crate::cap_token::TokenVerifier>>,
    /// Pulse-able beacon-reset signal. The beacon emitter task awaits
    /// this Notify alongside its periodic timer; firing it interrupts
    /// the next scheduled period and emits a beacon immediately
    /// (mirrors RSRV's `generateBeaconAnomaly`). Held on the struct
    /// (rather than constructed locally in `run()`) so external code
    /// — most importantly the bridge ca_gateway when it discovers a
    /// new upstream PV — can trigger an immediate beacon by calling
    /// [`Self::trigger_beacon_anomaly`].
    beacon_reset: Arc<tokio::sync::Notify>,
}

impl CaServer {
    /// Create a builder for configuring the server.
    pub fn builder() -> CaServerBuilder {
        CaServerBuilder::new()
    }

    /// Pulse the beacon emitter so it sends a beacon immediately
    /// (interrupting the periodic timer) — mirrors RSRV's
    /// `generateBeaconAnomaly`. Used by the bridge ca_gateway when a
    /// new upstream PV is registered so other gateway-aware clients
    /// re-search and pick the gateway as the source for that PV.
    pub fn trigger_beacon_anomaly(&self) {
        self.beacon_reset.notify_one();
    }

    /// Clone of the beacon-reset signal. Lets external coordinators
    /// (e.g. ca-gateway) hold a long-lived handle without a back-ref
    /// to the CaServer itself — important because `run()` consumes
    /// the server, after which there's no `&CaServer` to call
    /// `trigger_beacon_anomaly` on.
    pub fn beacon_anomaly_handle(&self) -> Arc<tokio::sync::Notify> {
        self.beacon_reset.clone()
    }

    /// Construct a CaServer from pre-populated parts.
    /// Used by [`epics_base_rs::server::ioc_app::IocApplication`] after st.cmd execution and
    /// device support wiring. `tcp_port` carries the optional split-port
    /// TCP override (`EPICS_CAS_SERVER_PORT`); pass `None` to share the
    /// UDP discovery port with the TCP listener.
    ///
    /// It enforces `db`'s policy cell ([`PvDatabase::acf`]), so this
    /// server, the sibling PVA/QSRV servers, and the iocsh `asInit` command
    /// all gate on one cell.
    ///
    /// Binds the TCP and UDP sockets, because it IS
    /// [`CaServerBuilder::build`] — the returned server is already
    /// listening, and a bind failure is reported here rather than from
    /// inside a spawned [`Self::run`] task.
    ///
    /// Kept as the short spelling of [`CaServerBuilder::serving`] for the
    /// callers that want nothing but a database and a port. A caller that
    /// also wants TLS, mDNS or DNS-UPDATE on this route uses the builder,
    /// which is now the only thing that constructs a `CaServer`.
    pub async fn from_parts(
        db: Arc<PvDatabase>,
        port: u16,
        tcp_port: Option<u16>,
        autosave_config: Option<(autosave::SaveSetConfig, autosave::SaveStrategy)>,
        autosave_manager: Option<Arc<autosave::AutosaveManager>>,
    ) -> CaResult<Self> {
        let mut builder =
            CaServerBuilder::serving(db, autosave_config, autosave_manager).port(port);
        if let Some(tcp_port) = tcp_port {
            builder = builder.tcp_port(tcp_port);
        }
        builder.build().await
    }

    /// The TCP port the server is listening on.
    ///
    /// Known from construction (the listener is already bound), so a
    /// caller that passed port 0 — or whose configured port was taken
    /// and hit the ephemeral fallback — can read the real port without
    /// waiting for [`Self::run`].
    pub fn tcp_port(&self) -> u16 {
        self.tcp_port
    }

    /// The UDP port the search responders are bound to.
    pub fn udp_port(&self) -> u16 {
        self.port
    }

    /// Re-read the ACF file the policy in force was loaded from, and swap in
    /// the new configuration. Connected clients get their new access rights.
    ///
    /// A policy this server loaded from no file, as `softioc-rs -a` and a
    /// startup script have it, is reloaded by running `asInit`, which reads
    /// the file `asSetFilename` named. Errors when there is no such file, or
    /// no policy in force. Use [`Self::reload_acf_from`] with an explicit
    /// path there.
    pub async fn reload_acf(&self) -> CaResult<()> {
        self.acf_reload.reload(None).await
    }

    /// Re-read ACF from an arbitrary path. Use this when the source has
    /// moved or when the server was originally configured in-memory.
    pub async fn reload_acf_from(&self, path: &str) -> CaResult<()> {
        self.acf_reload.reload(Some(path)).await
    }

    /// The POST /reload-acf hook. A bad file is the response, so the load
    /// runs on the caller; the wait for the first readings runs on `reactor`,
    /// since the hook is called from an introspection handler task, not from
    /// `run`.
    fn reload_acf_hook(
        reload: AcfReload,
        reactor: tokio::runtime::Handle,
    ) -> Arc<dyn Fn() -> Result<(), String> + Send + Sync> {
        Arc::new(move || {
            let path = reload.load(None).map_err(|e| e.to_string())?;
            let reload = reload.clone();
            reactor.spawn(async move { reload.announce(&path).await });
            Ok(())
        })
    }

    /// The file of this server's own that [`Self::reload_acf`] would read;
    /// `None` when it would run `asInit`.
    pub fn acf_source_path(&self) -> Option<String> {
        self.acf_reload.path()
    }

    /// Trigger `CA_PROTO_ACCESS_RIGHTS` re-notification for all connected
    /// clients without touching the ACF configuration. Equivalent to C
    /// `asComputeAllAsg()` (asCa.c:205) — prompts every active TCP
    /// connection to run `reeval_access_rights`, which re-pushes
    /// `CA_PROTO_ACCESS_RIGHTS` only when the computed level changed
    /// (`oldaccess != access` filter, libca parity).
    ///
    /// Use this after programmatic access-security state changes the
    /// server cannot detect automatically — for example, when INP* link
    /// values used by CALC-gated ACF rules change. For ACF-file changes
    /// prefer [`Self::reload_acf_from`], which swaps the config and
    /// notifies in one step.
    pub fn notify_access_change(&self) {
        self.access_rights_notifier().notify();
    }

    /// Snapshot a cloneable, detachable [`AccessRightsNotifier`] that fires
    /// the same access-rights re-evaluation as [`Self::notify_access_change`].
    ///
    /// Unlike `&self`-based `notify_access_change`, the returned handle keeps
    /// working after [`Self::run`] has consumed the server: it holds a clone
    /// of the `acf_reload_tx` sender, and the matching receivers live inside
    /// each connected client's TCP task. A caller (e.g. the CA gateway, whose
    /// upstream manager outlives the `CaServer` value once `run` is spawned)
    /// snapshots this before `run` and fires it whenever a programmatic
    /// access-state change — such as an upstream IOC write-access flip or an
    /// `.acf`/`.pvlist` reload — should re-push `CA_PROTO_ACCESS_RIGHTS` to
    /// already-connected clients (RSRV `sendAllUpdateAS`, caservertask.c:1225).
    pub fn access_rights_notifier(&self) -> AccessRightsNotifier {
        AccessRightsNotifier {
            tx: self.acf_reload_tx.clone(),
        }
    }

    /// Install a TLS server config on a CaServer that was constructed
    /// via [`Self::from_parts`] (which can't accept a TLS config
    /// directly — `from_parts` is shared with non-TLS builds).
    /// Idempotent; replaces any previously set config, and forgets the
    /// files that one was read from. The `EPICS_CAS_TLS_*` variables are then
    /// not read.
    #[cfg(feature = "experimental-rust-tls")]
    pub fn set_tls(&mut self, tls: Arc<tokio_rustls::rustls::ServerConfig>) {
        self.tls.set(tls);
    }

    /// Record the cert/key/client-CA paths for later `reload_tls()`.
    /// A server that took its TLS setup from files has them once it serves;
    /// call this only when overriding programmatically.
    #[cfg(feature = "experimental-rust-tls")]
    pub fn set_tls_paths(&self, paths: TlsPaths) {
        self.tls.set_paths(paths);
    }

    /// Re-read the files the TLS config was read from (or those of
    /// `set_tls_paths`), build a fresh `ServerConfig`, and atomically
    /// swap it in. New TCP accepts use the fresh config immediately;
    /// already-handshaked connections keep their negotiated session
    /// until they close. The most common use is rotating certs
    /// before expiry without restarting the IOC.
    ///
    /// Errors if the server has no TLS config (one read from files is there
    /// once it serves), if it has no files to read, or if they don't load.
    /// The active config is left untouched on error.
    #[cfg(feature = "experimental-rust-tls")]
    pub fn reload_tls(&self) -> Result<(), String> {
        self.tls.reload()
    }

    /// The error of a TLS setup that this server cannot serve.
    pub(crate) fn check_tls(&self) -> CaResult<()> {
        #[cfg(feature = "experimental-rust-tls")]
        return self.resolve_tls().map(drop);
        #[cfg(not(feature = "experimental-rust-tls"))]
        crate::tls::none_for_server("this build has no TLS (cargo feature experimental-rust-tls)")
    }

    /// Settle what this server serves with, once.
    #[cfg(feature = "experimental-rust-tls")]
    fn resolve_tls(&self) -> CaResult<Option<TlsSlot>> {
        self.tls.resolve()
    }

    /// Subscribe to connection lifecycle events. Returns a broadcast
    /// receiver that receives [`crate::server::tcp::ServerConnectionEvent::Connected`] /
    /// `Disconnected` for each accepted client.
    ///
    /// Idempotent: calling multiple times shares the same broadcast sender.
    pub fn connection_events(
        &mut self,
    ) -> tokio::sync::broadcast::Receiver<crate::server::tcp::ServerConnectionEvent> {
        match &self.conn_events {
            Some(tx) => tx.subscribe(),
            None => {
                let (tx, rx) = tokio::sync::broadcast::channel(64);
                self.conn_events = Some(tx);
                rx
            }
        }
    }

    /// Expose PV database for shell/external use.
    pub fn database(&self) -> &Arc<PvDatabase> {
        &self.db
    }

    /// Live connect/disconnect counters + uptime. Backs the `casr`
    /// iocsh command.
    pub fn stats(&self) -> Arc<ServerStats> {
        self.stats.clone()
    }

    /// Run server + interactive shell. Shell exit stops server.
    pub async fn run_with_shell<F>(self, register_fn: F) -> CaResult<()>
    where
        F: FnOnce(&iocsh::IocShell) + Send + 'static,
    {
        let server = Arc::new(self);
        server
            .while_running(server.clone().serve_and_prompt(register_fn))
            .await
    }

    async fn serve_and_prompt<F>(self: Arc<Self>, register_fn: F) -> CaResult<()>
    where
        F: FnOnce(&iocsh::IocShell) + Send + 'static,
    {
        let db = self.db.clone();
        let bridge = BlockingBridge::capture();

        // C `rsrv_register_server` joins the `dbServer` list (`dbServer.c:30`)
        // and `iocRun` then flips the set to `running` (`:157-169`), which is
        // the phase `dbsr` needs before it will call any layer's report. Both
        // belong HERE and not in `run_ca_ioc`: this is the one function every
        // path that stands a CA server behind an iocsh goes through, and
        // `softioc-rs` reaches it without `run_ca_ioc`.
        // Same address lists the `casr` command gets — `dbsr` reaches this
        // layer's report through the same renderer, so the two must not read
        // different lists. A binder failure here costs the address block, not
        // the registration.
        // Built ONCE and handed to both entry points. C's `casr` command and
        // its `dbServer.report` are one function reading one set of lists
        // (`caservertask.c:907`, `:1561-1569`); two derivations here could
        // disagree the moment a binder failure changed one of them.
        // A second call to C's `rsrv_register_server`, for the callers that
        // reach this function without an `IocApplication` (a bare
        // `CaServer::run_with_shell`, and this crate's own tests): they have
        // no head to run the registrar from, and the `dbServer` phase is
        // still `registering` for them. Behind `IocApplication` the head hook
        // has already joined the list and `ioc_run` has moved the phase on,
        // so this one is refused — silently, which is what C's
        // `dbRegisterServer` does outside `registering` too.
        crate::server::iocsh::register_ca_db_server();
        epics_base_rs::server::db_server::db_run_servers();

        // `casr` belongs to the server, not to the caller. C registers it from
        // RSRV's own `iocshRegister` (`caservertask.c:907` via `rsrv_register`),
        // so every `softIoc` has it; the port made it an opt-in the caller had
        // to push into `shell_commands`, and `softioc-rs` — which reaches this
        // function without `run_ca_ioc` — did not, so `casr` answered "Command
        // 'casr' not registered." on the very IOC whose statistics it reports.
        // Registered HERE for the same reason the `dbServer` join above is:
        // this is the one function every CA-server-behind-an-iocsh path goes
        // through. It reaches the INTERACTIVE shell only — this runs after the
        // startup script, so the `st.cmd` half is `iocsh::register_rsrv_commands`,
        // called at the application's head the way C's registrar is.
        let ca_cmds = crate::server::iocsh::ca_server_commands();

        let mark = epics_base_rs::server::db_server::serving_mark([crate::server::RSRV_SERVER]);
        // `run` drives `tokio::net` listeners, so it belongs on the tokio
        // runtime and nowhere else. `bridge.reactor()` used to place it, and
        // under `exec_backend` that is a callback band with no reactor at all:
        // the server bound its sockets at construction and then panicked
        // inside `tokio::net` on the first accepted client, which reads from
        // the outside as an IOC that announces its port and never answers.
        // The bridge itself stays — the shell thread below still needs it to
        // re-enter this runtime.
        let runtime = tokio::runtime::Handle::try_current().expect(
            "CaServer::run_with_shell is awaited on the runtime its listeners bind sockets to",
        );
        // Dropped with this future too, so a caller that gives up on it stops
        // the server as the shell's end does.
        let (serving, stopped) = tokio::sync::oneshot::channel::<std::convert::Infallible>();
        let mut server_handle = runtime.spawn(async move {
            let stopped = async { drop(stopped.await) };
            self.run_until(stopped).await
        });
        if let Some(ended) =
            epics_base_rs::server::db_server::serving_or_ended(&mark, &mut server_handle).await
        {
            return ended.unwrap_or_else(|e| {
                Err(CaError::InvalidValue(format!("CA server task failed: {e}")))
            });
        }

        // C runs `iocsh()` on the thread `epicsThreadInit` listed as `_main_`
        // (`osdThread.c:406-412`), after whatever `main` ran there first.
        let shell_result = match epics_base_rs::runtime::task::run_on_main_thread(move || {
            // The shell administers the policy cell this server enforces,
            // `db`'s, so an interactive `asInit` is a real ACF (re)load.
            let shell = iocsh::IocShell::new(db, bridge);
            for cmd in ca_cmds {
                shell.register(cmd);
            }
            register_fn(&shell);
            shell.run_main_prompt()
        }) {
            Ok(rx) => rx.await,
            Err(e) => Ok(Err(format!("could not start the _main_ thread: {e}"))),
        };

        drop(serving);
        let _ = server_handle.await;

        match shell_result {
            Ok(Ok(())) => Ok(()),
            Ok(Err(e)) => {
                epics_libcom_rs::stderr_println!("shell error: {e}");
                Err(CaError::InvalidValue(e))
            }
            Err(_) => {
                epics_libcom_rs::stderr_println!("shell thread dropped unexpectedly");
                Err(CaError::InvalidValue("shell thread dropped".to_string()))
            }
        }
    }

    /// Add a simple PV at runtime. Returns `Err` when the name is
    /// already registered as a simple PV, record, or alias.
    pub async fn add_pv(&self, name: &str, initial: EpicsValue) -> CaResult<()> {
        self.db.add_pv(name, initial).await
    }

    /// Add a record at runtime. Returns `Err` on duplicate name.
    pub async fn add_record(&self, name: &str, record: impl Record) -> CaResult<()> {
        self.db.add_record(name, Box::new(record)).await
    }

    /// Set a PV value (notifies subscribers).
    pub async fn put(&self, name: &str, value: EpicsValue) -> CaResult<()> {
        self.db.put_pv(name, value).await
    }

    /// Get a PV value.
    pub async fn get(&self, name: &str) -> CaResult<EpicsValue> {
        self.db.get_pv(name)
    }

    /// Run the server (UDP + TCP + beacon) until a part of it fails or the
    /// process is asked to end.
    pub async fn run(&self) -> CaResult<()> {
        self.while_running(self.run_until(std::future::pending()))
            .await
    }

    /// The one place either way of running starts and ends at: nothing runs
    /// over a TLS setup that cannot serve, the save task lasts as long as
    /// `runner`, and nothing returns to a `main` whose own end would replace
    /// the status another thread is ending the process with.
    async fn while_running(
        &self,
        runner: impl std::future::Future<Output = CaResult<()>>,
    ) -> CaResult<()> {
        let ended = async {
            self.check_tls()?;
            let (manager, config) = (self.autosave_manager.clone(), self.autosave_config.clone());
            autosave::with_autosave(&self.db, manager, config, runner).await
        }
        .await;
        if epics_base_rs::runtime::exit::exiting() {
            std::future::pending::<()>().await;
        }
        ended
    }

    /// [`Self::run`] until `stop`. However the run ends, what it owes outside
    /// the process is done by the time this returns; see [`Leaving`].
    async fn run_until(&self, stop: impl std::future::Future<Output = ()>) -> CaResult<()> {
        // Every listener and poller below opens a socket or arms a timer, so
        // all of them are reactor-bound. `run` is the entry the caller awaits
        // on the runtime that owns them, which makes this the one place in the
        // server that has to state the requirement — the sites themselves now
        // take the capability instead of reading a thread-local each.
        //
        // That runtime is tokio's, not the exec model's. `CaServer` is
        // `#[cfg(not(epics_embedded_target))]`, so nothing below ever compiles
        // for RTEMS — the target reaches the network through
        // `server::blocking` — and `runtime::task::Reactor` says in its own
        // docs that its exec-backend arm is the callback band and does not
        // make `tokio::net` work. Because that arm is a ZST whose `current()`
        // never fails, minting the capability from it turned the `expect`
        // below into a check that could not fail and handed the accept loop to
        // a `cbMedium` worker, where `JoinSet::spawn`, `tokio::signal::unix::
        // signal` and the `TcpStream` minted by the first accepted client each
        // panic with "there is no reactor running". Reading the ambient
        // runtime is sound here for the reason
        // `introspection::spawn_on_the_listeners_runtime` gives for its own
        // site: whatever runtime polls `run` is by definition the one that
        // will drive the sockets `run` starts.
        let runtime = tokio::runtime::Handle::try_current()
            .expect("CaServer::run is awaited on the runtime its listeners bind sockets to");
        let (started, shared, exiting) = Started::new(runtime, self.audit.clone());
        // The exit callbacks may have run without this run's own.
        if epics_base_rs::runtime::exit::exiting() {
            std::future::pending::<()>().await;
        }
        tokio::pin!(stop);

        // Drain coordination — shared between the TCP listener
        // (refuses new connections while set) and the introspection /drain
        // admin route (sets when triggered).
        let drain = Arc::new(std::sync::atomic::AtomicBool::new(false));

        // SIGTERM/SIGINT end the process as they end a C IOC, which has no
        // handler, once the server is stopped and the exit callbacks have run:
        // under an `IocApplication` that is its to do and nothing is installed
        // here; run alone, this function does it. The rust-only drain is
        // opt-in (`EPICS_CAS_DRAIN_GRACE_SECS` set): it takes SIGTERM from
        // either owner, stops accepting, keeps the existing clients for the
        // grace and then leaves the same way. The exit callbacks running are
        // the one difference from C left (user decision 2026-10-17).
        #[cfg(unix)]
        use epics_base_rs::server::shutdown_signal::{self as sig, TerminateClaim};
        // Held until the process ends, so a second SIGTERM cannot cut the
        // exit callbacks short.
        #[cfg(unix)]
        let claim = self
            .drain_grace_secs
            .map(|grace| (TerminateClaim::new(), grace));
        #[cfg(unix)]
        let signal = exit_signal(!sig::application_owns(), claim.as_ref(), &drain);
        #[cfg(not(unix))]
        let signal = std::future::pending::<ExitSignal>();
        tokio::pin!(signal);

        let end = tokio::select! {
            biased;
            by = &mut signal => RunEnd::Signal(by),
            () = &mut stop => RunEnd::Told,
            _ = exiting => RunEnd::Exiting,
            ended = self.serve(&started, shared, drain.clone()) => RunEnd::Ended(ended),
        };
        let end = match (started.stop().await, end) {
            (true, end) => end,
            (false, RunEnd::Ended(_)) => RunEnd::Exiting,
            (false, end) => end,
        };
        match end {
            RunEnd::Ended(ended) => ended,
            RunEnd::Told => Ok(()),
            // The exit callbacks stopped the server, which is no end of its
            // own to report. The program may go on after them, and a signal
            // still ends it.
            RunEnd::Exiting => tokio::select! {
                biased;
                () = &mut stop => Ok(()),
                by = &mut signal => exit_by(by).await,
            },
            RunEnd::Signal(by) => exit_by(by).await,
        }
    }

    /// Serve until a serving part fails. Dropping the future and `started`
    /// stops the server.
    async fn serve(
        &self,
        started: &Started,
        shared: tcp::ServerWide,
        drain: Arc<std::sync::atomic::AtomicBool>,
    ) -> CaResult<()> {
        let reactor = started.runtime.clone();
        // The UDP responder takes the backend-agnostic capability by
        // signature. It is not this file's to re-shape, and the tasks it
        // starts are the exec model's to place.
        let seam_reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("CaServer::run is awaited on an executor");

        // Pin the started_at timestamp on first run() so subsequent
        // re-entries don't reset uptime accounting.
        let _ = self.stats.started_at.set(std::time::Instant::now());

        let db_udp = self.db.clone();
        let db_tcp = self.db.clone();
        // Sockets were bound at construction (`bind_sockets`), so the
        // TCP port is already final — no start-up handshake back from
        // the listener task, and nothing downstream (beacon, SEARCH
        // replies, mDNS, introspection) has to wait to learn it.
        let tcp_port = self.tcp_port;
        let bound_tcp = self.tcp.clone();
        let bound_udp = self.udp.clone();

        // NOTE: no scan scheduler here. Scanning (and the PINI=YES pass)
        // is owned by the IOC core — `epics_base_rs::server::scan::
        // ScanOwner`, started by `IocApplication::run` at the C `scanRun`
        // point or by the IOC entry binary — never by a protocol server.
        // The "PINI before after-init hooks" ordering the scheduler arm
        // used to provide lives in `IocApplication::run` (Phase 2b.6 runs
        // PINI, H3 drains the hooks after it, both before this server can
        // accept a client).

        // Use the externally-pulse-able handle held on the struct.
        // Bridge ca_gateway captures `beacon_anomaly_handle()` BEFORE
        // calling run() (which consumes self) and pulses it on
        // upstream PV discovery to fire a beacon immediately.
        let beacon_reset = self.beacon_reset.clone();

        let conn_events = self.conn_events.clone();
        let acf_reload_tx = self.acf_reload_tx.clone();
        #[cfg(feature = "experimental-rust-tls")]
        let tls = self.resolve_tls()?;
        #[cfg(feature = "experimental-rust-tls")]
        let tls_on = tls.is_some();
        #[cfg(feature = "experimental-rust-tls")]
        if tls_on {
            tracing::warn!(
                "═══════════════════════════════════════════════════════════════════════\n  \
                 CA-over-TLS ENABLED — non-standard, Rust-only extension.\n  \
                 C tools (caget/caput/camonitor/EDM/MEDM/CSS) and pyepics CANNOT connect.\n  \
                 For interoperable encryption use network-layer (IPSec/WireGuard/VPN).\n  \
                 ═══════════════════════════════════════════════════════════════════════"
            );
            metrics::counter!("ca_server_tls_enabled_total").increment(1);
        }
        let audit_for_tcp = self.audit.clone();
        let drain_for_tcp = drain.clone();
        #[cfg(feature = "cap-tokens")]
        let cap_token_verifier_for_tcp = self.cap_token_verifier.clone();
        let stats_for_tcp = Some(self.stats.clone());
        let waiting = shared.waiting.clone();
        let tcp_handle = started.spawn(async move {
            #[cfg(feature = "experimental-rust-tls")]
            {
                tcp::serve_tcp(
                    Arc::new(shared),
                    db_tcp,
                    bound_tcp,
                    acf_reload_tx,
                    conn_events,
                    audit_for_tcp,
                    drain_for_tcp,
                    stats_for_tcp,
                    tls,
                    #[cfg(feature = "cap-tokens")]
                    cap_token_verifier_for_tcp,
                )
                .await
            }
            #[cfg(not(feature = "experimental-rust-tls"))]
            {
                tcp::serve_tcp(
                    Arc::new(shared),
                    db_tcp,
                    bound_tcp,
                    acf_reload_tx,
                    conn_events,
                    audit_for_tcp,
                    drain_for_tcp,
                    stats_for_tcp,
                    #[cfg(feature = "cap-tokens")]
                    cap_token_verifier_for_tcp,
                )
                .await
            }
        });

        // `EPICS_RS_HAG_DNS_REFRESH_SECS=N` looks the HAG host names up again
        // every N seconds, so a host that changed its address keeps its rights
        // without a reload (epics-base PR #862/#863). 0 or unset is off.
        if let Some(period) =
            epics_base_rs::runtime::env::get_lossy("EPICS_RS_HAG_DNS_REFRESH_SECS")
                .and_then(|s| s.parse().ok())
                .map(epics_base_rs::runtime::task::Period::from_secs)
        {
            let reload = self.acf_reload.clone();
            started.spawn(async move {
                let mut tick = epics_base_rs::runtime::task::interval(period);
                tick.tick().await; // skip immediate fire
                loop {
                    tick.tick().await;
                    if let Err(e) = reload.refresh_hags().await {
                        tracing::debug!(error = %e, "HAG DNS refresh failed (non-fatal)");
                    }
                }
            });
        }

        let udp_cfg = addr_list::from_env()?;

        // mDNS announce, withdrawn when the run ends.
        // The announced port is the UDP search port: a client adds the
        // discovered address to its SEARCH destinations, so a TCP port
        // announced here is searched on a socket nothing listens on
        // whenever the two differ (`port(0)`, or a split configuration).
        #[cfg(feature = "discovery")]
        if let Some(ref instance) = self.mdns_instance {
            match crate::discovery::MdnsBackend::announce_helper(
                instance,
                self.port,
                self.mdns_txt.clone(),
            ) {
                Ok(announcer) => {
                    tracing::info!(instance = %instance, port = self.port,
                        "mDNS announce active");
                    metrics::counter!("ca_server_mdns_announces_total").increment(1);
                    if let Some(going) = &mut *started.going.lock() {
                        going.mdns = Some(announcer);
                    }
                }
                Err(e) => {
                    tracing::warn!(error = %e, "mDNS announce failed; continuing without it");
                }
            }
        }
        #[cfg(not(feature = "discovery"))]
        if self.mdns_instance.is_some() {
            tracing::warn!(
                "mDNS announce requested via .announce_mdns() but built without `discovery` \
                 cargo feature; ignoring"
            );
        }

        // RFC 2136 dynamic DNS UPDATE, withdrawn when the run ends.
        #[cfg(feature = "discovery-dns-update")]
        if let Some(ref reg) = self.dns_update {
            // The configured port may differ from the actual listening
            // port (e.g. when binding 0 for ephemeral). Patch the
            // registration with the UDP search `port` before sending: a
            // client searches the SRV port (see the mDNS announce above).
            let mut reg = reg.clone();
            reg.port = self.port;
            started.register_in_dns(reg).await;
        }
        #[cfg(not(feature = "discovery-dns-update"))]
        {
            // No-op when feature is off.
        }

        // Optional HTTP introspection endpoint. Bound on the address
        // configured via `with_introspection()` or
        // EPICS_CAS_INTROSPECTION_ADDR. Failures are logged and the CA
        // server keeps running — introspection is non-essential.
        //
        // This used to be split in two by `cfg(tokio_backend)`, the exec-backend
        // arm logging "needs a tokio reactor; not started". The premise of that
        // split was that every *other* socket here was bound at construction,
        // so its task "only polls a resource that is already registered" and is
        // sound on whichever executor the capability names. That is not true of
        // an accept loop: each accepted client mints a fresh `TcpStream`, which
        // has to register with a reactor of its own, so the CA listener panicked
        // on the first connection exactly as introspection did on its first
        // read. With the capability above now the tokio runtime on both
        // backends, neither does, and the endpoint needs no arm of its own.
        if let Some(addr) = self.introspection_addr {
            let state = crate::server::introspection::IntrospectionState::new(tcp_port)
                .with_stats(self.stats.clone());
            // Share the drain flag so POST /drain triggers the same
            // graceful-shutdown path as SIGTERM.
            let state = state.with_drain(drain.clone());
            let state = state.with_reload_acf(Self::reload_acf_hook(
                self.acf_reload.clone(),
                reactor.clone(),
            ));

            #[cfg(feature = "experimental-rust-tls")]
            let state = match tls_on {
                true => {
                    let tls = self.tls.clone();
                    state.with_reload_tls(Arc::new(move || tls.reload()))
                }
                false => state,
            };

            let st = state.clone();
            started.spawn(async move {
                if let Err(e) = crate::server::introspection::run_introspection(addr, st).await {
                    tracing::warn!(error = %e, "introspection HTTP exited");
                }
            });
        }

        let ignore_addrs = udp_cfg.ignore_addrs.clone();
        let udp_reactor = seam_reactor.clone();
        let udp_handle = started.spawn(async move {
            udp::serve_searches(
                waiting,
                &udp_reactor,
                db_udp,
                bound_udp,
                tcp_port,
                ignore_addrs,
            )
            .await
        });

        // C's `rsrv_run` returns having started the accept loop, so `iocRun`
        // — and with it the `iocInit` line of the startup script — cannot
        // return before RSRV is serving (`caservertask.c:766-771`,
        // `iocInit.c:265`). The port spawns this future instead of calling
        // into it, so the fact has to travel back: everything above this
        // point is bound and published, everything below it is the serving
        // loop, and `BuiltIoc::run` holds `iocInit` here.
        let beacon_socket = beacon::beacon_socket().and_then(|s| {
            s.set_nonblocking(true)?;
            tokio::net::UdpSocket::from_std(s)
        })?;
        epics_base_rs::server::db_server::announce_serving(crate::server::RSRV_SERVER);

        tokio::select! {
            r = udp_handle => {
                epics_libcom_rs::stderr_println!("UDP responder exited: {r:?}");
                match r {
                    Ok(inner) => inner,
                    Err(e) => Err(CaError::Io(
                        std::io::Error::new(std::io::ErrorKind::Other, e.to_string())
                    )),
                }
            }
            r = tcp_handle => {
                epics_libcom_rs::stderr_println!("TCP listener exited: {r:?}");
                match r {
                    Ok(inner) => inner,
                    Err(e) => Err(CaError::Io(
                        std::io::Error::new(std::io::ErrorKind::Other, e.to_string())
                    )),
                }
            }
            r = beacon::run_beacon_emitter(
                beacon_socket,
                tcp_port,
                udp_cfg.beacon_addrs.clone(),
                udp_cfg.beacon_period,
                beacon_reset,
                #[cfg(feature = "cap-tokens")]
                None,
            ) => match r {}
        }
    }
}

#[cfg(unix)]
type ExitSignal = epics_base_rs::server::shutdown_signal::ShutdownSignal;
#[cfg(not(unix))]
type ExitSignal = std::convert::Infallible;

/// End the process by `signal`. Off the calling task: the exit callbacks may
/// need its runtime to run.
async fn exit_by(signal: ExitSignal) -> CaResult<()> {
    #[cfg(unix)]
    let end = move || epics_base_rs::server::shutdown_signal::exit_by(signal);
    #[cfg(not(unix))]
    let end = move || match signal {};
    epics_base_rs::runtime::task::spawn_blocking(end)
        .await
        .map_err(|e| CaError::InvalidValue(format!("exit callbacks failed: {e}")))
}

/// Wait for the signal that ends the process: SIGTERM or SIGINT for a server
/// run alone, and SIGTERM after its drain when one is configured.
#[cfg(unix)]
async fn exit_signal(
    standalone: bool,
    drain: Option<&(epics_base_rs::server::shutdown_signal::TerminateClaim, u64)>,
    draining: &std::sync::atomic::AtomicBool,
) -> ExitSignal {
    use epics_base_rs::server::shutdown_signal::{self as sig, ShutdownSignal};
    let drained = async {
        let Some((claim, grace)) = drain else {
            return std::future::pending().await;
        };
        sig::recv_claimed(claim).await;
        tracing::info!(grace_secs = grace, "SIGTERM received; entering drain mode");
        draining.store(true, std::sync::atomic::Ordering::Release);
        metrics::counter!("ca_server_drain_total").increment(1);
        tokio::time::sleep(std::time::Duration::from_secs(*grace)).await;
        tracing::info!("drain grace expired; exiting");
        ShutdownSignal::Terminate
    };
    let direct = async {
        if !standalone {
            return std::future::pending().await;
        }
        tokio::select! {
            () = sig::recv(ShutdownSignal::Terminate) => ShutdownSignal::Terminate,
            () = sig::recv(ShutdownSignal::Interrupt) => ShutdownSignal::Interrupt,
        }
    };
    tokio::select! {
        by = drained => by,
        by = direct => by,
    }
}

/// Everything one [`CaServer::run`] starts in the background. Dropping it
/// stops all of it, so a run that ends, fails part-way or is itself dropped
/// leaves no task behind. So do the exit callbacks of the process, which may
/// run on the very task that polls the run.
struct Started {
    runtime: tokio::runtime::Handle,
    /// `None` once the run has ended.
    going: Arc<Mutex<Option<Going>>>,
    /// Closes when [`Leaving`] is done.
    left: tokio::sync::mpsc::Receiver<std::convert::Infallible>,
    withdrawn: Withdrawn,
}

/// What a run has going, taken by whoever ends it.
struct Going {
    runtime: tokio::runtime::Handle,
    /// Closes when the exit callbacks end the run, which may be going on in
    /// another thread.
    running: tokio::sync::oneshot::Sender<std::convert::Infallible>,
    tasks: Vec<tokio::task::AbortHandle>,
    #[cfg(feature = "discovery")]
    mdns: Option<crate::discovery::MdnsAnnouncer>,
    leaving: Leaving,
}

impl Going {
    /// Stop it all. The leaving goes on by itself, so whoever gives up on the
    /// run does not cut it short.
    fn end(self) {
        // Before the tasks, or the run would report them as failed.
        drop(self.running);
        for task in self.tasks {
            task.abort();
        }
        #[cfg(feature = "discovery")]
        drop(self.mdns);
        self.leaving.begin(&self.runtime);
    }
}

impl Started {
    /// The third value closes when the exit callbacks end the run.
    fn new(
        runtime: tokio::runtime::Handle,
        audit: Option<crate::audit::AuditLogger>,
    ) -> (
        Self,
        tcp::ServerWide,
        tokio::sync::oneshot::Receiver<std::convert::Infallible>,
    ) {
        let (shared, circuits) = tcp::ServerWide::new();
        let (running, exiting) = tokio::sync::oneshot::channel();
        let (logged_at_exit, logged) = std::sync::mpsc::channel();
        let (dns_withdrawn, withdrawn) = std::sync::mpsc::channel();
        let withdrawn = Withdrawn(Arc::new(Mutex::new(withdrawn)));
        let (left_run, left) = tokio::sync::mpsc::channel(1);
        let going = Arc::new(Mutex::new(Some(Going {
            runtime: runtime.clone(),
            running,
            tasks: Vec::new(),
            #[cfg(feature = "discovery")]
            mdns: None,
            leaving: Leaving {
                lines: LastLines {
                    circuits,
                    audit,
                    _written: (logged_at_exit, left_run.clone()),
                },
                #[cfg(feature = "discovery-dns-update")]
                dns: None,
                withdrawn: (dns_withdrawn, left_run),
            },
        })));
        end_at_exit(&runtime, going.clone(), logged, withdrawn.clone());
        let started = Self {
            runtime,
            going,
            left,
            withdrawn,
        };
        (started, shared, exiting)
    }

    fn spawn<T: Send + 'static>(
        &self,
        task: impl std::future::Future<Output = T> + Send + 'static,
    ) -> tokio::task::JoinHandle<T> {
        let handle = self.runtime.spawn(task);
        match &mut *self.going.lock() {
            Some(going) => going.tasks.push(handle.abort_handle()),
            None => handle.abort(),
        }
        handle
    }

    /// Have [`keep_in_dns`] keep the run in the DNS, and wait for its first
    /// attempt. A run that ends has it under the same lock, so also one that
    /// ends during that attempt withdraws it.
    #[cfg(feature = "discovery-dns-update")]
    async fn register_in_dns(&self, reg: crate::discovery::DnsRegistration) {
        use epics_base_rs::runtime::task::{
            StackSizeClass, ThreadPriority, spawn_thread_without_runtime,
        };
        let (attempted, first_attempt) = tokio::sync::oneshot::channel();
        if let Some(going) = &mut *self.going.lock() {
            let (kept, ended) = tokio::sync::oneshot::channel();
            let withdrawn = going.leaving.withdrawn.clone();
            let spawned = spawn_thread_without_runtime(
                "CAS-DNS".to_string(),
                ThreadPriority::Low,
                StackSizeClass::Big,
                move || {
                    let _withdrawn = withdrawn;
                    if let Err(e) = keep_in_dns(reg, attempted, ended) {
                        tracing::warn!(error = %e,
                            "RFC 2136 dynamic DNS registration failed; continuing");
                    }
                },
            );
            match spawned {
                Ok(_) => going.leaving.dns = Some(kept),
                Err(e) => tracing::warn!(error = %e,
                    "no thread for the RFC 2136 dynamic DNS registration; continuing"),
            }
        }
        let _ = first_attempt.await;
    }

    /// Stop it all and wait until it has left. False when the exit callbacks
    /// have ended the run.
    async fn stop(mut self) -> bool {
        let going = self.going.lock().take();
        let by_this = going.is_some();
        if let Some(going) = going {
            going.end();
        }
        let _ = self.left.recv().await;
        by_this
    }
}

impl Drop for Started {
    fn drop(&mut self) {
        let going = self.going.lock().take();
        if let Some(going) = going {
            going.end();
        }
        // The process may end right after this, with no exit callback.
        epics_base_rs::runtime::task::run_blocking(|| {
            self.withdrawn.wait_until(Withdrawn::deadline());
        });
    }
}

/// How a [`CaServer::run_until`] ended.
enum RunEnd {
    /// The server did.
    Ended(CaResult<()>),
    /// It was told to.
    Told,
    /// The exit callbacks are running; see [`end_at_exit`].
    Exiting,
    Signal(ExitSignal),
}

/// What a stopped run owes outside the process. The process must not end
/// before it is done.
struct Leaving {
    lines: LastLines,
    /// Dropped, has [`keep_in_dns`] withdraw the run's records.
    #[cfg(feature = "discovery-dns-update")]
    dns: Option<tokio::sync::oneshot::Sender<std::convert::Infallible>>,
    /// Close once those are withdrawn, or given up on, for [`Withdrawn`] and
    /// [`Started::stop`].
    withdrawn: (
        std::sync::mpsc::Sender<std::convert::Infallible>,
        tokio::sync::mpsc::Sender<std::convert::Infallible>,
    ),
}

impl Leaving {
    /// Begin both parts, which go on side by side.
    fn begin(self, runtime: &tokio::runtime::Handle) {
        #[cfg(feature = "discovery-dns-update")]
        drop(self.dns);
        drop(self.withdrawn);
        runtime.spawn(self.lines.write());
    }
}

/// The last audit lines of a run, and the last bytes to its clients.
pub(super) struct LastLines {
    circuits: tcp::ServerLeaves,
    audit: Option<crate::audit::AuditLogger>,
    /// Close when both are written, for [`end_at_exit`] and
    /// [`Started::stop`].
    _written: (
        std::sync::mpsc::Sender<std::convert::Infallible>,
        tokio::sync::mpsc::Sender<std::convert::Infallible>,
    ),
}

impl LastLines {
    /// How long clients may take to go and to read what is staged for them,
    /// and their last audit lines to be written. A callback of the
    /// application, a peer, or a disk can hold each.
    pub(super) const WITHIN: std::time::Duration = std::time::Duration::from_secs(1);

    async fn write(mut self) {
        let sent = self.circuits.all_sent.recv();
        let logged = async {
            let _ = self.circuits.all_logged.recv().await;
            if let Some(audit) = &self.audit {
                audit.flush().await;
            }
        };
        // Side by side: a peer that reads nothing takes no audit line along.
        let both = async { tokio::join!(sent, logged) };
        if tokio::time::timeout(Self::WITHIN, both).await.is_err() {
            tracing::warn!(
                "the CA server stopped, but its clients or its audit log did not finish within {:?}",
                Self::WITHIN
            );
        }
    }
}

/// Closes once the run's DNS records are withdrawn, or given up on.
#[derive(Clone)]
struct Withdrawn(Arc<Mutex<std::sync::mpsc::Receiver<std::convert::Infallible>>>);

impl Withdrawn {
    /// How long withdrawing may take from now: twice what it gives itself, so
    /// that a wait for it does not cut it short.
    fn deadline() -> std::time::Instant {
        #[cfg(feature = "discovery-dns-update")]
        let within = 2 * crate::discovery::DnsUpdater::SHUTDOWN_BOUND;
        #[cfg(not(feature = "discovery-dns-update"))]
        let within = std::time::Duration::ZERO;
        epics_base_rs::runtime::time::deadline_from_now(within)
    }

    fn wait_until(&self, by: std::time::Instant) {
        if let Some(open) = self.0.try_lock_until(by) {
            let _ = open.recv_timeout(by.saturating_duration_since(std::time::Instant::now()));
        }
    }
}

/// Keep the run's records in the DNS until `ended` closes, then withdraw them.
/// On a thread and a runtime of its own: the run's runtime may end with the
/// run, and its only thread may be the one that waits for this.
#[cfg(feature = "discovery-dns-update")]
fn keep_in_dns(
    reg: crate::discovery::DnsRegistration,
    attempted: tokio::sync::oneshot::Sender<()>,
    ended: tokio::sync::oneshot::Receiver<std::convert::Infallible>,
) -> Result<(), Box<dyn std::error::Error>> {
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()?;
    runtime.block_on(async {
        let updater = crate::discovery::DnsUpdater::start(reg, attempted)?;
        let _ = ended.await;
        updater.shutdown().await;
        Ok(())
    })
}

/// Have the exit callbacks end the run if it is still `going`, and wait until
/// it has left: until `logged` closes, and `withdrawn`.
fn end_at_exit(
    runtime: &tokio::runtime::Handle,
    going: Arc<Mutex<Option<Going>>>,
    logged: std::sync::mpsc::Receiver<std::convert::Infallible>,
    withdrawn: Withdrawn,
) {
    let only_thread = (runtime.runtime_flavor() == tokio::runtime::RuntimeFlavor::CurrentThread)
        .then(|| std::thread::current().id());
    epics_base_rs::runtime::exit::at_exit("CA server", move || {
        let going = going.lock().take();
        if let Some(going) = going {
            going.end();
        }
        let withdrawn_by = Withdrawn::deadline();
        epics_base_rs::runtime::task::run_blocking(|| {
            // Its last lines need the runtime, whose only thread cannot wait
            // for them.
            if only_thread != Some(std::thread::current().id()) {
                let _ = logged.recv_timeout(2 * LastLines::WITHIN);
            }
            withdrawn.wait_until(withdrawn_by);
        });
    });
}

#[cfg(feature = "experimental-rust-tls")]
pub use crate::tls::TlsPaths;

/// Resolve an audit logger from environment variables. The default
/// builders call this so every CaServer picks up site-wide audit
/// configuration without code changes.
///
/// - `EPICS_CAS_AUDIT_FILE=<path>` writes JSON-Lines to the path
/// - `EPICS_CAS_AUDIT=stderr`      writes to stderr
/// - unset / empty                 disables audit
fn audit_from_env(
    reactor: &epics_base_rs::runtime::task::Reactor,
) -> Option<crate::audit::AuditLogger> {
    if let Some(path) = epics_base_rs::runtime::env::get("EPICS_CAS_AUDIT_FILE") {
        if !path.is_empty() {
            // Opened synchronously because this runs during server
            // construction, before any runtime is guaranteed.
            match crate::audit::AuditFile::open(&path) {
                Ok(file) => {
                    let sink = crate::audit::AuditSink::File(file);
                    return Some(crate::audit::AuditLogger::new(reactor, sink));
                }
                Err(e) => {
                    tracing::warn!(error = %e, path = %path.to_string_lossy(),
                        "EPICS_CAS_AUDIT_FILE: failed to open; audit disabled");
                }
            }
        }
    }
    if let Some(val) = epics_base_rs::runtime::env::get_lossy("EPICS_CAS_AUDIT") {
        if val.eq_ignore_ascii_case("stderr") {
            return Some(crate::audit::AuditLogger::new(
                reactor,
                crate::audit::AuditSink::Stderr,
            ));
        }
    }
    None
}

/// Resolve the HTTP introspection bind address from the environment.
/// `EPICS_CAS_INTROSPECTION_ADDR=<host>:<port>` enables it; defaults
/// off.
fn introspection_from_env() -> Option<std::net::SocketAddr> {
    epics_base_rs::runtime::env::get_lossy("EPICS_CAS_INTROSPECTION_ADDR")
        .and_then(|s| s.parse().ok())
}

/// Drain grace seconds from the env; `None` (no drain, as C) when unset or
/// empty.
/// A value that does not parse keeps the former default of 30 — long
/// enough for a rolling restart to finish active monitor batches, short
/// enough that a Kubernetes terminationGracePeriodSeconds of 60 still
/// leaves headroom for SIGKILL.
fn drain_grace_from_env() -> Option<u64> {
    epics_base_rs::runtime::env::get_lossy("EPICS_CAS_DRAIN_GRACE_SECS")
        .filter(|s| !s.is_empty())
        .map(|s| s.trim().parse().unwrap_or(30))
}

#[cfg(test)]
#[cfg(tokio_backend)]
mod reload_acf_hook_tests {
    use super::*;
    use epics_base_rs::server::records::ai::AiRecord;
    use epics_base_rs::types::EpicsValue;

    /// POST /reload-acf answers at once and publishes on the reactor; the
    /// access-rights refresh it fires must find the new inputs' first readings
    /// in place, as `asInit`'s return does.
    #[tokio::test(flavor = "multi_thread")]
    async fn the_reload_hook_refreshes_with_the_first_readings_in_place() {
        let db = Arc::new(PvDatabase::new());
        db.add_record("rv", Box::new(AiRecord::new(5.0)))
            .await
            .unwrap();
        db.put_record_field_from_ca("rv", "VAL", EpicsValue::Double(5.0))
            .await
            .unwrap();
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("x.acf");
        std::fs::write(
            &path,
            r#"ASG(DEFAULT) { INPA(rv) RULE(1,READ) { CALC("A>1") } }"#,
        )
        .unwrap();
        let acf = access_security::serve_acf(&db, None);
        let (reload_tx, mut refreshed) = tokio::sync::broadcast::channel(4);
        let last = Load {
            path: path.to_string_lossy().into(),
            policy: access_security::parse_acf("").unwrap(),
        };
        let hook = CaServer::reload_acf_hook(
            AcfReload::new(db.clone(), BlockingBridge::capture(), reload_tx, Some(last)),
            tokio::runtime::Handle::current(),
        );
        // Hold `rv`'s lock across the reload: the first reading is in place
        // at the refresh only if the publish waited for the watcher to take it.
        let (locked, held) = std::sync::mpsc::channel();
        let rec = db.get_record("rv").unwrap();
        let holder = std::thread::spawn(move || {
            let _guard = rec.write();
            locked.send(()).unwrap();
            std::thread::sleep(std::time::Duration::from_millis(200));
        });
        held.recv().unwrap();
        hook().unwrap();
        refreshed.recv().await.unwrap();
        assert_eq!(
            acf.load_full().unwrap().asg[b"DEFAULT".as_slice()].inp_bad(),
            0
        );
        holder.join().unwrap();
    }

    /// A reload awaited on cbMedium, the INP watcher's band, returns with the
    /// first readings in place: the install's wait parks no thread there.
    #[tokio::test(flavor = "multi_thread")]
    async fn a_reload_from_cb_medium_returns_with_the_first_readings_in_place() {
        let db = Arc::new(PvDatabase::new());
        db.add_record("rv", Box::new(AiRecord::new(5.0)))
            .await
            .unwrap();
        db.put_record_field_from_ca("rv", "VAL", EpicsValue::Double(5.0))
            .await
            .unwrap();
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("x.acf");
        std::fs::write(
            &path,
            r#"ASG(DEFAULT) { INPA(rv) RULE(1,READ) { CALC("A>1") } }"#,
        )
        .unwrap();
        let acf = access_security::serve_acf(&db, None);
        let (reload_tx, _refreshed) = tokio::sync::broadcast::channel(4);
        let (locked, held) = std::sync::mpsc::channel();
        let rec = db.get_record("rv").unwrap();
        let holder = std::thread::spawn(move || {
            let _guard = rec.write();
            locked.send(()).unwrap();
            std::thread::sleep(std::time::Duration::from_millis(200));
        });
        held.recv().unwrap();
        let owner = AcfReload::new(db.clone(), BlockingBridge::capture(), reload_tx, None);
        let reload = epics_base_rs::runtime::task::spawn_background(
            epics_base_rs::runtime::task::CallbackPriority::Medium,
            async move { owner.reload(path.to_str()).await },
        );
        epics_base_rs::runtime::task::timeout(std::time::Duration::from_secs(5), reload)
            .await
            .expect("the reload parked cbMedium")
            .unwrap()
            .unwrap();
        assert_eq!(
            acf.load_full().unwrap().asg[b"DEFAULT".as_slice()].inp_bad(),
            0
        );
        holder.join().unwrap();
    }
}

#[cfg(test)]
mod access_notifier_tests {
    use super::*;

    async fn empty_server() -> CaServer {
        let db = Arc::new(PvDatabase::new());
        CaServer::from_parts(db, 0, None, None, None)
            .await
            .expect("bind ephemeral server")
    }

    // The detachable handle must keep firing after the CaServer value is
    // gone — that is the whole point: the gateway's upstream manager calls
    // it long after `run()` has consumed the server.
    #[tokio::test]
    async fn access_rights_notifier_fires_after_server_dropped() {
        let server = empty_server().await;
        let mut rx = server.acf_reload_tx.subscribe();
        let notifier = server.access_rights_notifier();
        drop(server);
        notifier.notify();
        assert!(
            rx.try_recv().is_ok(),
            "detached notifier must deliver to a live receiver after server drop"
        );
    }

    // notify_access_change and the detachable handle must drive the SAME
    // broadcast, so both re-push CA_PROTO_ACCESS_RIGHTS identically.
    #[tokio::test]
    async fn notify_access_change_and_handle_share_one_channel() {
        let server = empty_server().await;
        let mut rx = server.acf_reload_tx.subscribe();
        server.notify_access_change();
        assert!(rx.try_recv().is_ok(), "notify_access_change must send");
        server.access_rights_notifier().notify();
        assert!(
            rx.try_recv().is_ok(),
            "handle must send on the same channel"
        );
    }
}

#[cfg(test)]
mod acf_reload_needs_no_runtime {
    //! `reload_acf_from` is public, so it has to work on a thread that is not
    //! inside any runtime. `tokio::task::spawn_blocking`, which the read once
    //! went through, panics there.

    use super::*;

    #[test]
    fn a_reload_completes_on_a_thread_with_no_runtime() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("policy.acf");
        std::fs::write(&path, "ASG(DEFAULT) { RULE(1, WRITE) }").expect("write acf");
        let path = path.to_string_lossy().to_string();

        let db = Arc::new(PvDatabase::new());
        let (tx, _rx) = tokio::sync::broadcast::channel(4);
        let runtime = tokio::runtime::Runtime::new().expect("runtime");
        let bridge = {
            let _entered = runtime.enter();
            BlockingBridge::capture()
        };

        let loaded = std::thread::spawn(move || {
            let owner = super::AcfReload::new(db.clone(), bridge, tx, None);
            epics_base_rs::runtime::task::block_on_sync(owner.reload(Some(&path)))
                .expect("a plain std::thread may block on async work")
                .expect("the ACF parses");
            db.acf().load_full().is_some()
        })
        .join()
        .expect("the reload thread joins");

        assert!(
            loaded,
            "an off-runtime reload must reach the cell, not panic in the pool"
        );
    }
}

#[cfg(test)]
#[cfg(tokio_backend)]
mod bind_sockets_tests {
    use super::*;

    /// A held UDP port on one of two interfaces drops that interface's TCP
    /// listener too, as `rsrv_init`'s `cleanup:` does.
    #[tokio::test]
    async fn an_interface_whose_udp_bind_failed_loses_its_tcp_listener() {
        if own_process::rerun_with_env(&[("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1 127.0.0.2")]) {
            return;
        }
        let lo2 = std::net::Ipv4Addr::new(127, 0, 0, 2);
        // Leased, so 127.0.0.1 is free on it, and held on 127.0.0.2.
        let (lease, _held) = named_port::on_a_named_port_from(named_port::HeldPort::udp, |port| {
            std::net::UdpSocket::bind((lo2, port))
                .map_err(|e| assert!(epics_base_rs::net::port_held(&e), "hold {lo2}:{port}: {e}"))
                .ok()
        });
        let (tcp, udp) = bind_sockets(lease.port, 0)
            .await
            .expect("the free interface serves");
        assert_eq!(udp.interfaces(), [std::net::Ipv4Addr::LOCALHOST]);
        assert_eq!(tcp.interfaces(), [std::net::Ipv4Addr::LOCALHOST]);
    }

    /// An address that is no interface of this host is dropped by the TCP set
    /// and never reaches the UDP bind, so the start serves on the rest.
    #[tokio::test]
    async fn an_address_that_is_no_interface_is_dropped_before_the_udp_bind() {
        if own_process::rerun_with_env(&[("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1 192.0.2.1")]) {
            return;
        }
        let (tcp, udp) = bind_sockets(0, 0).await.expect("127.0.0.1 serves");
        assert_eq!(udp.interfaces(), [std::net::Ipv4Addr::LOCALHOST]);
        assert_eq!(tcp.interfaces(), [std::net::Ipv4Addr::LOCALHOST]);
    }
}

#[cfg(test)]
#[cfg(tokio_backend)]
mod told_to_stop_tests {
    use super::*;
    use crate::audit::{AuditEvent, AuditLogger, AuditSink, AuditWriter};
    use epics_base_rs::server::db_server::{serving_mark, serving_or_ended};
    use std::sync::atomic::{AtomicBool, Ordering};

    /// Run `server`, and tell it to stop as the exit callbacks run.
    async fn stop_at_exit(server: CaServerBuilder) {
        let server = server.port(0).tcp_port(0).build().await;
        let server = server.unwrap();
        let mark = serving_mark([crate::server::RSRV_SERVER]);
        let (serving, stopped) = tokio::sync::oneshot::channel::<std::convert::Infallible>();
        let run = server.run_until(async { drop(stopped.await) });
        let mut run = std::pin::pin!(run);
        assert!(serving_or_ended(&mark, &mut run).await.is_none());
        drop(serving);
        epics_base_rs::runtime::exit::call_at_exits();
        run.await.unwrap();
    }

    #[tokio::test]
    async fn as_the_exit_callbacks_run_it_ends() {
        if own_process::rerun_with_env(&[("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1")]) {
            return;
        }
        stop_at_exit(CaServer::builder()).await;
    }

    #[cfg(feature = "discovery-dns-update")]
    #[tokio::test]
    async fn without_dns_records_it_waits_for_no_withdrawal() {
        if own_process::rerun_with_env(&[("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1")]) {
            return;
        }
        let server = CaServer::builder().port(0).tcp_port(0).build().await;
        let server = server.unwrap();
        let mark = serving_mark([crate::server::RSRV_SERVER]);
        let mut run = Box::pin(server.run());
        assert!(serving_or_ended(&mark, &mut run).await.is_none());
        let dropped = std::time::Instant::now();
        drop(run);
        assert!(dropped.elapsed() < crate::discovery::DnsUpdater::SHUTDOWN_BOUND);
    }

    struct SlowDisk(Arc<AtomicBool>);

    #[async_trait::async_trait]
    impl AuditWriter for SlowDisk {
        async fn write_line(&self, _line: &str) {
            // not-a-wait: the time the disk takes
            tokio::time::sleep(std::time::Duration::from_millis(300)).await;
            self.0.store(true, Ordering::SeqCst);
        }
    }

    #[tokio::test]
    async fn as_the_exit_callbacks_run_it_writes_its_audit_log() {
        if own_process::rerun_with_env(&[("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1")]) {
            return;
        }
        let written = Arc::new(AtomicBool::new(false));
        let audit = AuditLogger::new(
            &epics_base_rs::runtime::task::Reactor::current().unwrap(),
            AuditSink::Custom(Box::new(SlowDisk(written.clone()))),
        );
        audit.log(AuditEvent {
            event: "caput",
            peer: "",
            user: "",
            host: "",
            pv: "",
            value: "",
            result: "",
        });
        stop_at_exit(CaServer::builder().audit(audit)).await;
        assert!(written.load(Ordering::SeqCst));
    }

    /// What the circuits have staged gets the time the last audit lines get,
    /// and is cut off then.
    #[tokio::test(start_paused = true)]
    async fn its_circuits_have_so_long_to_send() {
        for peer_reads in [true, false] {
            let (shared, circuits) = tcp::ServerWide::new();
            let sending = shared.sending.clone().unwrap();
            drop(shared);
            let lines = LastLines {
                circuits,
                audit: None,
                _written: (
                    std::sync::mpsc::channel().0,
                    tokio::sync::mpsc::channel(1).0,
                ),
            };
            let sends = async {
                match peer_reads {
                    // not-a-wait: the time the peer takes, on a paused clock.
                    true => tokio::time::sleep(LastLines::WITHIN / 2).await,
                    false => sending.closed().await,
                }
                drop(sending);
            };
            let told = tokio::time::Instant::now();
            tokio::join!(lines.write(), sends);
            let took = told.elapsed();
            let limit = LastLines::WITHIN / if peer_reads { 2 } else { 1 };
            assert_eq!(took, limit, "peer reads: {peer_reads}");
        }
    }

    /// Peers that read nothing hold a stop up by its one limit, however many
    /// there are.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn many_peers_that_read_nothing_do_not_hold_a_stop() {
        use crate::protocol::{
            CA_MINOR_VERSION, CA_PROTO_CREATE_CHAN, CA_PROTO_READ_NOTIFY, CA_PROTO_VERSION,
            CaHeader,
        };
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        const VALUES: usize = 12_500;
        const READS: usize = 100;
        // macOS lets a process have 256 descriptors.
        const PEERS: usize = if cfg!(target_os = "macos") { 50 } else { 200 };
        let env = [
            ("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1"),
            // So that only the stop's own limit can end a circuit in time.
            ("EPICS_CAS_SEND_TMO", "86400"),
        ];
        if own_process::rerun_with_env(&env) {
            return;
        }
        let big = EpicsValue::DoubleArray(vec![1.0; VALUES].into());
        let server = CaServer::builder().port(0).tcp_port(0).pv("BIG", big);
        let server = server.build().await.unwrap();
        let addr = std::net::SocketAddr::from(([127, 0, 0, 1], server.tcp_port()));
        let stats = server.stats();
        let mark = serving_mark([crate::server::RSRV_SERVER]);
        let (serving, stopped) = tokio::sync::oneshot::channel::<std::convert::Infallible>();
        let mut run =
            tokio::spawn(async move { server.run_until(async { drop(stopped.await) }).await });
        assert!(serving_or_ended(&mark, &mut run).await.is_none());

        let mut peers = tokio::task::JoinSet::new();
        for _ in 0..PEERS {
            peers.spawn(async move {
                let socket = tokio::net::TcpSocket::new_v4().unwrap();
                socket.set_recv_buffer_size(4096).unwrap();
                let mut peer = socket.connect(addr).await.unwrap();
                let mut version = CaHeader::new(CA_PROTO_VERSION);
                version.count = CA_MINOR_VERSION;
                let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
                create.postsize = 8;
                create.cid = 1;
                create.available = u32::from(CA_MINOR_VERSION);
                let ask = [
                    &version.to_bytes()[..],
                    &create.to_bytes(),
                    b"BIG\0\0\0\0\0",
                ];
                peer.write_all(&ask.concat()).await.unwrap();
                // VERSION, ACCESS_RIGHTS, CREATE_CHAN.
                let mut answers = [0; 3 * CaHeader::SIZE];
                peer.read_exact(&mut answers).await.unwrap();
                let sid = answers[answers.len() - 4..].try_into().unwrap();
                let mut read = CaHeader::new(CA_PROTO_READ_NOTIFY);
                read.data_type = epics_base_rs::types::DBR_DOUBLE;
                read.cid = u32::from_be_bytes(sid);
                read.set_payload_size(0, VALUES as u32, CA_MINOR_VERSION)
                    .unwrap();
                let reads = read.to_bytes_extended().repeat(READS);
                peer.write_all(&reads).await.unwrap();
                peer
            });
        }
        let _peers = peers.join_all().await;
        let mut sent = 0;
        while sent != stats.bytes_out.load(Ordering::Relaxed) {
            sent = stats.bytes_out.load(Ordering::Relaxed);
            // not-a-wait: sampled until the server can send no more.
            tokio::time::sleep(std::time::Duration::from_millis(100)).await;
        }
        assert!(sent < (PEERS * READS * VALUES * 8) as u64, "{sent}");

        drop(serving);
        let ended = tokio::time::timeout(fact_budget::FACT_BUDGET, run).await;
        ended.expect("the stop has a limit").unwrap().unwrap();
    }
}

#[cfg(all(test, unix, feature = "experimental-rust-tls"))]
mod tls_paths_tests {
    use super::*;
    use std::os::unix::ffi::OsStrExt;

    #[test]
    fn a_non_utf8_tls_path_keeps_its_bytes() {
        if own_process::rerun_with_env(&[("EPICS_CAS_TLS_CLIENT_CA_FILE", None)]) {
            return;
        }
        let cert = std::ffi::OsStr::from_bytes(b"/c\xff.pem");
        let key = std::ffi::OsStr::from_bytes(b"/k\xff.pem");
        // SAFETY: no other thread of the child reads the environment.
        unsafe {
            own_process::set_in_own_process("EPICS_CAS_TLS_CERT_FILE", cert);
            own_process::set_in_own_process("EPICS_CAS_TLS_KEY_FILE", key);
        }
        let paths = TlsPaths::from_env()
            .expect("a complete setup")
            .expect("cert and key are set");
        assert_eq!(paths.cert.as_os_str(), cert);
        assert_eq!(paths.key.as_os_str(), key);
        assert_eq!(paths.client_ca, None);
    }
}
