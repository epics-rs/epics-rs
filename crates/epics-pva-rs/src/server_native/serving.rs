//! The native PVA server, started: a driver bound by `EPICS_PVA_RS_DRIVER`,
//! its UDP search responder, and their `PVAS-TCP` / `PVAS-UDP` /
//! `PVAS-beacon` threads.
//!
//! Two steps, because an IOC registers its status PVs against the bound
//! server before the accept thread lets the first client in.

use std::fmt;
use std::io;
use std::net::{IpAddr, SocketAddr};
use std::sync::{Arc, OnceLock};
use std::thread;

use epics_base_rs::runtime::task::{Reactor, StackSizeClass};
use epics_base_rs::runtime::worker_pool::ThreadCharge;

use super::blocking::handle_udp_search_blocking;
use super::config::PvaServerConfig;
use super::driver::{self, BeaconSender, DriverKind, PvaServerDriver};
use super::report::{Liveness, LivenessGuard, Running, ServerReportHandle, pvxs_config_text};
use super::search::Claims;
use super::search_engine::{SearchListeners, SearchReplier, ServerInterfaces};
use super::serv_iface::{ServListeners, ServeGate};
use super::shared_pv::SharedSource;
use super::source::DynSource;
use crate::error::{PvaError, PvaResult};
use crate::udp_collector::{SearchListener, SearchStop, UdpManager};
use tokio::sync::mpsc;

/// Why [`BoundPva::bind`] or [`BoundPva::serve`] did not come up. A search
/// port that cannot be bound is not here: the server stays reachable over
/// TCP through `EPICS_PVA_NAME_SERVERS`, so it is [`BoundPva::search`].
#[derive(Debug)]
pub enum ServeError {
    /// `EPICS_PVA_RS_DRIVER` names no driver.
    Driver(String),
    /// `EPICS_PVAS_INTF_ADDR_LIST` expands to an address no socket can take,
    /// which pvxs's `Server` constructor throws on.
    Interfaces(io::Error),
    /// The TCP listener on the configured `port`. Not "cannot bind": the
    /// listener set's bind also calls `local_addr`, which is what fails on
    /// RTEMS.
    Tcp { port: u16, cause: io::Error },
    /// The driver on the bound listeners: its GUID, poller or executors.
    Server(io::Error),
    /// A serving thread could not be created.
    Thread(&'static str, io::Error),
    /// The beacon senders or their destinations, which pvxs sets up in the
    /// `Server` constructor (`server.cpp:480-496`).
    Beacon(io::Error),
}

impl fmt::Display for ServeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Driver(e) => f.write_str(e),
            Self::Interfaces(e) => write!(f, "{e}"),
            Self::Tcp { port, cause } => {
                write!(f, "cannot start the PVA TCP server on port {port}: {cause}")
            }
            Self::Server(e) => write!(f, "cannot start the PVA server: {e}"),
            Self::Thread(name, e) => write!(f, "cannot start the {name} thread: {e}"),
            Self::Beacon(e) => write!(f, "cannot set up the PVA beacons: {e}"),
        }
    }
}

impl std::error::Error for ServeError {}

/// pvxs's search listeners on its v4 and v6 collectors, each opened only
/// when `EPICS_PVAS_INTF_ADDR_LIST` has an entry of its family, both on one
/// port (`server.cpp:411-426`), and each read on its own thread from the
/// bind. At least one is bound. Dropping it ends the readers.
pub struct SearchSockets {
    port: u16,
    v4: Option<Liveness>,
    v6: Option<Liveness>,
    _stops: Vec<SearchStop>,
}

impl SearchSockets {
    /// The search port.
    pub fn local_port(&self) -> io::Result<u16> {
        Ok(self.port)
    }
}

/// The one decision that lets clients see the server, the listeners'
/// [`ServeGate`], and who answers a SEARCH once it opens: every accept loop,
/// search answer and beacon waits on it, `serve` opens it only once every
/// serving thread exists, and a stop closes all three. pvxs's
/// `Server::Pvt::start` enables its listeners, search and beacon timer in
/// turn and only logs an error between them (`server.cpp:555-599`), so its
/// start cannot partly fail.
struct RunGate {
    gate: Arc<ServeGate>,
    replier: OnceLock<SearchReplier>,
}

impl RunGate {
    /// Who answers a SEARCH: nobody unless the server serves.
    fn replier(&self) -> Option<&SearchReplier> {
        self.replier.get().filter(|_| self.gate.serving())
    }
}

/// The serving threads of a start, each held at the [`RunGate`]. Dropped
/// before [`Self::open`], on any `Err` or unwind of the start, it fails the
/// gate and joins them, so a failed start leaves no thread behind.
struct Starting {
    run: Arc<RunGate>,
    threads: Vec<thread::JoinHandle<()>>,
}

impl Starting {
    /// Every thread exists: let them serve as `replier`, unless a stop came
    /// first, and let them go.
    fn open(mut self, replier: SearchReplier) {
        let _ = self.run.replier.set(replier);
        self.run.gate.open();
        self.threads.clear();
    }
}

impl Drop for Starting {
    fn drop(&mut self) {
        self.run.gate.fail();
        for thread in self.threads.drain(..) {
            let _ = thread.join();
        }
    }
}

/// The search responder's bind outcome: the socket, or the port it was
/// asked for and why it could not be had.
pub type SearchBind = Result<SearchSockets, (u16, io::Error)>;

/// A bound server whose threads have not started, the search readers aside.
pub struct BoundPva {
    server: Arc<dyn PvaServerDriver>,
    /// What the driver's connections claim, for the search answers.
    claims: Arc<Claims>,
    kind: DriverKind,
    search: SearchBind,
    ended_tx: mpsc::UnboundedSender<PvaResult<()>>,
    ended: mpsc::UnboundedReceiver<PvaResult<()>>,
    beacons: BeaconSender,
    udp_port: u16,
    ignore_addrs: usize,
    beacon_period_secs: u64,
    /// [`pvxs_config_text`] of the bound server.
    pvxs_config: Arc<str>,
    run: Arc<RunGate>,
}

/// The sockets a [`BoundPva`] serves on, bound before it has a source:
/// pvxs's `Server` constructor (`server.cpp:385-500`), which
/// `pvxsBaseRegistrar` runs before the startup script.
pub struct PvaSockets {
    kind: DriverKind,
    config: PvaServerConfig,
    listeners: ServListeners,
    search: SearchBind,
    ended_tx: mpsc::UnboundedSender<PvaResult<()>>,
    ended: mpsc::UnboundedReceiver<PvaResult<()>>,
    udp_port: u16,
    /// [`pvxs_config_text`] of the bound server.
    pvxs_config: Arc<str>,
    /// The `__builtin` store, created with the sockets as pvxs's constructor
    /// creates it (`server.cpp:542`).
    builtin: Arc<SharedSource>,
    run: Arc<RunGate>,
}

impl PvaSockets {
    /// The TCP listeners on `config`'s address, and the search responder
    /// wildcard on its UDP port — wildcard so it receives broadcast and
    /// multicast SEARCHes, as pvxs binds it (`udp_collector.cpp:140-151`).
    ///
    /// The search sockets are read from here, as pvxs's collector is from
    /// its constructor (`udp_collector.cpp:169`): a local unicast SEARCH is
    /// forwarded at once, and none is answered until [`BoundPva::serve`].
    pub fn bind(config: PvaServerConfig) -> Result<Self, ServeError> {
        let kind = DriverKind::from_env().map_err(ServeError::Driver)?;
        let (tcp_port, config_udp_port) = (config.tcp_port, config.udp_port);
        let interfaces = ServerInterfaces::resolve(
            &config.interfaces,
            &config.beacon_destinations,
            config.auto_beacon,
        )
        .map_err(ServeError::Interfaces)?;
        let search = interfaces.listen(&UdpManager::instance(true), config_udp_port);
        let listeners = ServListeners::bind(SocketAddr::new(config.bind_ip, tcp_port), &config)
            .map_err(|cause| ServeError::Tcp {
                port: tcp_port,
                cause,
            })?;
        let (ended_tx, ended) = mpsc::unbounded_channel();
        let run = Arc::new(RunGate {
            gate: listeners.gate().clone(),
            replier: OnceLock::new(),
        });
        let search = match search {
            Ok(listeners) => Ok(read_search(
                listeners,
                &config.ignore_addrs,
                &run,
                &ended_tx,
            )?),
            Err(e) => Err((config_udp_port, e)),
        };
        let udp_port = match &search {
            Ok(s) => s.port,
            Err(_) => config_udp_port,
        };
        let mut reported = config.clone();
        (reported.tcp_port, reported.udp_port) = (listeners.port(), udp_port);
        let pvxs_config = pvxs_config_text(&reported, &interfaces, config_udp_port).into();
        Ok(Self {
            kind,
            config,
            listeners,
            search,
            ended_tx,
            ended,
            udp_port,
            pvxs_config,
            builtin: Arc::new(SharedSource::new()),
            run,
        })
    }

    /// [`bind`](Self::bind) as an IOC binds it, the tokio `PvaServer::bind`
    /// twin: a search port that cannot be had fails it, and the error is the
    /// `PvaError::Io` `pvxsBaseRegistrar`'s line prints pvxs's `what()` of.
    pub fn bind_ioc(config: PvaServerConfig) -> PvaResult<Self> {
        let sockets = Self::bind(config).map_err(|e| match e {
            ServeError::Tcp { cause, .. } | ServeError::Interfaces(cause) => PvaError::Io(cause),
            e => PvaError::Protocol(e.to_string()),
        })?;
        if let Err((_, e)) = &sockets.search {
            return Err(PvaError::Io(e.raw_os_error().map_or_else(
                || io::Error::new(e.kind(), e.to_string()),
                io::Error::from_raw_os_error,
            )));
        }
        Ok(sockets)
    }

    /// The TCP port the listeners hold — the requested one, or the fallback.
    pub fn bound_tcp_port(&self) -> u16 {
        self.listeners.port()
    }

    /// The `__builtin` store: pvxs's `Server::addPV` / `removePV`, which
    /// take PVs before `start` too.
    pub fn builtin(&self) -> &Arc<SharedSource> {
        &self.builtin
    }

    /// The report of a server that has not started: pvxs's `Stopped`, with
    /// only the internal sources and no peers.
    pub fn report_handle(&self) -> ServerReportHandle {
        ServerReportHandle {
            bound_tcp_port: self.bound_tcp_port(),
            udp_port: self.udp_port,
            bound_tls_port: 0,
            tls_enabled: false,
            ignore_addrs: self.config.ignore_addrs.len(),
            beacon_period_secs: self.config.beacon_period.as_secs(),
            pvxs_config: self.pvxs_config.clone(),
            peers: super::peers::PeerRegistry::new(),
            builtin: self.builtin.clone(),
            running: None,
        }
    }
}

impl BoundPva {
    /// [`PvaSockets::bind`] then [`attach`](Self::attach).
    pub fn bind(source: DynSource, config: PvaServerConfig) -> Result<Self, ServeError> {
        Self::attach(PvaSockets::bind(config)?, source)
    }

    /// `source` on `sockets`: the driver and the beacon senders.
    pub fn attach(sockets: PvaSockets, source: DynSource) -> Result<Self, ServeError> {
        let PvaSockets {
            kind,
            config,
            listeners,
            search,
            ended_tx,
            ended,
            udp_port,
            pvxs_config,
            builtin,
            run,
        } = sockets;
        let ignore_addrs = config.ignore_addrs.len();
        let beacon_period_secs = config.beacon_period.as_secs();
        let (server, claims) = driver::from_listeners(kind, listeners, source, builtin, config)
            .map_err(ServeError::Server)?;
        let beacons = server.beacon_sender(udp_port).map_err(ServeError::Beacon)?;
        Ok(Self {
            server,
            claims,
            kind,
            search,
            ended_tx,
            ended,
            beacons,
            udp_port,
            ignore_addrs,
            beacon_period_secs,
            pvxs_config,
            run,
        })
    }

    pub fn server(&self) -> &Arc<dyn PvaServerDriver> {
        &self.server
    }

    pub fn kind(&self) -> DriverKind {
        self.kind
    }

    pub fn search(&self) -> &SearchBind {
        &self.search
    }

    /// Start the accept loops on `reactor`, the search answers and the
    /// beacons, all at once and only when every serving thread exists. A
    /// thread that cannot be created fails the start with nothing accepted,
    /// answered or beaconed: the threads already made are joined and every
    /// listener is closed when the `Err` returns. A server shut down before
    /// or during the start opens nothing and still returns `Ok`, as one shut
    /// down just after it does: which side of the start a stop lands on is a
    /// race, so the result must not depend on it.
    pub fn serve(self, reactor: &Reactor) -> Result<PvaServing, ServeError> {
        self.serve_with(reactor, &mut |_| Ok(()))
    }

    /// [`Self::serve`], asking `admit` before each thread is created, where a
    /// test refuses one as a target out of threads does.
    fn serve_with(
        self,
        reactor: &Reactor,
        admit: &mut dyn FnMut(&'static str) -> io::Result<()>,
    ) -> Result<PvaServing, ServeError> {
        let mut starting = Starting {
            run: self.run.clone(),
            threads: Vec::with_capacity(2),
        };
        let (tcp_alive, tcp_guard) = Liveness::guarded();
        let (srv, conn_reactor, run) = (self.server.clone(), reactor.clone(), self.run.clone());
        let (up_tx, up) = std::sync::mpsc::sync_channel(1);
        let tcp = serving_thread(
            admit,
            "PVAS-TCP",
            tcp_guard,
            self.ended_tx.clone(),
            move || {
                let started = Box::new(|| {
                    let _ = up_tx.send(Ok(()));
                    run.gate.wait()
                });
                if let Err(e) = srv.serve(&conn_reactor, started) {
                    let _ = up_tx.send(Err(e));
                }
                Ok(())
            },
        )?;
        starting.threads.push(tcp);
        up.recv()
            .unwrap_or_else(|_| Err(io::Error::other("PVAS-TCP panicked")))
            .map_err(|e| ServeError::Thread("PVAS-TCP", e))?;
        let (beacons, run) = (self.beacons, self.run.clone());
        let (_, beacon_guard) = Liveness::guarded();
        let beacon = serving_thread(
            admit,
            "PVAS-beacon",
            beacon_guard,
            self.ended_tx.clone(),
            move || {
                if run.gate.wait() {
                    beacons.run(&mut |d| run.gate.sleep(d));
                }
                Ok(())
            },
        )?;
        starting.threads.push(beacon);
        starting.open(SearchReplier {
            claims: Arc::new(self.claims.lookups_on(reactor.clone())),
            tcp_port: self.server.tcp_port(),
            guid: self.server.guid(),
            protocol: "tcp",
        });
        let (udp_alive, udp_v6_alive) = match &self.search {
            Ok(search) => {
                let v4 = search.v4.clone().unwrap_or_else(|| Liveness::new(|| false));
                (v4, search.v6.clone())
            }
            Err(_) => (Liveness::new(|| false), None),
        };
        let report = ServerReportHandle {
            bound_tcp_port: self.server.tcp_port(),
            udp_port: self.udp_port,
            bound_tls_port: 0,
            tls_enabled: false,
            ignore_addrs: self.ignore_addrs,
            beacon_period_secs: self.beacon_period_secs,
            pvxs_config: self.pvxs_config,
            peers: self.server.peers().clone(),
            builtin: self.server.builtin().clone(),
            running: Some(Running {
                source: self.server.source().clone(),
                tcp_alive,
                udp_alive,
                udp_v6_alive,
            }),
        };
        Ok(PvaServing {
            server: self.server,
            kind: self.kind,
            _search: self.search,
            ended: self.ended,
            report,
        })
    }
}

/// A native server serving on its own threads. Dropping it shuts the server
/// down, so an aborted [`wait`](Self::wait) stops it as the tokio server's
/// dropped task does.
pub struct PvaServing {
    server: Arc<dyn PvaServerDriver>,
    kind: DriverKind,
    /// Held for its drop, which ends the search readers.
    _search: SearchBind,
    ended: mpsc::UnboundedReceiver<PvaResult<()>>,
    report: ServerReportHandle,
}

impl PvaServing {
    pub fn server(&self) -> &Arc<dyn PvaServerDriver> {
        &self.server
    }

    pub fn kind(&self) -> DriverKind {
        self.kind
    }

    /// What `pvxsr` reads; publish it with `iocsh::publish_pvxs_report`.
    pub fn report_handle(&self) -> ServerReportHandle {
        self.report.clone()
    }

    /// Until either loop ends, which ends the server — the tokio server's
    /// `wait` rule. The first loop's result is the result.
    pub async fn wait(mut self) -> PvaResult<()> {
        self.ended.recv().await.unwrap_or(Ok(()))
    }
}

impl Drop for PvaServing {
    fn drop(&mut self) {
        self.server.shutdown();
    }
}

/// [`BoundPva`] then [`PvaServing::wait`] on the current reactor, with
/// `on_started` handed the report the moment it serves — the exec twin of
/// `runtime::run_pva_server_reporting`, which the IOC runners call through.
/// A search port it cannot bind fails the start, as the tokio server's does.
pub async fn run_native_server_reporting(
    source: DynSource,
    sockets: PvaSockets,
    on_started: impl FnOnce(ServerReportHandle),
) -> PvaResult<()> {
    let bound = BoundPva::attach(sockets, source).map_err(|e| PvaError::Protocol(e.to_string()))?;
    let reactor = Reactor::current()
        .ok_or_else(|| PvaError::Protocol("no reactor to serve PVA on".into()))?;
    let serving = bound
        .serve(&reactor)
        .map_err(|e| PvaError::Protocol(e.to_string()))?;
    on_started(serving.report_handle());
    serving.wait().await
}

/// `listeners` each read on its own thread.
fn read_search(
    SearchListeners { v4, v6, port }: SearchListeners,
    ignore_addrs: &[(IpAddr, u16)],
    run: &Arc<RunGate>,
    ended: &mpsc::UnboundedSender<PvaResult<()>>,
) -> Result<SearchSockets, ServeError> {
    // Built before the threads, so a failed second spawn stops the first.
    let mut search = SearchSockets {
        port,
        v4: None,
        v6: None,
        _stops: v4.iter().chain(&v6).map(SearchListener::stop).collect(),
    };
    let thread = |name, listener| search_thread(name, listener, ignore_addrs, run, ended);
    search.v4 = v4.map(|l| thread("PVAS-UDP", l)).transpose()?;
    search.v6 = v6.map(|l| thread("PVAS-UDP6", l)).transpose()?;
    Ok(search)
}

/// A `name` thread reading the SEARCHes `listener` is sent, answering only
/// once `run` opens, until its deliveries end; its liveness.
fn search_thread(
    name: &'static str,
    listener: SearchListener,
    ignore_addrs: &[(IpAddr, u16)],
    run: &Arc<RunGate>,
    ended: &mpsc::UnboundedSender<PvaResult<()>>,
) -> Result<Liveness, ServeError> {
    let (alive, guard) = Liveness::guarded();
    let (ignore_addrs, run) = (ignore_addrs.to_vec(), run.clone());
    serving_thread(&mut |_| Ok(()), name, guard, ended.clone(), move || {
        handle_udp_search_blocking(listener, &ignore_addrs, || run.replier())
    })?;
    Ok(alive)
}

/// One serving thread: its stack class stated, charged to the process
/// account, reported down by `alive` the moment its body ends, and its
/// result — a panic included — sent on `ended`.
fn serving_thread(
    admit: &mut dyn FnMut(&'static str) -> io::Result<()>,
    name: &'static str,
    alive: LivenessGuard,
    ended: mpsc::UnboundedSender<PvaResult<()>>,
    body: impl FnOnce() -> PvaResult<()> + Send + 'static,
) -> Result<thread::JoinHandle<()>, ServeError> {
    admit(name).map_err(|e| ServeError::Thread(name, e))?;
    let charge = ThreadCharge::fixed(StackSizeClass::Medium);
    thread::Builder::new()
        .name(name.to_string())
        // Accepts and hands off; the per-connection threads are where the
        // depth is.
        .stack_size(StackSizeClass::Medium.bytes())
        .spawn(move || {
            let _charge = charge;
            #[expect(
                clippy::disallowed_methods,
                reason = "the catch ends its thread: the hook announces a lost thread"
            )]
            let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(body))
                .unwrap_or_else(|_| Err(PvaError::Protocol(format!("{name} panicked"))));
            drop(alive);
            let _ = ended.send(result);
        })
        .map_err(|e| ServeError::Thread(name, e))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server_native::blocking::tests::{harness_reactor, isolated_config, test_source};
    use source_guard::{Comments, production};
    use std::net::Ipv4Addr;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::time::{Duration, Instant};

    /// The native drivers beacon too: the first at once, advertising the
    /// bound TCP port, to `beacon_destinations` (pvxs `doBeacons`).
    #[test]
    fn serving_beacons_its_tcp_port() {
        let rx = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        rx.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let config = PvaServerConfig {
            beacon_destinations: vec![rx.local_addr().unwrap().into()],
            ..isolated_config()
        };
        let serving = BoundPva::bind(test_source(), config)
            .expect("bind ephemeral")
            .serve(&harness_reactor())
            .expect("serve");

        let mut buf = [0u8; 256];
        let n = rx.recv(&mut buf).expect("a beacon");
        let beacon = &buf[..n];
        assert_eq!(beacon[3], crate::proto::Command::Beacon.code());
        // header (8), GUID (12), flags/seq/change (4), address (16), port.
        assert_eq!(beacon[2], 0xc0, "big-endian server message");
        let port = u16::from_be_bytes([beacon[40], beacon[41]]);
        assert_eq!(port, serving.server().tcp_port());
        assert_eq!(&beacon[8..20], &serving.server().guid());
    }

    /// `pvxsr` on an exec IOC reads the server it is running: its port, its
    /// two loops up, and the client that just connected.
    #[test]
    fn the_report_reads_the_served_server() {
        let serving = BoundPva::bind(test_source(), isolated_config())
            .expect("bind ephemeral")
            .serve(&harness_reactor())
            .expect("serve");
        let handle = serving.report_handle();
        let port = serving.server().tcp_port();
        assert_eq!(handle.bound_tcp_port(), port);

        let _client = std::net::TcpStream::connect((Ipv4Addr::LOCALHOST, port)).expect("connect");
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
        while handle.report().peer_count == 0 && Instant::now() < deadline {
            thread::sleep(Duration::from_millis(10));
        }
        let report = handle.report();
        assert_eq!(report.tcp_port, port);
        assert_ne!(report.udp_port, 0, "the bound search port, not the request");
        assert!(report.tcp_alive && report.udp_alive);
        assert_eq!(report.peer_count, 1);

        // Dropping the serving shuts it down: both loops report down.
        drop(serving);
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
        while (handle.report().tcp_alive || handle.report().udp_alive) && Instant::now() < deadline
        {
            thread::sleep(Duration::from_millis(10));
        }
        assert!(!handle.report().tcp_alive && !handle.report().udp_alive);
    }

    /// `config` listening on `interfaces`.
    fn on_interfaces(interfaces: &[&str]) -> PvaServerConfig {
        PvaServerConfig {
            interfaces: interfaces
                .iter()
                .map(|t| crate::config::Endpoint::parse(t, 0).unwrap())
                .collect(),
            ..isolated_config()
        }
    }

    /// `pvxsr`'s `config()` lines name the ports the bind landed on and its
    /// source lines the served composition, as the tokio server's do.
    #[test]
    fn the_report_carries_the_bound_config_and_sources() {
        let serving = BoundPva::bind(test_source(), on_interfaces(&["127.0.0.1"]))
            .expect("bind ephemeral")
            .serve(&harness_reactor())
            .expect("serve");
        let handle = serving.report_handle();
        let (tcp, udp) = (handle.bound_tcp_port(), handle.report().udp_port);
        assert_ne!((tcp, udp), (0, 0));
        assert_eq!(
            handle.pvxs_config(),
            format!(
                "EPICS_PVAS_AUTO_BEACON_ADDR_LIST=NO\n\
                 EPICS_PVAS_BEACON_ADDR_LIST=\n\
                 EPICS_PVAS_BROADCAST_PORT={udp}\n\
                 EPICS_PVAS_IGNORE_ADDR_LIST=\n\
                 EPICS_PVAS_INTF_ADDR_LIST=127.0.0.1\n\
                 EPICS_PVAS_SERVER_PORT={tcp}\n"
            )
        );
        // The composition the driver serves, not the source it was handed.
        assert_eq!(
            handle.source_list(),
            [
                ("__builtin".to_owned(), -1),
                ("__server".to_owned(), -1),
                ("__user".to_owned(), 0)
            ]
        );
    }

    /// A v4-only list opens no v6 collector, a v6-only one no v4 collector
    /// (pvxs `onSearch` per entry, `server.cpp:411-426`).
    #[test]
    fn each_family_is_opened_only_for_its_entries() {
        for (intf, v4, v6) in [
            (&[][..], true, false),
            (&["127.0.0.1"][..], true, false),
            (&["[::1]"][..], false, true),
            (&["0.0.0.0", "[::]"][..], true, true),
        ] {
            let bound = BoundPva::bind(test_source(), on_interfaces(intf)).expect("bind");
            let Ok(s) = bound.search() else {
                panic!("{intf:?}: search bind failed");
            };
            assert_eq!((s.v4.is_some(), s.v6.is_some()), (v4, v6), "{intf:?}");
        }
    }

    /// The `[::]` collector answers a v6 SEARCH on the v4 search number,
    /// from its own thread.
    #[test]
    fn the_v6_search_socket_answers_on_the_search_port() {
        let serving = BoundPva::bind(test_source(), on_interfaces(&["0.0.0.0", "[::]"]))
            .expect("bind ephemeral")
            .serve(&harness_reactor())
            .expect("serve");
        let report = serving.report_handle().report();
        assert!(report.udp_alive && report.udp_v6_alive);

        let client = std::net::UdpSocket::bind("[::1]:0").unwrap();
        client
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        let codec = crate::codec::PvaCodec { big_endian: false };
        let search = codec.build_search(
            7,
            9,
            "dut",
            [0; 4],
            client.local_addr().unwrap().port(),
            false,
        );
        client
            .send_to(&search, (std::net::Ipv6Addr::LOCALHOST, report.udp_port))
            .unwrap();
        let mut buf = [0u8; 512];
        let n = client.recv(&mut buf).expect("a SEARCH_RESPONSE over v6");
        let golden = crate::server_native::search::build_search_response_proto(
            serving.server().guid(),
            7,
            serving.server().tcp_port(),
            &[9],
            crate::proto::ByteOrder::Little,
            "tcp",
        );
        assert_eq!(&buf[..n], &golden[..]);
    }

    /// Claims "now" on the spot and any other name once a tokio timer has
    /// fired, which only a lookup running on a tokio reactor can wait on,
    /// and at once after that.
    #[cfg(tokio_backend)]
    #[derive(Default)]
    struct TimedSource {
        found: parking_lot::Mutex<std::collections::HashSet<Vec<u8>>>,
    }

    #[cfg(tokio_backend)]
    impl crate::server_native::ChannelSource for TimedSource {
        fn list_pvs(&self) -> Vec<epics_base_rs::types::RecordName> {
            Vec::new()
        }
        async fn has_pv(&self, _name: &[u8]) -> bool {
            false
        }
        async fn searchable_from(&self, name: &[u8], _requester: SocketAddr) -> bool {
            if name != b"now" && !self.found.lock().contains(name) {
                tokio::task::yield_now().await;
                // not-a-wait: the timer is what the lookup needs a reactor for.
                tokio::time::sleep(Duration::ZERO).await;
                self.found.lock().insert(name.to_vec());
            }
            true
        }
        async fn get_introspection(&self, _name: &[u8]) -> Option<crate::pvdata::FieldDesc> {
            None
        }
        async fn get_value(&self, _name: &[u8]) -> Option<crate::pvdata::PvField> {
            None
        }
        async fn put_value(
            &self,
            _name: &[u8],
            _value: crate::pvdata::PvField,
        ) -> Result<(), crate::server_native::source::OpError> {
            Err("read-only".into())
        }
        async fn is_writable(&self, _name: &[u8]) -> bool {
            false
        }
        async fn subscribe(
            &self,
            _name: &[u8],
        ) -> Option<crate::server_native::source::MonitorStream<crate::pvdata::PvField>> {
            None
        }
    }

    /// A name found in the background is claimed on both SEARCH paths when
    /// its lookup waits on a tokio timer: the lookup runs on the reactor
    /// serving the SEARCH, not on the callback pool, which has none.
    #[cfg(tokio_backend)]
    #[test]
    fn a_lookup_waiting_on_a_tokio_timer_is_claimed() {
        use crate::server_native::blocking::tests::{TestClient, eventually};
        let serving = BoundPva::bind(
            Arc::new(TimedSource::default()),
            on_interfaces(&["127.0.0.1"]),
        )
        .expect("bind ephemeral")
        .serve(&harness_reactor())
        .expect("serve");
        let (guid, tcp_port) = (serving.server().guid(), serving.server().tcp_port());
        let udp_port = serving.report_handle().report().udp_port;
        let codec = crate::codec::PvaCodec { big_endian: false };
        let names = [(1, "now"), (2, "timed")];
        let claimed = |seq| {
            crate::server_native::search::build_search_response_proto(
                guid,
                seq,
                tcp_port,
                &[1, 2],
                crate::proto::ByteOrder::Little,
                "tcp",
            )
        };

        let udp = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        udp.set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .unwrap();
        let reply_port = udp.local_addr().unwrap().port();
        let mut buf = [0u8; 512];
        eventually(
            "a UDP SEARCH claims the name found in the background",
            || {
                let search = codec.build_search_batch(7, &names, [0; 4], reply_port, false);
                udp.send_to(&search, (Ipv4Addr::LOCALHOST, udp_port))
                    .unwrap();
                let n = udp.recv(&mut buf).expect("a SEARCH_RESPONSE");
                buf[..n] == claimed(7)[..]
            },
        );

        let mut circuit = TestClient::connect((Ipv4Addr::LOCALHOST, tcp_port).into());
        eventually(
            "a TCP SEARCH claims the name found in the background",
            || {
                circuit.send(&codec.build_search_batch(8, &names, [0; 4], 0, false));
                let body = circuit.read_until(crate::proto::Command::SearchResponse);
                body[..] == claimed(8)[crate::proto::PvaHeader::SIZE..]
            },
        );
        circuit.close();
    }

    /// pvxs's collector reads from its bind (`udp_collector.cpp:169`) and
    /// forwards a local unicast SEARCH at once (`forwardM`, `:385-397`), while
    /// its search listeners start only in `Server::Pvt::start`
    /// (`server.cpp:555-599`): a SEARCH that reaches the bound sockets before
    /// `serve` is never answered, and a unicast one is forwarded then.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_search_before_serve_is_dropped_and_a_unicast_one_forwarded() {
        use crate::proto::Command;
        use crate::server_native::blocking::tests::origin_tag_member;
        let sockets = PvaSockets::bind(isolated_config()).expect("bind ephemeral");
        let port = sockets.report_handle().report().udp_port;
        let group = SocketAddr::from((epics_base_rs::net::ORIGIN_TAG_MCAST_GROUP, port));
        let member = origin_tag_member(port);
        member
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        // The group datagram that took `needle` in, within the timeout.
        let saw = |needle: &[u8]| {
            let mut buf = [0u8; 1500];
            while let Ok(n) = member.recv(&mut buf) {
                if buf[..n].windows(needle.len()).any(|w| w == needle) {
                    return true;
                }
            }
            false
        };
        let client = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        socket2::SockRef::from(&client)
            .set_multicast_if_v4(&Ipv4Addr::LOCALHOST)
            .unwrap();
        client
            .set_read_timeout(Some(Duration::from_secs(1)))
            .unwrap();
        let codec = crate::codec::PvaCodec { big_endian: false };
        let tagged = |seq| {
            let mut frame =
                crate::codec::PvaCodec::build_origin_tag_prefix(Ipv4Addr::LOCALHOST).to_vec();
            let reply_port = client.local_addr().unwrap().port();
            frame.extend(codec.build_search(seq, 7, "dut", [127, 0, 0, 1], reply_port, false));
            frame
        };
        // Answered once served; seen by the member when the collector has it.
        client.send_to(&tagged(1), group).unwrap();
        assert!(saw(b"dut"), "the group SEARCH reached the group");
        // Queued behind it on the collector, so its forward is proof the
        // collector read the group SEARCH before `serve`.
        let sink = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let unicast = codec.build_search(
            2,
            8,
            "pre.start.forward",
            [127, 0, 0, 1],
            sink.local_addr().unwrap().port(),
            true,
        );
        client
            .send_to(&unicast, (Ipv4Addr::LOCALHOST, port))
            .unwrap();
        let forwarded = saw(b"pre.start.forward");

        let _serving = BoundPva::attach(sockets, test_source())
            .expect("attach")
            .serve(&harness_reactor())
            .expect("serve");
        let mut buf = [0u8; 1500];
        let answered = client.recv(&mut buf).is_ok();
        assert_eq!(
            (forwarded, answered),
            (true, false),
            "(unicast forwarded before serve, group SEARCH answered after)"
        );
        client.send_to(&tagged(3), group).unwrap();
        let n = client
            .recv(&mut buf)
            .expect("a SEARCH_RESPONSE once served");
        assert_eq!(buf[..n][3], Command::SearchResponse.code());
    }

    /// The two listed interfaces, on one port.
    const TWO_INTERFACES: [&str; 2] = ["127.0.0.1", "127.0.0.2"];

    /// A client waiting in the backlog of each of `interfaces`' listeners on
    /// `port`, made while they are open: a number probed after they close may
    /// already be another process's.
    fn park(interfaces: &[&str], port: u16) -> Vec<std::net::TcpStream> {
        interfaces
            .iter()
            .map(|&ip| {
                let c = std::net::TcpStream::connect((ip, port)).expect("a queued connect");
                c.set_read_timeout(Some(fact_budget::FACT_BUDGET)).unwrap();
                c
            })
            .collect()
    }

    /// Each client of `parked` finds its listener closed: closing it resets
    /// the clients it holds, where accepting and closing one ends its stream,
    /// and a read that times out found it still open. A client must have sent
    /// nothing, as a close with bytes unread resets too.
    fn assert_listeners_closed(parked: Vec<std::net::TcpStream>, what: &str) {
        use std::io::Read;
        for mut c in parked {
            let read = c.read(&mut [0u8; 1]);
            assert!(
                matches!(&read, Err(e) if e.kind() == io::ErrorKind::ConnectionReset)
                    // Not measured on Windows, so an end of stream still counts there.
                    || (cfg!(windows) && matches!(&read, Ok(0))),
                "{what}: no reset from a closed listener: {read:?}"
            );
        }
    }

    /// pvxs's `Server` throws on a listener it cannot set up
    /// (`serverconn.cpp:426-449`): a listener whose accept thread cannot be
    /// created fails the start, and no listener is left in the backlog,
    /// neither the first nor one whose accept thread already exists.
    #[test]
    fn an_accept_thread_not_started_fails_serve_and_closes_every_listener() {
        let three = ["127.0.0.1", "127.0.0.2", "127.0.0.4"];
        for (interfaces, refused) in [(&TWO_INTERFACES[..], 0), (&three[..], 1)] {
            let mut sockets = PvaSockets::bind(on_interfaces(interfaces)).expect("bind");
            sockets.listeners.refuse_thread = Some(refused);
            let parked = park(interfaces, sockets.bound_tcp_port());
            let started = BoundPva::attach(sockets, test_source())
                .expect("attach")
                .serve(&harness_reactor());
            assert!(
                matches!(started, Err(ServeError::Thread("PVAS-TCP", _))),
                "{interfaces:?}: {:?}",
                started.err()
            );
            assert_listeners_closed(parked, &format!("{interfaces:?}"));
        }
    }

    /// `serve_with`'s `admit`, refusing `refused` as a target out of threads.
    fn refuse(refused: &'static str) -> impl FnMut(&'static str) -> io::Result<()> {
        move |name| {
            if name == refused {
                return Err(io::ErrorKind::WouldBlock.into());
            }
            Ok(())
        }
    }

    /// The beacon is the last serving thread: one that cannot be created
    /// stops the accept threads already created and closes their listeners.
    #[test]
    fn a_beacon_thread_not_started_fails_serve_and_closes_every_listener() {
        let bound = BoundPva::bind(test_source(), on_interfaces(&TWO_INTERFACES)).expect("bind");
        let parked = park(&TWO_INTERFACES, bound.server().tcp_port());
        let started = bound.serve_with(&harness_reactor(), &mut refuse("PVAS-beacon"));
        assert!(
            matches!(started, Err(ServeError::Thread("PVAS-beacon", _))),
            "{:?}",
            started.err()
        );
        assert_listeners_closed(parked, "beacon refused");
    }

    /// More connects to `port` than std's listen backlog of 128 holds.
    #[cfg(target_os = "linux")]
    fn overflow(port: u16) -> Vec<socket2::Socket> {
        (0..300)
            .map(|_| {
                let s = socket2::Socket::new(socket2::Domain::IPV4, socket2::Type::STREAM, None)
                    .unwrap();
                s.set_nonblocking(true).unwrap();
                let _ = s.connect(&SocketAddr::from((Ipv4Addr::LOCALHOST, port)).into());
                s
            })
            .collect()
    }

    /// A server none of whose listeners is being accepted on — bound and
    /// dropped unserved, failed in its start, or already stopped — shuts
    /// down at once while 300 clients overflow the listen backlog, where a
    /// connect to its own listener would wait out every SYN retry.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_server_nobody_accepts_on_shuts_down_with_a_full_backlog() {
        use fact_budget::FACT_BUDGET;
        let within_budget = |what: &str, op: Box<dyn FnOnce() + Send>| {
            let (done, ended) = std::sync::mpsc::channel();
            thread::spawn(move || {
                op();
                let _ = done.send(());
            });
            ended
                .recv_timeout(FACT_BUDGET)
                .unwrap_or_else(|_| panic!("{what}: still shutting down after {FACT_BUDGET:?}"));
        };
        let config = || on_interfaces(&["127.0.0.1"]);

        let bound = BoundPva::bind(test_source(), config()).expect("bind");
        let _clients = overflow(bound.server().tcp_port());
        within_budget("never served", Box::new(move || drop(bound)));

        let bound = BoundPva::bind(test_source(), config()).expect("bind");
        let port = bound.server().tcp_port();
        within_budget(
            "failed start",
            Box::new(move || {
                let mut clients = Vec::new();
                let started = bound.serve_with(&harness_reactor(), &mut |name| {
                    if name == "PVAS-beacon" {
                        clients = overflow(port);
                        return Err(io::ErrorKind::WouldBlock.into());
                    }
                    Ok(())
                });
                assert!(matches!(started, Err(ServeError::Thread("PVAS-beacon", _))));
            }),
        );

        let serving = BoundPva::bind(test_source(), config())
            .expect("bind")
            .serve(&harness_reactor())
            .expect("serve");
        let handle = serving.report_handle();
        serving.server().shutdown();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        while handle.report().tcp_alive {
            assert!(
                Instant::now() < deadline,
                "the accept loop outlived shutdown"
            );
            thread::sleep(Duration::from_millis(10));
        }
        let _clients = overflow(serving.server().tcp_port());
        within_budget("already stopped", Box::new(move || drop(serving)));
    }

    /// A serving server whose accept loop is busy — held on its refusal
    /// line, as a slow console holds it — while 300 clients overflow the
    /// listen backlog shuts down at once, and the loop, once freed, ends.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_busy_accept_loop_shuts_down_with_a_full_backlog() {
        use fact_budget::FACT_BUDGET;
        use std::sync::Mutex;
        use std::sync::mpsc::{Receiver, SyncSender, channel, sync_channel};
        use tracing_subscriber::layer::{Context, Layer, SubscriberExt};

        /// Once armed, parks the next WARN line until released.
        struct HoldOnWarn {
            armed: Arc<AtomicBool>,
            held: SyncSender<()>,
            release: Mutex<Receiver<()>>,
        }
        impl<S: tracing::Subscriber> Layer<S> for HoldOnWarn {
            fn on_event(&self, event: &tracing::Event<'_>, _: Context<'_, S>) {
                if *event.metadata().level() == tracing::Level::WARN
                    && self.armed.swap(false, Ordering::SeqCst)
                {
                    let _ = self.held.send(());
                    let _ = self.release.lock().unwrap().recv();
                }
            }
        }

        let config = PvaServerConfig {
            max_connections: 1,
            ..on_interfaces(&["127.0.0.1"])
        };
        let bound = BoundPva::bind(test_source(), config).expect("bind");
        let server = bound.server().clone();
        let port = server.tcp_port();
        let armed = Arc::new(AtomicBool::new(false));
        let (held_tx, held) = sync_channel(1);
        let (release, release_rx) = channel();
        let hold = HoldOnWarn {
            armed: armed.clone(),
            held: held_tx,
            release: Mutex::new(release_rx),
        };
        let (ended_tx, ended) = channel();
        let (srv, reactor) = (server.clone(), harness_reactor());
        let accepting = thread::spawn(move || {
            tracing::subscriber::with_default(tracing_subscriber::registry().with(hold), || {
                srv.serve(&reactor, Box::new(|| true)).expect("serve")
            });
            let _ = ended_tx.send(());
        });

        let _occupant = std::net::TcpStream::connect((Ipv4Addr::LOCALHOST, port)).unwrap();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        while server.active_connections() == 0 {
            assert!(
                Instant::now() < deadline,
                "the first client was never served"
            );
            thread::sleep(Duration::from_millis(10));
        }
        armed.store(true, Ordering::SeqCst);
        let _refused = std::net::TcpStream::connect((Ipv4Addr::LOCALHOST, port)).unwrap();
        held.recv_timeout(FACT_BUDGET)
            .expect("the accept loop never refused the client past max_connections");
        let _storm = overflow(port);

        let (stopped_tx, stopped) = channel();
        let stopping = server.clone();
        thread::spawn(move || {
            stopping.shutdown();
            let _ = stopped_tx.send(());
        });
        stopped
            .recv_timeout(FACT_BUDGET)
            .unwrap_or_else(|_| panic!("still shutting down after {FACT_BUDGET:?}"));
        release.send(()).unwrap();
        ended
            .recv_timeout(FACT_BUDGET)
            .unwrap_or_else(|_| panic!("still accepting {FACT_BUDGET:?} after shutdown"));
        accepting.join().unwrap();
    }

    /// A stop made with no descriptor left wakes the parked accept on
    /// either driver, and the listener closes once the server goes; nothing
    /// dials until the accept loop has returned.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_stop_with_no_descriptor_left_frees_the_port_on_either_driver() {
        use fact_budget::FACT_BUDGET;
        use std::net::TcpStream;
        const TEST: &str = "server_native::serving::tests::\
                            a_stop_with_no_descriptor_left_frees_the_port_on_either_driver";
        const CHILD: &str = "EPICS_PVA_RS_TEST_CHILD";
        // The descriptor limit is the process's, so this runs in one alone.
        if std::env::var(CHILD).as_deref() != Ok(TEST) {
            let out = std::process::Command::new(std::env::current_exe().unwrap())
                .args(["--exact", TEST, "--nocapture"])
                .env(CHILD, TEST)
                .output()
                .expect("re-exec the test binary");
            assert!(
                out.status.success(),
                "{}{}",
                String::from_utf8_lossy(&out.stdout),
                String::from_utf8_lossy(&out.stderr)
            );
            return;
        }
        let set_limit = |limit: &libc::rlimit| {
            // SAFETY: setrlimit reads one initialised rlimit.
            assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_NOFILE, limit) }, 0);
        };
        let mut limit = libc::rlimit {
            rlim_cur: 0,
            rlim_max: 0,
        };
        // SAFETY: getrlimit writes one rlimit we own.
        assert_eq!(
            unsafe { libc::getrlimit(libc::RLIMIT_NOFILE, &mut limit) },
            0
        );
        for kind in [DriverKind::Blocking, DriverKind::Reactor] {
            let config = isolated_config();
            let listeners = ServListeners::bind((Ipv4Addr::LOCALHOST, 0), &config).expect("bind");
            let builtin = Arc::new(SharedSource::new());
            let (server, _) =
                driver::from_listeners(kind, listeners, test_source(), builtin, config)
                    .expect("driver");
            let port = server.tcp_port();
            let (srv, reactor) = (server.clone(), harness_reactor());
            let serving = thread::spawn(move || srv.serve(&reactor, Box::new(|| true)));
            // A client served shows the accept loop running; it parks again.
            let _client = TcpStream::connect((Ipv4Addr::LOCALHOST, port)).unwrap();
            let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
            while server.active_connections() == 0 {
                assert!(
                    Instant::now() < deadline,
                    "{kind:?}: the client was never served"
                );
                thread::sleep(Duration::from_millis(10));
            }

            // A limit of 0, not one filled with hogs: the server's threads
            // open and close files of their own (a passwd lookup per
            // connection), so a filled limit can free a slot before the dial.
            set_limit(&libc::rlimit {
                rlim_cur: 0,
                ..limit
            });
            let dial = TcpStream::connect((Ipv4Addr::LOCALHOST, port)).map(drop);
            assert_eq!(
                dial.map_err(|e| e.raw_os_error()),
                Err(Some(libc::EMFILE)),
                "{kind:?}: descriptors exhausted"
            );
            server.shutdown();
            set_limit(&limit);

            let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
            while !serving.is_finished() {
                assert!(
                    Instant::now() < deadline,
                    "{kind:?}: the accept loop stayed parked after the stop"
                );
                thread::sleep(Duration::from_millis(10));
            }
            serving.join().unwrap().expect("serve");
            // `server` still holds the listener, which no loop accepts on.
            let parked = park(&["127.0.0.1"], port);
            drop(server);
            assert_listeners_closed(parked, &format!("{kind:?} after shutdown"));
        }
    }

    /// pvxs makes every serving thread in the `Server` constructor and turns
    /// its listeners, search answers and beacons on in turn in
    /// `Server::Pvt::start`, only logging an error between them
    /// (`server.cpp:555-599`), so its start cannot partly fail: a client that
    /// connects or searches while `serve` is still creating threads is
    /// answered by nothing until all exist, and is served only if every one
    /// was created.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_client_during_the_start_is_served_only_by_a_start_that_succeeds() {
        use crate::proto::{Command, MAGIC, PvaHeader};
        use crate::server_native::blocking::tests::origin_tag_member;
        use fact_budget::FACT_BUDGET;
        use std::io::Read;
        use std::net::{TcpStream, UdpSocket};
        for succeeds in [false, true] {
            let sockets = PvaSockets::bind(on_interfaces(&TWO_INTERFACES)).expect("bind");
            let tcp_port = sockets.bound_tcp_port();
            let udp_port = sockets.report_handle().report().udp_port;
            let group = SocketAddr::from((epics_base_rs::net::ORIGIN_TAG_MCAST_GROUP, udp_port));
            let member = origin_tag_member(udp_port);
            member.set_read_timeout(Some(FACT_BUDGET)).unwrap();
            // Until the group carries `needle`.
            let saw = |needle: &[u8]| {
                let mut buf = [0u8; 1500];
                loop {
                    let n = member.recv(&mut buf).expect("a group datagram");
                    if buf[..n].windows(needle.len()).any(|w| w == needle) {
                        return;
                    }
                }
            };
            let (client, sink) = (
                UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap(),
                UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap(),
            );
            socket2::SockRef::from(&client)
                .set_multicast_if_v4(&Ipv4Addr::LOCALHOST)
                .unwrap();
            let codec = crate::codec::PvaCodec { big_endian: false };
            let search = |seq| {
                let mut frame =
                    crate::codec::PvaCodec::build_origin_tag_prefix(Ipv4Addr::LOCALHOST).to_vec();
                let reply_port = client.local_addr().unwrap().port();
                frame.extend(codec.build_search(seq, 7, "dut", [127, 0, 0, 1], reply_port, false));
                client.send_to(&frame, group).unwrap();
            };

            let bound = BoundPva::attach(sockets, test_source()).expect("attach");
            let (mut clients, mut answered_during) = (Vec::new(), None);
            let started = bound.serve_with(&harness_reactor(), &mut |name| {
                if name != "PVAS-beacon" {
                    return Ok(());
                }
                clients = TWO_INTERFACES
                    .iter()
                    .map(|ip| TcpStream::connect((*ip, tcp_port)).expect("a queued connect"))
                    .collect();
                search(1);
                saw(b"dut");
                // Queued behind it on the collector, so its forward is proof
                // the SEARCH reached the reader, which answers nothing until
                // this hook returns and the start opens the gate.
                let sink_port = sink.local_addr().unwrap().port();
                let unicast =
                    codec.build_search(2, 8, "during.start", [127, 0, 0, 1], sink_port, true);
                client
                    .send_to(&unicast, (Ipv4Addr::LOCALHOST, udp_port))
                    .unwrap();
                saw(b"during.start");
                client.set_nonblocking(true).unwrap();
                answered_during = Some(client.recv(&mut [0u8; 1500]).is_ok());
                client.set_nonblocking(false).unwrap();
                if succeeds {
                    return Ok(());
                }
                Err(io::ErrorKind::WouldBlock.into())
            });
            assert_eq!(started.is_ok(), succeeds, "{:?}", started.as_ref().err());
            assert_eq!(answered_during, Some(false), "a SEARCH answered mid-start");
            for (mut tcp, ip) in clients.into_iter().zip(TWO_INTERFACES) {
                tcp.set_read_timeout(Some(FACT_BUDGET)).unwrap();
                let mut header = [0u8; PvaHeader::SIZE];
                if succeeds {
                    tcp.read_exact(&mut header).expect(ip);
                    assert_eq!(header[0], MAGIC, "{ip}");
                } else {
                    assert_listeners_closed(vec![tcp], ip);
                }
            }
            if succeeds {
                client.set_read_timeout(Some(FACT_BUDGET)).unwrap();
                search(3);
                let mut buf = [0u8; 1500];
                let n = client
                    .recv(&mut buf)
                    .expect("a SEARCH_RESPONSE once served");
                assert_eq!(buf[..n][3], Command::SearchResponse.code());
            }
        }
    }

    /// A stop before, during or just after the start leaves `serve` `Ok`
    /// either way, and from the stop the server answers no SEARCH and sends
    /// no beacon, on either driver: a stopped server advertises nothing.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_stopped_server_answers_no_search_and_sends_no_beacon() {
        use crate::proto::Command;
        use crate::server_native::blocking::tests::origin_tag_member;
        use fact_budget::FACT_BUDGET;
        use std::net::UdpSocket;
        #[derive(Clone, Copy, Debug, PartialEq)]
        enum Stop {
            Before,
            During,
            After,
        }
        let codec = crate::codec::PvaCodec { big_endian: false };
        for kind in [DriverKind::Blocking, DriverKind::Reactor] {
            for stop in [Stop::Before, Stop::During, Stop::After] {
                let beacons = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
                let mut sockets = PvaSockets::bind(PvaServerConfig {
                    beacon_destinations: vec![beacons.local_addr().unwrap().into()],
                    ..on_interfaces(&["127.0.0.1"])
                })
                .expect("bind");
                sockets.kind = kind;
                let udp_port = sockets.report_handle().report().udp_port;
                let member = origin_tag_member(udp_port);
                member.set_read_timeout(Some(FACT_BUDGET)).unwrap();
                let (client, sink) = (
                    UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap(),
                    UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap(),
                );
                client.set_read_timeout(Some(FACT_BUDGET)).unwrap();
                socket2::SockRef::from(&client)
                    .set_multicast_if_v4(&Ipv4Addr::LOCALHOST)
                    .unwrap();
                let group =
                    SocketAddr::from((epics_base_rs::net::ORIGIN_TAG_MCAST_GROUP, udp_port));
                // A SEARCH for `dut` on the group, in the reader's queue on
                // return: a unicast one queued behind it on the collector is
                // forwarded to the group only once the first is delivered.
                let search = |seq: u32| {
                    let reply = client.local_addr().unwrap().port();
                    let mut frame =
                        crate::codec::PvaCodec::build_origin_tag_prefix(Ipv4Addr::LOCALHOST)
                            .to_vec();
                    frame.extend(codec.build_search(seq, 7, "dut", [127, 0, 0, 1], reply, false));
                    client.send_to(&frame, group).unwrap();
                    let probe = format!("probe.{seq}");
                    let reply = sink.local_addr().unwrap().port();
                    let unicast = codec.build_search(seq, 8, &probe, [127, 0, 0, 1], reply, true);
                    client
                        .send_to(&unicast, (Ipv4Addr::LOCALHOST, udp_port))
                        .unwrap();
                    let mut buf = [0u8; 1500];
                    loop {
                        let n = member.recv(&mut buf).expect("the probe's forward");
                        if buf[..n].windows(probe.len()).any(|w| w == probe.as_bytes()) {
                            break;
                        }
                    }
                };
                // Whether a SEARCH_RESPONSE came, or is coming when `wait`.
                let answered = |wait: bool| {
                    let mut buf = [0u8; 1500];
                    client.set_nonblocking(!wait).unwrap();
                    let reply = client.recv(&mut buf);
                    client.set_nonblocking(false).unwrap();
                    reply.is_ok_and(|n| buf[..n][3] == Command::SearchResponse.code())
                };

                let bound = BoundPva::attach(sockets, test_source()).expect("attach");
                let server = bound.server().clone();
                if stop == Stop::Before {
                    server.shutdown();
                }
                let mut serving = bound
                    .serve_with(&harness_reactor(), &mut |name| {
                        if stop == Stop::During && name == "PVAS-beacon" {
                            server.shutdown();
                        }
                        Ok(())
                    })
                    .unwrap_or_else(|e| panic!("{kind:?} {stop:?}: {e}"));
                if stop == Stop::After {
                    beacons.set_read_timeout(Some(FACT_BUDGET)).unwrap();
                    beacons.recv(&mut [0u8; 256]).expect("a beacon once served");
                    search(1);
                    assert!(answered(true), "{kind:?}: not served before the stop");
                    server.shutdown();
                }
                search(3);
                // Ending the reader's deliveries ends it once it has read
                // what was queued, the SEARCH above included.
                serving._search = Err((udp_port, io::Error::other("the readers end")));
                // The accept and beacon threads both end at the stop, so
                // no beacon follows.
                let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
                for _ in 0..3 {
                    loop {
                        if let Ok(ended) = serving.ended.try_recv() {
                            ended.expect("a serving thread's end");
                            break;
                        }
                        assert!(
                            Instant::now() < deadline,
                            "{kind:?} {stop:?}: still beaconing, accepting or reading after the stop"
                        );
                        thread::sleep(Duration::from_millis(10));
                    }
                }
                assert!(!answered(false), "{kind:?} {stop:?}: a SEARCH answered");
                if stop != Stop::After {
                    beacons.set_nonblocking(true).unwrap();
                    let beacon = beacons.recv(&mut [0u8; 256]);
                    assert!(
                        beacon
                            .as_ref()
                            .is_err_and(|e| e.kind() == io::ErrorKind::WouldBlock),
                        "{kind:?} {stop:?}: beaconed {beacon:?}"
                    );
                }
            }
        }
    }

    /// Every listed interface is served once `serve` returns: each greets a
    /// client with the PVA header, while the other's client stays connected.
    #[test]
    fn every_listed_interface_is_served() {
        let serving = BoundPva::bind(test_source(), on_interfaces(&TWO_INTERFACES))
            .expect("bind")
            .serve(&harness_reactor())
            .expect("serve");
        let port = serving.server().tcp_port();
        let clients: Vec<_> = TWO_INTERFACES
            .iter()
            .map(|ip| std::net::TcpStream::connect((*ip, port)).expect("connect"))
            .collect();
        for (mut client, ip) in clients.into_iter().zip(TWO_INTERFACES) {
            use std::io::Read;
            client
                .set_read_timeout(Some(fact_budget::FACT_BUDGET))
                .unwrap();
            let mut header = [0u8; crate::proto::PvaHeader::SIZE];
            client.read_exact(&mut header).expect(ip);
            assert_eq!(header[0], crate::proto::MAGIC, "{ip}");
        }
    }

    /// Each fixed thread states its class and carries its charge inside the
    /// body, as the entry points' own guards require of theirs.
    #[test]
    fn every_serving_thread_is_classed_and_charged() {
        let prod = production(include_str!("serving.rs"), Comments::Strip);
        let sites: Vec<&str> = prod
            .split(concat!("thread", "::Builder::new()"))
            .skip(1)
            .collect();
        assert_eq!(sites.len(), 1, "one spawn site, `serving_thread`");
        for after in sites {
            let (chain, body) = after.split_once(".spawn(").unwrap_or((after, ""));
            assert!(chain.contains(".stack_size("), "unclassed: {chain}");
            assert!(
                body[..body.len().min(120)].contains("let _charge = charge;"),
                "uncharged: {body}"
            );
        }
    }
}
