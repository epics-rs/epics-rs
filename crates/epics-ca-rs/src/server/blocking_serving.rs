//! RSRV on the blocking driver, started: the listener set, the search
//! responders and their threads, with the `casr` source published.
//!
//! Its own file because `blocking.rs` pins zero thread creations — every
//! per-client thread there is a pool worker — and these are the fixed ones.

use std::fmt;
use std::io;
use std::net::{SocketAddr, TcpListener};
use std::sync::Arc;
use std::thread;

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::log::{ErrlogSevEnum, errlog_printf, errlog_sev_printf};
use epics_base_rs::runtime::task::StackSizeClass;
use epics_base_rs::runtime::worker_pool::ThreadCharge;
use epics_base_rs::server::database::PvDatabase;

use crate::server::blocking::{BlockingCaServer, RunControl};
use crate::server::stats::ServerStats;
use crate::server::{addr_list, iocsh, tcp, udp};

/// Why [`BlockingCaServing::start`] did not come up — each its own
/// diagnosis, so a caller does not label a search-port clash "cannot bind".
/// The TCP and UDP wording is `realtime-ca-ioc`'s measured console.
#[derive(Debug)]
pub enum ServeError {
    /// The interface list (`EPICS_CAS_INTF_ADDR_LIST`), or a TLS setup,
    /// which this driver cannot serve.
    Config(CaError),
    /// The TCP listener set (`rsrv_grab_tcp`) on the configured `port`.
    Tcp { port: u16, cause: io::Error },
    /// A UDP name-search responder.
    Udp { port: u16, cause: io::Error },
    /// A serving thread could not be created.
    Thread(&'static str, io::Error),
    /// The beacon socket, which `rsrv_init` opens before any thread and
    /// cannot proceed without (`caservertask.c:297-299`).
    Beacon(io::Error),
}

impl fmt::Display for ServeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Config(e) => write!(f, "cannot start the CA server: {e}"),
            Self::Tcp { port, cause } => {
                write!(f, "cannot start the CA TCP server on port {port}: {cause}")
            }
            Self::Udp { port, cause } => write!(
                f,
                "cannot start the CA UDP search responder on port {port}: {cause}"
            ),
            Self::Thread(name, e) => write!(f, "cannot start the {name} thread: {e}"),
            Self::Beacon(e) => write!(f, "cannot open the CA beacon socket: {e}"),
        }
    }
}

impl std::error::Error for ServeError {}

/// RSRV on the blocking driver: C `rsrv_init` + `rsrv_run` for a build with
/// no reactor, and the one serving path every such build takes — the
/// `realtime-ca-ioc` entry point and the `exec_backend` IOC runner alike.
///
/// One TCP listener per `EPICS_CAS_INTF_ADDR_LIST` interface, bound by the
/// rule the async server binds by (`bind_tcp_set_with`), each with its
/// `CAS-TCP` accept thread, and the name-search responders the async server
/// binds too (`udp::bind_udp_responders_with`): a `CAS-UDP` socket per
/// interface, joined to every `casMCastAddrList` group, and a `CAS-UDP2` on
/// a specific interface's broadcast address; and one `CAS-beacon` thread for
/// the process. Every listener counts into one [`ServerStats`], and the
/// `casr` source is published once the serving runs.
pub struct BlockingCaServing {
    servers: Vec<Arc<BlockingCaServer>>,
    tcp: Vec<thread::JoinHandle<CaResult<()>>>,
    udp: Vec<thread::JoinHandle<CaResult<()>>>,
    /// `None` only inside [`Self::serve`], before the beacon has started.
    beacon: Option<thread::JoinHandle<CaResult<()>>>,
    /// Held until every thread above has started.
    run: Arc<RunControl>,
    stats: Arc<ServerStats>,
    tcp_port: u16,
    udp_port: u16,
}

/// RSRV's sockets on the blocking driver, bound by `iocInit` at C's
/// `dbInitServers()` point (`rsrv_init`) and served from `iocRun`
/// ([`BlockingCaServing::serve`]).
pub struct BlockingRsrvSockets {
    listeners: Vec<TcpListener>,
    responders: Vec<udp::BoundResponder>,
    cfg: addr_list::CasUdpConfig,
    beacon: std::net::UdpSocket,
    /// Read with `rsrv_init`'s own variables, for every listener's server.
    caps: tcp::ServerCaps,
    tcp_port: u16,
    udp_port: u16,
}

impl BlockingRsrvSockets {
    /// Bind UDP search on `udp_port` and TCP on `tcp_port` (the same number
    /// unless `EPICS_CAS_SERVER_PORT` split them), with C's fallback to an
    /// OS-picked TCP port when it is taken.
    pub fn bind(udp_port: u16, tcp_port: u16) -> Result<Self, ServeError> {
        #[cfg(feature = "experimental-rust-tls")]
        match crate::tls::TlsPaths::from_env() {
            Ok(None) => {}
            Ok(Some(_)) => {
                return Err(ServeError::Config(CaError::InvalidValue(
                    "EPICS_CAS_TLS_CERT_FILE is set, but the blocking CA server has no TLS".into(),
                )));
            }
            Err(e) => {
                let e = format!("CA server TLS setup: {e}");
                return Err(ServeError::Config(CaError::InvalidValue(e)));
            }
        }
        epics_base_rs::server::event_queue::configure_events_per_que();
        let caps = tcp::ServerCaps::from_env();
        let requested_udp = udp_port;
        let intf = tcp::rsrv_intf_addrs().map_err(ServeError::Config)?;
        let (mut listeners, bound_tcp) =
            tcp::bind_tcp_set_with(intf, tcp_port, TcpListener::bind, |l| {
                Ok(l.local_addr()?.port())
            })
            .map_err(|cause| ServeError::Tcp {
                port: tcp_port,
                cause,
            })?;
        tcp::announce_tcp_port(tcp_port, bound_tcp);

        // The responders take the TCP set's interfaces, which have already
        // lost any address that is no interface of this host
        // (`caservertask.c:225-226`), and join every `EPICS_CAS_MCAST` group;
        // an interface whose UDP bind is held is dropped whole, TCP listener
        // included (`:744-749`).
        let cfg = addr_list::from_env().map_err(ServeError::Config)?;
        let bound_udp = udp::bind_udp_responders_with(
            udp_port,
            listeners.iter().map(|(_, ip)| *ip).collect(),
            &cfg.mcast_addrs,
            bound_tcp,
            &udp::responder_broadcast_for,
        )
        .map_err(|e| match e {
            CaError::Io(cause) => ServeError::Udp {
                port: udp_port,
                cause,
            },
            e => ServeError::Config(e),
        })?;
        let keep = bound_udp.interfaces();
        listeners.retain(|(_, ip)| keep.contains(ip));
        let udp_port = bound_udp.port();
        udp::announce_requested_ephemeral(
            (requested_udp, udp_port),
            (tcp_port, bound_tcp),
            cfg.beacon_addrs.len(),
        );
        let beacon = crate::server::beacon::beacon_socket().map_err(ServeError::Beacon)?;
        Ok(Self {
            listeners: listeners.into_iter().map(|(l, _)| l).collect(),
            responders: bound_udp.into_responders(),
            cfg,
            beacon,
            caps,
            tcp_port: bound_tcp,
            udp_port,
        })
    }
}

impl BlockingCaServing {
    /// [`BlockingRsrvSockets::bind`], then [`Self::serve`].
    pub fn start(
        udp_port: u16,
        tcp_port: u16,
        db: Arc<PvDatabase>,
        stats: Arc<ServerStats>,
    ) -> Result<Self, ServeError> {
        Self::serve(BlockingRsrvSockets::bind(udp_port, tcp_port)?, db, stats)
    }

    /// Serve `db` on `sockets`. Every listener counts into `stats`, so a
    /// reader built before the serving starts (a status PV) reads the live
    /// numbers.
    ///
    /// `Ok` only once every serving thread runs. A start shows clients
    /// nothing until then (no accept, search reply or beacon, no `casr`
    /// source, no uptime), and a thread that cannot be created stops and
    /// joins those already started, so `Err` leaves nothing behind and every
    /// socket closed. C cannot fail here (`epicsThreadMustCreate`,
    /// `caservertask.c:716-758`) and beacons and fills `casr` from `rsrv_init`.
    pub fn serve(
        sockets: BlockingRsrvSockets,
        db: Arc<PvDatabase>,
        stats: Arc<ServerStats>,
    ) -> Result<Self, ServeError> {
        Self::serve_with(sockets, db, stats, &mut |_| Ok(()))
    }

    /// [`Self::serve`], asking `admit` before each thread is created, where a
    /// test refuses one as a target out of thread resources does.
    fn serve_with(
        sockets: BlockingRsrvSockets,
        db: Arc<PvDatabase>,
        stats: Arc<ServerStats>,
        admit: &mut dyn FnMut(&'static str) -> io::Result<()>,
    ) -> Result<Self, ServeError> {
        let BlockingRsrvSockets {
            listeners,
            responders,
            cfg,
            beacon: socket,
            caps,
            tcp_port: bound_tcp,
            udp_port,
        } = sockets;
        let tcp_err = move |cause| ServeError::Tcp {
            port: bound_tcp,
            cause,
        };
        let run = Arc::new(RunControl::held());
        let mut servers = Vec::with_capacity(listeners.len());
        let mut sockets = Vec::with_capacity(listeners.len());
        for (listener, responder) in listeners.into_iter().zip(responders) {
            let server =
                BlockingCaServer::with_run(listener, db.clone(), stats.clone(), caps, run.clone())
                    .map_err(tcp_err)?;
            servers.push(Arc::new(server));
            sockets.push(responder);
        }

        let casr = iocsh::CasrAddrs {
            interfaces: sockets
                .iter()
                .map(|r| iocsh::CasrInterface {
                    tcp: SocketAddr::from((r.bind_ip, bound_tcp)),
                    udp: SocketAddr::from((r.bind_ip, udp_port)),
                    udp_bcast: r.bcast.as_ref().and_then(|b| b.local_addr().ok()),
                })
                .collect(),
            mcast: cfg
                .mcast_addrs
                .iter()
                .map(|ip| SocketAddr::from((*ip, udp_port)))
                .collect(),
            beacon: cfg.beacon_addrs.clone(),
            // C prints these with `sin_port = 0`.
            ignore: cfg
                .ignore_addrs
                .iter()
                .map(|ip| SocketAddr::from((*ip, 0)))
                .collect(),
        };

        let mut serving = Self {
            servers,
            tcp: Vec::with_capacity(sockets.len()),
            udp: Vec::with_capacity(sockets.len()),
            beacon: None,
            run,
            stats,
            tcp_port: bound_tcp,
            udp_port,
        };
        if let Err(e) = serving.start_threads(sockets, socket, &cfg, admit) {
            serving.shutdown();
            let _ = serving.join();
            return Err(e);
        }
        let _ = serving.stats.started_at.set(std::time::Instant::now());
        iocsh::publish_casr_source(serving.stats.clone(), casr);
        serving.run.run();
        Ok(serving)
    }

    /// Start the serving threads, each kept as it starts so that
    /// [`shutdown`](Self::shutdown) and [`join`](Self::join) reach it.
    fn start_threads(
        &mut self,
        responders: Vec<udp::BoundResponder>,
        beacon: std::net::UdpSocket,
        cfg: &addr_list::CasUdpConfig,
        admit: &mut dyn FnMut(&'static str) -> io::Result<()>,
    ) -> Result<(), ServeError> {
        for (server, responder) in self.servers.iter().zip(responders) {
            let srv = server.clone();
            self.tcp
                .push(serving_thread(admit, &self.run, "CAS-TCP", move || {
                    srv.serve()
                })?);
            let (srv, reply) = (server.clone(), responder.socket.clone());
            self.udp
                .push(serving_thread(admit, &self.run, "CAS-UDP", move || {
                    srv.serve_udp_responder(&reply, &reply, "CAS-UDP")
                })?);
            if let Some(bcast) = responder.bcast {
                let (srv, reply) = (server.clone(), responder.socket);
                self.udp
                    .push(serving_thread(admit, &self.run, "CAS-UDP2", move || {
                        srv.serve_udp_responder(&bcast, &reply, "CAS-UDP2")
                    })?);
            }
        }
        let run = self.run.clone();
        let tcp_port = self.tcp_port;
        let (beacon_addrs, period) = (cfg.beacon_addrs.clone(), cfg.beacon_period);
        self.beacon = Some(serving_thread(admit, &self.run, "CAS-beacon", move || {
            crate::server::blocking::serve_beacons(beacon, tcp_port, &beacon_addrs, period, &run);
            Ok(())
        })?);
        Ok(())
    }

    /// The TCP port every listener ended up on.
    pub fn tcp_port(&self) -> u16 {
        self.tcp_port
    }

    /// The UDP port the search responders are bound to.
    pub fn udp_port(&self) -> u16 {
        self.udp_port
    }

    /// Clients currently served, across every listener.
    pub fn active_connections(&self) -> usize {
        self.stats.active_clients() as usize
    }

    /// Stop accepting on every listener, and beaconing.
    pub fn shutdown(&self) {
        self.run.stop();
    }

    /// Wait for the serving threads; the first accept-loop or name-search
    /// failure is the result. Returns once every accept loop has ended, which
    /// a thread that fails brings about as [`shutdown`](Self::shutdown) does.
    pub fn join(self) -> CaResult<()> {
        let mut result = Ok(());
        for t in self.tcp {
            if let (Ok(Err(e)), Ok(())) = (t.join(), &result) {
                result = Err(e);
            }
        }
        let beacon = self.beacon.map_or(Ok(()), |b| {
            b.join().unwrap_or_else(|_| {
                Err(CaError::InvalidValue(
                    "the CA beacon thread panicked".into(),
                ))
            })
        });
        for u in self.udp {
            let r = u.join().unwrap_or_else(|_| {
                Err(CaError::InvalidValue(
                    "the CA name-search thread panicked".into(),
                ))
            });
            if result.is_ok() {
                result = r;
            }
        }
        result.and(beacon)
    }
}

/// One RSRV serving thread, named as C names it and charged to the
/// process's stack account.
///
/// It serves until `run` stops. One that ends before that stops the rest:
/// what it served is gone, and [`BlockingCaServing::join`] would otherwise
/// learn of it only at the shutdown.
fn serving_thread(
    admit: &mut dyn FnMut(&'static str) -> io::Result<()>,
    run: &Arc<RunControl>,
    name: &'static str,
    body: impl FnOnce() -> CaResult<()> + Send + 'static,
) -> Result<thread::JoinHandle<CaResult<()>>, ServeError> {
    struct StopsRun(Arc<RunControl>, &'static str);
    impl Drop for StopsRun {
        fn drop(&mut self) {
            if self.0.stop() {
                errlog_sev_printf(
                    ErrlogSevEnum::Major,
                    &format!("CAS: {} ended, the CA server stops\n", self.1),
                );
            }
        }
    }
    admit(name).map_err(|e| ServeError::Thread(name, e))?;
    let charge = ThreadCharge::fixed(StackSizeClass::Medium);
    let run = run.clone();
    thread::Builder::new()
        .name(name.to_string())
        .stack_size(StackSizeClass::Medium.bytes())
        .spawn(move || {
            let _charge = charge;
            let _stops_run = StopsRun(run, name);
            let result = body();
            if let Err(e) = &result {
                errlog_printf(&format!("CAS: {name}: {e}\n"));
            }
            result
        })
        .map_err(|e| ServeError::Thread(name, e))
}

#[cfg(test)]
pub(super) mod tests {
    use source_guard::{Comments, production};

    /// An ephemeral request is answered with the ports it got, as the async
    /// server answers it; a configured pair prints nothing, as C prints
    /// nothing.
    #[test]
    fn only_an_ephemeral_request_announces_its_ports() {
        use super::*;
        use epics_base_rs::runtime::log::ErrlogCapture;

        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }

        let mut errlog = ErrlogCapture::start();
        let mut seen = || -> Vec<String> {
            errlog
                .take()
                .iter()
                .filter(|l| l.starts_with("CA server: UDP search on port "))
                .map(|l| l.trim_end().to_string())
                .collect()
        };

        udp::announce_requested_ephemeral((5064, 5064), (5064, 5064), 1);
        assert!(seen().is_empty(), "a configured port is silent");

        let serving = BlockingCaServing::start(
            0,
            0,
            Arc::new(PvDatabase::new()),
            Arc::new(ServerStats::default()),
        )
        .expect("bind an ephemeral server");
        let lines = seen();
        assert_eq!(lines.len(), 1, "{lines:?}");
        assert!(
            lines[0].starts_with(&format!(
                "CA server: UDP search on port {}, TCP on port {}, beacons → ",
                serving.udp_port(),
                serving.tcp_port()
            )),
            "{lines:?}"
        );
    }

    /// The `CAS-beacon` thread beacons the TCP port to
    /// `EPICS_CAS_BEACON_ADDR_LIST` and ends with the serving.
    #[test]
    fn serving_beacons_its_tcp_port_until_shutdown() {
        use super::*;
        use crate::protocol::{CA_PROTO_RSRV_IS_UP, CaHeader};
        use std::time::Duration;

        if own_process::rerun_with_env(&[
            ("EPICS_CAS_AUTO_BEACON_ADDR_LIST", "NO"),
            ("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1"),
        ]) {
            return;
        }
        let rx = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        rx.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        // SAFETY: before the memoized `addr_list::from_env` first reads it,
        // and before the server starts a thread.
        unsafe {
            own_process::set_in_own_process(
                "EPICS_CAS_BEACON_ADDR_LIST",
                rx.local_addr().unwrap().to_string(),
            )
        };
        let serving = BlockingCaServing::start(
            0,
            0,
            Arc::new(PvDatabase::new()),
            Arc::new(ServerStats::default()),
        )
        .expect("bind an ephemeral server");

        let mut buf = [0u8; 64];
        let n = rx.recv(&mut buf).expect("a beacon");
        let hdr = CaHeader::from_bytes(&buf[..n]).unwrap();
        assert_eq!(
            (hdr.cmmd, hdr.count),
            (CA_PROTO_RSRV_IS_UP, serving.tcp_port())
        );

        serving.shutdown();
        serving
            .join()
            .expect("every serving thread ends on shutdown");
    }

    /// `c`, a client waiting in a listener's backlog, finds that listener
    /// closed: closing it resets the clients it holds, where accepting and
    /// closing one ends its stream, and a read that times out found it still
    /// open. `c` must have sent nothing, as a close with bytes unread resets
    /// too.
    pub(crate) fn assert_listener_closed(c: &mut std::net::TcpStream, what: &str) {
        use std::io::Read;
        let read = c.read(&mut [0u8; 1]);
        assert!(
            matches!(&read, Err(e) if e.kind() == std::io::ErrorKind::ConnectionReset)
                // Not measured on Windows, so an end of stream still counts there.
                || (cfg!(windows) && matches!(&read, Ok(0))),
            "{what}: no reset from a closed listener: {read:?}"
        );
    }

    /// A serving thread the target will not create, at each place one can be
    /// refused — a later interface's included — fails the start with nothing
    /// left serving: C's `epicsThreadMustCreate` never leaves part of the set
    /// running (`caservertask.c:716-758`).
    #[test]
    fn a_refused_serving_thread_leaves_no_socket_open() {
        use super::*;
        use fact_budget::FACT_BUDGET;
        use std::net::{TcpStream, UdpSocket};
        use std::sync::Weak;

        if own_process::rerun_with_env(&[
            ("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1 127.0.0.2"),
            ("EPICS_CAS_AUTO_BEACON_ADDR_LIST", "NO"),
        ]) {
            return;
        }
        let beacon_sink = UdpSocket::bind("127.0.0.1:0").unwrap();
        // SAFETY: before the memoized `addr_list::from_env` first reads it,
        // and before the server starts a thread.
        unsafe {
            own_process::set_in_own_process(
                "EPICS_CAS_BEACON_ADDR_LIST",
                beacon_sink.local_addr().unwrap().to_string(),
            )
        };
        let db = Arc::new(PvDatabase::new());

        let mut refused = Vec::new();
        let (serving, threads) = loop {
            let sockets = BlockingRsrvSockets::bind(0, 0).expect("bind both interfaces");
            assert_eq!(sockets.listeners.len(), 2, "two interfaces");
            // Proofs that hold for these sockets alone: a port number probed
            // after they close may already be another process's.
            let mut parked: Vec<TcpStream> = sockets
                .listeners
                .iter()
                .map(|l| {
                    let c = TcpStream::connect(l.local_addr().unwrap()).unwrap();
                    c.set_read_timeout(Some(FACT_BUDGET)).unwrap();
                    c
                })
                .collect();
            let udp: Vec<Weak<UdpSocket>> = sockets
                .responders
                .iter()
                .flat_map(|r| std::iter::once(&r.socket).chain(&r.bcast))
                .map(Arc::downgrade)
                .collect();
            // TCP and UDP per interface, UDP2 per broadcast socket, beacon.
            let threads = parked.len() + udp.len() + 1;

            let refuse_at = refused.len();
            let mut created = 0;
            let started = BlockingCaServing::serve_with(
                sockets,
                db.clone(),
                Arc::new(ServerStats::default()),
                &mut |_| {
                    if created == refuse_at {
                        return Err(io::ErrorKind::OutOfMemory.into());
                    }
                    created += 1;
                    Ok(())
                },
            );
            let name = match started {
                Ok(serving) => break (serving, threads),
                Err(ServeError::Thread(name, _)) => name,
                Err(e) => panic!("not a thread refusal: {e}"),
            };
            for c in &mut parked {
                assert_listener_closed(c, &format!("{name} #{refuse_at} refused"));
            }
            // No serving path duplicates a responder's descriptor, so its
            // last reference gone is the socket closed.
            assert!(
                udp.iter().all(|s| s.upgrade().is_none()),
                "{name} #{refuse_at} refused: a responder socket is still open"
            );
            refused.push(name);
        };
        assert_eq!(
            refused.len(),
            threads,
            "each thread refused once: {refused:?}"
        );

        serving.shutdown();
        serving.join().expect("the unrefused start serves");
    }

    /// A name-search thread that dies stops the server and is said, so an
    /// interface does not go unanswered unnoticed until the shutdown.
    #[test]
    fn a_search_thread_that_dies_stops_the_server() {
        use super::*;
        use epics_base_rs::runtime::log::ErrlogCapture;
        use std::net::UdpSocket;

        if own_process::rerun_with_env(&[
            ("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1"),
            ("EPICS_CAS_AUTO_BEACON_ADDR_LIST", "NO"),
        ]) {
            return;
        }
        let mut errlog = ErrlogCapture::start();
        let db = Arc::new(PvDatabase::new());
        epics_base_rs::runtime::task::block_on_sync(db.set_search_resolver(Arc::new(
            |_name, _peer, _lookup| panic!("a broken resolver"),
        )))
        .expect("no runtime on the test thread");
        let mut sockets = BlockingRsrvSockets::bind(0, 0).expect("bind");
        let bcast = UdpSocket::bind("127.0.0.1:0").unwrap();
        let target = bcast.local_addr().unwrap();
        sockets.responders[0].bcast = Some(Arc::new(bcast));
        let serving =
            BlockingCaServing::serve(sockets, db, Arc::new(ServerStats::default())).expect("serve");

        UdpSocket::bind("127.0.0.1:0")
            .unwrap()
            .send_to(&udp::responder_bind_tests::search_datagram("NONE"), target)
            .unwrap();
        let failed = serving.join().expect_err("the search thread's failure");
        assert!(failed.to_string().contains("name-search"), "{failed}");
        let said = errlog.take();
        assert!(
            said.iter().any(|l| l.contains("CAS-UDP2 ended")),
            "{said:?}"
        );
    }

    /// A search read off the broadcast socket is answered from the listed
    /// interface's address, where the advertised TCP port listens, and from no
    /// other address of the host.
    #[test]
    fn a_broadcast_search_is_answered_from_the_listed_interface() {
        use super::*;
        use std::net::{SocketAddr, TcpStream, UdpSocket};

        if own_process::rerun_with_env(&[
            ("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.4"),
            ("EPICS_CAS_AUTO_BEACON_ADDR_LIST", "NO"),
        ]) {
            return;
        }
        let db = Arc::new(PvDatabase::new());
        epics_base_rs::runtime::task::block_on_sync(
            db.add_pv("LISTED", epics_base_rs::types::EpicsValue::Long(0)),
        )
        .expect("no runtime on the test thread")
        .expect("add_pv");
        let mut sockets = BlockingRsrvSockets::bind(0, 0).expect("bind");
        // 127.0.0.2 stands in for the broadcast address, which loopback has
        // none of.
        let bcast = UdpSocket::bind("127.0.0.2:0").unwrap();
        let target = bcast.local_addr().unwrap();
        sockets.responders[0].bcast = Some(Arc::new(bcast));
        let serving =
            BlockingCaServing::serve(sockets, db, Arc::new(ServerStats::default())).expect("serve");

        let client = UdpSocket::bind("127.0.0.1:0").unwrap();
        client
            .set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .unwrap();
        client
            .send_to(
                &udp::responder_bind_tests::search_datagram("LISTED"),
                target,
            )
            .unwrap();
        let mut buf = [0u8; 1024];
        let (_, from) = client.recv_from(&mut buf).expect("a reply");
        assert_eq!(from, SocketAddr::from(([127, 0, 0, 4], serving.udp_port())));
        TcpStream::connect((from.ip(), serving.tcp_port())).expect("the server listens there");

        serving.shutdown();
        serving.join().expect("a clean stop");
    }

    /// A client that connects or searches while the serving starts is served
    /// once every thread runs, and never by a start that fails.
    #[test]
    fn a_client_during_the_start_is_served_only_by_a_start_that_succeeds() {
        use super::*;
        use crate::protocol::{
            CA_MINOR_VERSION, CA_PROTO_ECHO, CA_PROTO_SEARCH, CA_PROTO_VERSION, CaHeader,
            pad_string,
        };
        use epics_base_rs::types::EpicsValue;
        use fact_budget::FACT_BUDGET;
        use std::io::{Read, Write};
        use std::net::{TcpStream, UdpSocket};
        use std::time::Duration;

        const PV: &str = "SERVING:DURING:START";

        /// Whether the server answers an ECHO on `c` before its read timeout.
        fn echoes(c: &mut TcpStream) -> bool {
            if c.write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
                .is_err()
            {
                return false;
            }
            let mut frame = [0u8; CaHeader::SIZE];
            loop {
                if c.read_exact(&mut frame).is_err() {
                    return false;
                }
                let hdr = CaHeader::from_bytes(&frame).unwrap();
                if hdr.cmmd == CA_PROTO_ECHO {
                    return true;
                }
                let mut payload = vec![0u8; hdr.postsize.into()];
                if c.read_exact(&mut payload).is_err() {
                    return false;
                }
            }
        }

        /// Whether a search for `PV` sent to `responder` draws a reply within
        /// `wait`.
        fn answers(responder: SocketAddr, wait: Duration) -> bool {
            let probe = UdpSocket::bind("127.0.0.1:0").unwrap();
            probe.set_read_timeout(Some(wait)).unwrap();
            let mut version = CaHeader::new(CA_PROTO_VERSION);
            version.count = CA_MINOR_VERSION;
            let name = pad_string(PV);
            let mut search = CaHeader::new(CA_PROTO_SEARCH);
            search.data_type = 5;
            search
                .set_payload_size(name.len(), CA_MINOR_VERSION as u32, CA_MINOR_VERSION)
                .unwrap();
            let dg = [&version.to_bytes()[..], &search.to_bytes(), &name].concat();
            probe.send_to(&dg, responder).unwrap();
            probe.recv_from(&mut [0u8; 1024]).is_ok()
        }

        if own_process::rerun_with_env(&[
            ("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1"),
            ("EPICS_CAS_AUTO_BEACON_ADDR_LIST", "NO"),
        ]) {
            return;
        }
        let beacon_sink = UdpSocket::bind("127.0.0.1:0").unwrap();
        // SAFETY: before the memoized `addr_list::from_env` first reads it,
        // and before the server starts a thread.
        unsafe {
            own_process::set_in_own_process(
                "EPICS_CAS_BEACON_ADDR_LIST",
                beacon_sink.local_addr().unwrap().to_string(),
            )
        };
        let db = Arc::new(PvDatabase::new());
        epics_base_rs::runtime::task::block_on_sync(db.add_pv(PV, EpicsValue::Double(1.0)))
            .expect("no runtime on the test thread")
            .expect("add_pv");

        // The client comes as the beacon thread is about to be created, every
        // other thread started; `refuse` decides whether it is.
        let at = "CAS-beacon";
        for refuse in [true, false] {
            let sockets = BlockingRsrvSockets::bind(0, 0).expect("bind");
            let tcp = sockets.listeners[0].local_addr().unwrap();
            let responder = &sockets.responders[0].socket;
            let (udp, udp_socket) = (responder.local_addr().unwrap(), Arc::downgrade(responder));
            let mut client = None;
            let started = BlockingCaServing::serve_with(
                sockets,
                db.clone(),
                Arc::new(ServerStats::default()),
                &mut |name| {
                    if name != at {
                        return Ok(());
                    }
                    let mut c = TcpStream::connect(tcp).unwrap();
                    // absence-window: a held server sends nothing, so no reply
                    // can mark the end of the hold.
                    c.set_read_timeout(Some(Duration::from_millis(500)))
                        .unwrap();
                    let mut version = CaHeader::new(CA_PROTO_VERSION);
                    version.count = CA_MINOR_VERSION;
                    c.write_all(&version.to_bytes()).unwrap();
                    assert!(!echoes(&mut c), "served while {at} was not yet started");
                    // absence-window: as for the circuit above.
                    assert!(
                        !answers(udp, Duration::from_millis(500)),
                        "searched while {at} was not yet started"
                    );
                    c.set_read_timeout(Some(FACT_BUDGET)).unwrap();
                    // Sends nothing, so only the listener's close resets it.
                    let quiet = TcpStream::connect(tcp).unwrap();
                    quiet.set_read_timeout(Some(FACT_BUDGET)).unwrap();
                    client = Some((c, quiet));
                    if refuse {
                        Err(io::ErrorKind::OutOfMemory.into())
                    } else {
                        Ok(())
                    }
                },
            );
            let (mut c, mut quiet) = client.expect("the client connected");
            match started {
                Err(ServeError::Thread(name, _)) if refuse => {
                    assert_eq!(name, at);
                    assert_listener_closed(
                        &mut quiet,
                        &format!("{tcp} after the start failed at {at}"),
                    );
                    // A rebind of the number could lose it to another
                    // process; no serving path duplicates the descriptor.
                    assert!(
                        udp_socket.upgrade().is_none(),
                        "{udp} still open after the start failed at {at}"
                    );
                }
                Ok(serving) if !refuse => {
                    assert!(echoes(&mut c), "not served once every thread runs");
                    assert!(
                        answers(udp, FACT_BUDGET),
                        "not searched once every thread runs"
                    );
                    serving.shutdown();
                    serving.join().expect("the serving ends");
                }
                Ok(_) => panic!("{at} was refused, yet the start succeeded"),
                Err(e) => panic!("{at}: {e}"),
            }
        }
    }

    /// A stop wakes the accept loop of every interface, each back in
    /// `accept()` after serving a client.
    #[test]
    fn a_stop_wakes_the_accept_loop_of_every_interface() {
        use super::*;
        use crate::protocol::CaHeader;
        use fact_budget::FACT_BUDGET;
        use std::io::Read;
        use std::net::{TcpStream, UdpSocket};

        if own_process::rerun_with_env(&[
            ("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1 127.0.0.2"),
            ("EPICS_CAS_AUTO_BEACON_ADDR_LIST", "NO"),
        ]) {
            return;
        }
        let beacon_sink = UdpSocket::bind("127.0.0.1:0").unwrap();
        // SAFETY: before the memoized `addr_list::from_env` first reads it,
        // and before the server starts a thread.
        unsafe {
            own_process::set_in_own_process(
                "EPICS_CAS_BEACON_ADDR_LIST",
                beacon_sink.local_addr().unwrap().to_string(),
            )
        };
        let sockets = BlockingRsrvSockets::bind(0, 0).expect("bind both interfaces");
        let tcp: Vec<SocketAddr> = sockets
            .listeners
            .iter()
            .map(|l| l.local_addr().unwrap())
            .collect();
        assert_eq!(tcp.len(), 2, "two interfaces");
        let serving = BlockingCaServing::serve_with(
            sockets,
            Arc::new(PvDatabase::new()),
            Arc::new(ServerStats::default()),
            &mut |_| Ok(()),
        )
        .expect("serve");
        // A greeting is sent by a client thread its listener's loop accepted.
        let _clients: Vec<TcpStream> = tcp
            .iter()
            .map(|addr| {
                let mut c = TcpStream::connect(addr).unwrap();
                c.set_read_timeout(Some(FACT_BUDGET)).unwrap();
                c.read_exact(&mut [0u8; CaHeader::SIZE])
                    .unwrap_or_else(|e| panic!("{addr} not served: {e}"));
                c
            })
            .collect();

        let (done, ended) = std::sync::mpsc::channel();
        thread::spawn(move || {
            serving.shutdown();
            let _ = done.send(serving.join().is_ok());
        });
        assert_eq!(
            ended.recv_timeout(FACT_BUDGET),
            Ok(true),
            "an accept loop was left parked"
        );
    }

    /// A start that fails returns while clients fill the backlog of the
    /// listener it never accepted on.
    #[test]
    fn a_failed_start_returns_with_its_backlog_full() {
        use super::*;
        use std::net::{TcpStream, UdpSocket};
        use std::time::Duration;

        if own_process::rerun_with_env(&[
            ("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1"),
            ("EPICS_CAS_AUTO_BEACON_ADDR_LIST", "NO"),
        ]) {
            return;
        }
        let beacon_sink = UdpSocket::bind("127.0.0.1:0").unwrap();
        // SAFETY: before the memoized `addr_list::from_env` first reads it,
        // and before the server starts a thread.
        unsafe {
            own_process::set_in_own_process(
                "EPICS_CAS_BEACON_ADDR_LIST",
                beacon_sink.local_addr().unwrap().to_string(),
            )
        };
        let sockets = BlockingRsrvSockets::bind(0, 0).expect("bind");
        let tcp = sockets.listeners[0].local_addr().unwrap();
        // Up to the first connect the full backlog leaves unanswered.
        let waiting: Vec<TcpStream> = std::iter::from_fn(|| {
            // absence-window: a full backlog drops the SYN, so no reply can
            // mark it full.
            TcpStream::connect_timeout(&tcp, Duration::from_millis(200)).ok()
        })
        .take(4096)
        .collect();
        assert!(waiting.len() < 4096, "the backlog never filled");

        let (done, ended) = std::sync::mpsc::channel();
        thread::spawn(move || {
            let started = BlockingCaServing::serve_with(
                sockets,
                Arc::new(PvDatabase::new()),
                Arc::new(ServerStats::default()),
                &mut |name| match name {
                    "CAS-beacon" => Err(io::ErrorKind::OutOfMemory.into()),
                    _ => Ok(()),
                },
            );
            let _ = done.send(matches!(started, Err(ServeError::Thread("CAS-beacon", _))));
        });
        assert_eq!(
            ended.recv_timeout(fact_budget::FACT_BUDGET),
            Ok(true),
            "the failed start did not return ({} clients waiting)",
            waiting.len()
        );
    }

    /// A start that fails leaves `casr` with no server to report and the
    /// uptime unstarted, so a start that then succeeds counts from itself.
    #[test]
    fn a_failed_start_leaves_casr_and_the_uptime_untouched() {
        use super::*;
        use std::net::UdpSocket;

        if own_process::rerun_with_env(&[
            ("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1"),
            ("EPICS_CAS_AUTO_BEACON_ADDR_LIST", "NO"),
        ]) {
            return;
        }
        let beacon_sink = UdpSocket::bind("127.0.0.1:0").unwrap();
        // SAFETY: before the memoized `addr_list::from_env` first reads it,
        // and before the server starts a thread.
        unsafe {
            own_process::set_in_own_process(
                "EPICS_CAS_BEACON_ADDR_LIST",
                beacon_sink.local_addr().unwrap().to_string(),
            )
        };
        let db = Arc::new(PvDatabase::new());
        let stats = Arc::new(ServerStats::default());

        let refused = BlockingCaServing::serve_with(
            BlockingRsrvSockets::bind(0, 0).expect("bind"),
            db.clone(),
            stats.clone(),
            &mut |name| match name {
                "CAS-beacon" => Err(io::ErrorKind::OutOfMemory.into()),
                _ => Ok(()),
            },
        );
        assert!(matches!(refused, Err(ServeError::Thread("CAS-beacon", _))));
        assert_eq!(
            iocsh::casr_report_lines(1),
            Vec::<String>::new(),
            "casr reports a start that failed"
        );

        let failed_at = std::time::Instant::now();
        let serving = BlockingCaServing::serve(
            BlockingRsrvSockets::bind(0, 0).expect("bind"),
            db,
            stats.clone(),
        )
        .expect("the second start runs");
        assert!(
            stats.uptime() < failed_at.elapsed(),
            "uptime counts from the start that failed"
        );
        let port = serving.tcp_port().to_string();
        assert!(
            iocsh::casr_report_lines(1)
                .iter()
                .any(|l| l.contains(&port)),
            "casr does not report the start that runs"
        );
        serving.shutdown();
        serving.join().expect("the serving ends");
    }

    /// Each fixed thread states its class and carries its charge inside the
    /// body, released by the thread ending — the rule
    /// `every_thread_here_is_charged_to_the_process_account` pins for the
    /// entry point, here for the threads it no longer starts itself.
    #[test]
    fn every_serving_thread_is_classed_and_charged() {
        let prod = production(include_str!("blocking_serving.rs"), Comments::Strip);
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
