//! Which of the two native drivers an image runs, chosen once.
//!
//! [`blocking`](super::blocking) and [`reactor`](super::reactor) expose the
//! same runtime surface with the same signatures — every method on
//! [`PvaServerDriver`] is a one-line forward on both — and differ only in what
//! a connection costs. The blocking driver takes a thread per connection
//! (1,589,554 B measured on `armv7-rtems-eabihf`); the reactor driver takes
//! none, and its test `the_thread_count_does_not_grow_with_the_client_count`
//! measures 0 added threads for 8 concurrent clients where the blocking
//! driver adds 24.
//!
//! Two identical surfaces are a trait, not a `match` at every call site: with
//! `from_listeners` returning `Arc<dyn PvaServerDriver>` the choice is made in one
//! place and nothing downstream can tell — or come to depend on — which it
//! got. That matters more than the line count, because the consumer is a
//! target IOC whose accept thread, status PV and shutdown path would
//! otherwise each carry their own copy of the fork.
//!
//! # The default is the driver the measurement chose
//!
//! [`DriverKind::Reactor`], on the bring-up box's numbers. One tree, two
//! `armv7-rtems-eabihf` images differing only in the baked boot line: a
//! connection costs 38,483 B of target heap on the reactor driver against
//! 1,559,487 B on the blocking one, whose pooled worker set keeps its
//! high-water stacks — of the 36.5 MB that 24 concurrent connections added,
//! the blocking driver still held 36.5 MB two minutes after the last one
//! closed, the reactor driver 18.3 KB. Thirty serialised connect-and-get
//! round-trips are a wash (0.97 s against 1.00 s), and under 24 simultaneous
//! connections the median time to the server's unprompted
//! CONNECTION_VALIDATION is 81 ms against 131 ms. Neither refused a
//! connection.
//!
//! Whole-burst wall clocks are deliberately not quoted. qemu's SLIRP
//! `hostfwd` drops about one connection in a few dozen under a concurrent
//! burst — the host `connect` succeeds against qemu's own listener while
//! nothing reaches the guest, so the target never accepts it, never counts it
//! in `PVA_CONN_CNT` and never logs it — and `pvxget` absorbs that as a 6 s or
//! 16 s retry. A burst time measured through that rig is the emulator's
//! number, not the driver's; the figures above are per-connection, over the
//! connections the target actually accepted.
//!
//! `EPICS_PVA_RS_DRIVER=blocking` selects the other; the `_RS_` in the name is
//! this workspace's mark for a variable C EPICS does not have
//! (`EPICS_CA_RS_CHAOS`, `EPICS_BASE_RS_MACRO_ENV_TEST`).
//!
//! An unreadable value is refused rather than defaulted. The reason is the
//! shape of the mistake: `EPICS_PVA_RS_DRIVER=blockign` on a boot command line
//! would otherwise boot the reactor driver and say nothing, and the operator
//! would be reading thread counts from the driver they thought they had turned
//! off. Case is not that mistake and is accepted.
//!
//! # This is also what gates `kqueue`
//!
//! [`ReactorPvaServer`] is the only production constructor of a
//! [`Poller`](epics_base_rs::runtime::readiness::Poller), and the poller is
//! what picks `kqueue` on RTEMS. A stock image therefore now runs that backend
//! on the target, and `EPICS_PVA_RS_DRIVER=blocking` is also the switch that
//! takes it back out.

use std::io;
use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::runtime::task::Reactor;

use super::blocking::BlockingPvaServer;
use super::config::PvaServerConfig;
use super::peers::PeerRegistry;
#[cfg(unix)]
use super::reactor::ReactorPvaServer;
use super::search::Claims;
use super::serv_iface::ServListeners;
use super::shared_pv::SharedSource;
use super::source::DynSource;

pub use super::beacon::BeaconSender;

/// The environment variable [`DriverKind::from_env`] reads.
pub const DRIVER_ENV: &str = "EPICS_PVA_RS_DRIVER";

/// The runtime surface both native drivers implement.
///
/// `bind` is absent on purpose: it is generic over the address and returns
/// `Self`, neither of which an object-safe trait can carry, and it is the one
/// call that has to know which driver it is building. `from_listeners` is
/// that call.
pub trait PvaServerDriver: Send + Sync {
    /// The actual bound address — the value to use when the configured port
    /// was 0.
    fn local_addr(&self) -> io::Result<SocketAddr>;

    /// The bound TCP port, answerable without touching the socket.
    fn tcp_port(&self) -> u16;

    /// The server GUID, stamped at `bind`.
    fn guid(&self) -> [u8; 12];

    /// Connections currently being served.
    fn active_connections(&self) -> usize;

    /// Run the accept loop on the calling thread until [`shutdown`](Self::shutdown).
    /// `started` runs once every listener's accept thread exists, and the
    /// listeners accept only if it returns `true`; an `Err` is a thread that
    /// could not be created, and then no listener has accepted.
    fn serve(&self, reactor: &Reactor, started: Box<dyn FnOnce() -> bool + '_>) -> io::Result<()>;

    /// `reactor` bound to this server's own executor, where its connection
    /// work runs and what its SEARCHes leave runs with it.
    fn bound_reactor(&self, reactor: &Reactor) -> Reactor;

    /// Stop the accept loop and the search answers, and end every live
    /// connection. The server's ports are free on return.
    fn shutdown(&self);

    /// The live connections `pvxsr` reports.
    fn peers(&self) -> &Arc<PeerRegistry>;

    /// The source served, `__server` composed in, whose entries `pvxsr`
    /// lists.
    fn source(&self) -> &DynSource;

    /// The `__builtin` store: pvxs's `Server::addPV` / `removePV`.
    fn builtin(&self) -> &Arc<SharedSource>;

    /// This server's beacons, the auto destinations on the search port
    /// `udp_port`; run them on a thread of their own.
    fn beacon_sender(&self, udp_port: u16) -> io::Result<BeaconSender>;
}

impl PvaServerDriver for BlockingPvaServer {
    fn local_addr(&self) -> io::Result<SocketAddr> {
        BlockingPvaServer::local_addr(self)
    }

    fn tcp_port(&self) -> u16 {
        BlockingPvaServer::tcp_port(self)
    }

    fn guid(&self) -> [u8; 12] {
        BlockingPvaServer::guid(self)
    }

    fn active_connections(&self) -> usize {
        BlockingPvaServer::active_connections(self)
    }

    fn serve(&self, reactor: &Reactor, started: Box<dyn FnOnce() -> bool + '_>) -> io::Result<()> {
        BlockingPvaServer::serve(self, reactor, started)
    }

    fn bound_reactor(&self, reactor: &Reactor) -> Reactor {
        BlockingPvaServer::conn_reactor(self, reactor)
    }

    fn shutdown(&self) {
        BlockingPvaServer::shutdown(self)
    }

    fn peers(&self) -> &Arc<PeerRegistry> {
        BlockingPvaServer::peers(self)
    }

    fn source(&self) -> &DynSource {
        BlockingPvaServer::source(self)
    }

    fn builtin(&self) -> &Arc<SharedSource> {
        BlockingPvaServer::builtin(self)
    }

    fn beacon_sender(&self, udp_port: u16) -> io::Result<BeaconSender> {
        BlockingPvaServer::beacon_sender(self, udp_port)
    }
}

#[cfg(unix)]
impl PvaServerDriver for ReactorPvaServer {
    fn local_addr(&self) -> io::Result<SocketAddr> {
        ReactorPvaServer::local_addr(self)
    }

    fn tcp_port(&self) -> u16 {
        ReactorPvaServer::tcp_port(self)
    }

    fn guid(&self) -> [u8; 12] {
        ReactorPvaServer::guid(self)
    }

    fn active_connections(&self) -> usize {
        ReactorPvaServer::active_connections(self)
    }

    fn serve(&self, reactor: &Reactor, started: Box<dyn FnOnce() -> bool + '_>) -> io::Result<()> {
        ReactorPvaServer::serve(self, reactor, started)
    }

    fn bound_reactor(&self, reactor: &Reactor) -> Reactor {
        ReactorPvaServer::conn_reactor(self, reactor)
    }

    fn shutdown(&self) {
        ReactorPvaServer::shutdown(self)
    }

    fn peers(&self) -> &Arc<PeerRegistry> {
        ReactorPvaServer::peers(self)
    }

    fn source(&self) -> &DynSource {
        ReactorPvaServer::source(self)
    }

    fn builtin(&self) -> &Arc<SharedSource> {
        ReactorPvaServer::builtin(self)
    }

    fn beacon_sender(&self, udp_port: u16) -> io::Result<BeaconSender> {
        ReactorPvaServer::beacon_sender(self, udp_port)
    }
}

/// Which driver to build.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum DriverKind {
    /// One thread per connection. The only driver where the readiness layer
    /// does not build (Windows), and so the default there.
    #[cfg_attr(not(unix), default)]
    Blocking,
    /// One readiness poller for all connections. The default; see the module
    /// doc for the measurement that chose it.
    #[cfg(unix)]
    #[default]
    Reactor,
}

/// The names [`DriverKind::parse`] accepts, for its error message.
#[cfg(unix)]
const ACCEPTED: &str = "`blocking` or `reactor`";
#[cfg(not(unix))]
const ACCEPTED: &str = "`blocking` (the `reactor` driver is unix-only)";

impl DriverKind {
    /// Read [`DRIVER_ENV`].
    ///
    /// `Err` carries the operator-facing message; the caller decides whether a
    /// bad value is fatal, and in an IOC it is.
    pub fn from_env() -> Result<Self, String> {
        Self::parse(std::env::var(DRIVER_ENV).ok().as_deref())
    }

    /// [`from_env`](Self::from_env) without the environment, so the rule is
    /// testable without a process-global write.
    pub fn parse(raw: Option<&str>) -> Result<Self, String> {
        let Some(raw) = raw else {
            return Ok(Self::default());
        };
        match raw.trim().to_ascii_lowercase().as_str() {
            // Unset and set-to-empty mean the same thing: an unset variable on
            // a boot command line is often written as the empty assignment.
            "" => Ok(Self::default()),
            "blocking" => Ok(Self::Blocking),
            #[cfg(unix)]
            "reactor" => Ok(Self::Reactor),
            other => Err(format!("{DRIVER_ENV}={other}: expected {ACCEPTED}")),
        }
    }

    /// The name this kind answers to, for a startup line.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Blocking => "blocking",
            #[cfg(unix)]
            Self::Reactor => "reactor",
        }
    }
}

/// The selected driver serving `source` on `listeners`, bound already, and
/// the SEARCH claims its connections answer through, for its UDP responder.
pub(crate) fn from_listeners(
    kind: DriverKind,
    listeners: ServListeners,
    source: DynSource,
    builtin: Arc<SharedSource>,
    config: PvaServerConfig,
) -> io::Result<(Arc<dyn PvaServerDriver>, Arc<Claims>)> {
    Ok(match kind {
        DriverKind::Blocking => {
            let server = BlockingPvaServer::from_listeners(listeners, source, builtin, config)?;
            let claims = server.claims().clone();
            (Arc::new(server), claims)
        }
        #[cfg(unix)]
        DriverKind::Reactor => {
            let server = ReactorPvaServer::from_listeners(listeners, source, builtin, config)?;
            let claims = server.claims().clone();
            (Arc::new(server), claims)
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server_native::blocking::tests::{isolated_config, test_source};
    use std::net::{IpAddr, Ipv4Addr};

    #[cfg(unix)]
    #[test]
    fn an_unset_variable_selects_the_measured_driver() {
        assert_eq!(DriverKind::parse(None), Ok(DriverKind::Reactor));
        assert_eq!(DriverKind::parse(Some("")), Ok(DriverKind::Reactor));
        assert_eq!(DriverKind::parse(Some("   ")), Ok(DriverKind::Reactor));
    }

    /// Where the readiness layer does not build, the name of the driver that
    /// needs it is refused like any other unknown name — not defaulted.
    #[cfg(not(unix))]
    #[test]
    fn without_a_readiness_layer_the_blocking_driver_is_the_only_one() {
        assert_eq!(DriverKind::parse(None), Ok(DriverKind::Blocking));
        assert_eq!(DriverKind::parse(Some("")), Ok(DriverKind::Blocking));
        let err = DriverKind::parse(Some("reactor")).expect_err("reactor is refused");
        assert!(err.contains(DRIVER_ENV) && err.contains("reactor"), "{err}");
    }

    #[test]
    fn both_names_are_accepted_in_any_case() {
        #[cfg(unix)]
        for raw in ["reactor", "Reactor", "  REACTOR  "] {
            assert_eq!(
                DriverKind::parse(Some(raw)),
                Ok(DriverKind::Reactor),
                "{raw}"
            );
        }
        for raw in ["blocking", "Blocking", " BLOCKING "] {
            assert_eq!(
                DriverKind::parse(Some(raw)),
                Ok(DriverKind::Blocking),
                "{raw}"
            );
        }
    }

    /// A typo must not boot the other driver in silence — that is the whole
    /// reason this returns a `Result`.
    #[test]
    fn an_unreadable_value_is_refused_rather_than_defaulted() {
        let err = DriverKind::parse(Some("reactr")).expect_err("a typo is refused");
        assert!(err.contains(DRIVER_ENV), "{err}");
        assert!(
            err.contains("reactr"),
            "the message quotes what was set: {err}"
        );
        assert!(err.contains("blocking") && err.contains("reactor"), "{err}");
    }

    /// The point of the trait: one call site builds either driver and the
    /// caller holds one type.
    #[test]
    fn the_factory_builds_either_driver_behind_one_handle() {
        #[cfg(unix)]
        let kinds = [DriverKind::Blocking, DriverKind::Reactor];
        #[cfg(not(unix))]
        let kinds = [DriverKind::Blocking];
        for kind in kinds {
            let mut config = isolated_config();
            let listeners = ServListeners::bind(
                SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), 0),
                &mut config,
            )
            .expect("bind the listeners");
            let builtin = Arc::new(SharedSource::new());
            let (server, _) = from_listeners(kind, listeners, test_source(), builtin, config)
                .unwrap_or_else(|e| panic!("{kind:?} binds: {e}"));
            assert_ne!(server.tcp_port(), 0, "{kind:?} reports its bound port");
            assert_eq!(
                server.local_addr().expect("local_addr").port(),
                server.tcp_port(),
                "{kind:?} agrees with its own socket"
            );
            assert_eq!(server.active_connections(), 0, "{kind:?} starts idle");
            assert_ne!(server.guid(), [0u8; 12], "{kind:?} stamps a GUID");
            server.shutdown();
        }
    }
}
