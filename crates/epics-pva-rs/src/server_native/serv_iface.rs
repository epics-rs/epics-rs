//! The server's TCP listener set, pvxs `ServIface` (`serverconn.cpp:405-466`,
//! `server.cpp:407-487`): one listener per expanded interface, bound with
//! std sockets so every driver — tokio, blocking, reactor — binds the same set.

use std::io;
use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr, TcpListener, TcpStream, ToSocketAddrs};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, OnceLock};
use std::time::Duration;

use epics_libcom_rs::runtime::socket::{AcceptWaker, server_listener};
use tracing::{debug, error, warn};

use super::config::PvaServerConfig;
use super::search_engine::ServerInterfaces;
use crate::config::Endpoint;
use crate::config::env::sock_addr_text;
use crate::error::{PvaError, PvaResult};
use crate::pvxs_log::{self, Level, TCP_SETUP};
use crate::sock_attach::can_ipv6;
use crate::udp_collector::SearchStop;

/// Resolve the TCP listener bind addresses from the server interface
/// list.
///
/// `EPICS_PVAS_INTF_ADDR_LIST` (`interfaces`) is the address set the
/// server binds to; when empty it falls back to `default`, which pvxs
/// does not have: its empty list is `0.0.0.0` (`config.cpp:166-168`).
/// One listener is bound per specific address, in list order, so each
/// interface is constrained at the kernel. A listed entry with no port
/// takes `default`'s, the server's resolved TCP port, as pvxs writes it into
/// every interface string (`config.cpp:166-168`), so an entry that names that
/// port is the same one. A multicast entry is a
/// search group, never a TCP listener (`server.cpp:413-418`). Any wildcard
/// entry, of either family, becomes the wildcard listeners after the
/// specific ones, on port 0 whatever port the entry named
/// (`server.cpp:441-458`): with `can_ipv6`, `[::]` alone on Linux, whose
/// dual-stack socket would collide with a `0.0.0.0` one, and elsewhere
/// `0.0.0.0` then `[::]`, the order Darwin requires; without it `0.0.0.0`.
/// With a specific listener already on that port the wildcard fails to
/// bind, and pvxs fails the same way.
pub(crate) fn tcp_bind_addresses(
    interfaces: &[SocketAddr],
    default: SocketAddr,
    can_ipv6: bool,
) -> Vec<SocketAddr> {
    let mut addrs: Vec<SocketAddr> = interfaces
        .iter()
        .filter(|a| !a.ip().is_multicast() && !a.ip().is_unspecified())
        .map(|a| match a.port() {
            0 => with_port(*a, default.port()),
            _ => *a,
        })
        .collect();
    let mut seen = std::collections::HashSet::new();
    addrs.retain(|a| seen.insert(*a));
    let bind_any = match interfaces {
        [] => default.ip().is_unspecified(),
        _ => interfaces.iter().any(|a| a.ip().is_unspecified()),
    };
    if bind_any {
        let v4 = SocketAddr::from((Ipv4Addr::UNSPECIFIED, 0));
        let v6 = SocketAddr::from((Ipv6Addr::UNSPECIFIED, 0));
        match (can_ipv6, cfg!(target_os = "linux")) {
            (true, true) => addrs.push(v6),
            (true, false) => addrs.extend([v4, v6]),
            (false, _) => addrs.push(v4),
        }
    }
    if addrs.is_empty() {
        addrs.push(with_port(default, 0));
    }
    addrs
}

/// `addr` on `port`, still on the interface its scope names.
fn with_port(mut addr: SocketAddr, port: u16) -> SocketAddr {
    addr.set_port(port);
    addr
}

/// The addresses a server asks to listen on, by which every driver binds and
/// [`PvaServerConfig::tcp_listeners`] answers.
pub(crate) struct TcpRequests {
    /// A port of 0 is the one the first listener takes.
    plain: Vec<SocketAddr>,
    port: u16,
    tls_port: Option<u16>,
    opened_to_all_by: Vec<Endpoint>,
}

impl TcpRequests {
    /// `interfaces` expanded already; `default` is the listener when there
    /// are none, and its port the one an interface without a port takes.
    /// `tls_port` is `None` without TLS.
    pub(crate) fn new(
        interfaces: &ServerInterfaces,
        default: SocketAddr,
        tls_port: Option<u16>,
    ) -> Self {
        Self {
            plain: tcp_bind_addresses(&interfaces.listeners, default, can_ipv6()),
            port: default.port(),
            tls_port,
            opened_to_all_by: interfaces.opened_to_all_by.clone(),
        }
    }

    pub(crate) fn addresses(&self) -> Vec<SocketAddr> {
        let mut addrs = asked(&self.plain, self.port);
        if let Some(tls_port) = self.tls_port {
            addrs.extend(tls_addresses(&addrs, tls_port));
        }
        addrs
    }

    /// The plaintext listeners, the first one's port being the server's, and
    /// what [`bind_tls`] gives for them.
    pub(crate) fn bind(self) -> PvaResult<(Vec<TcpListener>, Option<(Vec<TcpListener>, u16)>)> {
        // First, as it is also why a start may fail.
        for group in &self.opened_to_all_by {
            pvxs_log::log(
                TCP_SETUP,
                Level::Warn,
                format_args!(
                    "No interface holds {}, given for the group {}: the server is to listen on every \
                     interface",
                    group.iface.as_deref().unwrap_or_default(),
                    sock_addr_text(group.addr)
                ),
            );
        }
        let (plain, _) = bind_serv_ifaces(self.plain.iter().copied(), self.port)?;
        let bound = std::iter::zip(&self.plain, &plain)
            .map(|(&addr, listener)| Ok(with_port(addr, listener.local_addr()?.port())))
            .collect::<io::Result<Vec<_>>>()?;
        let tls = self
            .tls_port
            .map(|port| bind_tls(&bound, port))
            .transpose()?;
        Ok((plain, tls))
    }
}

/// Where a server listens for TLS beside its plaintext listeners on `plain`:
/// each interface once, but none whose plaintext listener has `port`, as that
/// one serves TLS too.
fn tls_addresses(plain: &[SocketAddr], port: u16) -> Vec<SocketAddr> {
    let mut addrs = Vec::new();
    for &addr in plain {
        let addr = with_port(addr, port);
        let served = port != 0 && plain.contains(&addr);
        if !served && !addrs.contains(&addr) {
            addrs.push(addr);
        }
    }
    addrs
}

/// The listeners a server needs beside its plaintext ones on `plain` to serve
/// TLS on one port of every interface, and that port: `port`, or if one of
/// them cannot have it a free one for all.
///
/// deliberate deviation: pvxs lets no listener serve both, so a `port` that
/// one of its plaintext listeners has makes it fall back or fail
/// (`server.cpp:580-594`, `tls` `b3a10bf0`), as does one taken on a later
/// interface.
pub(crate) fn bind_tls(plain: &[SocketAddr], port: u16) -> PvaResult<(Vec<TcpListener>, u16)> {
    if port != 0 {
        let asked = tls_addresses(plain, port).into_iter();
        match asked.map(server_listener).collect::<io::Result<_>>() {
            Ok(listeners) => return Ok((listeners, port)),
            Err(e) => pvxs_log::log(
                TCP_SETUP,
                Level::Debug,
                format_args!(
                    "TLS port {port} in use or not permitted: {}",
                    epics_base_rs::net::sock_err_string(&e)
                ),
            ),
        }
    }
    let (listeners, free) = bind_serv_ifaces(tls_addresses(plain, 0), 0)?;
    if port != 0 {
        pvxs_log::log(
            TCP_SETUP,
            Level::Warn,
            format_args!(
                "Server unable to bind port {port}, falling back to {}",
                listeners[0].local_addr()?
            ),
        );
    }
    Ok((listeners, free))
}

fn asked(addrs: &[SocketAddr], port: u16) -> Vec<SocketAddr> {
    let port = match addrs.first() {
        Some(first) if first.port() != 0 => first.port(),
        _ => port,
    };
    addrs
        .iter()
        .map(|&addr| match addr.port() {
            0 => with_port(addr, port),
            _ => addr,
        })
        .collect()
}

/// Bind one listener per address, pvxs `server.cpp:476-486`: an address
/// keeps its own port and only a 0 takes `port`, which becomes the first
/// listener's bound port. Returns the listeners and that port.
///
/// deliberate deviation: when every requested port is 0, a held number
/// (`port_held`) on a later interface releases the whole set and binds it
/// again on a fresh ephemeral number. pvxs binds interface 1 on 0 and the
/// rest on that number (`server.cpp:476-486`), so a number the kernel handed
/// out but another socket already holds on a later address fails the start;
/// with nothing asked for there is nothing to refuse. A non-zero request, any
/// other error, or a collision with an address of the set itself (a
/// duplicate, or on Linux a wildcard beside a specific entry) behaves as
/// pvxs: it fails. Windows and Darwin bind a wildcard beside a specific
/// entry, as pvxs does there.
pub(crate) fn bind_serv_ifaces(
    addrs: impl IntoIterator<Item = SocketAddr>,
    port: u16,
) -> PvaResult<(Vec<TcpListener>, u16)> {
    bind_serv_ifaces_with(addrs, port, &mut |_| {})
}

/// [`bind_serv_ifaces`], calling `after_first` with the number the first
/// interface bound before the others try it.
pub(crate) fn bind_serv_ifaces_with(
    addrs: impl IntoIterator<Item = SocketAddr>,
    port: u16,
    after_first: &mut dyn FnMut(u16),
) -> PvaResult<(Vec<TcpListener>, u16)> {
    const EPHEMERAL_TRIES: usize = 16;
    let addrs: Vec<SocketAddr> = addrs.into_iter().collect();
    let all_ephemeral = port == 0 && addrs.iter().all(|a| a.port() == 0);
    let mut tries = 1;
    loop {
        match bind_serv_ifaces_once(&addrs, port, after_first) {
            Err((at, PvaError::Io(e)))
                if all_ephemeral
                    && epics_base_rs::net::port_held(&e)
                    && tries < EPHEMERAL_TRIES
                    && !addrs[..at].iter().any(|a| addresses_overlap(a, &addrs[at])) =>
            {
                warn!("ephemeral server port is held on a later interface; choosing another");
                tries += 1;
            }
            Err((_, e)) => return Err(e),
            Ok(bound) => return Ok(bound),
        }
    }
}

/// Whether a socket on `a` and one on `b`, on one port, cannot both listen:
/// the same address, or either one a wildcard.
fn addresses_overlap(a: &SocketAddr, b: &SocketAddr) -> bool {
    with_port(*a, 0) == with_port(*b, 0) || a.ip().is_unspecified() || b.ip().is_unspecified()
}

/// One pass over the set; on failure, the index of the address that failed.
fn bind_serv_ifaces_once(
    addrs: &[SocketAddr],
    mut port: u16,
    after_first: &mut dyn FnMut(u16),
) -> Result<(Vec<TcpListener>, u16), (usize, PvaError)> {
    let mut listeners = Vec::new();
    for (at, &(mut addr)) in addrs.iter().enumerate() {
        if addr.port() == 0 {
            addr.set_port(port);
        }
        let first = listeners.is_empty();
        let (listener, bound) = bind_serv_iface(addr, first).map_err(|e| (at, e))?;
        if first {
            port = bound;
            after_first(port);
        }
        listeners.push(listener);
    }
    Ok((listeners, port))
}

/// Bind one server interface as pvxs `ServIface::ServIface` does
/// (`serverconn.cpp:405-466`): with `fallback` (the first interface), a taken
/// or forbidden port falls back once to an OS-picked one; a bind that is not
/// recovered logs pvxs's ERR line before failing.
fn bind_serv_iface(addr: SocketAddr, mut fallback: bool) -> PvaResult<(TcpListener, u16)> {
    let mut bind_addr = addr;
    loop {
        match server_listener(bind_addr) {
            Ok(listener) => {
                // On RTEMS `bind` succeeds and `local_addr` fails (libc omits
                // the BSD `sin_len` byte); the two must stay distinguishable.
                let name = listener.local_addr().map_err(|e| {
                    io::Error::new(
                        e.kind(),
                        format!("bind() succeeded; local_addr() on the listener failed: {e}"),
                    )
                })?;
                if addr.port() != 0 && name.port() != addr.port() {
                    pvxs_log::log(
                        TCP_SETUP,
                        Level::Warn,
                        format_args!(
                            "Server unable to bind port {}, falling back to {name}",
                            addr.port()
                        ),
                    );
                }
                return Ok((listener, name.port()));
            }
            Err(e) if fallback && epics_base_rs::net::bind_falls_back(&e) => {
                pvxs_log::log(
                    TCP_SETUP,
                    Level::Debug,
                    format_args!(
                        "Address {} in use or not permitted: {}",
                        crate::config::env::sock_addr_text(bind_addr),
                        epics_base_rs::net::sock_err_string(&e)
                    ),
                );
                bind_addr.set_port(0);
                fallback = false;
            }
            Err(e) => {
                // pvxs's suffix tracks the flag, so an interface bound
                // without a fallback says "after fallback" too.
                pvxs_log::log(
                    TCP_SETUP,
                    Level::Err,
                    format_args!(
                        "Bind to {} fails{} with {}",
                        crate::config::env::sock_addr_text(bind_addr),
                        if fallback { "" } else { " after fallback" },
                        e.raw_os_error().unwrap_or(0)
                    ),
                );
                return Err(PvaError::Io(e));
            }
        }
    }
}

/// [`ServeGate`]'s states: not started, serving, and stopped for good.
const IDLE: u8 = 0;
const SERVING: u8 = 1;
const STOPPED: u8 = 2;

/// Whether a server's listeners, search answers and beacons are open: the one
/// state its start and its stop both move, so whichever comes first decides
/// and a stopped server opens nothing. pvxs instead ignores a stop that finds
/// the server not yet `Running` (`server.cpp:619`).
pub(crate) struct ServeGate {
    state: Mutex<Gate>,
    changed: Condvar,
}

struct Gate {
    phase: u8,
    /// The server's search sockets; empty once stopped.
    searches: Vec<SearchStop>,
}

impl Gate {
    fn stop(&mut self) {
        self.phase = STOPPED;
        self.searches.clear();
    }
}

impl ServeGate {
    fn new() -> Self {
        Self {
            state: Mutex::new(Gate {
                phase: IDLE,
                searches: Vec::new(),
            }),
            changed: Condvar::new(),
        }
    }

    fn state(&self) -> MutexGuard<'_, Gate> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Serve, unless a stop came first; whether the server serves.
    pub(crate) fn open(&self) -> bool {
        let mut state = self.state();
        if state.phase == IDLE {
            state.phase = SERVING;
            self.changed.notify_all();
        }
        state.phase == SERVING
    }

    /// Stop a search listener with this server, at once if it has stopped.
    pub(crate) fn hold(&self, search: SearchStop) {
        let mut state = self.state();
        if state.phase != STOPPED {
            state.searches.push(search);
        }
    }

    /// A start that cannot finish: stopped for good, unless it opened. Never
    /// needs a wake, as no accept runs before [`Self::open`].
    pub(crate) fn fail(&self) {
        let mut state = self.state();
        if state.phase == IDLE {
            state.stop();
            self.changed.notify_all();
        }
    }

    /// Stopped for good, with the search ports free. Only
    /// [`ServListeners::stop`] calls it, which closes the TCP ports too.
    fn close(&self) {
        self.state().stop();
        self.changed.notify_all();
    }

    /// Until the start or a stop decides; whether the server serves.
    pub(crate) fn wait(&self) -> bool {
        let state = self.changed.wait_while(self.state(), |s| s.phase == IDLE);
        state.unwrap_or_else(|e| e.into_inner()).phase == SERVING
    }

    /// Sleep `period` or until stopped; `true` once stopped.
    pub(crate) fn sleep(&self, period: Duration) -> bool {
        let state = self
            .changed
            .wait_timeout_while(self.state(), period, |s| s.phase != STOPPED);
        state.unwrap_or_else(|e| e.into_inner()).0.phase == STOPPED
    }

    pub(crate) fn serving(&self) -> bool {
        self.state().phase == SERVING
    }

    pub(crate) fn stopped(&self) -> bool {
        self.state().phase == STOPPED
    }
}

/// How long a stop waits for a parked accept to give its listener up.
const CLOSE_WAIT: Duration = Duration::from_secs(5);

/// A bound listener that a stop closes wherever its accept loop is.
pub(crate) struct ServListener {
    addr: SocketAddr,
    /// Opened with the listener, so a stop needs no descriptor to wake a
    /// parked accept.
    waker: AcceptWaker,
    state: Mutex<Listening>,
    closed: Condvar,
}

enum Listening {
    Idle(TcpListener),
    /// [`ServListener::accept`] has the listener.
    Accepting,
    /// It has the listener, and closes it when it returns.
    Closing,
    Closed,
}

impl ServListener {
    fn new(listener: TcpListener) -> io::Result<Self> {
        let addr = listener.local_addr()?;
        Ok(Self {
            addr,
            waker: AcceptWaker::new(addr)?,
            state: Mutex::new(Listening::Idle(listener)),
            closed: Condvar::new(),
        })
    }

    fn state(&self) -> MutexGuard<'_, Listening> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// The next connection, or `None` once stopped. One thread accepts.
    pub(crate) fn accept(&self) -> Option<io::Result<TcpStream>> {
        let listener = {
            let mut state = self.state();
            match std::mem::replace(&mut *state, Listening::Accepting) {
                Listening::Idle(listener) => listener,
                stopped => {
                    *state = stopped;
                    return None;
                }
            }
        };
        let accepted = listener.accept();
        let mut state = self.state();
        if matches!(*state, Listening::Accepting) {
            *state = Listening::Idle(listener);
            return Some(accepted.map(|(stream, _)| stream));
        }
        drop(listener);
        *state = Listening::Closed;
        self.closed.notify_all();
        None
    }

    /// Close the listener, or have the accept that has it do so. The dial
    /// that wakes the accept never waits: one that meets a full backlog
    /// finds an accept that is not parked.
    fn close(&self) {
        let mut state = self.state();
        match *state {
            Listening::Idle(_) => *state = Listening::Closed,
            Listening::Accepting => {
                *state = Listening::Closing;
                if let Err(e) = self.waker.wake() {
                    debug!(addr = ?self.addr, "PVA accept not woken: {e}");
                }
            }
            Listening::Closing | Listening::Closed => {}
        }
    }

    /// Wait for the accept that [`Self::close`] woke. It is bounded, as a
    /// host firewall may drop the dial.
    fn wait_closed(&self) {
        let waited = self
            .closed
            .wait_timeout_while(self.state(), CLOSE_WAIT, |s| {
                matches!(s, Listening::Closing)
            });
        if waited.unwrap_or_else(|e| e.into_inner()).1.timed_out() {
            error!(addr = ?self.addr, "PVA listener still open: its accept was not woken");
        }
    }
}

/// A driver's bound listeners, one accept loop each, as rsrv runs one
/// `CAS-TCP` per interface.
pub(crate) struct ServListeners {
    listeners: Vec<ServListener>,
    port: u16,
    gate: Arc<ServeGate>,
    /// [`Self::serve`] is refused the further accept thread at this index.
    #[cfg(test)]
    pub(crate) refuse_thread: Option<usize>,
}

impl ServListeners {
    /// The listeners for `config`'s expanded interface list; `default` is
    /// the listener when that list is empty and the port an entry without
    /// one takes, the tokio runtime's `bind_ip` and `tcp_port`. `config` is
    /// left as these plain listeners serve it.
    pub(crate) fn bind(
        default: impl ToSocketAddrs,
        config: &mut PvaServerConfig,
    ) -> io::Result<Self> {
        config.settle_without_tls()?;
        let default = default
            .to_socket_addrs()?
            .next()
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "no bind address"))?;
        let interfaces = ServerInterfaces::resolve(
            &config.interfaces,
            &config.beacon_destinations,
            config.auto_beacon,
        )?;
        let (listeners, _) = TcpRequests::new(&interfaces, default, None)
            .bind()
            .map_err(|e| match e {
                PvaError::Io(e) => e,
                e => io::Error::other(e),
            })?;
        let port = listeners[0].local_addr()?.port();
        Ok(Self {
            listeners: listeners
                .into_iter()
                .map(ServListener::new)
                .collect::<io::Result<_>>()?,
            port,
            gate: Arc::new(ServeGate::new()),
            #[cfg(test)]
            refuse_thread: None,
        })
    }

    /// The port every listener without an explicit one bound.
    pub(crate) fn port(&self) -> u16 {
        self.port
    }

    /// The state that opens and stops these listeners, the server's search
    /// answers and its beacons.
    pub(crate) fn gate(&self) -> &Arc<ServeGate> {
        &self.gate
    }

    /// The connections accepted from now on have a send buffer of this size.
    #[cfg(test)]
    pub(crate) fn set_send_buffer_size(&self, size: usize) {
        for listener in &self.listeners {
            let Listening::Idle(listener) = &*listener.state() else {
                panic!("already served");
            };
            socket2::SockRef::from(listener)
                .set_send_buffer_size(size)
                .expect("SO_SNDBUF");
        }
    }

    /// The first listener's address.
    pub(crate) fn local_addr(&self) -> SocketAddr {
        self.listeners[0].addr
    }

    /// Run `accept` on every listener until each returns: the first on the
    /// calling thread, each further one on a thread of its own. `started`
    /// runs once every thread exists, and the listeners accept only if it
    /// returns `true` and [`ServeGate::open`] then finds no stop. A thread
    /// that cannot be created is the `Err`, and then no listener has
    /// accepted: pvxs's `Server` throws on a listener it cannot set up
    /// (`serverconn.cpp:426-449`). `accept` returns once
    /// [`ServListener::accept`] gives `None`.
    pub(crate) fn serve(
        &self,
        accept: impl Fn(&ServListener) + Sync,
        started: impl FnOnce() -> bool,
    ) -> io::Result<()> {
        use epics_base_rs::runtime::task::{StackSizeClass, spawn_dedicated_thread_scoped};
        let (first, rest) = self.listeners.split_first().expect("bind leaves one");
        let all_created = OnceLock::new();
        std::thread::scope(|scope| {
            for (thread, listener) in rest.iter().enumerate() {
                let (accept, all_created) = (&accept, &all_created);
                let spawned = match self.refusal(thread) {
                    Some(refused) => Err(refused),
                    None => spawn_dedicated_thread_scoped(
                        scope,
                        "PVAS-TCP".to_string(),
                        super::blocking::PVA_SERVER_PRIORITY,
                        StackSizeClass::Medium,
                        move || {
                            if *all_created.wait() {
                                accept(listener);
                            }
                        },
                    )
                    .map(drop),
                };
                if let Err(e) = spawned {
                    error!(addr = ?listener.addr, "PVA accept thread not started: {e}");
                    let _ = all_created.set(false);
                    return Err(e);
                }
            }
            let run = started() && self.gate.open();
            let _ = all_created.set(run);
            if run {
                accept(first);
            }
            Ok(())
        })
    }

    #[cfg(not(test))]
    fn refusal(&self, _thread: usize) -> Option<io::Error> {
        None
    }

    /// A test's stand-in for a target out of threads.
    #[cfg(test)]
    fn refusal(&self, thread: usize) -> Option<io::Error> {
        (self.refuse_thread == Some(thread)).then(|| io::ErrorKind::WouldBlock.into())
    }

    /// End accepting, search answers and beacons for good. The server's
    /// ports are free on return.
    pub(crate) fn stop(&self) {
        self.gate.close();
        for listener in &self.listeners {
            listener.close();
        }
        for listener in &self.listeners {
            listener.wait_closed();
        }
    }
}

impl Drop for ServListeners {
    fn drop(&mut self) {
        self.stop();
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    fn addrs(list: &[&str]) -> Vec<SocketAddr> {
        list.iter().map(|a| a.parse().unwrap()).collect()
    }

    /// Binds with `held` called on each first-picked number; returns the
    /// result and every number tried.
    fn bind_counting(
        list: &[&str],
        port: u16,
        mut held: impl FnMut(usize, u16),
    ) -> (PvaResult<(Vec<TcpListener>, u16)>, Vec<u16>) {
        let mut tried = Vec::new();
        let r = bind_serv_ifaces_with(addrs(list), port, &mut |p| {
            held(tried.len(), p);
            tried.push(p);
        });
        (r, tried)
    }

    fn io_kind(r: PvaResult<(Vec<TcpListener>, u16)>) -> io::ErrorKind {
        match r {
            Err(PvaError::Io(e)) => e.kind(),
            other => panic!("{:?}", other.map(|(_, p)| p)),
        }
    }

    #[test]
    fn an_ephemeral_number_held_on_a_later_interface_is_chosen_again() {
        let mut held = Vec::new();
        let mut held_ports = Vec::new();
        let (r, tried) = bind_counting(&["127.0.0.1:0", "127.0.0.2:0"], 0, |n, port| {
            if n < 2 {
                // A number the kernel hands out twice is already held.
                if let Ok(l) = TcpListener::bind(("127.0.0.2", port)) {
                    held.push(l);
                }
                held_ports.push(port);
            }
        });
        let (listeners, port) = r.expect("bind");
        assert!(tried.len() >= 3, "{tried:?}");
        assert_eq!(*tried.last().unwrap(), port);
        assert!(!held_ports.contains(&port), "{held_ports:?} {port}");
        let bound: Vec<_> = listeners.iter().map(|l| l.local_addr().unwrap()).collect();
        assert_eq!(
            bound,
            ["127.0.0.1", "127.0.0.2"].map(|a| SocketAddr::new(a.parse().unwrap(), port))
        );
    }

    /// A requested number is never replaced: the later interface fails the
    /// start on the first try, as in pvxs.
    #[test]
    fn a_requested_number_held_on_a_later_interface_fails_the_start() {
        // Leased, so 127.0.0.1 is free on it, and held on 127.0.0.2.
        let (lease, _held) = named_port::on_a_named_port_from(named_port::HeldPort::tcp, |port| {
            TcpListener::bind(("127.0.0.2", port))
                .map_err(|e| {
                    assert!(
                        epics_base_rs::net::port_held(&e),
                        "hold 127.0.0.2:{port}: {e}"
                    )
                })
                .ok()
        });
        let port = lease.port;
        let list = [format!("127.0.0.1:{port}"), format!("127.0.0.2:{port}")];
        let (r, tried) = bind_counting(&[&list[0], &list[1]], port, |_, _| {});
        assert_eq!(io_kind(r), io::ErrorKind::AddrInUse);
        assert_eq!(tried.len(), 1, "{tried:?}");
    }

    /// Only a collision with a stranger is retried: anything else a later
    /// interface reports ends the start at once.
    #[test]
    fn another_error_on_a_later_interface_is_not_retried() {
        // 192.0.2.1 (TEST-NET-1) is on no interface of this host.
        let (r, tried) = bind_counting(&["127.0.0.1:0", "192.0.2.1:0"], 0, |_, _| {});
        assert_eq!(io_kind(r), io::ErrorKind::AddrNotAvailable);
        assert_eq!(tried.len(), 1, "{tried:?}");
    }

    /// A wildcard beside a specific entry collides with the set's own
    /// listener, which no other number cures.
    // Linux only; on Windows and Darwin the wildcard binds beside it, as
    // pvxs's does (`wildcard_entry_binds_after_a_specific_one`).
    #[cfg(target_os = "linux")]
    #[test]
    fn a_wildcard_beside_a_specific_entry_fails_on_the_first_try() {
        let (r, tried) = bind_counting(&["127.0.0.1:0", "0.0.0.0:0"], 0, |_, _| {});
        assert_eq!(io_kind(r), io::ErrorKind::AddrInUse);
        assert_eq!(tried.len(), 1, "{tried:?}");
    }

    /// A burst of clients is queued, not lost, while the accept loop has yet
    /// to take the first: on the plaintext listener and on the TLS one.
    // Linux only: the others cap the queue at 128 themselves.
    #[cfg(target_os = "linux")]
    #[test]
    fn every_listener_queues_a_burst_of_clients() {
        let cap = std::fs::read_to_string("/proc/sys/net/core/somaxconn").unwrap();
        let burst = cap.trim().parse::<usize>().unwrap().min(400);
        let loopback = SocketAddr::from((Ipv4Addr::LOCALHOST, 0));
        let tls_port = named_port::HeldPort::tcp();
        let interfaces = ServerInterfaces::default();
        let (plain, tls) = TcpRequests::new(&interfaces, loopback, Some(tls_port.port))
            .bind()
            .unwrap();
        let (tls, _) = tls.expect("TLS was asked for");
        for listener in plain.iter().chain(&tls) {
            let addr = listener.local_addr().unwrap();
            let queued: Vec<_> = (0..burst)
                .map_while(|_| TcpStream::connect_timeout(&addr, fact_budget::FACT_BUDGET).ok())
                .collect();
            assert_eq!(queued.len(), burst, "{addr}");
        }
    }

    /// An interface with a link-local address, and that address on port 0.
    /// `None`, said on stderr, where the host has none.
    pub(crate) fn link_local() -> Option<(String, SocketAddr)> {
        let nics = epics_base_rs::net::all_external().unwrap_or_default();
        let found = nics.into_iter().find_map(|nic| {
            let ip = nic.v6.filter(Ipv6Addr::is_unicast_link_local)?;
            let addr = SocketAddr::V6(std::net::SocketAddrV6::new(ip, 0, 0, nic.index));
            TcpListener::bind(addr).ok().map(|_| (nic.name, addr))
        });
        if found.is_none() {
            epics_libcom_rs::stderr_println!("skipped: this host has no link-local IPv6 address");
        }
        found
    }

    /// A link-local address is bound on the interface it is asked on, however
    /// that is written and whichever listener it is for.
    #[test]
    fn a_link_local_address_is_bound_on_its_interface() {
        let Some((name, addr)) = link_local() else {
            return;
        };
        let any = SocketAddr::from((Ipv4Addr::UNSPECIFIED, 0));
        let SocketAddr::V6(v6) = addr else {
            unreachable!("{addr}")
        };
        let (ip, index) = (v6.ip(), v6.scope_id());
        let written = [
            format!("[{ip}%{name}]"),
            format!("{ip}%{name}"),
            format!("{ip}%{index}"),
            format!("[{ip}%{name}]:0"),
            format!("[{ip}%{index}]:0"),
            format!("[{ip}]@{name}"),
        ];
        let cases = written.iter().map(|entry| (Some(entry), any));
        for (entry, default) in cases.chain([(None, addr)]) {
            let interfaces: Vec<_> = entry
                .iter()
                .map(|entry| crate::config::Endpoint::parse(entry, 0).unwrap())
                .collect();
            let interfaces = ServerInterfaces::resolve(&interfaces, &[], false).unwrap();
            let requests = TcpRequests::new(&interfaces, default, Some(0));
            assert_eq!(requests.addresses(), [addr, addr], "{entry:?}");
            let (mut listeners, tls) = requests.bind().unwrap();
            listeners.extend(tls.unwrap().0);
            let bound: Vec<_> = listeners.iter().map(|l| l.local_addr().unwrap()).collect();
            assert_eq!(bound.len(), 2, "{entry:?}");
            assert!(bound.iter().all(|&b| with_port(b, 0) == addr), "{bound:?}");
        }
    }

    /// The unconfigured server takes both families on one port, as
    /// softIocPVX's `[::]` listener does: `EPICS_PVA_NAME_SERVERS=[::1]:port`
    /// was refused while rs bound `0.0.0.0`.
    #[cfg(target_os = "linux")]
    #[test]
    fn the_default_listener_takes_v4_and_v6_peers() {
        use std::net::{IpAddr, TcpStream};

        if !can_ipv6() {
            return;
        }
        let listeners =
            ServListeners::bind(("0.0.0.0", 0), &mut PvaServerConfig::default()).unwrap();
        assert_eq!(listeners.listeners.len(), 1);
        for ip in [
            IpAddr::from(Ipv4Addr::LOCALHOST),
            Ipv6Addr::LOCALHOST.into(),
        ] {
            TcpStream::connect((ip, listeners.port())).unwrap();
        }
    }
}
