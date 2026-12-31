//! Socket construction with pre-bind options: the one place in the workspace
//! that opens a socket, sets the address-reuse/broadcast options a protocol
//! needs, and only then binds or connects it.
//!
//! # Why this exists, and why here
//!
//! `socket2` — the obvious way to set an option on an unbound socket — does not
//! build for `armv7-rtems-eabihf` (20 compile errors: `ip_mreqn`, `IovLen`, and
//! friends are Linux shapes the target's `libc` has no equivalent for). So
//! every reactor-free driver that needed a pre-bind option grew its own
//! raw-`libc` copy of the same twenty lines. At the time this module was
//! written there were two, byte-for-byte alike in everything but their error
//! strings:
//!
//! * `epics-ca-rs::server::blocking::bind_udp_search_socket`
//! * `epics-pva-rs::server_native::blocking`'s UDP search responder
//!
//! and `asyn-rs`'s IP drivers were about to be the third. `epics-ca-rs` does not
//! depend on `epics-pva-rs` and must not, and `asyn-rs` depends on neither, so
//! there is exactly one crate all three can reach: this one. A primitive
//! promoted into any protocol crate is one the other two structurally cannot
//! call — the same reasoning that put `runtime::blocking_io` here, for the same
//! reason.
//!
//! The second reason is coverage. `epics-libcom-rs` is the first entry in
//! `CRATES` in `scripts/rtems-check.sh`, so target-only `unsafe` placed here is
//! compiled for the triple by the gate that already runs. The same code in a
//! crate outside that list is compiled by nothing.
//!
//! # Why the option is ordered against the bind
//!
//! `SO_REUSEPORT` is what lets several IOCs share one UDP port and have the
//! kernel fan each datagram out to all of them. A configured number needs it
//! set before the bind, or the bind of a shared port is `EADDRINUSE`; a number
//! the kernel chooses needs it set after, or Linux may hand `bind(0)` a number
//! a stranger's fanout group holds. [`udp_socket`] takes that order from
//! `net::bind_fanout`; a TCP socket sets every option first. Either way `std`'s
//! constructors, which bind before any option can be set, are not enough.
//!
//! # The C authority for each branch
//!
//! Option selection follows EPICS base (R7.0.10-146-g8f5015b66)
//! `libcom/src/osi/os/default/osdSockAddrReuse.cpp`: the datagram-fanout helper
//! sets `SO_REUSEPORT` (where defined) *and then* `SO_REUSEADDR`; the
//! time-wait helper sets `SO_REUSEADDR` alone. `SO_REUSEPORT` exists on
//! newlib/RTEMS (`0x0200`), so the embedded target does not take the
//! `#ifndef SO_REUSEPORT` fallback the C comment describes for older systems.
//!
//! Connect behaviour follows asyn (R4-46) `drvAsynIPPort.c`; this module
//! reproduces exactly the two of its branches its targets take:
//!
//! | target | connect | timeout honoured | C authority |
//! |---|---|---|---|
//! | hosted | non-blocking, then `poll(POLLOUT)` and `SO_ERROR` | yes | `:516-566` |
//! | RTEMS | **blocking** | **no** | `:71-72` — `__rtems__` takes `USE_SOCKTIMEOUT`, and both `setNonBlock` and the poll block sit inside `#ifdef USE_POLL` |
//!
//! The RTEMS row is not an omission. C genuinely has no connect timeout there;
//! it bounds the *transfer* instead, with `SO_RCVTIMEO`/`SO_SNDTIMEO`
//! (`:670-676`, `:800-806`). Honouring the deadline there anyway would be a
//! deviation invented by the port, so [`tcp_connect`] documents the difference
//! rather than papering over it.

use std::borrow::Borrow;
use std::io;
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, TcpListener, TcpStream, UdpSocket};
use std::time::Duration;

/// Options applied to a fresh socket around its bind (see the module docs).
///
/// A struct rather than three positional `bool`s because the call sites set
/// different subsets and a positional triple reads identically whichever two
/// are swapped.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct SocketOptions {
    /// `SO_BROADCAST`. UDP only; asyn's `udp*` protocol suffix.
    pub broadcast: bool,
    /// `SO_REUSEADDR`.
    pub reuse_address: bool,
    /// `SO_REUSEPORT`, where the platform defines it.
    pub reuse_port: bool,
    /// C `epicsSocketEnableAddressUseForDatagramFanout`: `SO_REUSEPORT` where
    /// defined, then `SO_REUSEADDR`, each one that fails logged and skipped,
    /// never failing the setup (osdSockAddrReuse.cpp:46-68).
    pub datagram_fanout: bool,
}

impl SocketOptions {
    /// The UDP server's pair: the fanout helper, then its own `SO_REUSEADDR`,
    /// which does fail the setup (drvAsynIPServerPort.c:444-454).
    pub const FANOUT: Self = Self {
        broadcast: false,
        reuse_address: true,
        reuse_port: false,
        datagram_fanout: true,
    };

    /// `SO_REUSEADDR` alone, matching C
    /// `epicsSocketEnableAddressReuseDuringTimeWaitState`. This is what a TCP
    /// listener gets; the fanout helper is `SOCK_DGRAM`-only.
    pub const REUSE_ADDRESS: Self = Self {
        broadcast: false,
        reuse_address: true,
        reuse_port: false,
        datagram_fanout: false,
    };
}

/// C `setfanout`'s report of an option it could not set
/// (osdSockAddrReuse.cpp:46-58); the setup goes on without it.
fn fanout_refused(optname: &str) {
    crate::runtime::log::errlog_vprintf(format_args!(
        "epicsSocketEnablePortUseForDatagramFanout: unable to set {optname}?\n"
    ));
}

/// Open a UDP socket, apply `opts`, and bind it to `local`.
pub fn udp_socket(local: SocketAddr, opts: SocketOptions) -> Result<UdpSocket, SetupError> {
    udp_socket_on(local, opts, crate::net::PortOrigin::Configured)
}

/// [`udp_socket`] on a number of the given origin: one this process chose
/// is bound before its reuse options, as `net::bind_fanout` orders them.
pub fn udp_socket_on(
    local: SocketAddr,
    opts: SocketOptions,
    origin: crate::net::PortOrigin,
) -> Result<UdpSocket, SetupError> {
    sys::udp_socket(local, opts, origin)
}

/// `socket(2)` for a caller that sets its own options and binds by hand.
/// Close-on-exec, as C `epicsSocketCreate` makes it (osdSock.c:98-113), so a
/// child another thread spawns does not inherit it.
#[cfg(unix)]
pub fn os_socket(
    domain: libc::c_int,
    ty: libc::c_int,
    protocol: libc::c_int,
) -> io::Result<std::os::fd::OwnedFd> {
    sys::os_socket(domain, ty, protocol)
}

/// Open a TCP socket, apply `opts`, bind it to `local`, and start listening.
pub fn tcp_listener(
    local: SocketAddr,
    opts: SocketOptions,
    backlog: i32,
) -> Result<TcpListener, SetupError> {
    sys::tcp_listener(local, opts, backlog)
}

/// How many clients a server's listener asks the kernel to queue before it
/// accepts them: as many as the kernel allows, which caps it (`somaxconn`).
/// Past the queue a client can believe itself connected and never be served.
pub const LISTEN_BACKLOG: i32 = i32::MAX;

/// A server's listener on `local`: [`TcpListener::bind`] with
/// [`LISTEN_BACKLOG`] for the queue, where std asks for 128.
pub fn server_listener(local: SocketAddr) -> io::Result<TcpListener> {
    sys::server_listener(local)
}

/// The setup call that failed before any `connect()`. C `connectIt` words each
/// one differently (`drvAsynIPPort.c:443-523`), so the caller needs to know which.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SetupStep {
    /// `socket()`.
    Create,
    /// `SO_BROADCAST`.
    Broadcast,
    /// `SO_REUSEPORT`, or the `SO_REUSEADDR` it degrades to where undefined.
    ReusePort,
    /// `SO_REUSEADDR` requested on its own.
    ReuseAddress,
    /// `bind()` to the local address.
    Bind,
    /// `listen()` on a bound stream socket.
    Listen,
    /// Switching the blocking mode around the bounded connect.
    NonBlocking,
}

/// A socket setup call that failed, and which one.
#[derive(Debug)]
pub struct SetupError {
    pub step: SetupStep,
    pub error: io::Error,
}

impl SetupError {
    fn at(step: SetupStep) -> impl FnOnce(io::Error) -> Self {
        move |error| Self { step, error }
    }
}

impl std::fmt::Display for SetupError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.error.fmt(f)
    }
}

impl std::error::Error for SetupError {}

impl From<SetupError> for io::Error {
    fn from(e: SetupError) -> Self {
        e.error
    }
}

/// Why [`tcp_connect`] failed, split by phase. C `drvAsynIPPort.c::connectIt`
/// saves the text of `connect()`'s own errno (`:534-539`) and reports that even
/// when the deadline poll is what ended the attempt (`:568-571`), so a refused
/// non-blocking connect reads "Operation now in progress" there.
#[derive(Debug)]
pub enum TcpConnectError {
    /// A setup call before `connect()`, or the blocking-mode restore after it.
    Setup(SetupError),
    /// `connect()` returned this outright.
    Connect(io::Error),
    /// `connect()` returned `in_progress` and the deadline poll then ended the
    /// attempt with `cause`: the timeout, `SO_ERROR`, or the poll's own error.
    Deferred {
        in_progress: io::Error,
        cause: io::Error,
    },
}

impl TcpConnectError {
    /// C's saved `sockerrmsg`: the failing setup call's error, else what
    /// `connect()` itself returned — never the poll's.
    pub fn sockerr(&self) -> &io::Error {
        match self {
            Self::Setup(SetupError { error: e, .. })
            | Self::Connect(e)
            | Self::Deferred { in_progress: e, .. } => e,
        }
    }
}

impl std::fmt::Display for TcpConnectError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Setup(SetupError { error: e, .. })
            | Self::Connect(e)
            | Self::Deferred { cause: e, .. } => e.fmt(f),
        }
    }
}

impl std::error::Error for TcpConnectError {}

impl From<SetupError> for TcpConnectError {
    fn from(e: SetupError) -> Self {
        Self::Setup(e)
    }
}

/// A dial that did not connect, by whose failure it was: the call that
/// failed decides, and for the connect itself its errno and when it came
/// ([`of_connect`](Self::of_connect), [`of_deferred`](Self::of_deferred)),
/// never the error's text.
#[derive(Debug)]
pub enum ConnectError {
    /// This process could not make the socket or wait on it: `socket()` or
    /// its setup, a readiness poller that refused it or stopped, or a
    /// connect this host ran short for or refused.
    Local(io::Error),
    /// The connect failed at the peer or on the way to it.
    Remote(io::Error),
}

/// The errnos that make a connect this host's failure: it ran short of a
/// local port, buffers (RTEMS mbufs), memory or descriptors, or refused the
/// connect (`EPERM`, `EACCES`: a local firewall). libbsd keeps no `errno.h`
/// of its own, so RTEMS reports newlib's numbers, which are libc's there.
#[cfg(unix)]
const LOCAL_CONNECT_ERRNOS: [i32; 8] = [
    libc::EADDRNOTAVAIL,
    libc::EAGAIN,
    libc::ENOBUFS,
    libc::ENOMEM,
    libc::EMFILE,
    libc::ENFILE,
    libc::EPERM,
    libc::EACCES,
];
/// Winsock has no `EPERM`, `ENFILE` or `EAGAIN` for a connect: its
/// `WSAEWOULDBLOCK` is the connect in progress.
#[cfg(windows)]
const LOCAL_CONNECT_ERRNOS: [i32; 5] = {
    use windows_sys::Win32::Networking::WinSock as ws;
    [
        ws::WSAEADDRNOTAVAIL,
        ws::WSAENOBUFS,
        ws::WSA_NOT_ENOUGH_MEMORY,
        ws::WSAEMFILE,
        ws::WSAEACCES,
    ]
};

/// The local errnos that are the path's instead when they come after the
/// connect started. The Linux kernel (Linux, Android) reports an ICMPv6
/// "administratively prohibited" as `EACCES`; that mapping is not checked
/// against kernel source here. The BSD stacks map no ICMP to `EACCES` or
/// `EPERM` (rtems-libbsd: admin-prohibited is `ECONNREFUSED`,
/// `icmp6.c:416-417`, `ip_icmp.c:431-434`), so a late one there is a local
/// filter refusing a retransmitted SYN (`tcp_output.c:1693-1695`).
#[cfg(any(target_os = "linux", target_os = "android"))]
const PATH_ERRNOS_WHEN_DEFERRED: [i32; 1] = [libc::EACCES];
#[cfg(not(any(target_os = "linux", target_os = "android")))]
const PATH_ERRNOS_WHEN_DEFERRED: [i32; 0] = [];

impl ConnectError {
    /// The failure `connect()` returned, by its errno: [`Local`](Self::Local)
    /// when this host ran short or refused it, else [`Remote`](Self::Remote),
    /// as a refusal, a timeout or an unreachable peer or network is.
    pub fn of_connect(e: io::Error) -> Self {
        match e.raw_os_error() {
            Some(code) if LOCAL_CONNECT_ERRNOS.contains(&code) => Self::Local(e),
            _ => Self::Remote(e),
        }
    }

    /// The failure a connect reported after it started, `SO_ERROR`'s: as
    /// [`of_connect`](Self::of_connect), but for the errnos that are the
    /// path's by then.
    pub fn of_deferred(e: io::Error) -> Self {
        match e.raw_os_error() {
            Some(code) if PATH_ERRNOS_WHEN_DEFERRED.contains(&code) => Self::Remote(e),
            _ => Self::of_connect(e),
        }
    }

    pub fn error(&self) -> &io::Error {
        match self {
            Self::Local(e) | Self::Remote(e) => e,
        }
    }

    pub fn into_error(self) -> io::Error {
        match self {
            Self::Local(e) | Self::Remote(e) => e,
        }
    }
}

impl std::fmt::Display for ConnectError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.error().fmt(f)
    }
}

impl std::error::Error for ConnectError {}

/// A non-blocking connect to `remote` on the tokio reactor, failing as
/// [`tcp_connect_nonblocking`] and `readiness::Poller::connect` do: the
/// socket and its registration are this process's, the connect's own end the
/// remote's.
#[cfg(tokio_backend)]
pub async fn tcp_connect_tokio(remote: SocketAddr) -> Result<tokio::net::TcpStream, ConnectError> {
    let socket = socket2::Socket::new(
        socket2::Domain::for_address(remote),
        socket2::Type::STREAM,
        Some(socket2::Protocol::TCP),
    )
    .map_err(ConnectError::Local)?;
    socket.set_nonblocking(true).map_err(ConnectError::Local)?;
    if let Err(e) = socket.connect(&remote.into()) {
        #[cfg(unix)]
        let in_progress = matches!(e.raw_os_error(), Some(libc::EINPROGRESS | libc::EINTR));
        #[cfg(not(unix))]
        let in_progress = e.kind() == io::ErrorKind::WouldBlock;
        if !in_progress {
            return Err(ConnectError::of_connect(e));
        }
    }
    let stream =
        tokio::net::TcpStream::from_std(TcpStream::from(socket)).map_err(ConnectError::Local)?;
    stream.writable().await.map_err(ConnectError::Local)?;
    match stream.take_error() {
        Ok(None) => Ok(stream),
        Ok(Some(e)) => Err(ConnectError::of_deferred(e)),
        Err(e) => Err(ConnectError::Local(e)),
    }
}

/// `socket()`, then a blocking `connect()` to `remote` with no deadline but
/// the OS's: what a dial thread runs.
pub fn tcp_connect_blocking(remote: SocketAddr) -> Result<TcpStream, ConnectError> {
    sys::tcp_connect_blocking(remote)
}

/// Which readiness [`poll_ready`] waits for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Readiness {
    Readable,
    Writable,
}

/// A socket [`poll_ready`] can wait on: anything that lends its descriptor.
#[cfg(unix)]
pub trait Pollable: std::os::fd::AsFd {}
#[cfg(unix)]
impl<T: std::os::fd::AsFd> Pollable for T {}
/// A socket [`poll_ready`] can wait on: anything that lends its `SOCKET`.
#[cfg(windows)]
pub trait Pollable: std::os::windows::io::AsSocket {}
#[cfg(windows)]
impl<T: std::os::windows::io::AsSocket> Pollable for T {}

/// What is left of [`poll_ready`]'s timeout as `poll`'s millisecond interval,
/// rounded up so the poll never ends short of the deadline; `None` is `poll`'s
/// wait-forever.
fn poll_interval(remaining: Option<Duration>) -> i32 {
    match remaining {
        None => -1,
        Some(t) => t.as_nanos().div_ceil(1_000_000).min(i32::MAX as u128) as i32,
    }
}

/// Wait up to `timeout` for `want` on `socket` with C's `poll` under
/// `USE_POLL`, which is `WSAPoll` on WIN32 (drvAsynIPPort.c:77-79): `Ok(true)`
/// ready, `Ok(false)` `timeout` passed, `None` waits without bound. A zero
/// `timeout` is one non-blocking probe. Only the clock ends the wait: C takes
/// `poll`'s 0 as the timeout after truncating it to whole milliseconds
/// (:662-664, :697), so its wait ends up to 1 ms early, and here the interval
/// is also capped at `i32::MAX` ms. Nor does a signal end it: an `EINTR` polls
/// again for the time left, where C re-polls its whole interval
/// (drvAsynIPPort.c:686-695, :812-824) and its connect fails (:555).
pub fn poll_ready(
    socket: &impl Pollable,
    want: Readiness,
    timeout: Option<Duration>,
) -> io::Result<bool> {
    poll_within(timeout, |ms| poll_once(socket, want, ms))
}

/// [`poll_ready`]'s loop over one platform `poll` of `ms` milliseconds.
fn poll_within(
    timeout: Option<Duration>,
    mut poll: impl FnMut(i32) -> io::Result<bool>,
) -> io::Result<bool> {
    let deadline = timeout.map(super::time::deadline_from_now);
    loop {
        let remaining = deadline.map(|d| d.saturating_duration_since(std::time::Instant::now()));
        match poll(poll_interval(remaining)) {
            Ok(true) => return Ok(true),
            Ok(false) => {}
            Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
        if deadline.is_some_and(|d| std::time::Instant::now() >= d) {
            return Ok(false);
        }
    }
}

#[cfg(unix)]
fn poll_once(socket: &impl Pollable, want: Readiness, ms: i32) -> io::Result<bool> {
    use std::os::fd::AsRawFd;

    let mut pfd = libc::pollfd {
        fd: socket.as_fd().as_raw_fd(),
        events: match want {
            Readiness::Readable => libc::POLLIN,
            Readiness::Writable => libc::POLLOUT,
        },
        revents: 0,
    };
    // SAFETY: a one-element `pollfd` array, matching the count passed; the fd
    // is borrowed from `socket` for the call.
    match unsafe { libc::poll(&mut pfd, 1, ms) } {
        0 => Ok(false),
        n if n > 0 => Ok(true),
        _ => Err(io::Error::last_os_error()),
    }
}

#[cfg(windows)]
fn poll_once(socket: &impl Pollable, want: Readiness, ms: i32) -> io::Result<bool> {
    use std::os::windows::io::AsRawSocket;
    use windows_sys::Win32::Networking::WinSock::{POLLIN, POLLOUT, WSAPOLLFD, WSAPoll};

    let mut pfd = WSAPOLLFD {
        fd: socket.as_socket().as_raw_socket() as usize,
        events: match want {
            Readiness::Readable => POLLIN,
            Readiness::Writable => POLLOUT,
        },
        revents: 0,
    };
    // SAFETY: a one-element `WSAPOLLFD` array, matching the count passed; the
    // socket is borrowed for the call.
    match unsafe { WSAPoll(&mut pfd, 1, ms) } {
        0 => Ok(false),
        n if n > 0 => Ok(true),
        // `WSAGetLastError` is the `GetLastError` `last_os_error` reads.
        _ => Err(io::Error::last_os_error()),
    }
}

/// The only reader of a blocking datagram socket, and the owner of its
/// receive timeout.
///
/// A receive that `SO_RCVTIMEO` ends on Windows leaves its socket in an
/// indeterminate state and may lose the datagram that arrives at that moment.
/// There [`poll_ready`] does the waiting, and the timeout only bounds a receive
/// that finds nothing after it.
#[derive(Debug)]
pub struct DatagramReader<S> {
    socket: S,
    wait: Duration,
}

impl<S: Borrow<UdpSocket>> DatagramReader<S> {
    /// Read `socket`, each [`read`](Self::read) for at most `wait`, which must
    /// not be zero.
    pub fn new(socket: S, wait: Duration) -> io::Result<Self> {
        socket.borrow().set_read_timeout(Some(wait))?;
        Ok(Self { socket, wait })
    }

    pub fn set_wait(&mut self, wait: Duration) -> io::Result<()> {
        if self.wait != wait {
            self.socket.borrow().set_read_timeout(Some(wait))?;
            self.wait = wait;
        }
        Ok(())
    }

    /// What `receive` takes off the socket, or `None` when the wait ends first.
    pub fn read<T>(
        &self,
        receive: impl FnOnce(&UdpSocket) -> io::Result<T>,
    ) -> io::Result<Option<T>> {
        let socket = self.socket.borrow();
        if cfg!(windows) && !poll_ready(socket, Readiness::Readable, Some(self.wait))? {
            return Ok(None);
        }
        match receive(socket) {
            Ok(datagram) => Ok(Some(datagram)),
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                ) =>
            {
                Ok(None)
            }
            Err(e) => Err(e),
        }
    }
}

/// Open a TCP socket, apply `opts`, optionally bind it to `local`, and connect
/// it to `remote` within `timeout`.
///
/// # The timeout is not honoured on RTEMS
///
/// See the module header: C `drvAsynIPPort.c` takes `USE_SOCKTIMEOUT` on
/// `__rtems__`, which compiles out both the pre-connect `setNonBlock` and the
/// `poll(POLLOUT)` deadline, leaving a plain blocking `connect()`. This
/// reproduces that. On every other target the deadline is enforced, as it is in
/// C.
pub fn tcp_connect(
    remote: SocketAddr,
    local: Option<SocketAddr>,
    opts: SocketOptions,
    timeout: Duration,
) -> Result<TcpStream, TcpConnectError> {
    sys::tcp_connect(remote, local, opts, timeout)
}

/// A non-blocking TCP socket whose `connect()` to `remote` has begun:
/// libevent's `evutil_socket_connect_`, which pvxs's
/// `bufferevent_socket_connect` runs (clientconn.cpp:74). Returned connected
/// or still connecting (`EINPROGRESS`, or `EINTR`, after which the connect
/// goes on); a failed setup call, or any other `connect()` failure, a refusal
/// included, is the error, never [`TcpConnectError::Deferred`]. The caller
/// learns the outcome from writability and `SO_ERROR`, as
/// `readiness::Poller::connect` does.
#[cfg(unix)]
pub fn tcp_connect_nonblocking(remote: SocketAddr) -> Result<TcpStream, TcpConnectError> {
    let family = if remote.is_ipv6() {
        libc::AF_INET6
    } else {
        libc::AF_INET
    };
    let socket = TcpStream::from(
        os_socket(family, libc::SOCK_STREAM, libc::IPPROTO_TCP)
            .map_err(SetupError::at(SetupStep::Create))
            .map_err(TcpConnectError::Setup)?,
    );
    socket
        .set_nonblocking(true)
        .map_err(SetupError::at(SetupStep::NonBlocking))
        .map_err(TcpConnectError::Setup)?;
    match sys::connect(&socket, remote) {
        Err(e) if !matches!(e.raw_os_error(), Some(libc::EINPROGRESS | libc::EINTR)) => {
            Err(TcpConnectError::Connect(e))
        }
        _ => Ok(socket),
    }
}

/// [`tcp_connect_nonblocking`] on WIN32, where a connect under way is
/// `WSAEWOULDBLOCK`.
#[cfg(windows)]
pub fn tcp_connect_nonblocking(remote: SocketAddr) -> Result<TcpStream, TcpConnectError> {
    let socket = socket2::Socket::new(
        socket2::Domain::for_address(remote),
        socket2::Type::STREAM,
        Some(socket2::Protocol::TCP),
    )
    .map_err(SetupError::at(SetupStep::Create))
    .map_err(TcpConnectError::Setup)?;
    socket
        .set_nonblocking(true)
        .map_err(SetupError::at(SetupStep::NonBlocking))
        .map_err(TcpConnectError::Setup)?;
    match socket.connect(&remote.into()) {
        Err(e) if e.kind() != io::ErrorKind::WouldBlock => Err(TcpConnectError::Connect(e)),
        _ => Ok(socket.into()),
    }
}

/// A dial held ready to wake an `accept()` blocked on one listener, the
/// self-connect a server's stop wakes its accept loop with.
///
/// The socket is opened and bound by [`new`](Self::new), when the listener
/// starts serving, so [`wake`](Self::wake) opens nothing — a process out of
/// descriptors still wakes its accept — and, non-blocking, never waits on
/// a backlog nobody drains. Hold it until the woken accept has returned:
/// closing it first may withdraw the dial.
pub struct AcceptWaker(sys::AcceptWaker);

impl AcceptWaker {
    /// A waker for the listener bound at `listener`, its `local_addr`. A
    /// wildcard address, which not every stack can dial, is dialled at the
    /// loopback of its family.
    pub fn new(listener: SocketAddr) -> io::Result<Self> {
        let mut target = listener;
        if target.ip().is_unspecified() {
            target.set_ip(match target {
                SocketAddr::V4(_) => Ipv4Addr::LOCALHOST.into(),
                SocketAddr::V6(_) => std::net::Ipv6Addr::LOCALHOST.into(),
            });
        }
        let mut local = target;
        local.set_port(0);
        sys::AcceptWaker::new(local, target).map(Self)
    }

    /// Dial the listener once, without waiting for the handshake.
    pub fn wake(&self) -> io::Result<()> {
        self.0.wake()
    }
}

/// Enable `SO_KEEPALIVE` on an already-accepted TCP connection.
///
/// The one option here applied *after* the socket exists rather than before it
/// binds: a server does not construct the sockets it serves, it accepts them.
/// It still belongs here, because "reach `setsockopt` without `socket2` on the
/// embedded triples" is the whole reason this module exists, and a keepalive
/// setter written at a call site would be the third hand-rolled copy of that
/// twenty lines (`epics-tools-rs::procserv::client::set_keepalive` is the
/// second).
///
/// The error is returned, not swallowed. C treats this option as required —
/// `create_tcp_client` calls `destroy_client` and refuses the connection when
/// it fails (`caservertask.c:1456-1462`) — so the caller gets to make C's
/// decision.
///
/// Only the flag is set, which is all C sets. The idle/probe tuning the hosted
/// CA driver adds through `socket2` (`epics-ca-rs::server::tcp`, 15 s + 5 s) is
/// deliberately not reproduced: `TCP_KEEPIDLE` is a Linux spelling, BSD-derived
/// stacks call it `TCP_KEEPALIVE`, and neither has been measured on RTEMS. A
/// target's default idle is therefore what applies here, as it is in
/// C.
pub fn enable_keepalive(sock: &TcpStream) -> io::Result<()> {
    sys::enable_keepalive(sock)
}

/// `SO_LINGER` on a connected TCP socket: `Some` makes its `close` wait for
/// what it still holds to be sent, as C's `l_linger` of the whole seconds
/// says, which XNU reads as clock ticks.
pub fn set_linger(sock: &TcpStream, linger: Option<Duration>) -> io::Result<()> {
    sys::set_linger(sock, linger)
}

/// C's `setsockopt(SO_LINGER)`. Not socket2's, which sets `SO_LINGER_SEC` on
/// Apple targets and so lingers a hundred times longer there than C does.
#[cfg(unix)]
fn so_linger(sock: &TcpStream, linger: Option<Duration>) -> io::Result<()> {
    use std::os::fd::AsRawFd;
    let linger = libc::linger {
        l_onoff: libc::c_int::from(linger.is_some()),
        l_linger: linger.map_or(0, |d| {
            d.as_secs().min(libc::c_int::MAX as u64) as libc::c_int
        }),
    };
    // SAFETY: the socket is open; `linger` outlives the call and its size is
    // the one passed.
    let rc = unsafe {
        libc::setsockopt(
            sock.as_raw_fd(),
            libc::SOL_SOCKET,
            libc::SO_LINGER,
            &linger as *const libc::linger as *const libc::c_void,
            std::mem::size_of::<libc::linger>() as libc::socklen_t,
        )
    };
    if rc != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

/// C `hostToIPAddr`: the first IPv4 address of `name`. The error is the
/// `errno` the resolver leaves, which is all a C caller's
/// `epicsSocketConvertErrnoToString` can print; `getaddrinfo` does not promise
/// one, so it may be `0` or left over from an earlier call, as it is in C.
/// `name` is read as glibc's `getaddrinfo` reads it before any lookup, on
/// every target, and only a host name reaches the resolver: Windows' refuses
/// `127.1` and macOS's reads `010.0.0.1` as decimal.
pub fn host_to_ip_addr(name: &str) -> Result<Ipv4Addr, io::Error> {
    match read_host(name) {
        HostText::Address(ip) => Ok(ip),
        HostText::NotAName => Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "neither an IPv4 address nor a host name",
        )),
        HostText::Name => sys::host_to_ip_addr(name),
    }
}

/// What glibc's `getaddrinfo(AF_INET)` makes of a name before any lookup.
#[derive(Debug, PartialEq)]
enum HostText {
    /// `inet_aton`'s address, or an IPv4-mapped IPv6 literal's, whose scope
    /// can only be a decimal number.
    Address(Ipv4Addr),
    /// Another IPv6 literal, or a name with a `:` or `%` or a numeric top
    /// label, which no host name has (RFC 1123 §2.1).
    NotAName,
    Name,
}

fn read_host(name: &str) -> HostText {
    if let Some(ip) = inet_aton(name) {
        return HostText::Address(ip);
    }
    let (v6, scope) = name
        .split_once('%')
        .map_or((name, None), |(a, s)| (a, Some(s)));
    if let Ok(v6) = v6.parse::<std::net::Ipv6Addr>() {
        let scoped = scope.is_none_or(|s| {
            s.starts_with(|c: char| c.is_ascii_digit()) && s.parse::<u32>().is_ok()
        });
        return match v6.to_ipv4_mapped() {
            Some(ip) if scoped => HostText::Address(ip),
            _ => HostText::NotAName,
        };
    }
    let top = name.strip_suffix('.').unwrap_or(name).rsplit('.').next();
    let top = top.unwrap_or_default();
    let number = match top.strip_prefix("0x").or_else(|| top.strip_prefix("0X")) {
        Some(hex) => hex.bytes().all(|b| b.is_ascii_hexdigit()),
        None => top.bytes().all(|b| b.is_ascii_digit()),
    };
    if number || name.contains([':', '%']) {
        HostText::NotAName
    } else {
        HostText::Name
    }
}

/// glibc's `__inet_aton_exact`: one to four parts, each a C
/// `strtoul(.., 0)` that starts with a digit, every part but the last one
/// byte and the last the bytes left, with nothing after it.
fn inet_aton(name: &str) -> Option<Ipv4Addr> {
    fn part(s: &[u8]) -> Option<(u32, &[u8])> {
        if !s.first()?.is_ascii_digit() {
            return None;
        }
        let (radix, digits) = match s {
            [b'0', b'x' | b'X', h, ..] if h.is_ascii_hexdigit() => (16, &s[2..]),
            [b'0', ..] => (8, s),
            _ => (10, s),
        };
        let len = digits
            .iter()
            .take_while(|&&d| char::from(d).is_digit(radix))
            .count();
        let (digits, rest) = digits.split_at(len);
        let mut value = 0u32;
        for &d in digits {
            value = value
                .checked_mul(radix)?
                .checked_add(char::from(d).to_digit(radix)?)?;
        }
        Some((value, rest))
    }

    let (mut head, mut parts, mut rest) = (0u32, 0, name.as_bytes());
    loop {
        let (value, after) = part(rest)?;
        match after {
            [] if value <= u32::MAX >> (8 * parts) => return Some(Ipv4Addr::from(head | value)),
            [b'.', tail @ ..] if parts < 3 && value <= 0xff => {
                head |= value << (24 - 8 * parts);
                parts += 1;
                rest = tail;
            }
            _ => return None,
        }
    }
}

/// C `aToIPAddr` (`aToIPAddr.c:75-194`): its six `sscanf` patterns in C's
/// order — dotted quad, quad `:` port, raw number, raw number `:` port, host
/// name, host name `:` port. `%u` is decimal and wraps as glibc's
/// `(unsigned) strtoul`, so `010.0.0.1` is 10.0.0.1, and on LP64 a port of
/// 2^32+N is N. The second member is the host name when the address came from
/// [`host_to_ip_addr`], for a caller that re-resolves it.
pub fn a_to_ip_addr(s: &str, default_port: u16) -> Option<(SocketAddrV4, Option<&str>)> {
    use super::stdlib::{c_isspace, scanf_ulong, ulong_to_uint};
    use std::ffi::c_ulong;

    fn blank(s: &str) -> bool {
        s.trim_start_matches(c_isspace).is_empty()
    }
    /// A whitespace directive, then a literal character.
    fn lit(s: &str, c: char) -> Option<&str> {
        s.trim_start_matches(c_isspace).strip_prefix(c)
    }
    fn lu(s: &str) -> Option<(c_ulong, &str)> {
        scanf_ulong(s, 10).map(|(v, end)| (v, &s[end..]))
    }
    fn u(s: &str) -> Option<(u32, &str)> {
        lu(s).map(|(v, rest)| (ulong_to_uint(v), rest))
    }
    /// `addrArrayToUL` refuses a part above 0xff, after all four are read.
    fn quad(s: &str) -> Option<(Option<Ipv4Addr>, &str)> {
        let (a, s) = u(s)?;
        let (b, s) = u(lit(s, '.')?)?;
        let (c, s) = u(lit(s, '.')?)?;
        let (d, s) = u(lit(s, '.')?)?;
        let part = |p: u32| u8::try_from(p).ok();
        let ip = (|| Some(Ipv4Addr::new(part(a)?, part(b)?, part(c)?, part(d)?)))();
        Some((ip, s))
    }
    /// A raw address above 0xffffffff is refused; where `long` is 32 bits,
    /// `strtoul` saturated at 0xffffffff instead.
    fn raw(v: c_ulong) -> Option<Ipv4Addr> {
        u32::try_from(u128::from(v)).ok().map(Ipv4Addr::from)
    }
    /// `initIPAddr` refuses a port above 0xffff.
    fn sock(ip: Ipv4Addr, port: u32, name: Option<&str>) -> Option<(SocketAddrV4, Option<&str>)> {
        Some((SocketAddrV4::new(ip, u16::try_from(port).ok()?), name))
    }

    // " %u . %u . %u . %u %7s " == 4, then " %u . %u . %u . %u : %u %7s" >= 5,
    // where a sixth conversion is detritus and the end.
    if let Some((ip, rest)) = quad(s) {
        if blank(rest) {
            return sock(ip?, default_port.into(), None);
        }
        if let Some((port, rest)) = lit(rest, ':').and_then(u) {
            return if blank(rest) {
                sock(ip?, port, None)
            } else {
                None
            };
        }
    }
    // " %lu %7s " == 1, then " %lu : %u %7s " >= 2.
    if let Some((v, rest)) = lu(s) {
        if blank(rest) {
            return sock(raw(v)?, default_port.into(), None);
        }
        if let Some((port, rest)) = lit(rest, ':').and_then(u) {
            return if blank(rest) {
                sock(raw(v)?, port, None)
            } else {
                None
            };
        }
    }
    // " %511[^:] %s " == 1, then " %511[^:] : %u %s " >= 2; a name that does
    // not resolve in the first falls through to the second.
    let s = s.trim_start_matches(c_isspace);
    let end = s.find(':').unwrap_or(s.len()).min(511);
    // Cut inside a character, the rest starts with a byte `%s` takes and `:`
    // does not match, so neither pattern can succeed.
    if end == 0 || !s.is_char_boundary(end) {
        return None;
    }
    let (name, rest) = s.split_at(end);
    if blank(rest) {
        if let Ok(ip) = host_to_ip_addr(name) {
            return sock(ip, default_port.into(), Some(name));
        }
    }
    let (port, rest) = u(lit(rest, ':')?)?;
    if !blank(rest) {
        return None;
    }
    sock(host_to_ip_addr(name).ok()?, port, Some(name))
}

/// [`host_to_ip_addr`] through `std`'s resolver, for the targets whose C
/// `hostToIPAddr` is not the `getaddrinfo(AF_INET)` one.
#[cfg(any(epics_embedded_target, not(unix)))]
fn std_host_to_ip_addr(name: &str) -> Result<Ipv4Addr, io::Error> {
    use std::net::ToSocketAddrs;
    let found = (name, 0).to_socket_addrs().ok().and_then(|mut addrs| {
        addrs.find_map(|a| match a {
            SocketAddr::V4(v4) => Some(*v4.ip()),
            SocketAddr::V6(_) => None,
        })
    });
    found.ok_or_else(io::Error::last_os_error)
}

#[cfg(not(epics_embedded_target))]
mod sys {
    //! Hosted: `socket2` owns the pre-bind option surface; the connect deadline
    //! is C's `poll(POLLOUT)` under `USE_POLL`.

    use super::{ConnectError, SetupError, SetupStep, SocketOptions, TcpConnectError};
    use std::io;
    use std::net::{Ipv4Addr, SocketAddr, TcpListener, TcpStream, UdpSocket};
    use std::time::Duration;

    /// The `USE_INFO` `hostToIPAddr` (osdSock.c:250-273): `getaddrinfo` with an
    /// `AF_INET` hint, the first answer, and on failure nothing between the
    /// call and the caller's `errno` read.
    #[cfg(unix)]
    pub(super) fn host_to_ip_addr(name: &str) -> Result<Ipv4Addr, io::Error> {
        let Ok(node) = std::ffi::CString::new(name) else {
            return Err(io::Error::from_raw_os_error(libc::EINVAL));
        };
        // SAFETY: zeroed `addrinfo` is the hint C builds with `memset`.
        let mut hint: libc::addrinfo = unsafe { std::mem::zeroed() };
        hint.ai_family = libc::AF_INET;
        let mut result: *mut libc::addrinfo = std::ptr::null_mut();
        // SAFETY: `node` is NUL-terminated, `hint` and `result` outlive the call.
        let ret = unsafe { libc::getaddrinfo(node.as_ptr(), std::ptr::null(), &hint, &mut result) };
        if ret != 0 {
            return Err(io::Error::last_os_error());
        }
        let mut found = None;
        let mut ai = result;
        while !ai.is_null() {
            // SAFETY: `ai` walks the list `getaddrinfo` returned, freed below.
            let entry = unsafe { &*ai };
            if entry.ai_family == libc::AF_INET && !entry.ai_addr.is_null() {
                // SAFETY: an `AF_INET` entry's `ai_addr` is a `sockaddr_in`.
                let sin = unsafe { &*(entry.ai_addr as *const libc::sockaddr_in) };
                found = Some(Ipv4Addr::from(u32::from_be(sin.sin_addr.s_addr)));
                break;
            }
            ai = entry.ai_next;
        }
        let err = io::Error::last_os_error();
        // SAFETY: `result` came from a successful `getaddrinfo` and is freed once.
        unsafe { libc::freeaddrinfo(result) };
        found.ok_or(err)
    }

    #[cfg(not(unix))]
    pub(super) fn host_to_ip_addr(name: &str) -> Result<Ipv4Addr, io::Error> {
        super::std_host_to_ip_addr(name)
    }

    #[cfg(unix)]
    pub(super) fn os_socket(
        domain: libc::c_int,
        ty: libc::c_int,
        protocol: libc::c_int,
    ) -> io::Result<std::os::fd::OwnedFd> {
        Ok(socket2::Socket::new(domain.into(), ty.into(), Some(protocol.into()))?.into())
    }

    fn new_socket(
        addr_is_v6: bool,
        ty: socket2::Type,
        protocol: socket2::Protocol,
        opts: SocketOptions,
    ) -> Result<socket2::Socket, SetupError> {
        let domain = if addr_is_v6 {
            socket2::Domain::IPV6
        } else {
            socket2::Domain::IPV4
        };
        let socket = socket2::Socket::new(domain, ty, Some(protocol))
            .map_err(SetupError::at(SetupStep::Create))?;
        if opts.broadcast {
            socket
                .set_broadcast(true)
                .map_err(SetupError::at(SetupStep::Broadcast))?;
        }
        Ok(socket)
    }

    /// The reuse options of `opts`; [`udp_socket`] orders them against the
    /// bind with `bind_fanout`, every other socket sets them first.
    fn set_reuse(socket: &socket2::Socket, opts: SocketOptions) -> Result<(), SetupError> {
        if opts.datagram_fanout {
            // Windows defines no SO_REUSEPORT, so C's helper sets only the
            // second (osdSockAddrReuse.cpp:63-66).
            #[cfg(unix)]
            if socket.set_reuse_port(true).is_err() {
                super::fanout_refused("SO_REUSEPORT");
            }
            if socket.set_reuse_address(true).is_err() {
                super::fanout_refused("SO_REUSEADDR");
            }
        }
        if opts.reuse_port {
            #[cfg(unix)]
            let set = socket.set_reuse_port(true);
            // Where the platform has no SO_REUSEPORT the request degrades to
            // SO_REUSEADDR rather than silently doing nothing — C's
            // `#ifndef SO_REUSEPORT / # define USE_SO_REUSEADDR`
            // (`drvAsynIPPort.c:90-92`). Windows is the case that reaches
            // this; both embedded triples define the option and take the arm
            // above.
            #[cfg(not(unix))]
            let set = socket.set_reuse_address(true);
            set.map_err(SetupError::at(SetupStep::ReusePort))?;
        }
        if opts.reuse_address {
            socket
                .set_reuse_address(true)
                .map_err(SetupError::at(SetupStep::ReuseAddress))?;
        }
        Ok(())
    }

    fn bind(socket: &socket2::Socket, local: SocketAddr) -> Result<(), SetupError> {
        socket
            .bind(&local.into())
            .map_err(SetupError::at(SetupStep::Bind))
    }

    pub(super) fn udp_socket(
        local: SocketAddr,
        opts: SocketOptions,
        origin: crate::net::PortOrigin,
    ) -> Result<UdpSocket, SetupError> {
        let socket = new_socket(
            local.is_ipv6(),
            socket2::Type::DGRAM,
            socket2::Protocol::UDP,
            opts,
        )?;
        crate::net::bind_fanout(
            local.port(),
            origin,
            || set_reuse(&socket, opts),
            || bind(&socket, local),
        )?;
        Ok(UdpSocket::from(socket))
    }

    pub(super) fn tcp_listener(
        local: SocketAddr,
        opts: SocketOptions,
        backlog: i32,
    ) -> Result<TcpListener, SetupError> {
        let socket = new_socket(
            local.is_ipv6(),
            socket2::Type::STREAM,
            socket2::Protocol::TCP,
            opts,
        )?;
        set_reuse(&socket, opts)?;
        bind(&socket, local)?;
        socket
            .listen(backlog)
            .map_err(SetupError::at(SetupStep::Listen))?;
        Ok(TcpListener::from(socket))
    }

    pub(super) fn server_listener(local: SocketAddr) -> io::Result<TcpListener> {
        // On Windows the option lets another program take the port, so std
        // leaves it off there too.
        let opts = SocketOptions {
            reuse_address: cfg!(unix),
            ..Default::default()
        };
        Ok(tcp_listener(local, opts, super::LISTEN_BACKLOG)?)
    }

    pub(super) fn tcp_connect(
        remote: SocketAddr,
        local: Option<SocketAddr>,
        opts: SocketOptions,
        timeout: Duration,
    ) -> Result<TcpStream, TcpConnectError> {
        let socket = new_socket(
            remote.is_ipv6(),
            socket2::Type::STREAM,
            socket2::Protocol::TCP,
            opts,
        )?;
        set_reuse(&socket, opts)?;
        if let Some(local) = local {
            bind(&socket, local)?;
        }
        connect_within(&socket, remote, timeout)?;
        Ok(TcpStream::from(socket))
    }

    /// C's `USE_POLL` connect (`drvAsynIPPort.c:516-566`): non-blocking
    /// `connect()`, then `poll(POLLOUT)` and `SO_ERROR` — `WSAPoll` on WIN32
    /// (:77-79). Only `SO_ERROR` decides success, as in C — a POLLHUP from a
    /// peer that FINs straight after the accept (macOS) is still a completed
    /// handshake.
    fn connect_within(
        socket: &socket2::Socket,
        remote: SocketAddr,
        timeout: Duration,
    ) -> Result<(), TcpConnectError> {
        socket
            .set_nonblocking(true)
            .map_err(SetupError::at(SetupStep::NonBlocking))?;
        if let Err(e) = socket.connect(&remote.into()) {
            // C's `SOCK_EWOULDBLOCK || SOCK_EINPROGRESS` (:541); WIN32's
            // non-blocking connect leaves the first.
            if e.kind() != io::ErrorKind::WouldBlock && e.raw_os_error() != Some(EINPROGRESS) {
                return Err(TcpConnectError::Connect(e));
            }
            if let Err(cause) = await_connect(socket, timeout) {
                return Err(TcpConnectError::Deferred {
                    in_progress: e,
                    cause,
                });
            }
        }
        socket
            .set_nonblocking(false)
            .map_err(SetupError::at(SetupStep::NonBlocking))?;
        Ok(())
    }

    #[cfg(unix)]
    const EINPROGRESS: i32 = libc::EINPROGRESS;
    /// C's `SOCK_EINPROGRESS` on WIN32.
    #[cfg(windows)]
    const EINPROGRESS: i32 = windows_sys::Win32::Networking::WinSock::WSAEINPROGRESS;

    /// The poll half of [`connect_within`]: `Ok` once `SO_ERROR` is clear.
    fn await_connect(socket: &socket2::Socket, timeout: Duration) -> io::Result<()> {
        // The wait lasts the whole timeout, a signal or not, where C's
        // `(int)(1000 * connectTimeout)` (:547) truncates it and polls 0 for a
        // sub-millisecond one.
        if !super::poll_ready(socket, super::Readiness::Writable, Some(timeout))? {
            return Err(io::ErrorKind::TimedOut.into());
        }
        match socket.take_error()? {
            None => Ok(()),
            Some(cause) => Err(cause),
        }
    }

    pub(super) fn enable_keepalive(sock: &TcpStream) -> io::Result<()> {
        socket2::SockRef::from(sock).set_keepalive(true)
    }

    #[cfg(unix)]
    pub(super) fn set_linger(sock: &TcpStream, linger: Option<Duration>) -> io::Result<()> {
        super::so_linger(sock, linger)
    }
    #[cfg(not(unix))]
    pub(super) fn set_linger(sock: &TcpStream, linger: Option<Duration>) -> io::Result<()> {
        socket2::SockRef::from(sock).set_linger(linger)
    }

    #[cfg(unix)]
    pub(super) fn connect(socket: &TcpStream, remote: SocketAddr) -> io::Result<()> {
        socket2::SockRef::from(socket).connect(&remote.into())
    }

    pub(super) fn tcp_connect_blocking(remote: SocketAddr) -> Result<TcpStream, ConnectError> {
        let socket = socket2::Socket::new(
            socket2::Domain::for_address(remote),
            socket2::Type::STREAM,
            Some(socket2::Protocol::TCP),
        )
        .map_err(ConnectError::Local)?;
        socket
            .connect(&remote.into())
            .map_err(ConnectError::of_connect)?;
        Ok(socket.into())
    }

    pub(super) struct AcceptWaker {
        socket: socket2::Socket,
        target: SocketAddr,
    }

    impl AcceptWaker {
        pub(super) fn new(local: SocketAddr, target: SocketAddr) -> io::Result<Self> {
            let socket = new_socket(
                target.is_ipv6(),
                socket2::Type::STREAM,
                socket2::Protocol::TCP,
                SocketOptions::default(),
            )?;
            socket.set_nonblocking(true)?;
            // Closed after the accept loop has closed its end, a reset spares
            // the listener's port the TIME_WAIT a FIN would leave on it.
            socket.set_linger(Some(Duration::ZERO))?;
            // Bound now, so the dial needs no ephemeral port later.
            bind(&socket, local)?;
            Ok(Self { socket, target })
        }

        pub(super) fn wake(&self) -> io::Result<()> {
            match self.socket.connect(&self.target.into()) {
                Err(e)
                    if e.kind() != io::ErrorKind::WouldBlock
                        && e.raw_os_error() != Some(EINPROGRESS) =>
                {
                    Err(e)
                }
                _ => Ok(()),
            }
        }
    }
}

#[cfg(epics_embedded_target)]
mod sys {
    //! RTEMS: raw `libc`, because `socket2` does not build for the triple.
    //! Shapes follow `epics-ca-rs::server::blocking`, which is the
    //! proven-on-target version of this sequence.

    use super::{ConnectError, SetupError, SetupStep, SocketOptions, TcpConnectError};
    use std::io;
    use std::net::{Ipv4Addr, SocketAddr, SocketAddrV6, TcpListener, TcpStream, UdpSocket};
    use std::os::fd::{AsRawFd as _, FromRawFd, IntoRawFd, RawFd};
    use std::time::Duration;

    /// RTEMS takes C's `USE_BY` `gethostbyname` (osdSock.c:44-48); it has not
    /// been probed for the `errno` it leaves.
    pub(super) fn host_to_ip_addr(name: &str) -> Result<Ipv4Addr, io::Error> {
        super::std_host_to_ip_addr(name)
    }

    /// An fd that closes on drop, so every `?` between `socket()` and the
    /// hand-off to a `std` type releases it. Without this each early return is
    /// its own descriptor leak, which is the bug the two hand-written copies of
    /// this sequence each had to avoid by hand.
    struct OwnedFd(RawFd);

    impl std::os::fd::AsFd for OwnedFd {
        fn as_fd(&self) -> std::os::fd::BorrowedFd<'_> {
            // SAFETY: `self.0` stays open until `self` drops, which the
            // borrow cannot outlive.
            unsafe { std::os::fd::BorrowedFd::borrow_raw(self.0) }
        }
    }

    impl Drop for OwnedFd {
        fn drop(&mut self) {
            // SAFETY: `self.0` is a descriptor this type exclusively owns and
            // has not yet released.
            unsafe { libc::close(self.0) };
        }
    }

    impl OwnedFd {
        /// Give up ownership without closing, for hand-off to a `std` socket.
        fn into_raw(self) -> RawFd {
            let fd = self.0;
            std::mem::forget(self);
            fd
        }
    }

    fn last_error() -> io::Error {
        io::Error::last_os_error()
    }

    fn set_bool_opt(fd: RawFd, level: libc::c_int, opt: libc::c_int) -> io::Result<()> {
        let one: libc::c_int = 1;
        // SAFETY: `fd` is a valid open socket; `one` outlives the call and its
        // size matches the `c_int` the option expects.
        let rc = unsafe {
            libc::setsockopt(
                fd,
                level,
                opt,
                &one as *const libc::c_int as *const libc::c_void,
                std::mem::size_of::<libc::c_int>() as libc::socklen_t,
            )
        };
        if rc != 0 {
            return Err(last_error());
        }
        Ok(())
    }

    /// RTEMS has no `exec`, so there is no close-on-exec to ask for.
    #[expect(
        clippy::disallowed_methods,
        reason = "the embedded socket(2): no exec to close on"
    )]
    pub(super) fn os_socket(
        domain: libc::c_int,
        ty: libc::c_int,
        protocol: libc::c_int,
    ) -> io::Result<std::os::fd::OwnedFd> {
        // SAFETY: `socket()` returns a fresh owned descriptor or -1.
        let fd = unsafe { libc::socket(domain, ty, protocol) };
        if fd < 0 {
            return Err(last_error());
        }
        // SAFETY: `fd` was just returned by `socket()` and nothing else owns it.
        Ok(unsafe { std::os::fd::OwnedFd::from_raw_fd(fd) })
    }

    fn new_socket(
        ty: libc::c_int,
        protocol: libc::c_int,
        opts: SocketOptions,
    ) -> Result<OwnedFd, SetupError> {
        // Own it before the first fallible call below, so every `?` closes it.
        let owned = OwnedFd(
            os_socket(libc::AF_INET, ty, protocol)
                .map_err(SetupError::at(SetupStep::Create))?
                .into_raw_fd(),
        );
        let fd = owned.0;
        if opts.broadcast {
            set_bool_opt(fd, libc::SOL_SOCKET, libc::SO_BROADCAST)
                .map_err(SetupError::at(SetupStep::Broadcast))?;
        }
        Ok(owned)
    }

    /// The reuse options of `opts`; [`udp_socket`] orders them against the
    /// bind with `bind_fanout`, every other socket sets them first.
    fn set_reuse(fd: RawFd, opts: SocketOptions) -> Result<(), SetupError> {
        if opts.datagram_fanout {
            if set_bool_opt(fd, libc::SOL_SOCKET, libc::SO_REUSEPORT).is_err() {
                super::fanout_refused("SO_REUSEPORT");
            }
            if set_bool_opt(fd, libc::SOL_SOCKET, libc::SO_REUSEADDR).is_err() {
                super::fanout_refused("SO_REUSEADDR");
            }
        }
        if opts.reuse_port {
            set_bool_opt(fd, libc::SOL_SOCKET, libc::SO_REUSEPORT)
                .map_err(SetupError::at(SetupStep::ReusePort))?;
        }
        if opts.reuse_address {
            set_bool_opt(fd, libc::SOL_SOCKET, libc::SO_REUSEADDR)
                .map_err(SetupError::at(SetupStep::ReuseAddress))?;
        }
        Ok(())
    }

    /// Marshal an IPv4 `SocketAddr` into a `sockaddr_in`.
    ///
    /// IPv4 only: the target's asyn drivers are IPv4 in practice, and an IPv6
    /// address here is refused loudly rather than silently bound to the wrong
    /// family. `sin_len`, where the target's `sockaddr_in` has one, is left at
    /// the zero the `zeroed()` gives it — the same choice
    /// `epics-ca-rs::server::blocking::bind_udp_search_socket` makes, and the
    /// `socklen_t` argument is what both stacks actually read.
    fn sockaddr_in(addr: SocketAddr) -> io::Result<libc::sockaddr_in> {
        let v4 = match addr {
            SocketAddr::V4(v4) => v4,
            SocketAddr::V6(_) => {
                return Err(io::Error::new(
                    io::ErrorKind::Unsupported,
                    "IPv6 is not supported on this target",
                ));
            }
        };
        // SAFETY: `sockaddr_in` is a plain-old-data C struct for which all-zero
        // is a valid initial value.
        let mut sin: libc::sockaddr_in = unsafe { std::mem::zeroed() };
        sin.sin_family = libc::AF_INET as libc::sa_family_t;
        sin.sin_port = v4.port().to_be();
        sin.sin_addr = libc::in_addr {
            s_addr: u32::from(*v4.ip()).to_be(),
        };
        Ok(sin)
    }

    fn bind_fd(fd: RawFd, addr: SocketAddr) -> Result<(), SetupError> {
        let sin = sockaddr_in(addr).map_err(SetupError::at(SetupStep::Bind))?;
        // SAFETY: `sin` is fully initialised and the length is its exact size.
        let rc = unsafe {
            libc::bind(
                fd,
                &sin as *const libc::sockaddr_in as *const libc::sockaddr,
                std::mem::size_of::<libc::sockaddr_in>() as libc::socklen_t,
            )
        };
        if rc != 0 {
            return Err(SetupError::at(SetupStep::Bind)(last_error()));
        }
        Ok(())
    }

    pub(super) fn udp_socket(
        local: SocketAddr,
        opts: SocketOptions,
        origin: crate::net::PortOrigin,
    ) -> Result<UdpSocket, SetupError> {
        let owned = new_socket(libc::SOCK_DGRAM, libc::IPPROTO_UDP, opts)?;
        crate::net::bind_fanout(
            local.port(),
            origin,
            || set_reuse(owned.0, opts),
            || bind_fd(owned.0, local),
        )?;
        // SAFETY: a valid, exclusively-owned socket descriptor released by
        // `into_raw` precisely so `UdpSocket` becomes its sole owner.
        Ok(unsafe { UdpSocket::from_raw_fd(owned.into_raw()) })
    }

    pub(super) fn tcp_listener(
        local: SocketAddr,
        opts: SocketOptions,
        backlog: i32,
    ) -> Result<TcpListener, SetupError> {
        let owned = new_socket(libc::SOCK_STREAM, libc::IPPROTO_TCP, opts)?;
        set_reuse(owned.0, opts)?;
        bind_fd(owned.0, local)?;
        // SAFETY: `owned.0` is a valid bound socket.
        if unsafe { libc::listen(owned.0, backlog) } != 0 {
            return Err(SetupError::at(SetupStep::Listen)(last_error()));
        }
        // SAFETY: as in `udp_socket`.
        Ok(unsafe { TcpListener::from_raw_fd(owned.into_raw()) })
    }

    /// Through std, which binds IPv6 as well; a second `listen` sets the
    /// queue of a socket that listens already.
    pub(super) fn server_listener(local: SocketAddr) -> io::Result<TcpListener> {
        let listener = TcpListener::bind(local)?;
        // SAFETY: a valid listening socket, held by `listener`.
        if unsafe { libc::listen(listener.as_raw_fd(), super::LISTEN_BACKLOG) } != 0 {
            return Err(last_error());
        }
        Ok(listener)
    }

    // This module's target set is exactly {rtems} — that is what
    // `epics_embedded_target` means. `connect_fd` below is RTEMS's blocking
    // connect, so a second embedded triple fails to compile *here*, at the
    // decision, instead of silently inheriting C's no-deadline branch.
    #[cfg(not(target_os = "rtems"))]
    compile_error!(
        "epics_embedded_target gained a triple beyond rtems: choose its \
         connect_fd arm explicitly"
    );

    pub(super) fn tcp_connect(
        remote: SocketAddr,
        local: Option<SocketAddr>,
        opts: SocketOptions,
        timeout: Duration,
    ) -> Result<TcpStream, TcpConnectError> {
        let owned = new_socket(libc::SOCK_STREAM, libc::IPPROTO_TCP, opts)?;
        set_reuse(owned.0, opts)?;
        if let Some(local) = local {
            bind_fd(owned.0, local)?;
        }
        connect_fd(&owned, remote, timeout)?;
        // SAFETY: as in `udp_socket`.
        Ok(unsafe { TcpStream::from_raw_fd(owned.into_raw()) })
    }

    pub(super) fn enable_keepalive(sock: &TcpStream) -> io::Result<()> {
        use std::os::fd::AsRawFd;
        set_bool_opt(sock.as_raw_fd(), libc::SOL_SOCKET, libc::SO_KEEPALIVE)
    }

    pub(super) fn set_linger(sock: &TcpStream, linger: Option<Duration>) -> io::Result<()> {
        super::so_linger(sock, linger)
    }

    pub(super) fn tcp_connect_blocking(remote: SocketAddr) -> Result<TcpStream, ConnectError> {
        let family = if remote.is_ipv6() {
            libc::AF_INET6
        } else {
            libc::AF_INET
        };
        let socket = TcpStream::from(
            os_socket(family, libc::SOCK_STREAM, libc::IPPROTO_TCP).map_err(ConnectError::Local)?,
        );
        connect(&socket, remote).map_err(ConnectError::of_connect)?;
        Ok(socket)
    }

    pub(super) fn connect(socket: &TcpStream, remote: SocketAddr) -> io::Result<()> {
        use std::os::fd::AsRawFd;
        let fd = socket.as_raw_fd();
        // SAFETY: `with_sockaddr` passes an initialised address of the
        // length it gives, and `fd` is `socket`'s, open for the call.
        with_sockaddr(remote, |sa, len| unsafe { libc::connect(fd, sa, len) })
    }

    /// RTEMS: plain blocking connect, no deadline.
    ///
    /// C parity, not a shortcut: `__rtems__` selects `USE_SOCKTIMEOUT`
    /// (`drvAsynIPPort.c:71-72`), which compiles out both the `setNonBlock`
    /// under `USE_POLL` (`:515-524`) and the `poll(POLLOUT)` connect deadline
    /// (`:540-567`). The transfer bound C keeps there is
    /// `SO_RCVTIMEO`/`SO_SNDTIMEO`, applied by the read/write path rather than
    /// here.
    fn connect_fd(
        owned: &OwnedFd,
        remote: SocketAddr,
        _timeout: Duration,
    ) -> Result<(), TcpConnectError> {
        let sin = sockaddr_in(remote).map_err(TcpConnectError::Connect)?;
        // SAFETY: `sin` is fully initialised and the length is its exact size.
        let rc = unsafe {
            libc::connect(
                owned.0,
                &sin as *const libc::sockaddr_in as *const libc::sockaddr,
                std::mem::size_of::<libc::sockaddr_in>() as libc::socklen_t,
            )
        };
        if rc != 0 {
            return Err(TcpConnectError::Connect(last_error()));
        }
        Ok(())
    }

    /// Marshal an IPv6 `SocketAddr` into a `sockaddr_in6`, `sin6_len` left
    /// zero as [`sockaddr_in`] leaves `sin_len`.
    fn sockaddr_in6(v6: SocketAddrV6) -> libc::sockaddr_in6 {
        // SAFETY: `sockaddr_in6` is a plain-old-data C struct for which
        // all-zero is a valid initial value.
        let mut sin6: libc::sockaddr_in6 = unsafe { std::mem::zeroed() };
        sin6.sin6_family = libc::AF_INET6 as libc::sa_family_t;
        sin6.sin6_port = v6.port().to_be();
        sin6.sin6_flowinfo = v6.flowinfo();
        sin6.sin6_addr = libc::in6_addr {
            s6_addr: v6.ip().octets(),
        };
        sin6.sin6_scope_id = v6.scope_id();
        sin6
    }

    /// `call` with `addr` as the `sockaddr` of its family and its length.
    fn with_sockaddr(
        addr: SocketAddr,
        call: impl FnOnce(*const libc::sockaddr, libc::socklen_t) -> libc::c_int,
    ) -> io::Result<()> {
        let rc = match addr {
            SocketAddr::V4(_) => {
                let sin = sockaddr_in(addr)?;
                call(
                    &sin as *const libc::sockaddr_in as *const libc::sockaddr,
                    std::mem::size_of::<libc::sockaddr_in>() as libc::socklen_t,
                )
            }
            SocketAddr::V6(v6) => {
                let sin6 = sockaddr_in6(v6);
                call(
                    &sin6 as *const libc::sockaddr_in6 as *const libc::sockaddr,
                    std::mem::size_of::<libc::sockaddr_in6>() as libc::socklen_t,
                )
            }
        };
        if rc != 0 {
            return Err(last_error());
        }
        Ok(())
    }

    /// The hosted waker's socket, in raw `libc`.
    pub(super) struct AcceptWaker {
        fd: OwnedFd,
        target: SocketAddr,
    }

    impl AcceptWaker {
        pub(super) fn new(local: SocketAddr, target: SocketAddr) -> io::Result<Self> {
            let family = match target {
                SocketAddr::V4(_) => libc::AF_INET,
                SocketAddr::V6(_) => libc::AF_INET6,
            };
            let fd =
                OwnedFd(os_socket(family, libc::SOCK_STREAM, libc::IPPROTO_TCP)?.into_raw_fd());
            // SAFETY: `fd.0` is a valid open socket.
            let flags = unsafe { libc::fcntl(fd.0, libc::F_GETFL) };
            // SAFETY: as above.
            if flags < 0
                || unsafe { libc::fcntl(fd.0, libc::F_SETFL, flags | libc::O_NONBLOCK) } < 0
            {
                return Err(last_error());
            }
            let linger = libc::linger {
                l_onoff: 1,
                l_linger: 0,
            };
            // SAFETY: `fd.0` is a valid open socket; `linger` outlives the
            // call and its size is the one passed.
            let rc = unsafe {
                libc::setsockopt(
                    fd.0,
                    libc::SOL_SOCKET,
                    libc::SO_LINGER,
                    &linger as *const libc::linger as *const libc::c_void,
                    std::mem::size_of::<libc::linger>() as libc::socklen_t,
                )
            };
            if rc != 0 {
                return Err(last_error());
            }
            // SAFETY: `with_sockaddr` passes an initialised address of the
            // length it gives.
            with_sockaddr(local, |sa, len| unsafe { libc::bind(fd.0, sa, len) })?;
            Ok(Self { fd, target })
        }

        pub(super) fn wake(&self) -> io::Result<()> {
            // SAFETY: as the bind in `new`.
            let dialled = with_sockaddr(self.target, |sa, len| unsafe {
                libc::connect(self.fd.0, sa, len)
            });
            match dialled {
                Err(e) if e.raw_os_error() != Some(libc::EINPROGRESS) => Err(e),
                _ => Ok(()),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::{Ipv4Addr, SocketAddrV4};

    fn localhost(port: u16) -> SocketAddr {
        SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::LOCALHOST, port))
    }

    /// Privileged port 1: no test can bind it, so a connect is always refused.
    /// A freed ephemeral port can be taken by a concurrent test's listener.
    const DEAD_PORT: u16 = 1;

    /// C's `setsockopt(SO_LINGER)` with the whole seconds as `l_linger`,
    /// read back as C would: XNU keeps that count as clock ticks, where
    /// `SO_LINGER_SEC` would have stored seconds.
    #[cfg(all(unix, not(target_os = "rtems")))]
    #[test]
    fn set_linger_sets_so_linger_as_c_does() {
        use std::os::fd::AsRawFd as _;
        let server = TcpListener::bind(localhost(0)).expect("bind");
        let sock = TcpStream::connect(server.local_addr().expect("addr")).expect("connect");
        set_linger(&sock, Some(Duration::from_secs(300))).expect("set_linger");
        let mut linger = libc::linger {
            l_onoff: 0,
            l_linger: 0,
        };
        let mut len = std::mem::size_of::<libc::linger>() as libc::socklen_t;
        // SAFETY: `linger` is a `libc::linger` of the size passed in `len`.
        let rc = unsafe {
            libc::getsockopt(
                sock.as_raw_fd(),
                libc::SOL_SOCKET,
                libc::SO_LINGER,
                (&mut linger as *mut libc::linger).cast(),
                &mut len,
            )
        };
        assert_eq!(rc, 0, "getsockopt");
        assert_eq!((linger.l_onoff, linger.l_linger), (1, 300));
    }

    /// Zero stays a probe and `None` is `poll`'s wait-forever; a positive wait
    /// rounds up to whole milliseconds.
    #[test]
    fn poll_interval_rounds_a_fractional_millisecond_up() {
        assert_eq!(poll_interval(None), -1);
        assert_eq!(poll_interval(Some(Duration::ZERO)), 0);
        assert_eq!(poll_interval(Some(Duration::from_nanos(1))), 1);
        assert_eq!(poll_interval(Some(Duration::from_micros(500))), 1);
        assert_eq!(poll_interval(Some(Duration::from_millis(1))), 1);
        assert_eq!(poll_interval(Some(Duration::from_micros(1500))), 2);
        assert_eq!(poll_interval(Some(Duration::from_millis(250))), 250);
        assert_eq!(poll_interval(Some(Duration::MAX)), i32::MAX);
    }

    /// A wait ends at its timeout, not at the last whole millisecond before it.
    #[test]
    fn poll_ready_waits_out_a_fractional_millisecond() {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let client = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
        let _accepted = listener.accept().unwrap();

        let timeout = Duration::from_micros(1900);
        for _ in 0..20 {
            let start = std::time::Instant::now();
            let ready = poll_ready(&client, Readiness::Readable, Some(timeout)).unwrap();
            let elapsed = start.elapsed();
            assert!(!ready, "the peer sent nothing");
            assert!(elapsed >= timeout, "a 1.9 ms wait ended after {elapsed:?}");
        }
    }

    /// A read ends at the wait set last, with `None`, and the socket still
    /// gives the next datagram.
    #[test]
    fn a_datagram_read_ends_when_nothing_comes() {
        let socket = UdpSocket::bind(localhost(0)).unwrap();
        let to = socket.local_addr().unwrap();
        let mut reader = DatagramReader::new(socket, fact_budget::FACT_BUDGET).unwrap();
        // not-a-wait: the bound under test
        reader.set_wait(Duration::from_millis(20)).unwrap();
        let mut buf = [0u8; 8];

        let start = std::time::Instant::now();
        assert_eq!(reader.read(|s| s.recv(&mut buf)).unwrap(), None);
        assert!(start.elapsed() < fact_budget::FACT_BUDGET);

        reader.set_wait(fact_budget::FACT_BUDGET).unwrap();
        let sender = UdpSocket::bind(localhost(0)).unwrap();
        sender.send_to(b"next", to).unwrap();
        assert_eq!(reader.read(|s| s.recv(&mut buf)).unwrap(), Some(4));
        assert_eq!(&buf[..4], b"next");
    }

    /// A receive that finds nothing after the socket was ready ends too.
    #[test]
    fn a_datagram_read_ends_when_the_datagram_is_gone() {
        let socket = UdpSocket::bind(localhost(0)).unwrap();
        let sender = UdpSocket::bind(localhost(0)).unwrap();
        sender
            .send_to(b"gone", socket.local_addr().unwrap())
            .unwrap();
        let reader = DatagramReader::new(socket, Duration::from_millis(20)).unwrap();
        let mut taken = None;
        let read = reader.read(|s| {
            taken = Some(s.recv(&mut [0u8; 8])?);
            s.recv(&mut [0u8; 8])
        });
        assert_eq!((read.unwrap(), taken), (None, Some(4)));
    }

    /// Datagrams sent as a read's wait ends arrive once each, in order.
    #[test]
    fn a_datagram_sent_as_the_wait_ends_arrives_once() {
        const WAIT: Duration = Duration::from_millis(1);
        const SENT: u32 = 300;
        let socket = UdpSocket::bind(localhost(0)).unwrap();
        let to = socket.local_addr().unwrap();
        let reader = DatagramReader::new(socket, WAIT).unwrap();

        let (turn, turns) = std::sync::mpsc::channel();
        let sender = std::thread::spawn(move || {
            let sender = UdpSocket::bind(localhost(0)).unwrap();
            for i in 0..SENT {
                // not-a-wait: spreads the sends over the ends of the waits.
                std::thread::sleep(WAIT + Duration::from_micros(u64::from(i % 20) * 50));
                sender.send_to(&i.to_be_bytes(), to).unwrap();
                turns.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
            }
        });
        let mut buf = [0u8; 8];
        for i in 0..SENT {
            let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            let n = loop {
                if let Some(n) = reader.read(|s| s.recv(&mut buf)).unwrap() {
                    break n;
                }
                assert!(std::time::Instant::now() < deadline, "datagram {i} is lost");
            };
            assert_eq!(buf[..n], i.to_be_bytes());
            turn.send(()).unwrap();
        }
        sender.join().unwrap();
        assert_eq!(reader.read(|s| s.recv(&mut buf)).unwrap(), None);
    }

    /// Run `wait` on this thread while another sends it `SIGUSR2` every 20 ms
    /// through a handler without `SA_RESTART`, so each signal reaches the wait
    /// as `EINTR`. `wait` runs again until the handler took a signal during
    /// one of its runs. Returns how long each run took, and its result.
    #[cfg(unix)]
    fn interrupted<R>(mut wait: impl FnMut() -> R) -> Vec<(Duration, R)> {
        use std::sync::Arc;
        use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};

        static TAKEN: AtomicU32 = AtomicU32::new(0);
        extern "C" fn take(_: libc::c_int) {
            TAKEN.fetch_add(1, Ordering::SeqCst);
        }
        // SAFETY: a zeroed `sigaction` with a counting handler, no SA_RESTART.
        unsafe {
            let mut sa: libc::sigaction = std::mem::zeroed();
            sa.sa_sigaction = take as extern "C" fn(libc::c_int) as usize;
            assert_eq!(libc::sigaction(libc::SIGUSR2, &sa, std::ptr::null_mut()), 0);
        }
        // SAFETY: `pthread_self` has no preconditions.
        let me = unsafe { libc::pthread_self() };
        let done = Arc::new(AtomicBool::new(false));
        let kicker = {
            let done = Arc::clone(&done);
            std::thread::spawn(move || {
                while !done.load(Ordering::SeqCst) {
                    std::thread::sleep(Duration::from_millis(20));
                    // SAFETY: `me` is the test thread, alive until the join below.
                    unsafe { libc::pthread_kill(me, libc::SIGUSR2) };
                }
            })
        };
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let mut runs = Vec::new();
        let reached = loop {
            let before = TAKEN.load(Ordering::SeqCst);
            let start = std::time::Instant::now();
            let out = wait();
            runs.push((start.elapsed(), out));
            let reached = TAKEN.load(Ordering::SeqCst) != before;
            if reached || std::time::Instant::now() >= deadline {
                break reached;
            }
        };
        done.store(true, Ordering::SeqCst);
        kicker.join().unwrap();
        assert!(reached, "no signal reached the wait");
        runs
    }

    /// A signal does not end a wait: it lasts the whole timeout.
    #[cfg(unix)]
    #[test]
    fn a_signal_during_poll_ready_does_not_end_the_wait() {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let client = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
        let _accepted = listener.accept().unwrap();

        let timeout = Duration::from_millis(300);
        for (elapsed, ready) in
            interrupted(|| poll_ready(&client, Readiness::Readable, Some(timeout)))
        {
            assert!(matches!(ready, Ok(false)), "got {ready:?}");
            assert!(elapsed >= timeout, "a 300 ms wait ended after {elapsed:?}");
        }
    }

    /// Unix only: `WSAPoll` may end a 1 ms wait at the next clock tick (386 us
    /// on windows-x86_64, fork run 40470677640).
    #[cfg(unix)]
    #[test]
    fn poll_ready_waits_a_millisecond_for_a_sub_millisecond_timeout() {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let client = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
        let _accepted = listener.accept().unwrap();

        let start = std::time::Instant::now();
        let ready = poll_ready(
            &client,
            Readiness::Readable,
            Some(Duration::from_micros(500)),
        );
        let elapsed = start.elapsed();

        assert!(!ready.unwrap(), "the peer sent nothing");
        assert!(
            elapsed >= Duration::from_millis(1),
            "a 500 us poll must wait, not probe: {elapsed:?}"
        );
    }

    /// Rows from glibc 2.39's `getaddrinfo`, through Python's
    /// `socket.gethostbyname`, which p4p resolves a `DENY FROM` host with.
    #[test]
    fn inet_aton_reads_a_numeric_host_as_glibc_getaddrinfo() {
        for (name, want) in [
            ("1.2.3.4", Some([1, 2, 3, 4])),
            ("010.0.0.1", Some([8, 0, 0, 1])),
            ("127.1", Some([127, 0, 0, 1])),
            ("127.0.1", Some([127, 0, 0, 1])),
            ("0x7f.1", Some([127, 0, 0, 1])),
            ("0X1A.0.0.1", Some([26, 0, 0, 1])),
            ("1.0x10.3", Some([1, 16, 0, 3])),
            ("1.010.3.4", Some([1, 8, 3, 4])),
            ("0377.0377.0377.0377", Some([255, 255, 255, 255])),
            ("1.2.65535", Some([1, 2, 255, 255])),
            ("1.2.0xffff", Some([1, 2, 255, 255])),
            ("1.16777215", Some([1, 255, 255, 255])),
            ("4294967295", Some([255, 255, 255, 255])),
            ("0xffffffff", Some([255, 255, 255, 255])),
            ("037777777777", Some([255, 255, 255, 255])),
            ("0", Some([0, 0, 0, 0])),
            ("0000000000000000000000000001", Some([0, 0, 0, 1])),
            ("0x00000000000000000001", Some([0, 0, 0, 1])),
            ("4294967296", None),
            ("0xFFFFFFFFF", None),
            ("99999999999999999999999", None),
            ("1.2.65536", None),
            ("1.2.0x10000", None),
            ("1.16777216", None),
            ("256.1.1.1", None),
            ("0400.0.0.1", None),
            ("1.2.3.256", None),
            ("1.2.3.4.5", None),
            ("08.0.0.1", None),
            ("00x1", None),
            ("0x", None),
            ("0x.1", None),
            ("0xg", None),
            ("1e3", None),
            ("1..2", None),
            ("1.2.3.", None),
            (".1.2.3", None),
            ("+1.2.3.4", None),
            ("-1.2.3.4", None),
            ("1.-2.3.4", None),
            (" 1.2.3.4", None),
            ("1.2.3.4 ", None),
            ("1.2.3.4\t", None),
            ("1.2.3.4x", None),
            ("1.2.3.4:5", None),
            ("1.2.3.4\u{a0}", None),
            ("\u{661}.2.3.4", None),
            ("", None),
            ("localhost", None),
        ] {
            assert_eq!(inet_aton(name), want.map(Ipv4Addr::from), "{name:?}");
        }
    }

    /// Glibc 2.39's `getaddrinfo(AF_INET)`, through Python's
    /// `socket.gethostbyname`, answers each `NotAName` row without a lookup
    /// or with one that fails, and an OS's own resolver may not.
    #[test]
    fn a_host_reaches_the_resolver_only_as_a_name() {
        use HostText::{Address, Name, NotAName};
        let at = |a, b, c, d| Address(Ipv4Addr::new(a, b, c, d));
        for (name, want) in [
            ("010.0.0.1", at(8, 0, 0, 1)),
            ("127.1", at(127, 0, 0, 1)),
            ("::ffff:1.2.3.4", at(1, 2, 3, 4)),
            ("::FFFF:1.2.3.4", at(1, 2, 3, 4)),
            ("::ffff:0102:0304", at(1, 2, 3, 4)),
            ("0:0:0:0:0:ffff:1.2.3.4", at(1, 2, 3, 4)),
            ("::1", NotAName),
            ("::", NotAName),
            ("::1.2.3.4", NotAName),
            ("::ffff:010.2.3.4", NotAName),
            ("::ffff:1.2.3.4%0", at(1, 2, 3, 4)),
            ("::ffff:102:304%1", at(1, 2, 3, 4)),
            ("::ffff:1.2.3.4%lo", NotAName),
            ("::ffff:1.2.3.4%", NotAName),
            ("::ffff:1.2.3.4%+1", NotAName),
            ("::ffff:1.2.3.4%4294967295", at(1, 2, 3, 4)),
            ("::ffff:1.2.3.4%4294967296", NotAName),
            ("fe80::1%lo", NotAName),
            ("1.2.3.4%1", NotAName),
            ("[::1]", NotAName),
            ("1.2.3.4:5", NotAName),
            ("08.0.0.1", NotAName),
            ("256.1.1.1", NotAName),
            ("1.2.3.4.5", NotAName),
            ("1.2.3.4.", NotAName),
            ("1.2.3.0x100", NotAName),
            ("1..2", NotAName),
            ("", NotAName),
            ("localhost", Name),
            ("localhost.", Name),
            ("1host", Name),
            ("1.2.3.4x", Name),
            ("this.hostname.definitely.does.not.exist.invalid", Name),
        ] {
            assert_eq!(read_host(name), want, "{name:?}");
        }
    }

    /// Rows from libCom's own `aToIPAddr` with default port 5064.
    #[test]
    fn a_to_ip_addr_is_c_sscanf() {
        let mut rows = vec![
            ("010.0.0.1", Some("10.0.0.1:5064")),
            ("1.2.3.4:5", Some("1.2.3.4:5")),
            (" 1 . 2 . 3 . 4 ", Some("1.2.3.4:5064")),
            ("1.2.3.4 : 5064", Some("1.2.3.4:5064")),
            ("1.2.3.4 :5", Some("1.2.3.4:5")),
            ("1.2.3.4:+5", Some("1.2.3.4:5")),
            ("1.2.3.4:65535", Some("1.2.3.4:65535")),
            ("1.2.3.4:65536", None),
            ("1.2.3.4:5064x", None),
            ("1.2.3.4:5 6", None),
            ("1.2.3.4:", None),
            ("1.2.3.256", None),
            ("-1.2.3.4", None),
            ("16909060", Some("1.2.3.4:5064")),
            ("16909060:5064", Some("1.2.3.4:5064")),
            ("4294967295", Some("255.255.255.255:5064")),
            ("localhost", Some("127.0.0.1:5064")),
            (" localhost", Some("127.0.0.1:5064")),
            ("localhost:5065", Some("127.0.0.1:5065")),
            ("localhost:5065 x", None),
            ("localhost:-1", None),
            ("::1", None),
            ("fe80::1", None),
            ("", None),
        ];
        if std::ffi::c_ulong::BITS == 64 {
            rows.extend([
                ("1.2.3.4:4294972360", Some("1.2.3.4:5064")),
                ("4294967306.0.0.1", Some("10.0.0.1:5064")),
                ("-4294967286.0.0.1", Some("10.0.0.1:5064")),
                ("4294967296", None),
                ("16909060:4294972360", Some("1.2.3.4:5064")),
                ("localhost:4294972360", Some("127.0.0.1:5064")),
            ]);
        }
        for (s, want) in rows {
            let got = a_to_ip_addr(s, 5064).map(|(a, _)| a.to_string());
            assert_eq!(got.as_deref(), want, "{s:?}");
        }
        assert_eq!(a_to_ip_addr(" localhost", 0).unwrap().1, Some("localhost"));
        assert_eq!(a_to_ip_addr("16909060:1", 0).unwrap().1, None);
    }

    /// Read the flag back off the socket, because "the call returned `Ok`" and
    /// "the option is on" are different claims — C checks the `setsockopt`
    /// status and this checks the state that status is supposed to mean.
    #[cfg(unix)]
    #[test]
    fn enable_keepalive_actually_sets_so_keepalive() {
        use std::os::fd::AsRawFd;

        let listener = tcp_listener(localhost(0), SocketOptions::REUSE_ADDRESS, 4).unwrap();
        let port = listener.local_addr().unwrap().port();
        let client = TcpStream::connect(localhost(port)).unwrap();
        let (accepted, _) = listener.accept().unwrap();

        let mut before: libc::c_int = 0;
        let mut len = std::mem::size_of::<libc::c_int>() as libc::socklen_t;
        // SAFETY: `accepted` owns a live socket for the borrow; `before`/`len`
        // are sized as SO_KEEPALIVE's `c_int` optval expects.
        let rc = unsafe {
            libc::getsockopt(
                accepted.as_raw_fd(),
                libc::SOL_SOCKET,
                libc::SO_KEEPALIVE,
                std::ptr::addr_of_mut!(before).cast(),
                &mut len,
            )
        };
        assert_eq!(rc, 0, "getsockopt failed: {}", io::Error::last_os_error());
        assert_eq!(before, 0, "the fixture must start with the option off");

        enable_keepalive(&accepted).expect("SO_KEEPALIVE");

        let mut after: libc::c_int = 0;
        // SAFETY: as above.
        let rc = unsafe {
            libc::getsockopt(
                accepted.as_raw_fd(),
                libc::SOL_SOCKET,
                libc::SO_KEEPALIVE,
                std::ptr::addr_of_mut!(after).cast(),
                &mut len,
            )
        };
        assert_eq!(rc, 0, "getsockopt failed: {}", io::Error::last_os_error());
        assert_ne!(after, 0, "SO_KEEPALIVE not enabled");
        drop(client);
    }

    #[test]
    fn udp_binds_and_reports_its_port() {
        let sock = udp_socket(localhost(0), SocketOptions::default()).unwrap();
        assert_ne!(sock.local_addr().unwrap().port(), 0);
    }

    /// The invariant the whole module exists for: two fanout sockets share
    /// one port, the first on a number it chose.
    #[test]
    fn fanout_options_let_two_sockets_share_a_port() {
        let first = udp_socket(localhost(0), SocketOptions::FANOUT).unwrap();
        let port = first.local_addr().unwrap().port();
        let second = udp_socket(localhost(port), SocketOptions::FANOUT).unwrap();
        assert_eq!(second.local_addr().unwrap().port(), port);
    }

    /// The negative half: without the options the same second bind must fail.
    /// Read as a pair with the test above, this is what proves the options are
    /// doing the work rather than the platform being permissive.
    #[test]
    fn without_fanout_options_a_shared_port_is_refused() {
        let first = udp_socket(localhost(0), SocketOptions::default()).unwrap();
        let port = first.local_addr().unwrap().port();
        assert!(udp_socket(localhost(port), SocketOptions::default()).is_err());
    }

    /// A fanout `bind(0)` never lands on a number a same-user fanout socket
    /// holds: with the options set first, Linux hands out such a number about
    /// one time in fifteen against 2000 holders (`net::bind_fanout`).
    #[cfg(unix)]
    #[test]
    fn a_fanout_bind_zero_is_never_a_strangers_number() {
        let any = |port| SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, port));
        let held: Vec<_> = (0..2000)
            .map(|_| {
                let s = socket2::Socket::new(
                    socket2::Domain::IPV4,
                    socket2::Type::DGRAM,
                    Some(socket2::Protocol::UDP),
                )
                .unwrap();
                s.set_reuse_address(true).unwrap();
                s.set_reuse_port(true).unwrap();
                s.bind(&any(0).into()).unwrap();
                s
            })
            .collect();
        let theirs: std::collections::HashSet<u16> = held
            .iter()
            .map(|s| s.local_addr().unwrap().as_socket().unwrap().port())
            .collect();
        for _ in 0..200 {
            let port = udp_socket(any(0), SocketOptions::FANOUT)
                .unwrap()
                .local_addr()
                .unwrap()
                .port();
            assert!(!theirs.contains(&port), "bound {port}, a stranger's");
        }
    }

    #[test]
    fn tcp_listener_accepts_a_connect() {
        let listener = tcp_listener(localhost(0), SocketOptions::REUSE_ADDRESS, 8).unwrap();
        let addr = listener.local_addr().unwrap();
        let joiner = std::thread::spawn(move || listener.accept().map(|(s, _)| s));
        let client =
            tcp_connect(addr, None, SocketOptions::default(), Duration::from_secs(5)).unwrap();
        let accepted = joiner.join().unwrap().unwrap();
        assert_eq!(accepted.local_addr().unwrap().port(), addr.port());
        assert_eq!(client.peer_addr().unwrap().port(), addr.port());
    }

    /// Every connect up to the kernel's own cap completes while nothing
    /// accepts, on both families.
    // Linux only: the others cap the queue at 128 themselves.
    #[cfg(target_os = "linux")]
    #[test]
    fn server_listener_queues_what_the_kernel_allows() {
        let cap = std::fs::read_to_string("/proc/sys/net/core/somaxconn").unwrap();
        let burst = cap.trim().parse::<usize>().unwrap().min(400);
        for local in ["127.0.0.1:0", "[::1]:0"] {
            let listener = match server_listener(local.parse().unwrap()) {
                Err(e) if local.starts_with('[') => {
                    eprintln!("no {local} here: {e}");
                    continue;
                }
                bound => bound.unwrap(),
            };
            let addr = listener.local_addr().unwrap();
            let queued: Vec<_> = (0..burst)
                .map_while(|_| TcpStream::connect_timeout(&addr, fact_budget::FACT_BUDGET).ok())
                .collect();
            assert_eq!(queued.len(), burst, "{local}");
        }
    }

    /// The options are std's: a port whose connections are in TIME_WAIT binds
    /// again, one that is listened on does not.
    #[test]
    fn server_listener_takes_a_port_as_std_does() {
        let listener = server_listener(localhost(0)).unwrap();
        let addr = listener.local_addr().unwrap();
        let held = server_listener(addr).expect_err("bound twice");
        assert!(crate::net::bind_falls_back(&held), "{held}");
        let client = TcpStream::connect(addr).unwrap();
        // This end closes first, so it is the one in TIME_WAIT.
        drop(listener.accept().unwrap());
        std::io::copy(&mut &client, &mut std::io::sink()).unwrap();
        drop((client, listener));
        server_listener(addr).expect("bind over TIME_WAIT");
    }

    /// A connect to a port nothing listens on must fail rather than hang.
    #[test]
    fn tcp_connect_to_a_closed_port_fails() {
        let r = tcp_connect(
            localhost(DEAD_PORT),
            None,
            SocketOptions::default(),
            Duration::from_secs(5),
        );
        assert!(r.is_err());
    }

    /// The decided split of a connect's errno: this host running short or
    /// refusing is local whenever it comes, but for a late `EACCES` on the
    /// Linux kernel, which is the path's; a refusal, a timeout, an unreachable
    /// peer or network is the remote end's.
    #[test]
    fn a_connect_errno_is_local_only_when_this_host_ran_short_or_refused() {
        #[cfg(unix)]
        let (local, local_until_deferred, remote): (&[i32], &[i32], &[i32]) = (
            &[
                libc::EADDRNOTAVAIL,
                libc::EAGAIN,
                libc::ENOBUFS,
                libc::ENOMEM,
                libc::EMFILE,
                libc::ENFILE,
                libc::EPERM,
                #[cfg(not(any(target_os = "linux", target_os = "android")))]
                libc::EACCES,
            ],
            &[
                #[cfg(any(target_os = "linux", target_os = "android"))]
                libc::EACCES,
            ],
            &[
                libc::ECONNREFUSED,
                libc::ETIMEDOUT,
                libc::EHOSTUNREACH,
                libc::ENETUNREACH,
            ],
        );
        #[cfg(windows)]
        let (local, local_until_deferred, remote): (&[i32], &[i32], &[i32]) = {
            use windows_sys::Win32::Networking::WinSock as ws;
            (
                &[
                    ws::WSAEADDRNOTAVAIL,
                    ws::WSAENOBUFS,
                    ws::WSA_NOT_ENOUGH_MEMORY,
                    ws::WSAEMFILE,
                    ws::WSAEACCES,
                ],
                &[],
                &[
                    ws::WSAECONNREFUSED,
                    ws::WSAETIMEDOUT,
                    ws::WSAEHOSTUNREACH,
                    ws::WSAENETUNREACH,
                ],
            )
        };
        let is_local = |got: &ConnectError| matches!(got, ConnectError::Local(_));
        for (codes, at_connect, deferred) in [
            (local, true, true),
            (local_until_deferred, true, false),
            (remote, false, false),
        ] {
            for &code in codes {
                let got = ConnectError::of_connect(io::Error::from_raw_os_error(code));
                assert_eq!(is_local(&got), at_connect, "connect() {code}: {got:?}");
                let got = ConnectError::of_deferred(io::Error::from_raw_os_error(code));
                assert_eq!(is_local(&got), deferred, "SO_ERROR {code}: {got:?}");
            }
        }
    }

    /// A tokio dial's refusal is the remote end's, and one that connects
    /// carries bytes.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn tcp_connect_tokio_blames_a_refusal_on_the_remote_end() {
        let refused = tcp_connect_tokio(localhost(DEAD_PORT)).await;
        assert!(
            matches!(
                &refused,
                Err(ConnectError::Remote(e)) if e.kind() == io::ErrorKind::ConnectionRefused
            ),
            "{:?}",
            refused.err()
        );
        let listener = tcp_listener(localhost(0), SocketOptions::default(), 8).unwrap();
        let mut stream = tcp_connect_tokio(listener.local_addr().unwrap())
            .await
            .expect("a listener answers");
        let (mut server, _) = listener.accept().unwrap();
        tokio::io::AsyncWriteExt::write_all(&mut stream, b"hi")
            .await
            .unwrap();
        let mut got = [0u8; 2];
        std::io::Read::read_exact(&mut server, &mut got).unwrap();
        assert_eq!(&got, b"hi");
    }

    /// A tokio dial that cannot open its socket is this process's failure.
    #[cfg(all(tokio_backend, unix))]
    #[test]
    fn tcp_connect_tokio_blames_a_socket_it_cannot_open_on_this_process() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        let listener = tcp_listener(localhost(0), SocketOptions::default(), 8).unwrap();
        let addr = listener.local_addr().unwrap();
        let got = {
            let _held = own_process::NoFdLeft::hold();
            runtime.block_on(tcp_connect_tokio(addr))
        };
        assert!(
            matches!(&got, Err(ConnectError::Local(e)) if e.raw_os_error() == Some(libc::EMFILE)),
            "{:?}",
            got.err()
        );
    }

    /// A blocking dial's refusal is the remote end's.
    #[test]
    fn tcp_connect_blocking_blames_a_refusal_on_the_remote_end() {
        let refused = tcp_connect_blocking(localhost(DEAD_PORT));
        assert!(
            matches!(
                &refused,
                Err(ConnectError::Remote(e)) if e.kind() == io::ErrorKind::ConnectionRefused
            ),
            "{:?}",
            refused.err()
        );
        let listener = tcp_listener(localhost(0), SocketOptions::default(), 8).unwrap();
        tcp_connect_blocking(listener.local_addr().unwrap()).expect("a listener answers");
    }

    /// A blocking dial that cannot open its socket is this process's failure.
    /// The fd limit is the process's, so it runs in a process of its own.
    #[cfg(unix)]
    #[test]
    fn tcp_connect_blocking_blames_a_socket_it_cannot_open_on_this_process() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let listener = tcp_listener(localhost(0), SocketOptions::default(), 8).unwrap();
        let addr = listener.local_addr().unwrap();
        let got = {
            let _held = own_process::NoFdLeft::hold();
            tcp_connect_blocking(addr)
        };
        assert!(
            matches!(&got, Err(ConnectError::Local(e)) if e.raw_os_error() == Some(libc::EMFILE)),
            "{:?}",
            got.err()
        );
    }

    /// The refusal arrives through `SO_ERROR` after `connect()` said
    /// EINPROGRESS, and both halves survive: asyn prints the first
    /// (drvAsynIPPort.c:534-539, :568-571). Linux defers a loopback refusal;
    /// other stacks may refuse in `connect()` itself.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_refusal_found_by_the_poll_keeps_connect_s_own_errno() {
        let err = tcp_connect(
            localhost(DEAD_PORT),
            None,
            SocketOptions::default(),
            Duration::from_secs(5),
        )
        .unwrap_err();
        match &err {
            TcpConnectError::Deferred { in_progress, cause } => {
                assert_eq!(in_progress.raw_os_error(), Some(libc::EINPROGRESS));
                assert_eq!(cause.kind(), io::ErrorKind::ConnectionRefused);
            }
            other => panic!("expected Deferred, got {other:?}"),
        }
        assert_eq!(err.sockerr().raw_os_error(), Some(libc::EINPROGRESS));
    }

    /// A signal does not end the connect poll: the connect waits out its
    /// timeout, where C's single `poll` fails it on `EINTR`
    /// (drvAsynIPPort.c:555).
    #[cfg(target_os = "linux")]
    #[test]
    fn a_signal_during_the_connect_poll_does_not_end_it() {
        // A full accept queue drops further SYNs, so the next connect pends.
        let listener = tcp_listener(localhost(0), SocketOptions::default(), 0).unwrap();
        let addr = listener.local_addr().unwrap();
        let mut queued = Vec::new();
        loop {
            match tcp_connect(
                addr,
                None,
                SocketOptions::default(),
                Duration::from_millis(200),
            ) {
                Ok(s) => queued.push(s),
                Err(TcpConnectError::Deferred { cause, .. })
                    if cause.kind() == io::ErrorKind::TimedOut =>
                {
                    break;
                }
                Err(e) => panic!("filling the accept queue: {e}"),
            }
        }

        let timeout = Duration::from_secs(1);
        for (elapsed, err) in
            interrupted(|| tcp_connect(addr, None, SocketOptions::default(), timeout).unwrap_err())
        {
            match &err {
                TcpConnectError::Deferred { in_progress, cause } => {
                    assert_eq!(in_progress.raw_os_error(), Some(libc::EINPROGRESS));
                    assert_eq!(cause.kind(), io::ErrorKind::TimedOut, "got {cause:?}");
                }
                other => panic!("expected Deferred, got {other:?}"),
            }
            assert!(elapsed >= timeout, "a 1 s connect ended after {elapsed:?}");
        }
    }

    /// connect() failing outright is C's `sockerrmsg` with no poll behind it
    /// (drvAsynIPPort.c:534-539): a multicast destination is unreachable at once.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_connect_that_fails_at_once_is_not_deferred() {
        let remote = SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::new(224, 0, 0, 1), 1));
        match tcp_connect(
            remote,
            None,
            SocketOptions::default(),
            Duration::from_secs(5),
        ) {
            Err(TcpConnectError::Connect(e)) => {
                assert_eq!(e.raw_os_error(), Some(libc::ENETUNREACH));
            }
            other => panic!("expected Connect, got {other:?}"),
        }
    }

    /// The bounded connect switches the socket non-blocking for its poll; the
    /// stream handed back is blocking again, like any `TcpStream::connect`.
    /// That is libcom's contract, not C's (asyn keeps its fd non-blocking and
    /// sets that mode itself after the connect).
    #[cfg(unix)]
    #[test]
    fn tcp_connect_returns_a_blocking_stream() {
        use std::os::fd::AsRawFd;

        let listener = tcp_listener(localhost(0), SocketOptions::default(), 8).unwrap();
        let client = tcp_connect(
            listener.local_addr().unwrap(),
            None,
            SocketOptions::default(),
            Duration::from_secs(5),
        )
        .unwrap();
        // SAFETY: F_GETFL on a live fd owned by `client`.
        let flags = unsafe { libc::fcntl(client.as_raw_fd(), libc::F_GETFL) };
        assert!(flags >= 0);
        assert_eq!(flags & libc::O_NONBLOCK, 0);
    }

    #[test]
    fn tcp_connect_honours_a_local_bind() {
        let listener = tcp_listener(localhost(0), SocketOptions::REUSE_ADDRESS, 8).unwrap();
        let addr = listener.local_addr().unwrap();
        let joiner = std::thread::spawn(move || listener.accept().map(|(s, _)| s));
        let client = tcp_connect(
            addr,
            Some(localhost(0)),
            SocketOptions::REUSE_ADDRESS,
            Duration::from_secs(5),
        )
        .unwrap();
        let accepted = joiner.join().unwrap().unwrap();
        assert_eq!(
            accepted.peer_addr().unwrap().port(),
            client.local_addr().unwrap().port()
        );
    }

    /// The peer `listener`'s accept returns, the accept parked on its own
    /// thread before `wake` runs.
    fn woken_accept(listener: TcpListener, wake: impl FnOnce()) -> SocketAddr {
        use fact_budget::FACT_BUDGET;
        let (peer_tx, peer) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let _ = peer_tx.send(listener.accept().map(|(_, from)| from));
        });
        wake();
        peer.recv_timeout(FACT_BUDGET)
            .expect("the accept never woke")
            .expect("accept")
    }

    /// Windows cannot dial `0.0.0.0`; a wildcard listener is reached at the
    /// loopback of its family.
    #[test]
    fn an_accept_waker_wakes_a_wildcard_listener_from_its_loopback() {
        use std::net::{IpAddr, Ipv6Addr};
        let mut wildcards = vec![IpAddr::from(Ipv4Addr::UNSPECIFIED)];
        if TcpListener::bind((Ipv6Addr::LOCALHOST, 0)).is_ok() {
            wildcards.push(Ipv6Addr::UNSPECIFIED.into());
        }
        for wildcard in wildcards {
            let listener = TcpListener::bind((wildcard, 0)).unwrap();
            let waker = AcceptWaker::new(listener.local_addr().unwrap()).unwrap();
            let peer = woken_accept(listener, || waker.wake().expect("wake"));
            assert!(peer.ip().is_loopback(), "{wildcard}: woken from {peer}");
        }
    }

    /// Without its scope a link-local address names no interface, and nothing
    /// binds or dials it.
    #[test]
    fn an_accept_waker_wakes_a_link_local_listener() {
        let nics = crate::net::all_external().unwrap_or_default();
        let Some(listener) = nics.into_iter().find_map(|nic| {
            let ip = nic.v6.filter(std::net::Ipv6Addr::is_unicast_link_local)?;
            TcpListener::bind(std::net::SocketAddrV6::new(ip, 0, 0, nic.index)).ok()
        }) else {
            crate::stderr_println!("skipped: this host has no link-local IPv6 address");
            return;
        };
        let addr = listener.local_addr().unwrap();
        let waker = AcceptWaker::new(addr).unwrap();
        let mut peer = woken_accept(listener, || waker.wake().expect("wake"));
        peer.set_port(addr.port());
        assert_eq!(peer, addr);
    }

    /// A process out of descriptors cannot open the socket a stop would
    /// wake its accept with; a waker opened while it could still wakes it.
    #[cfg(target_os = "linux")]
    #[test]
    fn an_accept_waker_wakes_an_accept_with_no_descriptor_left() {
        if own_process::rerun_on_loopback() {
            return;
        }
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let addr = listener.local_addr().unwrap();
        let waker = AcceptWaker::new(addr).unwrap();

        let limit = libc::rlimit {
            rlim_cur: 64,
            rlim_max: 64,
        };
        // SAFETY: a valid `rlimit` for the call; this process is the
        // test's own, so the limit binds nothing else.
        assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_NOFILE, &limit) }, 0);
        let mut hogs = Vec::new();
        let full = loop {
            match std::fs::File::open("/dev/null") {
                Ok(f) => hogs.push(f),
                Err(e) => break e,
            }
        };
        assert_eq!(full.raw_os_error(), Some(libc::EMFILE));
        let dial = TcpStream::connect(addr).map(drop);
        assert_eq!(dial.map_err(|e| e.raw_os_error()), Err(Some(libc::EMFILE)));
        waker.wake().expect("wake with no descriptor left");
        drop(hogs);

        let peer = woken_accept(listener, || {});
        assert_eq!(peer.ip(), Ipv4Addr::LOCALHOST);
    }
}
