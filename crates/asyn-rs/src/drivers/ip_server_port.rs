//! TCP server-mode IP port driver (drvAsynIPServerPort equivalent).
//!
//! Mirrors C asyn's `drvAsynIPServerPortConfigure` PR #148/#109. Where
//! [`super::ip_port::DrvAsynIPPort`] dials out to a remote endpoint as
//! a TCP/UDP client, this driver listens on a local port, accepts
//! incoming connections, and routes their traffic through the asyn
//! framework as `asynOctet` channels — useful for IOC-as-server
//! protocols (e.g. a motor controller that initiates the connection
//! to the IOC, reverse-protocol gateways, scripted test harnesses).
//!
//! # Configuration string
//!
//! `"host:port [TCP|UDP]"` — matches C `drvAsynIPServerPort.c`
//! `sscanf(":%u %5s", &portNumber, protocol)` (lines 580-600). Only
//! `tcp` (default) / `udp` are accepted as the protocol token; there is
//! **no `SO_REUSEPORT` token in upstream C asyn** (earlier versions of
//! this module accepted one — removed for parity). `SO_REUSEADDR` is set
//! unconditionally on the listening socket (`drvAsynIPServerPort.c:448`).
//! In **UDP** mode the socket additionally enables `SO_REUSEPORT` for
//! datagram fanout — C calls `epicsSocketEnableAddressUseForDatagramFanout`
//! for `SOCK_DGRAM` (`drvAsynIPServerPort.c:444-447`) so multiple IOCs can
//! share the port; the TCP listener does not.
//!
//! - `host` may be empty / `"0.0.0.0"` (all IPv4), `"localhost"` (also
//!   all IPv4 — C does not map it to loopback), a bind IP, or a hostname.
//!
//! # Connection lifecycle
//!
//! Each accepted client maps to an `addr` slot starting at 0. When the
//! connection closes, the slot is freed and reusable. Reads/writes
//! address a slot via [`crate::user::AsynUser::addr`]. The `addr=-1`
//! sentinel (broadcast) writes to every connected client.
//!
//! # UDP server mode (C-asyn `drvAsynSerial/drvAsynIPServerPort.c`)
//!
//! With protocol `Udp`, the server binds a UDP socket and a worker
//! thread loops `recv` (the source address is intentionally
//! discarded — C asyn calls `recvfrom(fd, buf, size, 0, NULL, NULL)`
//! at line 311) into a single shared buffer. `read_octet` drains the
//! buffer non-blocking — when the buffer is empty it returns `0`
//! bytes immediately rather than blocking, mirroring the C "if
//! `(UDPbufferPos == 0) && (UDPbufferSize == 0)` then sleep 1ms,
//! return 0" pattern (line 190). `write_octet` always errors —
//! `writeIt` in C is a one-line `return asynError;` (line 251).
//! There is no per-peer slot table; UDP server is a port-wide
//! "what arrived last on the socket" cache.

use std::io::{Read, Write};
use std::net::{IpAddr, Shutdown, SocketAddr, TcpListener, TcpStream, UdpSocket};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime};

// parking_lot::Mutex — consistent with the rest of asyn-rs and
// poison-tolerant: a panic in a worker thread cannot poison the lock
// and take out the port (std::sync::Mutex would).
use epics_libcom_rs::runtime::socket;
use epics_libcom_rs::runtime::time::deadline_from_now;
use parking_lot::{Mutex, MutexGuard};

use crate::asyn_trace;
use crate::drivers::errno_text;
use crate::drivers::ip_port::{
    DrvAsynIPPort, OWNED_NONBLOCKING, SendWithoutParking, WaitWritable, WritePass,
    is_nonfatal_read_timeout, maxchars_zero_error, nonblock_failure_text, socket_poll_timeout,
    write_pass, write_timeout, write_with_retry,
};
use crate::drivers::option_parse::{parse_yn_option, sscanf_uint_prefix};
use crate::error::{AsynError, AsynResult, AsynStatus};
use crate::exception::AsynException;
use crate::interfaces::InterfaceType;
use crate::interpose::{EomReason, OctetReadResult};
use crate::interrupt::{InterruptManager, InterruptValue, OctetFanOut};
use crate::param::ParamValue;
use crate::port::InterfaceMask;
use crate::port::{ExceptionAnnouncer, LinkEdges, PortDriver, PortDriverBase, PortFlags};
use crate::port_handle::WeakPortHandle;
use crate::trace::{TraceManager, TraceMask};
use crate::user::AsynUser;

/// Maximum simultaneous accepted clients. Keeps the slot table
/// bounded.
///
/// C asyn `drvAsynIPServerPortConfigure` has **no implicit max-clients
/// default** — the caller must pass `maxClients` explicitly as the
/// third iocsh argument (`drvAsynIPServerPort.c:750` —
/// `iocshArg "max clients"`). Rust callers that construct via
/// [`IpServerConfig::parse`] inherit this constant; callers that
/// build `IpServerConfig` directly can override
/// [`IpServerConfig::max_clients`]. 64 picked to fit modern
/// multi-instrument hosts without forcing every caller to invent
/// a value.
pub const DEFAULT_MAX_CLIENTS: usize = 64;

/// IPv4 datagram payload cap from C asyn `THEORETICAL_UDP_MAX_SIZE`
/// (line 83 of drvAsynIPServerPort.c). 65507 = 65535 minus IPv4
/// header (20) and UDP header (8). Matches the largest datagram the
/// kernel will hand us in one `recvfrom`.
pub const UDP_MAX_DATAGRAM: usize = 65507;

/// Server-mode transport protocol — TCP (multi-client slot table)
/// or UDP (single shared cache, no per-peer state). Matches the
/// `socketType` field branch in C asyn drvAsynIPServerPort.c
/// (`SOCK_STREAM` vs `SOCK_DGRAM`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum IpServerProtocol {
    #[default]
    Tcp,
    /// UDP receiver. C asyn calls `recvfrom(fd, buf, size, 0, NULL,
    /// NULL)` — **source address discarded** — into a single shared
    /// buffer. `read_octet` drains; `write_octet` is a no-op error.
    Udp,
}

/// C `createServerSocket`'s text for each setup call that fails
/// (drvAsynIPServerPort.c:412-478); `server_info` is C's `tty->serverInfo`.
fn server_setup_failure_text(server_info: &str, e: &socket::SetupError) -> String {
    let err = errno_text(&e.error);
    match e.step {
        socket::SetupStep::Create => format!("Can't create socket: {err}"),
        // C's own SO_REUSEADDR call (:448-454); the fanout helper's earlier
        // one only logs.
        socket::SetupStep::ReuseAddress => {
            format!("Error calling setsockopt {server_info}: {err}")
        }
        socket::SetupStep::Bind => format!("Error in binding {server_info}: {err}"),
        // Two spaces, as C has them (:467-469).
        socket::SetupStep::Listen => format!("Error calling listen() on {server_info}:  {err}"),
        // None is requested on a server socket: the fanout helper's options
        // log and never fail (drvAsynIPServerPort.c:444-447).
        socket::SetupStep::Broadcast
        | socket::SetupStep::ReusePort
        | socket::SetupStep::NonBlocking => {
            format!("Error calling setsockopt {server_info}: {err}")
        }
    }
}

/// Configuration parsed from a `drvAsynIPServerPortConfigure`-style spec.
#[derive(Debug, Clone)]
pub struct IpServerConfig {
    /// Bind address (`0.0.0.0` to accept on every interface, or a
    /// specific NIC IP / `127.0.0.1` for loopback-only).
    pub bind_host: String,
    /// Bind TCP/UDP port. `0` requests an OS-assigned ephemeral port —
    /// useful for tests; the actual port can be queried via
    /// [`DrvAsynIPServerPort::local_port`] post-bind.
    pub bind_port: u16,
    /// Transport protocol — TCP listener or UDP receiver.
    pub protocol: IpServerProtocol,
    /// Slot table cap — see [`DEFAULT_MAX_CLIENTS`]. Ignored in UDP
    /// mode (no per-peer slots).
    pub max_clients: usize,
    /// C `tty->noProcessEos` — the sixth `drvAsynIPServerPortConfigure`
    /// argument, whose ONLY use in C is to be handed to each child port's
    /// `drvAsynIPPortConfigure` (drvAsynIPServerPort.c:709-715). It lives on the
    /// server's config because that is what it governs: whether the ports the
    /// server creates get C's default EOS interpose. A server therefore cannot
    /// exist without having decided its children's EOS policy.
    pub no_process_eos: bool,
    /// Per-accepted-connection read timeout. Affects the worker
    /// task's `set_read_timeout`; defaults to no timeout (block until
    /// data or EOF).
    pub read_timeout: Option<Duration>,
}

impl IpServerConfig {
    /// Parse a `drvAsynIPServerPortConfigure`-style spec.
    ///
    /// Syntax: `"host:port [tcp|udp]"`, read as C reads it: the host up to the
    /// first colon, then `sscanf(cp, ":%u %5s", &portNumber, protocol)`
    /// (`drvAsynIPServerPort.c:602-603`), so `"host:5025udp"` is UDP. Only
    /// `tcp` (default) and `udp` are accepted (:612-621). The IPv6 bracket form
    /// `[::]:port` is an rs addition.
    pub fn parse(spec: &str) -> AsynResult<Self> {
        let trimmed = spec.trim();
        let (host, after) = if let Some(rest) = trimmed.strip_prefix('[') {
            let end = rest.find(']').ok_or_else(|| AsynError::Status {
                status: AsynStatus::Error,
                message: format!("missing closing bracket in IPv6 address: '{spec}'"),
            })?;
            let after = rest[end + 1..]
                .strip_prefix(':')
                .ok_or_else(|| AsynError::Status {
                    status: AsynStatus::Error,
                    message: format!("missing port after bracketed IPv6 address: '{spec}'"),
                })?;
            (&rest[..end], after)
        } else {
            trimmed.split_once(':').ok_or_else(|| AsynError::Status {
                status: AsynStatus::Error,
                message: format!("missing port in '{spec}' (expected host:port)"),
            })?
        };
        let invalid_port = || AsynError::Status {
            status: AsynStatus::Error,
            message: format!("invalid port in '{spec}'"),
        };
        let (port, end) = sscanf_uint_prefix(after).ok_or_else(invalid_port)?;
        // C defect not copied: `htons(tty->portNumber)` (:422) truncates, so
        // 70000 binds 4464. A value outside `u16` is refused.
        let port = u16::try_from(port).map_err(|_| invalid_port())?;

        // `" %5s"`: the next whitespace-delimited run, which may touch the port.
        let mut rest = after[end..].split_whitespace();
        let protocol = match rest.next() {
            None => IpServerProtocol::Tcp,
            Some(token) => match token.to_ascii_lowercase().as_str() {
                "tcp" => IpServerProtocol::Tcp,
                "udp" => IpServerProtocol::Udp,
                _ => {
                    return Err(AsynError::Status {
                        status: AsynStatus::Error,
                        message: format!(
                            "unknown protocol token '{token}' in '{spec}' (expected tcp or udp)"
                        ),
                    });
                }
            },
        };
        if rest.next().is_some() {
            // Intentionally stricter than C: `sscanf(":%u %5s", ...)`
            // (drvAsynIPServerPort.c:603) reads the port and one protocol
            // token and silently ignores any trailing garbage. Rejecting
            // it surfaces config typos instead of swallowing them; no
            // valid C spec carries extra tokens.
            return Err(AsynError::Status {
                status: AsynStatus::Error,
                message: format!("unexpected tokens after host:port in '{spec}'"),
            });
        }

        Ok(Self {
            bind_host: host.to_string(),
            bind_port: port,
            protocol,
            max_clients: DEFAULT_MAX_CLIENTS,
            // C's default: `drvAsynIPServerPortConfigure` with a zero/omitted
            // noProcessEos gives every child the EOS interpose.
            no_process_eos: false,
            read_timeout: None,
        })
    }
}

/// A socket failure on a client slot, and what it did to the slot.
///
/// The `closed` half is not advice: [`ClientSlot::read_or_close`] /
/// [`ClientSlot::write_or_close`] have *already* dropped the socket when it is
/// set — C decides the teardown and the reported status in one statement
/// (drvAsynIPPort.c:851-860), so no caller can take the error and forget the
/// `closeConnection`. The disconnect exception is the child port's alone: the
/// slot's cell is its `connected` flag, and the edge is published by its actor.
struct SlotFailure {
    closed: bool,
    error: AsynError,
}

/// A slot read that succeeded: the bytes it moved, and whether it was the
/// peer's close.
struct SlotRead {
    n: usize,
    /// C's `recv() == 0` on a stream (drvAsynIPPort.c:869-875): the read ran
    /// `closeConnection`, as a failure's `closed` does, and is still
    /// `asynSuccess`, with no bytes and END.
    peer_closed: bool,
}

impl SlotRead {
    /// C `readIt`'s eomReason (:869-882): END for the close, CNT when the
    /// read filled the `maxchars` buffer.
    fn eom(&self, maxchars: usize) -> EomReason {
        let mut eom = EomReason::empty();
        if self.peer_closed {
            eom |= EomReason::END;
        }
        if self.n >= maxchars {
            eom |= EomReason::CNT;
        }
        eom
    }
}

impl SlotFailure {
    /// The socket survives — C's `asynTimeout` branch, and the pre-socket
    /// refusals (`maxchars == 0`, no client in the slot).
    fn kept(error: AsynError) -> Self {
        Self {
            closed: false,
            error,
        }
    }

    /// C ran `closeConnection`: the slot is free and the port owes the
    /// disconnect exception.
    fn closed(error: AsynError) -> Self {
        Self {
            closed: true,
            error,
        }
    }
}

/// A connection in a [`ClientSlot`], shared with the reads in progress on it.
struct Client {
    /// Non-blocking since [`ClientSlot::assign`], so only the `poll` ahead of a
    /// transfer waits.
    stream: TcpStream,
    peer: SocketAddr,
    /// The [`LinkEdges::count`] of the slot this client is connected at.
    edges: u64,
    /// Set after `stream` was shut down here.
    shut: AtomicBool,
}

/// How long [`Client::wait`] may miss a shutdown by another thread. It ends a
/// unix `poll` at once, but no `WSAPoll`.
const SHUT_LOOK: Option<Duration> = if cfg!(windows) {
    Some(Duration::from_millis(100))
} else {
    None
};

impl Client {
    /// End every transfer on this connection, the waiting ones too.
    fn shut_down(&self) {
        let _ = self.stream.shutdown(Shutdown::Both);
        self.shut.store(true, Ordering::Release);
    }

    /// Wait for `want` until `deadline`. A connection that was shut down is
    /// ready: the transfer reports its end.
    fn wait(&self, want: socket::Readiness, deadline: Option<Instant>) -> std::io::Result<bool> {
        loop {
            let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
            let look = left.into_iter().chain(SHUT_LOOK).min();
            if socket::poll_ready(&self.stream, want, look)? || self.shut.load(Ordering::Acquire) {
                return Ok(true);
            }
            if look == left {
                return Ok(false);
            }
        }
    }
}

impl WaitWritable for Client {
    fn wait_writable(&self, deadline: Option<Instant>) -> std::io::Result<bool> {
        self.wait(socket::Readiness::Writable, deadline)
    }
}

impl SendWithoutParking for Client {
    fn send_without_parking(&self, buf: &[u8]) -> std::io::Result<usize> {
        self.stream.send_without_parking(buf)
    }
}

/// The right to write to a slot and to change its client, one holder at a time,
/// so that a connection is never closed, replaced or written to in the middle of
/// another one's write. A read needs it only to close: a write may be waiting for
/// a client that reads nothing until it has been read.
struct SlotTurn<'a> {
    slot: &'a ClientSlot,
    _held: MutexGuard<'a, ()>,
}

impl SlotTurn<'_> {
    fn holds(&self, client: &Arc<Client>) -> bool {
        matches!(&*self.slot.client.lock(), Some(held) if Arc::ptr_eq(held, client))
    }

    fn close_if_held(&self, client: &Arc<Client>) {
        if self.holds(client) {
            self.close();
        }
    }

    fn assign(&self, stream: TcpStream, peer: SocketAddr) {
        // What the count will be once the slot is up.
        let edges = self.slot.link.count() | 1;
        let client = Client {
            stream,
            peer,
            edges,
            shut: AtomicBool::new(false),
        };
        *self.slot.client.lock() = Some(Arc::new(client));
        // Publish last: the client is in place before any observer (the child
        // port's actor, the parent's free-slot scan) can see the slot as
        // occupied.
        self.slot.link.set(true);
        self.slot.wake_child();
    }

    /// Free the slot. The shutdown ends the reads still waiting on its client,
    /// which hold the socket open.
    fn close(&self) {
        let Some(client) = self.slot.client.lock().take() else {
            return;
        };
        self.slot.link.set(false);
        client.shut_down();
        self.slot.wake_child();
    }
}

/// Per-accepted-connection state.
///
/// Each slot is pre-allocated and shared between the parent server
/// port and an optional [`DrvAsynIPSubport`] (registered as
/// `parent:N`) — C asyn `drvAsynIPServerPort.c:703-729` does the
/// same, creating `maxClients` child asyn ports up-front so external
/// device support can address a specific client by port name.
pub struct ClientSlot {
    /// Changed by the holder of `turn` only.
    client: Mutex<Option<Arc<Client>>>,
    turn: Mutex<()>,
    /// The slot's occupancy, and — because the child port shares this very cell
    /// ([`PortDriverBase::share_connection`]) — the child port's `connected` flag.
    /// They are one bit, so "the slot holds a live client while `parent:N` reports
    /// `asynDisconnected`" cannot be constructed (R13-50).
    ///
    /// C reaches the same invariant by message: on slot reuse the listener sets
    /// `pl->fd = clientFd` and calls `pasynCommonSyncIO->connectDevice(pl->pasynUser)`
    /// on the child (drvAsynIPServerPort.c:358-360), and it is the child's own
    /// `isConnected` that the listener's free-slot scan then reads (:358-365).
    /// Assignment and connectivity are not allowed to disagree in C either.
    link: Arc<LinkEdges>,
    /// The child port's actor, which publishes every edge of `link`: the
    /// listener and the parent move the cell off that actor's thread, so each
    /// move wakes it. Weak, as C's listener holds the child by name only.
    child: Mutex<Option<WeakPortHandle>>,
    /// C `tty->disconnectOnReadTimeout` on this slot's child port
    /// (drvAsynIPPort.c:978-989, set through `asynSetOption`). It lives on the
    /// slot, not on a client, because C's child port outlives the connections it
    /// serves: the option a startup script sets on `srv:0` still holds for the
    /// next client that lands in slot 0.
    disconnect_on_read_timeout: AtomicBool,
}

impl ClientSlot {
    fn new_empty() -> Self {
        Self {
            client: Mutex::new(None),
            turn: Mutex::new(()),
            link: Arc::new(LinkEdges::new(false)),
            child: Mutex::new(None),
            disconnect_on_read_timeout: AtomicBool::new(false),
        }
    }

    /// C `tty->disconnectOnReadTimeout` for this slot's child port.
    fn set_disconnect_on_read_timeout(&self, yes: bool) {
        self.disconnect_on_read_timeout
            .store(yes, Ordering::Release);
    }

    fn disconnect_on_read_timeout(&self) -> bool {
        self.disconnect_on_read_timeout.load(Ordering::Acquire)
    }

    fn is_occupied(&self) -> bool {
        self.link.is_up()
    }

    /// The cell the child port binds its `connected` flag to.
    fn connection_cell(&self) -> Arc<LinkEdges> {
        Arc::clone(&self.link)
    }

    /// Put a live socket in this slot.
    ///
    /// The one point at which a socket becomes a slot socket, so it is where
    /// the socket takes the mode this crate owns ([`OWNED_NONBLOCKING`]).
    /// C reaches the same mode by the same single point: the accept hands the
    /// fd to a full `drvAsynIPPort` child (drvAsynIPServerPort.c:358-360 sets
    /// `pasynUser->reason = clientFd` and calls `connectDevice`), whose
    /// `connectIt` takes the fd from `reason` (drvAsynIPPort.c:436-437) and
    /// then runs `setNonBlock(fd, 1)` under USE_POLL (:515-524) — the same
    /// statement the client path runs, ahead of the branch that connects. A
    /// served connection is therefore non-blocking on every target that is not
    /// RTEMS (`USE_SOCKTIMEOUT` is `#if defined(__rtems__)`, :71-72), with both
    /// directions poll-bounded.
    ///
    /// Owning it here, not at the accept, is what makes the bounds hold by
    /// construction: no caller can build a slot whose socket the read and write
    /// bounds do not apply to. As an accept-site `set_nonblocking(false)` the
    /// slot socket was the one socket in the driver left blocking, and `send`'s
    /// `MSG_DONTWAIT` was the only thing holding a slot write out of a park — a
    /// flag Darwin's `sosend` does not consult
    /// so a write to a peer that had
    /// stopped reading outlived its deadline there and took the parent
    /// broadcast with it.
    ///
    /// The mode has to be set, not inherited: macOS/BSD accepted sockets
    /// inherit `O_NONBLOCK` from the listener and Linux resets it, and this
    /// listener is non-blocking because the poll loop needs it to be.
    ///
    /// A failure drops the stream on the way out, which is C's
    /// `epicsSocketDestroy(fd)` on the same failure (drvAsynIPPort.c:516-523),
    /// reported in the child's words; `device` is its `IPDeviceName`.
    fn assign(&self, stream: TcpStream, peer: SocketAddr, device: &str) -> AsynResult<()> {
        stream
            .set_nonblocking(OWNED_NONBLOCKING)
            .map_err(|e| AsynError::Status {
                status: AsynStatus::Error,
                message: nonblock_failure_text(device, &e),
            })?;
        self.wait_turn().assign(stream, peer);
        Ok(())
    }

    /// Close the connection the slot holds now.
    fn clear(&self) {
        if let Some(client) = self.client() {
            self.end(&client);
        }
    }

    /// Close `client`. The shutdown ends the write in progress on it, which has
    /// the turn.
    fn end(&self, client: &Arc<Client>) {
        client.shut_down();
        self.wait_turn().close_if_held(client);
    }

    fn wait_turn(&self) -> SlotTurn<'_> {
        SlotTurn {
            slot: self,
            _held: self.turn.lock(),
        }
    }

    /// The slot's turn within `wait` (`None`: for ever).
    fn turn(&self, wait: Option<Duration>, device: &str) -> Result<SlotTurn<'_>, SlotFailure> {
        let Some(wait) = wait else {
            return Ok(self.wait_turn());
        };
        let held = self.turn.try_lock_for(wait).ok_or_else(|| {
            SlotFailure::kept(AsynError::Status {
                status: AsynStatus::Timeout,
                message: format!("{device} timeout: another write is in progress"),
            })
        })?;
        Ok(SlotTurn {
            slot: self,
            _held: held,
        })
    }

    fn client(&self) -> Option<Arc<Client>> {
        self.client.lock().clone()
    }

    fn connected_client(&self, device: &str) -> Result<Arc<Client>, SlotFailure> {
        self.client_since(None, device)
    }

    /// The slot's client, if it is the one connected at `edges`.
    fn client_since(&self, edges: Option<u64>, device: &str) -> Result<Arc<Client>, SlotFailure> {
        let known = |client: &Arc<Client>| edges.is_none_or(|edges| client.edges == edges);
        self.client().filter(known).ok_or_else(|| {
            SlotFailure::kept(AsynError::Status {
                status: AsynStatus::Disconnected,
                message: format!("{device} has no client"),
            })
        })
    }

    fn bind_child(&self, child: WeakPortHandle) {
        *self.child.lock() = Some(child);
    }

    fn wake_child(&self) {
        if let Some(child) = self.child.lock().as_ref() {
            child.wake();
        }
    }

    /// C `pasynCommonSyncIO->connectDevice` on the child (:372-375): returns
    /// once the child's actor has published the connect edge, so its exception
    /// users hear it before the octet callbacks name the child.
    fn connect_child(&self) -> AsynResult<()> {
        let child = self.child.lock().as_ref().and_then(WeakPortHandle::upgrade);
        match child {
            Some(child) => child.connect_blocking(),
            None => Ok(()),
        }
    }

    fn peer_addr(&self) -> Option<SocketAddr> {
        self.client.lock().as_ref().map(|client| client.peer)
    }

    /// Read from this slot, applying C's failed-read rule and performing the
    /// `closeConnection` half of it — the single owner of "a client slot dies on
    /// a read", shared by the parent's addressed read
    /// ([`DrvAsynIPServerPort::base_read_octet`]) and the child port's
    /// ([`DrvAsynIPSubport::io_read_octet`]).
    ///
    /// C serves each accepted connection with a full `drvAsynIPPort` child
    /// (drvAsynIPServerPort.c:703-729), so the read that runs is
    /// `drvAsynIPPort`'s `readIt`: it calls `closeConnection` on a TCP EOF
    /// (:869-874) **and** on every errno that is not `EWOULDBLOCK`/`EINTR`
    /// (:851-860), and `closeConnection` destroys the socket and issues
    /// `exceptionDisconnect` (:206-217).
    ///
    /// That teardown is what frees the slot: the listener reuses a slot exactly
    /// when its child port reports `isConnected() == false`
    /// (drvAsynIPServerPort.c:359-365). The port tore down on EOF only, so a
    /// client whose socket died mid-read — `ECONNRESET`, `EPIPE`, a NAT drop —
    /// kept its slot forever, and once the table filled no client could
    /// reconnect.
    ///
    /// The child port reads from the client it has announced (`edges`): what it
    /// keeps of the last one's input is dropped with the next announcement.
    fn read_or_close(
        &self,
        buf: &mut [u8],
        timeout: Option<Duration>,
        edges: Option<u64>,
        device: &str,
    ) -> Result<SlotRead, SlotFailure> {
        // C readIt (drvAsynIPPort.c:787-791): reject maxchars == 0 before
        // touching the socket; an empty buffer would otherwise read Ok(0) and be
        // misclassified as a peer EOF, tearing down a healthy connection.
        if buf.is_empty() {
            return Err(SlotFailure::kept(maxchars_zero_error()));
        }
        let client = self.client_since(edges, device)?;
        // C parity: the child `drvAsynIPPort`'s `readIt` floors a zero request
        // timeout to a 1 ms poll (drvAsynIPPort.c:792-794) and re-applies it on
        // every read; `socket_poll_timeout` is the shared owner of that mapping.
        let deadline = socket_poll_timeout(timeout).map(deadline_from_now);
        loop {
            let left = || deadline.map(|d| d.saturating_duration_since(Instant::now()));
            let ready = client.wait(socket::Readiness::Readable, deadline);
            let ended = match (&client.stream).read(buf) {
                Ok(0) => Ok(SlotRead {
                    n: 0,
                    peer_closed: true,
                }),
                Ok(n) => {
                    return Ok(SlotRead {
                        n,
                        peer_closed: false,
                    });
                }
                // The parent's read or flush took what this read was woken for.
                Err(e)
                    if e.kind() == std::io::ErrorKind::WouldBlock && matches!(ready, Ok(true)) =>
                {
                    continue;
                }
                // A failed poll taints nothing (C `readIt`, :795-808 then :844):
                // the read reports what the socket has.
                Err(e) if is_nonfatal_read_timeout(e.kind()) => {
                    Err(self.classify_read_error(e, device, timeout))
                }
                // The socket tells its error once, and takes no more of a write.
                Err(e) => {
                    self.end(&client);
                    return Err(self.classify_read_error(e, device, timeout));
                }
            };
            if matches!(&ended, Err(f) if !f.closed) {
                return ended;
            }
            // End of input and silence are there for the next read too, if a
            // write that still gets through outlasts this one.
            self.turn(left(), device)?.close_if_held(&client);
            return ended;
        }
    }

    /// Write to this slot, applying the same rule to C's `writeIt`, which calls
    /// `closeConnection(pasynUser, tty, "Write error")` on a fatal errno
    /// (drvAsynIPPort.c:741-748) and reports `asynTimeout` — socket intact — for
    /// the `EWOULDBLOCK`/`EINTR` class it retries (:710-721). Single owner of "a
    /// client slot dies on a write", shared by the parent's addressed writes and the
    /// child port's; [`write_to_every_client`] is the broadcast's.
    /// Bounded through [`write_with_retry`] — the same owner the
    /// client port writes through, so the accepted-byte count rides out on the
    /// failure as C's `*nbytesTransferred` (drvAsynIPPort.c:727-749). This used
    /// to be a bare `write_all`, which parks forever against a peer that has
    /// stopped reading: no `asynTimeout`, no record alarm.
    ///
    /// `poll` is C's per-wait bound, re-armed on every pass inside
    /// [`write_with_retry`]. The write before this one may run longer than that,
    /// so the wait for it is C's for a busy port: `queueLockPort`'s
    /// (asynManager.c:1894-1896) on the caller's own `port`.
    fn write_or_close(
        &self,
        data: &[u8],
        poll: Option<Duration>,
        port: &PortDriverBase,
        device: &str,
    ) -> Result<usize, SlotFailure> {
        let busy_wait = || port.device_table().queue_lock_port_timeout();
        let turn = self
            .turn(Some(Duration::ZERO), device)
            .or_else(|_| self.turn(poll.map(|t| t.max(busy_wait())), device))?;
        let client = self.connected_client(device)?;
        write_with_retry(&*client, data, poll)
            .map_err(|f| Self::classify_write_failure(&turn, f.into_error(), device))
    }

    /// C's `should_disconnect` for a failed *read* on a slot, both disjuncts
    /// (drvAsynIPPort.c:853-854):
    ///
    /// ```c
    /// int should_disconnect = (((tty->disconnectOnReadTimeout) && (pasynUser->timeout > 0)) ||
    ///                          ((SOCKERRNO != SOCK_EWOULDBLOCK) && (SOCKERRNO != SOCK_EINTR)));
    /// ```
    ///
    /// The second disjunct is the fatal-errno rule ([`is_nonfatal_read_timeout`],
    /// shared with the IP client port). The first is the per-child-port option
    /// `disconnectOnReadTimeout`: with it on, a read that merely *times out* tears
    /// the connection down — a live-looking socket whose peer has gone silent
    /// stops holding a slot the server needs. C's child here is a real
    /// `drvAsynIPPort` (drvAsynIPServerPort.c:711-715), so `asynSetOption("srv:0", 0,
    /// "disconnectOnReadTimeout", "Y")` reaches exactly this statement (W10-D5).
    ///
    /// A zero-timeout request is a *poll*, not a wait, and C exempts it
    /// (`pasynUser->timeout > 0`): expiring a 1 ms socket poll must not kill a
    /// healthy client.
    fn classify_read_error(
        &self,
        e: std::io::Error,
        device: &str,
        timeout: Option<Duration>,
    ) -> SlotFailure {
        // C's sign test: `(tty->disconnectOnReadTimeout) && (pasynUser->timeout
        // > 0)` (drvAsynIPPort.c:853). `None` is C's negative timeout and is
        // not `> 0`, so a forever-wait keeps its slot.
        if is_nonfatal_read_timeout(e.kind())
            && !(self.disconnect_on_read_timeout() && timeout.is_some_and(|t| t > Duration::ZERO))
        {
            return SlotFailure::kept(AsynError::Status {
                status: AsynStatus::Timeout,
                message: format!("{device} timeout: {}", errno_text(&e)),
            });
        }
        SlotFailure::closed(AsynError::Status {
            status: AsynStatus::Error,
            message: format!("{device} read error: {}", errno_text(&e)),
        })
    }

    /// C's `should_disconnect` for a failed *write* (drvAsynIPPort.c:741-748):
    /// the fatal-errno disjunct only — `writeIt` has no `disconnectOnReadTimeout`
    /// term, it retries `EWOULDBLOCK`/`EINTR` (:710-721) and reports
    /// `asynTimeout` with the socket intact. The branch that closes the socket is
    /// the branch that reports `asynError`.
    ///
    /// Asks [`AsynError::is_fatal_transport`] rather than testing an errno
    /// here: that is the crate's single owner of the `closeConnection` rule for
    /// every octet driver, and it answers *through* the partial-write carrier,
    /// so a half-accepted write is classified on its cause instead of on having
    /// moved bytes.
    fn classify_write_failure(turn: &SlotTurn<'_>, e: AsynError, device: &str) -> SlotFailure {
        if !e.is_fatal_transport() {
            return SlotFailure::kept(e);
        }
        turn.close();
        let closed = AsynError::Status {
            status: AsynStatus::Error,
            message: format!("{device} write error: {e}"),
        };
        // C assigns `*nbytesTransferred` on the fatal branch too (:718-733), so
        // the count has to survive the re-stamp that adds the device name.
        SlotFailure::closed(match e.partial_write() {
            Some(n) => closed.with_partial_write(n),
            None => closed,
        })
    }

    /// Toss all pending input on this slot's TCP stream — the single
    /// owner of the server flush drain, shared by the parent
    /// ([`DrvAsynIPServerPort::io_flush`]) and the child
    /// ([`DrvAsynIPSubport::io_flush`]) data paths.
    ///
    /// Mirrors C `drvAsynIPPort::flushIt` (drvAsynIPPort.c:900-915):
    /// each accepted connection is served in C by a full `drvAsynIPPort`
    /// child port (drvAsynIPServerPort.c:711-715), whose flush sets the
    /// socket non-blocking and `recv`s until empty, discarding staged
    /// input so a flush-then-read returns only the new reply. No-op when
    /// the slot is unoccupied (C guards on `fd != INVALID_SOCKET`).
    fn drain_input(&self) {
        let Some(client) = self.client() else {
            return;
        };
        let mut buf = [0u8; 512];
        // C breaks on `numRecv <= 0`.
        while matches!((&client.stream).read(&mut buf), Ok(n) if n > 0) {}
    }
}

/// One slot's share of a [`write_to_every_client`].
struct Offer<'a> {
    addr: usize,
    slot: &'a ClientSlot,
    /// The slot's turn and its client, kept from the first byte to the last.
    turn: Option<(SlotTurn<'a>, Arc<Client>)>,
    sent: usize,
}

impl Offer<'_> {
    /// Send what the client takes within `wait`. `true`: it has all of `data`.
    fn pass(&mut self, data: &[u8], wait: Duration, device: &str) -> AsynResult<bool> {
        if self.turn.is_none()
            && let Ok(turn) = self.slot.turn(Some(wait), device)
        {
            let client = self.slot.connected_client(device).map_err(|f| f.error)?;
            self.turn = Some((turn, client));
        }
        if let Some((turn, client)) = &self.turn
            && self.sent < data.len()
        {
            let rest = &data[self.sent..];
            match write_pass(&**client, rest, Some(deadline_from_now(wait))) {
                Ok(WritePass::Took(n)) => self.sent += n,
                Ok(WritePass::NoRoom) => {}
                // `poll` did not wait: the socket is writable to it, not to `send`.
                Ok(WritePass::Refused) => std::thread::sleep(wait),
                Err(f) => {
                    let e = f.into_error().with_partial_write(self.sent);
                    let failure = ClientSlot::classify_write_failure(turn, e, device);
                    return Err(failure.error);
                }
            }
        }
        Ok(self.sent == data.len())
    }
}

/// How long one round of [`write_to_every_client`] waits: C's
/// `SEND_RETRY_DELAY` (drvAsynIPPort.c:98).
const BROADCAST_ROUND: Duration = Duration::from_millis(10);

/// Write `data` to the clients of all `slots`, a part to each in every round, so
/// that one that does not read holds up none of the others.
///
/// `timeout` bounds the whole call, not one wait as in [`write_with_retry`]: a
/// client that keeps taking a few bytes would hold the server port without end.
/// The first round waits for nothing. It fails if there are clients and none of
/// them got the data, with the first client's failure.
fn write_to_every_client(
    slots: &[Arc<ClientSlot>],
    data: &[u8],
    timeout: Option<Duration>,
    device: &str,
) -> AsynResult<usize> {
    let deadline = socket_poll_timeout(timeout).map(deadline_from_now);
    let mut pending: Vec<_> = (0..)
        .zip(slots)
        .filter(|(_, slot)| slot.is_occupied())
        .map(|(addr, slot)| Offer {
            addr,
            slot,
            turn: None,
            sent: 0,
        })
        .collect();
    let mut reached_one = pending.is_empty();
    let mut failed = None;
    let mut fail = |addr: usize, error: AsynError| {
        tracing::debug!(
            target: "asyn_rs::ip_server_port",
            addr,
            error = %error,
            "broadcast write to slot failed"
        );
        failed.get_or_insert(error);
    };
    let mut wait = Duration::ZERO;
    while !pending.is_empty() {
        pending.retain_mut(|offer| match offer.pass(data, wait, device) {
            Ok(done) => {
                reached_one |= done;
                !done
            }
            Err(e) => {
                fail(offer.addr, e);
                false
            }
        });
        let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
        if left == Some(Duration::ZERO) {
            for offer in pending.drain(..) {
                fail(offer.addr, write_timeout().with_partial_write(offer.sent));
            }
        }
        // `poll` counts in milliseconds.
        wait = (BROADCAST_ROUND / pending.len().max(1) as u32).max(Duration::from_millis(1));
        wait = left.map_or(wait, |left| wait.min(left));
    }
    match failed {
        Some(e) if !reached_one => Err(e),
        _ => Ok(data.len()),
    }
}

/// C `tty->fd` as its `%d`/`%lld` traces print it.
#[cfg(unix)]
fn socket_number(s: &impl std::os::fd::AsRawFd) -> i64 {
    i64::from(s.as_raw_fd())
}

/// C `tty->fd` as its `%d`/`%lld` traces print it.
#[cfg(windows)]
fn socket_number(s: &impl std::os::windows::io::AsRawSocket) -> i64 {
    s.as_raw_socket() as i64
}

/// `connectionListener`'s opening line (drvAsynIPServerPort.c:319-321), for
/// both the TCP accept loop and the UDP recv loop.
fn trace_listening(trace: &TraceManager, port_name: &str, server_info: &str) {
    asyn_trace!(
        trace,
        port_name,
        TraceMask::FLOW,
        "drvAsynIPServerPort: {port_name} started listening for connections on {server_info}\n"
    );
}

/// The accept half of the server port, detached from the driver so the listener
/// thread can own it — C's `connectionListener` (drvAsynIPServerPort.c:297-401),
/// which `drvAsynIPServerPortConfigure` starts at configure time (:732-735) and
/// which is the *only* thing in C that accepts.
///
/// Everything an accept touches lives here, which is what lets the loop be the
/// single acceptor: the slots (shared with the child subports through their
/// connection cells) and the parent's interrupt
/// source. Nothing else may call [`Self::accept_one`] — a second acceptor would
/// steal connections from the loop.
struct Acceptor {
    listener: TcpListener,
    slots: Vec<Arc<ClientSlot>>,
    read_timeout: Option<Duration>,
    port_name: String,
    /// The children's `IPDeviceName` — see [`DrvAsynIPServerPort::server_info`].
    server_info: String,
    /// The parent port's interrupt source, shared with the driver's own
    /// `base.interrupts`. C fires the octet callbacks that carry the new child
    /// port's *name* from inside the listener thread (:389-398) — that is how
    /// an IOC learns which child port a client landed on.
    interrupts: InterruptManager,
    trace: Arc<TraceManager>,
    /// Set to stop the loop. The listener is non-blocking and the loop polls it,
    /// so the flag is observed within one poll interval — the portable stand-in
    /// for C's `tty->fd = INVALID_SOCKET`, which unblocks its blocking `accept`
    /// (:340-345).
    shutdown: Arc<AtomicBool>,
}

impl Acceptor {
    /// Copy the parent's trace masks onto the child port that just took a
    /// connection — C `drvAsynIPServerPort.c:385-386`.
    fn seed_child_trace(&self, child: &str) {
        let trace = &self.trace;
        trace.set_trace_mask(Some(child), trace.get_trace_mask(Some(&self.port_name)));
        trace.set_trace_io_mask(Some(child), trace.get_trace_io_mask(Some(&self.port_name)));
    }

    /// Accept one pending connection and assign it to a free slot. Returns
    /// whether a connection came off the backlog, so the loop polls again at
    /// once; a pending-nothing or an accept error waits one poll interval.
    ///
    /// C `connectionListener` (:340-398): accept, find the first disconnected
    /// child port, hand it the fd, and fire the octet interrupt callbacks with
    /// that child's port name. A connection arriving with every slot occupied is
    /// destroyed ("too many clients", :366-370) — dropping the stream here is
    /// that `epicsSocketDestroy`.
    fn accept_one(&self) -> bool {
        let (stream, peer) = match self.listener.accept() {
            Ok(v) => v,
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => return false,
            Err(e) => {
                asyn_trace!(
                    self.trace,
                    &self.port_name,
                    TraceMask::ERROR,
                    "drvAsynIPServerPort: accept error on {}: fd={}, {e}\n",
                    self.server_info,
                    socket_number(&self.listener)
                );
                return false;
            }
        };
        asyn_trace!(
            self.trace,
            &self.port_name,
            TraceMask::FLOW,
            "drvAsynIPServerPort: new connection, socket={} on {}\n",
            socket_number(&stream),
            self.server_info
        );
        // The accepted socket's blocking mode is not decided here — it is
        // [`ClientSlot::assign`]'s, the one point at which a socket becomes a
        // slot socket.
        if let Some(t) = self.read_timeout
            && let Err(e) = stream.set_read_timeout(Some(t))
        {
            asyn_trace!(
                self.trace,
                &self.port_name,
                TraceMask::ERROR,
                "drvAsynIPServerPort: set_read_timeout failed on {}: {e}\n",
                self.server_info
            );
            return true;
        }
        // First-fit slot scan — C's "search for a port which is disconnected"
        // loop (:357-365).
        for (i, slot) in self.slots.iter().enumerate() {
            if !slot.is_occupied() {
                let child = format!("{}:{}", self.port_name, i);
                // A child that refuses the connect is not connected, so its slot
                // stays free for the next client, as C's isConnected scan finds it.
                if let Err(e) = slot
                    .assign(stream, peer, &self.server_info)
                    .and_then(|()| slot.connect_child().inspect_err(|_| slot.clear()))
                {
                    asyn_trace!(
                        self.trace,
                        &self.port_name,
                        TraceMask::ERROR,
                        "{child} drvAsynIPServerPort: error calling pasynCommonSyncIO->connectDevice {}\n",
                        e.message()
                    );
                    return true;
                }
                // C :384-386 — "Set the new port to initially have the same
                // trace mask that we have". The connection is what makes the
                // child a live port, so the accept is where it inherits the
                // parent's tracing; `asynSetTraceMask SERVER -1 0x9` in an
                // st.cmd, before any client exists, must therefore reach the
                // client that later connects. Initially: a later change to the
                // parent does not follow (C copies once, here too).
                self.seed_child_trace(&child);
                // C :389-398 — the octet callbacks carry the child port name,
                // not the payload, with eomReason 0 (:394-395). The listener
                // walks the interrupt list and calls EVERY node
                // unconditionally: there is no addr test here (unlike
                // asynOctetBase.c:202-210, which does test addr). A client
                // landing in slot 3 must be announced to a listener that
                // registered on addr 0, because "which slot" is the news.
                self.interrupts.notify_octet(
                    OctetFanOut::EveryUser,
                    InterruptValue {
                        reason: 0,
                        addr: i as i32,
                        value: ParamValue::Octet(child.into_bytes().into()),
                        timestamp: SystemTime::now(),
                        iface: Some(InterfaceType::Octet),
                        ..Default::default()
                    },
                );
                return true;
            }
        }
        // Slot table full: C destroys the socket and keeps listening.
        drop(stream);
        asyn_trace!(
            self.trace,
            &self.port_name,
            TraceMask::ERROR,
            "drvAsynIPServerPort: {}: too many clients\n",
            self.port_name
        );
        true
    }

    /// C `connectionListener`'s `while (tty->fd != INVALID_SOCKET)` loop
    /// (:322-400). An accept error is traced and the loop continues (:350-355);
    /// only teardown ends it.
    fn run(&self) {
        trace_listening(&self.trace, &self.port_name, &self.server_info);
        while !self.shutdown.load(Ordering::SeqCst) {
            if !self.accept_one() {
                std::thread::sleep(ACCEPT_POLL_INTERVAL);
            }
        }
        asyn_trace!(
            self.trace,
            &self.port_name,
            TraceMask::FLOW,
            "drvAsynIPServerPort: terminating connection thread for {}\n",
            self.server_info
        );
    }
}

/// Server-mode IP port driver.
pub struct DrvAsynIPServerPort {
    base: PortDriverBase,
    config: IpServerConfig,
    /// C `tty->serverInfo`, which every child port gets as its hostInfo and so
    /// as the `IPDeviceName` its error texts name (drvAsynIPServerPort.c:711-715)
    /// — not the child's `parent:N` port name.
    server_info: String,
    listener: Mutex<Option<TcpListener>>,
    /// Fixed-size client slot table. Pre-allocated to `max_clients`
    /// slots; `slots[addr].is_occupied()` says whether a connection
    /// currently owns the slot. Slot identity is stable for the
    /// lifetime of the server port, so child subports (registered
    /// `parent:N`, see [`Self::make_subport`]) can hold an Arc to
    /// their slot for the long term — mirrors C
    /// `drvAsynIPServerPort.c:703-729` pre-creating child ports.
    /// Unused in UDP mode.
    slots: Vec<Arc<ClientSlot>>,

    // ----- UDP mode only -----
    /// Bound UDP socket. `Some` between `connect` and `disconnect` in
    /// UDP mode. The recv worker holds a clone so it can `recv` even
    /// while `disconnect` is replacing the field.
    udp_socket: Mutex<Option<Arc<UdpSocket>>>,
    /// Single shared cache of the most-recently-received datagram.
    /// Mirrors C asyn `tty->UDPbuffer`/`UDPbufferSize`/`UDPbufferPos`
    /// (lines 78-80 of drvAsynIPServerPort.c). The recv worker only
    /// re-fills when the cache is empty (matches line 190's
    /// "if Pos==0 && Size==0 then recvfrom").
    udp_cache: Arc<Mutex<UdpCache>>,
    /// Set to true on disconnect to stop the recv worker. The
    /// worker observes this between `recv` calls (woken by socket
    /// `set_read_timeout(200ms)`).
    udp_shutdown: Arc<AtomicBool>,
    /// Recv worker thread join handle. Joined on disconnect.
    udp_thread: Mutex<Option<JoinHandle<()>>>,

    // ----- TCP accept loop -----
    /// Stops the accept loop. Shared with the [`Acceptor`] the thread owns.
    accept_shutdown: Arc<AtomicBool>,
    /// The listener thread — C's `connectionListener`
    /// (drvAsynIPServerPort.c:732-735). Joined on disconnect/shutdown.
    accept_thread: Mutex<Option<JoinHandle<()>>>,
}

/// How long the accept loop waits between polls of a non-blocking listener.
/// Bounds both accept latency and how long teardown waits for the thread.
const ACCEPT_POLL_INTERVAL: Duration = Duration::from_millis(10);

/// UDP cache state. `pos < len` means data is available to read;
/// `len == 0` means the recv worker can fetch a fresh datagram.
struct UdpCache {
    /// Bytes from the most-recent datagram (capped at
    /// [`UDP_MAX_DATAGRAM`]).
    data: Vec<u8>,
    /// Read position within `data`. Drained by `read_octet`.
    pos: usize,
}

impl UdpCache {
    fn new() -> Self {
        Self {
            data: Vec::new(),
            pos: 0,
        }
    }

    fn is_empty(&self) -> bool {
        self.pos >= self.data.len()
    }

    fn clear(&mut self) {
        self.data.clear();
        self.pos = 0;
    }
}

impl DrvAsynIPServerPort {
    /// Create a new server-mode IP port driver. Does not bind yet —
    /// call [`Self::connect`] (or let the asyn framework's auto-connect
    /// drive it).
    pub fn new(port_name: &str, spec: &str) -> AsynResult<Self> {
        let config = IpServerConfig::parse(spec)?;
        let mut port = Self::with_config(port_name, config)?;
        // Verbatim, as C keeps the configure argument.
        port.server_info = spec.to_string();
        Ok(port)
    }

    /// Create from an explicit config (skips the spec parser, useful
    /// for callers building config programmatically — tests, etc.).
    pub fn with_config(port_name: &str, config: IpServerConfig) -> AsynResult<Self> {
        // C `drvAsynIPServerPortConfigure` rejects `maxClients == 0` with
        // "No clients." and returns -1 (drvAsynIPServerPort.c:566-569) —
        // unconditionally, before the protocol is even parsed — because a
        // server with zero client slots is useless. Mirror that instead
        // of silently coercing 0 to 1, which hid the caller's mistake.
        if config.max_clients == 0 {
            return Err(AsynError::Status {
                status: AsynStatus::Error,
                message: "maxClients must be > 0 (C drvAsynIPServerPort: \"No clients.\")".into(),
            });
        }
        let max = config.max_clients;
        let mut base = PortDriverBase::new_exact_flags(
            port_name,
            max,
            PortFlags {
                // Single-device, like C: the listener registers plain
                // `ASYN_CANBLOCK` (drvAsynIPServerPort.c:646-647) and a TCP
                // listener's asynOctet table stays the all-NULL initializer
                // (:118-123; C fills read/write/flush in only for SOCK_DGRAM,
                // :673-677) — it is an interrupt source, not an I/O port.
                // The per-client ports are separate
                // single-device `drvAsynIPPortConfigure`d registrations
                // (:709-715), which `make_subport` mirrors.
                //
                // This flag is the framework's device model, not this driver's
                // slot table: `is_device_addr` and `device()` consult it to
                // decide whether C's `findDpCommon` would resolve to a device's
                // own `dpCommon` or the port's (asynManager.c:538-546), and
                // `asynReport` prints it verbatim (:1045-1049). Slot selection
                // from `user.addr` is ours and reads the addr directly.
                multi_device: false,
                can_block: true,
                ..PortFlags::default()
            },
            // asynCommon and asynOctet, plus asynInt32 — the per-connection file
            // descriptor — only when the socket is not SOCK_DGRAM, and no
            // asynOption (drvAsynIPServerPort.c:643-690).
            match config.protocol {
                IpServerProtocol::Tcp => {
                    InterfaceMask::COMMON | InterfaceMask::INT32 | InterfaceMask::OCTET
                }
                IpServerProtocol::Udp => InterfaceMask::COMMON | InterfaceMask::OCTET,
            },
            InterfaceMask::OCTET,
        );
        base.init_auto_connect(true);
        let mut slots = Vec::with_capacity(max);
        for _ in 0..max {
            slots.push(Arc::new(ClientSlot::new_empty()));
        }
        // An explicit config has no spec text; this is its spelling of one.
        let server_info = match config.protocol {
            IpServerProtocol::Tcp => format!("{}:{}", config.bind_host, config.bind_port),
            IpServerProtocol::Udp => format!("{}:{} udp", config.bind_host, config.bind_port),
        };
        Ok(Self {
            base,
            config,
            server_info,
            listener: Mutex::new(None),
            slots,
            udp_socket: Mutex::new(None),
            udp_cache: Arc::new(Mutex::new(UdpCache::new())),
            udp_shutdown: Arc::new(AtomicBool::new(false)),
            udp_thread: Mutex::new(None),
            accept_shutdown: Arc::new(AtomicBool::new(false)),
            accept_thread: Mutex::new(None),
        })
    }

    /// C `createServerSocket` (drvAsynIPServerPort.c:403-481): bind and
    /// listen unless the socket is already open. Configure runs it before
    /// the port is registered (:626), and every connect again (:490).
    pub(crate) fn create_server_socket(&mut self) -> AsynResult<()> {
        if self.socket_fd().is_some() {
            return Ok(());
        }
        if self.config.protocol == IpServerProtocol::Udp {
            return self.open_udp_listener();
        }
        let addr = self.resolve_bind_addr()?;

        // socket2 path so SO_REUSEADDR is set explicitly — mirrors
        // C asyn's unconditional setsockopt at drvAsynIPServerPort.c:448.
        let listener = self.bind_with_options(addr)?;
        listener
            .set_nonblocking(false)
            .map_err(|e| AsynError::Status {
                status: AsynStatus::Error,
                message: format!("set_nonblocking failed: {e}"),
            })?;
        self.start_accept_loop(&listener)?;
        *self.listener.lock() = Some(listener);
        Ok(())
    }

    /// Start the listener thread. Called from the one place that binds the TCP
    /// listener, which is what makes "the socket is listening ⟹ something is
    /// accepting on it" true by construction — in C the two are equally
    /// inseparable, `drvAsynIPServerPortConfigure` creating the socket and
    /// starting `connectionListener` in the same breath
    /// (drvAsynIPServerPort.c:626-735). The port used to bind and then never
    /// accept: a client sat in the backlog until it timed out while the port
    /// reported Connected.
    fn start_accept_loop(&mut self, listener: &TcpListener) -> AsynResult<()> {
        // NOT RTEMS-SAFE if this crate is ever built for RTEMS: `try_clone`
        // is `fcntl(F_DUPFD*)`, which fails on any libbsd socket — see
        // `epics-ca-rs/src/server/blocking.rs::handle_client_blocking`. The
        // fix there is `Arc<TcpStream>` + `impl Read/Write for &TcpStream`.
        let accept_listener = listener.try_clone().map_err(|e| AsynError::Status {
            status: AsynStatus::Error,
            message: format!("listener try_clone failed: {e}"),
        })?;
        accept_listener
            .set_nonblocking(true)
            .map_err(|e| AsynError::Status {
                status: AsynStatus::Error,
                message: format!("set_nonblocking failed: {e}"),
            })?;

        self.accept_shutdown.store(false, Ordering::SeqCst);
        let acceptor = Acceptor {
            listener: accept_listener,
            slots: self.slots.clone(),
            read_timeout: self.config.read_timeout,
            port_name: self.base.port_name.to_string(),
            server_info: self.server_info.clone(),
            interrupts: InterruptManager::from_shared_state(self.base.interrupts.shared_state()),
            trace: self.base.trace.clone(),
            shutdown: Arc::clone(&self.accept_shutdown),
        };
        let port_name = self.base.port_name.clone();
        let handle = std::thread::Builder::new()
            .name(format!("ipserver-accept-{port_name}"))
            .spawn(move || acceptor.run())
            .map_err(|e| AsynError::Status {
                status: AsynStatus::Error,
                message: format!("accept thread spawn failed: {e}"),
            })?;
        *self.accept_thread.lock() = Some(handle);
        Ok(())
    }

    /// C `tty->fd` of the listening socket, `None` once it is closed.
    fn socket_fd(&self) -> Option<i64> {
        if let Some(l) = self.listener.lock().as_ref() {
            return Some(socket_number(l));
        }
        self.udp_socket.lock().as_deref().map(socket_number)
    }

    /// Stop the listener thread and wait for it. Every teardown path runs this —
    /// C registers `ttyCleanup` with `epicsAtExit` for the same reason (:740).
    fn stop_accept_loop(&mut self) {
        self.accept_shutdown.store(true, Ordering::SeqCst);
        if let Some(handle) = self.accept_thread.lock().take() {
            let _ = handle.join();
        }
    }

    /// UDP-mode bind: open the datagram socket, spawn the recv
    /// worker. Mirrors C asyn's `connectIt` SOCK_DGRAM branch
    /// (drvAsynIPServerPort.c lines ~440-470).
    fn open_udp_listener(&mut self) -> AsynResult<()> {
        let addr = self.resolve_bind_addr()?;
        // C enables datagram fanout on the UDP server socket
        // (drvAsynIPServerPort.c:444-447): for SOCK_DGRAM it calls
        // `epicsSocketEnableAddressUseForDatagramFanout`, which sets
        // SO_REUSEPORT (where available) followed by SO_REUSEADDR — so
        // multiple IOCs can bind the same UDP port and the kernel fans
        // each datagram out to them. The TCP listener gets only
        // SO_REUSEADDR (:448); the fanout helper is SOCK_DGRAM-only, and an
        // option it cannot set is logged, not fatal. That pairing is
        // `SocketOptions::FANOUT`, and the seam is what keeps the options
        // ahead of the bind on both hosted and embedded targets.
        let socket = socket::udp_socket(addr, socket::SocketOptions::FANOUT)
            .map_err(|e| self.setup_failure(&e))?;
        socket
            .set_nonblocking(OWNED_NONBLOCKING)
            .map_err(|e| AsynError::Status {
                status: AsynStatus::Error,
                message: format!("UDP set_nonblocking failed: {e}"),
            })?;
        let socket = Arc::new(socket);

        self.udp_shutdown.store(false, Ordering::SeqCst);
        let socket_t = Arc::clone(&socket);
        let cache_t = Arc::clone(&self.udp_cache);
        let shutdown_t = Arc::clone(&self.udp_shutdown);
        let port_name = self.base.port_name.to_string();
        // The worker fires this port's octet interrupts (C :326-335), so it
        // needs the same interrupt source the driver publishes on.
        let interrupts_t = InterruptManager::from_shared_state(self.base.interrupts.shared_state());
        let trace_t = self.base.trace.clone();
        let server_info = self.server_info.clone();
        let handle = std::thread::Builder::new()
            .name(format!("udp-server-{port_name}"))
            .spawn(move || {
                trace_listening(&trace_t, &port_name, &server_info);
                udp_recv_loop(
                    socket_t,
                    UDP_SHUTDOWN_LOOK,
                    cache_t,
                    shutdown_t,
                    port_name,
                    interrupts_t,
                )
            })
            .map_err(|e| AsynError::Status {
                status: AsynStatus::Error,
                message: format!("UDP recv thread spawn failed: {e}"),
            })?;

        *self.udp_socket.lock() = Some(socket);
        *self.udp_thread.lock() = Some(handle);
        Ok(())
    }

    /// Resolve the configured bind `host:port` to a concrete socket
    /// address — the single owner of bind-address resolution shared by
    /// the TCP ([`Self::bind_with_options`]) and UDP
    /// ([`Self::open_udp_listener`]) paths.
    ///
    /// Mirrors C `createServerSocket` (drvAsynIPServerPort.c:403-419):
    /// the server address defaults to `INADDR_ANY` (`0.0.0.0`, :421) and
    /// is only overridden when the host is non-empty **and** not
    /// `"localhost"` (:429-430), in which case it is resolved by name
    /// (`hostToIPAddr`, :431). C deliberately maps both an empty host and
    /// `"localhost"` to `INADDR_ANY` — its comment tells callers to use
    /// `"127.0.0.1"` when they actually want the loopback interface — so
    /// this is faithful parity, not a copied bug.
    ///
    /// An IP literal (IPv4, or bracketless IPv6 such as `::1`) binds
    /// verbatim, preserving the existing explicit-address paths without a
    /// name lookup; any other host name is resolved as C resolves it,
    /// IPv4 only ([`socket::host_to_ip_addr`]). The earlier
    /// `SocketAddr::parse` of `host:port` rejected empty-host,
    /// `localhost`, and every hostname.
    fn resolve_bind_addr(&self) -> AsynResult<SocketAddr> {
        let addr = self.lookup_bind_addr()?;
        // C `createServerSocket` (:439-443), on configure and every connect.
        epics_libcom_rs::epics_println!("serverAddr: {addr}");
        epics_libcom_rs::epics_println!("serverPort: {}", self.config.bind_port);
        Ok(addr)
    }

    fn lookup_bind_addr(&self) -> AsynResult<SocketAddr> {
        let host = self.config.bind_host.trim();
        let port = self.config.bind_port;
        // Empty or "localhost" => INADDR_ANY, exactly as C (:421,
        // :429-430). C is IPv4-only here (PF_INET / sockaddr_in), so the
        // any-address is the IPv4 0.0.0.0.
        if host.is_empty() || host.eq_ignore_ascii_case("localhost") {
            return Ok(SocketAddr::from(([0, 0, 0, 0], port)));
        }
        // IP literal => bind verbatim (no lookup); covers explicit IPv4
        // and bracketless IPv6.
        if let Ok(ip) = host.parse::<IpAddr>() {
            return Ok(SocketAddr::new(ip, port));
        }
        // Otherwise resolve the name (C hostToIPAddr, :431) and, on failure,
        // print the errno the resolver left (:432-434).
        socket::host_to_ip_addr(host)
            .map(|ip| SocketAddr::new(IpAddr::V4(ip), port))
            .map_err(|e| AsynError::Status {
                status: AsynStatus::Error,
                message: format!(
                    "using ANY interface, cannot lookup '{host}': {}",
                    errno_text(&e)
                ),
            })
    }

    fn bind_with_options(&self, addr: SocketAddr) -> AsynResult<TcpListener> {
        // Unconditional SO_REUSEADDR and no SO_REUSEPORT
        // (drvAsynIPServerPort.c:448) — that is `SocketOptions::REUSE_ADDRESS`.
        //
        // Backlog is `max_clients`, as C passes it (`listen(tty->fd,
        // tty->maxClients)`, drvAsynIPServerPort.c:467). The two agree on how
        // many clients are served; they differ only in what the connect beyond
        // the cap sees on the wire. With C's queue depth the surplus SYN is
        // dropped and the peer retries to its own timeout; with a deep backlog
        // the handshake completes and the accept loop closes the connection,
        // which an instrument that reconnects on EOF reads as a live server
        // hanging up. `max_clients` is rejected at zero (`with_config`), so the
        // backlog is always at least one (DRV-21).
        let backlog = i32::try_from(self.config.max_clients).unwrap_or(i32::MAX);
        socket::tcp_listener(addr, socket::SocketOptions::REUSE_ADDRESS, backlog)
            .map_err(|e| self.setup_failure(&e))
    }

    fn setup_failure(&self, e: &socket::SetupError) -> AsynError {
        AsynError::Status {
            status: AsynStatus::Error,
            message: server_setup_failure_text(&self.server_info, e),
        }
    }

    /// Return the actual bound port (useful when `bind_port = 0`).
    /// Returns `0` if not yet listening.
    pub fn local_port(&self) -> u16 {
        self.listener
            .lock()
            .as_ref()
            .and_then(|l| l.local_addr().ok())
            .map(|a| a.port())
            .unwrap_or(0)
    }

    /// Drop the connection in `addr`, freeing the slot. The child port
    /// `<parent>:<addr>` announces the drop, as C's child does.
    pub fn drop_client(&self, addr: i32) -> AsynResult<()> {
        let idx = self.slot_index(addr)?;
        self.slots[idx].clear();
        Ok(())
    }

    fn slot_index(&self, addr: i32) -> AsynResult<usize> {
        if addr < 0 || (addr as usize) >= self.slots.len() {
            return Err(AsynError::Status {
                status: AsynStatus::Error,
                message: format!("addr {addr} out of range (max {})", self.slots.len()),
            });
        }
        Ok(addr as usize)
    }

    fn slot_arc(&self, addr: i32) -> AsynResult<Arc<ClientSlot>> {
        let idx = self.slot_index(addr)?;
        let slot = self.slots[idx].clone();
        if slot.is_occupied() {
            Ok(slot)
        } else {
            Err(AsynError::Status {
                status: AsynStatus::Error,
                message: format!("slot {addr} has no connected client"),
            })
        }
    }

    /// Return the peer SocketAddr of the slot, if connected.
    pub fn peer(&self, addr: i32) -> Option<SocketAddr> {
        let idx = self.slot_index(addr).ok()?;
        self.slots[idx].peer_addr()
    }

    /// Canonical name of the child asyn subport for slot `idx`.
    /// Matches C asyn `drvAsynIPServerPort.c:705-709`'s
    /// `epicsSnprintf(pl->portName, len, "%s:%d", tty->portName, i)`.
    pub fn child_port_name(&self, idx: usize) -> String {
        format!("{}:{}", self.base.port_name, idx)
    }

    /// Names of every child subport this server can spawn. Useful
    /// when an IOC startup script wants to bind device support to
    /// specific slot names before clients connect.
    pub fn child_port_names(&self) -> Vec<String> {
        (0..self.slots.len())
            .map(|i| self.child_port_name(i))
            .collect()
    }

    /// Build a child subport that shares slot `idx` with this parent.
    /// The returned [`DrvAsynIPSubport`] can be registered with the
    /// asyn manager so device support addresses this specific slot
    /// by its port name (`<parent>:<idx>`) — same model as C
    /// asyn's `drvAsynIPPortConfigure` child-port creation at
    /// `drvAsynIPServerPort.c:711-728`.
    ///
    /// Returns `Err` if `idx` is out of range. The subport starts
    /// disconnected; calling `connect()` on it merely re-syncs the
    /// `base.connected` flag with the slot's current occupancy —
    /// real connect/disconnect transitions are driven by the
    /// parent's accept loop.
    pub fn make_subport(&self, idx: usize) -> AsynResult<DrvAsynIPSubport> {
        if idx >= self.slots.len() {
            return Err(AsynError::Status {
                status: AsynStatus::Error,
                message: format!(
                    "subport idx {idx} out of range (max_clients={})",
                    self.slots.len()
                ),
            });
        }
        let name = self.child_port_name(idx);
        Ok(DrvAsynIPSubport::new(
            name,
            self.server_info.clone(),
            Arc::clone(&self.slots[idx]),
            self.config.no_process_eos,
        ))
    }
}

/// C `ttyCleanup` on a refusal after `createServerSocket` (:651-681): a
/// server dropped without its actor's shutdown still stops its threads.
impl Drop for DrvAsynIPServerPort {
    fn drop(&mut self) {
        self.stop_accept_loop();
        self.stop_udp_worker();
    }
}

impl PortDriver for DrvAsynIPServerPort {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }

    /// asynInt32Base's getBounds, `*low = *high = 0` (asynInt32Base.c:99): C
    /// leaves it NULL (drvAsynIPServerPort.c:662-665).
    fn get_bounds_int32(&self, _user: &AsynUser) -> AsynResult<(i32, i32)> {
        Ok((0, 0))
    }

    fn connect(&mut self, user: &AsynUser) -> AsynResult<()> {
        user.print(
            TraceMask::FLOW,
            file!(),
            line!(),
            format_args!("drvAsynIPServerPort: {} connect\n", self.base.port_name),
        );
        let already_up = self.base.is_connected()
            && (self.listener.lock().is_some() || self.udp_socket.lock().is_some());
        if already_up {
            return Ok(());
        }
        self.create_server_socket().inspect_err(|e| {
            user.print(
                TraceMask::ERROR,
                file!(),
                line!(),
                format_args!(
                    "drvAsynIPServerPort: error calling createSocket on {}: {}\n",
                    self.base.port_name,
                    e.message()
                ),
            );
        })?;
        // C `exceptionConnect` (:496).
        self.base.set_connected(true);
        Ok(())
    }

    fn disconnect(&mut self, user: &AsynUser) -> AsynResult<()> {
        user.print(
            TraceMask::FLOW,
            file!(),
            line!(),
            format_args!("drvAsynIPServerPort: {} disconnect\n", self.base.port_name),
        );
        if self.socket_fd().is_some() {
            user.print(
                TraceMask::FLOW,
                file!(),
                line!(),
                format_args!(
                    "drvAsynIPServerPort: close {} connection on port {}.\n",
                    self.base.port_name, self.config.bind_port
                ),
            );
        }
        // C `closeConnection` (drvAsynIPServerPort.c:153-162) closes the
        // listening socket alone: a served client keeps its child port.
        self.stop_accept_loop();
        self.stop_udp_worker();
        *self.udp_socket.lock() = None;
        self.udp_cache.lock().clear();
        *self.listener.lock() = None;
        self.base.set_connected(false);
        Ok(())
    }

    fn shutdown(&mut self) -> AsynResult<()> {
        // BUG 3 fix: the UDP recv worker is spawned by
        // `open_udp_listener` and was joined only inside `disconnect()`.
        // On a normal actor teardown — the request channel closes
        // without an explicit `Disconnect` op — the actor calls
        // `driver.shutdown()` (port_actor.rs run / run_with_shutdown)
        // but NOT `disconnect()`. Without this override the recv thread
        // loops forever holding the bound UDP socket. Join it here so
        // the thread (and the socket it owns) is released on every
        // teardown path, matching the teardown `disconnect()` already
        // performs.
        if let Some(fd) = self.socket_fd() {
            asyn_trace!(
                self.base.trace,
                &self.base.port_name,
                TraceMask::FLOW,
                "drvAsynIPServerPort:ttyCleanup {}: shutdown socket {fd}\n",
                self.base.port_name
            );
        }
        self.stop_accept_loop();
        self.stop_udp_worker();
        *self.udp_socket.lock() = None;
        self.udp_cache.lock().clear();
        *self.listener.lock() = None;
        Ok(())
    }

    fn io_read_octet(&mut self, user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
        if self.config.protocol == IpServerProtocol::Udp {
            // A datagram boundary carries END.
            self.udp_read(user, buf).into()
        } else {
            // TCP: surface the real end-of-message reason from the slot read
            // (CNT when the caller buffer filled, empty on a short read).
            self.base_read_octet(user, buf).into()
        }
    }

    /// `udp_recv_loop` calls each datagram back.
    fn calls_back_octets(&self) -> bool {
        self.config.protocol == IpServerProtocol::Udp
    }

    fn write_octet(&mut self, user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
        if self.config.protocol == IpServerProtocol::Udp {
            // C asyn `writeIt` for UDP server is a one-line
            // `return asynError;` — the server is read-only.
            return Err(AsynError::Status {
                status: AsynStatus::Error,
                message: "UDP server-mode port is read-only (C asyn writeIt returns asynError)"
                    .into(),
            });
        }
        if user.addr < 0 {
            return write_to_every_client(&self.slots, data, user.timeout, &self.server_info);
        }
        let arc = self.slot_arc(user.addr)?;
        let poll = socket_poll_timeout(user.timeout);
        match arc.write_or_close(data, poll, &self.base, &self.server_info) {
            Ok(n) => Ok(n),
            Err(f) => Err(f.error),
        }
    }

    fn io_flush(&mut self, user: &mut AsynUser) -> AsynResult<()> {
        if self.config.protocol == IpServerProtocol::Udp {
            // C registers the UDP server's own `flushIt`
            // (drvAsynIPServerPort.c:676); it discards the cached
            // datagram by resetting `UDPbufferPos`/`UDPbufferSize`
            // (flushIt:244-245) so a flush-then-read waits for a fresh
            // datagram instead of re-returning the stale one. Clearing
            // the cache also lets the recv worker (which only refills
            // when the cache is empty) fetch the next datagram.
            self.udp_cache.lock().clear();
            return Ok(());
        }
        // TCP: each accepted connection is served in C by a full
        // `drvAsynIPPort` child (drvAsynIPServerPort.c:711-715) whose
        // `flushIt` drains the socket (drvAsynIPPort.c:900-915). The Rust
        // child `DrvAsynIPSubport` drains the same slot on its own flush;
        // the parent also serves clients by `addr`, so drain the
        // addressed slot here too. `addr < 0` (broadcast) drains every
        // connected slot, symmetric with the broadcast write path.
        if user.addr < 0 {
            for slot in &self.slots {
                slot.drain_input();
            }
        } else if let Ok(idx) = self.slot_index(user.addr) {
            self.slots[idx].drain_input();
        }
        Ok(())
    }
}

impl DrvAsynIPServerPort {
    fn base_read_octet(
        &mut self,
        user: &AsynUser,
        buf: &mut [u8],
    ) -> AsynResult<(usize, EomReason)> {
        let arc = self.slot_arc(user.addr)?;
        let read = arc
            .read_or_close(buf, user.timeout, None, &self.server_info)
            .map_err(|f| f.error)?;
        // C parity: CNT only when the requested count was reached; a short
        // read leaves the reason empty so the EOS interpose keeps reading.
        Ok((read.n, read.eom(buf.len())))
    }

    /// C `readIt` (drvAsynIPServerPort.c:166-250), the UDP server's read:
    /// `maxchars` 0 is an error (:181-185) and a closed socket is
    /// `asynDisconnected` (:190), both before the cache is touched. An empty
    /// cache is a 1 ms poll returning nothing (:191-194).
    ///
    /// C names the server's `IPDeviceName`, which its configure never sets, so
    /// glibc prints `(null)`; the server's own `serverInfo` stands in for it.
    fn udp_read(&self, user: &AsynUser, buf: &mut [u8]) -> AsynResult<(usize, EomReason)> {
        user.print(
            TraceMask::FLOW,
            file!(),
            line!(),
            format_args!("{} {:p} read.\n", self.server_info, user),
        );
        if buf.is_empty() {
            return Err(maxchars_zero_error());
        }
        if self.udp_socket.lock().is_none() {
            return Err(AsynError::Status {
                status: AsynStatus::Disconnected,
                message: format!("{} UDP socket is closed", self.base.port_name),
            });
        }
        let drained = self.udp_drain_into_eom(buf);
        if drained.0 == 0 {
            std::thread::sleep(Duration::from_millis(1));
        } else {
            let label = format!("{} read {}\n", self.server_info, drained.0);
            user.print_io(
                TraceMask::IO_DRIVER,
                &buf[..drained.0],
                &label,
                file!(),
                line!(),
            );
        }
        Ok(drained)
    }

    /// The copy out of the datagram cache (C :195-217, :243-247): END when
    /// the datagram is consumed, CNT when the caller's buffer is filled, both
    /// on an exact fit. C's `remaining < 0` clamp (:203) has no state here to
    /// guard: `pos` only advances by what is left. An empty cache yields
    /// `(0, empty)`. C's NUL at `data[thisRead]` (:244-245) is not written:
    /// every caller takes exactly `n` bytes (`octet_read` truncates its
    /// zeroed scratch), and C's `tty->nRead` (:223) is never printed, so
    /// neither is observable.
    fn udp_drain_into_eom(&self, buf: &mut [u8]) -> (usize, EomReason) {
        let mut cache = self.udp_cache.lock();
        if cache.is_empty() {
            return (0, EomReason::empty());
        }
        let avail = cache.data.len() - cache.pos;
        let n = avail.min(buf.len());
        buf[..n].copy_from_slice(&cache.data[cache.pos..cache.pos + n]);
        cache.pos += n;
        let mut eom = EomReason::empty();
        if cache.is_empty() {
            cache.clear();
            eom |= EomReason::END;
        }
        if n == buf.len() {
            eom |= EomReason::CNT;
        }
        (n, eom)
    }

    /// Signal the UDP recv worker to stop and join it. Single owner
    /// for the worker-thread teardown transition — `disconnect()` and
    /// `shutdown()` both route through here so no teardown path can
    /// leave the thread (and the socket it holds) alive.
    ///
    /// The worker observes `udp_shutdown` at least every
    /// [`UDP_SHUTDOWN_LOOK`], which caps the join latency. Idempotent:
    /// a no-op when no worker is running (TCP mode, or already torn
    /// down).
    fn stop_udp_worker(&mut self) {
        self.udp_shutdown.store(true, Ordering::SeqCst);
        if let Some(handle) = self.udp_thread.lock().take() {
            let _ = handle.join();
        }
    }

    /// Total bytes currently in the UDP cache (for tests/diagnostics).
    pub fn udp_cache_pending(&self) -> usize {
        let c = self.udp_cache.lock();
        c.data.len().saturating_sub(c.pos)
    }
}

/// How long the UDP recv worker may miss its shutdown.
const UDP_SHUTDOWN_LOOK: Duration = Duration::from_millis(200);

/// UDP recv worker thread. Loops `socket.recv` (source address
/// discarded — C parity, line 311 `recvfrom(fd, buf, size, 0,
/// NULL, NULL)`). Only fetches a fresh datagram when the cache is
/// empty (C parity, line 190 `if Pos==0 && Size==0 then recvfrom
/// else sleep`). Exits when `shutdown` flips to true, looked at every `look`.
///
/// Only the poll waits: on Windows a `recv` that its timeout ends may lose the
/// datagram that arrives at that moment. `socket` is non-blocking.
fn udp_recv_loop(
    socket: Arc<UdpSocket>,
    look: Duration,
    cache: Arc<Mutex<UdpCache>>,
    shutdown: Arc<AtomicBool>,
    port_name: String,
    interrupts: InterruptManager,
) {
    let mut buf = vec![0u8; UDP_MAX_DATAGRAM];
    loop {
        if shutdown.load(Ordering::SeqCst) {
            break;
        }
        // Only `recv` if the cache is fully drained — match C asyn's
        // single-buffer protocol where new data is only fetched once
        // the consumer (read_octet) has finished with the previous
        // datagram.
        let cache_empty = cache.lock().is_empty();
        if !cache_empty {
            std::thread::sleep(Duration::from_millis(1));
            continue;
        }
        let received = match socket::poll_ready(&*socket, socket::Readiness::Readable, Some(look)) {
            Ok(false) => continue,
            Ok(true) => socket.recv(&mut buf),
            Err(e) => Err(e),
        };
        match received {
            Ok(n) => {
                {
                    let mut c = cache.lock();
                    c.data.clear();
                    c.data.extend_from_slice(&buf[..n]);
                    c.pos = 0;
                }
                // C :326-335 — every registered octet callback gets the
                // datagram, unconditionally (no addr test, exactly as for the
                // TCP announcement at :387-398). A datagram is a whole message,
                // so C passes ASYN_EOM_END (:330-331).
                //
                // Fired with the cache lock released: a subscriber's callback
                // runs inline here, and a callback that reads the port back
                // would otherwise deadlock against the lock we still held.
                interrupts.notify_octet(
                    OctetFanOut::EveryUser,
                    InterruptValue {
                        reason: 0,
                        addr: 0,
                        value: ParamValue::Octet(buf[..n].into()),
                        timestamp: SystemTime::now(),
                        iface: Some(InterfaceType::Octet),
                        eom_reason: EomReason::END,
                        ..Default::default()
                    },
                );
            }
            // DRV-56: a non-fatal recv error (a datagram dropped after the
            // poll saw it, or an EINTR signal interruption) must NOT exit the
            // worker — loop and re-check shutdown. C's UDP worker
            // (drvAsynIPServerPort.c:322-337) assigns `UDPbufferSize =
            // recvfrom(...)` with no error check, so on EINTR it stores -1 and
            // silently stops receiving; that is a C bug, not a contract —
            // recover here by retrying instead of copying it.
            // is_nonfatal_read_timeout is the shared owner of the
            // EINTR/WouldBlock/TimedOut "retry, not fatal" set.
            Err(e) if is_nonfatal_read_timeout(e.kind()) => {
                continue;
            }
            Err(e) => {
                // A genuine hard recv error: reception is dead either way (C
                // would 1 ms-busy-spin a worker that never recvfrom's again
                // once UDPbufferSize is stuck at -1). Cleanly exit the thread
                // instead of spinning.
                tracing::warn!(
                    target: "asyn_rs::ip_server_port",
                    port = %port_name,
                    error = %e,
                    "UDP recv error — exiting recv loop"
                );
                break;
            }
        }
    }
}

// --- Child subport (parent:N) ---

/// Child IP subport — represents a single accepted-connection slot
/// of a [`DrvAsynIPServerPort`] as its own asyn port.
///
/// Mirrors C asyn's `drvAsynIPServerPortConfigure` child port model
/// (`drvAsynIPServerPort.c:703-729`): the parent server port
/// pre-creates `maxClients` child asyn ports named `parent:0`,
/// `parent:1`, … so external device support can target a specific
/// client by port name. Each child shares a [`ClientSlot`] handle
/// with the parent — when the parent's accept loop assigns a TCP
/// stream to that slot the child becomes connected; when the slot
/// clears (peer closed or `drop_client`) the child reports
/// disconnected on the next access.
///
/// The child has no listener of its own — `connect()` is a passive
/// state sync (refreshes `base.connected` from the slot's occupancy).
/// Real connect / disconnect transitions are driven by the parent.
pub struct DrvAsynIPSubport {
    base: PortDriverBase,
    slot: Arc<ClientSlot>,
    /// The child's `IPDeviceName`: C configures it with the server's own
    /// hostInfo (drvAsynIPServerPort.c:711-715).
    host_info: String,
}

impl DrvAsynIPSubport {
    fn new(
        port_name: String,
        host_info: String,
        slot: Arc<ClientSlot>,
        no_process_eos: bool,
    ) -> Self {
        let mut base = PortDriverBase::new_exact_flags(
            &port_name,
            1,
            PortFlags {
                multi_device: false,
                can_block: true,
                ..PortFlags::default()
            },
            // C creates each accepted connection as a plain drvAsynIPPort
            // (`drvAsynIPPortConfigure`, drvAsynIPServerPort.c:711;
            // drvAsynIPPort.c:1091-1109).
            InterfaceMask::COMMON | InterfaceMask::OPTION | InterfaceMask::OCTET,
            InterfaceMask::OCTET,
        );
        // The child does not own its link — the slot does, and the parent's accept
        // loop assigns and clears it without this port's actor ever running. Bind
        // `connected` to the slot's own cell rather than caching a copy of it, so
        // a reused slot cannot leave the child stuck at `asynDisconnected`
        // (R13-50). C keeps the same two facts in agreement by having the listener
        // call `connectDevice` on the child the moment it hands it the socket
        // (drvAsynIPServerPort.c:372-375).
        base.share_connection(slot.connection_cell());
        let owner = Arc::clone(&slot);
        base.on_runtime(move |handle, _| owner.bind_child(handle.downgrade()));
        // C's child IS a `drvAsynIPPortConfigure`d port — the listener creates it
        // with exactly that call (drvAsynIPServerPort.c:709-715), passing
        // noAutoConnect=1 and the server's own noProcessEos. So it gets the
        // configure-time shape through the same owner the client port does:
        // interruptProcess=1 (so an I/O-Intr record on `<parent>:<N>` processes)
        // and, unless suppressed, the EOS interpose (so a `\n`-terminated line
        // from a dialled-in device actually terminates a read). Building the
        // child's base by hand is how it came to have neither (R19-107, R19-108).
        DrvAsynIPPort::apply_ip_port_configure(
            &mut base,
            /* noAutoConnect */ true,
            no_process_eos,
        );
        Self {
            base,
            slot,
            host_info,
        }
    }

    /// Peer address currently bound to this subport's slot, if any.
    pub fn peer(&self) -> Option<SocketAddr> {
        self.slot.peer_addr()
    }

    /// The disconnect fan-out this child port owes when [`ClientSlot`] closed its
    /// slot — C `closeConnection`'s `exceptionDisconnect` (drvAsynIPPort.c:216),
    /// which is exactly what makes the listener see the slot as reusable
    /// (drvAsynIPServerPort.c:359-365). The socket is already gone.
    ///
    /// The child is single-device, so its one `dpCommon` is the port's and C
    /// announces the drop once; the edge guard in `set_connected` is that one
    /// announcement.
    fn finish_slot_failure(&mut self, failure: SlotFailure) -> AsynError {
        self.finish_slot_close(failure.closed);
        failure.error
    }

    fn finish_slot_close(&mut self, closed: bool) {
        if closed {
            self.base.set_connected(false);
        }
    }
}

impl PortDriver for DrvAsynIPSubport {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }

    fn connect(&mut self, _user: &AsynUser) -> AsynResult<()> {
        // The child has no link of its own to dial: its socket is the slot's, and
        // the parent's accept loop is what puts one there. C's child `connectIt`
        // is likewise driven by the listener (`connectDevice`,
        // drvAsynIPServerPort.c:372-375) and does no dialling either. So this
        // publishes the slot's state — it cannot change it.
        self.base.sync_connection_edge();
        if !self.base.is_connected() {
            return Err(AsynError::Status {
                status: AsynStatus::Disconnected,
                message: "no client assigned to this subport slot yet".into(),
            });
        }
        Ok(())
    }

    /// C's child port is a full `drvAsynIPPort` (drvAsynIPServerPort.c:711-715), so
    /// `asynSetOption("<parent>:<n>", 0, "disconnectOnReadTimeout", "Y")` lands in
    /// `drvAsynIPPort::setOption` (:978-989), which accepts only `"Y"`/`"N"`
    /// (case-insensitive) and errors on anything else. The option then arms the
    /// first disjunct of `readIt`'s `should_disconnect` (:853-854) — see
    /// `ClientSlot::classify_read_error`.
    ///
    /// The other key C's `setOption` takes, `hostInfo`, re-dials an outbound
    /// connection; an accepted socket has nothing to re-dial, so it is not
    /// modelled here.
    fn set_option(&mut self, _user: &mut AsynUser, key: &str, value: &str) -> AsynResult<()> {
        if key.eq_ignore_ascii_case("disconnectOnReadTimeout") {
            let yes = parse_yn_option("disconnectOnReadTimeout", value)?;
            self.slot.set_disconnect_on_read_timeout(yes);
            return Ok(());
        }
        Err(AsynError::OptionNotFound(key.to_string()))
    }

    fn get_option(&self, _user: &AsynUser, key: &str) -> AsynResult<String> {
        if key.eq_ignore_ascii_case("disconnectOnReadTimeout") {
            // C prints the flag as "Y"/"N" (drvAsynIPPort.c:950-952).
            return Ok(if self.slot.disconnect_on_read_timeout() {
                "Y".to_string()
            } else {
                "N".to_string()
            });
        }
        Err(AsynError::OptionNotFound(key.to_string()))
    }

    fn disconnect(&mut self, _user: &AsynUser) -> AsynResult<()> {
        // Subport disconnect drops the slot — same effect as the parent's
        // drop_client(idx) — and the edge guard announces it once.
        if self.slot.is_occupied() {
            self.slot.clear();
        }
        self.base.set_connected(false);
        Ok(())
    }

    /// A slot read moves bytes or fails having moved none; a peer's close
    /// is a read of none, and closes the slot as a failure can.
    fn io_read_octet(&mut self, user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
        let edges = Some(self.base.announced_edges());
        let read = self
            .slot
            .read_or_close(buf, user.timeout, edges, &self.host_info);
        match read {
            Ok(read) => {
                self.finish_slot_close(read.peer_closed);
                OctetReadResult::ok(read.n, read.eom(buf.len()))
            }
            Err(f) => OctetReadResult::failed(self.finish_slot_failure(f)),
        }
    }

    fn write_octet(&mut self, user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
        let poll = socket_poll_timeout(user.timeout);
        match self
            .slot
            .write_or_close(data, poll, &self.base, &self.host_info)
        {
            Ok(n) => Ok(n),
            Err(f) => Err(self.finish_slot_failure(f)),
        }
    }

    fn io_flush(&mut self, _user: &mut AsynUser) -> AsynResult<()> {
        // C parity: this child port is a full `drvAsynIPPort`
        // (drvAsynIPServerPort.c:711-715) whose `flushIt` tosses all pending
        // socket input (drvAsynIPPort.c:900-915) so a flush-then-read
        // returns only the new reply. Drain this slot's stream through
        // the shared owner.
        self.slot.drain_input();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use fact_budget::FACT_BUDGET;

    /// The listener thread is the only acceptor — C `connectionListener`
    /// (drvAsynIPServerPort.c:297-401) — so a test observes an accept by waiting
    /// for the slot to fill, not by driving the accept itself. Returns `idx`.
    fn wait_for_slot(srv: &DrvAsynIPServerPort, idx: usize) -> usize {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
        while srv.peer(idx as i32).is_none() {
            assert!(
                std::time::Instant::now() < deadline,
                "slot {idx} never filled — the accept loop is not running"
            );
            std::thread::sleep(Duration::from_millis(2));
        }
        idx
    }

    /// The child port names the listener announces to an octet user on
    /// `filter` (C `connectionListener`, drvAsynIPServerPort.c:389-398).
    fn hear_announcements(
        srv: &DrvAsynIPServerPort,
        filter: crate::interrupt::InterruptFilter,
    ) -> (
        Arc<std::sync::Mutex<Vec<String>>>,
        crate::interrupt::SyncCallbackSubscription,
    ) {
        let seen: Arc<std::sync::Mutex<Vec<String>>> = Arc::default();
        let seen_cb = seen.clone();
        let sub = srv
            .base()
            .interrupts
            .register_sync_callback(filter, move |iv: &crate::interrupt::InterruptValue| {
                if let ParamValue::Octet(s) = &iv.value {
                    seen_cb
                        .lock()
                        .unwrap()
                        .push(String::from_utf8_lossy(s).into_owned());
                }
            })
            .unwrap();
        (seen, sub)
    }

    /// Wait for `n` announcements. The announcement is the last thing an accept
    /// does — after the slot fills, which is all [`wait_for_slot`] sees, and
    /// after the child inherits the parent's trace — so a test that checks
    /// anything past the slot waits here.
    fn wait_for_announcements(seen: &std::sync::Mutex<Vec<String>>, n: usize) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
        while seen.lock().unwrap().len() < n {
            assert!(
                std::time::Instant::now() < deadline,
                "{n} announcements never came: {:?}",
                seen.lock().unwrap()
            );
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    /// Re-drive slot reads until the peer's abortive close (RST) becomes
    /// **visible** to the server read, then return the teardown read. Each
    /// `step` performs one read and reports whether the slot is now torn down
    /// (occupied cell cleared / child disconnected — the two are the same shared
    /// cell).
    ///
    /// The retry is for *RST visibility*, not for teardown timing:
    ///
    /// * The RST from `SO_LINGER(0)` + `close()` is not always visible on the
    ///   server's first read — on macOS/BSD it can take an extra poll interval —
    ///   so a `read()` may first return a retryable `asynTimeout` (C's caller
    ///   likewise re-drives `readIt` rather than treating one `EWOULDBLOCK` as a
    ///   disconnect, drvAsynIPPort.c:861-866). Never accept that `Timeout` as
    ///   teardown; keep polling.
    /// * The close does not surface as the *same* status on every platform.
    ///   C runs `closeConnection` — which frees the slot (`exceptionDisconnect`,
    ///   :216 → drvAsynIPServerPort.c:359-365) — on BOTH a fatal errno
    ///   (`asynError`, :859) and a stream EOF `recv()==0` (`asynSuccess`+END,
    ///   :873). Linux delivers an abortive close as `ECONNRESET` (the port's
    ///   `asynError`); macOS/BSD can deliver the very same close as a plain
    ///   `recv()==0` EOF (`Ok(0)`). So accept either.
    ///
    /// Once the RST surfaces the read returns a fatal status, and by then
    /// `read_or_close` has already closed the slot's client on *this* thread, so
    /// the freed slot is observed together with the status on every platform. The
    /// helper asserts exactly that. (This is what the production fall-through fix restored: before
    /// it, macOS `setsockopt(SO_RCVTIMEO)` failed `EINVAL` on the reset socket and
    /// `read_or_close` returned early on every read, so the RST was never `recv`ed
    /// and the slot never tore down — this loop then spun to its deadline.)
    ///
    /// The bounded deadline means a slot whose RST never surfaces still fails
    /// loudly rather than hanging.
    fn read_until_slot_torn_down(
        mut step: impl FnMut() -> (AsynResult<usize>, bool),
    ) -> AsynResult<usize> {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
        loop {
            let (res, torn_down) = step();
            match res {
                // A retryable asynTimeout means the RST is not yet visible and the
                // socket is still intact (C readIt :861-865). Never teardown.
                Err(ref e) if e.status() == AsynStatus::Timeout => {}
                // Any other failure, or a read of nothing, is C's teardown —
                // fatal-errno asynError, or a recv()==0 EOF. `read_or_close` clears
                // the slot on this thread before returning, so it MUST be torn
                // down now.
                Ok(0) | Err(_) => {
                    assert!(
                        torn_down,
                        "the read returned teardown {res:?} but the slot is \
                         still occupied — read_or_close must clear() before returning"
                    );
                    return res;
                }
                Ok(n) => panic!("a closed peer cannot deliver {n} bytes"),
            }
            assert!(
                std::time::Instant::now() < deadline,
                "the peer's abortive close never surfaced to the server read"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    #[test]
    fn parse_basic_ipv4() {
        let cfg = IpServerConfig::parse("0.0.0.0:8080").unwrap();
        assert_eq!(cfg.bind_host, "0.0.0.0");
        assert_eq!(cfg.bind_port, 8080);
        assert_eq!(cfg.max_clients, DEFAULT_MAX_CLIENTS);
    }

    #[test]
    fn parse_with_tcp_token() {
        let cfg = IpServerConfig::parse("127.0.0.1:5000 TCP").unwrap();
        assert_eq!(cfg.bind_host, "127.0.0.1");
        assert_eq!(cfg.bind_port, 5000);
    }

    #[test]
    fn parse_rejects_so_reuseport_token() {
        // C asyn drvAsynIPServerPort.c:618 prints "Unknown protocol"
        // and returns -1 for anything other than tcp/udp. Reject
        // SO_REUSEPORT — it is not a valid token in C asyn.
        assert!(IpServerConfig::parse("0.0.0.0:9000 SO_REUSEPORT").is_err());
        assert!(IpServerConfig::parse("0.0.0.0:9000 TCP SO_REUSEPORT").is_err());
    }

    #[test]
    fn parse_ipv6_bracket_form() {
        let cfg = IpServerConfig::parse("[::1]:7000").unwrap();
        assert_eq!(cfg.bind_host, "::1");
        assert_eq!(cfg.bind_port, 7000);
    }

    #[test]
    fn parse_udp_protocol_token() {
        let cfg = IpServerConfig::parse("0.0.0.0:7000 UDP").unwrap();
        assert_eq!(cfg.protocol, IpServerProtocol::Udp);
        let cfg2 = IpServerConfig::parse("0.0.0.0:7000").unwrap();
        assert_eq!(cfg2.protocol, IpServerProtocol::Tcp, "default is TCP");
    }

    /// DRV-22: `maxClients == 0` is rejected, matching C
    /// `drvAsynIPServerPortConfigure` "No clients." (drvAsynIPServerPort.c:566-569),
    /// not silently coerced to 1. Applies in both TCP and UDP mode (C
    /// checks before parsing the protocol).
    #[test]
    fn with_config_rejects_zero_max_clients() {
        let cfg = IpServerConfig {
            bind_host: "127.0.0.1".into(),
            bind_port: 0,
            protocol: IpServerProtocol::Tcp,
            max_clients: 0,
            no_process_eos: false,
            read_timeout: None,
        };
        match DrvAsynIPServerPort::with_config("zero_clients", cfg) {
            Err(AsynError::Status { message, .. }) => {
                assert!(
                    message.contains("maxClients"),
                    "expected maxClients rejection, got: {message}"
                );
            }
            Ok(_) => panic!("expected maxClients==0 to be rejected"),
            Err(other) => panic!("wrong error variant: {other:?}"),
        }

        // A positive count still builds.
        let ok = IpServerConfig {
            bind_host: "127.0.0.1".into(),
            bind_port: 0,
            protocol: IpServerProtocol::Tcp,
            max_clients: 1,
            no_process_eos: false,
            read_timeout: None,
        };
        assert!(DrvAsynIPServerPort::with_config("one_client", ok).is_ok());
    }

    /// drvAsynIPServerPort.c:655-690: asynCommon, asynInt32 on a TCP listener
    /// only, and asynOctet as an interrupt source; each client is a
    /// `drvAsynIPPortConfigure`d port (:711, drvAsynIPPort.c:1091-1109).
    #[test]
    fn the_ports_register_drv_asyn_ip_server_port_s_interfaces() {
        use InterfaceMask as M;
        let masks = |b: &PortDriverBase| (b.interface_mask(), b.interrupt_mask());
        let tcp = DrvAsynIPServerPort::new("srv_tcp_masks", "127.0.0.1:0").unwrap();
        assert_eq!(
            masks(tcp.base()),
            (M::COMMON | M::INT32 | M::OCTET, M::OCTET)
        );
        let udp = DrvAsynIPServerPort::new("srv_udp_masks", "127.0.0.1:0 udp").unwrap();
        assert_eq!(masks(udp.base()), (M::COMMON | M::OCTET, M::OCTET));
        let client = tcp.make_subport(0).unwrap();
        assert_eq!(
            masks(client.base()),
            (M::COMMON | M::OPTION | M::OCTET, M::OCTET)
        );
    }

    #[test]
    fn get_bounds_is_asyn_int32_base_s() {
        let srv = DrvAsynIPServerPort::new("srv_bounds", "127.0.0.1:0").unwrap();
        assert_eq!(srv.get_bounds_int32(&AsynUser::default()).unwrap(), (0, 0));
    }

    /// A port another listener holds fails the bind in C's words, naming the
    /// configured serverInfo (drvAsynIPServerPort.c:455-461).
    #[cfg(target_os = "linux")]
    #[test]
    fn a_server_port_in_use_fails_the_bind_in_c_s_words() {
        let holder = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let spec = format!("127.0.0.1:{}", holder.local_addr().unwrap().port());
        let mut srv = DrvAsynIPServerPort::new("srv_inuse", &spec).unwrap();
        let err = srv.connect(&AsynUser::default()).unwrap_err();
        assert_eq!(
            err.message(),
            format!("Error in binding {spec}: Address already in use")
        );
    }

    fn server_setup_failure(step: socket::SetupStep) -> String {
        server_setup_failure_text(
            "127.0.0.1:5025",
            &socket::SetupError {
                step,
                error: std::io::Error::other("cause"),
            },
        )
    }

    /// drvAsynIPServerPort.c:413-417.
    #[test]
    fn a_server_socket_that_cannot_be_created_is_reported_in_c_s_words() {
        assert_eq!(
            server_setup_failure(socket::SetupStep::Create),
            "Can't create socket: cause"
        );
    }

    /// drvAsynIPServerPort.c:448-454.
    #[test]
    fn a_reuse_address_option_that_fails_is_reported_in_c_s_words() {
        assert_eq!(
            server_setup_failure(socket::SetupStep::ReuseAddress),
            "Error calling setsockopt 127.0.0.1:5025: cause"
        );
    }

    /// drvAsynIPServerPort.c:465-473.
    #[test]
    fn a_listen_that_fails_is_reported_in_c_s_words() {
        assert_eq!(
            server_setup_failure(socket::SetupStep::Listen),
            "Error calling listen() on 127.0.0.1:5025:  cause"
        );
    }

    /// A bind host that does not resolve is C's lookup text with the errno the
    /// resolver left (drvAsynIPServerPort.c:431-434). `getaddrinfo` promises
    /// no errno, so the expected one is what the host's resolver leaves: EAGAIN
    /// for a bare name and 0 for `.invalid` on one Linux box, 0 for both on
    /// another.
    #[cfg(unix)]
    #[test]
    fn an_unresolvable_bind_host_is_reported_with_the_resolver_s_errno() {
        /// What C `hostToIPAddr` (osdSock.c:250-273) leaves in `errno`.
        fn resolver_errno(host: &str) -> String {
            let node = std::ffi::CString::new(host).unwrap();
            // SAFETY: zeroed `addrinfo` is the hint C builds with `memset`.
            let mut hint: libc::addrinfo = unsafe { std::mem::zeroed() };
            hint.ai_family = libc::AF_INET;
            let mut result: *mut libc::addrinfo = std::ptr::null_mut();
            // SAFETY: `node` is NUL-terminated; a failed call allocates nothing.
            let ret =
                unsafe { libc::getaddrinfo(node.as_ptr(), std::ptr::null(), &hint, &mut result) };
            assert_ne!(ret, 0, "{host} resolved");
            errno_text(&std::io::Error::last_os_error())
        }
        for host in ["nonexistent-host-xyz", "no-such-nic.invalid"] {
            let srv = DrvAsynIPServerPort::new("rb_unresolved", &format!("{host}:0")).unwrap();
            let why = resolver_errno(host);
            assert_eq!(
                srv.resolve_bind_addr().unwrap_err().message(),
                format!("using ANY interface, cannot lookup '{host}': {why}")
            );
        }
    }

    /// DRV-19: bind-host resolution. C `createServerSocket`
    /// (drvAsynIPServerPort.c:420-437) defaults to `INADDR_ANY` and only
    /// overrides it for a non-empty host that is not `"localhost"`. An
    /// empty host and `"localhost"` (any case) both bind `0.0.0.0`; an IP
    /// literal binds verbatim. The pre-fix bare `SocketAddr::parse` of
    /// `host:port` rejected all three of empty/localhost/hostname.
    #[test]
    fn resolve_bind_addr_maps_localhost_and_empty_to_inaddr_any() {
        let any = IpAddr::from([0, 0, 0, 0]);

        let empty = DrvAsynIPServerPort::new("rb_empty", ":0").unwrap();
        assert_eq!(
            empty.resolve_bind_addr().unwrap().ip(),
            any,
            "empty host => INADDR_ANY"
        );

        let lh = DrvAsynIPServerPort::new("rb_localhost", "localhost:0").unwrap();
        assert_eq!(
            lh.resolve_bind_addr().unwrap().ip(),
            any,
            "localhost => INADDR_ANY (C does NOT map it to loopback)"
        );

        let lh_upper = DrvAsynIPServerPort::new("rb_localhost_upper", "LocalHost:0").unwrap();
        assert_eq!(
            lh_upper.resolve_bind_addr().unwrap().ip(),
            any,
            "localhost match is case-insensitive (C epicsStrCaseCmp)"
        );

        let explicit = DrvAsynIPServerPort::new("rb_explicit", "127.0.0.1:0").unwrap();
        assert_eq!(
            explicit.resolve_bind_addr().unwrap().ip(),
            IpAddr::from([127, 0, 0, 1]),
            "explicit IP literal binds verbatim"
        );
    }

    /// DRV-19 end-to-end: a `localhost`-named server now binds and
    /// listens. Pre-fix the bare `SocketAddr::parse("localhost:0")`
    /// errored, so a named-host server could never `connect()`.
    #[test]
    fn connect_localhost_named_host_binds() {
        let mut srv = DrvAsynIPServerPort::new("rb_connect_lh", "localhost:0").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        assert!(srv.local_port() > 0, "listener bound to an ephemeral port");
        srv.disconnect(&AsynUser::default()).unwrap();
    }

    /// DRV-18: the UDP server socket enables SO_REUSEPORT (datagram
    /// fanout) while the TCP listener does not. C calls
    /// `epicsSocketEnableAddressUseForDatagramFanout` (SO_REUSEPORT +
    /// SO_REUSEADDR) for SOCK_DGRAM only (drvAsynIPServerPort.c:444-447);
    /// the TCP path gets SO_REUSEADDR alone (:448). Read the option back
    /// off the bound socket so the assertion does not depend on the
    /// platform's permissive double-bind behaviour.
    #[cfg(unix)]
    #[test]
    fn reuse_port_set_for_udp_only_not_tcp() {
        use socket2::SockRef;

        let mut udp = DrvAsynIPServerPort::new("rp_udp", "127.0.0.1:0 UDP").unwrap();
        udp.connect(&AsynUser::default()).unwrap();
        {
            let g = udp.udp_socket.lock();
            let s = g.as_ref().expect("udp socket bound");
            assert!(
                SockRef::from(&**s).reuse_port().unwrap(),
                "UDP server must enable SO_REUSEPORT (C datagram-fanout helper)"
            );
        }
        udp.disconnect(&AsynUser::default()).unwrap();

        let mut tcp = DrvAsynIPServerPort::new("rp_tcp", "127.0.0.1:0").unwrap();
        tcp.connect(&AsynUser::default()).unwrap();
        {
            let g = tcp.listener.lock();
            let s = g.as_ref().expect("tcp listener bound");
            assert!(
                !SockRef::from(s).reuse_port().unwrap(),
                "TCP listener must NOT set SO_REUSEPORT (fanout is UDP-only in C)"
            );
        }
        tcp.disconnect(&AsynUser::default()).unwrap();
    }

    /// DRV-20: a flush on the UDP server discards the cached datagram (C
    /// `flushIt` resets `UDPbufferPos`/`UDPbufferSize`,
    /// drvAsynIPServerPort.c:256-257), so a flush-then-read waits for a
    /// fresh datagram instead of re-returning the stale one.
    #[test]
    fn udp_server_flush_discards_cached_datagram() {
        let mut srv = DrvAsynIPServerPort::new("udp_flush", "127.0.0.1:0 UDP").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        // Seed a datagram directly so the assertion is deterministic.
        {
            let mut cache = srv.udp_cache.lock();
            cache.data = b"stale".to_vec();
            cache.pos = 0;
        }
        assert_eq!(srv.udp_cache_pending(), 5);

        let mut user = AsynUser::default().with_addr(0);
        srv.io_flush(&mut user).unwrap();
        assert_eq!(
            srv.udp_cache_pending(),
            0,
            "flush must discard the cached datagram"
        );

        let mut buf = [0u8; 16];
        let n = srv
            .io_read_octet(&AsynUser::default().with_addr(0), &mut buf)
            .into_count()
            .unwrap();
        assert_eq!(
            n, 0,
            "flush-then-read must not re-return the stale datagram"
        );
    }

    /// DRV-20 (TCP sibling, found in adversarial review): a flush on a
    /// TCP server connection drains staged socket input, matching C's
    /// child `drvAsynIPPort::flushIt` (drvAsynIPPort.c:900-915) — each
    /// server child is a full `drvAsynIPPort` (drvAsynIPServerPort.c:711-715).
    /// Pre-fix the TCP flush was a no-op and a flush-then-read returned
    /// the stale bytes. Exercises the parent's addr-routed flush path.
    #[test]
    fn tcp_server_flush_drains_staged_socket_input() {
        use std::io::Write as _;
        use std::net::TcpStream as ClientStream;

        let mut srv = DrvAsynIPServerPort::new("tcp_flush_drain", "127.0.0.1:0").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let port = srv.local_port();

        let mut client = ClientStream::connect(("127.0.0.1", port)).unwrap();
        let idx = wait_for_slot(&srv, 0);
        client.write_all(b"stale-bytes").unwrap();
        client.flush().unwrap();
        // Let the bytes land on the server socket (instant on loopback).
        std::thread::sleep(Duration::from_millis(50));

        let mut user = AsynUser::default().with_addr(idx as i32);
        srv.io_flush(&mut user).unwrap();

        // The staged bytes were drained: a short-timeout read returns no
        // data (times out) rather than the stale "stale-bytes".
        let read_user = AsynUser::default()
            .with_addr(idx as i32)
            .with_timeout(Duration::from_millis(100));
        let mut buf = [0u8; 64];
        match srv.io_read_octet(&read_user, &mut buf).into_count() {
            Err(AsynError::Status {
                status: AsynStatus::Timeout,
                ..
            }) => {}
            Ok(0) => {}
            other => panic!("expected drained (timeout / 0 bytes), got {other:?}"),
        }

        srv.disconnect(&AsynUser::default()).unwrap();
    }

    /// R11-C9: a client whose socket dies mid-read must lose its slot.
    ///
    /// C serves each accepted connection with a full `drvAsynIPPort` child
    /// (drvAsynIPServerPort.c:703-729), whose `readIt` calls `closeConnection` on
    /// *any* errno outside `EWOULDBLOCK`/`EINTR` (drvAsynIPPort.c:851-860), not
    /// just on EOF — and `closeConnection`'s `exceptionDisconnect` (:216) is
    /// exactly what makes the listener's `isConnected` scan hand the slot to the
    /// next client (drvAsynIPServerPort.c:359-365).
    ///
    /// The port tore down on EOF only, so a peer that vanished with an RST
    /// (`ECONNRESET` — a crashed client, a NAT drop) kept its slot forever, and
    /// once the table filled no client could reconnect.
    #[test]
    fn a_fatal_read_error_frees_the_client_slot() {
        use socket2::{Domain, Socket, Type};

        // max_clients = 1: the slot is the whole table, so "the slot was freed"
        // and "the next client can connect" are the same assertion.
        let mut config = IpServerConfig::parse("127.0.0.1:0 TCP").unwrap();
        config.max_clients = 1;
        let mut srv = DrvAsynIPServerPort::with_config("rst_frees_slot", config).unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let port = srv.local_port();

        // A client that dies with an RST rather than a FIN: SO_LINGER(0) makes
        // close() send RST, so the server's next read gets ECONNRESET — a fatal
        // errno, not the EOF the port already handled.
        let addr: SocketAddr = format!("127.0.0.1:{port}").parse().unwrap();
        let client = Socket::new(Domain::IPV4, Type::STREAM, None).unwrap();
        client.connect(&addr.into()).unwrap();
        let idx = wait_for_slot(&srv, 0);
        assert_eq!(idx, 0);
        assert!(srv.slots[0].is_occupied(), "the client owns the only slot");

        client.set_linger(Some(Duration::ZERO)).unwrap();
        drop(client); // RST
        std::thread::sleep(Duration::from_millis(50));

        let read_user = AsynUser::default()
            .with_addr(0)
            .with_timeout(Duration::from_millis(200));
        let mut buf = [0u8; 64];
        // Re-drive the read past a not-yet-visible RST until the abortive close
        // surfaces. Each step reads then reports whether the slot is now free. The
        // helper accepts C's fatal-errno asynError (Linux ECONNRESET) or recv==0
        // EOF (macOS), never a retryable Timeout, and asserts the slot is torn
        // down in the same step the teardown appears (read_or_close clears it on
        // this thread before returning).
        let res = read_until_slot_torn_down(|| {
            let res = srv.io_read_octet(&read_user, &mut buf).into_count();
            (res, !srv.slots[0].is_occupied())
        });
        assert!(
            matches!(&res, Ok(0)) || matches!(&res, Err(e) if e.status() == AsynStatus::Error),
            "an abortive close is C's fatal-errno asynError or a recv==0 EOF, got {res:?}"
        );
        // Guaranteed by the helper's exit condition; kept as an explicit statement
        // of the C invariant (closeConnection frees the slot, not just on EOF).
        assert!(
            !srv.slots[0].is_occupied(),
            "C's readIt closeConnection frees the slot on a fatal errno, not just on EOF"
        );

        // …and the slot really is reusable: a second client takes it.
        let _client2 = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
        wait_for_slot(&srv, 0);

        srv.disconnect(&AsynUser::default()).unwrap();
    }

    /// A child port's error texts name C's `IPDeviceName`, which is the
    /// server's hostInfo verbatim (drvAsynIPServerPort.c:711-715), not the
    /// child's `parent:N` port name.
    #[test]
    fn a_child_port_error_names_the_server_s_host_info() {
        let mut srv = DrvAsynIPServerPort::new("srv_name", "127.0.0.1:0").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let port = srv.local_port();
        let mut child = srv.make_subport(0).unwrap();
        let _client = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
        wait_for_slot(&srv, 0);
        child.connect(&AsynUser::default()).unwrap();
        let user = AsynUser::default().with_timeout(Duration::from_millis(50));
        let err = child.io_read_octet(&user, &mut [0u8; 8]).unwrap_err();
        assert_eq!(
            err.message(),
            format!(
                "127.0.0.1:0 timeout: {}",
                crate::drivers::ip_port::would_block_text()
            )
        );
    }

    /// W10-D5: the child port honours `disconnectOnReadTimeout`.
    ///
    /// C serves each accepted connection with a full `drvAsynIPPort`
    /// (drvAsynIPServerPort.c:711-715), so `asynSetOption("<parent>:<n>", 0,
    /// "disconnectOnReadTimeout", "Y")` reaches `drvAsynIPPort::setOption`
    /// (:978-989) and arms the *first* disjunct of `readIt`'s `should_disconnect`
    /// (:853-854): a read that merely times out closes the connection. The port
    /// modelled only the second (fatal-errno) disjunct, so a silent peer held its
    /// slot forever and the server could not reclaim it.
    ///
    /// C's `pasynUser->timeout > 0` term is checked too: a zero-timeout *poll*
    /// must not kill a healthy client.
    #[test]
    fn the_child_port_honours_disconnect_on_read_timeout() {
        let mut config = IpServerConfig::parse("127.0.0.1:0 TCP").unwrap();
        config.max_clients = 1;
        let mut srv = DrvAsynIPServerPort::with_config("srv_drto", config).unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let port = srv.local_port();
        let mut child = srv.make_subport(0).unwrap();

        // Default is off (C `tty->disconnectOnReadTimeout` is 0 unless set): a
        // silent peer times out and keeps its slot.
        let _client = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
        wait_for_slot(&srv, 0);
        child.connect(&AsynUser::default()).unwrap();
        let user = AsynUser::default().with_timeout(Duration::from_millis(50));
        let mut buf = [0u8; 64];
        let err = child.io_read_octet(&user, &mut buf).unwrap_err();
        assert_eq!(err.status(), AsynStatus::Timeout, "got {err:?}");
        // C `readIt`'s `"%s timeout: %s"` with the recv errno's `strerror`
        // (drvAsynIPPort.c:861-865).
        assert!(
            err.message().ends_with(&format!(
                " timeout: {}",
                crate::drivers::ip_port::would_block_text()
            )),
            "got {err:?}"
        );
        assert!(
            srv.slots[0].is_occupied(),
            "with the option off a read timeout leaves the socket intact (C :864-865)"
        );

        // asynSetOption("srv_drto:0", 0, "disconnectOnReadTimeout", "Y").
        let mut opt_user = AsynUser::default();
        child
            .set_option(&mut opt_user, "disconnectOnReadTimeout", "Y")
            .unwrap();
        assert_eq!(
            child
                .get_option(&AsynUser::default(), "disconnectOnReadTimeout")
                .unwrap(),
            "Y"
        );

        // A zero-timeout poll is exempt (C's `pasynUser->timeout > 0`).
        let poll_user = AsynUser::default().with_timeout(Duration::ZERO);
        let err = child.io_read_octet(&poll_user, &mut buf).unwrap_err();
        assert_eq!(err.status(), AsynStatus::Timeout, "got {err:?}");
        assert!(
            srv.slots[0].is_occupied(),
            "a zero-timeout poll is not a read timeout C tears down on (:853)"
        );

        // …but a real timed read now closes the connection, and C reports that
        // branch as asynError, never as a retryable asynTimeout (:855-860).
        let err = child.io_read_octet(&user, &mut buf).unwrap_err();
        assert_eq!(err.status(), AsynStatus::Error, "got {err:?}");
        // `"%s read error: %s"` (drvAsynIPPort.c:852-859).
        assert!(
            err.message().ends_with(&format!(
                " read error: {}",
                crate::drivers::ip_port::would_block_text()
            )),
            "got {err:?}"
        );
        assert!(
            !srv.slots[0].is_occupied(),
            "disconnectOnReadTimeout=Y frees the slot on a read timeout \
             (drvAsynIPPort.c:853-854, first disjunct)"
        );
        assert!(!child.base().is_connected());

        // The freed slot takes the next client (the point of the option).
        let _client2 = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
        wait_for_slot(&srv, 0);
        assert!(child.base().is_connected());
        // …and the option survives the slot reuse, as C's child port does.
        assert_eq!(
            child
                .get_option(&AsynUser::default(), "disconnectOnReadTimeout")
                .unwrap(),
            "Y"
        );

        srv.disconnect(&AsynUser::default()).unwrap();
    }

    /// R13-50: a reused slot must revive the child subport.
    ///
    /// C's listener does it explicitly: when the free-slot scan hands slot `i` to
    /// a new client it sets `pl->fd = clientFd` and calls
    /// `pasynCommonSyncIO->connectDevice(pl->pasynUser)` on the child port
    /// (drvAsynIPServerPort.c:358-360), which drives the child's `connectIt` and
    /// its `exceptionConnect`. It has to: the child's own `isConnected` is what
    /// the *next* free-slot scan reads (:358-365), so C cannot leave a child
    /// disconnected while its slot holds a live socket.
    ///
    /// The port cached the child's `connected` in its own `PortDriverBase`, which
    /// only the child's actor could write and which the parent's accept loop never
    /// reached. Any teardown — EOF, and after R11-C9 any fatal errno — latched it
    /// false, and since the child is `noAutoConnect` nothing ever set it back: the
    /// next client accepted into that slot was served by a port that refused every
    /// read and write with `asynDisconnected`, forever, over a live socket.
    /// C's child is a single-device `drvAsynIPPort`: `closeConnection`'s one
    /// `exceptionDisconnect` (drvAsynIPPort.c:216) is the only announcement a
    /// dropped client makes on it.
    #[test]
    fn a_dropped_client_is_announced_once_on_the_child() {
        let mut config = IpServerConfig::parse("127.0.0.1:0 TCP").unwrap();
        config.max_clients = 1;
        let mut srv = DrvAsynIPServerPort::with_config("slot_once", config).unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let port = srv.local_port();
        let mut child = srv.make_subport(0).unwrap();
        let events = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let seen = events.clone();
        let _g = child.base().announcer.add_user(-1, move |e| {
            seen.lock().push((e.exception, e.addr));
        });

        let client = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
        wait_for_slot(&srv, 0);
        child.connect(&AsynUser::default()).unwrap();
        drop(client);
        let read_user = AsynUser::default().with_timeout(Duration::from_millis(200));
        let mut buf = [0u8; 64];
        let _ = read_until_slot_torn_down(|| {
            let res = child.io_read_octet(&read_user, &mut buf).into_count();
            (res, !child.base().is_connected())
        });
        assert_eq!(
            *events.lock(),
            [(AsynException::Connect, -1), (AsynException::Connect, -1)],
            "one connect, one disconnect"
        );
    }

    /// `read` until the peer's close is visible: the first outcome that is not
    /// a retryable timeout.
    fn read_past_timeouts(mut read: impl FnMut() -> OctetReadResult) -> OctetReadResult {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
        loop {
            let r = read();
            if !matches!(&r.status, Err(e) if e.status() == AsynStatus::Timeout) {
                return r;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "the close never surfaced"
            );
        }
    }

    /// C serves a client with a `drvAsynIPPort` child, whose `readIt` takes the
    /// peer's FIN (`recv() == 0`) as `closeConnection` and still returns
    /// `asynSuccess`, with no bytes and END (drvAsynIPPort.c:869-885). The read
    /// failed with `asynDisconnected`, an error C does not report, so a program
    /// that reads a line per request (asyn's ipSNCServer.st) took the close for
    /// a read error.
    #[test]
    fn a_peer_close_is_a_successful_read_of_nothing_with_end() {
        let mut config = IpServerConfig::parse("127.0.0.1:0 TCP").unwrap();
        config.max_clients = 1;
        let mut srv = DrvAsynIPServerPort::with_config("fin_is_end", config).unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let port = srv.local_port();
        let mut child = srv.make_subport(0).unwrap();
        let read_user = AsynUser::default().with_timeout(Duration::from_millis(200));
        let mut buf = [0u8; 64];

        let client = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
        wait_for_slot(&srv, 0);
        child.connect(&AsynUser::default()).unwrap();
        drop(client);
        let read = read_past_timeouts(|| child.io_read_octet(&read_user, &mut buf));
        assert_eq!(read.unwrap(), (0, EomReason::END));
        assert!(!child.base().is_connected());
        assert!(!srv.slots[0].is_occupied());

        // The parent's addressed read of the slot is the same read.
        let client = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
        wait_for_slot(&srv, 0);
        drop(client);
        let read_user = read_user.with_addr(0);
        let read = read_past_timeouts(|| srv.io_read_octet(&read_user, &mut buf));
        assert_eq!(read.unwrap(), (0, EomReason::END));
        assert!(!srv.slots[0].is_occupied());
    }

    /// C's listener publishes the child's connect edge itself (`connectDevice`,
    /// drvAsynIPServerPort.c:372-375), so a callback on `<parent>:<N>` hears a
    /// client arrive with no request queued on the child, and hears the slot
    /// cleared off the child's thread the same way. The parent announces only
    /// its own listen: C's server port never raises an exception for a client.
    #[test]
    fn the_child_publishes_its_slot_edges_with_no_request_of_its_own() {
        use crate::runtime::{RuntimeConfig, create_port_runtime_unclaimed};

        let mut config = IpServerConfig::parse("127.0.0.1:0 TCP").unwrap();
        config.max_clients = 1;
        let mut srv = DrvAsynIPServerPort::with_config("slot_eager", config).unwrap();
        let child = srv.make_subport(0).unwrap();
        let events = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let seen = events.clone();
        let _g = child.base().announcer.add_user(-1, move |e| {
            seen.lock().push(e.exception);
        });
        let (child_rt, _actor) =
            create_port_runtime_unclaimed(child, RuntimeConfig::default()).unwrap();
        let parent_events = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let heard = parent_events.clone();
        let _p = srv.base().announcer.add_user(0, move |e| {
            heard.lock().push((e.exception, e.addr));
        });
        srv.connect(&AsynUser::default()).unwrap();
        let wait_for = |n: usize| {
            let until = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
            while events.lock().len() < n {
                assert!(Instant::now() < until, "edge {n} never published");
                std::thread::sleep(Duration::from_millis(5));
            }
        };

        let _client = std::net::TcpStream::connect(("127.0.0.1", srv.local_port())).unwrap();
        wait_for(3);
        srv.drop_client(0).unwrap();
        wait_for(4);
        // The connect, then the parent's masks copied onto the child (:385-386),
        // then the drop.
        assert_eq!(
            *events.lock(),
            [
                AsynException::Connect,
                AsynException::TraceMask,
                AsynException::TraceIoMask,
                AsynException::Connect
            ],
        );
        assert_eq!(
            *parent_events.lock(),
            [(AsynException::Connect, -1)],
            "the parent's listen, and nothing per client"
        );
        drop(child_rt);
    }

    /// C's parent disconnect closes the listener alone (drvAsynIPServerPort.c:
    /// 153-162): the served client keeps its slot and its child stays up.
    #[test]
    fn a_parent_disconnect_leaves_the_served_client_alone() {
        use crate::runtime::{RuntimeConfig, create_port_runtime_unclaimed};
        use std::io::{Read, Write};

        let mut config = IpServerConfig::parse("127.0.0.1:0 TCP").unwrap();
        config.max_clients = 1;
        let mut srv = DrvAsynIPServerPort::with_config("slot_keep", config).unwrap();
        let child = srv.make_subport(0).unwrap();
        let events = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let seen = events.clone();
        let _g = child.base().announcer.add_user(-1, move |e| {
            seen.lock().push(e.exception);
        });
        let (child_rt, _actor) =
            create_port_runtime_unclaimed(child, RuntimeConfig::default()).unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let mut client = std::net::TcpStream::connect(("127.0.0.1", srv.local_port())).unwrap();
        let until = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
        while events.lock().len() < 3 {
            assert!(Instant::now() < until, "the child never connected");
            std::thread::sleep(Duration::from_millis(5));
        }

        srv.disconnect(&AsynUser::default()).unwrap();
        std::thread::sleep(Duration::from_millis(100));
        assert!(
            srv.slots[0].is_occupied(),
            "the parent disconnect cleared the slot"
        );
        assert_eq!(events.lock().len(), 3, "the child heard a drop");
        let handle = child_rt.port_handle().clone();
        handle
            .submit_blocking(
                crate::request::RequestOp::OctetWrite {
                    data: b"hi".to_vec(),
                },
                AsynUser::new(0).with_timeout(Duration::from_secs(2)),
            )
            .unwrap();
        let mut got = [0u8; 2];
        client.read_exact(&mut got).unwrap();
        assert_eq!(&got, b"hi");
        client.write_all(b"x").unwrap();
        drop(child_rt);
    }

    /// C clears the EOS layer at each of the child's connects and disconnects
    /// (asynInterposeEos.c:142-148), on the child's own thread.
    #[test]
    fn a_client_s_unfinished_line_does_not_begin_the_next_one_s() {
        let user = AsynUser::default().with_timeout(FACT_BUDGET);
        let line = |child: &mut DrvAsynIPSubport| {
            let mut buf = [0u8; 64];
            let (n, _) = crate::port::octet_read_chain(child, &user, &mut buf).unwrap();
            String::from_utf8_lossy(&buf[..n]).into_owned()
        };
        for heard_the_close in [true, false] {
            let srv = DrvAsynIPServerPort::new("slot_line", "127.0.0.1:0").unwrap();
            let mut child = srv.make_subport(0).unwrap();
            child.set_input_eos(&AsynUser::default(), b"\n").unwrap();
            let mut first = connect_client(&srv.slots[0]);
            child.connect(&AsynUser::default()).unwrap();
            first.write_all(b"one\nleft").unwrap();
            assert_eq!(line(&mut child), "one");

            srv.slots[0].clear();
            if heard_the_close {
                child.base_mut().sync_connection_edge();
            }
            let mut next = connect_client(&srv.slots[0]);
            next.write_all(b"two\n").unwrap();
            child.connect(&AsynUser::default()).unwrap();
            assert_eq!(line(&mut child), "two");
        }
    }

    /// The slot changes hands between the request's own look at the link and
    /// its read, as C's cannot: the listener's connect waits for the port.
    #[test]
    fn a_read_let_in_for_one_client_takes_nothing_from_the_next() {
        let srv = DrvAsynIPServerPort::new("slot_late_read", "127.0.0.1:0").unwrap();
        let mut child = srv.make_subport(0).unwrap();
        let _first = connect_client(&srv.slots[0]);
        child.connect(&AsynUser::default()).unwrap();
        srv.slots[0].clear();
        let mut next = connect_client(&srv.slots[0]);
        next.write_all(b"two").unwrap();

        let user = AsynUser::default().with_timeout(FACT_BUDGET);
        let mut buf = [0u8; 8];
        let late = child.io_read_octet(&user, &mut buf).unwrap_err();
        assert_eq!(late.status(), AsynStatus::Disconnected);
        child.connect(&AsynUser::default()).unwrap();
        let (n, _) = child.io_read_octet(&user, &mut buf).unwrap();
        assert_eq!(&buf[..n], b"two");
    }

    #[test]
    fn a_reused_client_slot_revives_the_child_subport() {
        use socket2::{Domain, Socket, Type};

        let mut config = IpServerConfig::parse("127.0.0.1:0 TCP").unwrap();
        config.max_clients = 1;
        let mut srv = DrvAsynIPServerPort::with_config("slot_revive", config).unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let port = srv.local_port();
        let mut child = srv.make_subport(0).unwrap();

        // First client, killed with an RST so the read tears the slot down through
        // the fatal-errno path (C drvAsynIPPort.c:851-860).
        let addr: SocketAddr = format!("127.0.0.1:{port}").parse().unwrap();
        let victim = Socket::new(Domain::IPV4, Type::STREAM, None).unwrap();
        victim.connect(&addr.into()).unwrap();
        wait_for_slot(&srv, 0);
        // An explicit connect on the child for the *first* client — C's
        // `connectDevice`, and the only route by which a cached flag could ever
        // have become true. Handing it to the first client isolates the defect to
        // the *reuse*: the second client gets no extra call here, exactly as in C,
        // where the listener's own `connectDevice` on assignment is all there is.
        child.connect(&AsynUser::default()).unwrap();
        assert!(
            child.base().is_connected(),
            "the child serves the new client"
        );

        victim.set_linger(Some(Duration::ZERO)).unwrap();
        drop(victim); // RST
        std::thread::sleep(Duration::from_millis(50));

        let read_user = AsynUser::default().with_timeout(Duration::from_millis(200));
        let mut buf = [0u8; 64];
        // Same abortive-close portability as `a_fatal_read_error_frees_the_client_slot`:
        // re-drive the read past a not-yet-visible RST until the close surfaces
        // (the child's `is_connected` is the slot's own shared cell), and accept
        // either C teardown (fatal-errno asynError on Linux, recv==0 EOF on
        // macOS) — never a retryable Timeout.
        let res = read_until_slot_torn_down(|| {
            let res = child.io_read_octet(&read_user, &mut buf).into_count();
            (res, !child.base().is_connected())
        });
        assert!(
            matches!(&res, Ok(0)) || matches!(&res, Err(e) if e.status() == AsynStatus::Error),
            "an abortive close is C's fatal-errno asynError or a recv==0 EOF, got {res:?}"
        );
        // Guaranteed by the helper's exit condition; kept as an explicit statement
        // of the C invariant (closeConnection + exceptionDisconnect on the child).
        assert!(
            !child.base().is_connected(),
            "the child's own read tore the slot down (C closeConnection + exceptionDisconnect)"
        );
        assert!(!srv.slots[0].is_occupied());

        // The next client takes the freed slot. C connects the child on assignment,
        // so the child must serve it — the socket is live and the port must say so.
        let mut client2 = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
        wait_for_slot(&srv, 0);
        assert!(
            child.base().is_connected(),
            "a reused slot revives the child: C calls connectDevice on it \
             (drvAsynIPServerPort.c:372-375)"
        );

        // …and the revival is real I/O, not just a flag: the child must talk to the
        // new client over the slot's socket.
        let mut write_user = AsynUser::default();
        child
            .write_octet(&mut write_user, b"hello\n")
            .expect("the revived child must write to the new client's socket");
        let mut got = [0u8; 6];
        client2
            .set_read_timeout(Some(Duration::from_secs(1)))
            .unwrap();
        client2.read_exact(&mut got).unwrap();
        assert_eq!(&got, b"hello\n");

        client2.write_all(b"world\n").unwrap();
        // As the child's actor does ahead of every request.
        child.base_mut().sync_connection_edge();
        let n = child
            .io_read_octet(&read_user, &mut buf)
            .into_count()
            .expect("the revived child must read from the new client's socket");
        assert_eq!(&buf[..n], b"world\n");

        srv.disconnect(&AsynUser::default()).unwrap();
    }

    /// DRV-20: a TCP flush with no connected client is a harmless no-op
    /// (C guards the drain on `fd != INVALID_SOCKET`).
    #[test]
    fn tcp_server_flush_no_connection_is_harmless() {
        let mut srv = DrvAsynIPServerPort::new("tcp_flush_empty", "127.0.0.1:0").unwrap();
        let mut user = AsynUser::default().with_addr(0);
        srv.io_flush(&mut user).unwrap();
        // Broadcast addr also harmless with no slots occupied.
        let mut bcast = AsynUser::default().with_addr(-1);
        srv.io_flush(&mut bcast).unwrap();
    }

    /// The canonical `drvAsynIPServerPort` use, end to end: a device dials into
    /// the IOC and sends `\n`-terminated lines. C's child port is a real
    /// `drvAsynIPPort` with the EOS interpose, so the read terminates on the
    /// terminator and fans the raw chunk out to the port's I/O-Intr users.
    ///
    /// Before the child went through `apply_ip_port_configure` it had an empty
    /// interpose chain and `octet_interrupt_process == false`: the read ran to
    /// the buffer bound (here: it would have returned "line1\nline2\n" in one
    /// go), and no interrupt user ever heard from it.
    #[test]
    fn a_child_port_terminates_a_read_on_the_terminator_and_fans_it_out() {
        use crate::interrupt::{InterruptFilter, InterruptValue};
        use std::io::Write as _;
        use std::net::TcpStream as ClientStream;
        use std::sync::Mutex as StdMutex;

        let mut srv = DrvAsynIPServerPort::new("srv_eos", "127.0.0.1:0").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let port = srv.local_port();

        let mut client = ClientStream::connect(("127.0.0.1", port)).unwrap();
        let idx = wait_for_slot(&srv, 0);
        let mut sub = srv.make_subport(idx).unwrap();
        sub.connect(&AsynUser::default()).unwrap();

        let seen: Arc<StdMutex<Vec<String>>> = Arc::new(StdMutex::new(Vec::new()));
        let seen_cb = seen.clone();
        let _sub_cb = sub
            .base()
            .interrupts
            .register_sync_callback(InterruptFilter::default(), move |iv: &InterruptValue| {
                if let ParamValue::Octet(s) = &iv.value {
                    seen_cb
                        .lock()
                        .unwrap()
                        .push(String::from_utf8_lossy(s).into_owned());
                }
            })
            .unwrap();

        // The IEOS an st.cmd sets on the child port: `asynOctetSetInputEos
        // srv_eos:0 0 "\n"`.
        sub.set_input_eos(&AsynUser::default(), b"\n").unwrap();

        client.write_all(b"line1\nline2\n").unwrap();
        client.flush().unwrap();
        std::thread::sleep(Duration::from_millis(50));

        let user = AsynUser::default().with_timeout(Duration::from_millis(500));
        let mut buf = [0u8; 64];
        // First read stops at the terminator — it does NOT run to the buffer
        // bound and swallow line2.
        let (n, eom) = crate::port::octet_read_chain(&mut sub, &user, &mut buf).unwrap();
        assert_eq!(&buf[..n], b"line1");
        assert!(eom.contains(EomReason::EOS), "eom = {eom:?}");
        // Second read returns the buffered second line, no further socket read.
        let (n, eom) = crate::port::octet_read_chain(&mut sub, &user, &mut buf).unwrap();
        assert_eq!(&buf[..n], b"line2");
        assert!(eom.contains(EomReason::EOS), "eom = {eom:?}");

        // The interrupt user saw the RAW chunk the socket delivered, terminators
        // included — C's octetBase fan-out sits below the EOS layer.
        let got = seen.lock().unwrap().concat();
        assert_eq!(got, "line1\nline2\n", "raw chunks fanned out, got {got:?}");

        srv.disconnect(&AsynUser::default()).unwrap();
    }

    /// R19-109 boundary: the new-connection announcement reaches EVERY octet
    /// interrupt user, whatever addr it registered on.
    ///
    /// C `connectionListener` (drvAsynIPServerPort.c:389-398) walks the octet
    /// interrupt list and calls every node with the child port's name — there
    /// is no addr test, unlike `asynOctetBase.c:202-210`. The boundary is
    /// "announcement addr == subscriber addr" (slot 0) vs "announcement addr !=
    /// subscriber addr" (slot 1): both must be delivered. An addr filter here
    /// would silently hide every client after the first.
    #[test]
    fn every_octet_user_hears_a_new_connection_whatever_slot_it_lands_in() {
        use crate::interrupt::InterruptFilter;
        use std::net::TcpStream as ClientStream;

        let mut srv = DrvAsynIPServerPort::with_config(
            "srv_announce",
            IpServerConfig {
                max_clients: 2,
                ..IpServerConfig::parse("127.0.0.1:0").unwrap()
            },
        )
        .unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let port = srv.local_port();

        // A device-support user bound to addr 0 — C registers on the SERVER
        // port, and the payload it wants is which child port to talk to.
        let (seen, _cb) = hear_announcements(
            &srv,
            InterruptFilter {
                addr: Some(0),
                ..InterruptFilter::default()
            },
        );

        let _c0 = ClientStream::connect(("127.0.0.1", port)).unwrap();
        wait_for_announcements(&seen, 1);
        let _c1 = ClientStream::connect(("127.0.0.1", port)).unwrap();
        wait_for_announcements(&seen, 2);

        let got = seen.lock().unwrap().clone();
        assert_eq!(
            got,
            vec!["srv_announce:0".to_string(), "srv_announce:1".to_string()],
            "the addr-0 user must hear about the slot-1 client too"
        );

        srv.disconnect(&AsynUser::default()).unwrap();
    }

    /// R19-121 boundary: a child port inherits the parent's trace masks at the
    /// accept, and only at the accept.
    ///
    /// C `drvAsynIPServerPort.c:384-386` copies both masks onto the child when
    /// the connection lands — *"Set the new port to initially have the same
    /// trace mask that we have"*. The two boundaries: a mask set on the parent
    /// BEFORE the client connects (the st.cmd case: `asynSetTraceMask SERVER -1
    /// 0x9`) must reach the child; a mask set AFTER it connects must not (C
    /// copies once, it does not track).
    #[test]
    fn a_child_port_inherits_the_parents_trace_masks_at_the_accept() {
        use crate::services::PortServices;
        use crate::trace::TraceIoMask;
        use std::net::TcpStream as ClientStream;

        let services = PortServices::new();
        let trace = services.trace().clone();
        let mut srv = DrvAsynIPServerPort::new("srv_trace", "127.0.0.1:0").unwrap();
        services.bind(srv.base_mut());

        // st.cmd, before any client exists.
        let parent_mask = TraceMask::ERROR | TraceMask::FLOW | TraceMask::IO_DRIVER;
        let parent_io = TraceIoMask::ASCII | TraceIoMask::HEX;
        trace.set_trace_mask(Some("srv_trace"), parent_mask);
        trace.set_trace_io_mask(Some("srv_trace"), parent_io);

        srv.connect(&AsynUser::default()).unwrap();
        let port = srv.local_port();
        let (seen, _cb) = hear_announcements(&srv, Default::default());
        let _client = ClientStream::connect(("127.0.0.1", port)).unwrap();
        wait_for_announcements(&seen, 1);

        assert_eq!(trace.get_trace_mask(Some("srv_trace:0")), parent_mask);
        assert_eq!(trace.get_trace_io_mask(Some("srv_trace:0")), parent_io);

        // A later change to the parent does not follow the already-connected
        // child: C copies at the accept, it does not keep them linked.
        trace.set_trace_mask(Some("srv_trace"), TraceMask::ERROR);
        assert_eq!(trace.get_trace_mask(Some("srv_trace:0")), parent_mask);

        srv.disconnect(&AsynUser::default()).unwrap();
    }

    /// DRV-20 (TCP sibling): the child subport's flush drains its slot's
    /// socket through the same shared owner as the parent.
    #[test]
    fn subport_flush_drains_staged_socket_input() {
        use std::io::Write as _;
        use std::net::TcpStream as ClientStream;

        let mut srv = DrvAsynIPServerPort::new("sub_flush_drain", "127.0.0.1:0").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let port = srv.local_port();

        let mut client = ClientStream::connect(("127.0.0.1", port)).unwrap();
        let idx = wait_for_slot(&srv, 0);
        let mut sub = srv.make_subport(idx).unwrap();
        sub.connect(&AsynUser::default()).unwrap();

        client.write_all(b"stale").unwrap();
        client.flush().unwrap();
        std::thread::sleep(Duration::from_millis(50));

        sub.io_flush(&mut AsynUser::default()).unwrap();

        let read_user = AsynUser::default().with_timeout(Duration::from_millis(100));
        let mut buf = [0u8; 64];
        match sub.io_read_octet(&read_user, &mut buf).into_count() {
            Err(AsynError::Status {
                status: AsynStatus::Timeout,
                ..
            }) => {}
            Ok(0) => {}
            other => panic!("expected drained (timeout / 0 bytes), got {other:?}"),
        }

        srv.disconnect(&AsynUser::default()).unwrap();
    }

    /// R19-110 boundary: a datagram fans out to every octet interrupt user,
    /// with no consumer polling `read_octet`.
    ///
    /// C's UDP branch (drvAsynIPServerPort.c:325-334) calls every registered
    /// octet callback with the payload straight from `recvfrom` — that is the
    /// only delivery path a UDP server port has for an I/O-Intr scanned record.
    /// The boundary that matters is the same one as R19-109: the subscriber's
    /// addr (here 3) does not match the emission's, and C tests neither.
    #[test]
    fn a_udp_datagram_fans_out_to_every_octet_user() {
        use crate::interrupt::{InterruptFilter, InterruptValue};
        use std::net::UdpSocket as ClientSock;
        use std::sync::Mutex as StdMutex;

        let mut srv = DrvAsynIPServerPort::new("udp_intr", "127.0.0.1:0 UDP").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let server_addr = srv
            .udp_socket
            .lock()
            .as_ref()
            .unwrap()
            .local_addr()
            .unwrap();

        let seen: Arc<StdMutex<Vec<(String, EomReason)>>> = Arc::new(StdMutex::new(Vec::new()));
        let seen_cb = seen.clone();
        let _cb = srv
            .base()
            .interrupts
            .register_sync_callback(
                InterruptFilter {
                    addr: Some(3),
                    ..InterruptFilter::default()
                },
                move |iv: &InterruptValue| {
                    if let ParamValue::Octet(s) = &iv.value {
                        seen_cb
                            .lock()
                            .unwrap()
                            .push((String::from_utf8_lossy(s).into_owned(), iv.eom_reason));
                    }
                },
            )
            .unwrap();

        let client = ClientSock::bind("127.0.0.1:0").unwrap();
        client.send_to(b"telemetry", server_addr).unwrap();

        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(3));
        loop {
            if !seen.lock().unwrap().is_empty() {
                break;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "no octet interrupt for the datagram (C: drvAsynIPServerPort.c:312-321)"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
        // A datagram is a whole message: ASYN_EOM_END (:330-331).
        assert_eq!(
            seen.lock().unwrap().as_slice(),
            [("telemetry".to_string(), EomReason::END)]
        );
        // The read has it as well.
        assert!(srv.calls_back_octets());
        let mut buf = [0; 16];
        let read = srv.io_read_octet(&AsynUser::default(), &mut buf);
        assert_eq!(read.into_count().unwrap(), "telemetry".len());

        srv.disconnect(&AsynUser::default()).unwrap();
    }

    /// UDP-mode end-to-end: bind ephemeral, two clients each fire one
    /// datagram, server polls `read_octet` until both arrive (in any
    /// order — kernel scheduling is non-deterministic but C asyn's
    /// single-buffer cache means each `read_octet` returns one
    /// complete datagram).
    #[test]
    fn udp_server_receives_datagrams_from_any_peer() {
        use std::net::UdpSocket as ClientSock;
        let mut srv = DrvAsynIPServerPort::new("udp_srv", "127.0.0.1:0 UDP").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let server_addr = srv
            .udp_socket
            .lock()
            .as_ref()
            .unwrap()
            .local_addr()
            .unwrap();

        let c1 = ClientSock::bind("127.0.0.1:0").unwrap();
        let c2 = ClientSock::bind("127.0.0.1:0").unwrap();
        c1.send_to(b"alpha", server_addr).unwrap();
        c2.send_to(b"bravo", server_addr).unwrap();

        // Drain two datagrams via polling — read_octet returns 0
        // when cache empty, so loop with a brief sleep until we
        // collect both.
        let user = AsynUser::default()
            .with_addr(0)
            .with_timeout(Duration::from_secs(2));
        let mut got: Vec<String> = Vec::new();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(3));
        let mut buf = [0u8; 64];
        while got.len() < 2 && std::time::Instant::now() < deadline {
            let n = srv.io_read_octet(&user, &mut buf).into_count().unwrap();
            if n == 0 {
                std::thread::sleep(Duration::from_millis(10));
                continue;
            }
            got.push(String::from_utf8_lossy(&buf[..n]).to_string());
        }
        got.sort();
        assert_eq!(got, vec!["alpha".to_string(), "bravo".to_string()]);

        srv.disconnect(&AsynUser::default()).unwrap();
    }

    /// Datagrams sent as the worker's poll expires arrive once each, in order.
    #[test]
    fn a_datagram_sent_as_the_poll_expires_arrives_once() {
        use std::net::UdpSocket as ClientSock;
        const LOOK: Duration = Duration::from_millis(1);
        let mut srv = DrvAsynIPServerPort::new("udp_look", "127.0.0.1:0 UDP").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        // The port's own worker looks too rarely for this.
        srv.stop_udp_worker();
        let socket = srv.udp_socket.lock().clone().unwrap();
        assert_eq!(
            socket.read_timeout().unwrap(),
            None,
            "on Windows a recv that expires may lose a datagram"
        );

        let (seen, arrived) = std::sync::mpsc::channel();
        let _cb = srv
            .base()
            .interrupts
            .register_sync_callback(Default::default(), move |iv: &InterruptValue| {
                if let ParamValue::Octet(s) = &iv.value {
                    seen.send(s.to_vec()).unwrap();
                }
            })
            .unwrap();
        let client = ClientSock::bind("127.0.0.1:0").unwrap();
        let to = socket.local_addr().unwrap();
        let cache = Arc::clone(&srv.udp_cache);
        let shutdown = Arc::new(AtomicBool::new(false));
        let interrupts = InterruptManager::from_shared_state(srv.base.interrupts.shared_state());
        let worker = {
            let (cache, shutdown) = (Arc::clone(&cache), Arc::clone(&shutdown));
            std::thread::spawn(move || {
                udp_recv_loop(socket, LOOK, cache, shutdown, "udp_look".into(), interrupts)
            })
        };

        for i in 0..300u32 {
            // not-a-wait: spreads the sends over the ends of the polls.
            std::thread::sleep(LOOK + Duration::from_micros(u64::from(i % 20) * 50));
            client.send_to(&i.to_be_bytes(), to).unwrap();
            assert_eq!(arrived.recv_timeout(FACT_BUDGET).unwrap(), i.to_be_bytes());
            cache.lock().clear();
        }
        shutdown.store(true, Ordering::SeqCst);
        worker.join().unwrap();
        assert!(arrived.try_recv().is_err(), "a datagram arrived twice");
    }

    /// UDP write must error — C asyn `writeIt` is `return asynError;`.
    #[test]
    fn udp_server_write_octet_errors() {
        let mut srv = DrvAsynIPServerPort::new("udp_srv2", "127.0.0.1:0 UDP").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let mut user = AsynUser::default().with_addr(0);
        let err = srv.write_octet(&mut user, b"x").unwrap_err();
        match err {
            AsynError::Status { message, .. } => {
                assert!(
                    message.contains("read-only"),
                    "expected read-only error, got: {message}"
                );
            }
            _ => panic!("wrong error variant"),
        }
        srv.disconnect(&AsynUser::default()).unwrap();
    }

    /// An empty UDP cache is C readIt's 1 ms poll (drvAsynIPServerPort.c
    /// :191-194): 0 bytes, no EOM, not an error, and not before the
    /// millisecond has passed — on both read entries.
    #[test]
    fn udp_server_read_returns_zero_when_empty() {
        let mut srv = DrvAsynIPServerPort::new("udp_srv3", "127.0.0.1:0 UDP").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let user = AsynUser::default()
            .with_addr(0)
            .with_timeout(Duration::from_millis(50));
        let mut buf = [0u8; 64];
        let start = Instant::now();
        let n = srv.io_read_octet(&user, &mut buf).into_count().unwrap();
        assert!(start.elapsed() >= Duration::from_millis(1), "read_octet");
        assert_eq!(n, 0, "empty UDP cache must return 0 bytes, not error");
        let start = Instant::now();
        let (n, eom) = srv.io_read_octet(&user, &mut buf).unwrap();
        assert!(start.elapsed() >= Duration::from_millis(1), "io_read_octet");
        assert_eq!((n, eom), (0, EomReason::empty()));
        srv.disconnect(&AsynUser::default()).unwrap();
    }

    /// C readIt returns `asynDisconnected` on a closed socket before it
    /// reads the datagram buffer (drvAsynIPServerPort.c:190), on both read
    /// entries, and the buffered datagram stays.
    #[test]
    fn udp_server_read_on_a_closed_socket_is_disconnected() {
        let mut srv = DrvAsynIPServerPort::new("udp_srv_closed", "127.0.0.1:0 UDP").unwrap();
        {
            let mut cache = srv.udp_cache.lock();
            cache.data = b"held".to_vec();
            cache.pos = 0;
        }
        let user = AsynUser::default().with_addr(0);
        let mut buf = [0u8; 16];
        let disconnected = |e: AsynError| e.status() == AsynStatus::Disconnected;
        assert!(disconnected(
            srv.io_read_octet(&user, &mut buf).unwrap_err()
        ));
        assert!(disconnected(
            srv.io_read_octet(&user, &mut buf).unwrap_err()
        ));
        assert_eq!(srv.udp_cache_pending(), 4);
    }

    /// DRV-23 regression: a UDP datagram is a message boundary.
    /// `io_read_octet` must report `ASYN_EOM_END` when the datagram
    /// is fully drained and `ASYN_EOM_CNT` when the caller buffer is too
    /// small and more of the datagram remains (C drvAsynIPServerPort.c
    /// readIt:212-217).
    #[test]
    fn udp_server_read_eom_reports_end_at_datagram_boundary() {
        let mut srv = DrvAsynIPServerPort::new("udp_srv_eom", "127.0.0.1:0 UDP").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        // Seed the cache directly so the assertion is deterministic (no
        // datagram-arrival race).
        {
            let mut cache = srv.udp_cache.lock();
            cache.data = b"hello".to_vec();
            cache.pos = 0;
        }
        let user = AsynUser::default().with_addr(0);

        // Caller buffer too small (3 < 5): partial drain -> CNT, no END.
        let mut small = [0u8; 3];
        let (n, eom) = srv.io_read_octet(&user, &mut small).unwrap();
        assert_eq!(n, 3);
        assert_eq!(&small[..3], b"hel");
        assert!(eom.contains(EomReason::CNT), "partial drain must flag CNT");
        assert!(
            !eom.contains(EomReason::END),
            "partial drain must NOT flag END"
        );

        // Remainder fits: full drain -> END, no CNT.
        let mut rest = [0u8; 16];
        let (n, eom) = srv.io_read_octet(&user, &mut rest).unwrap();
        assert_eq!(n, 2);
        assert_eq!(&rest[..2], b"lo");
        assert!(
            eom.contains(EomReason::END),
            "datagram boundary must flag END"
        );
        assert!(
            !eom.contains(EomReason::CNT),
            "full drain must NOT flag CNT"
        );

        // Empty cache -> (0, empty): a poll, no boundary to report.
        let mut buf = [0u8; 16];
        let (n, eom) = srv.io_read_octet(&user, &mut buf).unwrap();
        assert_eq!(n, 0);
        assert!(eom.is_empty(), "empty cache poll reports no EOM");

        // Exact fit: a datagram that exactly fills the caller buffer is
        // both fully drained (END) and buffer-filled (CNT) — the two
        // conditions are independent (C readIt:212-215 + :246-247).
        {
            let mut cache = srv.udp_cache.lock();
            cache.data = b"abcd".to_vec();
            cache.pos = 0;
        }
        let mut exact = [0u8; 4];
        let (n, eom) = srv.io_read_octet(&user, &mut exact).unwrap();
        assert_eq!(n, 4);
        assert_eq!(&exact, b"abcd");
        assert!(eom.contains(EomReason::END), "exact fit must flag END");
        assert!(eom.contains(EomReason::CNT), "exact fit must also flag CNT");
        // And the datagram is gone afterwards (a poll returns empty).
        let mut after = [0u8; 4];
        let (n, eom) = srv.io_read_octet(&user, &mut after).unwrap();
        assert_eq!(n, 0);
        assert!(eom.is_empty());
    }

    /// DRV-55 (UDP-server sibling): C readIt (drvAsynIPServerPort.c:181-185)
    /// rejects maxchars == 0 with asynError before draining the cache. The
    /// UDP read entries (`read_octet`/`io_read_octet`) bypass
    /// `base_read_octet`, so they must carry the guard themselves — an empty
    /// buffer must error, NOT silently return a zero-byte read that leaves the
    /// cached datagram in place.
    #[test]
    fn udp_server_zero_length_read_rejected() {
        let mut srv = DrvAsynIPServerPort::new("udp_srv_maxchars", "127.0.0.1:0 UDP").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        {
            let mut cache = srv.udp_cache.lock();
            cache.data = b"keepme".to_vec();
            cache.pos = 0;
        }
        let user = AsynUser::default().with_addr(0);

        let mut empty: [u8; 0] = [];
        assert!(
            matches!(
                srv.io_read_octet(&user, &mut empty).into_count(),
                Err(AsynError::Status {
                    status: AsynStatus::Error,
                    ..
                })
            ),
            "UDP read_octet with maxchars==0 must return asynError"
        );
        let mut empty_eom: [u8; 0] = [];
        assert!(
            matches!(
                srv.io_read_octet(&user, &mut empty_eom).status,
                Err(AsynError::Status {
                    status: AsynStatus::Error,
                    ..
                })
            ),
            "UDP io_read_octet with maxchars==0 must return asynError"
        );

        // The cached datagram must be untouched by the rejected reads.
        let mut buf = [0u8; 16];
        let n = srv.io_read_octet(&user, &mut buf).into_count().unwrap();
        assert_eq!(
            &buf[..n],
            b"keepme",
            "rejected reads must not drain the cache"
        );
    }

    /// disconnect must stop the worker cleanly so a subsequent
    /// connect/disconnect cycle works (the previous worker thread
    /// must have released its socket Arc).
    #[test]
    fn udp_server_disconnect_stops_worker_cleanly() {
        let mut srv = DrvAsynIPServerPort::new("udp_srv4", "127.0.0.1:0 UDP").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        srv.disconnect(&AsynUser::default()).unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        srv.disconnect(&AsynUser::default()).unwrap();
    }

    /// BUG 3 regression: `shutdown()` (called by the actor on a normal
    /// channel-close teardown, NOT `disconnect()`) must stop and join
    /// the UDP recv worker. Pre-fix `shutdown()` was the trait default
    /// no-op and the worker looped forever holding the bound socket.
    ///
    /// Verified two ways: (1) the worker thread terminates — checked
    /// by re-binding the same ephemeral port is not possible, so we
    /// instead confirm a fresh connect/disconnect cycle succeeds after
    /// shutdown (the worker released its socket Arc); (2) the join
    /// completes promptly (≤ ~1s — [`UDP_SHUTDOWN_LOOK`] caps latency).
    #[test]
    fn udp_server_shutdown_joins_recv_worker() {
        let mut srv = DrvAsynIPServerPort::new("udp_srv_sd", "127.0.0.1:0 UDP").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        // Worker thread is running.
        assert!(srv.udp_thread.lock().is_some());

        let start = std::time::Instant::now();
        // shutdown() — NOT disconnect() — is the actor's normal
        // teardown call.
        srv.shutdown().unwrap();
        let elapsed = start.elapsed();

        // Worker handle was taken and joined.
        assert!(
            srv.udp_thread.lock().is_none(),
            "shutdown must join and clear the recv worker handle"
        );
        // Socket released.
        assert!(
            srv.udp_socket.lock().is_none(),
            "shutdown must drop the UDP socket"
        );
        // Join completed promptly — the worker observed udp_shutdown.
        assert!(
            elapsed < Duration::from_secs(3),
            "shutdown join took too long ({elapsed:?}) — worker did not exit"
        );

        // The socket was released, so a fresh connect/disconnect cycle
        // works (would fail if the old worker still held the port).
        srv.connect(&AsynUser::default()).unwrap();
        srv.disconnect(&AsynUser::default()).unwrap();
    }

    /// `shutdown()` on a TCP server is a benign no-op for the UDP
    /// worker path (no worker thread exists) and still releases the
    /// listener.
    #[test]
    fn tcp_server_shutdown_releases_listener() {
        let mut srv = DrvAsynIPServerPort::new("tcp_srv_sd", "127.0.0.1:0").unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        assert!(srv.listener.lock().is_some());
        srv.shutdown().unwrap();
        assert!(
            srv.listener.lock().is_none(),
            "shutdown must drop the TCP listener"
        );
    }

    #[test]
    fn parse_rejects_missing_port() {
        assert!(IpServerConfig::parse("0.0.0.0").is_err());
    }

    /// C `sscanf(cp, ":%u %5s")` after the first colon (drvAsynIPServerPort.c:
    /// 602-603): `%u` is a prefix scan and `' '` matches no blank at all, so
    /// the protocol may touch the number.
    #[test]
    fn parse_reads_port_and_protocol_as_c_sscanf() {
        let read = |spec: &str| {
            IpServerConfig::parse(spec)
                .map(|c| (c.bind_host, c.bind_port, c.protocol))
                .map_err(|_| ())
        };
        let ok = |host: &str, port, protocol| Ok((host.to_string(), port, protocol));
        assert_eq!(
            read("host:5025udp"),
            ok("host", 5025, IpServerProtocol::Udp)
        );
        assert_eq!(read("host: 5025"), ok("host", 5025, IpServerProtocol::Tcp));
        assert_eq!(
            read("host:+5025 UDP"),
            ok("host", 5025, IpServerProtocol::Udp)
        );
        if std::ffi::c_ulong::BITS == 64 {
            // glibc's (unsigned)strtoul keeps the low 32 bits.
            assert_eq!(
                read("host:4294972321"),
                ok("host", 5025, IpServerProtocol::Tcp)
            );
        }
        for bad in [
            "host:5025x",
            "host:5025:6000",
            "host:",
            "host:x",
            "host:-1",
            "host:70000",
        ] {
            assert_eq!(read(bad), Err(()), "{bad}");
        }
    }

    #[test]
    fn parse_rejects_unknown_protocol_token() {
        let err = IpServerConfig::parse("0.0.0.0:8080 BOGUS").unwrap_err();
        match err {
            AsynError::Status { message, .. } => {
                assert!(
                    message.contains("unknown protocol token") || message.contains("BOGUS"),
                    "msg={message}"
                );
            }
            _ => panic!("expected Status err"),
        }
    }

    /// End-to-end: bind on 127.0.0.1:0 (ephemeral), accept one
    /// client, exchange one round-trip request/response.
    #[test]
    fn server_accepts_and_round_trips() {
        let mut srv = DrvAsynIPServerPort::new("srv1", "127.0.0.1:0").unwrap();
        let user = AsynUser::default();
        srv.connect(&user).unwrap();
        let port = srv.local_port();
        assert!(port > 0);

        // Spawn a client thread that connects, sends, then receives.
        let client_handle = std::thread::spawn(move || {
            let mut s = std::net::TcpStream::connect(format!("127.0.0.1:{port}")).unwrap();
            s.write_all(b"hello-server").unwrap();
            let mut buf = [0u8; 32];
            let n = s.read(&mut buf).unwrap();
            buf[..n].to_vec()
        });

        // Server side: the listener thread accepts; read, write reply.
        wait_for_slot(&srv, 0);
        // Slot 0 explicitly: this port is multi-device, so a defaulted user is
        // port-level (addr -1) and addresses no single client.
        let mut user = AsynUser::new(0)
            .with_addr(0)
            .with_timeout(Duration::from_secs(2));
        let mut buf = [0u8; 32];
        let n = srv.io_read_octet(&user, &mut buf).into_count().unwrap();
        assert_eq!(&buf[..n], b"hello-server");
        srv.write_octet(&mut user, b"hello-client").unwrap();

        let reply = client_handle.join().unwrap();
        assert_eq!(reply, b"hello-client");
    }

    /// The slot table caps concurrent clients: C's listener accepts the
    /// connection anyway (POSIX `accept(2)` has no peek), finds no free child
    /// port, prints "too many clients" and calls `epicsSocketDestroy(clientFd)`
    /// (drvAsynIPServerPort.c:366-370). The peer therefore sees its connection
    /// closed rather than hanging in the backlog.
    #[test]
    fn slot_table_caps_concurrent_clients() {
        let cfg = IpServerConfig {
            bind_host: "127.0.0.1".into(),
            bind_port: 0,
            protocol: IpServerProtocol::Tcp,
            max_clients: 2,
            no_process_eos: false,
            read_timeout: None,
        };
        let mut srv = DrvAsynIPServerPort::with_config("srv2", cfg).unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let port = srv.local_port();

        let _c1 = std::net::TcpStream::connect(format!("127.0.0.1:{port}")).unwrap();
        wait_for_slot(&srv, 0);
        let _c2 = std::net::TcpStream::connect(format!("127.0.0.1:{port}")).unwrap();
        wait_for_slot(&srv, 1);

        // Third client: both slots are taken, so the server destroys the socket.
        let mut c3 = std::net::TcpStream::connect(format!("127.0.0.1:{port}")).unwrap();
        c3.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let mut buf = [0u8; 1];
        assert_eq!(
            c3.read(&mut buf).unwrap(),
            0,
            "a client over max_clients must see its connection closed (C: \"too many \
             clients\" + epicsSocketDestroy), not sit in the backlog"
        );
    }

    /// `drop_client` frees a slot for reuse: the running listener lands the next
    /// client in it.
    #[test]
    fn drop_client_releases_slot() {
        let cfg = IpServerConfig {
            bind_host: "127.0.0.1".into(),
            bind_port: 0,
            protocol: IpServerProtocol::Tcp,
            max_clients: 1,
            no_process_eos: false,
            read_timeout: None,
        };
        let mut srv = DrvAsynIPServerPort::with_config("srv3", cfg).unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let port = srv.local_port();

        let _c1 = std::net::TcpStream::connect(format!("127.0.0.1:{port}")).unwrap();
        wait_for_slot(&srv, 0);
        assert!(srv.peer(0).is_some());

        // Free the slot first (operator action), then connect a new
        // client — the next accept lands it.
        srv.drop_client(0).unwrap();
        assert!(srv.peer(0).is_none());

        let _c2 = std::net::TcpStream::connect(format!("127.0.0.1:{port}")).unwrap();
        wait_for_slot(&srv, 0);
        assert!(srv.peer(0).is_some());
    }

    /// Child port name matches C `epicsSnprintf(pl->portName, len,
    /// "%s:%d", tty->portName, i)` at drvAsynIPServerPort.c:709.
    #[test]
    fn child_port_names_match_c_convention() {
        let cfg = IpServerConfig {
            bind_host: "127.0.0.1".into(),
            bind_port: 0,
            protocol: IpServerProtocol::Tcp,
            max_clients: 3,
            no_process_eos: false,
            read_timeout: None,
        };
        let srv = DrvAsynIPServerPort::with_config("parent", cfg).unwrap();
        assert_eq!(srv.child_port_name(0), "parent:0");
        assert_eq!(srv.child_port_name(1), "parent:1");
        assert_eq!(srv.child_port_name(2), "parent:2");
        assert_eq!(
            srv.child_port_names(),
            vec![
                "parent:0".to_string(),
                "parent:1".to_string(),
                "parent:2".to_string()
            ]
        );
    }

    /// A child port IS a `drvAsynIPPortConfigure`d port (C creates it with
    /// exactly that call, drvAsynIPServerPort.c:709-715), so it carries the same
    /// configure-time shape as the client IP port the same command builds:
    ///
    /// - `octet_interrupt_process` — `pasynOctetBase->initialize(..., 1)`
    ///   (drvAsynIPPort.c:1109): without it a `stringin` with SCAN="I/O Intr" on
    ///   `<parent>:<N>` never processes (R19-108).
    /// - one EOS interpose — `asynInterposeEosConfig` unless `noProcessEos`
    ///   (drvAsynIPPort.c:1119-1120): without it an IEOS on the child terminates
    ///   nothing (R19-107).
    /// - `auto_connect == false` — C passes `noAutoConnect = 1` for the child;
    ///   the listener connects it by handing it the accepted fd.
    ///
    /// Boundary: `noProcessEos` 0 vs 1 — the ONLY thing that may change is the
    /// EOS layer.
    #[test]
    fn a_child_port_has_the_shape_drv_asyn_ip_port_configure_gives_it() {
        let build = |name: &str, no_process_eos: bool| {
            let cfg = IpServerConfig {
                bind_host: "127.0.0.1".into(),
                bind_port: 0,
                protocol: IpServerProtocol::Tcp,
                max_clients: 2,
                no_process_eos,
                read_timeout: None,
            };
            DrvAsynIPServerPort::with_config(name, cfg).unwrap()
        };

        let srv = build("child_eos_on", false);
        let child = srv.make_subport(1).unwrap();
        assert_eq!(&*child.base().port_name, "child_eos_on:1");
        assert!(
            child.base().octet_interrupt_process,
            "a child fans its reads out to interrupt users, like every drvAsynIPPort"
        );
        assert!(child.calls_back_octets() && !srv.calls_back_octets());
        assert_eq!(
            child.base().interpose_octet.len(),
            1,
            "a child gets the default EOS interpose"
        );
        assert!(!child.base().is_auto_connect(), "C passes noAutoConnect=1");

        // noProcessEos=1 suppresses the EOS layer and NOTHING else.
        let srv = build("child_eos_off", true);
        let child = srv.make_subport(0).unwrap();
        assert!(child.base().octet_interrupt_process);
        assert_eq!(
            child.base().interpose_octet.len(),
            0,
            "noProcessEos must suppress the EOS interpose"
        );
        assert!(!child.base().is_auto_connect());
    }

    /// The parent's own EOS state is not the child's: C's parent server port
    /// registers `pasynOctetBase->initialize(..., 0)` — no EOS processing, no
    /// interruptProcess flag on its own octet interface
    /// (drvAsynIPServerPort.c:678-684) — and it is the CHILDREN that are real
    /// IP ports. Pins the asymmetry so a future "make them consistent" does not
    /// hand the parent an EOS layer C never gives it.
    #[test]
    fn the_server_port_itself_gets_no_eos_interpose() {
        let cfg = IpServerConfig {
            bind_host: "127.0.0.1".into(),
            bind_port: 0,
            protocol: IpServerProtocol::Tcp,
            max_clients: 1,
            no_process_eos: false,
            read_timeout: None,
        };
        let srv = DrvAsynIPServerPort::with_config("srv_no_eos", cfg).unwrap();
        assert_eq!(srv.base().interpose_octet.len(), 0);
    }

    /// make_subport on an out-of-range index errors rather than panic.
    #[test]
    fn make_subport_rejects_out_of_range_idx() {
        let cfg = IpServerConfig {
            bind_host: "127.0.0.1".into(),
            bind_port: 0,
            protocol: IpServerProtocol::Tcp,
            max_clients: 2,
            no_process_eos: false,
            read_timeout: None,
        };
        let srv = DrvAsynIPServerPort::with_config("p2", cfg).unwrap();
        assert!(srv.make_subport(0).is_ok());
        assert!(srv.make_subport(1).is_ok());
        match srv.make_subport(2) {
            Err(AsynError::Status { message, .. }) => {
                assert!(message.contains("out of range"), "msg={message}");
            }
            Ok(_) => panic!("expected out-of-range error"),
            Err(other) => panic!("expected Status error, got {other:?}"),
        }
    }

    /// Subport shares the slot with the parent: parent.accept_one
    /// fills slot 0, subport's connect() then succeeds and its
    /// read_octet/write_octet operate on the same TCP stream as the
    /// parent's addr=0 path. Mirrors C drvAsynIPServerPort.c:372-375
    /// where the parent assigns the FD to the child port and triggers
    /// its connectDevice.
    #[test]
    fn subport_shares_slot_with_parent_after_accept() {
        let cfg = IpServerConfig {
            bind_host: "127.0.0.1".into(),
            bind_port: 0,
            protocol: IpServerProtocol::Tcp,
            max_clients: 1,
            no_process_eos: false,
            read_timeout: None,
        };
        let mut srv = DrvAsynIPServerPort::with_config("psh", cfg).unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let port = srv.local_port();

        let mut sub = srv.make_subport(0).unwrap();
        // Before any client connects, subport's connect() must error
        // — no FD assigned yet.
        assert!(sub.connect(&AsynUser::default()).is_err());

        let client_handle = std::thread::spawn(move || {
            let mut c = std::net::TcpStream::connect(format!("127.0.0.1:{port}")).unwrap();
            let mut buf = [0u8; 5];
            let _ = c.read(&mut buf).unwrap();
            buf
        });

        wait_for_slot(&srv, 0);
        // Subport now sees the assigned stream.
        sub.connect(&AsynUser::default()).unwrap();
        assert!(sub.peer().is_some());

        // Write via the subport — the client receives it on the same
        // TCP stream the parent assigned.
        let mut user = AsynUser::default();
        sub.write_octet(&mut user, b"hello").unwrap();
        let buf = client_handle.join().unwrap();
        assert_eq!(&buf, b"hello");
    }

    /// The invariant the slot read and write bounds rest on: a socket that has
    /// become a slot socket is in the mode this crate owns, on both sides of a
    /// flush drain.
    ///
    /// Asserted rather than inferred from a timing test because Linux hides
    /// the failure: with the socket blocking, the only thing keeping a slot
    /// write out of a park is `send`'s `MSG_DONTWAIT`, which Linux honours and
    /// Darwin's `sosend` ignores.
    #[cfg(unix)]
    #[test]
    fn a_slot_socket_is_in_the_mode_the_crate_owns() {
        use std::os::fd::AsRawFd;

        let mut config = IpServerConfig::parse("127.0.0.1:0 TCP").unwrap();
        config.max_clients = 1;
        let mut srv = DrvAsynIPServerPort::with_config("owned_mode", config).unwrap();
        srv.connect(&AsynUser::default()).unwrap();
        let _client = TcpStream::connect(format!("127.0.0.1:{}", srv.local_port())).unwrap();
        wait_for_slot(&srv, 0);

        let nonblocking = || {
            let client = srv.slots[0].client().expect("the slot holds the socket");
            let fd = client.stream.as_raw_fd();
            // SAFETY: `fd` is the slot's live socket, held open by `client`;
            // `F_GETFL` only reads the descriptor's status flags.
            let flags = unsafe { libc::fcntl(fd, libc::F_GETFL) };
            assert!(
                flags >= 0,
                "F_GETFL on the slot socket failed: {}",
                std::io::Error::last_os_error()
            );
            flags & libc::O_NONBLOCK != 0
        };

        assert_eq!(
            nonblocking(),
            OWNED_NONBLOCKING,
            "the accept left the slot socket in a mode the bounds do not apply to"
        );
        srv.slots[0].drain_input();
        assert_eq!(
            nonblocking(),
            OWNED_NONBLOCKING,
            "the flush drain did not restore the owned mode"
        );
    }

    /// Ask for a socket buffer of `size` and stop it growing again: an explicit
    /// size turns auto-tuning off, so the window a
    /// [`fill_until_refused`](crate::drivers::ip_port::fill_until_refused)
    /// measured stays the window. Linux raises the size to its minimum, Darwin
    /// takes it as it is, and with a send buffer below two segments each part of
    /// a message waits there for the client's delayed ACK.
    #[cfg(unix)]
    fn pin_buffer(fd: std::os::fd::RawFd, opt: libc::c_int, size: libc::c_int) {
        // SAFETY: `opt` is a `SOL_SOCKET` size option taking the `c_int` passed
        // here.
        unsafe {
            libc::setsockopt(
                fd,
                libc::SOL_SOCKET,
                opt,
                std::ptr::addr_of!(size).cast(),
                std::mem::size_of::<libc::c_int>() as libc::socklen_t,
            );
        }
    }

    /// F1 regression: a slot write against a peer that has stopped reading.
    ///
    /// The pipe is stalled before the slot ever sees it, so no size decides
    /// whether this test measures anything: the socket the slot writes to is
    /// the socket that was filled until it refused. Before the bound, this
    /// wedged the calling actor forever, taking a parent broadcast with it.
    ///
    /// The bound under test is the caller budget, because it is the only one
    /// that bounds a whole transfer. C's per-pass `writePollmsec` is re-armed
    /// every pass (DRV-58, and deliberately reproduced), so a peer that keeps
    /// taking bytes never times out however slowly it takes them — and "a peer
    /// that has stopped reading" is not the same thing as "a peer that has
    /// stopped accepting". Darwin proves the gap: with both buffers pinned to
    /// the minimum, a filled pipe still trickles, each pass costs its whole
    /// 200 ms in `poll` and then accepts a few bytes, the cumulative
    /// `retry_since` bound never arms because no `send` ever refuses, and this
    /// write ran past 30 s (macos-arm64, measured 2026-08-29). The budget the
    /// server port states for a broadcast is what stops that.
    ///
    /// The accepted-count half is not asserted here. A real socket cannot be
    /// brought to "full, but with room for a known partial write" on every
    /// kernel — Linux reports zero accepted, Darwin some — so
    /// `a_broadcast_ends_with_its_timeout_while_a_client_still_takes_bytes` pins
    /// a non-zero count against a peer that this process reads from.
    #[cfg(unix)]
    #[test]
    fn a_slot_write_to_a_peer_that_never_reads_expires_without_closing_the_slot() {
        use std::os::fd::AsRawFd;

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let client = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
        pin_buffer(client.as_raw_fd(), libc::SO_RCVBUF, 1);
        let (server_side, peer) = listener.accept().unwrap();
        pin_buffer(server_side.as_raw_fd(), libc::SO_SNDBUF, 1);

        // `client` is never read from, so nothing reopens the window inside
        // the deadline and the payload only has to be non-empty.
        crate::drivers::ip_port::fill_until_refused(&server_side);
        const PAYLOAD: usize = 64 << 10;
        let payload = vec![0x5au8; PAYLOAD];

        let slot = Arc::new(ClientSlot::new_empty());
        slot.assign(server_side, peer, "test").unwrap();

        // The wait runs on its own thread and reports through a channel, so an
        // unbounded write fails this test in seconds instead of hanging it.
        const TMOT: Duration = Duration::from_millis(200);
        let writer = Arc::clone(&slot);
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let started = Instant::now();
        std::thread::spawn(move || {
            let res = write_to_every_client(&[writer], &payload, Some(TMOT), "srv");
            let _ = done_tx.send((started.elapsed(), res));
        });

        // Wider than the bound by two orders of magnitude, so a write that is
        // merely slow reports the number it took instead of being
        // indistinguishable from one that never returns.
        let (elapsed, res) = done_rx
            .recv_timeout(Duration::from_secs(30))
            .expect("the slot write never returned: it is running with no deadline");
        // Held until here so the peer stays connected and silent for the whole
        // write; dropping it earlier would end the write as a reset instead.
        drop(client);

        // A tolerance, not a floor: `wait_writable` returns on `poll`'s own
        // `rc == 0` without re-reading the deadline, and `poll_ready`
        // truncates the interval it asks for (`Duration::as_millis`), so a
        // deadline exit lands up to one whole millisecond early. Asserting
        // `elapsed >= 200ms` at microsecond resolution failed here at
        // 199.936288ms. One tick is the mechanism's own bound on the
        // undershoot; the point of the assertion — that the write waited
        // rather than polling non-blocking — survives it.
        const TICK: Duration = Duration::from_millis(1);
        assert!(
            elapsed + TICK >= TMOT,
            "returned a tick or more before the deadline it was given: {elapsed:?}"
        );
        // The other side of the same claim, and the one that names what a
        // failure was: a write outside this is not bounded by the deadline at
        // all, and the outcome says which branch it came back on.
        assert!(
            elapsed < Duration::from_secs(2),
            "the deadline did not bound the write: {elapsed:?}, ending {}",
            match &res {
                Ok(n) => format!("Ok({n})"),
                Err(e) => format!("Err({e})"),
            }
        );
        let failure = res.expect_err("a pipe that is already refusing takes no more");
        assert_eq!(
            failure.status(),
            AsynStatus::Timeout,
            "a stalled write is C's asynTimeout, not asynError: {failure}"
        );
        // C keeps the socket on the branch it retries (drvAsynIPPort.c:710-721):
        // the peer is alive, it is merely slow.
        assert!(slot.is_occupied(), "the slot must survive a write timeout");
        let sent = failure
            .partial_write()
            .expect("C reports *nbytesTransferred beside the asynTimeout");
        assert!(
            sent < PAYLOAD,
            "a write that timed out cannot have transferred all {PAYLOAD} bytes, got {sent}"
        );
    }

    /// R-3 regression: a broadcast write must spend the caller's budget once,
    /// not once per slot.
    ///
    /// Eight peers that have stopped reading, each pipe filled until the socket
    /// refuses so every slot write starts stalled. With a per-slot
    /// `Instant::now() + timeout` a TMOT of 200 ms became 1.6 s of PACT=1 with
    /// the port queue stalled behind it; with one deadline for the whole
    /// fan-out the eighth slot inherits what the first left of it.
    #[cfg(unix)]
    #[test]
    fn a_broadcast_write_spends_the_caller_budget_once_not_once_per_slot() {
        use std::os::fd::AsRawFd;

        const SLOTS: usize = 8;
        const PAYLOAD: usize = 1 << 20;
        const BUDGET: Duration = Duration::from_millis(200);

        let mut srv = DrvAsynIPServerPort::with_config(
            "srv_bcast_budget",
            IpServerConfig {
                max_clients: SLOTS,
                ..IpServerConfig::parse("127.0.0.1:0").unwrap()
            },
        )
        .unwrap();

        // Slots are assigned directly rather than through the accept loop: the
        // fan-out is what is under test, and a real accept would add ordering
        // slack to a measurement of elapsed time.
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let mut clients = Vec::with_capacity(SLOTS);
        for slot in &srv.slots {
            let client = TcpStream::connect(addr).unwrap();
            pin_buffer(client.as_raw_fd(), libc::SO_RCVBUF, 1);
            let (server_side, peer) = listener.accept().unwrap();
            pin_buffer(server_side.as_raw_fd(), libc::SO_SNDBUF, 1);
            crate::drivers::ip_port::fill_until_refused(&server_side);
            slot.assign(server_side, peer, "test").unwrap();
            clients.push(client);
        }

        // Measured off-thread so an unbounded fan-out fails this test rather
        // than hanging the suite.
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let mut user = AsynUser {
                addr: -1,
                timeout: Some(BUDGET),
                ..AsynUser::default()
            };
            let started = Instant::now();
            let res = srv.write_octet(&mut user, &vec![0x5a; PAYLOAD]);
            let _ = done_tx.send((started.elapsed(), res, srv));
        });

        let (elapsed, res, srv) = done_rx
            .recv_timeout(Duration::from_secs(30))
            .expect("the broadcast never returned");
        // Held until here so every peer stays connected and silent for the
        // whole broadcast; dropping earlier would end the writes as resets.
        drop(clients);

        let err = res.expect_err("not one client got the data");
        assert_eq!(err.status(), AsynStatus::Timeout, "{err}");
        // 5x the budget is loose enough for a loaded box and still less than
        // a third of the 8 x 200 ms the per-slot deadline cost.
        assert!(
            elapsed < BUDGET * 5,
            "the broadcast spent the budget per slot, not per call: {elapsed:?} \
             against a stated {BUDGET:?}"
        );
        for (i, slot) in srv.slots.iter().enumerate() {
            assert!(
                slot.is_occupied(),
                "slot {i} was torn down by a write timeout"
            );
        }
    }

    /// A driver may fill `AsynUser::timeout` with `Duration::MAX`: the
    /// broadcast's budget never runs out rather than overflowing `Instant`.
    #[test]
    fn a_duration_max_broadcast_writes() {
        use std::io::Read as _;

        let mut srv = DrvAsynIPServerPort::new("srv_bcast_max", "127.0.0.1:0").unwrap();
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let mut client = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
        let (server_side, peer) = listener.accept().unwrap();
        srv.slots[0].assign(server_side, peer, "test").unwrap();

        let mut user = AsynUser {
            addr: -1,
            timeout: Some(Duration::MAX),
            ..AsynUser::default()
        };
        srv.write_octet(&mut user, b"hi").unwrap();
        client
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        let mut got = [0u8; 2];
        client.read_exact(&mut got).unwrap();
        assert_eq!(&got, b"hi");
    }

    /// A server with `N` connected clients, assigned directly.
    fn server_with_clients<const N: usize>(name: &str) -> (DrvAsynIPServerPort, [TcpStream; N]) {
        let mut config = IpServerConfig::parse("127.0.0.1:0").unwrap();
        config.max_clients = N;
        let srv = DrvAsynIPServerPort::with_config(name, config).unwrap();
        let clients = std::array::from_fn(|i| connect_client(&srv.slots[i]));
        (srv, clients)
    }

    fn loopback_pair() -> (TcpStream, TcpStream, SocketAddr) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let client = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
        client.set_read_timeout(Some(FACT_BUDGET)).unwrap();
        let (server_side, peer) = listener.accept().unwrap();
        (server_side, client, peer)
    }

    fn connect_client(slot: &ClientSlot) -> TcpStream {
        let (server_side, client, peer) = loopback_pair();
        slot.assign(server_side, peer, "test").unwrap();
        client
    }

    fn broadcast(srv: &mut DrvAsynIPServerPort, timeout: Duration) -> AsynResult<usize> {
        broadcast_all(srv, b"hello", timeout)
    }

    fn broadcast_all(
        srv: &mut DrvAsynIPServerPort,
        data: &[u8],
        timeout: Duration,
    ) -> AsynResult<usize> {
        let mut everyone = AsynUser::default().with_addr(-1).with_timeout(timeout);
        srv.write_octet(&mut everyone, data)
    }

    fn assert_got_hello(client: &mut TcpStream) {
        let mut got = [0u8; 5];
        client.read_exact(&mut got).unwrap();
        assert_eq!(&got, b"hello");
    }

    /// A read without a deadline on the child port of slot 0, returned once it
    /// has taken hold of the client.
    fn read_forever_on_child(
        srv: &DrvAsynIPServerPort,
    ) -> JoinHandle<(AsynResult<usize>, DrvAsynIPSubport)> {
        let mut child = srv.make_subport(0).unwrap();
        let reader = std::thread::spawn(move || {
            let user = AsynUser {
                timeout: None,
                ..AsynUser::default()
            };
            let read = child.io_read_octet(&user, &mut [0u8; 8]);
            (read.into_count(), child)
        });
        let deadline = deadline_from_now(FACT_BUDGET);
        while !in_transfer(&srv.slots[0]) {
            assert!(Instant::now() < deadline, "the child never read");
            std::thread::yield_now();
        }
        reader
    }

    fn in_transfer(slot: &ClientSlot) -> bool {
        let client = slot.client.lock();
        client.as_ref().is_some_and(|c| Arc::strong_count(c) > 1)
    }

    #[test]
    fn a_broadcast_and_a_flush_do_not_wait_for_a_read_on_a_child_port() {
        let (mut srv, mut clients) = server_with_clients::<2>("srv_bcast_read");
        let reader = read_forever_on_child(&srv);

        let (done_tx, done_rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let wrote = broadcast(&mut srv, FACT_BUDGET);
            let mut everyone = AsynUser {
                addr: -1,
                ..AsynUser::default()
            };
            srv.io_flush(&mut everyone).unwrap();
            let _ = done_tx.send(wrote);
        });
        let wrote = done_rx
            .recv_timeout(FACT_BUDGET)
            .expect("the broadcast waited for the read");
        assert_eq!(wrote.unwrap(), 5);
        clients.iter_mut().for_each(assert_got_hello);

        clients[0].write_all(b"x").unwrap();
        assert_eq!(reader.join().unwrap().0.unwrap(), 1);
    }

    #[test]
    fn a_broadcast_with_a_zero_timeout_reaches_every_client() {
        let (mut srv, mut clients) = server_with_clients::<3>("srv_bcast_zero");
        assert_eq!(broadcast(&mut srv, Duration::ZERO).unwrap(), 5);
        clients.iter_mut().for_each(assert_got_hello);
    }

    #[test]
    fn a_broadcast_reaches_the_clients_after_one_that_does_not_read() {
        let (mut srv, mut clients) = server_with_clients::<3>("srv_bcast_stalled");
        crate::drivers::ip_port::fill_until_refused(&srv.slots[0].client().unwrap().stream);

        let sent = broadcast(&mut srv, Duration::from_millis(50));

        assert_eq!(sent.unwrap(), 5);
        clients[1..].iter_mut().for_each(assert_got_hello);
        assert!(srv.slots[0].is_occupied());
    }

    #[test]
    fn a_broadcast_without_a_client_is_a_success() {
        let mut srv = DrvAsynIPServerPort::new("srv_bcast_none", "127.0.0.1:0").unwrap();
        assert_eq!(broadcast(&mut srv, FACT_BUDGET).unwrap(), 5);
    }

    #[test]
    fn a_read_ends_with_its_client_and_leaves_the_next_one_in_the_slot() {
        let (mut srv, _clients) = server_with_clients::<1>("srv_replaced");
        let reader = read_forever_on_child(&srv);

        let slot = Arc::clone(&srv.slots[0]);
        slot.clear();
        let mut next = connect_client(&slot);

        let deadline = deadline_from_now(FACT_BUDGET);
        while !reader.is_finished() {
            assert!(Instant::now() < deadline, "the read outlived its client");
            std::thread::yield_now();
        }
        let (read, child) = reader.join().unwrap();
        assert_eq!(read.unwrap(), 0, "the old client's read ends as its close");
        assert!(child.base().is_connected());
        assert_eq!(broadcast(&mut srv, FACT_BUDGET).unwrap(), 5);
        assert_got_hello(&mut next);
    }

    #[test]
    fn a_write_ends_with_its_client() {
        let (srv, _clients) = server_with_clients::<1>("srv_write_ends");
        let slot = Arc::clone(&srv.slots[0]);
        crate::drivers::ip_port::fill_until_refused(&slot.client().unwrap().stream);
        let mut child = srv.make_subport(0).unwrap();
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let mut user = AsynUser {
                timeout: None,
                ..AsynUser::default()
            };
            let _ = done_tx.send(child.write_octet(&mut user, b"hello"));
        });
        let deadline = deadline_from_now(FACT_BUDGET);
        while !in_transfer(&slot) {
            assert!(Instant::now() < deadline, "the child never wrote");
            std::thread::yield_now();
        }

        slot.clear();
        let wrote = done_rx
            .recv_timeout(FACT_BUDGET)
            .expect("the write outlived its client");
        assert_eq!(wrote.unwrap_err().status(), AsynStatus::Error);
        assert!(!slot.is_occupied());
    }

    /// More bytes than the kernel can hold: whoever writes them to `slot` waits
    /// for `client` to read.
    #[cfg(unix)]
    fn long_message(slot: &ClientSlot, client: &TcpStream) -> Vec<u8> {
        use std::os::fd::AsRawFd;

        const BUFFER: libc::c_int = 64 << 10;
        let writes = slot.client().unwrap().stream.as_raw_fd();
        pin_buffer(writes, libc::SO_SNDBUF, BUFFER);
        pin_buffer(client.as_raw_fd(), libc::SO_RCVBUF, BUFFER);
        (0..=u8::MAX).cycle().take(1 << 20).collect()
    }

    /// A write of `data` on the child port of slot 0, returned once the client
    /// can see its first bytes.
    #[cfg(unix)]
    fn write_long_on_child(
        srv: &DrvAsynIPServerPort,
        client: &TcpStream,
        data: Vec<u8>,
    ) -> JoinHandle<AsynResult<usize>> {
        let mut child = srv.make_subport(0).unwrap();
        let writer = std::thread::spawn(move || {
            let mut user = AsynUser::default().with_timeout(FACT_BUDGET);
            child.write_octet(&mut user, &data)
        });
        assert_eq!(client.peek(&mut [0]).unwrap(), 1);
        writer
    }

    #[cfg(unix)]
    #[test]
    fn a_broadcast_serves_a_client_while_another_one_stalls() {
        let (mut srv, [stalled, mut reads]) = server_with_clients::<2>("srv_bcast_long");
        crate::drivers::ip_port::fill_until_refused(&srv.slots[0].client().unwrap().stream);
        let long = long_message(&srv.slots[1], &reads);

        let sent = long.clone();
        let writer = std::thread::spawn(move || broadcast_all(&mut srv, &sent, FACT_BUDGET));
        let mut got = vec![0; long.len()];
        reads
            .read_exact(&mut got)
            .expect("the message arrives whole");
        assert!(got == long);

        drop(stalled);
        assert_eq!(writer.join().unwrap().unwrap(), long.len());
    }

    #[cfg(unix)]
    #[test]
    fn a_broadcast_ends_with_its_timeout_while_a_client_still_takes_bytes() {
        let (mut srv, [mut client]) = server_with_clients::<1>("srv_trickle");
        let long = long_message(&srv.slots[0], &client).repeat(8);
        let reader = std::thread::spawn(move || {
            while client.read(&mut [0; 1024]).is_ok_and(|n| n > 0) {
                std::thread::sleep(Duration::from_millis(1));
            }
        });

        // not-a-wait: the timeout under test, 8 s of reading short of the end
        let e = broadcast_all(&mut srv, &long, Duration::from_millis(100)).unwrap_err();
        assert_eq!(e.status(), AsynStatus::Timeout, "{e}");
        let sent = e.partial_write().unwrap();
        assert!(0 < sent && sent < long.len(), "{sent} bytes");
        drop(srv);
        reader.join().unwrap();
    }

    /// The turn stands for the first write, whose last bytes might leave the
    /// second one no room within its timeout.
    #[test]
    fn a_write_waits_for_the_one_before_it_whatever_its_own_timeout() {
        let (mut srv, [mut client]) = server_with_clients::<1>("srv_turns");
        let slot = Arc::clone(&srv.slots[0]);
        let first = slot.wait_turn();

        let (done_tx, done_rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let mut user = AsynUser::default()
                .with_addr(0)
                .with_timeout(Duration::ZERO);
            let _ = done_tx.send(srv.write_octet(&mut user, b"hello"));
        });
        // absence-window: the second write must not give up while the first one runs
        let early = done_rx.recv_timeout(Duration::from_millis(100));
        assert!(early.is_err(), "{early:?}");

        drop(first);
        assert_eq!(done_rx.recv_timeout(FACT_BUDGET).unwrap().unwrap(), 5);
        assert_got_hello(&mut client);
    }

    /// A write without a timeout on the child port of slot 0 to a client that does
    /// not read, returned once it is in progress.
    #[cfg(unix)]
    fn write_forever_on_child(
        srv: &DrvAsynIPServerPort,
        client: &TcpStream,
    ) -> JoinHandle<AsynResult<usize>> {
        let long = long_message(&srv.slots[0], client).repeat(16);
        let mut child = srv.make_subport(0).unwrap();
        let writer = std::thread::spawn(move || {
            let mut user = AsynUser {
                timeout: None,
                ..AsynUser::default()
            };
            child.write_octet(&mut user, &long)
        });
        assert_eq!(client.peek(&mut [0]).unwrap(), 1);
        writer
    }

    #[cfg(unix)]
    #[test]
    fn a_write_behind_one_that_never_ends_times_out() {
        let (mut srv, [client]) = server_with_clients::<1>("srv_stuck");
        let stuck = write_forever_on_child(&srv, &client);
        // not-a-wait: the value under test
        let brief = Duration::from_millis(1);
        srv.base().device_table().set_queue_lock_port_timeout(brief);

        let started = Instant::now();
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let slot = Arc::clone(&srv.slots[0]);
        std::thread::spawn(move || {
            let mut user = AsynUser::default()
                .with_addr(0)
                .with_timeout(Duration::ZERO);
            let _ = done_tx.send(srv.write_octet(&mut user, b"hello"));
        });
        let e = done_rx.recv_timeout(FACT_BUDGET).unwrap().unwrap_err();
        assert_eq!(e.status(), AsynStatus::Timeout, "{e}");
        let took = started.elapsed();
        assert!(took < crate::user::QUEUE_LOCK_PORT_TIMEOUT, "{took:?}");

        assert!(slot.is_occupied());
        slot.clear();
        stuck.join().unwrap().unwrap_err();
    }

    #[cfg(unix)]
    #[test]
    fn a_read_gets_what_arrives_while_a_write_waits_for_the_client() {
        let (mut srv, [mut client]) = server_with_clients::<1>("srv_duplex");
        let stuck = write_forever_on_child(&srv, &client);
        client.write_all(b"ERR 5").unwrap();

        let user = AsynUser::default().with_addr(0).with_timeout(FACT_BUDGET);
        let mut buf = [0; 8];
        let (n, _) = srv.io_read_octet(&user, &mut buf).unwrap();
        assert_eq!(&buf[..n], b"ERR 5");

        srv.slots[0].clear();
        stuck.join().unwrap().unwrap_err();
    }

    /// Both ways a read closes its client, end of input and
    /// `disconnectOnReadTimeout`: not under a write, but as the next read's
    /// business after it.
    #[cfg(unix)]
    #[test]
    fn a_read_closes_no_client_in_the_middle_of_a_write() {
        for end_of_input in [true, false] {
            let (mut srv, [mut client]) = server_with_clients::<1>("srv_half_closed");
            let long = long_message(&srv.slots[0], &client);
            let writer = write_long_on_child(&srv, &client, long.clone());
            if end_of_input {
                client.shutdown(Shutdown::Write).unwrap();
            } else {
                srv.slots[0].set_disconnect_on_read_timeout(true);
            }
            let mut read = || {
                // not-a-wait: the read under test, which ends with it
                let brief = Duration::from_millis(1);
                let user = AsynUser::default().with_addr(0).with_timeout(brief);
                srv.io_read_octet(&user, &mut [0; 8]).into_count()
            };

            let e = read().unwrap_err();
            assert_eq!(e.status(), AsynStatus::Timeout, "{e}");
            let mut got = vec![0; long.len()];
            client.read_exact(&mut got).unwrap();
            assert!(got == long);
            assert_eq!(writer.join().unwrap().unwrap(), long.len());

            let ended = read();
            assert_eq!(ended.is_ok(), end_of_input, "{ended:?}");
            assert_eq!(client.read(&mut [0]).unwrap(), 0);
            assert!(!srv.slots[0].is_occupied());
        }
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn a_read_reports_the_reset_it_met_during_a_write() {
        for the_write_closes in [false, true] {
            let (srv, [client]) = server_with_clients::<1>("srv_reset");
            let slot = &srv.slots[0];
            let turn = slot.wait_turn();
            socket2::Socket::from(client)
                .set_linger(Some(Duration::ZERO))
                .unwrap();
            let held = slot.client().unwrap();
            let reset = socket::Readiness::Readable;
            assert!(socket::poll_ready(&held.stream, reset, Some(FACT_BUDGET)).unwrap());
            drop(held);

            let mut child = srv.make_subport(0).unwrap();
            let reader = std::thread::spawn(move || {
                // not-a-wait: the read under test, which ends with it
                let user = AsynUser::default().with_timeout(Duration::from_millis(1));
                child.io_read_octet(&user, &mut [0; 8]).into_count()
            });
            let deadline = deadline_from_now(FACT_BUDGET);
            while !in_transfer(slot) && !reader.is_finished() {
                assert!(Instant::now() < deadline, "the child never read");
                std::thread::yield_now();
            }
            if the_write_closes {
                turn.close();
            }
            drop(turn);

            let e = reader.join().unwrap().unwrap_err();
            assert_eq!(e.status(), AsynStatus::Error, "{e}");
            assert!(!slot.is_occupied());
        }
    }

    #[cfg(unix)]
    #[test]
    fn a_client_closed_during_a_broadcast_sees_it_once_it_has_the_data() {
        let (mut srv, [mut done, stalled]) = server_with_clients::<2>("srv_bcast_close");
        let long = long_message(&srv.slots[1], &stalled);
        let slots = srv.slots.clone();
        let mut child = srv.make_subport(0).unwrap();
        let sent = long.clone();
        let broadcast = std::thread::spawn(move || {
            let mut everyone = AsynUser {
                addr: -1,
                timeout: None,
                ..AsynUser::default()
            };
            srv.write_octet(&mut everyone, &sent)
        });
        done.read_exact(&mut vec![0; long.len()]).unwrap();

        done.shutdown(Shutdown::Write).unwrap();
        let user = AsynUser::default().with_timeout(FACT_BUDGET);
        let read = child.io_read_octet(&user, &mut [0; 8]).into_count();
        assert_eq!(read.unwrap(), 0);
        assert_eq!(done.read(&mut [0]).unwrap(), 0);

        assert!(slots[1].is_occupied());
        drop(stalled);
        assert_eq!(broadcast.join().unwrap().unwrap(), long.len());
    }

    /// A write goes to the client that the slot holds when its turn comes.
    #[test]
    fn a_write_that_waited_reaches_the_client_of_its_turn() {
        for addr in [0, -1] {
            let (mut srv, [_first]) = server_with_clients::<1>("srv_moved_on");
            let slot = Arc::clone(&srv.slots[0]);
            let turn = slot.wait_turn();
            let writer = std::thread::spawn(move || {
                let mut user = AsynUser::default()
                    .with_addr(addr)
                    .with_timeout(FACT_BUDGET);
                srv.write_octet(&mut user, b"hello")
            });
            // absence-window: the write must not go out before its turn
            std::thread::sleep(Duration::from_millis(50));
            assert!(!writer.is_finished());

            turn.close();
            let (server_side, mut next, peer) = loopback_pair();
            turn.assign(server_side, peer);
            drop(turn);
            assert_eq!(writer.join().unwrap().unwrap(), 5);
            assert_got_hello(&mut next);
        }
    }

    #[test]
    fn a_client_comes_and_goes_only_in_the_slot_s_turn() {
        let slot = Arc::new(ClientSlot::new_empty());
        let (server_side, _client, peer) = loopback_pair();
        let change_in_turn = |change: Box<dyn FnOnce(&ClientSlot) + Send>| {
            let before = slot.is_occupied();
            let turn = slot.wait_turn();
            let changing = Arc::clone(&slot);
            let changer = std::thread::spawn(move || change(&changing));
            // absence-window: nothing may change under the turn's holder
            std::thread::sleep(Duration::from_millis(50));
            assert_eq!(slot.is_occupied(), before);
            drop(turn);
            changer.join().unwrap();
            assert_ne!(slot.is_occupied(), before);
        };
        change_in_turn(Box::new(move |slot| {
            slot.assign(server_side, peer, "test").unwrap()
        }));
        change_in_turn(Box::new(ClientSlot::clear));
    }

    #[test]
    fn a_close_that_waited_leaves_the_next_client_in_the_slot() {
        for read in [true, false] {
            let (srv, [_first]) = server_with_clients::<1>("srv_late_close");
            let slot = Arc::clone(&srv.slots[0]);
            let turn = slot.wait_turn();
            let closing = Arc::clone(&slot);
            let closer = std::thread::spawn(move || {
                if read {
                    let ended = closing.read_or_close(&mut [0; 8], None, None, "test");
                    assert!(ended.is_ok_and(|read| read.peer_closed));
                } else {
                    closing.clear();
                }
            });
            let deadline = deadline_from_now(FACT_BUDGET);
            while !in_transfer(&slot) {
                assert!(Instant::now() < deadline, "the close never began");
                std::thread::yield_now();
            }

            turn.close();
            let (server_side, _next, peer) = loopback_pair();
            turn.assign(server_side, peer);
            drop(turn);
            closer.join().unwrap();
            assert!(slot.is_occupied(), "read: {read}");
        }
    }
}
