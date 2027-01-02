// Was 18: the nine that left are the three virtual-time watchdog modules
// (read_loop_tests, recv_watchdog_tests, write_loop_timeout_tests), now gated
// off on the exec backend because the circuit path's deadlines moved onto
// the runtime seam and `start_paused` cannot advance the seam's clock.
// Ratcheted DOWN, never up, without running the survivors on that backend.

// RTEMS-EXEC-MODEL-ALLOW(20): the flavored tests drive the TCP transport
// over tokio::net, which needs the reactor. These run and pass in the
// exec-backend suite on the tokio driver.
//
// 9 -> 11 for `write_identity_tests`, which arrived with the fix binding a
// write exception to its request rather than to the channel. Both were run
// under `EPICS_RS_BUILD_EXEC_BACKEND=thread` before this count moved, per
// the ratchet rule above, and both pass.
//
// 11 -> 14 for the three the 2026-08-23 parity round added
// (`an_error_body_too_short_for_the_echo_closes_the_circuit`,
// `an_echo_promising_an_annex_it_omits_closes_the_circuit`,
// `an_error_body_that_holds_the_echo_keeps_the_circuit`). The whole
// crate was run under `EPICS_RS_BUILD_EXEC_BACKEND=thread` before this
// count moved, per the ratchet rule above, and every one of the 14 passes.
//
// 14 -> 15 for `error_echoing_a_recovery_re_read_reaches_its_subscription`,
// run and passing under `EPICS_RS_BUILD_EXEC_BACKEND=thread` before this
// count moved.
//
// 15 -> 18 for `a_body_announcement_reserves_no_room_it_was_not_sent`,
// `monitor_frames_split_across_reads_arrive_whole` and
// `events_off_trips_at_one_byte_backlog_whatever_the_read_size`, run and
// passing under `EPICS_RS_BUILD_EXEC_BACKEND=thread` before this count moved.
//
// 18 -> 19 for `the_reads_draining_a_refused_body_count_toward_events_off`,
// run and passing under `EPICS_RS_BUILD_EXEC_BACKEND=thread` before this
// count moved.
//
// 19 -> 20 for `a_servers_eca_disconn_is_disconnected`, run and passing
// under `EPICS_RS_BUILD_EXEC_BACKEND=thread` before this count moved.
//
// 22 -> 20: `write_identity_tests` left with the record it tested, as a
// plain write's exception is named by its open channel again.
use std::collections::HashMap;
use std::net::SocketAddr;
#[cfg(feature = "experimental-rust-tls")]
use std::sync::Arc;
use std::time::Duration;

use bytes::{Buf, Bytes, BytesMut};
use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite};
// The reactor-driven transport only: `tokio::net` does not compile for
// `armv7-rtems-eabihf`, and the blocking transport reaches `std::net` through
// `runtime::blocking_io` instead. Every use of this name is inside a
// `not(any(exec_backend, ca_blocking_client))` arm of the `dial_ca` seam.
#[cfg(not(any(exec_backend, ca_blocking_client)))]
use tokio::net::TcpStream;

use crate::channel::AccessRights;
use crate::protocol::*;
use epics_libcom_rs::cfmt::CFloat;

use super::subscription::MonitorDeliveryOutcome;
use super::types::{
    Answer, CircuitIo, CircuitKey, DirectServerWriter, ReadClaim, ReadReply, ReadReplyMode,
    ReplySetUp, TransportCommand, TransportEvent,
};

fn make_read_reply(
    mode: ReadReplyMode,
    data_type: u16,
    count: u32,
    data: &[u8],
) -> epics_base_rs::error::CaResult<ReadReply> {
    if matches!(mode, ReadReplyMode::Plain) && count == 1 {
        // `wire_carrier` because these bytes are a READ_NOTIFY payload off
        // the network: `DBR_CHAR` is `dbr_char_t` (`db_access.h:40`,
        // `epicsUInt8`), so the value it carries widens unsigned. Without it
        // a re-`put` of a value this client just read sign-extends and 200
        // lands as -56 in a wider field.
        let dbr_type = DbFieldType::from_u16(data_type)?.wire_carrier();
        let value = EpicsValue::from_bytes_array(dbr_type, data, count as usize)?;
        Ok(ReadReply::Plain { dbr_type, value })
    } else {
        Ok(ReadReply::Raw {
            data_type,
            count,
            data: data.to_vec(),
        })
    }
}

/// Hand the server's failure `eca_status` for a `READ_NOTIFY` to the IO it
/// answers. A subscription's recovery re-read reports to its subscriber, as
/// C's `netSubscription::exception` (`netSubscription.cpp:109-131`) does for
/// both a failed reply (`cac.cpp:911-914`) and an ERROR echo
/// (`cac.cpp:1040-1047`).
fn fail_read(
    claim: Option<ReadClaim>,
    eca_status: u32,
    io: &CircuitIo,
    event_tx: &mpsc::UnboundedSender<TransportEvent>,
    fence: &std::sync::Arc<super::types::DeliveryFence>,
) {
    match claim {
        Some(ReadClaim::Get(_, tx)) => {
            let _ = tx.send(Answer::new(
                Err(super::types::server_failure(
                    eca_status,
                    epics_base_rs::error::CaError::ServerError,
                )),
                fence.point(),
            ));
        }
        Some(ReadClaim::Subscription(subid)) => {
            deliver_update(io, fence, event_tx, subid, |sink| sink.status(eca_status));
        }
        Some(ReadClaim::Ordered(done)) => {
            answer_ordered(
                io,
                fence,
                done,
                Err(super::types::server_failure(
                    eca_status,
                    epics_base_rs::error::CaError::ServerError,
                )),
            );
        }
        None => {}
    }
}

/// Hand an update read off `io` to its subscription, if one is installed
/// there, and release it behind the callbacks queued before it. The read
/// loop calls this in the order the circuit carries its updates, which is
/// the order the subscription takes them.
fn deliver_update(
    io: &CircuitIo,
    fence: &std::sync::Arc<super::types::DeliveryFence>,
    event_tx: &mpsc::UnboundedSender<TransportEvent>,
    subid: u32,
    deliver: impl FnOnce(&super::subscription::SubscriptionSink) -> MonitorDeliveryOutcome,
) {
    let delivery = fence.forward();
    if let Some(sink) = io.subscription(subid) {
        match deliver(&sink) {
            MonitorDeliveryOutcome::Slotted => {
                super::in_order::count_left_out_unstable();
            }
            MonitorDeliveryOutcome::ConsumerGone => {
                let _ = event_tx.send(TransportEvent::SubscriptionGone { subid });
            }
            MonitorDeliveryOutcome::Delivered
            | MonitorDeliveryOutcome::Filtered
            | MonitorDeliveryOutcome::NotFound => {}
        }
    }
    io.release(delivery);
}

/// Complete an ordered get read off `io` among its channel's deliveries.
fn answer_ordered(
    io: &CircuitIo,
    fence: &std::sync::Arc<super::types::DeliveryFence>,
    done: super::types::OrderedRead,
    result: epics_base_rs::error::CaResult<ReadReply>,
) {
    let delivery = fence.forward();
    done.answer(result);
    io.release(delivery);
}

/// Complete the put-callback `ioid` read off `io`, an ordered one as
/// [`answer_ordered`] does a get.
fn answer_write(
    io: &CircuitIo,
    fence: &std::sync::Arc<super::types::DeliveryFence>,
    ioid: u32,
    result: impl FnOnce() -> epics_base_rs::error::CaResult<()>,
) {
    let Some(waiter) = io.claim_write(ioid) else {
        return;
    };
    let delivery = waiter.is_ordered().then(|| fence.forward());
    waiter.send(Answer::new(result(), fence.point()));
    if let Some(delivery) = delivery {
        io.release(delivery);
    }
}

/// Send the event `make` builds and read on only once the coordinator has
/// applied it, so nothing read after it is delivered before it.
async fn send_applied(
    event_tx: &mpsc::UnboundedSender<TransportEvent>,
    make: impl FnOnce(super::types::Applied) -> TransportEvent,
) {
    send_owing(event_tx, make).wait().await;
}

/// Send the event `make` builds, owing the wait for its application.
fn send_owing(
    event_tx: &mpsc::UnboundedSender<TransportEvent>,
    make: impl FnOnce(super::types::Applied) -> TransportEvent,
) -> super::types::Applying {
    let (applied, applying) = super::types::applying();
    let _ = event_tx.send(make(applied));
    applying
}

#[cfg(feature = "experimental-rust-tls")]
type ClientTlsConfig = Arc<tokio_rustls::rustls::ClientConfig>;

/// Timeout for echo response before declaring connection dead (matches C EPICS CA_ECHO_TIMEOUT).
const ECHO_TIMEOUT_SECS: u64 = 5;

/// C `tcpiiu::bytesArePendingInOS()` — "are there unread bytes still sitting
/// in the OS receive buffer right now?" (`tcpiiu.cpp:544`, an `ioctl(FIONREAD)`
/// under `osiSock`). This is the sole input to libca's flow control
/// (`tcpiiu.cpp:548-567`): it measures the *socket*, not any consumer-side
/// backlog, which is why libca can never latch `EVENTS_OFF` on a slow reader.
///
/// Boxed rather than generic so `read_loop` keeps one shape across the
/// plaintext, TLS and duplex-mock readers, each of which needs a different
/// occupancy source (or none, in tests).
type OsRecvQueueProbe = std::sync::Arc<dyn Fn() -> bool + Send + Sync>;

/// Occupancy probe over a live socket fd. Non-blocking `FIONREAD` through the
/// workspace's one owner of that ioctl
/// ([`epics_base_rs::runtime::blocking_io::pending_bytes`], which is also C
/// `rsrv`'s batch-up gate); a failed ioctl reports "nothing pending", which is
/// the safe answer — it can only clear flow control early, never latch it on.
///
/// Reached through the shared owner rather than a local `libc::ioctl` because
/// the constant is not the same everywhere: `libc` omits `FIONREAD` for
/// `armv7-rtems-eabihf` entirely, and the value newlib defines there had to be
/// derived by hand. A second copy of that derivation is a second thing to get
/// wrong.
#[cfg(unix)]
fn fd_recv_queue_probe(fd: std::os::fd::RawFd) -> OsRecvQueueProbe {
    /// `AsRawFd` over a borrowed descriptor this probe does not own. The fd
    /// belongs to the reader half held by the `read_loop` that holds this
    /// closure, so it stays open for the closure's life; wrapping it (rather
    /// than an `OwnedFd`) is what keeps that ownership where it is.
    struct BorrowedSocket(std::os::fd::RawFd);
    impl std::os::fd::AsRawFd for BorrowedSocket {
        fn as_raw_fd(&self) -> std::os::fd::RawFd {
            self.0
        }
    }
    std::sync::Arc::new(move || {
        epics_base_rs::runtime::blocking_io::pending_bytes(&BorrowedSocket(fd)).is_ok_and(|n| n > 0)
    })
}

#[cfg(not(unix))]
fn fd_recv_queue_probe(_fd: std::os::raw::c_int) -> OsRecvQueueProbe {
    // No FIONREAD equivalent wired up here: report the socket as always
    // drained, which disables flow control rather than latching it on.
    std::sync::Arc::new(|| false)
}

/// Probe for tests whose subject is not flow control: the socket always reads
/// clean, so `read_loop` never asks for `EVENTS_OFF`.
#[cfg(test)]
fn drained_socket_probe() -> OsRecvQueueProbe {
    std::sync::Arc::new(|| false)
}

// ---------------------------------------------------------------------------
// The circuit's TCP dial — one seam, two transports
// ---------------------------------------------------------------------------

/// TCP keepalive on a virtual circuit: probe after this much idle time.
///
/// One number for both transports, so the *policy* has a single home even
/// though the syscall does not (`socket2` where it exists, raw `libc` where it
/// does not — see [`set_circuit_keepalive`]). The CA server's accept loop
/// applies the same ladder to the other end of the same wire
/// (`server/tcp.rs:1455-1464`).
const CIRCUIT_KEEPALIVE_IDLE: Duration = Duration::from_secs(15);

/// TCP keepalive on a virtual circuit: interval between probes once idle.
/// Three failures end the connection, so ~30 s to detect a half-open peer.
const CIRCUIT_KEEPALIVE_INTERVAL: Duration = Duration::from_secs(5);

/// The EPICS priority a circuit's **receive** pump thread runs at.
///
/// C parity, derived rather than chosen: libca creates `CAC-TCP-recv` at
/// `cac::highestPriorityLevelBelow(initializing thread)` (`tcpiiu.cpp:677`),
/// and the thread that initializes the CA context for record links is C's
/// `dbCaLink` worker at `epicsThreadPriorityMedium`
/// (`dbCa.c:327`). On RTEMS `epicsThreadHighestPriorityLevelBelow` is exactly
/// `p - 1` (`RTEMS-score/osdThread.c:120-131`), so this is **49**.
#[cfg(any(exec_backend, ca_blocking_client))]
const CAC_RECV_PRIORITY: epics_base_rs::runtime::task::ThreadPriority =
    epics_base_rs::runtime::task::ThreadPriority::Custom(
        epics_base_rs::runtime::task::ThreadPriority::Medium.value() - 1,
    );

/// The EPICS priority a circuit's **send** pump thread runs at.
///
/// `cac::lowestPriorityLevelAbove(...)` (`tcpiiu.cpp:681`) — **51**, one band
/// *above* the receiver and above the link worker itself. The asymmetry is
/// libca's and is load-bearing: "the send thread runs at a higher priority
/// than the [receive thread]" (`tcpiiu.cpp:1716`), so a circuit whose receive
/// side is busy still drains its send queue promptly. Collapsing the two onto
/// one band would make a PUT wait behind an unrelated monitor burst.
#[cfg(any(exec_backend, ca_blocking_client))]
const CAC_SEND_PRIORITY: epics_base_rs::runtime::task::ThreadPriority =
    epics_base_rs::runtime::task::ThreadPriority::Custom(
        epics_base_rs::runtime::task::ThreadPriority::Medium.value() + 1,
    );

/// Every TCP dial this client makes where there is no readiness poller, on a
/// bounded set of permanent threads.
///
/// One pool for the process, at `CAC_RECV_PRIORITY` — the band C's own
/// `CAC-TCP-recv` connect runs on (`tcpiiu.cpp:677`), and the band of the
/// receive pump this dial precedes. The pool is per *band*, which is why the
/// PVA client cannot share it: its dials belong to `PVA_CLIENT_PRIORITY`.
///
/// `"CAC-dial"` and not `"CAC-connect {server_addr}"`: a reused worker cannot
/// be named for one circuit. A thread dump therefore still says *how many*
/// dials are stuck but no longer *which server* is not answering — the trade
/// for bounding the count, the same one the PVA pool makes. The server stays
/// in the `tracing::warn!` on every failure arm below.
#[cfg(all(any(exec_backend, ca_blocking_client), not(unix)))]
static CA_DIAL_POOL: epics_base_rs::runtime::blocking_io::DialPool =
    epics_base_rs::runtime::blocking_io::DialPool::new("CAC-dial", CAC_RECV_PRIORITY);

/// The readiness poller every CA circuit connects on, one thread for the
/// process, at the band of C's `CAC-TCP-recv` connect (`tcpiiu.cpp:677`).
#[cfg(all(any(exec_backend, ca_blocking_client), unix))]
async fn ca_poller() -> std::io::Result<std::sync::Arc<epics_base_rs::runtime::readiness::Poller>> {
    static POLLER: epics_base_rs::runtime::readiness::PollerSlot =
        epics_base_rs::runtime::readiness::PollerSlot::new("CACPOLL", CAC_RECV_PRIORITY);
    POLLER.get().await
}

/// The pumps for every CA circuit, borrowed from a set of permanent threads, so
/// a client that reconnects to the same server over and over reuses threads
/// rather than leaking 2 × 176 B per reconnect on RTEMS. Two bands, asymmetric
/// like C's: the receive pump at `CAC_RECV_PRIORITY` and the send pump one
/// level above at `CAC_SEND_PRIORITY` (`tcpiiu.cpp:677-682`), so a client that
/// stops reading cannot starve the sender. Per band, so it is a separate pool
/// from the PVA client's.
///
/// No count bound: libca has none, a client holds a circuit per distinct
/// server, and the process's thread-memory reservation and its descriptors
/// are the resources a circuit actually spends.
#[cfg(any(exec_backend, ca_blocking_client))]
static CA_CIRCUIT_POOL: std::sync::LazyLock<epics_base_rs::runtime::worker_pool::WorkerPool<2>> =
    std::sync::LazyLock::new(|| {
        epics_base_rs::runtime::worker_pool::WorkerPool::new(
            "CAC",
            epics_base_rs::runtime::blocking_io::circuit_roster(
                CAC_RECV_PRIORITY,
                CAC_SEND_PRIORITY,
            ),
            usize::MAX,
        )
    });

/// BRING-UP PROBE: circuit dial attempts since boot. On a target with no
/// shell and no reachable `caget` the serial console is the only place to
/// read it.
#[cfg(all(feature = "bringup-probes", any(exec_backend, ca_blocking_client)))]
static CA_DIAL_ATTEMPTS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

/// BRING-UP PROBE: the client's circuit dial attempts since boot, for
/// `realtime-ca-ioc`'s console reporter. A default image compiles neither the
/// counter nor this accessor.
#[cfg(all(feature = "bringup-probes", any(exec_backend, ca_blocking_client)))]
pub fn dial_attempts() -> usize {
    CA_DIAL_ATTEMPTS.load(std::sync::atomic::Ordering::Relaxed)
}

/// Apply the circuit keepalive ladder to a connected socket.
///
/// `socket2` is the portability owner for this on every host: the option
/// names differ across unixes (`TCP_KEEPIDLE` on Linux and the BSDs,
/// `TCP_KEEPALIVE` on Darwin) and `libc` does not define the Darwin spelling
/// at all, so hand-rolling it here would trade one working call for a per-OS
/// table. Generic so both transports' streams reach it: the choice of
/// syscall follows the target, never the backend. See
/// [`set_circuit_keepalive`]'s RTEMS sibling for the one target where
/// `socket2` is not in the dependency graph.
#[cfg(not(target_os = "rtems"))]
fn set_circuit_keepalive<'s, S>(stream: &'s S)
where
    socket2::SockRef<'s>: From<&'s S>,
{
    let sock = socket2::SockRef::from(stream);
    let keepalive = socket2::TcpKeepalive::new()
        .with_time(CIRCUIT_KEEPALIVE_IDLE)
        .with_interval(CIRCUIT_KEEPALIVE_INTERVAL);
    let _ = sock.set_keepalive(true);
    let _ = sock.set_tcp_keepalive(&keepalive);
}

/// The same ladder through raw `libc`, for the target `socket2` cannot reach.
///
/// `socket2` is host-only in this crate's manifest (it does not build for
/// `armv7-rtems-eabihf`), so RTEMS sets the three options itself — the shape
/// `server/blocking.rs:551` already uses for the server's listening sockets.
/// RTEMS's stack is FreeBSD's (`libbsd`), so the constants are the BSD ones
/// (`TCP_KEEPIDLE` = 256, `TCP_KEEPINTVL` = 512), supplied by `libc` for the
/// target.
///
/// Failures are ignored, exactly as on the `socket2` path: keepalive is a
/// backstop under CA's own echo watchdog (`ECHO_TIMEOUT_SECS`), not the
/// mechanism that detects a dead circuit.
#[cfg(target_os = "rtems")]
fn set_circuit_keepalive(stream: &std::net::TcpStream) {
    use std::os::fd::AsRawFd;

    fn set_opt(fd: std::os::fd::RawFd, level: libc::c_int, name: libc::c_int, value: libc::c_int) {
        // SAFETY: `fd` is a valid open socket owned by the caller for the
        // duration of the call; `value` outlives it; the size matches a
        // `c_int` option value.
        unsafe {
            libc::setsockopt(
                fd,
                level,
                name,
                &value as *const libc::c_int as *const libc::c_void,
                std::mem::size_of::<libc::c_int>() as libc::socklen_t,
            );
        }
    }

    let fd = stream.as_raw_fd();
    set_opt(fd, libc::SOL_SOCKET, libc::SO_KEEPALIVE, 1);
    set_opt(
        fd,
        libc::IPPROTO_TCP,
        libc::TCP_KEEPIDLE,
        CIRCUIT_KEEPALIVE_IDLE.as_secs() as libc::c_int,
    );
    set_opt(
        fd,
        libc::IPPROTO_TCP,
        libc::TCP_KEEPINTVL,
        CIRCUIT_KEEPALIVE_INTERVAL.as_secs() as libc::c_int,
    );
}

/// A circuit driven by two blocking pump threads instead of a reactor.
///
/// One value rather than a loose pair so the dial seam has one return type on
/// both transports, and so the TLS path — which needs a duplex, not two halves
/// — can wrap it exactly as it wraps a `TcpStream`.
#[cfg(any(exec_backend, ca_blocking_client))]
pub(super) struct PumpedCircuit {
    reader: epics_base_rs::runtime::blocking_io::GuardedReader,
    writer: epics_base_rs::runtime::blocking_io::GuardedWriter,
}

#[cfg(any(exec_backend, ca_blocking_client))]
impl AsyncRead for PumpedCircuit {
    fn poll_read(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
        buf: &mut tokio::io::ReadBuf<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        std::pin::Pin::new(&mut self.get_mut().reader).poll_read(cx, buf)
    }
}

#[cfg(any(exec_backend, ca_blocking_client))]
impl AsyncWrite for PumpedCircuit {
    fn poll_write(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
        buf: &[u8],
    ) -> std::task::Poll<std::io::Result<usize>> {
        std::pin::Pin::new(&mut self.get_mut().writer).poll_write(cx, buf)
    }

    fn poll_flush(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        std::pin::Pin::new(&mut self.get_mut().writer).poll_flush(cx)
    }

    fn poll_shutdown(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        std::pin::Pin::new(&mut self.get_mut().writer).poll_shutdown(cx)
    }
}

/// What [`dial_ca`] returns: a `tokio::net::TcpStream` on a hosted build, a
/// `PumpedCircuit` where there is no reactor to register one with. Not a link:
/// `PumpedCircuit` is compiled only under the configuration this alias is
/// compiled *out* of, so it is never in this doc build's scope.
#[cfg(not(any(exec_backend, ca_blocking_client)))]
pub(super) type CaCircuit = TcpStream;
/// See the hosted definition.
#[cfg(any(exec_backend, ca_blocking_client))]
pub(super) type CaCircuit = PumpedCircuit;

/// How many times `conn_tmo` closing a [`CaCircuit`]'s send side may take: a
/// blocking one may still hold two chunks, each with `conn_tmo` to leave in.
#[cfg(not(any(exec_backend, ca_blocking_client)))]
const CLOSE_SENDS: u32 = 1;
#[cfg(any(exec_backend, ca_blocking_client))]
const CLOSE_SENDS: u32 = 2;

/// A test peer's receive window, kept above the socket: the write half it
/// gates runs at most this many bytes ahead of what the peer has read. The
/// macOS and Windows kernels keep taking bytes from a loopback peer that reads
/// nothing past any `SO_SNDBUF`/`SO_RCVBUF` a test pins, so a stall scripted
/// through the socket buffers comes when the kernel decides, not the test.
#[cfg(test)]
#[derive(Clone)]
pub(super) struct PeerWindow(std::sync::Arc<std::sync::Mutex<WindowState>>);

#[cfg(test)]
struct WindowState {
    open: usize,
    writer: Option<std::task::Waker>,
}

#[cfg(test)]
impl PeerWindow {
    pub(super) fn new(bytes: usize) -> Self {
        Self(std::sync::Arc::new(std::sync::Mutex::new(WindowState {
            open: bytes,
            writer: None,
        })))
    }

    /// The peer read `n` bytes, so the writer may send `n` more.
    pub(super) fn read(&self, n: usize) {
        let mut state = self.0.lock().unwrap();
        state.open += n;
        if let Some(writer) = state.writer.take() {
            writer.wake();
        }
    }

    /// The writer stands still until the peer reads.
    fn holds_the_writer(&self) -> bool {
        self.0.lock().unwrap().writer.is_some()
    }

    pub(super) fn gate<W>(&self, writer: W) -> WindowedWriter<W> {
        WindowedWriter {
            inner: writer,
            window: self.clone(),
        }
    }
}

/// A write half behind a [`PeerWindow`].
#[cfg(test)]
pub(super) struct WindowedWriter<W> {
    inner: W,
    window: PeerWindow,
}

#[cfg(test)]
impl<W: AsyncWrite + Unpin> AsyncWrite for WindowedWriter<W> {
    fn poll_write(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
        buf: &[u8],
    ) -> std::task::Poll<std::io::Result<usize>> {
        let this = self.get_mut();
        let open = {
            let mut state = this.window.0.lock().unwrap();
            if state.open == 0 {
                state.writer = Some(cx.waker().clone());
                return std::task::Poll::Pending;
            }
            state.open.min(buf.len())
        };
        let written = std::pin::Pin::new(&mut this.inner).poll_write(cx, &buf[..open]);
        if let std::task::Poll::Ready(Ok(n)) = written {
            this.window.0.lock().unwrap().open -= n;
        }
        written
    }

    fn poll_flush(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        std::pin::Pin::new(&mut self.get_mut().inner).poll_flush(cx)
    }

    fn poll_shutdown(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        std::pin::Pin::new(&mut self.get_mut().inner).poll_shutdown(cx)
    }
}

/// Split a dialled circuit into the halves `read_loop` / `write_loop` take, and
/// the [`CircuitWatchdog`] that decides when its peer has stopped answering.
///
/// A free function rather than a method so the two transports' *different*
/// half types stay concrete — `read_loop` and `write_loop` are generic over
/// `AsyncRead`/`AsyncWrite`, so neither boxing nor a trait object is needed on
/// either side. The hosted arm keeps `into_split`'s owned halves (no `BiLock`,
/// unchanged from before this seam existed).
///
/// The watchdog rides in the return type rather than being constructed by
/// whoever remembers to: this is the only way to obtain the reader of a dialled
/// circuit, so a CA TCP connection with no liveness rule cannot be built. See
/// [`CircuitWatchdog`] for why that is the C shape.
///
/// Bytes handed to the returned write half go out through
/// [`send_on_circuit`] — both circuits' pumps call it, and it is the only
/// place the send rule is spelled. `write_all` alone is not a send.
#[cfg(not(any(exec_backend, ca_blocking_client)))]
pub(super) fn split_circuit(
    stream: CaCircuit,
    conn_tmo: Duration,
) -> (
    tokio::net::tcp::OwnedReadHalf,
    tokio::net::tcp::OwnedWriteHalf,
    CircuitWatchdog,
) {
    let (reader, writer) = stream.into_split();
    (reader, writer, CircuitWatchdog::new(conn_tmo))
}

/// See the hosted definition.
#[cfg(any(exec_backend, ca_blocking_client))]
pub(super) fn split_circuit(
    stream: CaCircuit,
    conn_tmo: Duration,
) -> (
    epics_base_rs::runtime::blocking_io::GuardedReader,
    epics_base_rs::runtime::blocking_io::GuardedWriter,
    CircuitWatchdog,
) {
    (stream.reader, stream.writer, CircuitWatchdog::new(conn_tmo))
}

/// Why [`send_on_circuit`] stopped.
pub(super) enum SendEnd {
    /// Accepted AND flushed: the bytes have left this process.
    OnWire,
    /// A 0-byte accept or a real socket error. C reads a `flushToWire`
    /// failure the same way and shuts the circuit down
    /// (`tcpiiu.cpp:168-176`).
    Dead,
    /// The caller's stall policy returned [`OnStall::Stop`] with bytes still
    /// owed. Nothing is known about the socket; the caller already had its
    /// own reason to end the circuit.
    Abandoned,
}

/// What a caller wants done when the send watchdog expires: the two answers
/// of C's `tcpSendWatchdog::expire` (`tcpSendWatchdog.cpp:43-64`), and a stop.
/// Either keeps the socket and resumes the same batch from where it stopped;
/// the send side never tears a circuit down, the RECEIVE watchdog does.
pub(super) enum OnStall {
    /// Nothing reported: the watchdog runs another `EPICS_CA_CONN_TMO`. C's
    /// `restart`, taken while the receive thread is busy.
    Resume,
    /// The stall is reported (`sendTimeoutNotify`, `tcpiiu.cpp:879-940`):
    /// the watchdog is spent until the next chunk. C's `noRestart`.
    Wait,
    /// Stop trying: whatever owns the death verdict on this circuit has
    /// already reached it, or there is no such owner yet.
    Stop,
}

/// What [`send_on_circuit`] tells its caller about a send in progress. A
/// closure answers only the stall.
pub(super) trait SendWatch {
    /// The send watchdog expired.
    fn stalled(&mut self) -> OnStall;

    /// The peer took a whole chunk the writer had been blocked on: C
    /// `sendBacklogProgressNotify` (`tcpiiu.cpp:1694-1698`).
    fn backlog_moved(&mut self) {}
}

impl<F: FnMut() -> OnStall> SendWatch for F {
    fn stalled(&mut self) -> OnStall {
        self()
    }
}

/// The most [`send_on_circuit`] offers its writer in one poll, and the span of
/// one send watchdog: libca's `comBufSize` (`comBuf.h:37`), which
/// `flushToWire` sends one buffer at a time (`tcpiiu.cpp:1670-1698`). The
/// thread backend's writer queues whatever it is offered whole, so one large
/// put offered at once would never be seen to back up and would report no
/// backlog progress.
const SEND_CHUNK_BYTES: usize = 0x4000;

/// Hand `bytes` to a circuit's write half and return only once they have
/// actually left this process.
///
/// The one send step for a CA circuit, and the reason it exists rather than a
/// bare `write_all` at each site: `AsyncWrite::poll_write` returning `n` says
/// the writer *accepted* n bytes, not that n bytes reached the peer. For the
/// halves [`split_circuit`] yields today — `OwnedWriteHalf` over a
/// `TcpStream`, or `GuardedWriter` over the blocking descriptor — the two
/// statements coincide, and every current caller would behave identically with
/// the flush removed. That is a fact about today's circuit types, though, not
/// about `AsyncWrite`, and nothing enforces it: the moment a write half
/// buffers above the socket the two statements come apart.
///
/// `tokio_rustls::TlsStream` is exactly such a half. `poll_write` encrypts
/// into rustls' own outgoing buffer and returns the *plaintext* it consumed,
/// so a whole CA frame can be "written" and still be sitting in this process
/// with the socket idle; only `poll_flush` moves the ciphertext. On the data
/// circuit that cost one full `EPICS_CA_CONN_TMO` per request — the peer had
/// been told nothing, so it said nothing, so the reader parked until the echo
/// watchdog's own write happened to drain the buffer.
///
/// *A slow peer is not a dead one.* Every chunk carries the
/// `EPICS_CA_CONN_TMO` send watchdog, and an expiry is handed to the caller's
/// [`SendWatch`] rather than decided here, because the two circuits recover differently:
/// the data circuit marks [`UnresponsiveGate`] and emits
/// `CircuitUnresponsive`, while a name-service circuit — whose
/// `connectedList` is empty, so C falls through that block — has nothing to
/// mark and only tells its reader. What no caller
/// may do is abandon a partially accepted batch: a cancelled `write` was
/// `Pending`, which wrote 0 bytes per the `AsyncWrite` contract, so `written`
/// is exact and the retry resumes from it. No byte is re-sent, so the
/// server's parser never desyncs.
///
/// The `runtime::task` seam, not `tokio::time::timeout`: on the RTEMS target
/// this runs with no tokio reactor anywhere in the process, where a tokio
/// timer panics the task rather than firing.
pub(super) async fn send_on_circuit<W, S>(
    writer: &mut W,
    bytes: &[u8],
    send_timeout: Duration,
    watch: &mut S,
) -> SendEnd
where
    W: AsyncWrite + Unpin,
    S: SendWatch,
{
    use epics_base_rs::runtime::{task::sleep, turn};
    use std::task::Poll;
    let mut written = 0usize;
    // One chunk per pass, then the flush as a last, empty one.
    loop {
        let chunk_end = bytes.len().min(written + SEND_CHUNK_BYTES);
        // C arms the watchdog for each `comBuf` it hands one blocking `::send`
        // (`tcpiiu.cpp:238`), which returns only once the whole buffer is
        // taken: bytes the peer takes mid-chunk do not restart it. Polled only
        // while the writer is `Pending`, so a chunk taken at once never reads
        // the clock. `None` once a stall has been reported, until the next
        // chunk.
        let mut watchdog = std::pin::pin!(Some(sleep(send_timeout)));
        // The writer refused bytes during this chunk. C infers the same
        // backlog from `unacknowledgedSendBytes` passing `SO_SNDBUF` after
        // each `comBuf` (`tcpiiu.cpp:1694-1695`); a `Pending` poll observes it.
        let mut blocked = false;
        let flushed = loop {
            let step = std::future::poll_fn(|cx| {
                // Before the write: its last unit may find the socket full.
                let refused = turn::spent(cx);
                let ready = if written < chunk_end {
                    std::pin::Pin::new(&mut *writer)
                        .poll_write(cx, &bytes[written..chunk_end])
                        .map_ok(SendStep::Accepted)
                } else {
                    std::pin::Pin::new(&mut *writer)
                        .poll_flush(cx)
                        .map_ok(|()| SendStep::Flushed)
                };
                if ready.is_ready() {
                    return ready.map(Some);
                }
                blocked |= !refused;
                if watchdog
                    .as_mut()
                    .as_pin_mut()
                    .is_some_and(|dog| dog.poll(cx).is_ready())
                {
                    Poll::Ready(None)
                } else {
                    Poll::Pending
                }
            })
            .await;
            match step {
                // A peer that will take no more bytes, or a real socket error:
                // a dead socket, not a slow one.
                Some(Ok(SendStep::Accepted(0))) | Some(Err(_)) => return SendEnd::Dead,
                Some(Ok(SendStep::Accepted(n))) => {
                    written += n;
                    if written == chunk_end {
                        break false;
                    }
                    blocked = true;
                }
                Some(Ok(SendStep::Flushed)) => break true,
                None => match watch.stalled() {
                    OnStall::Resume => watchdog.set(Some(sleep(send_timeout))),
                    OnStall::Wait => watchdog.set(None),
                    OnStall::Stop => return SendEnd::Abandoned,
                },
            }
        };
        if blocked {
            watch.backlog_moved();
        }
        if flushed {
            return SendEnd::OnWire;
        }
    }
}

/// What one poll of the send path achieved. Two shapes, because a writer that
/// took bytes has not necessarily put them anywhere yet.
enum SendStep {
    /// The writer accepted this many bytes.
    Accepted(usize),
    /// The writer's own buffer is empty — the bytes are on the wire.
    Flushed,
}

// ---------------------------------------------------------------------------
// The CA client's one TCP liveness rule
// ---------------------------------------------------------------------------

/// What an expired [`CircuitWatchdog`] deadline means.
///
/// The verdict is the same for every circuit; the *recovery* is the caller's,
/// because the two circuits have different machinery to recover with — exactly
/// as in C, where `unresponsiveCircuitNotify` moves `connectedList` channels to
/// `unrespCircuit` (`tcpiiu.cpp:922-940`) and a name-service circuit, whose
/// `connectedList` is empty, falls through that block.
pub(super) enum WatchdogExpiry {
    /// The peer has been quiet for the idle period. Probe it; the deadline is
    /// now `ECHO_TIMEOUT_SECS` away.
    SendEcho {
        /// libca Issue #190: wall-clock skipped far past the sleep we asked
        /// for, so the host was suspended rather than the peer being quiet.
        /// The probe window is shortened; the caller logs it.
        suspend_wake: bool,
        wall_skip: Duration,
    },
    /// The ECHO went unanswered inside `ECHO_TIMEOUT_SECS`. The watchdog has
    /// disarmed itself; C `tcpRecvWatchdog::expire` returns `noRestart` here
    /// and `unresponsiveCircuitNotify` cancels the timer outright
    /// (`tcpRecvWatchdog.cpp:81`, `tcpiiu.cpp:915-920`). Only a probe's answer
    /// re-arms it, through [`CircuitWatchdog::probe_answered`].
    Unresponsive,
}

/// C `tcpRecvWatchdog::probeResponsePending` and `probeTimeoutDetected` as one
/// value, so a probe cannot be timed out without being out.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Probe {
    /// None out: a message restarts the idle period.
    Idle,
    /// Out: the deadline waits for its answer, and nothing else ends it.
    Out,
    /// Out past its window: its answer earns only another probe.
    TimedOut,
}

/// What [`CircuitWatchdog::probe_answered`] made of a probe's answer.
pub(super) enum ProbeAnswer {
    /// No probe was out; C `probeResponseNotify` does nothing.
    Unsolicited,
    /// Answered inside its window: the watchdog is back on the idle period
    /// and the circuit is responsive (C `responsiveCircuitNotify`).
    OnTime,
    /// Answered after its window: another probe is owed, and its window runs.
    Late,
}

/// The probe a circuit sends, chosen by its peer's minor version, and with it
/// whether the answer is awaited: C `tcpiiu::echoRequest` sends a READ_SYNC
/// below CA 4.3 (`tcpiiu.cpp:1401-1419`) and `setEchoRequestPending` returns
/// false for it (`:1122-1137`), so only an ECHO can time a circuit out.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum ProbeFrame {
    Echo,
    ReadSync,
}

impl ProbeFrame {
    pub(super) fn for_minor(minor: u16) -> Self {
        if minor >= 3 {
            Self::Echo
        } else {
            Self::ReadSync
        }
    }

    pub(super) fn bytes(self) -> [u8; 16] {
        CaHeader::new(match self {
            Self::Echo => CA_PROTO_ECHO,
            Self::ReadSync => CA_PROTO_READ_SYNC,
        })
        .to_bytes()
    }
}

/// How a circuit claims a channel, chosen by its peer's minor version: C
/// `tcpiiu::createChannelRequest` names the channel by its cid from CA 4.4,
/// and below it sends the sid its search reply set up with no name
/// (`tcpiiu.cpp:1501-1510`), which `cac::createChannelRespAction` then keeps
/// over the reply's `m_available` (`cac.cpp:1147-1152`). Below CA 4.2 no
/// reply comes: the send thread connects the channel as it sends the claim
/// (`tcpiiu.cpp:117-135`), with read and write access below CA 4.1, whose
/// server sends no access rights (`nciu.cpp:131-145`).
#[derive(Clone, Copy, Debug)]
enum Claim {
    ByName,
    BySid,
    /// The access the channel connects with.
    Connects(AccessRights),
}

impl Claim {
    fn for_minor(minor: u16) -> Self {
        match minor {
            4.. => Self::ByName,
            2.. => Self::BySid,
            1 => Self::Connects(AccessRights::from_u32(0)),
            0 => Self::Connects(AccessRights::from_u32(3)),
        }
    }

    fn awaits_reply(self) -> bool {
        !matches!(self, Self::Connects(_))
    }

    fn frame(self, cid: u32, pv_name: &[u8], set_up: ReplySetUp) -> Vec<u8> {
        let (identity, name) = match self {
            Self::ByName => (cid, pad_bytes(pv_name)),
            Self::BySid | Self::Connects(_) => (set_up.sid, Vec::new()),
        };
        let mut hdr = CaHeader::new(CA_PROTO_CREATE_CHAN);
        hdr.postsize = name.len() as u16;
        hdr.cid = identity;
        hdr.available = CA_MINOR_VERSION as u32;
        let mut frame = hdr.to_bytes().to_vec();
        frame.extend_from_slice(&name);
        frame
    }

    /// The sid a claim reply installs; `None` keeps the search reply's.
    fn reply_sid(self, hdr: &CaHeader) -> Option<u32> {
        match self {
            Self::ByName => Some(hdr.available),
            Self::BySid | Self::Connects(_) => None,
        }
    }
}

/// A channel's connect, as C `nciu::connect` takes it: a native type outside
/// `dbf_type_is_valid` refuses the channel (`nciu.cpp:120-122`).
fn connect_event(
    cid: u32,
    sid: Option<u32>,
    (data_type, element_count): (u16, u32),
    access: AccessRights,
    (server_addr, priority): CircuitKey,
    writer: &DirectServerWriter,
    applied: super::types::Applied,
) -> TransportEvent {
    match DbFieldType::from_u16(data_type) {
        Ok(native_type) => TransportEvent::ChannelCreated(Box::new(super::types::ChannelCreated {
            cid,
            sid,
            native_type,
            element_count,
            access,
            server_addr,
            priority,
            writer: writer.clone(),
            claim: None,
            applied,
        })),
        Err(_) => TransportEvent::ChannelRefused(Box::new(super::types::ChannelRefused {
            cid,
            sid,
            data_type,
            server_addr,
            priority,
            circuit: writer.io.clone(),
            applied,
        })),
    }
}

/// **The CA client's one TCP liveness rule** — the fourth seam shared by the
/// upstream circuit's [`read_loop`] and the `EPICS_CA_NAME_SERVERS` circuit's
/// reader (`client/search.rs::run_nameserver_connection`), after the dial
/// ([`dial_ca`]), the framing ([`next_frame`]) and the receive-side body limit
/// ([`RecvBodyPolicy`]).
///
/// **Invariant:** every CA TCP connection this client opens to a CA 4.3 or
/// later peer is retired if the peer answers nothing within
/// `echo_idle_secs(conn_tmo) + ECHO_TIMEOUT_SECS`, and retiring it releases the
/// descriptor *then* — a circuit is never held open past its own verdict. An
/// older peer's probe is not awaited ([`ProbeFrame`]), as in C.
///
/// The second half needs its own owner, because a descriptor outlives the
/// watchdog's verdict until **both** halves are dropped, and the watchdog only
/// ends the reader:
///
/// * data circuit — [`close::store`]'s pumps' [`close::CircuitDeathGuard`] reports
///   whichever pump exits first, and `run_transport_manager` drops the
///   `ServerConnection`, whose `Drop` aborts the sibling task.
/// * name-service circuit — `search::serve_nameserver_circuit` *is* the
///   circuit's scope: both halves are its locals and the reconnect backoff is
///   in its caller, so returning releases them. Held inside that scope instead,
///   the send half survived the retirement by a full `EPICS_CA_CONN_TMO`.
///
/// It is inherited rather than opted into: [`split_circuit`] hands one back
/// with the two halves, so the reader of a dialled circuit cannot be obtained
/// without it. That is this port's shape of what C gets from `tcpiiu`'s
/// constructor — the name-server loop in `cac::cac` (`cac.cpp:250-282`,
/// `registerSearchDest` at `:268`) builds a name
/// server through `findOrCreateVirtCircuit` like any data circuit, so
/// `tcpRecvThread::connect` arms `recvDog.connectNotify` for it at
/// `tcpiiu.cpp:627` with no `isNameService()` branch anywhere in the watchdog
/// path. C's five `isNameService()` branches are all elsewhere: search-dest
/// wiring (`:452`, `:811`), the connect-failure retry cadence (`:637`, `:647`)
/// and the zero-channel shutdown (`:2023`).
///
/// Before this existed the name-service reader had no liveness rule at all — it
/// wrote `CA_PROTO_ECHO` on a hardcoded 60 s tick and never looked for the
/// reply, so a name server that accepted, kept reading and never answered was
/// held indefinitely.
pub(super) struct CircuitWatchdog {
    idle: Duration,
    echo: Duration,
    deadline: epics_base_rs::runtime::task::Instant,
    /// The one timer [`Self::due`] waits on, made at its first wait so it
    /// lives on the reader's runtime. Never later than `deadline`: a deadline
    /// moved earlier re-arms it, one moved later (every message) leaves it to
    /// fire early and be re-armed then, once per idle period.
    timer: Option<epics_base_rs::runtime::task::Sleep>,
    probe: Probe,
    /// C's timer armed/cancelled state, distinct from the circuit-level
    /// unresponsive flag that `read_loop` also drives from `write_loop`.
    armed: bool,
    /// libca `tcpRecvWatchdog::beaconAnomaly`: while set, healthy beacons do
    /// not refresh the deadline, so it expires on its own schedule. Set at
    /// birth, as in C (`tcpRecvWatchdog.cpp:37`): beacons are trusted only
    /// after the server's first message.
    #[cfg(ca_beacon_monitor)]
    beacon_anomaly: bool,
    /// Wall-clock anchor for suspend detection, refreshed per loop iteration.
    last_iteration_at: std::time::SystemTime,
    suspend_threshold: Duration,
}

impl CircuitWatchdog {
    /// Shortened probe window once a suspend wake is detected, so recovery is
    /// seconds rather than tens of seconds.
    const SUSPEND_PROBE_TIMEOUT: Duration = Duration::from_secs(1);

    pub(super) fn new(conn_tmo: Duration) -> Self {
        let idle = Duration::from_secs(echo_idle_secs(conn_tmo));
        Self {
            idle,
            echo: Duration::from_secs(ECHO_TIMEOUT_SECS),
            deadline: epics_base_rs::runtime::task::deadline_from_now(idle),
            timer: None,
            probe: Probe::Idle,
            armed: true,
            #[cfg(ca_beacon_monitor)]
            beacon_anomaly: true,
            last_iteration_at: std::time::SystemTime::now(),
            // 3× idle — large enough to ignore ordinary scheduling jitter,
            // small enough to fire on a real suspend of even a few minutes.
            suspend_threshold: idle.saturating_mul(3).max(Duration::from_secs(60)),
        }
    }

    /// The invariant's bound: the longest a peer may say nothing before this
    /// watchdog calls its circuit dead — `echo_idle_secs(conn_tmo)` of quiet, then
    /// `ECHO_TIMEOUT_SECS` for the probe to be answered. One home for the
    /// number, so a test asserting the bound cites what the code enforces.
    pub(super) fn retire_bound(conn_tmo: Duration) -> Duration {
        Duration::from_secs(echo_idle_secs(conn_tmo)) + Duration::from_secs(ECHO_TIMEOUT_SECS)
    }

    /// Completes when the deadline is reached. Meaningful only while
    /// [`Self::is_armed`]; dropped by a losing `select!` arm, it leaves the
    /// timer armed.
    pub(super) async fn due(&mut self) {
        let deadline = self.deadline;
        let timer = self
            .timer
            .get_or_insert_with(|| epics_base_rs::runtime::task::Sleep::until(deadline));
        loop {
            (&mut *timer).await;
            if self.deadline <= timer.deadline() {
                return;
            }
            timer.reset(self.deadline);
        }
    }

    fn set_deadline(&mut self, deadline: epics_base_rs::runtime::task::Instant) {
        self.deadline = deadline;
        if let Some(timer) = &mut self.timer
            && deadline < timer.deadline()
        {
            timer.reset(deadline);
        }
    }

    pub(super) fn is_armed(&self) -> bool {
        self.armed
    }

    /// The deadline while armed, `None` while cancelled — the timer state C
    /// `tcpRecvWatchdog::delay` reads.
    pub(super) fn expiry(&self) -> Option<epics_base_rs::runtime::task::Instant> {
        self.armed.then_some(self.deadline)
    }

    /// Refresh the suspend-detection anchor at the top of a loop iteration.
    pub(super) fn note_iteration(&mut self) {
        self.last_iteration_at = std::time::SystemTime::now();
    }

    fn restart(&mut self, delay: Duration) {
        self.armed = true;
        self.set_deadline(epics_base_rs::runtime::task::deadline_from_now(delay));
    }

    /// C `probeResponsePending = setEchoRequestPending()`.
    fn start_probe(&mut self, frame: ProbeFrame) {
        self.probe = match frame {
            ProbeFrame::Echo => Probe::Out,
            ProbeFrame::ReadSync => Probe::Idle,
        };
    }

    /// Bytes arrived from the peer — libca `messageArrivalNotify`
    /// (`tcpRecvWatchdog.cpp:119-129`). While a probe is out it does nothing:
    /// ending one is [`Self::probe_answered`]'s alone.
    pub(super) fn message_arrived(&mut self) {
        if self.probe != Probe::Idle {
            return;
        }
        #[cfg(ca_beacon_monitor)]
        {
            self.beacon_anomaly = false;
        }
        self.restart(self.idle);
    }

    /// The peer answered a probe — libca `probeResponseNotify`
    /// (`tcpRecvWatchdog.cpp:131-158`), which only the ECHO reply, or a
    /// pre-V4.3 server's READ_SYNC reply, reaches (`cac.cpp:73-87`, `:841-847`).
    pub(super) fn probe_answered(&mut self, frame: ProbeFrame) -> ProbeAnswer {
        match self.probe {
            Probe::Idle => ProbeAnswer::Unsolicited,
            Probe::TimedOut => {
                self.start_probe(frame);
                self.restart(self.echo);
                ProbeAnswer::Late
            }
            Probe::Out => {
                self.probe = Probe::Idle;
                // C calls `messageArrivalNotify` after dispatching the batch,
                // where it now finds no probe out; `read_loop` called it
                // before.
                self.message_arrived();
                ProbeAnswer::OnTime
            }
        }
    }

    /// libca `beaconAnomalyNotify`: sticky flag, deadline untouched.
    #[cfg(ca_beacon_monitor)]
    pub(super) fn beacon_anomaly(&mut self) {
        self.beacon_anomaly = true;
    }

    /// libca `beaconArrivalNotify`: refresh only when beacons are trusted and
    /// no probe is outstanding.
    #[cfg(ca_beacon_monitor)]
    pub(super) fn beacon_arrived(&mut self) {
        if !self.beacon_anomaly && self.probe == Probe::Idle {
            self.set_deadline(epics_base_rs::runtime::task::deadline_from_now(self.idle));
        }
    }

    /// C `recvDog.cancel()` as `unresponsiveCircuitNotify` does it on the
    /// responsive → unresponsive transition (`tcpiiu.cpp:917`). A probe's
    /// answer re-arms it.
    pub(super) fn cancel(&mut self) {
        self.armed = false;
    }

    /// A send stalled for `EPICS_CA_CONN_TMO` — C
    /// `tcpRecvWatchdog::sendTimeoutNotify` (`tcpRecvWatchdog.cpp:200-214`).
    /// With no probe out, start one and put the deadline on the echo window;
    /// returns whether it did, i.e. whether the caller owes the probe.
    pub(super) fn send_timeout(&mut self, frame: ProbeFrame) -> bool {
        if self.probe != Probe::Idle {
            return false;
        }
        self.start_probe(frame);
        self.restart(self.echo);
        true
    }

    /// The peer took bytes the send side had been blocked on — C
    /// `tcpRecvWatchdog::sendBacklogProgressNotify` (`tcpRecvWatchdog.cpp:
    /// 174-188`). A probe still queued behind that backlog has not been sent,
    /// so its window restarts; a dead peer is the send watchdog's to find.
    pub(super) fn send_backlog_progress(&mut self) {
        if self.probe != Probe::Idle {
            self.restart(self.echo);
        }
    }

    /// The deadline fired. Advances the state machine and says what the peer's
    /// silence now means; `frame` is the probe it would send.
    pub(super) fn expired(&mut self, frame: ProbeFrame) -> WatchdogExpiry {
        let wall_skip = std::time::SystemTime::now()
            .duration_since(self.last_iteration_at)
            .unwrap_or(Duration::ZERO);
        if self.probe != Probe::Idle {
            self.probe = Probe::TimedOut;
            self.armed = false;
            return WatchdogExpiry::Unresponsive;
        }
        self.start_probe(frame);
        let suspend_wake = wall_skip >= self.suspend_threshold;
        let probe = if suspend_wake {
            Self::SUSPEND_PROBE_TIMEOUT
        } else {
            self.echo
        };
        self.set_deadline(epics_base_rs::runtime::task::deadline_from_now(probe));
        WatchdogExpiry::SendEcho {
            suspend_wake,
            wall_skip,
        }
    }
}

// ---------------------------------------------------------------------------
// The CA client's one TCP framing path
// ---------------------------------------------------------------------------

/// Why [`next_frame`] refuses the bytes at the head of a receive buffer.
///
/// Both variants mean the same thing to a caller — C
/// `tcpiiu.cpp::processIncoming:1197-1202` closes the circuit — and the
/// `Display` text is what each caller logs, so the two loops report the same
/// two failures in the same two words.
pub(super) enum FrameError {
    /// The header bytes are all present and the parser still rejected them.
    Header(epics_base_rs::error::CaError),
    /// `m_postsize & 0x7 != 0`. The wire spec requires an 8-byte-aligned
    /// payload; silently rounding up (an earlier `align8`) lets a hostile peer
    /// slide the framer into the middle of the next message.
    MisalignedPayload(usize),
    /// A `CA_PROTO_ERROR` body too short to hold the request header it
    /// claims to echo — C `cac::exceptionRespAction` (`cac.cpp:1084`,
    /// `:1102`). See [`EchoedRequest::parse`].
    ShortErrorEcho(usize),
}

impl std::fmt::Display for FrameError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Header(e) => write!(f, "malformed TCP header ({e})"),
            Self::MisalignedPayload(n) => write!(f, "misaligned payload (postsize={n})"),
            Self::ShortErrorEcho(n) => {
                write!(
                    f,
                    "CA_PROTO_ERROR truncates its echoed request (postsize={n})"
                )
            }
        }
    }
}

/// What the bytes at the head of a CA receive buffer are.
pub(super) enum Frame {
    /// A header was parsed. `hdr_size + body_len` is the message's total
    /// length on the wire — **the body may not have arrived yet**. What to do
    /// about that is the caller's business — but the size rule the caller
    /// applies is not per-circuit: both circuits run [`RecvBodyPolicy`], C's
    /// over-`EPICS_CA_MAX_ARRAY_BYTES` ignore-and-drain
    /// (`tcpiiu.cpp:1269-1283`), because C runs `processIncoming` on a
    /// name-service `tcpiiu` exactly as on a data one.
    Header {
        hdr: CaHeader,
        hdr_size: usize,
        body_len: usize,
        /// `hdr_size + body_len`, formed in `u64`: a body of `0xFFFFFFE8`
        /// bytes or more wraps the sum where `usize` is 32 bits.
        len: u64,
    },
    /// Not enough bytes to decide yet — read more, keep what is here.
    Incomplete,
    /// Definitively malformed. C closes the circuit; so do both callers.
    Malformed(FrameError),
}

/// **The CA client's one TCP framing step**, shared by the upstream circuit's
/// [`read_loop`] and the `EPICS_CA_NAME_SERVERS` circuit's reader
/// (`client/search.rs::run_nameserver_connection`).
///
/// The name-service circuit used to carry its own ~100-line copy of these
/// rules, which is the shape named by "one seam, two callers, not two seams
/// and three framing loops". The dial became one seam in `aa91860b`
/// ([`dial_ca`]); this is the framing half. The two copies had already drifted
/// apart once — the misaligned-postsize close and the partial-extended-header
/// wait were fixed twice, separately — which is the cost this function
/// removes.
///
/// It answers **only** the header-level question, deliberately: how many bytes
/// this message occupies and whether the peer is still speaking CA. Body
/// policy (the receive-side size limit, the drain-across-reads) stays with the
/// loop that owns the receive buffer, because that policy is genuinely
/// per-circuit — see [`Frame::Header`].
pub(super) fn next_frame(buf: &[u8]) -> Frame {
    if buf.len() < CaHeader::SIZE {
        return Frame::Incomplete;
    }
    // C `tcpiiu.cpp::processIncoming` distinguishes a *partial* extended
    // header (await more bytes) from a *definitively malformed* one (close).
    // Extended form is `m_postsize == 0xffff` alone (`tcpiiu.cpp:1168`), and
    // it demands 24 header bytes rather than 16; fewer than that present is
    // the one legitimate "await more" case beyond a short base header.
    let base_post = u16::from_be_bytes([buf[2], buf[3]]);
    if base_post == 0xFFFF && buf.len() < CaHeader::SIZE + 8 {
        return Frame::Incomplete;
    }
    let (hdr, hdr_size) = match CaHeader::from_bytes_extended(buf) {
        Ok(v) => v,
        // `from_bytes_extended` rejects exactly two inputs — under 16 bytes,
        // and `0xFFFF` with under 24 — and both are excluded above, so this
        // arm is unreachable today. It is C's close rather than an
        // `unreachable!` on purpose: a parser that later grows a rejection
        // must reach the peer-is-malformed path, not panic the circuit's task.
        Err(e) => return Frame::Malformed(FrameError::Header(e)),
    };
    let body_len = hdr.actual_postsize();
    if body_len & 0x7 != 0 {
        return Frame::Malformed(FrameError::MisalignedPayload(body_len));
    }
    Frame::Header {
        hdr,
        hdr_size,
        body_len,
        len: hdr_size as u64 + body_len as u64,
    }
}

/// The request header a `CA_PROTO_ERROR` carries back, as C reads it in
/// `cac::exceptionRespAction` (`cac.cpp:1079-1105`).
///
/// Existence is the guarantee. A value of this type can only come from a body
/// long enough to hold every field it exposes, so the arm that consumes one
/// has no "was there enough body" question left to ask — and cannot answer it
/// the way the port did, by carrying on with `None` for each field and
/// leaving the request that failed pending until its own timeout.
pub(super) struct EchoedRequest {
    /// The command that failed. C dispatches the exception on it through
    /// `tcpExcepJumpTableCAC`.
    pub(super) cmmd: u16,
    pub(super) data_type: u16,
    /// Element count, from the annex when the echo is in extended form.
    pub(super) count: u32,
    /// The echoed `m_available`: the ioid, subscription id, or cid the
    /// request's issuer stamped, which is how the failing operation is found
    /// again.
    pub(super) available: u32,
    /// Where the diagnostic string starts within the `CA_PROTO_ERROR` body.
    pub(super) diagnostic_at: usize,
}

impl EchoedRequest {
    /// `None` at exactly the two points C `return false`s: a body shorter
    /// than the 16-byte header echo (`cac.cpp:1082-1086`), and a body whose
    /// echo carries the extended marker without the 8-byte annex behind it
    /// (`cac.cpp:1095-1101`). Both reach `initiateAbortShutdown` through
    /// `processIncoming` (`tcpiiu.cpp:515-525`), so neither is survivable.
    pub(super) fn parse(body: &[u8]) -> Option<Self> {
        let head = body.get(..CaHeader::SIZE)?;
        let cmmd = u16::from_be_bytes([head[0], head[1]]);
        let data_type = u16::from_be_bytes([head[4], head[5]]);
        let available = u32::from_be_bytes([head[12], head[13], head[14], head[15]]);
        if u16::from_be_bytes([head[2], head[3]]) == 0xFFFF {
            let annex = body.get(CaHeader::SIZE..CaHeader::SIZE + EXTENDED_EXTRA)?;
            return Some(Self {
                cmmd,
                data_type,
                count: u32::from_be_bytes([annex[4], annex[5], annex[6], annex[7]]),
                available,
                diagnostic_at: CaHeader::SIZE + EXTENDED_EXTRA,
            });
        }
        Some(Self {
            cmmd,
            data_type,
            count: u32::from(u16::from_be_bytes([head[6], head[7]])),
            available,
            diagnostic_at: CaHeader::SIZE,
        })
    }
}

/// **The CA client's one receive-side body limit**, shared by the upstream
/// circuit's [`read_loop`] and the `EPICS_CA_NAME_SERVERS` circuit's reader
/// (`client/search.rs::run_nameserver_connection`) — the body-policy half of
/// the seam whose framing half is [`next_frame`].
///
/// C `tcpiiu::processIncoming`'s limit and its ignore-don't-close policy
/// (`tcpiiu.cpp:1207-1283`) apply to *every* `tcpiiu`, and a name-service
/// circuit is a `tcpiiu` (`isNameService()`), so C runs one rule on both.
/// `None` — the C default (`EPICS_CA_AUTO_ARRAY_BYTES=YES`) — means the
/// circuit accepts any payload the server announces; an operator who turns it
/// off gets a limit, and over-limit responses are dropped one-by-one with a
/// single log line per circuit. Neither case ever closes the circuit.
///
/// Pre-fix the name-service reader carried no limit at all: with
/// `EPICS_CA_AUTO_ARRAY_BYTES=NO` the data circuit refused and drained an
/// over-limit body while the name-server circuit buffered whatever a header
/// announced — up to 4 GiB from one 24-byte extended header — which is
/// exactly the "two copies drift" failure the framing seam exists to prevent.
pub(super) struct RecvBodyPolicy {
    limit: Option<usize>,
    /// The longest message a receive buffer can hold: an allocation stops at
    /// `isize::MAX` bytes.
    hold_max: usize,
    /// C `tcpiiu.cpp:1276-1282` drains an ignored oversize body across reads
    /// with `recvQue.removeBytes` and returns to await the rest. This is that
    /// counter: while it is non-zero every byte received belongs to a message
    /// already refused, so it is consumed before framing resumes.
    bytes_to_drain: u64,
    oversize_logged: bool,
    /// The most bytes the receive buffer has held at once.
    earned: usize,
}

impl RecvBodyPolicy {
    pub(super) fn new() -> Self {
        Self::with_limit(crate::protocol::max_recv_body_bytes())
    }

    /// Test seam: the boundary table below injects a limit instead of
    /// mutating the process environment under a parallel test runner.
    fn with_limit(limit: Option<usize>) -> Self {
        Self {
            limit,
            hold_max: isize::MAX as usize,
            bytes_to_drain: 0,
            oversize_logged: false,
            earned: 0,
        }
    }

    /// First step of every receive iteration, with the `present` bytes the
    /// receive buffer holds after the read: they arrived, which earns room
    /// ([`Self::make_room`]). Returns how many of them at its head are still
    /// owed to an already-refused message. The caller drops them, then reads
    /// again instead of framing while [`Self::draining`].
    pub(super) fn arrived(&mut self, present: usize) -> usize {
        self.earned = self.earned.max(present);
        let take = usize::try_from(self.bytes_to_drain).map_or(present, |owed| owed.min(present));
        self.bytes_to_drain -= take as u64;
        take
    }

    /// Whether the refused message has bytes outstanding beyond this read.
    pub(super) fn draining(&self) -> bool {
        self.bytes_to_drain > 0
    }

    /// The length of a message of `len` bytes announcing `body_len` payload
    /// bytes, or `None` when it is refused: over the operator's limit, or
    /// longer than any receive buffer holds, the message C ignores when it
    /// cannot allocate the body's cache (`tcpiiu.cpp:1246-1249`). The first
    /// refusal on a circuit logs C's line (`tcpiiu.cpp:1248`, `:1271`); the
    /// rest are silent so a misbehaving server cannot flood the log.
    pub(super) fn admit(&mut self, peer: SocketAddr, body_len: usize, len: u64) -> Option<usize> {
        let Some(len) = usize::try_from(len)
            .ok()
            .filter(|&len| len <= self.hold_max)
        else {
            self.log_no_body_cache(peer);
            return None;
        };
        if self.limit.is_some_and(|limit| body_len > limit) {
            self.log_refusal(|| {
                format!(
                    "CA: {peer}: response with payload size={body_len} \
                     > EPICS_CA_MAX_ARRAY_BYTES ignored"
                )
            });
            return None;
        }
        Some(len)
    }

    /// Room in `buf` for the next read, the message at its head still lacking
    /// `awaiting` bytes, `0` while none is admitted: `READ_ROOM`, and as much
    /// of that message's rest as bytes that arrived have earned, never what
    /// its header announces, so a 2 GiB announcement costs what its sender
    /// sent. The circuit keeps what it earned, so a body after a large one
    /// gets its rest in one step, not a doubling per read. The `READ_ROOM`
    /// past the body's end takes the next header into the same buffer, which
    /// is then reclaimed for that header's body once the body before it is
    /// released, instead of allocated again. The room is allocated at its size
    /// and fallibly: `BytesMut::reserve` doubles, which on 32-bit passes
    /// `isize::MAX` for a 1-2 GiB message, and aborts when the allocation
    /// fails. A message the allocator cannot hold is ignored as C
    /// ignores one whose body cache it cannot allocate (`tcpiiu.cpp:1246-1249`):
    /// its bytes held dropped, the rest drained.
    ///
    /// `false` when not even `READ_ROOM` can be had: the caller ends the
    /// circuit, as C's receive thread does when it cannot allocate a receive
    /// buffer (`tcpiiu.cpp:580-586`).
    pub(super) fn make_room(
        &mut self,
        peer: SocketAddr,
        buf: &mut BytesMut,
        awaiting: &mut usize,
    ) -> bool {
        let additional = READ_ROOM + (*awaiting).min(buf.len().max(self.earned));
        if buf.try_reclaim(additional) || regrow(buf, additional) {
            return true;
        }
        if *awaiting > 0 {
            self.log_no_body_cache(peer);
            self.bytes_to_drain = *awaiting as u64;
            *awaiting = 0;
            if regrow(buf, READ_ROOM) {
                return true;
            }
        }
        epics_libcom_rs::stderr_println!(
            "CA: {peer}: client library tcp receive thread terminating \
             due to no space in pool"
        );
        false
    }

    fn log_no_body_cache(&mut self, peer: SocketAddr) {
        self.log_refusal(|| {
            format!(
                "CA: {peer}: not enough memory for message body cache \
                 (ignoring response message)"
            )
        });
    }

    fn log_refusal(&mut self, line: impl FnOnce() -> String) {
        if !self.oversize_logged {
            epics_libcom_rs::stderr_println!("{}", line());
            self.oversize_logged = true;
        }
    }

    /// Consume a refused message of `len` bytes from the `present` bytes at
    /// the head of the receive buffer, owing the rest to the reads that
    /// follow (C keeps `curDataBytes` and returns to await more); returns how
    /// many of `present` it took.
    pub(super) fn refuse(&mut self, len: u64, present: usize) -> usize {
        match usize::try_from(len) {
            Ok(len) if len <= present => len,
            _ => {
                self.bytes_to_drain = len - present as u64;
                present
            }
        }
    }
}

/// **The CA client's one TCP dial**, and the one place a circuit's socket
/// options are set.
///
/// Two implementations, selected at compile time and never at runtime:
///
/// * `tokio_backend` — `tokio::net::TcpStream`, the reactor-driven socket this
///   client has always used;
/// * `exec_backend` or `--cfg ca_blocking_client` —
///   `runtime::blocking_io`'s two pump threads over one `Arc<TcpStream>`
///   (never `try_clone`: `fcntl(F_DUPFD_CLOEXEC)` has no case in the RTEMS 6
///   kernel and returns `EINVAL`; the older "`F_DUPFD` fails `ENXIO` on any
///   libbsd socket" half is withdrawn, see [`crate::server::blocking`]).
///
/// The arm is chosen by the *backend*, not by the target. `exec_backend` is
/// `epics_embedded_target` (`target_os = "rtems"`) **or**
/// `EPICS_RS_BUILD_EXEC_BACKEND=thread` (`build.rs`), and what both share is
/// that a future started through `runtime::task::spawn` runs with no tokio
/// reactor entered — on RTEMS because there is none and `tokio::net` does
/// not compile for that triple, on a host exec-model build
/// because the future lands on a callback-pool worker the runtime was never
/// entered on. A `tokio::net::TcpStream::connect` there panics ("there is no
/// reactor running") even though the process has a runtime elsewhere. Gating
/// this seam on `target_os = "rtems"` named the target where the fact it needs
/// is the backend, which is why `realtime-ca-ioc` still panicked on its first
/// dial after the UDP seam was fixed.
///
/// Both return the OS receive-queue probe alongside the circuit, because the
/// fd it reads has to be captured *before* the socket is split or wrapped —
/// making that one step is what stops a caller from forgetting it and
/// silently disabling libca's flow control (`fd_recv_queue_probe`).
///
/// On failure the reason is logged and its class returned: the search engine
/// retries the address on its own cadence, which is what C's
/// `disconnectNotify` + `break` leaves to the same layer.
#[cfg(not(any(exec_backend, ca_blocking_client)))]
pub(super) async fn dial_ca(
    server_addr: SocketAddr,
    _conn_tmo: Duration,
) -> Result<(CaCircuit, OsRecvQueueProbe), DialError> {
    // No application-level connect deadline. C `tcpRecvThread::connect`
    // (`tcpiiu.cpp:606-661`) issues a *blocking* `::connect()` and lets the
    // OS TCP stack bound it — on Linux that is tcp_syn_retries, ~130 s of
    // exponentially backed-off SYNs. A hardcoded 5 s cap here made every
    // server whose handshake takes longer than that (SYN-lossy path,
    // congested WAN link) permanently unreachable from the port while a C
    // client on the same wire connects fine.
    let stream = match epics_base_rs::runtime::socket::tcp_connect_tokio(server_addr).await {
        Ok(s) => s,
        Err(e) => {
            let (failure, e) = blame_connect(e);
            tracing::warn!(server = %server_addr, error = %e, "TCP connect failed");
            return Err(failure);
        }
    };
    let _ = stream.set_nodelay(true);
    set_circuit_keepalive(&stream);
    let probe = recv_queue_probe_for(&stream);
    Ok((stream, probe))
}

/// See the hosted definition.
#[cfg(any(exec_backend, ca_blocking_client))]
pub(super) async fn dial_ca(
    server_addr: SocketAddr,
    conn_tmo: Duration,
) -> Result<(CaCircuit, OsRecvQueueProbe), DialError> {
    dial_blocking(server_addr, conn_tmo).await
}

/// Whose failure a dial that left no circuit was, which decides whether the
/// server is penalised.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum DialError {
    /// The server refused or never answered the connect, or failed TLS.
    Server,
    /// This process could not dial: no readiness poller, no thread for the
    /// connect or the circuit's pumps, its own TLS setup, or a panic.
    Local,
}

/// The blocking dial: connect, set the options, start the two pumps.
///
/// The connect is C's: **no application-level deadline**
/// (`tcpiiu.cpp:606-661`), the property
/// `connect_deadline_tests::tcp_connect_has_no_application_level_deadline`
/// pins for both transports, so the OS ends an unanswered one — libbsd's
/// `TCPTV_KEEP_INIT` (`75 * hz`, measured at 75 s) on the RTEMS target,
/// `tcp_syn_retries` (~130 s) on a Linux host. libca waits it out on the
/// circuit's own `CAC-TCP-recv` thread (`tcpiiu.cpp:677`), so a server that
/// never answers holds nothing another circuit's connect needs;
/// [`connect_circuit`] keeps that.
#[cfg(any(exec_backend, ca_blocking_client))]
async fn dial_blocking(
    server_addr: SocketAddr,
    conn_tmo: Duration,
) -> Result<(CaCircuit, OsRecvQueueProbe), DialError> {
    use epics_base_rs::runtime::blocking_io::{PumpConfig, SendStallOwner, drive_socket_blocking};

    #[cfg(feature = "bringup-probes")]
    let attempt = CA_DIAL_ATTEMPTS.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1;
    // BRING-UP PROBE: how long one dial takes, reported at submit and
    // at resolve so a console reader can pair them.
    //
    // Through `tracing`, not a print. The feature is a whole-crate switch but
    // the probe has one audience — the IOC console, where `realtime-ca-ioc`
    // installs `runtime::log::install_console_subscriber` and INFO reaches the
    // serial line. The same build also produces `caget-rs`, whose stdout is a
    // value a script parses and whose stderr is asserted byte for byte against
    // libca; a raw print put the probe into both. An event with no subscriber
    // is discarded at the macro, so the tools are silent by construction
    // rather than by a second cfg.
    #[cfg(feature = "bringup-probes")]
    let submitted = std::time::Instant::now();
    #[cfg(feature = "bringup-probes")]
    tracing::info!("DIALPROBE submit n={attempt} target={server_addr}");
    let dialed = connect_circuit(server_addr).await;
    #[cfg(feature = "bringup-probes")]
    {
        let outcome = match &dialed {
            Ok(_) => "connected".to_string(),
            Err((_, e)) => format!("error:{e}"),
        };
        tracing::info!(
            "DIALPROBE resolve n={attempt} target={server_addr} \
             elapsed_ms={} outcome={outcome}",
            submitted.elapsed().as_millis()
        );
    }
    let stream = match dialed {
        Ok(s) => s,
        Err((failure, e)) => {
            tracing::warn!(server = %server_addr, error = %e, ?failure, "TCP connect failed");
            return Err(failure);
        }
    };
    set_circuit_keepalive(&stream);
    let probe = recv_queue_probe_for(&stream);
    // `read_timeout` keeps `PumpConfig`'s effectively-infinite default. The
    // reader pump ends the connection when its `SO_RCVTIMEO` expires, so any
    // finite value here is an idle-disconnect bound — and an idle CA circuit is
    // *supposed* to be silent: `read_loop` sends CA_PROTO_ECHO after
    // `EPICS_CA_CONN_TMO` of quiet and only its echo watchdog
    // (`ECHO_TIMEOUT_SECS`) is entitled to call the circuit dead. The send
    // side is the same: a stalled send is `send_on_circuit`'s to judge, which
    // marks the circuit unresponsive and probes without closing it, as C's
    // `tcpSendWatchdog::expire` does. `send_timeout` bounds only the drain
    // of a writer the circuit shuts down.
    let (reader, writer) = match drive_socket_blocking(
        &CA_CIRCUIT_POOL,
        stream,
        &server_addr.to_string(),
        &PumpConfig {
            send_timeout: conn_tmo,
            stall_owner: SendStallOwner::Caller,
            // One read is one of C's receive buffers, the unit `read_loop`
            // counts toward flow control.
            chunk_size: READ_ROOM,
            ..PumpConfig::default()
        },
    ) {
        Ok(halves) => halves,
        Err(e) => {
            tracing::warn!(server = %server_addr, error = %e, "circuit pump threads failed to start");
            return Err(DialError::Local);
        }
    };
    Ok((PumpedCircuit { reader, writer }, probe))
}

/// [`dial_blocking`]'s connect, on [`ca_poller`]: no thread waits on it, so
/// any number of servers that never answer hold nothing another dial needs,
/// and dropping it closes the socket.
///
/// Only the connect's own failure is the server's; a poller that is down or
/// refuses the socket, or a socket this process cannot open, is its own.
#[cfg(all(any(exec_backend, ca_blocking_client), unix))]
async fn connect_circuit(
    server_addr: SocketAddr,
) -> Result<std::net::TcpStream, (DialError, std::io::Error)> {
    let poller = ca_poller().await.map_err(|e| (DialError::Local, e))?;
    let stream = poller.connect(server_addr).await.map_err(blame_connect)?;
    stream.detach().await.map_err(|e| (DialError::Local, e))
}

/// Whose failure a connect that did not connect was, as
/// [`ConnectError`](epics_base_rs::runtime::socket::ConnectError) decides.
fn blame_connect(
    failed: epics_base_rs::runtime::socket::ConnectError,
) -> (DialError, std::io::Error) {
    use epics_base_rs::runtime::socket::ConnectError;
    match failed {
        ConnectError::Local(e) => (DialError::Local, e),
        ConnectError::Remote(e) => (DialError::Server, e),
    }
}

/// [`dial_blocking`]'s connect where there is no readiness poller: a blocking
/// `::connect()` on a [`CA_DIAL_POOL`] worker, so the caller's executor
/// worker is not held for the OS ladder. A worker stays with an unanswered
/// server until the OS gives up, so `MAX_DIAL_WORKERS` of them queue every
/// further dial.
#[cfg(all(any(exec_backend, ca_blocking_client), not(unix)))]
async fn connect_circuit(
    server_addr: SocketAddr,
) -> Result<std::net::TcpStream, (DialError, std::io::Error)> {
    let dialed = CA_DIAL_POOL.dial(server_addr).map_err(|e| {
        (
            DialError::Local,
            std::io::Error::new(
                e.kind(),
                format!("cannot start the circuit dial thread: {e}"),
            ),
        )
    })?;
    // A worker that ends without sending panicked; the search engine
    // re-offers the address.
    match dialed.await {
        Ok(connected) => connected.map_err(blame_connect),
        Err(_) => Err((
            DialError::Local,
            std::io::Error::other("the circuit dial thread ended without a result"),
        )),
    }
}

/// Capture the OS receive-queue probe for a socket that is about to be split.
///
/// C `tcpiiu::bytesArePendingInOS()` is an ioctl on the circuit's socket. The
/// fd has to be taken while the whole socket is still in hand — the reader
/// half handed to `read_loop` keeps it open for exactly as long as the probe
/// can be called.
#[cfg(unix)]
fn recv_queue_probe_for<S: std::os::fd::AsRawFd>(sock: &S) -> OsRecvQueueProbe {
    fd_recv_queue_probe(sock.as_raw_fd())
}

/// See the unix definition; no `FIONREAD` equivalent is wired up elsewhere.
#[cfg(not(unix))]
fn recv_queue_probe_for<S>(_sock: &S) -> OsRecvQueueProbe {
    fd_recv_queue_probe(0)
}

/// `EPICS_CA_CONN_TMO` — C's `cac::connectionTimeout()`, default 30 s.
///
/// One knob, two uses, exactly as in C: it is the idle interval after
/// which a circuit sends CA_PROTO_ECHO, and it is the retry cadence a
/// name-service circuit waits out after a failed connect
/// (`tcpiiu.cpp:653-657`). Not a connect *deadline* — C's `::connect()`
/// blocks under the OS timeout, and nothing caps it.
///
/// C `cac.cpp:188-194` parses CONN_TMO as `double`. At R7.0.10 it
/// falls back to the default (30 s) only when the fetch itself fails;
/// the `<= 0.0` and non-finite arms are `a8180003e`, after the tag,
/// and they are what this port matches. Pre-fix Rust used
/// `.max(1.0) as u64` which (a) rounded
/// any positive sub-second value up to 1 s (`0.5` → 1) instead of
/// honouring it verbatim, (b) truncated fractional seconds via
/// `as u64` (`15.9` → 15), and (c) clamped explicit `0` to 1 s
/// instead of falling back to the default. Match C: keep as
/// `Duration` with full sub-second precision; only `parse error`
/// or `value <= 0.0` falls back to the default.
///
/// Parsing is C's `envGetDoubleConfigParam` → `epicsScanDouble`
/// (`crate::estdlib`), so `0x10` is 16 s and `1e400` is an ERANGE
/// failure, and the conversion is the saturating one — a huge finite
/// value is `FAR_FUTURE`, not a panic.
///
/// Resolved once per client, by `CaClient::new_with_config`, which hands it
/// to both engines (`run_transport_manager`, `search::run_search_engine`) and
/// through them to every circuit as `conn_tmo` — C's `cac::cac` reads it into
/// the context's `connTMO` (`cac.cpp:188-194`), and its circuits read that.
pub(crate) fn resolve_connection_timeout() -> Duration {
    use epics_base_rs::runtime::env_table::EPICS_CA_CONN_TMO;
    // C `CA_CONN_VERIFY_PERIOD` (`cac.cpp:190`) is a hand-copy of the table's
    // "30.0"; here the number has one home.
    let default_secs: f64 = EPICS_CA_CONN_TMO
        .default_str()
        .parse()
        .expect("EPICS_CA_CONN_TMO's compiled default is a number");
    // Unset resolves to the compiled default string and parses, silently — so
    // only a set-but-bad value reaches the refusal.
    //
    // C `cac::cac` (`cac.cpp:189-195`, since `a8180003e`) refuses a failed
    // fetch, a non-finite and a non-positive period alike, with the same two
    // lines on top of whatever `envGetDoubleConfigParam` printed. Before it, C
    // stored a non-positive period and its connection watchdog fired on every
    // check: the compiled `camonitor` wrote 177_182 stderr lines in 3 s with
    // `=-5`. A huge finite period such as `1e300` is accepted, as in C; C's
    // epicsTimer wraps it in `epicsTimeAddSeconds` and fires the watchdog at
    // once, while Rust saturates it to `FAR_FUTURE` and waits.
    match EPICS_CA_CONN_TMO.double() {
        Ok(secs) if secs > 0.0 && secs.is_finite() => crate::estdlib::duration_from_secs(secs),
        _ => {
            epics_libcom_rs::stderr_println!(
                "EPICS \"EPICS_CA_CONN_TMO\" was not a positive real number"
            );
            epics_libcom_rs::stderr_println!(
                "Defaulting \"EPICS_CA_CONN_TMO\" = {:.6}",
                CFloat(default_secs)
            );
            crate::estdlib::duration_from_secs(default_secs)
        }
    }
}
/// The receive watchdog's idle period: `conn_tmo` in whole seconds, floored
/// at 1 s.
fn echo_idle_secs(conn_tmo: Duration) -> u64 {
    conn_tmo.as_secs().max(1)
}

/// The `conn_tmo` a test's circuits run on unless the test shrinks it.
#[cfg(test)]
pub(super) const TEST_CONN_TMO: Duration = Duration::from_secs(30);

/// Cap on the client-side TLS handshake, `EPICS_CA_TLS_HANDSHAKE_TMO`
/// (port-specific; libca has no TLS). Floored at 1 s, default 10 s.
///
/// Resolved once per client, with [`resolve_connection_timeout`].
#[cfg(feature = "experimental-rust-tls")]
pub(crate) fn resolve_tls_handshake_timeout() -> Duration {
    crate::estdlib::env_double("EPICS_CA_TLS_HANDSHAKE_TMO")
        .ok()
        .map(|v| crate::estdlib::duration_from_secs(v.max(1.0)))
        .unwrap_or(Duration::from_secs(10))
}

struct ServerConnection {
    writer: DirectServerWriter,
    /// Beacon-arrival notices into `read_loop`'s watchdog inbox.
    /// `BeaconArrival` = healthy beacon (refresh idle watchdog deadline);
    /// `BeaconAnomaly` = anomaly classified by `beacon_monitor` (set the
    /// in-loop flag so subsequent healthy beacons don't refresh the
    /// deadline either, causing the watchdog to expire on schedule and
    /// probe the circuit then). Mirrors libca's `tcpRecvWatchdog` model —
    /// see `TransportCommand::BeaconArrivalNotify` for full rationale.
    #[cfg(ca_beacon_monitor)]
    beacon_arrival_tx: mpsc::UnboundedSender<WatchdogNotice>,
    // Spawned via `runtime::task::spawn`, so typed as the seam handle.
    // Byte-identical to `tokio::task::JoinHandle` under the hosted default;
    // the executor's `JoinFuture` under `exec_backend`.
    _read_task: epics_base_rs::runtime::task::TaskHandle<()>,
    _write_task: epics_base_rs::runtime::task::TaskHandle<()>,
    /// The entry's share of the circuit's close: held until the circuit
    /// leaves the map, so no close is reported while it can still be found.
    close: std::sync::Arc<close::Report>,
}

/// Hard-stop on drop: abort both the per-server read and write tasks.
/// Without this, every code path that drops a `ServerConnection` (the
/// [`close::retire`] of a dead or stalled circuit, [`close::finish`] of an
/// unresponsive one, the drop of [`close::Circuits`] as the runtime ends)
/// would detach the inner JoinHandles, leaving the per-server read/write
/// tasks running until process exit. The `read_task` holds a clone of the
/// circuit's writer, so detaching it keeps the writer alive too.
impl Drop for ServerConnection {
    fn drop(&mut self) {
        self._read_task.abort();
        self._write_task.abort();
    }
}

/// A circuit [`connect_server`] dialed, its pumps not yet running: only
/// [`close::store`] runs them, as it stores the circuit.
struct DialedCircuit {
    writer: DirectServerWriter,
    #[cfg(ca_beacon_monitor)]
    beacon_arrival_tx: mpsc::UnboundedSender<WatchdogNotice>,
    close: std::sync::Arc<close::Report>,
    pumps: close::Pumps,
}

/// A dead pump's circuit: its key, and the circuit itself, since the key may
/// have passed to a newer circuit by the time the manager reads the report.
type DeadCircuit = (CircuitKey, std::sync::Arc<CircuitIo>);

/// The close owner of every circuit the transport manager dials: only this
/// module can make a [`TransportEvent::TcpClosed`], as the field of
/// [`close::Owner`] is private to it. A pump, however it ends, only reports
/// through its [`close::CircuitDeathGuard`], and only this module decides
/// whether a circuit's end is a close ([`close::Report`]).
pub(super) mod close {
    use super::{
        CircuitIo, CircuitKey, DeadCircuit, DialError, DialedCircuit, ServerConnection,
        TransportEvent, mpsc, rides,
    };
    use epics_base_rs::runtime::background::facility::{contain, contain_future};
    use epics_base_rs::runtime::task::{Reactor, TaskHandle};
    use std::collections::HashMap;
    use std::sync::Arc;

    /// The transport manager's circuits by key. The map is private here, so
    /// only [`store`] puts a circuit in and only [`retire`] takes one out.
    pub(super) struct Circuits(HashMap<CircuitKey, ServerConnection>);

    impl Circuits {
        pub(super) fn new() -> Self {
            Circuits(HashMap::new())
        }

        pub(super) fn get(&self, key: &CircuitKey) -> Option<&ServerConnection> {
            self.0.get(key)
        }

        #[cfg(ca_beacon_monitor)]
        pub(super) fn iter(&self) -> impl Iterator<Item = (&CircuitKey, &ServerConnection)> {
            self.0.iter()
        }
    }

    /// The table goes whole only as its client's runtime is torn down, which
    /// abandons its circuits: C `ca_context_destroy` detaches every channel before
    /// any circuit goes (`cac.cpp:293-311`), so the disconnect it raises
    /// for a circuit still carrying channels (`cac.cpp:1236-1240`) never
    /// fires then.
    impl Drop for Circuits {
        fn drop(&mut self) {
            for conn in self.0.values() {
                conn.close.end(End::Abandoned);
            }
        }
    }

    impl std::ops::Index<&CircuitKey> for Circuits {
        type Output = ServerConnection;

        fn index(&self, key: &CircuitKey) -> &ServerConnection {
            &self.0[key]
        }
    }

    /// A closed circuit, as its close owner hands it on: only this module
    /// makes one, and it fails the circuit's IO as it goes, whether the
    /// coordinator read it or not.
    pub(crate) struct Owner(Arc<CircuitIo>);

    impl Owner {
        pub(crate) fn io(&self) -> &Arc<CircuitIo> {
            &self.0
        }
    }

    impl Drop for Owner {
        fn drop(&mut self) {
            self.0.close(crate::client::types::FencePoint::none());
        }
    }

    #[cfg(test)]
    impl Owner {
        /// For a coordinator test standing in for the transport.
        pub(crate) fn forged(io: Arc<CircuitIo>) -> Self {
            Owner(io)
        }
    }

    /// How a circuit ended; the first end it reaches is the one it keeps.
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum End {
        Live,
        /// The server, the socket or the dial ended it: a pump returned or
        /// panicked, the manager retired it, or the server failed the dial.
        Closed,
        /// This process could not build it ([`DialError::Local`]). It closes
        /// as `Closed` does, and its channels wait for the disconnect
        /// governor: libca has no retry for this at all, the channel it
        /// found left in no search list (`cac.cpp:647-660`).
        NotBuilt,
        /// Its client let go of it while it was live: a pump cancelled, or
        /// the circuit table dropped whole. It differs from a close only in
        /// raising no [`TransportEvent::TcpClosed`].
        Abandoned,
    }

    /// A dialed circuit's close, made before the dial, so a dial that fails or
    /// panics closes through it too. Once stored it is shared by the
    /// circuit's map entry and its two pumps, and sent as the last of them
    /// lets go if the circuit ended [`End::Closed`]. C's send thread joins
    /// the receive thread (`tcpiiu.cpp:205`) before `cac::destroyIIU`
    /// disconnects the circuit's channels (`tcpiiu.cpp:229`), so nothing the
    /// circuit reads reaches the coordinator after its close. The coordinator
    /// fails a closed circuit's IO after the disconnect exception, as
    /// `destroyIIU` does; the [`Owner`] fails it however the circuit ended.
    pub(super) struct Report {
        event_tx: mpsc::UnboundedSender<TransportEvent>,
        key: CircuitKey,
        io: Arc<CircuitIo>,
        end: parking_lot::Mutex<End>,
    }

    impl Report {
        pub(super) fn new(
            event_tx: mpsc::UnboundedSender<TransportEvent>,
            key: CircuitKey,
            io: Arc<CircuitIo>,
        ) -> Arc<Self> {
            Arc::new(Report {
                event_tx,
                key,
                io,
                end: parking_lot::Mutex::new(End::Live),
            })
        }

        fn circuit(&self) -> DeadCircuit {
            (self.key, self.io.clone())
        }

        fn end(&self, end: End) {
            let mut current = self.end.lock();
            if *current == End::Live {
                if end == End::NotBuilt {
                    self.io.govern_on_close();
                }
                *current = end;
            }
        }
    }

    impl Drop for Report {
        fn drop(&mut self) {
            let circuit = Owner(self.io.clone());
            if matches!(*self.end.get_mut(), End::Closed | End::NotBuilt) {
                let (server_addr, priority) = self.key;
                let _ = self.event_tx.send(TransportEvent::TcpClosed {
                    server_addr,
                    priority,
                    circuit,
                });
            }
        }
    }

    /// Retire `io`, if it still rides `key`, closing it. A circuit enters the
    /// map once, so it leaves once: the second report of a circuit whose
    /// pumps both ended finds the key empty or dialed again. Its close
    /// follows once its pumps are gone.
    pub(super) fn retire(connections: &mut Circuits, (key, io): DeadCircuit) {
        if rides(connections, key, &io) {
            connections.0[&key].close.end(End::Closed);
            connections.0.remove(&key);
        }
    }

    /// End every circuit for a client that is done: each once it has sent what
    /// the client queued on it, an unresponsive one at once, as C aborts it.
    /// Returns when the last is gone, which one server can hold up for
    /// [`finish_bound`](super::finish_bound) past the start of its last chunk.
    pub(super) async fn finish(
        mut circuits: Circuits,
        mut dead_rx: mpsc::UnboundedReceiver<DeadCircuit>,
    ) {
        circuits.0.retain(|_, conn| {
            conn.writer.finish();
            !conn.writer.io.is_unresponsive()
        });
        while !circuits.0.is_empty() {
            let Some(dead) = dead_rx.recv().await else {
                return;
            };
            retire(&mut circuits, dead);
        }
    }

    /// Dial `report`'s circuit. A dial that fails or panics closes it, as
    /// C's receive thread runs `cac::destroyIIU` on a failed connect
    /// (`tcpiiu.cpp:436-450`). C leaks a circuit whose dial panics: an
    /// exception in connect (`tcpiiu.cpp:444`) precedes the send thread
    /// (`:458`), so the shutdown ends at `initiateAbortShutdown`
    /// (`:847-849`) and `destroyIIU` (`:229`) never runs.
    pub(super) async fn dial<F>(report: Arc<Report>, dial: F) -> Result<DialedCircuit, DialError>
    where
        F: Future<Output = Result<DialedCircuit, DialError>>,
    {
        let dialed = contain_future(std::panic::AssertUnwindSafe(dial))
            .await
            .unwrap_or(Err(DialError::Local));
        if let Err(failure) = dialed {
            report.end(match failure {
                DialError::Server => End::Closed,
                DialError::Local => End::NotBuilt,
            });
        }
        dialed
    }

    type Tasks = (TaskHandle<()>, TaskHandle<()>);
    type Start = dyn FnOnce(&Reactor, &mpsc::UnboundedSender<DeadCircuit>) -> Tasks + Send;

    /// A dialed circuit's write and read pumps, not yet running. The field is
    /// private here, so nothing but [`store`] can start them.
    pub(super) struct Pumps(Box<Start>);

    impl Pumps {
        pub(super) fn new<W, R>(close: Arc<Report>, write: W, read: R) -> Self
        where
            W: Future<Output = ()> + Send + 'static,
            R: Future<Output = ()> + Send + 'static,
        {
            Pumps(Box::new(
                move |reactor: &Reactor, dead_tx: &mpsc::UnboundedSender<DeadCircuit>| {
                    let write = spawn_guarded_pump(reactor, dead_tx.clone(), close.clone(), write);
                    let read = spawn_guarded_pump(reactor, dead_tx.clone(), close, read);
                    (read, write)
                },
            ))
        }
    }

    /// Store `dialed` and start its pumps, the one way into the map. A pump
    /// can then die only once its circuit is stored, so its death report
    /// always finds it to [`retire`]. C adds a circuit to `serverTable`
    /// (`cac.cpp:570`) before `tcpiiu::start` (`cac.cpp:659`) starts its
    /// receive thread (`tcpiiu.cpp:820-825`).
    pub(super) fn store(
        connections: &mut Circuits,
        reactor: &Reactor,
        dead_tx: &mpsc::UnboundedSender<DeadCircuit>,
        dialed: DialedCircuit,
    ) {
        let (_read_task, _write_task) = (dialed.pumps.0)(reactor, dead_tx);
        connections.0.insert(
            dialed.close.key,
            ServerConnection {
                writer: dialed.writer,
                #[cfg(ca_beacon_monitor)]
                beacon_arrival_tx: dialed.beacon_arrival_tx,
                _read_task,
                _write_task,
                close: dialed.close,
            },
        );
    }

    /// Reports a circuit pump's exit to its single owner,
    /// [`super::run_transport_manager`].
    ///
    /// A circuit dies when either of its pumps stops running: `read_loop`
    /// returning on an EOF / read error / malformed frame, `write_loop`
    /// returning on a send error, or either unwinding on panic. Every one of
    /// those is an end of the pump future, so a guard told of it covers them
    /// all — there is no way to run a pump without also holding the guard
    /// that reports its exit, which is what makes "a pump exited but the
    /// manager still holds a live-looking circuit" unrepresentable. A pump
    /// cancelled is not an exit: only the client's teardown cancels the pump
    /// of a live circuit, which abandons the circuit rather than closing it.
    ///
    /// The manager retiring the circuit on this signal is what frees a reader
    /// pump still parked in a blocking `read` that a peer RST never woke
    /// (RTEMS libbsd, measured): removing the `ServerConnection` runs its
    /// `Drop`, which aborts the sibling task and drops the
    /// [`GuardedReader`](epics_base_rs::runtime::blocking_io::GuardedReader)/[`GuardedWriter`](epics_base_rs::runtime::blocking_io::GuardedWriter)
    /// guards, and those `shutdown(Both)` the socket — the only thing that
    /// returns that read. Before this signal the circuit was retired only
    /// lazily, at the next `CreateChannel`; during a prolonged upstream
    /// outage that reconnect never arrives (its search is blocked on the
    /// also-down name-service circuit), so the dead circuit — socket and all
    /// — leaked for the whole outage.
    pub(super) struct CircuitDeathGuard {
        dead_tx: mpsc::UnboundedSender<DeadCircuit>,
        /// The pump's share of its circuit's close, let go as the pump exits.
        close: Arc<Report>,
        /// The pump's future returned or panicked; a guard dropped without
        /// it was cancelled.
        ended: bool,
    }

    impl Drop for CircuitDeathGuard {
        fn drop(&mut self) {
            if !self.ended {
                self.close.end(End::Abandoned);
                return;
            }
            self.close.end(End::Closed);
            // The manager may already be gone (shutdown); a failed send is then
            // the correct no-op — there is no circuit registry left to retire.
            let _ = self.dead_tx.send(self.close.circuit());
        }
    }

    /// A pump under its [`CircuitDeathGuard`]. The guard is the first field,
    /// so a cancelled pump abandons its circuit before the pump's socket
    /// halves drop: their shutdown ends the sibling pump, whose close would
    /// otherwise come first.
    struct GuardedPump<F> {
        death: CircuitDeathGuard,
        pump: std::pin::Pin<Box<F>>,
    }

    impl<F: Future<Output = ()>> Future for GuardedPump<F> {
        type Output = ();

        fn poll(
            mut self: std::pin::Pin<&mut Self>,
            cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<()> {
            let this = &mut *self;
            // A panic ends the pump as a return does; the hook announced it.
            match contain(std::panic::AssertUnwindSafe(|| this.pump.as_mut().poll(cx))) {
                Ok(std::task::Poll::Pending) => std::task::Poll::Pending,
                Ok(std::task::Poll::Ready(())) | Err(_) => {
                    this.death.ended = true;
                    std::task::Poll::Ready(())
                }
            }
        }
    }

    /// Spawn a circuit pump future under a [`CircuitDeathGuard`], so its
    /// return or panic retires the circuit through the transport manager.
    /// The guard is made before the task, so a task cancelled before its
    /// first poll still drops it.
    fn spawn_guarded_pump<F>(
        reactor: &Reactor,
        dead_tx: mpsc::UnboundedSender<DeadCircuit>,
        close: Arc<Report>,
        fut: F,
    ) -> TaskHandle<()>
    where
        F: Future<Output = ()> + Send + 'static,
    {
        reactor.spawn(GuardedPump {
            death: CircuitDeathGuard {
                dead_tx,
                close,
                ended: false,
            },
            pump: Box::pin(fut),
        })
    }
}

/// Per-task transport manager.
#[allow(clippy::too_many_arguments)]
pub(crate) async fn run_transport_manager(
    reactor: epics_base_rs::runtime::task::Reactor,
    mut command_rx: mpsc::UnboundedReceiver<TransportCommand>,
    event_tx: mpsc::UnboundedSender<TransportEvent>,
    // The client's callback lane, where what each circuit reads is
    // delivered.
    lane: super::callbacks::CallbackLane,
    // Shared client identity (user / host). Cloned per connect so each
    // new circuit handshakes with the value current at connect time.
    client_identity: super::types::ClientIdentitySlot,
    #[cfg(feature = "experimental-rust-tls")] tls: Option<ClientTlsConfig>,
    #[cfg(feature = "experimental-rust-tls")] tls_server_name: Option<String>,
    // Per-server SNI / cert-verification overrides: the static
    // EPICS_CA_TLS_SNI_MAP rows plus the *live* resolution of every
    // EPICS_CA_NAME_SERVERS hostname (re-keyed by each entry's own
    // `refresh_dns`). Looked up per connect_server call so each TLS
    // handshake uses the operator-supplied DNS name for that specific
    // peer; falls back to tls_server_name (the global override), then
    // the IP literal.
    #[cfg(feature = "experimental-rust-tls")] sni_overrides: std::sync::Arc<super::SniOverrides>,
    // The client's `EPICS_CA_CONN_TMO`, from [`resolve_connection_timeout`].
    conn_tmo: Duration,
    #[cfg(feature = "experimental-rust-tls")] tls_handshake_tmo: Duration,
) {
    // circuits are keyed by `(SocketAddr, priority)`, so two
    // channels to the same IOC at different priorities own independent
    // TCP circuits (libca `caServerID`).
    let mut connections = close::Circuits::new();
    // Pending connect_server tasks. Spawning each connect into a
    // task set (rather than `.await`-ing inline) is what lets a
    // slow TCP/TLS handshake on circuit A stop blocking unrelated
    // commands: BeaconArrivalNotify for already-connected
    // circuits, fast-path CreateChannel for circuit B, etc. The
    // task returns its `CircuitKey` alongside the result so
    // `join_next` can pair completion with the right state.
    //
    // `runtime::task::TaskSet`, not `tokio::task::JoinSet`: this loop runs on
    // a callback band on the RTEMS target, where `JoinSet::spawn` — which is
    // `tokio::spawn` under another name — panics with *"there is no reactor
    // running"* at the first connect and takes the band worker with it
    // (measured). The seam type keeps
    // the concurrency, the completion pairing and the abort-on-drop.
    let mut pending_connects: epics_base_rs::runtime::task::TaskSet<(
        CircuitKey,
        Result<DialedCircuit, DialError>,
    )> = epics_base_rs::runtime::task::TaskSet::new();
    // Commands waiting on a pending connect. Keyed by the command's
    // target circuit. CreateChannel is the only command that *causes*
    // a connect to start; subsequent CreateChannels for the same
    // circuit (and any non-CreateChannel commands that happen to
    // arrive before connect completes) all queue here and get drained
    // when the connect resolves, on the circuit the dial is for.
    let mut queued_per_server: HashMap<
        CircuitKey,
        (std::sync::Arc<CircuitIo>, Vec<TransportCommand>),
    > = HashMap::new();

    // Circuit death funnel: every established circuit's pumps hold a
    // `CircuitDeathGuard` that fires this channel on exit (return, `?` or
    // panic; a cancelled pump abandons its circuit and reports nothing). This
    // is the ONLY circuit-death signal the manager acts on for
    // retirement, so a dead circuit is retired the moment a pump stops — not
    // deferred to the next `CreateChannel`. Retiring a circuit leads to its
    // one `TransportEvent::TcpClosed`, sent once its pumps are gone
    // (`close::Report`), on which the coordinator decides the redial.
    let (circuit_dead_tx, mut circuit_dead_rx) = mpsc::unbounded_channel::<DeadCircuit>();

    // Helper: resolve the right SNI / cert-verification name for a
    // particular target address. Lookup order (`SniOverrides::lookup`):
    //   1. Exact (ip:port) EPICS_CA_TLS_SNI_MAP "ip:port=host" row.
    //   2. An EPICS_CA_NAME_SERVERS hostname whose *current* DNS
    //      resolution is this address.
    //   3. Wildcard (ip:0) match — EPICS_CA_TLS_SNI_MAP "ip=host"
    //      entry (any port). lets operators map an IOC's IP
    //      once and have it apply to every port the search engine
    //      finds it on.
    //   4. Global EPICS_CA_TLS_SERVER_NAME fallback.
    //   5. (Caller's last fallback) IP literal as SNI.
    #[cfg(feature = "experimental-rust-tls")]
    let pick_sni = |addr: SocketAddr| -> Option<String> {
        sni_overrides
            .lookup(addr)
            .or_else(|| tls_server_name.clone())
    };

    loop {
        tokio::select! {
            cmd = command_rx.recv() => {
                let Some(cmd) = cmd else { break };

                // BeaconArrivalNotify is a per-server UDP signal, not
                // tied to one priority circuit — fan it out to every
                // circuit for the server immediately (process_command
                // handles the fan-out). It never starts or waits on a
                // connect, so it skips the per-circuit queue entirely.
                let Some(circuit) = cmd_circuit_key(&cmd) else {
                    process_command(cmd, &mut connections, &event_tx);
                    continue;
                };

                // If a connect to this circuit is already in flight,
                // queue. Per-circuit FIFO is preserved because we push
                // at the tail and drain at completion.
                if let Some((io, queued)) = queued_per_server.get_mut(&circuit) {
                    note_create_queued(&event_tx, &cmd, io);
                    queued.push(cmd);
                    continue;
                }

                // Only CreateChannel triggers a connect. Other
                // commands either find the connection already
                // present or silently no-op via send_frame, which
                // matches pre-refactor behaviour for the rare
                // case where a command races a circuit teardown.
                if let TransportCommand::CreateChannel { set_up, .. } = &cmd {
                    let alive = connections
                        .get(&circuit)
                        .map(|c| !c._read_task.is_finished() && !c._write_task.is_finished())
                        .unwrap_or(false);
                    if !alive {
                        // Either no connection at all, or a stale entry
                        // whose death report is not read yet: it retires
                        // here, and the report then finds it gone.
                        if let Some(old) = connections.get(&circuit) {
                            let dead = (circuit, old.writer.io.clone());
                            close::retire(&mut connections, dead);
                        }
                        let (server_addr, priority) = circuit;
                        let event_tx_clone = event_tx.clone();
                        #[cfg(feature = "experimental-rust-tls")]
                        let tls_clone = tls.clone();
                        #[cfg(feature = "experimental-rust-tls")]
                        let sni = pick_sni(server_addr);
                        // Made before the dial so a dial that fails still
                        // reports the circuit it was for.
                        let host = super::types::HostName::look_up(server_addr);
                        let io = CircuitIo::on_lane(&lane, set_up.minor, host);
                        let report = close::Report::new(event_tx.clone(), circuit, io.clone());
                        note_create_queued(&event_tx, &cmd, &io);
                        let queued_io = io.clone();
                        let identity_clone = client_identity.clone();
                        pending_connects.spawn(&reactor, async move {
                            #[cfg(feature = "experimental-rust-tls")]
                            let dial = connect_server(
                                server_addr,
                                priority,
                                event_tx_clone,
                                io.clone(),
                                report.clone(),
                                identity_clone,
                                conn_tmo,
                                tls_clone.as_ref(),
                                sni.as_deref(),
                                tls_handshake_tmo,
                            );
                            #[cfg(not(feature = "experimental-rust-tls"))]
                            let dial = connect_server(
                                server_addr,
                                priority,
                                event_tx_clone,
                                io.clone(),
                                report.clone(),
                                identity_clone,
                                conn_tmo,
                            );
                            // A dial that panics has failed, and still hands
                            // its key back.
                            let conn = close::dial(report, dial).await;
                            (circuit, conn)
                        });
                        // Queue this CreateChannel so its
                        // CREATE_CHAN frame goes out once the
                        // connection is up. Subsequent commands
                        // for this circuit will hit the
                        // `queued_per_server` guard above and join
                        // the same queue.
                        queued_per_server.insert(circuit, (queued_io, vec![cmd]));
                        continue;
                    }
                    note_create_queued(&event_tx, &cmd, &connections[&circuit].writer.io);
                }

                process_command(cmd, &mut connections, &event_tx);
            }
            Some(joined) = pending_connects.join_next() => {
                let (circuit, result) = match joined {
                    Ok(v) => v,
                    // Cancelled, not panicked: the dial catches its own
                    // panic.
                    Err(_) => continue,
                };
                let queued = queued_per_server
                    .remove(&circuit)
                    .map(|(_, queued)| queued)
                    .unwrap_or_default();
                match result {
                    Ok(dialed) => {
                        close::store(&mut connections, &reactor, &circuit_dead_tx, dialed);
                        // libca bhe-on-connect parity: announce the
                        // fresh circuit so the coordinator can ask the
                        // beacon monitor to reset its per-server EMA.
                        // Emit BEFORE replaying queued commands so the
                        // reset is observed before any subsequent
                        // anomaly classification on this circuit.
                        #[cfg(ca_beacon_monitor)]
                        let _ = event_tx.send(TransportEvent::ServerConnected { server_addr: circuit.0 });
                        for queued_cmd in queued {
                            process_command(queued_cmd, &mut connections, &event_tx);
                        }
                    }
                    Err(failure) => {
                        // Connect failed. The dial's `close::Report` has
                        // closed the circuit while the queued creates still
                        // ride it, as C's receive thread runs
                        // `cac::destroyIIU` on a failed connect
                        // (`tcpiiu.cpp:436-450`), so its channels search
                        // again, at once after a server's failure, which
                        // also puts it in the search penalty box, and on the
                        // governor's tick after this process's.
                        drop(queued);
                        if failure == DialError::Server {
                            let _ = event_tx.send(TransportEvent::DialFailed {
                                server_addr: circuit.0,
                            });
                        }
                    }
                }
            }
            Some(dead) = circuit_dead_rx.recv() => {
                // A pump of this circuit exited, so the circuit is dead. Retire
                // it here, in its single owner, the instant it dies — the
                // structural close for the wedge where a circuit killed by a
                // peer RST lingered until the next `CreateChannel` (which, on a
                // prolonged upstream outage, never comes because its reconnect
                // search is blocked on the also-down name-service circuit).
                //
                // Removing the `ServerConnection` runs its `Drop`, which aborts
                // the sibling pump and drops the reader/writer guards; those
                // `shutdown(Both)` the socket, which is the only thing that
                // frees a reader pump still parked in a blocking `read` that
                // the RST never woke (RTEMS libbsd). Idempotent: a sibling pump
                // that ended on its own too fires a second `dead`, which finds
                // the key empty or held by a newer circuit — so exactly one
                // retirement runs per circuit, a panicking pump's included.
                close::retire(&mut connections, dead);
            }
        }
    }
    // The client is done. A circuit still being dialed carries no request.
    drop(pending_connects);
    close::finish(connections, circuit_dead_rx).await;
}

/// Name the circuit a CreateChannel rides, ahead of its CREATE_CHAN frame, so
/// the coordinator reads it before any reply to it.
fn note_create_queued(
    event_tx: &mpsc::UnboundedSender<TransportEvent>,
    cmd: &TransportCommand,
    io: &std::sync::Arc<CircuitIo>,
) {
    if let TransportCommand::CreateChannel { cid, .. } = cmd {
        let _ = event_tx.send(TransportEvent::CreateQueued {
            cid: *cid,
            circuit: io.clone(),
        });
    }
}

/// Extract the target virtual-circuit key `(server_addr, priority)` from
/// any `TransportCommand`. Used by `run_transport_manager` to decide
/// whether a command needs to be queued behind a pending connect for
/// that circuit.
///
/// Returns `None` for `BeaconArrivalNotify`, which is a per-server UDP
/// signal that fans out to every priority circuit for the server rather
/// than targeting one — see the main loop and `process_command`.
fn cmd_circuit_key(cmd: &TransportCommand) -> Option<CircuitKey> {
    match cmd {
        TransportCommand::CreateChannel {
            server_addr,
            priority,
            ..
        }
        | TransportCommand::SubscriptionUpdate {
            server_addr,
            priority,
            ..
        }
        | TransportCommand::Subscribe {
            server_addr,
            priority,
            ..
        }
        | TransportCommand::Unsubscribe {
            server_addr,
            priority,
            ..
        }
        | TransportCommand::ClearChannel {
            server_addr,
            priority,
            ..
        } => Some((*server_addr, *priority)),
        #[cfg(ca_beacon_monitor)]
        TransportCommand::BeaconArrivalNotify { .. } => None,
    }
}

/// Process a single command against an already-decided connection
/// state. Caller is responsible for ensuring any required connect
/// has completed (CreateChannel only — other commands rely on the
/// channel having been created successfully, which implies the
/// connection exists). All variants ultimately reduce to building
/// a CA frame and handing it to `send_frame`, except
/// `BeaconArrivalNotify` which forwards to the per-circuit
/// watchdog channel.
fn process_command(
    cmd: TransportCommand,
    connections: &mut close::Circuits,
    event_tx: &mpsc::UnboundedSender<TransportEvent>,
) {
    match cmd {
        TransportCommand::CreateChannel {
            cid,
            pv_name,
            server_addr,
            priority,
            set_up,
        } => {
            let circuit = (server_addr, priority);
            let Some(conn) = connections.get(&circuit) else {
                return;
            };
            let claim = Claim::for_minor(conn.writer.io.server_minor());
            let mut frame = Some(claim.frame(cid, pv_name.as_bytes(), set_up));
            // Ahead of the claim, so ahead of any frame its server answers;
            // the coordinator sends a claim that connects its channel, so
            // that nothing asked of the channel is ahead of it.
            if let Claim::Connects(access) = claim {
                let native = (set_up.type_code, set_up.count);
                // Nothing is read for the channel before its claim is sent.
                let _ = send_owing(event_tx, |applied| {
                    let mut event =
                        connect_event(cid, None, native, access, circuit, &conn.writer, applied);
                    if let TransportEvent::ChannelCreated(created) = &mut event {
                        created.claim = frame.take();
                    }
                    event
                });
            }
            if let Some(frame) = frame {
                send_frame(connections, circuit, frame);
            }
        }
        TransportCommand::SubscriptionUpdate {
            sid,
            data_type,
            count,
            ioid,
            server_addr,
            priority,
            circuit,
        } => {
            if !rides(connections, (server_addr, priority), &circuit) {
                return;
            }
            let Some(frame) =
                read_notify_frame(sid, data_type, count, ioid, circuit.server_minor())
            else {
                // C's `nciu::sendSubscriptionUpdateRequests` only logs the
                // throw (`nciu.cpp:554-561`).
                circuit.remove_read(ioid);
                return;
            };
            send_frame(connections, (server_addr, priority), frame);
        }
        TransportCommand::Subscribe {
            sid,
            data_type,
            count,
            subid,
            mask,
            server_addr,
            priority,
            circuit,
        } => {
            if !rides(connections, (server_addr, priority), &circuit) {
                return;
            }
            let peer_minor = circuit.server_minor();
            let Some(frame) = event_add_frame(sid, data_type, count, subid, mask, peer_minor)
            else {
                epics_libcom_rs::stderr_println!(
                    "CA: {server_addr}: dropping EVENT_ADD for sid {sid}: \
                     extended header needed but peer speaks CA minor \
                     {peer_minor} (< 9) — ECA_BADCOUNT"
                );
                return;
            };
            send_frame(connections, (server_addr, priority), frame);
        }
        TransportCommand::Unsubscribe {
            sid,
            subid,
            data_type,
            count,
            server_addr,
            priority,
            circuit,
        } => {
            if !rides(connections, (server_addr, priority), &circuit) {
                return;
            }
            let mut hdr = CaHeader::new(CA_PROTO_EVENT_CANCEL);
            hdr.data_type = data_type;
            // Include the subscription's original
            // count, and serialise in extended form for counts
            // >= 0xFFFF. libca
            // `tcpiiu.cpp::subscriptionCancelRequest` routes through
            // `comQueSend::insertRequestHeader` which emits the
            // extended annex automatically. Pre-fix Rust truncated
            // the count to u16 and used `to_bytes()`, so a CANCEL
            // for a >= 65,535-element monitor lost the count and
            // diverged from libca byte-for-byte.
            let peer_minor = circuit.server_minor();
            if hdr.set_payload_size(0, count, peer_minor).is_err() {
                // Unreachable: the matching EVENT_ADD could not have
                // been framed for this peer either.
                epics_libcom_rs::stderr_println!(
                    "CA: {server_addr}: dropping EVENT_CANCEL for sid {sid}: \
                     extended header needed but peer speaks CA minor \
                     {peer_minor} (< 9) — ECA_BADCOUNT"
                );
                return;
            }
            hdr.cid = sid;
            hdr.available = subid;
            send_frame(
                connections,
                (server_addr, priority),
                hdr.to_bytes_extended().to_vec(),
            );
        }
        TransportCommand::ClearChannel {
            cid,
            sid,
            server_addr,
            priority,
            circuit,
        } => {
            if !rides(connections, (server_addr, priority), &circuit) {
                return;
            }
            let mut hdr = CaHeader::new(CA_PROTO_CLEAR_CHANNEL);
            hdr.cid = sid;
            hdr.available = cid;
            send_frame(
                connections,
                (server_addr, priority),
                hdr.to_bytes().to_vec(),
            );
        }
        #[cfg(ca_beacon_monitor)]
        TransportCommand::BeaconArrivalNotify {
            server_addr,
            anomaly,
        } => {
            // Forward the beacon classification to the per-circuit
            // read loop. Healthy beacons refresh the watchdog
            // deadline (libca `beaconArrivalNotify`); anomaly
            // beacons set a sticky flag (libca
            // `beaconAnomalyNotify`) so the watchdog expires on
            // its own schedule and probes the circuit then,
            // rather than firing an immediate probe under load.
            //
            // one UDP beacon pets every priority circuit to
            // that server — fan out to all circuits whose key matches
            // `server_addr` (libca delivers `beaconArrivalNotify` to
            // each tcpiiu on the bhe's circuit list).
            for (key, conn) in connections.iter() {
                if key.0 == server_addr {
                    let _ = conn.beacon_arrival_tx.send(if anomaly {
                        WatchdogNotice::BeaconAnomaly
                    } else {
                        WatchdogNotice::BeaconArrival
                    });
                }
            }
        }
    }
}

fn send_frame(connections: &mut close::Circuits, circuit: CircuitKey, frame: Vec<u8>) {
    if let Some(conn) = connections.get(&circuit)
        && conn.writer.send_frame(frame).is_err()
    {
        let dead = (circuit, conn.writer.io.clone());
        close::retire(connections, dead);
    }
}

/// A `CA_PROTO_READ_NOTIFY` header, in the extended form for
/// `nElem >= 0xffff` (`comQueSend.cpp:285`), as `build_read_notify_frame` in
/// client/mod.rs frames the fast path; `None` when the peer predates it.
fn read_notify_frame(
    sid: u32,
    data_type: u16,
    count: u32,
    ioid: u32,
    peer_minor: u16,
) -> Option<Vec<u8>> {
    let mut hdr = CaHeader::new(CA_PROTO_READ_NOTIFY);
    hdr.data_type = data_type;
    hdr.cid = sid;
    hdr.available = ioid;
    if count >= 0xFFFF {
        hdr.set_payload_size(0, count, peer_minor).ok()?;
    } else {
        hdr.count = count as u16;
    }
    Some(hdr.to_bytes_extended().to_vec())
}

/// A `CA_PROTO_EVENT_ADD`, its header extended as [`read_notify_frame`]'s;
/// `None` when the peer predates that form.
pub(super) fn event_add_frame(
    sid: u32,
    data_type: u16,
    count: u32,
    subid: u32,
    mask: u16,
    peer_minor: u16,
) -> Option<Vec<u8>> {
    let mut hdr = CaHeader::new(CA_PROTO_EVENT_ADD);
    hdr.postsize = 16;
    hdr.data_type = data_type;
    hdr.cid = sid;
    hdr.available = subid;
    if count >= 0xFFFF {
        hdr.set_payload_size(16, count, peer_minor).ok()?;
    } else {
        hdr.count = count as u16;
    }
    let mut mask_payload = [0u8; 16];
    mask_payload[12..14].copy_from_slice(&mask.to_be_bytes());
    Some([&hdr.to_bytes_extended()[..], &mask_payload[..]].concat())
}

/// Whether `circuit` still holds `key`. A sid names a channel only on the
/// circuit that assigned it, and libca frames a channel's requests on that
/// circuit alone (`netSubscription.cpp:149,159,168`, `nciu.cpp:91`).
fn rides(
    connections: &close::Circuits,
    key: CircuitKey,
    circuit: &std::sync::Arc<CircuitIo>,
) -> bool {
    connections
        .get(&key)
        .is_some_and(|c| std::sync::Arc::ptr_eq(&c.writer.io, circuit))
}

/// Build one CA identity frame — `CA_PROTO_CLIENT_NAME` (user name) or
/// `CA_PROTO_HOST_NAME` (host name) — carrying `value` as a NUL-padded
/// string payload.
///
/// Single source of the on-wire identity-frame shape, used by the
/// connect-time handshake ([`build_client_handshake`]), which is queued
/// before the peer's VERSION frame can have arrived — so its peer
/// version is unknown by construction and no extended header may be
/// emitted. C is in the same position and resolves it the same way:
/// `userNameSetRequest` / `hostNameSetRequest`
/// (`tcpiiu.cpp:1268,1303`) assert `postSize < 0xffff` before handing
/// the frame to `comQueSend::insertRequestHeader`, i.e. an identity
/// frame is always a plain 16-byte header. Names long enough to need
/// the annex cannot occur (the IOC caps a name at 512 bytes); a caller
/// that manages one anyway gets the payload clipped to the largest
/// aligned size the 16-bit postsize can carry rather than a frame the
/// peer cannot parse.
pub(crate) fn build_identity_frame(cmd: u16, value: &[u8]) -> Vec<u8> {
    const MAX_IDENTITY_PAYLOAD: usize = 0xFFF8;
    let mut payload = crate::protocol::pad_bytes(value);
    if payload.len() > MAX_IDENTITY_PAYLOAD {
        payload.truncate(MAX_IDENTITY_PAYLOAD);
        // keep the NUL terminator the receiver expects
        payload[MAX_IDENTITY_PAYLOAD - 1] = 0;
    }
    let mut hdr = CaHeader::new(cmd);
    hdr.postsize = payload.len() as u16;
    let mut frame = hdr.to_bytes().to_vec();
    frame.extend_from_slice(&payload);
    frame
}

/// Build the three-frame CA client handshake (VERSION, CLIENT_NAME,
/// HOST_NAME) for a circuit at `priority`.
///
/// C `tcpiiu` constructor (`modules/ca/src/client/tcpiiu.cpp:755-762`)
/// queues messages in this exact order:
///   1. versionMessage           → CA_PROTO_VERSION
///   2. userNameSetRequest       → CA_PROTO_CLIENT_NAME
///   3. hostNameSetRequest       → CA_PROTO_HOST_NAME
///
/// Pre-fix Rust emitted VERSION → HOST_NAME → CLIENT_NAME (the last two
/// swapped). Server `host_name_action` / `client_name_action` accept
/// either order in isolation, but ACF rules that consult both fields and
/// frame-byte-exact wire captures (Wireshark CA dissector, fuzzers)
/// diverge.
///
/// The VERSION message carries the requested CA priority in its
/// `m_dataType` field — libca `tcpiiu::versionMessage`
/// (`tcpiiu.cpp:1393-1397`) passes `priority` as the dataType and
/// `CA_MINOR_PROTOCOL_REVISION` as the count. Pre-fix Rust left dataType
/// at 0 (priorityDefault), so a server could not see the client's
/// requested priority.
fn build_client_handshake(priority: u8, identity: &super::types::ClientIdentitySlot) -> Vec<u8> {
    let mut handshake = Vec::new();
    let mut version_hdr = CaHeader::new(CA_PROTO_VERSION);
    version_hdr.count = CA_MINOR_VERSION;
    version_hdr.data_type = priority as u16;
    handshake.extend_from_slice(&version_hdr.to_bytes());
    // Snapshot the shared identity once. `CaClient::set_user_name` /
    // `set_host_name` mutate this slot at runtime, so a circuit formed
    // after a rename handshakes with the new names. Circuits already
    // established keep their identity — the IOC rejects a name change
    // once the circuit has created a channel.
    let (username, hostname) = {
        let id = identity.read();
        (id.user.clone(), id.host.clone())
    };
    handshake.extend_from_slice(&build_identity_frame(CA_PROTO_CLIENT_NAME, &username));
    handshake.extend_from_slice(&build_identity_frame(CA_PROTO_HOST_NAME, &hostname));
    handshake
}

/// A panic planted in [`connect_server`], standing in for a bug in the dial.
#[cfg(all(test, feature = "client"))]
mod dial_panic {
    use std::net::SocketAddr;
    use std::sync::Mutex;

    /// Where the planted panic strikes.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(super) enum Stage {
        /// Before the dial.
        Dial,
        /// After the dial connected, just before its pumps.
        Pumps,
    }

    static PLANTED: Mutex<Vec<(SocketAddr, Stage)>> = Mutex::new(Vec::new());

    /// The next dial to `addr` panics at `stage`.
    pub(super) fn plant(addr: SocketAddr, stage: Stage) {
        PLANTED.lock().unwrap().push((addr, stage));
    }

    pub(super) fn strike(addr: SocketAddr, stage: Stage) {
        let mut planted = PLANTED.lock().unwrap();
        if let Some(i) = planted.iter().position(|p| *p == (addr, stage)) {
            planted.swap_remove(i);
            // Unlocked first, so the panic does not poison the plant.
            drop(planted);
            panic!("planted dial panic for {addr} at {stage:?}");
        }
    }
}

/// A hold planted in [`connect_server`], so a test can order a dial against
/// the manager's other work on any backend.
#[cfg(all(test, feature = "client"))]
mod dial_hold {
    use std::net::SocketAddr;
    use std::sync::Mutex;
    use tokio::sync::oneshot;

    /// Where the dial waits.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(super) enum At {
        /// Before the dial, so commands queue on it first.
        Start,
        /// Before the dial returns, so a fresh circuit can die first.
        End,
    }

    type Held = (SocketAddr, At, oneshot::Receiver<()>);
    static PLANTED: Mutex<Vec<Held>> = Mutex::new(Vec::new());

    /// The next dial to `addr` passes `at` only once the sender is used or
    /// dropped.
    pub(super) fn plant(addr: SocketAddr, at: At) -> oneshot::Sender<()> {
        let (release, held) = oneshot::channel();
        PLANTED.lock().unwrap().push((addr, at, held));
        release
    }

    pub(super) async fn wait(addr: SocketAddr, at: At) {
        let held = {
            let mut planted = PLANTED.lock().unwrap();
            let i = planted.iter().position(|(a, s, _)| (*a, *s) == (addr, at));
            i.map(|i| planted.swap_remove(i).2)
        };
        if let Some(held) = held {
            let _ = held.await;
        }
    }
}

#[allow(clippy::too_many_arguments)]
async fn connect_server(
    server_addr: SocketAddr,
    priority: u8,
    event_tx: mpsc::UnboundedSender<TransportEvent>,
    io: std::sync::Arc<CircuitIo>,
    // The circuit's one close, which [`close::dial`] ends if this fails.
    report: std::sync::Arc<close::Report>,
    identity: super::types::ClientIdentitySlot,
    conn_tmo: Duration,
    #[cfg(feature = "experimental-rust-tls")] tls: Option<&ClientTlsConfig>,
    #[cfg(feature = "experimental-rust-tls")] tls_server_name: Option<&str>,
    #[cfg(feature = "experimental-rust-tls")] tls_handshake_tmo: Duration,
) -> Result<DialedCircuit, DialError> {
    let circuit: CircuitKey = (server_addr, priority);
    tracing::debug!(server = %server_addr, "establishing TCP virtual circuit");
    #[cfg(all(test, feature = "client"))]
    dial_hold::wait(server_addr, dial_hold::At::Start).await;
    #[cfg(all(test, feature = "client"))]
    dial_panic::strike(server_addr, dial_panic::Stage::Dial);
    // The dial, its socket options and its receive-queue probe are one step
    // and one seam — see `dial_ca`. It selects the transport at compile time,
    // so nothing below this line knows which one it got.
    let (stream, bytes_pending_in_os) = dial_ca(server_addr, conn_tmo).await?;

    let (write_tx, write_rx) = mpsc::unbounded_channel();
    let direct = DirectServerWriter::new(write_tx, io.clone());
    // C `tcpiiu::unresponsiveCircuit` (`tcpiiu.cpp:899-940`): a single
    // circuit-level flag shared by BOTH the send and receive watchdogs.
    // `sendTimeoutNotify` (send stall) and `receiveTimeoutNotify` /
    // echo-timeout (recv stall) both funnel through
    // `unresponsiveCircuitNotify`, which sets it exactly once and marks
    // the channels unresponsive; `responsiveCircuitNotify` clears it on
    // the echo reply. Mirroring that single owner lets the write loop's
    // send-stall detection and the read loop's echo watchdog cooperate:
    // whichever observes the stall first performs the one-shot
    // `CircuitUnresponsive` transition, and the read loop's probe-answer
    // path performs the sole `CircuitResponsive` recovery — so a stall
    // first seen on the send side still recovers when the probe is
    // answered on the read side. `UnresponsiveGate` guards the (test + emit) pair
    // under one mutex, exactly as C guards it under the cac lock, so a
    // `CircuitResponsive` from the read loop can never be enqueued ahead
    // of a `CircuitUnresponsive` still in flight from the write loop.
    let unresponsive = std::sync::Arc::new(UnresponsiveGate::new(io.clone()));
    let (beacon_arrival_tx, watchdog_notices) = mpsc::unbounded_channel::<WatchdogNotice>();
    let send_timeout_tx = beacon_arrival_tx.clone();
    // A build with no beacon monitor has no beacons to send on this, only
    // `write_loop`'s send timeouts. Dropping the beacon sender here leaves
    // that clone as the inbox's one sender, so the inbox closes when
    // `write_loop` ends rather than outliving everything that can feed it.
    // That is `client-core`, and equally the reactor-free `exec_backend`,
    // where the monitor's UDP socket cannot exist.
    #[cfg(not(ca_beacon_monitor))]
    drop(beacon_arrival_tx);

    // Build initial CA handshake.
    let handshake = build_client_handshake(priority, &identity);
    let _ = direct.send_frame(handshake);

    // Build the read/write pumps; `close::store` starts them. The TLS path
    // wraps the TCP stream in a `tokio_rustls::TlsStream` first; the
    // plaintext path splits the raw TcpStream. Both feed identical-shape
    // generic loops.
    #[cfg(feature = "experimental-rust-tls")]
    let pumps = if let Some(tls_cfg) = tls {
        // Prefer the operator-supplied SNI / cert-hostname-verification
        // name (e.g. EPICS_CA_TLS_SERVER_NAME=ioc.example.com); fall back
        // to the server's IP literal when nothing is configured. The IP
        // literal only validates against IP-bound certs, so hostname-bound
        // certs require the explicit override.
        let sni_str: String = match tls_server_name {
            Some(n) if !n.is_empty() => n.to_owned(),
            _ => server_addr.ip().to_string(),
        };
        let server_name = match tokio_rustls::rustls::pki_types::ServerName::try_from(sni_str) {
            Ok(n) => n,
            Err(e) => {
                tracing::warn!(server = %server_addr, error = %e, "invalid TLS server name");
                return Err(DialError::Local);
            }
        };
        let connector = crate::tls::connector(tls_cfg);
        // cap the client-side TLS handshake. A misbehaving (or
        // hostile) server that completes TCP but stalls during
        // ServerHello would otherwise leave the client awaiting
        // forever. Pairs with the existing TCP-connect timeout above.
        // 10s default — long enough for a normal cert exchange, short
        // enough to fall through to the next NAME_SERVER candidate.
        let tls_stream =
            // Seam, for the same reason as the two pumps below: this is on the
            // circuit path, and a tokio timer there panics on a target with no
            // reactor. Not reached in today's target build (the TLS feature is
            // off there), but leaving one tokio timer on the circuit path is
            // what re-opens the family.
            match epics_base_rs::runtime::task::timeout(
                tls_handshake_tmo,
                connector.connect(server_name, stream),
            )
            .await
            {
                Ok(Ok(s)) => s,
                Ok(Err(e)) => {
                    tracing::warn!(server = %server_addr, error = %e, "TLS handshake failed");
                    return Err(DialError::Server);
                }
                Err(_) => {
                    tracing::warn!(server = %server_addr,
                    timeout = ?tls_handshake_tmo, "TLS handshake timed out");
                    return Err(DialError::Server);
                }
            };
        tracing::debug!(server = %server_addr, "TLS handshake complete");
        // The one reader path that does not come from `split_circuit` — the
        // halves are tokio's, over the TLS stream. It is still a CA TCP
        // connection, so it carries the same [`CircuitWatchdog`]; `read_loop`
        // takes one by value, which is what makes that unskippable.
        let (reader, writer) = tokio::io::split(tls_stream);
        let watchdog = CircuitWatchdog::new(conn_tmo);
        #[cfg(all(test, feature = "client"))]
        dial_panic::strike(server_addr, dial_panic::Stage::Pumps);
        close::Pumps::new(
            report.clone(),
            write_loop(
                writer,
                write_rx,
                io.clone(),
                CircuitSendWatch::new(
                    circuit,
                    event_tx.clone(),
                    unresponsive.clone(),
                    send_timeout_tx,
                ),
                conn_tmo,
            ),
            read_loop(
                reader,
                server_addr,
                priority,
                event_tx,
                direct.clone(),
                watchdog_notices,
                unresponsive.clone(),
                bytes_pending_in_os.clone(),
                watchdog,
            ),
        )
    } else {
        let (reader, writer, watchdog) = split_circuit(stream, conn_tmo);
        #[cfg(all(test, feature = "client"))]
        dial_panic::strike(server_addr, dial_panic::Stage::Pumps);
        close::Pumps::new(
            report.clone(),
            write_loop(
                writer,
                write_rx,
                io.clone(),
                CircuitSendWatch::new(
                    circuit,
                    event_tx.clone(),
                    unresponsive.clone(),
                    send_timeout_tx,
                ),
                conn_tmo,
            ),
            read_loop(
                reader,
                server_addr,
                priority,
                event_tx,
                direct.clone(),
                watchdog_notices,
                unresponsive.clone(),
                bytes_pending_in_os.clone(),
                watchdog,
            ),
        )
    };

    #[cfg(not(feature = "experimental-rust-tls"))]
    let pumps = {
        let (reader, writer, watchdog) = split_circuit(stream, conn_tmo);
        #[cfg(all(test, feature = "client"))]
        dial_panic::strike(server_addr, dial_panic::Stage::Pumps);
        close::Pumps::new(
            report.clone(),
            write_loop(
                writer,
                write_rx,
                io.clone(),
                CircuitSendWatch::new(
                    circuit,
                    event_tx.clone(),
                    unresponsive.clone(),
                    send_timeout_tx,
                ),
                conn_tmo,
            ),
            read_loop(
                reader,
                server_addr,
                priority,
                event_tx,
                direct.clone(),
                watchdog_notices,
                unresponsive.clone(),
                bytes_pending_in_os.clone(),
                watchdog,
            ),
        )
    };

    #[cfg(all(test, feature = "client"))]
    dial_hold::wait(server_addr, dial_hold::At::End).await;
    Ok(DialedCircuit {
        writer: direct,
        #[cfg(ca_beacon_monitor)]
        beacon_arrival_tx,
        close: report,
        pumps,
    })
}

/// Single owner of a virtual circuit's unresponsive state.
///
/// C funnels both watchdogs through one `tcpiiu::unresponsiveCircuit`
/// bool guarded by the cac mutex, so the flag flip and its
/// `genLocalExcep(ECA_UNRESPTMO)` / `responsiveCircuitNotify` are atomic
/// with respect to each other (`tcpiiu.cpp:861-940`). The send watchdog
/// (`write_loop`) and the receive echo watchdog (`read_loop`) run on
/// separate tasks that share one `event_tx`, so a bare `AtomicBool` swap
/// followed by a *separate* `event_tx.send` is NOT atomic: the write loop
/// could win `swap(true)`, be preempted before its send, and the read
/// loop could then win `swap(false)` and enqueue `CircuitResponsive`
/// ahead of the still-pending `CircuitUnresponsive`. The coordinator would
/// apply Responsive (a no-op on not-yet-unresponsive channels) before
/// Unresponsive, wedging the channels Unresponsive with revoked access on
/// a live circuit. Guarding the (test + emit) pair with one mutex makes
/// each transition indivisible, so the two events can never be delivered
/// out of order.
///
/// The send watchdog marks only while `read_loop` is idle, and `read_loop`
/// starts on what it read under the same mutex, waiting first for the mark
/// to be applied: nothing read after the mark is delivered while the
/// coordinator fails the circuit's channels. C's send watchdog takes the
/// `cbMutex` the receive thread holds across a batch
/// (`tcpSendWatchdog.cpp:44-60`, `tcpiiu.cpp:494-526`).
struct UnresponsiveGate {
    state: std::sync::Mutex<Liveness>,
    /// The circuit both events name.
    circuit: std::sync::Arc<CircuitIo>,
}

impl UnresponsiveGate {
    fn new(circuit: std::sync::Arc<CircuitIo>) -> Self {
        Self {
            state: std::sync::Mutex::new(Liveness::default()),
            circuit,
        }
    }

    /// `read_loop` is parked on the socket.
    fn idle(&self) {
        self.state.lock().unwrap().recv_busy = false;
    }

    /// `read_loop` starts on what it read, once the returned wait, the send
    /// watchdog's mark while it was idle, resolves.
    fn busy(&self) -> Option<super::types::Applying> {
        let mut state = self.state.lock().unwrap();
        state.recv_busy = true;
        state.unapplied.take()
    }

    /// Mark the circuit unresponsive and emit `CircuitUnresponsive` exactly
    /// once per episode — only the `false → true` transition emits, so the
    /// send watchdog and the read echo watchdog cannot double-post. Mirrors
    /// C's `if (!unresponsiveCircuit)` guard (`tcpiiu.cpp:906`).
    fn mark_unresponsive(
        &self,
        event_tx: &mpsc::UnboundedSender<TransportEvent>,
        server_addr: SocketAddr,
        priority: u8,
    ) -> (UnresponsiveMark, Option<super::types::Applying>) {
        self.mark(
            &mut self.state.lock().unwrap(),
            event_tx,
            server_addr,
            priority,
        )
    }

    fn mark(
        &self,
        state: &mut Liveness,
        event_tx: &mpsc::UnboundedSender<TransportEvent>,
        server_addr: SocketAddr,
        priority: u8,
    ) -> (UnresponsiveMark, Option<super::types::Applying>) {
        let newly = !state.unresponsive;
        let mut applying = None;
        if newly {
            state.unresponsive = true;
            state.episodes += 1;
            self.circuit.set_unresponsive(true);
            let (applied, wait) = super::types::applying();
            let _ = event_tx.send(TransportEvent::CircuitUnresponsive {
                server_addr,
                priority,
                circuit: self.circuit.clone(),
                applied,
            });
            applying = Some(wait);
        }
        let mark = UnresponsiveMark {
            episode: state.episodes,
            newly,
        };
        (mark, applying)
    }

    /// `write_loop`'s half of C `tcpiiu::sendTimeoutNotify`
    /// (`tcpiiu.cpp:879-887`): the marking. The receive watchdog belongs to
    /// `read_loop`, so the rest of C's step — cancel it on the transition,
    /// then `recvDog.sendTimeoutNotify` — travels to it as a notice.
    ///
    /// `false`, marking nothing, while `read_loop` is busy: a circuit that
    /// is receiving is alive, and C's send watchdog restarts instead
    /// (`tcpSendWatchdog.cpp:48-50`).
    fn send_timeout(
        &self,
        event_tx: &mpsc::UnboundedSender<TransportEvent>,
        server_addr: SocketAddr,
        priority: u8,
        watchdog_tx: &mpsc::UnboundedSender<WatchdogNotice>,
    ) -> bool {
        {
            let mut state = self.state.lock().unwrap();
            if state.recv_busy {
                return false;
            }
            let (mark, applying) = self.mark(&mut state, event_tx, server_addr, priority);
            if applying.is_some() {
                state.unapplied = applying;
            }
            // The transition's cancel ends what progress before it restarted.
            if mark.newly {
                state.backlog_moved = false;
            }
            state.send_timeout = Some(match state.send_timeout {
                Some(p) if p.episode == mark.episode => UnresponsiveMark {
                    episode: mark.episode,
                    newly: p.newly || mark.newly,
                },
                _ => mark,
            });
        }
        let _ = watchdog_tx.send(WatchdogNotice::SendTimeout);
        true
    }

    /// `write_loop`'s half of C `sendBacklogProgressNotify`: the peer took
    /// bytes. The restart is [`Self::answer_send_side`]'s.
    fn backlog_moved(&self, watchdog_tx: &mpsc::UnboundedSender<WatchdogNotice>) {
        self.state.lock().unwrap().backlog_moved = true;
        let _ = watchdog_tx.send(WatchdogNotice::SendBacklogProgress);
    }

    /// `read_loop`'s half of C `tcpiiu::sendTimeoutNotify` (`tcpiiu.cpp:
    /// 879-887`): the transition cancels the receive watchdog and requests a
    /// probe (`:906-918`), then `recvDog.sendTimeoutNotify` restarts it on the
    /// echo window unless a probe is already out (`tcpRecvWatchdog.cpp:
    /// 200-214`). Returns whether the caller owes the probe; one at most, as
    /// `echoRequestPending` is a single flag. A notice whose episode a probe's
    /// answer has already closed does nothing: it must not cancel the
    /// re-armed watchdog of a responsive circuit. Then its half of
    /// `sendBacklogProgressNotify`, for progress since that timeout.
    ///
    /// C runs both halves under one mutex. Here the watchdog is `read_loop`'s,
    /// so it calls this before it judges a probe's answer or an expiry, not
    /// only on the notice: the gate's mutex orders the mark and the progress
    /// before those judgements, and none sees the circuit marked with the
    /// probe unarmed.
    #[cold]
    fn answer_send_side(&self, watchdog: &mut CircuitWatchdog, frame: ProbeFrame) -> bool {
        let (mark, moved) = {
            let mut state = self.state.lock().unwrap();
            let mark = state.send_timeout.take();
            (
                mark.filter(|m| state.unresponsive && state.episodes == m.episode),
                std::mem::take(&mut state.backlog_moved),
            )
        };
        let owed = mark.is_some_and(|mark| {
            if mark.newly {
                watchdog.cancel();
            }
            let probe = watchdog.send_timeout(frame);
            mark.newly || probe
        });
        if moved {
            watchdog.send_backlog_progress();
        }
        owed
    }

    /// Clear the unresponsive state on a probe's on-time answer and emit the
    /// sole `CircuitResponsive` — only the `true → false` transition emits, so a
    /// circuit that was never marked stays quiet. Mirrors C's
    /// `if (this->unresponsiveCircuit)` guard in `responsiveCircuitNotify`
    /// (`tcpiiu.cpp:867`).
    fn mark_responsive(
        &self,
        event_tx: &mpsc::UnboundedSender<TransportEvent>,
        server_addr: SocketAddr,
        priority: u8,
    ) -> Option<super::types::Applying> {
        let mut state = self.state.lock().unwrap();
        if !state.unresponsive {
            return None;
        }
        state.unresponsive = false;
        self.circuit.set_unresponsive(false);
        let (applied, applying) = super::types::applying();
        let _ = event_tx.send(TransportEvent::CircuitResponsive {
            server_addr,
            priority,
            circuit: self.circuit.clone(),
            applied,
        });
        Some(applying)
    }

    /// Test-only read of the current unresponsive state. Not gated on the
    /// backend: `circuit_send_tests` reads it in every feature configuration,
    /// including the one where the TLS path builds.
    #[cfg(test)]
    fn is_unresponsive(&self) -> bool {
        self.state.lock().unwrap().unresponsive
    }
}

/// [`UnresponsiveGate`]'s state: C `tcpiiu::unresponsiveCircuit`, plus a
/// count of the episodes it has opened so a stale notice can be told from a
/// current one.
#[derive(Default)]
struct Liveness {
    unresponsive: bool,
    episodes: u64,
    /// The send timeout `write_loop` marked and `read_loop` has yet to answer.
    send_timeout: Option<UnresponsiveMark>,
    /// `write_loop`'s backlog moved and `read_loop` has yet to answer.
    backlog_moved: bool,
    /// C `tcpiiu::_receiveThreadIsBusy` (`tcpiiu.cpp:494/526`): `read_loop`
    /// is on a batch it read.
    recv_busy: bool,
    /// The application of the send watchdog's mark, which `read_loop` waits
    /// for before it starts on its next batch.
    unapplied: Option<super::types::Applying>,
}

/// What [`UnresponsiveGate::mark_unresponsive`] did: the episode the circuit
/// is now in, and whether this call opened it.
#[derive(Clone, Copy, Debug)]
pub(super) struct UnresponsiveMark {
    episode: u64,
    newly: bool,
}

/// What reaches `read_loop`'s receive watchdog from outside its own task.
#[derive(Debug)]
pub(super) enum WatchdogNotice {
    /// libca `beaconArrivalNotify`.
    #[cfg(ca_beacon_monitor)]
    BeaconArrival,
    /// libca `beaconAnomalyNotify`.
    #[cfg(ca_beacon_monitor)]
    BeaconAnomaly,
    /// `write_loop`'s send watchdog expired and marked the circuit; the mark
    /// waits in [`Liveness::send_timeout`].
    SendTimeout,
    /// [`SendWatch::backlog_moved`] on `write_loop`'s send; the progress
    /// waits in [`Liveness::backlog_moved`].
    SendBacklogProgress,
}

/// `write_loop`'s answers to [`send_on_circuit`].
struct CircuitSendWatch {
    circuit: CircuitKey,
    event_tx: mpsc::UnboundedSender<TransportEvent>,
    unresponsive: std::sync::Arc<UnresponsiveGate>,
    watchdog_tx: mpsc::UnboundedSender<WatchdogNotice>,
    /// The chunk being sent has reported its stall.
    reported: bool,
}

impl CircuitSendWatch {
    fn new(
        circuit: CircuitKey,
        event_tx: mpsc::UnboundedSender<TransportEvent>,
        unresponsive: std::sync::Arc<UnresponsiveGate>,
        watchdog_tx: mpsc::UnboundedSender<WatchdogNotice>,
    ) -> Self {
        Self {
            circuit,
            event_tx,
            unresponsive,
            watchdog_tx,
            reported: false,
        }
    }
}

impl SendWatch for CircuitSendWatch {
    fn stalled(&mut self) -> OnStall {
        // A client that is done waits this long for a server to take more.
        if self.unresponsive.circuit.is_finished() {
            return OnStall::Stop;
        }
        // The read echo watchdog remains the sole owner of declaring a
        // circuit dead, so nothing is lost by restarting on a busy one. Nor
        // on one that has reported, which C's `noRestart` would leave with
        // no watchdog to see the client finish.
        let (server_addr, priority) = self.circuit;
        if !self.reported {
            self.reported = self.unresponsive.send_timeout(
                &self.event_tx,
                server_addr,
                priority,
                &self.watchdog_tx,
            );
        }
        // Never give up on the socket. Recovery (`CircuitResponsive`) and
        // the dead-circuit close both belong to `read_loop`.
        OnStall::Resume
    }

    fn backlog_moved(&mut self) {
        self.reported = false;
        self.unresponsive.backlog_moved(&self.watchdog_tx);
    }
}

async fn write_loop<W: AsyncWrite + Unpin + Send + 'static>(
    mut writer: W,
    mut rx: mpsc::UnboundedReceiver<Vec<u8>>,
    io: std::sync::Arc<CircuitIo>,
    mut watch: CircuitSendWatch,
    conn_tmo: Duration,
) {
    // The send rule itself lives in `send_on_circuit`; what belongs here is
    // only this circuit's recovery from a stall. C `tcpSendWatchdog`
    // (`libca/tcpSendWatchdog.cpp:43-64`) fires after `connTMO` and calls
    // `iiu.sendTimeoutNotify` (`tcpiiu.cpp:879-940`), which marks the
    // circuit, puts the receive watchdog on its probe sequence and KEEPS the
    // socket. The send side never tears a circuit down — a
    // permanently dead one is closed by the RECEIVE watchdog (echo timeout in
    // `read_loop`).
    let mut batch = Vec::with_capacity(4096);
    let mut lens = Vec::new();
    let mut next = None;
    loop {
        let frame = match next.take() {
            Some(frame) => frame,
            None if io.all_queued() && rx.is_empty() => break,
            None => match rx.recv().await {
                Some(frame) => frame,
                None => break,
            },
        };
        lens.clear();
        lens.push(frame.len());
        let bytes = if frame.len() >= WRITE_BATCH {
            &frame
        } else {
            batch.clear();
            batch.extend_from_slice(&frame);
            while let Ok(more) = rx.try_recv() {
                if batch.len() + more.len() > WRITE_BATCH {
                    next = Some(more);
                    break;
                }
                batch.extend_from_slice(&more);
                lens.push(more.len());
            }
            &batch
        };
        let end = send_on_circuit(&mut writer, bytes, conn_tmo, &mut watch).await;
        match end {
            SendEnd::OnWire => {}
            SendEnd::Dead | SendEnd::Abandoned => return,
        }
        io.wrote(&lens);
    }
    // The client is done and all it queued is sent. Closing now, with updates
    // unread, would reset the connection, and a server drops what it has yet
    // to read on a reset: half-close, as C does, and let `read_loop` end the
    // circuit at the server's close.
    use tokio::io::AsyncWriteExt;
    let closed =
        epics_base_rs::runtime::task::timeout(close_bound(conn_tmo), writer.shutdown()).await;
    drop(writer);
    if let Ok(Ok(())) = closed {
        epics_base_rs::runtime::task::sleep(CLOSE_LINGER).await;
    }
}

/// How long a finished circuit waits for the server to close its side: as C
/// for its receive thread (`tcpiiu.cpp:205`). A server busy for less than this
/// still gets the puts it has not read.
const CLOSE_LINGER: Duration = Duration::from_secs(30);

/// How long `write_loop` waits for a finished circuit's send side to close.
fn close_bound(conn_tmo: Duration) -> Duration {
    conn_tmo.saturating_mul(CLOSE_SENDS)
}

/// How long a finished circuit can last once it has a last chunk to send or
/// waits for the states a put is held for: that wait, the chunk, the flush
/// after it, which TLS sends in, the close and the linger, each as long as it
/// may be.
pub(super) fn finish_bound(conn_tmo: Duration) -> Duration {
    conn_tmo
        .saturating_mul(3)
        .saturating_add(close_bound(conn_tmo))
        .saturating_add(CLOSE_LINGER)
}

/// The most queued frames `write_loop` copies into one write: C's early
/// flush threshold, four `comBuf`s (`comQueSend.h:227-230`). C writes its
/// queue one `comBuf` at a time and counts each off as it goes
/// (`tcpiiu.cpp:1671-1699`); a frame this long goes out on its own, uncopied.
const WRITE_BATCH: usize = 4 * crate::protocol::COM_BUF_SIZE;

/// The least room a data circuit's read gets — C libca's `comBufSize`.
const READ_ROOM: usize = crate::protocol::COM_BUF_SIZE;

/// `buf` with `room` to spare: grown in its own allocation when nothing else
/// holds a view of it, and copied into a new one only while a body split off
/// it is held, as `Vec::from` would copy it there by an allocation that cannot
/// fail softly. `false` when the allocator refuses, `buf` then released.
fn regrow(buf: &mut BytesMut, room: usize) -> bool {
    let mut grown = match std::mem::take(buf).freeze().try_into_mut() {
        Ok(unique) => Vec::from(unique),
        Err(shared) => {
            let mut copy = Vec::new();
            let Some(want) = shared.len().checked_add(room) else {
                return false;
            };
            if copy.try_reserve_exact(want).is_err() {
                return false;
            }
            copy.extend_from_slice(&shared);
            copy
        }
    };
    if grown.try_reserve_exact(room).is_err() {
        return false;
    }
    *buf = BytesMut::from(Bytes::from(grown));
    true
}

/// Raises, as a circuit's read loop ends however it ends, the count of
/// server exceptions its gate folded since it last admitted a read.
struct RaiseFolded<'a> {
    exceptions: &'a std::sync::Arc<super::types::ExceptionGate>,
    event_tx: &'a mpsc::UnboundedSender<TransportEvent>,
    fence: &'a std::sync::Arc<super::types::DeliveryFence>,
}

impl Drop for RaiseFolded<'_> {
    fn drop(&mut self) {
        if let Some((ticket, folded)) = self.exceptions.end() {
            let _ = self.event_tx.send(TransportEvent::ServerException {
                exception: Box::new(self.exceptions.folded_exception(folded)),
                channel: None,
                delivery: self.fence.forward(),
                ticket,
                applied: super::types::applying().0,
            });
        }
    }
}

#[allow(clippy::too_many_arguments)]
async fn read_loop<R: AsyncRead + Unpin + Send + 'static>(
    mut reader: R,
    server_addr: SocketAddr,
    priority: u8,
    event_tx: mpsc::UnboundedSender<TransportEvent>,
    // The circuit's send side and tables, which each channel created on it
    // is handed whole.
    writer: DirectServerWriter,
    mut watchdog_notices: mpsc::UnboundedReceiver<WatchdogNotice>,
    unresponsive: std::sync::Arc<UnresponsiveGate>,
    bytes_pending_in_os: OsRecvQueueProbe,
    mut watchdog: CircuitWatchdog,
) {
    // Helper: emit an echo (or pre-v4.3 READ_SYNC) request. Used on idle
    // expiry, on a send timeout, and on the unresponsive transition (C
    // `unresponsiveCircuitNotify` sets `echoRequestPending`, `tcpiiu.cpp:908`).
    fn send_echo(writer: &DirectServerWriter, frame: ProbeFrame) -> Result<(), ()> {
        writer.send_frame(frame.bytes().to_vec()).map_err(|_| ())
    }

    let io = &writer.io;
    // The socket is read straight into `accumulated`. `awaiting` is what the
    // message at its head still lacks once that message's header is in and
    // its body accepted, which sizes the room ([`RecvBodyPolicy::make_room`]).
    let mut accumulated = BytesMut::new();
    let mut awaiting = 0usize;
    // Every subscription update this circuit forwards, so a reply read after
    // it waits for its delivery ([`super::types::Answer`]).
    let fence = super::types::DeliveryFence::new(io.queue().clone());
    // Server exceptions queued on the lane and not yet raised.
    let exceptions = super::types::ExceptionGate::new(server_addr);
    let _raise_folded = RaiseFolded {
        exceptions: &exceptions,
        event_tx: &event_tx,
        fence: &fence,
    };
    // C `tcpiiu::processIncoming`'s receive-side body limit and its
    // ignore-don't-close policy — see [`RecvBodyPolicy`], shared with the
    // name-service circuit's reader.
    let mut body_policy = RecvBodyPolicy::new();
    // The idle period, the probe window, the armed/cancelled state, the
    // beacon-anomaly flag and libca Issue #190's suspend detection all live in
    // [`CircuitWatchdog`], which `split_circuit` handed us — the same rule the
    // name-service circuit's reader runs. Nothing about the liveness bound is
    // decided here.
    // libca flow control (C `tcpRecvThread::run`, `tcpiiu.cpp:543-572`).
    // `contig_recv_msg_count` counts consecutive receive frames that each
    // left bytes still unread in the OS socket buffer; once it reaches
    // `max_contiguous_frames()` the circuit is "busy" and we ask the server
    // to stop sending monitors. The moment the socket reads clean the count
    // resets and, if busy, flow control lifts immediately — C's comment:
    // "if no bytes are pending then we must immediately switch off flow
    // control w/o waiting for more data to arrive" (`tcpiiu.cpp:559-561`).
    //
    // C splits this across two flags — `busyStateDetected` (recv thread) and
    // `flowControlActive` (send thread) — only because two threads observe
    // it. Here one loop both detects the transition and queues the frame, so
    // one flag carries the whole state and every edge emits exactly one
    // request.
    let max_contig_frames = crate::protocol::max_contiguous_frames();
    let mut contig_recv_msg_count: usize = 0;
    let mut flow_control_active = false;
    // The size of the read whose flow-control sample is owed. It is paid at
    // the loop top, which every `continue` reaches, so no path through a
    // read's messages skips it: C samples every buffer `processIncoming`
    // accepted, the bytes it drained with `removeBytes` included.
    let mut owed_sample: Option<usize> = None;
    let mut notices_open = true;
    // C `claim_ciu_reply` (`rsrv/camessage.c:1149-1172`) emits the
    // CA_PROTO_ACCESS_RIGHTS frame BEFORE the CA_PROTO_CREATE_CHAN
    // reply on the same TCP stream. The coordinator's
    // `AccessRightsChanged` handler at `mod.rs:2531` looks up the
    // channel by cid — but the channel doesn't exist in the
    // coordinator's map until `ChannelCreated` arrives second. So
    // the access bits get silently dropped, and the
    // `ChannelCreated` event hard-coded `AccessRights::from_u32(0x3)`
    // (full READ+WRITE) regardless of what the server actually
    // granted. Result: a Rust client against a read-only PV could
    // attempt writes that the server rejects later (ECA_NOWTACCESS),
    // instead of refusing them client-side from the access cache.
    //
    // Stash by cid; consumed when the matching CREATE_CHAN reply
    // arrives. If multiple ACCESS_RIGHTS frames arrive between
    // CREATE_CHAN cycles (rare but legal — server may emit
    // mid-stream on ACF reload), only the most recent is kept.
    let mut pending_access: std::collections::HashMap<u32, AccessRights> =
        std::collections::HashMap::new();
    // cids the server has acknowledged via CREATE_CHAN. An
    // ACCESS_RIGHTS frame for a known cid is a *post-create* update
    // (ACF reload, server-side rule change) and must fire the event.
    // An ACCESS_RIGHTS frame for an unknown cid is a *pre-create*
    // stash — the matching CREATE_CHAN reply consumes it and the
    // ChannelCreated event already carries the access, so no
    // AccessRightsChanged is needed in that path. Pre-fix Rust
    // emitted the event in both cases; combined with the stash
    // cap, a stray-ACCESS_RIGHTS-flood from a hostile server loaded
    // the unbounded event_tx mpsc one message per stray frame even
    // though the coordinator's downstream filter dropped them all.
    let mut known_cids: std::collections::HashSet<u32> = std::collections::HashSet::new();
    // rate-limit the cap-hit warning so a hostile flood does
    // not also flood the logs. One warn per circuit lifetime is
    // enough — the metric `ca_client_pending_access_evictions_total`
    // carries the running count for observability.
    let mut cap_warned = false;
    // The application of the last event a frame owed. A frame that only
    // hands the coordinator an event does not wait for it, as the coordinator
    // applies its events in order: an ACF reload's run of ACCESS_RIGHTS waits
    // once, at the next frame that delivers anything itself.
    let mut owed: Option<super::types::Applying> = None;

    // The watchdog deadline is the state and the watchdog owns the one timer
    // that waits for it ([`CircuitWatchdog::due`]). This is what makes the
    // libca model expressible: we extend the watchdog deadline on healthy
    // beacons and on data arrival, and we leave it untouched on anomaly
    // beacons so the timer still expires on its original schedule. The seam is
    // not optional here: on the RTEMS target this loop runs with no tokio
    // reactor in the process, and `tokio::time::sleep_until` panics the task
    // instead of firing (§11.1).
    loop {
        // Refresh the suspend-detection anchor at the top of each loop
        // iteration. When the sleep branch wakes, the wall-clock skip since
        // this point reveals whether the host was suspended during the await.
        watchdog.note_iteration();
        // What `ca_receive_watchdog_delay` reads is the deadline this
        // iteration parks on.
        io.show_watchdog(watchdog.expiry());
        // Not processing a message while parked in `select!` (blocked in
        // the socket read / watchdog / beacon wait). C `_receiveThreadIsBusy`
        // is false here; the send watchdog may mark the circuit unresponsive
        // if a send also stalls. Set true only across message processing
        // below (after data arrives).
        unresponsive.idle();
        // libca flow control, once per received frame, after the frame's
        // messages have been processed (C `tcpiiu.cpp:543-572`). C receives
        // into `comBufSize` buffers, one frame each, and its trigger is scaled
        // in them (`cac.cpp:233-237`), so a read counts one frame per buffer
        // it would have filled.
        //
        // Key on the OS socket buffer, never on how far behind the
        // application is. A consumer that stops polling its `MonitorHandle`
        // must not be able to hold `EVENTS_OFF` down for every *other*
        // subscription on the circuit — and it cannot, because the moment
        // this socket reads clean, flow control lifts.
        if let Some(read) = owed_sample.take() {
            let want_flow_control = if bytes_pending_in_os() {
                if !flow_control_active {
                    contig_recv_msg_count =
                        contig_recv_msg_count.saturating_add(read.div_ceil(READ_ROOM));
                }
                contig_recv_msg_count >= max_contig_frames
            } else {
                // "if no bytes are pending then we must immediately switch off
                // flow control w/o waiting for more data to arrive"
                // (`tcpiiu.cpp:559-561`).
                contig_recv_msg_count = 0;
                false
            };
            if want_flow_control != flow_control_active {
                let cmd = if want_flow_control {
                    CA_PROTO_EVENTS_OFF
                } else {
                    CA_PROTO_EVENTS_ON
                };
                if writer
                    .send_frame(CaHeader::new(cmd).to_bytes().to_vec())
                    .is_err()
                {
                    return;
                }
                flow_control_active = want_flow_control;
            }
        }
        if !body_policy.make_room(server_addr, &mut accumulated, &mut awaiting) {
            return;
        }
        let read = tokio::select! {
            // No `biased;` — let tokio randomize. With three
            // branches (watchdog notices, sleep expiry, data read)
            // a fixed priority would risk starving whichever lost
            // — initially we tried `biased` favoring the beacon
            // branch and realized that under a beacon flood it
            // could starve the data path, which is exactly the
            // failure mode we wanted to avoid. tokio's default
            // randomized polling gives uniform fairness without
            // any cleverness on our part.
            notice = watchdog_notices.recv(), if notices_open => {
                match notice {
                    #[cfg(ca_beacon_monitor)]
                    Some(WatchdogNotice::BeaconAnomaly) => {
                        // libca beaconAnomalyNotify: set sticky flag,
                        // do NOT touch the deadline. The watchdog
                        // will expire on schedule and probe then —
                        // matches libca's "be careful about using
                        // beacons to reset the connection time out
                        // watchdog until we have received a ping
                        // response" comment in tcpRecvWatchdog.cpp.
                        watchdog.beacon_anomaly();
                    }
                    #[cfg(ca_beacon_monitor)]
                    Some(WatchdogNotice::BeaconArrival) => {
                        // libca beaconArrivalNotify: refresh the
                        // deadline only when we trust beacons (no
                        // anomaly outstanding) and aren't already
                        // probing.
                        watchdog.beacon_arrived();
                    }
                    Some(WatchdogNotice::SendTimeout | WatchdogNotice::SendBacklogProgress) => {
                        let frame = ProbeFrame::for_minor(io.server_minor());
                        if unresponsive.answer_send_side(&mut watchdog, frame)
                            && send_echo(&writer, frame).is_err()
                        {
                            return;
                        }
                    }
                    None => {
                        // Every sender is gone — shutdown in progress.
                        // Stop polling this branch so we don't busy-loop
                        // on Ready(None).
                        notices_open = false;
                    }
                }
                continue;
            }
            // Watchdog deadline expired. Disabled while the watchdog is
            // cancelled (C: unresponsive circuit, timer not restarted).
            () = watchdog.due(), if watchdog.is_armed() => {
                let frame = ProbeFrame::for_minor(io.server_minor());
                // What the send side did before this expiry moved the deadline.
                let due = watchdog.expiry();
                if unresponsive.answer_send_side(&mut watchdog, frame)
                    && send_echo(&writer, frame).is_err()
                {
                    return;
                }
                if watchdog.expiry() != due {
                    continue;
                }
                match watchdog.expired(frame) {
                WatchdogExpiry::Unresponsive => {
                    // Echo timeout. C `tcpRecvWatchdog::expire` with
                    // `probeResponsePending` set calls `receiveTimeoutNotify`
                    // and returns `noRestart` (`tcpRecvWatchdog.cpp:54-81`).
                    // That routes to `tcpiiu::unresponsiveCircuitNotify`
                    // (`tcpiiu.cpp:890-941`), which marks the circuit
                    // unresponsive, re-arms `echoRequestPending` so one more
                    // probe departs on the send thread, cancels BOTH
                    // watchdogs, raises `ECA_UNRESPTMO` — and KEEPS the
                    // socket. The circuit is torn down only on a genuine
                    // socket error (`tcpiiu.cpp:586-601`), i.e. the
                    // `Ok(0) | Err(_)` read arm below.
                    //
                    // So: perform the one-shot unresponsive transition
                    // (shared with the send watchdog via the gate — only the
                    // winning transition emits, and only it probes, as only
                    // C's transition sets `echoRequestPending`), and let the
                    // watchdog stay DISARMED. The probe's answer is the
                    // recovery: a late one earns another probe, whose answer
                    // re-arms the deadline and emits the sole
                    // `CircuitResponsive`. A server that goes quiet
                    // for minutes and comes back keeps its circuit, its
                    // channels and its subscriptions, with no re-search.
                    let (mark, applying) =
                        unresponsive.mark_unresponsive(&event_tx, server_addr, priority);
                    if mark.newly && send_echo(&writer, frame).is_err() {
                        return;
                    }
                    if let Some(applying) = applying {
                        applying.wait().await;
                    }
                    continue;
                }
                // Idle expired — send echo heartbeat. The deadline
                // path itself doesn't read the beacon-anomaly flag; the
                // flag's job is upstream, in the beacon-arrival
                // branch, where it gates whether healthy beacons
                // refresh the deadline. By the time we get here on
                // an anomaly-flagged circuit, that gating has
                // already kept the deadline at its original value
                // long enough for it to expire on the schedule it
                // would have had without any beacons at all.
                WatchdogExpiry::SendEcho { suspend_wake, wall_skip } => {
                    if send_echo(&writer, frame).is_err() {
                        return;
                    }
                    if suspend_wake {
                        tracing::info!(
                            server = %server_addr,
                            wall_skip_secs = wall_skip.as_secs(),
                            "suspend wake detected; probing with shortened echo timeout"
                        );
                    }
                    continue;
                }
                }
            }
            // Data from the server. The future is rebuilt every iteration
            // and that is safe for any `R`, TLS included, which is worth
            // stating because this arm was once accused of the 30 s TLS
            // stall: `CA_RL_TRACE` on this loop showed it parked with zero
            // bytes arriving, because `write_loop` had not flushed and the
            // peer had been told nothing. Two facts, checked rather than
            // assumed. `AsyncReadExt::read_buf`'s future holds nothing but
            // the two borrows (tokio 1.54.1 `io/util/read_buf.rs`), so a
            // branch that loses the race drops it with no state in it; and
            // `tokio_rustls`'s `poll_read` consults `session.reader()` even
            // when the socket poll came back `Pending` (tokio-rustls 0.25.0
            // `common/mod.rs`), so decrypted plaintext is never stranded
            // behind a `Pending` waiting for a socket that has no more bytes.
            read_result = reader.read_buf(&mut accumulated) => {
                match read_result {
                    Ok(0) | Err(_) => return,
                    Ok(n) => n,
                }
            }
        };

        // Busy across the message processing that follows (C
        // `_receiveThreadIsBusy = true`, `tcpiiu.cpp:494`); the next
        // loop-top store clears it (C sets false at :526). While set, a
        // concurrent send stall in `write_loop` restarts its watchdog rather
        // than marking this live circuit unresponsive.
        if let Some(applying) = unresponsive.busy() {
            applying.wait().await;
        }
        watchdog.message_arrived();
        owed_sample = Some(read);

        // Bytes owed to an already-refused oversize message are consumed
        // before framing resumes (C `recvQue.removeBytes`, see
        // [`RecvBodyPolicy::arrived`]).
        accumulated.advance(body_policy.arrived(accumulated.len()));
        if body_policy.draining() {
            continue;
        }

        // C `tcpiiu::processIncoming` answers every definitively malformed
        // message with `false`, and its caller answers that with
        // `initiateAbortShutdown` (`tcpiiu.cpp:515-525`). One exit here, so a
        // malformed case cannot be added that logs the peer and keeps reading
        // from it. Out of line and cold, so the per-frame path keeps its
        // registers.
        #[cold]
        #[inline(never)]
        fn close_circuit(server_addr: SocketAddr, reason: &FrameError) {
            epics_libcom_rs::stderr_println!("CA: {server_addr}: {reason}, closing");
        }

        let mut offset = 0;
        awaiting = 0;
        loop {
            // The shared framing step (`next_frame`) — "await more bytes" and
            // "this peer is definitively malformed" are its answer, not this
            // loop's, so the name-service circuit's reader cannot drift away
            // from these rules again (§6 C2).
            let (hdr, hdr_size, actual_post, frame_len) = match next_frame(&accumulated[offset..]) {
                Frame::Incomplete => break,
                Frame::Malformed(e) => {
                    // C `tcpiiu.cpp::processIncoming:1197-1202` closes the
                    // connection on either a header it cannot parse or a
                    // misaligned `m_postsize`. Silently rounding the latter
                    // via `align8` (the prior behavior) lets a malicious
                    // server desync our framer; drop the circuit so the
                    // reconnect loop rebuilds from a clean state.
                    close_circuit(server_addr, &e);
                    return;
                }
                Frame::Header {
                    hdr,
                    hdr_size,
                    body_len,
                    len,
                } => (hdr, hdr_size, body_len, len),
            };

            // C `tcpiiu::processIncoming` (`tcpiiu.cpp:1269-1283`): a body the
            // circuit's cache cannot hold is IGNORED — logged once, drained
            // with `recvQue.removeBytes`, circuit kept. Unreachable with C's
            // default (no limit), which is the whole point: a C client reads
            // a 33 MB waveform from a C IOC without complaint, so ours must
            // too. The rule itself lives in [`RecvBodyPolicy`].
            let Some(msg_len) = body_policy.admit(server_addr, actual_post, frame_len) else {
                offset += body_policy.refuse(frame_len, accumulated.len() - offset);
                if body_policy.draining() {
                    break;
                }
                continue;
            };

            let present = accumulated.len() - offset;
            if msg_len > present {
                awaiting = msg_len - present;
                break;
            }

            let msg = &accumulated[offset..offset + msg_len];
            let body = &msg[hdr_size..];

            if !matches!(
                hdr.cmmd,
                CA_PROTO_CREATE_CHAN | CA_PROTO_ACCESS_RIGHTS | CA_PROTO_SERVER_DISCONN
            ) && let Some(owed) = owed.take()
            {
                owed.wait().await;
            }
            match hdr.cmmd {
                CA_PROTO_VERSION => {
                    // `versionRespNotify` keeps `m_count`, an annex's included.
                    io.set_server_minor(crate::protocol::declared_minor(&hdr));
                }
                CA_PROTO_ACCESS_RIGHTS => {
                    let access = AccessRights::from_u32(hdr.available);
                    // Stash for the next CREATE_CHAN reply on this
                    // cid (C orders ACCESS_RIGHTS first; the
                    // coordinator's update-by-cid is a no-op
                    // pre-channel).
                    //
                    // bound the stash size. C `libca/cac.cpp:
                    // 1121-1136` `accessRightsRespAction` looks up by
                    // m_cid and silently returns if not found — never
                    // accumulates state. Pre-fix Rust grew the map on
                    // every ACCESS_RIGHTS frame, so a misbehaving /
                    // hostile server emitting ACCESS_RIGHTS for cids
                    // that never get named in CREATE_CHAN leaked one
                    // entry per frame for the circuit's lifetime.
                    // 1024 is well past the per-client channel cap
                    // any realistic deployment hits; well below the
                    // memory pressure threshold.
                    // post-create ACCESS_RIGHTS goes straight
                    // to the coordinator as an update event; the
                    // pre-create path stashes for the CREATE_CHAN
                    // consumer (which folds it into ChannelCreated).
                    if known_cids.contains(&hdr.cid)
                        || !Claim::for_minor(io.server_minor()).awaits_reply()
                    {
                        owed = Some(send_owing(&event_tx, |applied| {
                            TransportEvent::AccessRightsChanged(Box::new(
                                super::types::AccessRightsUpdate {
                                    cid: hdr.cid,
                                    access,
                                    circuit: io.clone(),
                                    applied,
                                },
                            ))
                        }));
                    } else {
                        // bound the stash size. C
                        // `libca/cac.cpp:1119-1134`
                        // `accessRightsRespAction` looks up by m_cid
                        // and silently returns if not found — never
                        // accumulates. 1024 is well past the per-
                        // client channel cap any realistic deployment
                        // hits; well below memory pressure.
                        const PENDING_ACCESS_CAP: usize = 1024;
                        if pending_access.len() >= PENDING_ACCESS_CAP {
                            if let Some(&victim) = pending_access.keys().next() {
                                pending_access.remove(&victim);
                                metrics::counter!("ca_client_pending_access_evictions_total")
                                    .increment(1);
                                // log the cap-hit ONCE per
                                // circuit so operators can correlate
                                // with a misbehaving server. C never
                                // accumulates so this condition can't
                                // exist in C; we mirror C's silent-
                                // on-unknown-cid behaviour at steady
                                // state but surface the new failure
                                // mode (cap exceeded) at warn level.
                                if !cap_warned {
                                    cap_warned = true;
                                    tracing::warn!(
                                        target: "epics_ca_rs::client::transport",
                                        cap = PENDING_ACCESS_CAP,
                                        "pending_access cap reached — server is emitting \
                                         ACCESS_RIGHTS for cids no CREATE_CHAN names; oldest \
                                         entry evicted. Further evictions are silent; see \
                                         metric ca_client_pending_access_evictions_total"
                                    );
                                }
                            }
                        }
                        pending_access.insert(hdr.cid, access);
                    }
                }
                CA_PROTO_CREATE_CHAN => {
                    // Consume the stashed ACCESS_RIGHTS for this cid
                    // if any (C `claim_ciu_reply` always emits one
                    // first; falls back to NoAccess if missing —
                    // defensive default since we can't assume
                    // RW on an open channel).
                    let access = pending_access
                        .remove(&hdr.cid)
                        .unwrap_or(AccessRights::from_u32(0));
                    let sid = Claim::for_minor(io.server_minor()).reply_sid(&hdr);
                    owed = Some(send_owing(&event_tx, |applied| {
                        let event = connect_event(
                            hdr.cid,
                            sid,
                            (hdr.data_type, hdr.actual_count()),
                            access,
                            (server_addr, priority),
                            &writer,
                            applied,
                        );
                        if matches!(event, TransportEvent::ChannelCreated(_)) {
                            // now that the server has named this cid,
                            // subsequent ACCESS_RIGHTS frames for it are
                            // legitimate post-create updates that must fire
                            // AccessRightsChanged.
                            known_cids.insert(hdr.cid);
                        }
                        event
                    }));
                }
                CA_PROTO_READ_NOTIFY => {
                    // Direct dispatch to the in-flight read registry
                    // (Option C Phase A) — bypasses the coordinator's
                    // `tokio::select!` loop. Plain scalar reads are
                    // decoded here so the hot path does not allocate
                    // one payload Vec per response.
                    let ioid = hdr.available;
                    // The answer is built after the table lock is released:
                    // decoding a large array must not hold up the circuit's
                    // other gets.
                    match io.claim_read(ioid) {
                        // Circuit-recovery re-subscribe (C
                        // `tcpiiu::subscriptionUpdateRequest`): the reply is
                        // the subscription's post-recovery value, not a get
                        // result — route it to the monitor callback exactly
                        // as C does by issuing the request under the
                        // subscription's own id.
                        Some(ReadClaim::Subscription(subid)) if hdr.cid == ECA_NORMAL => {
                            deliver_update(io, &fence, &event_tx, subid, |sink| {
                                sink.data(hdr.data_type, hdr.actual_count(), body)
                            });
                        }
                        Some(ReadClaim::Get(mode, tx)) if hdr.cid == ECA_NORMAL => {
                            let _ = tx.send(Answer::new(
                                make_read_reply(mode, hdr.data_type, hdr.actual_count(), body),
                                fence.point(),
                            ));
                        }
                        Some(ReadClaim::Ordered(done)) if hdr.cid == ECA_NORMAL => {
                            let result = make_read_reply(
                                ReadReplyMode::Raw,
                                hdr.data_type,
                                hdr.actual_count(),
                                body,
                            );
                            answer_ordered(io, &fence, done, result);
                        }
                        // libca `cac::readNotifyRespAction` passes the
                        // server's exact ECA code to `pmiu->exception`
                        // (the C server stamps `m_cid = ECA_GETFAIL` on a
                        // GET failure via `cas_set_header_cid`); `Protocol`
                        // would re-derive every code from the direction
                        // alone, so `ECA_NORDACCESS` would come back out
                        // as the generic `ECA_GETFAIL`.
                        claim => fail_read(claim, hdr.cid, io, &event_tx, &fence),
                    }
                }
                CA_PROTO_WRITE_NOTIFY => {
                    // Direct dispatch to this circuit's write table. Mirrors
                    // the read path: the originating `ch.put()` task is
                    // awaiting the oneshot we resolve here, and `hdr.cid`
                    // carries the ECA status.
                    //
                    // libca `cac::writeNotifyRespAction` (`cac.cpp:846-862`
                    // at R7.0.10) completes on `hdr.m_cid == ECA_NORMAL` and
                    // hands *every* other status to `pmiu->exception(guard,
                    // *this, hdr.m_cid, "write notify request rejected")` —
                    // one fixed context string for all of them. That status
                    // reaches the user unmapped: `netWriteNotifyIO::exception`
                    // (`netWriteNotifyIO.cpp:85-95`) forwards it verbatim and
                    // `putCallback::exception` (`putCallback.cpp:65-85`)
                    // assigns `args.status = status`. The one distinction
                    // libca draws on this path is for a *locally* generated
                    // status — `ECA_CHANDESTROY` at `putCallback.cpp:70`
                    // suppresses the callback entirely — never for a
                    // server-sent one.
                    //
                    // `WriteFailed(status)` is therefore the port of that
                    // behaviour and not a lossy fold: the code the C IOC
                    // varies is preserved and round-trips through
                    // `CaError::to_eca_status` (`epics-base-rs/src/error.rs`).
                    // The server-sent status worth naming here is
                    // `ECA_PUTCBINPROG` ("Put callback timed out",
                    // `caerr.h:174`), which `rsrv/camessage.c:1701` sends from
                    // `write_notify_action` (`:1634`) when a second
                    // put-callback arrives while the first is still busy. It
                    // is the only `ECA_PUTCBINPROG` sender in the C tree, and
                    // no libca *client* source mentions the constant at all,
                    // so a distinct Rust variant for it would be a deviation
                    // rather than parity. A caller that wants the text calls
                    // `protocol::eca_message(status)`, the same route
                    // `ca_message` gives a C caller.
                    let status = hdr.cid;
                    answer_write(io, &fence, hdr.available, || {
                        // `ECA_NORMAL` is `defmsg(CA_K_SUCCESS, 0) == 1`, so
                        // the `status == 1` this used to test alongside it was
                        // the same test written twice.
                        if status == ECA_NORMAL {
                            Ok(())
                        } else {
                            Err(super::types::server_failure(
                                status,
                                epics_base_rs::error::CaError::WriteFailed,
                            ))
                        }
                    });
                }
                CA_PROTO_EVENT_ADD => {
                    // libca `cac::eventAddRespAction` (`cac.cpp:967-970`)
                    // gates the data delivery on `hdr.m_cid ==
                    // ECA_NORMAL`. The CA server uses non-NORMAL m_cid
                    // values on monitor frames to deliver out-of-band
                    // status to the subscriber — specifically
                    // `rsrv/camessage.c::no_read_access_event` emits
                    // ECA_NORDACCESS with a zeroed payload of full
                    // DBR size when read access for an active
                    // subscription is denied (e.g. after an ACF
                    // reload that revokes the client's identity).
                    // Without the gate, Rust would parse the zeroed
                    // payload as legitimate data and surface
                    // `value = 0` to the subscriber — silent
                    // "successful read of zero" instead of an access
                    // denial.
                    //
                    // The Rust SERVER tears down subscriptions on
                    // NoAccess, so Rust ↔ Rust never hits
                    // this path. But Rust client ↔ C IOC does — C IOC
                    // delivers the no-read-access frame instead of
                    // tearing down. Gate matches libca.
                    //
                    // C `libca/cac.cpp::eventRespAction()`
                    // returns immediately when `!hdr.m_postsize`,
                    // BEFORE the status/payload handling. Rsrv's
                    // `event_cancel_reply` intentionally sends a
                    // zero-payload `CA_PROTO_EVENT_ADD` confirmation;
                    // treating it as monitor data or as a status
                    // error surfaces the cancel ack as a bogus
                    // monitor event in the rare race where the
                    // subscription record is still present. The
                    // `if/else if/else` chain below skips the entire
                    // monitor delivery path when this is set — the
                    // outer `offset += msg_len` still advances.
                    if actual_post == 0 {
                        // zero-payload EVENT_ADD = cancel ack, drop silently
                    } else if hdr.cid != ECA_NORMAL {
                        // libca `cac::eventAddRespAction`
                        // (`cac.cpp:971-975`): when the monitor frame
                        // carries a non-NORMAL status, drop the
                        // (zeroed) payload but route the status
                        // through the per-subscription exception
                        // callback. Pre-fix Rust just warn+dropped,
                        // so e.g. an ECA_NORDACCESS from a C IOC's
                        // `no_read_access_event` (sent when an ACF
                        // reload revoked read access on an active
                        // subscription) was invisible to the
                        // subscriber. The bogus zeroed payload is
                        // still discarded — only the status is
                        // delivered — because libca only invokes
                        // `pmiu->exception(status)`, never the
                        // completion callback, on this path.
                        tracing::warn!(
                            server = %server_addr,
                            subid = hdr.available,
                            status = hdr.cid,
                            "MONITOR status error (libca: routes through subscription exception callback)"
                        );
                        metrics::counter!("ca_client_monitor_status_drops_total").increment(1);
                        deliver_update(io, &fence, &event_tx, hdr.available, |sink| {
                            sink.status(hdr.cid)
                        });
                    } else {
                        deliver_update(io, &fence, &event_tx, hdr.available, |sink| {
                            sink.data(hdr.data_type, hdr.actual_count(), body)
                        });
                    }
                }
                CA_PROTO_ECHO | CA_PROTO_READ_SYNC => {
                    // The probe's answer: the one frame that ends a probe,
                    // and with it an unresponsive episode, whichever watchdog
                    // opened it. Never echoed back; only the server echoes.
                    let frame = ProbeFrame::for_minor(io.server_minor());
                    if unresponsive.answer_send_side(&mut watchdog, frame)
                        && send_echo(&writer, frame).is_err()
                    {
                        return;
                    }
                    match watchdog.probe_answered(frame) {
                        ProbeAnswer::Unsolicited => {}
                        ProbeAnswer::OnTime => {
                            if let Some(applying) =
                                unresponsive.mark_responsive(&event_tx, server_addr, priority)
                            {
                                applying.wait().await;
                            }
                        }
                        ProbeAnswer::Late => {
                            if send_echo(&writer, frame).is_err() {
                                return;
                            }
                        }
                    }
                }
                CA_PROTO_CREATE_CH_FAIL => {
                    let _ = event_tx.send(TransportEvent::CreateChFail {
                        cid: hdr.cid,
                        circuit: writer.io.clone(),
                    });
                }
                CA_PROTO_ERROR => {
                    // CA_PROTO_ERROR wire layout per C `vsend_err`
                    // (`rsrv/camessage.c:139-223`):
                    //   resp.m_cid       = channel cid (or
                    //                      0xFFFFFFFF for non-channel-
                    //                      scoped commands like SEARCH
                    //                      or unknown-cmd reject)
                    //   resp.m_available = ECA status code (caerr.h)
                    //   payload          = original 16-byte header copy
                    //                      + NUL-terminated diag msg
                    //
                    // libca `cac::exceptionRespAction`
                    // (`modules/ca/src/client/cac.cpp:1116`) passes
                    // `hdr.m_available` as the status to the per-cmd
                    // exception stub — `m_available` is authoritative.
                    //
                    // Commit 21240ad fixed the same field-swap on the
                    // Rust SERVER side; this round closes it on the
                    // Rust CLIENT side. Pre-fix Rust read `hdr.cid` as
                    // the ECA status, so a CA_PROTO_ERROR from a C IOC
                    // surfaced the channel cid as the user-facing
                    // `CaException.status` — the actual ECA code (and
                    // therefore the entire exception-callback contract)
                    // was wrong. Symptom: clients can't distinguish
                    // ECA_BADTYPE from ECA_NORDACCESS etc.
                    let eca_status = hdr.available;
                    // The echoed request, parsed once. A body too short for
                    // it is C's `return false` and therefore this circuit's
                    // end (`cac.cpp:1082-1101`); the port used to read each
                    // field behind its own length test and carry on with
                    // `None`, which left the operation that failed pending
                    // until its own timeout and left the circuit up for the
                    // next truncated frame.
                    //
                    // `diagnostic_at` also settles where the message text
                    // begins: the extended echo's 8-byte annex sits between
                    // the header copy and the string.
                    let Some(echo) = EchoedRequest::parse(body) else {
                        close_circuit(server_addr, &FrameError::ShortErrorEcho(actual_post));
                        return;
                    };
                    let msg = if actual_post > echo.diagnostic_at {
                        let msg_bytes = &body[echo.diagnostic_at..];
                        let end = msg_bytes
                            .iter()
                            .position(|&b| b == 0)
                            .unwrap_or(msg_bytes.len());
                        msg_bytes[..end].to_vec()
                    } else {
                        Vec::new()
                    };
                    // route to the in-flight operation registry
                    // matching the echoed request command. libca
                    // `cac::exceptionRespAction` (`cac.cpp:1079-1117`)
                    // dispatches by original command through
                    // `tcpExcepJumpTableCAC`; readNotifyExcep /
                    // writeNotifyExcep use `hdr.m_available` to
                    // complete and uninstall the pending IO callback
                    // so the user-facing `get()` / `put()` future
                    // surfaces the per-op error instead of timing
                    // out. Pre-fix Rust only fired the global
                    // exception hook here, leaving the per-op
                    // futures pending until their own timeout.
                    // `m_available` sits at offset 12 of the echoed header
                    // whichever form it is in: the extended annex is
                    // appended AFTER those 16 bytes.
                    let ioid = echo.available;
                    match echo.cmmd {
                        CA_PROTO_READ_NOTIFY => {
                            fail_read(io.claim_read(ioid), eca_status, io, &event_tx, &fence);
                        }
                        CA_PROTO_WRITE_NOTIFY => {
                            answer_write(io, &fence, ioid, || {
                                Err(super::types::server_failure(
                                    eca_status,
                                    epics_base_rs::error::CaError::ServerError,
                                ))
                            });
                        }
                        CA_PROTO_EVENT_ADD => {
                            // C `cac::eventAddExcep` (`cac.cpp:1027-1035`,
                            // jump-table entry at `cac.cpp:97`) routes the
                            // echoed EVENT_ADD's `m_available` (the
                            // subscription id) through
                            // `ioExceptionNotify` — the status reaches the
                            // subscription's exception callback and the
                            // subscription STAYS INSTALLED. Read/write use
                            // `ioExceptionNotifyAndUninstall` instead; the
                            // asymmetry is deliberate, because rsrv keeps
                            // re-posting the monitor (`camessage.c:515-524`
                            // emits this ERROR on every send-buffer-load
                            // failure while the circuit stays up), so the
                            // subscription must survive to receive the next
                            // attempt.
                            //
                            // `SubscriptionSink::status` is exactly that:
                            // delivers `Err(ServerError(status))` to the
                            // subscriber, `ECA_DISCONN` excepted, without
                            // removing the registry record.
                            deliver_update(io, &fence, &event_tx, ioid, |sink| {
                                sink.status(eca_status)
                            });
                        }
                        // EVENT_CANCEL confirmations have no per-op waiter;
                        // C maps them to `defaultExcep` (global exception
                        // hook only) — the `ServerError` event below.
                        _ => {}
                    }
                    // C ref: modules/ca/src/client/udpiiu.cpp:exceptionRespAction —
                    // commit a352865 routes the error prefix through ERL_ERROR
                    // (ANSI-colored "Error:" on TTYs). The Rust equivalent is
                    // tracing::error! which honors the configured subscriber's
                    // formatting (color, prefix, structured fields).
                    tracing::error!(
                        server = %server_addr,
                        eca = eca_status,
                        cmd = echo.cmmd,
                        msg = %String::from_utf8_lossy(&msg),
                        "CA server error",
                    );
                    // Raised on this circuit's lane queue, in its order, by
                    // the coordinator, which takes this event behind the
                    // updates read before it. Its delivery ticket holds the
                    // replies read after it until the handler has returned:
                    // libca raises it inside `executeResponse`
                    // (`cac.cpp:1082-1119`) before the next response, and a
                    // tool like `caput` exits on that readback. Past the
                    // circuit's bound of queued exceptions it is folded and
                    // counted, so the loop never waits on user code.
                    let frame = super::types::ServerErrorFrame {
                        eca_status,
                        original_request: echo.cmmd,
                        message: msg,
                        server_addr,
                        host: io.host.get(),
                        data_type: echo.data_type,
                        count: echo.count,
                    };
                    if let Some(exception) = super::types::server_exception(frame) {
                        // A plain write's channel is the cid its echoed
                        // `m_available` carries, which libca looks it up by
                        // (`cac::writeExcep`, `cac.cpp:1053`).
                        let channel =
                            (exception.op == super::types::CaOp::Put).then_some(echo.available);
                        if let Some((ticket, folded)) = exceptions.admit() {
                            if folded > 0 {
                                let ticket = ticket.clone();
                                send_applied(&event_tx, |applied| {
                                    TransportEvent::ServerException {
                                        exception: Box::new(exceptions.folded_exception(folded)),
                                        channel: None,
                                        delivery: fence.forward(),
                                        ticket,
                                        applied,
                                    }
                                })
                                .await;
                            }
                            send_applied(&event_tx, |applied| TransportEvent::ServerException {
                                exception: Box::new(exception),
                                channel,
                                delivery: fence.forward(),
                                ticket,
                                applied,
                            })
                            .await;
                        }
                    }
                }
                CA_PROTO_SERVER_DISCONN => {
                    // server retired this cid — drop it from
                    // the post-create set so a same-cid CREATE_CHAN
                    // reuse later in the circuit starts fresh.
                    known_cids.remove(&hdr.cid);
                    pending_access.remove(&hdr.cid);
                    owed = Some(send_owing(&event_tx, |applied| {
                        TransportEvent::ServerDisconnect {
                            cid: hdr.cid,
                            server_addr,
                            circuit: io.clone(),
                            applied,
                        }
                    }));
                }
                // The server's last word on a channel the client cleared,
                // which it names in `m_available` (`camessage.c:1966-1968`).
                CA_PROTO_CLEAR_CHANNEL => {
                    known_cids.remove(&hdr.available);
                    pending_access.remove(&hdr.available);
                }
                // opcodes that C `libca/cac.cpp:60-89`
                // dispatches through its TCP jump table but Rust
                // didn't have a per-opcode arm for. Rust once made
                // unknown opcodes lethal (close circuit), so
                // benign frames from a gateway / name-server
                // / legacy IOC ended up tearing the Rust circuit
                // down on every occurrence. Accept them here as
                // no-ops:
                //   * CA_PROTO_SEARCH (6) — used when a CA
                //     server doubles as a name server
                //     (EPICS_CA_NAME_SERVERS); libca routes via
                //     `tcpiiu::searchRespNotify` and our TCP
                //     search path already has a separate
                //     nameserver pipeline.
                //   * CA_PROTO_READ (3) — deprecated synchronous
                //     read response; libca handles via
                //     `cac::readRespAction`. Rust never sends
                //     CA_PROTO_READ (only READ_NOTIFY), so any
                //     reply on this opcode is informational.
                CA_PROTO_SEARCH | CA_PROTO_READ => {
                    tracing::trace!(
                        server = %server_addr,
                        cmd = hdr.cmmd,
                        "TCP no-op opcode received (libca-recognised, Rust ignores)"
                    );
                }
                unknown => {
                    // C `libca/cac.cpp::executeResponse()`
                    // dispatches unknown opcodes to
                    // `badTCPRespAction()`, which logs and returns
                    // false; `tcpiiu.cpp` treats
                    // `processIncoming() == false` as a protocol
                    // failure and calls `initiateAbortShutdown()`.
                    // Pre-fix Rust skipped unknown opcodes
                    // silently — a broken or hostile server could
                    // inject response frames that libca uses to
                    // tear down the circuit while Rust quietly
                    // advanced past them. Return, so the manager
                    // closes the circuit; the surrounding
                    // reconnect path will rebuild.
                    tracing::warn!(
                        server = %server_addr,
                        cmd = unknown,
                        "unknown TCP response opcode; closing circuit (C badTCPRespAction parity)"
                    );
                    metrics::counter!("ca_client_bad_tcp_response_total").increment(1);
                    return;
                }
            }

            offset += msg_len;
        }

        accumulated.advance(offset);
    }
}

// Host/tokio-only, and for one reason: these are **virtual-time** tests. They
// compress 30-50 s of watchdog arithmetic into microseconds with
// `#[tokio::test(start_paused = true)]`, which advances *tokio's* clock. The
// circuit path now takes its deadlines and its timeouts from the
// `runtime::task` seam (it has to — the RTEMS target has no tokio reactor for
// them to run on), and under `exec_backend` that seam is the delayed-callback
// timer on the real `std::time` clock, which `start_paused` cannot move. So
// under that feature these would wait out the wall clock rather than test
// anything, in the same way `server_connection_drop_tests` below is
// inapplicable there.
//
// What they cover — the deadline arithmetic itself — is backend-independent
// and is covered in the default configuration, which is where they run.
/// A frame the read loop answers with an event of its own. Written behind
/// the frames a test is about, its event says the loop has read them all: a
/// circuit's frames are handled in stream order.
#[cfg(test)]
mod read_barrier {
    use super::{CA_PROTO_CREATE_CH_FAIL, CaHeader, TransportEvent};

    const CID: u32 = 0xBA77_1E00;

    pub(super) fn frame() -> Vec<u8> {
        let mut hdr = CaHeader::new(CA_PROTO_CREATE_CH_FAIL);
        hdr.cid = CID;
        hdr.to_bytes().to_vec()
    }

    pub(super) fn is_answer(ev: &TransportEvent) -> bool {
        matches!(ev, TransportEvent::CreateChFail { cid: CID, .. })
    }
}

/// Test-only: a read loop's event channel whose events the coordinator's
/// stand-in applies as they arrive, so a loop waiting for that reads on
/// whether or not the test reads its events.
#[cfg(test)]
pub(super) fn applied_events() -> (
    mpsc::UnboundedSender<TransportEvent>,
    mpsc::UnboundedReceiver<TransportEvent>,
) {
    let (event_tx, mut raw) = mpsc::unbounded_channel::<TransportEvent>();
    let (applied_tx, applied_rx) = mpsc::unbounded_channel();
    epics_base_rs::runtime::task::Reactor::current()
        .expect("the test enters a reactor")
        .spawn(async move {
            while let Some(mut event) = raw.recv().await {
                event.apply();
                let _ = applied_tx.send(event);
            }
        });
    (event_tx, applied_rx)
}

#[cfg(all(test, tokio_backend))]
mod read_loop_tests {
    //! Virtual-time tests for the libca-style lazy-echo watchdog.
    //!
    //! `tokio::test(start_paused = true)` gives us a paused clock
    //! that auto-advances whenever all tasks are pending on time.
    //! That makes the deadline arithmetic deterministic: we can
    //! sleep the test thread to a specific virtual instant, inject
    //! beacon-arrival or data events, and assert what the read loop
    //! has produced by that point — without actual wall-clock
    //! waits that would make the test suite slow and flaky.
    //!
    //! All three tests run their watchdog on `TEST_CONN_TMO` (30 s).
    use super::*;
    use tokio::io::AsyncWriteExt;

    fn test_addr() -> SocketAddr {
        "127.0.0.1:5064".parse().unwrap()
    }

    /// Spin up a read loop wired to a duplex pipe (so the test can
    /// drive the "server" end), an event channel, a frame channel
    /// (where the read loop's outgoing echo requests land), and a
    /// beacon-arrival channel. Returns the handles the test needs.
    fn spawn_read_loop(
        io: std::sync::Arc<crate::client::types::CircuitIo>,
    ) -> (
        tokio::io::DuplexStream,                 // server end of pipe
        mpsc::UnboundedReceiver<TransportEvent>, // events emitted
        mpsc::UnboundedReceiver<Vec<u8>>,        // frames the loop wrote
        mpsc::UnboundedSender<WatchdogNotice>,   // watchdog inbox sender
        tokio::task::JoinHandle<()>,             // the loop task
    ) {
        let (server_end, client_end) = tokio::io::duplex(8192);
        let (event_tx, event_rx) = super::applied_events();
        let (write_tx, write_rx) = mpsc::unbounded_channel();
        let (beacon_tx, beacon_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let task = tokio::spawn(read_loop(
            client_end,
            test_addr(),
            0,
            event_tx,
            DirectServerWriter::new(write_tx, io),
            beacon_rx,
            std::sync::Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));
        (server_end, event_rx, write_rx, beacon_tx, task)
    }

    /// Let the read loop handle what was handed to it and park again.
    async fn settle() {
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }
    }

    /// What `ca_receive_watchdog_delay` reads is the time left before the
    /// receive watchdog acts (C `tcpRecvWatchdog::delay`), not the time since
    /// the last receipt: data and healthy beacons restart it, the idle expiry
    /// moves it to the echo window, and the echo timeout cancels it.
    #[tokio::test(start_paused = true)]
    async fn the_watchdog_delay_is_the_time_left_before_it_acts() {
        let io = crate::client::types::CircuitIo::with_minor(CA_MINOR_VERSION);
        let (mut server_end, _events, _writes, beacon_tx, task) = spawn_read_loop(io.clone());
        settle().await;
        let idle = Duration::from_secs(echo_idle_secs(TEST_CONN_TMO));
        let echo = Duration::from_secs(ECHO_TIMEOUT_SECS);
        let s = Duration::from_secs;
        assert_eq!(io.watchdog_delay(), Some(idle), "armed at connect");
        // Beacons count only after the server's first message
        // (`tcpRecvWatchdog.cpp:37`).
        server_end
            .write_all(&read_barrier::frame())
            .await
            .expect("write first message");
        settle().await;

        // not-a-wait: paused clock; the 10 s the delay must count down.
        tokio::time::sleep(s(10)).await;
        assert_eq!(io.watchdog_delay(), Some(idle - s(10)));
        // Only a build with a beacon monitor has beacons to deliver.
        #[cfg(ca_beacon_monitor)]
        {
            beacon_tx
                .send(WatchdogNotice::BeaconArrival)
                .expect("beacon channel alive");
            settle().await;
            assert_eq!(io.watchdog_delay(), Some(idle), "a healthy beacon");
        }
        #[cfg(not(ca_beacon_monitor))]
        drop(beacon_tx);

        // not-a-wait: paused clock; puts the data 10 s into the period it must restart.
        tokio::time::sleep(s(10)).await;
        server_end
            .write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
            .await
            .expect("write echo");
        settle().await;
        assert_eq!(io.watchdog_delay(), Some(idle), "data");

        // not-a-wait: paused clock; one second into the echo window, the delay under test.
        tokio::time::sleep(idle + s(1)).await;
        assert_eq!(io.watchdog_delay(), Some(echo - s(1)), "probing");
        // not-a-wait: paused clock; steps past the echo window, which must have expired.
        tokio::time::sleep(echo).await;
        assert_eq!(io.watchdog_delay(), None, "cancelled as unresponsive");
        task.abort();
    }

    /// Healthy beacon arriving partway through the idle window
    /// pushes the deadline forward (libca `beaconArrivalNotify`)
    /// once the server's first message has made beacons trusted.
    /// Without the refresh, the loop would echo at t=30 s; with
    /// the refresh at t=20 s, the new deadline is t=50 s and no
    /// echo fires before then.
    #[cfg(ca_beacon_monitor)]
    #[tokio::test(start_paused = true)]
    async fn healthy_beacon_extends_idle_deadline() {
        let (mut server_end, mut events, mut writes, beacon_tx, task) =
            spawn_read_loop(crate::client::types::CircuitIo::new());

        // Yield once so the spawned read_loop is actually running
        // before we start manipulating time. Without this, the
        // first `sleep` below races the spawn.
        tokio::task::yield_now().await;
        server_end
            .write_all(&read_barrier::frame())
            .await
            .expect("write first message");
        settle().await;

        // Advance to t=20 s and push a healthy beacon. Idle
        // deadline was 30 s; after the beacon it becomes 50 s.
        tokio::time::sleep(Duration::from_secs(20)).await;
        beacon_tx
            .send(WatchdogNotice::BeaconArrival)
            .expect("beacon channel alive");

        // Advance to t=45 s (still under the new 50-s deadline).
        // No echo must have fired yet.
        tokio::time::sleep(Duration::from_secs(25)).await;
        assert!(
            writes.try_recv().is_err(),
            "healthy beacon should have extended the idle deadline past 30 s"
        );

        // Advance past t=50 s. Now the (refreshed) idle deadline
        // has expired and the loop sent an echo.
        tokio::time::sleep(Duration::from_secs(10)).await;
        let frame = writes
            .try_recv()
            .expect("echo must fire after extended deadline");
        assert_eq!(
            frame.len(),
            CaHeader::SIZE,
            "idle echo must be a bare CA header"
        );

        task.abort();
        let _ = events.try_recv();
    }

    /// Anomaly beacon sets a sticky flag (libca
    /// `beaconAnomalyNotify`); subsequent healthy beacons must
    /// NOT refresh the deadline while the flag is set. Result:
    /// the watchdog expires on its original 30-s schedule even
    /// though healthy beacons kept arriving.
    #[cfg(ca_beacon_monitor)]
    #[tokio::test(start_paused = true)]
    async fn anomaly_beacon_suppresses_healthy_refresh() {
        let (mut server_end, mut events, mut writes, beacon_tx, task) =
            spawn_read_loop(crate::client::types::CircuitIo::new());
        tokio::task::yield_now().await;
        // The first message clears the flag the watchdog is born with,
        // so the anomaly below is what sets it.
        server_end
            .write_all(&read_barrier::frame())
            .await
            .expect("write first message");
        settle().await;

        // Anomaly at t=5 s — flag set, deadline UNCHANGED at 30 s.
        tokio::time::sleep(Duration::from_secs(5)).await;
        beacon_tx
            .send(WatchdogNotice::BeaconAnomaly)
            .expect("alive");

        // Spurious healthy beacons at t=10, t=20 — must not
        // refresh because the flag is sticky.
        tokio::time::sleep(Duration::from_secs(5)).await;
        beacon_tx
            .send(WatchdogNotice::BeaconArrival)
            .expect("alive");
        tokio::time::sleep(Duration::from_secs(10)).await;
        beacon_tx
            .send(WatchdogNotice::BeaconArrival)
            .expect("alive");

        // Advance to t=31 s — past the original 30-s deadline.
        // Echo must have fired exactly because the flag prevented
        // any refresh. (Ordering of the previous beacon sends:
        // they're all consumed before time advances past 30 s,
        // because tokio polls tasks until pending before advancing.)
        tokio::time::sleep(Duration::from_secs(11)).await;
        let frame = writes
            .try_recv()
            .expect("anomaly flag must let watchdog expire on original schedule");
        assert_eq!(frame.len(), CaHeader::SIZE);

        task.abort();
        let _ = events.try_recv();
    }

    /// libca's receive watchdog is born distrusting beacons
    /// (`tcpRecvWatchdog.cpp:37`): until the server's first message, healthy
    /// beacons leave the idle deadline alone, so a server whose beacons keep
    /// coming but whose circuit has said nothing is probed and found
    /// unresponsive.
    #[cfg(ca_beacon_monitor)]
    #[tokio::test(start_paused = true)]
    async fn beacons_before_the_first_message_do_not_hold_off_the_probe() {
        let (_server_end, mut events, mut writes, beacon_tx, task) = spawn_read_loop(
            crate::client::types::CircuitIo::with_minor(CA_MINOR_VERSION),
        );
        settle().await;
        let idle = Duration::from_secs(echo_idle_secs(TEST_CONN_TMO));
        let echo = Duration::from_secs(ECHO_TIMEOUT_SECS);
        let beacons = tokio::spawn(async move {
            loop {
                tokio::time::sleep(Duration::from_secs(10)).await;
                if beacon_tx.send(WatchdogNotice::BeaconArrival).is_err() {
                    return;
                }
            }
        });

        // not-a-wait: paused clock; steps just past the idle period, the deadline beacons must not move.
        tokio::time::sleep(idle + Duration::from_secs(1)).await;
        let probe = writes
            .try_recv()
            .expect("beacons alone must not hold off the idle probe");
        assert_eq!(probe.len(), CaHeader::SIZE, "the probe is a bare header");
        // not-a-wait: paused clock; steps past the echo window, which must have expired.
        tokio::time::sleep(echo).await;
        let mut unresponsive = false;
        while let Ok(ev) = events.try_recv() {
            unresponsive |= matches!(ev, TransportEvent::CircuitUnresponsive { .. });
        }
        assert!(unresponsive, "the unanswered probe marks the circuit");

        beacons.abort();
        task.abort();
    }

    /// Data arrival from the server with no probe out (libca
    /// `messageArrivalNotify`) clears `beacon_anomaly` and refreshes the
    /// deadline. After clearing, healthy beacons can once again refresh.
    #[cfg(ca_beacon_monitor)]
    #[tokio::test(start_paused = true)]
    async fn data_arrival_clears_anomaly_flag_and_resumes_refresh() {
        let (mut server_end, mut events, mut writes, beacon_tx, task) =
            spawn_read_loop(crate::client::types::CircuitIo::new());
        tokio::task::yield_now().await;

        // Anomaly at t=5 s.
        tokio::time::sleep(Duration::from_secs(5)).await;
        beacon_tx
            .send(WatchdogNotice::BeaconAnomaly)
            .expect("alive");

        // Server sends a frame at t=10 s. This is real data → flag
        // clears, deadline pushed to 10+30=40.
        tokio::time::sleep(Duration::from_secs(5)).await;
        server_end
            .write_all(&read_barrier::frame())
            .await
            .expect("server end write");

        // Confirm read_loop picked the frame up. This is also the
        // moment the flag clears.
        let event = tokio::time::timeout(fact_budget::FACT_BUDGET, events.recv())
            .await
            .expect("the frame's event")
            .expect("not closed");
        assert!(
            read_barrier::is_answer(&event),
            "expected the frame's event"
        );

        // Healthy beacon at t=15 s — flag is cleared so this
        // refreshes the deadline to 15+30=45.
        tokio::time::sleep(Duration::from_secs(5)).await;
        beacon_tx
            .send(WatchdogNotice::BeaconArrival)
            .expect("alive");

        // Advance to t=42 s (still under 45). No echo yet.
        tokio::time::sleep(Duration::from_secs(27)).await;
        assert!(
            writes.try_recv().is_err(),
            "post-data-arrival healthy beacon must refresh the deadline"
        );

        // Advance to t=46 s — past the refreshed deadline.
        tokio::time::sleep(Duration::from_secs(4)).await;
        let frame = writes
            .try_recv()
            .expect("echo fires once the refreshed deadline expires");
        assert_eq!(frame.len(), CaHeader::SIZE);

        task.abort();
    }

    /// libca `versionRespNotify` keeps `msg.m_count` (`tcpiiu.cpp:2196-2198`),
    /// which an extended header carries in its annex, over the search reply's
    /// minor the circuit started with.
    #[tokio::test]
    async fn an_extended_version_s_minor_is_its_annex_count() {
        let io = crate::client::types::CircuitIo::with_minor(4);
        let (mut server_end, mut events, _writes, _beacon_tx, task) = spawn_read_loop(io.clone());
        assert_eq!(io.server_minor(), 4, "no VERSION read yet");
        for (annex, minor) in [(13, 13), (0x1_0003, u16::MAX)] {
            let mut version = CaHeader::new(CA_PROTO_VERSION).to_bytes().to_vec();
            version[2..4].copy_from_slice(&0xFFFFu16.to_be_bytes());
            version.extend_from_slice(&0u32.to_be_bytes());
            version.extend_from_slice(&(annex as u32).to_be_bytes());
            version.extend_from_slice(&read_barrier::frame());
            server_end
                .write_all(&version)
                .await
                .expect("server end write");
            let event = tokio::time::timeout(fact_budget::FACT_BUDGET, events.recv())
                .await
                .expect("the barrier's event")
                .expect("not closed");
            assert!(
                read_barrier::is_answer(&event),
                "expected the barrier's event"
            );
            assert_eq!(io.server_minor(), minor, "annex count {annex:#x}");
        }
        task.abort();
    }
}

// Host/tokio-only: constructs `ServerConnection` tasks with `tokio::spawn` and
// asserts tokio abort semantics. Under `exec_backend` the task fields are
// `JoinFuture` (not tokio handles) and the async client stack has no reactor
// to run on, so this test is inapplicable there.
#[cfg(all(test, tokio_backend))]
mod server_connection_drop_tests {
    //! Verifies the per-circuit `ServerConnection::drop` aborts both
    //! its read and write tasks. Without this, every `connections`
    //! HashMap drop path (send-buffer-stall removal, transport
    //! manager exit, `CaClient::drop`) would detach the JoinHandles
    //! and leave the spawned per-server tasks running until process
    //! exit. The companion `CaClient::Drop` only aborts top-level
    //! tasks (coordinator / search / transport / beacon); this
    //! per-connection Drop is what makes the cascade complete.
    use super::*;
    use epics_base_rs::runtime::sync::mpsc;
    use std::time::Duration;

    #[epics_macros_rs::epics_test]
    async fn drop_aborts_read_and_write_tasks() {
        // Long-running dummy tasks that never complete on their own.
        let read_task = tokio::spawn(async {
            loop {
                tokio::time::sleep(Duration::from_secs(60)).await;
            }
        });
        let write_task = tokio::spawn(async {
            loop {
                tokio::time::sleep(Duration::from_secs(60)).await;
            }
        });
        // AbortHandle sticks around after the JoinHandle is moved
        // into ServerConnection — lets us observe the post-drop
        // task state.
        let read_abort = read_task.abort_handle();
        let write_abort = write_task.abort_handle();

        let (write_tx, _write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        #[cfg(ca_beacon_monitor)]
        let (beacon_arrival_tx, _ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();

        let io = crate::client::types::CircuitIo::new();
        let conn = ServerConnection {
            writer: DirectServerWriter::new(write_tx, io.clone()),
            #[cfg(ca_beacon_monitor)]
            beacon_arrival_tx,
            _read_task: read_task,
            _write_task: write_task,
            close: close::Report::new(
                mpsc::unbounded_channel().0,
                ("127.0.0.1:5064".parse().unwrap(), 0),
                io,
            ),
        };

        // Pre-drop: tasks are still running.
        assert!(!read_abort.is_finished());
        assert!(!write_abort.is_finished());

        drop(conn);

        // tokio's abort schedules cancellation; let the runtime
        // drain it.
        let drain_started = tokio::time::Instant::now();
        for _ in 0..50 {
            if read_abort.is_finished() && write_abort.is_finished() {
                break;
            }
            tokio::task::yield_now().await;
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        let drain_elapsed = drain_started.elapsed();

        assert!(
            read_abort.is_finished(),
            "ServerConnection::drop must abort _read_task"
        );
        assert!(
            write_abort.is_finished(),
            "ServerConnection::drop must abort _write_task"
        );

        // Reproducer guard for epics-base issue #477 (30s hang after
        // both ends are destroyed): if Drop ever stops aborting the
        // pumps, the test would loop the full 50 × 2 ms = 100 ms
        // budget then fail above. Tighten the budget here so a
        // regression toward "let echo timeout drain" (which would
        // approach the upstream 30 s symptom) shows up immediately.
        assert!(
            drain_elapsed < Duration::from_millis(500),
            "abort cascade took {drain_elapsed:?} — far over the \
             tens-of-milliseconds budget (#477 reproducer)"
        );
    }
}

// Host/tokio-only for the same reason as `server_connection_drop_tests`.
#[cfg(all(test, tokio_backend))]
mod circuit_bound_command_tests {
    use super::*;
    use std::sync::Arc;

    fn key() -> CircuitKey {
        ("127.0.0.1:5064".parse().unwrap(), 0)
    }

    /// An established circuit, stored as the manager stores one, whose
    /// frames land in the returned receiver.
    fn established() -> (
        close::Circuits,
        Arc<CircuitIo>,
        mpsc::UnboundedReceiver<Vec<u8>>,
    ) {
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("the test driver enters an executor");
        let (write_tx, frames) = mpsc::unbounded_channel();
        let io = CircuitIo::new();
        let report = close::Report::new(mpsc::unbounded_channel().0, key(), io.clone());
        let dialed = DialedCircuit {
            writer: DirectServerWriter::new(write_tx, io.clone()),
            #[cfg(ca_beacon_monitor)]
            beacon_arrival_tx: mpsc::unbounded_channel().0,
            pumps: close::Pumps::new(
                report.clone(),
                std::future::pending(),
                std::future::pending(),
            ),
            close: report,
        };
        let mut connections = close::Circuits::new();
        close::store(
            &mut connections,
            &reactor,
            &mpsc::unbounded_channel().0,
            dialed,
        );
        (connections, io, frames)
    }

    /// The four channel commands, each carrying `circuit` as the one that
    /// assigned sid 7.
    fn commands(circuit: &Arc<CircuitIo>) -> [TransportCommand; 4] {
        let (server_addr, priority) = key();
        [
            TransportCommand::Subscribe {
                sid: 7,
                data_type: 6,
                count: 1,
                subid: 1,
                mask: 5,
                server_addr,
                priority,
                circuit: circuit.clone(),
            },
            TransportCommand::SubscriptionUpdate {
                sid: 7,
                data_type: 6,
                count: 1,
                ioid: 2,
                server_addr,
                priority,
                circuit: circuit.clone(),
            },
            TransportCommand::Unsubscribe {
                sid: 7,
                subid: 1,
                data_type: 6,
                count: 1,
                server_addr,
                priority,
                circuit: circuit.clone(),
            },
            TransportCommand::ClearChannel {
                cid: 3,
                sid: 7,
                server_addr,
                priority,
                circuit: circuit.clone(),
            },
        ]
    }

    /// libca frames a channel's subscribe, cancel, update and clear on the
    /// channel's own circuit (`netSubscription.cpp:149,159,168`,
    /// `nciu.cpp:91`). A command of a channel still on dead circuit A, read
    /// after the transport dialed B to the same server, carries A's sid.
    #[tokio::test]
    async fn a_command_of_a_dead_circuit_is_not_sent_on_its_successor() {
        let (mut connections, b_io, mut frames_b) = established();
        let (event_tx, _events) = mpsc::unbounded_channel();

        for cmd in commands(&CircuitIo::new()) {
            process_command(cmd, &mut connections, &event_tx);
        }
        let sent = frames_b.try_recv().ok();
        assert!(
            sent.is_none(),
            "a command of dead A went out on B: {:?}",
            sent.map(|f| u16::from_be_bytes([f[0], f[1]]))
        );

        for cmd in commands(&b_io) {
            process_command(cmd, &mut connections, &event_tx);
        }
        let mut sent = Vec::new();
        while let Ok(f) = frames_b.try_recv() {
            sent.push(u16::from_be_bytes([f[0], f[1]]));
        }
        assert_eq!(
            sent,
            [
                CA_PROTO_EVENT_ADD,
                CA_PROTO_READ_NOTIFY,
                CA_PROTO_EVENT_CANCEL,
                CA_PROTO_CLEAR_CHANNEL
            ],
            "B's own commands go out on B"
        );
    }

    /// Sent with the connect, for the coordinator to queue ahead of whatever
    /// the connected channel is asked; a refused channel is asked nothing.
    #[tokio::test]
    async fn a_claim_that_connects_goes_with_its_connect() {
        let (server_addr, priority) = key();
        for (minor, type_code, with_the_connect) in [(1, 6, true), (1, 99, false), (2, 6, false)] {
            let (mut connections, io, mut frames) = established();
            io.set_server_minor(minor);
            let (event_tx, mut events) = mpsc::unbounded_channel();
            let create = TransportCommand::CreateChannel {
                cid: 1,
                pv_name: "X".into(),
                server_addr,
                priority,
                set_up: ReplySetUp {
                    minor,
                    sid: 7,
                    type_code,
                    count: 1,
                },
            };
            process_command(create, &mut connections, &event_tx);
            let carried = match events.try_recv() {
                Ok(TransportEvent::ChannelCreated(created)) => created.claim,
                _ => None,
            };
            let sent = frames.try_recv().ok();
            assert_eq!(
                (carried.is_some(), sent.is_some()),
                (with_the_connect, !with_the_connect),
                "minor {minor}, type {type_code}"
            );
            let claim = carried.or(sent).unwrap();
            assert_eq!(claim[..2], CA_PROTO_CREATE_CHAN.to_be_bytes());
        }
    }

    /// Both pumps of a circuit report its death, and the second report can be
    /// read after the key was dialed again. Retiring the successor on it would
    /// abort B's pumps with no close of B ever reaching the coordinator.
    #[tokio::test]
    async fn a_late_death_report_of_a_leaves_its_successor_installed() {
        let (mut connections, b_io, _frames_b) = established();

        close::retire(&mut connections, (key(), CircuitIo::new()));
        assert!(
            rides(&connections, key(), &b_io),
            "A's late death report retired B"
        );
        close::retire(&mut connections, (key(), b_io));
        assert!(
            connections.get(&key()).is_none(),
            "B's own report retires it"
        );
    }

    /// Every close `events` carries until its last sender, the circuit's
    /// report, is gone.
    async fn closes(
        mut events: mpsc::UnboundedReceiver<TransportEvent>,
        io: &Arc<CircuitIo>,
    ) -> usize {
        let mut closes = 0;
        let ended = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            while let Some(ev) = events.recv().await {
                if let TransportEvent::TcpClosed { circuit, .. } = ev {
                    assert!(Arc::ptr_eq(circuit.io(), io), "the close names its circuit");
                    closes += 1;
                }
            }
        })
        .await;
        assert!(ended.is_ok(), "the circuit's report outlived its circuit");
        closes
    }

    /// A circuit stored as the manager stores one, with `write` and `read`
    /// for its pumps, its close going to the returned events and its pumps'
    /// death reports to the returned receiver, whose only senders they hold.
    fn stored_with<W, R>(
        writer: DirectServerWriter,
        write: W,
        read: R,
    ) -> (
        close::Circuits,
        mpsc::UnboundedReceiver<TransportEvent>,
        mpsc::UnboundedReceiver<DeadCircuit>,
    )
    where
        W: Future<Output = ()> + Send + 'static,
        R: Future<Output = ()> + Send + 'static,
    {
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("the test driver enters an executor");
        let (dead_tx, dead_rx) = mpsc::unbounded_channel();
        let (event_tx, events) = mpsc::unbounded_channel();
        let report = close::Report::new(event_tx, key(), writer.io.clone());
        let dialed = DialedCircuit {
            writer,
            #[cfg(ca_beacon_monitor)]
            beacon_arrival_tx: mpsc::unbounded_channel().0,
            pumps: close::Pumps::new(report.clone(), write, read),
            close: report,
        };
        let mut connections = close::Circuits::new();
        close::store(&mut connections, &reactor, &dead_tx, dialed);
        (connections, events, dead_rx)
    }

    /// A pump that ended on its own reports once, its circuit closes once,
    /// and the sibling its retirement cancels reports nothing.
    async fn a_pump_that_ends_closes_its_circuit_once(
        read: impl Future<Output = ()> + Send + 'static,
    ) {
        let io = CircuitIo::new();
        let writer = DirectServerWriter::new(mpsc::unbounded_channel().0, io.clone());
        let (mut connections, events, mut dead_rx) =
            stored_with(writer, std::future::pending(), read);

        // The manager's death arm, for the pump that ended.
        let dead = dead_rx
            .recv()
            .await
            .expect("a pump that ends reports its exit");
        close::retire(&mut connections, dead);
        assert_eq!(closes(events, &io).await, 1, "its circuit closes once");
        // Gone with the report, the pumps' guards sent whatever they sent.
        assert!(
            dead_rx.recv().await.is_none(),
            "the sibling the retirement cancelled reported an exit"
        );
    }

    /// A pump that panics never reaches a close of its own, so while the
    /// pumps emitted their circuit's close, a panic left the coordinator
    /// with a dead circuit it was never told about.
    #[tokio::test]
    async fn a_panicking_pump_closes_its_circuit_once() {
        a_pump_that_ends_closes_its_circuit_once(async { panic!("a deliberate read pump panic") })
            .await;
    }

    #[tokio::test]
    async fn a_returning_pump_closes_its_circuit_once() {
        a_pump_that_ends_closes_its_circuit_once(async {}).await;
    }

    /// The table goes whole only as the client is torn down, which C does
    /// with every channel detached from its circuit (`cac.cpp:293-311`), so
    /// no disconnect follows (`cac.cpp:1236-1240`).
    #[tokio::test]
    async fn a_circuit_table_dropped_whole_closes_nothing() {
        let io = CircuitIo::new();
        let writer = DirectServerWriter::new(mpsc::unbounded_channel().0, io.clone());
        let (connections, events, mut dead_rx) =
            stored_with(writer, std::future::pending(), std::future::pending());

        drop(connections);
        assert_eq!(
            closes(events, &io).await,
            0,
            "a dropped table closed its circuit"
        );
        assert!(
            dead_rx.recv().await.is_none(),
            "a cancelled pump reported an exit"
        );
    }

    /// A request parked on the send backlog of a circuit its client lets
    /// go of fails, as on a closed one: abandoning withholds only the close
    /// event.
    #[tokio::test]
    async fn a_circuit_table_dropped_whole_fails_its_waiters() {
        let io = CircuitIo::new();
        let (write_tx, _frames) = mpsc::unbounded_channel();
        let writer = DirectServerWriter::new(write_tx, io.clone());
        writer
            .send_frame(vec![0; 1 << 20])
            .expect("the writer takes the frame");
        let (connections, events, _dead_rx) =
            stored_with(writer, std::future::pending(), std::future::pending());
        let mut wait = Box::pin(io.send_backlog_drained());
        assert!(
            futures_util::poll!(wait.as_mut()).is_pending(),
            "the request waits on the backlog"
        );

        drop(connections);
        assert_eq!(closes(events, &io).await, 0);
        let waited = tokio::time::timeout(fact_budget::FACT_BUDGET, wait).await;
        assert!(
            matches!(waited, Ok(Err(crate::client::types::Refused::Gone))),
            "the abandoned circuit's waiter: {waited:?}"
        );
    }

    /// The runtime's teardown cancels a live circuit's pumps while the
    /// manager still runs, and the manager's next frame for it finds its
    /// writer gone and retires it. A pump is cancelled parked at an await,
    /// or before it ever ran.
    #[tokio::test]
    async fn a_cancelled_circuit_a_failed_send_retires_closes_nothing() {
        for ran in [true, false] {
            let io = CircuitIo::new();
            let (write_tx, frames) = mpsc::unbounded_channel();
            let writer = DirectServerWriter::new(write_tx, io.clone());
            let (write_ran, write_running) = tokio::sync::oneshot::channel();
            let (read_ran, read_running) = tokio::sync::oneshot::channel();
            let write = async move {
                let _frames = frames;
                let _ = write_ran.send(());
                std::future::pending::<()>().await
            };
            let read = async move {
                let _ = read_ran.send(());
                std::future::pending::<()>().await
            };
            let (mut connections, events, _dead_rx) = stored_with(writer, write, read);
            if ran {
                write_running.await.expect("the write pump runs");
                read_running.await.expect("the read pump runs");
            }

            let conn = &connections[&key()];
            conn._read_task.abort();
            conn._write_task.abort();
            let deadline =
                epics_base_rs::runtime::task::deadline_from_now(fact_budget::FACT_BUDGET);
            while !(conn._read_task.is_finished() && conn._write_task.is_finished()) {
                assert!(
                    epics_base_rs::runtime::task::Instant::now() < deadline,
                    "the pumps outlived their cancellation"
                );
                tokio::task::yield_now().await;
            }

            send_frame(&mut connections, key(), vec![0; CaHeader::SIZE]);
            assert!(
                connections.get(&key()).is_none(),
                "the failed send retires the circuit (ran: {ran})"
            );
            assert_eq!(
                closes(events, &io).await,
                0,
                "a cancelled circuit closed when retired (ran: {ran})"
            );
            assert!(
                !io.is_open(),
                "a cancelled circuit kept its IO (ran: {ran})"
            );
        }
    }

    /// A cancelled pump's socket halves shut its socket as they drop, which
    /// ends the sibling pump and retires the circuit. Here the pump's drop
    /// retires the circuit itself; the cancellation still comes first.
    #[tokio::test]
    async fn a_cancelled_pump_abandons_its_circuit_before_its_drop_ends_it() {
        struct RetireOnDrop {
            connections: Arc<parking_lot::Mutex<close::Circuits>>,
            circuit: DeadCircuit,
        }
        impl Drop for RetireOnDrop {
            fn drop(&mut self) {
                close::retire(&mut self.connections.lock(), self.circuit.clone());
            }
        }

        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("the test driver enters an executor");
        let io = CircuitIo::new();
        let (event_tx, events) = mpsc::unbounded_channel();
        let connections = Arc::new(parking_lot::Mutex::new(close::Circuits::new()));
        let retire = RetireOnDrop {
            connections: connections.clone(),
            circuit: (key(), io.clone()),
        };
        let report = close::Report::new(event_tx, key(), io.clone());
        let dialed = DialedCircuit {
            writer: DirectServerWriter::new(mpsc::unbounded_channel().0, io.clone()),
            #[cfg(ca_beacon_monitor)]
            beacon_arrival_tx: mpsc::unbounded_channel().0,
            pumps: close::Pumps::new(
                report.clone(),
                async move {
                    let _retire = retire;
                    std::future::pending::<()>().await
                },
                std::future::pending(),
            ),
            close: report,
        };
        close::store(
            &mut connections.lock(),
            &reactor,
            &mpsc::unbounded_channel().0,
            dialed,
        );

        connections.lock()[&key()]._write_task.abort();
        assert_eq!(
            closes(events, &io).await,
            0,
            "a cancelled pump's drop closed its circuit"
        );
        assert!(!io.is_open(), "a cancelled pump's circuit kept its IO");
        assert!(
            connections.lock().get(&key()).is_none(),
            "the pump's drop retired the circuit"
        );
    }

    /// A dial that fails or panics closes its circuit once, before the
    /// manager fails the creates queued on it; a panic is this process's
    /// failure, not the server's, so its channels wait for the governor. A
    /// dial its client let go of closes nothing.
    #[tokio::test]
    async fn a_failed_dial_closes_its_circuit_once() {
        for (panics, failure, resume) in [
            (
                false,
                DialError::Server,
                crate::client::types::Resume::Search,
            ),
            (true, DialError::Local, crate::client::types::Resume::Govern),
        ] {
            let io = CircuitIo::new();
            let (event_tx, events) = mpsc::unbounded_channel();
            let report = close::Report::new(event_tx, key(), io.clone());
            let dialed = close::dial(report, async move {
                if panics {
                    panic!("a deliberate dial panic");
                }
                Err(DialError::Server)
            })
            .await;
            assert!(matches!(dialed, Err(f) if f == failure), "panics: {panics}");
            assert_eq!(io.resume(), resume, "panics: {panics}");
            assert_eq!(closes(events, &io).await, 1, "panics: {panics}");
        }

        let io = CircuitIo::new();
        let (event_tx, events) = mpsc::unbounded_channel();
        let report = close::Report::new(event_tx, key(), io.clone());
        let mut dial = Box::pin(close::dial(report, std::future::pending()));
        assert!(futures_util::poll!(dial.as_mut()).is_pending());
        drop(dial);
        assert_eq!(
            closes(events, &io).await,
            0,
            "a dropped dial closed its circuit"
        );
        assert!(!io.is_open(), "a dropped dial kept its IO");
    }

    /// A close no coordinator takes fails the circuit's IO itself.
    #[tokio::test]
    async fn a_close_no_coordinator_takes_fails_its_circuits_io() {
        let io = CircuitIo::new();
        let report = close::Report::new(mpsc::unbounded_channel().0, key(), io.clone());
        let dialed = close::dial(report, async { Err(DialError::Server) }).await;
        assert!(dialed.is_err());
        assert!(!io.is_open());
    }

    /// A close the coordinator was sent but never read fails the circuit's IO
    /// as its queue goes.
    #[tokio::test]
    async fn a_close_left_unread_fails_its_circuits_io() {
        let io = CircuitIo::new();
        let (event_tx, events) = mpsc::unbounded_channel();
        let report = close::Report::new(event_tx, key(), io.clone());
        assert!(
            close::dial(report, async { Err(DialError::Server) })
                .await
                .is_err()
        );
        assert!(io.is_open(), "the coordinator fails what it reads itself");
        drop(events);
        assert!(!io.is_open());
    }
}

/// What a read-loop absence claim can observe: an event the loop emitted, or
/// the loop having drained past the decision point that would have emitted
/// one. `TransportEvent` is not `Debug`, so the variant is not carried — the
/// claim these tests make is that *nothing* arrives.
#[cfg(test)]
#[derive(Debug)]
enum Seen {
    Event,
    BodyDrained,
}

/// Race a read loop's event channel against a write that only a live, still
/// reading loop can absorb: `tokio::io::duplex`'s buffer is small, so a write
/// past its capacity completes only if the loop is still consuming, which is
/// strictly after whatever decision could have closed the circuit. `biased`
/// polls the event first, so an event emitted while draining is reported
/// rather than lost. The shape `fact_budget::barrier` drives.
#[cfg(test)]
async fn drain_or_event(
    remaining: std::time::Duration,
    client: &mut tokio::io::DuplexStream,
    body: &[u8],
    event_rx: &mut mpsc::UnboundedReceiver<TransportEvent>,
) -> Option<Seen> {
    use tokio::io::AsyncWriteExt;
    tokio::time::timeout(remaining, async {
        tokio::select! {
            biased;
            ev = event_rx.recv() => ev.map(|_| Seen::Event),
            w = client.write_all(body) => {
                w.expect("write body into the duplex pipe");
                Some(Seen::BodyDrained)
            }
        }
    })
    .await
    .ok()?
}

/// `io`'s reader over `reader`, posting to `event_tx`, as `connect_server`
/// wires one but with no writer behind it.
#[cfg(test)]
fn test_read_loop<R: AsyncRead + Unpin + Send + 'static>(
    reader: R,
    io: std::sync::Arc<CircuitIo>,
    event_tx: mpsc::UnboundedSender<TransportEvent>,
) -> impl std::future::Future<Output = ()> + Send + 'static {
    test_read_loop_of(reader, io, mpsc::unbounded_channel().0, event_tx)
}

/// [`test_read_loop`] of a circuit whose sends go to `write_tx`.
#[cfg(test)]
fn test_read_loop_of<R: AsyncRead + Unpin + Send + 'static>(
    reader: R,
    io: std::sync::Arc<CircuitIo>,
    write_tx: mpsc::UnboundedSender<Vec<u8>>,
    event_tx: mpsc::UnboundedSender<TransportEvent>,
) -> impl std::future::Future<Output = ()> + Send + 'static {
    let (_, beacon_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
    read_loop(
        reader,
        "127.0.0.1:5064".parse().unwrap(),
        0,
        event_tx,
        DirectServerWriter::new(write_tx, io.clone()),
        beacon_rx,
        std::sync::Arc::new(UnresponsiveGate::new(io)),
        drained_socket_probe(),
        CircuitWatchdog::new(TEST_CONN_TMO),
    )
}

/// `io`'s reader on an in-memory stream, posting to `event_tx`, for a
/// coordinator test. The end returned is the server's.
#[cfg(test)]
pub(super) fn spawn_reader(
    io: std::sync::Arc<CircuitIo>,
    event_tx: mpsc::UnboundedSender<TransportEvent>,
) -> (
    tokio::io::DuplexStream,
    epics_base_rs::runtime::task::TaskHandle<()>,
) {
    spawn_reader_of(io, mpsc::unbounded_channel().0, event_tx)
}

/// [`spawn_reader`] of a circuit whose sends go to `write_tx`.
#[cfg(test)]
pub(super) fn spawn_reader_of(
    io: std::sync::Arc<CircuitIo>,
    write_tx: mpsc::UnboundedSender<Vec<u8>>,
    event_tx: mpsc::UnboundedSender<TransportEvent>,
) -> (
    tokio::io::DuplexStream,
    epics_base_rs::runtime::task::TaskHandle<()>,
) {
    let (server_end, client_end) = tokio::io::duplex(4096);
    let task = epics_base_rs::runtime::task::Reactor::current()
        .expect("reactor")
        .spawn(test_read_loop_of(client_end, io, write_tx, event_tx));
    (server_end, task)
}

/// A reader whose first read retires its circuit and then hands over
/// `frame`, as the manager's retirement, on another thread, can land while a
/// reader is mid-poll. Every later read waits forever.
#[cfg(test)]
struct RetiringReader {
    connections: std::sync::Arc<parking_lot::Mutex<close::Circuits>>,
    circuit: DeadCircuit,
    frame: Option<Vec<u8>>,
}

#[cfg(test)]
impl AsyncRead for RetiringReader {
    fn poll_read(
        mut self: std::pin::Pin<&mut Self>,
        _: &mut std::task::Context<'_>,
        buf: &mut tokio::io::ReadBuf<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        let Some(frame) = self.frame.take() else {
            return std::task::Poll::Pending;
        };
        close::retire(&mut self.connections.lock(), self.circuit.clone());
        buf.put_slice(&frame);
        std::task::Poll::Ready(Ok(()))
    }
}

/// `io` established as the transport manager holds a circuit, its close
/// going to `event_tx`, for a test standing in for the manager. Its reader
/// is a [`RetiringReader`] of `frame`.
#[cfg(test)]
pub(super) fn spawn_retiring_circuit(
    io: std::sync::Arc<CircuitIo>,
    event_tx: mpsc::UnboundedSender<TransportEvent>,
    frame: Vec<u8>,
) {
    let reactor = epics_base_rs::runtime::task::Reactor::current().expect("reactor");
    let key: CircuitKey = ("127.0.0.1:5064".parse().unwrap(), 0);
    let connections = std::sync::Arc::new(parking_lot::Mutex::new(close::Circuits::new()));
    // Held until the entry is in, so the reader's retirement finds it.
    let mut entry = connections.lock();
    let report = close::Report::new(event_tx.clone(), key, io.clone());
    let reader = RetiringReader {
        connections: connections.clone(),
        circuit: (key, io.clone()),
        frame: Some(frame),
    };
    let dialed = DialedCircuit {
        writer: DirectServerWriter::new(mpsc::unbounded_channel().0, io.clone()),
        #[cfg(ca_beacon_monitor)]
        beacon_arrival_tx: mpsc::unbounded_channel().0,
        pumps: close::Pumps::new(
            report.clone(),
            std::future::pending(),
            test_read_loop(reader, io.clone(), event_tx),
        ),
        close: report,
    };
    close::store(&mut entry, &reactor, &mpsc::unbounded_channel().0, dialed);
}

/// A one-element DBR_DOUBLE monitor update for `subid`, under `status`.
#[cfg(test)]
pub(super) fn monitor_frame(subid: u32, status: u32, value: f64) -> Vec<u8> {
    let mut hdr = CaHeader::new(CA_PROTO_EVENT_ADD);
    hdr.data_type = epics_base_rs::types::DBR_DOUBLE;
    hdr.count = 1;
    hdr.cid = status;
    hdr.available = subid;
    hdr.postsize = 8;
    let mut frame = hdr.to_bytes().to_vec();
    frame.extend_from_slice(&value.to_be_bytes());
    frame
}

/// A current server's VERSION, then its CREATE_CHAN reply naming `cid` a
/// one-element DOUBLE with sid `cid`.
#[cfg(test)]
pub(super) fn versioned_create_reply(cid: u32) -> Vec<u8> {
    let mut version = CaHeader::new(CA_PROTO_VERSION);
    version.count = CA_MINOR_VERSION;
    let mut reply = CaHeader::new(CA_PROTO_CREATE_CHAN);
    reply.data_type = DbFieldType::Double as u16;
    reply.count = 1;
    reply.cid = cid;
    reply.available = cid;
    [version.to_bytes(), reply.to_bytes()].concat()
}

#[cfg(test)]
mod close_order_tests {
    use super::*;

    /// C's send thread joins the receive thread (`tcpiiu.cpp:205`) before
    /// `cac::destroyIIU` disconnects the circuit's channels
    /// (`tcpiiu.cpp:229`), so an update the reader reads in the poll its
    /// circuit's retirement lands in is delivered ahead of the close, not
    /// after it.
    #[epics_macros_rs::epics_test]
    async fn a_circuits_close_follows_what_its_reader_delivered() {
        let io = CircuitIo::new();
        let sub = super::super::subscription::install_for_test(&io, 4);
        let (event_tx, mut events) = mpsc::unbounded_channel();
        spawn_retiring_circuit(io.clone(), event_tx, monitor_frame(4, ECA_NORMAL, 1.0));
        let mut seen = Vec::new();
        // The close holds the last sender, so the stream ends once it is sent.
        while let Some(ev) =
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, events.recv())
                .await
                .expect("the circuit's events end")
        {
            if let TransportEvent::TcpClosed { circuit, .. } = ev
                && std::sync::Arc::ptr_eq(circuit.io(), &io)
            {
                if let Some(Ok(update)) = sub.rx.take_deliverable() {
                    seen.push(format!("update {:?}", update.value));
                }
                seen.push("close".to_string());
            }
        }
        assert_eq!(seen, ["update Double(1.0)", "close"]);
    }
}

#[cfg(test)]
mod recv_body_limit_tests {
    //! R6-21: the receive path must accept any payload a C server can send.
    //! C bounds the receive body with `EPICS_CA_AUTO_ARRAY_BYTES` (default
    //! YES ⇒ NO bound, `cac.cpp:227-232`), not `EPICS_CA_MAX_ARRAY_BYTES`,
    //! and an over-bound response is IGNORED, never fatal
    //! (`tcpiiu.cpp:1269-1283`). The pre-fix Rust client closed the circuit
    //! when the accumulated buffer passed a cap derived from
    //! `EPICS_CA_MAX_ARRAY_BYTES` — permanently, since the server re-sends
    //! the same waveform on reconnect.
    use super::*;
    use std::time::Duration;
    use tokio::io::AsyncWriteExt;

    /// A frame announcing a body far larger than `max_frame_body_bytes()` must
    /// NOT close the circuit: the loop waits for the body, exactly as C waits
    /// for the bytes in `recvQue`. (Pre-fix: `TcpClosed` immediately, both
    /// from the parser's "payload too large" and from the accumulation cap.)
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn oversize_body_announcement_does_not_close_the_circuit() {
        announced_body_keeps_the_circuit_reading(
            (crate::protocol::max_frame_body_bytes() * 3) as u32,
        )
        .await;
    }

    /// The room a read gets past `READ_ROOM` follows the bytes that arrived,
    /// not the size a header announces. Under an address-space cap 1 GiB
    /// above what the process maps, a reservation sized from a 2 GiB
    /// announcement aborts the process.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_body_announcement_reserves_no_room_it_was_not_sent() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let statm = std::fs::read_to_string("/proc/self/statm").expect("statm");
        let pages: u64 = statm.split_whitespace().next().unwrap().parse().unwrap();
        // SAFETY: no preconditions.
        let page = unsafe { libc::sysconf(libc::_SC_PAGESIZE) } as u64;
        let cap = pages * page + (1 << 30);
        let limit = libc::rlimit {
            rlim_cur: cap,
            rlim_max: cap,
        };
        // SAFETY: a valid `rlimit`; this process runs this test alone.
        assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_AS, &limit) }, 0);
        tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .unwrap()
            .block_on(announced_body_keeps_the_circuit_reading(0x7FFF_FFF8));
    }

    /// One malloc arena, and every block from 128 KiB mapped on its own and
    /// grown in place, so an address-space cap counts the receive buffer's
    /// allocation and nothing beside it.
    #[cfg(target_os = "linux")]
    const MALLOC_TUNABLES: &str = "glibc.malloc.arena_max=1:glibc.malloc.mmap_threshold=131072";

    /// A body grows its receive buffer to its own length, not to the next
    /// doubling: under a cap 112 MiB above what the process maps, a 96 MiB
    /// body fits, and a doubling to 128 MiB aborts the process. On 32-bit the
    /// doubling is what passes `isize::MAX` for a 1-2 GiB body.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_body_grows_its_buffer_to_its_own_length() {
        if own_process::rerun_with_env(&[("GLIBC_TUNABLES", MALLOC_TUNABLES)]) {
            return;
        }
        assert!(barrier_answered_under_cap(112 << 20, 96 << 20));
    }

    /// A body the allocator cannot hold is ignored and drained, and the
    /// circuit reads on, as C ignores a message whose body cache it cannot
    /// allocate (`tcpiiu.cpp:1246-1249`); a failed allocation must not abort
    /// the process.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_body_the_allocator_cannot_hold_is_ignored() {
        if own_process::rerun_with_env(&[("GLIBC_TUNABLES", MALLOC_TUNABLES)]) {
            return;
        }
        assert!(barrier_answered_under_cap(48 << 20, 128 << 20));
    }

    /// Caps the address space `room` bytes above what the process maps, then
    /// sends one `body`-byte EVENT_ADD message for nobody and the read
    /// barrier after it: whether the barrier is answered, the circuit open.
    #[cfg(target_os = "linux")]
    fn barrier_answered_under_cap(room: u64, body: usize) -> bool {
        tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap()
            .block_on(async {
                let (mut client, server_io) = tokio::io::duplex(1 << 20);
                let mut event_rx = spawn_reader(server_io);

                let statm = std::fs::read_to_string("/proc/self/statm").expect("statm");
                let pages: u64 = statm.split_whitespace().next().unwrap().parse().unwrap();
                // SAFETY: no preconditions.
                let page = unsafe { libc::sysconf(libc::_SC_PAGESIZE) } as u64;
                let cap = pages * page + room;
                let limit = libc::rlimit {
                    rlim_cur: cap,
                    rlim_max: cap,
                };
                // SAFETY: a valid `rlimit`; this process runs this test alone.
                assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_AS, &limit) }, 0);

                tokio::spawn(async move {
                    let mut hdr = CaHeader::new(CA_PROTO_EVENT_ADD);
                    hdr.postsize = 0xFFFF;
                    let mut head = hdr.to_bytes().to_vec();
                    head.extend_from_slice(&(body as u32).to_be_bytes());
                    head.extend_from_slice(&1u32.to_be_bytes());
                    let chunk = vec![0u8; 1 << 20];
                    let mut sent = client.write_all(&head).await;
                    for _ in 0..body / chunk.len() {
                        sent = sent.and(client.write_all(&chunk).await);
                    }
                    if sent
                        .and(client.write_all(&read_barrier::frame()).await)
                        .is_ok()
                    {
                        std::future::pending::<()>().await;
                    }
                });

                tokio::time::timeout(fact_budget::FACT_BUDGET, async {
                    loop {
                        match event_rx.recv().await {
                            Some(ev) if read_barrier::is_answer(&ev) => return true,
                            Some(TransportEvent::TcpClosed { .. }) | None => return false,
                            Some(_) => {}
                        }
                    }
                })
                .await
                .unwrap_or(false)
            })
    }

    /// A data circuit's `read_loop` over `reader`, and its events.
    fn spawn_reader<R: AsyncRead + Unpin + Send + 'static>(
        reader: R,
    ) -> mpsc::UnboundedReceiver<TransportEvent> {
        let (event_tx, event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, _write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let (ba_tx, ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        tokio::spawn(async move {
            let _notices = ba_tx;
            read_loop(
                reader,
                "127.0.0.1:5064".parse().unwrap(),
                0,
                event_tx,
                DirectServerWriter::new(write_tx, crate::client::types::CircuitIo::new()),
                ba_rx,
                std::sync::Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
                drained_socket_probe(),
                CircuitWatchdog::new(TEST_CONN_TMO),
            )
            .await
        });
        event_rx
    }

    /// Serves its bytes as fast as each read's room takes them, noting where
    /// each read starts, then leaves the circuit open.
    struct Paced {
        bytes: Bytes,
        at: usize,
        reads: std::sync::Arc<std::sync::Mutex<Vec<usize>>>,
    }

    impl AsyncRead for Paced {
        fn poll_read(
            mut self: std::pin::Pin<&mut Self>,
            _: &mut std::task::Context<'_>,
            buf: &mut tokio::io::ReadBuf<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            if self.bytes.is_empty() {
                return std::task::Poll::Pending;
            }
            let n = buf.remaining().min(self.bytes.len());
            let at = self.at;
            self.reads.lock().unwrap().push(at);
            buf.put_slice(&self.bytes.split_to(n));
            self.at += n;
            std::task::Poll::Ready(Ok(()))
        }
    }

    /// Each 1 MiB body after the first is read in at most two calls, its
    /// header's and the rest, while every body before it is still held, as a
    /// subscriber holds the updates it has not yet handled. Re-earning the
    /// room from `READ_ROOM` on every body took seven.
    #[tokio::test(flavor = "current_thread")]
    async fn bodies_after_the_first_read_in_two_calls_while_held() {
        const BODIES: usize = 4;
        let mut bytes = Vec::new();
        for _ in 0..BODIES {
            let mut hdr = CaHeader::new(CA_PROTO_EVENT_ADD);
            hdr.postsize = 0xFFFF;
            hdr.cid = ECA_NORMAL;
            bytes.extend_from_slice(&hdr.to_bytes());
            bytes.extend_from_slice(&(1u32 << 20).to_be_bytes());
            bytes.extend_from_slice(&1u32.to_be_bytes());
            bytes.resize(bytes.len() + (1 << 20), 0);
        }
        let message = bytes.len() / BODIES;
        bytes.extend_from_slice(&read_barrier::frame());
        let reads = std::sync::Arc::default();
        let mut event_rx = spawn_reader(Paced {
            bytes: bytes.into(),
            at: 0,
            reads: std::sync::Arc::clone(&reads),
        });

        let mut held = Vec::new();
        let answered = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            while let Some(ev) = event_rx.recv().await {
                if read_barrier::is_answer(&ev) {
                    return true;
                }
                held.push(ev);
            }
            false
        })
        .await;
        assert_eq!(answered, Ok(true), "the circuit read the stream through");
        let reads = reads.lock().unwrap();
        for body in 1..BODIES {
            let calls = reads.iter().filter(|&&at| at / message == body).count();
            assert!(calls <= 2, "body {body} took {calls} reads, from {reads:?}");
        }
    }

    /// An extended header announcing `huge` body bytes, then body bytes that
    /// only a reader still reading can absorb.
    async fn announced_body_keeps_the_circuit_reading(huge: u32) {
        let server_addr: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let (event_tx, mut event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, _write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let (_ba_tx, ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let (client_io, server_io) = tokio::io::duplex(256);

        let loop_handle = tokio::spawn(read_loop(
            server_io,
            server_addr,
            0,
            event_tx,
            DirectServerWriter::new(write_tx, crate::client::types::CircuitIo::new()),
            ba_rx,
            std::sync::Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));

        let mut hdr = CaHeader::new(CA_PROTO_EVENT_ADD);
        hdr.postsize = 0xFFFF;
        let mut frame = hdr.to_bytes().to_vec();
        frame.extend_from_slice(&huge.to_be_bytes());
        frame.extend_from_slice(&0u32.to_be_bytes());
        assert_eq!(frame.len(), 24);

        let mut client = client_io;
        client.write_all(&frame).await.expect("write header");
        client.flush().await.expect("flush");

        // The barrier is the pipe itself. `duplex(256)` holds 256 bytes, so a
        // 4 KiB body write completes only if `read_loop` drained it — and it
        // can only reach a body byte by having passed the size check that the
        // pre-fix client closed on. A window would have proved nothing but
        // that the close was slower than the number.
        let body = vec![0u8; 4096];
        fact_budget::barrier::until_async(
            "an oversize payload must never close a CA circuit — C logs and \
             ignores the message, and by default has no size limit at all",
            |s: &Seen| matches!(s, Seen::Event),
            |s: &Seen| matches!(s, Seen::BodyDrained),
            async |remaining| drain_or_event(remaining, &mut client, &body, &mut event_rx).await,
        )
        .await;

        drop(client);
        let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, loop_handle).await;
    }

    /// The end of the same story: a body PAST `max_frame_body_bytes()` is
    /// delivered, and framing resumes on the frame that follows it. Uses a
    /// 20 MiB payload — over the 16 MiB `max_frame_body_bytes()` default that the
    /// pre-fix client turned into a hard close.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn body_larger_than_max_frame_body_bytes_is_delivered() {
        let server_addr: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let (event_tx, mut event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, _write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let (_ba_tx, ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let (client_io, server_io) = tokio::io::duplex(64 * 1024);

        let loop_handle = tokio::spawn(read_loop(
            server_io,
            server_addr,
            0,
            event_tx,
            DirectServerWriter::new(write_tx, crate::client::types::CircuitIo::new()),
            ba_rx,
            std::sync::Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));

        // 20 MiB EVENT_ADD body for a subscription nobody is waiting on: the
        // dispatcher drops it, but the framer must consume exactly
        // 24 + 20 MiB bytes and carry on.
        const BODY: usize = 20 * 1024 * 1024;
        assert!(BODY > crate::protocol::max_frame_body_bytes() / 2);
        let mut hdr = CaHeader::new(CA_PROTO_EVENT_ADD);
        hdr.postsize = 0xFFFF;
        let mut frame = hdr.to_bytes().to_vec();
        frame.extend_from_slice(&(BODY as u32).to_be_bytes());
        frame.extend_from_slice(&1u32.to_be_bytes());
        frame.resize(24 + BODY, 0);

        // Trailing frame: proves the framer resynchronised on the byte
        // after the huge body rather than closing or desyncing.
        frame.extend_from_slice(&read_barrier::frame());

        let mut client = client_io;
        tokio::spawn(async move {
            let _ = client.write_all(&frame).await;
            let _ = client.flush().await;
            // Keep the write half alive until the loop has parsed.
            tokio::time::sleep(Duration::from_secs(3)).await;
        });

        let evt = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            loop {
                match event_rx.recv().await {
                    Some(ev) if read_barrier::is_answer(&ev) => return true,
                    Some(TransportEvent::TcpClosed { .. }) => return false,
                    Some(_) => continue,
                    None => return false,
                }
            }
        })
        .await
        .expect("read_loop must parse past a 20 MiB body");
        assert!(
            evt,
            "the frame after a 20 MiB body must still be framed — a large \
             array must not close or desync the circuit"
        );

        loop_handle.abort();
    }
}

#[cfg(test)]
mod split_read_tests {
    //! Frames the socket hands over in pieces, large and small, reach the
    //! dispatcher whole and in stream order.
    use super::*;
    use tokio::io::AsyncWriteExt;

    fn event_add(subid: u32, count: u32, body: &[u8]) -> Vec<u8> {
        let mut hdr = CaHeader::new(CA_PROTO_EVENT_ADD);
        hdr.set_payload_size(body.len(), count, crate::protocol::CA_MINOR_VERSION)
            .unwrap();
        hdr.data_type = 6;
        hdr.cid = ECA_NORMAL;
        hdr.available = subid;
        let mut frame = hdr.to_bytes_extended().to_vec();
        frame.extend_from_slice(body);
        frame
    }

    /// A pipe smaller than any read, and odd, so headers and bodies split at
    /// arbitrary points; the first array needs the extended header.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn monitor_frames_split_across_reads_arrive_whole() {
        let server_addr: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let (event_tx, mut event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, _write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let (_ba_tx, ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let (client_io, server_io) = tokio::io::duplex(997);
        let io = crate::client::types::CircuitIo::new();
        let subs: Vec<_> = [7, 8, 9, 10]
            .into_iter()
            .map(|subid| super::super::subscription::install_for_test(&io, subid))
            .collect();
        let loop_handle = tokio::spawn(read_loop(
            server_io,
            server_addr,
            0,
            event_tx,
            DirectServerWriter::new(write_tx, io),
            ba_rx,
            std::sync::Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));

        let expected: Vec<(u32, u16, u32, Vec<u8>)> =
            [(7u32, 70_000u32), (8, 1), (9, 1), (10, 1001)]
                .into_iter()
                .map(|(subid, count)| {
                    let body = (0..count as usize * 8)
                        .map(|i| (i * 7 + subid as usize) as u8)
                        .collect();
                    (subid, 6, count, body)
                })
                .collect();
        let mut stream = Vec::new();
        for (subid, _, count, body) in &expected {
            stream.extend_from_slice(&event_add(*subid, *count, body));
        }
        stream.extend_from_slice(&read_barrier::frame());

        let mut client = client_io;
        let (done_tx, done_rx) = tokio::sync::oneshot::channel::<()>();
        tokio::spawn(async move {
            client.write_all(&stream).await.expect("write frames");
            client.flush().await.expect("flush");
            let _ = done_rx.await;
        });

        tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            loop {
                match event_rx.recv().await {
                    Some(ev) if read_barrier::is_answer(&ev) => return,
                    Some(TransportEvent::TcpClosed { .. }) | None => {
                        panic!("the circuit closed before the barrier")
                    }
                    Some(_) => {}
                }
            }
        })
        .await
        .expect("every frame is read");
        let got: Vec<Vec<u8>> = subs
            .iter()
            .map(|sub| match sub.rx.take_deliverable() {
                Some(Ok(update)) => update.value.to_bytes(),
                other => panic!("one update per subscription, got {other:?}"),
            })
            .collect();
        let want: Vec<Vec<u8>> = expected.iter().map(|(.., body)| body.clone()).collect();
        assert!(got == want, "frames arrive whole and in order");

        let _ = done_tx.send(());
        loop_handle.abort();
    }
}

#[cfg(test)]
mod malformed_header_close_tests {
    //! BUG 3: the client read loop must distinguish a *partial*
    //! extended header (await more bytes) from a *definitively
    //! malformed* one (close the connection). A blanket "await more"
    //! spins forever re-parsing the same bad bytes.
    use super::*;
    use tokio::io::AsyncWriteExt;

    fn loop_inputs() -> (
        SocketAddr,
        mpsc::UnboundedReceiver<TransportEvent>,
        mpsc::UnboundedSender<TransportEvent>,
        mpsc::UnboundedSender<Vec<u8>>,
        mpsc::UnboundedReceiver<WatchdogNotice>,
    ) {
        let server_addr: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let (event_tx, event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, _write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let (_ba_tx, ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        (server_addr, event_rx, event_tx, write_tx, ba_rx)
    }

    /// A definitively malformed header must CLOSE the connection, and after
    /// R6-21 the definitive malformation is C's: a payload size that is not
    /// 8-byte aligned (`tcpiiu.cpp:1202-1207`, "server sent missaligned
    /// payload" ⇒ `return false` ⇒ circuit dropped). A merely *large*
    /// postsize is NOT malformed — see `recv_body_limit_tests`.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn misaligned_payload_closes_connection() {
        let (server_addr, mut event_rx, event_tx, write_tx, ba_rx) = loop_inputs();
        let (client_io, server_io) = tokio::io::duplex(256);

        let loop_handle = tokio::spawn(read_loop(
            server_io,
            server_addr,
            0,
            event_tx,
            DirectServerWriter::new(write_tx, crate::client::types::CircuitIo::new()),
            ba_rx,
            std::sync::Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));

        // 16-byte header declaring a 12-byte payload: 12 & 0x7 != 0.
        let mut hdr = CaHeader::new(CA_PROTO_EVENT_ADD);
        hdr.postsize = 12;
        let frame = hdr.to_bytes().to_vec();

        let mut client = client_io;
        client.write_all(&frame).await.expect("write bad header");
        client.flush().await.expect("flush");

        // The read loop must close — return, dropping its sender — WITHOUT
        // waiting for more bytes. We keep the write half open so this
        // only passes if the loop closes on its own.
        let closed = tokio::time::timeout(fact_budget::FACT_BUDGET, event_rx.recv())
            .await
            .expect("read_loop must close on a misaligned payload, not spin");
        assert!(closed.is_none(), "misaligned payload must close the loop");
        let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, loop_handle).await;
        drop(client);
    }

    /// Control: a *partial* extended header (only 20 of 24 bytes) must
    /// NOT close — `read_loop` waits for the remaining bytes. Closing
    /// here would be a false-positive disconnect on a benign TCP
    /// segment boundary.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn partial_extended_header_waits_not_closes() {
        let (server_addr, mut event_rx, event_tx, write_tx, ba_rx) = loop_inputs();
        // A ONE-byte pipe, so the write below cannot outrun the reader. On a
        // roomier pipe the 20 bytes and whatever follows coalesce and the loop
        // parses them in one read — the 20-byte state under test would never
        // occur, and the test would pass without ever entering it.
        let (client_io, server_io) = tokio::io::duplex(1);

        let loop_handle = tokio::spawn(read_loop(
            server_io,
            server_addr,
            0,
            event_tx,
            DirectServerWriter::new(write_tx, crate::client::types::CircuitIo::new()),
            ba_rx,
            std::sync::Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));

        // 20 bytes: 16-byte base header with postsize=0xFFFF + only 4 of
        // the 8 extended bytes.
        let mut hdr = CaHeader::new(CA_PROTO_EVENT_ADD);
        hdr.postsize = 0xFFFF;
        let mut frame = hdr.to_bytes().to_vec();
        frame.extend_from_slice(&[0u8, 0, 0, 0]);
        assert_eq!(frame.len(), 20);

        // The barrier is the pipe draining: through a 1-byte buffer this write
        // completes only once the loop has consumed 19 of the 20 bytes, so it
        // has been round the partial-extended-header branch at 16, 17, 18 and
        // 19 bytes and chosen to read on. A closed loop stops reading, the
        // write stalls, and the close it emitted arrives first.
        let mut client = client_io;
        fact_budget::barrier::until_async(
            "partial extended header must NOT close — read_loop waits for the \
             rest of the header",
            |s: &Seen| matches!(s, Seen::Event),
            |s: &Seen| matches!(s, Seen::BodyDrained),
            async |remaining| drain_or_event(remaining, &mut client, &frame, &mut event_rx).await,
        )
        .await;
        client.flush().await.expect("flush");

        // Clean EOF resolves the loop.
        drop(client);
        let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, loop_handle).await;
    }
}

#[cfg(test)]
mod error_echo_dispatch_tests {
    //! R8-16: a `CA_PROTO_ERROR` echoing an `EVENT_ADD` header must reach
    //! the subscription's callback. C `cac::exceptionRespAction` dispatches
    //! by the *echoed* command through `tcpExcepJumpTableCAC`
    //! (`cac.cpp:93-97`): EVENT_ADD → `eventAddExcep` → `ioExceptionNotify`
    //! (`cac.cpp:1027-1035`) — status delivered, subscription NOT
    //! uninstalled. rsrv emits this frame whenever a monitor update will
    //! not fit the send buffer (`camessage.c:515-524`) with the circuit
    //! staying up, so a swallowed error is a silently stalled monitor.
    use super::*;
    use tokio::io::AsyncWriteExt;

    /// Builds a `CA_PROTO_ERROR` frame whose 16-byte payload echoes a
    /// request header of `echo_cmd` carrying `echo_available`
    /// (ioid / subscription id).
    fn error_frame(echo_cmd: u16, echo_available: u32, eca_status: u32, cid: u32) -> Vec<u8> {
        let mut echoed = CaHeader::new(echo_cmd);
        echoed.postsize = 16;
        echoed.data_type = 6;
        echoed.count = 1;
        echoed.cid = 0x2A;
        echoed.available = echo_available;
        let echoed = echoed.to_bytes();

        let mut err = CaHeader::new(CA_PROTO_ERROR);
        err.postsize = echoed.len() as u16;
        err.cid = cid;
        err.available = eca_status;

        let mut frame = err.to_bytes().to_vec();
        frame.extend_from_slice(&echoed);
        frame
    }

    /// A `CA_PROTO_ERROR` carrying `body` verbatim. What that body can and
    /// cannot hold is the whole question below.
    fn error_frame_with_body(body: &[u8]) -> Vec<u8> {
        let mut err = CaHeader::new(CA_PROTO_ERROR);
        err.postsize = body.len() as u16;
        err.cid = 0x2A;
        err.available = 0xC8;
        let mut frame = err.to_bytes().to_vec();
        frame.extend_from_slice(body);
        frame
    }

    /// What a `read_loop` did with one frame. `TransportEvent` carries no
    /// `Debug`, and these cases only ever ask which of the three it was.
    #[derive(Debug, PartialEq, Eq)]
    enum Verdict {
        /// The loop dropped the circuit — C's `initiateAbortShutdown`.
        Closed,
        /// The loop kept the circuit and went on reading.
        Quiet,
        Other,
    }

    /// Feed one such frame to a live `read_loop` and report what it did. The
    /// write half is held open until after the wait, so a `Closed` can only
    /// be the loop's own verdict on the frame and never an EOF.
    ///
    /// `Quiet` is an absence claim, so it closes on a barrier rather than on a
    /// window: a [`super::read_barrier`] frame follows the one under test on
    /// the same stream, and the loop cannot answer it without having finished
    /// with what came before. Waiting out a window instead would have called a
    /// merely slow reaction `Quiet`.
    async fn verdict_on_error_body(body: &[u8]) -> Verdict {
        let server_addr: SocketAddr = "127.0.0.1:65001".parse().unwrap();
        let (event_tx, mut event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, _write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let (_ba_tx, ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let (client_io, server_io) = tokio::io::duplex(256);

        let loop_handle = tokio::spawn(read_loop(
            server_io,
            server_addr,
            0,
            event_tx,
            DirectServerWriter::new(write_tx, crate::client::types::CircuitIo::new()),
            ba_rx,
            std::sync::Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));

        let mut client = client_io;
        client
            .write_all(&error_frame_with_body(body))
            .await
            .expect("write ERROR frame");
        client.flush().await.expect("flush");

        match client.write_all(&super::read_barrier::frame()).await {
            Ok(()) => client.flush().await.expect("flush"),
            // The loop already closed on the frame under test and dropped its
            // end; its verdict is on `event_rx` all the same.
            Err(e) if e.kind() == std::io::ErrorKind::BrokenPipe => {}
            Err(e) => panic!("write the barrier frame: {e:?}"),
        }

        let verdict = loop {
            match tokio::time::timeout(fact_budget::FACT_BUDGET, event_rx.recv()).await {
                // The barrier: the loop answered a frame that came after, so
                // it was neither closed nor still chewing on the one under
                // test.
                Ok(Some(ev)) if super::read_barrier::is_answer(&ev) => break Verdict::Quiet,
                // The frame's exception, for the coordinator to raise: libca's
                // stub raises it and keeps the circuit (`cac.cpp:1050-1060`).
                Ok(Some(TransportEvent::ServerException { .. })) => {}
                // The loop returned, dropping its sender: its close, which
                // the transport manager reports.
                Ok(None) => break Verdict::Closed,
                Ok(Some(_)) => break Verdict::Other,
                Err(_) => panic!(
                    "neither the frame under test nor the barrier behind \
                     it drew anything within {:?}: the verdict would prove nothing",
                    fact_budget::FACT_BUDGET
                ),
            }
        };
        drop(client);
        let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, loop_handle).await;
        verdict
    }

    /// C `cac::exceptionRespAction` (`cac.cpp:1082-1086`) refuses a
    /// `CA_PROTO_ERROR` whose body cannot hold the 16-byte header it claims
    /// to echo, and that `false` reaches `initiateAbortShutdown` through
    /// `processIncoming` (`tcpiiu.cpp:515-525`): libca drops the circuit and
    /// rebuilds every channel and subscription on it.
    ///
    /// The port read each echoed field behind its own `actual_post >= 16`
    /// test and continued with `None`, so the `get()` or `put()` the error
    /// was about was never completed — it sat in the in-flight registry until
    /// its own timeout, on a circuit the client went on trusting.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_error_body_too_short_for_the_echo_closes_the_circuit() {
        assert_eq!(
            verdict_on_error_body(&[0u8; 8]).await,
            Verdict::Closed,
            "a CA_PROTO_ERROR with an 8-byte body must drop the circuit \
             (C cac.cpp:1085-1089)"
        );
    }

    /// C's second refusal, four lines later (`cac.cpp:1095-1101`): the echoed
    /// header carries the extended marker, so the 8-byte annex must be behind
    /// it, and a body that stops at 16 bytes is refused the same way.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_echo_promising_an_annex_it_omits_closes_the_circuit() {
        let mut echoed = CaHeader::new(CA_PROTO_READ_NOTIFY);
        echoed.postsize = 0xFFFF;
        assert_eq!(
            verdict_on_error_body(&echoed.to_bytes()).await,
            Verdict::Closed,
            "an extended-marker echo without its annex must drop the circuit \
             (C cac.cpp:1098-1104)"
        );
    }

    /// The boundary beside them: a body that DOES hold the echo is an
    /// ordinary error report, and the circuit carries on. Without this case a
    /// client that closed on every `CA_PROTO_ERROR` would pass both tests
    /// above — and rsrv sends this frame on routine failures such as a write
    /// to a read-only field.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_error_body_that_holds_the_echo_keeps_the_circuit() {
        let mut echoed = CaHeader::new(CA_PROTO_WRITE);
        echoed.postsize = 0;
        echoed.data_type = 6;
        echoed.count = 1;
        echoed.available = 0x2A;
        assert_eq!(
            verdict_on_error_body(&echoed.to_bytes()).await,
            Verdict::Quiet,
            "a complete CA_PROTO_ERROR must not disturb the circuit"
        );
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn r8_16_error_echoing_event_add_reaches_the_subscription() {
        let server_addr: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let (event_tx, mut event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, _write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let (_ba_tx, ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let (client_io, server_io) = tokio::io::duplex(256);

        // ECA_TOLARGE echoing subscription id 0xCAFE_BABE — the exact
        // frame rsrv sends when a monitor update overruns the send buffer.
        const SUBID: u32 = 0xCAFE_BABE;
        const ECA_TOLARGE: u32 = 0xC8;
        let io = crate::client::types::CircuitIo::new();
        let sub = super::super::subscription::install_for_test(&io, SUBID);

        let loop_handle = tokio::spawn(read_loop(
            server_io,
            server_addr,
            0,
            event_tx,
            DirectServerWriter::new(write_tx, io),
            ba_rx,
            std::sync::Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));

        let frame = error_frame(CA_PROTO_EVENT_ADD, SUBID, ECA_TOLARGE, 0x2A);
        let mut client = client_io;
        client.write_all(&frame).await.expect("write ERROR frame");
        client
            .write_all(&super::read_barrier::frame())
            .await
            .expect("write the barrier frame");
        client.flush().await.expect("flush");
        loop {
            let ev = tokio::time::timeout(fact_budget::FACT_BUDGET, event_rx.recv())
                .await
                .expect("the barrier frame must be answered")
                .expect("channel open");
            assert!(
                !matches!(ev, TransportEvent::ServerException { .. }),
                "an EVENT_ADD exception is the subscription's, not the global \
                 hook's (C: cac.cpp:93-124 → eventAddExcep)"
            );
            if super::read_barrier::is_answer(&ev) {
                break;
            }
        }

        // The subscription-scoped delivery must appear. Pre-fix the
        // dispatcher's `_ => {}` arm swallowed it and only the global
        // `ServerError` hook fired.
        assert!(
            matches!(
                sub.rx.take_deliverable(),
                Some(Err(epics_base_rs::error::CaError::ServerError(ECA_TOLARGE)))
            ),
            "CA_PROTO_ERROR echoing EVENT_ADD must be routed to the \
             subscription (C: eventAddExcep → ioExceptionNotify)"
        );
        // ...and ONLY there. libca's jump table (`cac.cpp:93-124`) sends
        // EVENT_ADD to `eventAddExcep`, which completes the subscription
        // callback; the global hook (`cac::defaultExcep`) is not on that path.
        // The loop has sent everything the frame produced once it has ended.
        drop(client);
        let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, loop_handle).await;
        while let Ok(event) = event_rx.try_recv() {
            assert!(
                !matches!(event, TransportEvent::ServerException { .. }),
                "an EVENT_ADD exception is the subscription's, not the global \
                 hook's (C: cac.cpp:93-124 → eventAddExcep)"
            );
        }
    }

    /// The asymmetry C encodes in the jump table: read/write use
    /// `ioExceptionNotifyAndUninstall`, EVENT_ADD does not. A read error
    /// must therefore still complete-and-remove its in-flight IO, and must
    /// NOT emit a subscription-scoped error.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn r8_16_error_echoing_read_notify_still_uninstalls_the_io() {
        let server_addr: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let (event_tx, mut event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, _write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let (_ba_tx, ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let (client_io, server_io) = tokio::io::duplex(256);

        const IOID: u32 = 7;
        let (reply_tx, reply_rx) = tokio::sync::oneshot::channel();
        let io = crate::client::types::CircuitIo::new();
        let sub = super::super::subscription::install_for_test(&io, IOID);
        io.insert_read(
            IOID,
            super::super::types::ReadWaiter::OneShot {
                cid: 0x2A,
                mode: super::super::types::ReadReplyMode::Plain,
                reply_tx,
            },
        );

        let loop_handle = tokio::spawn(read_loop(
            server_io,
            server_addr,
            0,
            event_tx,
            DirectServerWriter::new(write_tx, io.clone()),
            ba_rx,
            std::sync::Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));

        const ECA_GETFAIL: u32 = 0xC4;
        let frame = error_frame(CA_PROTO_READ_NOTIFY, IOID, ECA_GETFAIL, 0x2A);
        let mut client = client_io;
        client.write_all(&frame).await.expect("write ERROR frame");
        client.flush().await.expect("flush");

        let got = tokio::time::timeout(fact_budget::FACT_BUDGET, reply_rx)
            .await
            .expect("read waiter must be completed by the echoed READ_NOTIFY error")
            .expect("waiter must not be dropped without a reply")
            .settle()
            .await;
        assert!(
            matches!(
                got,
                Err(epics_base_rs::error::CaError::ServerError(ECA_GETFAIL))
            ),
            "read error must carry the ECA status"
        );
        assert!(
            !io.pending_reads().contains(&IOID),
            "read exceptions uninstall the IO (C: ioExceptionNotifyAndUninstall)"
        );

        // No subscription-scoped delivery for a read echo, not even to a
        // subscription whose id is the read's. The barrier is written behind
        // the ERROR frame: the loop answers frames in stream order, so
        // anything the ERROR was going to deliver is delivered when the
        // barrier's event lands.
        client
            .write_all(&super::read_barrier::frame())
            .await
            .expect("write the barrier frame");
        client.flush().await.expect("flush");
        loop {
            let ev = tokio::time::timeout(fact_budget::FACT_BUDGET, event_rx.recv())
                .await
                .expect("the barrier frame must be answered")
                .expect("channel open");
            if super::read_barrier::is_answer(&ev) {
                break;
            }
        }
        assert!(
            sub.rx.take_deliverable().is_none(),
            "a READ_NOTIFY echo must not be routed to a subscription"
        );

        drop(client);
        let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, loop_handle).await;
    }

    /// An ERROR echo of a recovery re-read is that IO's reply too: it
    /// leaves its circuit's table, as the get's does above, and its status
    /// reaches the subscription. C's `cac::readExcep` (`cac.cpp:1040-1047`)
    /// hands it to `netSubscription::exception` (`netSubscription.cpp:109-131`),
    /// which runs the subscriber's handler (`oldSubscription.cpp:80-92`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn error_echoing_a_recovery_re_read_reaches_its_subscription() {
        let (event_tx, mut event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, _write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let (_ba_tx, ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let in_flight = super::super::types::InFlightOps::new();
        let (mut client, server_io) = tokio::io::duplex(256);
        let io = crate::client::types::CircuitIo::new();
        let sub = super::super::subscription::install_for_test(&io, 7);
        let ioid = io.register_sub_update(&in_flight, 0x2A, 7).unwrap();

        let loop_handle = tokio::spawn(read_loop(
            server_io,
            "127.0.0.1:5064".parse().unwrap(),
            0,
            event_tx,
            DirectServerWriter::new(write_tx, io.clone()),
            ba_rx,
            std::sync::Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));

        client
            .write_all(&error_frame(CA_PROTO_READ_NOTIFY, ioid, 0xC4, 0x2A))
            .await
            .expect("write ERROR frame");
        client
            .write_all(&super::read_barrier::frame())
            .await
            .expect("write");
        client.flush().await.expect("flush");
        loop {
            let ev = tokio::time::timeout(fact_budget::FACT_BUDGET, event_rx.recv())
                .await
                .expect("the barrier frame must be answered")
                .expect("channel open");
            if super::read_barrier::is_answer(&ev) {
                break;
            }
        }
        assert!(
            matches!(
                sub.rx.take_deliverable(),
                Some(Err(epics_base_rs::error::CaError::ServerError(0xC4)))
            ),
            "the subscriber gets the echoed status"
        );
        assert!(io.pending_sub_updates().is_empty());

        drop(client);
        let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, loop_handle).await;
    }
    /// A server's ECA_DISCONN, as a gateway relays its upstream's, is the
    /// same `Disconnected` a lost circuit gives, on a read reply, a put
    /// reply and a put's ERROR echo alike.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_servers_eca_disconn_is_disconnected() {
        use crate::protocol::ECA_DISCONN;
        use epics_base_rs::error::CaError;
        let server_addr: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let (event_tx, _event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, _write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let (_ba_tx, ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let (client_io, server_io) = tokio::io::duplex(256);

        const READ: u32 = 7;
        const PUT: u32 = 8;
        const ECHOED_PUT: u32 = 9;
        let io = crate::client::types::CircuitIo::new();
        let (read_tx, read_rx) = tokio::sync::oneshot::channel();
        io.insert_read(
            READ,
            super::super::types::ReadWaiter::OneShot {
                cid: 0x2A,
                mode: super::super::types::ReadReplyMode::Plain,
                reply_tx: read_tx,
            },
        );
        let (put_tx, put_rx) = tokio::sync::oneshot::channel();
        io.insert_write(PUT, 0x2A, put_tx);
        let (echoed_tx, echoed_rx) = tokio::sync::oneshot::channel();
        io.insert_write(ECHOED_PUT, 0x2A, echoed_tx);

        let loop_handle = tokio::spawn(read_loop(
            server_io,
            server_addr,
            0,
            event_tx,
            DirectServerWriter::new(write_tx, io.clone()),
            ba_rx,
            std::sync::Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));

        let reply = |cmmd, ioid, postsize: u16| {
            let mut h = CaHeader::new(cmmd);
            h.data_type = 6;
            h.count = 1;
            h.postsize = postsize;
            h.cid = ECA_DISCONN;
            h.available = ioid;
            let mut frame = h.to_bytes().to_vec();
            frame.resize(CaHeader::SIZE + postsize as usize, 0);
            frame
        };
        let mut client = client_io;
        for frame in [
            reply(CA_PROTO_READ_NOTIFY, READ, 8),
            reply(CA_PROTO_WRITE_NOTIFY, PUT, 0),
            error_frame(CA_PROTO_WRITE_NOTIFY, ECHOED_PUT, ECA_DISCONN, 0x2A),
        ] {
            client.write_all(&frame).await.expect("write a reply");
        }
        client.flush().await.expect("flush");

        async fn answered<T>(
            rx: tokio::sync::oneshot::Receiver<Answer<T>>,
        ) -> epics_base_rs::error::CaResult<T> {
            tokio::time::timeout(fact_budget::FACT_BUDGET, rx)
                .await
                .expect("answered inside the budget")
                .expect("answered, not dropped")
                .settle()
                .await
        }
        let read = answered(read_rx).await;
        let put = answered(put_rx).await;
        let echoed = answered(echoed_rx).await;

        drop(client);
        let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, loop_handle).await;

        assert!(
            matches!(read, Err(CaError::Disconnected)),
            "read: {:?}",
            read.err()
        );
        assert!(matches!(put, Err(CaError::Disconnected)), "put: {put:?}");
        assert!(
            matches!(echoed, Err(CaError::Disconnected)),
            "echoed put: {echoed:?}"
        );
    }
}

#[cfg(test)]
mod flow_control_tests {
    //! R6-17: CA flow control keys on OS socket-buffer occupancy, exactly like
    //! C `tcpRecvThread::run` (`tcpiiu.cpp:543-572`). `busyStateDetected` is
    //! set only after `maxContiguousFrames` consecutive receive frames each
    //! left bytes pending in the OS, and is cleared the *first* time the
    //! socket reads clean — "w/o waiting for more data to arrive". Consumer
    //! backlog is not an input, so a stalled reader can never latch
    //! `EVENTS_OFF` on for the circuit's other subscriptions.
    use super::*;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicBool, Ordering};
    use tokio::io::AsyncWriteExt;

    /// Drive `read_loop` with a scriptable occupancy probe and collect the
    /// flow-control frames it emits.
    ///
    /// The probe is also the barrier. `read_loop` calls it once per receive
    /// frame and sends that frame's EVENTS_OFF/ON right after it with no
    /// await between, so while the probe is parked the write queue holds
    /// exactly what the earlier frames sent.
    struct Harness {
        client: tokio::io::DuplexStream,
        writes: mpsc::UnboundedReceiver<Vec<u8>>,
        busy: Arc<AtomicBool>,
        evaluated: mpsc::UnboundedReceiver<()>,
        release: std::sync::mpsc::Sender<()>,
        _events: mpsc::UnboundedReceiver<TransportEvent>,
        task: tokio::task::JoinHandle<()>,
    }

    fn harness() -> Harness {
        let (event_tx, _events) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, writes) = mpsc::unbounded_channel::<Vec<u8>>();
        let (_ba_tx, ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let busy = Arc::new(AtomicBool::new(false));
        let (evaluated_tx, evaluated) = mpsc::unbounded_channel::<()>();
        let (release, released) = std::sync::mpsc::channel::<()>();
        let released = std::sync::Mutex::new(released);
        let probe: OsRecvQueueProbe = {
            let busy = Arc::clone(&busy);
            Arc::new(move || {
                let pending = busy.load(Ordering::SeqCst);
                let _ = evaluated_tx.send(());
                // A dropped harness releases every later frame.
                let _ = released.lock().unwrap().recv();
                pending
            })
        };
        let (client, server_io) = tokio::io::duplex(64 * 1024);
        let task = tokio::spawn(read_loop(
            server_io,
            "127.0.0.1:5064".parse().unwrap(),
            0,
            event_tx,
            DirectServerWriter::new(write_tx, crate::client::types::CircuitIo::new()),
            ba_rx,
            Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
            probe,
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));
        Harness {
            client,
            writes,
            busy,
            evaluated,
            release,
            _events,
            task,
        }
    }

    /// Push one CA_PROTO_ECHO frame — a complete, harmless message — and
    /// return what the frames before it sent, read while `read_loop` is
    /// parked in this frame's probe. The next frame is written only after
    /// this one is evaluated, so every call is exactly one receive frame.
    async fn frame(h: &mut Harness) -> Vec<u16> {
        read(h, &CaHeader::new(CA_PROTO_ECHO).to_bytes()).await
    }

    /// [`frame`] for any bytes, which `read_loop` must take in one read.
    async fn read(h: &mut Harness, bytes: &[u8]) -> Vec<u16> {
        h.client.write_all(bytes).await.expect("write");
        h.client.flush().await.expect("flush");
        tokio::time::timeout(fact_budget::FACT_BUDGET, h.evaluated.recv())
            .await
            .expect("read_loop never evaluated the frame")
            .expect("read_loop ended");
        let mut sent = Vec::new();
        while let Ok(frame) = h.writes.try_recv() {
            sent.push(CaHeader::from_bytes(&frame).expect("header").cmmd);
        }
        h.release
            .send(())
            .expect("read_loop is parked in the probe");
        sent
    }

    /// The flow-control frame the last [`frame`] sent.
    async fn sent_by_last_frame(h: &mut Harness) -> u16 {
        let frame = tokio::time::timeout(fact_budget::FACT_BUDGET, h.writes.recv())
            .await
            .expect("the frame sent nothing")
            .expect("read_loop ended");
        CaHeader::from_bytes(&frame).expect("header").cmmd
    }

    /// The trigger is `max_contiguous_frames()` CONSECUTIVE busy frames —
    /// frame N-1 must not fire, frame N must. Then the very next drained read
    /// must lift it, with no consumer having drained anything.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn r6_17_events_off_at_the_contiguous_frame_boundary() {
        let trigger = crate::protocol::max_contiguous_frames();
        let mut h = harness();

        // Frames 1..trigger-1 with bytes still pending: under the bound, so
        // none of them asks for flow control — read at frame `trigger`.
        h.busy.store(true, Ordering::SeqCst);
        for _ in 0..trigger - 1 {
            assert_eq!(frame(&mut h).await, Vec::<u16>::new());
        }
        assert_eq!(
            frame(&mut h).await,
            Vec::<u16>::new(),
            "{} contiguous busy frames is one short of the bound — no EVENTS_OFF",
            trigger - 1
        );
        assert_eq!(
            sent_by_last_frame(&mut h).await,
            CA_PROTO_EVENTS_OFF,
            "the {trigger}th contiguous busy frame must trip EVENTS_OFF"
        );

        // Socket drains. No consumer did anything — libca lifts flow control
        // on the socket alone, immediately, on the very next frame.
        h.busy.store(false, Ordering::SeqCst);
        assert_eq!(frame(&mut h).await, Vec::<u16>::new());
        assert_eq!(
            sent_by_last_frame(&mut h).await,
            CA_PROTO_EVENTS_ON,
            "a drained socket must lift EVENTS_OFF immediately, with no \
             consumer-side drain"
        );

        h.task.abort();
    }

    /// C receives into `COM_BUF_SIZE` buffers and scales the trigger in
    /// them, so EVENTS_OFF trips at `max_contiguous_frames()` buffers of
    /// busy bytes however they were split into reads. One monitor body,
    /// large enough for the read room to grow, is fed one read at a time.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn events_off_trips_at_one_byte_backlog_whatever_the_read_size() {
        use crate::protocol::COM_BUF_SIZE;
        let trigger = crate::protocol::max_contiguous_frames();
        let total = trigger * COM_BUF_SIZE;
        let body = total - CaHeader::SIZE - crate::protocol::EXTENDED_EXTRA;
        let mut hdr = CaHeader::new(CA_PROTO_EVENT_ADD);
        hdr.set_payload_size(body, body as u32, crate::protocol::CA_MINOR_VERSION)
            .unwrap();
        hdr.data_type = 4;
        hdr.cid = ECA_NORMAL;
        hdr.available = 1;
        let mut msg = hdr.to_bytes_extended().to_vec();
        msg.resize(total, 0);

        let mut h = harness();
        h.busy.store(true, Ordering::SeqCst);
        let (mut fed, mut largest) = (0, 0);
        while fed < total {
            // The room `read_loop` gives a read, within the pipe's 64 KiB.
            let room = COM_BUF_SIZE.max((total - fed).min(fed)).min(64 * 1024);
            let piece = room.min(total - fed);
            assert_eq!(
                read(&mut h, &msg[fed..fed + piece]).await,
                Vec::<u16>::new(),
                "{fed} of {total} busy bytes must not trip EVENTS_OFF"
            );
            fed += piece;
            largest = largest.max(piece);
        }
        assert!(largest > COM_BUF_SIZE, "no read was larger than one buffer");
        assert_eq!(
            sent_by_last_frame(&mut h).await,
            CA_PROTO_EVENTS_OFF,
            "{total} busy bytes are {trigger} buffers and must trip EVENTS_OFF"
        );

        h.task.abort();
    }

    /// The reads that drain a refused oversize body count toward
    /// EVENTS_OFF like any other, as C samples every buffer `processIncoming`
    /// accepted, the bytes `removeBytes` drained included (`tcpiiu.cpp:543`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn the_reads_draining_a_refused_body_count_toward_events_off() {
        if own_process::rerun_with_env(&[("EPICS_CA_AUTO_ARRAY_BYTES", "NO")]) {
            return;
        }
        use crate::protocol::COM_BUF_SIZE;
        let trigger = crate::protocol::max_contiguous_frames();
        let body = trigger * COM_BUF_SIZE;
        assert!(body > crate::protocol::max_recv_body_bytes().expect("a limit"));
        let mut hdr = CaHeader::new(CA_PROTO_EVENT_ADD);
        hdr.set_payload_size(body, 1, crate::protocol::CA_MINOR_VERSION)
            .unwrap();

        let mut h = harness();
        h.busy.store(true, Ordering::SeqCst);
        assert_eq!(
            read(&mut h, &hdr.to_bytes_extended()).await,
            Vec::<u16>::new()
        );
        let piece = vec![0u8; COM_BUF_SIZE];
        for drained in 1..trigger - 1 {
            assert_eq!(
                read(&mut h, &piece).await,
                Vec::<u16>::new(),
                "{drained} drained buffers after the header must not trip EVENTS_OFF"
            );
        }
        assert_eq!(read(&mut h, &piece).await, Vec::<u16>::new());
        assert_eq!(
            sent_by_last_frame(&mut h).await,
            CA_PROTO_EVENTS_OFF,
            "the header and {} drained buffers are {trigger} busy frames",
            trigger - 1
        );

        h.task.abort();
    }

    /// A busy run BROKEN by one clean read resets the contiguous count to 0
    /// (C `contigRecvMsgCount = 0u`), so the next busy run starts over from 1
    /// rather than resuming near the bound.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn r6_17_a_clean_read_resets_the_contiguous_count() {
        let trigger = crate::protocol::max_contiguous_frames();
        let mut h = harness();

        h.busy.store(true, Ordering::SeqCst);
        for _ in 0..trigger - 1 {
            assert_eq!(frame(&mut h).await, Vec::<u16>::new());
        }
        // One clean read breaks the run.
        h.busy.store(false, Ordering::SeqCst);
        assert_eq!(frame(&mut h).await, Vec::<u16>::new());

        // Back to busy: a fresh run of trigger-1 must still be under the
        // bound, read at the frame after it.
        h.busy.store(true, Ordering::SeqCst);
        for _ in 0..trigger - 1 {
            assert_eq!(frame(&mut h).await, Vec::<u16>::new());
        }
        assert_eq!(
            frame(&mut h).await,
            Vec::<u16>::new(),
            "the clean read must have reset the count — the run restarts at 1"
        );

        h.task.abort();
    }

    /// C `cac.cpp:233-237`: the trigger scales with EPICS_CA_MAX_ARRAY_BYTES,
    /// and at the C default one max-size array is exactly one receive buffer,
    /// so it stays at `contiguousMsgCountWhichTriggersFlowControl` = 10.
    #[test]
    fn r6_17_max_contiguous_frames_scales_from_max_array_bytes() {
        use crate::protocol::{
            COM_BUF_SIZE, MAX_TCP, max_array_bytes_buffer, max_contiguous_frames,
        };
        assert_eq!(
            MAX_TCP / COM_BUF_SIZE,
            1,
            "bufsPerArray is not > 1 at the C default"
        );
        assert!(
            max_array_bytes_buffer() >= MAX_TCP,
            "C rounds up to MAX_TCP"
        );
        assert!(
            max_contiguous_frames() >= 10,
            "never below C's contiguousMsgCountWhichTriggersFlowControl"
        );
    }
}

// Host/tokio-only, and for one reason: these are **virtual-time** tests. They
// compress 30-50 s of watchdog arithmetic into microseconds with
// `#[tokio::test(start_paused = true)]`, which advances *tokio's* clock. The
// circuit path now takes its deadlines and its timeouts from the
// `runtime::task` seam (it has to — the RTEMS target has no tokio reactor for
// them to run on), and under `exec_backend` that seam is the delayed-callback
// timer on the real `std::time` clock, which `start_paused` cannot move. So
// under that feature these would wait out the wall clock rather than test
// anything, in the same way `server_connection_drop_tests` below is
// inapplicable there.
//
// What they cover — the deadline arithmetic itself — is backend-independent
// and is covered in the default configuration, which is where they run.
#[cfg(all(test, tokio_backend))]
mod recv_watchdog_tests {
    //! R6-16: an echo-probe timeout on the receive watchdog must mark the
    //! circuit unresponsive and KEEP the socket. C `tcpRecvWatchdog::expire`
    //! returns `noRestart` after `receiveTimeoutNotify`
    //! (`tcpRecvWatchdog.cpp:54-81`); `tcpiiu::unresponsiveCircuitNotify`
    //! (`tcpiiu.cpp:899-941`) cancels both watchdogs, re-arms one more echo,
    //! raises `ECA_UNRESPTMO`, and never touches the socket. Only a genuine
    //! socket error tears the circuit down (`tcpiiu.cpp:586-601`).
    use super::*;
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::AsyncWriteExt;

    /// Idle expiry → echo probe → echo timeout must emit exactly one
    /// `CircuitUnresponsive`, a second echo, and NO `TcpClosed` — not even
    /// after many further echo-timeout windows elapse. Pre-fix the loop
    /// closed on the second echo timeout.
    #[tokio::test(start_paused = true)]
    async fn r6_16_echo_timeout_marks_unresponsive_and_keeps_socket() {
        let server_addr: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let (event_tx, mut event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, mut write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let (_ba_tx, ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let unresponsive = Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new()));
        // A silent-but-open peer: the duplex never yields a byte, and we hold
        // `client_io` so the read never hits EOF.
        let (client_io, server_io) = tokio::io::duplex(256);

        let loop_handle = tokio::spawn(read_loop(
            server_io,
            server_addr,
            0,
            event_tx,
            DirectServerWriter::new(
                write_tx,
                crate::client::types::CircuitIo::with_minor(CA_MINOR_VERSION),
            ),
            ba_rx,
            Arc::clone(&unresponsive),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));

        let idle = Duration::from_secs(echo_idle_secs(TEST_CONN_TMO));
        let echo = Duration::from_secs(ECHO_TIMEOUT_SECS);

        // Idle expiry: first echo probe departs, circuit still responsive.
        tokio::time::sleep(idle + Duration::from_millis(100)).await;
        let first = write_rx.try_recv().expect("idle expiry must send an echo");
        assert_eq!(
            CaHeader::from_bytes(&first).unwrap().cmmd,
            CA_PROTO_ECHO,
            "idle expiry must probe a CA 4.3 or later circuit with an ECHO"
        );
        assert!(
            event_rx.try_recv().is_err(),
            "no event before the echo actually times out"
        );

        // Echo timeout: unresponsive + one trailing probe (C re-arms
        // `echoRequestPending` inside `unresponsiveCircuitNotify`).
        tokio::time::sleep(echo + Duration::from_millis(100)).await;
        assert!(
            matches!(
                event_rx.try_recv(),
                Ok(TransportEvent::CircuitUnresponsive { .. })
            ),
            "echo timeout must emit CircuitUnresponsive"
        );
        assert!(
            write_rx.try_recv().is_ok(),
            "unresponsiveCircuitNotify must re-arm one more echo request"
        );

        // The watchdog is now cancelled. Let ten more echo windows elapse:
        // no further probes, no further events, and above all no TcpClosed.
        tokio::time::sleep(echo * 10).await;
        assert!(
            write_rx.try_recv().is_err(),
            "a cancelled watchdog must not keep probing"
        );
        match event_rx.try_recv() {
            Err(_) => {}
            Ok(_) => panic!("unresponsive circuit must be kept, not torn down"),
        }
        assert!(
            !loop_handle.is_finished(),
            "read_loop must stay alive on an unresponsive circuit"
        );

        // Recovery: the timed-out probe's late answer earns another probe
        // (C `probeTimeoutDetected`), and that probe's answer re-arms the
        // watchdog and emits the sole CircuitResponsive.
        let mut client = client_io;
        client
            .write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
            .await
            .expect("write echo reply");
        client.flush().await.expect("flush");
        assert!(
            matches!(
                tokio::time::timeout(fact_budget::FACT_BUDGET, write_rx.recv()).await,
                Ok(Some(_))
            ),
            "a late answer must send another probe"
        );
        client
            .write_all(&read_barrier::frame())
            .await
            .expect("write barrier");
        client.flush().await.expect("flush");
        #[derive(Debug)]
        enum Seen {
            Event,
            Barrier,
        }
        fact_budget::barrier::until_async(
            "a late answer must leave the circuit unresponsive",
            |s: &Seen| matches!(s, Seen::Event),
            |s: &Seen| matches!(s, Seen::Barrier),
            async |remaining| {
                let ev = tokio::time::timeout(remaining, event_rx.recv())
                    .await
                    .ok()??;
                Some(if read_barrier::is_answer(&ev) {
                    Seen::Barrier
                } else {
                    Seen::Event
                })
            },
        )
        .await;
        client
            .write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
            .await
            .expect("write echo reply");
        client.flush().await.expect("flush");
        assert!(
            matches!(
                tokio::time::timeout(fact_budget::FACT_BUDGET, event_rx.recv()).await,
                Ok(Some(TransportEvent::CircuitResponsive { .. }))
            ),
            "the answer to that probe must recover the circuit"
        );

        // Re-armed: the next idle window probes again.
        tokio::time::sleep(idle + Duration::from_millis(100)).await;
        assert!(
            write_rx.try_recv().is_ok(),
            "the watchdog must be re-armed after recovery"
        );

        drop(client);
        let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, loop_handle).await;
    }

    /// A genuine socket error (peer closes → EOF) is still the one thing that
    /// tears the circuit down (C `tcpiiu.cpp:586-601`).
    #[tokio::test(start_paused = true)]
    async fn r6_16_socket_eof_still_closes() {
        let server_addr: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let (event_tx, mut event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, _write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let (_ba_tx, ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let (client_io, server_io) = tokio::io::duplex(256);

        let loop_handle = tokio::spawn(read_loop(
            server_io,
            server_addr,
            0,
            event_tx,
            DirectServerWriter::new(write_tx, crate::client::types::CircuitIo::new()),
            ba_rx,
            Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));

        drop(client_io);
        let closed = tokio::time::timeout(fact_budget::FACT_BUDGET, event_rx.recv())
            .await
            .expect("EOF must close promptly");
        assert!(
            closed.is_none(),
            "a real socket error must still close the loop"
        );
        let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, loop_handle).await;
    }
    /// A read loop on `io`, with the recovery re-read `(cid 42, subid 7)`
    /// registered on `owner` under the returned ioid.
    fn recovery_read_loop(
        owner: &CircuitIo,
        io: Arc<CircuitIo>,
    ) -> (
        u32,
        tokio::io::DuplexStream,
        mpsc::UnboundedReceiver<TransportEvent>,
        tokio::task::JoinHandle<()>,
    ) {
        let (event_tx, event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, _write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let (_ba_tx, ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let in_flight = super::super::types::InFlightOps::new();
        let (client_io, server_io) = tokio::io::duplex(1024);
        let ioid = owner.register_sub_update(&in_flight, 42, 7).unwrap();
        let loop_handle = tokio::spawn(read_loop(
            server_io,
            "127.0.0.1:5064".parse().unwrap(),
            0,
            event_tx,
            DirectServerWriter::new(write_tx, io),
            ba_rx,
            std::sync::Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));
        (ioid, client_io, event_rx, loop_handle)
    }

    async fn await_barrier(event_rx: &mut mpsc::UnboundedReceiver<TransportEvent>) {
        loop {
            let ev = tokio::time::timeout(fact_budget::FACT_BUDGET, event_rx.recv())
                .await
                .expect("the barrier frame must be answered")
                .expect("channel open");
            if super::read_barrier::is_answer(&ev) {
                return;
            }
        }
    }

    /// DBR_DOUBLE `3.5` as the `READ_NOTIFY` reply to `ioid`.
    fn recovery_reply(ioid: u32) -> Vec<u8> {
        let mut hdr = CaHeader::new(CA_PROTO_READ_NOTIFY);
        hdr.data_type = 6;
        hdr.count = 1;
        hdr.postsize = 8;
        hdr.cid = crate::protocol::ECA_NORMAL;
        hdr.available = ioid;
        let mut frame = hdr.to_bytes().to_vec();
        frame.extend_from_slice(&3.5f64.to_be_bytes());
        frame
    }

    /// R18-18: the `READ_NOTIFY` the coordinator issues when a circuit becomes
    /// responsive again is C's `tcpiiu::subscriptionUpdateRequest`
    /// (`tcpiiu.cpp:1636-1641`), which puts the *subscription's* id in the
    /// request so the reply reaches the monitor callback. The port's `ioid`
    /// space is separate, so `CircuitIo::register_sub_update` records the
    /// owner; the reply must reach the subscription, not be dropped for
    /// want of a get waiter (pre-fix: nothing was ever emitted, so a
    /// `camonitor` never re-posted the value after the IOC un-hung).
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn recovery_read_notify_reply_posts_to_the_subscription() {
        let io = CircuitIo::new();
        let sub = super::super::subscription::install_for_test(&io, 7);
        let (ioid, mut client, mut event_rx, loop_handle) = recovery_read_loop(&io, io.clone());

        client
            .write_all(&recovery_reply(ioid))
            .await
            .expect("write");
        client
            .write_all(&super::read_barrier::frame())
            .await
            .expect("write");
        client.flush().await.expect("flush");
        await_barrier(&mut event_rx).await;

        match sub.rx.take_deliverable() {
            Some(Ok(update)) => assert_eq!(update.value, EpicsValue::Double(3.5)),
            other => panic!("the recovery re-read reply must reach subscription 7: {other:?}"),
        }
        assert!(
            io.pending_sub_updates().is_empty(),
            "the record is consumed by the reply"
        );

        drop(client);
        let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, loop_handle).await;
    }

    /// The re-read's id names an IO of the circuit it went out on: the
    /// same id arriving on another circuit is no reply to it.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_recovery_reply_on_another_circuit_is_not_posted() {
        let owner = CircuitIo::new();
        let reading = CircuitIo::new();
        let sub = super::super::subscription::install_for_test(&reading, 7);
        let (ioid, mut client, mut event_rx, loop_handle) =
            recovery_read_loop(&owner, reading.clone());

        client
            .write_all(&recovery_reply(ioid))
            .await
            .expect("write");
        client
            .write_all(&super::read_barrier::frame())
            .await
            .expect("write");
        client.flush().await.expect("flush");

        await_barrier(&mut event_rx).await;
        assert!(
            sub.rx.take_deliverable().is_none(),
            "another circuit's reply was posted to the subscription"
        );
        assert_eq!(owner.pending_sub_updates(), vec![ioid]);

        drop(client);
        let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, loop_handle).await;
    }
}

/// The send post-condition, tested against the only writer shape that can tell
/// the two halves of it apart.
///
/// Ungated on purpose. Nothing here is virtual-time — there is no clock in
/// either case — so unlike `write_loop_timeout_tests` these run in every
/// feature configuration, including the one where the TLS path builds.
#[cfg(test)]
mod circuit_send_tests {
    use super::*;
    use std::pin::Pin;
    use std::sync::Arc;
    use std::task::{Context, Poll};

    /// A writer that buffers above the socket — `tokio_rustls::TlsStream`'s
    /// shape reduced to the one property that matters here. `poll_write` takes
    /// the plaintext into a private buffer and reports every byte as written;
    /// only `poll_flush` moves it to `socket`, which stands for the bytes a
    /// peer could actually read.
    ///
    /// Not a hypothetical: rustls encrypts into its own outgoing buffer and
    /// `poll_write` returns the plaintext it consumed, so on a real TLS
    /// circuit "the write returned 32" and "32 bytes left this host" are
    /// different statements.
    pub(super) struct BufferedAboveSocketWriter {
        staged: Vec<u8>,
        socket: Arc<std::sync::Mutex<Vec<u8>>>,
    }

    impl BufferedAboveSocketWriter {
        pub(super) fn new(socket: Arc<std::sync::Mutex<Vec<u8>>>) -> Self {
            Self {
                staged: Vec::new(),
                socket,
            }
        }
    }

    impl AsyncWrite for BufferedAboveSocketWriter {
        fn poll_write(
            self: Pin<&mut Self>,
            _cx: &mut Context<'_>,
            buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            self.get_mut().staged.extend_from_slice(buf);
            Poll::Ready(Ok(buf.len()))
        }

        fn poll_flush(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            let this = self.get_mut();
            let staged = std::mem::take(&mut this.staged);
            this.socket.lock().unwrap().extend_from_slice(&staged);
            Poll::Ready(Ok(()))
        }

        fn poll_shutdown(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }
    }

    /// The bytes have left the process when `send_on_circuit` returns, with no
    /// later write to push them.
    ///
    /// This is what the name-service circuit's handshake, search frames and
    /// echo probes now rest on. Those three sites cannot be tested through a
    /// TLS circuit today — `split_circuit` has no TLS arm — so the rule they
    /// depend on is pinned here instead of at each of them.
    #[epics_macros_rs::epics_test]
    async fn send_on_circuit_leaves_nothing_in_a_writer_that_buffers_above_the_socket() {
        let socket = Arc::new(std::sync::Mutex::new(Vec::new()));
        let mut writer = BufferedAboveSocketWriter::new(socket.clone());
        let frame = vec![0xAAu8; 32];

        assert!(
            matches!(
                send_on_circuit(&mut writer, &frame, TEST_CONN_TMO, &mut || OnStall::Stop).await,
                SendEnd::OnWire
            ),
            "a writer that is always ready never reaches the stall policy"
        );

        assert_eq!(
            *socket.lock().unwrap(),
            frame,
            "a writer that buffers above the socket delivers on flush and on \
             nothing else, so `write_all` returning Ok is not a send"
        );
    }

    /// Takes one unit of its task's turn a write, as a socket does, and has
    /// room for as many bytes as `room` says, the last first; then for all.
    struct Socket {
        room: Vec<usize>,
    }

    fn unit(cx: &mut Context<'_>) -> Poll<()> {
        #[cfg(tokio_backend)]
        return tokio::task::coop::poll_proceed(cx).map(|unit| unit.made_progress());
        #[cfg(exec_backend)]
        epics_base_rs::runtime::turn::poll(cx, |_| Poll::Ready(()))
    }

    impl AsyncWrite for Socket {
        fn poll_write(
            mut self: Pin<&mut Self>,
            cx: &mut Context<'_>,
            buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            std::task::ready!(unit(cx));
            match self.room.pop() {
                Some(0) => {
                    cx.waker().wake_by_ref();
                    Poll::Pending
                }
                Some(room) => Poll::Ready(Ok(room)),
                None => Poll::Ready(Ok(buf.len())),
            }
        }

        fn poll_flush(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }

        fn poll_shutdown(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }
    }

    struct Moved(usize);

    impl SendWatch for Moved {
        fn stalled(&mut self) -> OnStall {
            OnStall::Stop
        }

        fn backlog_moved(&mut self) {
            self.0 += 1;
        }
    }

    /// A write its task's spent turn puts off is no backlog: the peer may be
    /// dead, and the notice would give a running probe another window. Without
    /// the notice of a full one, a live peer is taken for dead.
    #[epics_macros_rs::epics_test]
    async fn only_a_full_socket_is_backlog() {
        use epics_base_rs::runtime::{task::Reactor, turn};
        let reactor = Reactor::current().expect("reactor");
        for (units, room, notices) in [
            (0, vec![], 0),
            (0, vec![0], 1),
            (1, vec![], 0),
            (1, vec![0], 1),
            (1, vec![16], 1),
            (2, vec![0], 1),
        ] {
            let case = format!("{units} units, room {room:?}");
            let sent = reactor.spawn(async move {
                std::future::poll_fn(|cx| {
                    for _ in units..turn::UNITS {
                        assert!(unit(cx).is_ready());
                    }
                    assert_eq!(turn::spent(cx), units == 0);
                    Poll::Ready(())
                })
                .await;
                let (mut writer, mut moved) = (Socket { room }, Moved(0));
                let end = send_on_circuit(&mut writer, &[0; 32], TEST_CONN_TMO, &mut moved).await;
                assert!(matches!(end, SendEnd::OnWire));
                moved.0
            });
            assert_eq!(sent.await.expect("send"), notices, "{case}");
        }
    }

    /// A batch is on the wire only once `write_loop` has flushed the writer,
    /// and nothing later may be relied on to push it.
    ///
    /// A CA request that stops in the writer's own buffer is invisible to the
    /// server, so the server says nothing, so `read_loop` parks on its echo
    /// watchdog — and the request departs only when that watchdog's ECHO write
    /// happens to drain the buffer, one full `EPICS_CA_CONN_TMO` later.
    /// Measured on a real TLS circuit as 30.00 s for the CREATE_CHAN and
    /// 30.00 s again for the READ_NOTIFY that followed it.
    ///
    /// One frame and then nothing at all, which is what makes this a
    /// regression case rather than a re-measurement: with no later write to
    /// piggyback on, an unflushed batch simply never arrives.
    ///
    /// Awaiting `write_loop` itself, with the sender already dropped, is what
    /// keeps this out of `write_loop_timeout_tests` and its virtual clock:
    /// `recv` yields the queued frame before it reports the channel closed, so
    /// the loop returning IS "the batch has been dealt with". No clock is
    /// consulted either way — this writer is always ready, so the send
    /// watchdog never arms — and the test therefore runs under every feature,
    /// which the module that covers the same fix's timing arithmetic cannot.
    #[epics_macros_rs::epics_test]
    async fn a_batch_reaches_the_socket_without_a_later_write_to_push_it() {
        let server_addr: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let (event_tx, mut event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let io = crate::client::types::CircuitIo::new();
        let write_tx = DirectServerWriter::new(write_tx, io.clone());
        let unresponsive = Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new()));
        let socket = Arc::new(std::sync::Mutex::new(Vec::new()));
        let writer = BufferedAboveSocketWriter::new(socket.clone());

        let frame = vec![0xAAu8; 32];
        write_tx
            .send_frame(frame.clone())
            .expect("frame enqueue must succeed");
        drop(write_tx);

        send_all(write_loop(
            writer,
            write_rx,
            io.clone(),
            CircuitSendWatch::new(
                (server_addr, 0),
                event_tx,
                unresponsive.clone(),
                mpsc::unbounded_channel::<WatchdogNotice>().0,
            ),
            TEST_CONN_TMO,
        ));

        assert_eq!(
            *socket.lock().unwrap(),
            frame,
            "the frame must have left the writer; a writer that buffers above \
             the socket delivers on flush and on nothing else"
        );
        assert_eq!(
            io.queued_bytes(),
            0,
            "the queued bytes must not drop before the batch is on the wire"
        );
        assert!(
            !unresponsive.is_unresponsive(),
            "a send that completed must not have marked the circuit unresponsive"
        );
        assert!(
            event_rx.try_recv().is_err(),
            "a clean send emits no transport event"
        );
    }

    /// `ends`, a `write_loop` whose writer is always ready, up to its wait for
    /// the server's close.
    fn send_all(ends: impl Future<Output = ()>) {
        let cx = &mut Context::from_waker(std::task::Waker::noop());
        assert!(std::pin::pin!(ends).poll(cx).is_pending());
    }

    /// Takes every byte at once and records each write's length and the
    /// circuit's queued bytes at that moment.
    struct QueuedAtEachWrite {
        io: Arc<crate::client::types::CircuitIo>,
        seen: Arc<std::sync::Mutex<Vec<(usize, usize)>>>,
    }

    impl AsyncWrite for QueuedAtEachWrite {
        fn poll_write(
            self: Pin<&mut Self>,
            _cx: &mut Context<'_>,
            buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            let queued = self.io.queued_bytes();
            self.seen.lock().unwrap().push((buf.len(), queued));
            Poll::Ready(Ok(buf.len()))
        }

        fn poll_flush(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }

        fn poll_shutdown(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }
    }

    /// A backlog is written and counted off a bounded batch at a time, not
    /// copied whole into one buffer that is counted off only at its end.
    #[epics_macros_rs::epics_test]
    async fn a_backlog_is_counted_off_one_bounded_batch_at_a_time() {
        let (write_tx, write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let io = crate::client::types::CircuitIo::new();
        let write_tx = DirectServerWriter::new(write_tx, io.clone());
        let frame = 40 * 1024;
        for _ in 0..3 {
            write_tx.send_frame(vec![0x55u8; frame]).expect("queued");
        }
        drop(write_tx);
        let seen = Arc::new(std::sync::Mutex::new(Vec::new()));
        let writer = QueuedAtEachWrite {
            io: io.clone(),
            seen: seen.clone(),
        };

        send_all(write_loop(
            writer,
            write_rx,
            io.clone(),
            CircuitSendWatch::new(
                ("127.0.0.1:5064".parse().unwrap(), 0),
                mpsc::unbounded_channel().0,
                Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
                mpsc::unbounded_channel::<WatchdogNotice>().0,
            ),
            TEST_CONN_TMO,
        ));

        let seen = seen.lock().unwrap();
        let written: usize = seen.iter().map(|(len, _)| len).sum();
        assert_eq!(written, 3 * frame);
        let last_queued = seen.last().expect("written").1;
        assert_eq!(
            last_queued, frame,
            "the last frame's write sees only itself still queued; {seen:?}"
        );
        assert_eq!(io.queued_bytes(), 0);
    }

    struct ResetWriter;

    impl AsyncWrite for ResetWriter {
        fn poll_write(
            self: Pin<&mut Self>,
            _cx: &mut Context<'_>,
            _buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            Poll::Ready(Err(std::io::ErrorKind::ConnectionReset.into()))
        }

        fn poll_flush(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }

        fn poll_shutdown(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }
    }

    /// The bytes of a failed write are lost, not sent: they make no room for
    /// a request that waits, which its circuit's close then refuses.
    #[epics_macros_rs::epics_test]
    async fn a_failed_write_lets_no_waiting_request_go() {
        let (write_tx, write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let io = crate::client::types::CircuitIo::new();
        let write_tx = DirectServerWriter::new(write_tx, io.clone());
        write_tx.send_frame(vec![0; 1 << 20]).expect("queued");
        let mut wait = std::pin::pin!(io.send_backlog_drained());
        assert!(futures_util::poll!(wait.as_mut()).is_pending());

        write_loop(
            ResetWriter,
            write_rx,
            io.clone(),
            CircuitSendWatch::new(
                ("127.0.0.1:5064".parse().unwrap(), 0),
                mpsc::unbounded_channel().0,
                Arc::new(UnresponsiveGate::new(io.clone())),
                mpsc::unbounded_channel::<WatchdogNotice>().0,
            ),
            TEST_CONN_TMO,
        )
        .await;

        assert!(futures_util::poll!(wait.as_mut()).is_pending());
        io.close(crate::client::types::FencePoint::none());
        assert!(matches!(
            futures_util::poll!(wait),
            Poll::Ready(Err(crate::client::types::Refused::Gone))
        ));
    }
}

// Host/tokio-only, and for one reason: these are **virtual-time** tests. They
// compress 30-50 s of watchdog arithmetic into microseconds with
// `#[tokio::test(start_paused = true)]`, which advances *tokio's* clock. The
// circuit path now takes its deadlines and its timeouts from the
// `runtime::task` seam (it has to — the RTEMS target has no tokio reactor for
// them to run on), and under `exec_backend` that seam is the delayed-callback
// timer on the real `std::time` clock, which `start_paused` cannot move. So
// under that feature these would wait out the wall clock rather than test
// anything, in the same way `server_connection_drop_tests` below is
// inapplicable there.
//
// What they cover — the deadline arithmetic itself — is backend-independent
// and is covered in the default configuration, which is where they run.
#[cfg(all(test, tokio_backend))]
mod write_loop_timeout_tests {
    //! R2-40: a send-side stall in `write_loop` must mark the circuit
    //! unresponsive (`CircuitUnresponsive`) and KEEP the socket, resuming
    //! the same batch when the peer drains — matching C `sendTimeoutNotify`
    //! → `unresponsiveCircuitNotify` (`tcpiiu.cpp:879-940`), which keeps
    //! the socket and echo-probes rather than tearing the circuit down.
    //! The stall-safety that previously forced a close (a cancelled
    //! `write_all` leaving a truncated frame with an unknown byte count)
    //! is gone: `send_on_circuit` drives the batch with
    //! `writer.write(&bytes[written..])` and carries `written` across
    //! stalls, so a `Pending`-cancelled `write` (0 bytes per the
    //! `AsyncWrite` contract) resumes from the exact offset with no byte
    //! re-sent. `write_loop` supplies only the recovery policy. A
    //! permanently dead circuit is closed by the read-side echo watchdog,
    //! not here.
    use super::*;
    use std::pin::Pin;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::task::{Context, Poll};
    use std::time::Duration;
    use tokio::io::AsyncWrite;

    /// Mock writer that accepts a 4-byte prefix on the first
    /// `poll_write` (a CA-frame prefix landing on the socket) and then
    /// stalls forever — every later `poll_write` returns `Pending`.
    struct PartialThenStallWriter {
        first_write: Arc<AtomicUsize>,
    }

    impl AsyncWrite for PartialThenStallWriter {
        fn poll_write(
            self: Pin<&mut Self>,
            _cx: &mut Context<'_>,
            buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            if self.first_write.swap(1, Ordering::SeqCst) == 0 {
                let n = buf.len().min(4);
                Poll::Ready(Ok(n))
            } else {
                Poll::Pending
            }
        }

        fn poll_flush(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Pending
        }

        fn poll_shutdown(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }
    }

    /// Mock writer that accepts a 4-byte prefix (poll 0), then stalls the
    /// remainder for one full send-watchdog window before accepting it.
    /// `tokio::time::timeout` re-polls its inner future at the deadline, so
    /// the SAME `write` future must be `Pending` on both its initial poll
    /// (poll 1) and its deadline re-poll (poll 2) for the `Elapsed` arm to
    /// fire; only the NEW `write` future created after that (poll 3+)
    /// resumes. It records every byte it accepts so the test can prove each
    /// byte is sent exactly once across the stall.
    struct ResumeAfterStallWriter {
        polls: Arc<AtomicUsize>,
        recorded: Arc<std::sync::Mutex<Vec<u8>>>,
    }

    impl AsyncWrite for ResumeAfterStallWriter {
        fn poll_write(
            self: Pin<&mut Self>,
            _cx: &mut Context<'_>,
            buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            let p = self.polls.fetch_add(1, Ordering::SeqCst);
            if p == 1 || p == 2 {
                // Initial poll and deadline re-poll of the second `write`
                // future both stall, so `timeout` takes its `Elapsed` arm.
                return Poll::Pending;
            }
            let n = if p == 0 { buf.len().min(4) } else { buf.len() };
            self.recorded.lock().unwrap().extend_from_slice(&buf[..n]);
            Poll::Ready(Ok(n))
        }

        fn poll_flush(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }

        fn poll_shutdown(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }
    }

    fn test_addr() -> SocketAddr {
        "127.0.0.1:5064".parse().unwrap()
    }

    /// A send stall (partial frame accepted, then no progress within
    /// `connTMO`) must emit `CircuitUnresponsive`, set the shared
    /// unresponsive flag, and KEEP the socket — never `TcpClosed`, and
    /// the loop must stay alive resuming the batch.
    #[tokio::test(start_paused = true)]
    async fn r2_40_send_stall_marks_unresponsive_and_keeps_socket() {
        let server_addr = test_addr();
        let (event_tx, mut event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let io = crate::client::types::CircuitIo::new();
        let write_tx = DirectServerWriter::new(write_tx, io.clone());
        let unresponsive = Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new()));
        let writer = PartialThenStallWriter {
            first_write: Arc::new(AtomicUsize::new(0)),
        };

        let task = tokio::spawn(write_loop(
            writer,
            write_rx,
            io.clone(),
            CircuitSendWatch::new(
                (server_addr, 0),
                event_tx,
                unresponsive.clone(),
                mpsc::unbounded_channel::<WatchdogNotice>().0,
            ),
            TEST_CONN_TMO,
        ));

        write_tx
            .send_frame(vec![0xAAu8; 32])
            .expect("frame enqueue must succeed");

        // First event on the stall must be CircuitUnresponsive (keep the
        // socket), never TcpClosed. `TEST_CONN_TMO` (30 s) elapses on the
        // paused clock and the send watchdog fires.
        let evt = tokio::time::timeout(Duration::from_secs(60), event_rx.recv())
            .await
            .expect("write_loop must emit an event before 60 s")
            .expect("event channel must not be closed");
        match evt {
            TransportEvent::CircuitUnresponsive { server_addr: a, .. } => {
                assert_eq!(a, server_addr)
            }
            TransportEvent::TcpClosed { .. } => panic!(
                "R2-40: a send stall must mark the circuit unresponsive and \
                 KEEP the socket (C sendTimeoutNotify), not tear it down"
            ),
            _ => panic!("a send stall must emit CircuitUnresponsive"),
        }
        assert!(
            unresponsive.is_unresponsive(),
            "the shared unresponsive gate must be set on a send stall"
        );

        // No follow-up TcpClosed: the loop keeps the socket and retries
        // the same batch. The task must still be running.
        // absence-window: paused clock; it ends only once write_loop is parked, so a close it sends on the stall is in.
        let none = tokio::time::timeout(Duration::from_secs(2), event_rx.recv()).await;
        assert!(
            none.is_err(),
            "a send stall must not follow up with TcpClosed; the socket is kept"
        );
        assert!(
            !task.is_finished(),
            "write_loop must keep running (resuming the batch), not exit on a stall"
        );
        task.abort();
    }

    /// A stalled send reports the circuit once. C's `tcpSendWatchdog::expire`
    /// returns `noRestart` after `sendTimeoutNotify` (`tcpSendWatchdog.cpp:
    /// 59-63`), so once a probe's answer has ended the episode, the same blocked send
    /// cannot open another and take the channels down a second time.
    #[tokio::test(start_paused = true)]
    async fn a_stalled_send_reports_the_circuit_unresponsive_once() {
        let server_addr = test_addr();
        let (event_tx, mut event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let io = crate::client::types::CircuitIo::new();
        let write_tx = DirectServerWriter::new(write_tx, io.clone());
        let unresponsive = Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new()));
        let writer = PartialThenStallWriter {
            first_write: Arc::new(AtomicUsize::new(1)),
        };

        let task = tokio::spawn(write_loop(
            writer,
            write_rx,
            io.clone(),
            CircuitSendWatch::new(
                (server_addr, 0),
                event_tx.clone(),
                unresponsive.clone(),
                mpsc::unbounded_channel::<WatchdogNotice>().0,
            ),
            TEST_CONN_TMO,
        ));
        write_tx.send_frame(vec![0xAAu8; 32]).unwrap();

        // not-a-wait: paused clock; steps just past CONN_TMO, the deadline under test.
        tokio::time::sleep(TEST_CONN_TMO + Duration::from_millis(1)).await;
        assert!(matches!(
            event_rx.try_recv(),
            Ok(TransportEvent::CircuitUnresponsive { .. })
        ));
        // The server answers a probe while still not reading.
        unresponsive.mark_responsive(&event_tx, server_addr, 0);
        assert!(matches!(
            event_rx.try_recv(),
            Ok(TransportEvent::CircuitResponsive { .. })
        ));

        // absence-window: paused clock; three send-watchdog periods in which a re-armed one would fire.
        tokio::time::sleep(TEST_CONN_TMO * 3).await;
        assert!(
            event_rx.try_recv().is_err(),
            "the same stalled send reported the circuit again"
        );
        task.abort();
    }

    /// After a mid-batch stall, the resume must send each byte exactly
    /// once from the tracked offset — a re-send from offset 0 would
    /// duplicate the accepted prefix and desync the server parser.
    #[tokio::test(start_paused = true)]
    async fn r2_40_resume_sends_each_byte_once_across_stall() {
        let server_addr = test_addr();
        let (event_tx, mut event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let io = crate::client::types::CircuitIo::new();
        let write_tx = DirectServerWriter::new(write_tx, io.clone());
        let unresponsive = Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new()));
        let recorded = Arc::new(std::sync::Mutex::new(Vec::new()));
        let writer = ResumeAfterStallWriter {
            polls: Arc::new(AtomicUsize::new(0)),
            recorded: recorded.clone(),
        };

        let task = tokio::spawn(write_loop(
            writer,
            write_rx,
            io.clone(),
            CircuitSendWatch::new(
                (server_addr, 0),
                event_tx,
                unresponsive.clone(),
                mpsc::unbounded_channel::<WatchdogNotice>().0,
            ),
            TEST_CONN_TMO,
        ));

        let frame = vec![0xAAu8; 32];
        write_tx
            .send_frame(frame.clone())
            .expect("frame enqueue must succeed");

        // The stall between the partial accept and the resume emits
        // exactly one CircuitUnresponsive.
        let evt = tokio::time::timeout(Duration::from_secs(60), event_rx.recv())
            .await
            .expect("write_loop must emit an event before 60 s")
            .expect("event channel must not be closed");
        assert!(
            matches!(evt, TransportEvent::CircuitUnresponsive { .. }),
            "the mid-batch stall must mark the circuit unresponsive"
        );

        // Let the loop resume and finish the batch on the paused clock.
        tokio::time::sleep(Duration::from_millis(1)).await;

        let got = recorded.lock().unwrap().clone();
        assert_eq!(
            got.len(),
            32,
            "resume must send each byte exactly once: expected 32 bytes, got \
             {} (a re-send from offset 0 would double the 4-byte prefix)",
            got.len()
        );
        assert_eq!(
            got, frame,
            "resumed bytes must equal the original frame in order"
        );
        assert_eq!(
            io.queued_bytes(),
            0,
            "the queued bytes must drop once the batch flushed"
        );
        task.abort();
    }

    /// C `tcpSendWatchdog::expire` restarts (does NOT `sendTimeoutNotify`)
    /// while `receiveThreadIsBusy` (`tcpSendWatchdog.cpp:48-50`). Boundary
    /// test on that flag: a send stall while the recv thread is busy must
    /// NOT mark the circuit unresponsive; once the recv thread goes idle
    /// the same stall DOES. Fails in-flight IO with a spurious
    /// ECA_UNRESPTMO on a demonstrably-alive circuit if the guard is
    /// missing.
    #[tokio::test(start_paused = true)]
    async fn r2_40_send_stall_defers_while_recv_busy() {
        let server_addr = test_addr();
        let (event_tx, mut event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let io = crate::client::types::CircuitIo::new();
        let write_tx = DirectServerWriter::new(write_tx, io.clone());
        let unresponsive = Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new()));
        // Recv thread mid-processing when the send stalls.
        let _ = unresponsive.busy();
        let writer = PartialThenStallWriter {
            first_write: Arc::new(AtomicUsize::new(0)),
        };

        let task = tokio::spawn(write_loop(
            writer,
            write_rx,
            io.clone(),
            CircuitSendWatch::new(
                (server_addr, 0),
                event_tx,
                unresponsive.clone(),
                mpsc::unbounded_channel::<WatchdogNotice>().0,
            ),
            TEST_CONN_TMO,
        ));

        write_tx
            .send_frame(vec![0xAAu8; 32])
            .expect("frame enqueue must succeed");

        // While recv is busy the stall must restart, not mark unresponsive:
        // no event, gate stays responsive, across more than one stall cycle.
        let none = tokio::time::timeout(Duration::from_secs(70), event_rx.recv()).await;
        assert!(
            none.is_err(),
            "a send stall while the recv thread is busy must NOT emit an event \
             (C restarts the send watchdog)"
        );
        assert!(
            !unresponsive.is_unresponsive(),
            "recv-busy send stall must leave the circuit responsive"
        );

        // Recv thread goes idle — the next stall now marks unresponsive.
        unresponsive.idle();
        let evt = tokio::time::timeout(Duration::from_secs(70), event_rx.recv())
            .await
            .expect("once recv is idle the send stall must emit within one cycle")
            .expect("event channel must not be closed");
        assert!(
            matches!(evt, TransportEvent::CircuitUnresponsive { .. }),
            "an idle-recv send stall marks the circuit unresponsive"
        );
        assert!(
            unresponsive.is_unresponsive(),
            "the gate must be set once the idle-recv stall fires"
        );
        task.abort();
    }

    /// A writer whose close has bytes to send first, as TLS's has its
    /// close_notify, to a peer that takes none.
    #[cfg(not(ca_blocking_client))]
    struct NeverClosesWriter;

    #[cfg(not(ca_blocking_client))]
    impl AsyncWrite for NeverClosesWriter {
        fn poll_write(
            self: Pin<&mut Self>,
            _cx: &mut Context<'_>,
            buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            Poll::Ready(Ok(buf.len()))
        }

        fn poll_flush(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }

        fn poll_shutdown(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Pending
        }
    }

    #[cfg(not(ca_blocking_client))]
    #[tokio::test(start_paused = true)]
    async fn a_close_the_peer_takes_nothing_of_ends_after_one_conn_tmo() {
        let (write_tx, write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let io = crate::client::types::CircuitIo::new();
        drop(DirectServerWriter::new(write_tx, io.clone()));

        let started = tokio::time::Instant::now();
        write_loop(
            NeverClosesWriter,
            write_rx,
            io.clone(),
            CircuitSendWatch::new(
                (test_addr(), 0),
                mpsc::unbounded_channel().0,
                Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
                mpsc::unbounded_channel::<WatchdogNotice>().0,
            ),
            TEST_CONN_TMO,
        )
        .await;

        assert_eq!(started.elapsed(), TEST_CONN_TMO);
    }

    /// A writer whose every step takes `write_loop` as long as it may.
    #[cfg(not(ca_blocking_client))]
    #[derive(Default)]
    struct LastMomentWriter {
        send: Option<Pin<Box<tokio::time::Sleep>>>,
        flush: Option<Pin<Box<tokio::time::Sleep>>>,
        close: Option<Pin<Box<tokio::time::Sleep>>>,
    }

    #[cfg(not(ca_blocking_client))]
    const MOMENT: Duration = Duration::from_millis(1);

    #[cfg(not(ca_blocking_client))]
    fn a_moment_short_of(
        limit: Duration,
        step: &mut Option<Pin<Box<tokio::time::Sleep>>>,
        cx: &mut Context<'_>,
    ) -> Poll<()> {
        let taken = step
            // not-a-wait: the writer's own delay, on the paused clock.
            .get_or_insert_with(|| Box::pin(tokio::time::sleep(limit - MOMENT)))
            .as_mut()
            .poll(cx);
        if taken.is_ready() {
            *step = None;
        }
        taken
    }

    #[cfg(not(ca_blocking_client))]
    impl AsyncWrite for LastMomentWriter {
        fn poll_write(
            mut self: Pin<&mut Self>,
            cx: &mut Context<'_>,
            buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            a_moment_short_of(TEST_CONN_TMO, &mut self.send, cx).map(|()| Ok(buf.len()))
        }

        fn poll_flush(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            a_moment_short_of(TEST_CONN_TMO, &mut self.flush, cx).map(Ok)
        }

        fn poll_shutdown(
            mut self: Pin<&mut Self>,
            cx: &mut Context<'_>,
        ) -> Poll<std::io::Result<()>> {
            a_moment_short_of(close_bound(TEST_CONN_TMO), &mut self.close, cx).map(Ok)
        }
    }

    #[cfg(not(ca_blocking_client))]
    #[tokio::test(start_paused = true)]
    async fn the_slowest_end_of_a_circuit_is_its_finish_bound() {
        let (write_tx, write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let io = crate::client::types::CircuitIo::new();
        let client = DirectServerWriter::new(write_tx, io.clone());
        let held = io
            .admit_and_queue(|admission| admission.hold(&client, 1, Vec::new()))
            .await
            .expect("admitted")
            .expect("held");
        client.finish();

        let started = tokio::time::Instant::now();
        tokio::spawn(async move {
            // not-a-wait: the states' own delay, on the paused clock.
            tokio::time::sleep(TEST_CONN_TMO - MOMENT).await;
            held.fill(vec![0; 32]).expect("held");
        });
        write_loop(
            LastMomentWriter::default(),
            write_rx,
            io.clone(),
            CircuitSendWatch::new(
                (test_addr(), 0),
                mpsc::unbounded_channel().0,
                Arc::new(UnresponsiveGate::new(io)),
                mpsc::unbounded_channel::<WatchdogNotice>().0,
            ),
            TEST_CONN_TMO,
        )
        .await;

        assert_eq!(started.elapsed(), finish_bound(TEST_CONN_TMO) - 4 * MOMENT);
    }

    /// The last put a finished circuit waits for may never be sent: its place
    /// given up, or gone with its channel's requests.
    #[cfg(not(ca_blocking_client))]
    #[tokio::test(start_paused = true)]
    async fn a_finished_circuit_ends_without_a_held_put_that_is_given_up() {
        for with_its_channel in [false, true] {
            let (write_tx, write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
            let io = crate::client::types::CircuitIo::new();
            let client = DirectServerWriter::new(write_tx, io.clone());
            let held = io
                .admit_and_queue(|admission| admission.hold(&client, 1, Vec::new()))
                .await
                .expect("admitted")
                .expect("held");
            client.finish();
            let gate = Arc::new(UnresponsiveGate::new(io.clone()));
            let watch = CircuitSendWatch::new(
                (test_addr(), 0),
                mpsc::unbounded_channel().0,
                gate,
                mpsc::unbounded_channel::<WatchdogNotice>().0,
            );
            let mut ends = Box::pin(write_loop(
                Vec::new(),
                write_rx,
                io.clone(),
                watch,
                TEST_CONN_TMO,
            ));
            let cx = &mut Context::from_waker(std::task::Waker::noop());
            assert!(ends.as_mut().poll(cx).is_pending());
            if with_its_channel {
                io.end_io_of(
                    &std::collections::HashSet::from([1]),
                    crate::client::FencePoint::none(),
                );
            }
            drop(held);
            tokio::time::timeout(finish_bound(TEST_CONN_TMO), ends)
                .await
                .expect("the circuit ends");
        }
    }

    /// A peer that never drains must not park the sender forever.
    ///
    /// While `send_on_circuit` was a bare `write_all` + `flush`, a peer that
    /// had stopped reading left its caller inside one await with no deadline.
    /// With the send watchdog the caller is asked, and control comes back.
    #[tokio::test(start_paused = true)]
    async fn a_send_to_a_peer_that_never_drains_hands_control_back() {
        let mut writer = PartialThenStallWriter {
            // Pre-armed, so even the first `poll_write` is `Pending` and
            // nothing at all is accepted.
            first_write: Arc::new(AtomicUsize::new(1)),
        };

        let started = tokio::time::Instant::now();
        let end = send_on_circuit(&mut writer, &[0xAAu8; 32], TEST_CONN_TMO, &mut || {
            OnStall::Stop
        })
        .await;

        assert!(
            matches!(end, SendEnd::Abandoned),
            "a stall policy that stops must end the send, not retry it"
        );
        assert_eq!(
            started.elapsed(),
            TEST_CONN_TMO,
            "the send watchdog is one EPICS_CA_CONN_TMO, not a shorter guess"
        );
    }

    /// `OnStall::Resume` keeps the socket and asks again one `connTMO`
    /// later, as C's send watchdog restarts while the receive thread is busy.
    #[tokio::test(start_paused = true)]
    async fn a_resuming_policy_is_asked_again_every_conn_tmo() {
        let mut writer = PartialThenStallWriter {
            first_write: Arc::new(AtomicUsize::new(1)),
        };
        let mut asked = 0usize;

        let started = tokio::time::Instant::now();
        let end = send_on_circuit(&mut writer, &[0xAAu8; 32], TEST_CONN_TMO, &mut || {
            asked += 1;
            if asked < 3 {
                OnStall::Resume
            } else {
                OnStall::Stop
            }
        })
        .await;

        assert!(matches!(end, SendEnd::Abandoned), "the third answer stops");
        assert_eq!(
            asked, 3,
            "every expiry consults the caller, not just the first"
        );
        assert_eq!(
            started.elapsed(),
            TEST_CONN_TMO * 3,
            "each resume re-arms the same watchdog rather than shortening it"
        );
    }

    /// A writer that takes only the bytes a test grants it.
    #[derive(Clone, Default)]
    struct GrantedWriter(Arc<std::sync::Mutex<(usize, Option<std::task::Waker>)>>);

    impl GrantedWriter {
        fn grant(&self, n: usize) {
            let mut g = self.0.lock().unwrap();
            g.0 += n;
            if let Some(w) = g.1.take() {
                w.wake();
            }
        }
    }

    impl AsyncWrite for GrantedWriter {
        fn poll_write(
            self: Pin<&mut Self>,
            cx: &mut Context<'_>,
            buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            let mut g = self.0.lock().unwrap();
            if g.0 == 0 {
                g.1 = Some(cx.waker().clone());
                return Poll::Pending;
            }
            let n = g.0.min(buf.len());
            g.0 -= n;
            Poll::Ready(Ok(n))
        }

        fn poll_flush(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }

        fn poll_shutdown(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }
    }

    /// Counts what `send_on_circuit` tells its caller, and waits on a stall.
    #[derive(Clone, Default)]
    struct CountingWatch {
        asked: Arc<AtomicUsize>,
        moved: Arc<AtomicUsize>,
    }

    impl SendWatch for CountingWatch {
        fn stalled(&mut self) -> OnStall {
            self.asked.fetch_add(1, Ordering::SeqCst);
            OnStall::Wait
        }

        fn backlog_moved(&mut self) {
            self.moved.fetch_add(1, Ordering::SeqCst);
        }
    }

    /// `OnStall::Wait` spends the watchdog until the next chunk, as C's
    /// `noRestart` does until the next `::send` (`tcpiiu.cpp:232-298`). That
    /// blocking send returns only once its whole `comBuf` is taken, so bytes a
    /// peer takes mid-chunk neither re-arm the watchdog nor count as backlog
    /// progress; a peer trickling less than a chunk per `EPICS_CA_CONN_TMO`
    /// is a stalled one.
    #[tokio::test(start_paused = true)]
    async fn a_waiting_policy_is_asked_again_only_after_a_whole_chunk() {
        let peer = GrantedWriter::default();
        let watch = CountingWatch::default();
        let send = tokio::spawn({
            let (mut writer, mut watch) = (peer.clone(), watch.clone());
            async move {
                let batch = vec![0xAAu8; 2 * SEND_CHUNK_BYTES];
                send_on_circuit(&mut writer, &batch, TEST_CONN_TMO, &mut watch).await
            }
        });
        let seen = || {
            (
                watch.asked.load(Ordering::SeqCst),
                watch.moved.load(Ordering::SeqCst),
            )
        };

        // absence-window: paused clock; three watchdog periods in which a second ask would come.
        tokio::time::sleep(TEST_CONN_TMO * 3).await;
        assert_eq!(seen(), (1, 0), "no progress, no second ask");

        peer.grant(4);
        // absence-window: paused clock; three watchdog periods in which a re-armed ask would come.
        tokio::time::sleep(TEST_CONN_TMO * 3).await;
        assert_eq!(seen(), (1, 0), "part of a chunk re-arms nothing");

        peer.grant(SEND_CHUNK_BYTES - 4);
        // absence-window: paused clock; three watchdog periods hold one re-armed ask and no more.
        tokio::time::sleep(TEST_CONN_TMO * 3).await;
        assert_eq!(seen(), (2, 1), "a whole chunk re-arms it once");

        peer.grant(SEND_CHUNK_BYTES);
        assert!(matches!(send.await.unwrap(), SendEnd::OnWire));
        assert_eq!(seen(), (2, 2));
    }
}

// Linux-only, not merely unix: the blackhole technique below (a listener
// with a full accept queue) relies on Linux answering an overflowing SYN
// with *silence* (`tcp_abort_on_overflow = 0`, the default), leaving the
// connecting peer in SYN-SENT. macOS/BSD instead answer the overflowing SYN
// with an RST, so `connect` resolves `Ok` immediately and the "no deadline"
// assertion becomes untestable there. The *production* invariant (no
// app-level deadline, matching `tcpiiu.cpp:606-661`) holds on every platform;
// only this way of exercising it is Linux-specific, so the test is scoped to
// where its blackhole actually blackholes.
#[cfg(all(test, target_os = "linux"))]
mod connect_deadline_tests {
    //! R7-19: the client must impose **no** application-level deadline on
    //! the TCP connect.
    //!
    //! C `tcpRecvThread::connect` (`tcpiiu.cpp:606-661`) issues a blocking
    //! `::connect()` and lets the OS TCP stack bound it — on Linux ~130 s
    //! of exponentially backed-off SYN retries. The port capped it at a
    //! hardcoded 5 s, so a server whose handshake is slow but alive (SYN
    //! loss, congested WAN) was reachable from a C client on the same wire
    //! and unreachable from this one.
    use super::*;
    use std::sync::Arc;
    use std::time::Duration;

    /// A local address whose SYNs the kernel drops: a listening socket
    /// with a full accept queue. Linux (`tcp_abort_on_overflow = 0`, the
    /// default) answers an overflowing SYN with silence, so the connecting
    /// peer sits in SYN-SENT and retries — exactly the "slow but live
    /// server" shape, without needing a route off the box.
    ///
    /// Returns the blackhole address and the listener, which the caller
    /// must keep alive (and must never accept from).
    fn syn_blackhole() -> (SocketAddr, socket2::Socket, std::net::TcpStream) {
        use socket2::{Domain, Socket, Type};

        let sock = Socket::new(Domain::IPV4, Type::STREAM, None).expect("socket");
        sock.bind(&"127.0.0.1:0".parse::<SocketAddr>().unwrap().into())
            .expect("bind");
        // Backlog 0 → the kernel rounds to a 1-slot accept queue.
        sock.listen(0).expect("listen");
        let addr: SocketAddr = sock.local_addr().expect("local_addr").as_socket().unwrap();

        // Fill the single accept-queue slot. This handshake completes; the
        // *next* SYN is the one that gets dropped. Held for the test's
        // lifetime so the queue stays full.
        let filler = std::net::TcpStream::connect(addr).expect("fill accept queue");

        (addr, sock, filler)
    }

    /// With `start_paused`, tokio auto-advances virtual time whenever the
    /// runtime is otherwise idle — so any timer left in the connect path
    /// fires immediately while the real SYN is still in flight. The outer
    /// 10-minute timeout is therefore the *only* timer that may fire: if
    /// it does, the connect had no deadline of its own, which is the
    /// contract. Pre-fix, the inner 5 s cap fired first and `connect_server`
    /// resolved to `None`.
    #[tokio::test(start_paused = true)]
    async fn tcp_connect_has_no_application_level_deadline() {
        let (addr, _listener, _filler) = syn_blackhole();

        let (event_tx, _event_rx) = mpsc::unbounded_channel();
        let identity = Arc::new(parking_lot::RwLock::new(
            crate::client::types::ClientIdentity::from_os(),
        ));
        let io = crate::client::types::CircuitIo::new();
        let report = close::Report::new(event_tx.clone(), (addr, 0), io.clone());
        let connect = connect_server(
            addr,
            0,
            event_tx,
            io,
            report,
            identity,
            TEST_CONN_TMO,
            #[cfg(feature = "experimental-rust-tls")]
            None,
            #[cfg(feature = "experimental-rust-tls")]
            None,
            #[cfg(feature = "experimental-rust-tls")]
            Duration::from_secs(10),
        );

        let outcome = tokio::time::timeout(Duration::from_secs(600), connect).await;
        assert!(
            outcome.is_err(),
            "connect must still be in the OS's hands after 10 minutes of virtual time; \
             it resolved instead ({:?}), which means an application-level deadline fired \
             (C tcpiiu.cpp:606-661 has none)",
            outcome.map(|c| c.is_ok())
        );
    }
}

#[cfg(all(test, not(any(exec_backend, ca_blocking_client)), target_os = "linux"))]
mod hosted_dial_tests {
    use super::*;

    /// The hosted dial blames the server only for the connect's own failure:
    /// a refusal is the server's, a socket it cannot open this process's.
    #[test]
    fn a_hosted_dial_blames_the_server_only_for_its_own_failure() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .expect("runtime");
        let held = named_port::HeldPort::closed_tcp();
        let refused = runtime.block_on(dial_ca(
            SocketAddr::from(([127, 0, 0, 1], held.port)),
            Duration::from_secs(5),
        ));
        assert_eq!(refused.err(), Some(DialError::Server));

        let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
        let addr = listener.local_addr().expect("addr");
        let no_fd = {
            let _held = own_process::NoFdLeft::hold();
            runtime.block_on(dial_ca(addr, Duration::from_secs(5)))
        };
        assert_eq!(no_fd.err(), Some(DialError::Local));
    }
}

/// A dialed circuit carries the keepalive ladder on whichever transport the
/// build selected; Linux-only because the client's socket is found through
/// `/proc/self/fd`.
#[cfg(all(test, target_os = "linux"))]
mod circuit_keepalive_tests {
    use super::*;
    use std::os::fd::BorrowedFd;

    /// `(SO_KEEPALIVE, idle, interval)` of the open socket connecting `local`
    /// to `peer`, read back from the OS.
    fn keepalive_of(local: SocketAddr, peer: SocketAddr) -> (bool, Duration, Duration) {
        for entry in std::fs::read_dir("/proc/self/fd").expect("read /proc/self/fd") {
            let name = entry.expect("fd entry").file_name();
            let Ok(raw) = name.to_string_lossy().parse::<std::os::fd::RawFd>() else {
                continue;
            };
            // SAFETY: only getsockname/getpeername/getsockopt are issued; an
            // fd closed during the scan fails them with EBADF, and a reused
            // one fails the address match.
            let fd = unsafe { BorrowedFd::borrow_raw(raw) };
            let sock = socket2::SockRef::from(&fd);
            let ends = (
                sock.local_addr().ok().and_then(|a| a.as_socket()),
                sock.peer_addr().ok().and_then(|a| a.as_socket()),
            );
            if ends == (Some(local), Some(peer)) {
                return (
                    sock.keepalive().expect("SO_KEEPALIVE"),
                    sock.keepalive_time().expect("TCP_KEEPIDLE"),
                    sock.keepalive_interval().expect("TCP_KEEPINTVL"),
                );
            }
        }
        panic!("no socket in this process connects {local} to {peer}");
    }

    #[epics_macros_rs::epics_test]
    async fn a_dialed_circuit_probes_after_15_s_idle_then_every_5_s() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
        let server = listener.local_addr().expect("local_addr");
        let circuit = dial_ca(server, TEST_CONN_TMO)
            .await
            .expect("dial a live listener");
        let (_server_end, client) = listener.accept().expect("accept");

        assert_eq!(
            keepalive_of(client, server),
            (true, Duration::from_secs(15), Duration::from_secs(5)),
            "the circuit's socket must have SO_KEEPALIVE on with 15 s idle \
             and 5 s between probes"
        );
        drop(circuit);
    }
}

/// C receives into `comBufSize` buffers (`tcpiiu.cpp:471-475`) and counts
/// one flow-control frame per buffer filled while bytes are pending, so with
/// the default trigger EVENTS_OFF goes out after 160 KiB of backlog.
#[cfg(all(test, any(exec_backend, ca_blocking_client)))]
mod blocking_read_room_tests {
    use super::*;

    #[epics_macros_rs::epics_test]
    async fn a_blocking_circuit_reads_one_receive_buffer_at_a_time() {
        use std::io::Write;
        let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("listener");
        let addr = listener.local_addr().unwrap();
        let (mut circuit, _probe) = dial_blocking(addr, TEST_CONN_TMO)
            .await
            .expect("the dial connects");
        let (mut server, _) = listener.accept().expect("accept");
        let sent = 4 * READ_ROOM;
        server.write_all(&vec![0u8; sent]).expect("send");

        let mut buf = vec![0u8; sent];
        let (mut got, mut largest) = (0, 0);
        let read = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while got < sent {
                let n = circuit.read(&mut buf).await.expect("read");
                assert!(n > 0, "the circuit closed after {got} bytes");
                got += n;
                largest = largest.max(n);
            }
        })
        .await;
        assert!(read.is_ok(), "{got} of {sent} bytes arrived");
        assert_eq!(largest, READ_ROOM);
    }
}

/// A circuit's connect holds no thread, so servers that never answer hold
/// nothing another dial needs — libca's isolation, which connects each circuit
/// on its own `CAC-TCP-recv` thread (`tcpiiu.cpp:677`).
///
/// `exec_backend`-gated because that is where `dial_ca` connects on
/// `ca_poller`; the hosted arm is `tokio::net::TcpStream::connect`.
/// Linux-only for the same reason as `connect_deadline_tests` above: the
/// blackhole relies on Linux answering an overflowing SYN with silence.
#[cfg(all(test, exec_backend, target_os = "linux"))]
mod dial_tests {
    use super::*;
    use epics_base_rs::runtime::blocking_io::MAX_DIAL_WORKERS;

    /// A local address whose SYNs the kernel drops, with saturation
    /// *verified* rather than assumed.
    ///
    /// `connect_deadline_tests::syn_blackhole` fills the one-slot accept
    /// queue with a single connection and trusts it. That races: a handshake
    /// completing through the SYN queue lands in the accept queue a beat
    /// after the filler's `connect()` returns, so a dial issued right behind
    /// it can still be admitted (observed on the PVA side). One admitted dial
    /// out of the twelve below would quietly weaken the count this test is
    /// about, so this copy keeps adding established fillers until a fresh
    /// nonblocking connect is still unanswered 300 ms in — on loopback a
    /// queued handshake completes in microseconds and a dropped SYN's first
    /// retransmit is at ~1 s, so an unanswered probe proves the queue is
    /// full. Closing the probe in SYN-SENT aborts the attempt, so it cannot
    /// steal a slot later.
    fn syn_blackhole() -> (SocketAddr, socket2::Socket, Vec<std::net::TcpStream>) {
        use socket2::{Domain, Socket, Type};

        let sock = Socket::new(Domain::IPV4, Type::STREAM, None).expect("socket");
        sock.bind(&"127.0.0.1:0".parse::<SocketAddr>().unwrap().into())
            .expect("bind");
        // Backlog 0 → the kernel rounds to a 1-slot accept queue.
        sock.listen(0).expect("listen");
        let addr: SocketAddr = sock.local_addr().expect("local_addr").as_socket().unwrap();

        let mut fillers = Vec::new();
        loop {
            let probe = Socket::new(Domain::IPV4, Type::STREAM, None).expect("probe");
            probe.set_nonblocking(true).expect("probe nonblocking");
            match probe.connect(&addr.into()) {
                Ok(()) => {}
                Err(e)
                    if e.raw_os_error() == Some(libc::EINPROGRESS)
                        || e.kind() == std::io::ErrorKind::WouldBlock => {}
                Err(e) => panic!("probe connect: {e}"),
            }
            std::thread::sleep(Duration::from_millis(300));
            if probe.peer_addr().is_ok() {
                // Admitted: the queue had room. Keep it as a filler.
                probe.set_nonblocking(false).expect("filler blocking");
                fillers.push(probe.into());
            } else {
                // Still SYN-SENT after 300 ms: the queue is full.
                return (addr, sock, fillers);
            }
        }
    }

    fn threads() -> usize {
        own_process::assert_alone("a thread count");
        std::fs::read_dir("/proc/self/task")
            .expect("task dir")
            .count()
    }

    /// `dial_ca` toward `addr` on the executor; the receiver says whether it
    /// connected, once it resolves.
    fn spawn_dial(addr: SocketAddr) -> std::sync::mpsc::Receiver<bool> {
        let (tx, rx) = std::sync::mpsc::channel();
        epics_base_rs::runtime::task::Reactor::current()
            .expect("the exec backend's executor is process-global")
            .spawn(async move {
                let _ = tx.send(dial_ca(addr, TEST_CONN_TMO).await.is_ok());
            });
        rx
    }

    /// N unanswered dials create no thread. On RTEMS every `std::thread`
    /// creation leaks 128 B that is never returned, and
    /// `run_nameserver_connection` redials a failed address every
    /// `EPICS_CA_CONN_TMO` for as long as the IOC runs.
    ///
    /// The 200 ms bound is the test's, not the client's (R7-19): without one
    /// a blackholed dial never resolves, so there is no next attempt.
    #[test]
    fn sequential_unanswered_dials_create_no_thread() {
        // `threads` counts the process, so the process is this test's own.
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        const DIALS: usize = MAX_DIAL_WORKERS * 3;
        let (addr, _listener, _fillers) = syn_blackhole();
        let dial_once = || {
            let (tx, rx) = std::sync::mpsc::channel();
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the exec backend's executor is process-global")
                .spawn(async move {
                    let _ = tx.send(
                        epics_base_rs::runtime::task::timeout(
                            Duration::from_millis(200),
                            dial_ca(addr, TEST_CONN_TMO),
                        )
                        .await
                        .is_err(),
                    );
                });
            rx.recv_timeout(Duration::from_secs(3))
                .expect("the attempt resolves at the test's bound")
        };
        // The first starts the poller and whatever else starts on first use.
        assert!(dial_once(), "a dial toward a blackhole must not resolve");
        let before = threads();
        for i in 0..DIALS {
            assert!(
                dial_once(),
                "attempt {i} toward a blackhole must still be in the OS's \
                 hands at the test's 200 ms bound"
            );
        }
        let after = threads();
        assert!(
            after <= before,
            "{DIALS} unanswered dials took the thread count from {before} to {after}"
        );
    }

    /// `MAX_DIAL_WORKERS` unanswered dials do not queue a live one.
    #[test]
    fn unanswered_dials_leave_a_live_dial_unqueued() {
        let blackholes: Vec<_> = (0..MAX_DIAL_WORKERS).map(|_| syn_blackhole()).collect();
        // A dial's first poll issues its `connect()` on the poller, so these
        // are out before the live one.
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        let mut hung: Vec<_> = blackholes
            .iter()
            .map(|(addr, ..)| Box::pin(dial_ca(*addr, TEST_CONN_TMO)))
            .collect();
        for dial in &mut hung {
            assert!(
                dial.as_mut().poll(&mut cx).is_pending(),
                "a dial toward a blackhole must be pending"
            );
        }

        let live = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
        let live_addr = live.local_addr().expect("addr");
        let acceptor = std::thread::spawn(move || live.accept().expect("accept").0);
        let connected = spawn_dial(live_addr)
            .recv_timeout(fact_budget::FACT_BUDGET)
            .unwrap_or_else(|_| {
                panic!("the live dial waited behind {MAX_DIAL_WORKERS} unanswered ones")
            });
        assert!(connected, "a dial to a live listener must connect");
        for dial in &mut hung {
            assert!(
                dial.as_mut().poll(&mut cx).is_pending(),
                "a blackholed dial resolved, so it held nothing"
            );
        }
        drop(acceptor.join().expect("acceptor"));
    }

    /// [`ca_poller`] out of its restart pause, which resolves on its first
    /// poll.
    fn ca_poller_now() -> std::sync::Arc<epics_base_rs::runtime::readiness::Poller> {
        use std::future::Future;
        let mut get = std::pin::pin!(ca_poller());
        match get
            .as_mut()
            .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()))
        {
            std::task::Poll::Ready(got) => got.expect("poller"),
            std::task::Poll::Pending => panic!("the poller is in its restart pause"),
        }
    }

    /// A poller whose thread stopped fails every arm, so `ca_poller` starts
    /// another and the next dial connects on it. Shutting the process's
    /// poller down is this test's alone to do, so it runs in its own process.
    #[test]
    fn a_stopped_ca_poller_is_replaced_for_the_next_dial() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let stopped = ca_poller_now();
        stopped.shutdown();
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while stopped.stopped().is_none() {
            assert!(
                std::time::Instant::now() < deadline,
                "the poller never stopped"
            );
            std::thread::sleep(Duration::from_millis(1));
        }
        let next = ca_poller_now();
        assert!(!std::sync::Arc::ptr_eq(&stopped, &next));

        let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
        let connected = spawn_dial(listener.local_addr().expect("addr"))
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the dial resolves");
        assert!(connected, "the dial after the stop connects");
    }

    /// `connect_circuit` toward `addr` on the executor.
    fn spawn_connect(
        addr: SocketAddr,
    ) -> std::sync::mpsc::Receiver<Result<std::net::TcpStream, (DialError, std::io::Error)>> {
        let (tx, rx) = std::sync::mpsc::channel();
        epics_base_rs::runtime::task::Reactor::current()
            .expect("the exec backend's executor is process-global")
            .spawn(async move {
                let _ = tx.send(connect_circuit(addr).await);
            });
        rx
    }

    /// A connect whose socket cannot be opened, or that its poller stops
    /// watching, is this process's failure; a refusal is the server's. The
    /// fd limit and the poller are the process's, so it runs in its own.
    #[test]
    fn a_connect_blames_the_server_only_for_its_own_failure() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let blame = |rx: std::sync::mpsc::Receiver<_>| match rx
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the connect resolves")
        {
            Ok(_) => panic!("the connect connected"),
            Err((failure, e)) => (failure, e),
        };

        let held = named_port::HeldPort::closed_tcp();
        let (failure, e) = blame(spawn_connect(SocketAddr::from(([127, 0, 0, 1], held.port))));
        assert_eq!(failure, DialError::Server, "{e}");

        let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
        let addr = listener.local_addr().expect("addr");
        let poller = ca_poller_now();
        // Every fd below the lowest free one is open, so a limit at it fails
        // the connect's socket.
        let no_fd = {
            let _held = own_process::NoFdLeft::hold();
            spawn_connect(addr).recv_timeout(fact_budget::FACT_BUDGET)
        };
        match no_fd.expect("the connect resolves") {
            Err((DialError::Local, e)) => assert_eq!(e.raw_os_error(), Some(libc::EMFILE)),
            Err((failure, e)) => panic!("{failure:?}: {e}"),
            Ok(_) => panic!("a connect with no fd left connected"),
        }

        let (unanswered, _held, _fillers) = syn_blackhole();
        let parked = spawn_connect(unanswered);
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while poller.armed_fds() == 0 {
            assert!(
                std::time::Instant::now() < deadline,
                "the connect never parked"
            );
            std::thread::sleep(Duration::from_millis(1));
        }
        poller.shutdown();
        let (failure, e) = blame(parked);
        assert_eq!(failure, DialError::Local, "{e}");
    }

    /// A dial in the poller's restart pause waits for it to end, then
    /// connects: the second stop starts the pause.
    #[test]
    fn a_dial_in_the_pollers_restart_pause_waits_then_connects() {
        use std::future::Future;
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        for _ in 0..2 {
            let poller = ca_poller_now();
            poller.shutdown();
            let deadline =
                epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while poller.stopped().is_none() {
                assert!(
                    std::time::Instant::now() < deadline,
                    "the poller never stopped"
                );
                std::thread::sleep(Duration::from_millis(1));
            }
        }
        assert!(
            std::pin::pin!(ca_poller())
                .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()))
                .is_pending(),
            "the pause holds"
        );

        let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
        let addr = listener.local_addr().expect("addr");
        let (tx, rx) = std::sync::mpsc::channel();
        epics_base_rs::runtime::task::Reactor::current()
            .expect("the exec backend's executor is process-global")
            .spawn(async move {
                let _ = tx.send(dial_ca(addr, TEST_CONN_TMO).await.err());
            });
        let failure = rx
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the dial resolves");
        assert_eq!(failure, None, "the dial after the pause connects");
    }

    /// A dial dropped mid-connect closes its socket: nothing else holds it.
    #[test]
    fn a_dropped_dial_closes_its_connecting_socket() {
        use std::future::Future;

        let (addr, listener, fillers) = syn_blackhole();
        let mut fut = Box::pin(dial_ca(addr, TEST_CONN_TMO));
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        assert!(
            fut.as_mut().poll(&mut cx).is_pending(),
            "a dial toward a blackhole must be pending"
        );
        drop(fut);

        // Un-blackhole: a socket left open would now complete on its SYN retry
        // (~1 s, ~3 s).
        for _ in 0..fillers.len() {
            let _ = listener.accept().expect("drain a filler");
        }
        drop(fillers);
        listener
            .set_read_timeout(Some(Duration::from_secs(6)))
            .expect("accept timeout");
        match listener.accept() {
            Ok((ours, _)) => {
                let ours: std::net::TcpStream = ours.into();
                ours.set_read_timeout(Some(Duration::from_secs(10)))
                    .expect("read timeout");
                use std::io::Read;
                let mut buf = [0u8; 1];
                let n = (&ours).read(&mut buf).expect("read on the dropped dial");
                assert_eq!(n, 0, "the dropped dial's socket must be closed");
            }
            // Closed in SYN-SENT, so no retry ever came.
            Err(e) if epics_base_rs::runtime::blocking_io::is_socket_timeout(e.kind()) => {}
            Err(e) => panic!("accept on the dropped dial: {e}"),
        }
    }
}

#[cfg(test)]
mod priority_circuit_tests {
    //! priority is part of the virtual-circuit identity. Two
    //! channels to the same IOC at different priorities open independent
    //! TCP circuits (libca `caServerID = (addr, priority)`), the VERSION
    //! message carries the priority in its `m_dataType` field, and
    //! tearing one priority circuit down leaves the other connected.
    use super::*;
    #[cfg(tokio_backend)]
    use crate::protocol::{CA_PROTO_VERSION, CaHeader};
    #[cfg(tokio_backend)]
    use std::collections::HashMap;
    use std::sync::Arc;
    #[cfg(tokio_backend)]
    use std::time::Duration;
    #[cfg(tokio_backend)]
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    #[cfg(tokio_backend)]
    use tokio::net::{TcpListener, TcpStream};

    /// Identity slot resolved from this process's env — the same source
    /// the production `CaClient` uses, so handshake byte lengths in these
    /// tests match what the manager emits.
    fn test_identity() -> crate::client::types::ClientIdentitySlot {
        Arc::new(parking_lot::RwLock::new(
            crate::client::types::ClientIdentity::from_os(),
        ))
    }

    /// Test 2 (deterministic, no sockets): the VERSION frame the client
    /// emits puts the requested priority in `m_dataType` and the minor
    /// version in `m_count` — exactly libca's `versionMessage` layout.
    #[test]
    fn version_message_carries_priority_in_data_type() {
        let identity = test_identity();
        for pri in [0u8, 1, 7, 99] {
            let hs = build_client_handshake(pri, &identity);
            let hdr = CaHeader::from_bytes(&hs[..16]).expect("parse VERSION header");
            assert_eq!(
                hdr.cmmd, CA_PROTO_VERSION,
                "first frame is CA_PROTO_VERSION"
            );
            assert_eq!(
                hdr.data_type, pri as u16,
                "VERSION m_dataType must equal the requested priority"
            );
            assert_eq!(
                hdr.count, CA_MINOR_VERSION,
                "VERSION m_count must still carry the minor protocol version"
            );
        }
    }

    /// R6-18: an identity frame is ALWAYS a plain 16-byte header.
    ///
    /// It is queued on connect, before the peer's VERSION frame can have
    /// arrived, so its peer version is unknown and the extended (24-byte)
    /// header — a CA_V49 feature — must never be emitted. C is in the
    /// same position and closes it with an assertion:
    /// `hostNameSetRequest` / `userNameSetRequest` both do
    /// `assert ( postSize < 0xffff )` (`tcpiiu.cpp:1303`, `:1333`) before
    /// handing the frame to `insertRequestHeader`. Pre-fix Rust emitted
    /// the annex for an over-long name, which a pre-V49 peer reads as a
    /// 65,535-byte body and de-syncs on.
    #[test]
    fn identity_frame_never_uses_the_extended_annex() {
        let small = build_identity_frame(crate::protocol::CA_PROTO_CLIENT_NAME, b"operator");
        let (hdr, consumed) = CaHeader::from_bytes_extended(&small).expect("parse small frame");
        assert_eq!(hdr.cmmd, crate::protocol::CA_PROTO_CLIENT_NAME);
        assert_eq!(consumed, 16, "small payload stays in the 16-byte header");
        assert!(hdr.extended_postsize.is_none());
        assert_eq!(hdr.postsize as usize, small.len() - consumed);

        // A name past the 16-bit postsize cannot occur (C asserts; the IOC
        // caps a name at 512 bytes). If one is manufactured anyway, the
        // payload is clipped to the largest aligned size the plain header
        // can carry — never promoted to an annex.
        let big_value = "h".repeat(0x1_0000); // 65536 > 0xFFFF
        let big = build_identity_frame(crate::protocol::CA_PROTO_HOST_NAME, big_value.as_bytes());
        let (hdr, consumed) = CaHeader::from_bytes_extended(&big).expect("parse big frame");
        assert_eq!(hdr.cmmd, crate::protocol::CA_PROTO_HOST_NAME);
        assert_eq!(consumed, 16, "identity frames are never extended");
        assert!(hdr.extended_postsize.is_none());
        assert_eq!(
            hdr.postsize, 0xFFF8,
            "clipped to the largest 8-aligned size the plain header carries"
        );
        assert_eq!(hdr.postsize as usize, big.len() - consumed);
        assert_eq!(big[big.len() - 1], 0, "payload stays NUL-terminated");
    }

    /// A rename written to the shared identity slot is reflected in the
    /// next circuit handshake: the CLIENT_NAME frame carries the new user
    /// name, not the env value the slot was seeded with.
    #[test]
    fn handshake_reflects_renamed_identity_slot() {
        let identity = test_identity();
        identity.write().user = b"renamed-operator".to_vec();
        let hs = build_client_handshake(0, &identity);

        let (vhdr, vconsumed) = CaHeader::from_bytes_extended(&hs).expect("parse VERSION");
        assert_eq!(vhdr.cmmd, CA_PROTO_VERSION);
        let (chdr, cconsumed) =
            CaHeader::from_bytes_extended(&hs[vconsumed..]).expect("parse CLIENT_NAME");
        assert_eq!(chdr.cmmd, crate::protocol::CA_PROTO_CLIENT_NAME);

        let payload_start = vconsumed + cconsumed;
        let payload = &hs[payload_start..payload_start + chdr.postsize as usize];
        let name = String::from_utf8_lossy(payload);
        assert_eq!(name.trim_end_matches('\0'), "renamed-operator");
    }

    /// libca sends the passwd name; `$USER` does not reach the wire.
    #[cfg(unix)]
    #[test]
    fn client_name_is_the_passwd_name_not_user() {
        use std::os::unix::ffi::OsStrExt;
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        // SAFETY: this test's own process, which reads no env on another
        // thread.
        unsafe { own_process::set_in_own_process("USER", std::ffi::OsStr::from_bytes(b"op\xff")) };
        let identity = crate::client::types::ClientIdentity::from_os();
        let pw_name = epics_base_rs::runtime::env::user_name().expect("passwd entry");
        assert_eq!(identity.user, pw_name);
        let frame = build_identity_frame(crate::protocol::CA_PROTO_CLIENT_NAME, &identity.user);
        assert_eq!(&frame[16..16 + pw_name.len()], pw_name.as_slice());
        assert_ne!(identity.user, b"op\xff");
    }

    /// libca `tcpiiu::hostNameSetRequest` sends `localHostName`'s cache, the
    /// `gethostname` bytes (localHostName.cpp:34): the HOST_NAME frame ends
    /// the handshake and carries them unreplaced.
    #[test]
    fn a_non_utf8_host_reaches_host_name_byte_for_byte() {
        let identity = test_identity();
        identity.write().host = b"h\xff".to_vec();
        let hs = build_client_handshake(0, &identity);
        assert!(hs.ends_with(b"h\xff\0\0\0\0\0\0"), "{hs:?}");
        let (hdr, _) = CaHeader::from_bytes_extended(&hs[hs.len() - 24..]).unwrap();
        assert_eq!(hdr.cmmd, crate::protocol::CA_PROTO_HOST_NAME);
    }

    #[test]
    fn a_non_utf8_user_reaches_client_name_byte_for_byte() {
        let frame = build_identity_frame(crate::protocol::CA_PROTO_CLIENT_NAME, b"op\xff");
        assert_eq!(&frame[16..], b"op\xff\0\0\0\0\0");
    }

    /// Spawn a transport manager wired to fresh channels; return its
    /// command sender and event receiver.
    // Only the gated async circuit tests use this.
    #[cfg(tokio_backend)]
    fn spawn_manager() -> (
        mpsc::UnboundedSender<TransportCommand>,
        mpsc::UnboundedReceiver<TransportEvent>,
    ) {
        let (cmd_tx, cmd_rx) = mpsc::unbounded_channel();
        let (event_tx, event_rx) = mpsc::unbounded_channel();
        let identity = test_identity();
        #[cfg(not(feature = "experimental-rust-tls"))]
        tokio::spawn(run_transport_manager(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor"),
            cmd_rx,
            event_tx,
            crate::client::callbacks::CallbackLane::inline(),
            identity,
            TEST_CONN_TMO,
        ));
        #[cfg(feature = "experimental-rust-tls")]
        tokio::spawn(run_transport_manager(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor"),
            cmd_rx,
            event_tx,
            crate::client::callbacks::CallbackLane::inline(),
            identity,
            None,
            None,
            std::sync::Arc::new(crate::client::SniOverrides::default()),
            TEST_CONN_TMO,
            Duration::from_secs(10),
        ));
        (cmd_tx, event_rx)
    }

    /// Read the client's full handshake off a freshly accepted server
    /// socket and return the VERSION priority. Draining the whole
    /// handshake (its exact length is `build_client_handshake(pri).len()`
    /// because the test shares this process's USER/host env) leaves the
    /// socket positioned at the next frame, so a later read observes
    /// genuinely new traffic rather than buffered handshake bytes.
    // Only the gated async circuit tests use this.
    #[cfg(tokio_backend)]
    async fn drain_handshake(stream: &mut TcpStream) -> u8 {
        let mut head = [0u8; 16];
        stream
            .read_exact(&mut head)
            .await
            .expect("read VERSION header");
        let hdr = CaHeader::from_bytes(&head).expect("parse VERSION");
        assert_eq!(hdr.cmmd, CA_PROTO_VERSION);
        let pri = hdr.data_type as u8;
        let total = build_client_handshake(pri, &test_identity()).len();
        let mut rest = vec![0u8; total - 16];
        stream
            .read_exact(&mut rest)
            .await
            .expect("drain handshake tail");
        pri
    }

    /// A server's CREATE_CHAN answer naming `cid` a one-element DOUBLE.
    #[cfg(tokio_backend)]
    pub(super) fn create_chan_reply(cid: u32) -> [u8; 16] {
        let mut hdr = CaHeader::new(CA_PROTO_CREATE_CHAN);
        hdr.data_type = DbFieldType::Double as u16;
        hdr.count = 1;
        hdr.cid = cid;
        hdr.available = cid;
        hdr.to_bytes()
    }

    /// Read the client's CREATE_CHAN off `stream` and answer it, so the
    /// client hands the channel's circuit writer out in `ChannelCreated`.
    // Only the gated async circuit tests use this.
    #[cfg(tokio_backend)]
    async fn answer_create_chan(stream: &mut TcpStream) {
        let mut head = [0u8; 16];
        stream
            .read_exact(&mut head)
            .await
            .expect("read CREATE_CHAN header");
        let hdr = CaHeader::from_bytes(&head).expect("parse CREATE_CHAN");
        assert_eq!(hdr.cmmd, CA_PROTO_CREATE_CHAN);
        let mut name = vec![0u8; hdr.postsize as usize];
        stream
            .read_exact(&mut name)
            .await
            .expect("read the PV name");
        stream
            .write_all(&create_chan_reply(hdr.cid))
            .await
            .expect("answer CREATE_CHAN");
    }

    /// The circuit writers the next `n` `ChannelCreated` events hand out,
    /// keyed by the priority of the circuit each arrived on.
    // Only the gated async circuit tests use this.
    #[cfg(tokio_backend)]
    async fn created_writers(
        event_rx: &mut mpsc::UnboundedReceiver<TransportEvent>,
        n: usize,
    ) -> HashMap<u8, DirectServerWriter> {
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(Duration::from_secs(5));
        let (mut writers, mut created) = (HashMap::new(), 0);
        while created < n {
            assert!(
                tokio::time::Instant::now() < deadline,
                "expected {n} ChannelCreated, saw {created}"
            );
            if let Ok(Some(TransportEvent::ChannelCreated(c))) =
                tokio::time::timeout(Duration::from_millis(100), event_rx.recv()).await
            {
                created += 1;
                writers.insert(c.priority, c.writer);
            }
        }
        writers
    }

    /// Test 1: two channels to the same server at different priorities
    /// open two independent transport circuit entries, and the server
    /// sees both priorities on the wire.
    // Spawns the async circuit manager, which has no tokio reactor under
    // `exec_backend`; same reason as `server_connection_drop_tests`.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn two_priorities_open_two_circuits() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();

        let priorities = Arc::new(tokio::sync::Mutex::new(Vec::<u8>::new()));
        let kept = Arc::new(tokio::sync::Mutex::new(Vec::<TcpStream>::new()));
        let pri_log = priorities.clone();
        let keep = kept.clone();
        let acceptor = tokio::spawn(async move {
            for _ in 0..2 {
                let (mut s, _) = listener.accept().await.unwrap();
                let pri = drain_handshake(&mut s).await;
                answer_create_chan(&mut s).await;
                pri_log.lock().await.push(pri);
                keep.lock().await.push(s); // hold the socket so the circuit stays up
            }
        });

        let (cmd_tx, mut event_rx) = spawn_manager();
        cmd_tx
            .send(TransportCommand::CreateChannel {
                cid: 1,
                pv_name: "X".into(),
                server_addr: addr,
                priority: 0,
                set_up: ReplySetUp::CURRENT,
            })
            .unwrap();
        cmd_tx
            .send(TransportCommand::CreateChannel {
                cid: 2,
                pv_name: "Y".into(),
                server_addr: addr,
                priority: 7,
                set_up: ReplySetUp::CURRENT,
            })
            .unwrap();

        let writers = created_writers(&mut event_rx, 2).await;
        let (Some(zero), Some(seven)) = (writers.get(&0), writers.get(&7)) else {
            panic!("each channel is created on its own priority's circuit");
        };
        assert!(
            !Arc::ptr_eq(&zero.io, &seven.io),
            "two priorities to one server must yield two independent circuits"
        );

        let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, acceptor).await;
        let mut seen = priorities.lock().await.clone();
        seen.sort_unstable();
        assert_eq!(
            seen,
            vec![0u8, 7],
            "server observed both priorities on the wire"
        );
    }

    /// Test 3: dropping one priority circuit closes only that circuit;
    /// the sibling circuit at another priority stays connected and keeps
    /// carrying frames.
    // Spawns the async circuit manager, which has no tokio reactor under
    // `exec_backend`; same reason as `server_connection_drop_tests`.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn dropping_one_priority_circuit_leaves_the_other() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();

        let (sock_tx, mut sock_rx) = mpsc::unbounded_channel::<(u8, TcpStream)>();
        let acceptor = tokio::spawn(async move {
            for _ in 0..2 {
                let (mut s, _) = listener.accept().await.unwrap();
                let pri = drain_handshake(&mut s).await;
                answer_create_chan(&mut s).await;
                let _ = sock_tx.send((pri, s));
            }
        });

        let (cmd_tx, mut event_rx) = spawn_manager();
        cmd_tx
            .send(TransportCommand::CreateChannel {
                cid: 1,
                pv_name: "X".into(),
                server_addr: addr,
                priority: 0,
                set_up: ReplySetUp::CURRENT,
            })
            .unwrap();
        cmd_tx
            .send(TransportCommand::CreateChannel {
                cid: 2,
                pv_name: "Y".into(),
                server_addr: addr,
                priority: 5,
                set_up: ReplySetUp::CURRENT,
            })
            .unwrap();

        // Collect both server-side sockets, keyed by the priority each
        // negotiated.
        let mut socks: HashMap<u8, TcpStream> = HashMap::new();
        for _ in 0..2 {
            let (pri, s) = tokio::time::timeout(fact_budget::FACT_BUDGET, sock_rx.recv())
                .await
                .expect("accept timed out")
                .expect("acceptor closed early");
            socks.insert(pri, s);
        }
        let writers = created_writers(&mut event_rx, 2).await;
        let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, acceptor).await;

        // Tear down the priority-0 circuit by closing its server socket.
        drop(socks.remove(&0).expect("priority-0 server socket"));

        // The client must report TcpClosed for priority 0 — and NEVER for
        // priority 5.
        let mut saw_zero_closed = false;
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(Duration::from_secs(5));
        while tokio::time::Instant::now() < deadline && !saw_zero_closed {
            match tokio::time::timeout(Duration::from_millis(200), event_rx.recv()).await {
                Ok(Some(TransportEvent::TcpClosed {
                    server_addr,
                    priority,
                    ..
                })) => {
                    assert_eq!(server_addr, addr);
                    assert_ne!(
                        priority, 5,
                        "priority-5 circuit must not close when priority-0 is dropped"
                    );
                    if priority == 0 {
                        saw_zero_closed = true;
                    }
                }
                Ok(Some(_)) => {} // ServerConnected etc.
                Ok(None) => break,
                Err(_) => {} // 200ms tick, keep polling until the deadline
            }
        }
        assert!(
            saw_zero_closed,
            "dropping the priority-0 server socket must emit TcpClosed{{priority:0}}"
        );

        // The priority-5 circuit is still alive: its writer is open, and a
        // fresh frame sent on it actually reaches the server socket.
        let five = writers
            .get(&5)
            .expect("the priority-5 channel's circuit writer");
        assert!(
            !five.is_closed(),
            "priority-5 circuit writer must survive the priority-0 teardown"
        );
        cmd_tx
            .send(TransportCommand::ClearChannel {
                cid: 2,
                sid: 0,
                server_addr: addr,
                priority: 5,
                circuit: five.io.clone(),
            })
            .unwrap();
        let mut s5 = socks.remove(&5).expect("priority-5 server socket");
        let mut frame = [0u8; 16];
        let read = tokio::time::timeout(fact_budget::FACT_BUDGET, s5.read_exact(&mut frame)).await;
        assert!(
            read.is_ok() && read.unwrap().is_ok(),
            "surviving priority-5 circuit must still carry frames after the sibling closed"
        );
        assert_eq!(
            u16::from_be_bytes([frame[0], frame[1]]),
            CA_PROTO_CLEAR_CHANNEL
        );
        let _ = s5.shutdown().await;
    }
}

// `feature = "client"`, and stated here rather than inside: the tokio cases
// below read establishment off `TransportEvent::ServerConnected`, which only a
// build with a beacon monitor has. Without this in the gate the module referred
// to a variant that does not exist under `--no-default-features --features
// client-core`, which is a compile error and not a skipped test.
#[cfg(all(test, feature = "client"))]
mod circuit_retirement_tests {
    //! The wedge measured on the RTEMS target (topology-B, an 11-minute
    //! upstream outage): a data circuit's
    //! socket was killed by a SLIRP-forged RST after it had sent CREATE_CHAN,
    //! and it was never retired for the whole outage — leaked as a zombie fd
    //! (mode 0140000, peer=none/ENOTCONN) while the name-service circuit
    //! redialed normally.
    //!
    //! Root cause, host-reproducible here: `run_transport_manager` retired a
    //! dead `ServerConnection` only lazily, at the next `CreateChannel`. That
    //! reconnect never arrives during a prolonged outage — the search that
    //! would produce it is itself blocked on the also-down name-service
    //! circuit — so the dead circuit, its pump tasks and its socket lingered.
    //!
    //! Invariant: an established circuit MUST be retired the moment either of
    //! its pumps exits, through the manager (its single owner), independent of
    //! any later `CreateChannel`.
    use super::*;
    use epics_base_rs::runtime::task::{sleep, timeout};
    #[cfg(tokio_backend)]
    use std::io::{Read, Write};
    use std::sync::Arc;
    use std::time::Duration;

    /// The fake server's listener, used only by a `std::thread` peer — so it
    /// is born a `std` listener, blocking from birth. It used to be a tokio
    /// listener converted with `into_std()` + `set_nonblocking(false)`; on
    /// Windows that conversion does not return the socket to blocking mode
    /// (measured, PR #56 CI 2026-07-24: the peer's `accept` failed
    /// WSAEWOULDBLOCK on a listener this test believed it had made blocking).
    fn std_listener() -> (std::net::TcpListener, std::net::SocketAddr) {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        (listener, addr)
    }

    /// Wait until create `cid` is queued on its circuit's dial.
    async fn queued(event_rx: &mut mpsc::UnboundedReceiver<TransportEvent>, cid: u32) {
        loop {
            match timeout(fact_budget::FACT_BUDGET, event_rx.recv()).await {
                Ok(Some(TransportEvent::CreateQueued { cid: c, .. })) if c == cid => return,
                Ok(Some(_)) => {}
                Ok(None) | Err(_) => panic!("create {cid} was never queued"),
            }
        }
    }

    fn spawn_manager() -> (
        mpsc::UnboundedSender<TransportCommand>,
        mpsc::UnboundedReceiver<TransportEvent>,
    ) {
        let (cmd_tx, cmd_rx) = mpsc::unbounded_channel();
        let (event_tx, event_rx) = mpsc::unbounded_channel();
        let identity = Arc::new(parking_lot::RwLock::new(
            crate::client::types::ClientIdentity::from_os(),
        ));
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("the test driver enters an executor");
        #[cfg(not(feature = "experimental-rust-tls"))]
        reactor.spawn(run_transport_manager(
            reactor.clone(),
            cmd_rx,
            event_tx,
            crate::client::callbacks::CallbackLane::inline(),
            identity,
            TEST_CONN_TMO,
        ));
        #[cfg(feature = "experimental-rust-tls")]
        reactor.spawn(run_transport_manager(
            reactor.clone(),
            cmd_rx,
            event_tx,
            crate::client::callbacks::CallbackLane::inline(),
            identity,
            None,
            None,
            std::sync::Arc::new(crate::client::SniOverrides::default()),
            TEST_CONN_TMO,
            Duration::from_secs(10),
        ));
        (cmd_tx, event_rx)
    }

    /// Accept one client, drain its handshake + CREATE_CHAN, answer it so the
    /// client hands out the channel's writer, and return the socket once the
    /// test signals `kill` (it has the writer).
    #[cfg(tokio_backend)]
    fn accept_and_create_chan(
        listener: std::net::TcpListener,
        kill: std::sync::mpsc::Receiver<()>,
    ) -> std::net::TcpStream {
        let (sock, _) = listener.accept().expect("accept");
        sock.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let mut buf = [0u8; 4096];
        let mut total = 0usize;
        // The client's handshake is 80 bytes here (VERSION + CLIENT_NAME +
        // HOST_NAME for this process's identity); wait until CREATE_CHAN's
        // 16-byte header is also in before answering it.
        for _ in 0..8 {
            match (&sock).read(&mut buf) {
                Ok(0) => break,
                Ok(n) => {
                    total += n;
                    if total >= 80 + 16 {
                        break;
                    }
                }
                Err(_) => break,
            }
        }
        (&sock)
            .write_all(&super::priority_circuit_tests::create_chan_reply(1))
            .expect("answer CREATE_CHAN");
        // Killing the socket before the client has read the answer could
        // discard it with the RST.
        let _ = kill.recv_timeout(fact_budget::FACT_BUDGET);
        sock
    }

    /// Answer CREATE_CHAN, then force an RST with `SO_LINGER 0` — the
    /// forged-RST-after-establish shape libslirp produced on the box,
    /// reproduced locally with a real socket.
    #[cfg(tokio_backend)]
    fn accept_then_rst_after_create_chan(
        listener: std::net::TcpListener,
        kill: std::sync::mpsc::Receiver<()>,
    ) {
        let sock = accept_and_create_chan(listener, kill);
        let s2 = socket2::Socket::from(sock);
        s2.set_linger(Some(Duration::ZERO)).expect("SO_LINGER 0");
        drop(s2);
    }

    /// Wait for `ServerConnected` (establishment), take the channel's writer
    /// from `ChannelCreated` and signal the peer to `kill` the socket, wait
    /// for `TcpClosed` (death), then poll that writer for retirement. Shared
    /// by both cases. Returns `(established, closes, retired)`, `closes`
    /// counting the `TcpClosed`s up to the first; another one before the
    /// manager has exited fails here.
    #[cfg(tokio_backend)]
    async fn observe_establish_close_retire(
        cmd_tx: mpsc::UnboundedSender<TransportCommand>,
        event_rx: &mut mpsc::UnboundedReceiver<TransportEvent>,
        kill: std::sync::mpsc::Sender<()>,
    ) -> (bool, usize, bool) {
        let mut established = false;
        let mut closes = 0;
        let mut writer = None;
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(Duration::from_secs(15));
        while tokio::time::Instant::now() < deadline && !(established && closes > 0) {
            match tokio::time::timeout(Duration::from_millis(200), event_rx.recv()).await {
                Ok(Some(TransportEvent::ServerConnected { .. })) => established = true,
                Ok(Some(TransportEvent::ChannelCreated(c))) => {
                    writer = Some(c.writer);
                    let _ = kill.send(());
                }
                Ok(Some(TransportEvent::TcpClosed { .. })) => closes += 1,
                Ok(Some(_)) => {}
                Ok(None) => break,
                Err(_) => {}
            }
        }
        let writer = writer.expect("the answered CREATE_CHAN hands out the circuit's writer");
        // Retirement: with NO reconnect CreateChannel sent, the circuit's
        // writer must close on its own, as retiring it aborts its write pump.
        // Pre-fix the circuit lingers until a later CreateChannel (which a
        // prolonged outage never delivers) → this poll times out and
        // `retired` stays false → the test fails, as it must on the pre-fix
        // commit.
        let retire_by = epics_libcom_rs::runtime::task::deadline_from_now(Duration::from_secs(5));
        while tokio::time::Instant::now() < retire_by && !writer.is_closed() {
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        let retired = writer.is_closed();
        // The manager's exit drops its event sender and its circuits, whose
        // drop aborts their pumps, so the channel ends after anything any of
        // them sent.
        drop(cmd_tx);
        #[derive(Debug)]
        enum Tail {
            Closed,
            Other,
            End,
        }
        fact_budget::barrier::until_async(
            "a circuit closes once, though both its pumps report their exit",
            |t: &Tail| matches!(t, Tail::Closed),
            |t: &Tail| matches!(t, Tail::End),
            async |remaining| match tokio::time::timeout(remaining, event_rx.recv()).await {
                Ok(Some(TransportEvent::TcpClosed { .. })) => Some(Tail::Closed),
                Ok(Some(_)) => Some(Tail::Other),
                Ok(None) => Some(Tail::End),
                Err(_) => None,
            },
        )
        .await;
        (established, closes, retired)
    }

    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn rst_after_create_chan_retires_the_circuit_without_a_reconnect() {
        let (std_listener, addr) = std_listener();

        let (cmd_tx, mut event_rx) = spawn_manager();

        let l1 = std_listener.try_clone().unwrap();
        let (kill, kill_rx) = std::sync::mpsc::channel();
        let peer = std::thread::spawn(move || accept_then_rst_after_create_chan(l1, kill_rx));

        cmd_tx
            .send(TransportCommand::CreateChannel {
                cid: 1,
                pv_name: "WEDGE:PV".into(),
                server_addr: addr,
                priority: 0,
                set_up: ReplySetUp::CURRENT,
            })
            .unwrap();

        let (established, closes, retired) =
            observe_establish_close_retire(cmd_tx, &mut event_rx, kill).await;
        peer.join().unwrap();

        assert!(
            established,
            "the circuit must establish (ServerConnected) before it can wedge"
        );
        assert_eq!(closes, 1, "the RST must be classified as one TcpClosed");
        assert!(
            retired,
            "a circuit killed by a peer RST must be retired by the manager the \
             moment its pump exits — not left registered until the next \
             CreateChannel that a prolonged outage never delivers"
        );
    }

    /// The owner path: a clean peer close (FIN, no lingering data) must retire
    /// the circuit the same way — the death guard fires on the read pump's EOF
    /// exit, not only on an RST. Guards against a fix that keyed on the RST
    /// error specifically rather than on "the pump exited". The circuit closes
    /// once, though both its pumps report their exit.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn clean_peer_close_also_retires_the_circuit() {
        let (std_listener, addr) = std_listener();

        let (cmd_tx, mut event_rx) = spawn_manager();

        let l1 = std_listener.try_clone().unwrap();
        let (kill, kill_rx) = std::sync::mpsc::channel();
        let peer = std::thread::spawn(move || {
            // Establish fully first, so the circuit registers before we
            // close; only then a plain FIN: drop without SO_LINGER.
            drop(accept_and_create_chan(l1, kill_rx));
        });

        cmd_tx
            .send(TransportCommand::CreateChannel {
                cid: 1,
                pv_name: "WEDGE:PV".into(),
                server_addr: addr,
                priority: 0,
                set_up: ReplySetUp::CURRENT,
            })
            .unwrap();

        let (established, closes, retired) =
            observe_establish_close_retire(cmd_tx, &mut event_rx, kill).await;
        peer.join().unwrap();

        assert!(established, "the circuit must establish first");
        assert_eq!(
            closes, 1,
            "a clean close must be classified as one TcpClosed"
        );
        assert!(
            retired,
            "a circuit whose peer closed cleanly must also be retired at once"
        );
    }

    /// A dial that panics has failed: the circuit closes once, the server is
    /// not blamed for this process's panic, and its key is free for the next
    /// dial. C leaks a circuit whose connect throws (see the dial task).
    #[epics_macros_rs::epics_test]
    async fn a_panicking_dial_closes_once_blames_no_server_and_frees_its_key() {
        a_dial_that_panics_at(super::dial_panic::Stage::Dial).await;
    }

    /// The same once the dial has connected, where a close made after the
    /// dial would exist beside the failed dial's: the one made before the
    /// dial is still the circuit's only close.
    #[epics_macros_rs::epics_test]
    async fn a_dial_that_panics_once_connected_closes_its_circuit_once() {
        a_dial_that_panics_at(super::dial_panic::Stage::Pumps).await;
    }

    async fn a_dial_that_panics_at(stage: super::dial_panic::Stage) {
        let (listener, addr) = std_listener();
        let dials = match stage {
            super::dial_panic::Stage::Dial => 1,
            super::dial_panic::Stage::Pumps => 2,
        };
        let (connected, redialed) = tokio::sync::oneshot::channel();
        std::thread::spawn(move || {
            let peers: Vec<_> = (0..dials).map(|_| listener.accept().unwrap()).collect();
            let _ = connected.send(peers);
        });
        super::dial_panic::plant(addr, stage);
        let start = super::dial_hold::plant(addr, super::dial_hold::At::Start);
        let (cmd_tx, mut event_rx) = spawn_manager();
        let create = |cid| TransportCommand::CreateChannel {
            cid,
            pv_name: "PANIC:PV".into(),
            server_addr: addr,
            priority: 0,
            set_up: ReplySetUp::CURRENT,
        };
        cmd_tx.send(create(1)).unwrap();
        cmd_tx.send(create(2)).unwrap();
        queued(&mut event_rx, 2).await;
        start.send(()).unwrap();

        let mut closed = Vec::new();
        let mut failed = Vec::new();
        while closed.is_empty() {
            match timeout(fact_budget::FACT_BUDGET, event_rx.recv()).await {
                Ok(Some(TransportEvent::TcpClosed { circuit, .. })) => closed.push(circuit),
                Ok(Some(TransportEvent::DialFailed { server_addr })) => failed.push(server_addr),
                Ok(Some(_)) => {}
                Ok(None) | Err(_) => break,
            }
        }

        // A create sent before the manager has read the failed dial joins it
        // and closes with it; one queued on another circuit is the next
        // dial's, after anything the failed one reported.
        let mut on_the_next_dial = false;
        while !on_the_next_dial {
            cmd_tx.send(create(3)).unwrap();
            on_the_next_dial = loop {
                match timeout(fact_budget::FACT_BUDGET, event_rx.recv()).await {
                    Ok(Some(TransportEvent::CreateQueued { cid: 3, circuit })) => {
                        break !closed.iter().any(|c| Arc::ptr_eq(c.io(), &circuit));
                    }
                    Ok(Some(TransportEvent::TcpClosed { circuit, .. })) => closed.push(circuit),
                    Ok(Some(TransportEvent::DialFailed { server_addr })) => {
                        failed.push(server_addr)
                    }
                    Ok(Some(_)) => {}
                    Ok(None) | Err(_) => panic!("create 3 was never queued"),
                }
            };
        }
        let _peers = timeout(fact_budget::FACT_BUDGET, redialed)
            .await
            .expect("the key is free, so the next create dials again");
        assert_eq!(closed.len(), 1, "the panicked dial closes its circuit once");
        assert_eq!(
            closed[0].io().resume(),
            crate::client::types::Resume::Govern,
            "its creates wait for the governor"
        );
        assert_eq!(failed, [], "a panic in this process blames no server");
    }

    /// A circuit whose reader dies while its dial is still returning closes
    /// at once. With the pumps started inside the dial, the manager read the
    /// death report first, found nothing to retire, then stored the dead
    /// circuit, and its close waited on a write that fails or a later create.
    #[epics_macros_rs::epics_test]
    async fn a_reader_that_dies_before_its_circuit_is_stored_closes_it() {
        let (listener, addr) = std_listener();
        let release = super::dial_hold::plant(addr, super::dial_hold::At::End);
        let (shut, shut_rx) = std::sync::mpsc::channel();
        let (end, end_rx) = std::sync::mpsc::channel::<()>();
        // EOF to the reader, while writes still land: only the reader dies.
        let peer = std::thread::spawn(move || {
            let (sock, _) = listener.accept().expect("accept");
            sock.shutdown(std::net::Shutdown::Write).unwrap();
            shut.send(()).unwrap();
            let _ = end_rx.recv();
            drop(sock);
        });
        let (cmd_tx, mut event_rx) = spawn_manager();
        cmd_tx
            .send(TransportCommand::CreateChannel {
                cid: 1,
                pv_name: "HELD:PV".into(),
                server_addr: addr,
                priority: 0,
                set_up: ReplySetUp::CURRENT,
            })
            .unwrap();

        while shut_rx.try_recv().is_err() {
            sleep(Duration::from_millis(10)).await;
        }
        // not-a-wait: paces the dial's return behind the peer's EOF; only `close::store` starts a pump, so no reader runs inside the held dial to die first.
        sleep(Duration::from_millis(300)).await;
        release.send(()).unwrap();

        let closed = loop {
            match timeout(fact_budget::FACT_BUDGET, event_rx.recv()).await {
                Ok(Some(TransportEvent::TcpClosed { .. })) => break true,
                Ok(Some(_)) => {}
                Ok(None) | Err(_) => break false,
            }
        };
        end.send(()).unwrap();
        peer.join().unwrap();
        assert!(closed, "a circuit whose reader died is closed once stored");
    }

    /// A refused dial closes its circuit once, then is reported failed once,
    /// however many creates it carried.
    #[epics_macros_rs::epics_test]
    async fn a_refused_dial_closes_its_circuit_then_fails_once() {
        let held = named_port::HeldPort::closed_tcp();
        let addr = std::net::SocketAddr::from(([127, 0, 0, 1], held.port));
        let start = super::dial_hold::plant(addr, super::dial_hold::At::Start);
        let (cmd_tx, mut event_rx) = spawn_manager();
        let create = |cid| TransportCommand::CreateChannel {
            cid,
            pv_name: "REFUSED:PV".into(),
            server_addr: addr,
            priority: 0,
            set_up: ReplySetUp::CURRENT,
        };
        cmd_tx.send(create(1)).unwrap();
        cmd_tx.send(create(2)).unwrap();
        queued(&mut event_rx, 2).await;
        start.send(()).unwrap();
        let mut closed = Vec::new();
        let mut failed = Vec::new();
        // Past the failure too, so a second close or failure would be seen.
        let mut wait = Duration::from_secs(5);
        while let Ok(Some(ev)) = timeout(wait, event_rx.recv()).await {
            match ev {
                TransportEvent::TcpClosed { circuit, .. } => closed.push(circuit),
                TransportEvent::DialFailed { server_addr } => {
                    failed.push((server_addr, closed.len()))
                }
                _ => {}
            }
            if !failed.is_empty() {
                wait = Duration::from_millis(300);
            }
        }
        assert_eq!(closed.len(), 1, "the refused dial closes its circuit once");
        assert_eq!(
            closed[0].io().resume(),
            crate::client::types::Resume::Search,
            "its creates search again at once"
        );
        assert_eq!(
            failed,
            [(addr, 1)],
            "the refused dial is reported once, after the close, whatever it carried"
        );
    }
}

#[cfg(test)]
mod conn_tmo_env_tests {
    //! Per-boundary coverage of `EPICS_CA_CONN_TMO` resolution (R15-16).
    //!
    //! Every row was probed against the compiled C `caget`: the values C
    //! accepts must yield a working timeout here (no panic), and the ones
    //! `epicsScanDouble` rejects must fall back to the 30 s default.
    use super::resolve_connection_timeout;
    use std::time::Duration;

    #[test]
    fn conn_tmo_boundaries() {
        if own_process::rerun_with_env(&[("EPICS_CA_CONN_TMO", None)]) {
            return;
        }
        let default = Duration::from_secs(30);
        // Unset and empty are both "use the compiled default" in C
        // (`envGetConfigParamPtr` folds "" back to unset).
        assert_eq!(resolve_connection_timeout(), default, "unset");
        let cases: &[(&str, Duration)] = &[
            ("", default),
            // Valid, including sub-second and whitespace padding.
            ("10.5", Duration::from_millis(10_500)),
            (" 10.5 ", Duration::from_millis(10_500)),
            ("0.5", Duration::from_millis(500)),
            // strtod takes C99 hex floats.
            ("0x10", Duration::from_secs(16)),
            // `inf` parses (errno stays clear) but fails C's own
            // `finite()` guard since `a8180003e`, so it defaults.
            ("inf", default),
            ("-inf", default),
            // Finite and enormous passes `finite()`, so C accepts it; its
            // epicsTimer wraps the delay and fires at once, Rust waits.
            ("1e300", epics_base_rs::runtime::time::FAR_FUTURE),
            // ERANGE / no-conversion / extraneous → C's default branch.
            ("1e400", default),
            ("abc", default),
            ("10x", default),
            ("   ", default),
            // NaN and non-positive values fail C's `connTMO <= 0.0` /
            // `finite()` guard (`cac.cpp:189-195` @`a8180003e`), which
            // defaults and says so on stderr.
            ("nan", default),
            ("0", default),
            ("-5", default),
        ];
        for (raw, want) in cases {
            // SAFETY: this test's own process, which reads no env on another
            // thread.
            unsafe { own_process::set_in_own_process("EPICS_CA_CONN_TMO", raw) };
            assert_eq!(
                resolve_connection_timeout(),
                *want,
                "EPICS_CA_CONN_TMO={raw:?} must resolve to {want:?}"
            );
        }
    }

    /// A watchdog deadline built from an idle of `u64::MAX` seconds must
    /// saturate: `Instant + Duration::MAX` panics with "overflow when
    /// adding duration to instant", which killed the client task outright;
    /// C's epicsTimer wraps such a delay and fires the watchdog at once.
    #[test]
    fn a_never_firing_period_saturates_instead_of_panicking() {
        let idle = Duration::from_secs(Duration::MAX.as_secs().max(1));
        let far = epics_base_rs::runtime::task::deadline_from_now(idle);
        assert!(far > epics_base_rs::runtime::task::Instant::now());
    }
}

#[cfg(test)]
mod framing_tests {
    //! Per-boundary coverage of [`next_frame`], the CA client's one TCP
    //! framing step.
    //!
    //! These cases used to have no home. The rules lived twice — once in
    //! `read_loop`, once inline in `client/search.rs::run_nameserver_connection`
    //! — and each copy was only reachable through a live socket, so both were
    //! tested (when at all) end to end through whichever circuit owned them.
    //! That is exactly how the two copies drifted: the misaligned-postsize
    //! close and the partial-extended-header wait were each fixed twice,
    //! separately. One function, one boundary table, both callers.
    //!
    //! By boundary, not by scenario: the input is a byte prefix and the
    //! interesting values are the lengths at which the answer changes —
    //! 15/16 for the base header, 23/24 for the extended annex — plus the
    //! alignment predicate on either header form.
    use super::{Frame, FrameError, next_frame};
    use crate::protocol::{CA_PROTO_SEARCH, CaHeader};

    /// A 16-byte base header with the given raw `postsize`, no annex.
    fn base_header(postsize: u16) -> Vec<u8> {
        let mut hdr = CaHeader::new(CA_PROTO_SEARCH);
        hdr.postsize = postsize;
        hdr.to_bytes().to_vec()
    }

    /// A 24-byte extended header (`postsize == 0xFFFF`) declaring
    /// `ext_postsize` payload bytes.
    fn extended_header(ext_postsize: u32) -> Vec<u8> {
        let mut buf = base_header(0xFFFF);
        buf.extend_from_slice(&ext_postsize.to_be_bytes());
        buf.extend_from_slice(&1u32.to_be_bytes()); // extended count
        buf
    }

    fn header_of(frame: Frame) -> (usize, usize) {
        match frame {
            Frame::Header {
                hdr_size, body_len, ..
            } => (hdr_size, body_len),
            Frame::Incomplete => panic!("expected a parsed header, got Incomplete"),
            Frame::Malformed(e) => panic!("expected a parsed header, got Malformed({e})"),
        }
    }

    /// Boundary: 0..=15 bytes cannot name a message. Every length below the
    /// base header is "read more", never a close — a TCP segment boundary in
    /// the middle of a header is ordinary.
    #[test]
    fn under_a_base_header_is_incomplete_at_every_length() {
        let full = base_header(0);
        for n in 0..CaHeader::SIZE {
            assert!(
                matches!(next_frame(&full[..n]), Frame::Incomplete),
                "{n} bytes is short of a 16-byte header and must be Incomplete"
            );
        }
    }

    /// The other side of that boundary: exactly 16 bytes with an empty body
    /// is a whole message, and the body it declares is zero — so a caller
    /// that adds `hdr_size + body_len` consumes 16 and no more.
    #[test]
    fn exactly_a_base_header_with_no_body_is_a_whole_message() {
        assert_eq!(header_of(next_frame(&base_header(0))), (16, 0));
    }

    /// Boundary: `postsize == 0xFFFF` promises an 8-byte annex, so 16..=23
    /// bytes are still "read more". This is the case a pure 16-byte parse
    /// gets catastrophically wrong — it would read the sentinel as a literal
    /// size and consume 65,540 bytes for a message whose true length is
    /// `24 + payload`.
    #[test]
    fn a_partial_extended_annex_is_incomplete_not_malformed() {
        let full = extended_header(8);
        for n in CaHeader::SIZE..24 {
            assert!(
                matches!(next_frame(&full[..n]), Frame::Incomplete),
                "{n} bytes is short of the 24-byte extended header and must be \
                 Incomplete, not a close"
            );
        }
        assert_eq!(header_of(next_frame(&full)), (24, 8));
    }

    /// The header is complete the moment its own bytes are present; the body
    /// arriving later is the caller's business, not the framer's.
    ///
    /// This is the contract that lets one function serve both circuits: the
    /// data circuit needs the length of a body it has not received yet (to
    /// decide whether to drain it past `EPICS_CA_MAX_ARRAY_BYTES`), the
    /// name-service circuit just waits. A framer that returned `Incomplete`
    /// here could not serve the first caller at all.
    #[test]
    fn a_header_parses_before_its_body_arrives() {
        let mut buf = base_header(64);
        buf.extend_from_slice(&[0u8; 8]); // 8 of the 64 body bytes
        assert_eq!(header_of(next_frame(&buf)), (16, 64));
    }

    /// C `tcpiiu.cpp::processIncoming:1198` closes the connection when
    /// `m_postsize & 0x7 != 0`. Every unaligned value below 8 must reach that
    /// close — rounding one of them up (the pre-fix `align8`) is what let a
    /// hostile peer slide the framer into the middle of the next message.
    #[test]
    fn every_misaligned_base_postsize_is_malformed() {
        for postsize in 1..8u16 {
            match next_frame(&base_header(postsize)) {
                Frame::Malformed(FrameError::MisalignedPayload(n)) => {
                    assert_eq!(n as u16, postsize)
                }
                Frame::Header { body_len, .. } => {
                    panic!("postsize={postsize} is misaligned but parsed as body_len={body_len}")
                }
                Frame::Incomplete => panic!("a whole 16-byte header is not Incomplete"),
                Frame::Malformed(e) => panic!("wrong refusal for postsize={postsize}: {e}"),
            }
        }
    }

    /// The alignment rule applies to the *actual* payload size, so it must
    /// still bite when that size came from the extended annex rather than
    /// from the base header's `m_postsize`.
    #[test]
    fn a_misaligned_extended_postsize_is_malformed() {
        assert!(matches!(
            next_frame(&extended_header(12)),
            Frame::Malformed(FrameError::MisalignedPayload(12))
        ));
        // The aligned neighbour on either side is accepted, so the assertion
        // above is about alignment and not about the annex.
        assert_eq!(header_of(next_frame(&extended_header(8))), (24, 8));
        assert_eq!(header_of(next_frame(&extended_header(16))), (24, 16));
    }

    /// Where `usize` is 32 bits a buffer holds at most `i32::MAX` bytes, and
    /// a body of `0xFFFFFFE8` bytes or more wraps `hdr_size + body_len`. The
    /// length is formed in `u64`, the longest a buffer holds is admitted, and
    /// anything longer is refused and drained whole, no byte short or over.
    #[test]
    fn a_message_no_buffer_holds_is_refused_and_drained_whole() {
        let peer = "127.0.0.1:5064".parse().unwrap();
        let mut policy = super::RecvBodyPolicy::with_limit(None);
        policy.hold_max = i32::MAX as usize;
        for (body, held) in [
            (0x7FFF_FFE0u32, true),
            (0x7FFF_FFE8, false),
            (0xFFFF_FFE0, false),
            (0xFFFF_FFE8, false),
            (0xFFFF_FFF8, false),
        ] {
            let header = extended_header(body);
            let Frame::Header { body_len, len, .. } = next_frame(&header) else {
                panic!("a whole extended header announcing {body:#x} parses");
            };
            let want = 24 + u64::from(body);
            assert_eq!(len, want, "the length of a {body:#x}-byte body");
            let admitted = policy.admit(peer, body_len, len);
            if held {
                assert_eq!(admitted.map(|len| len as u64), Some(want));
                continue;
            }
            assert_eq!(admitted, None, "a {want:#x}-byte message is held");
            let mut drained = policy.refuse(len, header.len()) as u64;
            while policy.draining() {
                drained += policy.arrived(1 << 30) as u64;
            }
            assert_eq!(drained, want, "drained of a {want:#x}-byte message");
        }
    }

    /// Walking a buffer of chained messages is what both callers actually do,
    /// and the answer must be positional: the same bytes at a different
    /// offset yield the same framing. Mixed base and extended forms, because
    /// a stream that alternates is where a wrong `hdr_size` desyncs.
    #[test]
    fn chained_messages_are_consumed_one_at_a_time() {
        let mut stream = Vec::new();
        let mut expected = Vec::new();
        for (hdr, body) in [(base_header(8), 8usize), (extended_header(16), 16)] {
            expected.push(hdr.len() + body);
            stream.extend_from_slice(&hdr);
            stream.extend(std::iter::repeat_n(0u8, body));
        }
        stream.extend_from_slice(&base_header(0)[..7]); // a torn third header

        let mut offset = 0;
        let mut consumed = Vec::new();
        loop {
            match next_frame(&stream[offset..]) {
                Frame::Header {
                    hdr_size, body_len, ..
                } => {
                    let msg_len = hdr_size + body_len;
                    assert!(offset + msg_len <= stream.len(), "body must be present");
                    consumed.push(msg_len);
                    offset += msg_len;
                }
                Frame::Incomplete => break,
                Frame::Malformed(e) => panic!("well-formed chain refused: {e}"),
            }
        }
        assert_eq!(consumed, expected);
        assert_eq!(
            stream.len() - offset,
            7,
            "the torn header must be left in the buffer for the next read"
        );
    }
}

#[cfg(test)]
mod recv_body_policy_tests {
    //! Per-boundary coverage of [`RecvBodyPolicy`], the client's one
    //! receive-side body limit — the body-policy half of the seam whose
    //! framing half is `framing_tests` above, and shared by the same two
    //! callers (`read_loop`, the name-service reader). The limit is injected
    //! (`with_limit`) rather than read from `EPICS_CA_AUTO_ARRAY_BYTES` /
    //! `EPICS_CA_MAX_ARRAY_BYTES`, because these run under a parallel test
    //! runner and the environment is process-global.
    use super::{READ_ROOM, RecvBodyPolicy};
    use bytes::{Buf, BytesMut};
    use std::net::SocketAddr;

    fn peer() -> SocketAddr {
        "127.0.0.1:5064".parse().unwrap()
    }

    /// A buffer nothing else holds grows in its own allocation: here one
    /// that has the room once its bytes move to its front, which
    /// `try_reclaim` leaves for them overlapping.
    #[test]
    fn make_room_grows_an_unshared_buffer_where_it_is() {
        let mut policy = RecvBodyPolicy::with_limit(None);
        let mut buf = BytesMut::with_capacity(4 * READ_ROOM);
        let base = buf.as_ptr();
        buf.extend_from_slice(&[7; 3 * READ_ROOM]);
        buf.advance(READ_ROOM);
        let mut awaiting = READ_ROOM / 2;
        assert!(policy.make_room(peer(), &mut buf, &mut awaiting));
        assert_eq!(buf.as_ptr(), base, "copied into another allocation");
        assert_eq!(buf[..], [7; 2 * READ_ROOM]);
        assert!(buf.capacity() - buf.len() >= READ_ROOM + READ_ROOM / 2);
    }

    /// A buffer a body split off it still shares grows into a copy, the
    /// body left whole.
    #[test]
    fn make_room_copies_a_buffer_a_body_still_shares() {
        let mut policy = RecvBodyPolicy::with_limit(None);
        let mut buf = BytesMut::with_capacity(2 * READ_ROOM);
        buf.extend_from_slice(&[1; READ_ROOM]);
        buf.extend_from_slice(&[2; READ_ROOM]);
        let body = buf.split_to(READ_ROOM).freeze();
        let mut awaiting = 2 * READ_ROOM;
        assert!(policy.make_room(peer(), &mut buf, &mut awaiting));
        assert_eq!(body[..], [1; READ_ROOM]);
        assert_eq!(buf[..], [2; READ_ROOM]);
        assert!(buf.capacity() - buf.len() >= 2 * READ_ROOM);
    }

    /// `None` is C's default (`EPICS_CA_AUTO_ARRAY_BYTES=YES`): no body a
    /// receive buffer can hold is refused, whatever the header announces.
    #[test]
    fn no_limit_refuses_nothing() {
        let mut policy = RecvBodyPolicy::with_limit(None);
        assert_eq!(policy.admit(peer(), 0, 16), Some(16));
        let most = isize::MAX as usize;
        assert_eq!(policy.admit(peer(), most - 24, most as u64), Some(most));
    }

    /// Boundary: `body_len == limit` is admitted, `limit + 1` is refused —
    /// C's `if (msgSize > maxBytes)` is strict (`tcpiiu.cpp:1269`), and a
    /// refusal is sticky per message, not per circuit: the frame after a
    /// refused one is judged on its own size.
    #[test]
    fn refusal_boundary_is_strictly_over_the_limit() {
        let mut policy = RecvBodyPolicy::with_limit(Some(1024));
        let mut refuses = |body: usize| policy.admit(peer(), body, body as u64 + 16).is_none();
        assert!(!refuses(1023));
        assert!(!refuses(1024));
        assert!(refuses(1025));
        assert!(
            !refuses(1024),
            "an in-limit frame after a refused one must still be admitted"
        );
        assert!(
            refuses(1025),
            "refusal must not be one-shot — every over-limit frame is dropped"
        );
    }

    /// Drain accounting at every boundary of `owed` vs the bytes on hand:
    /// short reads keep draining, the exact read finishes clean, and an
    /// over-read leaves the surplus at the head of the buffer for framing.
    #[test]
    fn refused_prefix_accounts_exactly_at_every_boundary() {
        // Nothing owed: a no-op that never signals "keep draining".
        let mut policy = RecvBodyPolicy::with_limit(Some(8));
        assert_eq!(policy.arrived(3), 0);
        assert!(!policy.draining());

        // A refused message wholly present goes at once, owing nothing.
        assert_eq!(policy.refuse(4, 6), 4);
        assert!(!policy.draining());

        // owed > present: everything is swallowed and more is owed.
        assert_eq!(policy.refuse(8, 3), 3);
        assert_eq!(policy.arrived(3), 3);
        assert!(policy.draining());

        // owed == present (the 2 remaining): swallowed, drain complete.
        assert_eq!(policy.arrived(2), 2);
        assert!(!policy.draining());

        // owed < present: only the owed prefix goes; the surplus is the next
        // message's bytes and must survive for the framer.
        assert_eq!(policy.refuse(4, 2), 2);
        assert_eq!(
            policy.arrived(4),
            2,
            "surplus bytes belong to the next frame"
        );
        assert!(!policy.draining());
    }
}

#[cfg(test)]
mod runtime_seam_guard {
    //! The CA circuit path must reach the runtime only through the seam.
    //!
    //! This module is the CA-client twin of `calink`'s
    //! `calink_production_spawns_go_through_the_runtime_seam` and of the two
    //! PVA/pvalink timer guards, and it exists because those guards had a hole
    //! this file fell straight through. Stage C3 pinned *spawns*; the pvalink
    //! stage-5 measurement then found that a task moved onto the callback pool
    //! takes its **timers** with it and grew a timer half. Two shapes were
    //! still unpinned here, and the target found both:
    //!
    //! * `tokio::task::JoinSet::spawn` — a fourth spelling of `tokio::spawn`,
    //!   which no "no bare `tokio::spawn`" needle matches;
    //! * `tokio::time::*` on `read_loop` / `write_loop`, the two pumps that
    //!   run on *every* circuit on the target.
    //!
    //! Both panic at runtime, on the target, with a green `cargo check` and a
    //! green host suite — the exact failure mode a source guard is for.

    use source_guard::{Comments, production};

    /// The workspace's one production-slice rule reaches this guard through
    /// `source_guard::production`; the module docs there carry the rule and
    /// the defect that made it necessary — a `#[cfg(test)] mod` landed near
    /// the top of *this* file and cut the covered set from 1,944 code lines
    /// to 277.
    /// Every file the target actually runs on a callback band, each with the
    /// anchors its production slice must still contain. The anchors are two
    /// kinds at once and deliberately so: structural ones (`async fn
    /// read_loop`) make a slice rule that silently shrinks fail here instead
    /// of passing vacuously, and seam ones (`runtime::task::TaskSet`) assert
    /// the positive — that this path reaches the runtime *through* the seam,
    /// not merely that it avoids the banned spellings by having no timers at
    /// all.
    const TARGET_LIVE: [(&str, &str, &[&str]); 2] = [
        (
            // The transport manager plus both circuit pumps: one instance of
            // each per virtual circuit, all on the client's `CAC-timer` on the
            // target.
            "client/transport.rs",
            include_str!("transport.rs"),
            &[
                "async fn run_transport_manager",
                "async fn read_loop",
                "async fn write_loop",
                concat!("runtime::task", "::TaskSet"),
                concat!("runtime::task", "::Sleep::until("),
            ],
        ),
        (
            // Every channel operation's round-trip bound. Target finding 2:
            // four `cbMedium` panics from `tokio::time::timeout` in the
            // channel read path, which the transport-only guard could not see.
            "client/mod.rs",
            include_str!("mod.rs"),
            &[
                "impl CaChannel {",
                concat!("runtime::task", "::timeout("),
                concat!("runtime::task", "::timeout_at("),
            ],
        ),
    ];

    #[test]
    fn circuit_path_reaches_the_runtime_only_through_the_seam() {
        for (label, src, must_contain) in TARGET_LIVE {
            let code = production(src, Comments::Strip);

            for anchor in must_contain {
                assert!(
                    code.contains(anchor),
                    "{label}: production slice no longer contains `{anchor}`; either \
                     the slice rule broke before this guard could check anything, or \
                     this path stopped reaching the runtime through the seam"
                );
            }

            // Negative: no shape that needs a tokio runtime survives on the
            // target-live path. Each of these compiles fine for
            // `armv7-rtems-eabihf` and panics the callback-band worker at
            // runtime.
            for needle in [
                concat!("tokio::task", "::JoinSet"),
                concat!("tokio::time", "::"),
                concat!("tokio", "::spawn("),
            ] {
                assert_eq!(
                    code.matches(needle).count(),
                    0,
                    "{label} must not name `{needle}`: on the RTEMS target this file \
                     runs on a callback band with no tokio runtime in the process, \
                     and the failure is a runtime panic on the target, not a build \
                     error"
                );
            }
        }
    }
}

#[cfg(test)]
mod write_failed_status_passthrough_tests {
    //! The `CA_PROTO_WRITE_NOTIFY` decode keeps the server's ECA status
    //! whole rather than naming individual codes, because libca does not
    //! name them either (`cac.cpp:846-862` → `putCallback.cpp:65-85`, which
    //! puts the raw number in `args.status`). These pin the two properties
    //! that make that faithful instead of lossy, so a later tidy-up into a
    //! payload-free variant fails here rather than in the field.
    //!
    //! Neither test decodes a frame, and the names used to say they did.
    //! What they cover is the carrier and the lookup: that
    //! `CaError::WriteFailed` returns whatever status it was given, and that
    //! `eca_message` spells it as C does. The decode itself — the reply path
    //! that produces the `CaError` — is covered by the frame-level tests in
    //! `tests/integration/protocol_tests.rs` and `server/blocking.rs`.
    use crate::protocol::{ECA_PUTCBINPROG, eca_message};
    use epics_base_rs::error::{CaError, CaOp};

    /// `rsrv/camessage.c:1701` sends this on a timed-out put-callback, so a
    /// real C IOC produces it and the client must hand it back unchanged.
    #[test]
    fn write_failed_carries_the_put_callback_timeout_status_unchanged() {
        let err = CaError::WriteFailed(ECA_PUTCBINPROG);
        assert_eq!(err.to_eca_status(CaOp::Write), ECA_PUTCBINPROG);
    }

    /// The text route a caller takes instead of matching on a variant —
    /// libca's `ca_message`, `caerr.h:174` / `Cap5.xs:98` for the string.
    #[test]
    fn the_put_callback_timeout_status_reads_as_c_spells_it() {
        assert_eq!(eca_message(ECA_PUTCBINPROG), "Put callback timed out");
    }
}

#[cfg(all(test, tokio_backend))]
mod reply_fence_tests {
    //! A read or write reply resolves only after the callbacks of the
    //! subscription updates the circuit read before it have returned, as
    //! libca runs both callbacks on the receive thread in wire order
    //! (`tcpiiu.cpp:1263`). A job held on the circuit's lane queue stands
    //! for a callback that has not returned.
    use super::*;
    use std::future::Future;
    use std::pin::{Pin, pin};
    use std::sync::Arc;
    use tokio::io::{AsyncWriteExt, DuplexStream};

    use super::super::callbacks::CallbackThread;
    use super::super::subscription::{InstalledForTest, install_for_test};
    use super::super::types::{CaException, CircuitIo};

    const SUBID: u32 = 7;
    const IOID: u32 = 9;

    struct Circuit {
        client: DuplexStream,
        io: Arc<CircuitIo>,
        sub: InstalledForTest,
        thread: CallbackThread,
        gate: Arc<UnresponsiveGate>,
        event_tx: mpsc::UnboundedSender<TransportEvent>,
    }

    /// A read loop on a circuit of a client with its own callback thread,
    /// subscription `SUBID` installed on it, and what it hands on.
    fn circuit() -> (Circuit, mpsc::UnboundedReceiver<TransportEvent>) {
        let reactor =
            epics_base_rs::runtime::task::Reactor::current().expect("the test enters a reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let (event_tx, event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, _write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let (_ba_tx, ba_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let io = CircuitIo::on_lane(
            thread.lane(),
            crate::protocol::CA_UKN_MINOR_VERSION,
            super::super::types::HostName::unasked("127.0.0.1:5064".parse().unwrap()),
        );
        let sub = install_for_test(&io, SUBID);
        let (client_io, server_io) = tokio::io::duplex(1024);
        let gate = Arc::new(UnresponsiveGate::new(io.clone()));
        tokio::spawn(read_loop(
            server_io,
            "127.0.0.1:5064".parse().unwrap(),
            0,
            event_tx.clone(),
            DirectServerWriter::new(write_tx, io.clone()),
            ba_rx,
            gate.clone(),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));
        let circuit = Circuit {
            client: client_io,
            io,
            sub,
            thread,
            gate,
            event_tx,
        };
        (circuit, event_rx)
    }

    impl Circuit {
        /// Hold the circuit's lane queue until the returned sender is used
        /// or dropped.
        fn hold(&self) -> std::sync::mpsc::Sender<()> {
            let (open, held) = std::sync::mpsc::channel::<()>();
            self.thread.lane().run_on(self.io.queue(), move || {
                let _ = held.recv();
            });
            open
        }
    }

    /// A server exception the coordinator's stand-in raised: its handler
    /// returns once `open` is used or dropped.
    struct Raised {
        exception: Box<CaException>,
        open: std::sync::mpsc::Sender<()>,
    }

    impl Circuit {
        /// Apply what the circuit hands on as the coordinator does: each
        /// server exception raised on the circuit's lane queue, by a handler
        /// that holds its ticket until the test lets it return, with its
        /// delivery released behind it.
        fn apply(
            &self,
            mut event_rx: mpsc::UnboundedReceiver<TransportEvent>,
        ) -> mpsc::UnboundedReceiver<Raised> {
            let (raised_tx, raised_rx) = mpsc::unbounded_channel();
            let lane = self.thread.lane().clone();
            let io = self.io.clone();
            tokio::spawn(async move {
                while let Some(event) = event_rx.recv().await {
                    let TransportEvent::ServerException {
                        exception,
                        delivery,
                        ticket,
                        applied,
                        ..
                    } = event
                    else {
                        continue;
                    };
                    let (open, held) = std::sync::mpsc::channel::<()>();
                    lane.raise_on(io.queue(), move || {
                        let _ticket = ticket;
                        let _ = held.recv();
                    });
                    io.release(delivery);
                    applied.done();
                    let _ = raised_tx.send(Raised { exception, open });
                }
            });
            raised_rx
        }
    }

    /// A one-element DBR_DOUBLE frame.
    fn frame(command: u16, id: u32, value: Option<f64>) -> Vec<u8> {
        let mut hdr = CaHeader::new(command);
        hdr.data_type = 6;
        hdr.count = 1;
        hdr.cid = crate::protocol::ECA_NORMAL;
        hdr.available = id;
        hdr.postsize = if value.is_some() { 8 } else { 0 };
        let mut frame = hdr.to_bytes().to_vec();
        if let Some(value) = value {
            frame.extend_from_slice(&value.to_be_bytes());
        }
        frame
    }

    async fn send(client: &mut DuplexStream, frames: &[Vec<u8>]) {
        client.write_all(&frames.concat()).await.expect("write");
        client.flush().await.expect("flush");
    }

    /// The output if `f` is ready on its first poll.
    async fn now<F: Future>(f: Pin<&mut F>) -> Option<F::Output> {
        tokio::select! {
            biased;
            out = f => Some(out),
            () = std::future::ready(()) => None,
        }
    }

    fn one_read(io: &CircuitIo) -> tokio::sync::oneshot::Receiver<Answer<ReadReply>> {
        let (reply_tx, reply_rx) = tokio::sync::oneshot::channel();
        io.insert_read(
            IOID,
            super::super::types::ReadWaiter::OneShot {
                cid: 0x2A,
                mode: super::super::types::ReadReplyMode::Plain,
                reply_tx,
            },
        );
        reply_rx
    }

    #[tokio::test]
    async fn a_reply_waits_for_the_update_read_before_it() {
        let (mut c, _event_rx) = circuit();
        let (reply_tx, reply_rx) = tokio::sync::oneshot::channel();
        c.io.insert_write(IOID, 0x2A, reply_tx);
        let open = c.hold();
        send(
            &mut c.client,
            &[
                frame(CA_PROTO_EVENT_ADD, SUBID, Some(1.5)),
                frame(CA_PROTO_WRITE_NOTIFY, IOID, None),
            ],
        )
        .await;
        let answer = tokio::time::timeout(fact_budget::FACT_BUDGET, reply_rx)
            .await
            .expect("the write is answered")
            .expect("answered, not dropped");
        assert!(
            matches!(c.sub.rx.take_deliverable(), Some(Ok(_))),
            "the loop delivers the update before it answers the write"
        );

        let mut settle = pin!(answer.settle());
        assert!(
            now(settle.as_mut()).await.is_none(),
            "the reply must not resolve while a callback queued before the update runs"
        );
        drop(open);
        let result = tokio::time::timeout(fact_budget::FACT_BUDGET, settle)
            .await
            .expect("the callback returning releases the reply");
        assert!(result.is_ok(), "the write succeeded: {result:?}");
    }

    /// An update read after the send watchdog marked the circuit is
    /// delivered only once the coordinator has applied the mark, which fails
    /// the subscriptions and announces the disconnect first: libca's send
    /// watchdog marks under the `cbMutex` its receive thread holds across a
    /// batch (`tcpSendWatchdog.cpp:44-60`).
    #[tokio::test(start_paused = true)]
    async fn an_update_read_after_a_send_stall_waits_for_its_application() {
        let (mut c, mut event_rx) = circuit();
        let (notice_tx, _notices) = mpsc::unbounded_channel();
        let addr = "127.0.0.1:5064".parse().unwrap();
        assert!(c.gate.send_timeout(&c.event_tx, addr, 0, &notice_tx));
        let Some(TransportEvent::CircuitUnresponsive { applied, .. }) = event_rx.recv().await
        else {
            panic!("the stall marks the circuit");
        };
        send(
            &mut c.client,
            &[frame(CA_PROTO_EVENT_ADD, SUBID, Some(1.5))],
        )
        .await;
        // absence-window: paused clock; it ends only once read_loop is parked, so an update it delivers before the mark is applied is in.
        tokio::time::sleep(std::time::Duration::from_millis(1)).await;
        assert!(
            c.sub.rx.take_deliverable().is_none(),
            "an update read after the mark waits for it to be applied"
        );

        applied.done();
        let (reply_tx, reply_rx) = tokio::sync::oneshot::channel();
        c.io.insert_write(IOID, 0x2A, reply_tx);
        send(&mut c.client, &[frame(CA_PROTO_WRITE_NOTIFY, IOID, None)]).await;
        tokio::time::timeout(fact_budget::FACT_BUDGET, reply_rx)
            .await
            .expect("the write read after the update is answered")
            .expect("answered, not dropped");
        assert!(
            matches!(c.sub.rx.take_deliverable(), Some(Ok(_))),
            "the update is delivered once the mark is applied"
        );
    }

    /// A run of ACCESS_RIGHTS, as an ACF reload sends one per channel, goes
    /// to the coordinator without waiting for each to be applied, and an
    /// update read after the run waits for all of it.
    #[tokio::test(start_paused = true)]
    async fn a_run_of_access_rights_waits_once_for_its_application() {
        let (mut c, mut event_rx) = circuit();
        let rights = |cid: u32| {
            let mut hdr = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
            hdr.cid = cid;
            hdr.available = 1;
            hdr.to_bytes().to_vec()
        };
        send(
            &mut c.client,
            &[
                rights(1),
                rights(2),
                rights(3),
                frame(CA_PROTO_EVENT_ADD, SUBID, Some(1.5)),
            ],
        )
        .await;
        let mut run = Vec::new();
        for _ in 0..3 {
            match tokio::time::timeout(fact_budget::FACT_BUDGET, event_rx.recv()).await {
                Ok(Some(TransportEvent::AccessRightsChanged(update))) => run.push(update),
                Ok(_) => panic!("only the run is handed on"),
                Err(_) => panic!("the run is handed on before any of it is applied"),
            }
        }
        // absence-window: paused clock; it ends only once read_loop is parked, so an update it delivers before the run is applied is in.
        tokio::time::sleep(std::time::Duration::from_millis(1)).await;
        assert!(
            c.sub.rx.take_deliverable().is_none(),
            "the update waits for the run to be applied"
        );

        for update in run {
            update.applied.done();
        }
        let (reply_tx, reply_rx) = tokio::sync::oneshot::channel();
        c.io.insert_write(IOID, 0x2A, reply_tx);
        send(&mut c.client, &[frame(CA_PROTO_WRITE_NOTIFY, IOID, None)]).await;
        tokio::time::timeout(fact_budget::FACT_BUDGET, reply_rx)
            .await
            .expect("the write read after the update is answered")
            .expect("answered, not dropped");
        assert!(matches!(c.sub.rx.take_deliverable(), Some(Ok(_))));
    }

    /// So does a run of CREATE_CHAN replies, as a reconnect gets one per
    /// channel: libca runs each channel's connection callback before it reads
    /// on (`cac::createChannelRespAction`). A refused reply ends no wait.
    #[tokio::test(start_paused = true)]
    async fn a_run_of_connects_waits_once_for_its_application() {
        const NO_DBF_TYPE: u16 = 0xffff;
        let (mut c, mut event_rx) = circuit();
        c.io.set_server_minor(crate::protocol::CA_MINOR_VERSION);
        let reply = |cid: u32, data_type: u16| {
            let mut hdr = CaHeader::new(CA_PROTO_CREATE_CHAN);
            hdr.data_type = data_type;
            hdr.count = 1;
            hdr.cid = cid;
            hdr.available = cid + 70;
            hdr.to_bytes().to_vec()
        };
        send(
            &mut c.client,
            &[
                reply(1, epics_base_rs::types::DBR_DOUBLE),
                reply(2, epics_base_rs::types::DBR_DOUBLE),
                reply(3, NO_DBF_TYPE),
                frame(CA_PROTO_EVENT_ADD, SUBID, Some(1.5)),
            ],
        )
        .await;
        let mut run = Vec::new();
        for _ in 0..3 {
            match tokio::time::timeout(fact_budget::FACT_BUDGET, event_rx.recv()).await {
                Ok(Some(event)) => run.push(event),
                Ok(None) => panic!("the circuit stays open"),
                Err(_) => panic!("the run is handed on before any of it is applied"),
            }
        }
        assert!(matches!(
            run[..],
            [
                TransportEvent::ChannelCreated(_),
                TransportEvent::ChannelCreated(_),
                TransportEvent::ChannelRefused(_),
            ]
        ));
        for (nth, mut event) in run.into_iter().enumerate() {
            // absence-window: paused clock; it ends only once read_loop is parked, so an update it delivers before the run is applied is in.
            tokio::time::sleep(std::time::Duration::from_millis(1)).await;
            assert!(
                c.sub.rx.take_deliverable().is_none(),
                "the update waits for reply {nth} of the run to be applied"
            );
            event.apply();
        }
        let (reply_tx, reply_rx) = tokio::sync::oneshot::channel();
        c.io.insert_write(IOID, 0x2A, reply_tx);
        send(&mut c.client, &[frame(CA_PROTO_WRITE_NOTIFY, IOID, None)]).await;
        tokio::time::timeout(fact_budget::FACT_BUDGET, reply_rx)
            .await
            .expect("the write read after the update is answered")
            .expect("answered, not dropped");
        assert!(matches!(c.sub.rx.take_deliverable(), Some(Ok(_))));
    }

    /// A channel the client cleared is forgotten with the server's
    /// confirmation: rights that name it later are no update of a channel.
    #[tokio::test]
    async fn a_cleared_channel_is_forgotten() {
        let (mut c, mut event_rx) = circuit();
        c.io.set_server_minor(crate::protocol::CA_MINOR_VERSION);
        let named = |cmmd: u16, cid: u32, available: u32| {
            let mut hdr = CaHeader::new(cmmd);
            hdr.cid = cid;
            hdr.available = available;
            hdr.data_type = epics_base_rs::types::DBR_DOUBLE;
            hdr.count = 1;
            hdr.to_bytes().to_vec()
        };
        const SID: u32 = 70;
        send(
            &mut c.client,
            &[
                named(CA_PROTO_CREATE_CHAN, 1, SID),
                named(CA_PROTO_CREATE_CHAN, 2, SID + 1),
                named(CA_PROTO_CLEAR_CHANNEL, SID, 1),
                named(CA_PROTO_ACCESS_RIGHTS, 1, 1),
                named(CA_PROTO_ACCESS_RIGHTS, 2, 1),
            ],
        )
        .await;
        let mut rights = Vec::new();
        while rights.is_empty() {
            match tokio::time::timeout(fact_budget::FACT_BUDGET, event_rx.recv()).await {
                Ok(Some(TransportEvent::AccessRightsChanged(update))) => rights.push(update.cid),
                Ok(Some(_)) => {}
                Ok(None) => panic!("the circuit stays open"),
                Err(_) => panic!("the installed channel's rights are handed on"),
            }
        }
        assert_eq!(rights, [2]);
    }

    /// A reply with no update read before it waits for no callback.
    #[tokio::test]
    async fn a_reply_with_no_update_before_it_waits_for_no_callback() {
        let (mut c, _event_rx) = circuit();
        let reply_rx = one_read(&c.io);
        let _open = c.hold();
        send(
            &mut c.client,
            &[frame(CA_PROTO_READ_NOTIFY, IOID, Some(2.5))],
        )
        .await;
        let answer = tokio::time::timeout(fact_budget::FACT_BUDGET, reply_rx)
            .await
            .expect("the read is answered")
            .expect("answered, not dropped");
        assert!(
            matches!(now(pin!(answer.settle())).await, Some(Ok(_))),
            "no update is outstanding, so the reply is ready on its first poll"
        );
    }

    /// A `CA_PROTO_ERROR` refusing a plain `CA_PROTO_WRITE`, which raises
    /// the exception handler (`cac::writeExcep`).
    fn write_refused() -> Vec<u8> {
        let mut echoed = CaHeader::new(CA_PROTO_WRITE);
        echoed.postsize = 16;
        echoed.data_type = epics_base_rs::types::DBR_STRING;
        echoed.count = 1;
        echoed.cid = 7;
        echoed.available = 0x2A;
        let echoed = echoed.to_bytes();
        let mut err = CaHeader::new(CA_PROTO_ERROR);
        err.postsize = echoed.len() as u16;
        err.cid = 0x2A;
        err.available = crate::protocol::ECA_PUTFAIL;
        let mut frame = err.to_bytes().to_vec();
        frame.extend_from_slice(&echoed);
        frame
    }

    /// A burst of server exceptions within the circuit's bound is handed on
    /// whole, as libca raises every one (`cac.cpp:1082-1119`).
    #[tokio::test]
    async fn a_burst_of_server_exceptions_is_handed_on_whole() {
        let (mut c, event_rx) = circuit();
        let mut raised = c.apply(event_rx);
        let reply_rx = one_read(&c.io);
        let mut frames = vec![write_refused(); 100];
        frames.push(frame(CA_PROTO_READ_NOTIFY, IOID, Some(2.5)));
        send(&mut c.client, &frames).await;
        tokio::time::timeout(fact_budget::FACT_BUDGET, reply_rx)
            .await
            .expect("the read loop waited for an exception handler")
            .expect("answered, not dropped");
        let mut count = 0;
        while raised.try_recv().is_ok() {
            count += 1;
        }
        assert_eq!(count, 100);
    }

    /// A circuit with its bound of exceptions queued and none raised folds
    /// the next and reads on, and raises their count as its reading ends.
    #[tokio::test]
    async fn exceptions_past_the_bound_are_folded_and_the_circuit_reads_on() {
        use super::super::types::PENDING_EXCEPTIONS_PER_CIRCUIT;
        let (mut c, event_rx) = circuit();
        let mut raised = c.apply(event_rx);
        let reply_rx = one_read(&c.io);
        let mut frames = vec![write_refused(); PENDING_EXCEPTIONS_PER_CIRCUIT + 8];
        frames.push(frame(CA_PROTO_READ_NOTIFY, IOID, Some(2.5)));
        send(&mut c.client, &frames).await;
        let _answer = tokio::time::timeout(fact_budget::FACT_BUDGET, reply_rx)
            .await
            .expect("the read loop waited for an exception handler")
            .expect("answered, not dropped");
        let mut held = Vec::new();
        while let Ok(exception) = raised.try_recv() {
            held.push(exception);
        }
        assert_eq!(
            held.len(),
            PENDING_EXCEPTIONS_PER_CIRCUIT,
            "the circuit's bound is handed on"
        );
        drop(c.client);
        let folded = tokio::time::timeout(fact_budget::FACT_BUDGET, raised.recv())
            .await
            .expect("the fold is raised as the circuit ends")
            .expect("an exception");
        assert_eq!(
            folded.exception.message,
            b"8 server exceptions not raised: the exception handler lagged"
        );
    }

    /// A reply read after a server exception settles only once the
    /// exception is raised, as libca raises it before the next response
    /// (`cac.cpp:1082-1119`), and the circuit reads on only once the
    /// exception is applied.
    #[tokio::test]
    async fn a_reply_after_a_server_exception_waits_for_its_handler() {
        let (mut c, event_rx) = circuit();
        let mut raised = c.apply(event_rx);
        let reply_rx = one_read(&c.io);
        send(
            &mut c.client,
            &[
                write_refused(),
                frame(CA_PROTO_READ_NOTIFY, IOID, Some(2.5)),
                frame(CA_PROTO_EVENT_ADD, SUBID, Some(1.5)),
            ],
        )
        .await;
        let exception = tokio::time::timeout(fact_budget::FACT_BUDGET, raised.recv())
            .await
            .expect("the refusal is handed on to be raised")
            .expect("channel open");
        let answer = tokio::time::timeout(fact_budget::FACT_BUDGET, reply_rx)
            .await
            .expect("the read is answered")
            .expect("answered, not dropped");

        let mut settle = pin!(answer.settle());
        assert!(
            now(settle.as_mut()).await.is_none(),
            "the reply must not resolve before the exception read ahead of it is raised"
        );
        drop(exception.open);
        let result = tokio::time::timeout(fact_budget::FACT_BUDGET, settle)
            .await
            .expect("raising the exception releases the reply");
        assert!(result.is_ok(), "the read succeeded");
    }
}

#[cfg(all(test, tokio_backend))]
mod reply_circuit_isolation_tests {
    //! A reply answers only an IO of the circuit that read it, as each libca
    //! tcpiiu looks its replies up in its own tables. Cases from the
    //! cross-review of the per-circuit tables, one per IO kind.
    use super::*;
    use crate::client::types::{Answer, ReadReply, ReadReplyMode, ReadWaiter};
    use std::sync::Arc;
    use tokio::io::AsyncWriteExt;
    use tokio::sync::oneshot;

    struct Loop {
        peer: tokio::io::DuplexStream,
        events: mpsc::UnboundedReceiver<TransportEvent>,
        task: tokio::task::JoinHandle<()>,
    }

    fn spawn_loop(io: Arc<CircuitIo>) -> Loop {
        let (event_tx, events) = mpsc::unbounded_channel();
        let (write_tx, _write_rx) = mpsc::unbounded_channel();
        let (_beacon_tx, beacon_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let (peer, client_end) = tokio::io::duplex(4096);
        let task = tokio::spawn(read_loop(
            client_end,
            "127.0.0.1:5064".parse().unwrap(),
            0,
            event_tx,
            DirectServerWriter::new(write_tx, io),
            beacon_rx,
            Arc::new(UnresponsiveGate::new(crate::client::types::CircuitIo::new())),
            drained_socket_probe(),
            CircuitWatchdog::new(TEST_CONN_TMO),
        ));
        Loop { peer, events, task }
    }

    impl Loop {
        /// Write `frame`, then return once the loop has dispatched it.
        async fn feed(&mut self, frame: &[u8]) {
            self.peer.write_all(frame).await.unwrap();
            self.peer
                .write_all(&super::read_barrier::frame())
                .await
                .unwrap();
            loop {
                let ev = tokio::time::timeout(fact_budget::FACT_BUDGET, self.events.recv())
                    .await
                    .expect("the loop answers the barrier")
                    .expect("the loop is open");
                if super::read_barrier::is_answer(&ev) {
                    return;
                }
                assert!(
                    !matches!(ev, TransportEvent::TcpClosed { .. }),
                    "loop closed"
                );
            }
        }

        async fn stop(self) {
            drop(self.peer);
            let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, self.task).await;
        }
    }

    fn read_reply(ioid: u32) -> Vec<u8> {
        let mut hdr = CaHeader::new(CA_PROTO_READ_NOTIFY);
        hdr.data_type = 6;
        hdr.count = 1;
        hdr.postsize = 8;
        hdr.cid = crate::protocol::ECA_NORMAL;
        hdr.available = ioid;
        let mut f = hdr.to_bytes().to_vec();
        f.extend_from_slice(&3.5f64.to_be_bytes());
        f
    }

    fn write_reply(ioid: u32) -> Vec<u8> {
        let mut hdr = CaHeader::new(CA_PROTO_WRITE_NOTIFY);
        hdr.data_type = 6;
        hdr.count = 1;
        hdr.cid = crate::protocol::ECA_NORMAL;
        hdr.available = ioid;
        hdr.to_bytes().to_vec()
    }

    /// A `CA_PROTO_ERROR` echoing a request of `echo_cmd` under `ioid`.
    fn error_echo(echo_cmd: u16, ioid: u32) -> Vec<u8> {
        let mut echoed = CaHeader::new(echo_cmd);
        echoed.data_type = 6;
        echoed.count = 1;
        echoed.cid = 0x2A;
        echoed.available = ioid;
        let echoed = echoed.to_bytes();
        let mut err = CaHeader::new(CA_PROTO_ERROR);
        err.postsize = echoed.len() as u16;
        err.cid = 0x2A;
        err.available = 0xC8;
        let mut f = err.to_bytes().to_vec();
        f.extend_from_slice(&echoed);
        f
    }

    enum Pending {
        Read(oneshot::Receiver<Answer<ReadReply>>),
        Write(oneshot::Receiver<Answer<()>>),
    }

    impl Pending {
        fn answered(&mut self) -> bool {
            match self {
                Pending::Read(rx) => {
                    !matches!(rx.try_recv(), Err(oneshot::error::TryRecvError::Empty))
                }
                Pending::Write(rx) => {
                    !matches!(rx.try_recv(), Err(oneshot::error::TryRecvError::Empty))
                }
            }
        }

        async fn settled_disconnected(self) -> bool {
            let settled = match self {
                Pending::Read(rx) => rx.await.expect("answered").settle().await.map(drop),
                Pending::Write(rx) => rx.await.expect("answered").settle().await,
            };
            matches!(settled, Err(epics_base_rs::error::CaError::Disconnected))
        }
    }

    const KINDS: [&str; 5] = ["get", "get-err", "warm", "put", "put-err"];

    /// Park on `io` under `ioid` the IO `kind` names; the frame is its reply.
    fn install(io: &CircuitIo, kind: &str, ioid: u32) -> (Pending, Vec<u8>) {
        match kind {
            "get" | "get-err" | "warm" => {
                let (tx, rx) = oneshot::channel();
                let waiter = if kind == "warm" {
                    ReadWaiter::Warm {
                        cid: 0x2A,
                        mode: ReadReplyMode::Plain,
                        reply_tx: Some(tx),
                    }
                } else {
                    ReadWaiter::OneShot {
                        cid: 0x2A,
                        mode: ReadReplyMode::Plain,
                        reply_tx: tx,
                    }
                };
                io.insert_read(ioid, waiter);
                let frame = if kind == "get-err" {
                    error_echo(CA_PROTO_READ_NOTIFY, ioid)
                } else {
                    read_reply(ioid)
                };
                (Pending::Read(rx), frame)
            }
            _ => {
                let (tx, rx) = oneshot::channel();
                io.insert_write(ioid, 0x2A, tx);
                let frame = if kind == "put-err" {
                    error_echo(CA_PROTO_WRITE_NOTIFY, ioid)
                } else {
                    write_reply(ioid)
                };
                (Pending::Write(rx), frame)
            }
        }
    }

    /// A reply read on A whose id names an IO pending on B leaves it
    /// pending; the same frame on B's own loop answers it, so the frame is
    /// a valid reply.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_reply_on_another_circuit_answers_nothing() {
        for kind in KINDS {
            let b = CircuitIo::new();
            let (mut pending, frame) = install(&b, kind, 77);
            let mut on_a = spawn_loop(CircuitIo::new());
            on_a.feed(&frame).await;
            assert!(!pending.answered(), "{kind}: A's reply answered B's IO");

            let mut on_b = spawn_loop(b);
            on_b.feed(&frame).await;
            assert!(pending.answered(), "{kind}: B's own reply answers it");
            on_a.stop().await;
            on_b.stop().await;
        }
    }

    /// A's close fails its IO; a reply for it that A reads afterwards
    /// reaches neither B's IO under the same id nor A's closed table.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_reply_read_after_its_circuits_close_is_dropped() {
        for kind in KINDS {
            let a = CircuitIo::new();
            let (on_a, frame) = install(&a, kind, 91);
            a.close(crate::client::types::FencePoint::none());
            assert!(
                on_a.settled_disconnected().await,
                "{kind}: the close fails A's IO"
            );
            let b = CircuitIo::new();
            let (mut on_b, _) = install(&b, kind, 91);
            let mut circuit_a = spawn_loop(a.clone());
            circuit_a.feed(&frame).await;
            assert!(!on_b.answered(), "{kind}: A's late reply answered B's IO");
            assert!(a.pending_reads().is_empty() && a.pending_writes().is_empty());
            circuit_a.stop().await;
        }
    }
}

#[cfg(test)]
mod send_timeout_watchdog_tests {
    //! C `tcpiiu::sendTimeoutNotify` (`tcpiiu.cpp:879-887`) as the receive
    //! watchdog sees it: the transition cancels it and requests a probe
    //! (`unresponsiveCircuitNotify`, `:906-918`), then
    //! `tcpRecvWatchdog::sendTimeoutNotify` restarts it on the echo window
    //! unless a probe is already out (`tcpRecvWatchdog.cpp:200-214`). Each
    //! test drives `write_loop`'s stall arm through the call it makes. The
    //! last two are the send side's other notice, `sendBacklogProgressNotify`
    //! (`tcpRecvWatchdog.cpp:174-188`), on a real `write_loop`.
    use super::*;
    use std::sync::Arc;
    use std::time::Duration;

    fn addr() -> SocketAddr {
        "127.0.0.1:5064".parse().unwrap()
    }

    struct Circuit {
        io: Arc<CircuitIo>,
        gate: Arc<UnresponsiveGate>,
        event_tx: mpsc::UnboundedSender<TransportEvent>,
        events: mpsc::UnboundedReceiver<TransportEvent>,
        notice_tx: mpsc::UnboundedSender<WatchdogNotice>,
        /// The probes `read_loop` queued for `write_loop`.
        writes: mpsc::UnboundedReceiver<Vec<u8>>,
    }

    #[derive(Debug)]
    enum Seen {
        Responsive,
        Barrier,
        Other,
    }

    /// The idle period a circuit runs on unless a test shortens it.
    fn idle() -> Duration {
        Duration::from_secs(echo_idle_secs(TEST_CONN_TMO))
    }

    impl Circuit {
        /// The circuit on an `idle` receive watchdog, and its peer, which the
        /// caller holds so the read never sees EOF.
        fn start(idle: Duration) -> (Self, tokio::io::DuplexStream) {
            Self::start_on(CircuitWatchdog {
                idle,
                deadline: epics_base_rs::runtime::task::deadline_from_now(idle),
                ..CircuitWatchdog::new(TEST_CONN_TMO)
            })
        }

        fn start_on(watchdog: CircuitWatchdog) -> (Self, tokio::io::DuplexStream) {
            Self::start_after(watchdog, |_, _| ())
        }

        /// The circuit once `before` has run on its gate, so `read_loop`'s
        /// first turn finds what the send side did there.
        fn start_after(
            watchdog: CircuitWatchdog,
            before: impl FnOnce(&Arc<UnresponsiveGate>, &mpsc::UnboundedSender<TransportEvent>),
        ) -> (Self, tokio::io::DuplexStream) {
            let io = CircuitIo::with_minor(CA_MINOR_VERSION);
            let (server_end, client_end) = tokio::io::duplex(8192);
            let (event_tx, events) = super::applied_events();
            let (write_tx, writes) = mpsc::unbounded_channel();
            let (notice_tx, notices) = mpsc::unbounded_channel::<WatchdogNotice>();
            let gate = Arc::new(UnresponsiveGate::new(io.clone()));
            before(&gate, &event_tx);
            let _task = epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor")
                .spawn(read_loop(
                    client_end,
                    addr(),
                    0,
                    event_tx.clone(),
                    DirectServerWriter::new(write_tx, io.clone()),
                    notices,
                    gate.clone(),
                    drained_socket_probe(),
                    watchdog,
                ));
            (
                Self {
                    io,
                    gate,
                    event_tx,
                    events,
                    notice_tx,
                    writes,
                },
                server_end,
            )
        }

        /// What `write_loop`'s stall arm does, verbatim.
        fn send_timeout(&self) {
            assert!(
                self.gate
                    .send_timeout(&self.event_tx, addr(), 0, &self.notice_tx),
                "read_loop is parked"
            );
        }

        fn probes(&mut self) -> usize {
            std::iter::from_fn(|| self.writes.try_recv().ok()).count()
        }

        /// Wait for the next probe `read_loop` queues, then for its turn to
        /// end.
        async fn probed(&mut self, what: &str) {
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, self.writes.recv())
                .await
                .expect(what)
                .expect("read_loop holds its write queue");
            self.notices_handled().await;
        }

        /// Wait until every notice sent so far, and every turn already
        /// begun, has ended with its watchdog published. A notice's turn
        /// takes the gate's pending mark, and takes a mark of episode 0, which
        /// no unresponsive circuit is in, without acting on it. A notice
        /// already queued can take the first such mark; only a later turn
        /// can take the second.
        async fn notices_handled(&mut self) {
            let pending = |gate: &UnresponsiveGate| gate.state.lock().unwrap().send_timeout;
            until_fact(
                "read_loop takes the pending mark",
                || pending(&self.gate),
                Option::is_none,
            )
            .await;
            for _ in 0..2 {
                self.gate.state.lock().unwrap().send_timeout = Some(UnresponsiveMark {
                    episode: 0,
                    newly: false,
                });
                self.notice_tx
                    .send(WatchdogNotice::SendTimeout)
                    .expect("notice inbox open");
                until_fact(
                    "read_loop takes the barrier mark",
                    || pending(&self.gate),
                    Option::is_none,
                )
                .await;
            }
        }

        /// Read the circuit's events until `until` matches one, failing if a
        /// `denied` one comes first, then let that turn end.
        async fn read_until(
            &mut self,
            what: &str,
            denied: impl Fn(&Seen) -> bool,
            until: impl Fn(&Seen) -> bool,
        ) {
            let events = &mut self.events;
            fact_budget::barrier::until_async(what, denied, until, async |remaining| {
                let ev = epics_base_rs::runtime::task::timeout(remaining, events.recv())
                    .await
                    .ok()??;
                Some(match ev {
                    TransportEvent::CircuitResponsive { .. } => Seen::Responsive,
                    ev if read_barrier::is_answer(&ev) => Seen::Barrier,
                    _ => Seen::Other,
                })
            })
            .await;
            self.notices_handled().await;
        }

        /// Wait for a probe's answer to end the episode.
        async fn answered(&mut self, what: &str) {
            self.read_until(what, |_| false, |s| matches!(s, Seen::Responsive))
                .await;
        }

        /// Read every frame written to `server` so far, failing on a `denied`
        /// event among their answers. Only with a probe out: the barrier
        /// frame restarts an idle deadline.
        async fn read_through(
            &mut self,
            server: &mut tokio::io::DuplexStream,
            what: &str,
            denied: impl Fn(&Seen) -> bool,
        ) {
            use tokio::io::AsyncWriteExt;
            server
                .write_all(&read_barrier::frame())
                .await
                .expect("write the barrier frame");
            self.read_until(what, denied, |s| matches!(s, Seen::Barrier))
                .await;
        }
    }

    /// Poll `read` until `fact` holds of what it returns.
    async fn until_fact<T: std::fmt::Debug>(
        what: &str,
        mut read: impl FnMut() -> T,
        fact: impl Fn(&T) -> bool,
    ) -> T {
        let give_up = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        loop {
            let seen = read();
            if fact(&seen) {
                return seen;
            }
            assert!(std::time::Instant::now() < give_up, "{what}: {seen:?}");
            epics_base_rs::runtime::task::sleep(Duration::from_millis(1)).await;
        }
    }

    /// With no probe out, a send timeout puts the receive watchdog on the
    /// echo window, so `ca_receive_watchdog_delay` reads at most that window,
    /// and requests one probe.
    #[epics_macros_rs::epics_test]
    async fn a_send_stall_puts_the_receive_watchdog_on_the_echo_window() {
        let (mut c, _server_end) = Circuit::start(idle());
        // not-a-wait: puts the stall partway into the idle period it must cut short.
        epics_base_rs::runtime::task::sleep(Duration::from_secs(1)).await;
        c.send_timeout();
        c.notices_handled().await;
        let echo = Duration::from_secs(ECHO_TIMEOUT_SECS);
        let left = c.io.watchdog_delay();
        assert!(
            left.is_some_and(|d| d <= echo),
            "after a send timeout the receive watchdog reads {left:?}, C at most {echo:?}"
        );
        assert_eq!(c.probes(), 1, "the transition requests one probe");
    }

    /// With a probe already out, the transition's cancel stands: C's
    /// `sendTimeoutNotify` on the watchdog finds `probeResponsePending` and
    /// does not restart it. The transition still requests its probe, and the
    /// probe's answer re-arms the watchdog. A 1 s idle period, shorter than
    /// the echo window,
    /// puts the idle expiry within reach of the wall clock and tells the two
    /// deadlines apart.
    #[epics_macros_rs::epics_test]
    async fn a_send_stall_with_a_probe_out_cancels_the_receive_watchdog() {
        use tokio::io::AsyncWriteExt;
        let idle = Duration::from_secs(1);
        let echo = Duration::from_secs(ECHO_TIMEOUT_SECS);
        let (mut c, mut server_end) = Circuit::start(idle);
        c.probed("the idle expiry probes").await;
        let left = c.io.watchdog_delay();
        assert!(
            left.is_some_and(|d| d > idle && d <= echo),
            "and waits on the echo window: {left:?}"
        );

        c.send_timeout();
        c.notices_handled().await;
        assert_eq!(c.io.watchdog_delay(), None, "cancelled as unresponsive");
        assert_eq!(c.probes(), 1, "the transition requests one probe");

        server_end
            .write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
            .await
            .expect("write echo");
        c.answered("the probe's answer ends the episode").await;
        assert!(!c.gate.is_unresponsive());
        let left = c.io.watchdog_delay();
        assert!(
            left.is_some_and(|d| d <= idle),
            "the probe's answer re-arms it on the idle period: {left:?}"
        );
    }

    /// Already unresponsive with a probe out, a further send timeout changes
    /// nothing, and the echo timeout that follows is not a transition either,
    /// so it requests no probe of its own.
    #[epics_macros_rs::epics_test]
    async fn only_the_transition_requests_a_probe() {
        let (mut c, _server_end) = Circuit::start(idle());
        c.send_timeout();
        c.notices_handled().await;
        assert_eq!(c.probes(), 1, "the transition requests one probe");
        let first = c.io.watchdog_delay().expect("on the echo window");

        let gap = Duration::from_secs(1);
        // not-a-wait: the gap a restarted echo window would give back.
        epics_base_rs::runtime::task::sleep(gap).await;
        c.send_timeout();
        c.notices_handled().await;
        assert_eq!(c.probes(), 0, "a second send timeout requests none");
        let left = c.io.watchdog_delay().expect("still on the echo window");
        assert!(
            left + gap <= first,
            "nor restarts the echo window: {left:?} left, {first:?} {gap:?} earlier"
        );

        until_fact(
            "the echo timeout cancels it",
            || c.io.watchdog_delay(),
            Option::is_none,
        )
        .await;
        assert_eq!(c.probes(), 0, "and requests no probe: no transition");
        assert!(c.gate.is_unresponsive());
    }

    /// A send timeout acts on the receive watchdog only while the episode it
    /// marked lasts. Its notice can reach `read_loop` after a probe's answer
    /// has ended that episode; it must then leave the responsive circuit's
    /// re-armed watchdog alone, as cancelling it would leave the circuit with
    /// none, and it must not keep the next episode's send timeout from
    /// acting. The probe answered is an idle expiry's; the 2 s idle period,
    /// shorter than the echo window, tells the two deadlines apart. The
    /// transition still requests its own probe, as C's sets
    /// `echoRequestPending` (`tcpiiu.cpp:906-918`).
    #[epics_macros_rs::epics_test]
    async fn a_send_timeout_acts_only_in_the_episode_it_marked() {
        use tokio::io::AsyncWriteExt;
        let idle = Duration::from_secs(2);
        let echo = Duration::from_secs(ECHO_TIMEOUT_SECS);
        assert!(idle < echo);
        let (mut c, mut server_end) = Circuit::start(idle);
        c.probed("the idle expiry probes").await;
        // `write_loop`'s stall arm, its notice held back.
        let (held_tx, mut held) = mpsc::unbounded_channel();
        assert!(c.gate.send_timeout(&c.event_tx, addr(), 0, &held_tx));
        server_end
            .write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
            .await
            .expect("write echo");
        c.answered("the probe's answer ends the episode").await;
        assert!(!c.gate.is_unresponsive());
        assert_eq!(c.probes(), 1, "the transition requests its probe");

        let late = held.try_recv().expect("the stall's notice");
        c.notice_tx.send(late).expect("notice inbox open");
        c.notices_handled().await;
        let left = c.io.watchdog_delay();
        assert!(
            left.is_some_and(|d| d <= idle),
            "a stale notice leaves the watchdog on its idle deadline: {left:?}"
        );
        assert_eq!(c.probes(), 0, "and requests no probe");

        c.send_timeout();
        c.notices_handled().await;
        let left = c.io.watchdog_delay();
        assert!(
            left.is_some_and(|d| d > idle && d <= echo),
            "the next episode's send timeout puts it on the echo window: {left:?}"
        );
        assert_eq!(c.probes(), 1, "and requests its probe");
    }

    /// An ECHO `read_loop` reads after a send timeout's mark but before its
    /// notice answers the probe the mark requested. C marks the circuit and
    /// arms the probe in one step under one mutex (`tcpiiu.cpp:879-887`), so
    /// every answer after the mark finds the probe out.
    #[epics_macros_rs::epics_test]
    async fn an_echo_read_before_the_send_timeout_notice_answers_its_probe() {
        use tokio::io::AsyncWriteExt;
        let (mut c, mut server_end) = Circuit::start(idle());
        let (held_tx, _held) = mpsc::unbounded_channel();
        assert!(c.gate.send_timeout(&c.event_tx, addr(), 0, &held_tx));
        server_end
            .write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
            .await
            .expect("write echo");
        c.answered("the answer ends the send timeout's episode")
            .await;
        assert!(!c.gate.is_unresponsive());
        assert_eq!(c.probes(), 1, "the transition requests its probe");
    }

    /// An idle expiry `read_loop` reaches after a send timeout's mark but
    /// before its notice finds the mark's probe out on the echo window, as in
    /// C, where the mark restarts the receive watchdog on that window
    /// (`tcpRecvWatchdog.cpp:200-214`) and the idle deadline never fires. A
    /// 1 s idle period, shorter than the echo window, tells the two apart.
    #[epics_macros_rs::epics_test]
    async fn an_expiry_before_the_send_timeout_notice_finds_its_probe_out() {
        let idle = Duration::from_secs(1);
        let echo = Duration::from_secs(ECHO_TIMEOUT_SECS);
        let (mut c, _server_end) = Circuit::start(idle);
        let (held_tx, mut held) = mpsc::unbounded_channel();
        assert!(c.gate.send_timeout(&c.event_tx, addr(), 0, &held_tx));
        until_fact(
            "the idle deadline expires onto the echo window",
            || c.io.watchdog_delay(),
            |left| left.is_some_and(|d| d > idle),
        )
        .await;
        let late = held.try_recv().expect("the stall's notice");
        c.notice_tx.send(late).expect("notice inbox open");
        c.notices_handled().await;
        let left = c.io.watchdog_delay();
        assert!(
            left.is_some_and(|d| d > idle && d <= echo),
            "the watchdog waits on the mark's probe: {left:?}"
        );
        assert_eq!(c.probes(), 1, "one probe, the transition's");
    }

    /// An echo timeout `read_loop` reaches after the send side's backlog
    /// moved but before its notice finds the window restarted: C restarts it
    /// under the mutex the expiry takes (`tcpRecvWatchdog.cpp:174-188`). The
    /// window is over at `read_loop`'s first turn, and a restarted one
    /// outlasts the test.
    #[epics_macros_rs::epics_test]
    async fn an_echo_timeout_before_the_progress_notice_finds_its_window_restarted() {
        let (held_tx, _held) = mpsc::unbounded_channel();
        let (mut c, _server_end) = Circuit::start_after(
            CircuitWatchdog {
                echo: 2 * fact_budget::FACT_BUDGET,
                deadline: epics_base_rs::runtime::task::Instant::now(),
                probe: Probe::Out,
                ..CircuitWatchdog::new(TEST_CONN_TMO)
            },
            |gate, event_tx| {
                CircuitSendWatch::new((addr(), 0), event_tx.clone(), gate.clone(), held_tx)
                    .backlog_moved();
            },
        );
        let (_, reported) = until_fact(
            "the echo timeout is judged",
            || (c.io.watchdog_delay(), c.gate.is_unresponsive()),
            |(left, reported)| *reported || left.is_some_and(|d| !d.is_zero()),
        )
        .await;
        assert!(!reported, "a circuit whose put was draining was reported");
        assert_eq!(c.probes(), 0, "the probe out is still the one waited for");
    }

    /// While a probe is out only its answer moves the receive watchdog: C
    /// `messageArrivalNotify` does nothing while `probeResponsePending`
    /// (`tcpRecvWatchdog.cpp:119-129`). A 1 s idle period, shorter than the
    /// echo window, tells the two deadlines apart.
    #[epics_macros_rs::epics_test]
    async fn a_non_echo_frame_leaves_an_idle_probe_s_deadline() {
        use tokio::io::AsyncWriteExt;
        let idle = Duration::from_secs(1);
        let (mut c, mut server_end) = Circuit::start(idle);
        c.probed("the idle expiry probes").await;
        let probing = c.io.watchdog_delay().expect("on the echo window");

        server_end
            .write_all(&CaHeader::new(CA_PROTO_VERSION).to_bytes())
            .await
            .expect("write version");
        c.read_through(&mut server_end, "the VERSION frame is read", |_| false)
            .await;
        let left = c.io.watchdog_delay();
        assert!(
            left.is_some_and(|d| d > idle && d <= probing),
            "a non-ECHO frame must leave the probe's echo window ({probing:?}): {left:?}"
        );
    }

    /// A send stall's episode ends on the probe's answer, not on other data:
    /// C reaches `responsiveCircuitNotify` only from `probeResponseNotify`
    /// (`tcpRecvWatchdog.cpp:131-158`, `cac.cpp:841-847`).
    #[epics_macros_rs::epics_test]
    async fn a_non_echo_frame_does_not_end_a_send_stall_episode() {
        use tokio::io::AsyncWriteExt;
        let (mut c, mut server_end) = Circuit::start(idle());
        c.send_timeout();
        c.notices_handled().await;
        assert_eq!(c.probes(), 1, "the transition probes");
        let probing = c.io.watchdog_delay().expect("on the echo window");

        server_end
            .write_all(&CaHeader::new(CA_PROTO_VERSION).to_bytes())
            .await
            .expect("write version");
        c.read_through(
            &mut server_end,
            "a non-ECHO frame must leave the circuit unresponsive",
            |s| matches!(s, Seen::Responsive),
        )
        .await;
        assert!(c.gate.is_unresponsive());
        let left = c.io.watchdog_delay();
        assert!(
            left.is_some_and(|d| d <= probing),
            "and the probe's echo window ({probing:?}): {left:?}"
        );
    }

    /// An answer that comes after its probe timed out earns another probe,
    /// and only that probe's answer ends the episode: C `probeResponseNotify`
    /// with `probeTimeoutDetected` set (`tcpRecvWatchdog.cpp:139-144`). The
    /// 2 s idle period, longer than the 1 s echo window, tells the two
    /// deadlines apart.
    #[epics_macros_rs::epics_test]
    async fn a_late_answer_earns_another_probe_before_the_episode_ends() {
        use tokio::io::AsyncWriteExt;
        let idle = Duration::from_secs(2);
        let echo = Duration::from_secs(1);
        let (mut c, mut server_end) = Circuit::start_on(CircuitWatchdog {
            idle,
            echo,
            deadline: epics_base_rs::runtime::task::deadline_from_now(idle),
            ..CircuitWatchdog::new(TEST_CONN_TMO)
        });
        c.probed("the idle expiry probes").await;
        c.probed("the probe times out and the transition probes")
            .await;
        assert!(c.gate.is_unresponsive(), "the probe timed out");
        assert_eq!(c.io.watchdog_delay(), None, "cancelled as unresponsive");

        server_end
            .write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
            .await
            .expect("write echo");
        c.read_through(
            &mut server_end,
            "a late answer must leave the circuit unresponsive",
            |s| matches!(s, Seen::Responsive),
        )
        .await;
        assert!(c.gate.is_unresponsive());
        assert_eq!(c.probes(), 1, "and send another probe");
        let left = c.io.watchdog_delay();
        assert!(
            left.is_some_and(|d| d <= echo),
            "on the echo window: {left:?}"
        );

        server_end
            .write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
            .await
            .expect("write echo");
        c.answered("that probe's answer ends the episode").await;
        assert!(!c.gate.is_unresponsive());
        let left = c.io.watchdog_delay();
        assert!(
            left.is_some_and(|d| d > echo),
            "on the idle period: {left:?}"
        );
    }

    /// One put into a peer that takes it a chunk at a time and never answers,
    /// the probe behind it: each chunk taken restarts the echo window, so a
    /// put that takes longer than one is never reported. The window here
    /// outlasts the test, which waits for the restart and not for the time.
    async fn each_chunk_taken_restarts_the_echo_window<R, W>(
        client_r: R,
        client_w: W,
        bytes_pending_in_os: OsRecvQueueProbe,
    ) where
        R: AsyncRead + Unpin + Send + 'static,
        W: AsyncWrite + Unpin + Send + 'static,
    {
        const CHUNKS: usize = 16;
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("the test driver enters an executor");
        let (event_tx, mut event_rx) = mpsc::unbounded_channel::<TransportEvent>();
        let (write_tx, write_rx) = mpsc::unbounded_channel::<Vec<u8>>();
        let (notice_tx, notice_rx) = mpsc::unbounded_channel::<WatchdogNotice>();
        let io = CircuitIo::with_minor(CA_MINOR_VERSION);
        let unresponsive = Arc::new(UnresponsiveGate::new(io.clone()));
        let write_tx = DirectServerWriter::new(write_tx, io.clone());
        write_tx
            .send_frame(vec![0u8; CHUNKS * SEND_CHUNK_BYTES])
            .unwrap();
        // Half a chunk ahead, so every chunk waits for the peer.
        let window = PeerWindow::new(SEND_CHUNK_BYTES / 2);
        let writer = reactor.spawn(write_loop(
            window.gate(client_w),
            write_rx,
            io.clone(),
            CircuitSendWatch::new(
                (addr(), 0),
                event_tx.clone(),
                unresponsive.clone(),
                notice_tx,
            ),
            2 * fact_budget::FACT_BUDGET,
        ));
        let echo = 2 * fact_budget::FACT_BUDGET;
        let started = epics_base_rs::runtime::task::Instant::now();
        let restarted = epics_base_rs::runtime::task::deadline_after(started, echo);
        let reader = reactor.spawn(read_loop(
            client_r,
            addr(),
            0,
            event_tx,
            write_tx,
            notice_rx,
            unresponsive,
            bytes_pending_in_os,
            CircuitWatchdog {
                echo,
                deadline: started,
                ..CircuitWatchdog::new(TEST_CONN_TMO)
            },
        ));
        let mut expiry = until_fact(
            "the idle expiry probes",
            || io.watchdog_expiry(),
            |at| at.is_some_and(|at| at >= restarted),
        )
        .await;
        for chunk in 0..CHUNKS {
            until_fact(
                "the put waits for the peer",
                || window.holds_the_writer(),
                |held| *held,
            )
            .await;
            window.read(SEND_CHUNK_BYTES);
            expiry = until_fact(
                &format!("chunk {chunk} restarts the echo window {expiry:?}"),
                || io.watchdog_expiry(),
                |at| *at > expiry,
            )
            .await;
        }
        assert!(
            event_rx.try_recv().is_err(),
            "a circuit whose put was draining was reported"
        );
        writer.abort();
        reader.abort();
    }

    /// A put still draining into a server that reads it but says nothing keeps
    /// the circuit responsive: the echo waits behind the put, and C restarts
    /// the echo window each time sent bytes leave a full send queue
    /// (`tcpiiu.cpp:1694-1698`, `tcpRecvWatchdog.cpp:174-188`).
    #[epics_macros_rs::epics_test]
    async fn a_put_draining_into_a_reading_server_keeps_the_circuit_responsive() {
        let (client_end, _server_end) = tokio::io::duplex(1 << 20);
        let (client_r, client_w) = tokio::io::split(client_end);
        each_chunk_taken_restarts_the_echo_window(client_r, client_w, drained_socket_probe()).await;
    }

    /// The same over a real socket and both backends' writers.
    #[cfg(not(target_os = "rtems"))]
    #[epics_macros_rs::epics_test]
    async fn one_large_put_over_a_real_circuit_keeps_it_responsive() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let server_addr = listener.local_addr().unwrap();
        let _server = std::thread::spawn(move || {
            let (mut s, _) = listener.accept().unwrap();
            let _ = std::io::copy(&mut s, &mut std::io::sink());
        });
        let (stream, probe) = dial_ca(server_addr, TEST_CONN_TMO).await.expect("dialled");
        let (client_r, client_w, _) = split_circuit(stream, TEST_CONN_TMO);
        each_chunk_taken_restarts_the_echo_window(client_r, client_w, probe).await;
    }
}
