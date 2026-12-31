//! Blocking socket ⇄ `AsyncRead`/`AsyncWrite` adapters: the byte source for
//! every reactor-free driver in the workspace.
//!
//! ```text
//!   socket --read--> reader pump thread --Vec<u8> chunks--> ChannelReader
//!                                                              |
//!                                       whatever drives the protocol future
//!                                                              |
//!   socket <--write-- writer pump thread <--framed bytes-- ChannelWriter
//! ```
//!
//! # Why this lives in `epics-base-rs` and not in a protocol crate
//!
//! It was written once, inside `epics-pva-rs`'s blocking **server** driver, and
//! the obvious next move was to promote it within that crate so the PVA client
//! could reach it too. Measured, that destination is wrong:
//! `epics-ca-rs` does not depend on `epics-pva-rs` and must not — the only
//! crate that depends on both is `epics-bridge-rs`, which sits *above* them.
//! A primitive promoted inside `epics-pva-rs` is one the CA client
//! structurally cannot call, so the next CA increment writes a third copy —
//! exactly the outcome "one seam, two callers" exists to prevent.
//!
//! So it lands here, beside the rest of its family: `runtime::task::spawn`,
//! `block_on_sync`/`park_on`, `StackSizeClass`, `spawn_dedicated_thread`,
//! `enter_ioc_thread`. Every protocol crate can reach it, and none of them owns
//! it.
//!
//! # The seam is the byte source, not the frame pipeline
//!
//! Nothing here parses anything. Both pumps move `Vec<u8>` and neither knows
//! whether the bytes are PVA frames, CA messages, or noise; the protocol future
//! on the other side of the adapters is untouched and uncompiled-differently.
//! That is what makes a driver built on this primitive arguable from the hosted
//! driver's own tests: same parser, same `select!`, same handlers, different
//! implementors of two `dyn` traits.
//!
//! # Two facts that must not be re-derived
//!
//! * **No fd dup.** The read and write roles come from **one** descriptor
//!   shared through an `Arc`, via `impl Read for &TcpStream` /
//!   `impl Write for &TcpStream` — never `try_clone`. `try_clone` is
//!   `fcntl(F_DUPFD_CLOEXEC)`, and on RTEMS 6 that cannot work for a socket:
//!   RTEMS's `fcntl` has no `F_DUPFD_CLOEXEC` case at all
//!   (`cpukit/libcsupport/src/fcntl.c:146-220` (`rtems_6`) falls to
//!   `default: errno = EINVAL`); RTEMS 7 handles it, so the ban is the series
//!   we ship rather than RTEMS as such. The second half of this rationale --
//!   that plain `F_DUPFD` fails too, because `duplicate_iop` reaches a socket
//!   `open_h` that refuses -- is WITHDRAWN: at both declared libbsd pins
//!   `rtems_bsd_sysgen_nodeops.open_h` is `rtems_bsd_sysgen_dup`
//!   (`rtems-bsd-syscall-api.c:139-140` (both `rtems-libbsd` pins)), a real
//!   dup. The measurement predates that change (libbsd `c86cbc57` /
//!   `08d8e275`, 2026-07-28): `dup`, `F_DUPFD` and `F_DUPFD_CLOEXEC` all fail
//!   on a socket while `F_DUPFD` on `/dev/console` succeeds. Sharing stands
//!   whatever the stack does about dup, because it works on every target and
//!   every series; a caller that reaches for `try_clone` compiles and fails at
//!   runtime on target only.
//! * **A blocking write needs a deadline, not a per-syscall timeout.**
//!   `SO_SNDTIMEO` bounds each `write` syscall, so a peer that accepts one byte
//!   per tick never trips it and holds the pump thread indefinitely.
//!   [`write_frame_deadline`] therefore waits for writability against
//!   its own deadline and sets no socket option.
//!
//! # Lifecycle: a pump you cannot spawn without holding the thing that ends it
//!
//! [`spawn_reader_pump`] and [`spawn_writer_pump`] each return an adapter *and*
//! a guard, and there is no way to obtain the former without the latter. The
//! guards' `Drop` is what retires the threads, which is what makes every exit
//! path — clean return, `?`, and a panic unwinding through the caller — covered
//! without any cleanup written on an error branch.
//!
//! The two guards end their threads differently because the threads park
//! differently:
//!
//! | guard | how its thread is parked | how the guard returns it |
//! |---|---|---|
//! | [`ReaderPumpGuard`] | inside a blocking `read` behind an effectively-infinite `SO_RCVTIMEO` | `shutdown(Shutdown::Both)` on the shared socket, then `join` |
//! | [`WriterPumpGuard`] | inside `recv()` on the frame channel, or waiting for room in the socket | drop the only strong sender and `shutdown(Shutdown::Both)`, then `join` |
//!
//! So neither drop waits for the peer, and either cuts the frames still
//! queued. A caller that wants them delivered says so first: by shutting the
//! writer down, which it awaits, or by [`WriterPumpGuard::drain`], which holds
//! its thread. Both then close only our half of the socket: the reader goes on
//! until the peer closes too or [`ReaderPumpGuard`] drops.
//!
//! The reader guard's row rests on the wait, not on the park. On unix (RTEMS
//! included) a local `shutdown` surfaces as `POLLHUP` in the `poll` the pump
//! waits in. On Windows a shutdown by another thread does not return a parked
//! `recv` (measured, PR #56 CI 2026-07-24: one outlived a 120 s bound) and is
//! not known to return a poll, so there a wait lasts `WAKE_POLL_PERIOD` at most
//! and the `recv` after it is the one that reports the shutdown.
//!
//! # Where the async goes
//!
//! [`block_on_sync`] is the single bridge, in both pumps. On a bare thread it
//! parks; on a multi-thread runtime worker it hands the worker off first. It is
//! **not** `blocking_send`, which panics inside a runtime context and would
//! make this module unusable from a hosted worker.
//!
//! # Before the pumps: the dial
//!
//! A reactor-free driver cannot `await` a connect either, so the blocking
//! `connect` needs a thread just as the two pumps do — and for the same reason,
//! at the same band. [`DialPool`] owns those threads. It is here rather than in
//! a protocol crate for the reason the pumps are: `epics-ca-rs` and
//! `epics-pva-rs` both dial and neither may depend on the other.

// RTEMS-EXEC-MODEL-ALLOW(1): `one_descriptor_serves_both_pumps` asserts both
// pump directions concurrently from the async side, which needs the
// multi-thread tokio flavor; it runs and passes in the exec-backend suite
// (the pumps themselves are std threads, the tokio runtime only hosts the
// assertions).

use std::io::{self, Read, Write};
use std::net::{Shutdown, SocketAddr, TcpStream};
use std::pin::Pin;
use std::sync::{Arc, Mutex};
use std::task::{Context, Poll, Waker};
use std::time::{Duration, Instant};

use crate::runtime::sync::mpsc;
use tokio::io::ReadBuf;
use tokio::sync::oneshot;
use tracing::debug;

use crate::runtime::offload::{MAX_OFFLOAD_WORKERS, OffloadPool};
#[cfg(not(unix))]
use crate::runtime::socket::{Readiness, poll_ready};
use crate::runtime::task::{StackSizeClass, ThreadPriority, block_on_sync};
use crate::runtime::time::deadline_from_now;
use crate::runtime::turn;
use crate::runtime::worker_pool::{Job, SetLease, Worker, WorkerPool, WorkerRole};

/// One blocking read, sized to match the frame readers that consume it so the
/// byte arrival pattern is the hosted one.
pub const DEFAULT_READ_CHUNK: usize = 4096;

/// The `FIONREAD` ioctl request — bytes pending in the socket receive queue.
/// C `rsrv`'s batch-up gate: hold accumulated replies while this is `> 0`,
/// flush at `0` (`camsgtask.c:55`, `cast_server.c:272`), and libca's flow
/// control input on the client side (`tcpiiu.cpp:544`).
///
/// The `libc` crate exposes `FIONREAD` for hosted Unix but omits it for
/// `armv7-rtems-eabihf`, so the RTEMS value is supplied here. RTEMS newlib
/// defines it in `sys/rtems/include/sys/filio.h` as `_IOR('f', 127, int)`;
/// `sys/ioccom.h` in the same tree encodes
/// `_IOR(g,n,t) = IOC_OUT | (sizeof(t) << 16) | (g << 8) | n` with
/// `IOC_OUT = 0x40000000`. For a 4-byte `int` that is
/// `0x40000000 | (4 << 16) | ('f' << 8) | 127 = 0x4004_667F` — the same value
/// the `libc` crate hardcodes for the whole BSD family (`unix/bsd/mod.rs`),
/// which C `rsrv` runs on RTEMS in production.
///
/// **MEASURED, not derived** (2026-08-26, `rtems-cfg-unix-trap-audit.md` U3).
/// Compiling `const uint32_t v = FIONREAD;` with the target toolchains for
/// `arm-rtems6` (gcc 13.3.0, newlib `1b3dcfd`) and `arm-rtems7` (gcc 15.2.0,
/// newlib `7d4336cf`) emits `.word 1074030207` = `0x4004667F` on both. There
/// is only one definition in the whole stack to agree with: rtems-libbsd
/// defines no `FIONREAD` of its own and its socket handler
/// (`freebsd/sys/kern/sys_socket.c:207-215` (both `rtems-libbsd` pins), `soo_ioctl`) compares against
/// the same newlib macro, then writes
/// `sbavail(&so->so_rcv) - so->so_rcv.sb_ctl`. It answers `EINVAL` for a
/// LISTENING socket, which no caller here passes.
///
/// A wrong value would only make the `ioctl` error, and every caller then
/// flushes (C's own `status < 0` branch), degrading to per-datagram /
/// per-iteration flushing — never a hang or a crash. (Candidate for an
/// upstream `libc` newlib/rtems binding so this local definition can later be
/// dropped.)
#[cfg(all(unix, not(target_os = "rtems")))]
const FIONREAD_REQUEST: libc::c_ulong = libc::FIONREAD as libc::c_ulong;
#[cfg(target_os = "rtems")]
const FIONREAD_REQUEST: libc::c_ulong = 0x4004_667F;

/// Bytes pending in the socket receive queue via `FIONREAD`.
///
/// **One owner for the whole workspace.** Two callers need this exact
/// question answered and they are on opposite sides of the protocol: C
/// `rsrv`'s batch-up gate holds accumulated replies while this is `> 0` and
/// flushes at `0` (`camsgtask.c:52-67`, `cast_server.c:268-281`), and libca's
/// `tcpiiu::bytesArePendingInOS()` is the sole input to client flow control
/// (`tcpiiu.cpp:544-567`). They were two implementations — the server's here,
/// the client's a bare `libc::FIONREAD` that does not exist on
/// `armv7-rtems-eabihf` at all — which is one implementation too many for a
/// constant whose RTEMS value had to be derived from newlib headers by hand.
///
/// On any `ioctl` error this returns `Err`, and every caller treats that as
/// "flush now" / "nothing pending" — matching C's `status < 0` branch — so an
/// absent or wrong FIONREAD never coalesces (byte-correct, just unbatched),
/// never latches flow control on, and never hangs.
#[cfg(unix)]
pub fn pending_bytes<F: std::os::fd::AsRawFd>(sock: &F) -> io::Result<usize> {
    let mut n: libc::c_int = 0;
    // SAFETY: `as_raw_fd()` is a valid open socket fd; FIONREAD writes one
    // `c_int` count through the out-pointer, whose type and size match.
    let rc = unsafe {
        libc::ioctl(
            sock.as_raw_fd(),
            FIONREAD_REQUEST as _,
            &mut n as *mut libc::c_int,
        )
    };
    if rc != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(n.max(0) as usize)
}

#[cfg(not(unix))]
pub fn pending_bytes<F>(_sock: &F) -> io::Result<usize> {
    // No FIONREAD off Unix (RTEMS and the host CI are both Unix-family). Report
    // "unavailable" so callers flush every iteration — never coalesce — which
    // is byte-correct, just unbatched.
    Err(io::Error::new(
        io::ErrorKind::Unsupported,
        "FIONREAD unavailable on this platform",
    ))
}

/// A blocking socket op hit its `SO_RCVTIMEO`/`SO_SNDTIMEO`.
///
/// Unix reports the expiry as `WouldBlock`, some platforms as `TimedOut`.
pub fn is_socket_timeout(kind: io::ErrorKind) -> bool {
    matches!(kind, io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut)
}

/// Announce a pump thread that did not end normally.
///
/// The guards below make a loss *survivable* — the connection is torn down
/// however a pump ends. They do not make it *visible*, and a process that has
/// lost a thread but reads exactly like a healthy one is what closes here. The
/// loss that reaches this function is a pump that panicked; a pooled worker is
/// never *created* per connection, so the old "could not be created" loss is
/// gone with the per-connection spawn.
///
/// Through `errlog` and not `tracing` alone: `errlog_sev_printf` reaches the
/// console whatever the log configuration — including an RTEMS console whose
/// subscriber is the in-tree one — and printing it is what a C IOC does.
fn pump_thread_lost(role: &str, label: &str, what: &str) {
    crate::runtime::log::errlog_sev_vprintf(
        crate::runtime::log::ErrlogSevEnum::Major,
        format_args!(
            "{label}: the {role} thread {what}; this connection is being torn \
             down. Other connections are unaffected.\n"
        ),
    );
    debug!(label, role, what, "blocking socket pump: a thread was lost");
}

// ---------------------------------------------------------------------------
// Dial side
// ---------------------------------------------------------------------------

/// How many dial threads one [`DialPool`] may ever create.
///
/// The bound is on *creations for the life of the process*, not on threads
/// alive at an instant, because that is the resource that was being consumed:
/// every `std::thread` leaks 128 B on RTEMS permanently (its TLS key is freed
/// before the key's destructor runs), so a dial that spawns per attempt leaks
/// per attempt. A pool whose workers never retire creates at most this many,
/// ever — the leak becomes a one-off 4 × 128 B, whatever the redial cadence.
///
/// Four, not one: a worker is occupied for as long as its `connect` blocks, and
/// a SYN-blackholed peer holds one for the whole OS connect ladder long after
/// the awaiting side gave up at its own bound. The ladder that bounds a worker
/// is the *target's*, not the host's: on `armv7-rtems-eabihf` libbsd ends an
/// unanswered handshake at `TCPTV_KEEP_INIT` (`75 * hz`), measured at 75 s,
/// while a Linux host runs `tcp_syn_retries` out to ~130 s. This pool exists
/// for the RTEMS target, so 75 s is the figure its sizing is reasoned against.
/// One worker would let a single unreachable peer head-of-line-block
/// every other dial in the process; four keeps distinct in-flight dials
/// independent in normal operation. The cost is four `Small` stacks
/// (4 × 256 KiB on `armv7-rtems-eabihf`), and only if four dials were ever
/// concurrently in flight — a client that only ever dials one server at a time
/// creates exactly one worker and reuses it forever.
///
/// Past the bound, dials queue. That is not a failure mode that needs its own
/// handling: a queued request is still under the caller's own timeout, so it
/// fails at that deadline exactly as an in-flight one would, and a worker that
/// later reaches a request whose caller has gone opens no socket at all.
pub const MAX_DIAL_WORKERS: usize = MAX_OFFLOAD_WORKERS;

/// A bounded, permanent set of threads that own this role's blocking TCP
/// dials.
///
/// # Why the dial needs a thread at all
///
/// The connect is a blocking syscall and every caller is a task. On the exec
/// backend a task runs on a cooperative callback-band worker shared with every
/// other future on its band, so connecting inline parks the band for the whole
/// attempt — measured exactly there (gdb all-thread dump, host-linux
/// `realtime-pva-ioc`): one unanswering name server starved every future on Medium
/// for ~40 s per attempt. So the connect goes to a thread and the caller parks
/// on a oneshot instead.
///
/// # Why the threads are permanent
///
/// The obvious shape — one transient thread per dial — is unbounded in thread
/// *creations*, and creations are what cost on RTEMS (see [`MAX_DIAL_WORKERS`]).
/// A search engine whose name server is down redials roughly every 10 s for as
/// long as the IOC runs, so "transient, one per attempt" is a leak with no
/// ceiling. Making the workers permanent and reusing them removes the family
/// rather than capping it: after the first dial of each concurrency level there
/// is nothing left to create.
///
/// # What a worker owes the socket it opens
///
/// A worker is the **single finalizer** for every socket it opens. If the
/// caller gave up (timed out, or its future was dropped) the oneshot send fails
/// and the returned `TcpStream` is dropped right there, closing the fresh
/// socket. A worker that reaches a request whose caller is already gone skips
/// the connect entirely, so a backlog built up behind a blackholed peer costs
/// no sockets at all.
///
/// # Where the timeout is *not*
///
/// The worker issues a plain blocking [`TcpStream::connect`] — the CA client's
/// proven on-target dial, C parity with `tcpiiu.cpp`'s blocking `::connect()`,
/// and a thread that owns its blocking needs no poll machinery. The
/// application-level bound belongs to the awaiting side, which holds the
/// [`oneshot::Receiver`] this returns and is free to wrap it in
/// `runtime::task::timeout`. Do not add a bound here: the two are deliberately
/// split, and collapsing them puts the application deadline back inside a
/// syscall that cannot honour it.
pub struct DialPool {
    /// The threads. Its queue is what makes the bound exact (see
    /// [`OffloadPool`]); a dial is one job on it. The priority is the band
    /// of the pumps the dials precede, so the pool is per-role, not global.
    /// Keep the name short — RTEMS truncates thread names at 16 bytes.
    pool: OffloadPool,
}

impl DialPool {
    /// Declare a role's dial pool. `const` so it can be a `static`: a pool is
    /// per-role and lives as long as the process, so a caller needs no `Arc`
    /// and no lazy initialiser.
    pub const fn new(name_prefix: &'static str, priority: ThreadPriority) -> Self {
        Self {
            pool: OffloadPool::new(name_prefix, priority),
        }
    }

    /// Threads this pool has created — never more than [`MAX_DIAL_WORKERS`].
    ///
    /// The bound made observable: this is the number the per-attempt shape grew
    /// without limit.
    pub fn worker_count(&self) -> usize {
        self.pool.worker_count()
    }

    /// Requests waiting for a worker, and workers currently inside a dial.
    ///
    /// The other half of the bound: `worker_count()` alone cannot distinguish
    /// "four workers, nothing queued" from "four workers, every one pinned and
    /// a fifth dial waiting" — which is the state
    /// [`MAX_DIAL_WORKERS`] exists to produce and the
    /// only state in which the queueing it documents is observable.
    pub fn queue_depth(&self) -> (usize, usize) {
        self.pool.queue_depth()
    }

    /// Submit a dial. The returned receiver resolves with whatever the worker's
    /// [`tcp_connect_blocking`](crate::runtime::socket::tcp_connect_blocking)
    /// returned.
    ///
    /// The error is a thread-creation failure, and only that: it is returned
    /// *before* the request is queued, so a caller that sees it knows no dial is
    /// pending on its behalf.
    pub fn dial(
        &'static self,
        target: SocketAddr,
    ) -> io::Result<oneshot::Receiver<Result<TcpStream, crate::runtime::socket::ConnectError>>>
    {
        let (reply, rx) = oneshot::channel();
        self.pool.submit(Box::new(move |release| {
            // The caller gave up while this request sat in the queue. Opening a
            // socket nobody can receive would only make this worker its
            // finalizer for no reason.
            let dialed =
                (!reply.is_closed()).then(|| crate::runtime::socket::tcp_connect_blocking(target));
            release();
            if let Some(dialed) = dialed {
                // Single finalizer: a failed send drops the `TcpStream` here,
                // which closes the socket this worker opened.
                let _ = reply.send(dialed);
            }
        }))?;
        Ok(rx)
    }
}

// ---------------------------------------------------------------------------
// Reader side
// ---------------------------------------------------------------------------

/// `AsyncRead` over a channel of byte chunks — the blocking stand-in for a
/// socket read half.
///
/// **Cancel-safety** is the whole point of the `cur`/`pos` pair and is why this
/// type exists at all rather than a channel being read inline. A frame reader
/// used directly as a `select!` arm survives losing that race because its
/// accumulated bytes live *outside* it. This adapter has the same property: a
/// chunk leaves the channel only when `poll_recv` returns `Ready`, and a
/// partially-copied chunk stays in `cur`/`pos` across as many dropped
/// `poll_read` futures as the caller likes. A lost race consumes nothing.
pub struct ChannelReader {
    rx: mpsc::Receiver<Vec<u8>>,
    /// The chunk currently being handed out, and how much of it has gone.
    cur: Vec<u8>,
    pos: usize,
}

impl ChannelReader {
    /// Build an adapter over an existing chunk channel.
    ///
    /// Public because a caller may want the adapter without a socket behind it
    /// — a test double, or a byte source that is not a `TcpStream`. The paired
    /// [`spawn_reader_pump`] is what a socket-backed caller wants.
    pub fn new(rx: mpsc::Receiver<Vec<u8>>) -> Self {
        Self {
            rx,
            cur: Vec::new(),
            pos: 0,
        }
    }
}

impl tokio::io::AsyncRead for ChannelReader {
    fn poll_read(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &mut ReadBuf<'_>,
    ) -> Poll<io::Result<()>> {
        // No room offered: report "nothing filled" without taking anything out
        // of the channel. Consuming here would be the one way this adapter
        // could lose bytes.
        if buf.remaining() == 0 {
            return Poll::Ready(Ok(()));
        }
        let me = &mut *self;
        turn::poll(cx, |cx| {
            loop {
                if me.pos < me.cur.len() {
                    let n = (me.cur.len() - me.pos).min(buf.remaining());
                    buf.put_slice(&me.cur[me.pos..me.pos + n]);
                    me.pos += n;
                    if me.pos == me.cur.len() {
                        me.cur.clear();
                        me.pos = 0;
                    }
                    return Poll::Ready(Ok(()));
                }
                match me.rx.poll_recv(cx) {
                    Poll::Ready(Some(chunk)) => {
                        // An empty chunk is not an EOF marker; skip it rather than
                        // letting it read as one.
                        if chunk.is_empty() {
                            continue;
                        }
                        me.cur = chunk;
                        me.pos = 0;
                    }
                    // Every sender gone = the reader thread ended (EOF, read error,
                    // or RCVTIMEO). Zero bytes filled is what a frame reader turns
                    // into its own peer-closed error — the existing hosted EOF
                    // path, unchanged.
                    Poll::Ready(None) => return Poll::Ready(Ok(())),
                    Poll::Pending => return Poll::Pending,
                }
            }
        })
    }
}

/// Read loop. Ends on EOF, read error, or a read that outlives `read_timeout`;
/// dropping `tx` on the way out is the EOF signal to the adapter.
///
/// The wait is [`wait_readable`], not the socket's own `SO_RCVTIMEO`, because
/// the descriptor is non-blocking — see [`own_blocking_mode`] for why it has to
/// be. `read_timeout` is the same value the option carried, applied per read
/// exactly as the option applied it, so a connection ends on a silent peer at
/// the same point it did before.
///
/// A server hands this pump its socket before any frame is written to it, and
/// off unix a wait also ends with nothing to read, so there the mode is taken
/// here.
fn reader_pump(
    sock: Arc<TcpStream>,
    tx: mpsc::Sender<Vec<u8>>,
    chunk_size: usize,
    label: String,
    read_timeout: Option<Duration>,
) {
    // `impl Read for &TcpStream`: one shared descriptor, no `try_clone`.
    let mut sock = &*sock;
    #[cfg(not(unix))]
    if let Err(e) = own_blocking_mode(sock) {
        debug!(label, error = %e, "blocking reader: no non-blocking mode");
        return;
    }
    let mut chunk = vec![0u8; chunk_size];
    // One deadline per read, held across the empty returns below, so a wait
    // that re-arms after one re-arms the bound that is left, not a fresh one.
    let mut deadline = read_timeout.map(deadline_from_now);
    loop {
        #[cfg(not(unix))]
        let round = Instant::now();
        match wait_readable(sock, deadline) {
            Ok(true) => {}
            Ok(false) => {
                debug!(label, "blocking reader: receive timeout, ending connection");
                break;
            }
            Err(e) => {
                debug!(label, error = %e, "blocking reader: wait failed");
                break;
            }
        }
        let n = match sock.read(&mut chunk) {
            Ok(0) => break,
            Ok(n) => n,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            // Readiness that yielded nothing: back to the wait, which owns the
            // bound. Not so a `TimedOut`: that is the connection's end.
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                #[cfg(not(unix))]
                pace_refusal(round);
                continue;
            }
            Err(e) => {
                debug!(label, error = %e, "blocking reader: read failed");
                break;
            }
        };
        deadline = read_timeout.map(deadline_from_now);
        // The house sync-over-async primitive: parks this thread (no runtime
        // entered) or hands the worker off (hosted). NOT `blocking_send`.
        if !matches!(block_on_sync(tx.send(chunk[..n].to_vec())), Ok(Ok(()))) {
            break;
        }
    }
}

/// The spawned reader pump, woken and joined on **every** exit path.
///
/// # Invariant
///
/// MUST: once the reader pump has been spawned, it is woken and joined before
/// its owner returns — clean return, `?`, or a panic unwinding out of the
/// caller.
///
/// # The defect this closes
///
/// A writer-spawn failure used to `?` out with the reader already running,
/// leaving it parked in `read` behind an `SO_RCVTIMEO` that a PVA `op_timeout`
/// makes effectively infinite (~64,000 s by default), holding its socket and
/// its descriptor for the life of the IOC. The connection slot was returned
/// correctly, which is exactly what made the leak invisible: the connection
/// count looked healthy while descriptors drained away.
///
/// Owning the handle in a guard, rather than calling cleanup on the error
/// branch, is what makes the leak unexpressible: there is no way to have
/// spawned the reader without also holding the value that joins it. The same
/// applies to the panic path, which no error-branch cleanup could have covered.
pub struct ReaderPumpGuard {
    /// The same descriptor the pump reads from. Owning an `Arc` rather than
    /// borrowing is load-bearing: waking a pump that has already ended must be
    /// a no-op on a still-open fd, never a `shutdown` of an fd number the OS
    /// has since handed to someone else.
    sock: Arc<TcpStream>,
    label: String,
    /// The pooled job running `reader_pump`. Joining it returns the worker to
    /// its pool; the worker itself is not retired, only the job.
    job: Option<Job>,
}

impl Drop for ReaderPumpGuard {
    fn drop(&mut self) {
        // The pump's `read` is parked behind an effectively-infinite timeout,
        // so the socket has to be shut to return it. `ENOTCONN` when the peer
        // has already gone: there was nothing to wake, which is not a failure
        // of anything.
        let _ = self.sock.shutdown(Shutdown::Both);
        join_pump(&mut self.job, "reader", &self.label);
    }
}

/// Drive `sock`'s read half on a pooled `worker`, yielding the `AsyncRead`
/// half of the seam and the guard that retires the job.
///
/// Infallible: the thread already exists — it is the leased `worker` — so there
/// is no creation to fail. Admission failure now lives in
/// [`WorkerPool::acquire`], which is where it belongs.
///
/// `queue_depth` is the chunk channel's depth. **One** is the faithful choice
/// for a demand-driven frame reader — one read per poll, each frame dispatched
/// fully before the next read — because it reproduces that with at most one
/// chunk of read-ahead, which the kernel receive buffer already provides. A
/// larger depth lets a fast peer queue chunks while a slow consumer blocks: a
/// behaviour change, not an optimisation.
pub fn spawn_reader_pump(
    worker: Worker,
    sock: Arc<TcpStream>,
    label: &str,
    chunk_size: usize,
    queue_depth: usize,
) -> (ChannelReader, ReaderPumpGuard) {
    // What the caller configured, read back rather than passed in, so this
    // signature is unchanged: the socket already carries the read bound, and
    // `SO_RCVTIMEO` stops being the mechanism that applies it without ceasing
    // to be where the value lives. `None` — never set, or a target whose
    // getter declines — polls with no deadline, which is what a socket with no
    // `SO_RCVTIMEO` did before.
    let read_timeout = sock_read_timeout(&sock);
    spawn_reader_pump_with_timeout(worker, sock, label, chunk_size, queue_depth, read_timeout)
}

fn sock_read_timeout(sock: &TcpStream) -> Option<Duration> {
    sock.read_timeout().ok().flatten()
}

fn spawn_reader_pump_with_timeout(
    worker: Worker,
    sock: Arc<TcpStream>,
    label: &str,
    chunk_size: usize,
    queue_depth: usize,
    read_timeout: Option<Duration>,
) -> (ChannelReader, ReaderPumpGuard) {
    let (tx, rx) = mpsc::channel::<Vec<u8>>(queue_depth);
    let pump_sock = sock.clone();
    let pump_label = label.to_string();
    let job = worker.run(move || reader_pump(pump_sock, tx, chunk_size, pump_label, read_timeout));
    (
        ChannelReader::new(rx),
        ReaderPumpGuard {
            sock,
            label: label.to_string(),
            job: Some(job),
        },
    )
}

// ---------------------------------------------------------------------------
// Writer side
// ---------------------------------------------------------------------------

/// Wake slot for a `poll_write` that found the frame channel full. The writer
/// pump wakes it after each frame it takes, which is the moment room appears.
#[derive(Default)]
struct WriteRoom {
    waker: Mutex<Option<Waker>>,
}

impl WriteRoom {
    fn park(&self, cx: &Context<'_>) {
        *self.waker.lock().expect("write-room waker poisoned") = Some(cx.waker().clone());
    }

    fn wake(&self) {
        let waker = self.waker.lock().expect("write-room waker poisoned").take();
        if let Some(w) = waker {
            w.wake();
        }
    }
}

/// `AsyncWrite` over a channel of frames — the blocking stand-in for a socket
/// write half. A frame of the channel is what one write took, at most
/// `WRITE_PIECE` bytes.
///
/// Holds a [`mpsc::WeakSender`], never a strong one, and that is load-bearing
/// rather than tidiness. This adapter is typically owned by a task that is
/// *aborted*, not joined, when the connection ends, so the moment its last
/// strong sender drops is not a moment the owner controls. With only a weak
/// handle here, the `FrameGate`'s sender is the sole thing keeping the
/// channel open, and [`WriterPumpGuard`] ends the pump deterministically
/// instead of whenever the runtime gets round to reaping an aborted task.
pub struct ChannelWriter {
    tx: mpsc::WeakSender<Vec<u8>>,
    gate: Arc<FrameGate>,
    room: Arc<WriteRoom>,
    stall: SendStallOwner,
    end: PumpEnd,
}

/// How far a connection's sending side has got, for the pump, its writer and
/// its guard. Whoever ends it closes the socket, and nobody else does.
struct FrameGate(Mutex<GateState>);

enum GateState {
    /// In use, with the frame channel's only strong sender.
    Open(mpsc::Sender<Vec<u8>>),
    /// No more frames: the pump writes those it was given.
    Draining,
    Ended,
}

impl FrameGate {
    fn new(frames: mpsc::Sender<Vec<u8>>) -> Arc<Self> {
        Arc::new(Self(Mutex::new(GateState::Open(frames))))
    }

    fn drain(&self) {
        let mut state = self.0.lock().expect("frame gate poisoned");
        match std::mem::replace(&mut *state, GateState::Draining) {
            GateState::Open(frames) => {
                // Dropping it wakes the pump, which then takes this lock.
                drop(state);
                drop(frames);
            }
            later => *state = later,
        }
    }

    /// What this ended: [`GateState::Ended`] if another did before.
    fn end(&self) -> GateState {
        std::mem::replace(
            &mut *self.0.lock().expect("frame gate poisoned"),
            GateState::Ended,
        )
    }
}

/// What a [`ChannelWriter`] knows of how its pump ended.
enum PumpEnd {
    /// Nothing yet. A pump that is lost drops its sender, so this resolves
    /// whatever becomes of the thread.
    Awaited(oneshot::Receiver<io::Result<()>>),
    Sent,
    Failed,
}

impl ChannelWriter {
    /// What its pump was told about a peer that stopped draining, so the
    /// protocol above learns from the pump whether it must time its own
    /// writes, rather than being told it a second time.
    pub fn stall_owner(&self) -> SendStallOwner {
        self.stall
    }
}

/// The most bytes one write hands the pump. A writer counts its frames as
/// sent once they are taken here, so what the pump and its queue hold is
/// memory nobody accounts for: it is bounded in bytes, not in frames of
/// whatever size.
const WRITE_PIECE: usize = 256 * 1024;

fn write_closed() -> io::Error {
    io::Error::new(
        io::ErrorKind::BrokenPipe,
        "the writer pump thread has ended",
    )
}

impl tokio::io::AsyncWrite for ChannelWriter {
    fn poll_write(
        self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &[u8],
    ) -> Poll<io::Result<usize>> {
        if buf.is_empty() {
            return Poll::Ready(Ok(0));
        }
        let Some(tx) = self.tx.upgrade() else {
            return Poll::Ready(Err(write_closed()));
        };
        turn::poll(cx, |cx| {
            // Register interest BEFORE trying, so a take that happens between
            // the try and the return cannot be missed: either `try_reserve`
            // sees the room that take created, or the take's `wake()` finds
            // this waker.
            self.room.park(cx);
            match tx.try_reserve() {
                Ok(room) => {
                    // Equal pieces: a last one of a few bytes would cost a
                    // whole hand-over to the pump.
                    let taken = buf.len().div_ceil(buf.len().div_ceil(WRITE_PIECE));
                    Poll::Ready(match room.send(buf[..taken].to_vec()) {
                        Ok(()) => Ok(taken),
                        Err(_) => Err(write_closed()),
                    })
                }
                Err(mpsc::error::TrySendError::Full(())) => Poll::Pending,
                Err(mpsc::error::TrySendError::Closed(())) => Poll::Ready(Err(write_closed())),
            }
        })
        // `tx` drops here. Nothing in this adapter holds a strong sender across
        // a suspension, which is what makes the gate's decisive.
    }

    /// Frames are flushed by the writer pump as it takes them; there is no
    /// buffer here to push.
    fn poll_flush(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<io::Result<()>> {
        Poll::Ready(Ok(()))
    }

    /// `Ok` once the pump has written every queued frame and closed our half of
    /// the socket. The peer may still send, and [`ReaderPumpGuard`] ends the
    /// socket.
    ///
    /// Bounded by the pump's `send_timeout` for each queued piece, whoever the
    /// [`SendStallOwner`]; a piece that misses it, or a pump that is lost, is
    /// an `Err`.
    fn poll_shutdown(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<io::Result<()>> {
        let this = self.get_mut();
        let ended = match &mut this.end {
            PumpEnd::Awaited(end) => {
                this.gate.drain();
                std::task::ready!(Pin::new(end).poll(cx)).unwrap_or_else(|_| Err(write_closed()))
            }
            PumpEnd::Sent => Ok(()),
            PumpEnd::Failed => Err(write_closed()),
        };
        this.end = match ended {
            Ok(()) => PumpEnd::Sent,
            Err(_) => PumpEnd::Failed,
        };
        Poll::Ready(ended)
    }
}

/// `POLLOUT` and `MSG_DONTWAIT` for this target.
///
/// Deliberately not `libc::POLLOUT` / `libc::MSG_DONTWAIT` — but by choice,
/// not because a bare name fails to resolve. It once did: `unix/newlib/arm`
/// and `unix/newlib/rtems` defined 16 of these names with **different
/// values** — `POLLOUT` `0x10` against `0x0004`, `MSG_DONTWAIT` `4` against
/// `0x80` — and that glob-versus-glob collision made naming them through
/// `libc` an ambiguity error on `armv7-rtems-eabihf`. The pinned `libc` fork
/// (`Cargo.lock:2076-2078`) closed it in `6f64e70d`, "newlib: gate the arm
/// prelude import on not(rtems)", so each name now has exactly one definition
/// there and a bare `libc::POLLOUT` both compiles and carries the right
/// value — `asyn-rs`'s serial driver names `libc::POLLIN`/`POLLOUT` directly
/// and is inside the RTEMS gate's build. Nobody needs to re-derive that.
///
/// What survives is the half of the reason that never depended on the
/// collision, and it is the better half: RTEMS's stack is libbsd, so the
/// FreeBSD values are the true ones (`sys/poll.h`, `sys/socket.h`), and these
/// constants are pinned to the target's own headers rather than inherited
/// from whichever module the glob happened to win. [`FIONREAD_REQUEST`] above
/// is stated for that same reason — except that one is still *required*,
/// because `FIONREAD` is defined in neither newlib module.
///
/// Every other Unix — the hosted hosts — takes `libc`'s.
#[cfg(target_os = "rtems")]
const POLLOUT_EVENT: libc::c_short = 0x0004;
#[cfg(target_os = "rtems")]
const POLLIN_EVENT: libc::c_short = 0x0001;
#[cfg(target_os = "rtems")]
const SEND_DONTWAIT: libc::c_int = 0x0080;
#[cfg(all(unix, not(target_os = "rtems")))]
const POLLOUT_EVENT: libc::c_short = libc::POLLOUT;
#[cfg(all(unix, not(target_os = "rtems")))]
const POLLIN_EVENT: libc::c_short = libc::POLLIN;
#[cfg(all(unix, not(target_os = "rtems")))]
const SEND_DONTWAIT: libc::c_int = libc::MSG_DONTWAIT;

/// Put `sock` in non-blocking mode, so that no syscall this module issues on it
/// can park regardless of which flags and options the target honours.
///
/// This module owns the descriptor's blocking mode; that ownership is what the
/// bound is made of. Both directions are gated by a `poll` against the caller's
/// own deadline ([`wait_readable`], [`wait_writable`]), so the mode is not a
/// performance choice but the thing that makes "the syscall returns" true by
/// construction instead of true wherever `MSG_DONTWAIT` or `SO_SNDTIMEO`
/// happens to be implemented.
///
/// C reaches the same place the same way: `setNonBlock(fd, 1)` at connect under
/// `USE_POLL` (`drvAsynIPPort.c:536`), with a poll on reads as well as writes.
///
/// Windows needs it to know what a failed call moved: a `send` that
/// `SO_SNDTIMEO` ends may have taken its bytes and a `recv` that `SO_RCVTIMEO`
/// ends may have lost some (Microsoft calls the socket indeterminate after
/// either); a refused call has moved none.
fn own_blocking_mode(sock: &TcpStream) -> io::Result<()> {
    sock.set_nonblocking(true)
}

/// Wait until `sock` has a byte to read or has hit EOF, or `deadline` passes.
/// `Ok(true)` = readable, `Ok(false)` = the deadline passed with it still empty.
/// `None` waits with no deadline, which is what an unconfigured socket did
/// before.
///
/// The read-side twin of [`wait_writable`], and it exists for the same reason:
/// with the descriptor non-blocking, a `read` cannot park, so the bound has to
/// come from here. It replaces `SO_RCVTIMEO` as the *mechanism* while keeping
/// it as the *value* — callers still say how long a read may take.
///
/// `POLLHUP` also returns `Ok(true)`: the read that follows returns 0 and the
/// pump ends on its existing EOF path, which is how a `shutdown` still wakes a
/// waiting reader now that no `read` is parked for it to interrupt.
#[cfg(unix)]
fn wait_readable(sock: &TcpStream, deadline: Option<Instant>) -> io::Result<bool> {
    poll_until(deadline, |ms| poll_once(sock, POLLIN_EVENT, ms))
}

/// One `poll` of `sock` for `events`: `Ok(true)` ready, `Ok(false)` the
/// interval ran out with nothing ready.
#[cfg(unix)]
fn poll_once(sock: &TcpStream, events: libc::c_short, ms: libc::c_int) -> io::Result<bool> {
    use std::os::fd::AsRawFd;

    let mut fds = libc::pollfd {
        fd: sock.as_raw_fd(),
        events,
        revents: 0,
    };
    // SAFETY: one initialised `pollfd` whose `fd` is this borrowed socket's
    // and stays open for the call; `poll` reads `fd`/`events` and writes
    // only `revents`.
    match unsafe { libc::poll(&mut fds, 1, ms) } {
        rc if rc < 0 => Err(io::Error::last_os_error()),
        rc => Ok(rc > 0),
    }
}

/// The deadline loop both unix waits share; `None` waits with no deadline.
/// Only the clock ends the wait: an empty `poll` loops back as `EINTR` does,
/// since its interval is clamped to `c_int` milliseconds (24.8 days), and the
/// interval is rounded up so a fractional remainder sleeps to the deadline
/// rather than short of it.
#[cfg(unix)]
fn poll_until(
    deadline: Option<Instant>,
    mut poll: impl FnMut(libc::c_int) -> io::Result<bool>,
) -> io::Result<bool> {
    loop {
        let ms = match deadline {
            Some(d) => {
                let remaining = d.saturating_duration_since(Instant::now());
                if remaining.is_zero() {
                    return Ok(false);
                }
                remaining
                    .as_nanos()
                    .div_ceil(1_000_000)
                    .min(libc::c_int::MAX as u128) as libc::c_int
            }
            None => -1,
        };
        match poll(ms) {
            Ok(true) => return Ok(true),
            Ok(false) => {}
            Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
    }
}

/// The longest a non-Unix pump waits before it tries its call again.
///
/// Windows does not return a `recv` parked on a socket that another thread has
/// since shut down (measured, PR #56 CI 2026-07-24: one outlived shutdown by
/// the full 120 s test bound), and whether `WSAPoll` returns for it is not
/// documented. So each wait ends within this, and the call after it reports the
/// shutdown (`WSAESHUTDOWN`) or is refused and waits again: the wake a unix
/// `POLLHUP` delivers at once arrives here within one period.
#[cfg(not(unix))]
const WAKE_POLL_PERIOD: Duration = Duration::from_millis(100);

/// End a `round` of wait and refused call off unix, not sooner than a tenth of
/// [`WAKE_POLL_PERIOD`] after its start. `WSAPoll` answers at once for as long
/// as the peer has closed its half, room to send or not, so the wait alone does
/// not keep the writer of a full socket from spinning.
#[cfg(not(unix))]
fn pace_refusal(round: Instant) {
    std::thread::sleep((WAKE_POLL_PERIOD / 10).saturating_sub(round.elapsed()));
}

/// Both waits off unix: `Ok(true)` when `sock` is ready or [`WAKE_POLL_PERIOD`]
/// is over, for the non-blocking call that follows tells the two apart.
#[cfg(not(unix))]
fn wait_or_period(
    sock: &TcpStream,
    want: Readiness,
    deadline: Option<Instant>,
) -> io::Result<bool> {
    let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
    if left.is_some_and(|left| left.is_zero()) {
        return Ok(false);
    }
    let period = left.map_or(WAKE_POLL_PERIOD, |left| left.min(WAKE_POLL_PERIOD));
    poll_ready(sock, want, Some(period))?;
    Ok(true)
}

#[cfg(not(unix))]
fn wait_readable(sock: &TcpStream, deadline: Option<Instant>) -> io::Result<bool> {
    wait_or_period(sock, Readiness::Readable, deadline)
}

/// Wait until `sock` will accept at least one byte, or `deadline` passes.
/// `Ok(true)` = writable, `Ok(false)` = the deadline passed with it still full.
///
/// Half of what makes [`write_frame_deadline`]'s bound hold by construction:
/// the wait belongs to this module, so no socket option is load-bearing and a
/// target that implements none of them is bounded exactly as one that
/// implements them all. `POLLERR`/`POLLHUP` also return `Ok(true)`, so the send
/// that follows reports the real errno instead of this function inventing one.
#[cfg(unix)]
fn wait_writable(sock: &TcpStream, deadline: Instant) -> io::Result<bool> {
    poll_until(Some(deadline), |ms| poll_once(sock, POLLOUT_EVENT, ms))
}

/// Hand as much of `buf` to the socket as it will take **without parking**,
/// however many bytes that is.
///
/// The other half of the bound, and the half that is easy to get wrong: a
/// blocking `write` on a stream socket does not return a short count when the
/// send buffer fills, it waits until the *whole* buffer is queued
/// (`tcp_sendmsg` parks in `sk_stream_wait_memory`). So waiting for `POLLOUT`
/// first is not enough on its own — the very next `write` re-enters the same
/// unbounded wait one byte later. The socket is non-blocking for as long as it
/// is live ([`own_blocking_mode`]), so the send takes what there is room for and
/// returns; `MSG_DONTWAIT` rides on top as the per-call form of the same ask.
///
/// That mode is on the file description the reader pump shares (see the module
/// docs on why it is shared and not `dup`ed), which is what [`wait_readable`]
/// exists for: the reader polls before reading rather than parking in `read`,
/// so sharing the description with a non-blocking writer costs it nothing.
///
/// A full buffer surfaces as `EAGAIN`/`WouldBlock`, which returns the caller to
/// [`wait_writable`] and therefore to the deadline.
///
/// `SIGPIPE` needs no flag here: Rust's startup sets it to `SIG_IGN` on every
/// Unix target, so a send to a closed peer returns `EPIPE`.
///
/// # The flag is the fast path, not the guarantee
///
/// It cannot be the guarantee, because a target may ignore it. XNU's `sosend`
/// decides whether to sleep from `so_state & SS_NBIO` and its own internal
/// `MSG_NBIO`, and `MSG_DONTWAIT` reaches it only as the sockbuf-lock wait
/// hint, so on Darwin the send parked and the deadline was left riding on
/// whatever `SO_SNDTIMEO` the caller had armed — measured, macOS CI
/// 2026-07-27. What makes the send return on every target is
/// [`own_blocking_mode`]. The flag stays because where it *is* honoured it
/// saves the loop a `poll` on the common path where the socket has room.
#[cfg(unix)]
fn write_some(sock: &TcpStream, buf: &[u8]) -> io::Result<usize> {
    use std::os::fd::AsRawFd;

    // SAFETY: `buf` is a valid initialised slice borrowed for the call, and
    // `as_raw_fd()` is this borrowed socket's open descriptor. `send` reads
    // `buf.len()` bytes from the pointer and writes nothing through it.
    let n = unsafe {
        libc::send(
            sock.as_raw_fd(),
            buf.as_ptr().cast(),
            buf.len(),
            SEND_DONTWAIT,
        )
    };
    if n < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(n as usize)
}

#[cfg(not(unix))]
fn wait_writable(sock: &TcpStream, deadline: Instant) -> io::Result<bool> {
    wait_or_period(sock, Readiness::Writable, Some(deadline))
}

#[cfg(not(unix))]
fn write_some(sock: &TcpStream, buf: &[u8]) -> io::Result<usize> {
    let mut sock = sock;
    sock.write(buf)
}

/// Write one whole frame under a **deadline**, not merely a per-syscall
/// timeout.
///
/// A hosted writer bounds `write_all(&frame)` as a unit. A per-syscall socket
/// timeout bounds each `write` instead, so a peer that accepts one byte per
/// tick never trips it and holds the pump thread indefinitely — the exact
/// stuck-peer hazard the hosted timeout exists to prevent, on a resource (an OS
/// thread) that is scarcer on RTEMS than a task is on the host.
///
/// # The deadline holds on every target, by construction
///
/// This function owns its bound end to end. It takes over the socket's blocking
/// mode (`own_blocking_mode`, crate-private) so that no syscall below it can
/// park; `wait_writable` does every wait, against `deadline`. Between them there
/// is no call in this loop that can outlast `send_timeout`, and nothing a caller
/// does or fails to do can disarm it.
///
/// Owning the mode is what makes that true rather than nearly true. `write_some`
/// passing `MSG_DONTWAIT` is not enough on its own: XNU consults `SS_NBIO` and
/// its internal `MSG_NBIO` and ignores the flag a caller sends, so on Darwin the
/// send parked and the deadline was carried by whatever `SO_SNDTIMEO` the caller
/// happened to have armed — measured, macOS CI 2026-07-27, where the case that
/// armed none outlived a 20 s wait while its armed sibling ended on time. The
/// flag stays, because where it is honoured it saves the loop a `poll`, but it
/// is no longer what the guarantee rests on.
///
/// It used to lean on the caller having set `SO_SNDTIMEO`, which was the only
/// thing that returned control to this loop. That made the bound conditional on
/// a socket option: where it was not armed, a peer that accepted the connection
/// and then stopped reading parked the pump with nothing entitled to reclaim
/// it. The wait is the caller's own now, and `SO_SNDTIMEO` is not set anywhere
/// in this module.
///
/// A partial write on expiry needs no repair: the caller ends the pump and the
/// connection is torn down, so nothing is ever written to this socket again.
pub fn write_frame_deadline(
    sock: &TcpStream,
    frame: &[u8],
    send_timeout: Duration,
) -> io::Result<()> {
    write_frame(sock, frame, send_timeout, SendStallOwner::Pump, || false)
}

/// [`write_frame_deadline`] under `stall`'s rule for `send_timeout`; `held`
/// says whether the frame channel is still open, which is all
/// [`SendStallOwner::Caller`] asks.
fn write_frame(
    sock: &TcpStream,
    frame: &[u8],
    send_timeout: Duration,
    stall: SendStallOwner,
    held: impl Fn() -> bool,
) -> io::Result<()> {
    // Here, not at the call sites, so that no caller can be the one that forgot
    // — including a caller that reached this socket without going through
    // `drive_socket_blocking`. Idempotent, so the writer pump paying for it once
    // per frame costs an `ioctl` next to the `poll` and `send` it already makes.
    own_blocking_mode(sock)?;
    write_by_deadline(sock, frame, send_timeout, stall, held)?;
    // `impl Write for &TcpStream`: rebind so `flush` has a mutable place to
    // borrow, without needing `&mut TcpStream` from the caller.
    let mut sock = sock;
    sock.flush()
}

/// What [`write_by_deadline`] writes to, and whose clock times it: a socket,
/// or a test's peer.
trait FrameSink {
    fn deadline(&self, after: Duration) -> Instant;
    fn wait_writable(&self, deadline: Instant) -> io::Result<bool>;
    fn write_some(&self, buf: &[u8]) -> io::Result<usize>;
}

impl FrameSink for TcpStream {
    fn deadline(&self, after: Duration) -> Instant {
        deadline_from_now(after)
    }

    fn wait_writable(&self, deadline: Instant) -> io::Result<bool> {
        wait_writable(self, deadline)
    }

    fn write_some(&self, buf: &[u8]) -> io::Result<usize> {
        write_some(self, buf)
    }
}

/// [`write_frame`]'s loop.
fn write_by_deadline(
    sink: &impl FrameSink,
    frame: &[u8],
    send_timeout: Duration,
    stall: SendStallOwner,
    held: impl Fn() -> bool,
) -> io::Result<()> {
    let mut deadline = sink.deadline(send_timeout);
    let mut off = 0;
    while off < frame.len() {
        #[cfg(not(unix))]
        let round = Instant::now();
        // The one gate, ahead of every syscall, so every way round the loop is
        // bounded — a stalled peer, a trickling one, and an `Interrupted`
        // storm alike.
        if !sink.wait_writable(deadline)? {
            if stall == SendStallOwner::Caller && held() {
                deadline = sink.deadline(send_timeout);
                continue;
            }
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "send deadline expired with the frame incomplete",
            ));
        }
        match sink.write_some(&frame[off..]) {
            Ok(0) => {
                return Err(io::Error::new(
                    io::ErrorKind::WriteZero,
                    "peer accepted no bytes",
                ));
            }
            Ok(n) => {
                off += n;
                if stall == SendStallOwner::PumpSinceProgress {
                    deadline = sink.deadline(send_timeout);
                }
            }
            Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
            // Refused, so nothing was taken: back round to the gate above. A
            // `TimedOut` says no such thing, and its bytes are not sent again.
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                #[cfg(not(unix))]
                pace_refusal(round);
            }
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

/// Who decides that a peer which stopped draining has ended the connection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SendStallOwner {
    /// The writer pump: a frame that misses `send_timeout` ends the
    /// connection, as the hosted writer's bounded `write_all` does.
    Pump,
    /// The writer pump, with `send_timeout` running from the last byte that
    /// left rather than from the frame's start: pvxs's bufferevent write
    /// timeout, which a peer that keeps draining does not trip however long
    /// its frame takes.
    PumpSinceProgress,
    /// The protocol above, which watches its own sends and may keep a stalled
    /// connection open while it probes (CA's `send_on_circuit`, C's
    /// `tcpSendWatchdog`). While the writer is in use the pump only re-arms
    /// `send_timeout`; in a shutdown or a [`WriterPumpGuard::drain`],
    /// `send_timeout` bounds each frame as under [`Pump`](Self::Pump).
    Caller,
}

/// Drain frames to the socket in order. Ends when the frame channel closes,
/// or on the first write error / send-deadline expiry that `stall` gives the
/// pump; `Ok` means every frame was written.
///
/// Unless its frames were to be drained and all are written, it shuts the
/// whole socket on the way out. A dead writer means the connection is over,
/// and the consumer must not wait up to a heartbeat period to find that out —
/// but the fix is the socket shutdown, not an extra `select!` arm in the
/// protocol loop: the reader pump's `read` then returns 0 and the consumer
/// unwinds down its existing EOF path, leaving the protocol module and the
/// hosted timing alone.
fn writer_pump(
    sock: &TcpStream,
    mut rx: mpsc::Receiver<Vec<u8>>,
    gate: &FrameGate,
    room: &WriteRoom,
    send_timeout: Duration,
    stall: SendStallOwner,
    label: &str,
) -> io::Result<()> {
    let drained = loop {
        let frame = match block_on_sync(rx.recv()) {
            Ok(Some(frame)) => frame,
            Ok(None) => break Ok(()),
            // This thread cannot block here at all.
            Err(e) => break Err(io::Error::other(e)),
        };
        // A slot just opened; let a parked `poll_write` retry.
        room.wake();
        // `is_closed` counts strong senders only, so [`ChannelWriter`]'s weak
        // one does not hold it open: it turns when the gate closes.
        if let Err(e) = write_frame(sock, &frame, send_timeout, stall, || !rx.is_closed()) {
            debug!(label, error = %e, "blocking writer: send failed, ending connection");
            break Err(e);
        }
    };
    // Whatever parked the producer, it must not stay parked on a dead writer:
    // woken with the receiver still there, it would find the queue full and
    // park again.
    drop(rx);
    room.wake();
    match gate.end() {
        GateState::Ended => drained,
        // Not both halves: a reply still on its way would then draw a reset,
        // and the peer would lose what it has yet to read of these frames.
        GateState::Draining if drained.is_ok() => match sock.shutdown(Shutdown::Write) {
            Err(e) if e.kind() == io::ErrorKind::NotConnected => Ok(()),
            closed => closed,
        },
        GateState::Draining | GateState::Open(_) => {
            let _ = sock.shutdown(Shutdown::Both);
            drained
        }
    }
}

/// The spawned writer pump, ended and joined on **every** exit path.
///
/// Its drop never waits for the peer: one thread may own many connections, and
/// a peer that takes nothing must not hold the others. It shuts the socket
/// both ways, so frames still queued are lost, unless the writer was shut down
/// and that has ended.
pub struct WriterPumpGuard {
    /// The same descriptor the pump writes to; see [`ReaderPumpGuard`]'s.
    sock: Arc<TcpStream>,
    gate: Arc<FrameGate>,
    label: String,
    /// The pooled job running `writer_pump`; joining it returns the worker.
    job: Option<Job>,
}

impl WriterPumpGuard {
    /// End the pump once it has written the frames it was given, and close our
    /// half of the socket. For an owner with a thread of its own: it blocks
    /// for as long as `send_timeout` allows each frame.
    pub fn drain(mut self) {
        self.gate.drain();
        join_pump(&mut self.job, "writer", &self.label);
    }
}

impl Drop for WriterPumpGuard {
    fn drop(&mut self) {
        if !matches!(self.gate.end(), GateState::Ended) {
            let _ = self.sock.shutdown(Shutdown::Both);
        }
        join_pump(&mut self.job, "writer", &self.label);
    }
}

/// Join a guard's pump. The result is the only place a panicked pump is ever
/// reported, and the connection's own error will be a bland channel-closed.
fn join_pump(job: &mut Option<Job>, half: &str, label: &str) {
    if job.take().is_some_and(|job| job.join().is_err()) {
        pump_thread_lost(half, label, "panicked");
    }
}

/// Drive `sock`'s write half on a pooled `worker`, yielding the `AsyncWrite`
/// half of the seam and the guard that retires the job. Infallible for the same
/// reason as [`spawn_reader_pump`].
///
/// `queue_depth` follows the same reasoning as [`spawn_reader_pump`]'s: a
/// producer that emits one frame at a time and waits for it gets, at depth 1,
/// the same backpressure a blocking socket write would.
///
/// `send_timeout` bounds a write as `stall` applies it.
pub fn spawn_writer_pump(
    worker: Worker,
    sock: Arc<TcpStream>,
    label: &str,
    send_timeout: Duration,
    stall: SendStallOwner,
    queue_depth: usize,
) -> (ChannelWriter, WriterPumpGuard) {
    let (tx, rx) = mpsc::channel::<Vec<u8>>(queue_depth);
    let (ended, end) = oneshot::channel();
    let room = Arc::new(WriteRoom::default());
    let weak = tx.downgrade();
    let gate = FrameGate::new(tx);
    let adapter = ChannelWriter {
        tx: weak,
        gate: gate.clone(),
        room: room.clone(),
        stall,
        end: PumpEnd::Awaited(end),
    };
    let pump_label = label.to_string();
    let pump_gate = gate.clone();
    let pump_sock = sock.clone();
    let job = worker.run(move || {
        let _ = ended.send(writer_pump(
            &pump_sock,
            rx,
            &pump_gate,
            &room,
            send_timeout,
            stall,
            &pump_label,
        ));
    });
    (
        adapter,
        WriterPumpGuard {
            sock,
            gate,
            label: label.to_string(),
            job: Some(job),
        },
    )
}

// ---------------------------------------------------------------------------
// Owning adapters: the shape a caller with no teardown thread of its own wants
// ---------------------------------------------------------------------------

/// A [`ChannelReader`] that owns its pump guard.
///
/// The server driver keeps its guards as locals because it *has* a thread that
/// outlives the protocol future and can drop them in a chosen order. A client
/// connection has no such thread: its reader and writer are tasks, and the
/// adapters are the only things the connection hands them. So for that shape
/// the guard rides *inside* the adapter, and the rule "you cannot hold the byte
/// source without holding the thing that retires its pump" holds there too.
pub struct GuardedReader {
    inner: ChannelReader,
    _guard: ReaderPumpGuard,
    /// The connection's worker-set lease, shared with [`GuardedWriter`]. The set
    /// returns to its pool only when both adapters — and both pump jobs they
    /// hold — are gone, which is exactly when the connection is over.
    _lease: Arc<SetLease>,
}

impl tokio::io::AsyncRead for GuardedReader {
    fn poll_read(
        self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &mut ReadBuf<'_>,
    ) -> Poll<io::Result<()>> {
        Pin::new(&mut self.get_mut().inner).poll_read(cx, buf)
    }
}

/// A [`ChannelWriter`] that owns its pump guard. See [`GuardedReader`].
pub struct GuardedWriter {
    inner: ChannelWriter,
    _guard: WriterPumpGuard,
    /// The other strong reference to the connection's lease; see
    /// [`GuardedReader`].
    _lease: Arc<SetLease>,
}

impl GuardedWriter {
    /// [`ChannelWriter::stall_owner`].
    pub fn stall_owner(&self) -> SendStallOwner {
        self.inner.stall_owner()
    }
}

impl tokio::io::AsyncWrite for GuardedWriter {
    fn poll_write(
        self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &[u8],
    ) -> Poll<io::Result<usize>> {
        Pin::new(&mut self.get_mut().inner).poll_write(cx, buf)
    }

    fn poll_flush(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<io::Result<()>> {
        Pin::new(&mut self.get_mut().inner).poll_flush(cx)
    }

    fn poll_shutdown(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<io::Result<()>> {
        Pin::new(&mut self.get_mut().inner).poll_shutdown(cx)
    }
}

/// Everything a caller needs to set up on a socket before its pumps start.
#[derive(Clone, Debug)]
pub struct PumpConfig {
    /// `SO_RCVTIMEO`. NOT a shutdown mechanism — a protocol's idle timeout is
    /// typically hours, so what ends a parked reader is the guard's `shutdown`.
    pub read_timeout: Duration,
    /// The bound on writing a frame, as `stall_owner` applies it; see
    /// [`write_frame_deadline`].
    pub send_timeout: Duration,
    /// Whether missing `send_timeout` ends the connection while the writer
    /// is held; see [`SendStallOwner`].
    pub stall_owner: SendStallOwner,
    /// Bytes per blocking read. [`DEFAULT_READ_CHUNK`] unless the consumer's
    /// hosted reader uses a different one.
    pub chunk_size: usize,
    /// Depth of both the chunk and the frame channel.
    pub queue_depth: usize,
}

impl Default for PumpConfig {
    fn default() -> Self {
        Self {
            read_timeout: Duration::from_secs(64_000),
            send_timeout: Duration::from_secs(30),
            stall_owner: SendStallOwner::Pump,
            chunk_size: DEFAULT_READ_CHUNK,
            queue_depth: 1,
        }
    }
}

/// Drive one already-connected socket with two blocking pumps, returning the
/// two owning adapters.
///
/// This is the whole seam for a caller that has no teardown thread: hand it a
/// connected `TcpStream`, receive an `AsyncRead` and an `AsyncWrite` that the
/// protocol code cannot tell from a split socket, with both pump threads owned
/// by the values returned.
///
/// The socket's blocking mode is taken over here (`own_blocking_mode`,
/// crate-private), and fatally: it is what makes both pumps' bounds hold by
/// construction rather than wherever a flag or option is honoured, so a target
/// that refused it would be a target this seam cannot bound, and that is worth
/// a failed dial rather than a silent park. `SO_RCVTIMEO` is still set, also
/// fatally, but only as the *value* the reader's wait uses; the wait is a poll.
/// There is no send-side counterpart: [`write_frame_deadline`] owns its own
/// bound and needs no socket option, so there is nothing here for a target that
/// implements fewer of them to switch off.
///
/// # The pool, and the two bands it carries
///
/// The two pumps come from one leased worker set of `pool`, taken atomically so
/// a circuit at capacity can never hold one pump and block for the other. Their
/// bands are the pool roster's, not this function's: at least one caller's
/// upstream C derives two — libca gives a circuit's receive thread
/// `highestPriorityLevelBelow(initializing thread)` and its send thread
/// `lowestPriorityLevelAbove(...)` (`tcpiiu.cpp:677-682`), so the sender sits
/// *above* the receiver and can always drain a queue the receiver's work is
/// filling — and a caller whose upstream uses one band for both (pvxs, one
/// reactor thread) declares the same band twice in its roster. The `Err` is now
/// admission's: [`io::ErrorKind::WouldBlock`] when the circuit pool is full,
/// otherwise a socket-option or thread-creation failure.
pub fn drive_socket_blocking(
    pool: &WorkerPool<2>,
    stream: TcpStream,
    label: &str,
    config: &PumpConfig,
) -> io::Result<(GuardedReader, GuardedWriter)> {
    let _ = stream.set_nodelay(true);
    // The mode both pumps' bounds are built on, fatal: see this function's docs.
    own_blocking_mode(&stream)?;
    // SO_RCVTIMEO, fatal: every target that runs this accepts it.
    stream.set_read_timeout(Some(config.read_timeout))?;
    // No SO_SNDTIMEO, on purpose. It was set here once, and it was the send
    // deadline's only way of regaining control — which made the deadline
    // conditional on a socket option. `write_frame_deadline` now waits for
    // writability against its own deadline, so the guarantee does not depend
    // on which socket options the target implements.

    // Borrow the circuit's two pump workers as one set, or refuse. Roster order
    // is [reader, writer], the order `acquire` returns them.
    let (lease, [reader_worker, writer_worker]) = pool.acquire()?;
    let lease = Arc::new(lease);

    // One socket, two roles: the SAME descriptor shared through an `Arc`. See
    // the module docs for why this is not `try_clone`.
    let stream = Arc::new(stream);

    // The configured value directly, not read back off the socket: this is the
    // path that knows it, and it should not depend on the target implementing
    // the `SO_RCVTIMEO` *getter* as well as the setter.
    let (reader, reader_guard) = spawn_reader_pump_with_timeout(
        reader_worker,
        stream.clone(),
        label,
        config.chunk_size,
        config.queue_depth,
        Some(config.read_timeout),
    );
    let (writer, writer_guard) = spawn_writer_pump(
        writer_worker,
        stream,
        label,
        config.send_timeout,
        config.stall_owner,
        config.queue_depth,
    );

    Ok((
        GuardedReader {
            inner: reader,
            _guard: reader_guard,
            _lease: lease.clone(),
        },
        GuardedWriter {
            inner: writer,
            _guard: writer_guard,
            _lease: lease,
        },
    ))
}

/// The role roster a circuit's [`drive_socket_blocking`] pool must be built
/// with: `[reader, writer]`, both on `Small` stacks. The two bands are the
/// caller's to choose (see [`drive_socket_blocking`]'s docs).
pub fn circuit_roster(
    reader_priority: ThreadPriority,
    writer_priority: ThreadPriority,
) -> [WorkerRole; 2] {
    [
        WorkerRole {
            suffix: "reader",
            stack: StackSizeClass::Small,
            priority: reader_priority,
        },
        WorkerRole {
            suffix: "writer",
            stack: StackSizeClass::Small,
            priority: writer_priority,
        },
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::{Cell, RefCell};
    use std::net::{TcpListener, TcpStream as StdTcpStream};
    use std::thread;
    use tokio::io::{AsyncReadExt, AsyncWrite, AsyncWriteExt};
    // The workspace's one production-slice rule. `Strip` because both guards
    // below forbid *code* from naming something, and this module's docs name
    // those things at length — explaining why they are forbidden is the point.
    use source_guard::{Comments, production};

    /// The RTEMS constraint this module exists to satisfy: it must not reach
    /// for tokio's async net/timer/spawn machinery, none of which builds for
    /// `armv7-rtems-eabihf`, and it must not suspend a future directly — every
    /// await goes through `block_on_sync`. `tokio::sync` and `tokio::io`'s
    /// traits ARE allowed and are what the two adapters are built from.
    ///
    /// Same guard the two blocking drivers carry, moved here with the code it
    /// describes. Needles are `concat!`-split so this body does not match
    /// itself under `include_str!`.
    #[test]
    fn the_blocking_io_seam_has_no_async_runtime_symbols() {
        let prod = production(include_str!("blocking_io.rs"), Comments::Strip);
        // Fail closed: if the seam is no longer in the slice, the slice is
        // wrong and every assertion below would pass vacuously.
        assert!(
            prod.contains("fn drive_socket_blocking"),
            "production slice no longer covers the seam"
        );
        let forbidden = [
            concat!("tokio", "::net"),
            concat!("tokio", "::time"),
            concat!("tokio", "::", "spawn"),
            concat!("block", "_in_place"),
            concat!(".", "await"),
        ];
        for token in forbidden {
            assert_eq!(
                prod.matches(token).count(),
                0,
                "the blocking I/O seam must not reference `{token}`: it has no async \
                 net/timer/spawn on RTEMS, and every await goes through `block_on_sync`"
            );
        }
    }

    /// The no-fd-dup rule, as a source-text guard rather than a comment.
    ///
    /// `try_clone` compiles everywhere and fails `ENXIO` on RTEMS only, so a
    /// reviewer who has not read the module docs has no local signal that it is
    /// wrong. This gives them one.
    #[test]
    fn the_seam_never_duplicates_a_descriptor() {
        let prod = production(include_str!("blocking_io.rs"), Comments::Strip);
        assert!(
            prod.contains("fn drive_socket_blocking"),
            "production slice no longer covers the seam"
        );
        for token in [concat!("try", "_clone"), concat!("F_DUP", "FD")] {
            assert_eq!(
                prod.matches(token).count(),
                0,
                "`{token}` is back in the blocking I/O seam: on RTEMS 6 every fd \
                 duplication of a socket fails ENXIO. The read and write roles come \
                 from one descriptor shared through an `Arc`."
            );
        }
    }

    // ── adapter: cancel-safety ──────────────────────────────────────────

    /// Losing a `select!` race must consume nothing. A frame reader is used
    /// directly as a `select!` arm, so if this adapter dropped bytes on a lost
    /// race the failure would be silent and intermittent — a truncated frame
    /// long after the fact.
    ///
    /// Both boundaries of "what was in flight when the race was lost":
    ///
    /// * **mid-chunk** — part of a chunk has been handed out and the rest is
    ///   parked in `cur`/`pos`;
    /// * **pending** — no chunk has arrived at all, so the poll registered a
    ///   waker and returned `Pending`.
    #[epics_macros_rs::epics_test]
    async fn channel_reader_loses_no_bytes_when_a_select_race_is_lost() {
        let (tx, rx) = mpsc::channel::<Vec<u8>>(1);
        let mut reader = ChannelReader::new(rx);

        // Boundary 1: a partially-consumed chunk survives.
        tx.send(b"ABCDEFGH".to_vec()).await.expect("chunk queued");
        let mut small = [0u8; 3];
        let n = reader.read(&mut small).await.expect("first read");
        assert_eq!(&small[..n], b"ABC");
        for _ in 0..4 {
            let mut buf = [0u8; 8];
            tokio::select! {
                biased;
                // This arm always wins, so the read future below is created and
                // dropped without ever completing.
                _ = std::future::ready(()) => {}
                _ = reader.read(&mut buf) => unreachable!("the ready arm wins under `biased`"),
            }
        }
        let mut rest = [0u8; 8];
        let n = reader.read(&mut rest).await.expect("read after lost races");
        assert_eq!(
            &rest[..n],
            b"DEFGH",
            "a lost race must not eat the parked tail of the chunk"
        );

        // Boundary 2: a poll that returned Pending consumed nothing either.
        for _ in 0..4 {
            let mut buf = [0u8; 8];
            tokio::select! {
                biased;
                _ = std::future::ready(()) => {}
                _ = reader.read(&mut buf) => unreachable!("the ready arm wins under `biased`"),
            }
        }
        tx.send(b"IJKL".to_vec())
            .await
            .expect("second chunk queued");
        let mut after = [0u8; 8];
        let n = reader
            .read(&mut after)
            .await
            .expect("read after pending races");
        assert_eq!(
            &after[..n],
            b"IJKL",
            "a chunk must not be taken out of the channel by a poll that returned Pending"
        );

        // And EOF still reads as EOF once every sender is gone.
        drop(tx);
        let mut eof = [0u8; 8];
        assert_eq!(
            reader.read(&mut eof).await.expect("eof read"),
            0,
            "all senders dropped must surface as a zero-length read"
        );
    }

    /// A zero-length `poll_read` buffer must not eat a chunk.
    #[epics_macros_rs::epics_test]
    async fn a_zero_length_read_consumes_nothing() {
        let (tx, rx) = mpsc::channel::<Vec<u8>>(1);
        let mut reader = ChannelReader::new(rx);
        tx.send(b"XY".to_vec()).await.expect("chunk queued");
        let mut none = [0u8; 0];
        assert_eq!(reader.read(&mut none).await.expect("empty read"), 0);
        let mut buf = [0u8; 8];
        let n = reader.read(&mut buf).await.expect("real read");
        assert_eq!(&buf[..n], b"XY", "the chunk survived a zero-length read");
    }

    // ── adapter: the weak sender ────────────────────────────────────────

    /// The adapter must not be what keeps the frame channel open, or a pump
    /// would outlive the guard that is supposed to end it.
    #[epics_macros_rs::epics_test]
    async fn channel_writer_does_not_keep_the_frame_channel_open() {
        let (tx, mut rx) = mpsc::channel::<Vec<u8>>(1);
        let mut writer = ChannelWriter {
            tx: tx.downgrade(),
            gate: FrameGate::new(tx),
            room: Arc::new(WriteRoom::default()),
            stall: SendStallOwner::Pump,
            end: PumpEnd::Awaited(oneshot::channel().1),
        };
        writer.write_all(b"frame").await.expect("queued");
        assert_eq!(rx.recv().await.as_deref(), Some(&b"frame"[..]));

        // The guard's sender goes; the adapter is still alive and holding only
        // a weak handle.
        drop(writer.gate.end());
        assert!(
            rx.recv().await.is_none(),
            "a live ChannelWriter must not keep the channel open once the only \
             strong sender is gone"
        );
        assert!(
            writer.write_all(b"after").await.is_err(),
            "writing to a closed channel must be an error, not a silent drop"
        );
    }

    #[test]
    fn an_adapter_that_is_always_ready_does_not_keep_its_worker() {
        use crate::runtime::turn::{
            UNITS,
            tests::{WORKERS, done_when_the_next_task_runs},
        };
        use std::sync::atomic::Ordering;
        const WORK: usize = 5 * UNITS as usize;

        for &worker in WORKERS {
            // One chunk, then one for each read: neither is two pieces of work.
            for chunk in [WORK, 1] {
                let (tx, rx) = mpsc::channel::<Vec<u8>>(WORK);
                for _ in 0..WORK / chunk {
                    tx.try_send(vec![7; chunk]).expect("room");
                }
                let mut reader = ChannelReader::new(rx);
                let read = done_when_the_next_task_runs(worker, |done| async move {
                    for _ in 0..WORK {
                        reader.read_exact(&mut [0]).await.expect("read");
                        done.fetch_add(1, Ordering::Relaxed);
                    }
                });
                assert_eq!(read, UNITS as usize, "reads of {chunk}, {worker:?}");
            }

            let (tx, _rx) = mpsc::channel::<Vec<u8>>(WORK);
            let mut writer = ChannelWriter {
                tx: tx.downgrade(),
                gate: FrameGate::new(tx),
                room: Arc::new(WriteRoom::default()),
                stall: SendStallOwner::Pump,
                end: PumpEnd::Awaited(oneshot::channel().1),
            };
            let written = done_when_the_next_task_runs(worker, |done| async move {
                for _ in 0..WORK {
                    writer.write_all(b"frame").await.expect("queued");
                    done.fetch_add(1, Ordering::Relaxed);
                }
            });
            assert_eq!(written, UNITS as usize, "writes, {worker:?}");
        }
    }

    // ── the deadline loop ───────────────────────────────────────────────

    fn socket_pair() -> (StdTcpStream, StdTcpStream) {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind");
        let addr = listener.local_addr().expect("addr");
        let client = StdTcpStream::connect(addr).expect("connect");
        let (server, _) = listener.accept().expect("accept");
        (client, server)
    }

    /// A [`socket_pair`] whose first end takes no byte more until the second has
    /// read the ones returned, all of which come ahead of the pump's.
    #[cfg(unix)]
    fn stalled_pair() -> ((StdTcpStream, StdTcpStream), usize) {
        let pair = socket_pair();
        let held = fact_budget::fill_until_refused(&pair.0);
        (pair, held)
    }

    /// A peer that never reads must not hold the writer pump past the deadline.
    ///
    /// unix-only: this asserts the POSIX loopback send-backpressure contract —
    /// a bounded send buffer, so a never-reading peer parks the sender.
    /// Windows grows the loopback send backlog dynamically and accepted the
    /// whole 8 MiB frame in 12 ms (measured, PR #56 CI 2026-07-24), so there
    /// is no backpressure for the deadline to trip there. The drivers that
    /// need the deadline run on `exec_backend`, which refuses Windows at
    /// compile time (`lib.rs`).
    #[cfg(unix)]
    #[test]
    fn the_deadline_loop_ends_a_trickling_peer() {
        let (client, server) = socket_pair();
        let send_timeout = Duration::from_millis(200);
        client
            .set_write_timeout(Some(send_timeout / 4))
            .expect("sndtimeo");
        // Never read from `server`, so the socket buffers fill and stay full.
        let big = vec![0u8; 8 * 1024 * 1024];
        let started = Instant::now();
        let err = write_frame_deadline(&client, &big, send_timeout)
            .expect_err("a peer that never reads must trip the deadline");
        assert_eq!(err.kind(), io::ErrorKind::TimedOut);
        assert!(
            started.elapsed() < send_timeout * 20,
            "the deadline bounded the whole frame, not each syscall: {:?}",
            started.elapsed()
        );
        drop(server);
    }

    /// The same bound, on a socket carrying **no `SO_SNDTIMEO` at all**.
    ///
    /// The two cases above cover "the option took"; this one covers "it did
    /// not", which is the only case where the deadline had nothing to regain
    /// control on.
    ///
    /// The write runs on its own thread and the assertion is on a bounded
    /// `recv`, because the failure being excluded is a park with no end: a
    /// direct call would hang the test rather than fail it.
    ///
    /// Runs on Darwin too, which is the point of it. `MSG_DONTWAIT` does not
    /// make an XNU send non-blocking, so while the flag was the only thing
    /// keeping the send out of a park this case was the one that failed there;
    /// it passes because [`own_blocking_mode`] no longer leaves the guarantee
    /// to the flag.
    #[cfg(unix)]
    #[test]
    fn the_deadline_holds_with_no_socket_send_timeout() {
        let (client, server) = socket_pair();
        // Deliberately no `set_write_timeout`. That is the whole boundary.
        let send_timeout = Duration::from_millis(200);
        // Never read from `server`, so the socket buffers fill and stay full.
        let big = vec![0u8; 8 * 1024 * 1024];
        let (tx, rx) = std::sync::mpsc::channel();
        let started = Instant::now();
        thread::spawn(move || {
            let outcome = write_frame_deadline(&client, &big, send_timeout).map_err(|e| e.kind());
            let _ = tx.send(outcome);
        });
        // Two orders of magnitude above the deadline, and still finite: what
        // this separates is "bounded" from "never".
        let outcome = rx
            .recv_timeout(send_timeout * 100)
            .expect("the frame's deadline must end the write without a socket timeout to lean on");
        assert_eq!(
            outcome.expect_err("a peer that never reads must trip the deadline"),
            io::ErrorKind::TimedOut
        );
        assert!(
            started.elapsed() < send_timeout * 20,
            "the deadline bounded the whole frame: {:?}",
            started.elapsed()
        );
        drop(server);
    }

    /// A peer that takes `chunk` bytes at the end of each wait of `pause`, for
    /// `rounds` waits and then none, on a clock only its own waits move.
    struct PacedPeer {
        now: Cell<Instant>,
        pause: Duration,
        rounds: Cell<usize>,
        chunk: usize,
        taken: RefCell<Vec<u8>>,
    }

    impl FrameSink for PacedPeer {
        fn deadline(&self, after: Duration) -> Instant {
            crate::runtime::time::deadline_after(self.now.get(), after)
        }

        fn wait_writable(&self, deadline: Instant) -> io::Result<bool> {
            let room = crate::runtime::time::deadline_after(self.now.get(), self.pause);
            let ready = self.rounds.get() > 0 && room < deadline;
            self.now.set(if ready { room } else { deadline });
            Ok(ready)
        }

        fn write_some(&self, buf: &[u8]) -> io::Result<usize> {
            self.rounds.set(self.rounds.get() - 1);
            let n = buf.len().min(self.chunk);
            self.taken.borrow_mut().extend_from_slice(&buf[..n]);
            Ok(n)
        }
    }

    /// Which peer a frame's limit ends: from the last progress, one that takes
    /// nothing for the whole of it; from the frame's start, also one that keeps
    /// taking and needs longer than it for the frame.
    #[test]
    fn a_frame_that_keeps_moving_outlasts_the_limit_only_from_the_last_progress() {
        const LIMIT: Duration = Duration::from_millis(500);
        const CHUNK: usize = 16;
        const CHUNKS: usize = 10;
        let frame: Vec<u8> = (0..(CHUNKS * CHUNK) as u8).collect();
        // The outcome, the chunks taken and the time gone.
        let write = |stall, pause, rounds| {
            let start = Instant::now();
            let peer = PacedPeer {
                now: Cell::new(start),
                pause,
                rounds: Cell::new(rounds),
                chunk: CHUNK,
                taken: RefCell::default(),
            };
            let done = write_by_deadline(&peer, &frame, LIMIT, stall, || false);
            let taken = peer.taken.into_inner();
            assert_eq!(taken, frame[..taken.len()]);
            (
                done.map_err(|e| e.kind()),
                taken.len() / CHUNK,
                peer.now.get() - start,
            )
        };
        let stalled = Err(io::ErrorKind::TimedOut);
        let pause = LIMIT * 9 / 10;

        let since_progress = SendStallOwner::PumpSinceProgress;
        assert_eq!(
            write(since_progress, pause, CHUNKS),
            (Ok(()), CHUNKS, pause * CHUNKS as u32)
        );
        assert_eq!(
            write(since_progress, pause, 3),
            (stalled, 3, pause * 3 + LIMIT)
        );
        assert_eq!(write(since_progress, LIMIT, CHUNKS), (stalled, 0, LIMIT));

        assert_eq!(
            write(SendStallOwner::Pump, pause, CHUNKS),
            (stalled, 1, LIMIT)
        );
    }

    /// A socket whose first send takes `CHUNK` bytes, whose second takes the
    /// `second` it is told to and fails with `fault`, and whose next take all.
    struct FaultySend {
        second: usize,
        fault: io::ErrorKind,
        sends: Cell<usize>,
        taken: RefCell<Vec<u8>>,
    }

    impl FaultySend {
        const CHUNK: usize = 16;
    }

    impl FrameSink for FaultySend {
        fn deadline(&self, after: Duration) -> Instant {
            deadline_from_now(after)
        }

        fn wait_writable(&self, _deadline: Instant) -> io::Result<bool> {
            Ok(true)
        }

        fn write_some(&self, buf: &[u8]) -> io::Result<usize> {
            let send = self.sends.replace(self.sends.get() + 1);
            let n = match send {
                0 => Self::CHUNK,
                1 => self.second,
                _ => buf.len(),
            };
            self.taken.borrow_mut().extend_from_slice(&buf[..n]);
            if send == 1 {
                return Err(self.fault.into());
            }
            Ok(n)
        }
    }

    /// A send the system timed out may have taken its bytes, so it ends the
    /// write; a refused one took none, and the write goes on where it was.
    #[test]
    fn only_a_refused_send_is_made_again() {
        let frame: Vec<u8> = (0..FaultySend::CHUNK as u8 * 4).collect();
        let rest = frame.len() - FaultySend::CHUNK;
        let write = |second, fault| {
            let sink = FaultySend {
                second,
                fault,
                sends: Cell::new(0),
                taken: RefCell::default(),
            };
            let done = write_by_deadline(
                &sink,
                &frame,
                fact_budget::FACT_BUDGET,
                SendStallOwner::Pump,
                || false,
            );
            (done.map_err(|e| e.kind()), sink.taken.into_inner())
        };

        let timed_out = io::ErrorKind::TimedOut;
        assert_eq!(write(rest, timed_out), (Err(timed_out), frame.clone()));
        assert_eq!(write(0, io::ErrorKind::WouldBlock), (Ok(()), frame.clone()));
    }

    /// A peer that reads only once the writer is held up gets every frame, once
    /// and in order.
    #[test]
    fn a_peer_that_reads_late_gets_every_frame_once() {
        const FRAME: usize = 64 * 1024;
        const FRAMES: u32 = 512;
        let (client, mut server) = socket_pair();
        // Small, so that the frames cannot all be buffered.
        socket2::SockRef::from(&client)
            .set_send_buffer_size(FRAME)
            .expect("sndbuf");
        socket2::SockRef::from(&server)
            .set_recv_buffer_size(FRAME)
            .expect("rcvbuf");

        let (sent, written) = std::sync::mpsc::channel();
        let writer = thread::spawn(move || {
            for nth in 0..FRAMES {
                let frame = nth.to_be_bytes().repeat(FRAME / 4);
                write_frame_deadline(&client, &frame, fact_budget::FACT_BUDGET).expect("a frame");
                let _ = sent.send(nth);
            }
        });
        // absence-window: longer than any single park of the writer, which is
        // held up when no frame of it ends in this.
        let held_up = Duration::from_secs(1);
        let mut last = None;
        while let Ok(nth) = written.recv_timeout(held_up) {
            last = Some(nth);
        }
        assert_ne!(last, Some(FRAMES - 1), "the writer was never held up");

        server
            .set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("rcvtimeo");
        let mut frame = vec![0; FRAME];
        for nth in 0..FRAMES {
            server.read_exact(&mut frame).expect("a frame");
            assert_eq!(frame, nth.to_be_bytes().repeat(FRAME / 4), "frame {nth}");
        }
        writer.join().expect("the writer");
        assert_eq!(server.read(&mut frame).expect("the end"), 0);
    }

    /// Run from the last progress, the deadline still ends a peer that stops
    /// reading.
    #[cfg(unix)]
    #[test]
    fn a_progress_deadline_ends_a_peer_that_stops_reading() {
        let (client, server) = socket_pair();
        let send_timeout = Duration::from_millis(200);
        // Never read from `server`, so the socket buffers fill and stay full.
        let big = vec![0u8; 8 * 1024 * 1024];
        let (tx, rx) = std::sync::mpsc::channel();
        thread::spawn(move || {
            let outcome = write_frame(
                &client,
                &big,
                send_timeout,
                SendStallOwner::PumpSinceProgress,
                || false,
            );
            let _ = tx.send(outcome.map_err(|e| e.kind()));
        });
        let outcome = rx
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the deadline ends the write");
        assert_eq!(
            outcome.expect_err("a peer that stopped reading trips the deadline"),
            io::ErrorKind::TimedOut
        );
        drop(server);
    }

    /// And the ordinary case still delivers.
    #[test]
    fn the_deadline_loop_delivers_a_frame_to_a_reading_peer() {
        let (client, mut server) = socket_pair();
        let send_timeout = Duration::from_secs(5);
        client
            .set_write_timeout(Some(send_timeout / 4))
            .expect("sndtimeo");
        let reader = thread::spawn(move || {
            let mut got = vec![0u8; 5];
            server.read_exact(&mut got).expect("read");
            got
        });
        write_frame_deadline(&client, b"hello", send_timeout).expect("delivered");
        assert_eq!(reader.join().expect("reader"), b"hello");
    }

    /// A wait that reports expiry does so with the clock past its deadline,
    /// also when what is left is a fraction of a millisecond above a whole one.
    #[cfg(unix)]
    #[test]
    fn a_sub_millisecond_remainder_is_waited_out() {
        let left = Duration::from_micros(1900);
        let (idle, _peer) = socket_pair();
        for _ in 0..20 {
            let deadline = deadline_from_now(left);
            assert!(
                !wait_readable(&idle, Some(deadline)).expect("wait"),
                "nothing was sent"
            );
            let now = Instant::now();
            assert!(
                now >= deadline,
                "the read wait expired {:?} early",
                deadline - now
            );
        }

        let (client, server) = socket_pair();
        // Never read from `server`; write until the send buffer refuses more.
        client.set_nonblocking(true).expect("nonblocking");
        let big = vec![0u8; 8 * 1024 * 1024];
        while (&client).write(&big).is_ok() {}
        for _ in 0..20 {
            let started = Instant::now();
            let err = write_frame_deadline(&client, &big, left).expect_err("the buffer is full");
            assert_eq!(err.kind(), io::ErrorKind::TimedOut);
            assert!(
                started.elapsed() >= left,
                "the send deadline expired after {:?}",
                started.elapsed()
            );
        }
        drop(server);
    }

    // ── guards ──────────────────────────────────────────────────────────

    /// A process-lifetime circuit pool for the pump/guard tests, so a `#[test]`
    /// can borrow a worker exactly as a real circuit does. Ample capacity so no
    /// test refuses; the tests that care about refusal build their own pool.
    static TEST_POOL: std::sync::LazyLock<WorkerPool<2>> = std::sync::LazyLock::new(|| {
        WorkerPool::new(
            "test",
            circuit_roster(ThreadPriority::Low, ThreadPriority::Low),
            64,
        )
    });

    /// Borrow one set: the lease and its reader/writer workers. The lease must
    /// be held until both pump jobs are joined, or the set would re-idle early.
    fn lease_pair() -> (SetLease, Worker, Worker) {
        let (lease, [reader, writer]) = TEST_POOL.acquire().expect("acquire a test set");
        (lease, reader, writer)
    }

    /// The reader guard's whole purpose: a pump parked in `read` behind a
    /// timeout longer than the test could wait is returned by the guard's drop.
    ///
    /// On unix the return is the `POLLHUP` a local `shutdown(Shutdown::Both)`
    /// raises in the pump's `poll`; on Windows it is at the latest the end of
    /// the wait's `WAKE_POLL_PERIOD` and the `recv` after it reporting the
    /// shutdown. Either way well inside the bound.
    #[test]
    fn the_reader_guard_returns_a_pump_parked_in_read() {
        let (client, server) = socket_pair();
        // An effectively-infinite receive timeout: only the shutdown can end
        // this pump.
        client
            .set_read_timeout(Some(Duration::from_secs(64_000)))
            .expect("rcvtimeo");
        let (lease, reader_worker, _writer_worker) = lease_pair();
        let (reader, guard) = spawn_reader_pump(reader_worker, Arc::new(client), "parked", 4096, 1);
        // The peer sends nothing, so the pump is parked in `read`.
        let started = Instant::now();
        drop(reader);
        drop(guard);
        assert!(
            started.elapsed() < Duration::from_secs(10),
            "the guard's shutdown must return a parked read, not wait out SO_RCVTIMEO"
        );
        drop(lease);
        drop(server);
    }

    const CHUNK: usize = 8;
    const CHUNKS: usize = 5;

    /// A reader pump whose peer sent [`CHUNKS`] chunks and closed, once it has
    /// taken what its queue holds and, short of the end, the one chunk more it
    /// is parked with.
    fn filled_reader_pump(queue_depth: usize) -> (SetLease, ChannelReader, ReaderPumpGuard) {
        let (client, mut peer) = socket_pair();
        let sent: Vec<u8> = (0..CHUNK * CHUNKS).map(|i| i as u8).collect();
        peer.write_all(&sent).expect("sent");
        drop(peer);
        let client = Arc::new(client);
        let (lease, reader_worker, _writer_worker) = lease_pair();
        let (reader, guard) =
            spawn_reader_pump(reader_worker, client.clone(), "filled", CHUNK, queue_depth);
        let left = CHUNK * CHUNKS.saturating_sub(queue_depth + 1);
        let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
        while reader.rx.len() < queue_depth
            || !matches!(client.peek(&mut [0; CHUNK * CHUNKS]), Ok(n) if n == left)
        {
            assert!(Instant::now() < deadline, "the pump never filled its queue");
            thread::yield_now();
        }
        (lease, reader, guard)
    }

    #[epics_macros_rs::epics_test]
    async fn a_reader_pump_loses_nothing_on_a_full_queue_nor_at_its_end() {
        for queue_depth in [1, CHUNKS - 1, CHUNKS] {
            let (_lease, mut reader, mut guard) = filled_reader_pump(queue_depth);
            if queue_depth == CHUNKS {
                let job = guard.job.take().expect("the pump's job");
                job.join().expect("the pump ended");
            }
            let mut got = Vec::new();
            in_budget("the end", reader.read_to_end(&mut got))
                .await
                .expect("read");
            let sent: Vec<u8> = (0..CHUNK * CHUNKS).map(|i| i as u8).collect();
            assert_eq!(got, sent, "depth {queue_depth}");
        }
    }

    #[test]
    fn a_dropped_reader_ends_a_pump_parked_on_a_full_queue() {
        let (_lease, reader, mut guard) = filled_reader_pump(1);
        drop(reader);
        let job = guard.job.take().expect("the pump's job");
        job.join().expect("the pump ended");
    }

    /// The writer guard must let the frame sender go *before* joining, or the
    /// join deadlocks against a pump parked on `recv()`.
    #[test]
    fn the_writer_guard_drops_its_sender_before_joining() {
        let (client, server) = socket_pair();
        let (lease, _reader_worker, writer_worker) = lease_pair();
        let (writer, guard) = spawn_writer_pump(
            writer_worker,
            Arc::new(client),
            "sender-order",
            Duration::from_secs(5),
            SendStallOwner::Pump,
            1,
        );
        let started = Instant::now();
        drop(writer);
        drop(guard);
        assert!(
            started.elapsed() < Duration::from_secs(10),
            "dropping the guard must end a pump parked on recv(), not hang"
        );
        drop(lease);
        drop(server);
    }

    /// A producer parked on a full queue when the pump dies, polling again the
    /// moment it is woken.
    ///
    /// unix-only: a peer that does not read must park the sender; see
    /// [`the_deadline_loop_ends_a_trickling_peer`].
    #[cfg(unix)]
    #[test]
    fn a_producer_parked_on_a_dying_pump_gets_its_error() {
        struct Producer {
            writer: Mutex<ChannelWriter>,
            got: std::sync::mpsc::Sender<io::Result<usize>>,
        }
        impl Producer {
            fn write(self: &Arc<Self>) {
                let waker = Waker::from(self.clone());
                let frame = vec![0u8; 8 << 20];
                let mut writer = self.writer.lock().unwrap();
                while let Poll::Ready(got) =
                    Pin::new(&mut *writer).poll_write(&mut Context::from_waker(&waker), &frame)
                {
                    let failed = got.is_err();
                    let _ = self.got.send(got);
                    if failed {
                        return;
                    }
                }
            }
        }
        impl std::task::Wake for Producer {
            fn wake(self: Arc<Self>) {
                self.write();
            }
        }

        let (client, peer) = socket_pair();
        let (lease, _reader_worker, writer_worker) = lease_pair();
        let (writer, guard) = spawn_writer_pump(
            writer_worker,
            Arc::new(client),
            "dying",
            Duration::from_millis(200),
            SendStallOwner::Pump,
            1,
        );
        let (tx, rx) = std::sync::mpsc::channel();
        let producer = Arc::new(Producer {
            writer: Mutex::new(writer),
            got: tx,
        });
        producer.write();

        let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
        let ended = loop {
            match rx.recv_timeout(deadline.saturating_duration_since(Instant::now())) {
                Ok(Ok(_)) => {}
                other => break other,
            }
        };
        drop(guard);
        drop(lease);
        drop(peer);
        assert!(
            matches!(&ended, Ok(Err(e)) if e.kind() == io::ErrorKind::BrokenPipe),
            "a producer left parked on a dead writer: {ended:?}"
        );
    }

    /// What the pump and its queue hold is bounded in bytes, whatever the size
    /// of the write.
    #[test]
    fn a_write_hands_over_no_more_than_a_piece() {
        let (tx, mut rx) = mpsc::channel::<Vec<u8>>(1);
        let (_ended, end) = oneshot::channel();
        let mut writer = ChannelWriter {
            tx: tx.downgrade(),
            gate: FrameGate::new(tx),
            room: Arc::new(WriteRoom::default()),
            stall: SendStallOwner::Pump,
            end: PumpEnd::Awaited(end),
        };
        let mut cx = Context::from_waker(Waker::noop());
        for (frame, pieces) in [
            (1, 1),
            (WRITE_PIECE, 1),
            (WRITE_PIECE + 1, 2),
            (4 * WRITE_PIECE + 88, 5),
        ] {
            let frame: Vec<u8> = (0..frame).map(|i| i as u8).collect();
            let (mut wire, mut sizes) = (Vec::new(), Vec::new());
            while wire.len() < frame.len() {
                let left = &frame[wire.len()..];
                let took = Pin::new(&mut writer).poll_write(&mut cx, left);
                let more = Pin::new(&mut writer).poll_write(&mut cx, left);
                assert!(more.is_pending(), "the queue holds one piece: {more:?}");
                let piece = rx.try_recv().expect("the piece");
                assert!(matches!(took, Poll::Ready(Ok(n)) if n == piece.len()));
                sizes.push(piece.len());
                wire.extend(piece);
            }
            assert_eq!(wire, frame);
            assert_eq!(sizes.len(), pieces, "{sizes:?}");
            assert!(sizes[0] <= WRITE_PIECE, "{sizes:?}");
            assert!(sizes[0] - sizes[pieces - 1] < pieces, "{sizes:?}");
        }
    }

    // ── the writer's shutdown ───────────────────────────────────────────

    fn driven(
        (client, peer): (StdTcpStream, StdTcpStream),
        send_timeout: Duration,
        stall_owner: SendStallOwner,
        queue_depth: usize,
    ) -> (GuardedReader, GuardedWriter, StdTcpStream) {
        peer.set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("rcvtimeo");
        let (reader, writer) = drive_socket_blocking(
            &TEST_POOL,
            client,
            "shutdown",
            &PumpConfig {
                send_timeout,
                stall_owner,
                queue_depth,
                ..PumpConfig::default()
            },
        )
        .expect("pumps started");
        (reader, writer, peer)
    }

    async fn in_budget<T>(what: &str, fut: impl Future<Output = T>) -> T {
        crate::runtime::task::timeout(fact_budget::FACT_BUDGET, fut)
            .await
            .unwrap_or_else(|_| panic!("still waiting for {what}"))
    }

    #[cfg(unix)]
    fn poll_once<T>(fut: Pin<&mut impl Future<Output = T>>) -> Poll<T> {
        fut.poll(&mut Context::from_waker(Waker::noop()))
    }

    /// `DEPTH + 1` pieces fill the pump and its queue while the peer of a
    /// [`stalled_pair`] reads nothing.
    #[cfg(unix)]
    const DEPTH: usize = 2;

    #[cfg(unix)]
    async fn fill_the_queue(writer: &mut GuardedWriter) {
        for i in 0..=DEPTH {
            in_budget("a slot", writer.write_all(&vec![i as u8; WRITE_PIECE]))
                .await
                .expect("queued");
        }
        let one_more =
            Pin::new(writer).poll_write(&mut Context::from_waker(Waker::noop()), &[0xff]);
        assert!(one_more.is_pending(), "the queue is not full: {one_more:?}");
    }

    #[cfg(unix)]
    fn is_the_whole_queue(got: &[u8], held: usize) -> bool {
        let got = got.get(held..).unwrap_or_default();
        got.len() == (DEPTH + 1) * WRITE_PIECE
            && got
                .chunks(WRITE_PIECE)
                .enumerate()
                .all(|(i, frame)| frame.iter().all(|b| *b == i as u8))
    }

    /// With nothing queued, and with data still coming in afterwards.
    #[epics_macros_rs::epics_test]
    async fn a_shutdown_closes_our_half_and_the_reader_goes_on() {
        let (mut reader, mut writer, mut peer) = driven(
            socket_pair(),
            fact_budget::FACT_BUDGET,
            SendStallOwner::Pump,
            1,
        );
        in_budget("the shutdown", writer.shutdown())
            .await
            .expect("shut down");
        assert_eq!(peer.read(&mut [0u8; 1]).expect("our half closes"), 0);

        peer.write_all(b"late").expect("the peer's half is open");
        let mut got = [0u8; 4];
        in_budget("the late data", reader.read_exact(&mut got))
            .await
            .expect("read");
        assert_eq!(&got, b"late");

        in_budget("a second shutdown", writer.shutdown())
            .await
            .expect("already shut down");
        let refused = writer.write_all(b"more").await;
        assert!(
            matches!(&refused, Err(e) if e.kind() == io::ErrorKind::BrokenPipe),
            "a write after the shutdown: {refused:?}"
        );

        drop(reader);
        drop(writer);
        let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
        while peer.write_all(b"x").is_ok() {
            assert!(Instant::now() < deadline, "the socket outlived both halves");
            thread::yield_now();
        }
    }

    /// unix-only, as are the two below: a peer that does not read must park
    /// the sender; see [`the_deadline_loop_ends_a_trickling_peer`].
    #[cfg(unix)]
    #[epics_macros_rs::epics_test]
    async fn a_shutdown_waits_for_a_full_queue_to_reach_the_peer() {
        let (pair, held) = stalled_pair();
        let (_reader, mut writer, mut peer) =
            driven(pair, fact_budget::FACT_BUDGET, SendStallOwner::Pump, DEPTH);
        fill_the_queue(&mut writer).await;
        {
            let mut shutdown = std::pin::pin!(writer.shutdown());
            let early = poll_once(shutdown.as_mut());
            assert!(early.is_pending(), "the peer has read nothing: {early:?}");

            let peer = thread::spawn(move || {
                let mut got = Vec::new();
                peer.read_to_end(&mut got).map(|_| got)
            });
            in_budget("the shutdown", shutdown).await.expect("drained");
            let got = peer.join().expect("peer").expect("read to our close");
            assert!(
                is_the_whole_queue(&got, held),
                "{} bytes arrived",
                got.len()
            );
        }
    }

    /// The peer takes one block for each time the shutdown is found waiting.
    #[cfg(unix)]
    #[epics_macros_rs::epics_test]
    async fn a_shutdown_waits_out_a_slow_peer() {
        let (pair, held) = stalled_pair();
        let (_reader, mut writer, mut peer) = driven(
            pair,
            fact_budget::FACT_BUDGET,
            SendStallOwner::Caller,
            DEPTH,
        );
        fill_the_queue(&mut writer).await;
        let ours = Arc::clone(&writer._guard.sock);
        let (block, blocks) = std::sync::mpsc::sync_channel::<()>(0);
        let peer = thread::spawn(move || {
            let mut got = Vec::new();
            let mut buf = vec![0u8; WRITE_PIECE / 4];
            loop {
                let _ = blocks.recv();
                match peer.read(&mut buf)? {
                    0 => return Ok::<_, io::Error>(got),
                    n => got.extend_from_slice(&buf[..n]),
                }
            }
        });
        let mut shutdown = std::pin::pin!(writer.shutdown());
        let mut waited = 0;
        let ended = loop {
            match poll_once(shutdown.as_mut()) {
                Poll::Ready(ended) => break ended,
                Poll::Pending => waited += 1,
            }
            // The peer sees our half close before the pump has reported it.
            if block.send(()).is_err() {
                break in_budget("the shutdown", shutdown).await;
            }
        };
        let after = (&*ours).write(b"x");
        drop(block);
        let got = peer.join().expect("peer").expect("read to our close");
        ended.expect("drained");
        // How often it waits is the kernel's: one block read can make room for
        // the whole rest.
        assert!(
            matches!(&after, Err(e) if e.kind() == io::ErrorKind::BrokenPipe),
            "our half as the shutdown ended: {after:?}"
        );
        assert!(
            is_the_whole_queue(&got, held),
            "{} bytes arrived",
            got.len()
        );
        assert!(waited > 0, "ended with the peer yet to read");
    }

    /// Whoever owns the stall, and however often it is asked.
    #[cfg(unix)]
    #[epics_macros_rs::epics_test]
    async fn a_shutdown_gives_up_on_a_peer_that_never_reads() {
        for stall in [
            SendStallOwner::Pump,
            SendStallOwner::PumpSinceProgress,
            SendStallOwner::Caller,
        ] {
            let (_reader, mut writer, _peer) =
                driven(stalled_pair().0, Duration::from_millis(200), stall, 1);
            in_budget("a slot", writer.write_all(&vec![0u8; WRITE_PIECE]))
                .await
                .expect("queued");
            let ended = in_budget("the shutdown", writer.shutdown()).await;
            assert!(
                matches!(&ended, Err(e) if e.kind() == io::ErrorKind::TimedOut),
                "{stall:?}: {ended:?}"
            );
            let again = in_budget("a second shutdown", writer.shutdown()).await;
            assert!(
                matches!(&again, Err(e) if e.kind() == io::ErrorKind::BrokenPipe),
                "{stall:?}: {again:?}"
            );
        }
    }

    /// The pump had failed, and the caller knew, before it shut down.
    #[cfg(unix)]
    #[epics_macros_rs::epics_test]
    async fn a_shutdown_after_the_pump_failed_is_an_error() {
        let (_reader, mut writer, _peer) = driven(
            stalled_pair().0,
            Duration::from_millis(200),
            SendStallOwner::Pump,
            1,
        );
        let frame = vec![0u8; WRITE_PIECE];
        while in_budget("the pump to fail", writer.write_all(&frame))
            .await
            .is_ok()
        {}
        let ended = in_budget("the shutdown", writer.shutdown()).await;
        assert!(
            matches!(&ended, Err(e) if e.kind() == io::ErrorKind::TimedOut),
            "{ended:?}"
        );
    }

    #[epics_macros_rs::epics_test]
    async fn a_shutdown_of_a_lost_pump_is_an_error() {
        let (tx, rx) = mpsc::channel::<Vec<u8>>(1);
        let (ended, end) = oneshot::channel();
        let (lease, _reader_worker, writer_worker) = lease_pair();
        let job = writer_worker.run(move || {
            let _lost_with_the_thread = (rx, ended);
            panic!("writer blew up")
        });
        let mut writer = ChannelWriter {
            tx: tx.downgrade(),
            gate: FrameGate::new(tx),
            room: Arc::new(WriteRoom::default()),
            stall: SendStallOwner::Pump,
            end: PumpEnd::Awaited(end),
        };
        let ended = in_budget("the shutdown", writer.shutdown()).await;
        assert!(
            matches!(&ended, Err(e) if e.kind() == io::ErrorKind::BrokenPipe),
            "{ended:?}"
        );
        assert!(job.join().is_err(), "the pump panicked");
        drop(lease);
    }

    /// Whatever the pump was doing: writing to a peer that reads nothing, with
    /// more queued behind, in use or in a shutdown its caller gave up on.
    #[cfg(unix)]
    #[epics_macros_rs::epics_test]
    async fn a_dropped_writer_does_not_wait_for_its_peer() {
        for stall in [
            SendStallOwner::Pump,
            SendStallOwner::PumpSinceProgress,
            SendStallOwner::Caller,
        ] {
            for draining in [false, true] {
                let (mut reader, mut writer, _peer) =
                    driven(stalled_pair().0, fact_budget::FACT_BUDGET, stall, DEPTH);
                fill_the_queue(&mut writer).await;
                if draining {
                    let early = poll_once(std::pin::pin!(writer.shutdown()));
                    assert!(early.is_pending(), "the peer has read nothing: {early:?}");
                }
                let started = Instant::now();
                drop(writer);
                let took = started.elapsed();
                assert!(
                    took < fact_budget::FACT_BUDGET / 2,
                    "{stall:?}, draining: {draining}: the drop took {took:?}"
                );
                assert_eq!(
                    in_budget("our reader", reader.read(&mut [0u8; 1]))
                        .await
                        .expect("read"),
                    0,
                    "the peer has closed nothing"
                );
            }
        }
    }

    /// The reader's half stays open past the drop of a writer that was shut
    /// down.
    #[epics_macros_rs::epics_test]
    async fn a_writer_dropped_after_its_shutdown_leaves_the_reader_open() {
        let (mut reader, mut writer, mut peer) = driven(
            socket_pair(),
            fact_budget::FACT_BUDGET,
            SendStallOwner::Caller,
            1,
        );
        writer.write_all(b"last").await.expect("queued");
        in_budget("the shutdown", writer.shutdown())
            .await
            .expect("shut down");
        drop(writer);
        let mut got = Vec::new();
        peer.read_to_end(&mut got).expect("read to our close");
        assert_eq!(got, b"last");

        peer.write_all(b"late").expect("the peer's half is open");
        let mut got = [0u8; 4];
        in_budget("the late data", reader.read_exact(&mut got))
            .await
            .expect("read");
        assert_eq!(&got, b"late");
    }

    #[cfg(unix)]
    fn pumped(
        (client, peer): (StdTcpStream, StdTcpStream),
        send_timeout: Duration,
        stall: SendStallOwner,
        queue_depth: usize,
    ) -> (SetLease, ChannelWriter, WriterPumpGuard, StdTcpStream) {
        own_blocking_mode(&client).expect("blocking mode");
        let (lease, _reader_worker, writer_worker) = lease_pair();
        let (writer, guard) = spawn_writer_pump(
            writer_worker,
            Arc::new(client),
            "drain",
            send_timeout,
            stall,
            queue_depth,
        );
        (lease, writer, guard, peer)
    }

    #[cfg(unix)]
    #[epics_macros_rs::epics_test]
    async fn a_drain_delivers_every_queued_frame() {
        for stall in [
            SendStallOwner::Pump,
            SendStallOwner::PumpSinceProgress,
            SendStallOwner::Caller,
        ] {
            let (pair, held) = stalled_pair();
            let (_lease, mut writer, guard, mut peer) =
                pumped(pair, fact_budget::FACT_BUDGET, stall, DEPTH);
            for i in 0..=DEPTH {
                in_budget("a slot", writer.write_all(&vec![i as u8; WRITE_PIECE]))
                    .await
                    .expect("queued");
            }
            let peer = thread::spawn(move || {
                let mut got = Vec::new();
                peer.read_to_end(&mut got).map(|_| got)
            });
            guard.drain();
            let got = peer.join().expect("peer").expect("read to our close");
            assert!(
                is_the_whole_queue(&got, held),
                "{stall:?}: {} bytes arrived",
                got.len()
            );
        }
    }

    /// A peer that takes nothing costs a drain one `send_timeout`.
    #[cfg(unix)]
    #[epics_macros_rs::epics_test]
    async fn a_drain_gives_up_on_a_peer_that_never_reads() {
        for stall in [
            SendStallOwner::Pump,
            SendStallOwner::PumpSinceProgress,
            SendStallOwner::Caller,
        ] {
            let (_lease, mut writer, guard, _peer) =
                pumped(stalled_pair().0, Duration::from_millis(200), stall, 1);
            in_budget("a slot", writer.write_all(&vec![0u8; WRITE_PIECE]))
                .await
                .expect("queued");
            let started = Instant::now();
            guard.drain();
            let took = started.elapsed();
            assert!(took < fact_budget::FACT_BUDGET / 2, "{stall:?}: {took:?}");
        }
    }

    // ── loss announcements ──────────────────────────────────────────────

    /// Every errlog line posted while `f` runs.
    fn lines_while(f: impl FnOnce()) -> Vec<String> {
        let capture = crate::runtime::log::ErrlogCapture::start();
        f();
        capture.finish()
    }

    /// The guards made a lost pump *survivable*; this is what makes it
    /// *visible*.
    ///
    /// `ReaderPumpGuard::drop` used to join and throw the result away, so a
    /// pump that unwound left nothing behind: the connection's own error is a
    /// bland channel-closed, and the two were unlinkable. Dropping must also not
    /// itself panic — a propagating drop would abort the process during another
    /// unwind.
    #[test]
    fn a_panicked_reader_pump_is_reported_and_not_discarded() {
        let (client, server) = socket_pair();
        let (lease, reader_worker, _writer_worker) = lease_pair();
        let lines = lines_while(|| {
            let _guard = ReaderPumpGuard {
                sock: Arc::new(client),
                label: "PVA connection 127.0.0.1:0".to_string(),
                job: Some(reader_worker.run(|| panic!("reader blew up"))),
            };
        });
        assert!(
            lines.iter().any(|l| l.contains("reader thread panicked")),
            "a panicked reader must reach errlog, which prints whatever the log \
             configuration is — including an RTEMS console. Captured: {lines:?}"
        );
        drop(lease);
        drop(server);
    }

    #[test]
    fn a_panicked_writer_pump_is_reported_and_not_discarded() {
        let (client, mut server) = socket_pair();
        server
            .set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("rcvtimeo");
        let (frames, _rx) = mpsc::channel::<Vec<u8>>(1);
        let (lease, _reader_worker, writer_worker) = lease_pair();
        let lines = lines_while(|| {
            let _guard = WriterPumpGuard {
                sock: Arc::new(client),
                gate: FrameGate::new(frames),
                label: "PVA connection 127.0.0.1:0".to_string(),
                job: Some(writer_worker.run(|| panic!("writer blew up"))),
            };
        });
        assert!(
            lines.iter().any(|l| l.contains("writer thread panicked")),
            "a panicked writer dropped whatever frames were still queued; that \
             must not be silent. Captured: {lines:?}"
        );
        assert_eq!(server.read(&mut [0u8; 1]).expect("our close"), 0);
        drop(lease);
    }

    /// The other boundary: an ordinary teardown is not a loss. Every connection
    /// that ever closes runs these drops, so announcing there would bury the
    /// real losses on a serial console.
    #[test]
    fn a_pump_that_ends_cleanly_is_not_announced() {
        let (client, server) = socket_pair();
        let (lease, reader_worker, _writer_worker) = lease_pair();
        let lines = lines_while(|| {
            let _guard = ReaderPumpGuard {
                sock: Arc::new(client),
                label: "PVA connection 127.0.0.1:1".to_string(),
                job: Some(reader_worker.run(|| {})),
            };
        });
        // Its own label: errlog is process-wide, and a test beside this one
        // may be announcing its own loss.
        assert!(
            !lines
                .iter()
                .any(|l| l.starts_with("PVA connection 127.0.0.1:1:")),
            "an ordinary connection teardown must print nothing: {lines:?}"
        );
        drop(lease);
        drop(server);
    }

    /// Structural closure as source: a pump lost to a panic must be announced.
    /// Both guards report through the one announcement function; the old
    /// creation-failure loss is gone with the per-connection spawn — a pooled
    /// worker is borrowed, never created per connection.
    #[test]
    fn every_pump_loss_goes_through_the_announcement() {
        let prod = production(include_str!("blocking_io.rs"), Comments::Strip);
        assert_eq!(
            prod.matches(concat!("let _ = jo", "b.join()")).count(),
            0,
            "a discarded join result is a panicked pump nobody hears about"
        );
        assert_eq!(
            prod.matches(concat!("jo", "b.join()")).count(),
            1,
            "`join_pump` joins every pump"
        );
        for (owner, reports) in [
            ("impl Drop for ReaderPumpGuard", concat!("join_", "pump(")),
            ("impl Drop for WriterPumpGuard", concat!("join_", "pump(")),
            ("fn join_pump(", concat!("pump_thread_", "lost(")),
        ] {
            let at = prod
                .find(owner)
                .unwrap_or_else(|| panic!("`{owner}` is gone from this module"));
            let body = &prod[at + owner.len()..];
            let body = &body[..body.find("\n}\n").unwrap_or(body.len())];
            assert!(
                body.contains(reports),
                "`{owner}` can lose a pump thread without saying so"
            );
        }
    }

    /// The writer half reports what its pump was told, so the protocol above
    /// learns from the pump whether to time its own writes.
    #[test]
    fn a_writer_reports_the_stall_owner_its_pump_was_told() {
        for owner in [
            SendStallOwner::Pump,
            SendStallOwner::PumpSinceProgress,
            SendStallOwner::Caller,
        ] {
            let (client, server) = socket_pair();
            let (_reader, writer) = drive_socket_blocking(
                &TEST_POOL,
                client,
                "stall-owner",
                &PumpConfig {
                    stall_owner: owner,
                    ..PumpConfig::default()
                },
            )
            .expect("pumps started");
            assert_eq!(writer.stall_owner(), owner);
            drop(server);
        }
    }

    /// Both roles come from one descriptor, and both actually move bytes.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn one_descriptor_serves_both_pumps() {
        let (client, mut server) = socket_pair();
        let (mut reader, mut writer) = drive_socket_blocking(
            &TEST_POOL,
            client,
            "127.0.0.1:0",
            &PumpConfig {
                read_timeout: Duration::from_secs(5),
                send_timeout: Duration::from_secs(5),
                ..PumpConfig::default()
            },
        )
        .expect("pumps started");

        let peer = thread::spawn(move || {
            let mut got = vec![0u8; 4];
            server.read_exact(&mut got).expect("peer read");
            server.write_all(b"pong").expect("peer write");
            got
        });

        writer.write_all(b"ping").await.expect("wrote");
        let mut got = [0u8; 4];
        reader.read_exact(&mut got).await.expect("read back");
        assert_eq!(&got, b"pong");
        assert_eq!(peer.join().expect("peer"), b"ping");
    }

    /// A caller's own `Duration::MAX` "no bound": a circuit that never
    /// times out, which must still carry frames both ways.
    #[epics_macros_rs::epics_test]
    async fn an_unbounded_timeout_still_moves_bytes_both_ways() {
        let (client, mut server) = socket_pair();
        server
            .set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("rcvtimeo");
        let (mut reader, mut writer) = drive_socket_blocking(
            &TEST_POOL,
            client,
            "127.0.0.1:0",
            &PumpConfig {
                read_timeout: Duration::MAX,
                send_timeout: Duration::MAX,
                ..PumpConfig::default()
            },
        )
        .expect("pumps started");

        let peer = thread::spawn(move || {
            let mut got = vec![0u8; 4];
            server.read_exact(&mut got).expect("peer read");
            server.write_all(b"pong").expect("peer write");
            got
        });

        writer.write_all(b"ping").await.expect("wrote");
        let mut got = [0u8; 4];
        reader.read_exact(&mut got).await.expect("read back");
        assert_eq!(&got, b"pong");
        assert_eq!(peer.join().expect("peer"), b"ping");
    }

    /// The invariant [`DialPool`] exists for: a dial *borrows* a thread, it does
    /// not create one.
    ///
    /// Sequential dials — the shape a reconnect loop makes — must all be served
    /// by the same worker, so the count of threads created over the process's
    /// life is 1 rather than one per attempt. The per-attempt shape this
    /// replaced would report 8 here (and leak 8 × 128 B of RTEMS TLS key).
    ///
    /// The tight spot is the *first* dial after a reply: the caller is woken by
    /// the very worker that must serve it next, so a pool that counted parked
    /// workers would see none available and create a second. That is why the
    /// assertion is inside the loop and not only after it.
    #[epics_macros_rs::epics_test]
    async fn sequential_dials_reuse_one_worker() {
        static POOL: DialPool = DialPool::new("test-dial", ThreadPriority::Low);
        const DIALS: usize = 8;

        let listener = TcpListener::bind("127.0.0.1:0").expect("bind");
        let addr = listener.local_addr().expect("addr");
        // Hold every accepted side open: a peer that closed would let a dial
        // fail for a reason this test is not about.
        let acceptor = thread::spawn(move || {
            (0..DIALS)
                .map(|_| listener.accept().expect("accept").0)
                .collect::<Vec<_>>()
        });

        for i in 0..DIALS {
            let dialed = POOL.dial(addr).expect("dial submitted");
            let stream = dialed
                .await
                .expect("the worker must reply")
                .expect("connect to a live listener");
            assert_eq!(
                POOL.worker_count(),
                1,
                "dial {i} created a new thread instead of reusing the idle \
                 worker: sequential dials must borrow one thread, not one each"
            );
            drop(stream);
        }

        assert_eq!(
            POOL.worker_count(),
            1,
            "{DIALS} sequential dials must have created exactly one thread"
        );
        drop(acceptor.join().expect("acceptor"));
    }
}
