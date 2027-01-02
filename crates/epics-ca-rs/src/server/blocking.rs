//! S1a/S1b/S1c — blocking, thread-per-client CA server driver.
//!
//! This is the RTEMS-oriented front-end for the Channel Access server. It
//! mirrors C `rsrv`'s I/O model — one blocking OS thread per accepted TCP
//! client (C `camsgtask`, `camsgtask.c:41`), reading with a blocking `recv`
//! (`camsgtask.c:71`) and writing every reply on that same thread — instead
//! of the async `tokio` reactor that `crate::server::tcp::handle_client`
//! uses. Two separate reasons for that, easy to collapse into one and worth
//! keeping apart:
//!
//! * **Parity.** C `rsrv` is thread-per-client on *every* platform, not only
//!   on an RTOS — `rg '\b(select|poll|kevent|kqueue|epoll_wait)\s*\('` over
//!   `modules/database/src/ioc/rsrv/*.c` returns zero hits across all seven
//!   files. This driver is that model, so it is what CA looks like
//!   everywhere, not an RTEMS-shaped deviation.
//! * **Build.** `tokio`'s I/O reactor (`mio`) does not build for
//!   `armv7-rtems-eabihf`: `mio` has epoll/kqueue/IOCP selectors only, and
//!   rust-lang/libc's newlib/RTEMS bindings declare neither. That is a
//!   Rust-bindings gap, **not** evidence that a reactor cannot run on RTEMS —
//!   the BSP's own `kqueue` is measured serving a libevent reactor on RTEMS 6.
//!
//! Plain `std::net` blocking BSD sockets DO build for `armv7-rtems-eabihf`,
//! and work on hosted Unix too — so this whole driver is host-compiled and
//! host-tested.
//!
//! # Two threads a client, borrowed and not created
//!
//! "Thread-per-client" describes the I/O model, not the thread lifecycle. A
//! client runs on two threads — the C `camsgtask` receiver and its `event_task`
//! sender — but it **borrows** them, as one set, from `CAS_CLIENT_POOL`; it
//! creates neither. Every `std::thread` *creation* leaves 176–179 B behind
//! permanently on RTEMS 6, so a driver that created two per accept leaked
//! without a ceiling. Borrowing
//! is also the single admission point: the accept loop's one
//! [`WorkerPool::acquire`] is the only fallible step before a client is served,
//! and its failure — a full process or a target out of thread resources — is
//! the one refusal, taken after `accept` with the socket still open, where C
//! `rsrv` takes its own (`caservertask.c:1241-1251`). The pool's capacity is
//! deliberately **one below** the target's descriptor wall so that refusal has
//! a descriptor to happen on; see `CAS_CLIENT_POOL_CAPACITY`, where the
//! measurement that forced the "one below" is cited.
//!
//! S1b adds the UDP name-search responder ([`BlockingCaServer::serve_udp_search`]),
//! the analogue of C's `CAS-UDP` thread (`cast_server`, `cast_server.c:113`):
//! a blocking `std::net::UdpSocket` `recv_from` loop that drives the shared
//! `crate::server::udp::parse_search_datagram` decode on the thread, polls the
//! lookups that wait between datagrams, and `sendto`s the reply, so a SEARCH
//! reply is byte-identical to the async responder. The socket is bound with
//! raw `libc` ([`bind_udp_search`]) so its `SO_REUSEADDR`/`SO_REUSEPORT`
//! shared-port setup needs no `socket2`. The broadcast companion, the
//! multicast joins and the `CAS-beacon` thread are `BlockingCaServing`'s.
//!
//! # What it reuses
//!
//! The wire logic is NOT reimplemented. This driver constructs the shared
//! `ClientState` and drives the shared `dispatch_message` — the exact
//! per-command handlers the async server runs — to completion on the client
//! thread via [`ParkToken::block_on`], taken once when the thread starts
//! serving: with no async runtime entered on this thread it is
//! [`block_on_sync`]'s `park_on` arm, which polls the handler future and
//! parks the thread between polls. The handlers on the read/lifecycle path
//! only ever suspend on runtime-agnostic `tokio::sync` primitives (the DB /
//! PV / ACF locks), which another thread completes; for a local record they
//! are uncontended and the future is ready on the first poll, so the thread
//! never actually parks.
//!
//! # The send lock
//!
//! C serializes every write to one client's socket with `client->lock`
//! (`SEND_LOCK`, `server.h:221`), because two threads write it — the
//! `camsgtask` command thread and the `CAS-event` monitor thread
//! (`dbEvent.c:1016`). C's per-client send buffer (`client->send`) is the
//! circuit's `Outbox` here, which the client thread appends command replies
//! to and the per-client event thread (`run_event_task`) monitor updates.
//! Either sends the whole buffer, under an `Arc<Mutex<SendBuf>>` that owns the
//! socket: the two never interleave a frame, and a reply held for more input
//! goes out ahead of every update staged after it.
//!
//! # Scope and what is deferred
//!
//! Covered: GET/read, the connection lifecycle (handshake, channel
//! create/clear), MONITORS (S1c part a), and — as of S1c part (b) — WRITE /
//! WRITE_NOTIFY. Every command is answered by the handler `dispatch_message`'s
//! arm for it calls — straight for READ, EVENT_ADD, EVENT_CANCEL and WRITE,
//! through `dispatch_message` for the rest — so the two drivers cannot route
//! an opcode apart. Each subscription stays on its channel and a second
//! per-client event thread (`run_event_task`, the C `dbEvent` `event_task`
//! analogue) delivers the circuit's queue instead of a task per subscription.
//! EVENTS_ON / EVENTS_OFF flow-control the shared `EventUser` that queue
//! belongs to, so gating matches the async server.
//!
//! WRITE / WRITE_NOTIFY (S1c part b) run the shared `serve_write_head` — the
//! SAME SID/type/access gates, payload convert, DB write, trap-write bracket,
//! and sync/error replies the async server runs (one copy) — driven to the
//! synchronous head on THIS thread via `park_on`. C `camsgtask` never blocks on
//! the async put-callback (`dbNotify.c` callDone fires later on a background
//! thread), so when a record's process cycle goes async the head returns the
//! completion receiver and the shared core has its end queue the deferred
//! WRITE_NOTIFY reply on the circuit's `EventUser`; the event thread writes it
//! at its turn under the SAME send lock, so the dispatch thread stays responsive and
//! there is ONE owner of async socket writes. The one thing that does park the
//! dispatch thread is a postponed request, waited out in `resume_after` with the
//! client lock let go — among them the channel-level wait below, which is C
//! parking the client's receive thread on `blockSem`. The event thread's reply releases it, and
//! that thread takes the client lock to retire a destroyed channel, so no
//! wait is ever taken under it. A plain fire-and-forget WRITE is always synchronous (no reply).
//!
//! The CHANNEL-level put-callback registration is not this driver's to keep:
//! `serve_write_head` registers and consults it (`PutNotifySlot`), so both loops
//! answer a concurrent WRITE_NOTIFY the same way — a second one on the same
//! channel WAITS for its predecessor's reply rather than running beside it, the
//! arriving request is never refused here, and ECA_PUTCBINPROG goes to a
//! predecessor only once it has outstayed C's 60 s `blockSem` wait
//! (`camessage.c:1701`). Whether the database below queues a second
//! put-callback on the record's restart list or refuses it is not an open
//! question: it queues, so neither loop has a database-level refusal to
//! relay.
//!
//! A READ goes async where the PV has a read hook or a read forward, is still
//! pending, or has to ask its source for what this client wrote; it never does
//! for a record (`try_get_read_snapshot_local` returns `Some`). The client
//! thread does not block on it: as in `handle_client`, `ParkedReads` keeps it,
//! here with the event thread to wait for it and to send its reply.
//!
//! Framing parity is also coarser than `handle_client`: the malformed-frame
//! refuse-but-keep-serving edges (ECA_TOLARGE / ECA_DEFUNCT drain,
//! misalignment) that `handle_client` implements at `tcp.rs:1946-2075` are
//! not yet shared; a genuinely malformed frame ends the circuit here rather
//! than draining just that message. Partial frames on TCP segment boundaries
//! ARE handled (the loop waits for the rest). A future increment factors the
//! shared sans-io frame parser both loops call.

use std::io::{Read, Write};
use std::net::{SocketAddr, SocketAddrV4, TcpListener, TcpStream, ToSocketAddrs, UdpSocket};
use std::sync::atomic::Ordering;
use std::sync::{Arc, Condvar, LazyLock, Mutex};
use std::thread;
use std::time::Duration;

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::accept::AcceptBackoff;
use epics_base_rs::runtime::blocking_io;
use epics_base_rs::runtime::socket::{AcceptWaker, DatagramReader, server_listener};
use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::{
    ParkToken, StackSizeClass, ThreadPriority, block_on_sync, enter_ioc_thread,
};
use epics_base_rs::runtime::worker_pool::{AcquireError, Worker, WorkerPool, WorkerRole};
use epics_base_rs::server::database::PvDatabase;
use futures_util::FutureExt;
use futures_util::stream::FuturesUnordered;

use crate::protocol::{
    CA_MINOR_VERSION, CA_PROTO_EVENT_ADD, CA_PROTO_EVENT_CANCEL, CA_PROTO_READ,
    CA_PROTO_READ_NOTIFY, CA_PROTO_VERSION, CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY, CaHeader,
};
use crate::server::frame::{FrameBuf, PooledFrame};
use crate::server::outbox::{self, Credit, FrameSink, Outbox, OutboxDrain};
use crate::server::pause;
use crate::server::recv::{Admit, Gate, RecvAccumulator};
use crate::server::send::RetryTransient;
use crate::server::stats::{ClientSlot, ServerStats};
use crate::server::tcp::{
    Blocked, CircuitActivity, CircuitInput, CircuitSearches, ClientState, ClientTable, Dispatched,
    EventTaskControl, LeftWrites, ReadStep, Resume, ServerCaps, SubscriptionDelivery, copy_error,
    dispatch_message, finish_write, is_peer_disconnect, log_circuit, on_event_add, on_event_cancel,
    on_read, print_forcing_disconnect, report_gate_error, resume_write, run_event_task,
    serve_write_head, socket_end, start_reply_owner, table_changes,
};
use crate::server::udp::{self, Deferred, DeferredSearch, SearchReplyBatch, WaitingSearches};

/// The EPICS priority the TCP accept loop runs at.
///
/// C parity: `rsrv` builds a descending ladder from
/// `epicsThreadPriorityCAServerLow` (`caservertask.c:563-575`) and creates
/// `CAS-TCP` with `threadPrios[2]` (`:716`). On RTEMS
/// `epicsThreadHighestPriorityLevelBelow` is exactly `p - 1`
/// (`libcom/src/osi/os/RTEMS-score/osdThread.c:120-131`), so the ladder is
/// `20, 19, 18, 17, 16` and the listener is **18** — `CAServerLow - 2`, the
/// same number `PVAS-TCP` takes (`pvxs/src/server.cpp:388`).
///
/// Below the per-client receiver (`CaServerLow` = 20) and its sender (19) on
/// purpose: accepting is cheap and hands off immediately, so a burst of new
/// connections must not preempt the clients already being served.
const CAS_TCP_PRIORITY: ThreadPriority =
    ThreadPriority::Custom(ThreadPriority::CaServerLow.value() - 2);

/// The EPICS priority the UDP name-search responder runs at.
///
/// C parity: `threadPrios[4]` (`caservertask.c:723`), which on RTEMS is
/// `CAServerLow - 4` = **16** — again the number the PVA side already uses
/// for the same role (`PVA_UDP_PRIORITY`, `pvxs/src/udp_collector.cpp:93`).
///
/// The gap below [`CAS_TCP_PRIORITY`] is the point: SEARCH is broadcast
/// traffic from every client on the subnet, and a search storm the server did
/// not ask for must not be able to starve an accept, a command dispatch or a
/// monitor send.
pub(super) const CAS_UDP_PRIORITY: ThreadPriority =
    ThreadPriority::Custom(ThreadPriority::CaServerLow.value() - 4);

/// The EPICS priority the `CAS-beacon` sender runs at: `threadPrios[3]`
/// (`caservertask.c:758`), `CAServerLow - 3` = **17** on RTEMS.
const CAS_BEACON_PRIORITY: ThreadPriority =
    ThreadPriority::Custom(ThreadPriority::CaServerLow.value() - 3);

/// C `rsrv_online_notify_task` on the calling thread, beaconing `tcp_port`
/// to `beacon_addrs` from when `run` runs until it stops.
pub(crate) fn serve_beacons(
    socket: std::net::UdpSocket,
    tcp_port: u16,
    beacon_addrs: &[SocketAddr],
    max_period: Duration,
    run: &RunControl,
) {
    let _ = enter_ioc_thread(CAS_BEACON_PRIORITY);
    // Held with the rest of the start; C beacons from `rsrv_init` on, as
    // `beacon_ctl` starts at `ctlInit` (`online_notify.c:127`).
    if !run.wait_for_run() {
        return;
    }
    crate::server::beacon::run_blocking_beacon_emitter(
        &socket,
        tcp_port,
        beacon_addrs,
        max_period,
        |d| run.sleep(d),
    )
}

/// Descriptors the target gives the process: `CONFIGURE_MAXIMUM_FILE_DESCRIPTORS`
/// (`crates/epics-rtems-boot/csrc/rtems_config.c` §F).
const TARGET_DESCRIPTORS: usize = 150;

/// What the IOC held at idle on the target, serving one listener, before
/// [`RunControl`] held a wake socket: `FD_FREE = 142` of `FD_MAX = 150` at
/// zero connections.
const IOC_IDLE_DESCRIPTORS: usize = 8;

/// The [`AcceptWaker`] [`RunControl`] holds for each listener it serves, for
/// as long as the server lives; the measured IOC serves one.
const ACCEPT_WAKER_DESCRIPTORS: usize = 1;

/// The descriptor a full server accepts the next client on to refuse it.
const REFUSAL_DESCRIPTORS: usize = 1;

/// The most CA clients this **process** can serve at once, and therefore the
/// most two-thread sets [`CAS_CLIENT_POOL`] may ever create.
///
/// **Every descriptor the process has, less each part held without a client,
/// less one to refuse on.** A part that comes to hold a descriptor for the
/// life of the server adds its term to this sum, and the capacity moves with
/// it. Every term is read out of a source file or out of a measurement: this
/// driver's own ramp to the wall before the wake socket (142 established and
/// held 140 s, the 143rd's `accept` failing with nothing said to the peer —
/// which is what forced the refusal term).
///
/// The descriptor wall binds, not memory. A set is `Big` + `Medium` =
/// 1,048,576 + 524,288 = 1,572,864 B of stack on `armv7-rtems-eabihf`
/// (`StackSizeClass::bytes` is `f × 0x10000 × size_of::<usize>()`, and `usize`
/// is 4 there); the measured cost of a whole client set at the wall is
/// **1,591,854 B**, and this image has **231,289,888 B** free at idle, so
/// memory runs out at 231,289,888 / 1,591,854 ≈ 145 sets.
///
/// # Why one below, and not the wall itself
///
/// At capacity 142, the wall before the wake socket, the pool's refusal is
/// **unreachable**, and this is measured rather than argued: at the wall
/// `REFUSED` stayed **0** for the whole run while `SETS = CAP = 142`. Set #143
/// would have been refused with `WouldBlock` — but client #143's `accept`
/// fails `ENFILE` first, because 142 clients hold every descriptor the process
/// has. The peer receives *nothing*: the guest accepted nothing and sent
/// nothing, so a client at the wall sees the socket close with zero bytes on it.
///
/// That is the silent close [`refuse_client`] exists to remove. **A refusal
/// after `accept` needs a descriptor to refuse on**, so the server must keep
/// one in hand: at capacity the process holds all but one descriptor, the next
/// client's `accept` succeeds on the last one, `acquire` refuses it with
/// `WouldBlock`, [`refuse_client`] tells it why with `ECA_ALLOCMEM` and closes
/// — returning the descriptor for the next one. The accept loop is single
/// threaded, so a burst of refusals is served one at a time through that one
/// spare rather than racing for it.
///
/// The cost is one concurrent client. What it buys is that the documented
/// refusal contract can actually execute, on the only path that can reach it.
///
/// # What this is still not
///
/// Not a connection-count limit of the kind C `rsrv` lacks. The capacity is
/// derived from the descriptor budget, not chosen as a policy on clients, and
/// it moves with the fd cap; §9's rejected option 2 was a limit *independent*
/// of the resource. The client past capacity is not turned away — it is
/// accepted and answered, which is strictly more than it got before. And a
/// capacity *above* the wall (§9's rejected 256) remains unreachable for the
/// same reason, now with a measurement behind it.
const CAS_CLIENT_POOL_CAPACITY: usize =
    TARGET_DESCRIPTORS - (IOC_IDLE_DESCRIPTORS + ACCEPT_WAKER_DESCRIPTORS + REFUSAL_DESCRIPTORS);

/// The two roles one CA client borrows together, in the order
/// [`CAS_CLIENT_POOL`] hands them out: `[client, event]`.
///
/// Both classes and both bands are C's, and they are declared here — once per
/// role, at thread creation — rather than taken by each thread's body:
///
/// * `client` is the TCP receiver, C `camsgtask`, created with
///   `epicsThreadGetStackSize(epicsThreadStackBig)` at
///   `rsrv/caservertask.c:109-111` and at `epicsThreadPriorityCAServerLow`
///   (`:109`). It runs the full CA command dispatch into the database.
///
///   **The class is `Medium`, not C's `Big`, decided from a measurement.**
///   [`StackSizeClass::bytes`] implements C's POSIX table
///   (`libcom/src/osi/os/posix/osdThread.c:506-509`, `STACK_SIZE(f) = f *
///   0x10000 * sizeof(void *)` over `{1, 2, 4}`), so `Medium` is 524,288 B on
///   `armv7-rtems-eabihf`. The `CAS-client` high-water there measures
///   **24,432 B**, converged over a 4-client/400-round and an
///   8-client/500-round run and inclusive of a 16-deep inline FLNK chain: 21.5×
///   headroom. That is the port's own cost — `park_on` pins each connection's
///   async state machine onto this stack.
///
///   The engine, like C's `dbProcess`, puts no bound on FLNK depth:
///   `processTarget` (`dbDbLink.c:427-436`) recurses until a record is already
///   `pact`. The armv7 measurement puts one inline FLNK hop at ~1,934 B and the
///   chainless floor at 8,960 B, so this high-water rises LINEARLY with the
///   depth of the user's link graph, exactly as the C stack does. At ~1,934
///   B/hop, `Medium` on armv7 covers roughly 266 hops of headroom; a DB whose
///   chains approach that is the DB author's to re-measure, as it is under C.
///
///   What the class buys is reservation: every client set's declared stacks
///   are charged against the worker-pool budget (`runtime::worker_pool`), so
///   a smaller class admits more clients under the same budget.
/// * `event` is the per-client monitor sender, C's `event_task`, created with
///   `epicsThreadGetStackSize(epicsThreadStackMedium)` (`db/dbEvent.c:1117`) —
///   because it formats and sends queued events rather than dispatching
///   commands — and banded one level below the receiver
///   (`caservertask.c:560`, computed at `:1508`) so a client that stops
///   reading cannot starve command dispatch.
///
///   This one stays at C's class: `CAS-event` on `armv7-rtems-eabihf` is
///   **3,816 B** (137.4× headroom against that target's `Medium` of
///   524,288 B), and dropping it below C's class would rest on that one
///   measurement alone.
fn client_roster() -> [WorkerRole; 2] {
    [
        WorkerRole {
            suffix: "client",
            stack: StackSizeClass::Medium,
            priority: ThreadPriority::CaServerLow,
        },
        WorkerRole {
            suffix: "event",
            stack: StackSizeClass::Medium,
            priority: ThreadPriority::Custom(ThreadPriority::CaServerLow.value() - 1),
        },
    ]
}

/// The two threads every CA client runs on, borrowed from a bounded set of
/// permanent threads instead of created per accept.
///
/// Every `std::thread` **creation** leaves 176–179 B behind permanently on
/// RTEMS 6 (its TLS key is freed before the key's destructor runs), so a driver
/// that creates two threads per accepted client leaks without a ceiling — a
/// client that connects and disconnects in a loop drains the target's heap for
/// as long as the IOC runs. Borrowing bounds the creations at
/// `CAS_CLIENT_POOL_CAPACITY × 2` for the life of the process.
///
/// **Process-wide, not per-server**, and that is the same argument
/// [`refused_clients`] already makes: the resource that runs out — descriptors,
/// thread stacks, heap — is process-wide, so a per-server capacity would divide
/// a number whose whole meaning is that it is undivided. Two `BlockingCaServer`s
/// in one process share the one fd table, and must therefore share the one
/// bound. It also removes a teardown ordering this driver has no way to get
/// right: [`WorkerPool`]'s `Drop` joins every worker, and a worker inside a live
/// client body takes its `Stop` only when that client disconnects, so a
/// server-owned pool would need a registry of live sockets to shut first (what
/// the PVA server's `ConnRegistry` is for). A `static` pool is never dropped, so
/// there is no such ordering to state.
///
/// `CAS`: RTEMS truncates thread names at 16 bytes and the pool appends
/// `-{suffix} {index}`, so the longest name here, `CAS-client` and a
/// three-digit index, is 14.
static CAS_CLIENT_POOL: LazyLock<WorkerPool<2>> =
    LazyLock::new(|| WorkerPool::new("CAS", client_roster(), CAS_CLIENT_POOL_CAPACITY));

/// A blocking, thread-per-client CA TCP server.
///
/// Owns the listening socket and the database handed to every client
/// thread, whose policy cell gates them. Analogue of C `req_server` / the `CAS-TCP` accept thread
/// (`caservertask.c:62`).
pub struct BlockingCaServer {
    listener: TcpListener,
    db: Arc<PvDatabase>,
    tcp_port: u16,
    /// Read when the server is built, by `rsrv_init` for a serving.
    caps: ServerCaps,
    /// Whether [`serve`](Self::serve) accepts and the search responders
    /// answer; one for every listener of a
    /// [`BlockingCaServing`](super::blocking_serving::BlockingCaServing).
    run: Arc<RunControl>,
    /// The counters `casr` reads, shared by every listener of one
    /// [`BlockingCaServing`](super::blocking_serving::BlockingCaServing);
    /// the served-client count is their connect/disconnect delta (see
    /// [`active_connections`]).
    ///
    /// [`active_connections`]: Self::active_connections
    stats: Arc<ServerStats>,
}

/// What a serving shows its clients, which is nothing until its start runs.
/// One value for accept, search reply and beacon, where C keeps three
/// (`castcp_ctl`, `casudp_ctl`, `beacon_ctl`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Run {
    /// Started, showing nothing: no accept, no search reply, no beacon.
    Held,
    Running,
    /// Final: a stop before the run wins over it.
    Stopped,
}

impl Run {
    fn is_stopped(self) -> bool {
        self == Run::Stopped
    }
}

/// The one [`Run`] a serving's threads read, and the wake for those that
/// wait on it.
pub(crate) struct RunControl {
    state: Mutex<Run>,
    changed: Condvar,
    /// One per listener served under this run, opened with it, so the stop
    /// that ends the run opens nothing to wake its `accept`.
    wakers: Mutex<Vec<AcceptWaker>>,
    /// Shared by its search threads and its circuits.
    pub(crate) waiting: Arc<WaitingSearches>,
    /// `changed`, for a task.
    #[cfg(tokio_backend)]
    pub(crate) stopped: tokio::sync::Notify,
}

impl RunControl {
    /// A serving that shows nothing until [`run`](Self::run).
    pub(crate) fn held() -> Self {
        Self::new(Run::Held)
    }

    pub(crate) fn running() -> Self {
        Self::new(Run::Running)
    }

    #[cfg(test)]
    pub(crate) fn sharing(waiting: Arc<WaitingSearches>) -> Self {
        Self {
            waiting,
            ..Self::running()
        }
    }

    fn new(state: Run) -> Self {
        Self {
            state: Mutex::new(state),
            changed: Condvar::new(),
            wakers: Mutex::new(Vec::new()),
            waiting: Arc::default(),
            #[cfg(tokio_backend)]
            stopped: tokio::sync::Notify::new(),
        }
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, Run> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn state(&self) -> Run {
        *self.lock()
    }

    /// Looked at before each answer to a search. One sent later than this
    /// tells its client to dial a port that is closed, and the client then
    /// passes over this address, also for the server started next on it.
    pub(crate) fn is_running(&self) -> bool {
        self.state() == Run::Running
    }

    /// C `rsrv_run`.
    pub(crate) fn run(&self) {
        let mut state = self.lock();
        if *state == Run::Held {
            *state = Run::Running;
        }
        self.changed.notify_all();
    }

    /// Stop for good. Only the stop that ends a run dials its listeners,
    /// waking any `accept` parked in [`BlockingCaServer::serve`]: before the
    /// run nothing accepts. The dial neither opens a descriptor nor waits.
    /// `false` when it was stopped already.
    pub(crate) fn stop(&self) -> bool {
        let was = {
            let mut state = self.lock();
            let was = *state;
            *state = Run::Stopped;
            self.changed.notify_all();
            #[cfg(tokio_backend)]
            self.stopped.notify_waiters();
            was
        };
        if was == Run::Running {
            let wakers = self.wakers.lock().unwrap_or_else(|e| e.into_inner());
            for waker in wakers.iter() {
                let _ = waker.wake();
            }
        }
        !was.is_stopped()
    }

    /// Wait out [`Run::Held`]; `true` once running, `false` once stopped.
    fn wait_for_run(&self) -> bool {
        let state = self
            .changed
            .wait_while(self.lock(), |s| *s == Run::Held)
            .unwrap_or_else(|e| e.into_inner());
        *state == Run::Running
    }

    /// Wait until `iocRun` ends an `iocPause`; `false` once stopped.
    fn wait_out_pause(&self) -> bool {
        while pause::paused() {
            if self.sleep(pause::RECHECK) {
                return false;
            }
        }
        true
    }

    /// Sleep `period` or until stopped; `true` once stopped.
    fn sleep(&self, period: Duration) -> bool {
        let (state, _) = self
            .changed
            .wait_timeout_while(self.lock(), period, |s| !s.is_stopped())
            .unwrap_or_else(|e| e.into_inner());
        state.is_stopped()
    }
}

#[cfg(test)]
impl Default for RunControl {
    fn default() -> Self {
        Self::running()
    }
}

/// Stops its run when dropped.
#[cfg(tokio_backend)]
pub(crate) struct StopsRun(pub(crate) Arc<RunControl>);

#[cfg(tokio_backend)]
impl Drop for StopsRun {
    fn drop(&mut self) {
        self.0.stop();
    }
}

/// How many clients this process has refused for want of resources, ever.
///
/// Monotonic and process-wide, not per-server: the resource that runs out — the
/// target's thread and heap pool — is process-wide too, so a per-server count
/// would divide a number whose whole meaning is that it is undivided. Published
/// as a status PV by the RTEMS entry point, where a climbing value is the only
/// way an operator learns that clients are being turned away.
pub fn refused_clients() -> u64 {
    REFUSED_CLIENTS.load(Ordering::Relaxed)
}

impl BlockingCaServer {
    /// Bind the accept socket. The server does not start accepting until
    /// [`serve`](Self::serve) is called.
    pub fn bind<A: ToSocketAddrs>(addr: A, db: Arc<PvDatabase>) -> std::io::Result<Self> {
        let mut refused = std::io::Error::other("no address to listen on");
        for addr in addr.to_socket_addrs()? {
            match server_listener(addr) {
                Ok(l) => return Self::from_listener(l, db, Arc::new(ServerStats::default())),
                Err(e) => refused = e,
            }
        }
        Err(refused)
    }

    /// Serve on `listener`, already bound, counting clients into `stats`.
    pub fn from_listener(
        listener: TcpListener,
        db: Arc<PvDatabase>,
        stats: Arc<ServerStats>,
    ) -> std::io::Result<Self> {
        Self::with_run(
            listener,
            db,
            stats,
            ServerCaps::from_env(),
            Arc::new(RunControl::running()),
        )
    }

    /// [`from_listener`](Self::from_listener), accepting and answering
    /// searches only while `run` runs.
    pub(crate) fn with_run(
        listener: TcpListener,
        db: Arc<PvDatabase>,
        stats: Arc<ServerStats>,
        caps: ServerCaps,
        run: Arc<RunControl>,
    ) -> std::io::Result<Self> {
        // Two fallible calls, two different diagnoses — so they must not
        // collapse into one `io::Error` the caller then labels "cannot bind".
        // On RTEMS this is the difference that matters: `bind` succeeds while
        // `local_addr` returns InvalidInput, because the target's libc omits
        // the BSD `sin_len` byte. Reporting that as a bind failure sends the
        // reader after the wrong syscall.
        let addr = listener.local_addr().map_err(|e| {
            std::io::Error::new(
                e.kind(),
                format!("bind() succeeded; local_addr() on the listener failed: {e}"),
            )
        })?;
        let waker = AcceptWaker::new(addr).map_err(|e| {
            std::io::Error::new(
                e.kind(),
                format!("cannot open the socket that wakes accept() on {addr}: {e}"),
            )
        })?;
        run.wakers
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push(waker);
        let tcp_port = addr.port();
        Ok(Self {
            listener,
            db,
            tcp_port,
            caps,
            run,
            stats,
        })
    }

    /// The actual bound address (useful when binding to port 0).
    pub fn local_addr(&self) -> std::io::Result<SocketAddr> {
        self.listener.local_addr()
    }

    /// Clients currently being served.
    ///
    /// A count, not a limit. C rsrv has no connection limit at either of its
    /// refusal sites (`caservertask.c:1235-1250` and `:110-118` both refuse on
    /// a resource failure, never on a count), and neither do we — this exists
    /// so the number can be *reported*. It is the number the bring-up box
    /// measured the ceiling in: 142 concurrent, connection 143 refused by the
    /// libbsd socket zone with `ENFILE` and told nothing at all. This driver
    /// now stops at `CAS_CLIENT_POOL_CAPACITY`, one descriptor short of the
    /// wall, so the descriptor the next client needs to *hear why* is still
    /// there. Watching
    /// this climb is how an operator sees the wall coming.
    pub fn active_connections(&self) -> usize {
        self.stats.active_clients() as usize
    }

    /// The counters `casr` reads.
    pub fn stats(&self) -> Arc<ServerStats> {
        self.stats.clone()
    }

    /// Run the accept loop until [`shutdown`](Self::shutdown) is requested.
    /// Blocks the calling thread; run it on its own `std::thread`. A held
    /// server accepts nothing before it runs; one shut down first returns
    /// without accepting. On a thread that may not park, inside an async
    /// runtime of either flavour, it returns an error before anything else.
    ///
    /// Each accepted connection **borrows** its two threads — the C `camsgtask`
    /// receiver (`caservertask.c:109`) and its event sender — as one set from
    /// `CAS_CLIENT_POOL`; it creates none. Nobody joins a client, and a client
    /// returns its set when it disconnects. Borrowing is also the admission
    /// point: a set that cannot be borrowed is a client that cannot be served,
    /// and is refused through `refuse_client` with the socket still open.
    pub fn serve(&self) -> CaResult<()> {
        // A client job enters this thread's runtime only when it is
        // multi-thread (`InheritedRuntime`), so the flavour alone would decide
        // whether its clients may park; refusing here is one rule for both.
        if ParkToken::here().is_none() {
            return Err(CaError::Protocol(
                "blocking CA server: thread is inside an async runtime".into(),
            ));
        }
        // The band belongs to the loop, not to whoever spawned the thread:
        // `serve` is what actually blocks here, on every path that reaches it.
        //
        // On RTEMS this is not optional decoration. `POSIX_Init` lowers itself
        // to `RTEMS_MAXIMUM_PRIORITY - 1` (`epics-rtems-boot`'s
        // `rtems_init.c`, matching base's `libcom/RTEMS/posix/rtems_init.c`)
        // and RTEMS pthreads inherit their creator's parameters
        // (`cpukit/posix/src/pthreadattrdefault.c:49-58` (both `rtems` pins)), so a thread that
        // does not take a band of its own runs one level above idle. Base
        // escapes that by setting `PTHREAD_EXPLICIT_SCHED` at creation
        // (`osdThread.c:158-166`); `std::thread::Builder` cannot, so taking
        // the band at the top of the thread body is our equivalent — and a
        // loop that skipped it would be preempted by every client it accepts.
        let _ = enter_ioc_thread(CAS_TCP_PRIORITY);
        // C `req_server` registers with the watchdog before it signals
        // `castcp_startStopEvent` (`caservertask.c:67`, removed at `:127`).
        // Unbounded: this loop's normal state is parked in `accept`, which has
        // no deadline of its own.
        let _watched = epics_base_rs::runtime::taskwd::taskwd_insert(
            "CAS-TCP",
            epics_base_rs::runtime::taskwd::CheckIn::Unbounded,
            None,
        );
        if !self.run.wait_for_run() {
            return Ok(());
        }
        let left_writes = Arc::new(LeftWrites::default());
        let mut backoff = AcceptBackoff::new();
        // Read before every `accept` as well as after: a stop that lands while
        // the loop is away (serving, refusing, backing off) is seen here even if
        // its wake dial never reaches the queue — it can time out behind a full
        // backlog, and BSD stacks drop queued clients that reset. A stop between
        // this read and the `accept` itself still relies on the dial.
        while !self.run.state().is_stopped() {
            match self.listener.accept() {
                Ok((stream, _)) => {
                    backoff.accepted();
                    // A `shutdown()` wakes the blocking accept by dialing our
                    // own socket; the throwaway connection, or the queued
                    // client a full backlog hands over first, is dropped here.
                    if self.run.state().is_stopped() || !self.run.wait_out_pause() {
                        break;
                    }
                    let peer = match stream.peer_addr() {
                        Ok(p) => p,
                        Err(e) => {
                            tracing::warn!(
                                target: "epics_ca_rs::server::blocking",
                                error = %e, "blocking CA server: peer_addr failed, dropping connection"
                            );
                            continue;
                        }
                    };
                    let db = self.db.clone();
                    let tcp_port = self.tcp_port;
                    let caps = self.caps;
                    let stats = self.stats.clone();
                    let left_writes = left_writes.clone();
                    let run = self.run.clone();
                    // The single admission point. A client costs two threads,
                    // and it borrows both *together* — a client that could take
                    // the receiver and then wait for the event sender would, at
                    // capacity, wait on one nobody is going to release.
                    //
                    // This is also the only fallible step left before the client
                    // is served, which is what makes it the only place a refusal
                    // is owed. `AcquireError::AtCapacity` is "this process is
                    // full" (§5) and `SpawnFailed` is "this target is out of
                    // thread resources"; both mean this client cannot be served,
                    // so both go to the one refusal owner, which names the gate
                    // it was handed rather than re-deriving it from an error
                    // message.
                    //
                    // Note the socket is still held here, un-moved, precisely so
                    // there is something to refuse *with*: a refusal after
                    // `accept` that says nothing is the silent close this
                    // driver's `refuse_client` exists to remove.
                    let leased = match CAS_CLIENT_POOL.acquire() {
                        Ok(set) => set,
                        Err(e) => {
                            refuse_client(peer, &e, |frame| {
                                send_refusal(&stream, stats.clone(), frame)
                            });
                            continue;
                        }
                    };
                    let (lease, [client_worker, event_worker]) = leased;
                    // The band and the stack class are the `client` role's, taken
                    // once when the worker thread was created (`client_roster`),
                    // not per client — so unlike a fresh `Builder::spawn` there
                    // is nothing here that can fail and nothing the body has to
                    // remember to do.
                    //
                    // `run_detached`: nobody joins a CA client. The worker itself
                    // announces a panic through `errlog`, and the event job is
                    // joined inside `handle_client_blocking` before this body
                    // returns. `_lease` is declared first so it drops last — the
                    // set goes back only after the client body has returned.
                    client_worker.run_detached(format!("CA client {peer}"), move || {
                        let _lease = lease;
                        // Held for the whole client: its `Drop` returns the
                        // slot however this job ends, panic included.
                        let _slot = ClientSlot::take(stats.clone(), peer);
                        let mut state =
                            ClientState::new(tcp_port, db.clone(), Some(stats.clone()), caps);
                        state.left_writes = left_writes;
                        state.searches = CircuitSearches::new(run);
                        if let Err(e) =
                            handle_client_blocking(event_worker, stream, peer, state, db, stats)
                        {
                            tracing::debug!(
                                target: "epics_ca_rs::server::blocking",
                                %peer, error = %e,
                                "blocking CA client ended with error"
                            );
                        }
                    });
                }
                Err(e) => {
                    if self.run.state().is_stopped() {
                        break;
                    }
                    tracing::warn!(
                        target: "epics_ca_rs::server::blocking",
                        error = %e, "blocking CA accept failed"
                    );
                    // The failed connection is still queued, so returning to
                    // `accept()` with no delay spins at 100% CPU exactly when
                    // the machine is out of fds or memory. See the module docs
                    // on `runtime::accept` for why the loop always retries:
                    // C `rsrv` never leaves this loop, and an IOC that stops
                    // accepting for good is worse than one that keeps trying.
                    thread::sleep(backoff.failed());
                }
            }
        }
        Ok(())
    }

    /// Ask the accept loop to stop and unblock it. Idempotent. Also stops the
    /// UDP name-search responder ([`serve_udp_search`](Self::serve_udp_search)),
    /// which reads the same run state between its short-capped `recv_from`
    /// calls.
    pub fn shutdown(&self) {
        self.run.stop();
    }

    /// The advertised CA TCP port — the value SEARCH replies carry so a
    /// client knows where to open the circuit.
    pub fn tcp_port(&self) -> u16 {
        self.tcp_port
    }

    /// Run the blocking UDP name-search responder on the calling thread until
    /// [`shutdown`](Self::shutdown) is requested. Blocks; run it on its own
    /// `std::thread` (a real IOC runs it alongside [`serve`](Self::serve)).
    /// Analogue of the C `CAS-UDP` thread (`cast_server`, `cast_server.c:113`).
    /// Bind `socket` with [`bind_udp_search`].
    ///
    /// Scope: one socket that receives and replies. `BlockingCaServing`
    /// serves an interface's broadcast companion and the beacons beside it.
    /// Same-source FIONREAD coalescing IS applied
    /// (C `cast_server.c:268-281`): a burst of same-peer search datagrams is
    /// batched into one reply datagram, and a held batch is flushed early when
    /// the next datagram comes from a different peer (`cast_server.c:205-214`).
    /// SEARCH replies are byte-identical to the async responder because both
    /// drive the shared `udp::parse_search_datagram` and shape via
    /// `SearchReplyBatch`.
    pub fn serve_udp_search(&self, socket: UdpSocket) -> CaResult<()> {
        // Same rule as `serve`, and the same reason: the loop that blocks owns
        // its band, because inheritance from `POSIX_Init` would otherwise put
        // it one level above idle on the target.
        self.serve_udp_responder(&socket, &socket, "CAS-UDP")
    }

    /// [`serve_udp_search`](Self::serve_udp_search) receiving on `recv` and
    /// replying on `reply`: C's `CAS-UDP2` reads the broadcast socket and
    /// answers through the interface's `conf->udp` (`cast_server.c:127-146`).
    /// `role` names the watchdog row, as C names the thread.
    pub(crate) fn serve_udp_responder(
        &self,
        recv: &UdpSocket,
        reply: &UdpSocket,
        role: &str,
    ) -> CaResult<()> {
        let _ = enter_ioc_thread(CAS_UDP_PRIORITY);
        let cfg = crate::server::addr_list::from_env()?;
        handle_udp_search_blocking(
            recv,
            reply,
            role,
            &cfg.ignore_addrs,
            self.db.clone(),
            self.tcp_port,
            &self.run,
        )
    }
}

/// How many clients this server has refused for want of resources, ever.
///
/// The number [`refused_clients`] reports over CA, and the ordinal each refusal
/// record carries. Nothing reads it to decide whether to print: every refusal is
/// announced, so the count of refusal records on the console *is* the count of
/// refusals, and an operator never has to know a schedule to read one.
static REFUSED_CLIENTS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// The words one refusal is reported with, on the wire and on the console.
///
/// Built from the gate, not from an error's `Display`, so the two refusals
/// cannot converge on the same text as the process ages or as `std`'s errno
/// mapping changes. Each arm names the remedy, because that is the whole reason
/// an operator needs the two told apart:
///
/// * at capacity → the bound, which is the number to raise;
/// * out of reservation → the target is short of memory for another client's
///   threads, and the switch that says how much it may have;
/// * spawn failed → what the target said, which is a memory problem and has
///   nothing to do with the bound (it was never reached).
///
/// `worker pool at capacity` is kept verbatim from the pre-fix wording: it is
/// the string in the on-target consoles, so an operator's existing grep still
/// finds a refusal.
fn refusal_reason(cause: &AcquireError) -> String {
    let gate = match cause {
        AcquireError::AtCapacity { capacity } => {
            format!("worker pool at capacity: {capacity} concurrent clients")
        }
        // Deliberately the pool's own words: the three numbers and the name of
        // the switch that moves them are the whole remedy, and restating them
        // here is how they drift apart.
        AcquireError::OutOfReservation { .. } => cause.to_string(),
        AcquireError::SpawnFailed(e) => format!("cannot create a client thread: {e}"),
        AcquireError::ShuttingDown => "the server is shutting down".to_string(),
    };
    format!("CAS: no resources for a new client ({gate})")
}

/// Refuse an accepted client that the server has no resources to serve:
/// tell the peer, tell the operator, then close.
///
/// The single owner of that transition. Every site that abandons a connection
/// because a thread could not be created passes through here; none writes its
/// own refusal frame or its own console line. `send` exists because the two
/// sites hold the socket differently — the accept loop owns a bare
/// `TcpStream`, the connection body shares one `Arc<TcpStream>` behind
/// `send_lock` — and *only* that differs between them.
///
/// # Why this exists at all
///
/// Without it the connection is accepted, the CA VERSION handshake completes
/// (the client's own send succeeds — the socket is real), and the server then
/// closes with no reply and no console output. Measured on target: an
/// operator sees clients failing to connect against an IOC that reports
/// nothing wrong. That is the worst of the available failure modes, because
/// nothing distinguishes it from a network fault.
///
/// # Parity
///
/// C refuses in `create_client` (`rsrv/caservertask.c:1241-1251`): it
/// pre-checks `osiSufficentSpaceInPool(sizeof(struct client) + MAX_TCP)`,
/// and on failure calls `epicsSocketDestroy(sock)` **plus**
/// `epicsPrintf("CAS: no space in pool for a new client ...")`. The message is
/// the part that matters — `epicsPrintf` reaches the console unconditionally.
/// C also names *which* check refused, in the message and nowhere else: its two
/// `create_client` refusals differ only by `(below max block thresh)` versus
/// `(alloc failed)`, and its third (`caservertask.c:117`) is a distinct string
/// again. So "the gate is named in the text" is C's answer too; what is ours
/// alone is that the text is now generated from the gate rather than from an
/// error's prose.
///
/// Two deliberate differences:
///
/// * The gate is thread creation, not a pool pre-check. `osiSufficentSpaceInPool`
///   has no portable equivalent in `std`, and on this target the binding
///   resource *is* the 1 MiB stack the client thread needs — so the allocation
///   that can fail is the one we already perform, and its failure is a truer
///   admission signal than any estimate.
/// * We also tell the *peer*. C does not, but the protocol allows it and a
///   silent close is what made this invisible: `CA_PROTO_ERROR` carrying
///   `ECA_ALLOCMEM` reaches libca's `exceptionRespAction` →`defaultExcep`
///   (`cac.cpp:1079-1117`, `1004-1015`), which raises the status with our
///   context string on the client. The dispatch is by command code alone
///   (`cac::executeResponse`, `cac.cpp:1206-1218`) — there is no
///   version-verified gate — so this is legible from either site, including
///   the accept-loop one where the circuit never got its VERSION reply.
///
/// # Why both gates send `ECA_ALLOCMEM`, and why that is not a choice
///
/// The two admission gates mean different things and need different remedies
/// ([`AcquireError`]), but the status *field* cannot carry which one it was.
/// The constraint is libca's, not ours: `ca_client_context::vSignal`
/// (`ca_client_context.cpp:410-416`) ends every default-handler exception with
///
/// ```text
/// if (!(ca_status & CA_M_SUCCESS) &&
///     CA_EXTRACT_SEVERITY(ca_status) != CA_K_WARNING) { errlogFlush(); abort(); }
/// ```
///
/// so any status whose severity is not `CA_K_WARNING` **aborts a client that
/// has not installed its own exception handler** — which is every `caget`,
/// `camonitor` and IOC client by default. `ECA_MAXIOC` ("Maximum simultaneous
/// IOC connections exceeded", `caerr.h:86`) is the one code that says exactly
/// what the capacity gate means, and it is `CA_K_ERROR`; sending it would turn
/// a refusal into a client crash. No `CA_K_WARNING` code means "server full",
/// so `ECA_ALLOCMEM` (`CA_K_WARNING`, and true of both gates in the sense that
/// a resource ran out) stays for both.
///
/// What carries the gate is the diagnostic string, and it reaches the client:
/// `defaultExcep` passes it as the exception's `Context:` line
/// (`cac.cpp:1010-1013`, `%.400s`). So the distinction is on the wire, in the
/// only field that can hold it — see [`refusal_reason`].
fn refuse_client(peer: SocketAddr, cause: &AcquireError, send: impl FnOnce(&[u8])) {
    let nth = REFUSED_CLIENTS.fetch_add(1, Ordering::Relaxed) + 1;
    let reason = refusal_reason(cause);

    // Tell the peer. The echoed header is a synthetic CA_PROTO_VERSION: the
    // client has sent nothing we are answering, and `defaultExcep` is what
    // index 0 of libca's exception jump table selects (`cac.cpp:96-97`).
    let echo = CaHeader::new(CA_PROTO_VERSION);
    let frame = crate::server::tcp::build_ca_error_frame(
        &echo,
        crate::protocol::ECA_ALLOCMEM,
        0xFFFF_FFFF,
        &reason,
        CA_MINOR_VERSION,
    );
    send(&frame);

    // Tell the operator: one record, on one sink, for every refusal.
    //
    // # Invariant
    //
    // MUST: each refusal produce exactly one console record, carrying its
    // ordinal. MUST NOT: any refusal be sampled away, and MUST NOT: one
    // refusal produce two records that a reader has to reconcile.
    //
    // Both halves were broken and the E8 target run measured both. This used to
    // announce on `errlog` only when the ordinal was a power of two, *and* emit
    // an ungated `tracing::warn!` beside it. On the 1024M guest that put 8 WARN
    // lines and 4 `errlog` lines on the console for 8 refusals; on the 2048M
    // guest, 4 and 3. Neither number is the refusal count unless you already
    // know which sink follows which rule — and the `errlog` stream, the one an
    // EPICS operator reads, understated the wall by half.
    //
    // The sampling bought nothing it was meant to buy. Its purpose was to keep
    // a retrying client from flooding a serial console, but the `warn!` beside
    // it was ungated and reached that same console through
    // `runtime::log::install_console_subscriber` — so the console already paid
    // one line per refusal and the schedule only suppressed the *second* line.
    // One record per refusal is therefore also strictly less console traffic
    // than what this replaced, and there is no rate to trade against.
    //
    // `errlog` is the surviving sink because it is C's `epicsPrintf` /
    // `errlogPrintf` seam (`rsrv/caservertask.c:117`, `:1248`, `:1255`, all
    // three unconditional — C throttles the *accept loop* with a 15 s sleep,
    // never the message) and because it reaches the console with or without a
    // `tracing` subscriber, and an RTEMS IOC binary installs none. An
    // application that wants every refusal adds an errlog listener. Nothing the
    // `warn!` carried is lost: its `peer` and `nth` are in this line, and its
    // `error` is `reason`'s parenthesised tail.
    epics_base_rs::runtime::log::errlog_sev_vprintf(
        epics_base_rs::runtime::log::ErrlogSevEnum::Major,
        format_args!("{reason} — refused {peer} (refusal #{nth})\n"),
    );
}

/// The refusal's wire leg. The socket never becomes a circuit, but its frame
/// is server output all the same, so it goes through the `bytes_out` owner.
fn send_refusal(stream: &TcpStream, stats: Arc<ServerStats>, frame: &[u8]) {
    use std::io::Write;
    let activity = CircuitActivity::new(Some(stats));
    let mut wire = MarkingWrites {
        sock: stream,
        activity: &activity,
    };
    let _ = wire.write_all(frame);
    let _ = wire.flush();
    let _ = stream.shutdown(std::net::Shutdown::Both);
}

/// Bind a blocking UDP name-search responder socket. Raw `libc` throughout
/// (no `socket2`), so the socket-option path builds for RTEMS. SO_REUSEADDR +
/// SO_REUSEPORT go on a configured port, as C
/// `epicsSocketEnableAddressUseForDatagramFanout` (`caservertask.c:629`), in
/// the order `epics_base_rs::net::bind_fanout` gives against the bind. On
/// unix port 0 takes none: a number the server picks is its own, as for the
/// async responder set (`udp::SetPlan::role_at`).
pub fn bind_udp_search(addr: SocketAddrV4) -> std::io::Result<UdpSocket> {
    bind_udp_search_socket(addr)
}

#[cfg(unix)]
fn set_reuse_opt(fd: std::os::fd::RawFd, opt: libc::c_int) -> std::io::Result<()> {
    let one: libc::c_int = 1;
    // SAFETY: `fd` is a valid open socket; `one` outlives the call; the size
    // matches a `c_int` option value.
    let rc = unsafe {
        libc::setsockopt(
            fd,
            libc::SOL_SOCKET,
            opt,
            &one as *const libc::c_int as *const libc::c_void,
            std::mem::size_of::<libc::c_int>() as libc::socklen_t,
        )
    };
    if rc != 0 {
        return Err(std::io::Error::last_os_error());
    }
    Ok(())
}

#[cfg(unix)]
fn bind_udp_search_socket(addr: SocketAddrV4) -> std::io::Result<UdpSocket> {
    use std::os::fd::AsRawFd;
    let socket = UdpSocket::from(epics_base_rs::runtime::socket::os_socket(
        libc::AF_INET,
        libc::SOCK_DGRAM,
        libc::IPPROTO_UDP,
    )?);
    let fd = socket.as_raw_fd();
    // Build sockaddr_in via zeroed to avoid touching platform-specific fields
    // (`sin_len`/`sin_zero`); s_addr and sin_port are network byte order.
    // SAFETY: `sockaddr_in` is a plain-old-data C struct; all-zero is a valid
    // initial value.
    let mut sin: libc::sockaddr_in = unsafe { std::mem::zeroed() };
    sin.sin_family = libc::AF_INET as libc::sa_family_t;
    sin.sin_port = addr.port().to_be();
    sin.sin_addr = libc::in_addr {
        s_addr: u32::from(*addr.ip()).to_be(),
    };
    let bind = || {
        // SAFETY: `sin` is a fully-initialized sockaddr_in; the length is
        // exact.
        let rc = unsafe {
            libc::bind(
                fd,
                &sin as *const libc::sockaddr_in as *const libc::sockaddr,
                std::mem::size_of::<libc::sockaddr_in>() as libc::socklen_t,
            )
        };
        if rc != 0 {
            return Err(std::io::Error::last_os_error());
        }
        Ok(())
    };
    if addr.port() == 0 {
        bind()?;
    } else {
        epics_base_rs::net::bind_fanout(
            addr.port(),
            epics_base_rs::net::PortOrigin::Configured,
            || {
                set_reuse_opt(fd, libc::SO_REUSEADDR)?;
                set_reuse_opt(fd, libc::SO_REUSEPORT)
            },
            bind,
        )?;
    }
    Ok(socket)
}

#[cfg(not(unix))]
fn bind_udp_search_socket(addr: SocketAddrV4) -> std::io::Result<UdpSocket> {
    // Non-Unix host: plain bind with no pre-bind reuse. RTEMS is Unix-family,
    // so the shared-port path above is the one that matters for the target.
    UdpSocket::bind(addr)
}

/// Send one already-shaped SEARCH-reply datagram to `dst` over the blocking
/// socket, while `run` runs. A send failure is logged, never fatal — C
/// `cast_server` keeps serving after a send error (`caserverio.c:214-222`).
fn send_udp_reply(run: &RunControl, socket: &UdpSocket, dst: SocketAddr, payload: &[u8]) {
    if !run.is_running() {
        return;
    }
    if let Err(e) = socket.send_to(payload, dst) {
        tracing::warn!(
            target: "epics_ca_rs::server::blocking",
            %dst, error = %e, "blocking UDP SEARCH-reply send failed"
        );
    }
}

/// Flush the held coalescing batch (if any) to the peer it was accumulated
/// for, clearing both the batch and its owner address. Called at a recv-queue
/// drain and on idle. `batch_addr` is `Some` exactly when the
/// batch may hold replies, so gating on it keeps "held replies ⟹ known owner"
/// true by construction.
fn flush_held_batch(
    run: &RunControl,
    socket: &UdpSocket,
    batch: &mut SearchReplyBatch,
    batch_addr: &mut Option<SocketAddr>,
) {
    if let Some(dst) = batch_addr.take() {
        if let Some(dg) = batch.take_reply() {
            send_udp_reply(run, socket, dst, &dg);
        }
    }
}

/// Serve CA UDP name searches received on `socket`, replying on `reply`
/// while `run` runs, and dropping any from a source in `ignore`
/// (`casIgnoreAddrs`), until it stops. C
/// `cast_server` (`cast_server.c:113`): `recvfrom`, decode VERSION + SEARCH,
/// `sendto` the reply. The decode/respond core is the shared
/// [`udp::parse_search_datagram`]; only the socket I/O is blocking-specific,
/// so replies are byte-identical to the async responder.
///
/// FIONREAD batch-up (C `cast_server.c:268-281`): the `SearchReplyBatch` is
/// held across datagrams and flushed only when the recv queue drains
/// (FIONREAD == 0 or errors); a same-source search burst thus coalesces into
/// one reply datagram. A held batch is flushed early when the next datagram
/// arrives from a different peer (`cast_server.c:205-214`), and on idle.
fn handle_udp_search_blocking(
    socket: &UdpSocket,
    reply: &UdpSocket,
    role: &str,
    ignore: &[std::net::Ipv4Addr],
    db: Arc<PvDatabase>,
    tcp_port: u16,
    run: &RunControl,
) -> CaResult<()> {
    const IDLE_WAIT: Duration = Duration::from_millis(200);
    if ParkToken::here().is_none() {
        return Err(CaError::Protocol(
            "blocking UDP responder: thread is inside an async runtime".into(),
        ));
    }
    let answers_from = reply.local_addr();
    // C `cast_server` reaches the watchdog through `casAttachThreadToClient`
    // (`cast_server.c:151`), the same call its TCP siblings make — the UDP
    // name-search thread is a registered task there too. One entry per call
    // is C's one entry per `CAS-UDP`/`CAS-UDP2` thread, named by the
    // interface it answers from. Unbounded: the loop parks in `recv_from`.
    let _watched = epics_base_rs::runtime::taskwd::taskwd_insert(
        match &answers_from {
            Ok(a) => format!("{role} {}", a.ip()),
            Err(_) => role.to_string(),
        },
        epics_base_rs::runtime::taskwd::CheckIn::Unbounded,
        None,
    );
    let mut deferred = Deferred::new(
        run.waiting.clone(),
        answers_from.map_or(std::net::Ipv4Addr::UNSPECIFIED.into(), |a| a.ip()),
    );
    // The lookups that wait. This thread is the only executor here, so it
    // polls them between datagrams.
    let mut lookups = FuturesUnordered::new();
    let mut reader = DatagramReader::new(socket, IDLE_WAIT).map_err(CaError::Io)?;
    // 64 KB = IPv4 max datagram, matching the async responder's recv buffer.
    let mut buf = vec![0u8; 64 * 1024];

    // The coalescing batch persists across datagrams so a same-source search
    // burst yields ONE reply datagram — C `cast_server.c:268-281` drains the
    // recv queue (FIONREAD) into a single `cas_send_dg_msg`. `batch_addr` is
    // the peer the held batch belongs to (C `client->addr`); it is `Some`
    // exactly when `batch` may hold replies.
    let mut batch = SearchReplyBatch::default();
    let mut batch_addr: Option<SocketAddr> = None;

    while !run.state().is_stopped() {
        if let Some(Some(places)) = udp::next_found(&mut lookups).now_or_never() {
            for place in places {
                let (peer, dg) = place.reply(tcp_port);
                send_udp_reply(run, reply, peer, &dg);
            }
        }
        // Cap each read so the loop can observe a stop, and an answered
        // lookup, between datagrams. C `cast_server` blocks in `recvfrom`
        // forever; the cap is otherwise transparent to the protocol.
        reader
            .set_wait(match lookups.is_empty() {
                true => IDLE_WAIT,
                false => Duration::from_millis(10),
            })
            .map_err(CaError::Io)?;
        let (len, src) = match reader.read(|socket| socket.recv_from(&mut buf)) {
            Ok(Some(v)) => v,
            // Idle cap fired: the recv queue is drained, so flush any held
            // batch (C flushes on FIONREAD == 0) and re-check `run`.
            Ok(None) => {
                flush_held_batch(run, reply, &mut batch, &mut batch_addr);
                continue;
            }
            // C `cast_server.c:170-178`: any recv error but EINTR is printed,
            // then the responder sleeps 1 s and keeps receiving.
            Err(ref e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(e) => {
                tracing::warn!(target: "epics_ca_rs::server::udp", "CAS: UDP recv error: {e}");
                thread::sleep(Duration::from_secs(1));
                continue;
            }
        };
        // A start shows clients nothing until it runs, so a search before
        // then is dropped, as is one during an `iocPause` (`cast_server.c:192`)
        // or from a `casIgnoreAddrs` source (`cast_server.c:182-189`); both still reach the FIONREAD flush.
        let ignored = matches!(src, SocketAddr::V4(v4) if ignore.contains(v4.ip()));
        if !ignored && run.is_running() && !pause::paused() {
            // Peer-change flush (C `cast_server.c:205-214`): a held batch belongs
            // to its source; if this datagram is from a different peer, flush the
            // held batch to the old peer before adopting the new one.
            if let Some(prev) = batch_addr {
                if prev != src {
                    if let Some(dg) = batch.take_reply() {
                        send_udp_reply(run, reply, prev, &dg);
                    }
                }
            }
            batch_addr = Some(src);

            // The shared UDP decode, into the held batch. Over-threshold
            // sub-batches come back in `ready` and go out immediately to this
            // datagram's source (C `cas_send_dg_msg` flushes each full batch as
            // it fills).
            let mut ready: Vec<Vec<u8>> = Vec::new();
            udp::parse_search_datagram(
                &buf[..len],
                &db,
                tcp_port,
                src,
                &mut batch,
                &mut ready,
                &mut deferred,
            );
            for dg in &ready {
                send_udp_reply(run, reply, src, dg);
            }
            lookups.extend(deferred.drain().map(DeferredSearch::resolve));
        }

        // FIONREAD batch-up gate (C `cast_server.c:268-281`): flush the held
        // batch only when the recv queue is drained (or FIONREAD errors);
        // otherwise hold so the next same-source datagram coalesces into it.
        match blocking_io::pending_bytes(socket) {
            Ok(0) | Err(_) => flush_held_batch(run, reply, &mut batch, &mut batch_addr),
            Ok(_) => { /* more datagrams pending: hold to coalesce */ }
        }
    }
    Ok(())
}

/// `WouldBlock` / `TimedOut` from a blocking read mean the read timeout fired
/// (`SO_RCVTIMEO`, set portably via `std`'s `set_read_timeout`).
fn is_read_timeout(kind: std::io::ErrorKind) -> bool {
    matches!(
        kind,
        std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
    )
}

/// The sending end of C `client->send` (`server.h:80`): the circuit's socket
/// and what its [`Outbox`] holds. Both writers append complete frames to that
/// one buffer and send it under this lock, so the wire order of their frames
/// is the order they were appended in.
pub(crate) struct SendBuf<W = TcpStream> {
    sock: Arc<W>,
    activity: Arc<CircuitActivity>,
    /// The error of the send that failed, once one has. The drain went with
    /// it, so what is staged afterwards is discarded.
    staged: std::io::Result<OutboxDrain>,
}

/// A circuit write that reports what went out to the circuit's
/// [`CircuitActivity`].
struct MarkingWrites<'a, W> {
    sock: W,
    activity: &'a CircuitActivity,
}

impl<W: Write> Write for MarkingWrites<'_, W> {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        let n = self.sock.write(buf)?;
        self.activity.sent(n);
        Ok(n)
    }

    fn flush(&mut self) -> std::io::Result<()> {
        self.sock.flush()
    }
}

impl<W> SendBuf<W>
where
    for<'a> &'a W: Write,
{
    fn new(sock: Arc<W>, activity: Arc<CircuitActivity>, staged: OutboxDrain) -> Self {
        Self {
            sock,
            activity,
            staged: Ok(staged),
        }
    }

    /// C `cas_send_bs_msg`: everything staged, in order. Wrapped in
    /// [`crate::server::send::RetryTransient`] so an `EINTR` or an `ENOBUFS`
    /// retries the unsent remainder instead of ending the client, which is
    /// what C's send loop does under the same `SEND_LOCK`. A failure is told
    /// to nobody: it ends the sending, and what was received is served.
    fn send(&mut self) {
        let Ok(drain) = &mut self.staged else { return };
        let mut batch = drain.take();
        let mut wire = RetryTransient(MarkingWrites {
            sock: &*self.sock,
            activity: &self.activity,
        });
        let sent = batch.pieces().try_for_each(|piece| wire.write_all(&piece));
        match sent {
            Ok(()) => batch.written(),
            Err(e) => {
                drop(batch);
                self.staged = Err(e);
            }
        }
    }

    /// C `client->disconnect`: how the circuit ends, once a send failed.
    fn lost(&self) -> Option<CaResult<()>> {
        let error = self.staged.as_ref().err()?;
        Some(socket_end(copy_error(error)))
    }
}

/// Send everything both writers have staged.
fn send_staged<W>(send_lock: &Mutex<SendBuf<W>>)
where
    for<'a> &'a W: Write,
{
    send_lock.lock().expect("CA send-lock poisoned").send();
}

/// C `cas_copy_in_header`'s flush (`caserverio.c:280-286`): a frame that does
/// not fit sends what is buffered first, so the thread that stages it waits
/// for the socket rather than growing the buffer.
fn make_room<W>(outbox: &Outbox, send_lock: &Mutex<SendBuf<W>>, len: usize)
where
    for<'a> &'a W: Write,
{
    if !outbox.fits(len) {
        send_staged(send_lock);
    }
}

/// The CAS-event thread's end of the circuit's send buffer.
struct EventSendBuf<W = TcpStream> {
    outbox: Outbox,
    send_lock: Arc<Mutex<SendBuf<W>>>,
}

impl<W> super::tcp::EventSink for EventSendBuf<W>
where
    for<'a> &'a W: Write,
{
    fn stage(&mut self, frame: PooledFrame) {
        make_room(&self.outbox, &self.send_lock, frame.len());
        self.outbox.push(frame);
    }

    fn stage_with(
        &mut self,
        hdr_len: usize,
        len_hint: usize,
        build: impl FnOnce(&mut FrameBuf) -> Option<CaHeader>,
    ) {
        make_room(&self.outbox, &self.send_lock, len_hint);
        self.outbox
            .frame_with(hdr_len, len_hint, Credit::none(), build);
    }

    fn send(&mut self) {
        send_staged(&self.send_lock);
    }
}

/// Take the client lock on the thread `park` was taken on.
fn lock_client<'a>(
    client: &'a tokio::sync::Mutex<ClientState>,
    park: &ParkToken,
) -> tokio::sync::MutexGuard<'a, ClientState> {
    park.block_on(client.lock())
}

/// Wait out a postponed request with the client lock let go, as pcas lets
/// `casClientMutex` go when `processMsg` returns with the request held, then
/// have the event thread retire what a destroy left before the request runs
/// again: a destroy signals the postponing PV before its wake-up reaches the
/// event thread. Returns the lock taken again, and where the request picks up
/// ([`Blocked::into_resume`]).
fn resume_after<'a>(
    guard: tokio::sync::MutexGuard<'a, ClientState>,
    client: &'a tokio::sync::Mutex<ClientState>,
    mut blocked: Blocked,
    ev_tx: &mpsc::UnboundedSender<EventTaskControl>,
    park: &ParkToken,
) -> (tokio::sync::MutexGuard<'a, ClientState>, Resume) {
    drop(guard);
    park.block_on(blocked.signalled());
    let (ack, swept) = tokio::sync::oneshot::channel();
    if ev_tx.send(EventTaskControl::Sweep(ack)).is_ok() {
        let _ = park.block_on(swept);
    }
    (lock_client(client, park), blocked.into_resume())
}

/// Serve one CA client over a blocking `TcpStream`. C `camsgtask`
/// (`camsgtask.c:41`).
///
/// Runs on the `client` worker of the set the accept loop borrowed for this
/// client; `event_worker` is the other one, and this function is the only thing
/// that may dispatch on it. Taken by value, so a caller cannot run the event
/// task on a worker it did not lease, and cannot serve a client on half a set.
/// `state` is the circuit its server made for this client.
fn handle_client_blocking(
    event_worker: Worker,
    stream: TcpStream,
    peer: SocketAddr,
    mut state: ClientState,
    db: Arc<PvDatabase>,
    stats: Arc<ServerStats>,
) -> CaResult<()> {
    // Every request this thread serves parks it on a handler, and nothing it
    // runs enters a runtime, so whether it may park is asked once, here.
    let park = ParkToken::here().ok_or_else(|| {
        CaError::Protocol("blocking CA driver: client thread is inside an async runtime".into())
    })?;
    // C `create_client` sets both of these and refuses the client —
    // `destroy_client`, `return NULL` — when either `setsockopt` fails
    // (`caservertask.c:1445`, `:1456`), so neither is best-effort here. The
    // hosted driver sets KEEPALIVE in `tcp::accept_loop` through `socket2`,
    // which does not build for the embedded triples, so on this path the
    // option comes from `runtime::socket` instead.
    //
    // # What KEEPALIVE does NOT do
    //
    // It does not bound a client that stops reading. That claim used to stand
    // here and it is false on rtems-libbsd, read at its declared pin under
    // `freebsd/sys/netinet/` (these lines are the same at both series):
    //
    // * A peer that stops reading advertises a zero window, which runs the
    //   PERSIST timer, not the keepalive one. And the keepalive timer defers
    //   ITSELF while traffic arrives: `tcp_timer_keep` recomputes
    //   `idletime = ticks - t_rcvtime` and, below `TP_KEEPIDLE`, re-arms for
    //   the remainder instead of probing (`tcp_timer.c:400-410` (both `rtems-libbsd` pins)). A
    //   zero-window peer keeps ACKing our window probes, so it never expires.
    // * The persist timer's own drop needs `t_rxtshift >= V_tcp_retries &&
    //   ticks - t_rcvtime >= tcp_maxpersistidle` (`tcp_timer.c:516-524` (both `rtems-libbsd` pins);
    //   `V_tcp_retries` defaults to `TCP_MAXRXTSHIFT`, `:220`) — but
    //   `t_rcvtime = ticks` is refreshed by EVERY inbound segment
    //   (`tcp_input.c:1597` (both `rtems-libbsd` pins)), and those probe ACKs are inbound segments. A
    //   peer that answers and never reads refreshes it forever. The keepalive
    //   drop test reads the same field (`tcp_timer.c:422-423` (both `rtems-libbsd` pins)), so neither
    //   timer can reap it.
    // * `tcp_maxpersistidle = TCPTV_KEEP_IDLE` (`tcp_subr.c:1534` (both `rtems-libbsd` pins)), which is
    //   why the two are easy to mistake for one another.
    //
    // So nothing in the stack reaps this client: `SendBuf::send` parks in
    // `write` under the send lock until the peer reads or resets. C parks in
    // `send` under `SEND_LOCK` for exactly as long, so the BEHAVIOUR here is
    // C-faithful and is deliberately left alone; only the rationale was wrong.
    // The only bound is `EPICS_CAS_INACTIVITY_TMO` below, off unless set, as C
    // has none.
    // (Measured on rtems-libbsd.)
    stream.set_nodelay(true).map_err(CaError::Io)?;
    epics_base_rs::runtime::socket::enable_keepalive(&stream).map_err(CaError::Io)?;
    // `None` (the cap turned off) leaves the socket in pure blocking mode, as C
    // `camsgtask` blocks in `recv` with no idle cap.
    // `set_read_timeout` sets SO_RCVTIMEO on Unix (incl. RTEMS) and is portable
    // to Windows, unlike the former raw-libc helper.
    let cap = crate::server::tcp::inactivity_timeout();
    stream.set_read_timeout(cap).map_err(CaError::Io)?;

    // One socket, two roles: a blocking read handle owned by this thread, and
    // a write handle behind the SEND_LOCK, so the monitor thread (S1c) can
    // write while this thread blocks on read — the C camsgtask / CAS-event
    // split.
    //
    // The split is made by SHARING one `TcpStream` through an `Arc`, not by
    // duplicating the descriptor. `try_clone` is `fcntl(F_DUPFD_CLOEXEC)`, and
    // on RTEMS 6 that cannot work for a socket: the RTEMS 6 kernel's `fcntl`
    // has no `F_DUPFD_CLOEXEC` case at all, so it falls to
    // `default: errno = EINVAL` (`cpukit/libcsupport/src/fcntl.c:146-220` at
    // the `rtems_6` pin -- the RTEMS 7 kernel DOES handle it, at `:173-175`,
    // so this ban rests on the series we ship, not on RTEMS in general).
    //
    // That 7-vs-6 split is this project's own, and it has a reachable end.
    // RTEMS 7's `fcntl` handles `F_DUPFD_CLOEXEC` because of four commits we
    // authored on the kernel's `main` -- `7043f23ba0` (add
    // `fcntl(F_DUPFD_CLOEXEC)`), `1e5da72852` (honour the descriptor minimum
    // of `F_DUPFD`), `4bb46046ad` (`F_DUP2FD` onto a free descriptor) and
    // `6b52a0c22d` (`dup2()` onto a descriptor that is not open). All four
    // are ancestors of the `rtems` pin; none is an ancestor of `rtems_6`. So
    // the kernel half of the ban is not a permanent property of RTEMS 6 --
    // it is a backport nobody has done, and it lapses the day those four
    // land on `6`, exactly as the libbsd half already lapsed.
    //
    // The second half of the old rationale here -- that plain `F_DUPFD` also
    // fails, because `duplicate_iop` calls the file's `open_h`
    // (`cpukit/libcsupport/src/fcntl.c:47-79` at the `rtems_6` pin, the call
    // at `:67`) and libbsd's
    // socket `open_h` is `rtems_bsd_sysgen_open_error` -- is NO LONGER TRUE
    // at either declared libbsd pin: `nodeops.open_h` is `rtems_bsd_sysgen_dup`
    // (`rtems-bsd-syscall-api.c:139-140` (both `rtems-libbsd` pins)), a real dup through
    // `fget`/`finstall`, installed on an accepted socket at `:299-301`.
    // `rtems_bsd_sysgen_open_error` is still defined but no handler table
    // names it. The measured ENXIO below predates that change
    // (libbsd `c86cbc57` / `08d8e275`, 2026-07-28, ancestors of both pins).
    //
    // Measured on the target BEFORE that libbsd change: `dup`, `F_DUPFD` and
    // `F_DUPFD_CLOEXEC` all fail on an accepted socket while `F_DUPFD` on
    // `/dev/console` succeeds. `impl Read/Write for &TcpStream` gives the same
    // two roles with one descriptor, on every target and every series, which
    // is why the sharing stands whatever the stack does about dup.
    // C `casAttachThreadToClient` registers the thread that is about to run
    // this client's message loop (`caservertask.c:1323`), and `destroy_client`
    // removes it (`:1064`). Unbounded: the loop is parked in `read` between
    // frames, and a quiet client is not a fault.
    let _watched = epics_base_rs::runtime::taskwd::taskwd_insert(
        format!("CAS-client {peer}"),
        epics_base_rs::runtime::taskwd::CheckIn::Unbounded,
        None,
    );

    let stream = Arc::new(stream);
    let reader: &TcpStream = &stream;
    let activity = Arc::new(CircuitActivity::new(Some(stats)));
    let (outbox, drain) = outbox::channel();
    let send_lock = Arc::new(Mutex::new(SendBuf::new(
        stream.clone(),
        activity.clone(),
        drain,
    )));
    state.apply_connection_identity(peer, None, None);

    // C `create_tcp_client` (`caservertask.c:1526`) sends an unsolicited
    // CA_PROTO_VERSION as the first server frame; libca treats every received
    // frame as a liveness beat, so send it before the read loop.
    {
        let mut hdr = CaHeader::new(CA_PROTO_VERSION);
        hdr.count = CA_MINOR_VERSION;
        outbox.push(hdr.to_bytes().to_vec());
        let mut greeting = send_lock.lock().expect("CA send-lock poisoned");
        greeting.send();
        if let Some(end) = greeting.lost() {
            return end;
        }
    }

    // The CAS-event monitor thread — the analogue of C `event_task`
    // (`dbEvent.c:1016`): a SECOND thread per client that blocks on this
    // client's monitor queues and, when `db_post_events` posts an update, writes
    // it to the socket under the SAME `send_lock` this read/dispatch thread
    // drains its command replies under (C `client->lock` serializes `camsgtask`
    // + `event_task`, `server.h:83`). It has no async runtime either:
    // `run_event_task` is an async fn driven by `park_on`; its readers suspend
    // on the runtime-agnostic `EvQue` wake (a `Notify`) and are woken
    // cross-thread by `db_post_events`.
    //
    // It runs on the `event` worker of this client's leased set, whose stack
    // class and band are the role's (`client_roster`). Pooled, so this dispatch
    // is infallible: the thread already exists, so there is no per-client
    // creation left to fail here. That used to be the failure that mattered most
    // — the receiver was already running and the VERSION frame above had already
    // gone out, so a client could be accepted, handshake, and then be closed in
    // silence — and it is gone rather than handled: admission moved up to the
    // accept loop's one `acquire`, which refuses *before* any of this runs.
    let (ev_tx, ev_rx) = mpsc::unbounded_channel::<EventTaskControl>();
    let sink = EventSendBuf {
        outbox: outbox.clone(),
        send_lock: send_lock.clone(),
    };
    let event_user = state.event_user();
    let event_minor = state.circuit_minor();
    // The channel table and what changes with it, under the lock pcas calls
    // `casClientMutex`: this thread holds it for each batch of requests
    // (`casStrmClient.cc:117`), the event thread to retire what a destroy left
    // (`eventSysProcess`, `casCoreClient.h:173-177`).
    let client = Arc::new(tokio::sync::Mutex::new(state));
    // Subscribed before any channel exists, so no destroy and no access
    // change goes unseen.
    let table = ClientTable {
        client: client.clone(),
        changes: table_changes(
            db.pv_destroyed_events(),
            epics_base_rs::server::access_security::subscribe_asg_changes(),
        ),
        outbox: outbox.clone(),
        peer,
    };
    let event_job = event_worker.run(move || {
        // C `event_task` registers itself (`dbEvent.c:1027`) and removes on the
        // way out (`:1093`). Unbounded: it parks on this client's monitor
        // queues, and a client whose PVs are quiet posts nothing.
        let _watched = epics_base_rs::runtime::taskwd::taskwd_insert(
            format!("CAS-event {peer}"),
            epics_base_rs::runtime::taskwd::CheckIn::Unbounded,
            None,
        );
        let task = run_event_task(event_user, ev_rx, table, sink, event_minor);
        if block_on_sync(task).is_err() {
            tracing::error!(
                target: "epics_ca_rs::server::blocking",
                %peer,
                "CAS-event thread future not blockable (unexpected on a runtime-less thread)"
            );
        }
    });

    // Run the read/dispatch loop in a closure so the producer teardown + event-
    // thread join below runs on EVERY exit path (EOF, peer-disconnect, idle,
    // handler error) — C ends `camsgtask` AND its `event_task` together on a
    // client disconnect, with no leaked thread.
    let result: CaResult<()> = (|| {
        let mut accumulated = RecvAccumulator::new();
        let mut buf = vec![0u8; 8192];
        let mut input = CircuitInput::Open;

        loop {
            // C `camsgtask.c:47`.
            if pause::paused() {
                send_staged(&send_lock);
                break;
            }
            // C `camsgtask.c:52-67`: before blocking in `recv`, flush accumulated
            // replies only when the socket has no more bytes pending (FIONREAD ==
            // 0) or FIONREAD errors; otherwise hold them so replies to pipelined
            // commands batch into one write. `cas_send_bs_msg(client, TRUE)` is
            // this drain. The per-command drain that used to run at the loop
            // bottom is gone — a single request/response still flushes here on the
            // next iteration (the client is then idle, so FIONREAD == 0), while a
            // pipelined burst coalesces into one write.
            match blocking_io::pending_bytes(reader) {
                // More bytes pending: hold to coalesce pipelined replies, up to
                // a send.
                Ok(1..) if outbox.has_room() => {}
                _ => {
                    let mut send = send_lock.lock().expect("CA send-lock poisoned");
                    send.send();
                    if let Some(end) = send.lost() {
                        input.note_lost(end);
                    }
                }
            }
            if let Some(end) = input.over(None) {
                return end;
            }

            let n = match RetryTransient(reader).read(&mut buf) {
                Ok(0) => break, // graceful EOF
                Ok(n) => {
                    activity.received(n);
                    n
                }
                // Peer vanished mid-session (RST / broken pipe / truncated) is a
                // clean disconnect, not a server error — same rule as
                // `handle_client` (`is_peer_disconnect`).
                Err(ref e) if is_peer_disconnect(e.kind()) => break,
                Err(ref e) if is_read_timeout(e.kind()) => {
                    // SO_RCVTIMEO only wakes the read: bytes written since it
                    // was armed leave the rest of the cap to run.
                    if let Some(left) = cap.and_then(|cap| activity.idle_remaining(cap)) {
                        reader.set_read_timeout(Some(left)).map_err(CaError::Io)?;
                        continue;
                    }
                    tracing::warn!(
                        target: "epics_ca_rs::server::blocking",
                        %peer, "CA client idle (SO_RCVTIMEO), closing"
                    );
                    break;
                }
                Err(e) => return Err(CaError::Io(e)),
            };
            // The single growth point, shared with the async driver. `accept`
            // runs C's drain preamble (`camessage.c:2375-2384` — bytes owed to
            // an already-refused message are discarded before any header
            // parsing) and enforces the accumulation ceiling before appending,
            // so neither this loop nor the peer decides how large this buffer
            // gets.
            match accumulated.accept(&buf[..n]) {
                Admit::Parse => {}
                Admit::Draining => continue,
                Admit::Overflow(cap) => {
                    log_circuit(peer, format_args!("receive buffer past {cap} bytes"));
                    break;
                }
            }

            // Every protocol gate between "a header parsed" and "dispatch
            // this message" belongs to `RecvAccumulator::next_message`, which
            // `handle_client` calls too. This loop cannot see the individual
            // tests, reorder them, skip one, or move the parse cursor itself
            // — which is what stopped the two loops carrying two
            // hand-maintained lists that drift. Before this, the misalignment
            // gate existed only in the async loop, so a misaligned frame here
            // was dispatched and then advanced the cursor off an 8-byte
            // boundary, mis-framing every later message for the life of the
            // circuit.
            //
            // The batch runs under the client lock, as pcas `processMsg` holds
            // `casClientMutex` across its input (`casStrmClient.cc:117`).
            let mut guard = lock_client(&client, &park);
            loop {
                let next = accumulated.next_message(guard.client_minor_version());
                // For a message that is there, not behind the last one: what a
                // batch leaves staged goes out once the pause is looked for.
                if !matches!(next, Gate::NeedMore) && !outbox.has_room() {
                    // The answers in the queue wait for the event thread, which
                    // takes the client lock to retire a channel.
                    drop(guard);
                    let _ = park.block_on(outbox.make_room(async {
                        send_staged(&send_lock);
                        Ok(())
                    }));
                    guard = lock_client(&client, &park);
                }
                let c = &mut *guard;
                let (hdr, payload) = match next {
                    Gate::NeedMore => break,
                    Gate::Deliver { hdr, payload } => (hdr, payload),
                    Gate::Refuse(err) => {
                        // C `RSRV_OK`: the peer keeps every channel and
                        // subscription it holds; only this message is lost.
                        report_gate_error(&outbox, c, peer, &err);
                        continue;
                    }
                    Gate::TearDown { error, reason } => {
                        // C `RSRV_ERROR`: send what C sends, flush it, close.
                        if let Some(err) = error {
                            report_gate_error(&outbox, c, peer, &err);
                        }
                        send_staged(&send_lock);
                        print_forcing_disconnect(peer);
                        return Err(reason);
                    }
                    Gate::Discard => {
                        // The rate policy dropped it. The cursor is already
                        // past the message, so this is just the next one.
                        continue;
                    }
                    Gate::RateLimited { strikes } => {
                        log_circuit(
                            peer,
                            format_args!("rate limit: {strikes} messages discarded in a row"),
                        );
                        return Ok(());
                    }
                };

                // Every opcode is answered by the handler `dispatch_message`'s
                // arm for it calls; the shortcuts below only skip that future.
                let ran = if hdr.cmmd == CA_PROTO_READ || hdr.cmmd == CA_PROTO_READ_NOTIFY {
                    match on_read(&hdr, c, &db, &outbox) {
                        Ok(ReadStep::Done) => Ok(()),
                        Ok(ReadStep::Park(read)) => {
                            let delivery = SubscriptionDelivery::HandOff;
                            park.block_on(c.park_read(&delivery, hdr.cid, read));
                            Ok(())
                        }
                        Err(e) => Err(e),
                    }
                } else if hdr.cmmd == CA_PROTO_EVENT_ADD {
                    let delivery = SubscriptionDelivery::HandOff;
                    on_event_add(&hdr, &payload, c, &outbox, peer, None, &delivery)
                } else if hdr.cmmd == CA_PROTO_EVENT_CANCEL {
                    on_event_cancel(&hdr, c, &outbox, peer, None)
                } else {
                    // `park` drives the handler: it may only suspend on runtime-agnostic
                    // tokio::sync locks (DB / PV / ACF), Ready on the first
                    // poll for a local record. C `camsgtask` never blocks on
                    // an async put callback (`dbNotify.c` callDone fires later
                    // on a background thread): the handler hands it to the
                    // event thread, which writes the WRITE_NOTIFY reply.
                    // A postponed request blocks this thread, which reads
                    // nothing more, until the PV or the channel's previous
                    // put callback signals; then it is served again (pcas
                    // `S_casApp_postponeAsyncIO`) and a put callback resumes
                    // where it waited. The event thread keeps sending
                    // meanwhile.
                    let mut postponed: Option<Blocked> = None;
                    loop {
                        let mut resume = None;
                        if let Some(blocked) = postponed.take() {
                            let picked_up;
                            (guard, picked_up) =
                                resume_after(guard, &client, blocked, &ev_tx, &park);
                            match picked_up {
                                Resume::Dispatch => {}
                                Resume::Put(put) => resume = Some(put),
                                Resume::Reply(frame) => {
                                    outbox.push(frame);
                                    break Ok(());
                                }
                            }
                        }
                        let c = &mut *guard;
                        let delivery = SubscriptionDelivery::HandOff;
                        // Each branch matches its own result in place: merged
                        // into one before the match, the outcome is copied
                        // twice more on every WRITE.
                        let dispatched = if resume.is_some()
                            || hdr.cmmd == CA_PROTO_WRITE
                            || hdr.cmmd == CA_PROTO_WRITE_NOTIFY
                        {
                            start_reply_owner(&hdr, c, &outbox, &delivery);
                            let head = match resume {
                                Some(put) => park
                                    .block_on(resume_write(&hdr, &payload, put, c, &db, &outbox)),
                                None => {
                                    park.block_on(serve_write_head(&hdr, &payload, c, &db, &outbox))
                                }
                            };
                            match head {
                                Ok(outcome) => finish_write(outcome, c, &outbox, &delivery),
                                Err(e) => break Err(e),
                            }
                        } else {
                            match park.block_on(dispatch_message(
                                &hdr, &payload, c, &db, &outbox, peer, None, delivery,
                            )) {
                                Ok(dispatched) => dispatched,
                                Err(e) => break Err(e),
                            }
                        };
                        match dispatched {
                            Dispatched::Done => break Ok(()),
                            Dispatched::Postponed(blocked) => {
                                send_staged(&send_lock);
                                postponed = Some(blocked);
                            }
                        }
                    }
                };
                if let Err(e) = ran {
                    // Ship anything an earlier handler in this burst (or this
                    // handler's own error frame) queued, then end the circuit
                    // (C RSRV_ERROR).
                    send_staged(&send_lock);
                    print_forcing_disconnect(peer);
                    return Err(e);
                }
            }
            // The reply drain lives at the loop top (FIONREAD-gated), not here —
            // holding replies until the socket drains is the C batch-up rule
            // (`camsgtask.c:52-67`). The only in-body drain is the handler-error
            // path above, which flushes queued frames before ending the circuit.
        }

        Ok(())
    })();

    // Every exit path cancels the circuit's subscriptions before its event
    // task is told to exit, C `destroy_tcp_client` (`caservertask.c:1221-1226`),
    // and frees the reads that task still waits for.
    {
        let mut ending = lock_client(&client, &park);
        ending.free_parked_reads();
        ending.cancel_all_subscriptions(peer, None);
    }
    // Dropping the control sender ends `run_event_task`; join so the event
    // worker is finished with this client before its set can be handed to
    // another (C `db_close_events` + `event_task` exit). The pool would not
    // re-idle the set until this job returned even if the join were forgotten —
    // a running job holds the set — but joining here is what makes the C
    // ordering hold: this client's event task is over before its receiver is.
    drop(ev_tx);
    let _ = event_job.join();
    result
}

#[cfg(test)]
#[path = "send_buf_tests.rs"]
mod send_buf_tests;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::{
        CA_PROTO_CLEAR_CHANNEL, CA_PROTO_CLIENT_NAME, CA_PROTO_CREATE_CHAN, CA_PROTO_ECHO,
        CA_PROTO_EVENTS_OFF, CA_PROTO_EVENTS_ON, CA_PROTO_HOST_NAME, CA_PROTO_SEARCH, ECA_TOLARGE,
    };
    use crate::server::tcp::{
        SubscriptionOutcome, WriteHeadOutcome, register_subscription, serve_write_head,
    };
    use fact_budget::with_read_timeout;
    use source_guard::{Comments, production};
    use std::sync::atomic::AtomicUsize;

    /// Privileged port 1: no test can bind it, so a datagram sent there is
    /// refused. A freed ephemeral port can be taken by a concurrent test.
    const DEAD_PORT: u16 = 1;

    /// The refusal must reach the peer as a protocol message, not as a bare
    /// close. Measured on target, a client past the ceiling completed its
    /// VERSION send and then saw the socket go away with nothing on it.
    #[test]
    fn a_refused_client_is_told_why_before_the_socket_closes() {
        use std::io::Read;
        use std::net::{Ipv4Addr, TcpListener as StdTcpListener};

        let listener = StdTcpListener::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind loopback");
        let addr = listener.local_addr().expect("local addr");
        let mut client = TcpStream::connect(addr).expect("connect");
        client
            .set_read_timeout(Some(Duration::from_secs(5)))
            .expect("client read timeout");
        let (mut server, peer) = listener.accept().expect("accept");

        refuse_client(
            peer,
            &AcquireError::SpawnFailed(std::io::Error::new(
                std::io::ErrorKind::OutOfMemory,
                "cannot allocate the client thread stack",
            )),
            |frame| {
                use std::io::Write;
                let _ = server.write_all(frame);
                let _ = server.flush();
                let _ = server.shutdown(std::net::Shutdown::Both);
            },
        );

        // The socket was shut down, so this terminates rather than hanging —
        // which is itself the assertion that the refusal completed.
        let mut got = Vec::new();
        client.read_to_end(&mut got).expect("read the refusal");

        assert!(
            got.len() >= 2 * CaHeader::SIZE,
            "expected a CA_PROTO_ERROR (header + echoed header), got {} bytes",
            got.len()
        );
        assert_eq!(
            u16::from_be_bytes([got[0], got[1]]),
            crate::protocol::CA_PROTO_ERROR,
            "the refusal must be a CA_PROTO_ERROR frame"
        );
        // `available` (bytes 12..16 of the response header) carries the status.
        let status = u32::from_be_bytes([got[12], got[13], got[14], got[15]]);
        assert_eq!(
            status,
            crate::protocol::ECA_ALLOCMEM,
            "the status must say the server ran out of resources"
        );
        // The echoed request header is a synthetic CA_PROTO_VERSION, which is
        // what selects libca's `defaultExcep` (cac.cpp:96).
        assert_eq!(
            u16::from_be_bytes([got[16], got[17]]),
            CA_PROTO_VERSION,
            "the echoed header must index libca's default exception handler"
        );
        let text = String::from_utf8_lossy(&got[2 * CaHeader::SIZE..]);
        assert!(
            text.contains("no resources for a new client"),
            "the diagnostic string must reach the client: {text:?}"
        );
    }

    /// The refusal frame is counted in `bytes_out` like any circuit's bytes.
    #[test]
    fn a_refusal_counts_its_frame_in_bytes_out() {
        use std::io::Read;
        use std::net::{Ipv4Addr, TcpListener as StdTcpListener};

        let listener = StdTcpListener::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind loopback");
        let mut client = TcpStream::connect(listener.local_addr().unwrap()).expect("connect");
        client
            .set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("client read timeout");
        let (server, peer) = listener.accept().expect("accept");
        let stats = Arc::new(ServerStats::default());

        refuse_client(
            peer,
            &AcquireError::AtCapacity {
                capacity: CAS_CLIENT_POOL_CAPACITY,
            },
            |frame| send_refusal(&server, stats.clone(), frame),
        );

        let mut got = Vec::new();
        client.read_to_end(&mut got).expect("read the refusal");
        assert!(!got.is_empty(), "the refusal frame reached the client");
        assert_eq!(stats.bytes_out.load(Ordering::Relaxed), got.len() as u64);
    }

    /// The diagnostic string of a refusal frame, as a client reads it.
    ///
    /// Skips the response header and the echoed request header; what remains is
    /// the NUL-padded message libca hands to its exception handler as the
    /// `Context:` line.
    fn refusal_frame_text(cause: &AcquireError) -> String {
        let mut frame = Vec::new();
        refuse_client(
            "127.0.0.1:5064".parse().expect("literal peer address"),
            cause,
            |bytes| frame = bytes.to_vec(),
        );
        assert_eq!(
            u32::from_be_bytes([frame[12], frame[13], frame[14], frame[15]]),
            crate::protocol::ECA_ALLOCMEM,
            "the status must stay ECA_ALLOCMEM for both gates: it is the only \
             CA_K_WARNING code for an exhausted resource, and a non-warning \
             severity aborts a default-handler libca client \
             (ca_client_context.cpp:410-416)"
        );
        String::from_utf8_lossy(&frame[2 * CaHeader::SIZE..])
            .trim_end_matches('\0')
            .to_string()
    }

    /// # Invariant
    ///
    /// MUST: a refusal say which admission gate refused, and say it in the one
    /// wire field that can carry it. MUST NOT: the capacity gate and the
    /// thread-spawn gate produce the same refusal text.
    ///
    /// The two need opposite remedies — raise the bound versus give the target
    /// memory — and one image can reach either wall depending on how much
    /// memory its target has. The status code cannot separate them (see
    /// [`refuse_client`]), so the diagnostic must, and it must carry the
    /// *bound* — a capacity refusal that does not say what the capacity is
    /// tells an operator nothing they can act on.
    #[test]
    fn each_admission_gate_names_itself_and_its_remedy_in_the_refusal() {
        let at_capacity = refusal_frame_text(&AcquireError::AtCapacity {
            capacity: CAS_CLIENT_POOL_CAPACITY,
        });
        let spawn_failed = refusal_frame_text(&AcquireError::SpawnFailed(
            std::io::Error::from_raw_os_error(11),
        ));

        assert_ne!(
            at_capacity, spawn_failed,
            "the two gates must not read the same on the wire"
        );
        assert!(
            at_capacity.contains(&CAS_CLIENT_POOL_CAPACITY.to_string()),
            "a capacity refusal must name the bound it hit — that number is the \
             remedy: {at_capacity:?}"
        );
        assert!(
            !spawn_failed.contains(&CAS_CLIENT_POOL_CAPACITY.to_string()),
            "a target that refused a thread has nothing to do with the pool's \
             bound, which was never reached: {spawn_failed:?}"
        );
        assert!(
            spawn_failed.contains("client thread"),
            "a spawn refusal must say the target refused a thread, not imply a \
             configured limit: {spawn_failed:?}"
        );
    }

    /// Counts the `tracing` events emitted on the thread that installs it with
    /// `with_default`, so no concurrently-running test can add to its count.
    struct RefusalRecorder {
        events: Arc<AtomicUsize>,
    }

    impl tracing::Subscriber for RefusalRecorder {
        fn enabled(&self, _meta: &tracing::Metadata<'_>) -> bool {
            true
        }
        fn max_level_hint(&self) -> Option<tracing::level_filters::LevelFilter> {
            Some(tracing::level_filters::LevelFilter::TRACE)
        }
        fn event(&self, _event: &tracing::Event<'_>) {
            self.events.fetch_add(1, Ordering::Relaxed);
        }
        fn new_span(&self, _s: &tracing::span::Attributes<'_>) -> tracing::span::Id {
            tracing::span::Id::from_u64(1)
        }
        fn record(&self, _s: &tracing::span::Id, _v: &tracing::span::Record<'_>) {}
        fn record_follows_from(&self, _s: &tracing::span::Id, _f: &tracing::span::Id) {}
        fn enter(&self, _s: &tracing::span::Id) {}
        fn exit(&self, _s: &tracing::span::Id) {}
    }

    /// # Invariant
    ///
    /// MUST: every refusal produce exactly one console record. MUST NOT: a
    /// refusal be sampled away, and MUST NOT: one refusal produce two records.
    ///
    /// Both halves are asserted here, because either one alone makes the
    /// console's refusal count a number an operator cannot read: a sampled
    /// `errlog` stream, which is the one an EPICS operator reads, understates
    /// the wall with no notice that it has.
    ///
    /// Seven is deliberate: it is not a power of two and it spans three of
    /// them, so a power-of-two sampling schedule cannot satisfy this by
    /// coincidence.
    #[test]
    fn every_refusal_produces_exactly_one_console_record() {
        const REFUSALS: usize = 7;

        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }

        let elsewhere = Arc::new(AtomicUsize::new(0));
        let recorder = RefusalRecorder {
            events: elsewhere.clone(),
        };

        // A peer no other test refuses: errlog is process-wide.
        let peer: SocketAddr = "192.0.2.7:5064".parse().expect("literal peer address");
        let capture = epics_base_rs::runtime::log::ErrlogCapture::start();
        tracing::subscriber::with_default(recorder, || {
            for _ in 0..REFUSALS {
                refuse_client(
                    peer,
                    &AcquireError::AtCapacity {
                        capacity: CAS_CLIENT_POOL_CAPACITY,
                    },
                    // The peer leg is not under test here; refusing with a
                    // discarded frame keeps this off the network entirely.
                    |_frame| {},
                );
            }
        });
        let errlog = capture
            .finish()
            .iter()
            .filter(|l| l.contains(&format!("refused {peer} ")))
            .count();

        assert_eq!(
            errlog, REFUSALS,
            "every refusal must reach the operator: {errlog} of {REFUSALS} refusals \
             produced an errlog record. A refusal that is not announced is \
             invisible at exactly the moment an operator is reading the console \
             to find out why clients stopped connecting.",
        );
        assert_eq!(
            elsewhere.load(Ordering::Relaxed),
            0,
            "one refusal is one record: {} record(s) landed off the errlog \
             sink, so the console carries two accounts of the same event under \
             two emission rules and neither one is the refusal count",
            elsewhere.load(Ordering::Relaxed),
        );
    }

    /// A bind failure must not be described as a `local_addr` failure, nor
    /// the reverse. `BlockingCaServer::bind` makes two fallible calls, and on
    /// RTEMS they fail for opposite reasons: `bind` succeeds while
    /// `local_addr` returns InvalidInput (the target libc omits the BSD
    /// `sin_len` byte). Collapsing both into "cannot bind" is what sent the
    /// bring-up debugging the wrong syscall.
    ///
    /// Only the bind direction is forceable on Linux; the `local_addr`
    /// direction cannot be provoked on this host, so its labelling is proven
    /// by inspection of the `map_err` and not by this test.
    #[epics_macros_rs::epics_test]
    async fn a_bind_failure_is_not_reported_as_a_local_addr_failure() {
        use std::net::TcpListener as StdTcpListener;

        // Hold an ephemeral port so the real bind below must fail.
        let held = StdTcpListener::bind((std::net::Ipv4Addr::LOCALHOST, 0)).expect("held port");
        let taken = held.local_addr().expect("held addr");

        let db = Arc::new(PvDatabase::new());
        // `expect_err` would need `Debug` on the server type; match instead.
        let msg = match BlockingCaServer::bind(taken, db) {
            Ok(_) => panic!("binding an occupied port must fail"),
            Err(e) => e.to_string(),
        };
        assert!(
            !msg.contains("local_addr"),
            "a bind() failure must not be blamed on local_addr(): {msg}"
        );
    }

    /// A number the responder picked is its own: a same-user socket that sets
    /// the fanout options before its bind, as rsrv and pvxs do, cannot join it.
    #[cfg(unix)]
    #[test]
    fn a_responder_on_a_chosen_port_refuses_a_fanout_socket() {
        let first = bind_udp_search(SocketAddrV4::new(std::net::Ipv4Addr::LOCALHOST, 0))
            .expect("first responder");
        let port = first.local_addr().expect("local addr").port();
        let err = bind_udp_search(SocketAddrV4::new(std::net::Ipv4Addr::LOCALHOST, port))
            .expect_err("a fanout socket joined a chosen number");
        assert_eq!(err.kind(), std::io::ErrorKind::AddrInUse);
    }

    /// The CA server's threads are the ones that scale with client count, so
    /// an unstated stack size here is what sets the target's first ceiling.
    ///
    /// Two threads per client at std's RTEMS default of 2 MiB is 4 MiB a
    /// client; the classes C actually uses (`epicsThreadStackBig` for
    /// `CAS-client` at `rsrv/caservertask.c:109-111`, `epicsThreadStackMedium`
    /// for the event task at `db/dbEvent.c:1117`) come to 1.5 MiB on a 32-bit
    /// target.
    ///
    /// It also bans the API that has no class to state. `std::thread::spawn`
    /// cannot express a stack size at all, so a site using it does not *fail*
    /// the `Builder` check above — it is invisible to it. Same defect, a
    /// different anchor, and this is the file where the threads that scale with
    /// client count live. `epics-base-rs`'s
    /// `every_thread_in_this_crate_states_a_stack_size` has carried this half
    /// since the classes were introduced; these two files did not.
    ///
    /// The two per-client threads no longer have a `Builder` of their own to
    /// carry a class: they are pool workers, created once from
    /// [`client_roster`], and the pool is what calls `Builder::stack_size` (with
    /// `role.stack`). So for this file the class is stated in the roster, and
    /// that is what is checked here — the `Builder` scan below covers the
    /// entry-point threads, which are still created directly.
    ///
    /// Fails today, on Linux, with no cross toolchain.
    #[test]
    fn every_ca_server_thread_states_a_stack_size() {
        let files = [
            ("server/blocking.rs", include_str!("blocking.rs")),
            (
                "server/blocking_serving.rs",
                include_str!("blocking_serving.rs"),
            ),
            (
                "bin/realtime-ca-ioc.rs",
                include_str!("../bin/realtime-ca-ioc.rs"),
            ),
        ];

        let mut unclassified = Vec::new();
        let mut checked = 0usize;
        for (label, src) in files {
            let prod = production(src, Comments::Strip);
            for (n, after) in prod.split("thread::Builder::new()").skip(1).enumerate() {
                checked += 1;
                let chain = after.split(".spawn(").next().unwrap_or("");
                if !chain.contains(".stack_size(") {
                    unclassified.push(format!("{label} (Builder #{})", n + 1));
                }
            }
            // The classless API. Needle split so this guard does not match
            // itself in the file it is written in.
            let bare = concat!("thread", "::spawn(");
            for (n, line) in prod.lines().enumerate() {
                let t = line.trim_start();
                if t.starts_with("//") {
                    continue;
                }
                if t.contains(bare) && !t.contains("Builder") {
                    unclassified.push(format!("{label}:{} (bare spawn)", n + 1));
                }
            }
        }

        assert!(
            checked >= 3,
            "expected the CA entry point's Builder sites, found {checked} — \
             did a file move? update this guard's file list"
        );
        assert!(
            unclassified.is_empty(),
            "these CA threads inherit std's 2 MiB default on RTEMS: {unclassified:?}"
        );

        // The per-client half, which has no `Builder` here to scan: both
        // classes are stated once, in the roster the pool creates its workers
        // from. A role added or a class dropped there is two threads per client
        // at std's 2 MiB RTEMS default, which is the ceiling this guard is about.
        let prod = production(include_str!("blocking.rs"), Comments::Strip);
        let roster = {
            let at = prod
                .find("fn client_roster()")
                .expect("client_roster moved; update this guard");
            &prod[at..]
        };
        let roster = &roster[..roster.find("\n}").expect("client_roster body")];
        // Every role states a class — checked by counting declarations against
        // roles, not by naming the classes. Naming them is what this guard used
        // to do (`Big` for the receiver, from C's
        // `epicsThreadGetStackSize(epicsThreadStackBig)`,
        // `caservertask.c:109-111`), and it was the wrong invariant: the class
        // has to be chosen from the measured high-water on every target this
        // roster serves, not copied from C's name. The
        // reasoning for the current choice is on `client_roster` itself. What
        // must not regress is a role with no class at all, which is two threads
        // per client at std's 2 MiB default.
        let roles = roster.matches("WorkerRole {").count();
        let classes = roster.matches("stack: StackSizeClass::").count();
        assert_eq!(
            classes, roles,
            "every per-client worker role must state a stack class: {roles} \
             roles, {classes} classes"
        );
        assert!(roles >= 2, "the roster lost a role: {roles}");
    }

    /// The RTEMS IOC installs a console subscriber before it does anything
    /// else worth reporting.
    ///
    /// Without it every diagnostic in the process — the refusals below, the
    /// database, the runtime — is a `tracing` event with no subscriber, which
    /// is *discarded*. Measured on target: an IOC at its client ceiling
    /// produced an entirely empty console. This guard is the reason a future
    /// edit to the entry point cannot quietly restore that.
    #[test]
    fn the_rtems_ioc_is_not_mute() {
        let prod = production(include_str!("../bin/realtime-ca-ioc.rs"), Comments::Strip);
        assert!(
            prod.contains("install_console_subscriber("),
            "realtime-ca-ioc installs no tracing subscriber: every diagnostic it \
             and its server emit is discarded"
        );
    }

    /// Admission is one fallible step, at one place, with one refusal behind it.
    ///
    /// A CA client costs two threads. It used to *create* both, and either
    /// creation could fail — the receiver in the accept loop, the event task
    /// after the VERSION frame had already gone out — so the guard here counted
    /// creations and demanded a refusal per creation. Both threads are borrowed
    /// now, as one set, from a single `acquire` in the accept loop: there is one
    /// fallible step left, it happens while the socket is still open and
    /// un-moved, and it is the only place a refusal can be owed.
    ///
    /// So the shape being pinned is stronger than the old count: **zero**
    /// per-client thread creations in this file, **one** admission point, **one**
    /// refusal owner, and a refusal on that point's only failure path. A second
    /// `acquire` here would be a client able to hold half a set; a `Builder`
    /// would be the per-accept creation the pool exists to remove.
    #[test]
    fn client_admission_is_one_acquire_with_one_refusal_behind_it() {
        let prod = production(include_str!("blocking.rs"), Comments::Strip);

        assert_eq!(
            prod.matches("thread::Builder::new()").count(),
            0,
            "this driver must create no thread per client: both run on workers \
             borrowed from `CAS_CLIENT_POOL`, which is the per-accept creation \
             whose RTEMS residue never comes back"
        );
        assert_eq!(
            prod.matches("CAS_CLIENT_POOL.acquire()").count(),
            1,
            "there must be exactly one admission point: a second one is a \
             client that can hold part of a set while it waits for the rest"
        );
        assert_eq!(
            prod.matches("run_detached(").count(),
            1,
            "the client body is dispatched onto its `client` worker exactly \
             once — the pooled replacement for the old per-client spawn"
        );

        // `refuse_client(` also matches its own definition; subtract it.
        let definitions = prod.matches("fn refuse_client(").count();
        let calls = prod.matches("refuse_client(").count() - definitions;
        assert_eq!(definitions, 1, "there must be exactly one refusal owner");
        assert_eq!(
            calls, 1,
            "{calls} refusal(s) for one admission point: a failed `acquire` \
             that does not reach the owner closes the socket in silence"
        );
    }

    /// # Invariant
    ///
    /// MUST: every CA server thread takes its scheduling band **and** its OS
    /// name through `enter_ioc_thread`, on the thread itself, before it runs
    /// any server work. MUST NOT: any CA server thread run at the priority it
    /// inherited from `POSIX_Init`.
    ///
    /// `enter_ioc_thread` is the single owner of that transition, and both
    /// halves are load-bearing on the target and unobservable off it:
    ///
    /// * **Band.** RTEMS pthreads inherit their creator's scheduling
    ///   parameters (`cpukit/posix/src/pthreadattrdefault.c:49-58` (both `rtems` pins), and `std`
    ///   never calls `pthread_attr_setinheritsched`), and the boot shim runs
    ///   `POSIX_Init` at `RTEMS_MAXIMUM_PRIORITY - 1`. A thread that skips the
    ///   prologue therefore does not run "at the default" — it runs one level
    ///   above idle.
    /// * **Name.** `std` calls the platform `pthread_setname_np` from
    ///   `Builder::spawn` only on hosted targets, and RTEMS is not one, so a
    ///   name set with `Builder::name` never reaches the kernel and the thread
    ///   is anonymous in a task listing. `apply_to_current_thread` sets the
    ///   band without the name, so it is asserted *absent* rather than merely
    ///   uncounted.
    ///
    /// Four threads, four bands, but now only two of the calls are here: the
    /// accept loop and the UDP responder take their own, at their own top. The
    /// per-client receiver and event sender are pool workers, so their bands are
    /// declared once in [`client_roster`] and applied by the pool's own
    /// `enter_ioc_thread` when the worker thread is created — which is stricter,
    /// not looser: a body cannot forget a band it never sets. Both halves are
    /// checked below, so a per-client role added without a band still fails.
    ///
    /// Source inspection, because the defect is a call that is *absent*.
    /// Fails today, on Linux, with no cross toolchain.
    #[test]
    fn every_ca_server_thread_takes_its_band_and_its_name() {
        let prod = production(include_str!("blocking.rs"), Comments::Strip);

        assert_eq!(
            prod.matches("enter_ioc_thread(").count(),
            3,
            "the accept loop, the UDP responder and the beacon sender take \
             their own band; the two per-client bands are the roster's"
        );
        // The per-client half: both bands stated, and C's ordering between them
        // (the event sender one level below the receiver) visible in the roster
        // rather than buried in a thread body.
        let roster = {
            let at = prod
                .find("fn client_roster()")
                .expect("client_roster moved; update this guard");
            let tail = &prod[at..];
            &tail[..tail.find("\n}").expect("client_roster body")]
        };
        for band in [
            "priority: ThreadPriority::CaServerLow,",
            "ThreadPriority::Custom(ThreadPriority::CaServerLow.value() - 1)",
        ] {
            assert!(
                roster.contains(band),
                "the per-client worker roster must state `{band}`: a role with \
                 no band runs one level above idle on the target"
            );
        }
        assert_eq!(
            prod.matches("apply_to_current_thread(").count(),
            0,
            "banding without naming leaves an RTEMS-anonymous thread"
        );
        assert_eq!(
            prod.matches("name_current_thread(").count(),
            0,
            "naming without banding leaves a thread one level above idle on \
             the target; `enter_ioc_thread` is the whole prologue"
        );
        // Each of the two loops that a caller hands a bare `thread::Builder`
        // takes its band at its own top, so the spawn site cannot forget it.
        for (entry, band) in [
            ("pub fn serve(&self) -> CaResult<()> {", "CAS_TCP_PRIORITY"),
            ("pub fn serve_udp_search(", "CAS_UDP_PRIORITY"),
            ("pub(crate) fn serve_beacons(", "CAS_BEACON_PRIORITY"),
        ] {
            let at = prod
                .find(entry)
                .unwrap_or_else(|| panic!("{entry} moved; update this guard"));
            let head = &prod[at..(at + 1200).min(prod.len())];
            assert!(
                head.contains(&format!("enter_ioc_thread({band})")),
                "{entry} must enter its IOC thread role at `{band}`"
            );
        }
    }

    use epics_base_rs::server::record::{FieldDesc, ProcessOutcome, Record, RecordProcessResult};
    use epics_base_rs::types::{DbFieldType, EpicsValue};
    use std::net::Ipv4Addr;

    /// The four CA-server thread priorities, against `caservertask.c`.
    ///
    /// C builds one descending ladder from `epicsThreadPriorityCAServerLow` by
    /// repeated `epicsThreadHighestPriorityLevelBelow` (`:562-575`), which on
    /// RTEMS is exactly `p - 1` (`libcom/src/osi/os/RTEMS-score/osdThread.c:
    /// 120-131`) — so `20, 19, 18, 17, 16` — and takes `[0]` for the per-client
    /// TCP receiver (`:109`), `[1]` for its event sender (`:560`, `:1508`),
    /// `[2]` for `CAS-TCP` (`:716`), `[3]` for `CAS-beacon` (`:758`) and `[4]`
    /// for `CAS-UDP` (`:722`).
    ///
    /// Wiring each is a one-line call that does nothing at all with the RT
    /// switch off, so nothing else in the suite would notice two of them being
    /// swapped. The **ordering** is the part that matters, and it is exactly
    /// what an inherited priority destroys: with every thread at one level, a
    /// broadcast search storm and a client that stopped reading its socket
    /// both compete on equal terms with command dispatch for every other
    /// client.
    #[test]
    fn cas_thread_priorities_match_caservertask_c() {
        let receiver = ThreadPriority::CaServerLow;
        let sender = ThreadPriority::Custom(ThreadPriority::CaServerLow.value() - 1);
        assert_eq!(receiver.value(), 20, "epicsThreadPriorityCAServerLow");
        assert_eq!(sender.value(), 19, "threadPrios[1]");
        assert_eq!(CAS_TCP_PRIORITY.value(), 18, "threadPrios[2]");
        assert_eq!(CAS_BEACON_PRIORITY.value(), 17, "threadPrios[3]");
        assert_eq!(CAS_UDP_PRIORITY.value(), 16, "threadPrios[4]");
        assert!(
            sender.value() < receiver.value(),
            "the CAS event sender must not outrank the receiver"
        );
        assert!(
            CAS_TCP_PRIORITY.value() < sender.value(),
            "accepting a new client must not preempt an established one"
        );
        assert!(
            CAS_UDP_PRIORITY.value() < CAS_TCP_PRIORITY.value(),
            "broadcast SEARCH traffic must never be able to starve an accept"
        );
        // All four stay inside the CA-server band, below the scan bands
        // (epicsThread.h:73-83).
        assert!(receiver.value() <= ThreadPriority::CaServerHigh.value());
        assert!(receiver.value() < ThreadPriority::ScanLow.value());
    }

    /// A client that comes and goes must cost the same two threads every time.
    ///
    /// This is the direct statement of the closed leak: on RTEMS the cost is per
    /// thread *creation* (176–179 B that never comes back), so the property that
    /// matters is not "few threads live" but "no new thread created". `K`
    /// sequential clients through a pool of the driver's own roster must leave
    /// `worker_count()` at exactly one set's worth — and the assertion is inside
    /// the loop, not only after it, because the tight spot is the client
    /// admitted immediately after a release.
    ///
    /// A local pool rather than [`CAS_CLIENT_POOL`], so the count means only
    /// what this test did to it.
    #[test]
    fn a_client_reuses_its_two_threads_and_never_creates_more() {
        let pool: WorkerPool<2> = WorkerPool::new("test-cas", client_roster(), 4);
        let db = Arc::new(PvDatabase::new());

        for cycle in 1..=5 {
            let listener = std::net::TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind");
            let addr = listener.local_addr().expect("local addr");
            let client = TcpStream::connect(addr).expect("connect");
            let (server_sock, peer) = listener.accept().expect("accept");

            let (lease, [client_worker, event_worker]) = pool.acquire().expect("acquire a set");
            let db = db.clone();
            let job = client_worker.run(move || {
                let _lease = lease;
                let stats = Arc::new(ServerStats::default());
                let state = ClientState::new(
                    5064,
                    db.clone(),
                    Some(stats.clone()),
                    ServerCaps::from_env(),
                );
                let _ = handle_client_blocking(event_worker, server_sock, peer, state, db, stats);
            });
            // EOF ends the client body, which drops the control sender and
            // joins the event job.
            drop(client);
            job.join().expect("the client job must not panic");

            // The set re-idles a moment after the job's result is handed to the
            // joiner (the worker loop's return step runs next), so wait for the
            // accounting rather than racing it.
            let deadline =
                epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
            while pool.set_usage().0 != 0 && std::time::Instant::now() < deadline {
                thread::sleep(Duration::from_millis(5));
            }
            assert_eq!(
                pool.set_usage().0,
                0,
                "cycle {cycle}: the client's set never came back"
            );
            assert_eq!(
                pool.worker_count(),
                2,
                "cycle {cycle}: a client created threads instead of borrowing \
                 them — on RTEMS every creation leaves residue that never returns"
            );
        }
    }

    /// The pool's capacity leaves exactly one descriptor for the refusal.
    ///
    /// Memory is measured at ≈145 sets (1,591,854 B per client set, 231,289,888 B
    /// free at idle) — not the 151 the first derivation used, which came from a
    /// different image's idle heap — so the descriptor wall binds first.
    ///
    /// At capacity = the wall the pool's refusal is unreachable — `REFUSED`
    /// stayed 0 through a full ramp while `SETS = CAP = 142`, because client
    /// #143's `accept` fails `ENFILE` before `acquire` is ever called, and the
    /// peer is sent nothing at all. Refusing after `accept` needs a descriptor
    /// to refuse on; this keeps one.
    #[test]
    fn the_client_pool_capacity_leaves_one_descriptor_for_the_refusal() {
        /// 231,289,888 B free at idle / 1,591,854 B measured per client set.
        const MEMORY_WALL_CONNECTIONS: usize = 145;

        let held_without_clients = IOC_IDLE_DESCRIPTORS + ACCEPT_WAKER_DESCRIPTORS;
        let fd_wall = TARGET_DESCRIPTORS - held_without_clients;
        assert!(
            fd_wall <= MEMORY_WALL_CONNECTIONS,
            "the fd wall is the binding one; if memory ever binds first, the \
             spare descriptor this capacity reserves no longer buys a refusal"
        );
        assert_eq!(
            TARGET_DESCRIPTORS - (held_without_clients + CAS_CLIENT_POOL_CAPACITY),
            1,
            "a full server must still be able to accept the client it is about \
             to refuse: at the wall itself the pool's WouldBlock arm is \
             unreachable (measured REFUSED=0 with SETS=CAP) because accept \
             fails ENFILE first, and the peer is told nothing"
        );
    }

    /// The RTEMS constraint (S1): the blocking driver must not touch tokio's
    /// async net/timer/spawn machinery — those don't build for RTEMS and
    /// cannot be driven by `park_on`. `tokio::sync` (locks) IS allowed — the
    /// `mpsc` channels this file uses are one. This is a static guard: if a
    /// future edit reaches for an async socket/timer/spawn or suspends a
    /// future directly instead of driving it via `park_on`, the test fails at
    /// compile-time-embedded source inspection. (Comments in this file
    /// deliberately avoid the forbidden literals so they cannot self-match.)
    #[test]
    fn blocking_driver_has_no_async_runtime_symbols() {
        let src = include_str!("blocking.rs");
        // Tokens are assembled with `concat!` so the forbidden literals do
        // not appear contiguously in this file — otherwise this very test
        // body would match itself under `include_str!`.
        let forbidden = [
            concat!("tokio", "::net"),
            concat!("tokio", "::time"),
            concat!("tokio", "::", "spawn"),
            concat!("block", "_in_place"),
            concat!(".", "await"),
        ];
        for token in forbidden {
            assert!(
                !src.contains(token),
                "blocking CA driver must not reference `{token}`: S1 RTEMS constraint \
                 (no async net/timer/spawn; drive futures via park_on)"
            );
        }
    }

    fn seed_db(pvs: &[(&str, EpicsValue)]) -> Arc<PvDatabase> {
        let db = Arc::new(PvDatabase::new());
        for (name, value) in pvs {
            block_on_sync(db.add_pv(name, value.clone()))
                .expect("no runtime on test thread")
                .expect("add_pv");
        }
        db
    }

    /// A one-`ao` database. rsrv's put semantics are a record's; a simple PV
    /// follows pcas.
    fn seed_ao_db(name: &str) -> Arc<PvDatabase> {
        let db = Arc::new(PvDatabase::new());
        block_on_sync(db.add_record(
            name,
            Box::new(epics_base_rs::server::records::ao::AoRecord::new(0.0)),
        ))
        .expect("no runtime on test thread")
        .expect("add_record");
        db
    }

    /// Read exactly one whole CA frame (header + declared payload) so the
    /// next read starts on a frame boundary.
    fn read_one_frame(sock: &mut TcpStream) -> Vec<u8> {
        let mut hdr = [0u8; CaHeader::SIZE];
        sock.read_exact(&mut hdr).expect("read frame header");
        let mut postsize = u16::from_be_bytes([hdr[2], hdr[3]]) as usize;
        let mut frame = hdr.to_vec();
        if postsize == 0xFFFF {
            let mut sizes = [0u8; 8];
            sock.read_exact(&mut sizes).expect("read extended header");
            postsize = u32::from_be_bytes(sizes[..4].try_into().unwrap()) as usize;
            frame.extend_from_slice(&sizes);
        }
        if postsize > 0 {
            let mut body = vec![0u8; postsize];
            sock.read_exact(&mut body).expect("read frame body");
            frame.extend_from_slice(&body);
        }
        frame
    }

    /// Read frames until one with `cmmd` is seen; return it. Guards against a
    /// hang with a read timeout on the client socket.
    fn read_until_cmmd(sock: &mut TcpStream, cmmd: u16) -> Vec<u8> {
        for _ in 0..64 {
            let frame = read_one_frame(sock);
            if u16::from_be_bytes([frame[0], frame[1]]) == cmmd {
                return frame;
            }
        }
        panic!("did not receive cmmd={cmmd} within 64 frames");
    }

    fn version_frame() -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_VERSION);
        h.count = CA_MINOR_VERSION;
        h.to_bytes().to_vec()
    }

    fn client_name_frame(name: &str) -> Vec<u8> {
        let padded = crate::protocol::pad_string(name);
        let mut h = CaHeader::new(CA_PROTO_CLIENT_NAME);
        h.set_payload_size(padded.len(), 0, CA_MINOR_VERSION)
            .expect("modern peer");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&padded);
        f
    }

    fn host_name_frame(host: &str) -> Vec<u8> {
        let padded = crate::protocol::pad_string(host);
        let mut h = CaHeader::new(CA_PROTO_HOST_NAME);
        h.set_payload_size(padded.len(), 0, CA_MINOR_VERSION)
            .expect("modern peer");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&padded);
        f
    }

    fn create_chan_frame(cid: u32, pv: &str) -> Vec<u8> {
        let padded = crate::protocol::pad_string(pv);
        let mut h = CaHeader::new(CA_PROTO_CREATE_CHAN);
        h.cid = cid;
        h.available = CA_MINOR_VERSION as u32;
        h.set_payload_size(padded.len(), 0, CA_MINOR_VERSION)
            .expect("modern peer");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&padded);
        f
    }

    fn read_notify_frame(sid: u32, ioid: u32, dbr_type: u16) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_READ_NOTIFY);
        h.data_type = dbr_type;
        h.count = 1;
        h.cid = sid;
        h.available = ioid;
        h.to_bytes().to_vec()
    }

    /// Build the READ_NOTIFY reply the SHARED dispatch handler produces for
    /// this request sequence, entirely in-process. The async server reaches
    /// `on_read` through `dispatch_message`, so this is its exact reply bytes
    /// — the byte-parity reference for this driver's direct `on_read` call.
    fn reference_read_notify_reply(
        db: &Arc<PvDatabase>,
        pv: &str,
        cid: u32,
        ioid: u32,
        dbr_type: u16,
    ) -> Vec<u8> {
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        let peer: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        state.apply_connection_identity(peer, None, None);
        let (outbox, mut drain) = outbox::channel();

        let run = |state: &mut ClientState, frame: Vec<u8>| {
            let (hdr, hdr_size) =
                CaHeader::from_bytes_for_peer(&frame, state.client_minor_version()).unwrap();
            let payload = frame[hdr_size..].to_vec();
            block_on_sync(dispatch_message(
                &hdr,
                &payload,
                state,
                db,
                &outbox,
                peer,
                None,
                SubscriptionDelivery::HandOff,
            ))
            .unwrap()
            .unwrap();
        };
        run(&mut state, version_frame());
        run(&mut state, create_chan_frame(cid, pv));
        let sid = created_sid(&mut drain);
        run(&mut state, read_notify_frame(sid, ioid, dbr_type));

        let mut reply = None;
        while let Some(f) = drain.try_next() {
            if u16::from_be_bytes([f[0], f[1]]) == CA_PROTO_READ_NOTIFY {
                reply = Some(f.to_vec());
            }
        }
        reply.expect("reference produced a READ_NOTIFY reply")
    }

    /// `serve` inside a runtime of either flavour refuses before its run
    /// gate: a server shut down first would otherwise return `Ok`.
    #[cfg(tokio_backend)]
    fn assert_serve_refused_inside(rt: tokio::runtime::Runtime) {
        let server = BlockingCaServer::bind("127.0.0.1:0", seed_db(&[])).unwrap();
        server.shutdown();
        let _entered = rt.enter();
        let res = server.serve();
        assert!(matches!(res, Err(CaError::Protocol(_))), "{res:?}");
    }

    #[cfg(tokio_backend)]
    #[test]
    fn serve_inside_a_current_thread_runtime_refuses_at_entry() {
        assert_serve_refused_inside(
            tokio::runtime::Builder::new_current_thread()
                .build()
                .unwrap(),
        );
    }

    #[cfg(tokio_backend)]
    #[test]
    fn serve_inside_a_multi_thread_runtime_refuses_at_entry() {
        assert_serve_refused_inside(
            tokio::runtime::Builder::new_multi_thread()
                .worker_threads(1)
                .build()
                .unwrap(),
        );
    }

    /// The status-PV source: a served client is counted, and the count comes
    /// back when it goes.
    ///
    /// This is the number the bring-up box measured the ceiling in (142
    /// concurrent, the 143rd's `accept` failing `ENFILE` with nothing said to
    /// the peer), so it is the one an operator watches climb — now to
    /// [`CAS_CLIENT_POOL_CAPACITY`], one descriptor short of the wall. It is a count
    /// and never a limit — nothing in this file reads it to decide anything.
    #[test]
    fn a_served_client_is_counted_and_gives_the_slot_back() {
        let db = seed_db(&[("BLK:CNT", EpicsValue::Double(1.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        assert_eq!(
            server.active_connections(),
            0,
            "a bound-but-unconnected server serves nobody"
        );

        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        // The greeting proves the client thread is running, so the slot has
        // been taken — no sleep-and-hope.
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        assert_eq!(
            server.active_connections(),
            1,
            "a client being served must be counted"
        );

        drop(c);
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
        while server.active_connections() != 0 && std::time::Instant::now() < deadline {
            thread::sleep(Duration::from_millis(10));
        }
        assert_eq!(
            server.active_connections(),
            0,
            "the slot must come back when the client goes"
        );

        server.shutdown();
        let _ = accept.join();
    }

    /// A stop that lands while a running server's accept loop is away from
    /// `accept()`, busy, and clients fill its backlog, returns; the loop,
    /// back at its accept, leaves.
    #[test]
    fn a_stop_behind_a_full_backlog_returns_while_the_loop_is_busy() {
        use fact_budget::FACT_BUDGET;

        // std's backlog of 128, which these clients can fill.
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let stats = Arc::new(ServerStats::default());
        let server = BlockingCaServer::from_listener(listener, seed_db(&[]), stats).unwrap();
        let server = Arc::new(server);
        // Up to the first connect the full backlog leaves unanswered.
        let waiting: Vec<TcpStream> = std::iter::from_fn(|| {
            // absence-window: a full backlog drops the SYN, so no reply can
            // mark it full.
            TcpStream::connect_timeout(&addr, Duration::from_millis(200)).ok()
        })
        .take(4096)
        .collect();
        assert!(waiting.len() < 4096, "the backlog never filled");

        let (done, ended) = std::sync::mpsc::channel();
        let srv = server.clone();
        thread::spawn(move || {
            srv.shutdown();
            let _ = done.send(());
        });
        assert!(
            ended.recv_timeout(FACT_BUDGET).is_ok(),
            "the stop did not return within {FACT_BUDGET:?} ({} clients waiting)",
            waiting.len()
        );

        let (done, ended) = std::sync::mpsc::channel();
        thread::spawn(move || {
            server.serve().expect("serve on a plain thread");
            let _ = done.send(());
        });
        assert!(
            ended.recv_timeout(FACT_BUDGET).is_ok(),
            "the accept loop did not leave"
        );
    }

    /// A stop in a process out of descriptors still wakes the parked accept,
    /// and the listener closes once the server goes. The limit is lowered in
    /// a child process, so no other test runs under it.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_stop_with_no_descriptor_left_frees_the_port() {
        use fact_budget::FACT_BUDGET;

        if own_process::rerun_on_loopback() {
            return;
        }
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", seed_db(&[])).unwrap());
        let addr = server.local_addr().unwrap();
        let (done, ended) = std::sync::mpsc::channel();
        let srv = server.clone();
        thread::spawn(move || {
            srv.serve().expect("serve on a plain thread");
            drop(srv);
            let _ = done.send(());
        });
        // Greeted, so the loop has been through `accept` and parks in the next.
        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(FACT_BUDGET)).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);

        let limit = libc::rlimit {
            rlim_cur: 64,
            rlim_max: 64,
        };
        // SAFETY: a valid `rlimit`; this process runs this test alone.
        assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_NOFILE, &limit) }, 0);
        let mut hogs = Vec::new();
        let full = loop {
            match std::fs::File::open("/dev/null") {
                Ok(f) => hogs.push(f),
                Err(e) => break e,
            }
        };
        assert_eq!(full.raw_os_error(), Some(libc::EMFILE));
        server.shutdown();
        drop(hogs);

        assert!(
            ended.recv_timeout(FACT_BUDGET).is_ok(),
            "the accept loop stayed parked after the stop"
        );
        // Waits in the backlog, which closing the listener resets: a
        // rebind of the number could lose it to another process.
        let mut parked = TcpStream::connect(addr).unwrap();
        parked.set_read_timeout(Some(FACT_BUDGET)).unwrap();
        drop(server);
        crate::server::blocking_serving::tests::assert_listener_closed(
            &mut parked,
            "the stopped server",
        );
    }

    /// MUST: the accept loop reads the run state right before every `accept`,
    /// not only after one returns. A stop landing while the loop is away
    /// serving or refusing a client otherwise reaches it only through the
    /// wake dial, which can be lost: it times out behind a full backlog, and
    /// BSD stacks drop queued clients that reset, leaving nothing to take.
    ///
    /// Source inspection: the window is the few microseconds the loop spends
    /// away, and no Linux client can make a queued dial vanish.
    #[test]
    fn the_accept_loop_reads_the_run_state_before_every_accept() {
        let prod = production(include_str!("blocking.rs"), Comments::Strip);
        let serve = {
            let at = prod
                .find("pub fn serve(&self) -> CaResult<()> {")
                .expect("serve moved; update this guard");
            let tail = &prod[at..];
            &tail[..tail.find("\n    }\n").expect("serve body")]
        };
        assert!(
            !serve.contains(".incoming()"),
            "`incoming()` accepts before the loop body can read the run state"
        );
        let accepts: Vec<usize> = serve.match_indices("accept(").map(|(at, _)| at).collect();
        assert!(!accepts.is_empty(), "the accept moved; update this guard");
        for at in accepts {
            let check = serve[..at]
                .rfind("is_stopped()")
                .expect("an accept with no run-state read before it");
            assert_eq!(
                serve[check..at].split_whitespace().collect::<Vec<_>>(),
                ["is_stopped()", "{", "match", "self.listener."],
                "nothing may run between the run-state read and the accept"
            );
        }
    }

    /// The placement that makes the count survivable: the slot is a guard, so
    /// a client thread that unwinds still returns it. No cleanup on the normal
    /// exit path covers this one.
    #[test]
    fn a_panicking_client_still_returns_its_slot() {
        let stats = Arc::new(ServerStats::default());
        let panicked = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _slot = ClientSlot::take(stats.clone(), ([127, 0, 0, 1], 5064).into());
            assert_eq!(stats.active_clients(), 1);
            panic!("client thread blew up");
        }));
        assert!(panicked.is_err(), "precondition: the body must panic");
        assert_eq!(
            stats.active_clients(),
            0,
            "an unwinding client thread must not leak its slot — the count \
             would drift up and never come down"
        );
    }

    /// `REFUSED_CLIENTS` is what makes the refusal visible from off the box;
    /// it was private, so nothing could publish it.
    ///
    /// In a process of its own: every refusal another test of the process
    /// makes counts into it between the two reads.
    #[test]
    fn the_refusal_count_is_readable_from_outside() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let before = refused_clients();
        assert_eq!(
            before,
            REFUSED_CLIENTS.load(Ordering::Relaxed),
            "the accessor must read the counter the refusal owner increments, \
             not a copy of it"
        );
    }

    /// (i) End-to-end over a real TCP socket: handshake, CREATE_CHAN,
    /// READ_NOTIFY of a local record returns byte-correct DBR, identical to
    /// the shared dispatch handler's (= async server's) reply.
    #[test]
    fn read_notify_over_real_socket_matches_shared_dispatch() {
        const DBR_DOUBLE: u16 = 6;
        let db = seed_db(&[("BLK:PV", EpicsValue::Double(42.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();

        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();

        // Server greets with an unsolicited VERSION.
        let greeting = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        assert_eq!(
            u16::from_be_bytes([greeting[0], greeting[1]]),
            CA_PROTO_VERSION
        );

        // Handshake.
        c.write_all(&version_frame()).unwrap();
        c.write_all(&client_name_frame("tester")).unwrap();
        c.write_all(&host_name_frame("testhost")).unwrap();

        // Create the channel; capture the server-assigned sid.
        c.write_all(&create_chan_frame(0x1234, "BLK:PV")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]); // m_available = sid

        // Read it.
        let ioid = 0x7777;
        c.write_all(&read_notify_frame(sid, ioid, DBR_DOUBLE))
            .unwrap();
        let reply = read_until_cmmd(&mut c, CA_PROTO_READ_NOTIFY);

        // Header parity.
        assert_eq!(
            u16::from_be_bytes([reply[4], reply[5]]),
            DBR_DOUBLE,
            "data_type"
        );
        assert_eq!(u16::from_be_bytes([reply[6], reply[7]]), 1, "count");
        assert_eq!(
            u32::from_be_bytes([reply[12], reply[13], reply[14], reply[15]]),
            ioid,
            "m_available echoes the request ioid"
        );
        // Payload decodes to the record value.
        let post = u16::from_be_bytes([reply[2], reply[3]]) as usize;
        assert_eq!(post, 8, "DBR_DOUBLE scalar payload is 8 bytes");
        let val = f64::from_be_bytes([
            reply[16], reply[17], reply[18], reply[19], reply[20], reply[21], reply[22], reply[23],
        ]);
        assert_eq!(val, 42.0);

        // Full byte-for-byte parity against the shared dispatch reply.
        let reference = reference_read_notify_reply(&db, "BLK:PV", 0x1234, ioid, DBR_DOUBLE);
        assert_eq!(
            reply, reference,
            "blocking driver must ship the shared dispatch handler's exact bytes"
        );

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// `bytes_in` / `bytes_out` count this driver's circuit, as they do the
    /// async one's: once a READ_NOTIFY is answered, `bytes_in` is every byte
    /// the client sent and `bytes_out` every byte it has read.
    #[test]
    fn byte_counters_move_with_a_request_and_its_reply() {
        let db = seed_db(&[("BLK:BYTES", EpicsValue::Double(1.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let stats = server.stats();
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(fact_budget::FACT_BUDGET)).unwrap();
        let mut received = read_until_cmmd(&mut c, CA_PROTO_VERSION).len();
        let mut sent = 0;
        let mut send = |c: &mut TcpStream, frame: Vec<u8>| {
            c.write_all(&frame).unwrap();
            sent += frame.len();
        };
        send(&mut c, version_frame());
        send(&mut c, create_chan_frame(1, "BLK:BYTES"));
        let cc = loop {
            let frame = read_one_frame(&mut c);
            received += frame.len();
            if u16::from_be_bytes([frame[0], frame[1]]) == CA_PROTO_CREATE_CHAN {
                break frame;
            }
        };
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);
        send(&mut c, read_notify_frame(sid, 7, 6));
        let reply = read_one_frame(&mut c);
        assert_eq!(
            u16::from_be_bytes([reply[0], reply[1]]),
            CA_PROTO_READ_NOTIFY
        );
        received += reply.len();

        // The server counts after each read or write returns, so the client
        // can see the reply a moment before the count does.
        let counts = || {
            (
                stats.bytes_in.load(Ordering::Relaxed) as usize,
                stats.bytes_out.load(Ordering::Relaxed) as usize,
            )
        };
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while counts() != (sent, received) && std::time::Instant::now() < deadline {
            thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(counts(), (sent, received), "(bytes_in, bytes_out)");

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// `(channels opened, closed, subscriptions opened, closed)`, once it
    /// reads `want` or the budget runs out: the client sees a reply a moment
    /// before a teardown on the server's side of it has finished.
    fn table_counts_settle(
        stats: &ServerStats,
        want: (u64, u64, u64, u64),
    ) -> (u64, u64, u64, u64) {
        let counts = || {
            (
                stats.channels_opened_total.load(Ordering::Relaxed),
                stats.channels_closed_total.load(Ordering::Relaxed),
                stats.subscriptions_opened_total.load(Ordering::Relaxed),
                stats.subscriptions_closed_total.load(Ordering::Relaxed),
            )
        };
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while counts() != want && std::time::Instant::now() < deadline {
            thread::sleep(Duration::from_millis(5));
        }
        counts()
    }

    fn event_cancel_frame(sid: u32, sub_id: u32) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_EVENT_CANCEL);
        h.data_type = DBR_DOUBLE_MON;
        h.count = 1;
        h.cid = sid;
        h.available = sub_id;
        h.to_bytes().to_vec()
    }

    /// The channel and subscription counters count this driver's table as
    /// they do the async one's: EVENT_CANCEL closes its subscription, and
    /// CLEAR_CHANNEL closes the channel and the subscription still on it.
    #[test]
    fn channel_and_subscription_counters_move_with_create_and_clear() {
        let db = seed_db(&[("BLK:TALLY", EpicsValue::Double(1.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let stats = server.stats();
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(fact_budget::FACT_BUDGET)).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&create_chan_frame(0x51, "BLK:TALLY")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);
        c.write_all(&event_add_double_frame(sid, 1)).unwrap();
        c.write_all(&event_add_double_frame(sid, 2)).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);
        let _ = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);
        assert_eq!(table_counts_settle(&stats, (1, 0, 2, 0)), (1, 0, 2, 0));
        // Each initial value is one update posted and one processed.
        let events = || {
            (
                stats.subscription_events_posted.load(Ordering::Relaxed),
                stats.subscription_events_processed.load(Ordering::Relaxed),
            )
        };
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while events() != (2, 2) && std::time::Instant::now() < deadline {
            thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(events(), (2, 2), "(events posted, processed)");

        c.write_all(&event_cancel_frame(sid, 1)).unwrap();
        assert_eq!(table_counts_settle(&stats, (1, 0, 2, 1)), (1, 0, 2, 1));
        let mut clear = CaHeader::new(CA_PROTO_CLEAR_CHANNEL);
        clear.cid = sid;
        clear.available = 0x51;
        c.write_all(&clear.to_bytes()).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_CLEAR_CHANNEL);
        assert_eq!(table_counts_settle(&stats, (1, 1, 2, 2)), (1, 1, 2, 2));

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// A client that leaves without clearing anything closes, in the
    /// counters, the channel and subscription it left open.
    #[test]
    fn a_disconnect_closes_the_channel_and_subscription_left_open() {
        let db = seed_db(&[("BLK:LEFT", EpicsValue::Double(1.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let stats = server.stats();
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(fact_budget::FACT_BUDGET)).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&create_chan_frame(0x52, "BLK:LEFT")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);
        c.write_all(&event_add_double_frame(sid, 1)).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);
        assert_eq!(table_counts_settle(&stats, (1, 0, 1, 0)), (1, 0, 1, 0));

        drop(c);
        assert_eq!(table_counts_settle(&stats, (1, 1, 1, 1)), (1, 1, 1, 1));

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// rsrv answers a record's put callback from `event_task`'s extra labor
    /// (`camessage.c:1342-1346`), once `event_read` has taken the updates
    /// queued before it (`dbEvent.c:1038-1053`): each put's update reaches
    /// the client before its completion. The dispatch thread no longer writes
    /// the completion itself, so it cannot overtake the event thread.
    #[test]
    fn a_put_callback_is_answered_after_the_update_it_posted() {
        let db = seed_ao_db("BLK:ORD");
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&create_chan_frame(1, "BLK:ORD")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);
        c.write_all(&event_add_double_frame(sid, 1)).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);

        for ioid in 1..=50u32 {
            let value = f64::from(ioid);
            c.write_all(&write_notify_frame(sid, ioid, DBR_DOUBLE_MON, value))
                .unwrap();
            let mut last = None;
            loop {
                let f = read_one_frame(&mut c);
                match u16::from_be_bytes([f[0], f[1]]) {
                    CA_PROTO_EVENT_ADD => {
                        last = Some(f64::from_be_bytes(f[16..24].try_into().unwrap()))
                    }
                    CA_PROTO_WRITE_NOTIFY => break,
                    _ => {}
                }
            }
            assert_eq!(last, Some(value), "put {ioid}'s update came first");
        }

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// (ii) A client that disconnects mid-session terminates its server
    /// thread cleanly (peer-disconnect is Ok, not an error).
    #[test]
    fn client_disconnect_terminates_client_thread_cleanly() {
        let db = seed_db(&[("BLK:D", EpicsValue::Long(1))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        {
            let mut c = TcpStream::connect(addr).unwrap();
            c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
            let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
            c.write_all(&version_frame()).unwrap();
            c.write_all(&create_chan_frame(1, "BLK:D")).unwrap();
            let _ = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
            // Drop `c` → RST/FIN. The client thread's blocking read returns
            // 0 (EOF) or a peer-disconnect error; either exits cleanly.
        }

        // The server keeps serving: a second client still gets a greeting.
        let mut c2 = TcpStream::connect(addr).unwrap();
        c2.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let greeting = read_until_cmmd(&mut c2, CA_PROTO_VERSION);
        assert_eq!(
            u16::from_be_bytes([greeting[0], greeting[1]]),
            CA_PROTO_VERSION
        );
        drop(c2);

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// Build an attacker-shaped extended-form READ_NOTIFY header: 24 bytes
    /// declaring `declared_body` payload bytes that never have to arrive.
    /// `m_postsize == 0xffff` alone selects the extended form
    /// (`camessage.c:2410`, mirrored at `protocol.rs:790`), and the annex
    /// carries the full u32 — which is what makes ~4 GiB expressible in a
    /// 24-byte write.
    fn extended_read_notify_header(sid: u32, ioid: u32, declared_body: u32) -> Vec<u8> {
        const DBR_DOUBLE: u16 = 6;
        let mut f = Vec::with_capacity(24);
        f.extend_from_slice(&CA_PROTO_READ_NOTIFY.to_be_bytes());
        f.extend_from_slice(&0xFFFFu16.to_be_bytes()); // extended marker
        f.extend_from_slice(&DBR_DOUBLE.to_be_bytes());
        f.extend_from_slice(&0xFFFFu16.to_be_bytes());
        f.extend_from_slice(&sid.to_be_bytes());
        f.extend_from_slice(&ioid.to_be_bytes());
        f.extend_from_slice(&declared_body.to_be_bytes()); // the annex postsize
        f.extend_from_slice(&1u32.to_be_bytes()); // the annex count
        f
    }

    /// Handshake + one channel; returns the client socket and its sid.
    fn connected_client(addr: SocketAddr, pv: &str) -> (TcpStream, u32) {
        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&client_name_frame("tester")).unwrap();
        c.write_all(&host_name_frame("testhost")).unwrap();
        c.write_all(&create_chan_frame(0x1234, pv)).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);
        (c, sid)
    }

    /// C1 boundary, the first admissible step OVER the ceiling, in the
    /// extended-header form, with the body dribbled: a 24-byte write
    /// declaring `body_ceiling() + 8` payload bytes must earn `ECA_TOLARGE`
    /// immediately — before any body byte is sent — and must NOT close the
    /// circuit.
    ///
    /// C `camessage.c:2471-2487` is the reference: over-large earns
    /// `ECA_TOLARGE` naming `rsrvSizeofLargeBufTCP`, sets
    /// `client->recvBytesToDrain`, and returns `RSRV_OK` — the client keeps
    /// every channel it holds. Before this gate the blocking driver simply
    /// waited for `hdr_size + actual_post` bytes that were never coming,
    /// buffering the dribble the whole time.
    ///
    /// The step is 8 and not 1 because C tests alignment first
    /// (`camessage.c:2452-2462`): `ceiling + 1` is a misaligned message and
    /// earns `ECA_INTERNAL` and a close, which is a different gate.
    #[test]
    fn an_extended_body_over_the_ceiling_earns_eca_tolarge_without_closing() {
        let db = seed_db(&[("BLK:TL", EpicsValue::Double(7.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, sid) = connected_client(addr, "BLK:TL");

        let ceiling = crate::server::recv::RecvAccumulator::body_ceiling();
        let declared = (ceiling + 8) as u32;
        // Header only. Not one byte of the declared body is ever sent.
        c.write_all(&extended_read_notify_header(sid, 0x99, declared))
            .unwrap();

        let err = read_until_cmmd(&mut c, crate::protocol::CA_PROTO_ERROR);
        assert_eq!(
            u32::from_be_bytes([err[12], err[13], err[14], err[15]]),
            ECA_TOLARGE,
            "C sends ECA_TOLARGE here, not ECA_INTERNAL and not a disconnect"
        );
        let text = String::from_utf8_lossy(&err[16 + 24..]);
        let text = text.trim_end_matches('\0');
        assert_eq!(
            text,
            crate::server::recv::too_large_message(ceiling),
            "the diagnostic names the ceiling, as C's does"
        );

        // The circuit is intact rather than torn down. C returns `RSRV_OK`
        // here, so the socket must still be open — the distinction is a read
        // that blocks (nothing to say) versus one that returns 0 (EOF).
        //
        // No follow-up frame can be sent to prove it: the refusal owes a
        // drain of the whole declared body, so anything written now is
        // correctly discarded as owed bytes. That half is proved by
        // `bytes_owed_to_a_refused_body_are_drained_not_parsed`, which
        // delivers the owed bytes first.
        let mut probe = [0u8; 1];
        // absence-window: a circuit that stays open and idle shows nothing to wait for.
        match with_read_timeout(&c, Duration::from_millis(300)).read(&mut probe) {
            Err(e) if is_read_timeout(e.kind()) => { /* open and idle */ }
            Ok(0) => panic!("server closed the circuit; C keeps it (RSRV_OK at camessage.c:2487)"),
            Ok(_) => panic!("unexpected extra frame bytes after the ECA_TOLARGE reply"),
            Err(e) => panic!("server dropped the connection: {e}"),
        }

        drop(c);
        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// The error a circuit is torn down with reaches the client before the end
    /// of the stream does.
    #[test]
    fn a_misaligned_message_is_told_why_before_the_socket_closes() {
        let db = seed_db(&[("BLK:MA", EpicsValue::Double(1.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, _sid) = connected_client(addr, "BLK:MA");
        let mut bad = CaHeader::new(CA_PROTO_READ_NOTIFY);
        bad.postsize = 5;
        // Header only: a body the server left unread would reset the circuit.
        c.write_all(&bad.to_bytes()).unwrap();

        let err = read_until_cmmd(&mut c, crate::protocol::CA_PROTO_ERROR);
        assert_eq!(
            u32::from_be_bytes([err[12], err[13], err[14], err[15]]),
            crate::protocol::ECA_INTERNAL
        );
        assert_eq!(c.read(&mut [0u8; 1]).expect("end of stream, no reset"), 0);

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// The paired negative control: a declared body EXACTLY AT the ceiling is
    /// not refused, so the test above is proving a boundary and not merely
    /// "every extended header is rejected". With only the 24-byte header
    /// sent, the server owes no reply — it is waiting for the body — so the
    /// observable is the absence of a frame.
    #[test]
    fn an_extended_body_exactly_at_the_ceiling_is_not_refused() {
        let db = seed_db(&[("BLK:AT", EpicsValue::Double(1.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, sid) = connected_client(addr, "BLK:AT");
        let declared = crate::server::recv::RecvAccumulator::body_ceiling() as u32;
        c.write_all(&extended_read_notify_header(sid, 0x99, declared))
            .unwrap();

        let mut hdr = [0u8; CaHeader::SIZE];
        // absence-window: a server that waits for the body shows nothing to wait for.
        match with_read_timeout(&c, Duration::from_millis(400)).read_exact(&mut hdr) {
            Err(e) if is_read_timeout(e.kind()) => { /* expected: still waiting for the body */ }
            Ok(()) => panic!(
                "a body exactly at the ceiling must be admitted, but the server replied cmmd={}",
                u16::from_be_bytes([hdr[0], hdr[1]])
            ),
            Err(e) => panic!("unexpected socket error: {e}"),
        }

        drop(c);
        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// The drain half of C's refusal (`camessage.c:2375-2384` preamble +
    /// `:2484-2486` counter): body bytes that arrive AFTER the refusal are
    /// discarded as owed bytes, never re-parsed as commands, and the message
    /// that follows them parses normally.
    ///
    /// Without the counter those bytes would be read as a header — an
    /// attacker would choose them — so this is the case that says the
    /// refusal resynchronises the stream rather than corrupting it.
    #[test]
    fn bytes_owed_to_a_refused_body_are_drained_not_parsed() {
        let db = seed_db(&[("BLK:DR", EpicsValue::Double(3.5))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, sid) = connected_client(addr, "BLK:DR");
        let ceiling = crate::server::recv::RecvAccumulator::body_ceiling();
        // A refused body just past the ceiling, short enough that we can
        // actually deliver all of it and watch it be discarded.
        let declared = ceiling + 8;
        c.write_all(&extended_read_notify_header(sid, 0x99, declared as u32))
            .unwrap();
        let err = read_until_cmmd(&mut c, crate::protocol::CA_PROTO_ERROR);
        assert_eq!(
            u32::from_be_bytes([err[12], err[13], err[14], err[15]]),
            ECA_TOLARGE
        );

        // Now dribble the owed body, filled with bytes that WOULD parse as a
        // CA_PROTO_CLEAR_CHANNEL header if the drain counter were missing.
        let mut poison = Vec::with_capacity(declared);
        while poison.len() < declared {
            poison.extend_from_slice(&CA_PROTO_CLEAR_CHANNEL.to_be_bytes());
            poison.extend_from_slice(&[0u8; 14]);
        }
        poison.truncate(declared);
        for chunk in poison.chunks(4096) {
            c.write_all(chunk).unwrap();
        }

        // The channel survived the poison: it was drained, not executed.
        c.write_all(&read_notify_frame(sid, 0x7777, 6)).unwrap();
        let reply = read_until_cmmd(&mut c, CA_PROTO_READ_NOTIFY);
        let val = f64::from_be_bytes([
            reply[16], reply[17], reply[18], reply[19], reply[20], reply[21], reply[22], reply[23],
        ]);
        assert_eq!(
            val, 3.5,
            "owed body bytes must be discarded, never re-parsed as commands"
        );

        drop(c);
        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// The RTEMS driver's socket handles must be SHARED, never duplicated.
    ///
    /// The banned call is `std`'s clone-the-descriptor method, i.e.
    /// `fcntl(F_DUPFD*)`. The RTEMS 6 kernel has no `F_DUPFD_CLOEXEC` case at
    /// all, so it falls to `default: EINVAL`
    /// (`cpukit/libcsupport/src/fcntl.c:146-220` at the `rtems_6` pin; the
    /// RTEMS 7 kernel handles it at `:173-175`).
    ///
    /// That split is this project's own: `F_DUPFD_CLOEXEC` reached the
    /// kernel's `main` in four commits we authored -- `7043f23ba0`,
    /// `1e5da72852`, `4bb46046ad`, `6b52a0c22d` -- every one an ancestor of
    /// the `rtems` pin and none an ancestor of `rtems_6`. The kernel half of
    /// the ban therefore ends when those are backported to `6`. What keeps
    /// this guard is the sharing argument below, NOT the EINVAL.
    ///
    /// Plain `F_DUPFD` goes through `duplicate_iop`
    /// (`cpukit/libcsupport/src/fcntl.c:47-79` at the `rtems_6` pin), which
    /// calls the file's `open_h` at `:67`. That used to
    /// be `rtems_bsd_sysgen_open_error` for a socket, which is where the
    /// measured ENXIO came from; at both declared libbsd pins it is
    /// `rtems_bsd_sysgen_dup` (`rtems-bsd-syscall-api.c:139-140` (both `rtems-libbsd` pins), installed
    /// on an accepted socket at `:299-301`), a real dup. So the libbsd half
    /// of the ban has lapsed and only the RTEMS 6 kernel half still bites.
    /// The ban stays because sharing is what works on EVERY target, and a
    /// duplicate that succeeds on one series and returns EINVAL on the other
    /// is worse than one that never appears.
    ///
    /// Measured on target before libbsd `c86cbc57`/`08d8e275` (2026-07-28):
    /// `dup`, `F_DUPFD` and `F_DUPFD_CLOEXEC` all fail on an accepted socket
    /// with ENXIO, while `F_DUPFD` on `/dev/console` succeeds.
    ///
    /// Host CI cannot catch a reintroduced duplicate here — it works
    /// perfectly on Linux and fails only after a target boot. This guard is
    /// the only thing standing in for that.
    #[test]
    fn the_rtems_socket_handles_are_shared_never_duplicated() {
        // Comment lines are skipped: the call-site notes name the banned call
        // on purpose, and the guard is about CODE. A real call cannot live on
        // a line that starts with `//`. The needle is also split, because
        // this guard lives in the file it reads.
        let needle = concat!("try", "_clone");
        let offenders: Vec<usize> = include_str!("blocking.rs")
            .lines()
            .enumerate()
            .filter(|(_, l)| !l.trim_start().starts_with("//"))
            .filter(|(_, l)| l.contains(needle))
            .map(|(i, _)| i + 1)
            .collect();
        assert!(
            offenders.is_empty(),
            "server/blocking.rs: duplicated descriptors cannot work on RTEMS/libbsd (lines {offenders:?}); \
             share one `Arc<TcpStream>` and use `impl Read/Write for &TcpStream`"
        );
    }

    /// Source guard: BOTH CA server drivers must take their bytes AND their
    /// messages from [`RecvAccumulator`] — never from a buffer or a header
    /// parser of their own.
    ///
    /// The defect family this closes existed because the two loops each owned
    /// a bare `Vec<u8>` and a hand-written list of protocol gates, and only
    /// one of them ever learned a given rule. Two rounds of review fixed the
    /// gates the round was handed and left the lists unequalised, so the guard
    /// is on the *seam*, not on any one rule: a loop that reaches
    /// `next_message` cannot be missing a gate, because it cannot see the
    /// gates at all.
    ///
    /// A *second parse point* needs no guard at all: `RecvAccumulator`'s
    /// buffer, cursor, drain counter, `admits_body` and `refuse` are private,
    /// so `next_message` is the only way to get a byte back out and a loop
    /// that tried to parse for itself would not compile. What the needles
    /// below catch is the case rustc cannot see — a loop that stops calling
    /// the primitive and grows a `Vec<u8>` of its own again, which is exactly
    /// how this started. (They are split and rejoined by `concat!` because
    /// this guard lives in one of the files it reads.)
    #[test]
    fn both_ca_drivers_receive_only_through_the_shared_primitive() {
        // Whole-file scope deliberately: there is no legitimate raw growth
        // point on a receive buffer anywhere in these files, tests included.
        // (It used to be forced as well — tcp.rs's first column-0
        // `#[cfg(test)]` is a helper near the top, so the truncating slicer
        // this guard predates handed back a 95-line prefix. `source_guard`
        // covers all 3,909 lines now; the choice below is the strictness.)
        for (file, src) in [
            ("server/blocking.rs", include_str!("blocking.rs")),
            ("server/tcp.rs", include_str!("tcp.rs")),
        ] {
            // Every needle is split and rejoined by `concat!`. This guard
            // lives in one of the files it reads, so a needle written as one
            // literal would match its own source: the presence checks would
            // pass vacuously for BOTH files and the absence check would fail
            // forever. Splitting keeps the joined text out of the haystack.
            assert!(
                src.contains(concat!("let mut accumulated = RecvAccu", "mulator::new();")),
                "{file}: the connection loop must accumulate through RecvAccumulator"
            );
            assert!(
                !src.contains(concat!("accumulated.extend", "_from_slice")),
                "{file}: found a raw growth point on the accumulation buffer — \
                 route it through RecvAccumulator::accept so the ceiling applies"
            );
            assert!(
                src.contains(concat!("accumulated.next_", "message(")),
                "{file}: the connection loop must take its messages from \
                 RecvAccumulator::next_message — that is where the protocol \
                 gate order and the refuse-versus-tear-down outcome live, and \
                 a loop that parses headers itself is a second copy of them"
            );
        }
    }

    /// Source guard for F2: every CA accept loop backs off through
    /// [`AcceptBackoff`], and the count is pinned so a *new* accept loop
    /// cannot be added without one.
    ///
    /// The defect this closes is the same shape as the `RecvAccumulator` one
    /// below — two drivers, one of which had learned the guard. Here neither
    /// had: the blocking loop re-looped instantly on failure (hot spin at
    /// 100% CPU while the log floods, because the failed connection stays
    /// queued), and the async loop did `res?`, so one routine
    /// `ECONNABORTED` stopped the interface accepting for good.
    ///
    /// Whole-file scope and `concat!`-split needles for the same reasons the
    /// guard below documents: an accept loop in a test is still an accept
    /// loop, and this test lives in one of the files it reads.
    #[test]
    fn every_ca_accept_loop_backs_off_through_the_primitive() {
        for (file, src) in [
            ("server/blocking.rs", include_str!("blocking.rs")),
            ("server/tcp.rs", include_str!("tcp.rs")),
            ("server/introspection.rs", include_str!("introspection.rs")),
        ] {
            // One accept loop per file today. Counting rather than merely
            // checking presence is what makes this catch a *newly added*
            // loop that forgot the backoff.
            let loops = src.matches(concat!("self.listener.acc", "ept()")).count()
                + src
                    .matches(concat!("res = listener.acc", "ept() => match res {"))
                    .count()
                + src
                    .matches(concat!("match listener.acc", "ept().aw", "ait {"))
                    .count();
            let backoffs = src.matches(concat!("AcceptBack", "off::new()")).count();
            assert_eq!(
                loops, 1,
                "{file}: expected exactly one production accept loop; if one was \
                 added or removed, update this guard and give it a backoff"
            );
            assert_eq!(
                backoffs, loops,
                "{file}: an accept loop has no AcceptBackoff. A failed accept leaves \
                 the connection queued, so retrying with no delay spins at 100% CPU \
                 exactly when fds or memory have run out"
            );
            assert!(
                src.contains(concat!("backoff.fai", "led()")),
                "{file}: the accept-failure arm must ask the backoff what to do"
            );
            assert!(
                src.contains(concat!("backoff.acce", "pted()")),
                "{file}: a successful accept must reset the give-up budget, or a \
                 busy server under sustained EMFILE eventually stops accepting"
            );
            assert_delay_is_actually_waited(file, src);
        }
    }

    /// The wait must actually happen.
    ///
    /// `failed()` is `#[must_use]`, but binding its result to `_` silences
    /// that and reinstates the hot spin while every other assertion above
    /// still passes. Verified by mutation: replacing the wait with `{}` was
    /// invisible until this check existed. Every call is therefore checked for
    /// an enclosing sleep, and — since the give-up path was removed for C
    /// parity — for the absence of any exit variant.
    ///
    /// Needles are `concat!`-split for the reason given above: this guard
    /// lives in one of the files it reads.
    fn assert_delay_is_actually_waited(file: &str, src: &str) {
        let call = concat!("backoff.fai", "led()");
        let mut calls = 0;
        for (i, _) in src.match_indices(call) {
            calls += 1;
            let before = &src[i.saturating_sub(40)..i];
            assert!(
                before.contains(concat!("sle", "ep(")),
                "{file}: an accept failure is not waited on — the accept loop is \
                 spinning again. Call context: {before:?}"
            );
        }
        assert!(calls > 0, "{file}: no accept-backoff call at all");
        assert!(
            !src.contains(concat!("AcceptRe", "try")),
            "{file}: the give-up path is back. C rsrv never leaves its accept \
             loop (caservertask.c:82-121); an IOC that stops accepting for the \
             life of the process is the failure that removal closed."
        );
    }

    /// (iii) The read timeout actually fires: a socket with a short
    /// `set_read_timeout` and no incoming data returns WouldBlock/TimedOut,
    /// which the driver classifies as an idle close.
    #[test]
    fn recv_timeout_std_fires_on_idle() {
        let (a, _b) = {
            let listener = TcpListener::bind("127.0.0.1:0").unwrap();
            let addr = listener.local_addr().unwrap();
            let client = TcpStream::connect(addr).unwrap();
            let (server, _) = listener.accept().unwrap();
            (server, client)
        };
        a.set_read_timeout(Some(Duration::from_millis(150)))
            .expect("set_read_timeout");
        let mut a = a;
        let mut buf = [0u8; 8];
        let err = a.read(&mut buf).expect_err("idle read must time out");
        assert!(
            is_read_timeout(err.kind()),
            "read timeout must surface as WouldBlock/TimedOut, got {:?}",
            err.kind()
        );
    }

    /// A UDP VERSION prelude with a valid sequence number
    /// (`m_dataType == sequenceNoIsValid`) — libca prepends this to a search
    /// datagram. Makes the responder echo the seq in the reply VERSION and
    /// keep the CA_V411 placeholder.
    fn udp_version_prelude(seq: u32) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_VERSION);
        h.count = CA_MINOR_VERSION;
        h.data_type = 1; // sequenceNoIsValid (caProto.h:128)
        h.cid = seq;
        h.to_bytes().to_vec()
    }

    /// A UDP CA_PROTO_SEARCH request for `pv`. `count` carries the client CA
    /// minor version (must be >= 4); `available` is echoed into the reply.
    fn udp_search_frame(cid: u32, pv: &str) -> Vec<u8> {
        let padded = crate::protocol::pad_string(pv);
        let mut h = CaHeader::new(CA_PROTO_SEARCH);
        h.data_type = 5; // DO_REPLY flag; the UDP path ignores it, present for realism
        h.cid = cid;
        h.available = cid;
        h.set_payload_size(padded.len(), CA_MINOR_VERSION as u32, CA_MINOR_VERSION)
            .expect("modern peer");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&padded);
        f
    }

    /// The reply datagram(s) the SHARED UDP decode produces for `datagram`,
    /// driven entirely in-process. Since the async responder and this blocking
    /// responder both run `udp::parse_search_datagram` + `shape_trailing`, this
    /// is the async responder's exact reply bytes — the byte-parity reference.
    fn reference_udp_reply(
        db: &Arc<PvDatabase>,
        datagram: &[u8],
        tcp_port: u16,
        src: SocketAddr,
    ) -> Vec<Vec<u8>> {
        let mut batch = SearchReplyBatch::default();
        let mut ready: Vec<Vec<u8>> = Vec::new();
        udp::parse_search_datagram(
            datagram,
            db,
            tcp_port,
            src,
            &mut batch,
            &mut ready,
            &mut Deferred::new(Arc::default(), src.ip()),
        );
        if let Some(dg) = batch.shape_trailing() {
            ready.push(dg);
        }
        ready
    }

    /// (S1b-i) End-to-end over a real UDP socket: a VERSION+SEARCH datagram
    /// for a seeded PV draws a SEARCH reply whose bytes equal the shared UDP
    /// decode's output (= the async responder's reply), with the sid sentinel
    /// and the advertised TCP port.
    #[test]
    fn udp_search_reply_over_real_socket_matches_shared_decode() {
        let db = seed_db(&[("BLK:UDP", EpicsValue::Double(1.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let tcp_port = server.tcp_port();

        // Ephemeral UDP responder socket — never the real 5064 (workspace rule).
        let resp = bind_udp_search(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let resp_addr = resp.local_addr().unwrap();

        let srv = server.clone();
        let udp_thread = thread::spawn(move || srv.serve_udp_search(resp));

        let client = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        client
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        let mut dg = udp_version_prelude(0xABCD);
        dg.extend_from_slice(&udp_search_frame(0x42, "BLK:UDP"));
        client.send_to(&dg, resp_addr).unwrap();

        let mut rbuf = vec![0u8; 64 * 1024];
        let (n, from) = client.recv_from(&mut rbuf).expect("SEARCH reply");
        assert_eq!(from, resp_addr, "reply comes from the responder socket");
        let reply = rbuf[..n].to_vec();

        // Byte-parity against the shared decode driven in-process.
        let expected = reference_udp_reply(&db, &dg, tcp_port, client.local_addr().unwrap());
        assert_eq!(expected.len(), 1, "one search → one reply datagram");
        assert_eq!(
            reply, expected[0],
            "blocking UDP responder must ship the shared decode's exact bytes"
        );

        // Structural: leading VERSION echo, then a SEARCH reply carrying the
        // ~0U sid sentinel and the advertised TCP port in data_type.
        assert_eq!(
            u16::from_be_bytes([reply[0], reply[1]]),
            CA_PROTO_VERSION,
            "reply leads with a VERSION echo (CA_V411 peer)"
        );
        let s = &reply[CaHeader::SIZE..];
        assert_eq!(
            u16::from_be_bytes([s[0], s[1]]),
            CA_PROTO_SEARCH,
            "second message is the SEARCH reply"
        );
        assert_eq!(
            u16::from_be_bytes([s[4], s[5]]),
            tcp_port,
            "data_type = advertised TCP port"
        );
        assert_eq!(
            u32::from_be_bytes([s[8], s[9], s[10], s[11]]),
            u32::MAX,
            "sid = ~0U sentinel (use UDP source address)"
        );

        server.shutdown();
        udp_thread.join().unwrap().unwrap();
    }

    /// A search read off the broadcast socket is answered from the
    /// interface's own socket, as `cast_server` answers through `conf->udp`
    /// whichever socket it reads (`cast_server.c:127`).
    #[test]
    fn a_cas_udp2_search_is_answered_from_the_interface_socket() {
        let db = seed_db(&[("BLK:UDP2", EpicsValue::Double(1.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let any = SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0);
        let (bcast, reply) = (UdpSocket::bind(any).unwrap(), UdpSocket::bind(any).unwrap());
        let (bcast_addr, reply_addr) = (bcast.local_addr().unwrap(), reply.local_addr().unwrap());

        let srv = server.clone();
        let udp_thread = thread::spawn(move || srv.serve_udp_responder(&bcast, &reply, "CAS-UDP2"));

        let client = UdpSocket::bind(any).unwrap();
        client
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        let mut dg = udp_version_prelude(1);
        dg.extend_from_slice(&udp_search_frame(0x43, "BLK:UDP2"));
        client.send_to(&dg, bcast_addr).unwrap();

        let mut rbuf = vec![0u8; 64 * 1024];
        let (n, from) = client.recv_from(&mut rbuf).expect("SEARCH reply");
        assert_eq!(
            from, reply_addr,
            "answered from conf->udp, not the bcast socket"
        );
        assert_eq!(search_reply_cids(&rbuf[..n]), vec![0x43]);

        server.shutdown();
        udp_thread.join().unwrap().unwrap();
    }

    /// A recv error is reported and the responder keeps serving
    /// (`cast_server.c:170-178`). The error is injected as the ECONNREFUSED a
    /// connected socket's send to a closed port leaves pending.
    #[test]
    fn a_udp_recv_error_is_reported_and_the_responder_keeps_serving() {
        let db = seed_db(&[("BLK:RERR", EpicsValue::Double(1.0))]);
        let resp = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let resp_addr = resp.local_addr().unwrap();
        resp.connect(SocketAddrV4::new(Ipv4Addr::LOCALHOST, DEAD_PORT))
            .unwrap();
        resp.send(b"x").unwrap();
        let resp = Arc::new(resp);
        let rearm = resp.clone();
        // Replies go out unconnected, as on `conf->udp`: Darwin and the BSDs
        // refuse a `send_to` on a connected socket (EISCONN).
        let reply = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();

        let errors = Arc::new(AtomicUsize::new(0));
        let recorder = RefusalRecorder {
            events: errors.clone(),
        };
        let run = Arc::new(RunControl::running());
        let ctl = run.clone();
        let udp_thread = thread::spawn(move || {
            tracing::subscriber::with_default(recorder, || {
                handle_udp_search_blocking(&resp, &reply, "CAS-UDP", &[], db, 5064, &ctl)
            })
        });
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
        while errors.load(Ordering::Relaxed) == 0 {
            assert!(
                std::time::Instant::now() < deadline,
                "the recv error was not reported"
            );
            thread::sleep(Duration::from_millis(10));
        }

        let client = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        client
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        rearm.connect(client.local_addr().unwrap()).unwrap();
        client
            .send_to(
                &[udp_version_prelude(7), udp_search_frame(7, "BLK:RERR")].concat(),
                resp_addr,
            )
            .unwrap();
        let mut rbuf = vec![0u8; 64 * 1024];
        let (n, _) = client
            .recv_from(&mut rbuf)
            .expect("the responder still answers");
        assert_eq!(search_reply_cids(&rbuf[..n]), vec![7]);

        run.stop();
        udp_thread.join().unwrap().unwrap();
    }

    /// The blocking driver's server for [`udp::waiting_search_tests`].
    fn serve_searches(
        db: Arc<PvDatabase>,
        waiting: Arc<WaitingSearches>,
    ) -> udp::waiting_search_tests::Served {
        let resp = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let target = resp.local_addr().unwrap();
        let run = Arc::new(RunControl::sharing(waiting));
        let server = BlockingCaServer::with_run(
            TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap(),
            db.clone(),
            Arc::default(),
            ServerCaps::from_env(),
            run.clone(),
        )
        .unwrap();
        let circuits = server.local_addr().unwrap();
        let accept = thread::spawn(move || server.serve());
        let ctl = run.clone();
        let udp_thread = thread::spawn(move || {
            handle_udp_search_blocking(&resp, &resp, "CAS-UDP", &[], db, 5064, &ctl)
        });
        udp::waiting_search_tests::Served {
            target,
            circuits,
            stop: Box::new(move || {
                run.stop();
                udp_thread.join().unwrap().unwrap();
                accept.join().unwrap().unwrap();
            }),
        }
    }

    #[test]
    fn a_full_blocking_responder_drops_a_hosts_search() {
        udp::waiting_search_tests::a_full_server_drops_a_hosts_search(serve_searches);
    }

    #[test]
    fn ten_thousand_names_of_a_client_wait_at_a_blocking_responder() {
        udp::waiting_search_tests::ten_thousand_names_of_a_client_wait(serve_searches);
    }

    #[test]
    fn a_repeated_search_joins_the_one_that_waits_at_a_blocking_responder() {
        udp::waiting_search_tests::a_repeated_search_joins_the_one_that_waits(serve_searches);
    }

    #[test]
    fn names_are_answered_in_the_order_they_are_found_at_a_blocking_responder() {
        udp::waiting_search_tests::names_are_answered_in_the_order_they_are_found(serve_searches);
    }

    #[test]
    fn a_lookup_that_panics_ends_no_other_at_a_blocking_responder() {
        udp::waiting_search_tests::a_lookup_that_panics_ends_no_other(serve_searches);
    }

    #[test]
    fn a_hung_lookup_is_given_up_at_a_blocking_responder() {
        udp::waiting_search_tests::a_hung_lookup_is_given_up(serve_searches);
    }

    #[test]
    fn a_blocking_responder_stopped_while_full_ends_every_lookup() {
        udp::waiting_search_tests::a_stop_while_full_ends_every_lookup(serve_searches);
    }

    #[test]
    fn a_closed_blocking_responder_answers_no_search() {
        udp::waiting_search_tests::a_closed_server_answers_no_search(serve_searches);
    }

    #[test]
    fn a_closed_blocking_servers_circuits_answer_no_search() {
        udp::waiting_search_tests::a_closed_servers_circuits_answer_no_search(serve_searches);
    }

    #[test]
    fn a_blocking_circuits_search_without_room_is_unanswered() {
        udp::waiting_search_tests::a_circuits_search_without_room_is_unanswered(serve_searches);
    }

    #[test]
    fn a_blocking_circuits_hung_lookup_is_given_up() {
        udp::waiting_search_tests::a_circuits_hung_lookup_is_given_up(serve_searches);
    }

    /// No `ParkToken` is taken under a runtime, so a responder started inside
    /// one returns before it reads a datagram.
    #[cfg(tokio_backend)]
    #[test]
    fn a_responder_inside_a_runtime_returns_before_its_first_datagram() {
        let resp = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(1)
            .build()
            .unwrap();
        let _entered = rt.enter();
        let run = RunControl::running();
        let res =
            handle_udp_search_blocking(&resp, &resp, "CAS-UDP", &[], seed_db(&[]), 5064, &run);
        assert!(matches!(res, Err(CaError::Protocol(_))), "{res:?}");
    }

    /// A search from an `EPICS_CAS_IGNORE_ADDR_LIST` source draws no reply,
    /// one from any other source does (`cast_server.c:182-189`).
    #[test]
    fn a_search_from_an_ignored_source_is_not_answered() {
        let db = seed_db(&[("BLK:IGN", EpicsValue::Double(1.0))]);
        let resp = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let resp_addr = resp.local_addr().unwrap();
        let run = Arc::new(RunControl::running());
        let ctl = run.clone();
        let udp_thread = thread::spawn(move || {
            handle_udp_search_blocking(
                &resp,
                &resp,
                "CAS-UDP",
                &[Ipv4Addr::LOCALHOST],
                db,
                5064,
                &ctl,
            )
        });

        let mut rbuf = vec![0u8; 64 * 1024];
        let ignored = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        ignored
            .set_read_timeout(Some(Duration::from_millis(500)))
            .unwrap();
        ignored
            .send_to(
                &[udp_version_prelude(1), udp_search_frame(1, "BLK:IGN")].concat(),
                resp_addr,
            )
            .unwrap();
        let other = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::new(127, 0, 0, 2), 0)).unwrap();
        other
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        other
            .send_to(
                &[udp_version_prelude(2), udp_search_frame(2, "BLK:IGN")].concat(),
                resp_addr,
            )
            .unwrap();

        let (n, _) = other
            .recv_from(&mut rbuf)
            .expect("the other source is answered");
        assert_eq!(search_reply_cids(&rbuf[..n]), vec![2]);
        assert!(
            ignored.recv_from(&mut rbuf).is_err(),
            "the ignored source drew a reply"
        );

        run.stop();
        udp_thread.join().unwrap().unwrap();
    }

    /// The SEARCH-reply cids a reply datagram carries. One datagram can hold
    /// several — that is what the FIONREAD batch-up coalescing does — so this
    /// walks the whole datagram rather than reading a single header.
    fn search_reply_cids(dg: &[u8]) -> Vec<u32> {
        let mut cids = Vec::new();
        let mut off = 0usize;
        while off + CaHeader::SIZE <= dg.len() {
            let cmmd = u16::from_be_bytes([dg[off], dg[off + 1]]);
            let postsize = u16::from_be_bytes([dg[off + 2], dg[off + 3]]) as usize;
            if cmmd == CA_PROTO_SEARCH {
                cids.push(u32::from_be_bytes([
                    dg[off + 12],
                    dg[off + 13],
                    dg[off + 14],
                    dg[off + 15],
                ]));
            }
            off += CaHeader::SIZE + postsize;
        }
        cids
    }

    /// One datagram, or `None` once `remaining` elapses — the reader shape
    /// `fact_budget::barrier` drives.
    fn recv_datagram(sock: &UdpSocket, remaining: Duration) -> Option<Vec<u8>> {
        sock.set_read_timeout(Some(remaining)).ok()?;
        let mut buf = vec![0u8; 64 * 1024];
        match sock.recv_from(&mut buf) {
            Ok((n, _)) => Some(buf[..n].to_vec()),
            Err(e) if is_read_timeout(e.kind()) => None,
            Err(e) => panic!("recv_from: {e}"),
        }
    }

    /// (S1b-i) An unknown PV draws NO UDP reply. C `search_reply_udp` has no
    /// DO_REPLY branch on the UDP path (only `search_reply_tcp` emits
    /// NOT_FOUND), so the responder is silent and the client recv times out.
    #[test]
    fn nonexistent_pv_gets_no_udp_reply() {
        let db = seed_db(&[("BLK:EXISTS", EpicsValue::Long(1))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db).unwrap());
        let resp = bind_udp_search(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let resp_addr = resp.local_addr().unwrap();
        let srv = server.clone();
        let udp_thread = thread::spawn(move || srv.serve_udp_search(resp));

        let client = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let mut dg = udp_version_prelude(1);
        dg.extend_from_slice(&udp_search_frame(9, "BLK:DOES_NOT_EXIST"));
        client.send_to(&dg, resp_addr).unwrap();
        // The barrier is a name the responder MUST answer, sent after the one
        // it must not. One responder thread reads both from one socket in
        // arrival order, so a reply for cid 9 cannot overtake this one — which
        // is what a read window could never establish.
        let mut probe = udp_version_prelude(1);
        probe.extend_from_slice(&udp_search_frame(10, "BLK:EXISTS"));
        client.send_to(&probe, resp_addr).unwrap();

        fact_budget::barrier::until(
            "an unknown PV must draw NO UDP reply",
            |dg: &Vec<u8>| search_reply_cids(dg).contains(&9),
            |dg: &Vec<u8>| search_reply_cids(dg).contains(&10),
            |remaining| recv_datagram(&client, remaining),
        );

        server.shutdown();
        udp_thread.join().unwrap().unwrap();
    }

    /// (FIONREAD batch-up) A same-source search burst coalesces into ONE reply
    /// datagram. Both search datagrams are queued in the responder socket's
    /// recv queue BEFORE the responder starts, so the FIONREAD gate holds the
    /// first reply (queue not yet drained) and flushes both together on drain
    /// — C `cast_server.c:268-281`. Bytes equal the shared decode driven
    /// through ONE batch, and no second datagram is emitted.
    ///
    /// unix-only: the "queued BEFORE the responder starts" premise is the
    /// POSIX loopback contract — `send_to` enqueues synchronously and
    /// FIONREAD reports the queue total. Windows's loopback delivery is
    /// asynchronous, so the responder observed an empty queue after datagram
    /// 1 and replied per datagram (measured, PR #56 CI 2026-07-24). The
    /// driver under test runs on `exec_backend`, which refuses Windows at
    /// compile time (`epics-libcom-rs/src/lib.rs`).
    ///
    /// `udp_source_change_flushes_held_batch_to_prior_peer` below shares the
    /// premise but stays ungated: its observable outcome (each peer gets
    /// exactly its own reply bytes) is the same whether or not the burst was
    /// queued when the responder first read, and it passes on Windows.
    #[cfg(unix)]
    #[test]
    fn udp_same_source_burst_coalesces_into_one_reply() {
        let db = seed_db(&[("BLK:BURST", EpicsValue::Double(1.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let tcp_port = server.tcp_port();

        let resp = bind_udp_search(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let resp_addr = resp.local_addr().unwrap();

        let client = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let client_addr = client.local_addr().unwrap();

        // Queue both datagrams (localhost `send_to` enqueues synchronously)
        // BEFORE the responder reads anything, so the burst is guaranteed to
        // be in the recv queue when FIONREAD is checked after datagram 1.
        let mut dg1 = udp_version_prelude(0x1111);
        dg1.extend_from_slice(&udp_search_frame(0x01, "BLK:BURST"));
        let mut dg2 = udp_version_prelude(0x2222);
        dg2.extend_from_slice(&udp_search_frame(0x02, "BLK:BURST"));
        client.send_to(&dg1, resp_addr).unwrap();
        client.send_to(&dg2, resp_addr).unwrap();

        let srv = server.clone();
        let udp_thread = thread::spawn(move || srv.serve_udp_search(resp));

        client
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        let mut rbuf = vec![0u8; 64 * 1024];
        let (n, from) = client.recv_from(&mut rbuf).expect("coalesced SEARCH reply");
        assert_eq!(from, resp_addr, "reply comes from the responder socket");
        let reply = rbuf[..n].to_vec();

        // No SECOND reply datagram: the same-source burst coalesced into one.
        // A third search is the barrier — the responder reads it after both
        // burst datagrams off the one socket it serves, so a split reply
        // carrying cid 0x01 or 0x02 cannot overtake the reply for cid 0x03.
        let mut probe = udp_version_prelude(0x3333);
        probe.extend_from_slice(&udp_search_frame(0x03, "BLK:BURST"));
        client.send_to(&probe, resp_addr).unwrap();
        fact_budget::barrier::until(
            "same-source burst must coalesce into ONE reply datagram",
            |dg: &Vec<u8>| {
                let cids = search_reply_cids(dg);
                cids.contains(&0x01) || cids.contains(&0x02)
            },
            |dg: &Vec<u8>| search_reply_cids(dg).contains(&0x03),
            |remaining| recv_datagram(&client, remaining),
        );

        // Byte-parity: drive BOTH datagrams through the shared decode into ONE
        // batch (exactly what the responder's held batch does), then shape.
        let expected = {
            let mut batch = SearchReplyBatch::default();
            let mut ready: Vec<Vec<u8>> = Vec::new();
            udp::parse_search_datagram(
                &dg1,
                &db,
                tcp_port,
                client_addr,
                &mut batch,
                &mut ready,
                &mut Deferred::new(Arc::default(), client_addr.ip()),
            );
            udp::parse_search_datagram(
                &dg2,
                &db,
                tcp_port,
                client_addr,
                &mut batch,
                &mut ready,
                &mut Deferred::new(Arc::default(), client_addr.ip()),
            );
            assert!(
                ready.is_empty(),
                "two small searches stay under the mid-parse flush threshold"
            );
            batch.shape_trailing().expect("merged reply bytes")
        };
        assert_eq!(
            reply, expected,
            "coalesced reply must equal the shared decode's merged bytes"
        );

        // Structural: leads with ONE VERSION echo and carries strictly more
        // than a single datagram's reply (proving datagram 2's reply merged in).
        assert_eq!(
            u16::from_be_bytes([reply[0], reply[1]]),
            CA_PROTO_VERSION,
            "coalesced reply leads with a single VERSION echo"
        );
        let single = reference_udp_reply(&db, &dg1, tcp_port, client_addr);
        assert_eq!(single.len(), 1);
        assert!(
            reply.len() > single[0].len(),
            "coalesced reply must carry more than one datagram's worth of SEARCH replies"
        );

        server.shutdown();
        udp_thread.join().unwrap().unwrap();
    }

    /// (FIONREAD batch-up) A datagram from a different source flushes the held
    /// batch to the PRIOR peer before adopting the new one — C
    /// `cast_server.c:205-214`. Peer A's datagram, then peer B's, are queued
    /// before the responder starts; the responder holds A's reply (B pending),
    /// then B's arrival (a different source) flushes A's reply to A, and B's
    /// own reply flushes on queue drain. Each peer receives exactly its own
    /// reply bytes at its own address.
    #[test]
    fn udp_source_change_flushes_held_batch_to_prior_peer() {
        let db = seed_db(&[("BLK:SRC", EpicsValue::Double(2.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let tcp_port = server.tcp_port();

        let resp = bind_udp_search(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let resp_addr = resp.local_addr().unwrap();

        // Two distinct client sockets = two distinct source addresses.
        let client_a = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let client_b = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let a_addr = client_a.local_addr().unwrap();
        let b_addr = client_b.local_addr().unwrap();

        // Queue A then B before the responder starts (arrival order is A, B
        // because localhost `send_to` enqueues synchronously in call order).
        let mut dg_a = udp_version_prelude(0xAAAA);
        dg_a.extend_from_slice(&udp_search_frame(0x0A, "BLK:SRC"));
        let mut dg_b = udp_version_prelude(0xBBBB);
        dg_b.extend_from_slice(&udp_search_frame(0x0B, "BLK:SRC"));
        client_a.send_to(&dg_a, resp_addr).unwrap();
        client_b.send_to(&dg_b, resp_addr).unwrap();

        let srv = server.clone();
        let udp_thread = thread::spawn(move || srv.serve_udp_search(resp));

        client_a
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        client_b
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();

        let mut abuf = vec![0u8; 64 * 1024];
        let (an, afrom) = client_a.recv_from(&mut abuf).expect("A's reply");
        assert_eq!(
            afrom, resp_addr,
            "A's reply comes from the responder socket"
        );
        let a_reply = abuf[..an].to_vec();

        let mut bbuf = vec![0u8; 64 * 1024];
        let (bn, bfrom) = client_b.recv_from(&mut bbuf).expect("B's reply");
        assert_eq!(
            bfrom, resp_addr,
            "B's reply comes from the responder socket"
        );
        let b_reply = bbuf[..bn].to_vec();

        // Each peer gets exactly its own datagram's reply bytes — no
        // cross-contamination and no coalescing across the source change.
        let expect_a = reference_udp_reply(&db, &dg_a, tcp_port, a_addr);
        let expect_b = reference_udp_reply(&db, &dg_b, tcp_port, b_addr);
        assert_eq!(expect_a.len(), 1);
        assert_eq!(expect_b.len(), 1);
        assert_eq!(a_reply, expect_a[0], "peer A receives A's reply bytes");
        assert_eq!(b_reply, expect_b[0], "peer B receives B's reply bytes");

        // Neither peer receives a second datagram — and this now checks both,
        // where the window it replaces only ever checked A. Each peer sends one
        // more search with a fresh cid; that reply must be the next datagram it
        // sees, so a duplicate of the first exchange cannot hide behind it.
        let mut probe_a = udp_version_prelude(0xCCCC);
        probe_a.extend_from_slice(&udp_search_frame(0x0C, "BLK:SRC"));
        client_a.send_to(&probe_a, resp_addr).unwrap();
        fact_budget::barrier::until(
            "peer A must receive exactly one reply",
            |dg: &Vec<u8>| {
                let cids = search_reply_cids(dg);
                cids.contains(&0x0A) || cids.contains(&0x0B)
            },
            |dg: &Vec<u8>| search_reply_cids(dg).contains(&0x0C),
            |remaining| recv_datagram(&client_a, remaining),
        );

        let mut probe_b = udp_version_prelude(0xDDDD);
        probe_b.extend_from_slice(&udp_search_frame(0x0D, "BLK:SRC"));
        client_b.send_to(&probe_b, resp_addr).unwrap();
        fact_budget::barrier::until(
            "peer B must receive exactly one reply",
            |dg: &Vec<u8>| {
                let cids = search_reply_cids(dg);
                cids.contains(&0x0A) || cids.contains(&0x0B)
            },
            |dg: &Vec<u8>| search_reply_cids(dg).contains(&0x0D),
            |remaining| recv_datagram(&client_b, remaining),
        );

        server.shutdown();
        udp_thread.join().unwrap().unwrap();
    }

    /// (FIONREAD batch-up, TCP) Two READ_NOTIFYs pipelined in one write each
    /// draw a byte-correct reply. C `camsgtask.c:52-67` holds replies while the
    /// socket has bytes pending and flushes when it drains, so the two replies
    /// leave in one batched write.
    ///
    /// The batching itself is NOT observable at the client: TCP is a byte
    /// stream, so two replies delivered in one `write` are indistinguishable
    /// from two `write`s — asserting "one write" would require instrumenting
    /// the server's socket writes, which this test deliberately does not fake.
    /// It asserts the observable contract instead: both replies arrive and
    /// each equals the shared dispatch handler's exact bytes.
    #[test]
    fn tcp_pipelined_read_notifies_each_get_correct_reply() {
        const DBR_DOUBLE: u16 = 6;
        let db = seed_db(&[("BLK:PIPE", EpicsValue::Double(7.5))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);

        c.write_all(&version_frame()).unwrap();
        c.write_all(&client_name_frame("tester")).unwrap();
        c.write_all(&host_name_frame("testhost")).unwrap();
        c.write_all(&create_chan_frame(0x1234, "BLK:PIPE")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);

        // Two READ_NOTIFYs, different ioids, sent in ONE write (pipelined).
        let ioid1 = 0x0000_AA01;
        let ioid2 = 0x0000_AA02;
        let mut pipelined = read_notify_frame(sid, ioid1, DBR_DOUBLE);
        pipelined.extend_from_slice(&read_notify_frame(sid, ioid2, DBR_DOUBLE));
        c.write_all(&pipelined).unwrap();

        // Collect both READ_NOTIFY replies (order preserved on one circuit).
        let mut replies: Vec<Vec<u8>> = Vec::new();
        for _ in 0..64 {
            let frame = read_one_frame(&mut c);
            if u16::from_be_bytes([frame[0], frame[1]]) == CA_PROTO_READ_NOTIFY {
                replies.push(frame);
                if replies.len() == 2 {
                    break;
                }
            }
        }
        assert_eq!(replies.len(), 2, "both pipelined READ_NOTIFYs must reply");

        // Each reply echoes its own ioid in m_available (bytes 12..16).
        let ioid_of = |r: &[u8]| u32::from_be_bytes([r[12], r[13], r[14], r[15]]);
        assert_eq!(ioid_of(&replies[0]), ioid1, "first reply echoes ioid1");
        assert_eq!(ioid_of(&replies[1]), ioid2, "second reply echoes ioid2");

        // Byte-for-byte parity against the shared dispatch handler.
        let ref1 = reference_read_notify_reply(&db, "BLK:PIPE", 0x1234, ioid1, DBR_DOUBLE);
        let ref2 = reference_read_notify_reply(&db, "BLK:PIPE", 0x1234, ioid2, DBR_DOUBLE);
        assert_eq!(
            replies[0], ref1,
            "first reply must match shared dispatch bytes"
        );
        assert_eq!(
            replies[1], ref2,
            "second reply must match shared dispatch bytes"
        );

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    // ---- S1c part (a): the monitor event-task (EVENT_ADD / EVENT_CANCEL) ----

    /// DBR_DOUBLE: a plain scalar double monitor. It carries no timestamp
    /// field, so the encoded frame is deterministic — the byte-parity
    /// references below need not reproduce a wall-clock stamp.
    const DBR_DOUBLE_MON: u16 = 6;

    /// A CA_PROTO_EVENT_ADD (monitor subscribe) frame for a scalar DBR_DOUBLE
    /// with mask DBE_VALUE|DBE_ALARM — the 16-byte extended monitor request the
    /// async server also parses (cf. `event_add_frame` in the tcp.rs tests).
    fn event_add_double_frame(sid: u32, sub_id: u32) -> Vec<u8> {
        event_add_double_frame_masked(sid, sub_id, 3)
    }

    /// [`event_add_double_frame`] with the `DBE_*` select spelled out, so a
    /// test about what a *narrow* mask still receives states its mask instead
    /// of inheriting the wide default.
    fn event_add_double_frame_masked(sid: u32, sub_id: u32, mask: u16) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_EVENT_ADD);
        h.data_type = DBR_DOUBLE_MON;
        h.count = 1;
        h.cid = sid;
        h.available = sub_id;
        h.set_payload_size(16, 1, CA_MINOR_VERSION)
            .expect("modern peer accepts the extended header");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&0f32.to_be_bytes()); // low
        f.extend_from_slice(&0f32.to_be_bytes()); // high
        f.extend_from_slice(&0f32.to_be_bytes()); // to
        f.extend_from_slice(&mask.to_be_bytes()); // mask: the caller's select
        f.extend_from_slice(&0u16.to_be_bytes()); // pad
        f
    }

    /// BR-3, the blocking driver's half: when the database destroys what a
    /// channel serves, that channel is retired with
    /// `CA_PROTO_SERVER_DISCONN` here too, not only on the async driver.
    ///
    /// The subscription asks for `DBE_VALUE` alone, which is the whole point:
    /// C delivers a disconnect through NO event mask — `cac::disconnectAllIO`
    /// (`modules/ca/src/client/cac.cpp:676-694` at R7.0.10, reached from
    /// `cac::verifyAndDisconnectChan` at `:1168-1181`) walks the channel's IO
    /// list and raises `ECA_DISCONN` on every entry with no `select` test —
    /// so a value-only monitor learns its channel died exactly as an alarm
    /// subscriber does. Without the retirement this driver ended the
    /// subscription in silence and the client kept the last value, believing
    /// it live.
    ///
    /// This driver is the ONLY receive loop on RTEMS
    /// (`epics_embedded_target` compiles `server::tcp::handle_client` out), so
    /// a disconnect that leaks through the async sweep alone reaches no
    /// embedded client at all.
    #[test]
    fn destroying_a_pv_retires_the_blocking_drivers_channel() {
        const CID: u32 = 0x0BAD_C0DE;
        let db = Arc::new(PvDatabase::new());
        block_on_sync(db.add_pv("BLK:BR3", EpicsValue::Double(1.0)))
            .expect("no async runtime on this thread")
            .expect("add_pv");

        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&create_chan_frame(CID, "BLK:BR3")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);

        // DBE_VALUE only (select == 1).
        c.write_all(&event_add_double_frame_masked(sid, 1, 1))
            .unwrap();
        // The initial monitor reply proves the subscription is live before the
        // destruction, so the disconnect below cannot be mistaken for a
        // subscription that never started.
        let _ = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);

        block_on_sync(db.remove_simple_pv("BLK:BR3"))
            .expect("no async runtime on this thread")
            .expect("was registered");

        let frame = read_until_cmmd(&mut c, crate::protocol::CA_PROTO_SERVER_DISCONN);
        assert_eq!(
            u32::from_be_bytes([frame[8], frame[9], frame[10], frame[11]]),
            CID,
            "SERVER_DISCONN carries the CLIENT's cid, which is what libca \
             demultiplexes on (`cac::verifyAndDisconnectChan` looks the cid up \
             in `chanTable`) — not the server's sid"
        );

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// The blocking driver answers a put callback in flight on a destroyed PV
    /// before the channel's retirement frame, as the async server does:
    /// `~gateVcData` posts it canceled (gateVc.cc:430-433) ahead of `~casPV`'s
    /// channel destroy, and libca would give it ECA_DISCONN past
    /// `CA_PROTO_SERVER_DISCONN`.
    #[test]
    fn a_put_callback_in_flight_is_answered_before_its_channel_retires() {
        use epics_base_rs::server::pv::WriteForward;
        const CID: u32 = 0x0BAD_0001;
        let db = Arc::new(PvDatabase::new());
        block_on_sync(db.add_pv("BLK:WIO", EpicsValue::Double(1.0)))
            .expect("no async runtime on this thread")
            .expect("add_pv");
        let open = Arc::new(std::sync::Mutex::new(Vec::new()));
        simple_pv(&db, "BLK:WIO").set_write_hook(Arc::new({
            let open = open.clone();
            move |_value, _ctx| {
                let open = open.clone();
                Box::pin(async move {
                    let forward: WriteForward =
                        epics_base_rs::server::pv::forward_at_once(move |done| {
                            open.lock().unwrap().extend(done);
                            Ok(())
                        });
                    Ok(forward)
                })
            }
        }));

        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(30))).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&create_chan_frame(CID, "BLK:WIO")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);
        // A monitor, so the retirement has a subscription to finish too.
        c.write_all(&event_add_double_frame_masked(sid, 1, 1))
            .unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);
        c.write_all(&put_frame(
            CA_PROTO_WRITE_NOTIFY,
            epics_base_rs::types::DBR_DOUBLE,
            1,
            sid,
            7,
            &5f64.to_be_bytes(),
        ))
        .unwrap();
        let sent = std::time::Instant::now();
        while open.lock().unwrap().is_empty() {
            assert!(sent.elapsed() < Duration::from_secs(5), "sent upstream");
            thread::sleep(Duration::from_millis(5));
        }

        block_on_sync(db.remove_simple_pv("BLK:WIO"))
            .expect("no async runtime on this thread")
            .expect("was registered");

        // Read the whole stream, as `two_monitors_on_one_channel_retire_it_once`
        // does: EOF comes after every frame the event task stages.
        c.shutdown(std::net::Shutdown::Write).unwrap();
        let mut acc: Vec<u8> = Vec::new();
        let mut buf = [0u8; 4096];
        loop {
            match c.read(&mut buf) {
                Ok(0) => break,
                Ok(n) => acc.extend_from_slice(&buf[..n]),
                Err(e) => panic!("the circuit never reached EOF: {e}"),
            }
        }
        let mut seen: Vec<(u16, u32, u32)> = Vec::new();
        let mut i = 0;
        while i + CaHeader::SIZE <= acc.len() {
            let (h, size) = CaHeader::from_bytes_extended(&acc[i..]).expect("header");
            seen.push((h.cmmd, h.cid, h.available));
            i += size + h.actual_postsize();
        }
        assert_eq!(
            seen,
            [
                (CA_PROTO_WRITE_NOTIFY, crate::protocol::ECA_PUTFAIL, 7),
                (
                    crate::protocol::CA_PROTO_ERROR,
                    CID,
                    crate::protocol::ECA_NOCONVERT
                ),
                (crate::protocol::CA_PROTO_SERVER_DISCONN, CID, 0),
            ]
        );

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// Two monitors on ONE channel produce ONE retirement frame.
    ///
    /// The boundary the once-per-channel rule exists for. libca resolves
    /// `CA_PROTO_SERVER_DISCONN` against its client-wide `chanTable`
    /// (`cac::verifyAndDisconnectChan`, `modules/ca/src/client/cac.cpp:1168-1181`
    /// at R7.0.10), which a disconnected channel stays in, so a per-subscription
    /// frame would re-run `cac::disconnectChannel` on a channel already moved to
    /// the search list — wrong on the wire, not merely noisy.
    #[test]
    fn two_monitors_on_one_channel_retire_it_once() {
        const CID: u32 = 0x0BAD_F00D;
        let db = Arc::new(PvDatabase::new());
        block_on_sync(db.add_pv("BLK:BR3ONCE", EpicsValue::Double(1.0)))
            .expect("no async runtime on this thread")
            .expect("add_pv");

        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        // A liveness bound only. Nothing in this test concludes anything from
        // a read that times out: every assertion below is over the bytes the
        // server actually wrote, so a timeout is a hang and is reported as
        // one.
        c.set_read_timeout(Some(Duration::from_secs(30))).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&create_chan_frame(CID, "BLK:BR3ONCE")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);

        for sub_id in [1u32, 2] {
            c.write_all(&event_add_double_frame_masked(sid, sub_id, 1))
                .unwrap();
            let _ = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);
        }

        block_on_sync(db.remove_simple_pv("BLK:BR3ONCE"))
            .expect("no async runtime on this thread")
            .expect("was registered");

        // Count over the WHOLE stream this circuit will ever carry, rather
        // than over a silence interval: half-closing our write side is an EOF
        // to the server's read loop, and its teardown is `drop(ev_tx)` then
        // `event_job.join()`, so the event task first drains every control
        // message still queued — a second retirement among them, if this
        // driver still emitted one — and writes it under the same send lock
        // before the socket is closed. TCP then delivers all of it ahead of
        // the FIN. A loaded host makes this slower, never different; the
        // quiet window it replaces was decided by whichever of the two the
        // scheduler got to first.
        c.shutdown(std::net::Shutdown::Write).unwrap();
        let mut acc: Vec<u8> = Vec::new();
        let mut buf = [0u8; 4096];
        loop {
            match c.read(&mut buf) {
                Ok(0) => break,
                Ok(n) => acc.extend_from_slice(&buf[..n]),
                Err(e) => panic!("the circuit never reached EOF: {e}"),
            }
        }

        let mut disconns: Vec<u32> = Vec::new();
        let mut i = 0;
        while i + CaHeader::SIZE <= acc.len() {
            let cmmd = u16::from_be_bytes([acc[i], acc[i + 1]]);
            let postsize = u16::from_be_bytes([acc[i + 2], acc[i + 3]]) as usize;
            if cmmd == crate::protocol::CA_PROTO_SERVER_DISCONN {
                disconns.push(u32::from_be_bytes([
                    acc[i + 8],
                    acc[i + 9],
                    acc[i + 10],
                    acc[i + 11],
                ]));
            }
            i += CaHeader::SIZE + postsize;
        }
        assert_eq!(
            disconns,
            vec![CID],
            "the channel is retired exactly once however many monitors were \
             on it, and the frame carries the CLIENT's cid"
        );

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// epics-base #934 (4128a7c07): `event_add_action` refuses a truncated
    /// `struct mon_info` — `m_postsize < sizeof(*pmi)` (16 bytes) joins the
    /// INVALID_DB_REQ pre-lookup gate and returns RSRV_ERROR with NO reply
    /// frame. Pre-fix a short payload was accepted with a defaulted
    /// DBE_VALUE|DBE_ALARM mask C never applies.
    #[test]
    fn event_add_with_truncated_mon_info_drops_silently() {
        let db = seed_db(&[("SHORT:MON", EpicsValue::Double(1.0))]);
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        let peer: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        state.apply_connection_identity(peer, None, None);
        let (outbox, mut drain) = outbox::channel();

        let run = |state: &mut ClientState, frame: Vec<u8>| {
            let (hdr, hdr_size) =
                CaHeader::from_bytes_for_peer(&frame, state.client_minor_version()).unwrap();
            let payload = frame[hdr_size..].to_vec();
            block_on_sync(dispatch_message(
                &hdr,
                &payload,
                state,
                &db,
                &outbox,
                peer,
                None,
                SubscriptionDelivery::HandOff,
            ))
            .unwrap()
            .unwrap();
        };
        run(&mut state, version_frame());
        run(&mut state, create_chan_frame(0x1234, "SHORT:MON"));
        let sid = created_sid(&mut drain);
        while drain.try_next().is_some() {}

        // 8-byte payload: two dead-band floats, mask and pad missing.
        let mut h = CaHeader::new(CA_PROTO_EVENT_ADD);
        h.data_type = DBR_DOUBLE_MON;
        h.count = 1;
        h.cid = sid;
        h.available = 77;
        h.set_payload_size(8, 1, CA_MINOR_VERSION).unwrap();
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&0f32.to_be_bytes());
        f.extend_from_slice(&0f32.to_be_bytes());

        let (hdr, hdr_size) =
            CaHeader::from_bytes_for_peer(&f, state.client_minor_version()).unwrap();
        let payload = f[hdr_size..].to_vec();
        let outcome = register_subscription(&hdr, &payload, &mut state, &outbox);
        assert!(
            outcome.is_err(),
            "truncated mon_info must be RSRV_ERROR, not an installed subscription"
        );
        // Silent, like C: no CA_PROTO_ERROR (or any) frame precedes the drop.
        assert!(
            drain.try_next().is_none(),
            "C event_add_action sends nothing before RSRV_ERROR"
        );
    }

    /// Build a WRITE / WRITE_NOTIFY frame with an explicit wire count and
    /// payload, for the epics-base #934 cross-check tests below.
    fn put_frame(
        cmmd: u16,
        data_type: u16,
        count: u32,
        sid: u32,
        ioid: u32,
        payload: &[u8],
    ) -> Vec<u8> {
        let mut h = CaHeader::new(cmmd);
        h.data_type = data_type;
        h.cid = sid;
        h.available = ioid;
        h.set_payload_size(payload.len(), count, CA_MINOR_VERSION)
            .expect("modern peer accepts the extended header");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(payload);
        f
    }

    /// Session helper for the #934 write tests: VERSION + CREATE_CHAN for
    /// `pv`, outbox drained of the create replies.
    fn write_test_session(
        pv: &str,
        seed: EpicsValue,
    ) -> (
        Arc<PvDatabase>,
        ClientState,
        outbox::Outbox,
        OutboxDrain,
        u32,
    ) {
        write_test_session_on(seed_db(&[(pv, seed)]), pv)
    }

    /// [`write_test_session`] on a database the caller built.
    fn write_test_session_on(
        db: Arc<PvDatabase>,
        pv: &str,
    ) -> (
        Arc<PvDatabase>,
        ClientState,
        outbox::Outbox,
        OutboxDrain,
        u32,
    ) {
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        let peer: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        state.apply_connection_identity(peer, None, None);
        let (outbox, mut drain) = outbox::channel();
        for frame in [version_frame(), create_chan_frame(0x1234, pv)] {
            let (hdr, hdr_size) =
                CaHeader::from_bytes_for_peer(&frame, state.client_minor_version()).unwrap();
            let payload = frame[hdr_size..].to_vec();
            block_on_sync(dispatch_message(
                &hdr,
                &payload,
                &mut state,
                &db,
                &outbox,
                peer,
                None,
                SubscriptionDelivery::HandOff,
            ))
            .unwrap()
            .unwrap();
        }
        let sid = created_sid(&mut drain);
        while drain.try_next().is_some() {}
        (db, state, outbox, drain, sid)
    }

    /// The sid the queued CREATE_CHAN reply carries in `m_available`.
    fn created_sid(drain: &mut OutboxDrain) -> u32 {
        while let Some(f) = drain.try_next() {
            if u16::from_be_bytes([f[0], f[1]]) == CA_PROTO_CREATE_CHAN {
                return u32::from_be_bytes([f[12], f[13], f[14], f[15]]);
            }
        }
        panic!("no CREATE_CHAN reply")
    }

    /// A put callback whose end the caller decides.
    fn put_in_flight(state: &mut ClientState, db: &Arc<PvDatabase>, outbox: &Outbox, sid: u32) {
        let put = write_notify_frame(sid, 0x71, DBR_DOUBLE_MON, 7.5);
        let (hdr, size) =
            CaHeader::from_bytes_for_peer(&put, state.client_minor_version()).unwrap();
        block_on_sync(dispatch_message(
            &hdr,
            &put[size..],
            state,
            db,
            outbox,
            "127.0.0.1:5064".parse().unwrap(),
            None,
            SubscriptionDelivery::HandOff,
        ))
        .unwrap()
        .unwrap();
        assert!(!state.event_user().owes_reply(), "the put has ended");
    }

    /// Run `end`, the end of a put callback on `name`, on a thread of its own
    /// while this one holds the send lock.
    fn ends_beside_a_holder_of_the_send_lock(
        db: Arc<PvDatabase>,
        name: &str,
        end: impl FnOnce(&PvDatabase) + Send + 'static,
    ) {
        let (db, mut state, outbox, _drain, sid) = write_test_session_on(db, name);
        put_in_flight(&mut state, &db, &outbox, sid);
        let (ended_tx, ended) = std::sync::mpsc::channel();
        outbox.with_send_lock(|_| {
            std::thread::spawn(move || {
                end(&db);
                ended_tx.send(()).unwrap();
            });
            ended
                .recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the put's end waits for the send lock");
        });
        assert!(state.event_user().owes_reply(), "no answer is queued");
    }

    #[test]
    fn a_put_on_a_record_ends_beside_a_holder_of_the_send_lock() {
        let name = "BLK:END";
        ends_beside_a_holder_of_the_send_lock(seed_async_db(name), name, move |db| {
            block_on_sync(db.complete_async_record(name))
                .unwrap()
                .expect("completed");
        });
        ends_beside_a_holder_of_the_send_lock(seed_async_db(name), name, move |db| {
            assert!(block_on_sync(db.remove_record(name)).unwrap());
        });
    }

    #[test]
    fn a_put_on_a_simple_pv_ends_beside_a_holder_of_the_send_lock() {
        use epics_base_rs::server::pv::{WriteDone, WriteForward, forward_at_once};

        let name = "BLK:END";
        let ends: [fn(&PvDatabase, WriteDone); 3] = [
            |_, done| done.succeed(),
            |_, done| drop(done),
            |db, _done| {
                assert!(
                    block_on_sync(db.remove_simple_pv("BLK:END"))
                        .unwrap()
                        .is_some()
                );
            },
        ];
        for end in ends {
            let db = seed_db(&[(name, EpicsValue::Double(0.0))]);
            let (sent_tx, sent) = std::sync::mpsc::channel();
            simple_pv(&db, name).set_write_hook(Arc::new(move |_value, _ctx| {
                let sent_tx = sent_tx.clone();
                Box::pin(async move {
                    let forward: WriteForward = forward_at_once(move |done| {
                        sent_tx.send(done.expect("a put callback")).unwrap();
                        Ok(())
                    });
                    Ok(forward)
                })
            }));
            ends_beside_a_holder_of_the_send_lock(db, name, move |db| {
                end(db, sent.recv().expect("sent upstream"));
            });
        }
    }

    /// An update's read check asks for its record under the send buffer's lock
    /// after a policy load, while the record's put ends and queues its answer.
    #[test]
    fn a_put_ends_while_an_update_checks_its_rights() {
        use crate::server::outbox::{Credit, LastSent};
        use crate::server::tcp::{
            ChannelRights, ChannelTarget, CircuitMonitor, CircuitRights, EventUnsent, append_event,
            deliver_denied,
        };
        use epics_base_rs::server::access_security::parse_acf;

        let deliveries: [fn(&CircuitMonitor, &Outbox); 2] = [
            |m, outbox| {
                let failed = Err(EventUnsent::GetFail);
                let mut last = LastSent::Update;
                append_event(m, None, outbox, failed, Credit::none(), 13, &mut last);
            },
            |m, outbox| assert!(!deliver_denied(m, None, outbox, 13)),
        ];
        for (n, deliver) in deliveries.into_iter().enumerate() {
            let name = "BLK:RIGHTS";
            let (db, mut state, outbox, drain, sid) =
                write_test_session_on(seed_async_db(name), name);
            put_in_flight(&mut state, &db, &outbox, sid);

            let target = ChannelTarget::RecordField {
                record: db.get_record(name).unwrap(),
                field: "VAL".into(),
            };
            let monitor = CircuitMonitor {
                rights: Arc::new(ChannelRights::new(
                    Arc::new(CircuitRights::new(&db)),
                    target.clone(),
                )),
                target,
                db: db.clone(),
                cid: 0,
                sub_id: 1,
                data_type: DBR_DOUBLE_MON,
                data_count: 0,
                gate: crate::server::outbox::MonitorGate::open(true),
                stage: crate::server::DeliveryStage::plain(),
                req_hdr: CaHeader::new(CA_PROTO_EVENT_ADD),
                stats: None,
                ended: std::sync::atomic::AtomicBool::new(false),
                from: std::sync::atomic::AtomicU64::new(0),
            };
            assert!(!monitor.read_denied());
            let policy = parse_acf("ASG(DEFAULT) { RULE(1, WRITE) }\n").unwrap();
            db.acf().store(Some(Arc::new(policy)));

            let (record_held_tx, record_held) = std::sync::mpsc::channel();
            let (ended_tx, ended) = std::sync::mpsc::channel();
            let ending = {
                let (db, outbox) = (db.clone(), outbox.clone());
                std::thread::spawn(move || {
                    let _record = db.lock_record(name);
                    record_held_tx.send(()).unwrap();
                    let deadline =
                        epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
                    while !outbox.send_buffer_is_held() {
                        assert!(std::time::Instant::now() < deadline, "no update is checked");
                        std::thread::yield_now();
                    }
                    block_on_sync(db.complete_async_record(name))
                        .expect("no runtime on this thread")
                        .expect("completed");
                    ended_tx.send(()).unwrap();
                })
            };
            record_held.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
            let delivery = std::thread::spawn(move || deliver(&monitor, &outbox));
            if let Err(e) = ended.recv_timeout(fact_budget::FACT_BUDGET) {
                // Their drop takes the send lock, which is never given back.
                std::mem::forget((state, drain));
                panic!("delivery {n} and the put's end: {e}");
            }
            ending.join().unwrap();
            delivery.join().unwrap();
        }
    }

    /// A GET answers with what the channel holds once it has the send buffer,
    /// as C's `read_reply` reads under `SEND_LOCK`: a value that arrives while
    /// it waits there is the one it carries. Read before that, it would leave
    /// behind the update of the newer value.
    #[test]
    fn a_get_waiting_for_the_send_buffer_answers_with_the_value_that_arrived() {
        use crate::protocol::CA_PROTO_READ;
        const DBR_CTRL_DOUBLE: u16 = 34;
        let record = || (seed_ao_db("RO"), "RO");
        let simple = || (seed_db(&[("RO", EpicsValue::Double(0.0))]), "RO");
        for (target, cmmd, data_type) in [
            (
                &record as &dyn Fn() -> _,
                CA_PROTO_READ_NOTIFY,
                DBR_DOUBLE_MON,
            ),
            (&record, CA_PROTO_READ_NOTIFY, DBR_CTRL_DOUBLE),
            (&record, CA_PROTO_READ, DBR_DOUBLE_MON),
            (&simple, CA_PROTO_READ_NOTIFY, DBR_DOUBLE_MON),
        ] {
            let (db, name) = target();
            let (db, mut state, outbox, mut drain, sid) = write_test_session_on(db, name);
            let frame = put_frame(cmmd, data_type, 1, sid, 0x61, &[]);

            let held = outbox.hold_send_buffer();
            let asked = outbox.asked_for_send_buffer();
            let reader = {
                let (db, outbox) = (db.clone(), outbox.clone());
                std::thread::spawn(move || {
                    let (hdr, _) =
                        CaHeader::from_bytes_for_peer(&frame, state.client_minor_version())
                            .unwrap();
                    block_on_sync(dispatch_message(
                        &hdr,
                        &[],
                        &mut state,
                        &db,
                        &outbox,
                        "127.0.0.1:5064".parse().unwrap(),
                        None,
                        SubscriptionDelivery::HandOff,
                    ))
                    .unwrap()
                    .unwrap();
                })
            };
            let deadline =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while outbox.asked_for_send_buffer() == asked {
                assert!(
                    std::time::Instant::now() < deadline,
                    "the GET never asked for the send buffer"
                );
                std::thread::yield_now();
            }
            block_on_sync(db.put_pv(name, EpicsValue::Double(5.0)))
                .expect("no runtime on test thread")
                .expect("the newer value");
            drop(held);
            reader.join().expect("the GET");

            let reply = drain.try_next().expect("a reply").to_vec();
            assert_eq!(u16::from_be_bytes([reply[0], reply[1]]), cmmd);
            let value = reply.last_chunk::<8>().expect("a double");
            assert_eq!(
                f64::from_be_bytes(*value),
                5.0,
                "command {cmmd} type {data_type}"
            );
        }
    }

    /// epics-base #934 (4128a7c07): `write_notify_action` cross-checks
    /// `dbr_size_n(m_dataType, m_count)` against `m_postsize` AFTER the
    /// access gate — a declared count whose DBR size exceeds the received
    /// payload is RSRV_ERROR with NO reply frame. Pre-fix the payload was
    /// silently truncated by `from_bytes_array` and the put proceeded.
    #[test]
    fn write_notify_payload_shorter_than_declared_count_drops_silently() {
        let (db, mut state, outbox, mut drain, sid) =
            write_test_session("WR:ARR", EpicsValue::DoubleArray(vec![1.0, 2.0].into()));
        let peer: SocketAddr = "127.0.0.1:5064".parse().unwrap();

        // count=2 doubles declared, 8-byte payload (one double).
        let f = put_frame(
            CA_PROTO_WRITE_NOTIFY,
            DBR_DOUBLE_MON,
            2,
            sid,
            0x51,
            &9.0f64.to_be_bytes(),
        );
        let (hdr, hdr_size) =
            CaHeader::from_bytes_for_peer(&f, state.client_minor_version()).unwrap();
        let payload = f[hdr_size..].to_vec();
        let res = block_on_sync(dispatch_message(
            &hdr,
            &payload,
            &mut state,
            &db,
            &outbox,
            peer,
            None,
            SubscriptionDelivery::HandOff,
        ))
        .unwrap();
        assert!(
            res.is_err(),
            "short WRITE_NOTIFY payload must be RSRV_ERROR (C size > m_postsize)"
        );
        assert!(
            drain.try_next().is_none(),
            "C write_notify_action sends nothing before this RSRV_ERROR"
        );
        // The put never ran.
        assert_eq!(
            simple_pv(&db, "WR:ARR").get(),
            EpicsValue::DoubleArray(vec![1.0, 2.0].into())
        );
    }

    /// epics-base #934 (4128a7c07): both write actions clamp `m_count` to
    /// `dbChannelFinalElements` BEFORE sizing and putting, so an oversized
    /// count writes the channel's real capacity and the put-callback reply
    /// echoes the CLAMPED count. Pre-fix the full wire count was decoded
    /// (an array landed in a scalar channel) and echoed back.
    #[test]
    fn write_notify_count_above_capacity_clamps_to_channel_elements() {
        let (db, mut state, outbox, _drain, sid) =
            write_test_session_on(seed_ao_db("WR:CLAMP"), "WR:CLAMP");
        let peer: SocketAddr = "127.0.0.1:5064".parse().unwrap();

        // count=4 doubles on a scalar channel, payload fully present.
        let mut payload = Vec::new();
        for v in [9.0f64, 8.0, 7.0, 6.0] {
            payload.extend_from_slice(&v.to_be_bytes());
        }
        let f = put_frame(
            CA_PROTO_WRITE_NOTIFY,
            DBR_DOUBLE_MON,
            4,
            sid,
            0x52,
            &payload,
        );
        let (hdr, hdr_size) =
            CaHeader::from_bytes_for_peer(&f, state.client_minor_version()).unwrap();
        let payload = f[hdr_size..].to_vec();
        block_on_sync(dispatch_message(
            &hdr,
            &payload,
            &mut state,
            &db,
            &outbox,
            peer,
            None,
            SubscriptionDelivery::HandOff,
        ))
        .unwrap()
        .unwrap();

        // The scalar channel holds the FIRST element, not a 4-element array.
        assert_eq!(db.get_pv("WR:CLAMP").unwrap(), EpicsValue::Double(9.0));

        // The WRITE_NOTIFY reply echoes the clamped count (C echoes the
        // mutated mp->m_count). A record's is the event thread's to stage.
        let reply = crate::server::tcp::due_replies(&state.event_user())
            .into_iter()
            .find(|f| u16::from_be_bytes([f[0], f[1]]) == CA_PROTO_WRITE_NOTIFY)
            .expect("a WRITE_NOTIFY reply frame");
        let (rh, _) = CaHeader::from_bytes_for_peer(&reply, state.client_minor_version()).unwrap();
        assert_eq!(rh.actual_count(), 1, "reply must echo the clamped count");
    }

    /// epics-base #934 (4128a7c07): the size cross-check covers
    /// DBR_PUT_ACKT/ACKS too — `dbr_size_n(DBR_PUT_ACKT, m_count)` = 2
    /// bytes against an empty payload is RSRV_ERROR before the access
    /// gate (write_action order). Pre-fix the missing u16 defaulted to 0
    /// and the alarm-ack path ran with a value the peer never sent.
    #[test]
    fn write_put_ackt_with_empty_payload_drops_silently() {
        let (db, mut state, outbox, mut drain, sid) =
            write_test_session("WR:ACK", EpicsValue::Double(1.0));
        let peer: SocketAddr = "127.0.0.1:5064".parse().unwrap();

        let f = put_frame(
            CA_PROTO_WRITE,
            epics_base_rs::types::DBR_PUT_ACKT,
            1,
            sid,
            0x53,
            &[],
        );
        let (hdr, hdr_size) =
            CaHeader::from_bytes_for_peer(&f, state.client_minor_version()).unwrap();
        let payload = f[hdr_size..].to_vec();
        let res = block_on_sync(dispatch_message(
            &hdr,
            &payload,
            &mut state,
            &db,
            &outbox,
            peer,
            None,
            SubscriptionDelivery::HandOff,
        ))
        .unwrap();
        assert!(
            res.is_err(),
            "PUT_ACKT with no payload must be RSRV_ERROR (C size > m_postsize)"
        );
        assert!(
            drain.try_next().is_none(),
            "C write_action sends nothing before this RSRV_ERROR"
        );
    }

    /// Dispatch a scalar DBR_STRING WRITE of `body` to `WR:STR`, seeded
    /// with `"seed"`; the dispatch result and the stored value.
    fn write_scalar_string(body: &[u8]) -> (CaResult<()>, EpicsValue) {
        let (db, mut state, outbox, _drain, sid) =
            write_test_session("WR:STR", EpicsValue::String("seed".into()));
        let peer: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let f = put_frame(
            CA_PROTO_WRITE,
            epics_base_rs::types::DBR_STRING,
            1,
            sid,
            0x54,
            body,
        );
        let (hdr, hdr_size) =
            CaHeader::from_bytes_for_peer(&f, state.client_minor_version()).unwrap();
        let payload = f[hdr_size..].to_vec();
        let res = block_on_sync(dispatch_message(
            &hdr,
            &payload,
            &mut state,
            &db,
            &outbox,
            peer,
            None,
            SubscriptionDelivery::HandOff,
        ))
        .unwrap()
        .map(|_| ());
        (res, simple_pv(&db, "WR:STR").get())
    }

    /// Regression #943: libca frames a scalar DBR_STRING put as
    /// `CA_MESSAGE_ALIGN(strlen+1)`, so `caput PV OK` is an 8-byte body
    /// that the 40-byte `dbr_size_n` check would refuse.
    #[test]
    fn write_scalar_string_short_body_with_its_nul_is_accepted() {
        let (res, stored) = write_scalar_string(b"OK\0\0\0\0\0\0");
        assert!(res.is_ok(), "{res:?}");
        assert_eq!(stored, EpicsValue::String("OK".into()));
    }

    /// A body with no NUL, short or empty, is RSRV_ERROR:
    /// `epicsStrnLen(pPayload, m_postsize) >= m_postsize`
    /// (camessage.c:761-766 @8f5015b66), and the record keeps its value.
    #[test]
    fn write_scalar_string_without_nul_drops_the_circuit() {
        for body in [&b"AAAAAAAA"[..], b""] {
            let (res, stored) = write_scalar_string(body);
            assert!(res.is_err(), "{body:?}");
            assert_eq!(stored, EpicsValue::String("seed".into()), "{body:?}");
        }
    }

    /// epics-base PR #944 (camessage.c:764, :1696 @8f5015b66): a scalar
    /// DBR_STRING put must hold a NUL within `m_postsize`, at any length, or
    /// it is RSRV_ERROR with no reply and no put. softIoc 8f5015b66 drops the
    /// circuit for each body below on both opcodes and keeps the old value.
    #[test]
    fn a_scalar_string_put_without_a_nul_drops_the_circuit() {
        for body in [&b"AAAAAAAA"[..], b"", &[b'a'; 40]] {
            for cmmd in [CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY] {
                let (db, mut state, outbox, mut drain, sid) =
                    write_test_session("WR:STR", EpicsValue::String("x".into()));
                let peer: SocketAddr = "127.0.0.1:5064".parse().unwrap();
                let f = put_frame(cmmd, epics_base_rs::types::DBR_STRING, 1, sid, 0x54, body);
                let (hdr, hdr_size) =
                    CaHeader::from_bytes_for_peer(&f, state.client_minor_version()).unwrap();
                let payload = f[hdr_size..].to_vec();
                let res = block_on_sync(dispatch_message(
                    &hdr,
                    &payload,
                    &mut state,
                    &db,
                    &outbox,
                    peer,
                    None,
                    SubscriptionDelivery::HandOff,
                ))
                .unwrap();
                let what = format!("cmmd {cmmd}, {} bytes", body.len());
                assert!(res.is_err(), "{what}");
                assert!(drain.try_next().is_none(), "{what}");
                assert_eq!(
                    simple_pv(&db, "WR:STR").get(),
                    EpicsValue::String("x".into()),
                    "{what}"
                );
            }
        }
    }

    fn events_off_frame() -> Vec<u8> {
        CaHeader::new(CA_PROTO_EVENTS_OFF).to_bytes().to_vec()
    }

    fn events_on_frame() -> Vec<u8> {
        CaHeader::new(CA_PROTO_EVENTS_ON).to_bytes().to_vec()
    }

    /// The DBR_DOUBLE scalar value in an EVENT_ADD monitor reply (payload
    /// begins right after the 16-byte header).
    fn monitor_reply_value(frame: &[u8]) -> f64 {
        f64::from_be_bytes([
            frame[16], frame[17], frame[18], frame[19], frame[20], frame[21], frame[22], frame[23],
        ])
    }

    /// Drain the outbox for its first CA_PROTO_EVENT_ADD (monitor) frame.
    fn drain_one_event_add(drain: &mut OutboxDrain) -> Vec<u8> {
        while let Some(f) = drain.try_next() {
            if u16::from_be_bytes([f[0], f[1]]) == CA_PROTO_EVENT_ADD {
                return f.to_vec();
            }
        }
        panic!("outbox held no CA_PROTO_EVENT_ADD frame");
    }

    /// Look up a seeded simple PV so a test can post an update to it (the
    /// `db_post_events` analogue: `pv.set` fans out to subscribers).
    fn simple_pv(
        db: &Arc<PvDatabase>,
        name: &str,
    ) -> Arc<epics_base_rs::server::pv::ProcessVariable> {
        match block_on_sync(db.find_entry(name))
            .expect("blockable on test thread")
            .expect("seeded PV present")
        {
            epics_base_rs::server::database::PvEntry::Simple(pv) => pv,
            _ => panic!("{name} is not a simple PV"),
        }
    }

    /// The initial + first-update monitor frames the SHARED path produces for a
    /// DBR_DOUBLE subscription: `register_subscription` queues both, and
    /// `send_event` frames each, driven entirely in-process. Both the
    /// async server and this blocking driver run these exact functions, so
    /// these are the async server's monitor bytes — the byte-parity reference.
    /// Uses its OWN db so the update posted here does not perturb the server
    /// under test.
    fn reference_monitor_frames(seed: f64, update: f64, sub_id: u32) -> (Vec<u8>, Vec<u8>) {
        let db = seed_db(&[("REF:MON", EpicsValue::Double(seed))]);
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        let peer: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        state.apply_connection_identity(peer, None, None);
        let (outbox, mut drain) = outbox::channel();

        let run = |state: &mut ClientState, frame: Vec<u8>| {
            let (hdr, hdr_size) =
                CaHeader::from_bytes_for_peer(&frame, state.client_minor_version()).unwrap();
            let payload = frame[hdr_size..].to_vec();
            block_on_sync(dispatch_message(
                &hdr,
                &payload,
                state,
                &db,
                &outbox,
                peer,
                None,
                SubscriptionDelivery::HandOff,
            ))
            .unwrap()
            .unwrap();
        };
        run(&mut state, version_frame());
        run(&mut state, create_chan_frame(0x1234, "REF:MON"));
        let sid = created_sid(&mut drain);

        // EVENT_ADD via the shared register: the initial value is queued on
        // the circuit's queue like the update after it.
        let add = event_add_double_frame(sid, sub_id);
        let (hdr, hdr_size) =
            CaHeader::from_bytes_for_peer(&add, state.client_minor_version()).unwrap();
        let payload = add[hdr_size..].to_vec();
        assert!(matches!(
            register_subscription(&hdr, &payload, &mut state, &outbox).expect("register ok"),
            SubscriptionOutcome::Installed { .. }
        ));
        let events = state.event_user();
        // Frame each entry from its monitor with the SAME `send_event` the
        // event thread uses.
        let mut next_frame = || {
            let entry =
                block_on_sync(std::future::poll_fn(|cx| events.poll_next(cx))).expect("blockable");
            let epics_base_rs::server::event_queue::CircuitEvent::Event { context, event, .. } =
                entry
            else {
                panic!("a queued entry");
            };
            let m = context
                .downcast_ref::<crate::server::tcp::CircuitMonitor>()
                .expect("a CA monitor");
            crate::server::monitor::send_event(
                crate::server::tcp::RefusalChannel::UNNAMED,
                m.data_type,
                m.data_count,
                m.sub_id,
                crate::server::monitor::Update::log(std::borrow::Cow::Owned(event)),
                &outbox,
                crate::server::outbox::Credit::none(),
                &crate::server::DeliveryStage::plain(),
                state.client_minor_version(),
                &hdr,
            );
            drain_one_event_add(&mut drain)
        };
        let initial = next_frame();
        simple_pv(&db, "REF:MON")
            .set(EpicsValue::Double(update))
            .expect("a value of the PV's type");
        let update_frame = next_frame();
        (initial, update_frame)
    }

    /// (S1c-a-i) A monitor subscription over a real TCP socket delivers the
    /// initial value AND a later `db_post_events` update, each byte-identical
    /// to the shared register/`send_event` path (= the async server's bytes).
    #[test]
    fn monitor_delivers_initial_and_update_matching_shared_path() {
        let db = seed_db(&[("BLK:MON", EpicsValue::Double(42.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&create_chan_frame(0x1234, "BLK:MON")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);

        // Subscribe → initial value.
        let sub_id = 0xAB;
        c.write_all(&event_add_double_frame(sid, sub_id)).unwrap();
        let initial = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);
        assert_eq!(monitor_reply_value(&initial), 42.0, "initial monitor value");

        // db_post_events: the event thread delivers the update over the socket.
        let pv = simple_pv(&db, "BLK:MON");
        pv.set(EpicsValue::Double(99.0))
            .expect("a value of the PV's type");
        let update = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);
        assert_eq!(monitor_reply_value(&update), 99.0, "posted monitor update");

        // Byte-for-byte parity against the shared register/send_event path.
        let (ref_initial, ref_update) = reference_monitor_frames(42.0, 99.0, sub_id);
        assert_eq!(
            initial, ref_initial,
            "initial monitor frame must match the shared path bytes"
        );
        assert_eq!(
            update, ref_update,
            "update monitor frame must match the shared path bytes"
        );

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// A monitor whose get fails keeps its subscription. softIoc on
    /// `stringin GF "abc"`, a raw DBR_DOUBLE count-0 EVENT_ADD, then
    /// `dbpf GF.VAL def` and `dbpf GF.VAL 1.5`, sends exactly:
    ///
    /// ```text
    /// cmd=1 size=0 type=6 count=0 cid/status=152
    /// cmd=1 size=0 type=6 count=0 cid/status=152
    /// cmd=1 size=8 type=6 count=1 cid/status=1 payload=3ff8000000000000
    /// ```
    #[test]
    fn a_failed_get_keeps_the_monitor_camessage_c_545() {
        let db = seed_db(&[("BLK:GF", EpicsValue::String("abc".into()))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&create_chan_frame(0x1234, "BLK:GF")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);
        let mut add = event_add_double_frame(sid, 7);
        add[6..8].copy_from_slice(&0u16.to_be_bytes());
        c.write_all(&add).unwrap();

        let get_fail = |f: &[u8]| (f.len(), f[6..12].to_vec());
        let initial = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);
        assert_eq!(get_fail(&initial), (16, vec![0, 0, 0, 0, 0, 152]));
        let pv = simple_pv(&db, "BLK:GF");
        pv.set(EpicsValue::String("def".into()))
            .expect("a value of the PV's type");
        let update = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);
        assert_eq!(get_fail(&update), (16, vec![0, 0, 0, 0, 0, 152]));
        pv.set(EpicsValue::String("1.5".into()))
            .expect("a value of the PV's type");
        let value = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);
        assert_eq!(&value[6..12], &[0, 1, 0, 0, 0, 1]);
        assert_eq!(monitor_reply_value(&value), 1.5);

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// C `event_add_action` installs a read-denied monitor disabled, and
    /// `read_reply` answers its initial update with `no_read_access_event`
    /// (`camessage.c:529-535`): status ECA_NORDACCESS in `m_cid`, no value.
    #[test]
    fn a_read_denied_monitor_starts_with_nordaccess() {
        const ACF: &str =
            "UAG(nobody) { nosuchuser }\nASG(DEFAULT) {\n RULE(1, READ) { UAG(nobody) }\n}\n";
        let db = seed_db(&[("BLK:NORD", EpicsValue::Double(42.0))]);
        db.acf().store(Some(Arc::new(
            epics_base_rs::server::access_security::parse_acf(ACF).unwrap(),
        )));
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&create_chan_frame(0x1234, "BLK:NORD")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);
        c.write_all(&event_add_double_frame(sid, 9)).unwrap();

        let initial = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);
        assert_eq!(
            u32::from_be_bytes(initial[8..12].try_into().unwrap()),
            crate::protocol::ECA_NORDACCESS
        );
        assert_eq!(u32::from_be_bytes(initial[12..16].try_into().unwrap()), 9);

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// An ACF reload under a live channel moves both what the server enforces
    /// and the `CA_PROTO_ACCESS_RIGHTS` its client holds: rsrv's
    /// `casAccessRightsCB` and the event task's `rsrv_extra_labor`
    /// (`camessage.c:1039-1107`, `:1471-1477`).
    #[test]
    fn an_acf_reload_moves_a_live_channels_rights() {
        use crate::protocol::{CA_PROTO_ACCESS_RIGHTS, ECA_NORMAL, ECA_NOWTACCESS};
        use epics_base_rs::server::access_security::parse_acf;
        const READ_WRITE: &str = "ASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE)\n}\n";
        const READ_ONLY: &str = "ASG(DEFAULT) {\n RULE(1, READ)\n}\n";
        let word = |f: &[u8], at: usize| u32::from_be_bytes(f[at..at + 4].try_into().unwrap());

        let db = seed_db(&[("BLK:AR", EpicsValue::Double(0.0))]);
        let acf = db.acf().clone();
        acf.store(Some(Arc::new(parse_acf(READ_WRITE).unwrap())));
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(fact_budget::FACT_BUDGET)).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&create_chan_frame(0x1234, "BLK:AR")).unwrap();
        let granted = read_until_cmmd(&mut c, CA_PROTO_ACCESS_RIGHTS);
        assert_eq!((word(&granted, 8), word(&granted, 12)), (0x1234, 3));
        let sid = word(&read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN), 12);
        let put = |c: &mut TcpStream, ioid: u32| {
            c.write_all(&write_notify_frame(sid, ioid, DBR_DOUBLE_MON, 1.0))
                .unwrap();
            word(&read_until_cmmd(c, CA_PROTO_WRITE_NOTIFY), 8)
        };
        assert_eq!(put(&mut c, 1), ECA_NORMAL);

        // iocsh `asInit`.
        acf.install(parse_acf(READ_ONLY).unwrap());

        let revoked = read_until_cmmd(&mut c, CA_PROTO_ACCESS_RIGHTS);
        assert_eq!((word(&revoked, 8), word(&revoked, 12)), (0x1234, 1));
        assert_eq!(put(&mut c, 2), ECA_NOWTACCESS);

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// (S1c-a-ii) EVENTS_OFF gates monitor delivery; EVENTS_ON releases the
    /// held update. The event thread's readers consult the shared `EventUser`
    /// flow-control flag the dispatch thread flips — same as the async server.
    #[test]
    fn events_off_then_on_gates_delivery() {
        let db = seed_db(&[("BLK:GATE", EpicsValue::Double(1.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&create_chan_frame(0x1234, "BLK:GATE")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);

        let sub_id = 0xC1;
        c.write_all(&event_add_double_frame(sid, sub_id)).unwrap();
        let initial = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);
        assert_eq!(monitor_reply_value(&initial), 1.0);

        // EVENTS_OFF, then a READ_NOTIFY barrier: reading its reply proves the
        // dispatch thread applied flow-control-on before we post.
        c.write_all(&events_off_frame()).unwrap();
        c.write_all(&read_notify_frame(sid, 0x1, DBR_DOUBLE_MON))
            .unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_READ_NOTIFY);

        // Post an update while flow control is on: it must be held, not sent.
        let pv = simple_pv(&db, "BLK:GATE");
        pv.set(EpicsValue::Double(2.0))
            .expect("a value of the PV's type");

        // A second READ_NOTIFY barrier: the dispatch thread has now cycled past
        // the post. Under EVENTS_OFF the ONLY frame that may follow is this
        // barrier's READ_NOTIFY reply — never a monitor update.
        c.write_all(&read_notify_frame(sid, 0x2, DBR_DOUBLE_MON))
            .unwrap();
        let barrier = read_one_frame(&mut c);
        assert_eq!(
            u16::from_be_bytes([barrier[0], barrier[1]]),
            CA_PROTO_READ_NOTIFY,
            "under EVENTS_OFF the next frame after a post is the READ barrier, not a monitor update"
        );
        // And nothing more is queued (the held update has not leaked).
        let mut probe = [0u8; 1];
        // absence-window: a leaked update would land in it.
        let got = with_read_timeout(&c, Duration::from_millis(300)).read(&mut probe);
        assert!(
            got.as_ref().is_err_and(|e| is_read_timeout(e.kind())),
            "no monitor update may arrive while EVENTS_OFF, got {got:?}"
        );

        // EVENTS_ON releases the held update with the latest value.
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        c.write_all(&events_on_frame()).unwrap();
        let update = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);
        assert_eq!(
            monitor_reply_value(&update),
            2.0,
            "held update delivered on EVENTS_ON"
        );

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// (S1c-a-iii) A client disconnect terminates its event thread cleanly: the
    /// producer subscriber is torn down (no leak) and the server keeps serving
    /// — a second subscriber still gets its own initial + update.
    #[test]
    fn client_disconnect_terminates_event_thread_cleanly() {
        let db = seed_db(&[("BLK:LEAK", EpicsValue::Double(7.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        // Client 1 subscribes and observes an update (event thread is live).
        {
            let mut c = TcpStream::connect(addr).unwrap();
            c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
            let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
            c.write_all(&version_frame()).unwrap();
            c.write_all(&create_chan_frame(1, "BLK:LEAK")).unwrap();
            let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
            let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);
            c.write_all(&event_add_double_frame(sid, 0x01)).unwrap();
            let _ = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD); // initial
            let pv = simple_pv(&db, "BLK:LEAK");
            pv.set(EpicsValue::Double(8.0))
                .expect("a value of the PV's type");
            let upd = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);
            assert_eq!(monitor_reply_value(&upd), 8.0);
            // Drop `c`: the client thread's read loop exits; its teardown
            // removes the subscriber and joins the event thread.
        }

        // Teardown must remove the producer: the PV's subscriber list returns
        // to empty (proving the client thread ran cleanup, not leaked).
        let pv = simple_pv(&db, "BLK:LEAK");
        let mut cleared = false;
        for _ in 0..200 {
            if pv.subscriber_count() == 0 {
                cleared = true;
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }
        assert!(
            cleared,
            "disconnect must remove the subscriber (event-task producer torn down)"
        );

        // The machinery is healthy afterwards: a second client subscribes and
        // gets its own initial + update (no leaked / wedged event thread).
        let mut c2 = TcpStream::connect(addr).unwrap();
        c2.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let _ = read_until_cmmd(&mut c2, CA_PROTO_VERSION);
        c2.write_all(&version_frame()).unwrap();
        c2.write_all(&create_chan_frame(2, "BLK:LEAK")).unwrap();
        let cc2 = read_until_cmmd(&mut c2, CA_PROTO_CREATE_CHAN);
        let sid2 = u32::from_be_bytes([cc2[12], cc2[13], cc2[14], cc2[15]]);
        c2.write_all(&event_add_double_frame(sid2, 0x02)).unwrap();
        let init2 = read_until_cmmd(&mut c2, CA_PROTO_EVENT_ADD);
        assert_eq!(
            monitor_reply_value(&init2),
            8.0,
            "second subscriber sees the current value"
        );
        let pv2 = simple_pv(&db, "BLK:LEAK");
        pv2.set(EpicsValue::Double(9.0))
            .expect("a value of the PV's type");
        let upd2 = read_until_cmmd(&mut c2, CA_PROTO_EVENT_ADD);
        assert_eq!(monitor_reply_value(&upd2), 9.0);
        drop(c2);

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    // ---- S1c part (b): WRITE / WRITE_NOTIFY ----

    static ASYNC_ONCE_FIELDS: &[FieldDesc] = &[FieldDesc::new("VAL", DbFieldType::Double, false)];

    /// A record whose FIRST `process()` goes async (the device round-trip C holds
    /// PACT for) and whose next pass completes synchronously — the minimal shape
    /// that drives a `CA_PROTO_WRITE_NOTIFY` put onto the
    /// [`WriteHeadOutcome::AsyncPending`] fork. `VAL` is `pp(TRUE)`, so a put to
    /// it processes the record; the put writes VAL, the process returns
    /// `AsyncPending`, and the completion fires later on `complete_async_record`
    /// (C `dbNotifyCompletion`). Mirrors `AsyncOnceRecord` in
    /// `epics-base-rs/tests/integration/put_notify_defers_on_pact.rs`.
    struct AsyncOnceRecord {
        val: f64,
        pending: bool,
    }

    impl Record for AsyncOnceRecord {
        fn record_type(&self) -> &'static str {
            "asynconce_blk"
        }

        fn process(&mut self) -> CaResult<ProcessOutcome> {
            if self.pending {
                self.pending = false;
                Ok(ProcessOutcome {
                    result: RecordProcessResult::AsyncPending,
                    actions: Vec::new(),
                    device_did_compute: false,
                    status: Ok(()),
                })
            } else {
                Ok(ProcessOutcome::complete())
            }
        }

        fn get_field(&self, name: &str) -> Option<EpicsValue> {
            match name {
                "VAL" => Some(EpicsValue::Double(self.val)),
                _ => None,
            }
        }

        fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
            match name {
                "VAL" => match value {
                    EpicsValue::Double(v) => {
                        self.val = v;
                        Ok(())
                    }
                    _ => Err(CaError::TypeMismatch("VAL".into())),
                },
                _ => Err(CaError::FieldNotFound(name.to_string())),
            }
        }

        fn declared_fields(&self) -> &'static [FieldDesc] {
            ASYNC_ONCE_FIELDS
        }

        fn process_passive_fields(&self) -> &'static [&'static str] {
            &["VAL"]
        }
    }

    /// A one-record database whose sole record's first process goes async.
    fn seed_async_db(name: &str) -> Arc<PvDatabase> {
        let db = Arc::new(PvDatabase::new());
        block_on_sync(db.add_record(
            name,
            Box::new(AsyncOnceRecord {
                val: 0.0,
                pending: true,
            }),
        ))
        .expect("no runtime on test thread")
        .expect("add_record");
        db
    }

    /// A `CA_PROTO_WRITE_NOTIFY` (put-callback) frame for a scalar DBR_DOUBLE.
    fn write_notify_frame(sid: u32, ioid: u32, dbr_type: u16, value: f64) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_WRITE_NOTIFY);
        h.data_type = dbr_type;
        h.count = 1;
        h.cid = sid;
        h.available = ioid;
        h.set_payload_size(8, 1, CA_MINOR_VERSION)
            .expect("modern peer");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&value.to_be_bytes());
        f
    }

    /// A deprecated fire-and-forget `CA_PROTO_WRITE` frame for a scalar
    /// DBR_DOUBLE (no ioid, no reply expected).
    fn plain_write_frame(sid: u32, dbr_type: u16, value: f64) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_WRITE);
        h.data_type = dbr_type;
        h.count = 1;
        h.cid = sid;
        h.available = 0;
        h.set_payload_size(8, 1, CA_MINOR_VERSION)
            .expect("modern peer");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&value.to_be_bytes());
        f
    }

    /// A deprecated `CA_PROTO_WRITE` carrying `DBR_CLASS_NAME` with its
    /// full 40-byte (`dbr_size_n`) payload — post-#934 the server
    /// cross-checks `dbr_size_n(type, count)` against the postsize, so a
    /// shorter frame would be dropped before reaching `dbChannel_put`.
    fn class_name_write_frame(sid: u32) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_WRITE);
        h.data_type = epics_base_rs::types::DBR_CLASS_NAME;
        h.count = 1;
        h.cid = sid;
        h.available = 0;
        h.set_payload_size(40, 1, CA_MINOR_VERSION)
            .expect("modern peer");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&[0u8; 40]);
        f
    }

    /// Alarm status a compound-put test injects — a value the record must NOT
    /// end up carrying.
    const INJECTED_STATUS: u16 = 3;
    /// Alarm severity a compound-put test injects.
    const INJECTED_SEVERITY: u16 = 2;
    /// EPICS-epoch seconds a compound-put test injects (1978-ish, so it cannot
    /// be confused with the timestamp the server stamps itself).
    const INJECTED_SECONDS: u32 = 0x1111_1111;

    /// A `CA_PROTO_WRITE` / `CA_PROTO_WRITE_NOTIFY` carrying a real
    /// `dbr_time_double` payload: status(2) severity(2) secs(4) nsec(4)
    /// pad(4) value(8) = 24 bytes, per `db_access.h`. The metadata is
    /// deliberately non-default so a test can prove it was discarded.
    fn time_double_write_frame(cmmd: u16, sid: u32, ioid: u32, value: f64) -> Vec<u8> {
        let mut h = CaHeader::new(cmmd);
        h.data_type = epics_base_rs::types::DBR_TIME_DOUBLE;
        h.count = 1;
        h.cid = sid;
        h.available = ioid;
        h.set_payload_size(24, 1, CA_MINOR_VERSION)
            .expect("modern peer");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&INJECTED_STATUS.to_be_bytes());
        f.extend_from_slice(&INJECTED_SEVERITY.to_be_bytes());
        f.extend_from_slice(&INJECTED_SECONDS.to_be_bytes());
        f.extend_from_slice(&0x2222_2222u32.to_be_bytes()); // nanoseconds
        f.extend_from_slice(&[0u8; 4]); // RISC_pad
        f.extend_from_slice(&value.to_be_bytes());
        f
    }

    /// The DBR_DOUBLE scalar value in a READ_NOTIFY reply (payload after the
    /// 16-byte header).
    fn read_notify_value(frame: &[u8]) -> f64 {
        f64::from_be_bytes([
            frame[16], frame[17], frame[18], frame[19], frame[20], frame[21], frame[22], frame[23],
        ])
    }

    /// The WRITE_NOTIFY completion reply the SHARED path produces for an async
    /// put on `AsyncOnceRecord`: `serve_write_head` (the sync head → the async
    /// fork) then `stage_reply` (the deferred reply), driven entirely
    /// in-process against its own db. The async server's WRITE_NOTIFY completion
    /// task runs these exact functions, so these are the async server's bytes —
    /// the byte-parity reference. Uses its own db so completing it here does not
    /// perturb the server under test.
    fn reference_write_notify_completion(put_val: f64, ioid: u32) -> Vec<u8> {
        let db = seed_async_db("REF:ASYW");
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        let peer: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        state.apply_connection_identity(peer, None, None);
        let (outbox, mut drain) = outbox::channel();

        let run = |state: &mut ClientState, frame: Vec<u8>| {
            let (hdr, hdr_size) =
                CaHeader::from_bytes_for_peer(&frame, state.client_minor_version()).unwrap();
            let payload = frame[hdr_size..].to_vec();
            block_on_sync(dispatch_message(
                &hdr,
                &payload,
                state,
                &db,
                &outbox,
                peer,
                None,
                SubscriptionDelivery::HandOff,
            ))
            .unwrap()
            .unwrap();
        };
        run(&mut state, version_frame());
        run(&mut state, create_chan_frame(0x1234, "REF:ASYW"));
        let sid = created_sid(&mut drain);

        // The shared head must fork to AsyncPending for a WRITE_NOTIFY on the
        // async record.
        let wn = write_notify_frame(sid, ioid, DBR_DOUBLE_MON, put_val);
        let (hdr, hdr_size) =
            CaHeader::from_bytes_for_peer(&wn, state.client_minor_version()).unwrap();
        let payload = wn[hdr_size..].to_vec();
        let outcome = block_on_sync(serve_write_head(&hdr, &payload, &state, &db, &outbox))
            .expect("blockable")
            .expect("head ok");
        assert!(
            matches!(outcome, WriteHeadOutcome::AsyncPending(_)),
            "WRITE_NOTIFY on the async record must fork to AsyncPending"
        );
        finish_write(outcome, &mut state, &outbox, &SubscriptionDelivery::HandOff);

        // The device round-trip finishes: C `dbNotifyCompletion` fires the
        // completion, which queues the deferred reply for the event thread.
        block_on_sync(db.complete_async_record("REF:ASYW"))
            .expect("blockable")
            .expect("completion");

        crate::server::tcp::due_replies(&state.event_user())
            .into_iter()
            .find(|f| u16::from_be_bytes([f[0], f[1]]) == CA_PROTO_WRITE_NOTIFY)
            .expect("reference produced no WRITE_NOTIFY completion frame")
    }

    /// (S1c-b-i) A WRITE_NOTIFY over a real TCP socket, on a record whose process
    /// cycle goes async, returns the completion reply ONLY after the record
    /// completes — and byte-identical to the shared head/finish path (= the async
    /// server's completion bytes).
    #[test]
    fn write_notify_async_completion_matches_reference() {
        let db = seed_async_db("BLK:ASYW");
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&create_chan_frame(0x1234, "BLK:ASYW")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);

        let ioid = 0x0BAD_F00D;
        c.write_all(&write_notify_frame(sid, ioid, DBR_DOUBLE_MON, 7.5))
            .unwrap();

        // No completion reply while the record's chain is still async.
        let mut probe = [0u8; 1];
        // absence-window: an answer ahead of the record's completion would land in it.
        let got = with_read_timeout(&c, Duration::from_millis(300)).read(&mut probe);
        assert!(
            got.as_ref().is_err_and(|e| is_read_timeout(e.kind())),
            "WRITE_NOTIFY must not reply before the async record completes, got {got:?}"
        );

        // The device round-trip finishes: the event thread ships the completion.
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        block_on_sync(db.complete_async_record("BLK:ASYW"))
            .unwrap()
            .unwrap();
        let reply = read_until_cmmd(&mut c, CA_PROTO_WRITE_NOTIFY);

        let ioid_echo = u32::from_be_bytes([reply[12], reply[13], reply[14], reply[15]]);
        assert_eq!(ioid_echo, ioid, "completion echoes the request ioid");

        // Byte-for-byte parity against the shared head/finish path.
        let reference = reference_write_notify_completion(7.5, ioid);
        assert_eq!(
            reply, reference,
            "blocking WRITE_NOTIFY completion must be byte-identical to the shared \
             serve_write_head/stage_reply path (= the async server's bytes)"
        );

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// (S1c-b-ii) A deprecated fire-and-forget CA_PROTO_WRITE performs the write
    /// with NO reply frame — the next frame after it is the READ_NOTIFY readback,
    /// which carries the written value.
    #[test]
    fn plain_write_performs_write_with_no_reply() {
        let db = seed_db(&[("BLK:PW", EpicsValue::Double(0.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&create_chan_frame(0x1234, "BLK:PW")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);

        // Fire-and-forget WRITE, then a READ_NOTIFY readback pipelined behind it.
        c.write_all(&plain_write_frame(sid, DBR_DOUBLE_MON, 7.5))
            .unwrap();
        let ioid = 0x0000_5A5A;
        c.write_all(&read_notify_frame(sid, ioid, DBR_DOUBLE_MON))
            .unwrap();

        // The FIRST frame after the WRITE must be the READ_NOTIFY reply — a plain
        // WRITE emits no response of its own.
        let frame = read_one_frame(&mut c);
        assert_eq!(
            u16::from_be_bytes([frame[0], frame[1]]),
            CA_PROTO_READ_NOTIFY,
            "a fire-and-forget WRITE must emit no reply; the next frame is the READ_NOTIFY readback"
        );
        assert_eq!(
            u32::from_be_bytes([frame[12], frame[13], frame[14], frame[15]]),
            ioid,
            "the readback echoes its own ioid"
        );
        assert_eq!(
            read_notify_value(&frame),
            7.5,
            "the plain WRITE reached the record"
        );

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// A compound buffer type on a WRITE_NOTIFY is a **failed put**, not a
    /// protocol violation. C `write_notify_action` lets every type at or below
    /// `LAST_BUFFER_TYPE` past its type check (`camessage.c:1647-1651`) and only
    /// `db_put_process` then fails it (`mapOldType` returns -1 for compound
    /// types), so the client gets ECA_PUTFAIL (`camessage.c:1386-1388`) on a
    /// circuit that stays up.
    #[test]
    fn compound_dbr_write_notify_is_putfail_and_keeps_the_circuit() {
        let db = seed_ao_db("BLK:CMPWN");
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, sid) = connected_client(addr, "BLK:CMPWN");

        let ioid = 0x00C0_FFEE;
        c.write_all(&time_double_write_frame(
            CA_PROTO_WRITE_NOTIFY,
            sid,
            ioid,
            7.5,
        ))
        .unwrap();

        let reply = read_until_cmmd(&mut c, CA_PROTO_WRITE_NOTIFY);
        assert_eq!(
            u32::from_be_bytes([reply[8], reply[9], reply[10], reply[11]]),
            crate::protocol::ECA_PUTFAIL,
            "a compound-DBR put fails with ECA_PUTFAIL, as C's notifyError maps"
        );
        assert_eq!(
            u16::from_be_bytes([reply[4], reply[5]]),
            epics_base_rs::types::DBR_TIME_DOUBLE,
            "the reply echoes the REQUEST's data type (C putNotifyErrorReply)"
        );
        assert_eq!(
            u32::from_be_bytes([reply[12], reply[13], reply[14], reply[15]]),
            ioid,
            "the reply echoes the request ioid"
        );

        // The circuit is intact: a follow-up request still gets its answer,
        // and the record never took the compound value.
        let rb_ioid = 0x0000_5A5A;
        c.write_all(&read_notify_frame(sid, rb_ioid, DBR_DOUBLE_MON))
            .unwrap();
        let rb = read_until_cmmd(&mut c, CA_PROTO_READ_NOTIFY);
        assert_eq!(
            read_notify_value(&rb),
            0.0,
            "the rejected compound put must not have reached the record"
        );

        drop(c);
        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// The deprecated fire-and-forget `CA_PROTO_WRITE` goes further than the
    /// notify opcode: C `dbChannel_put` (`db/db_access.c:820`) skips the
    /// metadata header and puts the `.value` member, so the write SUCCEEDS and
    /// the status/severity/timestamp the client sent are discarded.
    #[test]
    fn compound_dbr_plain_write_strips_metadata_and_writes_the_value() {
        let db = seed_ao_db("BLK:CMPW");
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, sid) = connected_client(addr, "BLK:CMPW");

        c.write_all(&time_double_write_frame(CA_PROTO_WRITE, sid, 0, 7.5))
            .unwrap();
        let rb_ioid = 0x0000_5A5B;
        c.write_all(&read_notify_frame(
            sid,
            rb_ioid,
            epics_base_rs::types::DBR_TIME_DOUBLE,
        ))
        .unwrap();

        // A fire-and-forget WRITE that succeeds emits nothing, so the FIRST
        // frame back is the readback — no CA_PROTO_ERROR ahead of it.
        let rb = read_one_frame(&mut c);
        assert_eq!(
            u16::from_be_bytes([rb[0], rb[1]]),
            CA_PROTO_READ_NOTIFY,
            "a compound WRITE that C would perform must emit no error frame"
        );

        // The value crossed; the metadata did not.
        let val = f64::from_be_bytes([
            rb[32], rb[33], rb[34], rb[35], rb[36], rb[37], rb[38], rb[39],
        ]);
        assert_eq!(val, 7.5, "the .value member reached the record");
        assert_eq!(
            u16::from_be_bytes([rb[16], rb[17]]),
            0,
            "the client's alarm status must not have been applied"
        );
        assert_eq!(
            u16::from_be_bytes([rb[18], rb[19]]),
            0,
            "the client's alarm severity must not have been applied"
        );
        assert_ne!(
            u32::from_be_bytes([rb[20], rb[21], rb[22], rb[23]]),
            INJECTED_SECONDS,
            "the client's timestamp must not have been applied (.TIME is DBF_NOACCESS)"
        );

        drop(c);
        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// `DBR_CLASS_NAME` sits inside C's protocol bound but outside
    /// `dbChannel_put`'s switch, so its `default:` arm returns -1: the put
    /// fails with ECA_PUTFAIL and the circuit stays up. Separates "compound,
    /// therefore puttable" from "at or below `LAST_BUFFER_TYPE`".
    #[test]
    fn metadata_only_dbr_plain_write_is_putfail_and_keeps_the_circuit() {
        let db = seed_ao_db("BLK:MDO");
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, sid) = connected_client(addr, "BLK:MDO");

        c.write_all(&class_name_write_frame(sid)).unwrap();
        let rb_ioid = 0x0000_5A5C;
        c.write_all(&read_notify_frame(sid, rb_ioid, DBR_DOUBLE_MON))
            .unwrap();

        let err = read_until_cmmd(&mut c, crate::protocol::CA_PROTO_ERROR);
        assert_eq!(
            u32::from_be_bytes([err[12], err[13], err[14], err[15]]),
            crate::protocol::ECA_PUTFAIL,
            "C's dbChannel_put default arm returns -1 → ECA_PUTFAIL, not ECA_BADTYPE"
        );

        // Circuit intact: the pipelined readback behind the refusal is served.
        let rb = read_until_cmmd(&mut c, CA_PROTO_READ_NOTIFY);
        assert_eq!(
            u32::from_be_bytes([rb[12], rb[13], rb[14], rb[15]]),
            rb_ioid,
            "the readback pipelined behind the refusal still gets its reply"
        );
        assert_eq!(
            read_notify_value(&rb),
            0.0,
            "the rejected put must not have reached the record"
        );

        drop(c);
        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// C arms the put-log bracket before it can know whether the put will
    /// succeed: `asTrapWriteWithData` runs unconditionally ahead of
    /// `dbChannel_put` (`camessage.c:768-773`) and ahead of `dbProcessNotify`
    /// (`:1745-1752`), with the matching `asTrapWriteAfter` right behind. So a
    /// put-log listener sees even the buffer types `dbChannel_put` refuses —
    /// which is the whole point of a put-log: the attempt is the record, not
    /// the outcome.
    ///
    /// Both refusal shapes on one circuit: the compound WRITE_NOTIFY (a value
    /// the buffer carries, so the log gets one) and the metadata-only
    /// `DBR_CLASS_NAME` WRITE (no value member at all).
    #[test]
    fn a_refused_dbr_type_is_still_bracketed_in_the_put_log() {
        use epics_base_rs::server::access_security::{TrapWriteOp, register_trap_write_listener};

        // The listener registry is process-global; filter to this test's PV.
        let events = Arc::new(std::sync::Mutex::new(Vec::new()));
        let sink = events.clone();
        let _handle = register_trap_write_listener(Arc::new(move |msg| {
            if msg.pv_name == b"BLK:TRAPREF" {
                sink.lock().unwrap().push((
                    msg.op,
                    msg.status.map(str::to_owned),
                    msg.value_str.to_string(),
                    msg.dbr_type,
                ));
            }
        }));

        let db = seed_ao_db("BLK:TRAPREF");
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, sid) = connected_client(addr, "BLK:TRAPREF");

        let ioid = 0x00C0_FFEF;
        c.write_all(&time_double_write_frame(
            CA_PROTO_WRITE_NOTIFY,
            sid,
            ioid,
            7.5,
        ))
        .unwrap();
        let reply = read_until_cmmd(&mut c, CA_PROTO_WRITE_NOTIFY);
        assert_eq!(
            u32::from_be_bytes([reply[8], reply[9], reply[10], reply[11]]),
            crate::protocol::ECA_PUTFAIL,
            "the compound WRITE_NOTIFY is still a failed put"
        );

        c.write_all(&class_name_write_frame(sid)).unwrap();
        let err = read_until_cmmd(&mut c, crate::protocol::CA_PROTO_ERROR);
        assert_eq!(
            u32::from_be_bytes([err[12], err[13], err[14], err[15]]),
            crate::protocol::ECA_PUTFAIL,
            "the metadata-only WRITE is still a failed put"
        );

        drop(c);
        server.shutdown();
        accept.join().unwrap().unwrap();

        let got = events.lock().unwrap().clone();
        assert_eq!(
            got,
            vec![
                (
                    TrapWriteOp::BeforeWrite,
                    None,
                    "7.5".to_string(),
                    epics_base_rs::types::DBR_TIME_DOUBLE
                ),
                (
                    TrapWriteOp::AfterWrite,
                    Some("dbr-type-not-puttable".to_string()),
                    "7.5".to_string(),
                    epics_base_rs::types::DBR_TIME_DOUBLE
                ),
                (
                    TrapWriteOp::BeforeWrite,
                    None,
                    String::new(),
                    epics_base_rs::types::DBR_CLASS_NAME
                ),
                (
                    TrapWriteOp::AfterWrite,
                    Some("dbr-type-not-puttable".to_string()),
                    String::new(),
                    epics_base_rs::types::DBR_CLASS_NAME
                ),
            ],
            "every refused put is bracketed, and the log carries the type the \
             client sent plus whatever value the buffer held"
        );
    }

    /// rsrv's `dbChannel_create` leaves a long string opened without `$` the
    /// scalar `DBF_STRING` `cvt_dbaddr` makes it (lsoRecord.c:183-185), and
    /// hands the listeners that channel: pvxs's char re-view is not CA's.
    #[test]
    fn the_put_log_reads_a_long_string_as_rsrv_addressed_it() {
        use epics_base_rs::server::access_security::{TrapWriteOp, register_trap_write_listener};
        use epics_base_rs::types::{DbfCode, EpicsValue};

        let events = Arc::new(std::sync::Mutex::new(Vec::new()));
        let sink = events.clone();
        let _handle = register_trap_write_listener(Arc::new(move |msg| {
            if msg.pv_name == b"BLK:TRAPLS" {
                let addr = msg
                    .channel
                    .and_then(|c| c.dbaddr())
                    .map(|a| (a.field_type, a.no_elements, a.char_view));
                let read = msg.channel.and_then(|c| c.read()).map(|s| s.value);
                sink.lock().unwrap().push((msg.op, addr, read));
            }
        }));

        let db = Arc::new(PvDatabase::new());
        let mut lso = epics_base_rs::server::records::lso::LsoRecord::new("");
        lso.sizv = 64;
        block_on_sync(db.add_record("BLK:TRAPLS", Box::new(lso)))
            .expect("no runtime on test thread")
            .expect("add_record");
        block_on_sync(db.put_record_field_from_ca_no_notify(
            "BLK:TRAPLS",
            "VAL",
            EpicsValue::String("old".into()),
        ))
        .expect("no runtime on test thread")
        .expect("put");
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, sid) = connected_client(addr, "BLK:TRAPLS");
        let mut body = b"new".to_vec();
        body.resize(40, 0);
        let mut h = CaHeader::new(CA_PROTO_WRITE_NOTIFY);
        h.data_type = epics_base_rs::types::DBR_STRING;
        h.cid = sid;
        h.available = 1;
        h.set_payload_size(body.len(), 1, CA_MINOR_VERSION)
            .expect("modern peer");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&body);
        c.write_all(&f).unwrap();
        read_until_cmmd(&mut c, CA_PROTO_WRITE_NOTIFY);
        drop(c);

        server.shutdown();
        accept.join().unwrap().unwrap();

        let string = Some((DbfCode::String, 1, false));
        assert_eq!(
            *events.lock().unwrap(),
            vec![
                (
                    TrapWriteOp::BeforeWrite,
                    string,
                    Some(EpicsValue::String("old".into()))
                ),
                (
                    TrapWriteOp::AfterWrite,
                    string,
                    Some(EpicsValue::String("new".into()))
                ),
            ]
        );
    }

    /// rsrv hands the listeners `pciu->dbch` (`camessage.c:1795-1800`): the
    /// channel named as the client opened it, `$` included, through which a
    /// put-logger reads the field before the put and again after it.
    #[test]
    fn the_put_log_reads_the_channel_named_as_opened() {
        use epics_base_rs::server::access_security::{TrapWriteOp, register_trap_write_listener};
        use epics_base_rs::types::EpicsValue;

        let events = Arc::new(std::sync::Mutex::new(Vec::new()));
        let sink = events.clone();
        let _handle = register_trap_write_listener(Arc::new(move |msg| {
            if msg.pv_name.starts_with(b"BLK:TRAPCH") {
                let read = msg.channel.and_then(|c| c.read()).map(|s| s.value);
                sink.lock()
                    .unwrap()
                    .push((msg.op, msg.pv_name.to_vec(), read));
            }
        }));

        let db = seed_ao_db("BLK:TRAPCH");
        block_on_sync(db.add_record(
            "BLK:TRAPCHSO",
            Box::new(epics_base_rs::server::records::stringout::StringoutRecord::new("old")),
        ))
        .expect("no runtime on test thread")
        .expect("add_record");
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let notify = |sid: u32, ioid: u32, dbr_type: u16, count: u32, body: &[u8]| {
            let mut padded = body.to_vec();
            padded.resize(body.len().div_ceil(8) * 8, 0);
            let mut h = CaHeader::new(CA_PROTO_WRITE_NOTIFY);
            h.data_type = dbr_type;
            h.cid = sid;
            h.available = ioid;
            h.set_payload_size(padded.len(), count, CA_MINOR_VERSION)
                .expect("modern peer");
            let mut f = h.to_bytes().to_vec();
            f.extend_from_slice(&padded);
            f
        };

        let (mut c, sid) = connected_client(addr, "BLK:TRAPCH");
        c.write_all(&notify(
            sid,
            1,
            epics_base_rs::types::DBR_DOUBLE,
            1,
            &7.5f64.to_be_bytes(),
        ))
        .unwrap();
        read_until_cmmd(&mut c, CA_PROTO_WRITE_NOTIFY);
        drop(c);

        let (mut c, sid) = connected_client(addr, "BLK:TRAPCHSO.VAL$");
        c.write_all(&notify(sid, 2, epics_base_rs::types::DBR_CHAR, 4, b"new\0"))
            .unwrap();
        read_until_cmmd(&mut c, CA_PROTO_WRITE_NOTIFY);
        drop(c);

        server.shutdown();
        accept.join().unwrap().unwrap();

        let got = events.lock().unwrap().clone();
        assert_eq!(
            got,
            vec![
                (
                    TrapWriteOp::BeforeWrite,
                    b"BLK:TRAPCH".to_vec(),
                    Some(EpicsValue::Double(0.0))
                ),
                (
                    TrapWriteOp::AfterWrite,
                    b"BLK:TRAPCH".to_vec(),
                    Some(EpicsValue::Double(7.5))
                ),
                (
                    TrapWriteOp::BeforeWrite,
                    b"BLK:TRAPCHSO.VAL$".to_vec(),
                    Some(EpicsValue::String("old".into()))
                ),
                (
                    TrapWriteOp::AfterWrite,
                    b"BLK:TRAPCHSO.VAL$".to_vec(),
                    Some(EpicsValue::String("new".into()))
                ),
            ]
        );
    }

    /// The other side of the same boundary: ABOVE `LAST_BUFFER_TYPE` there is no
    /// such tolerance. Post-#934, `write_action`'s `INVALID_DB_REQ` gate runs
    /// before anything else and answers with `log_header` only — no error
    /// frame — then RSRV_ERROR, so the circuit goes down silently. Guards the
    /// compound tolerance above from widening into "accept anything".
    #[test]
    fn dbr_type_above_last_buffer_type_still_drops_the_circuit() {
        let db = seed_ao_db("BLK:BADT");
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, sid) = connected_client(addr, "BLK:BADT");

        let over = epics_base_rs::types::LAST_BUFFER_TYPE + 1;
        c.write_all(&plain_write_frame(sid, over, 7.5)).unwrap();

        // The circuit goes down with no frame first: EOF, not ECA_BADTYPE.
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let mut probe = [0u8; 1];
        match c.read(&mut probe) {
            Ok(0) => { /* RSRV_ERROR: the circuit is torn down, as C does */ }
            Ok(_) => panic!("C sends no frame for a bad-type WRITE (log_header only)"),
            Err(e) if is_read_timeout(e.kind()) => {
                panic!("circuit stayed open; C drops it (write_action RSRV_ERROR)")
            }
            Err(_) => { /* reset counts as torn down */ }
        }

        drop(c);
        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// (S1c-b-iii) While a WRITE_NOTIFY is pending (its record chain is still
    /// async), the dispatch thread stays responsive to further commands: a
    /// READ_NOTIFY issued before the record completes still gets its reply, and
    /// the WRITE_NOTIFY completion arrives only once the record settles.
    #[test]
    fn dispatch_thread_stays_responsive_while_write_notify_pending() {
        let db = seed_async_db("BLK:ASYR");
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&create_chan_frame(0x1234, "BLK:ASYR")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);

        // WRITE_NOTIFY that goes async: no completion yet (the record is PACT).
        let wn_ioid = 0x0000_9999;
        c.write_all(&write_notify_frame(sid, wn_ioid, DBR_DOUBLE_MON, 3.0))
            .unwrap();

        // The dispatch thread did NOT block on the put-callback: a READ_NOTIFY
        // issued while the WRITE_NOTIFY is still pending gets its reply. (The put
        // wrote VAL=3.0 before the process went async.)
        let rd_ioid = 0x0000_0001;
        c.write_all(&read_notify_frame(sid, rd_ioid, DBR_DOUBLE_MON))
            .unwrap();
        let rn = read_until_cmmd(&mut c, CA_PROTO_READ_NOTIFY);
        assert_eq!(
            u32::from_be_bytes([rn[12], rn[13], rn[14], rn[15]]),
            rd_ioid,
            "the dispatch thread served a READ_NOTIFY while the WRITE_NOTIFY was pending"
        );
        assert_eq!(
            read_notify_value(&rn),
            3.0,
            "the READ sees the value the pending put wrote before going async"
        );

        // Now the record settles: the WRITE_NOTIFY completion arrives.
        block_on_sync(db.complete_async_record("BLK:ASYR"))
            .unwrap()
            .unwrap();
        let wn = read_until_cmmd(&mut c, CA_PROTO_WRITE_NOTIFY);
        assert_eq!(
            u32::from_be_bytes([wn[12], wn[13], wn[14], wn[15]]),
            wn_ioid,
            "the deferred WRITE_NOTIFY completion echoes its request ioid"
        );

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// A put callback waiting on its channel's previous one is postponed with
    /// the client lock released, so a PV destroy that wakes the event thread
    /// meanwhile cannot stall the completion that ends the wait: C waits for
    /// `blockSem` outside `putNotifyLock` (camessage.c:1667-1668).
    #[test]
    fn a_pv_destroy_does_not_stall_a_put_callback_its_successor_waits_on() {
        use crate::protocol::ECA_NORMAL;
        let db = seed_async_db("BLK:ASYD");
        block_on_sync(db.add_pv("BLK:OTHER", EpicsValue::Double(0.0)))
            .expect("no runtime on test thread")
            .expect("add_pv");
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, sid) = connected_client(addr, "BLK:ASYD");
        c.write_all(&write_notify_frame(sid, 1, DBR_DOUBLE_MON, 1.0))
            .unwrap();
        thread::sleep(Duration::from_millis(200));
        c.write_all(&write_notify_frame(sid, 2, DBR_DOUBLE_MON, 2.0))
            .unwrap();
        thread::sleep(Duration::from_millis(200));
        block_on_sync(db.remove_simple_pv("BLK:OTHER"))
            .expect("no runtime on test thread")
            .expect("was registered");
        thread::sleep(Duration::from_millis(200));
        block_on_sync(db.complete_async_record("BLK:ASYD"))
            .unwrap()
            .unwrap();

        // Well inside C's 60 s, so a stall shows as a read timeout, not as
        // the late ECA_PUTCBINPROG it would end in.
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let answered: Vec<(u32, u32)> = (0..2)
            .map(|_| {
                let wn = read_until_cmmd(&mut c, CA_PROTO_WRITE_NOTIFY);
                (
                    u32::from_be_bytes([wn[8], wn[9], wn[10], wn[11]]),
                    u32::from_be_bytes([wn[12], wn[13], wn[14], wn[15]]),
                )
            })
            .collect();
        assert_eq!(answered, [(ECA_NORMAL, 1), (ECA_NORMAL, 2)]);

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// A put callback whose channel is retired while it waits on its
    /// predecessor resumes after the sweep and is answered as a request
    /// arriving after the retirement is: ECA_BADCHID, circuit kept.
    #[test]
    fn a_put_callback_whose_channel_retires_during_its_wait_is_refused_badchid() {
        use crate::protocol::{CA_PROTO_SERVER_DISCONN, ECA_BADCHID, ECA_PUTFAIL};
        let db = seed_async_db("BLK:ASYR");
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, sid) = connected_client(addr, "BLK:ASYR");
        c.write_all(&write_notify_frame(sid, 1, DBR_DOUBLE_MON, 1.0))
            .unwrap();
        thread::sleep(Duration::from_millis(200));
        c.write_all(&write_notify_frame(sid, 2, DBR_DOUBLE_MON, 2.0))
            .unwrap();
        thread::sleep(Duration::from_millis(200));
        assert!(block_on_sync(db.remove_record("BLK:ASYR")).expect("no runtime on test thread"));

        let mut frames = Vec::new();
        loop {
            let f = read_one_frame(&mut c);
            let word = |at: usize| u32::from_be_bytes([f[at], f[at + 1], f[at + 2], f[at + 3]]);
            let cmmd = u16::from_be_bytes([f[0], f[1]]);
            frames.push((cmmd, word(8), word(12)));
            if (cmmd, word(12)) == (CA_PROTO_WRITE_NOTIFY, 2) {
                break;
            }
        }
        assert_eq!(
            frames,
            [
                (CA_PROTO_WRITE_NOTIFY, ECA_PUTFAIL, 1),
                (CA_PROTO_SERVER_DISCONN, 0x1234, 0),
                (CA_PROTO_WRITE_NOTIFY, ECA_BADCHID, 2),
            ]
        );

        c.write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
            .unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_ECHO);
        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// With ca-gateway's `maxSimlWriteIO` (100) put callbacks in flight, the
    /// next write blocks the dispatch thread until one ends; then it goes and
    /// the request behind it is answered (gateVc.cc:1483).
    #[test]
    fn a_postponed_write_blocks_the_dispatch_thread_until_the_pv_signals() {
        use epics_base_rs::server::pv::WriteForward;
        let db = seed_db(&[("BLK:PP", EpicsValue::Double(0.0))]);
        let open = Arc::new(Mutex::new(Vec::new()));
        simple_pv(&db, "BLK:PP").set_write_hook(Arc::new({
            let open = open.clone();
            move |_value, _ctx| {
                let open = open.clone();
                Box::pin(async move {
                    let forward: WriteForward =
                        epics_base_rs::server::pv::forward_at_once(move |done| {
                            open.lock().unwrap().extend(done);
                            Ok(())
                        });
                    Ok(forward)
                })
            }
        }));
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, sid) = connected_client(addr, "BLK:PP");
        for ioid in 1..=101 {
            c.write_all(&write_notify_frame(sid, ioid, DBR_DOUBLE_MON, 3.0))
                .unwrap();
        }
        c.write_all(&read_notify_frame(sid, 500, DBR_DOUBLE_MON))
            .unwrap();
        let mut probe = [0u8; 1];
        // absence-window: an answer ahead of the postponed write would land in it.
        let got = with_read_timeout(&c, Duration::from_millis(400)).read(&mut probe);
        assert!(
            got.as_ref().is_err_and(|e| is_read_timeout(e.kind())),
            "nothing is answered behind the postponed write, got {got:?}"
        );
        assert_eq!(open.lock().unwrap().len(), 100, "the 101st is not sent");

        let first = open.lock().unwrap().remove(0);
        first.succeed();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let mut answered = Vec::new();
        while answered.len() < 2 {
            let frame = read_one_frame(&mut c);
            let cmmd = u16::from_be_bytes([frame[0], frame[1]]);
            if cmmd == CA_PROTO_WRITE_NOTIFY || cmmd == CA_PROTO_READ_NOTIFY {
                answered.push((
                    cmmd,
                    u32::from_be_bytes([frame[12], frame[13], frame[14], frame[15]]),
                ));
            }
        }
        assert_eq!(
            answered,
            [(CA_PROTO_WRITE_NOTIFY, 1), (CA_PROTO_READ_NOTIFY, 500)],
            "the write that ended is answered before the request behind it"
        );
        assert_eq!(open.lock().unwrap().len(), 100, "the 101st went");

        drop(c);
        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// A write postponed on a PV that is destroyed runs again only after its
    /// channel is retired, and is refused ECA_BADCHID, as on the async server:
    /// pcas sends the `channelDestroyEvent` queued with the canceled IO before
    /// `casStreamIOWakeup` re-runs it (casEventSys.cc:85-123). The destroy's
    /// wake-up is held back until the re-run is answered, so nothing else
    /// can retire the channel first.
    #[test]
    fn a_write_postponed_on_a_destroyed_pv_runs_again_after_it_retires() {
        use epics_base_rs::server::pv::WriteForward;
        let db = seed_db(&[("BLK:PPD", EpicsValue::Double(0.0))]);
        let open = Arc::new(Mutex::new(Vec::new()));
        simple_pv(&db, "BLK:PPD").set_write_hook(Arc::new({
            let open = open.clone();
            move |_value, _ctx| {
                let open = open.clone();
                Box::pin(async move {
                    let forward: WriteForward =
                        epics_base_rs::server::pv::forward_at_once(move |done| {
                            open.lock().unwrap().extend(done);
                            Ok(())
                        });
                    Ok(forward)
                })
            }
        }));
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, sid) = connected_client(addr, "BLK:PPD");
        for ioid in 1..=101 {
            c.write_all(&write_notify_frame(sid, ioid, DBR_DOUBLE_MON, 3.0))
                .unwrap();
        }
        let mut probe = [0u8; 1];
        // absence-window: an answer ahead of the postponed write would land in it.
        let got = with_read_timeout(&c, Duration::from_millis(400)).read(&mut probe);
        assert!(
            got.as_ref().is_err_and(|e| is_read_timeout(e.kind())),
            "the 101st is postponed, got {got:?}"
        );
        assert_eq!(open.lock().unwrap().len(), 100);
        let (go, held) = std::sync::mpsc::channel::<()>();
        let remover = thread::spawn({
            let db = db.clone();
            move || {
                let _armed = epics_base_rs::server::database::destroy_signal_hook::arm(move || {
                    let _ = held.recv();
                });
                block_on_sync(db.remove_simple_pv("BLK:PPD"))
                    .expect("no async runtime on this thread")
                    .expect("was registered");
            }
        });

        c.set_read_timeout(Some(Duration::from_secs(30))).unwrap();
        let mut seen: Vec<(u16, u32, u32)> = Vec::new();
        loop {
            let frame = read_one_frame(&mut c);
            let cmmd = u16::from_be_bytes([frame[0], frame[1]]);
            let ioid = u32::from_be_bytes([frame[12], frame[13], frame[14], frame[15]]);
            seen.push((
                cmmd,
                u32::from_be_bytes([frame[8], frame[9], frame[10], frame[11]]),
                ioid,
            ));
            if (cmmd, ioid) == (CA_PROTO_WRITE_NOTIFY, 101) {
                break;
            }
        }
        assert!(
            !remover.is_finished(),
            "the re-run was answered while the destroy's wake-up was held back"
        );
        let retired = seen
            .iter()
            .position(|&(cmmd, ..)| cmmd == crate::protocol::CA_PROTO_SERVER_DISCONN)
            .unwrap_or_else(|| panic!("the channel is retired before the re-run, got {seen:?}"));
        let canceled: Vec<_> = seen[..retired]
            .iter()
            .filter(|&&(cmmd, ..)| cmmd == CA_PROTO_WRITE_NOTIFY)
            .map(|&(_, status, ioid)| (status, ioid))
            .collect();
        assert_eq!(
            canceled,
            (1..=100)
                .map(|ioid| (crate::protocol::ECA_PUTFAIL, ioid))
                .collect::<Vec<_>>(),
            "the put callbacks in flight, canceled, and not the postponed one"
        );
        assert_eq!(
            seen[retired..],
            [
                (crate::protocol::CA_PROTO_SERVER_DISCONN, 0x1234, 0),
                (CA_PROTO_WRITE_NOTIFY, crate::protocol::ECA_BADCHID, 101),
            ]
        );
        go.send(()).expect("the hook waits");
        remover.join().expect("removed");

        drop(c);
        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// Remove `name` on a thread of its own, holding the destroy's wake-up
    /// back from the moment the PV is destroyed until `release` is sent. The
    /// returned receiver yields once the PV is destroyed.
    fn remove_holding_the_wake_up(
        db: &Arc<PvDatabase>,
        name: &'static str,
    ) -> (
        thread::JoinHandle<()>,
        std::sync::mpsc::Receiver<()>,
        std::sync::mpsc::Sender<()>,
    ) {
        let (destroyed_tx, destroyed) = std::sync::mpsc::channel::<()>();
        let (release, held) = std::sync::mpsc::channel::<()>();
        let remover = thread::spawn({
            let db = db.clone();
            move || {
                let _armed = epics_base_rs::server::database::destroy_signal_hook::arm(move || {
                    let _ = destroyed_tx.send(());
                    let _ = held.recv();
                });
                block_on_sync(db.remove_simple_pv(name))
                    .expect("no async runtime on this thread")
                    .expect("was registered");
            }
        });
        (remover, destroyed, release)
    }

    /// `(cmmd, cid field, available field)` of the frames before EOF.
    fn frames_to_eof(c: &mut TcpStream) -> Vec<(u16, u32, u32)> {
        let mut acc: Vec<u8> = Vec::new();
        c.read_to_end(&mut acc).expect("the circuit reaches EOF");
        let mut seen = Vec::new();
        let mut i = 0;
        while i + CaHeader::SIZE <= acc.len() {
            let (h, size) = CaHeader::from_bytes_extended(&acc[i..]).expect("header");
            seen.push((h.cmmd, h.cid, h.available));
            i += size + h.actual_postsize();
        }
        seen
    }

    /// A destroyed channel with no monitor and no request behind it is
    /// retired by the destroy's wake-up alone, its put callback answered
    /// first: pcas commits the `CA_PROTO_SERVER_DISCONN` from its event
    /// system (`channelDestroyEventNotify`, `casStrmClient.cc:2171-2209`),
    /// whatever the client sends. Before the wake-up reached this driver's
    /// event thread, nothing here retired such a channel until the circuit
    /// ended.
    #[test]
    fn an_unmonitored_destroyed_channel_is_retired_without_a_request() {
        use epics_base_rs::server::pv::WriteForward;
        let db = seed_db(&[("BLK:NOMON", EpicsValue::Double(0.0))]);
        let (sent_tx, sent) = std::sync::mpsc::channel::<()>();
        let open = Arc::new(Mutex::new(Vec::new()));
        simple_pv(&db, "BLK:NOMON").set_write_hook(Arc::new({
            let open = open.clone();
            move |_value, _ctx| {
                let open = open.clone();
                let sent_tx = sent_tx.clone();
                Box::pin(async move {
                    let forward: WriteForward =
                        epics_base_rs::server::pv::forward_at_once(move |done| {
                            open.lock().unwrap().extend(done);
                            let _ = sent_tx.send(());
                            Ok(())
                        });
                    Ok(forward)
                })
            }
        }));
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, sid) = connected_client(addr, "BLK:NOMON");
        // A liveness bound only: every assertion is over frames read.
        c.set_read_timeout(Some(Duration::from_secs(30))).unwrap();
        c.write_all(&write_notify_frame(sid, 7, DBR_DOUBLE_MON, 3.0))
            .unwrap();
        sent.recv().expect("sent upstream");

        let (remover, destroyed, release) = remove_holding_the_wake_up(&db, "BLK:NOMON");
        destroyed.recv().expect("the PV is destroyed");
        release.send(()).expect("the hook waits");
        let seen: Vec<_> = (0..3)
            .map(|_| {
                let f = read_one_frame(&mut c);
                (
                    u16::from_be_bytes([f[0], f[1]]),
                    u32::from_be_bytes([f[8], f[9], f[10], f[11]]),
                    u32::from_be_bytes([f[12], f[13], f[14], f[15]]),
                )
            })
            .collect();
        assert_eq!(
            seen,
            [
                (CA_PROTO_WRITE_NOTIFY, crate::protocol::ECA_PUTFAIL, 7),
                (
                    crate::protocol::CA_PROTO_ERROR,
                    0x1234,
                    crate::protocol::ECA_NOCONVERT
                ),
                (crate::protocol::CA_PROTO_SERVER_DISCONN, 0x1234, 0),
            ]
        );
        remover.join().expect("removed");

        c.shutdown(std::net::Shutdown::Write).unwrap();
        let rest = frames_to_eof(&mut c);
        assert!(rest.is_empty(), "retired once, then {rest:?}");
        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// An EVENT_ADD on a channel whose PV is destroyed leaves the channel to
    /// the destroy's sweep, which takes it out of the table: a request on its
    /// sid afterwards is refused ECA_BADCHID, as pcas refuses one its
    /// `chanTable` no longer holds. The EVENT_ADD used to send the event
    /// thread a retirement of its own, which staged the
    /// `CA_PROTO_SERVER_DISCONN` and left the channel served.
    #[test]
    fn an_event_add_on_a_destroyed_channel_leaves_it_to_the_sweep() {
        let db = seed_db(&[("BLK:EAG", EpicsValue::Double(0.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let (mut c, sid) = connected_client(addr, "BLK:EAG");
        // A liveness bound only: every assertion is over frames read.
        c.set_read_timeout(Some(Duration::from_secs(30))).unwrap();
        let (remover, destroyed, release) = remove_holding_the_wake_up(&db, "BLK:EAG");
        destroyed.recv().expect("the PV is destroyed");

        c.write_all(&event_add_double_frame_masked(sid, 1, 1))
            .unwrap();
        c.write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
            .unwrap();
        let mut before_echo = Vec::new();
        loop {
            let frame = read_one_frame(&mut c);
            let cmmd = u16::from_be_bytes([frame[0], frame[1]]);
            if cmmd == CA_PROTO_ECHO {
                break;
            }
            before_echo.push(cmmd);
        }
        assert!(
            before_echo.is_empty(),
            "the EVENT_ADD retires nothing itself, got {before_echo:?}"
        );

        release.send(()).expect("the hook waits");
        let frame = read_until_cmmd(&mut c, crate::protocol::CA_PROTO_SERVER_DISCONN);
        assert_eq!(
            u32::from_be_bytes([frame[8], frame[9], frame[10], frame[11]]),
            0x1234
        );
        remover.join().expect("removed");

        c.write_all(&write_notify_frame(sid, 9, DBR_DOUBLE_MON, 3.0))
            .unwrap();
        c.shutdown(std::net::Shutdown::Write).unwrap();
        assert_eq!(
            frames_to_eof(&mut c),
            [(CA_PROTO_WRITE_NOTIFY, crate::protocol::ECA_BADCHID, 9)],
            "the sid left the table, and the channel is retired once"
        );
        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// C `clear_channel_reply` (`rsrv/camessage.c:1891-1904`) drains the
    /// channel's `eventq` and calls `db_cancel_event` on every subscription
    /// before it sends the delete-confirmed echo, so a cleared channel stops
    /// producing monitor updates. This driver keeps its subscriptions in its
    /// own map and the shared `destroy_channel` walks the async one, so
    /// CLEAR_CHANNEL retired the channel and left its monitors running: the
    /// client kept receiving EVENT_ADD frames for a channel it had closed.
    #[test]
    fn clear_channel_stops_the_channels_monitors() {
        let db = seed_db(&[("BLK:CLR", EpicsValue::Double(1.0))]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());

        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let _ = read_until_cmmd(&mut c, CA_PROTO_VERSION);
        c.write_all(&version_frame()).unwrap();
        c.write_all(&create_chan_frame(0x1234, "BLK:CLR")).unwrap();
        let cc = read_until_cmmd(&mut c, CA_PROTO_CREATE_CHAN);
        let sid = u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]]);

        let sub_id = 0xD1;
        c.write_all(&event_add_double_frame(sid, sub_id)).unwrap();
        let initial = read_until_cmmd(&mut c, CA_PROTO_EVENT_ADD);
        assert_eq!(monitor_reply_value(&initial), 1.0, "initial monitor value");

        // Clear the channel and read its echo.
        let mut clear = CaHeader::new(CA_PROTO_CLEAR_CHANNEL);
        clear.cid = sid;
        clear.available = 0x1234;
        c.write_all(&clear.to_bytes()).unwrap();
        let echo = read_until_cmmd(&mut c, CA_PROTO_CLEAR_CHANNEL);
        assert_eq!(
            u32::from_be_bytes([echo[8], echo[9], echo[10], echo[11]]),
            sid,
            "the delete-confirmed echo names the cleared channel"
        );

        // The subscriber must be gone from the PV: C cancels every event on
        // the channel, so nothing is left to post to.
        let pv = simple_pv(&db, "BLK:CLR");
        assert_eq!(
            pv.subscriber_count(),
            0,
            "CLEAR_CHANNEL must cancel the channel's monitors (C `db_cancel_event` \
             per pevext, `camessage.c:1901`)"
        );

        // And no update may reach the wire for the cleared channel.
        pv.set(EpicsValue::Double(2.0))
            .expect("a value of the PV's type");
        let mut probe = [0u8; 1];
        // absence-window: an update for the cleared channel would land in it.
        let got = with_read_timeout(&c, Duration::from_millis(400)).read(&mut probe);
        assert!(
            got.as_ref().is_err_and(|e| is_read_timeout(e.kind())),
            "a cleared channel must deliver no further monitor update, got {got:?}"
        );

        server.shutdown();
        accept.join().unwrap().unwrap();
    }

    /// C looks for the pause before it sends (`camsgtask.c:47`), so a client
    /// with an answer from before it has its next request served.
    #[test]
    fn a_pause_while_an_answer_goes_out_waits_for_the_next_request() {
        use epics_base_rs::server::ioc_app::{InitHookState, init_hook_announce};
        use fact_budget::FACT_BUDGET;
        // More than the buffers of both sockets hold: it is being sent until
        // it is read.
        const COUNT: u32 = 1 << 21;
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        pause::follow_ioc();
        let db = seed_db(&[(
            "BLK:BIG",
            EpicsValue::DoubleArray(vec![1.0; COUNT as usize].into()),
        )]);
        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db).unwrap());
        let addr = server.local_addr().unwrap();
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve());
        let (mut c, sid) = connected_client(addr, "BLK:BIG");
        c.set_read_timeout(Some(FACT_BUDGET)).unwrap();

        let mut get = CaHeader::new(CA_PROTO_READ_NOTIFY);
        get.data_type = epics_base_rs::types::DBR_DOUBLE;
        get.cid = sid;
        get.set_payload_size(0, COUNT, CA_MINOR_VERSION).unwrap();
        c.write_all(&get.to_bytes_extended()).unwrap();
        let mut header = [0; 24];
        c.read_exact(&mut header).expect("the answer");

        init_hook_announce(InitHookState::AfterCaServerPaused);
        let mut values = vec![0; COUNT as usize * size_of::<f64>()];
        c.read_exact(&mut values).expect("its values");
        c.write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
            .unwrap();
        read_until_cmmd(&mut c, CA_PROTO_ECHO);
        assert_eq!(c.read(&mut [0]).expect("the end"), 0);

        server.shutdown();
        accept.join().unwrap().unwrap();
    }
}
