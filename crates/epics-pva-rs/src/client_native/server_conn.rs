//! Persistent TCP virtual circuit to a single PVA server.
//!
//! Spawns three background tasks per connection:
//!
//! - **Reader**: parses incoming frames, routes them to per-IOID waiters
//!   (oneshot for one-shot ops, mpsc for monitor streams). Ends the
//!   connection once `tcp_timeout` passes without a byte read.
//! - **Writer**: writes the frames the socket did not take when they were
//!   sent. Every sender writes through the `Outbox`, and one that finds
//!   nobody writing writes the socket itself. Ends the connection once a
//!   write makes no progress for `tcp_timeout`.
//! - **Heartbeat**: sends an application `CMD_ECHO` every
//!   `max(1, min(15, tcp_timeout×3/8))` s (pvxs clientconn.cpp:163-165,494).
//!
//! The two `tcp_timeout` bounds, and the same bound on the dial and the
//! handshake, are pvxs's bufferevent read and write timeouts
//! (clientconn.cpp:71-72): each restarts on every byte that moves.
//!
//! When any task exits (read EOF, write error, or a timeout), or a sender's
//! own write fails, the `Outbox` shuts and the connection is torn down. Channels
//! holding an `Arc<ServerConn>` observe the closed state via [`ServerConn::is_alive`]
//! and transition to "Reconnecting".

// RTEMS-EXEC-MODEL-ALLOW(13): checked - these run and pass in the exec-backend
// suite.
use std::cell::Cell;
use std::collections::VecDeque;
use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, OnceLock};
use std::time::Duration;

use dashmap::DashMap;
use parking_lot::{MappedMutexGuard, Mutex, MutexGuard};
use tokio::io::AsyncWriteExt;
// NOT `use tokio::net::TcpStream`. An unconditional import is resolved whether
// or not anything reaches the item, so on `armv7-rtems-eabihf` — where
// `tokio::net` does not exist — it is an E0432 that poisons this whole module,
// and rustc then suppresses every downstream error in code naming its items.
// Both uses sit inside `cfg` blocks that the target does not compile, so they
// name the type by full path.
use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::{Instant, sleep_until, timeout};
use tokio::sync::{Notify, oneshot};
use tokio_util::sync::CancellationToken;
use tracing::{debug, warn};

use crate::error::{PvaError, PvaResult};
use crate::liveness_clock::LivenessClock;
use crate::proto::{
    ByteOrder, Command, ControlCommand, MessageType, PvaHeader, ReadExt, Status, WriteExt,
    decode_string, encode_string_into,
};

use super::channel::Binding;
use super::decode::{
    Frame, PeerRole, decode_connection_validated, decode_connection_validation_request,
};
use super::ioid_map::IoidMap;
use super::login::{Account, Credential, Login};
use super::monitor_queue::{DeliveryFence, FencePoint};
use super::ops_v2::CircuitFault;
use super::put_line::Queued;
use super::turns::{Number, Op, Turns};
use crate::frame_rx::FrameRx;
use crate::frame_tx::CircuitWrite;

/// How often we send the heartbeat application CMD_ECHO.
///
/// Resolved at call time from `EPICS_PVA_CONN_TMO`, through the two owners
/// that define the client's clock: the effective TCP timeout
/// (`effective_tcp_timeout_secs`) and the echo cadence pvxs derives from it
/// (`echo_period_secs` = `max(1, min(15, tcpTimeout*3/8))`,
/// clientconn.cpp:163). Default 15 s, matching pvxs's "tcpTimeout(40) -> 15
/// second echo period".
pub fn heartbeat_interval() -> Duration {
    let effective =
        crate::config::env::effective_tcp_timeout_secs(crate::config::env::conn_timeout_secs());
    epics_base_rs::runtime::time::duration_from_secs(crate::config::env::echo_period_secs(
        effective,
    ))
}

/// Maximum time we'll wait between any incoming bytes before declaring
/// the connection dead. The effective timeout is configured CONN_TMO ×
/// 4/3 (`tmoScale`) put through pvxs `enforceTimeout` — the 2 s floor AND
/// the `>= double(time_t::max)` → 40 s reset. Both come from the single
/// owner `config::env::effective_tcp_timeout_secs`, so client and server
/// cannot drift apart on the same CONN_TMO.
pub fn heartbeat_timeout() -> Duration {
    let configured = crate::config::env::conn_timeout_secs();
    epics_base_rs::runtime::time::duration_from_secs(
        crate::config::env::effective_tcp_timeout_secs(configured),
    )
}

/// Per-connection timeouts and limits threaded from the client builder
/// into each dialed [`ServerConn`]. Bundled into one value so the dial
/// signatures stay below clippy's argument-count threshold as knobs are
/// added (the three fields always travel together through
/// `connect` / `connect_tls` / `run_handshake_and_spawn`).
#[derive(Clone, Copy, Debug)]
pub struct ConnConfig {
    /// The bound on the dial, on each handshake read and write, on read
    /// inactivity and on write progress (pvxs `effective.tcpTimeout`,
    /// clientconn.cpp:71-72).
    pub tcp_timeout: Duration,
    /// optional opt-in cap on a single inbound message's
    /// payload length. `None` = **unbounded**, matching pvxs, which
    /// deliberately keeps no client-side RX message-size limit. The
    /// streaming reader reserves memory only in step with the bytes that
    /// arrive, under the `tcp_timeout` read deadline, so the absence
    /// of a cap is not itself an OOM vector. `Some(n)` rejects (and
    /// drops the connection on) any server header announcing more than
    /// `n` bytes.
    pub max_message_size: Option<usize>,
}

/// Routing slot for a registered IOID.
///
/// GET/PUT/RPC register a `Gpr`, GET_FIELD an `Info`. MONITOR registers a
/// `Monitor` — a BOUNDED, tail-squashing backlog.
///
/// An entry holds its IOID from `claim_ioid` until the op's owner releases
/// it (`Circuit::forget_ioid`), or until [`RetiredOps`] does for an op
/// released with a reply on its way, or the circuit ends: the owner releases
/// by number, so a number freed earlier could be claimed by a new op that
/// release ends.
///
/// The bound belongs to MONITOR alone. Every other slot answers a request
/// the client itself sent, so its frame count is fixed by the op; a
/// MONITOR is the one slot the *server* drives, and an unbounded channel
/// exerts no back-pressure on it. pvxs bounds exactly the same thing and
/// nothing else (`MonitorOp::queueSize`, `clientmon.cpp:52,683-699`).
pub(crate) enum IoidSlot {
    /// A GET, PUT or RPC op.
    ///
    /// The registrant owns the entry's lifetime: `unregister_ioid` (the
    /// op's `IoidGuard`) removes it, or the warm-GET path re-arms it
    /// ([`ServerConn::make_ioid_reusable`]). The reader never removes an
    /// entry, because that removal races the op task's re-arm (the reader's
    /// send is what wakes that task) and would delete the slot the next GET
    /// reply is routed to.
    Gpr(GprOp),
    /// A GET_FIELD: its one reply's sender. A second reply finds none and
    /// is dropped, as pvxs drops a stale GET_FIELD
    /// (`clientintrospect.cpp:141-150`).
    Info(Option<oneshot::Sender<Reply>>),
    /// MONITOR: the server-driven stream, bounded at the subscription's
    /// `queueSize` with pvxs's tail squash
    /// ([`crate::client_native::monitor_queue`]).
    Monitor(crate::client_native::monitor_queue::MonitorSink),
    /// An op its channel's end took (`end_sid`): routes nothing, as pvxs
    /// erases the op from `opByIOID` (`client.cpp:198-203`).
    Ended,
    /// An op its owner released while a reply was on its way, in
    /// [`RetiredOps`]: routes nothing either.
    Retired,
}

impl IoidSlot {
    /// Whether a reply may be on its way. For an `Ended` op nothing here
    /// tells.
    fn may_be_answered(&self) -> bool {
        match self {
            Self::Gpr(op) => !matches!(op.state, GprState::Idle | GprState::Done),
            Self::Info(to) => to.is_some(),
            Self::Monitor(_) | Self::Ended => true,
            Self::Retired => false,
        }
    }
}

/// A GET, PUT or RPC op as its replies find it: pvxs `GPROp::state`
/// (clientget.cpp:128-136), set by each request the op sends
/// ([`ServerConn::send_for_channel_sync`]) and advanced by the reply that
/// answers it ([`Self::answer`]).
pub(crate) struct GprOp {
    state: GprState,
    /// pvxs `autoExec`: the exec reply ends the op. False for a warm GET and
    /// a two-phase PUT, which an exec reply returns to `Idle`.
    auto_exec: bool,
    to: ReplyTo,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GprState {
    /// No request unanswered.
    Idle,
    /// Awaiting the reply to its INIT,
    Creating,
    /// to a PUT's readback,
    GetOPut,
    /// or to its exec.
    Exec,
    /// Ended by its last reply, which pvxs erases it from `opByIOID` on
    /// (`clientget.cpp:340-347`).
    Done,
}

/// What [`PvaClient::pvput_begin_told`](super::PvaClient::pvput_begin_told) is
/// given.
pub(crate) type PutTold = Arc<dyn Fn(bool) + Send + Sync>;

/// A PUT whose caller is told of it. What the reader does on its replies, its
/// send and its end go one after another by `stage`, which is held while the
/// caller is told: no step follows the end.
struct Told {
    tell: PutTold,
    stage: Mutex<ToldStage>,
}

enum ToldStage {
    /// The INIT is unanswered, and the readback is asked for then.
    Init,
    /// The next ok reply is the last before the exec.
    Last,
    /// The caller is told that it came.
    Ready,
    /// The DATA is sent, or the op ended.
    Over,
}

impl Told {
    /// On an ok INIT or readback reply, before the op has it. `ask` asks for
    /// the readback here, in the reader, so those of several PUTs go out in
    /// the order of their INIT replies, as pvxs sends them.
    fn answered(&self, ask: impl FnOnce()) {
        let mut stage = self.stage.lock();
        match *stage {
            ToldStage::Init => {
                *stage = ToldStage::Last;
                ask();
            }
            ToldStage::Last => {
                *stage = ToldStage::Ready;
                (self.tell)(true);
            }
            ToldStage::Ready | ToldStage::Over => {}
        }
    }
}

/// Ends a [`Told`] as it drops: its op's route has one and its op's owner the
/// other, and whichever goes first tells the caller.
pub(crate) struct ToldEnd(Arc<Told>);

impl ToldEnd {
    /// The DATA is sent: the caller is told no more.
    pub(crate) fn sent(self) {
        *self.0.stage.lock() = ToldStage::Over;
    }
}

impl Drop for ToldEnd {
    fn drop(&mut self) {
        let mut stage = self.0.stage.lock();
        if let ToldStage::Ready = std::mem::replace(&mut *stage, ToldStage::Over) {
            (self.0.tell)(false);
        }
    }
}

/// Where a [`GprOp`]'s replies go.
enum ReplyTo {
    /// One sender per reply, in request order: a one-call op's.
    Each(VecDeque<oneshot::Sender<Reply>>),
    /// A two-phase PUT's, whose requests share one IOID.
    Stream(mpsc::UnboundedSender<Reply>),
    /// A link's two-phase PUT's, whose requests go out in their [`Turns`], with
    /// when the last one but its exec did.
    InTurn(mpsc::UnboundedSender<Reply>, Option<Instant>),
    /// A two-phase PUT's whose caller is told of it, and that before the lost
    /// sender wakes the op.
    Told(ToldEnd, mpsc::UnboundedSender<Reply>),
    /// A warm GET's: the sender of the GET in flight, armed by
    /// [`ServerConn::arm_ioid_reusable`] before each send. Like every slot,
    /// the entry is the sender's only owner, so whatever removes the op's
    /// route (its channel's end, the circuit's end) wakes the waiter.
    Armed(Option<oneshot::Sender<Reply>>),
}

impl GprOp {
    fn new(auto_exec: bool, to: ReplyTo) -> Self {
        Self {
            state: GprState::Idle,
            auto_exec,
            to,
        }
    }

    /// The state the request with `subcmd` on `cmd` leaves the op in, as
    /// pvxs sets it before each send (`clientget.cpp:271-283`, `:377`).
    fn requested(&mut self, cmd: u8, subcmd: u8) {
        self.state = if subcmd & 0x08 != 0 {
            GprState::Creating
        } else if cmd == Command::Put.code() && subcmd & 0x40 != 0 {
            GprState::GetOPut
        } else {
            GprState::Exec
        };
        if let ReplyTo::InTurn(_, asked) = &mut self.to
            && self.state != GprState::Exec
        {
            *asked = Some(Instant::now());
        }
    }

    /// Take a reply with `subcmd` and a status that is `ok`, or refuse it
    /// as pvxs does: a reply its state does not expect faults the circuit
    /// (`clientget.cpp:494-511`), and `Ok(false)` drops one for an op its
    /// last reply ended (`:443-456`).
    fn answer(&mut self, ioid: u32, subcmd: u8, ok: bool) -> Result<bool, FrameFault> {
        let init = subcmd & 0x08 != 0;
        let get = subcmd & 0x40 != 0;
        let expected = match self.state {
            GprState::Done => return Ok(false),
            GprState::Idle => false,
            GprState::Creating => init,
            GprState::GetOPut => !init && get,
            GprState::Exec => !init && !get,
        };
        if !expected {
            return Err(FrameFault(format!(
                "reply subcmd {subcmd:#04x} on IOID {ioid} does not fit its op's state {:?}",
                self.state
            )));
        }
        self.state = match self.state {
            GprState::Exec if self.auto_exec => GprState::Done,
            GprState::Exec => GprState::Idle,
            _ if !ok => GprState::Done,
            _ => GprState::Idle,
        };
        Ok(true)
    }

    /// Where the reply it just answered goes.
    fn recipient(&mut self) -> Option<Recipient> {
        match &mut self.to {
            ReplyTo::Each(q) => q.pop_front().map(Recipient::Once),
            ReplyTo::Stream(tx) | ReplyTo::InTurn(tx, _) | ReplyTo::Told(_, tx) => {
                Some(Recipient::Stream(tx.clone()))
            }
            ReplyTo::Armed(slot) => slot.take().map(Recipient::Once),
        }
    }

    /// Who is to know that another request of the op follows the reply it just
    /// answered.
    fn follow(&self) -> Follow {
        match &self.to {
            ReplyTo::InTurn(..) => Follow::Turns,
            ReplyTo::Told(told, _) => Follow::Told(told.0.clone()),
            _ => Follow::Nobody,
        }
    }
}

/// See [`GprOp::follow`].
enum Follow {
    Nobody,
    Turns,
    Told(Arc<Told>),
}

/// Where one reply goes: taken from its slot under the op table's guard and
/// handed the reply once the guard is gone, so the waiter it wakes does not
/// find the table still locked.
enum Recipient {
    /// A caller that waits for this reply: woken behind the updates read
    /// before it, so what the caller does with it comes after them.
    Once(oneshot::Sender<Reply>),
    /// An op that takes its replies when it looks for them: there at once,
    /// with their place, so that it finds every one that was read.
    Stream(mpsc::UnboundedSender<Reply>),
}

impl Recipient {
    fn send(self, frame: Frame, fence: &Arc<DeliveryFence>) {
        match self {
            Self::Once(tx) => fence.wake_behind(frame, tx),
            Self::Stream(tx) => {
                let _ = tx.send(Reply::new(frame, fence.point()));
            }
        }
    }
}

/// An op reply, routed behind the monitor frames its connection read
/// before it.
pub struct Reply {
    frame: Frame,
    after: FencePoint,
}

impl Reply {
    pub(super) fn new(frame: Frame, after: FencePoint) -> Self {
        Self { frame, after }
    }

    /// The frame, ahead of what [`Self::settle`] waits for.
    pub(super) fn frame(&self) -> &Frame {
        &self.frame
    }

    /// The frame, once every monitor frame routed before it has been handed
    /// to its subscription's callback or discarded.
    pub async fn settle(self) -> Frame {
        self.after.reached().await;
        self.frame
    }

    /// The frame, and what [`Self::settle`] waits for.
    pub(super) fn unsettled(self) -> (Frame, FencePoint) {
        (self.frame, self.after)
    }
}

/// A virtual circuit to a server, as [`MonitorConnEvent::Connected`] names
/// it. The client numbers every circuit it opens and never hands a number
/// out twice, so a connect to the same server on a new circuit is told from
/// one on the circuit it had.
///
/// [`MonitorConnEvent::Connected`]: super::ops_v2::MonitorConnEvent::Connected
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct CircuitId(pub u64);

impl CircuitId {
    fn next() -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        Self(NEXT.fetch_add(1, Ordering::Relaxed))
    }
}

/// A persistent server connection.
pub struct ServerConn {
    pub addr: SocketAddr,
    id: CircuitId,
    /// Current outbound byte order, latched from the most recent
    /// SET_BYTE_ORDER control frame the server sent. pvxs latches
    /// `sendBE = header[2] & pva_flags::MSB` on every received SetEndian
    /// (conn.cpp:169-188) and reads it at each send, so a server that
    /// re-negotiates the order mid-connection is honoured on the next
    /// outbound frame. `true` = Big. Written only by the reader task
    /// (single owner, on SET_BYTE_ORDER arrival); read by every op
    /// builder via [`ServerConn::byte_order`] and by the heartbeat task.
    out_order: Arc<AtomicBool>,
    transport: Transport,
    reactor: epics_base_rs::runtime::task::Reactor,
    /// The routing state the reader shares, and its teardown.
    circuit: Arc<Circuit>,
    last_rx_nanos: Arc<AtomicU64>,
    /// What `last_rx_nanos` and the heartbeat read time from.
    liveness_clock: LivenessClock,
    /// total bytes read off / written to this connection's
    /// socket, for `PvaClient::report`. Shared with the reader and the
    /// [`Outbox`].
    bytes_rx: Arc<AtomicU64>,
    bytes_tx: Arc<AtomicU64>,
    /// Where [`Self::claim_ioid`] tries next, from pvxs's base
    /// (`clientimpl.h:106`).
    next_ioid: AtomicU32,
}

/// A channel's byte counters and PV name: pvxs `Channel::statTx` /
/// `statRx` + `Channel::name`, which `Context::report` copies into each
/// `Report::Channel` (src/client.cpp:495-496). The [`Channel`] owns it and
/// a [`ServerConn`] holds it only while the channel is on its SID, so the
/// counts outlive a reconnect as pvxs's `Channel` members do.
///
/// [`Channel`]: super::channel::Channel
#[derive(Debug)]
pub(crate) struct ChanStat {
    name: String,
    rx: AtomicU64,
    tx: AtomicU64,
}

impl ChanStat {
    pub(crate) fn new(name: &str) -> Arc<Self> {
        Arc::new(Self {
            name: name.to_owned(),
            rx: AtomicU64::new(0),
            tx: AtomicU64::new(0),
        })
    }

    pub(crate) fn count_tx(&self, len: u64) {
        self.tx.fetch_add(len, Ordering::Relaxed);
    }

    #[cfg(test)]
    pub(super) fn tx(&self) -> u64 {
        self.tx.load(Ordering::Relaxed)
    }

    pub(crate) fn count_rx(&self, len: u64) {
        self.rx.fetch_add(len, Ordering::Relaxed);
    }
}

/// Type-erased read half. We accept a plain TCP read half, a TLS read half, or
/// a blocking pump's adapter through the same code path.
pub(crate) type DynRead = Box<dyn tokio::io::AsyncRead + Unpin + Send>;
/// Type-erased write half.
pub(crate) type DynWrite = Box<dyn crate::frame_tx::CircuitWrite>;

/// A writer that counts the bytes it gets onto the wire, for
/// [`within_progress`].
pub(super) struct Progress<W> {
    inner: W,
    written: Arc<AtomicU64>,
}

impl<W> Progress<W> {
    /// `inner`, and the count its writes advance.
    pub(super) fn new(inner: W) -> (Self, Arc<AtomicU64>) {
        let written = Arc::new(AtomicU64::new(0));
        (
            Self {
                inner,
                written: written.clone(),
            },
            written,
        )
    }

    fn count(
        &self,
        res: std::task::Poll<std::io::Result<usize>>,
    ) -> std::task::Poll<std::io::Result<usize>> {
        if let std::task::Poll::Ready(Ok(n)) = res {
            self.written.fetch_add(n as u64, Ordering::Relaxed);
        }
        res
    }
}

impl CircuitWrite for Progress<DynWrite> {
    fn writer_owns_stall(&self) -> bool {
        self.inner.writer_owns_stall()
    }

    fn try_write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        let n = self.inner.try_write(buf)?;
        self.written.fetch_add(n as u64, Ordering::Relaxed);
        Ok(n)
    }

    fn try_write_vectored(&mut self, bufs: &[std::io::IoSlice<'_>]) -> std::io::Result<usize> {
        let n = self.inner.try_write_vectored(bufs)?;
        self.written.fetch_add(n as u64, Ordering::Relaxed);
        Ok(n)
    }
}

impl<W: tokio::io::AsyncWrite + Unpin> tokio::io::AsyncWrite for Progress<W> {
    fn poll_write(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
        buf: &[u8],
    ) -> std::task::Poll<std::io::Result<usize>> {
        let res = std::pin::Pin::new(&mut self.inner).poll_write(cx, buf);
        self.count(res)
    }

    fn poll_write_vectored(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
        bufs: &[std::io::IoSlice<'_>],
    ) -> std::task::Poll<std::io::Result<usize>> {
        let res = std::pin::Pin::new(&mut self.inner).poll_write_vectored(cx, bufs);
        self.count(res)
    }

    fn is_write_vectored(&self) -> bool {
        self.inner.is_write_vectored()
    }

    fn poll_flush(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        std::pin::Pin::new(&mut self.inner).poll_flush(cx)
    }

    fn poll_shutdown(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        std::pin::Pin::new(&mut self.inner).poll_shutdown(cx)
    }
}

/// A circuit's write side: what its tasks write through, and the count of
/// bytes the socket took, which [`within_progress`] watches. Counted at the
/// socket, as pvxs times the socket's bufferevent (clientconn.cpp:71-72):
/// TLS takes plaintext and sends ciphertext out of step with it.
pub(super) struct WriteSide {
    pub(super) writer: Box<dyn CircuitWrite>,
    pub(super) written: Arc<AtomicU64>,
    /// False when a pump below the writer owns the stall.
    pub(super) owns_stall: bool,
}

impl WriteSide {
    /// A plain circuit's: the transport's write half, counted.
    pub(super) fn plain(transport: DynWrite) -> Self {
        let owns_stall = transport.writer_owns_stall();
        let (counted, written) = Progress::new(transport);
        Self {
            writer: Box::new(counted),
            written,
            owns_stall,
        }
    }
}

/// A circuit's send side, which every sender writes through: frames reach the
/// wire in the order [`Outgoing::append`] takes them, and none once the
/// circuit is closed. A sender that finds the write half here writes the
/// socket itself, so a send wakes no other thread, as none wakes in pvxs,
/// whose ops and socket share one loop (`ConnBase::enqueueTxBody`,
/// `conn.cpp:89-101`).
///
/// Whoever writes has taken the [`Half`] out and holds no lock. A frame
/// appended meanwhile is left to them: the half comes back only under the
/// lock that appends, and only if there is nothing to take.
pub(super) struct Outbox {
    state: Mutex<Outgoing>,
    /// Whether the circuit is up, and whether a frame is taken: one bit, so
    /// no sender is refused on a circuit that still reads as alive. Cleared
    /// only by [`Self::shut`], under `state`.
    open: Arc<AtomicBool>,
    /// Ends the circuit's tasks; cancelled only by [`Self::shut`].
    ended: CancellationToken,
    /// Wakes the writer task for a half left [`Place::Task`].
    kick: tokio::sync::Notify,
    bytes_tx: Arc<AtomicU64>,
}

struct Outgoing {
    half: Place,
    /// Appended, and not yet taken by who writes.
    waiting: VecDeque<Vec<u8>>,
    /// How many frames were taken before those.
    taken: u64,
    /// The [`Held`] that stand: nobody takes what waits.
    held: usize,
}

/// Where the write half is.
enum Place {
    /// Here, and nobody writes.
    Idle(Half),
    /// The writer task's, which waits for the socket or is woken for it.
    Task(Half),
    /// With who writes, or gone with the circuit.
    Out,
}

/// The write half, and the frames taken to be written with it.
struct Half {
    writer: Box<dyn CircuitWrite>,
    /// The first from byte `head`.
    frames: VecDeque<Vec<u8>>,
    head: usize,
    /// How many frames were written before those.
    written: u64,
}

impl Half {
    /// Writes what the socket takes at once of `frames`.
    fn try_write(&mut self, bytes_tx: &AtomicU64) -> std::io::Result<()> {
        let n = match &self.frames {
            one if one.len() == 1 => self.writer.try_write(&one[0][self.head..])?,
            all => (self.writer).try_write_vectored(&front_slices(all, self.head))?,
        };
        if n == 0 {
            return Err(std::io::ErrorKind::WouldBlock.into());
        }
        self.advance(n, bytes_tx);
        Ok(())
    }

    /// Writes some of `frames`, or, with none left, flushes.
    fn poll_write(
        &mut self,
        cx: &mut std::task::Context<'_>,
        bytes_tx: &AtomicU64,
    ) -> std::task::Poll<std::io::Result<()>> {
        let writer = std::pin::Pin::new(&mut *self.writer);
        if self.frames.is_empty() {
            return writer.poll_flush(cx);
        }
        let slices = front_slices(&self.frames, self.head);
        let n = std::task::ready!(writer.poll_write_vectored(cx, &slices))?;
        if n == 0 {
            return std::task::Poll::Ready(Err(std::io::ErrorKind::WriteZero.into()));
        }
        self.advance(n, bytes_tx);
        std::task::Poll::Ready(Ok(()))
    }

    /// Takes the next `n` bytes, which are written, off `frames`.
    fn advance(&mut self, mut n: usize, bytes_tx: &AtomicU64) {
        bytes_tx.fetch_add(n as u64, Ordering::Relaxed);
        while let Some(front) = self.frames.front() {
            let left = front.len() - self.head;
            if n < left {
                self.head += n;
                return;
            }
            n -= left;
            self.head = 0;
            self.frames.pop_front();
            self.written += 1;
        }
    }

    /// Whether any byte of the frame `number` is written.
    fn wrote_of(&self, number: u64) -> bool {
        self.written + u64::from(self.head > 0) > number
    }
}

impl Outgoing {
    /// Appends `frame`, and gives its number among all of the circuit.
    fn append(&mut self, frame: Vec<u8>) -> u64 {
        let number = self.taken + self.waiting.len() as u64;
        self.waiting.push_back(frame);
        number
    }

    /// The half, if it lies here for a sender, or for the writer task.
    fn take_half(&mut self, for_task: bool) -> Option<Half> {
        match std::mem::replace(&mut self.half, Place::Out) {
            Place::Idle(half) if !for_task => Some(half),
            Place::Task(half) if for_task => Some(half),
            other => {
                self.half = other;
                None
            }
        }
    }

    /// Moves what waits to `half`: whether that has anything to write.
    fn take_waiting(&mut self, half: &mut Half) -> bool {
        if self.held == 0 {
            self.taken += self.waiting.len() as u64;
            if half.frames.is_empty() {
                std::mem::swap(&mut half.frames, &mut self.waiting);
            } else {
                half.frames.append(&mut self.waiting);
            }
        }
        !half.frames.is_empty()
    }
}

/// At most this many frames go into one vectored write.
const DRAIN_SLICES: usize = 64;

/// At most this many writes a sender makes in a row, what others left it
/// included: then the writer task goes on.
const SENDER_WRITES: usize = 16;

/// The first of `frames`, from byte `head`, for one vectored write.
fn front_slices(frames: &VecDeque<Vec<u8>>, head: usize) -> Vec<std::io::IoSlice<'_>> {
    let slices = frames.iter().take(DRAIN_SLICES).enumerate();
    slices
        .map(|(i, f)| std::io::IoSlice::new(if i == 0 { &f[head..] } else { f }))
        .collect()
}

impl Outbox {
    fn new(writer: Box<dyn CircuitWrite>, bytes_tx: Arc<AtomicU64>) -> Self {
        Self {
            state: Mutex::new(Outgoing {
                half: Place::Idle(Half {
                    writer,
                    frames: VecDeque::new(),
                    head: 0,
                    written: 0,
                }),
                waiting: VecDeque::new(),
                taken: 0,
                held: 0,
            }),
            open: Arc::new(AtomicBool::new(true)),
            ended: CancellationToken::new(),
            kick: tokio::sync::Notify::new(),
            bytes_tx,
        }
    }

    fn is_open(&self) -> bool {
        self.open.load(Ordering::SeqCst)
    }

    /// Gives `frame` its place behind every frame sent before it. None if the
    /// circuit is closed.
    fn append(&self, frame: Vec<u8>) -> Option<Appended<'_>> {
        let mut out = self.state.lock();
        if !self.is_open() {
            return None;
        }
        let number = out.append(frame);
        Some(Appended {
            outbox: self,
            out,
            number,
        })
    }

    /// Writes what waits, unless somebody writes already or a read holds it.
    /// False if the frame `number` was dropped with nothing of it on the wire;
    /// true of one left to who writes, whatever becomes of their write.
    fn write_out<'a>(&'a self, mut out: MutexGuard<'a, Outgoing>, number: u64) -> bool {
        if !self.is_open() {
            return out.taken > number;
        }
        if out.held > 0 || out.waiting.is_empty() {
            return true;
        }
        let Some(half) = out.take_half(false) else {
            return true;
        };
        let mut writing = Writing::new(self, half);
        for _ in 0..SENDER_WRITES {
            if !out.take_waiting(writing.half()) {
                break;
            }
            drop(out);
            let wrote = writing.half().try_write(&self.bytes_tx);
            let full = match wrote {
                Ok(()) => false,
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => true,
                Err(_) => return writing.half().wrote_of(number),
            };
            out = self.state.lock();
            if !self.is_open() {
                drop(out);
                return writing.half().wrote_of(number);
            }
            if full {
                break;
            }
        }
        if out.take_waiting(writing.half()) {
            writing.put_back(out, Place::Task);
            self.kick.notify_one();
        } else {
            writing.put_back(out, Place::Idle);
        }
        true
    }

    /// Holds every frame sent until [`Held::release`], so what routing one
    /// read sends goes out once the read is routed or, should routing it end
    /// the circuit, never: pvxs's output waits in the bufferevent while
    /// `bevRead` routes, and goes with it (clientconn.cpp:183-184).
    fn hold(&self) -> Held<'_> {
        self.state.lock().held += 1;
        Held(self)
    }

    /// For frames that go out as the guard drops.
    fn gather(&self) -> Gathered<'_> {
        Gathered {
            outbox: self,
            first: Cell::new(None),
        }
    }

    /// Writes what waits, then flushes: ready once nothing waits, or with
    /// the error that ends the circuit.
    fn poll_drain(&self, cx: &mut std::task::Context<'_>) -> std::task::Poll<std::io::Result<()>> {
        use std::task::Poll;
        let mut out = self.state.lock();
        if !self.is_open() {
            return Poll::Ready(Err(std::io::ErrorKind::BrokenPipe.into()));
        }
        let Some(half) = out.take_half(true) else {
            return Poll::Ready(Ok(()));
        };
        let mut writing = Writing::new(self, half);
        loop {
            let flushes = !out.take_waiting(writing.half());
            drop(out);
            let wrote = writing.half().poll_write(cx, &self.bytes_tx)?;
            out = self.state.lock();
            if !self.is_open() {
                drop(out);
                return Poll::Ready(Err(std::io::ErrorKind::BrokenPipe.into()));
            }
            if wrote.is_pending() {
                writing.put_back(out, Place::Task);
                return Poll::Pending;
            }
            if flushes && !out.take_waiting(writing.half()) {
                writing.put_back(out, Place::Idle);
                return Poll::Ready(Ok(()));
            }
        }
    }

    /// Ends the circuit: what waits is dropped, nothing more goes out but
    /// what a write under way has in hand, and its tasks end.
    fn close(&self) {
        self.shut(self.state.lock());
    }

    /// [`Self::close`], handing over the write half, whose drop shuts the
    /// socket. None if somebody writes, who drops it then.
    fn retire(&self) -> Option<Half> {
        let mut out = self.state.lock();
        let half = std::mem::replace(&mut out.half, Place::Out);
        self.shut(out);
        match half {
            Place::Idle(half) | Place::Task(half) => Some(half),
            Place::Out => None,
        }
    }

    /// The one way a circuit goes down. What its channels and ops hold on it
    /// ends with its reader, in [`Circuit::end`], which a sender cannot run:
    /// it may be the reader, routing.
    fn shut(&self, mut out: MutexGuard<'_, Outgoing>) {
        out.waiting.clear();
        self.open.store(false, Ordering::SeqCst);
        drop(out);
        self.ended.cancel();
    }
}

/// The right to write: the [`Half`], out of its [`Outbox`]. Dropped before it
/// is put back, by a failed write, a closed circuit or a panic, it closes the
/// circuit and shuts the socket.
struct Writing<'a> {
    outbox: &'a Outbox,
    half: Option<Half>,
}

impl<'a> Writing<'a> {
    fn new(outbox: &'a Outbox, half: Half) -> Self {
        Self {
            outbox,
            half: Some(half),
        }
    }

    fn half(&mut self) -> &mut Half {
        self.half.as_mut().expect("it goes only with the guard")
    }

    /// Ends the writing: at [`Place::Idle`] only with nothing left to take.
    fn put_back(mut self, mut out: MutexGuard<'_, Outgoing>, at: fn(Half) -> Place) {
        if let Some(half) = self.half.take() {
            out.half = at(half);
        }
    }
}

impl Drop for Writing<'_> {
    fn drop(&mut self) {
        if let Some(half) = self.half.take() {
            self.outbox.close();
            drop(half);
        }
    }
}

/// An [`Outbox::hold`]. Dropped without its release it closes the circuit, so
/// no way out of the routing leaves one that sends nothing.
#[must_use = "held frames go out only on release"]
struct Held<'a>(&'a Outbox);

impl Held<'_> {
    fn release(self) {
        let mut out = self.0.state.lock();
        out.held -= 1;
        self.0.write_out(out, 0);
        std::mem::forget(self);
    }
}

impl Drop for Held<'_> {
    fn drop(&mut self) {
        self.0.close();
    }
}

/// What sends frames on a circuit: its [`Outbox`] at once, a [`Gathered`]
/// later.
trait Sends {
    /// Sends `frame` behind every frame sent before it. False if nothing of
    /// it went out, or will: the circuit is closed, or closed over it.
    fn send(&self, frame: Vec<u8>) -> bool;
}

impl Sends for Outbox {
    /// Written here if nobody writes.
    fn send(&self, frame: Vec<u8>) -> bool {
        self.append(frame).is_some_and(Appended::write)
    }
}

/// An [`Outbox::append`]: the frame has its place in the order, and nobody
/// appends or writes until [`Self::write`].
#[must_use = "the frame goes out on write"]
pub(super) struct Appended<'a> {
    outbox: &'a Outbox,
    out: MutexGuard<'a, Outgoing>,
    number: u64,
}

impl Appended<'_> {
    fn write(self) -> bool {
        self.outbox.write_out(self.out, self.number)
    }
}

impl Queued for Appended<'_> {
    fn finish(self) -> PvaResult<()> {
        unless_refused(self.write())
    }
}

/// An [`Outbox::gather`]: what is sent through it has its place in the order
/// at once and goes out as it drops, by whatever way out, or with a frame
/// another sends before.
#[must_use = "the frames go out as it drops"]
struct Gathered<'a> {
    outbox: &'a Outbox,
    /// The number of the first frame sent since the last [`Self::write`].
    first: Cell<Option<u64>>,
}

impl Sends for Gathered<'_> {
    fn send(&self, frame: Vec<u8>) -> bool {
        let Some(Appended { number, .. }) = self.outbox.append(frame) else {
            return false;
        };
        self.first.set(self.first.get().or(Some(number)));
        true
    }
}

impl Gathered<'_> {
    /// Writes what was sent, and answers for its first frame as
    /// [`Outbox::write_out`] does.
    fn write(&self) -> bool {
        (self.first.take())
            .is_none_or(|first| self.outbox.write_out(self.outbox.state.lock(), first))
    }
}

impl Drop for Gathered<'_> {
    fn drop(&mut self) {
        self.write();
    }
}

/// The writer task's hold on its circuit: however the task ends, its write
/// half is retired and dropped there, and the circuit ends.
struct WriterEnd(Arc<Outbox>);

impl Drop for WriterEnd {
    fn drop(&mut self) {
        drop(self.0.retire());
    }
}

/// A reader that stamps `last_rx` with `clock`'s time on every read that
/// brings bytes.
struct Arrivals<R> {
    inner: R,
    clock: LivenessClock,
    last_rx: Arc<AtomicU64>,
}

impl<R: tokio::io::AsyncRead + Unpin> tokio::io::AsyncRead for Arrivals<R> {
    fn poll_read(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
        buf: &mut tokio::io::ReadBuf<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        let before = buf.filled().len();
        let res = std::pin::Pin::new(&mut self.inner).poll_read(cx, buf);
        if buf.filled().len() > before {
            self.last_rx.store(self.clock.now_nanos(), Ordering::SeqCst);
        }
        res
    }
}

/// A circuit's read side: what its reader reads, and the time of the last
/// byte the socket gave, on `clock`, which every read deadline runs from.
/// Stamped at the socket, as pvxs times the socket's bufferevent
/// (clientconn.cpp:71-72): beneath TLS, a record still arriving yields no
/// plaintext.
pub(super) struct ReadSide {
    pub(super) reader: DynRead,
    pub(super) last_rx: Arc<AtomicU64>,
    pub(super) clock: LivenessClock,
}

impl ReadSide {
    /// A plain circuit's: the transport's read half, stamped.
    pub(super) fn plain(transport: DynRead, clock: &LivenessClock) -> Self {
        let last_rx = Arc::new(AtomicU64::new(clock.now_nanos()));
        Self {
            reader: Box::new(Arrivals {
                inner: transport,
                clock: clock.clone(),
                last_rx: last_rx.clone(),
            }),
            last_rx,
            clock: clock.clone(),
        }
    }
}

/// Ready once `tcp_timeout` passes with no byte in: pvxs's bufferevent read
/// timeout, which every byte the socket gives restarts.
async fn read_idle(clock: &LivenessClock, last_rx: &AtomicU64, tcp_timeout: Duration) {
    let tcp_nanos = crate::liveness_clock::nanos(tcp_timeout);
    loop {
        let due = last_rx.load(Ordering::SeqCst).saturating_add(tcp_nanos);
        if clock.now_nanos() >= due {
            return;
        }
        clock.sleep_until(due).await;
    }
}

/// What a circuit runs over. A TLS server's identity comes from its verified
/// chain, and is `None` when the certificate names no account.
pub(super) enum Transport {
    Plain,
    #[cfg(feature = "tls")]
    Tls(Option<crate::auth::X509Credentials>),
}

/// A dialed circuit before its handshake.
pub(super) struct Dialed {
    pub(super) read: ReadSide,
    pub(super) write: WriteSide,
    transport: Transport,
}

impl Dialed {
    /// A plain circuit's.
    fn plain(reader: DynRead, writer: DynWrite, clock: &LivenessClock) -> Self {
        Self {
            read: ReadSide::plain(reader, clock),
            write: WriteSide::plain(writer),
            transport: Transport::Plain,
        }
    }
}

/// A write that let `tcp_timeout` pass without moving a byte.
#[derive(Debug)]
pub(super) struct Stalled;

/// `io`, failed once `stall_after` passes in which `written` does not move:
/// pvxs's bufferevent write timeout, which runs only while output is pending
/// and restarts on every byte that leaves (clientconn.cpp:71-72). A write that
/// completes on its first poll arms no timer, and with no `stall_after` (a
/// pump below owns the stall) none is armed at all.
pub(super) async fn within_progress<F: std::future::Future>(
    clock: &LivenessClock,
    written: &AtomicU64,
    stall_after: Option<Duration>,
    io: F,
) -> Result<F::Output, Stalled> {
    let Some(tcp_timeout) = stall_after else {
        return Ok(io.await);
    };
    let mut io = std::pin::pin!(io);
    let mut stall = std::pin::pin!(clock.sleep(tcp_timeout));
    let mut seen = written.load(Ordering::Relaxed);
    std::future::poll_fn(|cx| {
        if let std::task::Poll::Ready(out) = io.as_mut().poll(cx) {
            return std::task::Poll::Ready(Ok(out));
        }
        let now = written.load(Ordering::Relaxed);
        if now != seen {
            seen = now;
            stall.set(clock.sleep(tcp_timeout));
        }
        stall.as_mut().poll(cx).map(|()| Err(Stalled))
    })
    .await
}

/// pvxs's log line for a bufferevent timeout, read or write (`conn.cpp:137-139`).
fn log_timeout(peer: SocketAddr) {
    crate::pvxs_log::log(
        crate::pvxs_log::TCP_IO,
        crate::pvxs_log::Level::Warn,
        format_args!("connection to Server {peer} timeout"),
    );
}

/// The EPICS priority of the threads a client does its work on: circuit pumps,
/// dials, the task and callback threads, the search sockets.
///
/// pvxs does all of it on the context's one worker, `PVXCTCP` at
/// `epicsThreadPriorityCAServerLow` (`client.cpp:1386`); `CAServerLow-2` is the
/// server acceptor's (`PVXTCP`, `server.cpp:388`). Splitting how the work is
/// scheduled internally must not change how it is scheduled relative to
/// everything else, so each of these threads takes the worker's band.
///
/// Passed to `drive_socket_blocking` for **both** pumps. That primitive takes a
/// reader and a writer band separately because libca derives two for a CA
/// circuit (`tcpiiu.cpp:677-682`); pvxs derives one, and passing it twice is
/// how this side states that its two pumps are one band by intent rather than
/// by an API that could not express the difference.
pub(super) const PVA_CLIENT_PRIORITY: epics_base_rs::runtime::task::ThreadPriority =
    epics_base_rs::runtime::task::ThreadPriority::CaServerLow;

/// Every TCP dial this client makes where there is no readiness poller, on a
/// bounded set of permanent threads.
///
/// One pool for the process rather than one per `PvaClient`: `pvalink` builds a
/// client per link (`pvalink/registry.rs` keys on the link, not the IOC), so a
/// per-client pool would multiply the bound by the link count — the count this
/// exists to bound. The pool is per *role* instead, which is what the band
/// requires: workers enter `PVA_CLIENT_PRIORITY`, the band of the pumps they
/// precede, and the CA client's dials cannot share threads with them.
///
/// `"PVAC-dial"` and not `"PVAC-connect {target}"`: a reused worker cannot be
/// named for one target. A thread dump therefore says *how many* dials are
/// stuck but not *which server* is not answering — the trade for
/// bounding the count. The target remains in the caller's own error and in the
/// `debug!` the connection path emits.
#[cfg(not(unix))]
static PVA_DIAL_POOL: epics_base_rs::runtime::blocking_io::DialPool =
    epics_base_rs::runtime::blocking_io::DialPool::new("PVAC-dial", PVA_CLIENT_PRIORITY);

/// The pumps for every PVA circuit, borrowed from a set of permanent threads, so
/// a client that redials the same server reuses its two pump threads rather
/// than leaking 2 × 176 B per reconnect on RTEMS. pvxs runs one reactor band
/// for both directions, so both roles take `PVA_CLIENT_PRIORITY`; per band, so
/// it is a separate pool from the CA client's.
///
/// No count bound: pvxs has none, a client holds a circuit per distinct
/// server, and the process's thread-memory reservation and its descriptors
/// are the resources a circuit actually spends.
static PVA_CIRCUIT_POOL: std::sync::LazyLock<epics_base_rs::runtime::worker_pool::WorkerPool<2>> =
    std::sync::LazyLock::new(|| {
        epics_base_rs::runtime::worker_pool::WorkerPool::new(
            "PVAC",
            epics_base_rs::runtime::blocking_io::circuit_roster(
                PVA_CLIENT_PRIORITY,
                PVA_CLIENT_PRIORITY,
            ),
            usize::MAX,
        )
    });

/// The readiness poller every client's sockets park on, one thread for the
/// process. It only wakes the task that owns a ready socket, and that task
/// runs on its client's own thread, so the socket work stays there as pvxs
/// keeps it on the context's worker (`client.cpp:1386`). The blocking pump
/// transport connects on it too, on every unix build.
///
/// One that stops is replaced, at most once per restart pause. Its sockets
/// are not moved to the next: a circuit on it fails and dials again, and the
/// search engine binds its UDP sockets again.
#[cfg(unix)]
pub(super) async fn client_poller()
-> std::io::Result<Arc<epics_base_rs::runtime::readiness::Poller>> {
    static POLLER: epics_base_rs::runtime::readiness::PollerSlot =
        epics_base_rs::runtime::readiness::PollerSlot::new("PVACPOLL", PVA_CLIENT_PRIORITY);
    POLLER.get().await
}

/// BRING-UP PROBE: dial attempts since boot on the poller or the dial pool,
/// the transports a probe image runs. `ns_task`'s own per-attempt diagnostic
/// is a `debug!`, which the target's console subscriber (INFO) drops.
#[cfg(feature = "bringup-probes")]
static PVA_DIAL_ATTEMPTS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

/// BRING-UP PROBE: the client's dial attempts since boot, for
/// `realtime-pva-ioc`'s console reporter. A default image compiles neither
/// the counter nor this accessor.
#[cfg(feature = "bringup-probes")]
pub fn dial_attempts() -> usize {
    PVA_DIAL_ATTEMPTS.load(std::sync::atomic::Ordering::Relaxed)
}

/// pvxs's non-blocking connect on its loop under `tcpTimeout`
/// (clientconn.cpp:71-74), on [`client_poller`]: no thread waits on it, so a
/// host that never answers holds nothing another dial needs, and the
/// timeout's drop of the connect closes it.
#[cfg(unix)]
async fn connect_on_poller(
    target: SocketAddr,
    tcp_timeout: Duration,
) -> PvaResult<epics_base_rs::runtime::readiness::ReadyStream> {
    #[cfg(feature = "bringup-probes")]
    PVA_DIAL_ATTEMPTS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    // Before the connect's bound, not under it: a poller's restart pause is
    // this process's, and a long one must not end as the server's timeout.
    let poller = client_poller().await.map_err(|e| cannot_dial(target, e))?;
    match timeout(tcp_timeout, poller.connect(target)).await {
        Err(_) => Err(PvaError::Timeout),
        Ok(Err(e)) => Err(dial_failed(target, e)),
        Ok(Ok(stream)) => Ok(stream),
    }
}

/// A connect that did not connect, as the error the channel paces its next
/// try by: this process's own failure is never the server's.
fn dial_failed(
    target: SocketAddr,
    failed: epics_base_rs::runtime::socket::ConnectError,
) -> PvaError {
    use epics_base_rs::runtime::socket::ConnectError;
    match failed {
        ConnectError::Local(e) => cannot_dial(target, e),
        ConnectError::Remote(e) if e.kind() == std::io::ErrorKind::TimedOut => PvaError::Timeout,
        ConnectError::Remote(e) => PvaError::Io(e),
    }
}

/// A dial this process could not make: no socket, poller or thread for it.
fn cannot_dial(target: SocketAddr, why: impl std::fmt::Display) -> PvaError {
    PvaError::ResourceExhausted(format!("cannot dial {target}: {why}"))
}

/// The blocking pump transport's connect, for [`dial_blocking`]:
/// [`connect_on_poller`], then the socket detached for the pumps.
///
/// Compiled on every target, not only the ones that select it:
/// [`ServerConn::connect_blocking`] is public, and a host test that wants both
/// transports in one binary needs this to exist unconditionally. Nothing here
/// names `tokio::net`, so it costs the target nothing to keep it always-on.
#[cfg(unix)]
async fn dial_stream(target: SocketAddr, tcp_timeout: Duration) -> PvaResult<std::net::TcpStream> {
    let stream = connect_on_poller(target, tcp_timeout).await?;
    stream.detach().await.map_err(|e| cannot_dial(target, e))
}

/// The blocking pump transport's connect where there is no readiness poller:
/// a blocking `connect` on a [`PVA_DIAL_POOL`] worker, so the caller's
/// executor worker is not held for the OS ladder. `tcp_timeout` (pvxs's write
/// timeout on its connect, clientconn.cpp:71-74) fails the dial at its bound
/// while the worker stays in the connect until the OS gives up, so
/// `MAX_DIAL_WORKERS` unanswered hosts queue every other dial behind them.
#[cfg(not(unix))]
async fn dial_stream(target: SocketAddr, tcp_timeout: Duration) -> PvaResult<std::net::TcpStream> {
    #[cfg(feature = "bringup-probes")]
    PVA_DIAL_ATTEMPTS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let dialed_rx = PVA_DIAL_POOL
        .dial(target)
        .map_err(|e| cannot_dial(target, e))?;
    let stream = match timeout(tcp_timeout, dialed_rx).await {
        // The dial fails now; the worker finishes under the OS connect ladder
        // and closes whatever it opens.
        Err(_) => return Err(PvaError::Timeout),
        Ok(Ok(Ok(s))) => s,
        Ok(Ok(Err(e))) => return Err(dial_failed(target, e)),
        // The thread ended without sending: it panicked.
        Ok(Err(_)) => {
            return Err(cannot_dial(
                target,
                "the circuit dial thread ended without a result",
            ));
        }
    };
    Ok(stream)
}

/// The circuit's two halves on [`client_poller`]: no thread of its own, its
/// connect ([`connect_on_poller`]) and then its reader and writer tasks park
/// there.
#[cfg(all(exec_backend, unix))]
async fn dial_ready(target: SocketAddr, tcp_timeout: Duration) -> PvaResult<(DynRead, DynWrite)> {
    let stream = connect_on_poller(target, tcp_timeout).await?;
    stream.socket().set_nodelay(true).ok();
    let (reader, writer) = stream.split();
    Ok((Box::new(reader), Box::new(writer)))
}

/// How [`dial_blocking`]'s two pumps time a circuit.
fn circuit_pumps(tcp_timeout: Duration) -> epics_base_rs::runtime::blocking_io::PumpConfig {
    use epics_base_rs::runtime::blocking_io::{PumpConfig, SendStallOwner};

    // `read_timeout` keeps `PumpConfig`'s effectively-infinite default, and
    // that is load-bearing rather than a default taken for lack of a better
    // value. `reader_pump` ends the connection when its `SO_RCVTIMEO` expires,
    // so any finite value here is an idle-disconnect bound — and an idle PVA
    // circuit is *supposed* to be silent between echoes (15 s by default,
    // `heartbeat_interval`), with `tcp_timeout` (40 s) the only thing entitled
    // to call it dead. Handing the pump a per-operation deadline instead makes
    // every connection quieter than one operation self-destruct. What ends a
    // parked reader here is `ReaderPumpGuard`'s `shutdown`, driven by the
    // cancellation token the reader task's own deadline fires — the same
    // mechanism the server driver relies on for the same reason.
    PumpConfig {
        send_timeout: tcp_timeout,
        stall_owner: SendStallOwner::PumpSinceProgress,
        ..PumpConfig::default()
    }
}

/// The circuit's two halves on two blocking pump threads.
async fn dial_blocking(
    target: SocketAddr,
    tcp_timeout: Duration,
) -> PvaResult<(DynRead, DynWrite)> {
    let stream = dial_stream(target, tcp_timeout).await?;
    let (reader, writer) = epics_base_rs::runtime::blocking_io::drive_socket_blocking(
        &PVA_CIRCUIT_POOL,
        stream,
        &target.to_string(),
        &circuit_pumps(tcp_timeout),
    )
    .map_err(|e| cannot_dial(target, e))?;
    Ok((Box::new(reader), Box::new(writer)))
}

/// Dial `target` and return the connection's two byte halves.
///
/// **This is the client's one TCP dial.** Every circuit, a name server's and
/// one over TLS included, comes through it, so there is one place where "how
/// does this client get bytes onto a socket" is decided and one place a new
/// transport would have to be added.
///
/// Three implementations, selected at compile time and never at runtime:
///
/// * `tokio_backend` — `tokio::net::TcpStream`, split into its two owned
///   halves.
/// * `exec_backend` on unix — the two halves of a `readiness::ReadyStream`
///   on `client_poller`, as the reactor server's connections are, connected
///   on that poller too.
/// * `--cfg pva_blocking_client` on `tokio_backend`, or `exec_backend` off
///   unix — `runtime::blocking_io`'s two blocking pump threads over one
///   `Arc<TcpStream>`, connected on `client_poller` on unix and on a
///   `PVA_DIAL_POOL` worker off it. The cfg does not reach an `exec_backend`
///   build on unix.
///
/// The arm is chosen by the *backend*, not by the target. `exec_backend` is
/// `epics_embedded_target` (`target_os = "rtems"`) **or**
/// `EPICS_RS_BUILD_EXEC_BACKEND=thread` (`build.rs`), and what both share is
/// that a future started through `runtime::task::spawn` runs with no tokio
/// reactor entered — on RTEMS because there is none and `tokio::net` does
/// not compile for that triple, on a host exec-model build
/// because the future lands on a callback-pool worker the runtime was never
/// entered on. A `tokio::net::TcpStream::connect` there panics ("there is no
/// reactor running") even though the process has a runtime elsewhere.
///
/// The TLS path layers over these same halves, and each transport hands
/// `ServerConn::run_handshake_and_spawn` the same `DynRead`/`DynWrite`.
///
/// # The bound
///
/// `tcp_timeout` bounds the TCP connect on every transport, as pvxs's
/// bufferevent write timeout bounds its non-blocking connect
/// (clientconn.cpp:71-74). The blocking transport also gives it to its writer
/// pump as the time a write may go without moving a byte, as that same timeout
/// bounds a write (`SendStallOwner::PumpSinceProgress`).
pub(crate) async fn dial_pva(
    target: SocketAddr,
    tcp_timeout: Duration,
) -> PvaResult<(DynRead, DynWrite)> {
    #[cfg(not(any(exec_backend, pva_blocking_client)))]
    {
        let stream = timeout(
            tcp_timeout,
            epics_base_rs::runtime::socket::tcp_connect_tokio(target),
        )
        .await
        .map_err(|_| PvaError::Timeout)?
        .map_err(|e| dial_failed(target, e))?;
        stream.set_nodelay(true).ok();
        let (reader, writer) = stream.into_split();
        Ok((Box::new(reader), Box::new(writer)))
    }
    #[cfg(all(exec_backend, unix))]
    {
        dial_ready(target, tcp_timeout).await
    }
    #[cfg(all(any(exec_backend, pva_blocking_client), not(all(exec_backend, unix))))]
    {
        dial_blocking(target, tcp_timeout).await
    }
}

/// Dials `target` as `tls` says ([`super::transport::dial_with`]): over TLS to
/// a server whose certificate names its address, or in plaintext. A failed TLS
/// dial is the caller's error and is never tried again in plaintext.
pub(super) async fn dial_circuit(
    target: SocketAddr,
    tls: Option<&crate::auth::TlsClientConfig>,
    tcp_timeout: Duration,
    clock: &LivenessClock,
) -> PvaResult<Dialed> {
    match tls {
        None => {
            let (reader, writer) = dial_pva(target, tcp_timeout).await?;
            Ok(Dialed::plain(reader, writer, clock))
        }
        #[cfg(feature = "tls")]
        Some(tls) => dial_tls(target, &target.ip().to_string(), tls, tcp_timeout, clock).await,
        #[cfg(not(feature = "tls"))]
        Some(tls) => match *tls {},
    }
}

/// [`dial_pva`], then TLS over it to a server whose certificate names
/// `server_name`, as pvxs has one connect for both (clientconn.cpp:58-80).
#[cfg(feature = "tls")]
async fn dial_tls(
    target: SocketAddr,
    server_name: &str,
    tls: &crate::auth::TlsClientConfig,
    tcp_timeout: Duration,
    clock: &LivenessClock,
) -> PvaResult<Dialed> {
    let server_name = rustls::pki_types::ServerName::try_from(server_name.to_string())
        .map_err(|e| PvaError::Protocol(format!("invalid TLS server name: {e}")))?;
    let (reader, writer) = dial_pva(target, tcp_timeout).await?;
    tls_over(reader, writer, server_name, tls, tcp_timeout, clock).await
}

/// The TLS handshake over a dialed transport, returning the circuit's sides
/// above TLS, each counted or stamped beneath it, and the server's identity
/// from the verified chain (pvxs `Connected::cred`, which `pvxinfo -v`
/// reports; rustls exposes it only on the unsplit stream). The handshake is
/// bounded as the circuit is, by `tcp_timeout` with no byte in.
#[cfg(feature = "tls")]
async fn tls_over(
    reader: DynRead,
    writer: DynWrite,
    server_name: rustls::pki_types::ServerName<'static>,
    tls: &crate::auth::TlsClientConfig,
    tcp_timeout: Duration,
    clock: &LivenessClock,
) -> PvaResult<Dialed> {
    let owns_stall = writer.writer_owns_stall();
    let (counted, written) = Progress::new(writer);
    let ReadSide {
        reader, last_rx, ..
    } = ReadSide::plain(reader, clock);
    let connector = tls.connector();
    let tls_stream = tokio::select! {
        biased;
        res = connector.connect(server_name, tokio::io::join(reader, counted)) => {
            res.map_err(PvaError::Io)?
        }
        () = read_idle(clock, &last_rx, tcp_timeout) => return Err(PvaError::Timeout),
    };
    let server_identity = tls_stream
        .get_ref()
        .1
        .peer_certificates()
        .and_then(|chain| tls.peer_credentials(chain));
    let (reader, writer) = tokio::io::split(tls_stream);
    Ok(Dialed {
        read: ReadSide {
            reader: Box::new(reader),
            last_rx,
            clock: clock.clone(),
        },
        write: WriteSide {
            writer: Box::new(writer),
            written,
            owns_stall,
        },
        transport: Transport::Tls(server_identity),
    })
}

impl ServerConn {
    /// The updates and replies of this circuit in the order they were read.
    #[cfg(test)]
    pub(crate) fn fence(&self) -> &Arc<DeliveryFence> {
        &self.circuit.fence
    }

    /// Open a plain TCP connection, run the handshake, and start
    /// background tasks.
    pub async fn connect(
        reactor: &epics_base_rs::runtime::task::Reactor,
        target: SocketAddr,
        user: &[u8],
        host: &[u8],
        conn: ConnConfig,
    ) -> PvaResult<Arc<Self>> {
        Self::connect_on(reactor, target, user, host, conn, LivenessClock::System).await
    }

    /// [`Self::connect`] with the heartbeat and `last_rx` on `liveness_clock`.
    async fn connect_on(
        reactor: &epics_base_rs::runtime::task::Reactor,
        target: SocketAddr,
        user: &[u8],
        host: &[u8],
        conn: ConnConfig,
        liveness_clock: LivenessClock,
    ) -> PvaResult<Arc<Self>> {
        let dialed = dial_circuit(target, None, conn.tcp_timeout, &liveness_clock).await?;
        let login = Arc::new(Login::own(user, host));
        Self::run_handshake_and_spawn(reactor, target, dialed, login, conn, Arc::default()).await
    }

    /// Opens the connection `tls` asks for, its order kept on `line`; see
    /// [`dial_circuit`].
    pub(super) async fn connect_with(
        reactor: &epics_base_rs::runtime::task::Reactor,
        target: SocketAddr,
        tls: Option<Arc<crate::auth::TlsClientConfig>>,
        login: Arc<Login>,
        conn: ConnConfig,
        line: Arc<Line>,
    ) -> PvaResult<Arc<Self>> {
        let clock = LivenessClock::System;
        let connected = async {
            let dialed = dial_circuit(target, tls.as_deref(), conn.tcp_timeout, &clock).await?;
            Self::run_handshake_and_spawn(reactor, target, dialed, login.clone(), conn, line).await
        };
        connected.await.map_err(|e| login.dial_error(e))
    }

    /// Open a plain TCP connection driven by **two blocking threads** instead of
    /// the tokio reactor, run the handshake, and start background tasks.
    ///
    /// The third constructor, beside [`connect`](Self::connect) and
    /// [`connect_tls`](Self::connect_tls), and the one an RTEMS target uses:
    /// there is no tokio reactor there, and `tokio::net` does not compile for
    /// the triple at all.
    ///
    /// It is *not* a second protocol. It hands
    /// `run_handshake_and_spawn` the same
    /// `DynRead`/`DynWrite` the other two do, built from
    /// `runtime::blocking_io`'s adapters, so the handshake, the reader task's
    /// frame loop, the writer task, the heartbeat and every operation state
    /// machine are the same code reached by the same path. The two pump threads
    /// are owned by the adapters, so they retire when the reader and writer
    /// tasks let go of them — the same lifecycle the hosted socket halves have.
    ///
    /// [`connect`](Self::connect) already selects this transport on an
    /// `exec_backend` build off unix, and on a `tokio_backend` build under
    /// `--cfg pva_blocking_client`; on unix, RTEMS included, an `exec_backend`
    /// build dials through the readiness poller whatever the cfg. This entry
    /// point exists for a caller that wants it explicitly, and for tests that
    /// want both transports in one binary.
    pub async fn connect_blocking(
        reactor: &epics_base_rs::runtime::task::Reactor,
        target: SocketAddr,
        user: &[u8],
        host: &[u8],
        conn: ConnConfig,
    ) -> PvaResult<Arc<Self>> {
        let (reader, writer) = dial_blocking(target, conn.tcp_timeout).await?;
        Self::run_handshake_and_spawn(
            reactor,
            target,
            Dialed::plain(reader, writer, &LivenessClock::System),
            Arc::new(Login::own(user, host)),
            conn,
            Arc::default(),
        )
        .await
    }

    /// Open a TLS-wrapped connection (`pvas://`).
    ///
    /// The only public constructor gated on the `tls` feature; the
    /// `TlsClientConfig` plumbing compiles either way (see [`crate::auth`]).
    #[cfg(feature = "tls")]
    pub async fn connect_tls(
        reactor: &epics_base_rs::runtime::task::Reactor,
        target: SocketAddr,
        server_name: &str,
        tls: Arc<crate::auth::TlsClientConfig>,
        user: &[u8],
        host: &[u8],
        conn: ConnConfig,
    ) -> PvaResult<Arc<Self>> {
        let clock = LivenessClock::System;
        let dialed = dial_tls(target, server_name, &tls, conn.tcp_timeout, &clock).await?;
        let login = Arc::new(Login::own(user, host));
        Self::run_handshake_and_spawn(reactor, target, dialed, login, conn, Arc::default()).await
    }

    /// Internal: takes already-split read/write halves, runs the handshake,
    /// then spawns the reader/writer/heartbeat tasks. Every constructor ends
    /// here.
    async fn run_handshake_and_spawn(
        reactor: &epics_base_rs::runtime::task::Reactor,
        target: SocketAddr,
        dialed: Dialed,
        login: Arc<Login>,
        conn: ConnConfig,
        line: Arc<Line>,
    ) -> PvaResult<Arc<Self>> {
        let ConnConfig {
            tcp_timeout,
            max_message_size,
        } = conn;
        let Dialed {
            read:
                ReadSide {
                    mut reader,
                    last_rx: last_rx_nanos,
                    clock: liveness_clock,
                },
            write,
            transport,
        } = dialed;
        // Step 1+2: read handshake frames until we get CONNECTION_VALIDATION.
        let mut rx = FrameRx::new(PeerRole::Client, max_message_size);
        let (byte_order, validation) = read_handshake_init(
            &mut reader,
            &mut rx,
            &liveness_clock,
            &last_rx_nanos,
            tcp_timeout,
        )
        .await?;

        // Step 3: send our CONNECTION_VALIDATION reply on the (still-not-spawned) writer.
        let WriteSide {
            writer: mut writer_owned,
            written,
            owns_stall,
        } = write;
        let stall_after = owns_stall.then_some(tcp_timeout);
        let reply = answer_connection_validation(target, &validation, byte_order, &login)?;
        // Flushed, as every write here is: a TLS stream may keep ciphertext
        // its write accepted the plaintext for until a flush sends it.
        within_progress(&liveness_clock, &written, stall_after, async {
            writer_owned.write_all(&reply).await?;
            writer_owned.flush().await
        })
        .await
        .map_err(|Stalled| PvaError::Timeout)?
        .map_err(PvaError::Io)?;

        // Step 4: wait for CONNECTION_VALIDATED.
        wait_for_validated(
            target,
            &mut reader,
            &mut rx,
            &liveness_clock,
            &last_rx_nanos,
            tcp_timeout,
        )
        .await?;

        // Spawn background tasks.
        // Outbound byte order as a shared, mutable per-connection cell,
        // seeded from the handshake SET_BYTE_ORDER. The reader task latches
        // a new value if the server sends another SET_BYTE_ORDER mid-stream
        // (pvxs conn.cpp:169-188 `sendBE`); op builders and the heartbeat
        // read it at each send. `true` = Big. Single writer (reader task),
        // many readers.
        let out_order = Arc::new(AtomicBool::new(byte_order.is_big()));
        let bytes_rx = Arc::new(AtomicU64::new(0));
        let bytes_tx = Arc::new(AtomicU64::new(0));
        let outbox = Arc::new(Outbox::new(writer_owned, bytes_tx.clone()));
        let by_ioid: Arc<IoidMap<IoidSlot>> = Arc::default();
        let by_cid: Arc<DashMap<u32, CidWaiter>> = Arc::new(DashMap::new());
        let by_sid_close: Arc<DashMap<u32, CloseEntry>> = Arc::new(DashMap::new());
        let ioid_to_sid: Arc<IoidBindings> = Arc::default();
        let ioid_to_cmd: Arc<IoidMap<u8>> = Arc::default();
        let op_introspection: Arc<IoidMap<crate::pvdata::FieldDesc>> = Arc::default();
        let chan_stats: Arc<DashMap<u32, Arc<ChanStat>>> = Arc::new(DashMap::new());
        let route_gate = Arc::new(Mutex::new(()));

        // Writer task. Teardown (`ended`) outranks queued frames and an
        // unfinished write: pvxs frees the bufferevent, output buffer and all,
        // and `BEV_OPT_CLOSE_ON_FREE` closes the socket (clientconn.cpp:64-65,
        // 183-184). Ending here drops the write half, which shuts the socket.
        let writer_end = WriterEnd(outbox.clone());
        let writer_clock = liveness_clock.clone();
        reactor.spawn(async move {
            let writer_end = writer_end;
            let outbox = &writer_end.0;
            loop {
                tokio::select! {
                    biased;
                    _ = outbox.ended.cancelled() => break,
                    () = outbox.kick.notified() => {}
                }
                let res = tokio::select! {
                    biased;
                    _ = outbox.ended.cancelled() => break,
                    res = within_progress(
                        &writer_clock,
                        &written,
                        stall_after,
                        std::future::poll_fn(|cx| outbox.poll_drain(cx)),
                    ) => res,
                };
                match res {
                    Ok(Ok(())) => {}
                    Ok(Err(_)) => break,
                    Err(Stalled) => {
                        log_timeout(target);
                        break;
                    }
                }
            }
        });

        // Reader task
        let shared = Arc::new(Circuit {
            outbox: outbox.clone(),
            route_gate,
            by_ioid,
            by_cid,
            by_sid_close,
            ioid_to_sid,
            ioid_to_cmd,
            op_introspection,
            chan_stats,
            retired: Mutex::default(),
            line,
            unreadable: OnceLock::new(),
            fence: DeliveryFence::new(),
        });
        let _ = shared.line.circuit.set(Arc::downgrade(&shared));
        let circuit = ReaderCircuit(Arc::clone(&shared));
        let last_rx_reader = last_rx_nanos.clone();
        let reader_clock = liveness_clock.clone();
        let bytes_rx_reader = bytes_rx.clone();
        let out_order_reader = out_order.clone();
        reactor.spawn(async move {
            // A body local, so the teardown runs wherever the body ends.
            let circuit = circuit;
            let mut rx = rx;
            // client-side segmented-message reassembly. Mirror
            // of the server-side state machine. pvxs
            // sends large monitor events (NTNDArray frames, multi-MiB
            // arrays, big NTTable INIT descriptors) as
            // SegFirst..SegMiddle*..SegLast sequences; without
            // reassembly the client decodes each segment as if it
            // were a fresh complete frame, the IOID-routed receiver
            // gets garbage, and the application surfaces a Decode
            // error (or worse — wrong shape silently parsed).
            let mut reassembly = crate::decode::SegmentAssembler::default();
            // Reader-task-owned type cache. Type-cache markers (0xFD
            // define / 0xFE reference) are resolved here, in strict wire
            // order, before frames are routed to per-op tasks — see
            // `flatten_type_cache_markers`. The per-op tasks then decode
            // self-contained frames, so a 0xFE reference can never be
            // decoded before the 0xFD define that fills its slot.
            let mut reader_type_cache = crate::pvdata::encode::TypeCache::without_ceiling();
            // One sleep, re-armed only when it expires, for where the last
            // byte has moved the deadline since, so a busy circuit arms no
            // timer per read.
            let mut idle =
                std::pin::pin!(read_idle(&reader_clock, &last_rx_reader, tcp_timeout));
            loop {
                // A teardown from another task outranks input already
                // waiting: pvxs routes nothing once `cleanup` has run.
                tokio::select! {
                    biased;
                    _ = circuit.outbox.ended.cancelled() => break,
                    res = rx.read_from(&mut reader) => match res {
                        Ok(None) => {
                            debug!("server closed");
                            break;
                        }
                        Ok(Some(n)) => {
                            // pvxs runs `cleanup` and `bevRead` on one loop
                            // thread: a read is routed before `close`
                            // returns or not at all.
                            let _routing = circuit.route_gate.lock();
                            if !circuit.outbox.is_open() {
                                break;
                            }
                            let held = circuit.outbox.hold();
                            // count bytes read off the socket.
                            bytes_rx_reader.fetch_add(n as u64, Ordering::Relaxed);
                            // split frame-parse result. `Ok(None)`
                            // keeps buffering for more bytes; `Ok(Some(..))`
                            // drains + dispatches; `Err(e)` closes the
                            // connection, as pvxs `conn.cpp:153-165`
                            // disconnects on the direction bit.
                            //
                            // Role-aware parse: a client's inbound frames
                            // must have the Server direction bit SET.
                            loop {
                                let frame = match rx.next_frame() {
                                    Ok(Some(frame)) => frame,
                                    Ok(None) => break, // need more bytes
                                    Err(e) => {
                                        warn!(
                                            error = %e,
                                            "PVA client reader: frame parse failed, closing"
                                        );
                                        return;
                                    }
                                };
                                if frame.header.flags.is_control() {
                                    handle_control_frame(&frame, &out_order_reader);
                                    continue;
                                }
                                let mut dispatch_frame =
                                    match reassembly.push(frame, max_message_size) {
                                        Ok(Some(whole)) => whole,
                                        Ok(None) => continue,
                                        Err(e) => {
                                            warn!(error = %e, "PVA client reader: closing");
                                            return;
                                        }
                                    };
                                // Flatten type-cache markers in wire
                                // order before routing, so per-op tasks
                                // never decode a 0xFE reference ahead of
                                // its 0xFD define (cross-op decode order
                                // is not guaranteed).
                                if let Some((ioid, desc)) =
                                    crate::client_native::decode::flatten_type_cache_markers(
                                        &mut dispatch_frame,
                                        &mut reader_type_cache,
                                        &circuit.op_introspection,
                                    )
                                {
                                    circuit.keep_introspection(ioid, desc);
                                }
                                let validation = handle_validation_frame(
                                    &dispatch_frame,
                                    target,
                                    if out_order_reader.load(Ordering::SeqCst) {
                                        ByteOrder::Big
                                    } else {
                                        ByteOrder::Little
                                    },
                                    &login,
                                );
                                match validation {
                                    None => {}
                                    Some(Ok(None)) => continue,
                                    Some(Ok(Some(reply))) => {
                                        let _ = circuit.outbox.send(reply);
                                        continue;
                                    }
                                    Some(Err(_)) => {
                                        return;
                                    }
                                }
                                let cmd = dispatch_frame.header.command;
                                if let Err(FrameFault(reason)) = route_frame(dispatch_frame, target, &circuit) {
                                    warn!(cmd, reason, "PVA client router: server sent an invalid frame, closing circuit");
                                    return;
                                }
                            }
                            circuit.fence.flush();
                            held.release();
                        }
                        Err(e @ PvaError::ResourceExhausted(_)) => {
                            warn!(error = %e, "PVA client reader: closing");
                            break;
                        }
                        Err(_) => break,
                    },
                    () = idle.as_mut() => {
                        log_timeout(target);
                        break;
                    }
                }
            }
        });

        // Heartbeat task
        let hb_clock = liveness_clock.clone();
        let circuit_hb = Arc::clone(&shared);
        let out_order_hb = out_order.clone();
        reactor.spawn(async move {
            // pvxs clientconn.cpp:163-165: echo interval = max(1, min(15, tcpTimeout * 3/8))
            let mut tick = hb_clock.interval(crate::config::env::echo_period(tcp_timeout));
            tick.tick().await; // skip first immediate tick
            loop {
                tokio::select! {
                    _ = circuit_hb.outbox.ended.cancelled() => break,
                    _ = tick.tick() => {
                        // Heartbeat probe = application CMD_ECHO with an
                        // empty payload, matching pvxs clientconn.cpp:494
                        // (`Header{CMD_ECHO, 0, 0}`); the server echoes it
                        // back (serverconn.cpp:166-178). A *control*
                        // EchoRequest, which pvxs drains unanswered
                        // (conn.cpp:180-194), would leave an idle link's
                        // `last_rx` stale. Any inbound frame — including
                        // the echo reply — moves the read deadline.
                        // Read the current outbound order — the server may
                        // have re-negotiated it via a mid-stream
                        // SET_BYTE_ORDER (pvxs conn.cpp:169-188).
                        let order_hb = if out_order_hb.load(Ordering::Relaxed) {
                            ByteOrder::Big
                        } else {
                            ByteOrder::Little
                        };
                        if !circuit_hb.send_echo(order_hb) {
                            break;
                        }
                    }
                }
            }
        });

        Ok(Arc::new(Self {
            addr: target,
            id: CircuitId::next(),
            out_order,
            transport,
            reactor: reactor.clone(),
            circuit: shared,
            last_rx_nanos,
            liveness_clock,
            bytes_rx,
            bytes_tx,
            next_ioid: AtomicU32::new(0x1000_2000),
        }))
    }

    pub fn id(&self) -> CircuitId {
        self.id
    }

    pub fn is_alive(&self) -> bool {
        self.circuit.outbox.is_open()
    }

    /// What its ops ask of its replies, for one that must neither keep the
    /// circuit open nor, dropping it, end it.
    pub(super) fn circuit(&self) -> &Arc<Circuit> {
        &self.circuit
    }

    /// What [`Self::is_alive`] reads, for a holder that must not keep the
    /// circuit open: the last owner's drop closes it.
    pub(crate) fn alive_flag(&self) -> Arc<AtomicBool> {
        self.circuit.outbox.open.clone()
    }

    /// Current negotiated outbound byte order. Latched from the server's
    /// most recent SET_BYTE_ORDER control frame (pvxs conn.cpp:169-188
    /// `sendBE`). Every op builder reads this per-send rather than caching
    /// a handshake-time value, so a mid-connection re-negotiation is
    /// honoured on the very next outbound frame.
    pub fn byte_order(&self) -> ByteOrder {
        if self.out_order.load(Ordering::Relaxed) {
            ByteOrder::Big
        } else {
            ByteOrder::Little
        }
    }

    /// snapshot `(bytes_rx, bytes_tx)` for this connection,
    /// optionally zeroing them after the read (pvxs `report(bool zero)`
    /// delta semantics).
    pub fn byte_counters(&self, zero: bool) -> (u64, u64) {
        if zero {
            // `swap(0)` reads the exact pre-reset count and clears it in
            // one atomic step. A `load` then `store(0)` would drop any
            // increment the reader/writer IO tasks `fetch_add` between
            // the read and the store — neither reported in this delta nor
            // carried into the next.
            (
                self.bytes_rx.swap(0, Ordering::Relaxed),
                self.bytes_tx.swap(0, Ordering::Relaxed),
            )
        } else {
            (
                self.bytes_rx.load(Ordering::Relaxed),
                self.bytes_tx.load(Ordering::Relaxed),
            )
        }
    }

    /// Per-channel `(name, sid, bytes_rx, bytes_tx)` snapshot for
    /// `PvaClient::report`. When `zero` is true each channel's counters are
    /// reset after the read, matching the connection-level
    /// [`Self::byte_counters`] delta semantics and pvxs
    /// `Context::report(zero)` (src/client.cpp:499).
    pub fn channel_reports(&self, zero: bool) -> Vec<(String, u32, u64, u64)> {
        self.circuit
            .chan_stats
            .iter()
            .map(|e| {
                let s = e.value();
                let (rx, tx) = if zero {
                    (
                        s.rx.swap(0, Ordering::Relaxed),
                        s.tx.swap(0, Ordering::Relaxed),
                    )
                } else {
                    (s.rx.load(Ordering::Relaxed), s.tx.load(Ordering::Relaxed))
                };
                (s.name.clone(), *e.key(), rx, tx)
            })
            .collect()
    }

    /// The server peer's verified X.509 identity, or `None` for a
    /// plain `pva://` connection or a `pvas://` server whose certificate
    /// has no common name. Mirrors pvxs `Connected::cred` — the
    /// `account` / `authority` `pvxinfo -v` prints as the server's
    /// credentials.
    pub fn server_identity(&self) -> Option<&crate::auth::X509Credentials> {
        match &self.transport {
            Transport::Plain => None,
            #[cfg(feature = "tls")]
            Transport::Tls(identity) => identity.as_ref(),
        }
    }

    /// True iff this is a TLS (`pvas://`) connection, whatever its
    /// [`Self::server_identity`].
    pub fn is_tls(&self) -> bool {
        !matches!(self.transport, Transport::Plain)
    }

    pub fn close(&self) {
        self.circuit.end();
    }

    /// Send a fully-built frame (synchronous — no .await needed) through the
    /// `Outbox`, which never blocks.
    /// A closed circuit is [`PvaError::Disconnected`],
    /// the same condition a dropped IOID slot reports on the receive side:
    /// the op lost its transport, which pvxs answers by re-queueing the op
    /// (`src/client.cpp:198-204` → `clientget.cpp:380-404`), not by handing the
    /// caller a protocol error. `requeue_on_disconnect` acts on the variant:
    /// a refused frame never left, so the operation re-searches.
    pub fn send_sync(&self, frame: Vec<u8>) -> PvaResult<()> {
        unless_refused(self.circuit.outbox.send(frame))
    }

    /// Async wrapper around [`Self::send_sync`] for backward compatibility.
    /// New code should prefer `send_sync` to avoid unnecessary async overhead.
    pub async fn send(&self, frame: Vec<u8>) -> PvaResult<()> {
        self.send_sync(frame)
    }

    /// Like [`Self::send_sync`] but, once the frame is enqueued, attributes
    /// its wire length to the channel `sid`'s transmit counter. Mirrors pvxs
    /// `chan->statTx += conn->enqueueTxBody(...)` at every op-body send
    /// (clientget.cpp:321/354, clientmon.cpp:143/350/451,
    /// clientintrospect.cpp:93). The connection-level `bytes_tx` is still
    /// bumped as the socket takes the bytes, so the per-channel counter is a subset of
    /// the aggregate — exactly as pvxs keeps both. A SID that is not live
    /// is [`PvaError::Disconnected`]: its channel ended, and the op runs
    /// again on the channel's next binding.
    pub fn send_for_channel_sync(&self, sid: u32, frame: Vec<u8>) -> PvaResult<()> {
        self.circuit
            .send_for_channel(&*self.circuit.outbox, sid, frame)
    }

    /// [`Self::send_for_channel_sync`] with the write left to the caller, for
    /// who queues the frame under a lock.
    pub(super) fn queue_for_channel(&self, sid: u32, frame: Vec<u8>) -> PvaResult<Appended<'_>> {
        let append = |frame| self.circuit.outbox.append(frame);
        self.circuit.pass_for_channel(sid, frame, append)
    }

    /// [`Self::send_for_channel_sync`] for a frame about the op on `ioid`,
    /// which is not queued once the server holds no such op.
    pub(crate) fn send_for_op(&self, ioid: u32, frame: Vec<u8>) -> bool {
        self.circuit.send_for_op(ioid, frame)
    }

    /// Queues `frame`, the next request of the link put on `ioid`, in its
    /// turn: `true` while an open place holds it back, which its op sees to
    /// until `due` ([`Self::pass_turns`]). Without `due` it goes at once, and
    /// the place stays. An op [`Self::end_in_turn`] ended sends no more: the
    /// server would open it again, for nobody to end.
    pub(crate) fn send_in_turn(
        &self,
        sid: u32,
        ioid: u32,
        frame: Vec<u8>,
        due: Option<Instant>,
    ) -> PvaResult<bool> {
        let mut turns = self.circuit.turns().ok_or(PvaError::Disconnected)?;
        if !turns.has_place(ioid) && self.circuit.ioid_to_sid.sid_of(ioid) != Some(sid) {
            return Err(PvaError::Disconnected);
        }
        let now = match due {
            Some(due) => turns.fill(Op { ioid, sid }, frame, due),
            None => Some(frame),
        };
        let Some(frame) = now else {
            return Ok(true);
        };
        let sent = self.circuit.send_for_channel(&turns.sent, sid, frame);
        self.circuit.send_made(&mut turns);
        let written = turns.write();
        sent.and(written).map(|()| false)
    }

    /// Sends what waits up to the request on `ioid`, past the places still
    /// open ahead of it. The ops of those send as they make their requests.
    pub(crate) fn pass_turns(&self, ioid: u32) {
        self.circuit.pass_turns(ioid);
    }

    /// Opens a place behind all others for the link put on `ioid`.
    pub(crate) fn open_last(&self, ioid: u32) {
        self.circuit.open_turn(ioid, None, true);
    }

    /// Gives back the open place of the link put on `ioid`.
    pub(crate) fn leave_turn(&self, ioid: u32) {
        if let Some(mut turns) = self.circuit.turns() {
            self.circuit.drop_turns(&mut turns, &[ioid]);
        }
    }

    /// Ends the link put on `ioid` by `end`, or, while its request waits its
    /// turn, right behind that request, which the circuit then sees to.
    pub(crate) fn end_in_turn(&self, ioid: u32, end: OpEnd) {
        let Some(mut turns) = self.circuit.turns() else {
            return self.end_op(ioid, end);
        };
        if let Some((sid, made)) = turns.waiting(ioid) {
            if made.destroy.is_none() {
                made.destroy = Some(self.destroy_request(sid, ioid));
                let (circuit, due) = (Arc::clone(&self.circuit), made.due);
                drop(turns);
                self.reactor.spawn(async move {
                    tokio::select! {
                        _ = circuit.outbox.ended.cancelled() => {}
                        () = sleep_until(due) => circuit.pass_turns(ioid),
                    }
                });
            }
            return;
        }
        turns.remove(ioid);
        self.end_op_through(&turns.sent, ioid, end);
        self.circuit.send_made(&mut turns);
    }

    /// Queues `frame`, the CREATE_CHANNEL whose place is at `number`, as
    /// [`Self::send_in_turn`] does an op's request.
    pub(super) fn create_in_turn(
        &self,
        number: Number,
        frame: Vec<u8>,
        due: Instant,
    ) -> PvaResult<bool> {
        let mut turns = self.circuit.turns().ok_or(PvaError::Disconnected)?;
        let Some(frame) = turns.fill_at(number, frame, due) else {
            return Ok(true);
        };
        let sent = unless_refused(turns.sent.send(frame));
        self.circuit.send_made(&mut turns);
        let written = turns.write();
        sent.and(written).map(|()| false)
    }

    /// As [`Self::pass_turns`], for the CREATE_CHANNEL at `number`.
    pub(super) fn pass_create(&self, number: Number) {
        if let Some(mut turns) = self.circuit.turns() {
            turns.pass_at(number);
            self.circuit.send_made(&mut turns);
        }
    }

    /// How many requests have a place in its line.
    #[cfg(test)]
    pub(crate) fn places(&self) -> usize {
        self.line().places().len()
    }

    pub(super) fn line(&self) -> &Arc<Line> {
        &self.circuit.line
    }

    /// Adds `frame`'s wire length to channel `sid`'s receive counter. Called
    /// only once an op has accepted the frame: pvxs counts a reply after it
    /// decodes and fits the op's state (clientget.cpp:496,
    /// clientmon.cpp:608, clientintrospect.cpp:151), so one that faults the
    /// circuit never counts.
    pub(crate) fn count_chan_rx(&self, sid: u32, frame: &Frame) {
        self.circuit.count_chan_rx(sid, frame);
    }

    /// Async wrapper around [`Self::send_for_channel_sync`].
    pub async fn send_for_channel(&self, sid: u32, frame: Vec<u8>) -> PvaResult<()> {
        self.send_for_channel_sync(sid, frame)
    }

    /// Best-effort, non-blocking enqueue. Returns `false` if the
    /// connection has shut down.
    pub fn try_send(&self, frame: Vec<u8>) -> bool {
        self.circuit.outbox.send(frame)
    }

    /// Register a one-shot waiter for a CREATE_CHANNEL response, with what
    /// the router registers on the SID a successful reply gives the channel.
    pub(crate) fn register_cid_waiter(
        &self,
        cid: u32,
        stats: &Arc<ChanStat>,
        binding: &Arc<Binding>,
    ) -> oneshot::Receiver<CreateReply> {
        let (reply, rx) = oneshot::channel();
        self.circuit.by_cid.insert(
            cid,
            CidWaiter {
                reply,
                stats: Arc::clone(stats),
                close: Arc::clone(binding),
            },
        );
        rx
    }

    /// Register two oneshot receivers for a pipelined GET/PUT/RPC op.
    ///
    /// The server sends two responses (INIT + DATA) for the same ioid.
    /// The reader task pops oneshots FIFO: first frame → first oneshot,
    /// second frame → second oneshot. This avoids creating an
    /// `unbounded_channel` per GET (heap allocation + vtable dispatch).
    pub fn register_ioid_twoshot(
        &self,
        sid: u32,
        expected_cmd: u8,
    ) -> (u32, oneshot::Receiver<Reply>, oneshot::Receiver<Reply>) {
        let (tx1, rx1) = oneshot::channel();
        let (tx2, rx2) = oneshot::channel();
        // Room for a PUT's readback slot (`queue_ioid_reply`): three
        // senders take the same malloc chunk as two.
        let mut q = VecDeque::with_capacity(3);
        q.push_back(tx1);
        q.push_back(tx2);
        let ioid = self.claim_ioid(
            sid,
            expected_cmd,
            IoidSlot::Gpr(GprOp::new(true, ReplyTo::Each(q))),
        );
        (ioid, rx1, rx2)
    }

    /// Register the one reply slot of a GET_FIELD.
    pub(crate) fn register_ioid_oneshot(
        &self,
        sid: u32,
        expected_cmd: u8,
    ) -> (u32, oneshot::Receiver<Reply>) {
        let (tx, rx) = oneshot::channel();
        let ioid = self.claim_ioid(sid, expected_cmd, IoidSlot::Info(Some(tx)));
        (ioid, rx)
    }

    /// Route the circuit's next IOID no op holds to `slot`, as pvxs skips
    /// the IOIDs in `opByIOID` (client.cpp:132-135). An op claimed on a SID
    /// whose end already ran is [`IoidSlot::Ended`] from the start.
    fn claim_ioid(&self, sid: u32, expected_cmd: u8, slot: IoidSlot) -> u32 {
        // Held across the bind: `end_sid` removes it before it detaches the
        // SID's ops, so it either takes this binding or ran before it.
        let live = self.circuit.chan_stats.get(&sid);
        let slot = if live.is_some() {
            slot
        } else {
            IoidSlot::Ended
        };
        let ioid = loop {
            let ioid = self.next_ioid.fetch_add(1, Ordering::Relaxed);
            if let dashmap::Entry::Vacant(free) = self.circuit.by_ioid.entry(ioid) {
                free.insert(slot);
                break ioid;
            }
        };
        if live.is_some() {
            self.circuit.ioid_to_sid.bind(ioid, sid);
            self.circuit.ioid_to_cmd.insert(ioid, expected_cmd);
        }
        ioid
    }

    /// Queue one more reply slot behind a [`Self::register_ioid_twoshot`]
    /// ioid's, for a request the op adds after its INIT reply: a PUT's
    /// `GetOPut` readback. Queue it before sending that request, so its
    /// reply finds a slot. An ioid whose op its channel's end took gets a
    /// closed receiver, which its await reads as a lost connection.
    pub(crate) fn queue_ioid_reply(&self, ioid: u32) -> oneshot::Receiver<Reply> {
        let (tx, rx) = oneshot::channel();
        // `entry`, not `get_mut`: a second `get_mut` caller takes the
        // reader's per-frame lookup out of line.
        if let dashmap::Entry::Occupied(mut entry) = self.circuit.by_ioid.entry(ioid) {
            if let IoidSlot::Gpr(GprOp {
                to: ReplyTo::Each(q),
                ..
            }) = entry.get_mut()
            {
                q.push_back(tx);
            }
        }
        rx
    }

    /// Register a stream of frames matching a particular ioid, for a `PutOp`,
    /// whose requests share it.
    ///
    /// NOT for MONITOR — see `Self::register_ioid_monitor`.
    pub fn register_ioid_stream(
        &self,
        sid: u32,
        expected_cmd: u8,
    ) -> (u32, mpsc::UnboundedReceiver<Reply>) {
        let (tx, rx) = mpsc::unbounded_channel();
        let ioid = self.claim_ioid(
            sid,
            expected_cmd,
            IoidSlot::Gpr(GprOp::new(false, ReplyTo::Stream(tx))),
        );
        (ioid, rx)
    }

    /// [`Self::register_ioid_stream`] for a PUT whose caller is told of it,
    /// whose readback the reader asks for if it is to `fetch` one.
    pub(crate) fn register_put_told(
        &self,
        sid: u32,
        tell: PutTold,
        fetch: bool,
    ) -> (u32, mpsc::UnboundedReceiver<Reply>, ToldEnd) {
        let (tx, rx) = mpsc::unbounded_channel();
        let stage = if fetch {
            ToldStage::Init
        } else {
            ToldStage::Last
        };
        let told = Arc::new(Told {
            tell,
            stage: Mutex::new(stage),
        });
        let to = ReplyTo::Told(ToldEnd(told.clone()), tx);
        let slot = IoidSlot::Gpr(GprOp::new(false, to));
        let ioid = self.claim_ioid(sid, Command::Put.code(), slot);
        (ioid, rx, ToldEnd(told))
    }

    /// [`Self::register_ioid_stream`] for a link's put, the place of its
    /// first request opened: at `number` if it has one, else behind all.
    pub(crate) fn register_ioid_in_turn(
        &self,
        sid: u32,
        expected_cmd: u8,
        number: Option<Number>,
    ) -> (u32, mpsc::UnboundedReceiver<Reply>) {
        let (ioid, rx) = self.claim_in_turn(sid, expected_cmd);
        self.circuit.open_turn(ioid, number, false);
        (ioid, rx)
    }

    fn claim_in_turn(&self, sid: u32, expected_cmd: u8) -> (u32, mpsc::UnboundedReceiver<Reply>) {
        let (tx, rx) = mpsc::unbounded_channel();
        let ioid = self.claim_ioid(
            sid,
            expected_cmd,
            IoidSlot::Gpr(GprOp::new(false, ReplyTo::InTurn(tx, None))),
        );
        (ioid, rx)
    }

    /// [`Self::register_ioid_in_turn`] in the open place of `from`. If the
    /// channel ended meanwhile, that stays with `from`, which gives it back.
    pub(crate) fn register_ioid_in_place_of(
        &self,
        from: u32,
        sid: u32,
        expected_cmd: u8,
    ) -> (u32, mpsc::UnboundedReceiver<Reply>) {
        let (ioid, rx) = self.claim_in_turn(sid, expected_cmd);
        self.circuit.hand_turn_over(from, ioid);
        (ioid, rx)
    }

    /// When the INIT or readback request of the link put on `ioid` went out,
    /// while that has no answer.
    pub(super) fn asked(&self, ioid: u32) -> Option<Instant> {
        match self.circuit.by_ioid.get(&ioid)?.value() {
            IoidSlot::Gpr(GprOp {
                state: GprState::Creating | GprState::GetOPut,
                to: ReplyTo::InTurn(_, asked),
                ..
            }) => *asked,
            _ => None,
        }
    }

    /// Register the bounded backlog for one MONITOR ioid.
    ///
    /// `limit` is the subscription's negotiated `queueSize` (pvxs's
    /// builder default 4) and `pipeline` its credit-window flag; together
    /// they are pvxs's squash predicate
    /// (`queue.size() >= queueSize && !pipeline`, `clientmon.cpp:684-686`).
    /// The caller must [`MonitorBacklog::arm`] the returned handle with
    /// the INIT reply's introspection before sending START, because a
    /// squash is a changed-bitset merge and cannot be done without the
    /// descriptor.
    ///
    /// [`MonitorBacklog::arm`]: crate::client_native::monitor_queue::MonitorBacklog::arm
    pub(crate) fn register_ioid_monitor(
        &self,
        sid: u32,
        expected_cmd: u8,
        limit: usize,
        pipeline: bool,
    ) -> (u32, crate::client_native::monitor_queue::MonitorStream) {
        let (sink, backlog) = crate::client_native::monitor_queue::MonitorSink::new(
            limit,
            pipeline,
            &self.circuit.fence,
        );
        let ioid = self.claim_ioid(sid, expected_cmd, IoidSlot::Monitor(sink));
        (ioid, backlog)
    }

    /// Keep the GET op on `ioid` for warm GETs: an `Idle` op whose exec
    /// reply leaves it `Idle`. `false` once its channel's or circuit's end
    /// took the op, which this never re-registers.
    pub(crate) fn make_ioid_reusable(&self, ioid: u32) -> bool {
        // `entry`, not `get_mut`, as in `queue_ioid_reply`.
        match self.circuit.by_ioid.entry(ioid) {
            dashmap::Entry::Occupied(mut entry) if matches!(entry.get(), IoidSlot::Gpr(_)) => {
                entry.insert(IoidSlot::Gpr(GprOp::new(false, ReplyTo::Armed(None))));
                true
            }
            _ => false,
        }
    }

    /// Route the next reply on the warm GET op `ioid` to `tx`.
    /// [`PvaError::Disconnected`] once its channel's or circuit's end took
    /// the op: pvxs puts such an op back to pending (`GPROp::disconnected`,
    /// `clientget.cpp:392-396`).
    pub(crate) fn arm_ioid_reusable(&self, ioid: u32, tx: oneshot::Sender<Reply>) -> PvaResult<()> {
        if let dashmap::Entry::Occupied(mut entry) = self.circuit.by_ioid.entry(ioid) {
            if let IoidSlot::Gpr(GprOp {
                to: ReplyTo::Armed(slot),
                ..
            }) = entry.get_mut()
            {
                *slot = Some(tx);
                return Ok(());
            }
        }
        Err(PvaError::Disconnected)
    }

    pub fn unregister_ioid(&self, ioid: u32) {
        self.end_op(ioid, OpEnd::Forget);
    }

    /// [`OpEnd::Cancel`]. Non-blocking, for a `Drop`.
    pub(crate) fn cancel_op(&self, ioid: u32) {
        self.end_op(ioid, OpEnd::Cancel);
    }

    /// Ends the op on `ioid` by `end`, and forgets it.
    pub(crate) fn end_op(&self, ioid: u32, end: OpEnd) {
        self.end_op_through(&*self.circuit.outbox, ioid, end);
    }

    fn end_op_through(&self, to: &impl Sends, ioid: u32, end: OpEnd) {
        let destroy_request = |sid| self.destroy_request(sid, ioid);
        match end {
            OpEnd::Cancel => return self.circuit.cancel_op(to, ioid, destroy_request),
            OpEnd::Finish => {
                if let Some(sid) = self.take_binding(ioid) {
                    let _ = (self.circuit).send_for_channel(to, sid, destroy_request(sid));
                }
            }
            OpEnd::Forget => {
                self.take_binding(ioid);
            }
        }
        self.circuit.forget_ioid(ioid);
    }

    /// The SID `ioid` was still bound to, unbinding it: `None` once the
    /// server holds no such op, its last reply received or its channel or
    /// circuit gone (`clientmon.cpp:743-753`, `clientget.cpp:380-404`).
    /// Both ends send only on `Some`, and the first end takes the binding.
    fn take_binding(&self, ioid: u32) -> Option<u32> {
        self.circuit.ioid_to_sid.take(ioid)
    }

    fn destroy_request(&self, sid: u32, ioid: u32) -> Vec<u8> {
        crate::codec::PvaCodec {
            big_endian: matches!(self.byte_order(), ByteOrder::Big),
        }
        .build_destroy_request(sid, ioid)
    }

    /// End the channel `(sid, cid)` holds on this circuit: unbind its ops and
    /// send CMD_DESTROY_CHANNEL, as pvxs `Channel::disconnect` does for an
    /// `Active` channel (`client.cpp:176-203`). Whoever takes the SID's
    /// close registration owns the end, so a channel the server destroyed,
    /// or whose circuit died, sends nothing here. `binding` is the one the
    /// channel registered: a SID the server destroyed may since name
    /// another channel's registration.
    pub(crate) fn release_channel(&self, sid: u32, cid: u32, binding: &Arc<Binding>) {
        let Some(taken) = self
            .circuit
            .by_sid_close
            .remove_if(&sid, |_, b| Arc::ptr_eq(b, binding))
        else {
            return;
        };
        let codec = crate::codec::PvaCodec {
            big_endian: matches!(self.byte_order(), ByteOrder::Big),
        };
        end_sid(
            taken,
            codec.build_destroy_channel(sid, cid),
            |to, frame| to.send(frame),
            &self.circuit,
        );
    }

    /// Wait for the connection to terminate (returns when reader/writer/heartbeat
    /// all have stopped).
    pub async fn wait_closed(&self) {
        self.circuit.outbox.ended.cancelled().await;
    }

    /// Time elapsed since the last incoming byte.
    pub fn idle_for(&self) -> Duration {
        let last = self.last_rx_nanos.load(Ordering::SeqCst);
        let now = self.liveness_clock.now_nanos();
        Duration::from_nanos(now.saturating_sub(last))
    }
}

/// The last owner to let go tears the circuit down.
///
/// A `ServerConn` owns a socket and three tasks (reader, writer, heartbeat),
/// and none of them holds an `Arc<Self>` — they are spawned with the shared
/// sub-`Arc`s before `Arc::new(Self { .. })` — so this destructor really runs
/// when the last channel and the last in-flight operation release their handle.
/// Without it, `ConnectionPool` caching a `Weak` would leak the socket and the
/// tasks instead of closing them, and `wait_closed` would never return for a
/// waiter that outlived every owner.
///
/// pvxs puts the same teardown in `~Connection` → `Connection::cleanup()`
/// (clientconn.cpp:176-204), which is what lets its `connByAddr` be a
/// `weak_ptr`.
impl Drop for ServerConn {
    fn drop(&mut self) {
        self.close();
    }
}

// ── Helpers ────────────────────────────────────────────────────────────

// match pvxs clientconn.cpp:292-293 — serverReceiveBufferSize = 0x10000 ("not used").
pub(super) const DEFAULT_BUFFER_SIZE: u32 = 0x10000;
pub(super) const DEFAULT_REGISTRY_SIZE: u16 = 32_767;

/// pvxs `Connection::handle_CONNECTION_VALIDATION` (clientconn.cpp:215-288),
/// run for every CONNECTION_VALIDATION a server sends, at startup or on a
/// live circuit: the reply frame, or the error that resets the circuit.
pub(super) fn answer_connection_validation(
    peer: SocketAddr,
    frame: &Frame,
    reply_order: ByteOrder,
    login: &Login,
) -> PvaResult<Vec<u8>> {
    use crate::pvxs_log::{CLIENT_IO, Level, log};
    log(
        CLIENT_IO,
        Level::Debug,
        format_args!("Server {peer} begins validation handshake"),
    );
    let req = decode_connection_validation_request(frame).inspect_err(|_| {
        log(
            CLIENT_IO,
            Level::Err,
            format_args!("Server {peer} sends invalid CONNECTION_VALIDATION.  Disconnect..."),
        )
    })?;
    let credential = match login.credential(&req.auth_methods) {
        Some(credential) => {
            log(
                CLIENT_IO,
                Level::Debug,
                format_args!("Server {peer} selecting auth '{}'", credential.method()),
            );
            credential
        }
        None => {
            log(
                CLIENT_IO,
                Level::Warn,
                format_args!("Server {peer} no supported auth.  try to force 'anonymous'"),
            );
            Credential::Anonymous
        }
    };
    if let Credential::Ca(Account { user, host }) = credential {
        log(
            CLIENT_IO,
            Level::Info,
            format_args!(
                "Server {peer} 'ca' auth as {}@{}",
                user.as_str_lossy(),
                host.as_str_lossy()
            ),
        );
    }
    Ok(build_client_connection_validation(reply_order, credential))
}

/// pvxs `Connection::handle_CONNECTION_VALIDATED` (clientconn.cpp:290-319),
/// at startup or on a live circuit. A refused credential proceeds without
/// it; only a frame that does not decode resets the circuit.
pub(super) fn accept_connection_validated(peer: SocketAddr, frame: &Frame) -> PvaResult<()> {
    use crate::pvxs_log::{CLIENT_IO, Level, log};
    let st = decode_connection_validated(frame).inspect_err(|_| {
        log(
            CLIENT_IO,
            Level::Crit,
            format_args!("Server {peer} sends invalid CONNECTION_VALIDATED.  Disconnecting..."),
        )
    })?;
    if !st.is_success() {
        log(
            CLIENT_IO,
            Level::Err,
            format_args!("Server {peer} refuses auth.  Trying to proceed w/o cred"),
        );
    } else {
        let msg = st.message().unwrap_or("");
        let sep = if msg.is_empty() { "" } else { " " };
        log(
            CLIENT_IO,
            Level::Debug,
            format_args!("Server {peer} accepts auth{sep}{msg}"),
        );
    }
    Ok(())
}

/// A validation command on a live circuit: `None` for any other command,
/// else the reply to send (`Some(Ok(Some(_)))`), nothing to send, or the
/// fault that resets the circuit. pvxs's `ready = true; createChannels()`
/// after CONNECTION_VALIDATED has nothing to do here: a circuit is only
/// handed to channels once validated, so none is waiting on it.
fn handle_validation_frame(
    frame: &Frame,
    peer: SocketAddr,
    reply_order: ByteOrder,
    login: &Login,
) -> Option<PvaResult<Option<Vec<u8>>>> {
    let cmd = frame.header.command;
    if cmd == Command::ConnectionValidation.code() {
        Some(answer_connection_validation(peer, frame, reply_order, login).map(Some))
    } else if cmd == Command::ConnectionValidated.code() {
        Some(accept_connection_validated(peer, frame).map(|()| None))
    } else {
        None
    }
}

/// The handshake's byte order and the server's first CONNECTION_VALIDATION.
pub(super) async fn read_handshake_init<R: tokio::io::AsyncRead + Unpin>(
    reader: &mut R,
    rx: &mut FrameRx,
    clock: &LivenessClock,
    last_rx: &AtomicU64,
    tcp_timeout: Duration,
) -> PvaResult<(ByteOrder, Frame)> {
    let mut byte_order = ByteOrder::Little;
    loop {
        let frame = read_one_frame(reader, rx, clock, last_rx, tcp_timeout).await?;
        if frame.header.flags.is_control() {
            if frame.header.command == ControlCommand::SetByteOrder.code() {
                byte_order = frame.header.flags.byte_order();
            }
            continue;
        }
        if frame.header.command == Command::ConnectionValidation.code() {
            return Ok((byte_order, frame));
        }
    }
}

pub(super) async fn wait_for_validated<R: tokio::io::AsyncRead + Unpin>(
    peer: SocketAddr,
    reader: &mut R,
    rx: &mut FrameRx,
    clock: &LivenessClock,
    last_rx: &AtomicU64,
    tcp_timeout: Duration,
) -> PvaResult<()> {
    loop {
        let frame = read_one_frame(reader, rx, clock, last_rx, tcp_timeout).await?;
        if frame.header.flags.is_control() {
            continue;
        }
        if frame.header.command == Command::ConnectionValidated.code() {
            return accept_connection_validated(peer, &frame);
        }
    }
}

/// The next handshake frame, bounded by [`read_idle`] on `last_rx`, the
/// stamp of `reader`'s socket.
async fn read_one_frame<R: tokio::io::AsyncRead + Unpin>(
    reader: &mut R,
    rx: &mut FrameRx,
    clock: &LivenessClock,
    last_rx: &AtomicU64,
    tcp_timeout: Duration,
) -> PvaResult<Frame> {
    loop {
        if let Some(frame) = rx.next_frame()? {
            return Ok(frame);
        }
        let n = tokio::select! {
            biased;
            n = rx.read_from(reader) => n?,
            () = read_idle(clock, last_rx, tcp_timeout) => return Err(PvaError::Timeout),
        };
        if n.is_none() {
            return Err(PvaError::Protocol("server closed during handshake".into()));
        }
    }
}

/// A control frame: SET_BYTE_ORDER latches the outbound order, and every
/// other one, an ECHO_REQUEST included, is drained with no reply, as pvxs
/// drains them (conn.cpp:189-191). A reply per request would let a server
/// queue unbounded writes on this circuit.
fn handle_control_frame(frame: &Frame, out_order: &Arc<AtomicBool>) {
    // A server may re-negotiate the connection byte order mid-stream with
    // another SET_BYTE_ORDER control frame. pvxs latches
    // `sendBE = header[2] & pva_flags::MSB` on every received SetEndian
    // (conn.cpp:169-188) and uses it for all subsequent sends; old
    // pvAccess accepts it from either peer at any time. Latch it here so
    // every later outbound frame (ops, heartbeat) adopts
    // the new order. The flag is read from the control frame's own header
    // bit 7 (`frame.order()`), not the size field — pvAccessCPP/Java
    // ignore the size field and assume the 0x00000000 ("use this order")
    // behaviour.
    if frame.header.command == ControlCommand::SetByteOrder.code() {
        out_order.store(frame.order().is_big(), Ordering::Relaxed);
    }
}

/// The order a circuit's link puts go out in. It is there before the circuit
/// is, for the CREATE_CHANNELs that wait for the dial.
pub(super) struct Line {
    /// The places of the next requests, none once the circuit has ended.
    /// Taken ahead of every table of the circuit, and never held across an
    /// encode.
    turns: Mutex<Option<Turns>>,
    /// Unset until the circuit is up.
    circuit: OnceLock<std::sync::Weak<Circuit>>,
}

impl Default for Line {
    fn default() -> Self {
        Self {
            turns: Mutex::new(Some(Turns::default())),
            circuit: OnceLock::new(),
        }
    }
}

impl Line {
    /// The one way to the places. None once [`Circuit::end`] took them: what
    /// it wakes is what waited until then, and nothing would wake a request
    /// that began to wait after.
    fn turns(&self) -> Option<MappedMutexGuard<'_, Turns>> {
        MutexGuard::try_map(self.turns.lock(), Option::as_mut).ok()
    }

    /// Opens a place at `number` for a request that has no op.
    pub(super) fn open(&self, number: Number, second: bool) {
        if let Some(mut turns) = self.turns() {
            turns.open_at(number, second);
        }
    }

    /// See [`Turns::creates`].
    pub(super) fn creates(&self, from: Option<Number>, to: Option<Number>) {
        self.change(|turns| turns.creates(from, to));
    }

    /// See [`Turns::created`].
    pub(super) fn created(&self, oldest: Number) {
        self.change(|turns| turns.created(oldest));
    }

    /// See [`Turns::creating_for`].
    pub(super) fn creating_for(&self) -> Duration {
        self.turns()
            .map_or(Duration::ZERO, |turns| turns.creating_for())
    }

    /// Closes the place [`Self::open`] opened, if no request took it.
    pub(super) fn give_back(&self, number: Number) {
        self.change(|turns| {
            turns.give_back(number);
        });
    }

    /// See [`Turns::is_behind`].
    pub(super) fn is_behind(
        &self,
        ioid: u32,
        number: Number,
        first: Option<u32>,
        gone: &Arc<Notify>,
    ) -> bool {
        (self.turns()).is_some_and(|mut turns| turns.is_behind(ioid, number, first, gone))
    }

    /// See [`Turns::keep_behind`].
    pub(super) fn keep_behind(&self, first: u32, second: u32) {
        self.change(|turns| turns.keep_behind(first, second));
    }

    /// See [`Turns::renumber`].
    pub(super) fn renumber(&self, from: Number, to: Number) {
        self.change(|turns| turns.renumber(from, to));
    }

    #[cfg(test)]
    pub(super) fn take(&self, op: Op, number: Number) {
        self.change(|turns| turns.claim(op, number));
    }

    fn change(&self, change: impl FnOnce(&mut Turns)) {
        let Some(circuit) = self.circuit.get().and_then(std::sync::Weak::upgrade) else {
            if let Some(mut turns) = self.turns() {
                change(&mut turns);
            }
            return;
        };
        if let Some(mut turns) = circuit.turns() {
            change(&mut turns);
            circuit.send_made(&mut turns);
        }
    }

    #[cfg(test)]
    pub(super) fn awaits_create(&self, number: Number) -> bool {
        self.turns()
            .is_some_and(|turns| turns.awaits_create(number))
    }

    #[cfg(test)]
    pub(super) fn places(&self) -> Vec<Number> {
        self.turns().map_or(Vec::new(), |turns| turns.numbers())
    }
}

/// The places of a circuit, locked for who sends by them. What they send
/// meanwhile goes out as this drops, the places unlocked by then.
struct InTurn<'a> {
    // In this order: they drop as they stand.
    turns: MappedMutexGuard<'a, Turns>,
    sent: Gathered<'a>,
}

impl InTurn<'_> {
    /// Writes what was sent: [`PvaError::Disconnected`] if the first of it
    /// was dropped.
    fn write(self) -> PvaResult<()> {
        drop(self.turns);
        unless_refused(self.sent.write())
    }
}

impl std::ops::Deref for InTurn<'_> {
    type Target = Turns;

    fn deref(&self) -> &Turns {
        &self.turns
    }
}

impl std::ops::DerefMut for InTurn<'_> {
    fn deref_mut(&mut self) -> &mut Turns {
        &mut self.turns
    }
}

/// How an op ends at the server.
#[derive(Clone, Copy)]
pub(crate) enum OpEnd {
    /// On the server's last reply: its DESTROY_REQUEST counts in its
    /// channel's tx, as pvxs `GPROp::sendReply` counts it in `Done`
    /// (`clientget.cpp:331-349`).
    Finish,
    /// Any other way: its DESTROY_REQUEST is left out of its channel's tx, as
    /// pvxs `_cancel` leaves it (`clientget.cpp:198-209`).
    Cancel,
    /// With nothing sent.
    Forget,
}

/// [`PvaError::Disconnected`] if a frame was not `sent`.
fn unless_refused(sent: bool) -> PvaResult<()> {
    sent.then_some(()).ok_or(PvaError::Disconnected)
}

/// A circuit's routing state, shared by its [`ServerConn`] and its reader.
/// [`Self::end`] is its one teardown, run by whichever ends the circuit first:
/// [`ServerConn::close`] or the reader's end.
pub(super) struct Circuit {
    /// Every frame of the circuit goes out through it, and it owns whether
    /// the circuit is up.
    outbox: Arc<Outbox>,
    /// Held by the reader while it routes one read and by [`Self::end`]
    /// throughout, so nothing is routed once an end begins and a second end
    /// returns after the first.
    route_gate: Arc<Mutex<()>>,
    /// Per-IOID routing: DashMap for lock-free access.
    by_ioid: Arc<IoidMap<IoidSlot>>,
    /// CREATE_CHANNEL response routing by CID.
    by_cid: Arc<DashMap<u32, CidWaiter>>,
    /// Each live SID's close registration: the channel's [`Binding`], which
    /// [`end_sid`] ends for whoever takes the entry.
    by_sid_close: Arc<DashMap<u32, CloseEntry>>,
    /// Each op's channel, both ways, for a channel's end.
    ioid_to_sid: Arc<IoidBindings>,
    /// command (`Command` code) the IOID was opened with.
    /// Set on every `register_ioid_*` call; consulted in
    /// `route_frame` so an inbound frame's command must match the
    /// expected one before the payload is delivered to the sink. A
    /// mismatch closes the connection — mirrors pvxs
    /// `clientget.cpp:463-470` / `clientmon.cpp:570-579` per-op
    /// command checks. Without this gate a buggy or malicious
    /// server could satisfy a GET with a MONITOR-shaped frame
    /// because IOID alone is enough to find a registered sink.
    ioid_to_cmd: Arc<IoidMap<u8>>,
    /// Per-IOID introspection captured by the reader task from each op's
    /// INIT response (Get/Put/Monitor → the single descriptor). The reader consults it to value-flatten 0xFD/0xFE markers
    /// embedded in an `any` DATA value (see
    /// [`flatten_type_cache_markers`](crate::client_native::decode::flatten_type_cache_markers)).
    /// Inserted on INIT, dropped on MONITOR FINISH and with the op's slot
    /// ([`Self::forget_ioid`], [`Self::retired`]). The connection's single 0xFD/0xFE type-
    /// cache lives reader-task-local (`reader_type_cache`) — there is no
    /// shared decode-time cache, so per-op decoders never race over it.
    op_introspection: Arc<IoidMap<crate::pvdata::FieldDesc>>,
    /// Per-channel (by server-assigned SID) byte counters + PV name, for
    /// pvxs `Context::report` per-channel `Report::Channel` parity
    /// (src/client.cpp:464-501). pvxs bumps `chan->statTx` on each op-body send
    /// (clientget.cpp:321, clientmon.cpp:143, …) and `chan->statRx` on each
    /// op reply decode (clientget.cpp:496, clientmon.cpp:608); we mirror that
    /// via [`ServerConn::send_for_channel`] and the IOID→SID attribution in
    /// `route_frame`. Connection-level `bytes_rx`/`bytes_tx` stay the socket
    /// aggregate — the per-channel counters are a subset, exactly as pvxs
    /// keeps both `Connection::statTx` and `Channel::statTx`.
    chan_stats: Arc<DashMap<u32, Arc<ChanStat>>>,
    retired: Mutex<RetiredOps>,
    line: Arc<Line>,
    /// The op whose reply ended the circuit unread, and why. That reply never
    /// reaches the op, which sees the lost circuit; one that must not take it
    /// for no answer asks [`Self::unreadable_reply`].
    unreadable: OnceLock<(u32, String)>,
    /// Hands the monitor updates the reader routes to their subscriptions,
    /// and holds each reply until the updates routed before it are handed on.
    fence: Arc<DeliveryFence>,
}

impl Circuit {
    /// Why the circuit's reader could not read the reply the op on `ioid`
    /// waited for, if it ended the circuit over it.
    pub(super) fn unreadable_reply(&self, ioid: u32) -> Option<CircuitFault> {
        let (of, why) = self.unreadable.get()?;
        (*of == ioid).then(|| CircuitFault(why.clone()))
    }

    /// [`ServerConn::count_chan_rx`].
    pub(super) fn count_chan_rx(&self, sid: u32, frame: &Frame) {
        if let Some(s) = self.chan_stats.get(&sid) {
            s.count_rx((PvaHeader::SIZE + frame.payload.len()) as u64);
        }
    }

    /// Fails every op in flight at once, each queue closed behind what it
    /// holds, and ends the writer, unsent frames discarded and the socket
    /// shut, as pvxs `Connection::cleanup` does (clientconn.cpp:176-205).
    /// The reader may leave with entries its read queued and never flushed:
    /// the fence is woken for them here, and no later frame can add one.
    fn end(&self) {
        let _routing = self.route_gate.lock();
        self.outbox.close();
        // Ahead of the waiters, so that each request that waits its turn has
        // its own dropped below.
        self.line.turns.lock().take();
        // Each channel ends here as at any other end, so its waiters wake
        // once, as pvxs runs every channel of a lost circuit, created or not,
        // through `Channel::disconnect` (clientconn.cpp:186-203). Nothing goes
        // out. In the order the channels were made, whatever order the server
        // answered them in: each held one enters the search ring in its turn.
        let created = self
            .by_sid_close
            .iter()
            .map(|e| (e.value().cid(), Some(*e.key())));
        let creating = self.by_cid.iter().map(|e| (*e.key(), None));
        let mut channels: Vec<(u32, Option<u32>)> = created.chain(creating).collect();
        channels.sort_unstable();
        for (cid, sid) in channels {
            if let Some(sid) = sid {
                if let Some(taken) = self.by_sid_close.remove(&sid) {
                    end_sid(taken, Vec::new(), |_, _| false, self);
                }
            } else if let Some((_, waiter)) = self.by_cid.remove(&cid) {
                waiter.close.end(&self.fence, || ());
            }
        }
        // Dropping the per-ioid senders, and the per-cid ones of requests made
        // since, wakes every other waiter with a lost connection. Captured
        // introspection goes with the circuit, and `chan_stats` empties as
        // pvxs empties `chanBySID`; each channel keeps its own counters for
        // the next circuit.
        self.by_ioid.clear();
        self.by_cid.clear();
        self.ioid_to_sid.clear();
        self.ioid_to_cmd.clear();
        self.op_introspection.clear();
        self.chan_stats.clear();
        self.retired.lock().ops.clear();
        self.fence.flush();
    }

    /// [`Line::turns`], for who sends by them.
    fn turns(&self) -> Option<InTurn<'_>> {
        let turns = self.line.turns()?;
        let sent = self.outbox.gather();
        Some(InTurn { turns, sent })
    }

    /// [`ServerConn::send_for_channel_sync`].
    fn send_for_channel(&self, to: &impl Sends, sid: u32, frame: Vec<u8>) -> PvaResult<()> {
        self.pass_for_channel(sid, frame, |frame| to.send(frame).then_some(()))
    }

    /// Passes a request of channel `sid` to `send`, which gives None if the
    /// circuit refused it.
    fn pass_for_channel<T>(
        &self,
        sid: u32,
        frame: Vec<u8>,
        send: impl FnOnce(Vec<u8>) -> Option<T>,
    ) -> PvaResult<T> {
        self.while_sid_live(sid, |chan| {
            let len = frame.len() as u64;
            self.note_request(&frame);
            let sent = send(frame).ok_or(PvaError::Disconnected)?;
            chan.count_tx(len);
            Ok(sent)
        })
    }

    /// Sets the state of the [`GprOp`] `frame` is a request of, before the
    /// frame is queued, so its reply cannot be routed first.
    fn note_request(&self, frame: &[u8]) {
        let Some((cmd, ioid, subcmd)) = request_ioid(frame) else {
            return;
        };
        let expected = self.ioid_to_cmd.get(&ioid).map(|c| *c);
        if expected == Some(cmd)
            && let Some(mut slot) = self.by_ioid.get_mut(&ioid)
            && let IoidSlot::Gpr(op) = slot.value_mut()
        {
            op.requested(cmd, subcmd);
        }
    }

    /// [`ServerConn::send_for_op`].
    fn send_for_op(&self, ioid: u32, frame: Vec<u8>) -> bool {
        self.ioid_to_sid
            .sid_of(ioid)
            .is_some_and(|sid| self.send_for_channel(&*self.outbox, sid, frame).is_ok())
    }

    /// Asks for the readback of the PUT on `ioid`, unless its channel ended.
    fn ask_present(&self, ioid: u32, order: ByteOrder) {
        let big_endian = matches!(order, ByteOrder::Big);
        if let Some(sid) = self.ioid_to_sid.sid_of(ioid) {
            let frame = crate::codec::PvaCodec { big_endian }.build_put_get(sid, ioid);
            let _ = self.send_for_channel(&*self.outbox, sid, frame);
        }
    }

    /// Runs `send` with channel `sid`'s counters while the SID is live; a SID
    /// that is not is [`PvaError::Disconnected`]. A frame for a registered SID
    /// is queued only in here or by [`shut_sid_gate`]: the entry is held
    /// across `send`, so a frame goes out ahead of the SID's DESTROY_CHANNEL
    /// or, that queued, not at all.
    fn while_sid_live<T>(
        &self,
        sid: u32,
        send: impl FnOnce(&ChanStat) -> PvaResult<T>,
    ) -> PvaResult<T> {
        let Some(chan) = self.chan_stats.get(&sid) else {
            return Err(PvaError::Disconnected);
        };
        send(&chan)
    }

    /// [`OpEnd::Cancel`].
    fn cancel_op(&self, to: &impl Sends, ioid: u32, destroy_request: impl FnOnce(u32) -> Vec<u8>) {
        if let Some(sid) = self.ioid_to_sid.take(ioid) {
            let _ = self.while_sid_live(sid, |_| unless_refused(to.send(destroy_request(sid))));
        }
        self.forget_ioid(ioid);
    }

    /// Opens a place for the next request of the link put on `ioid`, at
    /// `number` if it has one and else behind all others ([`Turns::open`]),
    /// unless its channel's end took the op, and with it its places
    /// ([`Self::drop_turns`]).
    fn open_turn(&self, ioid: u32, number: Option<Number>, data: bool) {
        let Some(mut turns) = self.line.turns() else {
            return;
        };
        if let Some(sid) = self.ioid_to_sid.sid_of(ioid) {
            let op = Op { ioid, sid };
            match number {
                Some(number) => turns.claim(op, number),
                None => turns.open(op, data),
            }
        }
    }

    /// Gives `to` the open place of `from`, by the same rule.
    fn hand_turn_over(&self, from: u32, to: u32) {
        let Some(mut turns) = self.line.turns() else {
            return;
        };
        if let Some(sid) = self.ioid_to_sid.sid_of(to) {
            turns.hand_over(from, Op { ioid: to, sid });
        }
    }

    /// Sends what no open place holds back any longer.
    fn send_made(&self, turns: &mut InTurn<'_>) {
        while let Some((op, made)) = turns.pop_made() {
            let Some(op) = op else {
                turns.sent.send(made.frame);
                continue;
            };
            let _ = self.send_for_channel(&turns.sent, op.sid, made.frame);
            if let Some(destroy) = made.destroy {
                self.cancel_op(&turns.sent, op.ioid, |_| destroy);
            }
        }
    }

    fn pass_turns(&self, ioid: u32) {
        let Some(mut turns) = self.turns() else {
            return;
        };
        turns.pass(ioid);
        self.send_made(&mut turns);
    }

    /// Takes the places of `ioids`, and releases those whose owners ended
    /// them.
    fn drop_turns(&self, turns: &mut InTurn<'_>, ioids: &[u32]) {
        for &ioid in ioids {
            if (turns.remove(ioid)).is_some_and(|made| made.destroy.is_some()) {
                self.forget_ioid(ioid);
            }
        }
        self.send_made(turns);
    }

    /// Keeps the type an op's INIT reply declared, for the op's owner to
    /// release. Stored under the slot's guard, as [`Self::forget_ioid`]
    /// removes it.
    fn keep_introspection(&self, ioid: u32, desc: crate::pvdata::FieldDesc) {
        if let Some(slot) = self.by_ioid.get(&ioid)
            && !matches!(*slot, IoidSlot::Ended | IoidSlot::Retired)
        {
            self.op_introspection.insert(ioid, desc);
        }
    }

    /// Release the op on `ioid` for its owner, whose DESTROY_REQUEST, or its
    /// channel's DESTROY_CHANNEL, is queued by now. One that kept its type
    /// and may be answered yet is retired.
    fn forget_ioid(&self, ioid: u32) {
        self.ioid_to_cmd.remove(&ioid);
        let dashmap::Entry::Occupied(mut op) = self.by_ioid.entry(ioid) else {
            return;
        };
        if matches!(op.get(), IoidSlot::Retired) {
            return;
        }
        // Its waiter wakes with the table unlocked.
        let _op = if op.get().may_be_answered() && self.op_introspection.contains_key(&ioid) {
            let was = op.insert(IoidSlot::Retired);
            drop(op);
            let mut retired = self.retired.lock();
            if let Some(oldest) = retired.push(ioid) {
                self.release_retired(oldest);
            }
            was
        } else {
            self.op_introspection.remove(&ioid);
            op.remove()
        };
    }

    /// Records that the reply `fault` ends the circuit over was the one the
    /// op on `ioid` waits for.
    fn note_unreadable(&self, ioid: u32, fault: &FrameFault) {
        if self
            .by_ioid
            .get(&ioid)
            .is_some_and(|slot| slot.may_be_answered())
        {
            let _ = self.unreadable.set((ioid, fault.0.clone()));
        }
    }

    fn release_retired(&self, ioid: u32) {
        self.op_introspection.remove(&ioid);
        self.by_ioid.remove(&ioid);
    }

    /// Queue the heartbeat's ECHO. Counted first, so an op retired in
    /// between waits for the next one's answer.
    fn send_echo(&self, order: ByteOrder) -> bool {
        self.retired.lock().echoes_sent += 1;
        let mut echo = Vec::with_capacity(PvaHeader::SIZE);
        PvaHeader::application(false, order, Command::Echo.code(), 0).write_into(&mut echo);
        self.outbox.send(echo)
    }

    /// The server answered an ECHO, behind every reply it had queued.
    fn echo_answered(&self) {
        let mut retired = self.retired.lock();
        if retired.echoes_answered < retired.echoes_sent {
            retired.echoes_answered += 1;
        }
        while let Some(ioid) = retired.pop_answered() {
            self.release_retired(ioid);
        }
    }
}

/// The ops released while a reply was on its way. That reply is read for the
/// type definitions the circuit's later replies may name (`0xFD` in an `any`)
/// and dropped, so each op keeps its type in `op_introspection`, and its slot
/// with it, until the server answers an ECHO sent behind the op's
/// DESTROY_REQUEST: what crossed that request came before this answer.
#[derive(Default)]
struct RetiredOps {
    echoes_sent: u64,
    echoes_answered: u64,
    /// Oldest first, each with the ECHOs sent before its end.
    ops: VecDeque<(u32, u64)>,
}

impl RetiredOps {
    /// Also what ends an op on a server that answers no ECHO.
    const BOUND: usize = 1024;

    /// Adds an op, returning the one it takes the place of: the oldest,
    /// whose reply has had the longest to arrive.
    fn push(&mut self, ioid: u32) -> Option<u32> {
        let oldest = if self.ops.len() == Self::BOUND {
            self.ops.pop_front()
        } else {
            None
        };
        self.ops.push_back((ioid, self.echoes_sent));
        oldest.map(|(ioid, _)| ioid)
    }

    fn pop_answered(&mut self) -> Option<u32> {
        let answered = self.echoes_answered;
        self.ops
            .pop_front_if(|(_, sent_before)| *sent_before < answered)
            .map(|(ioid, _)| ioid)
    }
}

/// The reader task's hold on its circuit: every way the reader ends — end of
/// stream, a fault, a panic, the task dropped with its reactor — ends it.
struct ReaderCircuit(Arc<Circuit>);

impl std::ops::Deref for ReaderCircuit {
    type Target = Circuit;

    fn deref(&self) -> &Circuit {
        &self.0
    }
}

impl Drop for ReaderCircuit {
    fn drop(&mut self) {
        self.0.end();
    }
}

/// A server frame pvxs would refuse to process: its handler hits
/// `!M.good()` (or an explicit `M.fault()`) and the connection is torn down
/// (`bev.reset()` at each client handler, or the `catch` around the command
/// switch in `conn.cpp:277-281`). The reason is log-only, exactly as in pvxs.
#[derive(Debug)]
struct FrameFault(String);

/// Route one server frame.
///
/// **Invariant:** a frame whose routing key or payload cannot be decoded MUST
/// NOT be swallowed — pvxs disconnects (`clientconn.cpp:334-338,417-421,
/// 454-455`, `clientget.cpp:490-494`), so the port must too, or a
/// non-conforming server keeps a half-understood circuit alive. Every handler
/// below reports the fault as [`FrameFault`] and never cancels on its own; the
/// reader ends on it, so [`Circuit::end`] is the one teardown and nothing
/// behind the bad frame is routed (`conn.cpp:277-285`).
fn route_frame(frame: Frame, peer: SocketAddr, circuit: &Circuit) -> Result<(), FrameFault> {
    let Circuit {
        outbox,
        by_cid,
        by_sid_close,
        chan_stats,
        ..
    } = circuit;
    let cmd = frame.header.command;
    // Route by THIS frame's header byte order, not the startup handshake
    // order. pvxs sets `peerBE = header[2]&pva_flags::MSB` per received
    // application frame before command dispatch (conn.cpp:195-198) and
    // reads every routing key (CREATE_CHANNEL CID/SID, GET/PUT/RPC/MONITOR/
    // GET_FIELD IOID) from `EvInBuf M(peerBE, ...)`. A server may legally
    // send a response whose header selects a different order than the
    // handshake; peeking the CID/IOID with the stale connection order would
    // miss the slot, misroute, or trip the command-mismatch close path.
    let order = frame.order();

    // CMD_MESSAGE — log server diagnostic, don't route by IOID. A frame
    // that does not decode is a fault: pvxs `handle_MESSAGE` throws on
    // `!M.good()` (clientconn.cpp:454-455) and the catch resets the bev.
    if cmd == Command::Message.code() {
        return log_server_message(&frame.payload, order);
    }

    // CMD_DESTROY_CHANNEL from server.
    if cmd == Command::DestroyChannel.code() {
        let (Some(sid), Some(cid)) = (
            peek_u32(&frame.payload, 0, order),
            peek_u32(&frame.payload, 4, order),
        ) else {
            // pvxs clientconn.cpp:421-428 — invalid DESTROY_CHANNEL,
            // "Disconnecting...".
            return Err(FrameFault(
                "DESTROY_CHANNEL payload too short for SID and CID".into(),
            ));
        };
        let Some(taken) = by_sid_close.remove(&sid) else {
            tracing::debug!(sid, "server destroyed unknown channel (already torn down?)");
            return Ok(());
        };
        // pvxs clientconn.cpp:443 runs `Channel::disconnect`, which answers
        // with DESTROY_CHANNEL; the server's own CID stands in for ours, as
        // both pvxs and this crate's server key the reply on the SID.
        let codec = crate::codec::PvaCodec {
            big_endian: matches!(order, ByteOrder::Big),
        };
        let dropped_ioids = end_sid(
            taken,
            codec.build_destroy_channel(sid, cid),
            |to, frame| to.send(frame),
            circuit,
        );
        tracing::warn!(
            sid,
            dropped_ioids,
            "server destroyed channel — triggering re-search"
        );
        return Ok(());
    }

    // CREATE_CHANNEL responses route by CID.
    if cmd == Command::CreateChannel.code() {
        // pvxs decodes the reply before it looks for the channel, and an
        // invalid one drops the circuit (clientconn.cpp:330-338).
        let resp = crate::decode::decode_create_channel_response(&frame)
            .map_err(|e| FrameFault(format!("invalid CREATE_CHANNEL: {e}")))?;
        let big_endian = matches!(order, ByteOrder::Big);
        let Some((cid, waiter)) = by_cid.remove(&resp.cid) else {
            // A server channel no channel waits for, which pvxs destroys
            // (clientconn.cpp:341-362).
            if resp.status.is_success() {
                let _ = outbox.send(
                    crate::codec::PvaCodec { big_endian }.build_destroy_channel(resp.sid, resp.cid),
                );
            }
            return Ok(());
        };
        waiter
            .stats
            .count_rx((PvaHeader::SIZE + frame.payload.len()) as u64);
        let reply = if resp.status.is_success() {
            // Registered before the channel wakes, as pvxs fills
            // `chanBySID` before it notifies (clientconn.cpp:399), so a
            // DESTROY_CHANNEL read after this reply finds the SID.
            let binding = Arc::clone(&waiter.close);
            register_channel(
                resp.sid,
                &waiter.stats,
                waiter.close,
                by_sid_close,
                chan_stats,
            );
            if !waiter.reply.is_closed() {
                binding.created(resp.sid, &circuit.line);
            }
            CreateReply::Created(CreatedSid {
                sid: resp.sid,
                cid,
                big_endian,
                binding,
                unbound: Some(SidOwner {
                    by_sid_close: Arc::clone(by_sid_close),
                    chan_stats: Arc::clone(chan_stats),
                    outbox: Arc::clone(outbox),
                }),
            })
        } else {
            CreateReply::Refused(resp.status)
        };
        // A waiter gone by now drops the reply here, and with it the SID.
        let _ = waiter.reply.send(reply);
        return Ok(());
    }

    // Nothing but an op reply routes by IOID. pvxs's client reaches no
    // handler for any other command: the listed ones hit the base no-op
    // `handle_X`, the rest the `default:` that logs and drains
    // (conn.cpp:248-251), whatever IOID the body would carry. The two
    // validation commands have real handlers, which the reader runs
    // (`handle_validation_frame`) before a frame reaches this router.
    if !is_op_reply(cmd) {
        if cmd == Command::Echo.code() {
            circuit.echo_answered();
        }
        let listed = matches!(
            Command::from_code(cmd),
            Some(
                Command::Echo
                    | Command::ConnectionValidation
                    | Command::ConnectionValidated
                    | Command::Search
                    | Command::SearchResponse
                    | Command::AuthNZ
                    | Command::PutGet
                    | Command::DestroyRequest
                    | Command::CancelRequest
            )
        );
        if !listed {
            crate::pvxs_log::log(
                crate::pvxs_log::TCP_IO,
                crate::pvxs_log::Level::Debug,
                format_args!("Server {peer} Ignore unexpected command 0x{cmd:02x}"),
            );
        }
        return Ok(());
    }

    // Every op reply handler reads the IOID off the wire first and
    // disconnects when the payload cannot carry it (`!M.good()` →
    // "sends invalid op%02x. Disconnecting...", clientget.cpp:490-494;
    // clientmon.cpp / clientintrospect.cpp do the same).
    let Some(ioid) = peek_u32(&frame.payload, 0, order) else {
        return Err(FrameFault(format!(
            "op reply payload too short for IOID (cmd {cmd})"
        )));
    };
    route_op_reply(frame, ioid, circuit).inspect_err(|fault| circuit.note_unreadable(ioid, fault))
}

/// [`route_frame`] for the reply to the op on `ioid`.
fn route_op_reply(frame: Frame, ioid: u32, circuit: &Circuit) -> Result<(), FrameFault> {
    let Circuit {
        by_ioid,
        ioid_to_sid,
        ioid_to_cmd,
        fence,
        ..
    } = circuit;
    let cmd = frame.header.command;
    let order = frame.order();
    // A GET/PUT/RPC reply's subcmd and status, which pvxs reads before it
    // looks for the op (`clientget.cpp:420-422`).
    let gpr = if is_gpr_reply(cmd) {
        let subcmd = *frame
            .payload
            .get(4)
            .ok_or_else(|| FrameFault(format!("op reply on IOID {ioid} has no subcmd")))?;
        let mut cur = std::io::Cursor::new(&frame.payload[5..]);
        let status = Status::decode(&mut cur, order)
            .map_err(|e| FrameFault(format!("op reply on IOID {ioid}: status: {e}")))?;
        Some((subcmd, status.is_success()))
    } else {
        None
    };
    let expected = ioid_to_cmd.get(&ioid).map(|r| *r.value());
    // An IOID with no slot drops silently: the op ended, or was cancelled.
    let Some(mut entry) = by_ioid.get_mut(&ioid) else {
        return Ok(());
    };
    // Before the command check, as pvxs finds no op to check it against.
    match entry.value() {
        IoidSlot::Gpr(op) if op.state == GprState::Done => return Ok(()),
        IoidSlot::Ended | IoidSlot::Retired => return Ok(()),
        _ => {}
    }
    // verify the incoming frame's command matches the
    // command the IOID was opened with. Mirrors pvxs
    // `clientget.cpp:463-470` / `clientmon.cpp:570-579` per-op
    // command checks. A mismatch is protocol-fatal: cancel the
    // connection.
    if let Some(expected) = expected
        && expected != cmd
    {
        return Err(FrameFault(format!(
            "frame command {cmd} does not match IOID {ioid}'s command {expected}"
        )));
    }
    let recipient = match entry.value_mut() {
        IoidSlot::Gpr(op) => match gpr {
            Some((subcmd, ok)) if op.answer(ioid, subcmd, ok)? => op.recipient(),
            _ => None,
        },
        IoidSlot::Info(slot) => {
            ioid_to_sid.take(ioid);
            slot.take().map(Recipient::Once)
        }
        IoidSlot::Monitor(sink) => {
            // FINISH, on an update, a status or the INIT reply. Unbound
            // before the subscription can see the frame.
            if frame
                .payload
                .get(4)
                .is_some_and(|subcmd| subcmd & 0x10 != 0)
            {
                ioid_to_sid.take(ioid);
            }
            sink.push(frame);
            return Ok(());
        }
        IoidSlot::Ended | IoidSlot::Retired => None,
    };
    // The INIT's and the readback's: another request of the op follows.
    let follow = match (entry.value(), gpr) {
        (IoidSlot::Gpr(op), Some((subcmd, true))) if subcmd & 0x48 != 0 => op.follow(),
        _ => Follow::Nobody,
    };
    drop(entry);
    if let Some(to) = recipient {
        match follow {
            Follow::Nobody => {}
            Follow::Turns => {
                let readback = gpr.is_some_and(|(subcmd, _)| subcmd & 0x40 != 0);
                circuit.open_turn(ioid, None, readback);
            }
            Follow::Told(told) => told.answered(|| circuit.ask_present(ioid, order)),
        }
        to.send(frame, fence);
    }
    Ok(())
}

fn is_gpr_reply(cmd: u8) -> bool {
    cmd == Command::Get.code() || cmd == Command::Put.code() || cmd == Command::Rpc.code()
}

/// Commands whose client-side pvxs handler routes by a leading IOID and
/// disconnects on a decode fault.
fn is_op_reply(cmd: u8) -> bool {
    cmd == Command::Get.code()
        || cmd == Command::Put.code()
        || cmd == Command::Monitor.code()
        || cmd == Command::Rpc.code()
        || cmd == Command::GetField.code()
}

/// Log a server-side CMD_MESSAGE at the level matching its mtype.
/// Payload layout: `ioid:u32 + mtype:u8 + message:PVA-string`.
///
/// pvxs decodes all three fields and throws when any is short or malformed
/// (`handle_MESSAGE`, clientconn.cpp:442-455) — the message is diagnostic, but
/// a server that cannot frame it has corrupted the stream, so the circuit
/// goes down rather than serving on.
fn log_server_message(payload: &[u8], order: ByteOrder) -> Result<(), FrameFault> {
    let mut cur = std::io::Cursor::new(payload);
    let Ok(ioid) = cur.get_u32(order) else {
        return Err(FrameFault("MESSAGE payload too short for IOID".into()));
    };
    let Ok(mtype) = cur.get_u8() else {
        return Err(FrameFault("MESSAGE payload too short for mtype".into()));
    };
    // `from_wire(M, msg)` — a truncated or oversized string length faults
    // `M`; a null string (0xFF) is not valid here either (pvxs's
    // `from_wire(std::string&)` faults on it), so both are decode errors.
    let Ok(Some(msg)) = decode_string(&mut cur, order) else {
        return Err(FrameFault(
            "MESSAGE payload carries no decodable string".into(),
        ));
    };
    // pvxs `handle_MESSAGE` maps the level through `mtype2level`
    // (pvaproto.h:704-712, clientconn.cpp:457): 0 -> Info, 1 -> Warn,
    // 2 -> Err, and default (Fatal=3 and every unknown value) -> Crit.
    // tracing has no Crit level, so Err, Fatal, and unknown types all map
    // to its highest level, error! — an unknown type must escalate, not
    // be downgraded to warn!.
    match mtype {
        x if x == MessageType::Info as u8 => {
            tracing::info!(ioid, msg, "server MESSAGE")
        }
        x if x == MessageType::Warning as u8 => {
            tracing::warn!(ioid, msg, "server MESSAGE")
        }
        other => {
            tracing::error!(ioid, mtype = other, msg, "server MESSAGE")
        }
    }
    Ok(())
}

/// The command and IOID of an outbound op request, whose body opens with
/// `sid, ioid`.
fn request_ioid(frame: &[u8]) -> Option<(u8, u32, u8)> {
    let header = PvaHeader::decode(&mut std::io::Cursor::new(frame)).ok()?;
    let body = frame.get(PvaHeader::SIZE..)?;
    let ioid = peek_u32(body, 4, header.flags.byte_order())?;
    Some((header.command, ioid, *body.get(8)?))
}

fn peek_u32(payload: &[u8], offset: usize, order: ByteOrder) -> Option<u32> {
    if payload.len() < offset + 4 {
        return None;
    }
    let bytes: [u8; 4] = payload[offset..offset + 4].try_into().ok()?;
    Some(match order {
        ByteOrder::Big => u32::from_be_bytes(bytes),
        ByteOrder::Little => u32::from_le_bytes(bytes),
    })
}

/// A channel's close registration in `by_sid_close`.
type CloseEntry = Arc<Binding>;

/// A channel waiting for its CREATE_CHANNEL reply, with what the router
/// registers on the SID a successful reply gives it.
struct CidWaiter {
    reply: oneshot::Sender<CreateReply>,
    stats: Arc<ChanStat>,
    close: CloseEntry,
}

/// What the router read in a channel's CREATE_CHANNEL reply.
pub(crate) enum CreateReply {
    Created(CreatedSid),
    Refused(Status),
}

/// A SID the router registered for a channel that has not bound it yet.
/// Dropped unbound, it releases the SID (DESTROY_CHANNEL) unless the server
/// destroyed it first.
pub(crate) struct CreatedSid {
    sid: u32,
    cid: u32,
    big_endian: bool,
    binding: Arc<Binding>,
    unbound: Option<SidOwner>,
}

struct SidOwner {
    by_sid_close: Arc<DashMap<u32, CloseEntry>>,
    chan_stats: Arc<DashMap<u32, Arc<ChanStat>>>,
    outbox: Arc<Outbox>,
}

impl CreatedSid {
    pub(crate) fn sid(&self) -> u32 {
        self.sid
    }

    /// Hands the SID to the channel, which is created only if its
    /// registration is still there: a server DESTROY_CHANNEL routed since
    /// the reply took it.
    pub(crate) fn bind(mut self) -> bool {
        self.unbound.take().is_some_and(|owner| {
            owner
                .by_sid_close
                .get(&self.sid)
                .is_some_and(|e| Arc::ptr_eq(&e, &self.binding))
        })
    }
}

impl Drop for CreatedSid {
    fn drop(&mut self) {
        let Some(owner) = self.unbound.take() else {
            return;
        };
        self.binding.unbound();
        if owner
            .by_sid_close
            .remove_if(&self.sid, |_, e| Arc::ptr_eq(e, &self.binding))
            .is_none()
        {
            return;
        }
        let destroy = crate::codec::PvaCodec {
            big_endian: self.big_endian,
        }
        .build_destroy_channel(self.sid, self.cid);
        shut_sid_gate(&owner.chan_stats, self.sid, destroy, |frame| {
            owner.outbox.send(frame)
        });
    }
}

/// Registers `sid` for its channel: the counters its sends count against
/// (`chan_stats` is also the send gate) and its close registration, which
/// whoever takes it ends. pvxs fills `chanBySID` the same way when it reads
/// the CREATE_CHANNEL reply (`clientconn.cpp:399`). The counters go in
/// first, so the end that takes the registration removes them.
fn register_channel(
    sid: u32,
    stats: &Arc<ChanStat>,
    close: CloseEntry,
    by_sid_close: &DashMap<u32, CloseEntry>,
    chan_stats: &DashMap<u32, Arc<ChanStat>>,
) {
    chan_stats.insert(sid, Arc::clone(stats));
    by_sid_close.insert(sid, close);
}

/// Removes `sid`'s counters, its send gate, and queues `destroy_channel`
/// through `send` in one step under the entry's guard: whoever finds the gate
/// shut comes behind the DESTROY_CHANNEL. An op cancelled then would
/// otherwise be retired ahead of it, and end on the answer to an ECHO sent
/// in between, before its late reply ([`Circuit::forget_ioid`]).
fn shut_sid_gate(
    chan_stats: &DashMap<u32, Arc<ChanStat>>,
    sid: u32,
    destroy_channel: Vec<u8>,
    send: impl FnOnce(Vec<u8>) -> bool,
) {
    let gate = chan_stats.entry(sid);
    let len = destroy_channel.len() as u64;
    let queued = send(destroy_channel);
    if let dashmap::Entry::Occupied(chan) = gate {
        let chan = chan.remove();
        if queued {
            chan.count_tx(len);
        }
    }
}

/// End `sid` for whoever took its close registration from `by_sid_close`:
/// the client's release, the server's CMD_DESTROY_CHANNEL and the circuit's
/// teardown alike. The channel reads as destroyed and the SID's sends are
/// refused (`chan_stats` is the gate) before any op of the SID is woken, the
/// order pvxs `Channel::disconnect` keeps (`client.cpp:188-203`), so a woken
/// op that asks again does so on the channel's next binding. An op so unbound
/// sends no DESTROY_REQUEST (`take_binding` finds nothing), and its IOID
/// stays [`IoidSlot::Ended`] until its owner releases it. `destroy_channel`
/// goes out through the caller's `send` behind the SID's last op frame, as
/// pvxs sends it for every end of an `Active` channel on a live circuit
/// (`client.cpp:176-186`), and counts in the channel's tx once queued
/// (`client.cpp:185`); the writer drops it if the circuit is closed by then.
/// Returns how many ops it unbound.
fn end_sid(
    (sid, binding): (u32, CloseEntry),
    destroy_channel: Vec<u8>,
    send: impl FnOnce(&Gathered<'_>, Vec<u8>) -> bool,
    circuit: &Circuit,
) -> usize {
    let Circuit {
        by_ioid,
        ioid_to_sid,
        ioid_to_cmd,
        chan_stats,
        fence,
        ..
    } = circuit;
    binding.end(fence, || {
        // Held until the ops have neither a binding nor a place: whoever sees
        // a place then sends for a channel that is there, and not for the one
        // the server gives the SID to next.
        let mut turns = circuit.turns();
        shut_sid_gate(chan_stats, sid, destroy_channel, |frame| {
            // An ended circuit has no turns, and sends nothing.
            (turns.as_ref()).is_some_and(|turns| send(&turns.sent, frame))
        });
        let detached = ioid_to_sid.detach(sid);
        let end = |ioid| {
            ioid_to_cmd.remove(ioid);
            let mut slot = by_ioid.get_mut(ioid)?;
            Some(std::mem::replace(&mut *slot, IoidSlot::Ended))
        };
        let ended: Vec<_> = detached.iter().filter_map(end).collect();
        if let Some(turns) = &mut turns {
            circuit.drop_turns(turns, &detached);
        }
        drop(turns);
        // Their waiters wake with nothing locked.
        drop(ended);
        detached.len()
    })
}

/// Each op's channel, both ways: the SID an IOID is bound to, and the IOIDs
/// bound to each SID, so a channel's end visits only its own ops. An op is
/// bound for as long as the server may hold it: [`route_frame`] unbinds one
/// on its last reply, whether or not its caller has taken that reply yet.
/// Whoever removes an IOID's binding (`take`, `detach`) owns that op's end.
#[derive(Default)]
struct IoidBindings {
    sid: IoidMap<u32>,
    /// A SID's entry outlives its last op, so an op per request allocates
    /// nothing here; the channel's end removes it.
    ioids: DashMap<u32, Vec<u32>>,
}

impl IoidBindings {
    /// Binds the unbound `ioid` to the live `sid`.
    fn bind(&self, ioid: u32, sid: u32) {
        self.sid.insert(ioid, sid);
        self.ioids.entry(sid).or_default().push(ioid);
    }

    fn sid_of(&self, ioid: u32) -> Option<u32> {
        self.sid.get(&ioid).map(|r| *r.value())
    }

    fn take(&self, ioid: u32) -> Option<u32> {
        let (_, sid) = self.sid.remove(&ioid)?;
        self.unlist(sid, ioid);
        Some(sid)
    }

    /// Unbinds every op of `sid`, returning the IOIDs it took the binding of.
    fn detach(&self, sid: u32) -> Vec<u32> {
        let Some((_, mut ioids)) = self.ioids.remove(&sid) else {
            return Vec::new();
        };
        ioids.retain(|ioid| self.sid.remove_if(ioid, |_, s| *s == sid).is_some());
        ioids
    }

    fn clear(&self) {
        self.sid.clear();
        self.ioids.clear();
    }

    fn unlist(&self, sid: u32, ioid: u32) {
        if let Some(mut ioids) = self.ioids.get_mut(&sid)
            && let Some(at) = ioids.iter().position(|&i| i == ioid)
        {
            ioids.swap_remove(at);
        }
    }
}

fn build_client_connection_validation(order: ByteOrder, credential: Credential<'_>) -> Vec<u8> {
    let mut payload = Vec::new();
    payload.put_u32(DEFAULT_BUFFER_SIZE, order);
    payload.put_u16(DEFAULT_REGISTRY_SIZE, order);
    payload.put_u16(0, order); // qos
    encode_string_into(credential.method(), order, &mut payload);

    // pvxs always reads a Variant payload after the auth method string —
    // even for "anonymous". Send the null-variant marker (0xFF) for
    // anonymous, or for "ca" the inline structure pvxs `buildCAMethod`
    // builds (client.cpp:513-516): user and host, no groups, which a server
    // derives from the account itself.
    if let Credential::Ca(Account { user, host }) = credential {
        payload.put_u8(0xFD);
        payload.put_u16(1, order);
        payload.put_u8(0x80);
        payload.put_u8(0x00);
        payload.put_u8(2); // fields
        payload.put_u8(0x04);
        payload.extend_from_slice(b"user");
        payload.put_u8(0x60); // string
        payload.put_u8(0x04);
        payload.extend_from_slice(b"host");
        payload.put_u8(0x60); // string
        crate::proto::encode_string_bytes_into(user.as_bytes(), order, &mut payload);
        crate::proto::encode_string_bytes_into(host.as_bytes(), order, &mut payload);
    } else {
        // Null variant — pvxs `readVariant` returns `Value()` for 0xFF.
        payload.put_u8(0xFF);
    }

    let h = PvaHeader::application(
        false,
        order,
        Command::ConnectionValidation.code(),
        payload.len() as u32,
    );
    let mut out = Vec::with_capacity(PvaHeader::SIZE + payload.len());
    h.write_into(&mut out);
    out.extend_from_slice(&payload);
    out
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::decode::try_parse_frame_role;
    use crate::proto::HeaderFlags;
    use tokio::io::AsyncReadExt;

    /// pvxs `buildCAMethod` stores the `osiGetUserName` and `gethostname`
    /// bytes (client.cpp:519-533); both go on the wire as they are.
    #[test]
    fn a_non_utf8_user_and_host_are_sent_byte_for_byte() {
        let account = Account {
            user: b"op\xff"[..].into(),
            host: b"h\xfe"[..].into(),
        };
        let reply = build_client_connection_validation(ByteOrder::Little, Credential::Ca(&account));
        assert!(
            reply.windows(7).any(|w| w == b"\x03op\xff\x02h\xfe"),
            "{reply:?}"
        );
    }

    /// pvxs `buildCAMethod` puts only `user` and `host` in the `ca` AuthZ
    /// (client.cpp:513-516), so no handshake waits on a group lookup.
    #[test]
    fn the_ca_authz_carries_only_user_and_host() {
        let request = validation_request(&["ca"]);
        let (frame, _) = try_parse_frame_role(&request, PeerRole::Client)
            .unwrap()
            .unwrap();
        let login = Login::own("op", "h");
        let reply =
            answer_connection_validation(ROUTER_PEER, &frame, ByteOrder::Little, &login).unwrap();
        assert!(
            reply.ends_with(b"\x02\x04user\x60\x04host\x60\x02op\x01h"),
            "{reply:?}"
        );
    }

    /// The ECHO cadence is pvxs's `max(1, min(15, tcpTimeout*3/8))` on the
    /// EFFECTIVE tcpTimeout (clientconn.cpp:163), not `CONN_TMO/2`. The two
    /// coincide in the interior (4/3 × 3/8 = 1/2) and part at the 15 s cap.
    fn heartbeat_interval_is(conn_tmo: &str, want: f64) {
        if own_process::rerun_with_env(&[("EPICS_PVA_CONN_TMO", conn_tmo)]) {
            return;
        }
        assert_eq!(
            heartbeat_interval(),
            epics_base_rs::runtime::time::duration_from_secs(want),
            "EPICS_PVA_CONN_TMO={conn_tmo}"
        );
    }

    /// Default 30 s → effective 40 s → pvxs's documented 15 s period.
    #[test]
    fn heartbeat_interval_of_the_default_conn_tmo_is_fifteen_seconds() {
        heartbeat_interval_is("30", 15.0);
    }

    /// Interior: 8 s → effective 10.667 s → 4 s.
    #[test]
    fn heartbeat_interval_inside_the_bounds_is_three_eighths_of_the_timeout() {
        heartbeat_interval_is("8", 4.0);
    }

    /// Above the cap: 100 s → effective 133 s → capped at 15 s, not 50 s.
    #[test]
    fn heartbeat_interval_is_capped_at_fifteen_seconds() {
        heartbeat_interval_is("100", 15.0);
    }

    /// Out-of-range CONN_TMO: effective timeout resets to 40 s, so the
    /// cadence is 15 s.
    #[test]
    fn heartbeat_interval_of_an_out_of_range_conn_tmo_is_fifteen_seconds() {
        heartbeat_interval_is("7e18", 15.0);
    }

    /// Floor: 1 s → effective 2 s → 0.75 s raw → floored at 1 s.
    #[test]
    fn heartbeat_interval_is_floored_at_one_second() {
        heartbeat_interval_is("1", 1.0);
    }

    /// pvxs `enforceTimeout` (config.cpp:373-391) runs on the SCALED
    /// tcpTimeout, so its upper reset fires for configured values that
    /// `parse_timeout` accepts (<= time_t::max) but whose 4/3-scaled form
    /// crosses time_t::max: 7e18 × 4/3 ≈ 9.33e18 >= 9.22e18 → 40 s, not a
    /// ~3e11-year window in which a dead server is never timed out.
    #[test]
    fn heartbeat_timeout_resets_out_of_range_conn_tmo_to_40s() {
        if own_process::rerun_with_env(&[("EPICS_PVA_CONN_TMO", "7e18")]) {
            return;
        }
        assert_eq!(
            heartbeat_timeout(),
            Duration::from_secs(40),
            "scaled CONN_TMO >= time_t::max must reset to pvxs's 40s default"
        );
    }

    /// `heartbeat_timeout` is the effective TCP idle-timeout owner: it
    /// scales the configured `EPICS_PVA_CONN_TMO` by pvxs `tmoScale` (4/3)
    /// and floors at 2s (`enforceTimeout`, config.cpp:373-391). A
    /// fractional CONN_TMO must scale from the full double, not a value
    /// truncated to integer seconds first. Boundaries: below the 2s
    /// effective floor, exactly at it, and above it.
    fn heartbeat_timeout_is(conn_tmo: &str, want: f64) {
        if own_process::rerun_with_env(&[("EPICS_PVA_CONN_TMO", conn_tmo)]) {
            return;
        }
        assert_eq!(
            heartbeat_timeout(),
            epics_base_rs::runtime::time::duration_from_secs(want),
            "EPICS_PVA_CONN_TMO={conn_tmo}"
        );
    }

    /// Below floor: 1.0 × 4/3 = 1.333 < 2 → clamped to 2s.
    #[test]
    fn heartbeat_timeout_below_the_floor_is_two_seconds() {
        heartbeat_timeout_is("1.0", 2.0);
    }

    /// At floor: 1.5 × 4/3 = 2.0 exactly.
    #[test]
    fn heartbeat_timeout_at_the_floor_is_two_seconds() {
        heartbeat_timeout_is("1.5", 2.0);
    }

    /// Above floor: 2.5 × 4/3 = 3.333…s, not 2 × 4/3 from a CONN_TMO
    /// truncated to whole seconds.
    #[test]
    fn heartbeat_timeout_scales_fractional_conn_tmo_above_the_floor() {
        heartbeat_timeout_is("2.5", 2.5 * 4.0 / 3.0);
    }

    fn build_message_payload(order: ByteOrder, ioid: u32, mtype: u8, msg: &str) -> Vec<u8> {
        let mut p = Vec::new();
        p.put_u32(ioid, order);
        p.put_u8(mtype);
        encode_string_into(msg, order, &mut p);
        p
    }

    /// pvxs `clientconn.cpp:303-313` logs "Trying to proceed w/o
    /// cred" and proceeds (`ready = true; createChannels()`) after a
    /// non-success CONNECTION_VALIDATED — the server refused the offered
    /// credentials but may still serve PVs anonymously. Only a malformed
    /// frame disconnects. `wait_for_validated` must return `Ok` on a
    /// non-success status.
    #[epics_macros_rs::epics_test]
    async fn wait_for_validated_proceeds_on_auth_refused() {
        let order = ByteOrder::Little;
        let mut payload = Vec::new();
        Status::error("auth refused").write_into(order, &mut payload);
        let mut frame = Vec::new();
        PvaHeader::application(
            true,
            order,
            Command::ConnectionValidated.code(),
            payload.len() as u32,
        )
        .write_into(&mut frame);
        frame.extend_from_slice(&payload);

        let mut reader = std::io::Cursor::new(frame);
        let mut rx = FrameRx::new(PeerRole::Client, None);
        let res = wait_for_validated(
            "127.0.0.1:5075".parse().unwrap(),
            &mut reader,
            &mut rx,
            &LivenessClock::System,
            &AtomicU64::new(LivenessClock::System.now_nanos()),
            Duration::from_secs(1),
        )
        .await;
        assert!(
            res.is_ok(),
            "non-success CONNECTION_VALIDATED must proceed anonymously (pvxs parity), got {res:?}"
        );
    }

    /// Frames that come in the read that brings CONNECTION_VALIDATED are
    /// routed with the server silent after them: here a staging buffer's
    /// worth of unclaimed CREATE_CHANNEL replies, each answered in order, the
    /// circuit left open.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn frames_read_with_connection_validated_are_routed_at_once() {
        use fact_budget::FACT_BUDGET;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let mut tail = validated(&[0xFF]);
        let each = unclaimed_create_reply(0).len();
        let rest = crate::frame_rx::STAGING - tail.len() - PvaHeader::SIZE;
        let (pings, pad) = ((rest / each) as u32, rest % each);
        // An application ECHO, which the client ignores, pads the write to
        // the buffer's size.
        PvaHeader::application(true, ByteOrder::Little, Command::Echo.code(), pad as u32)
            .write_into(&mut tail);
        tail.resize(tail.len() + pad, 0);
        for sid in 0..pings {
            tail.extend_from_slice(&unclaimed_create_reply(sid));
        }
        assert_eq!(tail.len(), crate::frame_rx::STAGING);

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let (mut sock, _) = listener.accept().await.unwrap();
            let mut first = Vec::new();
            PvaHeader::control(
                true,
                ByteOrder::Little,
                ControlCommand::SetByteOrder.code(),
                0,
            )
            .write_into(&mut first);
            first.extend_from_slice(&validation_request(&["anonymous"]));
            sock.write_all(&first).await.unwrap();
            read_validation_reply(&mut sock).await;
            sock.write_all(&tail).await.unwrap();
            let (mut answered, mut hdr) = (0, [0u8; PvaHeader::SIZE]);
            while answered < pings {
                sock.read_exact(&mut hdr)
                    .await
                    .expect("the client closed the circuit");
                let h = PvaHeader::decode(&mut std::io::Cursor::new(&hdr[..])).unwrap();
                if h.flags.is_control() {
                    continue;
                }
                let mut body = vec![0; h.payload_length as usize];
                sock.read_exact(&mut body).await.unwrap();
                if h.command == Command::DestroyChannel.code() {
                    let sid = u32::from_le_bytes(body[..4].try_into().unwrap());
                    assert_eq!(sid, answered, "answered out of order");
                    answered += 1;
                }
            }
            sock
        });
        let conn = ServerConn::connect_on(
            &crate::test_reactor(),
            addr,
            b"testuser",
            b"testhost",
            ConnConfig {
                tcp_timeout: FACT_BUDGET,
                max_message_size: None,
            },
            // Never advanced: no heartbeat or read deadline moves the circuit.
            LivenessClock::Manual(Arc::new(crate::liveness_clock::ManualClock::default())),
        )
        .await
        .expect("handshake must succeed");
        let _sock = tokio::time::timeout(FACT_BUDGET, server)
            .await
            .expect("the replies read with CONNECTION_VALIDATED were never answered")
            .unwrap();
        assert!(conn.is_alive(), "the circuit closed");
    }

    #[test]
    fn log_server_message_does_not_panic_on_well_formed_payloads() {
        for order in [ByteOrder::Little, ByteOrder::Big] {
            for mtype in [
                MessageType::Info as u8,
                MessageType::Warning as u8,
                MessageType::Error as u8,
                MessageType::Fatal as u8,
                99, // unknown
            ] {
                let payload = build_message_payload(order, 0xCAFEBABE, mtype, "hello world");
                log_server_message(&payload, order).expect("well-formed MESSAGE must decode");
            }
        }
    }

    /// pvxs `handle_MESSAGE` decodes ioid, mtype and the string, and throws on
    /// `!M.good()` (clientconn.cpp:454-455) — the dispatch catch then resets
    /// the bev. Every truncation is a decode fault, not something to swallow.
    #[test]
    fn log_server_message_faults_on_truncated_payload() {
        for payload in [
            &[][..],
            &[0x01][..],
            &[0u8; 4][..],                 // ioid only, no mtype
            &[0u8; 5][..],                 // ioid + mtype but no string
            &[0, 0, 0, 0, 1, 9, b'a'][..], // string claims 9 bytes, 1 follows
            &[0, 0, 0, 0, 1, 0xFF][..],    // null-string marker: faults in pvxs too
        ] {
            assert!(
                log_server_message(payload, ByteOrder::Little).is_err(),
                "a MESSAGE that does not decode must fault the circuit: {payload:?}"
            );
        }
    }

    /// Client half.
    /// pvxs client `handle_MESSAGE` maps the level through the same
    /// `mtype2level` as the server (clientconn.cpp:457, pvaproto.h:704-712):
    /// 0=Info, 1=Warn, 2=Err, default (Fatal=3 and every unknown value)=Crit.
    /// tracing has no Crit, so Err, Fatal, and unknown types all map to its
    /// highest level, error!. An unknown type must escalate to error!, not
    /// be downgraded to warn!.
    #[test]
    fn r0604_log_server_message_severity_matches_mtype2level() {
        use std::sync::{Arc, Mutex};
        use tracing::Level;
        use tracing_subscriber::layer::{Context, Layer};
        use tracing_subscriber::prelude::*;

        struct LevelCapture(Arc<Mutex<Vec<Level>>>);
        impl<S: tracing::Subscriber> Layer<S> for LevelCapture {
            fn on_event(&self, event: &tracing::Event<'_>, _ctx: Context<'_, S>) {
                self.0.lock().unwrap().push(*event.metadata().level());
            }
        }

        let order = ByteOrder::Little;
        let levels = Arc::new(Mutex::new(Vec::new()));
        let subscriber = tracing_subscriber::registry().with(LevelCapture(levels.clone()));
        tracing::subscriber::with_default(subscriber, || {
            for mtype in [
                MessageType::Info as u8,
                MessageType::Warning as u8,
                MessageType::Error as u8,
                MessageType::Fatal as u8,
                99u8, // unknown
            ] {
                let payload = build_message_payload(order, 0xCAFEBABE, mtype, "m");
                log_server_message(&payload, order).expect("well-formed MESSAGE must decode");
            }
        });

        let got = levels.lock().unwrap().clone();
        assert_eq!(
            got,
            vec![
                Level::INFO,
                Level::WARN,
                Level::ERROR,
                Level::ERROR,
                Level::ERROR,
            ],
            "server-MESSAGE mtypes Info/Warn/Err/Fatal/unknown must map to INFO/WARN/ERROR/ERROR/ERROR"
        );
    }

    const ROUTER_PEER: SocketAddr = SocketAddr::V4(std::net::SocketAddrV4::new(
        std::net::Ipv4Addr::LOCALHOST,
        5075,
    ));

    /// The bytes a circuit wrote: the socket takes every write whole.
    #[derive(Clone, Default)]
    struct Wire(Arc<Mutex<Vec<u8>>>);

    impl Wire {
        fn take(&self) -> Vec<u8> {
            std::mem::take(&mut *self.0.lock())
        }
    }

    impl tokio::io::AsyncWrite for Wire {
        fn poll_write(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
            buf: &[u8],
        ) -> std::task::Poll<std::io::Result<usize>> {
            std::task::Poll::Ready(self.get_mut().try_write(buf))
        }

        fn poll_flush(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            std::task::Poll::Ready(Ok(()))
        }

        fn poll_shutdown(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            std::task::Poll::Ready(Ok(()))
        }
    }

    impl CircuitWrite for Wire {
        fn writer_owns_stall(&self) -> bool {
            true
        }

        fn try_write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            self.0.lock().extend_from_slice(buf);
            Ok(buf.len())
        }
    }

    /// A socket that takes `room` bytes, then reports itself full.
    struct Gate {
        wire: Wire,
        room: Arc<std::sync::atomic::AtomicUsize>,
        /// How often a sender wrote.
        writes: Arc<std::sync::atomic::AtomicUsize>,
    }

    impl Gate {
        fn take(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            let n = buf.len().min(self.room.load(Ordering::SeqCst));
            if n == 0 {
                return Err(std::io::ErrorKind::WouldBlock.into());
            }
            self.room.fetch_sub(n, Ordering::SeqCst);
            self.wire.try_write(&buf[..n])
        }
    }

    impl tokio::io::AsyncWrite for Gate {
        fn poll_write(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
            buf: &[u8],
        ) -> std::task::Poll<std::io::Result<usize>> {
            match self.get_mut().take(buf) {
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => std::task::Poll::Pending,
                res => std::task::Poll::Ready(res),
            }
        }

        fn poll_flush(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            std::task::Poll::Ready(Ok(()))
        }

        fn poll_shutdown(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            std::task::Poll::Ready(Ok(()))
        }
    }

    impl CircuitWrite for Gate {
        fn writer_owns_stall(&self) -> bool {
            true
        }

        fn try_write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            self.writes.fetch_add(1, Ordering::SeqCst);
            self.take(buf)
        }

        fn try_write_vectored(&mut self, bufs: &[std::io::IoSlice<'_>]) -> std::io::Result<usize> {
            self.writes.fetch_add(1, Ordering::SeqCst);
            self.take(
                &bufs
                    .iter()
                    .flat_map(|b| b.iter().copied())
                    .collect::<Vec<_>>(),
            )
        }
    }

    /// An outbox over a [`Gate`] of `room` bytes.
    fn gated(room: usize) -> (Outbox, Wire, Arc<std::sync::atomic::AtomicUsize>) {
        let wire = Wire::default();
        let room = Arc::new(std::sync::atomic::AtomicUsize::new(room));
        let gate = Gate {
            wire: wire.clone(),
            room: room.clone(),
            writes: Arc::default(),
        };
        (Outbox::new(Box::new(gate), Arc::default()), wire, room)
    }

    /// An outbox with room for all, and how often it wrote.
    fn counted() -> (Outbox, Wire, Arc<std::sync::atomic::AtomicUsize>) {
        let wire = Wire::default();
        let writes = Arc::<std::sync::atomic::AtomicUsize>::default();
        let gate = Gate {
            wire: wire.clone(),
            room: Arc::new(usize::MAX.into()),
            writes: writes.clone(),
        };
        let outbox = Outbox::new(Box::new(gate), Arc::default());
        (outbox, wire, writes)
    }

    fn drain(outbox: &Outbox) -> std::task::Poll<std::io::Result<()>> {
        outbox.poll_drain(&mut std::task::Context::from_waker(std::task::Waker::noop()))
    }

    /// A frame the socket takes at once is on the wire when `send` returns,
    /// with no writer task to run.
    #[test]
    fn a_sender_writes_what_the_socket_takes() {
        let (outbox, wire, _) = gated(usize::MAX);
        assert!(outbox.send(b"first".to_vec()));
        assert!(outbox.send(b"second".to_vec()));
        assert_eq!(wire.take(), b"firstsecond");
        assert!(matches!(drain(&outbox), std::task::Poll::Ready(Ok(()))));
    }

    /// A frame the socket took only part of keeps its place: every frame
    /// sent after it waits behind it, though the socket has room again, and
    /// once the writer task has drained them a sender writes itself again.
    #[test]
    fn frames_after_a_short_write_wait_behind_it() {
        let (outbox, wire, room) = gated(3);
        assert!(outbox.send(b"AAAAAAAA".to_vec()));
        assert_eq!(wire.take(), b"AAA");
        room.store(usize::MAX, Ordering::SeqCst);
        assert!(outbox.send(b"BB".to_vec()));
        assert!(wire.take().is_empty(), "a frame went ahead of one waiting");
        assert!(matches!(drain(&outbox), std::task::Poll::Ready(Ok(()))));
        assert_eq!(wire.take(), b"AAAAABB");
        assert!(outbox.send(b"C".to_vec()));
        assert_eq!(wire.take(), b"C");
    }

    /// The writer task waits on a full socket with what it holds, and
    /// writes it, in order, once the socket takes it.
    #[test]
    fn a_full_socket_holds_the_writer_task() {
        let (outbox, wire, room) = gated(0);
        assert!(outbox.send(b"AB".to_vec()));
        assert!(outbox.send(b"CD".to_vec()));
        assert!(drain(&outbox).is_pending());
        room.store(3, Ordering::SeqCst);
        assert!(drain(&outbox).is_pending());
        assert_eq!(wire.take(), b"ABC");
        room.store(usize::MAX, Ordering::SeqCst);
        assert!(matches!(drain(&outbox), std::task::Poll::Ready(Ok(()))));
        assert_eq!(wire.take(), b"D");
    }

    /// Closing drops what waits and refuses what comes after, so with no
    /// write under way nothing is written once `close` returns, and the
    /// writer task ends.
    #[test]
    fn a_closed_outbox_writes_nothing() {
        let (outbox, wire, room) = gated(0);
        assert!(outbox.send(b"queued".to_vec()));
        outbox.close();
        room.store(usize::MAX, Ordering::SeqCst);
        assert!(!outbox.send(b"after".to_vec()));
        assert!(matches!(drain(&outbox), std::task::Poll::Ready(Err(_))));
        assert!(wire.take().is_empty());
    }

    /// What is sent while a read is routed goes out once the read is routed,
    /// in order behind what waited before it, and never if routing the read
    /// ended the circuit.
    #[test]
    fn frames_sent_while_a_read_is_routed_wait_for_it() {
        let (outbox, wire, room) = gated(1);
        assert!(outbox.send(b"before".to_vec()));
        let held = outbox.hold();
        room.store(usize::MAX, Ordering::SeqCst);
        assert!(outbox.send(b"during".to_vec()));
        assert!(matches!(drain(&outbox), std::task::Poll::Ready(Ok(()))));
        assert_eq!(wire.take(), b"before");
        held.release();
        assert_eq!(wire.take(), b"during");

        let faulted = outbox.hold();
        assert!(outbox.send(b"lost".to_vec()));
        drop(faulted);
        assert!(!outbox.is_open());
        assert!(wire.take().is_empty());
    }

    /// Frames held go out in one write per [`DRAIN_SLICES`] of them.
    #[test]
    fn held_frames_go_out_in_one_write() {
        for (frames, writes) in [(0, 0), (1, 1), (64, 1), (65, 2)] {
            let (outbox, wire, wrote) = counted();
            let held = outbox.hold();
            let sent: Vec<u8> = (0..frames).flat_map(|i| [i, i]).collect();
            for frame in sent.chunks(2) {
                assert!(outbox.send(frame.to_vec()));
            }
            held.release();
            assert_eq!(wire.take(), sent);
            assert_eq!(wrote.load(Ordering::SeqCst), writes, "{frames} frames");
        }
    }

    /// Of held frames the socket takes `room` bytes, wherever that ends in
    /// them: the rest, and a frame sent after, wait in order for the writer
    /// task, which is woken once.
    #[test]
    fn held_frames_a_socket_takes_part_of_keep_their_order() {
        let frames: [&[u8]; 4] = [b"AAA", b"B", b"CCCC", b"DD"];
        let all = frames.concat();
        for room in 0..=all.len() {
            let (outbox, wire, gate) = gated(room);
            let held = outbox.hold();
            for frame in frames {
                assert!(outbox.send(frame.to_vec()));
            }
            held.release();
            assert_eq!(wire.take(), all[..room]);
            let woken = std::pin::pin!(outbox.kick.notified())
                .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()));
            assert_eq!(woken.is_ready(), room < all.len(), "{room}");
            gate.store(usize::MAX, Ordering::SeqCst);
            assert!(outbox.send(b"after".to_vec()));
            assert!(matches!(drain(&outbox), std::task::Poll::Ready(Ok(()))));
            assert_eq!(wire.take(), [&all[room..], b"after"].concat(), "{room}");
        }
    }

    /// What is gathered while a read is routed waits for the read, and what
    /// was sent before the read ended waits for no gathering.
    #[test]
    fn a_gathering_waits_for_a_read_and_no_read_for_a_gathering() {
        for read_ends_first in [false, true] {
            let (outbox, wire, _) = gated(usize::MAX);
            let read = outbox.hold();
            assert!(outbox.send(b"A".to_vec()));
            let gathered = outbox.gather();
            assert!(gathered.send(b"B".to_vec()));
            if read_ends_first {
                read.release();
                assert_eq!(wire.take(), b"AB");
                assert!(gathered.send(b"C".to_vec()));
                assert!(wire.take().is_empty());
                drop(gathered);
                assert_eq!(wire.take(), b"C");
            } else {
                drop(gathered);
                assert!(outbox.send(b"C".to_vec()));
                assert!(wire.take().is_empty());
                read.release();
                assert_eq!(wire.take(), b"ABC");
            }
        }
    }

    /// Who gathers may be long: what another sends meanwhile, alone or
    /// gathered, goes out behind what is gathered, which it takes along.
    #[test]
    fn a_send_waits_for_no_gathering_of_another() {
        let (outbox, wire, _) = gated(usize::MAX);
        let (first, second) = (outbox.gather(), outbox.gather());
        assert!(outbox.send(b"A".to_vec()));
        assert_eq!(wire.take(), b"A");
        assert!(first.send(b"B".to_vec()));
        assert!(wire.take().is_empty());
        assert!(outbox.send(b"C".to_vec()));
        assert_eq!(wire.take(), b"BC");
        assert!(first.write());
        assert!(first.send(b"D".to_vec()) && second.send(b"E".to_vec()));
        drop(second);
        assert_eq!(wire.take(), b"DE");
        drop(first);
        assert!(wire.take().is_empty());
    }

    /// A circuit closed before who gathers has written drops what nobody took
    /// to write by then, and only that is refused.
    #[test]
    fn what_a_close_drops_of_a_gathering_is_refused() {
        for taken in [false, true] {
            let (outbox, wire, _) = gated(usize::MAX);
            assert!(outbox.send(b"before".to_vec()));
            let gathered = outbox.gather();
            assert!(gathered.send(b"A".to_vec()));
            if taken {
                assert!(outbox.send(b"B".to_vec()));
            }
            assert!(gathered.send(b"C".to_vec()));
            outbox.close();
            assert!(!gathered.send(b"after".to_vec()));
            assert_eq!(gathered.write(), taken);
            let went: &[u8] = if taken { b"beforeAB" } else { b"before" };
            assert_eq!(wire.take(), went);
        }
    }

    /// A read that ends the circuit takes what was gathered meanwhile with it.
    #[test]
    fn a_fault_in_a_read_drops_what_was_gathered() {
        let (outbox, wire, _) = gated(usize::MAX);
        let read = outbox.hold();
        let gathered = outbox.gather();
        assert!(gathered.send(b"lost".to_vec()));
        drop(read);
        assert!(!outbox.send(b"after".to_vec()));
        assert!(!gathered.write());
        assert!(wire.take().is_empty());
    }

    /// However a sender leaves while it gathers, its frames go out, and so
    /// does what is sent after.
    #[test]
    fn every_way_out_of_a_gathering_sends_what_it_gathered() {
        let (outbox, wire, _) = gated(usize::MAX);
        let left_early = |early: bool| {
            let gathered = outbox.gather();
            assert!(gathered.send(b"A".to_vec()));
            if early {
                return;
            }
            panic!("by design");
        };
        for early in [true, false] {
            let left = std::panic::AssertUnwindSafe(|| left_early(early));
            assert_eq!(std::panic::catch_unwind(left).is_ok(), early);
            assert_eq!(wire.take(), b"A");
            assert!(outbox.send(b"B".to_vec()));
            assert_eq!(wire.take(), b"B");
        }
    }

    /// Several requests behind an open place, or one with its DESTROY.
    #[test]
    fn requests_an_open_place_held_back_go_out_in_one_write() {
        const SID: u32 = 1;
        let op = |ioid| Op { ioid, sid: SID };
        for (last, destroy, sent) in [(2, false, 1), (2, true, 2), (4, false, 3)] {
            let (outbox, wire, writes) = counted();
            let circuit = Circuit {
                outbox: Arc::new(outbox),
                ..fresh_router().0
            };
            circuit.chan_stats.insert(SID, ChanStat::new("X"));
            let mut turns = circuit.turns().unwrap();
            turns.open(op(1), true);
            for ioid in 2..=last {
                circuit.ioid_to_sid.bind(ioid, SID);
                turns.open(op(ioid), true);
                assert!(
                    turns
                        .fill(op(ioid), vec![ioid as u8], Instant::now())
                        .is_none()
                );
            }
            if destroy {
                turns.waiting(2).unwrap().1.destroy = Some(vec![3]);
            }
            circuit.drop_turns(&mut turns, &[1]);
            assert!(wire.take().is_empty(), "written with the places locked");
            drop(turns);
            assert_eq!(wire.take(), [2, 3, 4][..sent]);
            assert_eq!(writes.load(Ordering::SeqCst), 1);
        }
    }

    /// Sends, holds, releases, a socket with little room and a writer task
    /// that runs now and then, in any order: the wire is what was sent.
    #[test]
    fn whatever_the_order_of_sends_and_holds_the_wire_is_what_was_sent() {
        let mut seed = 0x9e37_79b9_7f4a_7c15u64;
        let mut draw = move |n: u64| {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed % n
        };
        for _ in 0..2000 {
            let (outbox, wire, room) = gated(0);
            let (mut sent, mut got) = (Vec::new(), Vec::new());
            let (mut reads, mut gatherings) = (Vec::new(), Vec::<Gathered>::new());
            let mut byte = 0u8;
            for _ in 0..40 {
                match draw(6) {
                    0..=2 => {
                        let frame: Vec<u8> =
                            (0..=draw(5)).map(|i| byte.wrapping_add(i as u8)).collect();
                        byte = byte.wrapping_add(frame.len() as u8);
                        sent.extend_from_slice(&frame);
                        let by = draw(gatherings.len() as u64 + 1) as usize;
                        assert!(match gatherings.get(by) {
                            Some(gathered) => gathered.send(frame),
                            None => outbox.send(frame),
                        });
                    }
                    3 => match (draw(4), reads.len(), gatherings.len()) {
                        (0, ..) => reads.push(outbox.hold()),
                        (1, ..) => gatherings.push(outbox.gather()),
                        (2, n @ 1.., _) => reads.swap_remove(draw(n as u64) as usize).release(),
                        (3, _, n @ 1..) => drop(gatherings.swap_remove(draw(n as u64) as usize)),
                        _ => {}
                    },
                    4 => room.store(draw(12) as usize, Ordering::SeqCst),
                    _ => drop(drain(&outbox)),
                }
                got.append(&mut wire.take());
                assert!(sent.starts_with(&got));
            }
            reads.into_iter().for_each(Held::release);
            drop(gatherings);
            room.store(usize::MAX, Ordering::SeqCst);
            assert!(matches!(drain(&outbox), std::task::Poll::Ready(Ok(()))));
            got.append(&mut wire.take());
            assert_eq!(got, sent);
        }
    }

    /// A socket its peer has reset.
    struct Reset;

    impl tokio::io::AsyncWrite for Reset {
        fn poll_write(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
            _buf: &[u8],
        ) -> std::task::Poll<std::io::Result<usize>> {
            std::task::Poll::Ready(Err(std::io::ErrorKind::ConnectionReset.into()))
        }
        fn poll_flush(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            std::task::Poll::Ready(Ok(()))
        }
        fn poll_shutdown(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            std::task::Poll::Ready(Ok(()))
        }
    }

    impl CircuitWrite for Reset {
        fn writer_owns_stall(&self) -> bool {
            true
        }
        fn try_write(&mut self, _buf: &[u8]) -> std::io::Result<usize> {
            Err(std::io::ErrorKind::ConnectionReset.into())
        }
    }

    type Act = Box<dyn FnMut(&[u8]) -> std::io::Result<usize> + Send>;

    /// A socket whose every write is `Act`, a flush one of no bytes.
    struct Acting(Act);

    impl tokio::io::AsyncWrite for Acting {
        fn poll_write(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
            buf: &[u8],
        ) -> std::task::Poll<std::io::Result<usize>> {
            match self.get_mut().0(buf) {
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => std::task::Poll::Pending,
                res => std::task::Poll::Ready(res),
            }
        }
        fn poll_flush(
            self: std::pin::Pin<&mut Self>,
            cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            tokio::io::AsyncWrite::poll_write(self, cx, &[]).map_ok(drop)
        }
        fn poll_shutdown(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            std::task::Poll::Ready(Ok(()))
        }
    }

    impl CircuitWrite for Acting {
        fn writer_owns_stall(&self) -> bool {
            true
        }
        fn try_write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            self.0(buf)
        }
        fn try_write_vectored(&mut self, bufs: &[std::io::IoSlice<'_>]) -> std::io::Result<usize> {
            self.0(&bufs.iter().flat_map(|b| b.to_vec()).collect::<Vec<_>>())
        }
    }

    /// An outbox whose socket runs `act`, given the outbox, the number of the
    /// write and its bytes, in the middle of each write; what it wrote; and
    /// the socket, alive as long as the outbox or a writer has it.
    fn acting(
        mut act: impl FnMut(&Outbox, usize, &[u8]) -> std::io::Result<usize> + Send + 'static,
    ) -> (Arc<Outbox>, Wire, std::sync::Weak<()>) {
        let (wire, socket) = (Wire::default(), Arc::new(()));
        let (mut written, alive) = (wire.clone(), Arc::downgrade(&socket));
        let outbox = Arc::new_cyclic(|outbox: &std::sync::Weak<Outbox>| {
            let (outbox, mut number) = (outbox.clone(), 0);
            let write = move |buf: &[u8]| {
                let _ = &socket;
                number += 1;
                let n = act(&outbox.upgrade().unwrap(), number, buf)?;
                written.try_write(&buf[..n])
            };
            Outbox::new(Box::new(Acting(Box::new(write))), Arc::default())
        });
        (outbox, wire, alive)
    }

    fn kicked(outbox: &Outbox) -> bool {
        std::pin::pin!(outbox.kick.notified())
            .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()))
            .is_ready()
    }

    /// The outbox is not locked across a write, and a frame sent then, up to
    /// the last moment, is written by who writes, behind what they had.
    #[test]
    fn a_frame_left_during_a_write_is_written_by_who_writes() {
        let (outbox, wire, _) = acting(|outbox, number, buf| {
            assert!(outbox.state.try_lock().is_some(), "written under the lock");
            if number == 1 {
                assert!(outbox.send(b"left".to_vec()));
                assert!(outbox.send(b"too".to_vec()));
            }
            Ok(buf.len())
        });
        assert!(outbox.send(b"first".to_vec()));
        assert_eq!(wire.take(), b"firstlefttoo");
        assert!(!kicked(&outbox));
        assert!(outbox.send(b"next".to_vec()));
        assert_eq!(wire.take(), b"next");
    }

    /// No frame is left lying however senders meet: with no writer task to
    /// come unless it is woken, all is written each time they have returned.
    #[test]
    fn no_frame_is_left_lying_as_a_writer_stops() {
        const SENDERS: u8 = 4;
        const ROUNDS: u32 = 10_000;
        let (outbox, wire, _) = counted();
        let round = std::sync::Barrier::new(SENDERS as usize);
        let lying = std::sync::atomic::AtomicUsize::new(0);
        let send = |sender: u8| {
            for i in 0..ROUNDS {
                let frame = [&[sender], &i.to_be_bytes()[..]].concat();
                round.wait();
                for _ in 0..i * (u32::from(sender) + 1) % 61 {
                    std::hint::spin_loop();
                }
                let gathered = (i % 7 == 0).then(|| outbox.gather());
                let read = (sender == 0 && i % 5 == 0).then(|| outbox.hold());
                assert!(match &gathered {
                    Some(gathered) => gathered.send(frame),
                    None => outbox.send(frame),
                });
                drop(gathered);
                if let Some(read) = read {
                    read.release();
                }
                if round.wait().is_leader() {
                    if kicked(&outbox) {
                        assert!(drain(&outbox).is_ready());
                    }
                    lying.fetch_add(outbox.state.lock().waiting.len(), Ordering::SeqCst);
                }
            }
        };
        std::thread::scope(|s| {
            for sender in 0..SENDERS {
                s.spawn(move || send(sender));
            }
        });
        assert_eq!(lying.into_inner(), 0);
        let mut next = [0u32; SENDERS as usize];
        for frame in wire.take().chunks(5) {
            let (sender, i) = (frame[0] as usize, &frame[1..]);
            assert_eq!(i, next[sender].to_be_bytes(), "of sender {sender}");
            next[sender] += 1;
        }
        assert_eq!(next, [ROUNDS; SENDERS as usize]);
    }

    /// A sender others keep busy stops at its number of writes: the writer
    /// task is woken for the rest, and writes it in order.
    #[test]
    fn a_sender_at_its_limit_hands_over_to_the_writer_task() {
        const LAST: usize = SENDER_WRITES + 5;
        let (outbox, wire, _) = acting(|outbox, number, buf| {
            if number < LAST {
                assert!(outbox.send(vec![number as u8]));
            }
            Ok(buf.len())
        });
        let all: Vec<u8> = (0..LAST as u8).collect();
        assert!(outbox.send(vec![0]));
        assert_eq!(wire.take(), all[..SENDER_WRITES]);
        assert!(kicked(&outbox));
        assert!(matches!(drain(&outbox), std::task::Poll::Ready(Ok(()))));
        assert_eq!(wire.take(), all[SENDER_WRITES..]);
        assert!(outbox.send(b"next".to_vec()));
        assert_eq!(wire.take(), b"next");
    }

    /// A frame sent while the writer task flushes, its last write done, is
    /// written by it: the sender leaves it there and wakes nobody.
    #[test]
    fn a_frame_left_during_the_last_flush_is_written_by_the_writer_task() {
        let (outbox, wire, _) = acting(|outbox, number, buf| {
            if number == 1 {
                return Err(std::io::ErrorKind::WouldBlock.into());
            }
            if number == 3 {
                assert!(buf.is_empty(), "not the flush");
                assert!(outbox.send(b"left".to_vec()));
            }
            Ok(buf.len())
        });
        assert!(outbox.send(b"first".to_vec()));
        assert!(kicked(&outbox));
        assert!(matches!(drain(&outbox), std::task::Poll::Ready(Ok(()))));
        assert_eq!(wire.take(), b"firstleft");
        assert!(!kicked(&outbox));
        assert!(outbox.send(b"next".to_vec()));
        assert_eq!(wire.take(), b"next");
    }

    /// A write that fails ends the circuit and its socket. The sender is
    /// refused only if nothing of its own frame went out.
    #[test]
    fn a_write_that_fails_refuses_only_a_frame_none_of_which_went() {
        for (takes, sent) in [(0, false), (1, true), (5, true)] {
            let (outbox, wire, socket) = acting(move |outbox, number, _| {
                assert!(outbox.send(b"left".to_vec()));
                if number == 1 && takes > 0 {
                    return Ok(takes);
                }
                Err(std::io::ErrorKind::ConnectionReset.into())
            });
            assert_eq!(outbox.send(b"frame".to_vec()), sent, "{takes}");
            assert_eq!(wire.take(), b"frame"[..takes]);
            assert!(!outbox.is_open() && outbox.ended.is_cancelled());
            assert_eq!(socket.strong_count(), 0, "the socket is still open");
        }
    }

    /// The same for what is sent with the places locked, though that is
    /// written only after.
    #[test]
    fn a_failed_write_refuses_what_was_sent_in_turn() {
        for closes_first in [false, true] {
            let (failing, _, _) = acting(|_, _, _| Err(std::io::ErrorKind::ConnectionReset.into()));
            let circuit = Circuit {
                outbox: failing,
                ..fresh_router().0
            };
            let turns = circuit.turns().unwrap();
            assert!(turns.sent.send(b"frame".to_vec()));
            if closes_first {
                circuit.outbox.close();
            }
            assert!(matches!(turns.write(), Err(PvaError::Disconnected)));
            assert!(!circuit.outbox.is_open());
        }
    }

    /// A circuit closed during a write writes nothing more, and who writes
    /// shuts the socket.
    #[test]
    fn a_close_during_a_write_ends_it_there() {
        for retires in [false, true] {
            let (outbox, wire, socket) = acting(move |outbox, _, buf| {
                assert!(outbox.send(b"left".to_vec()));
                if retires {
                    assert!(outbox.retire().is_none());
                } else {
                    outbox.close();
                }
                Ok(buf.len())
            });
            assert!(outbox.send(b"frame".to_vec()), "it went out");
            assert_eq!(wire.take(), b"frame");
            assert_eq!(socket.strong_count(), 0, "the socket is still open");
            assert!(!outbox.send(b"after".to_vec()));
            assert!(matches!(drain(&outbox), std::task::Poll::Ready(Err(_))));
        }
    }

    /// A panic in a write, a sender's or the writer task's, ends the circuit.
    #[test]
    fn a_panic_during_a_write_ends_the_circuit() {
        for in_task in [false, true] {
            let (outbox, _, socket) = acting(move |_, number, _| {
                if in_task && number == 1 {
                    return Err(std::io::ErrorKind::WouldBlock.into());
                }
                panic!("by design");
            });
            if in_task {
                assert!(outbox.send(b"waits".to_vec()));
            }
            let write = std::panic::AssertUnwindSafe(|| {
                if in_task {
                    drop(drain(&outbox));
                } else {
                    outbox.send(b"frame".to_vec());
                }
            });
            assert!(std::panic::catch_unwind(write).is_err());
            assert!(!outbox.is_open() && outbox.ended.is_cancelled());
            assert_eq!(socket.strong_count(), 0, "the socket is still open");
            assert!(!outbox.send(b"after".to_vec()));
        }
    }

    /// A sender's own write that fails takes the circuit down before the
    /// sender returns, so nobody is refused on one that reads as alive.
    #[test]
    fn a_failed_send_shuts_the_circuit() {
        let outbox = Outbox::new(Box::new(Reset), Arc::default());
        assert!(outbox.is_open());
        assert!(!outbox.send(b"lost".to_vec()));
        assert!(!outbox.is_open());
        assert!(outbox.ended.is_cancelled());
        assert!(!outbox.send(b"after".to_vec()));
        assert!(matches!(drain(&outbox), std::task::Poll::Ready(Err(_))));
    }

    /// The same for a frame held while a read was routed.
    #[test]
    fn a_failed_release_shuts_the_circuit() {
        let outbox = Outbox::new(Box::new(Reset), Arc::default());
        let held = outbox.hold();
        assert!(outbox.send(b"held".to_vec()));
        assert!(outbox.is_open());
        held.release();
        assert!(!outbox.is_open());
        assert!(outbox.ended.is_cancelled());
    }

    /// A client of `server` whose ops wait up to `FACT_BUDGET`, and which gives
    /// a silent circuit up only later: no op is answered through that.
    #[cfg(tokio_backend)]
    fn patient_client(
        server: &crate::server_native::PvaServer,
    ) -> crate::client_native::context::PvaClient {
        crate::client_native::context::PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(fact_budget::FACT_BUDGET)
            .tcp_timeout(fact_budget::FACT_BUDGET * 2)
            .build()
    }

    /// Gives a circuit at rest another socket, for its own.
    #[cfg(tokio_backend)]
    fn change_socket(
        outbox: &Outbox,
        writer: impl CircuitWrite + 'static,
    ) -> Box<dyn CircuitWrite> {
        match &mut outbox.state.lock().half {
            Place::Idle(half) => std::mem::replace(&mut half.writer, Box::new(writer)),
            _ => panic!("the circuit is writing"),
        }
    }

    /// A sender in the middle of its write.
    #[cfg(tokio_backend)]
    pub(crate) struct WriteUnderWay {
        conn: Arc<ServerConn>,
        socket: Box<dyn CircuitWrite>,
        fails: std::sync::mpsc::Sender<()>,
        sender: std::thread::JoinHandle<bool>,
    }

    #[cfg(tokio_backend)]
    impl WriteUnderWay {
        pub(crate) fn on(conn: Arc<ServerConn>) -> Self {
            let (fails, failed) = std::sync::mpsc::channel();
            let (begins, begun) = std::sync::mpsc::channel();
            let write = move |_: &[u8]| {
                begins.send(()).unwrap();
                failed.recv().unwrap();
                Err(std::io::ErrorKind::ConnectionReset.into())
            };
            let socket = change_socket(&conn.circuit.outbox, Acting(Box::new(write)));
            let sender = std::thread::spawn({
                let conn = conn.clone();
                move || conn.circuit.outbox.send(b"frame".to_vec())
            });
            begun.recv().unwrap();
            Self {
                conn,
                socket,
                fails,
                sender,
            }
        }

        /// How many frames others left the sender.
        pub(crate) fn left(&self) -> usize {
            self.conn.circuit.outbox.state.lock().waiting.len()
        }

        pub(crate) fn fail(self) {
            self.fails.send(()).unwrap();
            assert!(!self.sender.join().unwrap());
            drop(self.socket);
        }
    }

    /// A GET whose circuit the peer reset, sent before the client's own tasks
    /// have seen it, is answered over a new circuit.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_get_on_a_reset_circuit_is_answered_over_a_new_one() {
        use crate::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Scalar(ScalarType::Double),
            PvField::Scalar(ScalarValue::Double(1.0)),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add("RESET:PV", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = patient_client(&server);
        client.pvget("RESET:PV").await.expect("the first GET");
        let channel = client.channel("RESET:PV").await.unwrap();
        let (first, _) = channel.ensure_active().await.unwrap();

        change_socket(&first.circuit.outbox, Reset);
        let read = client.pvget("RESET:PV").await;
        assert!(read.is_ok(), "{read:?}");
        let (second, _) = channel.ensure_active().await.unwrap();
        assert_ne!(first.id(), second.id());
    }

    /// A put is refused unsent only if its frame did not go out: not when the
    /// circuit dies behind the frame, before the send returns.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_put_that_went_out_is_not_refused_as_unsent() {
        use crate::client_native::ops_v2::PutLeaf;
        use crate::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        /// A socket that takes one frame, its circuit dead by the time it has.
        struct LastFrame(Arc<AtomicBool>);

        impl tokio::io::AsyncWrite for LastFrame {
            fn poll_write(
                self: std::pin::Pin<&mut Self>,
                _cx: &mut std::task::Context<'_>,
                _buf: &[u8],
            ) -> std::task::Poll<std::io::Result<usize>> {
                std::task::Poll::Ready(Err(std::io::ErrorKind::ConnectionReset.into()))
            }
            fn poll_flush(
                self: std::pin::Pin<&mut Self>,
                _cx: &mut std::task::Context<'_>,
            ) -> std::task::Poll<std::io::Result<()>> {
                std::task::Poll::Ready(Ok(()))
            }
            fn poll_shutdown(
                self: std::pin::Pin<&mut Self>,
                _cx: &mut std::task::Context<'_>,
            ) -> std::task::Poll<std::io::Result<()>> {
                std::task::Poll::Ready(Ok(()))
            }
        }

        impl CircuitWrite for LastFrame {
            fn writer_owns_stall(&self) -> bool {
                true
            }
            fn try_write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
                self.0.store(false, Ordering::SeqCst);
                Ok(buf.len())
            }
        }

        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Structure {
                struct_id: String::new(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(crate::pvdata::PvStructure {
                struct_id: String::new(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add("LAST:PV", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = patient_client(&server);
        let fields = [("value".to_owned(), PutLeaf::Str("2".into()))];
        for onto_present in [false, true] {
            let op = client.pvput_begin("LAST:PV", None, onto_present).await;
            let op = op.expect("a PUT");
            let channel = client.channel("LAST:PV").await.unwrap();
            let (conn, _) = channel.ensure_active().await.unwrap();
            let outbox = &conn.circuit.outbox;
            change_socket(outbox, LastFrame(outbox.open.clone()));
            let sent = if onto_present {
                op.send_fields_onto_present(&fields).await
            } else {
                op.send_fields_typed(&fields).await
            };
            assert!(!outbox.is_open(), "{onto_present}: nothing was written");
            assert!(sent.is_ok(), "{onto_present}: refused, but it went out");
            conn.close();
        }
    }

    /// A circuit with no tasks, and what its outbox writes.
    fn fresh_router() -> (Circuit, Wire) {
        let wire = Wire::default();
        let circuit = Circuit {
            outbox: Arc::new(Outbox::new(Box::new(wire.clone()), Arc::default())),
            route_gate: Arc::default(),
            by_ioid: Arc::default(),
            by_cid: Arc::default(),
            by_sid_close: Arc::default(),
            ioid_to_sid: Arc::default(),
            ioid_to_cmd: Arc::default(),
            op_introspection: Arc::default(),
            chan_stats: Arc::default(),
            retired: Mutex::default(),
            line: Arc::default(),
            unreadable: OnceLock::new(),
            fence: DeliveryFence::new(),
        };
        (circuit, wire)
    }

    #[test]
    fn destroy_channel_fires_registered_close_signal() {
        let (circuit, _) = fresh_router();
        let Circuit { by_sid_close, .. } = &circuit;
        let flag = Arc::new(Binding::default());
        let sid = 0xDEADBEEFu32;
        by_sid_close.insert(sid, flag.clone());

        let order = ByteOrder::Little;
        let mut payload = Vec::new();
        payload.put_u32(sid, order);
        payload.put_u32(0x1234, order); // cid
        let header = PvaHeader::application(
            true,
            order,
            Command::DestroyChannel.code(),
            payload.len() as u32,
        );
        let frame = Frame {
            header,
            payload: payload.into(),
        };

        route_frame(frame, ROUTER_PEER, &circuit).expect("a well-formed frame routes");
        assert!(flag.is_destroyed());
        assert!(!by_sid_close.contains_key(&sid));
    }

    /// A server-initiated `CMD_DESTROY_CHANNEL` must also drop the destroyed
    /// SID's `ClientReport` (`chan_stats`) entry, matching pvxs
    /// `Channel::disconnect()` doing `chanBySID.erase(sid)` (src/client.cpp:170),
    /// so a report taken before the next state transition does not list the
    /// destroyed channel.
    #[test]
    fn destroy_channel_removes_chan_stats_report_entry() {
        let (circuit, _) = fresh_router();
        let Circuit {
            by_sid_close,
            chan_stats,
            ..
        } = &circuit;
        let sid = 9u32;
        // A live channel with accumulated report counters.
        let old = ChanStat::new("OLD:PV");
        old.count_rx(123);
        old.count_tx(456);
        chan_stats.insert(sid, old);
        let flag = Arc::new(Binding::default());
        by_sid_close.insert(sid, flag.clone());

        let order = ByteOrder::Little;
        let mut payload = Vec::new();
        payload.put_u32(sid, order);
        payload.put_u32(0x1234, order); // cid
        let header = PvaHeader::application(
            true,
            order,
            Command::DestroyChannel.code(),
            payload.len() as u32,
        );
        route_frame(
            Frame {
                header,
                payload: payload.into(),
            },
            ROUTER_PEER,
            &circuit,
        )
        .expect("a well-formed frame routes");

        // pvxs erases chanBySID[sid]: the report no longer lists the channel.
        assert!(
            !chan_stats.contains_key(&sid),
            "server DESTROY_CHANNEL must drop the channel's report entry"
        );

        // Same-connection SID reuse: the channel now on the SID registers
        // its own counters (`register_channel`).
        chan_stats.insert(sid, ChanStat::new("NEW:PV"));
        let reused = chan_stats.get(&sid).unwrap();
        assert_eq!(reused.name, "NEW:PV", "reused SID must take the new name");
        assert_eq!(reused.rx.load(Ordering::Relaxed), 0, "reused SID rx zeroed");
        assert_eq!(reused.tx.load(Ordering::Relaxed), 0, "reused SID tx zeroed");
    }

    /// `flag.store(true)` for the destroyed sid must run together with
    /// the `by_sid_close` removal so a concurrent re-register can't
    /// observe a torn state. With DashMap we get per-shard atomicity
    /// for the remove + the subsequent flag.store; both are observed
    /// before route_frame returns.
    #[test]
    fn destroy_critical_section_completes_before_route_frame_returns() {
        let (circuit, _) = fresh_router();
        let Circuit { by_sid_close, .. } = &circuit;
        let flag = Arc::new(Binding::default());
        let sid = 7u32;
        by_sid_close.insert(sid, flag.clone());
        let mut payload = Vec::new();
        payload.put_u32(sid, ByteOrder::Little);
        payload.put_u32(0x1234, ByteOrder::Little); // cid
        let header = PvaHeader::application(
            true,
            ByteOrder::Little,
            Command::DestroyChannel.code(),
            payload.len() as u32,
        );
        route_frame(
            Frame {
                header,
                payload: payload.into(),
            },
            ROUTER_PEER,
            &circuit,
        )
        .expect("a well-formed frame routes");
        assert!(!by_sid_close.contains_key(&sid));
        assert!(flag.is_destroyed());
    }

    /// When a destroyed SID's op is woken, its channel already reads as
    /// destroyed and the SID's sends are refused, as pvxs spoils the SID
    /// before any op's `disconnected` (`client.cpp:188-203`). The waker
    /// runs inside the sender's drop, so it sees the state at the wake.
    #[test]
    fn a_destroyed_sids_op_is_woken_after_its_channel_is_marked() {
        use parking_lot::Mutex;
        use std::future::Future;
        use std::task::{Context, Poll, Wake, Waker};
        struct AtWake {
            destroyed: Arc<Binding>,
            chan_stats: Arc<DashMap<u32, Arc<ChanStat>>>,
            sid: u32,
            seen: Mutex<Option<(bool, bool)>>,
        }
        impl Wake for AtWake {
            fn wake(self: Arc<Self>) {
                self.wake_by_ref();
            }
            fn wake_by_ref(self: &Arc<Self>) {
                *self.seen.lock() = Some((
                    self.destroyed.is_destroyed(),
                    self.chan_stats.contains_key(&self.sid),
                ));
            }
        }

        let (circuit, _) = fresh_router();
        let Circuit {
            by_ioid,
            by_sid_close,
            ioid_to_sid,
            chan_stats,
            ..
        } = &circuit;
        let (sid, ioid) = (11u32, 1100u32);
        chan_stats.insert(sid, ChanStat::new("B78:PV"));
        let destroyed = Arc::new(Binding::default());
        by_sid_close.insert(sid, destroyed.clone());
        let (tx, mut rx) = oneshot::channel::<Reply>();
        by_ioid.insert(
            ioid,
            IoidSlot::Gpr(GprOp::new(true, ReplyTo::Each(VecDeque::from([tx])))),
        );
        ioid_to_sid.bind(ioid, sid);
        let at_wake = Arc::new(AtWake {
            destroyed,
            chan_stats: chan_stats.clone(),
            sid,
            seen: Mutex::new(None),
        });
        let waker = Waker::from(at_wake.clone());
        assert!(
            std::pin::Pin::new(&mut rx)
                .poll(&mut Context::from_waker(&waker))
                .is_pending()
        );

        let mut payload = Vec::new();
        payload.put_u32(sid, ByteOrder::Little);
        payload.put_u32(0x1234, ByteOrder::Little); // cid
        let header = PvaHeader::application(
            true,
            ByteOrder::Little,
            Command::DestroyChannel.code(),
            payload.len() as u32,
        );
        route_frame(
            Frame {
                header,
                payload: payload.into(),
            },
            ROUTER_PEER,
            &circuit,
        )
        .expect("a well-formed frame routes");
        assert_eq!(
            *at_wake.seen.lock(),
            Some((true, false)),
            "(destroyed, send gate open) when the op was woken"
        );
        assert!(matches!(
            std::pin::Pin::new(&mut rx).poll(&mut Context::from_waker(&waker)),
            Poll::Ready(Err(_))
        ));
    }

    /// A server's DESTROY_CHANNEL for a live SID is answered with
    /// DESTROY_CHANNEL(sid, cid) (pvxs `client.cpp:176-186`); the server's
    /// reply to that answer names a SID no longer live and is not answered,
    /// so the exchange ends there. The answer counts in the channel's tx
    /// (`client.cpp:185`).
    #[test]
    fn a_server_destroy_is_answered_once() {
        let (circuit, written) = fresh_router();
        let Circuit {
            by_sid_close,
            chan_stats,
            ..
        } = &circuit;
        let (sid, cid) = (12u32, 0x1234u32);
        let stats = ChanStat::new("B76:PV");
        chan_stats.insert(sid, stats.clone());
        by_sid_close.insert(sid, Arc::new(Binding::default()));
        let destroy = || {
            let mut payload = Vec::new();
            payload.put_u32(sid, ByteOrder::Little);
            payload.put_u32(cid, ByteOrder::Little);
            let header = PvaHeader::application(
                true,
                ByteOrder::Little,
                Command::DestroyChannel.code(),
                payload.len() as u32,
            );
            Frame {
                header,
                payload: payload.into(),
            }
        };
        for _ in 0..2 {
            route_frame(destroy(), ROUTER_PEER, &circuit).expect("a well-formed frame routes");
        }
        let codec = crate::codec::PvaCodec { big_endian: false };
        assert_eq!(
            written.take(),
            codec.build_destroy_channel(sid, cid),
            "answered once: the DESTROY for a SID no longer live is not"
        );
        assert_eq!(
            stats.tx.load(Ordering::Relaxed),
            (PvaHeader::SIZE + 8) as u64
        );
    }

    /// route_frame on `CMD_DESTROY_CHANNEL` must also drop every
    /// in-flight op's frame sender whose ioid maps to the destroyed
    /// sid. Without this, blocked oneshot/stream awaits hang forever.
    #[test]
    fn destroy_channel_drops_associated_ioid_streams() {
        let (circuit, _) = fresh_router();
        let Circuit {
            by_ioid,
            by_sid_close,
            ioid_to_sid,
            ..
        } = &circuit;
        let sid = 42u32;
        let other_sid = 99u32;

        // Register two streams on the destroyed sid + one on another sid.
        let (tx_a, mut rx_a) = mpsc::unbounded_channel::<Reply>();
        let (tx_b, mut rx_b) = mpsc::unbounded_channel::<Reply>();
        let (tx_c, mut rx_c) = mpsc::unbounded_channel::<Reply>();
        by_ioid.insert(
            1001,
            IoidSlot::Gpr(GprOp::new(false, ReplyTo::Stream(tx_a))),
        );
        ioid_to_sid.bind(1001, sid);
        by_ioid.insert(
            1002,
            IoidSlot::Gpr(GprOp::new(false, ReplyTo::Stream(tx_b))),
        );
        ioid_to_sid.bind(1002, sid);
        by_ioid.insert(
            1003,
            IoidSlot::Gpr(GprOp::new(false, ReplyTo::Stream(tx_c))),
        );
        ioid_to_sid.bind(1003, other_sid);
        by_sid_close.insert(sid, Arc::new(Binding::default()));

        let mut payload = Vec::new();
        payload.put_u32(sid, ByteOrder::Little);
        payload.put_u32(0x1234, ByteOrder::Little); // cid
        let header = PvaHeader::application(
            true,
            ByteOrder::Little,
            Command::DestroyChannel.code(),
            payload.len() as u32,
        );
        route_frame(
            Frame {
                header,
                payload: payload.into(),
            },
            ROUTER_PEER,
            &circuit,
        )
        .expect("a well-formed frame routes");

        assert!(
            rx_a.try_recv().is_err(),
            "ioid 1001 stream should be closed"
        );
        assert!(
            rx_b.try_recv().is_err(),
            "ioid 1002 stream should be closed"
        );
        assert!(matches!(
            rx_c.try_recv(),
            Err(mpsc::error::TryRecvError::Empty)
        ));
        for ioid in [1001u32, 1002] {
            assert!(matches!(
                by_ioid.get(&ioid).as_deref(),
                Some(IoidSlot::Ended)
            ));
        }
        assert!(matches!(
            by_ioid.get(&1003).as_deref(),
            Some(IoidSlot::Gpr(_))
        ));
        assert!(ioid_to_sid.sid_of(1001).is_none());
        assert!(ioid_to_sid.sid_of(1003).is_some());
    }

    /// `CMD_DESTROY_CHANNEL` unbinds each IOID of the destroyed sid and
    /// drops its command expectation, leaving a slot that routes nothing.
    #[test]
    fn destroy_channel_drops_ioid_to_cmd_entries() {
        let (circuit, _) = fresh_router();
        let Circuit {
            by_ioid,
            by_sid_close,
            ioid_to_sid,
            ioid_to_cmd,
            ..
        } = &circuit;
        let sid = 42u32;
        let other_sid = 99u32;

        // Register ops on the destroyed sid + one on another sid, each
        // with a command expectation in `ioid_to_cmd` exactly as
        // `register_ioid_twoshot` does.
        let (tx_a, _rx_a) = mpsc::unbounded_channel::<Reply>();
        let (tx_b, _rx_b) = mpsc::unbounded_channel::<Reply>();
        let (tx_c, _rx_c) = mpsc::unbounded_channel::<Reply>();
        by_ioid.insert(
            2001,
            IoidSlot::Gpr(GprOp::new(false, ReplyTo::Stream(tx_a))),
        );
        ioid_to_sid.bind(2001, sid);
        ioid_to_cmd.insert(2001, Command::Get.code());
        by_ioid.insert(
            2002,
            IoidSlot::Gpr(GprOp::new(false, ReplyTo::Stream(tx_b))),
        );
        ioid_to_sid.bind(2002, sid);
        ioid_to_cmd.insert(2002, Command::Monitor.code());
        by_ioid.insert(
            2003,
            IoidSlot::Gpr(GprOp::new(false, ReplyTo::Stream(tx_c))),
        );
        ioid_to_sid.bind(2003, other_sid);
        ioid_to_cmd.insert(2003, Command::Get.code());
        by_sid_close.insert(sid, Arc::new(Binding::default()));

        let mut payload = Vec::new();
        payload.put_u32(sid, ByteOrder::Little);
        payload.put_u32(0x1234, ByteOrder::Little); // cid
        let header = PvaHeader::application(
            true,
            ByteOrder::Little,
            Command::DestroyChannel.code(),
            payload.len() as u32,
        );
        route_frame(
            Frame {
                header,
                payload: payload.into(),
            },
            ROUTER_PEER,
            &circuit,
        )
        .expect("a well-formed frame routes");

        for ioid in [2001u32, 2002u32] {
            assert!(matches!(
                by_ioid.get(&ioid).as_deref(),
                Some(IoidSlot::Ended)
            ));
            assert!(
                ioid_to_sid.sid_of(ioid).is_none(),
                "ioid_to_sid leaked {ioid}"
            );
            assert!(
                !ioid_to_cmd.contains_key(&ioid),
                "ioid_to_cmd leaked {ioid} — stale command expectation"
            );
        }
        // The other sid's IOID is untouched in all three maps.
        assert!(by_ioid.contains_key(&2003));
        assert!(ioid_to_sid.sid_of(2003).is_some());
        assert!(ioid_to_cmd.contains_key(&2003));
    }

    /// A channel's end takes only the bindings still there: an op that
    /// ended first not at all.
    #[test]
    fn detach_takes_each_live_binding_of_its_sid_once() {
        let b = IoidBindings::default();
        b.bind(1, 7);
        b.bind(2, 7);
        b.bind(3, 8);
        assert_eq!(b.take(2), Some(7));
        assert_eq!(b.detach(7), vec![1]);
        assert_eq!(b.take(1), None);
        assert_eq!(b.detach(7), Vec::<u32>::new());
        assert_eq!(b.sid_of(3), Some(8));
    }

    /// The router must peek routing keys with THIS frame's
    /// header byte order, not a fixed startup-handshake order. pvxs sets
    /// `peerBE` per received application frame (conn.cpp:195-198) and reads
    /// every routing key (CID/IOID) from `EvInBuf M(peerBE, ...)`. The
    /// IOIDs below are chosen so their big-endian and little-endian
    /// encodings differ — peeking with the wrong order would miss the slot
    /// (or trip the command-mismatch close path).
    #[test]
    fn route_frame_peeks_ioid_with_per_frame_byte_order() {
        let (circuit, _) = fresh_router();
        let Circuit {
            by_ioid,
            ioid_to_cmd,
            ..
        } = &circuit;
        let ioid = 0x01020304u32; // BE bytes != LE bytes
        let (tx, mut rx) = oneshot::channel::<Reply>();
        let mut op = GprOp::new(true, ReplyTo::Each(VecDeque::from([tx])));
        op.state = GprState::Exec;
        by_ioid.insert(ioid, IoidSlot::Gpr(op));
        ioid_to_cmd.insert(ioid, Command::Get.code());

        // Big-endian GET response (header MSB set, ioid encoded big-endian).
        let order = ByteOrder::Big;
        let mut payload = Vec::new();
        payload.put_u32(ioid, order);
        payload.put_u8(0x00);
        Status::ok().write_into(order, &mut payload);
        let header = PvaHeader::application(true, order, Command::Get.code(), payload.len() as u32);
        let routed = route_frame(
            Frame {
                header,
                payload: payload.into(),
            },
            ROUTER_PEER,
            &circuit,
        );

        assert!(
            rx.try_recv().is_ok(),
            "a big-endian response must route to the IOID peeked with the frame's own order"
        );
        assert!(
            routed.is_ok(),
            "correct per-frame routing must not trip the command-mismatch close path"
        );
    }

    /// A reply that ends the circuit is noted for its op while the op waits
    /// for one, and for no other.
    #[test]
    fn an_unreadable_reply_is_noted_for_the_op_that_waits_for_it() {
        let order = ByteOrder::Little;
        const PUT: u8 = Command::Put as u8;
        const GET: u8 = Command::Get as u8;
        for (state, cmd, tail, noted) in [
            (GprState::Creating, PUT, &[][..], true),
            (GprState::Creating, PUT, &[0x08, 0x01], true),
            (GprState::GetOPut, PUT, &[0x40, 0x01], true),
            (GprState::Exec, PUT, &[0x00, 0x01], true),
            (GprState::Exec, PUT, &[0x08, 0xff], true),
            (GprState::Exec, GET, &[0x00, 0xff], true),
            (GprState::Idle, PUT, &[0x00, 0x01], false),
            (GprState::Done, PUT, &[0x00, 0x01], false),
        ] {
            let (circuit, _) = fresh_router();
            for (ioid, state) in [(7, state), (8, GprState::Exec)] {
                let mut op = GprOp::new(false, ReplyTo::Each(VecDeque::new()));
                op.state = state;
                circuit.by_ioid.insert(ioid, IoidSlot::Gpr(op));
                circuit.ioid_to_cmd.insert(ioid, PUT);
            }
            let mut payload = Vec::new();
            payload.put_u32(7, order);
            payload.extend_from_slice(tail);
            let header = PvaHeader::application(true, order, cmd, payload.len() as u32);
            let frame = Frame {
                header,
                payload: payload.into(),
            };
            let fault = route_frame(frame, ROUTER_PEER, &circuit).expect_err("the circuit ends");
            assert_eq!(
                circuit.unreadable.into_inner(),
                noted.then_some((7, fault.0)),
                "{state:?} cmd {cmd} {tail:02x?}"
            );
        }
    }

    /// pvxs's client handles nothing outside its dispatch list, whatever IOID
    /// the body carries: `conn.cpp:250` logs "Ignore unexpected command" for
    /// those, and a listed command with no client handler (the base no-op
    /// `handle_X`) is dropped without a line.
    #[test]
    fn unhandled_server_commands_log_as_pvxs_and_keep_the_circuit() {
        let order = ByteOrder::Little;
        // Errlog is the process's: no other test routes from this peer.
        const PEER: SocketAddr = SocketAddr::V4(std::net::SocketAddrV4::new(
            std::net::Ipv4Addr::new(198, 51, 100, 63),
            5075,
        ));
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        crate::pvxs_log::logger_level_set(crate::pvxs_log::TCP_IO, crate::pvxs_log::Level::Debug);
        let (circuit, _) = fresh_router();
        let Circuit {
            by_ioid,
            ioid_to_cmd,
            ..
        } = &circuit;
        // An open GET at IOID 7: an unhandled command naming it must not be
        // taken for its reply.
        let (tx, mut rx) = oneshot::channel();
        let mut op = GprOp::new(true, ReplyTo::Each(VecDeque::from([tx])));
        op.state = GprState::Creating;
        by_ioid.insert(7, IoidSlot::Gpr(op));
        ioid_to_cmd.insert(7, Command::Get.code());
        let mut payload = Vec::new();
        payload.put_u32(7, order);
        payload.put_u8(0x08);
        let mut kept = true;
        for cmd in [
            Command::Array.code(),
            Command::Beacon.code(),
            Command::AclChange.code(),
            Command::Process.code(),
            Command::MultipleData.code(),
            Command::OriginTag.code(),
            0x30,
            Command::Echo.code(),
            Command::ConnectionValidation.code(),
            Command::ConnectionValidated.code(),
            Command::Search.code(),
            Command::SearchResponse.code(),
            Command::AuthNZ.code(),
            Command::PutGet.code(),
            Command::DestroyRequest.code(),
            Command::CancelRequest.code(),
        ] {
            let header = PvaHeader::application(true, order, cmd, payload.len() as u32);
            kept &= route_frame(
                Frame {
                    header,
                    payload: payload.clone().into(),
                },
                PEER,
                &circuit,
            )
            .is_ok();
        }
        let heard = errlog.finish();
        crate::pvxs_log::logger_level_set(crate::pvxs_log::TCP_IO, crate::pvxs_log::Level::Warn);
        let heard: Vec<String> = heard
            .iter()
            .filter_map(|m| m.split_once(' ').map(|(_time, line)| line.trim_end()))
            .filter(|l| l.contains(&format!("Server {PEER} ")))
            .map(str::to_string)
            .collect();
        let line = |cmd: u8| {
            format!("DEBUG pvxs.tcp.io Server {PEER} Ignore unexpected command 0x{cmd:02x}")
        };
        assert_eq!(
            heard,
            [0x0e, 0x00, 0x06, 0x10, 0x13, 0x16, 0x30].map(line),
            "one line per command outside pvxs's dispatch list, none for the listed ones"
        );
        assert!(kept, "an unhandled command keeps the circuit");
        assert!(rx.try_recv().is_err(), "the open GET got no reply");
    }

    /// pvxs tears the circuit down for every server frame it cannot decode:
    /// `handle_MESSAGE` throws on `!M.good()` (clientconn.cpp:454-455) and the
    /// dispatch catch calls `bev.reset()` (conn.cpp:277-281); CREATE_CHANNEL
    /// (clientconn.cpp:334-338), DESTROY_CHANNEL (clientconn.cpp:417-421) and
    /// the op handlers (clientget.cpp:489-492) call `bev.reset()` directly.
    /// An *unknown* command stays ignorable —
    /// pvxs drains its body for forward compatibility (conn.cpp:250-252).
    #[test]
    fn malformed_server_frames_are_circuit_fatal() {
        let order = ByteOrder::Little;
        let route = |cmd: u8, payload: Vec<u8>| {
            let (circuit, _) = fresh_router();
            let header = PvaHeader::application(true, order, cmd, payload.len() as u32);
            route_frame(
                Frame {
                    header,
                    payload: payload.into(),
                },
                ROUTER_PEER,
                &circuit,
            )
            .is_err()
        };

        // CMD_MESSAGE: string length runs past the end of the payload.
        let mut truncated_msg = Vec::new();
        truncated_msg.put_u32(7, order);
        truncated_msg.put_u8(MessageType::Warning as u8);
        truncated_msg.put_u8(9); // claims a 9-byte string...
        truncated_msg.extend_from_slice(b"abc"); // ...but only 3 bytes follow
        assert!(
            route(Command::Message.code(), truncated_msg),
            "a MESSAGE whose string is truncated must close the circuit"
        );

        // CMD_MESSAGE: payload cannot even carry the IOID.
        assert!(
            route(Command::Message.code(), vec![0x01, 0x02]),
            "a MESSAGE too short for its IOID must close the circuit"
        );

        // Control: a well-formed MESSAGE is logged and the circuit survives.
        assert!(
            !route(
                Command::Message.code(),
                build_message_payload(order, 7, MessageType::Info as u8, "hello")
            ),
            "a well-formed MESSAGE must be logged, not fatal"
        );

        // Sibling handlers: the routing key must decode or the circuit closes.
        assert!(
            route(Command::DestroyChannel.code(), vec![0x00, 0x01]),
            "a DESTROY_CHANNEL too short for its SID must close the circuit"
        );
        assert!(
            route(Command::DestroyChannel.code(), vec![0x00, 0x01, 0x02, 0x03]),
            "a DESTROY_CHANNEL too short for its CID must close the circuit"
        );
        assert!(
            route(Command::CreateChannel.code(), vec![0x00]),
            "a CREATE_CHANNEL too short for its CID must close the circuit"
        );
        for cmd in [
            Command::Get.code(),
            Command::Put.code(),
            Command::Monitor.code(),
            Command::Rpc.code(),
            Command::GetField.code(),
        ] {
            assert!(
                route(cmd, vec![0x00, 0x00, 0x00]),
                "an op reply (cmd {cmd}) too short for its IOID must close the circuit"
            );
        }

        // Forward compatibility: an unknown command with a short payload is
        // drained and ignored, exactly as pvxs's dispatch default does. The
        // client's PUT_GET handler is ConnBase's no-op, so it drains too.
        for cmd in [Command::MultipleData, Command::Array, Command::PutGet] {
            assert!(
                !route(cmd.code(), vec![0x00]),
                "an unhandled command ({cmd:?}) must stay ignorable, not close the circuit"
            );
        }
    }

    /// Same per-frame-order requirement for CREATE_CHANNEL CID routing —
    /// a CID peeked with the wrong order would strand a successful channel.
    #[test]
    fn route_frame_peeks_create_channel_cid_with_per_frame_byte_order() {
        let (circuit, _) = fresh_router();
        let Circuit { by_cid, .. } = &circuit;
        let cid = 0x0A0B0C0Du32;
        let (reply, mut rx) = oneshot::channel::<CreateReply>();
        by_cid.insert(
            cid,
            CidWaiter {
                reply,
                stats: ChanStat::new("X"),
                close: Arc::new(Binding::default()),
            },
        );

        let order = ByteOrder::Big;
        let mut payload = Vec::new();
        payload.put_u32(cid, order);
        payload.put_u32(7, order); // sid
        Status::ok().write_into(order, &mut payload);
        let header = PvaHeader::application(
            true,
            order,
            Command::CreateChannel.code(),
            payload.len() as u32,
        );
        route_frame(
            Frame {
                header,
                payload: payload.into(),
            },
            ROUTER_PEER,
            &circuit,
        )
        .expect("a well-formed frame routes");

        assert!(
            rx.try_recv().is_ok(),
            "a big-endian CREATE_CHANNEL response must route to the CID peeked with the frame's own order"
        );
    }

    /// A server DESTROY_CHANNEL routed after a channel's CREATE_CHANNEL reply
    /// but before the channel resumes finds the SID the router registered on
    /// the reply, and the channel then reads as not created.
    #[test]
    fn destroy_between_create_reply_and_waiter_leaves_channel_uncreated() {
        let (circuit, wire) = fresh_router();
        let Circuit {
            by_cid,
            by_sid_close,
            chan_stats,
            ..
        } = &circuit;
        let (cid, sid) = (0x11u32, 0x22u32);
        let flag = Arc::new(Binding::default());
        let (reply, mut rx) = oneshot::channel::<CreateReply>();
        by_cid.insert(
            cid,
            CidWaiter {
                reply,
                stats: ChanStat::new("X"),
                close: flag.clone(),
            },
        );
        let order = ByteOrder::Little;
        let route = |cmd: Command, payload: Vec<u8>| {
            let header = PvaHeader::application(true, order, cmd.code(), payload.len() as u32);
            route_frame(
                Frame {
                    header,
                    payload: payload.into(),
                },
                ROUTER_PEER,
                &circuit,
            )
            .expect("a well-formed frame routes");
        };

        let mut created = Vec::new();
        created.put_u32(cid, order);
        created.put_u32(sid, order);
        Status::ok().write_into(order, &mut created);
        route(Command::CreateChannel, created);
        assert!(
            by_sid_close.contains_key(&sid) && chan_stats.contains_key(&sid),
            "the reply registers the SID before the channel wakes"
        );

        let mut destroy = Vec::new();
        destroy.put_u32(sid, order);
        destroy.put_u32(cid, order);
        route(Command::DestroyChannel, destroy);
        assert!(flag.is_destroyed());
        assert!(!by_sid_close.contains_key(&sid) && !chan_stats.contains_key(&sid));
        let answer = wire.take();
        assert_eq!(
            answer.len(),
            PvaHeader::SIZE + 8,
            "the server's DESTROY_CHANNEL is answered"
        );
        assert_eq!(answer[3], Command::DestroyChannel.code());

        let Ok(CreateReply::Created(created)) = rx.try_recv() else {
            panic!("the waiter gets the SID the reply created");
        };
        assert_eq!(created.sid(), sid);
        assert!(!created.bind(), "a SID the server destroyed is not created");
        assert!(wire.take().is_empty(), "the ended SID sends nothing more");
    }

    /// Client side: a server may re-negotiate the connection
    /// byte order mid-stream with another SET_BYTE_ORDER control frame.
    /// pvxs latches `sendBE = header[2] & pva_flags::MSB` on every received
    /// SetEndian (conn.cpp:169-188) and uses it for all subsequent sends.
    /// `handle_control_frame` is the single owner of that latch on the
    /// client side. Drives two SET_BYTE_ORDER frames (LE → BE → LE), each
    /// followed by an ECHO_REQUEST of the opposite order, which latches
    /// nothing.
    #[test]
    fn handle_control_frame_latches_mid_stream_set_byte_order() {
        // Seeded little-endian (the handshake default).
        let out_order = Arc::new(AtomicBool::new(false));
        let control = |cmd: u8, order: ByteOrder| Frame {
            header: PvaHeader::control(true, order, cmd, 0),
            payload: bytes::Bytes::new(),
        };
        for big in [true, false] {
            let (set, other) = if big {
                (ByteOrder::Big, ByteOrder::Little)
            } else {
                (ByteOrder::Little, ByteOrder::Big)
            };
            handle_control_frame(
                &control(ControlCommand::SetByteOrder.code(), set),
                &out_order,
            );
            handle_control_frame(
                &control(ControlCommand::EchoRequest.code(), other),
                &out_order,
            );
            assert_eq!(out_order.load(Ordering::Relaxed), big);
        }
    }

    /// A server's CONNECTION_VALIDATION frame offering `methods`.
    pub(crate) fn validation_request(methods: &[&str]) -> Vec<u8> {
        use crate::proto::encode_size_into;
        let order = ByteOrder::Little;
        let mut payload = Vec::new();
        payload.put_u32(0x10000, order);
        payload.put_u16(32_767, order);
        encode_size_into(methods.len() as u32, order, &mut payload);
        for m in methods {
            encode_string_into(m, order, &mut payload);
        }
        let mut buf = Vec::new();
        PvaHeader::application(
            true,
            order,
            Command::ConnectionValidation.code(),
            payload.len() as u32,
        )
        .write_into(&mut buf);
        buf.extend_from_slice(&payload);
        buf
    }

    /// A server's CONNECTION_VALIDATED frame with `payload` as its body.
    pub(crate) fn validated(payload: &[u8]) -> Vec<u8> {
        let mut buf = Vec::new();
        PvaHeader::application(
            true,
            ByteOrder::Little,
            Command::ConnectionValidated.code(),
            payload.len() as u32,
        )
        .write_into(&mut buf);
        buf.extend_from_slice(payload);
        buf
    }

    /// A server's CREATE_CHANNEL reply creating `sid` for a CID no channel
    /// waits for, which the client answers with a DESTROY_CHANNEL.
    pub(crate) fn unclaimed_create_reply(sid: u32) -> Vec<u8> {
        let order = ByteOrder::Little;
        let mut payload = Vec::new();
        payload.put_u32(sid, order);
        payload.put_u32(sid, order);
        Status::ok().write_into(order, &mut payload);
        let mut buf = Vec::new();
        PvaHeader::application(
            true,
            order,
            Command::CreateChannel.code(),
            payload.len() as u32,
        )
        .write_into(&mut buf);
        buf.extend_from_slice(&payload);
        buf
    }

    /// Read client frames off `sock` until a CONNECTION_VALIDATION, and
    /// return its auth method.
    pub(crate) async fn read_validation_reply(
        sock: &mut (impl tokio::io::AsyncRead + Unpin),
    ) -> String {
        let mut buf = Vec::new();
        let mut tmp = [0u8; 4096];
        loop {
            while let Ok(Some((frame, n))) = try_parse_frame_role(&buf, PeerRole::Server) {
                buf.drain(..n);
                if !frame.header.flags.is_control()
                    && frame.header.command == Command::ConnectionValidation.code()
                {
                    let mut cur = std::io::Cursor::new(&frame.payload[8..]);
                    return decode_string(&mut cur, frame.order()).unwrap().unwrap();
                }
            }
            let n = sock.read(&mut tmp).await.unwrap();
            assert!(n > 0, "client closed before a CONNECTION_VALIDATION");
            buf.extend_from_slice(&tmp[..n]);
        }
    }

    /// Registers a channel on `sid` as the router does on its CREATE_CHANNEL
    /// reply, returning its binding.
    fn register(conn: &ServerConn, sid: u32, stats: &Arc<ChanStat>) -> Arc<Binding> {
        let destroyed = Arc::new(Binding::default());
        register_channel(
            sid,
            stats,
            destroyed.clone(),
            &conn.circuit.by_sid_close,
            &conn.circuit.chan_stats,
        );
        destroyed
    }

    /// A circuit whose handshake completed with `anonymous`, plus the mock
    /// server's socket.
    async fn validated_circuit() -> (Arc<ServerConn>, tokio::net::TcpStream) {
        use tokio::io::AsyncWriteExt;
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let (mut sock, _) = listener.accept().await.unwrap();
            let mut first = Vec::new();
            PvaHeader::control(
                true,
                ByteOrder::Little,
                ControlCommand::SetByteOrder.code(),
                0,
            )
            .write_into(&mut first);
            first.extend_from_slice(&validation_request(&["anonymous"]));
            sock.write_all(&first).await.unwrap();
            assert_eq!(read_validation_reply(&mut sock).await, "anonymous");
            sock.write_all(&validated(&[0xFF])).await.unwrap();
            sock
        });
        let conn = ServerConn::connect_on(
            &crate::test_reactor(),
            addr,
            b"op",
            b"box",
            ConnConfig {
                tcp_timeout: Duration::from_secs(30),
                max_message_size: None,
            },
            LivenessClock::Manual(Arc::new(crate::liveness_clock::ManualClock::default())),
        )
        .await
        .unwrap();
        (conn, server.await.unwrap())
    }

    /// One its server closed, ended by its reader, which is gone: a second
    /// end would wake what began to wait after the first.
    pub(crate) async fn lost_circuit() -> Arc<ServerConn> {
        let (conn, sock) = validated_circuit().await;
        drop(sock);
        tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            while Arc::strong_count(&conn.circuit) > 1 {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the reader never ended");
        conn
    }

    /// 1 MiB GET replies arrive byte-exact through the reader however the
    /// server's writes cut them, and the small replies between them keep
    /// their framing.
    #[tokio::test]
    async fn large_replies_arrive_whole_across_split_writes() {
        use tokio::io::AsyncWriteExt;
        let (conn, mut sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("X"));
        let mut ops: Vec<_> = (0..4)
            .map(|_| {
                let (ioid, replies) = conn.register_ioid_stream(1, Command::Get.code());
                conn.send_for_channel_sync(
                    1,
                    crate::codec::PvaCodec { big_endian: false }.build_get(1, ioid),
                )
                .unwrap();
                (ioid, replies)
            })
            .collect();
        let reply = |ioid: u32, len: usize, seed: u8| {
            let mut payload = Vec::new();
            payload.put_u32(ioid, ByteOrder::Little);
            payload.put_u8(0x00);
            Status::ok().write_into(ByteOrder::Little, &mut payload);
            payload.extend((0..len).map(|i| (i as u8).wrapping_mul(13).wrapping_add(seed)));
            let mut frame = Vec::new();
            PvaHeader::application(
                true,
                ByteOrder::Little,
                Command::Get.code(),
                payload.len() as u32,
            )
            .write_into(&mut frame);
            frame.extend_from_slice(&payload);
            (frame, payload)
        };
        let sent = [
            reply(ops[0].0, 1 << 20, 1),
            reply(ops[1].0, 3, 2),
            reply(ops[2].0, (1 << 20) + 5, 3),
            reply(ops[3].0, 0, 4),
        ];
        let wire: Vec<u8> = sent.iter().flat_map(|(f, _)| f.clone()).collect();
        let writer = tokio::spawn(async move {
            for (i, piece) in wire.chunks(65_521).enumerate() {
                let cut = 1 + i % 9;
                sock.write_all(&piece[..cut]).await.unwrap();
                tokio::task::yield_now().await;
                sock.write_all(&piece[cut..]).await.unwrap();
            }
            sock
        });
        for (i, ((_, payload), (_, replies))) in sent.iter().zip(&mut ops).enumerate() {
            let got = tokio::time::timeout(fact_budget::FACT_BUDGET, replies.recv())
                .await
                .expect("reply in time")
                .expect("circuit open")
                .settle()
                .await;
            assert!(got.payload == payload[..], "reply {i} differs");
        }
        let _sock = writer.await.unwrap();
    }

    /// A reader fault fails the ops in flight at once, as a server close does
    /// (pvxs `Connection::cleanup`, clientconn.cpp:176-205), instead of
    /// leaving them to their op timeout.
    #[tokio::test]
    async fn a_reader_fault_fails_the_ops_in_flight() {
        use tokio::io::AsyncWriteExt;
        for (what, fault) in [("server close", false), ("bad-magic header", true)] {
            let (conn, mut sock) = validated_circuit().await;
            let (_, rx, _rx2) = conn.register_ioid_twoshot(1, Command::Get.code());
            if fault {
                sock.write_all(&[0u8; 8]).await.unwrap();
            } else {
                drop(sock);
            }
            let r = tokio::time::timeout(fact_budget::FACT_BUDGET, rx).await;
            assert!(
                matches!(r, Ok(Err(_))),
                "after a {what} the GET in flight still waits (circuit cancelled: {})",
                !conn.is_alive()
            );
        }
    }

    /// A reader fault ends the writer too: the DESTROY_CHANNEL queued from
    /// the same read never reaches the wire and the socket closes, as pvxs frees
    /// the bufferevent with its output buffer (clientconn.cpp:183-184).
    #[tokio::test]
    async fn a_reader_fault_discards_the_frames_queued_before_it() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let mut wrote = 0;
        for _ in 0..20 {
            let (_conn, mut sock) = validated_circuit().await;
            let mut bytes = unclaimed_create_reply(1);
            bytes.extend_from_slice(&[0u8; 8]);
            sock.write_all(&bytes).await.unwrap();
            let mut written = Vec::new();
            let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, sock.read_to_end(&mut written))
                .await
                .expect("a faulted circuit ends its stream");
            if !written.is_empty() {
                wrote += 1;
            }
        }
        assert_eq!(
            wrote, 0,
            "{wrote}/20 faulted circuits wrote a frame after the fault"
        );
    }

    /// `close` stops a reply the reader has already read off the socket but
    /// not routed, as pvxs routes nothing once `cleanup` has run. The read
    /// that takes the reply closes the circuit, so the reader holds the
    /// reply across `close` on either backend.
    #[tokio::test]
    async fn a_closed_circuit_routes_no_reply_already_waiting() {
        use std::pin::Pin;
        use std::sync::{OnceLock, Weak};
        use std::task::{Context, Poll};
        use tokio::io::{AsyncRead, AsyncWriteExt, ReadBuf};

        struct CloseInRead {
            inner: tokio::io::ReadHalf<tokio::io::DuplexStream>,
            armed: Arc<AtomicBool>,
            conn: Arc<OnceLock<Weak<ServerConn>>>,
        }
        impl AsyncRead for CloseInRead {
            fn poll_read(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
                buf: &mut ReadBuf<'_>,
            ) -> Poll<std::io::Result<()>> {
                let filled = buf.filled().len();
                let res = Pin::new(&mut self.inner).poll_read(cx, buf);
                if buf.filled().len() > filled && self.armed.swap(false, Ordering::SeqCst) {
                    if let Some(conn) = self.conn.get().and_then(Weak::upgrade) {
                        conn.close();
                    }
                }
                res
            }
        }

        let order = ByteOrder::Little;
        let (client, mut server) = tokio::io::duplex(1 << 16);
        let mut hello = Vec::new();
        PvaHeader::control(true, order, ControlCommand::SetByteOrder.code(), 0)
            .write_into(&mut hello);
        hello.extend_from_slice(&validation_request(&["anonymous"]));
        hello.extend_from_slice(&validated(&[0xFF]));
        server.write_all(&hello).await.unwrap();
        let (rd, wr) = tokio::io::split(client);
        let armed = Arc::new(AtomicBool::new(false));
        let slot = Arc::new(OnceLock::new());
        let rd = CloseInRead {
            inner: rd,
            armed: armed.clone(),
            conn: slot.clone(),
        };
        let conn = ServerConn::run_handshake_and_spawn(
            &crate::test_reactor(),
            ROUTER_PEER,
            Dialed::plain(
                Box::new(rd),
                Box::new(wr),
                &LivenessClock::Manual(Arc::new(crate::liveness_clock::ManualClock::default())),
            ),
            Arc::new(Login::own("op", "box")),
            ConnConfig {
                tcp_timeout: Duration::from_secs(30),
                max_message_size: None,
            },
            Arc::default(),
        )
        .await
        .unwrap();
        slot.set(Arc::downgrade(&conn)).unwrap();
        let (ioid, rx, _rx2) = conn.register_ioid_twoshot(1, Command::Get.code());
        let mut reply = Vec::new();
        PvaHeader::application(true, order, Command::Get.code(), 5).write_into(&mut reply);
        reply.put_u32(ioid, order);
        reply.put_u8(0x08);
        armed.store(true, Ordering::SeqCst);
        server.write_all(&reply).await.unwrap();
        // Ok(Err): the teardown dropped the waiter unrouted.
        match tokio::time::timeout(fact_budget::FACT_BUDGET, rx).await {
            Ok(Err(_)) => {}
            Ok(Ok(_)) => panic!("a closed circuit routed a reply it read before close"),
            Err(_) => panic!("the closed circuit kept the waiter"),
        }
    }

    /// The blocking transport ends a circuit only when no byte has left for
    /// `tcp_timeout`, as pvxs's bufferevent write timeout does. The pump's own
    /// tests in `blocking_io` hold what each rule does with a slow peer.
    #[test]
    fn the_blocking_writers_limit_runs_from_the_last_progress() {
        use epics_base_rs::runtime::blocking_io::SendStallOwner;
        let tcp_timeout = Duration::from_millis(1234);
        let pumps = circuit_pumps(tcp_timeout);
        assert_eq!(pumps.stall_owner, SendStallOwner::PumpSinceProgress);
        assert_eq!(pumps.send_timeout, tcp_timeout);
    }

    /// A frame several times what the socket buffers hold leaves in as many
    /// writes as it takes, whole and in order.
    #[epics_macros_rs::epics_test]
    async fn the_blocking_writer_delivers_a_frame_its_socket_cannot_hold() {
        use std::io::Read;
        use tokio::io::AsyncWriteExt;

        let listener = std::net::TcpListener::bind(("127.0.0.1", 0)).unwrap();
        let addr = listener.local_addr().unwrap();
        let (_reader, mut writer) = dial_blocking(addr, fact_budget::FACT_BUDGET).await.unwrap();
        let (mut peer, _) = listener.accept().unwrap();
        let frame: Vec<u8> = (0..6u32 << 20).flat_map(u32::to_le_bytes).collect();
        let drained = std::thread::spawn(move || {
            let mut got = Vec::new();
            peer.read_to_end(&mut got).map(|_| got)
        });
        writer.write_all(&frame).await.unwrap();
        writer.shutdown().await.unwrap();
        drop(writer);
        let got = drained.join().unwrap().unwrap();
        assert_eq!(got.len(), frame.len());
        assert!(got == frame, "the frame arrived changed");
    }

    /// Each write a circuit makes reaches the wire without a later one
    /// behind it: a TLS stream takes plaintext before its ciphertext has
    /// left, and only a flush sends what it holds.
    #[epics_macros_rs::epics_test]
    async fn a_circuit_flushes_what_it_writes() {
        use std::pin::Pin;
        use std::task::{Context, Poll, ready};
        use tokio::io::{AsyncWrite, AsyncWriteExt};

        struct HeldUntilFlush {
            inner: tokio::io::WriteHalf<tokio::io::DuplexStream>,
            held: Vec<u8>,
        }
        impl AsyncWrite for HeldUntilFlush {
            fn poll_write(
                mut self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
                buf: &[u8],
            ) -> Poll<std::io::Result<usize>> {
                self.held.extend_from_slice(buf);
                Poll::Ready(Ok(buf.len()))
            }
            fn poll_flush(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                let this = &mut *self;
                while !this.held.is_empty() {
                    let n = ready!(Pin::new(&mut this.inner).poll_write(cx, &this.held))?;
                    this.held.drain(..n);
                }
                Pin::new(&mut this.inner).poll_flush(cx)
            }
            fn poll_shutdown(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                ready!(self.as_mut().poll_flush(cx))?;
                Pin::new(&mut self.inner).poll_shutdown(cx)
            }
        }
        impl crate::frame_tx::CircuitWrite for HeldUntilFlush {
            fn writer_owns_stall(&self) -> bool {
                true
            }

            fn try_write(&mut self, _buf: &[u8]) -> std::io::Result<usize> {
                Err(std::io::ErrorKind::WouldBlock.into())
            }
        }

        let order = ByteOrder::Little;
        let (client, mut server) = tokio::io::duplex(1 << 16);
        let mut hello = Vec::new();
        PvaHeader::control(true, order, ControlCommand::SetByteOrder.code(), 0)
            .write_into(&mut hello);
        hello.extend_from_slice(&validation_request(&["anonymous"]));
        server.write_all(&hello).await.unwrap();
        let (rd, wr) = tokio::io::split(client);
        // VALIDATED goes out only once the client's reply has arrived.
        let reactor = crate::test_reactor();
        let server = reactor.spawn(async move {
            let mut buf = [0u8; 4096];
            let n = server.read(&mut buf).await.unwrap();
            assert_ne!(n, 0, "the client closed before replying");
            server.write_all(&validated(&[0xFF])).await.unwrap();
            server
        });
        // The manual clock holds the heartbeat, the write that would
        // otherwise come later and push a held frame out.
        let connect = ServerConn::run_handshake_and_spawn(
            &reactor,
            ROUTER_PEER,
            Dialed::plain(
                Box::new(rd),
                Box::new(HeldUntilFlush {
                    inner: wr,
                    held: Vec::new(),
                }),
                &LivenessClock::Manual(Arc::new(crate::liveness_clock::ManualClock::default())),
            ),
            Arc::new(Login::own("op", "box")),
            ConnConfig {
                tcp_timeout: Duration::from_secs(30),
                max_message_size: None,
            },
            Arc::default(),
        );
        let conn = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, connect)
            .await
            .expect("the validation reply reaches the server")
            .unwrap();
        let mut server = server.await.unwrap();
        let frame = b"one frame".to_vec();
        conn.send(frame.clone()).await.unwrap();
        let mut wire = Vec::new();
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            let mut buf = [0u8; 4096];
            while !wire.ends_with(&frame) {
                let n = server.read(&mut buf).await.unwrap();
                assert_ne!(n, 0, "the circuit closed");
                wire.extend_from_slice(&buf[..n]);
            }
        })
        .await
        .unwrap_or_else(|_| panic!("held: the wire has {} bytes", wire.len()));
    }

    /// A send that fails under the SID's gate wakes the reader, whose end
    /// shuts that gate: also with the circuit's executor shutting down, which
    /// refuses the wake.
    #[cfg(exec_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_send_that_fails_as_the_executor_shuts_down_returns() {
        use epics_base_rs::runtime::background::DedicatedExecutor;
        use std::pin::Pin;
        use std::sync::mpsc;
        use std::task::{Context, Poll};
        use tokio::io::{AsyncWrite, AsyncWriteExt};
        const SID: u32 = 7;

        struct Breaks(
            tokio::io::WriteHalf<tokio::io::DuplexStream>,
            Arc<AtomicBool>,
        );
        impl AsyncWrite for Breaks {
            fn poll_write(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
                buf: &[u8],
            ) -> Poll<std::io::Result<usize>> {
                Pin::new(&mut self.0).poll_write(cx, buf)
            }
            fn poll_flush(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Pin::new(&mut self.0).poll_flush(cx)
            }
            fn poll_shutdown(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Pin::new(&mut self.0).poll_shutdown(cx)
            }
        }
        impl CircuitWrite for Breaks {
            fn writer_owns_stall(&self) -> bool {
                true
            }

            fn try_write(&mut self, _buf: &[u8]) -> std::io::Result<usize> {
                Err(if self.1.load(Ordering::SeqCst) {
                    std::io::ErrorKind::BrokenPipe.into()
                } else {
                    std::io::ErrorKind::WouldBlock.into()
                })
            }
        }

        /// Holds the executor's shutdown until told to go on.
        struct Holds(mpsc::Sender<()>, mpsc::Receiver<()>);
        impl Drop for Holds {
            fn drop(&mut self) {
                let _ = self.0.send(());
                let _ = self.1.recv_timeout(2 * fact_budget::FACT_BUDGET);
            }
        }

        let exec = DedicatedExecutor::new(
            "PVACTASK-held",
            epics_base_rs::runtime::task::ThreadPriority::Custom(18),
            1,
        )
        .unwrap();
        let reactor = crate::test_reactor().with_executor(&exec);
        let (held_tx, held) = mpsc::channel();
        let (go, go_rx) = mpsc::channel();
        let holds = Holds(held_tx, go_rx);
        // Parked before the circuit's tasks, so it is the first to be ended.
        let _first = reactor.spawn(async move {
            let _holds = holds;
            std::future::pending::<()>().await;
        });

        let order = ByteOrder::Little;
        let (client, mut server) = tokio::io::duplex(1 << 16);
        let mut hello = Vec::new();
        PvaHeader::control(true, order, ControlCommand::SetByteOrder.code(), 0)
            .write_into(&mut hello);
        hello.extend_from_slice(&validation_request(&["anonymous"]));
        server.write_all(&hello).await.unwrap();
        let answers = reactor.spawn(async move {
            let mut buf = [0u8; 4096];
            let n = server.read(&mut buf).await.unwrap();
            assert_ne!(n, 0, "the client closed before replying");
            server.write_all(&validated(&[0xFF])).await.unwrap();
            server
        });
        let (rd, wr) = tokio::io::split(client);
        let broken = Arc::new(AtomicBool::new(false));
        let connect = ServerConn::run_handshake_and_spawn(
            &reactor,
            ROUTER_PEER,
            Dialed::plain(
                Box::new(rd),
                Box::new(Breaks(wr, Arc::clone(&broken))),
                &LivenessClock::Manual(Arc::new(crate::liveness_clock::ManualClock::default())),
            ),
            Arc::new(Login::own("op", "box")),
            ConnConfig {
                tcp_timeout: Duration::from_secs(30),
                max_message_size: None,
            },
            Arc::default(),
        );
        let conn = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, connect)
            .await
            .expect("the validation reply reaches the server")
            .unwrap();
        let _server = answers.await.unwrap();
        conn.circuit.chan_stats.insert(SID, ChanStat::new("X"));
        // One worker, one queue: the reader, spawned before this, is idle now.
        reactor.spawn(async {}).await.unwrap();

        let release = std::thread::spawn(move || exec.release());
        held.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        broken.store(true, Ordering::SeqCst);
        let (sent_tx, sent) = mpsc::channel();
        let sender = Arc::clone(&conn);
        std::thread::spawn(move || {
            let _ = sent_tx.send(sender.send_for_channel_sync(SID, b"frame".to_vec()));
        });
        let sent = sent.recv_timeout(fact_budget::FACT_BUDGET);
        go.send(()).unwrap();
        assert!(sent.expect("the send never returned").is_err());
        release.join().unwrap();
        assert!(!conn.is_alive() && conn.circuit.chan_stats.is_empty());
    }

    /// An undecodable frame ends the reader where it stands, as pvxs's
    /// dispatch `catch` resets the bufferevent and `bevRead` stops at
    /// `if(!bev) break` (conn.cpp:277-285): a reply behind it in the same read
    /// is not routed.
    #[tokio::test]
    async fn a_frame_fault_routes_nothing_behind_it() {
        use tokio::io::AsyncWriteExt;
        let order = ByteOrder::Little;
        let mut routed = 0;
        for _ in 0..20 {
            let (conn, mut sock) = validated_circuit().await;
            let (ioid, rx, _rx2) = conn.register_ioid_twoshot(1, Command::Get.code());
            let mut bytes = Vec::new();
            // A MESSAGE too short for its IOID.
            PvaHeader::application(true, order, Command::Message.code(), 2).write_into(&mut bytes);
            bytes.extend_from_slice(&[0x01, 0x02]);
            PvaHeader::application(true, order, Command::Get.code(), 5).write_into(&mut bytes);
            bytes.put_u32(ioid, order);
            bytes.put_u8(0x08);
            sock.write_all(&bytes).await.unwrap();
            match tokio::time::timeout(fact_budget::FACT_BUDGET, rx).await {
                Ok(Ok(_)) => routed += 1,
                Ok(Err(_)) => {}
                Err(_) => panic!("the faulted circuit kept the waiter"),
            }
        }
        assert_eq!(
            routed, 0,
            "{routed}/20 faulted circuits routed the reply behind the fault"
        );
    }

    /// `tcp_timeout` passed to `ServerConn::connect` must
    /// govern the read deadline, not the process environment.
    ///
    /// Setup: a mock server completes the PVA handshake then goes silent.
    /// With `tcp_timeout = 500ms` the link closes 500 ms after its last byte;
    /// read from `EPICS_PVA_CONN_TMO` (default → 40 s), it would stay up.
    ///
    /// pvxs upstream:
    ///   - inactivity timeout = `tcpTimeout`     (clientconn.cpp:71-72)
    ///   - echo interval = max(1, min(15, tcpTimeout × 3/8)) (clientconn.cpp:163-165)
    #[tokio::test]
    async fn pva_r2_tcp_timeout_applied() {
        use crate::proto::encode_size_into;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        // Build the mock server's three handshake frames.
        fn server_handshake_frames() -> Vec<u8> {
            let order = ByteOrder::Little;
            let mut buf = Vec::new();

            // Frame 1: SET_BYTE_ORDER (control, server→client).
            PvaHeader::control(true, order, ControlCommand::SetByteOrder.code(), 0)
                .write_into(&mut buf);

            // Frame 2: CONNECTION_VALIDATION request (server→client).
            let mut payload = Vec::new();
            payload.put_u32(0x10000, order); // buffer_size (match pvxs 0x10000)
            payload.put_u16(32_767, order); // registry_size
            encode_size_into(1, order, &mut payload); // 1 auth method
            encode_string_into("anonymous", order, &mut payload);
            PvaHeader::application(
                true,
                order,
                Command::ConnectionValidation.code(),
                payload.len() as u32,
            )
            .write_into(&mut buf);
            buf.extend_from_slice(&payload);

            buf
        }

        fn server_validated_frame() -> Vec<u8> {
            let order = ByteOrder::Little;
            let mut buf = Vec::new();
            // CONNECTION_VALIDATED with Status::ok() (single byte 0xFF).
            let payload = vec![0xFFu8];
            PvaHeader::application(
                true,
                order,
                Command::ConnectionValidated.code(),
                payload.len() as u32,
            )
            .write_into(&mut buf);
            buf.extend_from_slice(&payload);
            buf
        }

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
            .await
            .expect("bind mock server");
        let addr = listener.local_addr().expect("mock server addr");

        // Mock server task: complete handshake then hold the socket open
        // without writing more bytes.
        tokio::spawn(async move {
            if let Ok((mut sock, _)) = listener.accept().await {
                let _ = sock.write_all(&server_handshake_frames()).await;
                // Drain the client's CONNECTION_VALIDATION reply (a single
                // write from the client; one read is sufficient).
                let mut drain = [0u8; 512];
                let _ =
                    tokio::time::timeout(Duration::from_millis(200), sock.read(&mut drain)).await;
                let _ = sock.write_all(&server_validated_frame()).await;
                // Drop the write half but keep the read half alive so TCP
                // doesn't send FIN — the client's reader stays pending and
                // the only exit is the heartbeat idle timeout.
                let (reader_half, _writer_half) = sock.into_split();
                // Hold reader_half so the OS doesn't RST the connection.
                tokio::time::sleep(Duration::from_secs(10)).await;
                drop(reader_half);
            }
        });

        let tcp_timeout = Duration::from_millis(500);
        let clock = Arc::new(crate::liveness_clock::ManualClock::default());

        let conn = ServerConn::connect_on(
            &crate::test_reactor(),
            addr,
            b"testuser",
            b"testhost",
            ConnConfig {
                tcp_timeout,
                max_message_size: None,
            },
            LivenessClock::Manual(clock.clone()),
        )
        .await
        .expect("handshake must succeed");

        assert!(conn.is_alive(), "connection must be alive after handshake");

        clock.advance(tcp_timeout);
        within_budget(
            &format!("a link silent for tcp_timeout = {tcp_timeout:?} outlived it"),
            || !conn.is_alive(),
        )
        .await;
    }

    /// The client heartbeat must use an application `CMD_ECHO`, which pvxs
    /// servers answer, NOT a control EchoRequest, which pvxs drains and
    /// ignores (conn.cpp:180-194). A pvxs-shaped peer that replies only to
    /// application echo must keep a Rust client alive past several heartbeat
    /// intervals.
    ///
    /// On a [`ManualClock`]: each tick is known to be evaluated once the
    /// next one is armed, and each probe known answered once `idle_for`
    /// reads zero, so load cannot stretch the silence the read deadline sees.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn pva_rs_71_app_echo_keeps_pvxs_link_alive() {
        use crate::liveness_clock::ManualClock;
        use crate::proto::encode_size_into;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let order = ByteOrder::Little;

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
            .await
            .expect("bind mock server");
        let addr = listener.local_addr().expect("mock server addr");
        let answer = Arc::new(AtomicBool::new(true));
        let answer_server = answer.clone();

        // pvxs-shaped server: complete the handshake, then drain control
        // frames and reply ONLY to application CMD_ECHO with a
        // server-direction CMD_ECHO (serverconn.cpp:166-178), while
        // `answer` holds.
        tokio::spawn(async move {
            let Ok((mut sock, _)) = listener.accept().await else {
                return;
            };

            // Handshake frame 1+2: SET_BYTE_ORDER + CONNECTION_VALIDATION.
            let mut hs = Vec::new();
            PvaHeader::control(true, order, ControlCommand::SetByteOrder.code(), 0)
                .write_into(&mut hs);
            let mut vpayload = Vec::new();
            vpayload.put_u32(0x10000, order);
            vpayload.put_u16(32_767, order);
            encode_size_into(1, order, &mut vpayload);
            encode_string_into("anonymous", order, &mut vpayload);
            PvaHeader::application(
                true,
                order,
                Command::ConnectionValidation.code(),
                vpayload.len() as u32,
            )
            .write_into(&mut hs);
            hs.extend_from_slice(&vpayload);
            if sock.write_all(&hs).await.is_err() {
                return;
            }

            // The client's CONNECTION_VALIDATION reply.
            let mut hdr = [0u8; 8];
            if sock.read_exact(&mut hdr).await.is_err() {
                return;
            }
            let len = u32::from_le_bytes([hdr[4], hdr[5], hdr[6], hdr[7]]) as usize;
            if sock.read_exact(&mut vec![0u8; len]).await.is_err() {
                return;
            }

            // CONNECTION_VALIDATED (Status::ok()).
            let mut vd = Vec::new();
            PvaHeader::application(true, order, Command::ConnectionValidated.code(), 1)
                .write_into(&mut vd);
            vd.push(0xFFu8);
            if sock.write_all(&vd).await.is_err() {
                return;
            }

            // Echo pump, until the client hangs up.
            while sock.read_exact(&mut hdr).await.is_ok() {
                let payload_len = u32::from_le_bytes([hdr[4], hdr[5], hdr[6], hdr[7]]) as usize;
                if payload_len > 0 {
                    let mut body = vec![0u8; payload_len];
                    if sock.read_exact(&mut body).await.is_err() {
                        break;
                    }
                }
                let is_control = hdr[2] & HeaderFlags::CONTROL != 0;
                // A control EchoRequest is drained with no reply, exactly
                // like pvxs.
                if !is_control
                    && hdr[3] == Command::Echo.code()
                    && answer_server.load(Ordering::SeqCst)
                {
                    let mut reply = Vec::with_capacity(8);
                    PvaHeader::application(true, order, Command::Echo.code(), 0)
                        .write_into(&mut reply);
                    if sock.write_all(&reply).await.is_err() {
                        break;
                    }
                }
            }
        });

        // tcp_timeout = 2 s → hb_interval = max(1, 2×3/8) = 1 s.
        const HB: Duration = Duration::from_secs(1);
        let clock = Arc::new(ManualClock::default());
        let conn = ServerConn::connect_on(
            &crate::test_reactor(),
            addr,
            b"testuser",
            b"testhost",
            ConnConfig {
                tcp_timeout: Duration::from_secs(2),
                max_message_size: None,
            },
            LivenessClock::Manual(clock.clone()),
        )
        .await
        .expect("handshake must succeed");
        assert!(conn.is_alive(), "connection must be alive after handshake");

        // A bound on the event, not a margin on the deadline: the clock
        // does not move while it runs.
        async fn within(what: &str, mut done: impl FnMut() -> bool) {
            tokio::time::timeout(Duration::from_secs(10), async {
                while !done() {
                    tokio::time::sleep(Duration::from_millis(1)).await;
                }
            })
            .await
            .unwrap_or_else(|_| panic!("{what}"));
        }
        // The immediate first tick is skipped, so tick `n` (at n·HB) is
        // armed `n + 1`th; it has been evaluated once tick `n + 1` is armed.
        let evaluated = |n: usize| clock.ticks().len() >= n + 2;

        within("the first heartbeat tick was never armed", || evaluated(0)).await;
        for n in 1..=10 {
            clock.advance(HB);
            within(&format!("tick {n} was never evaluated"), || evaluated(n)).await;
            within(&format!("the probe of tick {n} was never answered"), || {
                conn.idle_for() == Duration::ZERO
            })
            .await;
            assert!(conn.is_alive(), "tick {n} closed an answered link");
        }

        // Silence from here: the link closes tcp_timeout after the last
        // answer, at +2 s, and not before.
        answer.store(false, Ordering::SeqCst);
        clock.advance(HB);
        within("tick 11 was never evaluated", || evaluated(11)).await;
        assert!(
            conn.is_alive(),
            "closed a link silent for only {:?}",
            conn.idle_for()
        );
        clock.advance(HB);
        within("a link silent for tcp_timeout was never closed", || {
            !conn.is_alive()
        })
        .await;
    }

    /// pvxs's default `tcpTimeout` (`client.h:1040`).
    const TCP_TIMEOUT: Duration = Duration::from_secs(40);

    /// A server's SET_BYTE_ORDER: bytes the client reads and answers with
    /// nothing.
    fn set_byte_order() -> Vec<u8> {
        let mut buf = Vec::new();
        PvaHeader::control(
            true,
            ByteOrder::Little,
            ControlCommand::SetByteOrder.code(),
            0,
        )
        .write_into(&mut buf);
        buf
    }

    /// A bound on an event, not a margin on a deadline: a manual clock does
    /// not move while this waits.
    async fn within_budget(what: &str, mut done: impl FnMut() -> bool) {
        tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            while !done() {
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
        })
        .await
        .unwrap_or_else(|_| panic!("{what}"));
    }

    /// A circuit with `tcp_timeout` on `clock`, plus the server's socket.
    async fn circuit_on(
        tcp_timeout: Duration,
        clock: &Arc<crate::liveness_clock::ManualClock>,
    ) -> (Arc<ServerConn>, tokio::net::TcpStream) {
        use tokio::io::AsyncWriteExt;
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let (mut sock, _) = listener.accept().await.unwrap();
            let hello = [set_byte_order(), validation_request(&["anonymous"])].concat();
            sock.write_all(&hello).await.unwrap();
            assert_eq!(read_validation_reply(&mut sock).await, "anonymous");
            sock.write_all(&validated(&[0xFF])).await.unwrap();
            sock
        });
        let conn = ServerConn::connect_on(
            &crate::test_reactor(),
            addr,
            b"op",
            b"box",
            ConnConfig {
                tcp_timeout,
                max_message_size: None,
            },
            LivenessClock::Manual(clock.clone()),
        )
        .await
        .unwrap();
        (conn, server.await.unwrap())
    }

    /// A server that stops sending is dropped `tcpTimeout` after the last
    /// byte it sent, as pvxs's bufferevent read timeout drops it
    /// (`clientconn.cpp:71-72`), not at the first echo tick after that.
    #[tokio::test]
    async fn a_silent_server_is_dropped_tcp_timeout_after_its_last_byte() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let clock = Arc::new(crate::liveness_clock::ManualClock::default());
        let (conn, sock) = circuit_on(TCP_TIMEOUT, &clock).await;
        let (mut rd, mut wr) = sock.into_split();
        // Reads the echo probes and answers none.
        tokio::spawn(async move {
            let mut sink = [0u8; 4096];
            while rd.read(&mut sink).await.is_ok_and(|n| n > 0) {}
        });

        clock.advance(Duration::from_secs(10));
        wr.write_all(&set_byte_order()).await.unwrap();
        within_budget("the bytes sent at 10 s were never read", || {
            conn.idle_for().is_zero()
        })
        .await;

        // tcpTimeout after the handshake, 30 s after the last byte.
        clock.advance(Duration::from_secs(30));
        within_budget("the read deadline never moved to the last byte", || {
            clock.armed().contains(&Duration::from_secs(50))
        })
        .await;
        assert!(
            conn.is_alive(),
            "dropped tcpTimeout after the handshake rather than after the last byte"
        );

        clock.advance(Duration::from_secs(10));
        within_budget("a server silent for tcpTimeout was not dropped", || {
            !conn.is_alive()
        })
        .await;
    }

    /// A server that stops reading is dropped `tcpTimeout` after the client's
    /// last write progress, as pvxs's bufferevent write timeout drops it,
    /// however live its own sending keeps the read side. A duplex, not a
    /// socket: kernel buffers grow and drain on their own schedule, a duplex
    /// holds exactly what it was given.
    #[tokio::test]
    async fn a_server_that_stops_reading_is_dropped_tcp_timeout_after_the_last_write() {
        let clock = Arc::new(crate::liveness_clock::ManualClock::default());
        let (conn, mut server_io) = duplex_circuit(&clock).await;
        stall_the_writer(&conn, &mut server_io, &clock).await;
        assert!(conn.is_alive(), "dropped before tcpTimeout");

        // tcpTimeout after the last write progress, 10 s after the last read.
        clock.advance(Duration::from_secs(10));
        within_budget(
            "a write stalled for tcpTimeout did not drop the server",
            || !conn.is_alive(),
        )
        .await;
    }

    /// A frame a sender wrote only part of is bounded by tcpTimeout like
    /// any write: the writer task owns the rest, and its stall drops the
    /// server.
    #[tokio::test]
    async fn a_frame_a_sender_wrote_part_of_stalls_like_any_write() {
        struct SenderWrites(tokio::io::WriteHalf<tokio::io::DuplexStream>);
        impl tokio::io::AsyncWrite for SenderWrites {
            fn poll_write(
                mut self: std::pin::Pin<&mut Self>,
                cx: &mut std::task::Context<'_>,
                buf: &[u8],
            ) -> std::task::Poll<std::io::Result<usize>> {
                std::pin::Pin::new(&mut self.0).poll_write(cx, buf)
            }
            fn poll_flush(
                mut self: std::pin::Pin<&mut Self>,
                cx: &mut std::task::Context<'_>,
            ) -> std::task::Poll<std::io::Result<()>> {
                std::pin::Pin::new(&mut self.0).poll_flush(cx)
            }
            fn poll_shutdown(
                mut self: std::pin::Pin<&mut Self>,
                cx: &mut std::task::Context<'_>,
            ) -> std::task::Poll<std::io::Result<()>> {
                std::pin::Pin::new(&mut self.0).poll_shutdown(cx)
            }
        }
        impl CircuitWrite for SenderWrites {
            fn writer_owns_stall(&self) -> bool {
                true
            }
            fn try_write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
                let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
                match tokio::io::AsyncWrite::poll_write(
                    std::pin::Pin::new(&mut self.0),
                    &mut cx,
                    buf,
                ) {
                    std::task::Poll::Ready(res) => res,
                    std::task::Poll::Pending => Err(std::io::ErrorKind::WouldBlock.into()),
                }
            }
        }
        let clock = Arc::new(crate::liveness_clock::ManualClock::default());
        let (conn, mut server_io) =
            duplex_circuit_over(&clock, |w| Box::new(SenderWrites(w))).await;
        stall_the_writer(&conn, &mut server_io, &clock).await;
        assert!(conn.is_alive(), "dropped before tcpTimeout");
        clock.advance(Duration::from_secs(10));
        within_budget(
            "a write stalled for tcpTimeout did not drop the server",
            || !conn.is_alive(),
        )
        .await;
    }

    /// A circuit on `clock` over a duplex, plus the server's end.
    async fn duplex_circuit(
        clock: &Arc<crate::liveness_clock::ManualClock>,
    ) -> (Arc<ServerConn>, tokio::io::DuplexStream) {
        duplex_circuit_over(clock, |w| Box::new(w)).await
    }

    /// [`duplex_circuit`], the client's write half wrapped by `half`.
    async fn duplex_circuit_over(
        clock: &Arc<crate::liveness_clock::ManualClock>,
        half: impl FnOnce(tokio::io::WriteHalf<tokio::io::DuplexStream>) -> DynWrite,
    ) -> (Arc<ServerConn>, tokio::io::DuplexStream) {
        use tokio::io::AsyncWriteExt;
        let (client_io, mut server_io) = tokio::io::duplex(64 * 1024);
        // The whole handshake waits in the duplex, so none of its reads parks
        // and the only deadlines armed after are the circuit's own.
        let hello = [
            set_byte_order(),
            validation_request(&["anonymous"]),
            validated(&[0xFF]),
        ]
        .concat();
        server_io.write_all(&hello).await.unwrap();
        let (reader, writer) = tokio::io::split(client_io);
        let conn = ServerConn::run_handshake_and_spawn(
            &crate::test_reactor(),
            "127.0.0.1:5075".parse().unwrap(),
            Dialed::plain(
                Box::new(reader),
                half(writer),
                &LivenessClock::Manual(clock.clone()),
            ),
            Arc::new(Login::own("op", "box")),
            ConnConfig {
                tcp_timeout: TCP_TIMEOUT,
                max_message_size: None,
            },
            Arc::default(),
        )
        .await
        .unwrap();
        (conn, server_io)
    }

    /// Stalls `conn`'s writer at 0 s, then has the server send at 30 s, so
    /// the write deadline falls 10 s before the read deadline.
    async fn stall_the_writer(
        conn: &ServerConn,
        server_io: &mut tokio::io::DuplexStream,
        clock: &crate::liveness_clock::ManualClock,
    ) {
        use tokio::io::AsyncWriteExt;
        // More than the duplex holds, to a server that reads no more.
        conn.send_sync(vec![0; 1 << 20]).unwrap();
        within_budget("the stalled write armed no deadline", || {
            clock.armed().len() == 2
        })
        .await;
        clock.advance(Duration::from_secs(30));
        server_io.write_all(&set_byte_order()).await.unwrap();
        within_budget("the bytes sent at 30 s were never read", || {
            conn.idle_for().is_zero()
        })
        .await;
    }

    /// A channel's close registration on `conn` for `sid`, as the router
    /// makes it from a CREATE_CHANNEL reply.
    fn registered(conn: &ServerConn, sid: u32) -> CloseEntry {
        let close: CloseEntry = Default::default();
        register_channel(
            sid,
            &ChanStat::new("CLOSE:PV"),
            close.clone(),
            &conn.circuit.by_sid_close,
            &conn.circuit.chan_stats,
        );
        close
    }

    /// Every way a circuit ends, whichever of its tasks sees it first, ends
    /// each channel's SID on it as a server's DESTROY_CHANNEL would: the
    /// channel reads as destroyed and its waiters wake, once. A channel only
    /// a connect holds has nothing else to wake it.
    #[tokio::test]
    async fn every_circuit_end_wakes_each_channel_once() {
        use futures_util::FutureExt;
        #[derive(Debug)]
        enum End {
            PeerEof,
            ReadTimeout,
            WriteStall,
            Close,
        }
        const CID: u32 = 9;
        for end in [End::PeerEof, End::ReadTimeout, End::WriteStall, End::Close] {
            let clock = Arc::new(crate::liveness_clock::ManualClock::default());
            let (conn, mut server_io) = duplex_circuit(&clock).await;
            let flag = registered(&conn, 7);
            let woken = flag.ended().notified();
            tokio::pin!(woken);
            woken.as_mut().enable();

            match end {
                End::PeerEof => drop(server_io),
                End::ReadTimeout => clock.advance(TCP_TIMEOUT),
                End::WriteStall => {
                    stall_the_writer(&conn, &mut server_io, &clock).await;
                    clock.advance(Duration::from_secs(10));
                }
                End::Close => conn.close(),
            }
            tokio::time::timeout(fact_budget::FACT_BUDGET, woken)
                .await
                .unwrap_or_else(|_| panic!("{end:?}: the channel was never woken"));
            assert!(flag.is_destroyed(), "{end:?}: not destroyed");
            assert!(!conn.is_alive(), "{end:?}: woken on a live circuit");

            // The SID ended with the circuit: the channel's release after it
            // ends nothing more.
            let again = flag.ended().notified();
            tokio::pin!(again);
            again.as_mut().enable();
            conn.release_channel(7, CID, &flag);
            assert!(again.now_or_never().is_none(), "{end:?}: woken twice");
        }

        // Released before the circuit ends: the release ends the SID and the
        // teardown, seen through a channel never released, does not again.
        let clock = Arc::new(crate::liveness_clock::ManualClock::default());
        let (conn, _server_io) = duplex_circuit(&clock).await;
        let flag = registered(&conn, 7);
        let other = registered(&conn, 8);
        conn.release_channel(7, CID, &flag);
        assert!(flag.is_destroyed(), "the release did not end the SID");
        let again = flag.ended().notified();
        tokio::pin!(again);
        again.as_mut().enable();
        let torn_down = other.ended().notified();
        tokio::pin!(torn_down);
        torn_down.as_mut().enable();
        conn.close();
        tokio::time::timeout(fact_budget::FACT_BUDGET, torn_down)
            .await
            .expect("the teardown never woke the other channel");
        assert!(again.now_or_never().is_none(), "released, then woken again");
    }

    /// The handshake is bounded by `tcpTimeout` from the server's last byte,
    /// as pvxs's bufferevent read timeout bounds it, and by nothing shorter.
    #[tokio::test]
    async fn a_slow_handshake_is_bounded_by_tcp_timeout_from_its_last_byte() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let (go, gone) = oneshot::channel::<()>();
        let (replied, reply) = oneshot::channel::<()>();
        tokio::spawn(async move {
            let (mut sock, _) = listener.accept().await.unwrap();
            sock.write_all(&set_byte_order()).await.unwrap();
            let _ = gone.await;
            sock.write_all(&validation_request(&["anonymous"]))
                .await
                .unwrap();
            let _ = read_validation_reply(&mut sock).await;
            let _ = replied.send(());
            // Never CONNECTION_VALIDATED.
            let mut sink = [0u8; 64];
            while sock.read(&mut sink).await.is_ok_and(|n| n > 0) {}
        });
        let clock = Arc::new(crate::liveness_clock::ManualClock::default());
        let reactor = crate::test_reactor();
        let connect = tokio::spawn({
            let clock = LivenessClock::Manual(clock.clone());
            async move {
                ServerConn::connect_on(
                    &reactor,
                    addr,
                    b"op",
                    b"box",
                    ConnConfig {
                        tcp_timeout: TCP_TIMEOUT,
                        max_message_size: None,
                    },
                    clock,
                )
                .await
                .map(|_| ())
            }
        });

        within_budget("the handshake read armed no deadline", || {
            clock.armed().contains(&TCP_TIMEOUT)
        })
        .await;
        clock.advance(Duration::from_secs(30));
        go.send(()).unwrap();
        // The byte order alone arms a deadline at 70 s when it is read after the
        // advance, so only the reply says that the last byte has been read.
        tokio::time::timeout(fact_budget::FACT_BUDGET, reply)
            .await
            .expect("the client never answered the validation request")
            .unwrap();
        within_budget(
            "the handshake deadline never moved to the last byte",
            || clock.armed().contains(&Duration::from_secs(70)),
        )
        .await;
        assert!(
            !connect.is_finished(),
            "the handshake ended before tcpTimeout"
        );

        clock.advance(Duration::from_secs(40));
        let got = tokio::time::timeout(fact_budget::FACT_BUDGET, connect)
            .await
            .expect("a handshake silent for tcpTimeout was not ended")
            .unwrap();
        assert!(matches!(got, Err(PvaError::Timeout)), "{got:?}");
    }

    /// [`ServerConn::connect_blocking`] completes the same handshake as
    /// [`ServerConn::connect`], on an ordinary host build.
    ///
    /// This is deliberately **not** covered by the `--cfg pva_blocking_client`
    /// suite run, which proves a different thing: that run rebuilds the crate
    /// with `dial_pva` selecting the blocking transport, so what it exercises is
    /// `connect`. Nothing in it ever calls this constructor, and a `--cfg` no
    /// manifest can set is not something a default build can be argued from. So
    /// the third constructor is asserted here, where the crate is compiled
    /// exactly as it ships, and the assertion is that the two transports are
    /// interchangeable at runtime rather than one replacing the other at build
    /// time.
    ///
    /// `#[tokio::test]` — the default `CurrentThread` flavor, on purpose. The
    /// two pump threads must be able to park while the runtime's only thread
    /// drives the handshake future, which is the property
    /// `runtime::task::spawn_dedicated_thread` establishes by declining to
    /// inherit a current-thread ambient handle. Run this on a `multi_thread`
    /// flavor and it passes either way, testing nothing.
    #[tokio::test]
    async fn connect_blocking_completes_the_same_handshake_as_connect() {
        use crate::proto::encode_size_into;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let order = ByteOrder::Little;
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
            .await
            .expect("bind mock server");
        let addr = listener.local_addr().expect("mock server addr");

        tokio::spawn(async move {
            let Ok((mut sock, _)) = listener.accept().await else {
                return;
            };
            // SET_BYTE_ORDER + CONNECTION_VALIDATION.
            let mut hs = Vec::new();
            PvaHeader::control(true, order, ControlCommand::SetByteOrder.code(), 0)
                .write_into(&mut hs);
            let mut payload = Vec::new();
            payload.put_u32(0x10000, order);
            payload.put_u16(32_767, order);
            encode_size_into(1, order, &mut payload);
            encode_string_into("anonymous", order, &mut payload);
            PvaHeader::application(
                true,
                order,
                Command::ConnectionValidation.code(),
                payload.len() as u32,
            )
            .write_into(&mut hs);
            hs.extend_from_slice(&payload);
            let _ = sock.write_all(&hs).await;

            // Drain the client's CONNECTION_VALIDATION reply, then validate.
            let mut drain = [0u8; 512];
            let _ = tokio::time::timeout(fact_budget::FACT_BUDGET, sock.read(&mut drain)).await;
            let mut ok = Vec::new();
            PvaHeader::application(true, order, Command::ConnectionValidated.code(), 1)
                .write_into(&mut ok);
            ok.push(0xFF);
            let _ = sock.write_all(&ok).await;

            // Hold the circuit open past the assertions below, silent: a
            // finite pump read timeout would tear the connection down here.
            tokio::time::sleep(Duration::from_secs(5)).await;
        });

        let conn = ServerConn::connect_blocking(
            &crate::test_reactor(),
            addr,
            b"testuser",
            b"testhost",
            ConnConfig {
                tcp_timeout: Duration::from_secs(30),
                max_message_size: None,
            },
        )
        .await
        .expect("blocking handshake must succeed");

        assert!(
            conn.is_alive(),
            "connection must be alive after the blocking handshake"
        );

        // An idle circuit stays up. The reader pump's `SO_RCVTIMEO` ends the
        // connection when it expires, so this is what fails if it is ever given
        // a finite deadline instead of `PumpConfig`'s effectively-infinite
        // default. `tcp_timeout` is 30 s, so the read deadline has no opinion
        // yet either.
        tokio::time::sleep(Duration::from_millis(2500)).await;
        assert!(
            conn.is_alive(),
            "an idle blocking circuit must outlive 2.5 s of silence: the reader \
             pump's receive timeout is not an idle-disconnect bound"
        );
    }

    /// The blocking pump transport, on whichever backend the build has: its
    /// connect holds no thread wherever there is a readiness poller. Linux-only
    /// for the blackhole below.
    #[cfg(target_os = "linux")]
    mod blocking_dial_tests {
        use super::*;
        use epics_base_rs::runtime::blocking_io::MAX_DIAL_WORKERS;

        /// A local address whose SYNs the kernel drops: a listening socket
        /// with a full accept queue (the `epics-ca-rs`
        /// `connect_deadline_tests::syn_blackhole` mechanism). Linux
        /// (`tcp_abort_on_overflow = 0`, the default) answers an overflowing
        /// SYN with silence, so the connecting peer sits in SYN-SENT and
        /// retries — a deterministic unanswered dial with no route off the
        /// box and no firewall.
        ///
        /// Saturation is *verified*, not assumed: a handshake completing
        /// through the SYN queue lands in the accept queue a beat after the
        /// filler's `connect()` returns, so a dial racing right behind a
        /// single unverified filler can still be admitted (observed: the
        /// late-dial test's connection beat the filler into the queue). The
        /// probe loop below keeps adding established fillers until a fresh
        /// nonblocking connect is still unanswered 300 ms in — on loopback a
        /// queued handshake completes in microseconds and a dropped SYN's
        /// first retransmit is at ~1 s, so an unanswered probe proves the
        /// queue is full. Closing the probe in SYN-SENT aborts the attempt
        /// (no further retransmits), so it cannot steal a slot later.
        ///
        /// Returns the blackhole address, the listener, and the fillers
        /// occupying the queue; the caller keeps them alive (and never
        /// accepts) for as long as the blackhole must hold.
        pub(super) fn syn_blackhole() -> (SocketAddr, socket2::Socket, Vec<std::net::TcpStream>) {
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

        /// One poll of `dial`, on no task. A dial's first poll issues its
        /// `connect()` on the poller, so dials polled once are out before any
        /// dial polled after them.
        pub(super) fn pending<F: Future>(dial: &mut std::pin::Pin<Box<F>>) -> bool {
            let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
            dial.as_mut().poll(&mut cx).is_pending()
        }

        /// `MAX_DIAL_WORKERS` unanswered blocking-transport dials leave a
        /// live server's dial unqueued, as they do for `dial_ready`.
        #[epics_macros_rs::epics_test]
        async fn unanswered_dials_leave_a_live_blocking_dial_unqueued() {
            let holes: Vec<_> = (0..MAX_DIAL_WORKERS).map(|_| syn_blackhole()).collect();
            let mut hung: Vec<_> = holes
                .iter()
                .map(|&(addr, ..)| Box::pin(dial_blocking(addr, Duration::from_secs(30))))
                .collect();
            for (i, dial) in hung.iter_mut().enumerate() {
                assert!(pending(dial), "unanswered dial {i} resolved at once");
            }

            let live = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
            let live_addr = live.local_addr().expect("addr");
            let acceptor = std::thread::spawn(move || live.accept().expect("accept").0);
            dial_blocking(live_addr, fact_budget::FACT_BUDGET)
                .await
                .unwrap_or_else(|e| {
                    panic!("the live dial waited behind {MAX_DIAL_WORKERS} unanswered ones: {e}")
                });
            for (i, dial) in hung.iter_mut().enumerate() {
                assert!(
                    pending(dial),
                    "unanswered dial {i} resolved: the blackhole did not hold"
                );
            }
            drop(acceptor.join().expect("acceptor"));
        }
    }

    #[cfg(target_os = "linux")]
    mod dial_failure_tests {
        use super::*;

        /// A dial this process cannot make is `ResourceExhausted`, which the
        /// channel holds off for itself; a refusal is the server's `Io`. The
        /// fd limit is the process's, so it runs in a process of its own.
        #[test]
        fn a_dial_with_no_socket_left_is_no_servers_failure() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
            let addr = listener.local_addr().expect("addr");
            let held = named_port::HeldPort::closed_tcp();
            let refused_at = SocketAddr::from(([127, 0, 0, 1], held.port));
            epics_base_rs::runtime::task::test_block_on(async move {
                // The first dial starts what every dial shares.
                dial_pva(addr, fact_budget::FACT_BUDGET)
                    .await
                    .expect("a listener answers");
                let refused = dial_pva(refused_at, fact_budget::FACT_BUDGET).await;
                assert!(
                    matches!(refused, Err(PvaError::Io(_))),
                    "{:?}",
                    refused.err()
                );
                let no_fd = {
                    let _held = own_process::NoFdLeft::hold();
                    dial_pva(addr, fact_budget::FACT_BUDGET).await
                };
                assert!(
                    matches!(no_fd, Err(PvaError::ResourceExhausted(_))),
                    "{:?}",
                    no_fd.err()
                );
            });
        }
    }

    /// The dial seam must never occupy a callback-band worker.
    ///
    /// Exec-backend-only: the callback band being pinned is the exec
    /// executor's. `dial_pva` here connects on the readiness poller, and the
    /// tests of the blocking transport call `dial_blocking`.
    /// Linux-only for the same reason as `epics-ca-rs`'s
    /// `connect_deadline_tests`: `syn_blackhole` relies on Linux
    /// answering an accept-queue-overflowing SYN with silence
    /// (`tcp_abort_on_overflow = 0`, the default); macOS/BSD answer it with
    /// an RST and the dial resolves immediately.
    #[cfg(all(exec_backend, target_os = "linux"))]
    mod dial_band_tests {
        use super::blocking_dial_tests::{pending, syn_blackhole};
        use super::*;
        use epics_base_rs::runtime::blocking_io::MAX_DIAL_WORKERS;
        use std::future::Future;

        /// While a dial toward an unanswering server is in flight, other work
        /// spawned on the same callback band still runs: a synchronous
        /// `connect_timeout` would park the band's single worker for the
        /// whole bound and starve the canary.
        #[test]
        fn stalled_dial_releases_the_callback_band() {
            let (addr, _listener, _fillers) = syn_blackhole();

            // The dial, spawned exactly as `ns_task` is: `runtime::task::spawn`
            // → the default (Medium) callback band and its single worker.
            let (dial_tx, _dial_rx) = std::sync::mpsc::channel();
            crate::test_reactor().spawn(async move {
                let _ = dial_tx.send(dial_pva(addr, Duration::from_secs(10)).await.map(|_| ()));
            });
            // Let the band worker take the dial task and enter the connect.
            std::thread::sleep(Duration::from_millis(300));

            // Canary on the same band, behind the stalled dial.
            let (tx, rx) = std::sync::mpsc::channel();
            crate::test_reactor().spawn(async move {
                let _ = tx.send(());
            });
            assert!(
                rx.recv_timeout(Duration::from_secs(2)).is_ok(),
                "a stalled dial must not occupy the callback band: the canary \
                 spawned behind it did not run within 2 s, so the band's \
                 single worker is parked inside the dial"
            );
        }

        /// Boundary: a dial that completes only after SYN retransmission is
        /// still usable. The accept queue is drained ~2 s in, the client's
        /// next SYN retry (Linux RTO ladder: ~1 s, ~3 s, …) completes the
        /// handshake, and the returned write half carries bytes.
        #[test]
        fn dial_completing_after_syn_retry_is_usable() {
            let (addr, listener, fillers) = syn_blackhole();
            let started = std::time::Instant::now();

            let (bytes_tx, bytes_rx) = std::sync::mpsc::channel();
            let acceptor = std::thread::spawn(move || {
                std::thread::sleep(Duration::from_secs(2));
                // Drain the fillers (queued first, FIFO): frees the accept
                // queue so the dial's retried SYN completes. The next accept
                // after them is the late dial.
                for _ in 0..fillers.len() {
                    let _ = listener.accept().expect("drain a filler");
                }
                drop(fillers);
                let (ours, _) = listener.accept().expect("accept the late dial");
                let ours: std::net::TcpStream = ours.into();
                ours.set_read_timeout(Some(Duration::from_secs(10)))
                    .expect("read timeout");
                use std::io::Read;
                let mut buf = [0u8; 9];
                (&ours).read_exact(&mut buf).expect("read the dialed bytes");
                let _ = bytes_tx.send(buf);
            });

            // Write through the returned half, then hand BOTH halves to the
            // test: dropping the reader adapter shuts the socket down, so
            // the halves must outlive the acceptor's read.
            let (dial_tx, dial_rx) = std::sync::mpsc::channel();
            crate::test_reactor().spawn(async move {
                let res = match dial_pva(addr, Duration::from_secs(15)).await {
                    Ok((reader, mut writer)) => writer
                        .write_all(b"late-dial")
                        .await
                        .map(|()| (reader, writer))
                        .map_err(PvaError::Io),
                    Err(e) => Err(e),
                };
                let _ = dial_tx.send(res);
            });

            let _halves = dial_rx
                .recv_timeout(Duration::from_secs(12))
                .expect("dial must resolve before its 15 s bound")
                .expect("a dial completing after SYN retry must succeed");
            assert!(
                started.elapsed() >= Duration::from_millis(1900),
                "the dial resolved in {:?}, i.e. before the accept queue was \
                 drained — the blackhole did not hold and the test proved \
                 nothing about a late-completing dial",
                started.elapsed()
            );
            let got = bytes_rx
                .recv_timeout(Duration::from_secs(10))
                .expect("the late-dialed connection must carry bytes");
            assert_eq!(&got, b"late-dial");
            acceptor.join().expect("acceptor thread");
        }

        /// Boundary: a target that answers with RST (nothing listening)
        /// fails the dial promptly — the off-band hop must not turn a fast
        /// refusal into a slow one.
        #[test]
        fn dial_to_closed_target_fails_fast() {
            // Held and never listening → RST.
            let held = named_port::HeldPort::closed_tcp();
            let addr = std::net::SocketAddr::from(([127, 0, 0, 1], held.port));

            let started = std::time::Instant::now();
            let (tx, rx) = std::sync::mpsc::channel();
            crate::test_reactor().spawn(async move {
                let _ = tx.send(dial_pva(addr, Duration::from_secs(10)).await.map(|_| ()));
            });
            let res = rx
                .recv_timeout(Duration::from_secs(3))
                .expect("an RST-refused dial must resolve promptly");
            assert!(
                res.is_err(),
                "nothing listens at {addr}: the dial must fail"
            );
            assert!(
                started.elapsed() < Duration::from_secs(3),
                "the refusal took {:?}; the off-band hop must not delay it",
                started.elapsed()
            );
        }

        fn threads() -> usize {
            own_process::assert_alone("a thread count");
            std::fs::read_dir("/proc/self/task")
                .expect("task dir")
                .count()
        }

        /// N failed blocking-transport dials create no thread. Every
        /// `std::thread` creation leaks 128 B on RTEMS that is never returned,
        /// and a search engine whose name server is unreachable redials
        /// roughly every 10 s for as long as the IOC runs.
        ///
        /// Aimed at a blackhole so that a thread serving a dial would still be
        /// alive to be counted: a refusal would let it go before the count.
        #[test]
        fn sequential_failed_blocking_dials_create_no_thread() {
            // `threads` counts the process, so the process is this test's own.
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            const DIALS: usize = MAX_DIAL_WORKERS * 3;

            let (addr, _listener, _fillers) = syn_blackhole();
            let dial_once = || {
                let (tx, rx) = std::sync::mpsc::channel();
                crate::test_reactor().spawn(async move {
                    let _ = tx.send(
                        dial_blocking(addr, Duration::from_millis(200))
                            .await
                            .map(|_| ()),
                    );
                });
                rx.recv_timeout(Duration::from_secs(3))
                    .expect("the dial must resolve at its bound")
            };
            // The first starts the poller and whatever else starts on first use.
            assert!(matches!(dial_once(), Err(PvaError::Timeout)));
            let before = threads();
            for i in 0..DIALS {
                let res = dial_once();
                assert!(
                    matches!(res, Err(PvaError::Timeout)),
                    "dial {i} toward a blackhole must fail with Timeout, got {res:?}"
                );
            }
            let after = threads();
            assert!(
                after <= before,
                "{DIALS} failed dials took the thread count from {before} to {after}"
            );
        }

        /// Boundary: a blackholed dial fails at its bound (`tcp_timeout`),
        /// not at the end of the OS connect ladder.
        #[test]
        fn dial_times_out_at_the_application_bound() {
            let (addr, _listener, _fillers) = syn_blackhole();

            let started = std::time::Instant::now();
            let (tx, rx) = std::sync::mpsc::channel();
            crate::test_reactor().spawn(async move {
                let _ = tx.send(dial_pva(addr, Duration::from_millis(500)).await.map(|_| ()));
            });
            let res = rx
                .recv_timeout(Duration::from_secs(3))
                .expect("the dial must resolve at its application bound");
            assert!(
                matches!(res, Err(PvaError::Timeout)),
                "a blackholed dial must fail with Timeout at the application \
                 bound, got {res:?}"
            );
            assert!(
                started.elapsed() < Duration::from_secs(3),
                "the bound took {:?}; it must fire at ~500 ms, not wait out \
                 the OS connect ladder",
                started.elapsed()
            );
        }

        /// [`client_poller`] out of its restart pause, which resolves on its
        /// first poll.
        fn client_poller_now() -> Arc<epics_base_rs::runtime::readiness::Poller> {
            use std::future::Future;
            let mut get = std::pin::pin!(client_poller());
            match get
                .as_mut()
                .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()))
            {
                std::task::Poll::Ready(got) => got.expect("poller"),
                std::task::Poll::Pending => panic!("the poller is in its restart pause"),
            }
        }

        /// A poller whose thread stopped fails every arm, so `client_poller`
        /// starts another and the next dial connects on it. Shutting the
        /// process's poller down is this test's alone to do, so it runs in
        /// its own process.
        #[test]
        fn a_stopped_client_poller_is_replaced_for_the_next_dial() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            let stopped = client_poller_now();
            stopped.shutdown();
            let deadline =
                epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while stopped.stopped().is_none() {
                assert!(
                    std::time::Instant::now() < deadline,
                    "the poller never stopped"
                );
                std::thread::sleep(Duration::from_millis(1));
            }
            let next = client_poller_now();
            assert!(!Arc::ptr_eq(&stopped, &next));

            let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
            let addr = listener.local_addr().expect("addr");
            let (dial_tx, dial_rx) = std::sync::mpsc::channel();
            crate::test_reactor().spawn(async move {
                let _ = dial_tx.send(
                    connect_on_poller(addr, fact_budget::FACT_BUDGET)
                        .await
                        .is_ok(),
                );
            });
            let connected = dial_rx
                .recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the dial resolves");
            assert!(connected, "the dial after the stop connects");
        }

        /// A dial whose poller is in its restart pause waits it out before
        /// its `tcp_timeout` starts: a pause longer than the timeout ends in
        /// a connect, not in the server's `Timeout`. Shutting the process's
        /// poller down is this test's alone to do, so it runs in its own
        /// process.
        #[test]
        fn a_dial_waits_out_the_poller_pause_before_its_timeout() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            let deadline =
                epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            // The second stop in a row starts a pause of a second.
            for _ in 0..2 {
                let stopped = client_poller_now();
                stopped.shutdown();
                while stopped.stopped().is_none() {
                    assert!(
                        std::time::Instant::now() < deadline,
                        "the poller never stopped"
                    );
                    std::thread::sleep(Duration::from_millis(1));
                }
            }
            let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
            let addr = listener.local_addr().expect("addr");
            let (dial_tx, dial_rx) = std::sync::mpsc::channel();
            crate::test_reactor().spawn(async move {
                // not-a-wait: the bound under test, shorter than the pause.
                let tcp_timeout = Duration::from_millis(100);
                let _ = dial_tx.send(connect_on_poller(addr, tcp_timeout).await.map(|_| ()));
            });
            let dialed = dial_rx
                .recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the dial resolves");
            assert!(
                dialed.is_ok(),
                "the dial after the pause connects: {dialed:?}"
            );
        }

        /// A dial against a live listener that answers succeeds and the
        /// returned halves carry bytes. (SYN-ACK latency proper cannot be
        /// injected on loopback without privileges; delayed *completion* is
        /// covered by `dial_completing_after_syn_retry_is_usable`.)
        #[test]
        fn dial_to_live_listener_succeeds() {
            let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
            let addr = listener.local_addr().expect("addr");

            let (bytes_tx, bytes_rx) = std::sync::mpsc::channel();
            let acceptor = std::thread::spawn(move || {
                let (ours, _) = listener.accept().expect("accept the dial");
                ours.set_read_timeout(Some(Duration::from_secs(10)))
                    .expect("read timeout");
                use std::io::Read;
                let mut buf = [0u8; 4];
                (&ours).read_exact(&mut buf).expect("read the dialed bytes");
                let _ = bytes_tx.send(buf);
            });

            let (dial_tx, dial_rx) = std::sync::mpsc::channel();
            crate::test_reactor().spawn(async move {
                let res = match dial_pva(addr, Duration::from_secs(10)).await {
                    Ok((reader, mut writer)) => writer
                        .write_all(b"live")
                        .await
                        .map(|()| (reader, writer))
                        .map_err(PvaError::Io),
                    Err(e) => Err(e),
                };
                let _ = dial_tx.send(res);
            });

            let _halves = dial_rx
                .recv_timeout(Duration::from_secs(5))
                .expect("dial must resolve")
                .expect("a dial to a live listener must succeed");
            let got = bytes_rx
                .recv_timeout(Duration::from_secs(5))
                .expect("the dialed connection must carry bytes");
            assert_eq!(&got, b"live");
            acceptor.join().expect("acceptor thread");
        }

        /// `MAX_DIAL_WORKERS` dials toward hosts that never answer leave a
        /// live server's dial unqueued: pvxs connects on its loop
        /// (clientconn.cpp:74), and so does `dial_ready`.
        #[test]
        fn unanswered_dials_leave_a_live_dial_unqueued() {
            let holes: Vec<_> = (0..MAX_DIAL_WORKERS).map(|_| syn_blackhole()).collect();
            let mut hung: Vec<_> = holes
                .iter()
                .map(|&(addr, ..)| Box::pin(dial_pva(addr, Duration::from_secs(30))))
                .collect();
            for (i, dial) in hung.iter_mut().enumerate() {
                assert!(pending(dial), "unanswered dial {i} resolved at once");
            }

            let live = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
            let live_addr = live.local_addr().expect("addr");
            let acceptor = std::thread::spawn(move || live.accept().expect("accept").0);
            let (tx, rx) = std::sync::mpsc::channel();
            crate::test_reactor().spawn(async move {
                let _ = tx.send(
                    dial_pva(live_addr, Duration::from_secs(30))
                        .await
                        .map(|_| ()),
                );
            });
            rx.recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the live dial resolves at its bound")
                .unwrap_or_else(|e| {
                    panic!("the live dial waited behind {MAX_DIAL_WORKERS} unanswered ones: {e}")
                });
            for (i, dial) in hung.iter_mut().enumerate() {
                assert!(
                    pending(dial),
                    "unanswered dial {i} resolved: the blackhole did not hold"
                );
            }
            drop(acceptor.join().expect("acceptor"));
        }

        /// A connect abandoned in flight is closed, not left to the OS's SYN
        /// ladder: the drop of the connect hands the socket to the poll
        /// thread, which closes it — on both transports.
        #[test]
        fn a_dropped_dial_closes_its_connecting_socket() {
            assert_dropped_dial_closes(|addr| dial_pva(addr, Duration::from_secs(30)));
        }

        #[test]
        fn a_dropped_blocking_dial_closes_its_connecting_socket() {
            assert_dropped_dial_closes(|addr| dial_blocking(addr, Duration::from_secs(30)));
        }

        fn assert_dropped_dial_closes<F: Future>(dial: impl FnOnce(SocketAddr) -> F) {
            let (addr, listener, fillers) = syn_blackhole();
            let mut fut = Box::pin(dial(addr));
            assert!(
                pending(&mut fut),
                "a dial toward a blackhole must be pending"
            );
            drop(fut);
            // Un-blackhole: a socket still open would complete on its next
            // SYN retry (~1 s) and be accepted below.
            for _ in 0..fillers.len() {
                let _ = listener.accept().expect("drain a filler");
            }
            drop(fillers);
            listener
                // absence-window: an open socket's SYN retries (~1 s, ~3 s)
                // land here; a closed one sends none, and nothing orders
                // after a retry that never comes.
                .set_read_timeout(Some(Duration::from_secs(4)))
                .expect("accept timeout");
            match listener.accept() {
                Err(e) if epics_base_rs::runtime::blocking_io::is_socket_timeout(e.kind()) => {}
                Ok((ours, _)) => {
                    // Closed after its handshake completed: the peer sees EOF.
                    let ours: std::net::TcpStream = ours.into();
                    ours.set_read_timeout(Some(fact_budget::FACT_BUDGET))
                        .expect("read timeout");
                    use std::io::Read;
                    let n = (&ours)
                        .read(&mut [0u8; 1])
                        .expect("the abandoned connect is still open");
                    assert_eq!(n, 0, "the abandoned connect is still open");
                }
                Err(e) => panic!("accept on the abandoned dial: {e}"),
            }
        }
    }

    /// The reader never removes an op's entry, even once its last reply ended
    /// the op. The op task that registered it is woken by that very send and
    /// immediately re-arms the entry for warm GETs (`make_ioid_reusable`), so
    /// a reader-side removal after the send races the re-arm and deletes the
    /// slot the next warm-GET reply is routed to — the reply then drops
    /// silently and the GET times out.
    #[test]
    fn route_frame_leaves_an_ended_op_entry_to_its_registrant() {
        let (circuit, _) = fresh_router();
        let Circuit {
            by_ioid,
            ioid_to_cmd,
            ..
        } = &circuit;
        let ioid = 7u32;
        let order = ByteOrder::Little;
        let get_frame = |subcmd: u8| {
            let mut payload = Vec::new();
            payload.put_u32(ioid, order);
            payload.put_u8(subcmd);
            Status::ok().write_into(order, &mut payload);
            let header =
                PvaHeader::application(true, order, Command::Get.code(), payload.len() as u32);
            Frame {
                header,
                payload: payload.into(),
            }
        };
        let route = |frame: Frame| route_frame(frame, ROUTER_PEER, &circuit);
        let request = |subcmd: u8| {
            if let Some(mut entry) = by_ioid.get_mut(&ioid)
                && let IoidSlot::Gpr(op) = entry.value_mut()
            {
                op.requested(Command::Get.code(), subcmd);
            }
        };

        let (tx_init, mut rx_init) = oneshot::channel::<Reply>();
        let (tx_data, mut rx_data) = oneshot::channel::<Reply>();
        by_ioid.insert(
            ioid,
            IoidSlot::Gpr(GprOp::new(
                true,
                ReplyTo::Each(VecDeque::from([tx_init, tx_data])),
            )),
        );
        ioid_to_cmd.insert(ioid, Command::Get.code());

        request(0x08);
        route(get_frame(0x08)).unwrap();
        request(0x00);
        route(get_frame(0x00)).unwrap();
        assert!(
            rx_init.try_recv().is_ok(),
            "INIT reply must reach the first sender"
        );
        assert!(
            rx_data.try_recv().is_ok(),
            "DATA reply must reach the second sender"
        );
        assert!(
            by_ioid.contains_key(&ioid),
            "an ended op's entry stays registered for the op that owns it"
        );

        // The op task's re-arm for warm GETs, then one warm GET.
        let (tx_warm, mut rx_warm) = oneshot::channel::<Reply>();
        by_ioid.insert(
            ioid,
            IoidSlot::Gpr(GprOp::new(false, ReplyTo::Armed(Some(tx_warm)))),
        );
        request(0x00);
        route(get_frame(0x00)).unwrap();
        assert!(
            rx_warm.try_recv().is_ok(),
            "the warm GET reply must route to the re-armed slot"
        );
    }

    /// A reply wakes its waiter once the op table is unlocked, whatever kind
    /// of slot it waits in: a waiter on another thread that is woken under
    /// the table's guard spins on it at its next lookup.
    #[test]
    fn a_reply_wakes_its_waiter_with_the_op_table_unlocked() {
        use std::task::{Context, Wake, Waker};
        const IOID: u32 = 5;
        struct Probe {
            by_ioid: Arc<IoidMap<IoidSlot>>,
            locked: Mutex<Vec<bool>>,
        }
        impl Wake for Probe {
            fn wake(self: Arc<Self>) {
                self.wake_by_ref();
            }
            fn wake_by_ref(self: &Arc<Self>) {
                let locked = self.by_ioid.try_get_mut(&IOID).is_locked();
                self.locked.lock().push(locked);
            }
        }
        enum Waiter {
            Once(oneshot::Receiver<Reply>),
            Stream(mpsc::UnboundedReceiver<Reply>),
        }
        let order = ByteOrder::Little;
        let answer = |cmd: Command| {
            let mut payload = Vec::new();
            payload.put_u32(IOID, order);
            if cmd != Command::GetField {
                payload.put_u8(0x00);
            }
            Status::ok().write_into(order, &mut payload);
            let header = PvaHeader::application(true, order, cmd.code(), payload.len() as u32);
            Frame {
                header,
                payload: payload.into(),
            }
        };
        let gpr = |to: ReplyTo| {
            let mut op = GprOp::new(false, to);
            op.requested(Command::Get.code(), 0x00);
            IoidSlot::Gpr(op)
        };
        let kinds: [(&str, Box<dyn Fn() -> (IoidSlot, Waiter, Command)>); 4] = [
            (
                "each",
                Box::new(|| {
                    let (tx, rx) = oneshot::channel();
                    let slot = gpr(ReplyTo::Each(VecDeque::from([tx])));
                    (slot, Waiter::Once(rx), Command::Get)
                }),
            ),
            (
                "armed",
                Box::new(|| {
                    let (tx, rx) = oneshot::channel();
                    let slot = gpr(ReplyTo::Armed(Some(tx)));
                    (slot, Waiter::Once(rx), Command::Get)
                }),
            ),
            (
                "stream",
                Box::new(|| {
                    let (tx, rx) = mpsc::unbounded_channel();
                    let slot = gpr(ReplyTo::Stream(tx));
                    (slot, Waiter::Stream(rx), Command::Get)
                }),
            ),
            (
                "info",
                Box::new(|| {
                    let (tx, rx) = oneshot::channel();
                    (
                        IoidSlot::Info(Some(tx)),
                        Waiter::Once(rx),
                        Command::GetField,
                    )
                }),
            ),
        ];
        for (kind, make) in kinds {
            let (circuit, _) = fresh_router();
            let (slot, mut waiter, cmd) = make();
            circuit.by_ioid.insert(IOID, slot);
            circuit.ioid_to_cmd.insert(IOID, cmd.code());
            let probe = Arc::new(Probe {
                by_ioid: circuit.by_ioid.clone(),
                locked: Mutex::default(),
            });
            let waker = Waker::from(probe.clone());
            let mut cx = Context::from_waker(&waker);
            let parked = match &mut waiter {
                Waiter::Once(rx) => std::pin::Pin::new(rx).poll(&mut cx).is_pending(),
                Waiter::Stream(rx) => rx.poll_recv(&mut cx).is_pending(),
            };
            assert!(
                parked,
                "{kind}: the waiter had a reply before one was routed"
            );
            route_frame(answer(cmd), ROUTER_PEER, &circuit).expect("a well-formed frame routes");
            assert_eq!(
                *probe.locked.lock(),
                [false],
                "{kind}: woken once, with the op table unlocked"
            );
        }
    }

    /// The type an op's INIT reply declares is stored with the op's slot
    /// held, so an op released meanwhile leaves none behind.
    #[test]
    fn an_ops_type_is_kept_with_its_slot_held() {
        use crate::pvdata::{FieldDesc, ScalarType};
        const IOID: u32 = 5;
        let (circuit, _) = fresh_router();
        circuit
            .by_ioid
            .insert(IOID, IoidSlot::Gpr(GprOp::new(false, ReplyTo::Armed(None))));
        std::thread::scope(|threads| {
            // Holds the store up at its last step.
            let store = circuit.op_introspection.entry(IOID);
            threads.spawn(|| {
                circuit.keep_introspection(IOID, FieldDesc::Scalar(ScalarType::Double));
            });
            // A lookup takes the slot for an instant; a hold lasts.
            let (start, mut held) = (std::time::Instant::now(), 0);
            while held < 100 && start.elapsed() < fact_budget::FACT_BUDGET {
                let locked = circuit.by_ioid.try_get_mut(&IOID).is_locked();
                held = if locked { held + 1 } else { 0 };
                std::thread::yield_now();
            }
            drop(store);
            assert_eq!(held, 100, "the type was stored with the op's slot free");
        });
        assert!(circuit.op_introspection.contains_key(&IOID));

        circuit.op_introspection.clear();
        circuit.by_ioid.insert(IOID, IoidSlot::Ended);
        circuit.keep_introspection(IOID, FieldDesc::Scalar(ScalarType::Double));
        assert!(
            circuit.op_introspection.is_empty(),
            "an ended op's was kept"
        );
    }

    /// An op on `ioid` whose INIT reply declared an `any`.
    fn hold_typed(circuit: &Circuit, ioid: u32, slot: IoidSlot) {
        circuit.by_ioid.insert(ioid, slot);
        circuit
            .op_introspection
            .insert(ioid, crate::pvdata::FieldDesc::Variant);
    }

    fn gpr_in(state: GprState) -> IoidSlot {
        IoidSlot::Gpr(GprOp {
            state,
            ..GprOp::new(false, ReplyTo::Armed(None))
        })
    }

    fn echo_answer(circuit: &Circuit) {
        let header = PvaHeader::application(true, ByteOrder::Little, Command::Echo.code(), 0);
        let payload = Vec::new().into();
        route_frame(Frame { header, payload }, ROUTER_PEER, circuit).expect("an ECHO routes");
    }

    /// The IOIDs `circuit` holds, all of them with their op's type.
    fn held_ioids(circuit: &Circuit) -> Vec<u32> {
        let mut held: Vec<u32> = circuit.by_ioid.iter().map(|e| *e.key()).collect();
        held.sort_unstable();
        let mut typed: Vec<u32> = circuit.op_introspection.iter().map(|e| *e.key()).collect();
        typed.sort_unstable();
        assert_eq!(held, typed);
        held
    }

    /// A released op is kept only if it holds a type and may be answered yet.
    #[test]
    fn only_an_op_that_may_be_answered_is_retired() {
        let monitor = |circuit: &Circuit| {
            let sink =
                crate::client_native::monitor_queue::MonitorSink::new(1, false, &circuit.fence);
            IoidSlot::Monitor(sink.0)
        };
        let (circuit, _) = fresh_router();
        for (ioid, slot) in [
            (1, gpr_in(GprState::Exec)),
            (2, gpr_in(GprState::GetOPut)),
            (3, monitor(&circuit)),
            (4, IoidSlot::Ended),
            (5, gpr_in(GprState::Idle)),
            (6, gpr_in(GprState::Done)),
        ] {
            hold_typed(&circuit, ioid, slot);
        }
        circuit.by_ioid.insert(7, gpr_in(GprState::Exec));
        circuit.by_ioid.insert(8, monitor(&circuit));
        for ioid in 1..=8 {
            circuit.forget_ioid(ioid);
        }
        assert_eq!(held_ioids(&circuit), [1, 2, 3, 4]);
        circuit.forget_ioid(1);
        assert_eq!(held_ioids(&circuit), [1, 2, 3, 4], "released twice");
        circuit.end();
        assert!(held_ioids(&circuit).is_empty());
    }

    /// An ECHO sent before an op's end says nothing of the replies sent
    /// before the server read that end.
    #[test]
    fn a_retired_op_ends_on_the_answer_to_an_echo_behind_it() {
        let (circuit, _) = fresh_router();
        let retire = |ioid| {
            hold_typed(&circuit, ioid, gpr_in(GprState::Exec));
            circuit.forget_ioid(ioid);
        };
        echo_answer(&circuit);
        retire(1);
        assert!(circuit.send_echo(ByteOrder::Little));
        retire(2);
        retire(3);
        assert!(circuit.send_echo(ByteOrder::Little));
        retire(4);
        assert_eq!(held_ioids(&circuit), [1, 2, 3, 4]);
        echo_answer(&circuit);
        assert_eq!(held_ioids(&circuit), [2, 3, 4]);
        echo_answer(&circuit);
        assert_eq!(held_ioids(&circuit), [4]);
        echo_answer(&circuit);
        assert_eq!(held_ioids(&circuit), [4], "an ECHO nobody asked for");
        assert!(circuit.send_echo(ByteOrder::Little));
        echo_answer(&circuit);
        assert!(held_ioids(&circuit).is_empty());
    }

    /// A server that answers no ECHO makes the client keep no more than the
    /// bound, the newest.
    #[test]
    fn the_oldest_retired_op_ends_past_the_bound() {
        let (circuit, _) = fresh_router();
        let bound = RetiredOps::BOUND as u32;
        for ioid in 0..bound {
            hold_typed(&circuit, ioid, gpr_in(GprState::Exec));
            circuit.forget_ioid(ioid);
        }
        assert_eq!(held_ioids(&circuit), Vec::from_iter(0..bound));
        hold_typed(&circuit, bound, gpr_in(GprState::Exec));
        circuit.forget_ioid(bound);
        assert_eq!(held_ioids(&circuit), Vec::from_iter(1..=bound));
    }

    /// On a live circuit the heartbeat's ECHO is the one that ends a retired
    /// op, whose IOID no other op gets before.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn a_retired_op_holds_its_ioid_until_the_heartbeat_is_answered() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let (conn, mut sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("X"));
        let codec = crate::codec::PvaCodec { big_endian: false };
        let (ioid, _replies) = conn.register_ioid_stream(1, Command::Get.code());
        conn.send_for_channel_sync(1, codec.build_get(1, ioid))
            .unwrap();
        conn.circuit
            .keep_introspection(ioid, crate::pvdata::FieldDesc::Variant);
        conn.cancel_op(ioid);

        let claim_again = || {
            conn.next_ioid.store(ioid, Ordering::Relaxed);
            let (next, _replies) = conn.register_ioid_stream(1, Command::Get.code());
            conn.unregister_ioid(next);
            next
        };
        assert_ne!(claim_again(), ioid);

        let LivenessClock::Manual(clock) = &conn.liveness_clock else {
            panic!("a validated circuit runs on a manual clock");
        };
        tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            // The first tick is immediate, and skipped.
            while clock.ticks().len() < 2 {
                tokio::task::yield_now().await;
            }
            clock.advance(Duration::from_secs(15));
            let mut header = [0u8; PvaHeader::SIZE];
            loop {
                sock.read_exact(&mut header).await.unwrap();
                let len = u32::from_le_bytes(header[4..].try_into().unwrap());
                sock.read_exact(&mut vec![0; len as usize]).await.unwrap();
                if header[3] == Command::Echo.code() {
                    break;
                }
            }
            assert_ne!(claim_again(), ioid);
            header[2] |= HeaderFlags::SERVER;
            sock.write_all(&header).await.unwrap();
            while claim_again() != ioid {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the answered heartbeat ended no retired op");
        assert!(held_ioids(&conn.circuit).is_empty());
    }

    /// A reply settles once the monitor frame its connection routed before
    /// it is handed on, as pvxs runs the update's and the reply's callbacks
    /// on one loop in wire order: a caller is woken then, though the circuit
    /// ended, and an op that takes its replies itself has it before.
    #[test]
    fn a_monitor_frame_holds_a_waiting_caller_and_leaves_a_put_op_its_reply() {
        struct Count(Arc<std::sync::atomic::AtomicUsize>);
        impl crate::client_native::monitor_queue::Deliver for Count {
            fn deliver(&mut self, _: &Frame) -> bool {
                self.0.fetch_add(1, Ordering::SeqCst);
                true
            }
            fn closed(&mut self) {}
            fn cancelled(&mut self) {}
        }
        let (circuit, _) = fresh_router();
        let Circuit {
            by_ioid,
            ioid_to_cmd,
            fence,
            ..
        } = &circuit;
        let order = ByteOrder::Little;
        let route = |ioid: u32, cmd: Command| {
            let mut payload = Vec::new();
            payload.put_u32(ioid, order);
            payload.put_u8(0x00);
            if cmd == Command::Put {
                Status::ok().write_into(order, &mut payload);
            }
            let header = PvaHeader::application(true, order, cmd.code(), payload.len() as u32);
            route_frame(
                Frame {
                    header,
                    payload: payload.into(),
                },
                ROUTER_PEER,
                &circuit,
            )
            .expect("a well-formed frame routes")
        };
        let (sink, monitor) =
            crate::client_native::monitor_queue::MonitorSink::new(4, false, fence);
        let handed = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        monitor.attach_unrun(Box::new(Count(handed.clone())));
        by_ioid.insert(1, IoidSlot::Monitor(sink));
        ioid_to_cmd.insert(1, Command::Monitor.code());
        let (tx, mut rx) = mpsc::unbounded_channel::<Reply>();
        let mut put = GprOp::new(false, ReplyTo::Stream(tx));
        put.state = GprState::Exec;
        by_ioid.insert(2, IoidSlot::Gpr(put));
        ioid_to_cmd.insert(2, Command::Put.code());
        let (tx, mut caller) = oneshot::channel::<Reply>();
        by_ioid.insert(3, IoidSlot::Info(Some(tx)));
        ioid_to_cmd.insert(3, Command::GetField.code());

        route(1, Command::Monitor);
        route(3, Command::GetField);
        route(2, Command::Put);
        circuit.end();
        assert!(
            caller
                .try_recv()
                .is_err_and(|e| e == oneshot::error::TryRecvError::Empty)
        );
        let reply = rx.try_recv().expect("the reply is routed");
        let mut settled = std::pin::pin!(reply.settle());
        let mut poll = || {
            settled
                .as_mut()
                .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()))
                .is_ready()
        };
        assert!(!poll(), "the update is still queued");
        fence.hand_on_ready();
        assert_eq!(handed.load(Ordering::SeqCst), 1);
        assert!(poll());
        assert!(caller.try_recv().is_ok());
    }

    /// Whoever uses a link's outbox takes the replies in, and with one goes the
    /// receiver its put's task waits on.
    #[test]
    fn a_reply_that_is_sent_wakes_its_waiter_whoever_takes_it() {
        const ROUNDS: usize = 100_000;
        struct Woken(AtomicBool);
        impl std::task::Wake for Woken {
            fn wake(self: Arc<Self>) {
                self.0.store(true, Ordering::SeqCst);
            }
        }
        let order = ByteOrder::Little;
        let reply = || Reply {
            frame: Frame {
                header: PvaHeader::application(true, order, Command::Put.code(), 0),
                payload: Vec::new().into(),
            },
            after: FencePoint::default(),
        };
        let next = Mutex::new(None::<mpsc::UnboundedSender<Reply>>);
        let begun = AtomicU64::new(0);
        let ended = Mutex::new(None);
        let (mut sent, mut asleep) = (0, 0);
        std::thread::scope(|threads| {
            threads.spawn(|| {
                for round in 0..ROUNDS {
                    let tx = loop {
                        if let Some(tx) = next.lock().take() {
                            break tx;
                        }
                        std::thread::yield_now();
                    };
                    let reply = reply();
                    begun.fetch_add(1, Ordering::SeqCst);
                    // Moves the send across the receiver's end.
                    for step in 0..round % 100 {
                        std::hint::black_box(step);
                    }
                    let sent = tx.send(reply).is_ok();
                    *ended.lock() = Some(sent);
                }
            });
            for round in 1..=ROUNDS as u64 {
                let woken = Arc::new(Woken(AtomicBool::new(false)));
                let task = std::task::Waker::from(Arc::clone(&woken));
                let (tx, mut rx) = mpsc::unbounded_channel();
                let asked = rx.poll_recv(&mut std::task::Context::from_waker(&task));
                assert!(asked.is_pending());
                *next.lock() = Some(tx);
                while begun.load(Ordering::SeqCst) != round {
                    std::thread::yield_now();
                }
                drop(rx);
                let is_sent = loop {
                    if let Some(is_sent) = ended.lock().take() {
                        break is_sent;
                    }
                    std::thread::yield_now();
                };
                sent += usize::from(is_sent);
                asleep += usize::from(is_sent && !woken.0.load(Ordering::SeqCst));
            }
        });
        assert!(sent > 0);
        assert_eq!(asleep, 0, "of {sent} sent");
    }

    /// pvxs runs `handle_CONNECTION_VALIDATION` whenever the frame arrives
    /// (clientconn.cpp:215-288): a server that restarts validation on a
    /// live circuit gets a fresh auth selection and reply, and a following
    /// CONNECTION_VALIDATED (:290-319) leaves the circuit up.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn a_mid_stream_connection_validation_is_answered() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let (conn, mut sock) = validated_circuit().await;
        sock.write_all(&validation_request(&["anonymous", "ca"]))
            .await
            .unwrap();
        let auth = tokio::time::timeout(fact_budget::FACT_BUDGET, read_validation_reply(&mut sock))
            .await
            .expect("no reply to a mid-stream CONNECTION_VALIDATION");
        assert_eq!(auth, "ca");
        // Only a reader the CONNECTION_VALIDATED left running answers the
        // reply behind it.
        let mut frames = validated(&[0xFF]);
        frames.extend_from_slice(&unclaimed_create_reply(5));
        sock.write_all(&frames).await.unwrap();
        #[derive(Debug, PartialEq)]
        enum Seen {
            Closed,
            Frame { control: bool, command: u8 },
        }
        let (mut buf, mut tmp) = (Vec::new(), [0u8; 4096]);
        fact_budget::barrier::until_async(
            "a mid-stream CONNECTION_VALIDATED closed the circuit",
            |s| *s == Seen::Closed,
            |s| {
                *s == Seen::Frame {
                    control: false,
                    command: Command::DestroyChannel.code(),
                }
            },
            async |remaining| loop {
                if let Ok(Some((frame, n))) = try_parse_frame_role(&buf, PeerRole::Server) {
                    buf.drain(..n);
                    return Some(Seen::Frame {
                        control: frame.header.flags.is_control(),
                        command: frame.header.command,
                    });
                }
                match tokio::time::timeout(remaining, sock.read(&mut tmp)).await {
                    Err(_) => return None,
                    Ok(Ok(0)) | Ok(Err(_)) => return Some(Seen::Closed),
                    Ok(Ok(n)) => buf.extend_from_slice(&tmp[..n]),
                }
            },
        )
        .await;
        assert!(conn.is_alive());
    }

    /// A CONNECTION_VALIDATION or CONNECTION_VALIDATED that does not decode
    /// resets the circuit mid-stream as at startup (clientconn.cpp:247-251,
    /// :297-301).
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn a_malformed_mid_stream_validation_frame_closes_the_circuit() {
        use tokio::io::AsyncWriteExt;
        for bad in [
            validated(&[]),
            validation_request(&[])[..PvaHeader::SIZE + 6].to_vec(),
        ] {
            let mut bad = bad;
            let len = (bad.len() - PvaHeader::SIZE) as u32;
            bad[4..8].copy_from_slice(&len.to_le_bytes());
            let (conn, mut sock) = validated_circuit().await;
            sock.write_all(&bad).await.unwrap();
            tokio::time::timeout(fact_budget::FACT_BUDGET, async {
                while conn.is_alive() {
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            })
            .await
            .expect("a malformed validation frame left the circuit up");
        }
    }

    /// A channel frame a dead circuit refuses never left, so it is not in
    /// the channel's tx: pvxs counts what `enqueueTxBody` queued, and a
    /// connection without a bev queues nothing.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn a_frame_a_dead_circuit_refuses_is_not_counted() {
        let (conn, _sock) = validated_circuit().await;
        conn.close();
        // The reader ends every registered channel on its way out, under
        // this gate.
        let _routing = conn.circuit.route_gate.lock();
        let stats = ChanStat::new("DEAD:PV");
        register(&conn, 7, &stats);

        assert!(matches!(
            conn.send_for_channel_sync(7, vec![0; 16]),
            Err(PvaError::Disconnected)
        ));
        assert_eq!(stats.tx.load(Ordering::Relaxed), 0);
        assert_eq!(conn.channel_reports(false).len(), 1, "refused by its SID");
    }

    /// pvxs counts the DESTROY_CHANNEL a channel's end enqueues in the
    /// channel's `statTx` (`client.cpp:185`).
    // RTEMS-EXEC-MODEL-ALLOW(1): unverified - written for the exec-backend
    // suite (hand-built test runtime, mock TCP server), not yet run there.
    #[tokio::test]
    async fn release_channel_counts_its_destroy_channel() {
        let (conn, _sock) = validated_circuit().await;
        let stats = ChanStat::new("X:PV");
        let flag = register(&conn, 7, &stats);
        conn.release_channel(7, 3, &flag);
        assert_eq!(
            stats.tx.load(Ordering::Relaxed),
            (PvaHeader::SIZE + 8) as u64
        );
    }

    /// The client's release ends the SID as a server destroy does: the
    /// channel reads as destroyed and a frame for the SID is refused as
    /// [`PvaError::Disconnected`], which runs the op again.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn a_released_sid_refuses_frames() {
        let (conn, _sock) = validated_circuit().await;
        let (sid, cid) = (12u32, 3u32);
        let destroyed = register(&conn, sid, &ChanStat::new("B78:PV"));
        let get = |ioid| crate::codec::PvaCodec { big_endian: false }.build_get(sid, ioid);
        conn.send_for_channel_sync(sid, get(1))
            .expect("a live SID takes frames");

        conn.release_channel(sid, cid, &destroyed);
        assert!(destroyed.is_destroyed());
        assert!(matches!(
            conn.send_for_channel_sync(sid, get(2)),
            Err(PvaError::Disconnected)
        ));
    }

    /// No frame queued after `close` reaches the socket, whoever queued it:
    /// the reader's raw replies and `end_sid` included, or a send that passed
    /// its liveness check just before. Repeated because the writer picked
    /// between the two at random.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn a_closed_circuit_writes_no_frame_queued_after_close() {
        use tokio::io::AsyncReadExt;
        for _ in 0..20 {
            let (conn, mut sock) = validated_circuit().await;
            conn.close();
            let _ = conn
                .circuit
                .outbox
                .send(crate::codec::PvaCodec { big_endian: false }.build_destroy_channel(1, 2));
            let mut written = Vec::new();
            tokio::time::timeout(fact_budget::FACT_BUDGET, sock.read_to_end(&mut written))
                .await
                .expect("a closed circuit ends its stream")
                .unwrap();
            assert!(written.is_empty(), "{} bytes after close", written.len());
        }
    }

    /// `close` ends every op in flight before it returns, as pvxs
    /// `Connection::cleanup` disconnects each op (`clientconn.cpp:176-205`):
    /// a GET's reply waiters and a PUT's stream read the lost circuit without
    /// waiting for the reader task.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn close_ends_the_ops_in_flight_before_it_returns() {
        let (conn, _sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("X"));
        let (_, mut get_init, mut get_data) = conn.register_ioid_twoshot(1, Command::Get.code());
        let (_, mut put) = conn.register_ioid_stream(1, Command::Put.code());
        conn.close();
        use epics_base_rs::runtime::sync::mpsc::error::TryRecvError as Stream;
        use tokio::sync::oneshot::error::TryRecvError;
        assert!(matches!(get_init.try_recv(), Err(TryRecvError::Closed)));
        assert!(matches!(get_data.try_recv(), Err(TryRecvError::Closed)));
        assert!(matches!(put.try_recv(), Err(Stream::Disconnected)));
    }

    /// Runs `during` inside the end of `conn`, which has SID 1: behind the
    /// end of its line and ahead of its channels'.
    fn while_ending(conn: &ServerConn, during: impl FnOnce()) {
        conn.line().open(Number::of(0), false);
        std::thread::scope(|threads| {
            let held = conn.circuit.by_sid_close.get_mut(&1).unwrap();
            threads.spawn(|| conn.close());
            let begun = std::time::Instant::now();
            while !conn.line().places().is_empty() {
                assert!(begun.elapsed() < fact_budget::FACT_BUDGET, "no end");
                std::thread::yield_now();
            }
            during();
            drop(held);
        });
    }

    /// A link's put on SID 1, its first request's place at `order`.
    fn put_at(conn: &ServerConn, order: u64) -> (u32, mpsc::UnboundedReceiver<Reply>) {
        conn.register_ioid_in_turn(1, Command::Put.code(), Some(Number::of(order)))
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn a_puts_request_counts_from_when_it_left_and_until_its_answer() {
        let (conn, _sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("X"));
        let (ioid, _replies) = put_at(&conn, 1);
        let asked_after = |step: &dyn Fn(&mut GprOp)| {
            match conn.circuit.by_ioid.get_mut(&ioid).unwrap().value_mut() {
                IoidSlot::Gpr(op) => step(op),
                _ => unreachable!("a put's op"),
            }
            conn.asked(ioid)
        };
        let put = Command::Put.code();
        assert_eq!(conn.asked(ioid), None);
        for init_then_readback in [0x08, 0x40] {
            let now = Instant::now();
            let asked = asked_after(&|op| op.requested(put, init_then_readback));
            assert!(asked >= Some(now), "{init_then_readback:#x}");
            let asked = asked_after(&|op| {
                assert!(op.answer(ioid, init_then_readback, true).unwrap());
            });
            assert_eq!(asked, None, "{init_then_readback:#x}");
        }
        assert_eq!(asked_after(&|op| op.requested(put, 0)), None);
    }

    fn later() -> Option<Instant> {
        let budget = fact_budget::FACT_BUDGET;
        Some(epics_base_rs::runtime::task::deadline_from_now(budget))
    }

    #[track_caller]
    fn assert_refused(sent: PvaResult<bool>) {
        assert!(matches!(sent, Err(PvaError::Disconnected)), "{sent:?}");
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn an_ended_circuit_opens_no_place() {
        let (conn, _sock) = validated_circuit().await;
        conn.close();
        conn.line().open(Number::of(1), false);
        assert_eq!(conn.line().places(), []);
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn an_ending_circuit_refuses_a_puts_init_behind_an_open_place() {
        let (conn, _sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("X"));
        while_ending(&conn, || {
            let [_ahead, (ioid, _replies)] = [1, 2].map(|order| put_at(&conn, order));
            assert_refused(conn.send_in_turn(1, ioid, Vec::new(), later()));
        });
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn an_ending_circuit_refuses_a_puts_next_request_behind_an_open_place() {
        let (conn, _sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("X"));
        let (ioid, _replies) = put_at(&conn, 1);
        let init = crate::codec::PvaCodec { big_endian: false }.build_put_init(1, ioid, &[]);
        assert!(!conn.send_in_turn(1, ioid, init, later()).unwrap());
        while_ending(&conn, || {
            let _ahead = put_at(&conn, 2);
            conn.circuit.open_turn(ioid, None, false);
            assert_refused(conn.send_in_turn(1, ioid, Vec::new(), later()));
        });
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn an_ending_circuit_refuses_a_put_asked_again_behind_an_open_place() {
        let (conn, _sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("X"));
        while_ending(&conn, || {
            let [_ahead, (first, _replies)] = [1, 2].map(|order| put_at(&conn, order));
            let (again, _replies) = conn.register_ioid_in_place_of(first, 1, Command::Put.code());
            assert_refused(conn.send_in_turn(1, again, Vec::new(), later()));
        });
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn a_put_that_is_asked_again_is_ahead_all_along() {
        let (conn, _sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("X"));
        let [(mut first, _replies), (second, _seconds)] = [1, 2].map(|at| put_at(&conn, at));
        let put = crate::client_native::channel::OwedPut::new(1);
        put.goes_by(|| ((Arc::downgrade(&conn), first), ()));
        let gone = Arc::default();
        std::thread::scope(|threads| {
            let asked_again = threads.spawn(|| {
                for _ in 0..20_000 {
                    put.goes_by(|| {
                        let cmd = Command::Put.code();
                        first = conn.register_ioid_in_place_of(first, 1, cmd).0;
                        ((Arc::downgrade(&conn), first), ())
                    });
                }
            });
            while !asked_again.is_finished() {
                assert!(put.is_ahead((&conn, second), &gone));
            }
        });
    }

    /// Another put of its channel ends it while its own task is about to send.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn an_ended_put_sends_no_init() {
        let (conn, _sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("X"));
        for due in [later(), None] {
            let (ioid, _replies) = put_at(&conn, 1);
            conn.end_in_turn(ioid, OpEnd::Cancel);
            assert_refused(conn.send_in_turn(1, ioid, Vec::new(), due));
        }
    }

    /// The end of a put wakes its waiter, whose waker is the caller's own.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn a_waker_that_panics_leaves_no_circuit_that_sends_nothing() {
        use std::task::{Context, Wake, Waker};
        use tokio::io::AsyncReadExt;
        struct Panics;
        impl Wake for Panics {
            fn wake(self: Arc<Self>) {
                panic!("by design");
            }
        }
        let (conn, mut sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("X"));
        let [(ahead, _replies), (ioid, mut replies)] = [1, 2].map(|order| put_at(&conn, order));
        let codec = crate::codec::PvaCodec { big_endian: false };
        let init = codec.build_put_init(1, ioid, &[]);
        assert!(conn.send_in_turn(1, ioid, init.clone(), later()).unwrap());
        conn.end_in_turn(ioid, OpEnd::Cancel);
        let waker = Waker::from(Arc::new(Panics));
        assert!(
            replies
                .poll_recv(&mut Context::from_waker(&waker))
                .is_pending()
        );

        let leave = std::panic::AssertUnwindSafe(|| conn.leave_turn(ahead));
        assert!(std::panic::catch_unwind(leave).is_err());
        assert!(conn.circuit.send_echo(ByteOrder::Little));

        let mut echo = Vec::new();
        PvaHeader::application(false, ByteOrder::Little, Command::Echo.code(), 0)
            .write_into(&mut echo);
        let sent = [init, codec.build_destroy_request(1, ioid), echo].concat();
        let mut got = vec![0; sent.len()];
        let read = sock.read_exact(&mut got);
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, read)
            .await
            .expect("nothing came")
            .unwrap();
        assert_eq!(got, sent);
    }

    /// The server may give a SID to its next channel once it has read the
    /// DESTROY_CHANNEL, while this side is still ending the ops of the first.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn a_put_of_an_ending_channel_is_not_sent_to_the_next_with_its_sid() {
        let (conn, _sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("ENDS:PV"));
        let next = ChanStat::new("NEXT:PV");
        let (ioid, _replies) = put_at(&conn, 1);
        let codec = crate::codec::PvaCodec { big_endian: false };
        let send = || conn.send_in_turn(1, ioid, codec.build_put_init(1, ioid, &[]), later());
        let sent = std::thread::scope(|threads| {
            let held = conn.circuit.by_ioid.get_mut(&ioid).unwrap();
            let ending = threads.spawn(|| {
                end_sid(
                    conn.circuit.by_sid_close.remove(&1).unwrap(),
                    codec.build_destroy_channel(1, 1),
                    |to, frame| to.send(frame),
                    &conn.circuit,
                )
            });
            let begun = std::time::Instant::now();
            while conn.circuit.ioid_to_sid.sid_of(ioid).is_some() {
                assert!(begun.elapsed() < fact_budget::FACT_BUDGET, "no end");
                std::thread::yield_now();
            }
            let _next = register(&conn, 1, &next);
            // Where another thread's send can run, it does.
            let sent = (!conn.circuit.line.turns.is_locked()).then(send);
            drop(held);
            ending.join().unwrap();
            sent.unwrap_or_else(send)
        });
        assert_refused(sent);
        assert_eq!(next.tx(), 0);
    }

    /// Its request waits for no turn, so nothing else would see to its end.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn an_ending_circuit_ends_a_put_at_once() {
        let (conn, _sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("X"));
        while_ending(&conn, || {
            let [_ahead, (ioid, _replies)] = [1, 2].map(|order| put_at(&conn, order));
            let _ = conn.send_in_turn(1, ioid, Vec::new(), later());
            conn.end_in_turn(ioid, OpEnd::Forget);
            assert!(!conn.circuit.by_ioid.contains_key(&ioid));
        });
    }

    /// A slot `queue_ioid_reply` adds takes the reply after the two
    /// `register_ioid_twoshot` queued; once the ioid is gone it is closed,
    /// so its await reads a lost connection instead of hanging.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn a_queued_reply_slot_takes_the_next_reply_or_is_closed() {
        use tokio::io::AsyncWriteExt;
        let (conn, mut sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("X"));
        let (ioid, init, data) = conn.register_ioid_twoshot(1, Command::Put.code());
        let codec = crate::codec::PvaCodec { big_endian: false };
        let put_frame = |subcmd: u8| {
            let mut payload = Vec::new();
            payload.put_u32(ioid, ByteOrder::Little);
            payload.put_u8(subcmd);
            Status::ok().write_into(ByteOrder::Little, &mut payload);
            let mut buf = Vec::new();
            PvaHeader::application(
                true,
                ByteOrder::Little,
                Command::Put.code(),
                payload.len() as u32,
            )
            .write_into(&mut buf);
            buf.extend_from_slice(&payload);
            buf
        };
        let subcmd = |reply: Reply| reply.frame.payload[4];
        let within = |rx| tokio::time::timeout(fact_budget::FACT_BUDGET, rx);

        conn.send_for_channel_sync(1, codec.build_put_init(1, ioid, &[]))
            .unwrap();
        sock.write_all(&put_frame(0x08)).await.unwrap();
        assert_eq!(subcmd(within(init).await.unwrap().unwrap()), 0x08);
        let queued = conn.queue_ioid_reply(ioid);
        conn.send_for_channel_sync(1, codec.build_put_get(1, ioid))
            .unwrap();
        sock.write_all(&put_frame(0x40)).await.unwrap();
        assert_eq!(subcmd(within(data).await.unwrap().unwrap()), 0x40);
        conn.send_for_channel_sync(1, codec.build_put(1, ioid, &[]))
            .unwrap();
        sock.write_all(&put_frame(0x00)).await.unwrap();
        assert_eq!(subcmd(within(queued).await.unwrap().unwrap()), 0x00);

        conn.unregister_ioid(ioid);
        assert!(within(conn.queue_ioid_reply(ioid)).await.unwrap().is_err());
    }

    /// An op the server's DESTROY_CHANNEL took stays gone when its task
    /// caches it for the warm path afterwards: the warm GET refuses to arm,
    /// and ending the op sends no DESTROY_REQUEST. pvxs's destroy takes the
    /// channel's ops (`clientget.cpp:380-404`) and nothing brings one back.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn an_op_cached_after_its_channel_was_destroyed_stays_gone() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let (conn, mut sock) = validated_circuit().await;
        let sid = 42u32;
        let destroyed = register(&conn, sid, &ChanStat::new("GONE:PV"));
        let (ioid, _init, _reply) = conn.register_ioid_twoshot(sid, Command::Get.code());

        let mut payload = Vec::new();
        payload.put_u32(sid, ByteOrder::Little);
        payload.put_u32(1, ByteOrder::Little);
        let mut frame = Vec::new();
        PvaHeader::application(
            true,
            ByteOrder::Little,
            Command::DestroyChannel.code(),
            payload.len() as u32,
        )
        .write_into(&mut frame);
        frame.extend_from_slice(&payload);
        sock.write_all(&frame).await.unwrap();
        tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            let slot = || conn.circuit.by_ioid.get(&ioid);
            while !matches!(slot().as_deref(), Some(IoidSlot::Ended)) {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the client did not handle the DESTROY_CHANNEL");
        assert!(destroyed.is_destroyed());
        assert!(
            conn.channel_reports(false).is_empty(),
            "the server's destroy left the channel's counters on its SID"
        );

        assert!(
            !conn.make_ioid_reusable(ioid),
            "the warm path kept an op whose channel the server destroyed"
        );
        let (tx, _rx) = oneshot::channel();
        assert!(
            matches!(
                conn.arm_ioid_reusable(ioid, tx),
                Err(PvaError::Disconnected)
            ),
            "a warm GET armed an op whose channel the server destroyed"
        );
        conn.cancel_op(ioid);

        // A DESTROY_REQUEST no op uses marks where the op's would have been.
        conn.send_sync(conn.destroy_request(u32::MAX, u32::MAX))
            .unwrap();
        let mut buf = Vec::new();
        let mut tmp = [0u8; 4096];
        let sent = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            let mut sent = Vec::new();
            loop {
                while let Ok(Some((frame, n))) = try_parse_frame_role(&buf, PeerRole::Server) {
                    buf.drain(..n);
                    if !frame.header.flags.is_control()
                        && frame.header.command == Command::DestroyRequest.code()
                    {
                        let at = |i: usize| {
                            u32::from_le_bytes(frame.payload[i..i + 4].try_into().unwrap())
                        };
                        if at(0) == u32::MAX {
                            return sent;
                        }
                        sent.push((at(0), at(4)));
                    }
                }
                let n = sock.read(&mut tmp).await.unwrap();
                assert!(n > 0, "the circuit closed before the marker");
                buf.extend_from_slice(&tmp[..n]);
            }
        })
        .await
        .expect("the marker DESTROY_REQUEST never came");
        assert!(
            sent.is_empty(),
            "the client destroyed an op the server had already taken: {sent:?}"
        );
    }

    /// An op cancelled while its channel ends, still bound to the SID, defines
    /// the types of a reply the server sent before it read DESTROY_CHANNEL,
    /// though the client's ECHO comes at once behind the cancel.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn an_op_cancelled_as_its_channel_ends_defines_its_late_replys_types() {
        use crate::pvdata::encode::{
            EncodeTypeCache, encode_pv_field, encode_type_desc, encode_type_desc_cached,
        };
        use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let order = ByteOrder::Little;
        let (conn, mut sock) = validated_circuit().await;
        let codec = crate::codec::PvaCodec { big_endian: false };
        register(&conn, 1, &ChanStat::new("ENDS:PV"));
        register(&conn, 2, &ChanStat::new("STAYS:PV"));
        let (late, _replies) = conn.register_ioid_stream(1, Command::Get.code());
        conn.send_for_channel_sync(1, codec.build_get(1, late))
            .unwrap();
        conn.circuit.keep_introspection(late, FieldDesc::Variant);
        let (info, info_reply) = conn.register_ioid_oneshot(2, Command::GetField.code());

        let cancel = || {
            conn.cancel_op(late);
            assert!(conn.circuit.send_echo(order));
        };
        let mut cancelled = false;
        end_sid(
            conn.circuit.by_sid_close.remove(&1).unwrap(),
            codec.build_destroy_channel(1, 1),
            |to, frame| {
                // Where another thread's cancel can run, it does.
                cancelled = !conn.circuit.chan_stats.try_get(&1).is_locked();
                if cancelled {
                    cancel();
                }
                to.send(frame)
            },
            &conn.circuit,
        );
        if !cancelled {
            cancel();
        }

        let ty = FieldDesc::Structure {
            struct_id: "late".into(),
            fields: vec![("n".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
        };
        let reply = |cmd: Command, ioid: u32, body: &[u8]| {
            let mut frame = Vec::new();
            PvaHeader::application(true, order, cmd.code(), 4 + body.len() as u32)
                .write_into(&mut frame);
            frame.put_u32(ioid, order);
            frame.extend_from_slice(body);
            frame
        };
        let mut types = EncodeTypeCache::default();
        let mut value = PvStructure::new("late");
        value.set("n", PvField::Scalar(ScalarValue::Int(1)));
        let mut data = vec![0x00];
        Status::ok().write_into(order, &mut data);
        let mut changed = crate::proto::BitSet::new();
        changed.set(0);
        data.extend_from_slice(&changed.encode(order));
        encode_type_desc_cached(&ty, order, &mut types, &mut data);
        encode_pv_field(&PvField::Structure(value), &ty, order, &mut data).unwrap();
        let mut named = Vec::new();
        Status::ok().write_into(order, &mut named);
        let mut spelled = named.clone();
        encode_type_desc_cached(&ty, order, &mut types, &mut named);
        encode_type_desc(&ty, order, &mut spelled);

        let answers = async {
            let mut buf = Vec::new();
            let mut tmp = [0u8; 4096];
            loop {
                while let Ok(Some((frame, n))) = try_parse_frame_role(&buf, PeerRole::Server) {
                    buf.drain(..n);
                    let answer = match Command::from_code(frame.header.command) {
                        _ if frame.header.flags.is_control() => continue,
                        Some(Command::Echo) => {
                            let mut echo = Vec::new();
                            PvaHeader::application(true, order, Command::Echo.code(), 0)
                                .write_into(&mut echo);
                            echo
                        }
                        Some(Command::DestroyChannel) => {
                            let mut both = reply(Command::Get, late, &data);
                            both.extend(reply(Command::GetField, info, &named));
                            both
                        }
                        _ => continue,
                    };
                    sock.write_all(&answer).await.unwrap();
                }
                let n = sock.read(&mut tmp).await.unwrap();
                assert!(n > 0, "the client closed the circuit");
                buf.extend_from_slice(&tmp[..n]);
            }
        };
        let got = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            tokio::select! {
                got = info_reply => got.expect("the circuit ended"),
                never = answers => never,
            }
        })
        .await
        .expect("the GET_FIELD got no reply");
        assert_eq!(
            got.frame().payload[4..],
            spelled,
            "the type the late reply defined"
        );
    }

    /// `end_sid` takes the SID out of the send gate before it unbinds the
    /// SID's ops; an op cancelled in between still holds its binding, and
    /// its DESTROY_REQUEST must not follow the SID's DESTROY_CHANNEL.
    // RTEMS-EXEC-MODEL-ALLOW(1): unverified - written for the exec-backend
    // suite (hand-built test runtime, mock TCP server), not yet run there.
    #[tokio::test]
    async fn an_op_cancelled_after_its_sid_left_the_gate_sends_nothing() {
        use tokio::io::AsyncReadExt;
        let (conn, mut sock) = validated_circuit().await;
        let sid = 42u32;
        register(&conn, sid, &ChanStat::new("GATE:PV"));
        let (ioid, _init, _reply) = conn.register_ioid_twoshot(sid, Command::Get.code());
        conn.circuit.chan_stats.remove(&sid);
        conn.cancel_op(ioid);

        conn.send_sync(conn.destroy_request(u32::MAX, u32::MAX))
            .unwrap();
        let mut buf = Vec::new();
        let mut tmp = [0u8; 4096];
        let sent = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            let mut sent = Vec::new();
            loop {
                while let Ok(Some((frame, n))) = try_parse_frame_role(&buf, PeerRole::Server) {
                    buf.drain(..n);
                    if !frame.header.flags.is_control()
                        && frame.header.command == Command::DestroyRequest.code()
                    {
                        let sid = u32::from_le_bytes(frame.payload[0..4].try_into().unwrap());
                        if sid == u32::MAX {
                            return sent;
                        }
                        sent.push(sid);
                    }
                }
                let n = sock.read(&mut tmp).await.unwrap();
                assert!(n > 0, "the circuit closed before the marker");
                buf.extend_from_slice(&tmp[..n]);
            }
        })
        .await
        .expect("the marker DESTROY_REQUEST never came");
        assert!(
            sent.is_empty(),
            "DESTROY_REQUEST for a SID that left the gate: {sent:?}"
        );
    }

    /// Control ECHO_REQUESTs are drained with no reply, as pvxs drains them
    /// (conn.cpp:189-191), so a flood of them queues nothing.
    // RTEMS-EXEC-MODEL-ALLOW(1): unverified - written for the exec-backend
    // suite (hand-built test runtime, mock TCP server), not yet run there.
    #[tokio::test]
    async fn control_echo_requests_draw_no_reply() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let (_conn, mut sock) = validated_circuit().await;
        let mut bytes = Vec::new();
        for i in 0..64 {
            PvaHeader::control(
                true,
                ByteOrder::Little,
                ControlCommand::EchoRequest.code(),
                i,
            )
            .write_into(&mut bytes);
        }
        bytes.extend_from_slice(&unclaimed_create_reply(1));
        sock.write_all(&bytes).await.unwrap();
        let (mut buf, mut tmp) = (Vec::new(), [0u8; 4096]);
        let first = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            loop {
                if let Ok(Some((frame, _))) = try_parse_frame_role(&buf, PeerRole::Server) {
                    return frame.header;
                }
                let n = sock.read(&mut tmp).await.unwrap();
                assert!(n > 0, "the client closed the circuit");
                buf.extend_from_slice(&tmp[..n]);
            }
        })
        .await
        .expect("the client never answered the CREATE_CHANNEL reply");
        assert!(
            !first.flags.is_control() && first.command == Command::DestroyChannel.code(),
            "the first frame after 64 ECHO_REQUESTs is {first:?}"
        );
    }

    /// An INIT reply whose op is gone stores no type descriptor: pvxs stores
    /// nothing for an IOID with no op (`clientget.cpp:445-456`), and only the
    /// circuit's end would have removed it.
    // RTEMS-EXEC-MODEL-ALLOW(1): unverified - written for the exec-backend
    // suite (hand-built test runtime, mock TCP server), not yet run there.
    #[tokio::test]
    async fn a_late_init_reply_stores_no_type_descriptor() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let (conn, mut sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("X"));
        let (live, _init, _reply) = conn.register_ioid_twoshot(1, Command::Get.code());
        conn.send_for_channel_sync(
            1,
            crate::codec::PvaCodec { big_endian: false }.build_get_init(1, live, &[]),
        )
        .unwrap();
        let desc = crate::pvdata::FieldDesc::Structure {
            struct_id: "epics:nt/NTNDArray:1.0".into(),
            fields: vec![("value".into(), crate::pvdata::FieldDesc::Variant)].into(),
        };
        let mut bytes = Vec::new();
        for ioid in [live, live + 1] {
            let order = ByteOrder::Little;
            let mut payload = Vec::new();
            payload.put_u32(ioid, order);
            payload.put_u8(0x08);
            Status::ok().write_into(order, &mut payload);
            crate::pvdata::encode::encode_type_desc(&desc, order, &mut payload);
            PvaHeader::application(true, order, Command::Get.code(), payload.len() as u32)
                .write_into(&mut bytes);
            bytes.extend_from_slice(&payload);
        }
        bytes.extend_from_slice(&unclaimed_create_reply(3));
        sock.write_all(&bytes).await.unwrap();
        let (mut buf, mut tmp) = (Vec::new(), [0u8; 4096]);
        tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            loop {
                if let Ok(Some((frame, n))) = try_parse_frame_role(&buf, PeerRole::Server) {
                    buf.drain(..n);
                    if frame.header.command == Command::DestroyChannel.code() {
                        return;
                    }
                    continue;
                }
                let n = sock.read(&mut tmp).await.unwrap();
                assert!(n > 0, "the client closed the circuit");
                buf.extend_from_slice(&tmp[..n]);
            }
        })
        .await
        .expect("the client never answered the CREATE_CHANNEL reply");
        assert!(conn.circuit.op_introspection.contains_key(&live));
        assert!(!conn.circuit.op_introspection.contains_key(&(live + 1)));
    }

    /// A reply a two-phase PUT did not request faults the circuit rather than
    /// answering the op's next request (pvxs `clientget.cpp:494-511`).
    // RTEMS-EXEC-MODEL-ALLOW(1): unverified - written for the exec-backend
    // suite (hand-built test runtime, mock TCP server), not yet run there.
    #[tokio::test]
    async fn an_unrequested_stream_reply_closes_the_circuit() {
        use tokio::io::AsyncWriteExt;
        let (conn, mut sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("X"));
        let (ioid, mut replies) = conn.register_ioid_stream(1, Command::Put.code());
        conn.send_for_channel_sync(
            1,
            crate::codec::PvaCodec { big_endian: false }.build_put(1, ioid, &[]),
        )
        .unwrap();
        let order = ByteOrder::Little;
        let mut done = Vec::new();
        for _ in 0..2 {
            let mut payload = Vec::new();
            payload.put_u32(ioid, order);
            payload.put_u8(0x00);
            Status::ok().write_into(order, &mut payload);
            PvaHeader::application(true, order, Command::Put.code(), payload.len() as u32)
                .write_into(&mut done);
            done.extend_from_slice(&payload);
        }
        sock.write_all(&done).await.unwrap();
        tokio::time::timeout(fact_budget::FACT_BUDGET, conn.wait_closed())
            .await
            .expect("a second PUT reply to one request left the circuit open");
        assert!(
            replies.recv().await.is_some(),
            "the requested reply is routed"
        );
        assert!(replies.recv().await.is_none(), "the unrequested one is not");
    }

    /// A GET/PUT/RPC reply on `ioid` with `subcmd` and `status`.
    fn op_reply(cmd: Command, ioid: u32, subcmd: u8, status: &Status) -> Vec<u8> {
        let order = ByteOrder::Little;
        let mut payload = Vec::new();
        payload.put_u32(ioid, order);
        payload.put_u8(subcmd);
        status.write_into(order, &mut payload);
        let mut frame = Vec::new();
        PvaHeader::application(true, order, cmd.code(), payload.len() as u32)
            .write_into(&mut frame);
        frame.extend_from_slice(&payload);
        frame
    }

    /// A reply its op's state does not expect faults the circuit, as pvxs
    /// checks the INIT and GET bits against `GPROp::state`
    /// (`clientget.cpp:494-511`): a GET exec answered with the readback bit,
    /// and a GET kept for warm reuse answered with nothing asked.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn a_reply_its_ops_state_does_not_expect_closes_the_circuit() {
        use tokio::io::AsyncWriteExt;
        let codec = crate::codec::PvaCodec { big_endian: false };
        let ok = Status::ok();
        let within = |what| tokio::time::timeout(fact_budget::FACT_BUDGET, what);
        for kept in [false, true] {
            let (conn, mut sock) = validated_circuit().await;
            let _channel = register(&conn, 1, &ChanStat::new("X"));
            let (ioid, init, data) = conn.register_ioid_twoshot(1, Command::Get.code());
            conn.send_for_channel_sync(1, codec.build_get_init(1, ioid, &[]))
                .unwrap();
            sock.write_all(&op_reply(Command::Get, ioid, 0x08, &ok))
                .await
                .unwrap();
            within(init).await.unwrap().unwrap();
            conn.send_for_channel_sync(1, codec.build_get(1, ioid))
                .unwrap();
            let unexpected = if kept {
                sock.write_all(&op_reply(Command::Get, ioid, 0x00, &ok))
                    .await
                    .unwrap();
                within(data).await.unwrap().unwrap();
                assert!(conn.make_ioid_reusable(ioid));
                op_reply(Command::Get, ioid, 0x00, &ok)
            } else {
                op_reply(Command::Get, ioid, 0x40, &ok)
            };
            sock.write_all(&unexpected).await.unwrap();
            tokio::time::timeout(fact_budget::FACT_BUDGET, conn.wait_closed())
                .await
                .unwrap_or_else(|_| {
                    panic!("an unexpected reply (kept: {kept}) left the circuit open")
                });
        }
    }

    /// A reply for an op its last reply ended is dropped and the circuit
    /// stays up, as pvxs no longer finds the op (`clientget.cpp:443-456`): a
    /// one-call PUT's completion sent twice, and a refused INIT sent twice.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, mock TCP server).
    #[tokio::test]
    async fn a_reply_to_an_ended_op_is_dropped() {
        use tokio::io::AsyncWriteExt;
        let codec = crate::codec::PvaCodec { big_endian: false };
        let ok = Status::ok();
        let within = |what| tokio::time::timeout(fact_budget::FACT_BUDGET, what);
        for refused in [false, true] {
            let (conn, mut sock) = validated_circuit().await;
            let _channel = register(&conn, 1, &ChanStat::new("X"));
            let (ioid, init, data) = conn.register_ioid_twoshot(1, Command::Put.code());
            conn.send_for_channel_sync(1, codec.build_put_init(1, ioid, &[]))
                .unwrap();
            let last = if refused {
                op_reply(Command::Put, ioid, 0x08, &Status::error("no"))
            } else {
                sock.write_all(&op_reply(Command::Put, ioid, 0x08, &ok))
                    .await
                    .unwrap();
                within(init).await.unwrap().unwrap();
                conn.send_for_channel_sync(1, codec.build_put(1, ioid, &[]))
                    .unwrap();
                op_reply(Command::Put, ioid, 0x00, &ok)
            };
            // An op after them, whose reply the reader reaches only past both.
            let (next, next_init, _) = conn.register_ioid_twoshot(1, Command::Get.code());
            conn.send_for_channel_sync(1, codec.build_get_init(1, next, &[]))
                .unwrap();
            let wire = [last.clone(), last, op_reply(Command::Get, next, 0x08, &ok)].concat();
            sock.write_all(&wire).await.unwrap();
            within(next_init).await.unwrap().unwrap_or_else(|_| {
                panic!("a stale reply (refused: {refused}) closed the circuit")
            });
            assert!(conn.is_alive());
            drop(data);
        }
    }

    /// A `pvas://` dial goes through the backend's own dial, so a build with
    /// no tokio reactor fails the handshake a non-TLS server cannot complete.
    #[cfg(feature = "tls")]
    #[epics_macros_rs::epics_test]
    async fn connect_tls_dials_on_every_backend() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let server = std::thread::spawn(move || drop(listener.accept()));
        let tls = Arc::new(crate::auth::TlsClientConfig {
            config: Arc::new(
                rustls::ClientConfig::builder()
                    .with_root_certificates(rustls::RootCertStore::empty())
                    .with_no_client_auth(),
            ),
            trust_roots: Arc::new(rustls::RootCertStore::empty()),
        });
        let res = ServerConn::connect_tls(
            &crate::test_reactor(),
            addr,
            "localhost",
            tls,
            b"op",
            b"box",
            ConnConfig {
                tcp_timeout: fact_budget::FACT_BUDGET,
                max_message_size: None,
            },
        )
        .await;
        assert!(res.is_err(), "a closed peer completed a TLS handshake");
        server.join().unwrap();
    }

    /// A self-signed `localhost` server, and a client that trusts it.
    #[cfg(feature = "tls")]
    pub(crate) fn localhost_tls() -> (rustls::ServerConfig, crate::auth::TlsClientConfig) {
        let mut subject = rcgen::DistinguishedName::new();
        subject.push(rcgen::DnType::CommonName, "ioc");
        localhost_tls_named(subject)
    }

    /// [`localhost_tls`] with a certificate for `subject`.
    #[cfg(feature = "tls")]
    fn localhost_tls_named(
        subject: rcgen::DistinguishedName,
    ) -> (rustls::ServerConfig, crate::auth::TlsClientConfig) {
        let mut params =
            rcgen::CertificateParams::new(vec!["localhost".to_string(), "127.0.0.1".to_string()])
                .unwrap();
        params.distinguished_name = subject;
        let key = rcgen::KeyPair::generate().unwrap();
        let cert_der = params.self_signed(&key).unwrap().der().clone();
        let key = rustls::pki_types::PrivatePkcs8KeyDer::from(key.serialize_der());
        let server_cfg = rustls::ServerConfig::builder()
            .with_no_client_auth()
            .with_single_cert(vec![cert_der.clone()], key.into())
            .unwrap();
        let mut roots = rustls::RootCertStore::empty();
        roots.add(cert_der).unwrap();
        let trust_roots = Arc::new(roots);
        let client_cfg = crate::auth::TlsClientConfig {
            config: Arc::new(
                rustls::ClientConfig::builder()
                    .with_root_certificates(trust_roots.clone())
                    .with_no_client_auth(),
            ),
            trust_roots,
        };
        (server_cfg, client_cfg)
    }

    /// A circuit says it is TLS by what it runs over, not by whether the
    /// server's certificate names an account.
    #[cfg(feature = "tls")]
    #[epics_macros_rs::epics_test]
    async fn a_circuit_to_a_certificate_without_a_common_name_is_tls() {
        use tokio::io::{AsyncRead, AsyncWrite, AsyncWriteExt};

        async fn validate(mut io: impl AsyncRead + AsyncWrite + Unpin) {
            let hello = [set_byte_order(), validation_request(&["anonymous"])].concat();
            io.write_all(&hello).await.expect("hello");
            io.flush().await.expect("flush");
            read_validation_reply(&mut io).await;
            io.write_all(&validated(&[0xFF])).await.expect("validated");
            io.flush().await.expect("flush");
        }

        /// What the client says of a circuit: `is_tls`, and the account.
        async fn seen(subject: Option<rcgen::DistinguishedName>) -> (bool, Option<String>) {
            let clock = LivenessClock::System;
            let conn = || ConnConfig {
                tcp_timeout: fact_budget::FACT_BUDGET,
                max_message_size: None,
            };
            let (client_io, server_io) = tokio::io::duplex(64 * 1024);
            let (rd, wr) = tokio::io::split(client_io);
            let (rd, wr): (DynRead, DynWrite) = (Box::new(rd), Box::new(wr));
            let client = async |dialed| {
                ServerConn::run_handshake_and_spawn(
                    &crate::test_reactor(),
                    ROUTER_PEER,
                    dialed,
                    Arc::new(Login::own("op", "box")),
                    conn(),
                    Arc::default(),
                )
                .await
                .expect("circuit")
            };
            let circuit = match subject {
                None => {
                    let dialed = Dialed::plain(rd, wr, &clock);
                    tokio::join!(client(dialed), validate(server_io)).0
                }
                Some(subject) => {
                    let (server_cfg, client_cfg) = localhost_tls_named(subject);
                    let name = rustls::pki_types::ServerName::try_from("localhost").unwrap();
                    let acceptor = tokio_rustls::TlsAcceptor::from(Arc::new(server_cfg));
                    let dial = async {
                        let budget = fact_budget::FACT_BUDGET;
                        let dialed = tls_over(rd, wr, name, &client_cfg, budget, &clock).await;
                        client(dialed.expect("TLS handshake")).await
                    };
                    let serve = async {
                        validate(acceptor.accept(server_io).await.expect("accept")).await;
                    };
                    tokio::join!(dial, serve).0
                }
            };
            let account = circuit.server_identity().map(|id| id.account.clone());
            (circuit.is_tls(), account)
        }

        let mut ioc = rcgen::DistinguishedName::new();
        ioc.push(rcgen::DnType::CommonName, "ioc");
        assert_eq!(seen(Some(ioc)).await, (true, Some("ioc".into())));
        let nameless = rcgen::DistinguishedName::new();
        assert_eq!(seen(Some(nameless)).await, (true, None));
        assert_eq!(seen(None).await, (false, None));
    }

    /// rustls resumes a session without asking its verifier, so a client that
    /// kept one would take a server whose certificate has expired since.
    #[cfg(feature = "tls")]
    #[epics_macros_rs::epics_test]
    async fn a_server_certificate_is_verified_for_every_circuit() {
        use std::io::{Read as _, Write as _};

        #[derive(Debug)]
        struct Clock(AtomicU64);
        impl rustls::time_provider::TimeProvider for Clock {
            fn current_time(&self) -> Option<rustls::pki_types::UnixTime> {
                let now = Duration::from_secs(self.0.load(Ordering::SeqCst));
                Some(rustls::pki_types::UnixTime::since_unix_epoch(now))
            }
        }
        let end = rcgen::date_time_ymd(2100, 1, 1);
        let mut params = rcgen::CertificateParams::new(vec!["localhost".to_string()]).unwrap();
        params.not_after = end;
        let key = rcgen::KeyPair::generate().unwrap();
        let cert = params.self_signed(&key).unwrap();
        let end = end.unix_timestamp().unsigned_abs();
        let mut roots = rustls::RootCertStore::empty();
        roots.add(cert.der().clone()).unwrap();
        let roots = Arc::new(roots);

        for version in rustls::ALL_VERSIONS {
            let key = rustls::pki_types::PrivatePkcs8KeyDer::from(key.serialize_der());
            let server_cfg = Arc::new(
                rustls::ServerConfig::builder_with_protocol_versions(&[version])
                    .with_no_client_auth()
                    .with_single_cert(vec![cert.der().clone()], key.into())
                    .unwrap(),
            );
            let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
            let addr = listener.local_addr().unwrap();
            let server = std::thread::spawn(move || {
                let hello = [set_byte_order(), validation_request(&["anonymous"])].concat();
                [(); 3].map(|()| {
                    let (mut sock, _) = listener.accept().unwrap();
                    let mut tls = rustls::ServerConnection::new(server_cfg.clone()).unwrap();
                    let mut tls = rustls::Stream::new(&mut tls, &mut sock);
                    // A client that ends the handshake ends this circuit.
                    let served = tls
                        .write_all(&hello)
                        .and_then(|()| tls.read(&mut [0; 4096]))
                        .and_then(|_| tls.write_all(&validated(&[0xFF])))
                        .and_then(|()| tls.read_to_end(&mut Vec::new()));
                    drop(served);
                    tls.conn.handshake_kind()
                })
            });

            let clock = Arc::new(Clock(AtomicU64::new(end - 5)));
            let mut client_cfg = rustls::ClientConfig::builder()
                .with_root_certificates(roots.clone())
                .with_no_client_auth();
            client_cfg.time_provider = clock.clone();
            let tls = Arc::new(crate::auth::TlsClientConfig {
                config: Arc::new(client_cfg),
                trust_roots: roots.clone(),
            });
            let reactor = crate::test_reactor();
            let connect = || {
                ServerConn::connect_tls(
                    &reactor,
                    addr,
                    "localhost",
                    tls.clone(),
                    b"op",
                    b"box",
                    ConnConfig {
                        tcp_timeout: fact_budget::FACT_BUDGET,
                        max_message_size: None,
                    },
                )
            };
            for _ in 0..2 {
                connect().await.unwrap().close();
            }
            clock.0.store(end + 5, Ordering::SeqCst);
            let refused = connect().await.err().map(|e| e.to_string());
            assert!(
                refused
                    .as_ref()
                    .is_some_and(|e| e.contains("certificate expired")),
                "{version:?}: {refused:?}"
            );
            let full = Some(rustls::HandshakeKind::Full);
            assert_eq!(server.join().unwrap()[..2], [full, full], "{version:?}");
        }
    }

    /// Every read deadline of a `pvas://` circuit runs from the socket's last
    /// byte, not the last whole TLS record: a TLS handshake, a validation and
    /// a record each arriving slower than `tcp_timeout` keep the circuit up,
    /// as pvxs's socket bufferevent does.
    #[cfg(feature = "tls")]
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite (hand-built test runtime, in-memory pipe).
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_tls_session_arriving_slower_than_tcp_timeout_stays_up() {
        use std::pin::Pin;
        use std::sync::Mutex;
        use std::task::{Context, Poll, Waker};
        use tokio::io::{AsyncRead, AsyncWrite, AsyncWriteExt, ReadBuf};

        /// What the server may still send, and the bytes sent.
        #[derive(Default)]
        struct Meter {
            allowed: usize,
            sent: u64,
            waiting: Option<Waker>,
        }
        /// The server's write half, passing on only what its meter allows.
        struct Metered<W>(W, Arc<Mutex<Meter>>);
        impl<W: AsyncWrite + Unpin> AsyncWrite for Metered<W> {
            fn poll_write(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
                buf: &[u8],
            ) -> Poll<std::io::Result<usize>> {
                let meter = self.1.clone();
                let mut m = meter.lock().unwrap();
                if m.allowed == 0 {
                    m.waiting = Some(cx.waker().clone());
                    return Poll::Pending;
                }
                let room = m.allowed.min(buf.len());
                let res = Pin::new(&mut self.0).poll_write(cx, &buf[..room]);
                if let Poll::Ready(Ok(n)) = res {
                    m.allowed -= n;
                    m.sent += n as u64;
                }
                res
            }
            fn poll_flush(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Pin::new(&mut self.0).poll_flush(cx)
            }
            fn poll_shutdown(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Pin::new(&mut self.0).poll_shutdown(cx)
            }
        }
        /// The client's read half, counting the bytes it takes.
        struct Counted<R>(R, Arc<AtomicU64>);
        impl<R: AsyncRead + Unpin> AsyncRead for Counted<R> {
            fn poll_read(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
                buf: &mut ReadBuf<'_>,
            ) -> Poll<std::io::Result<()>> {
                let before = buf.filled().len();
                let res = Pin::new(&mut self.0).poll_read(cx, buf);
                self.1
                    .fetch_add((buf.filled().len() - before) as u64, Ordering::SeqCst);
                res
            }
        }

        const TCP_TIMEOUT: Duration = Duration::from_secs(40);
        let (server_cfg, client_cfg) = localhost_tls();
        let (client_io, server_io) = tokio::io::duplex(64 * 1024);
        let meter = Arc::new(Mutex::new(Meter::default()));
        let server_meter = meter.clone();
        let server = tokio::spawn(async move {
            let (rd, wr) = tokio::io::split(server_io);
            let acceptor = tokio_rustls::TlsAcceptor::from(Arc::new(server_cfg));
            // A client that gave up ends the server here; the client side
            // reports why.
            let Ok(mut tls) = acceptor
                .accept(tokio::io::join(rd, Metered(wr, server_meter)))
                .await
            else {
                return;
            };
            let hello = [set_byte_order(), validation_request(&["anonymous"])].concat();
            if tls.write_all(&hello).await.is_err() || tls.flush().await.is_err() {
                return;
            }
            read_validation_reply(&mut tls).await;
            if tls.write_all(&validated(&[0xFF])).await.is_err() || tls.flush().await.is_err() {
                return;
            }
            // Two records of a frame the client drains unread.
            let mut frame = Vec::new();
            PvaHeader::application(true, ByteOrder::Little, 0x7F, 20_000).write_into(&mut frame);
            frame.resize(frame.len() + 20_000, 0);
            let _ = tls.write_all(&frame).await;
            let _ = tls.flush().await;
        });

        let clock = Arc::new(crate::liveness_clock::ManualClock::default());
        let read = Arc::new(AtomicU64::new(0));
        let (rd, wr) = tokio::io::split(client_io);
        let liveness = LivenessClock::Manual(clock.clone());
        let mut connect = tokio::spawn({
            let read = read.clone();
            async move {
                let dialed = tls_over(
                    Box::new(Counted(rd, read)),
                    Box::new(wr),
                    rustls::pki_types::ServerName::try_from("localhost").unwrap(),
                    &client_cfg,
                    TCP_TIMEOUT,
                    &liveness,
                )
                .await?;
                ServerConn::run_handshake_and_spawn(
                    &crate::test_reactor(),
                    ROUTER_PEER,
                    dialed,
                    Arc::new(Login::own("op", "box")),
                    ConnConfig {
                        tcp_timeout: TCP_TIMEOUT,
                        max_message_size: None,
                    },
                    Arc::default(),
                )
                .await
            }
        });

        // Sixteen bytes at a time, and half a `tcp_timeout` once they are
        // read: no plaintext arrives within a whole `tcp_timeout`. The server
        // always has bytes to send while the client reads, so the wait ends
        // on their arrival or on the client stopping (`gone`).
        let trickle = async |gone: &dyn Fn() -> bool| {
            let sent = {
                let mut m = meter.lock().unwrap();
                m.allowed += 16;
                if let Some(w) = m.waiting.take() {
                    w.wake();
                }
                m.sent
            };
            let arrived = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
                loop {
                    let now = meter.lock().unwrap().sent;
                    if now > sent && read.load(Ordering::SeqCst) == now {
                        break true;
                    }
                    if gone() {
                        break false;
                    }
                    tokio::time::sleep(Duration::from_millis(1)).await;
                }
            })
            .await
            .expect("the server's next bytes never reached a reading client");
            if arrived {
                clock.advance(TCP_TIMEOUT / 2);
            }
        };
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let conn = loop {
            assert!(
                std::time::Instant::now() < deadline,
                "the trickled handshake never completed"
            );
            if connect.is_finished() {
                break (&mut connect)
                    .await
                    .unwrap()
                    .expect("a handshake still arriving was timed out");
            }
            trickle(&|| connect.is_finished()).await;
        };
        for _ in 0..4 {
            trickle(&|| !conn.is_alive()).await;
        }
        assert!(
            conn.idle_for() < TCP_TIMEOUT && conn.is_alive(),
            "a record still arriving was timed out at the last whole record, {:?} ago",
            conn.idle_for()
        );
        server.abort();
    }

    /// A `pvas://` circuit's write progress counts the ciphertext its
    /// socket took, so a slow link moving the final TLS flush is not a stall.
    #[cfg(feature = "tls")]
    // RTEMS-EXEC-MODEL-ALLOW(1): unverified - written for the exec-backend
    // suite (hand-built test runtime, in-memory pipe), not yet run there.
    #[tokio::test]
    async fn tls_write_progress_counts_what_the_socket_took() {
        use std::pin::Pin;
        use std::task::{Context, Poll};
        use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt, ReadBuf};

        /// The server's end of the pipe, counting the bytes it reads.
        struct Counting(tokio::io::DuplexStream, Arc<AtomicU64>);
        impl AsyncRead for Counting {
            fn poll_read(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
                buf: &mut ReadBuf<'_>,
            ) -> Poll<std::io::Result<()>> {
                let before = buf.filled().len();
                let res = Pin::new(&mut self.0).poll_read(cx, buf);
                let n = buf.filled().len() - before;
                self.1.fetch_add(n as u64, Ordering::SeqCst);
                res
            }
        }
        impl AsyncWrite for Counting {
            fn poll_write(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
                buf: &[u8],
            ) -> Poll<std::io::Result<usize>> {
                Pin::new(&mut self.0).poll_write(cx, buf)
            }
            fn poll_flush(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Pin::new(&mut self.0).poll_flush(cx)
            }
            fn poll_shutdown(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Pin::new(&mut self.0).poll_shutdown(cx)
            }
        }

        let (server_cfg, client_cfg) = localhost_tls();
        let (client_io, server_io) = tokio::io::duplex(4096);
        let received = Arc::new(AtomicU64::new(0));
        let server_received = received.clone();
        let server = tokio::spawn(async move {
            let acceptor = tokio_rustls::TlsAcceptor::from(Arc::new(server_cfg));
            let mut tls = acceptor
                .accept(Counting(server_io, server_received))
                .await
                .unwrap();
            let mut buf = vec![0u8; 8192];
            while tls.read(&mut buf).await.is_ok_and(|n| n > 0) {}
        });
        let (rd, wr) = tokio::io::split(client_io);
        let Dialed { mut write, .. } = tls_over(
            Box::new(rd),
            Box::new(wr),
            rustls::pki_types::ServerName::try_from("localhost").unwrap(),
            &client_cfg,
            fact_budget::FACT_BUDGET,
            &LivenessClock::System,
        )
        .await
        .unwrap();
        let plaintext = vec![7u8; 100_000];
        write.writer.write_all(&plaintext).await.unwrap();
        write.writer.flush().await.unwrap();
        let written = write.written.clone();
        let settled = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            while written.load(Ordering::SeqCst) != received.load(Ordering::SeqCst) {
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
        })
        .await;
        assert!(
            settled.is_ok(),
            "counted {} bytes for the {} the socket took ({} plaintext)",
            written.load(Ordering::SeqCst),
            received.load(Ordering::SeqCst),
            plaintext.len()
        );
        drop(write);
        server.abort();
    }

    /// A wrapped IOID counter skips the IOID a live op holds, as pvxs's
    /// does (client.cpp:132-135), so a new op cannot replace its slot.
    // RTEMS-EXEC-MODEL-ALLOW(1): unverified - written for the exec-backend
    // suite (hand-built test runtime, mock TCP server), not yet run there.
    #[tokio::test]
    async fn a_wrapped_ioid_counter_skips_a_live_op() {
        let (conn, _sock) = validated_circuit().await;
        let _channel = register(&conn, 1, &ChanStat::new("X"));
        let (live, _init, _reply) = conn.register_ioid_twoshot(1, Command::Get.code());
        conn.next_ioid.store(live, Ordering::Relaxed);
        let (next, _replies) = conn.register_ioid_stream(1, Command::Put.code());
        assert_ne!(next, live);
        assert!(matches!(
            conn.circuit.by_ioid.get(&live).as_deref(),
            Some(IoidSlot::Gpr(_))
        ));
        assert_eq!(
            conn.circuit.ioid_to_cmd.get(&live).map(|c| *c),
            Some(Command::Get.code())
        );
    }

    /// The commands of the frames the client sent before its next
    /// DESTROY_CHANNEL.
    async fn sent_before_destroy_channel(sock: &mut tokio::net::TcpStream) -> Vec<u8> {
        use tokio::io::AsyncReadExt;
        let (mut buf, mut tmp, mut sent) = (Vec::new(), [0u8; 4096], Vec::new());
        tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            loop {
                while let Ok(Some((frame, n))) = try_parse_frame_role(&buf, PeerRole::Server) {
                    buf.drain(..n);
                    match frame.header.command {
                        _ if frame.header.flags.is_control() => {}
                        c if c == Command::DestroyChannel.code() => return,
                        c => sent.push(c),
                    }
                }
                let n = sock.read(&mut tmp).await.unwrap();
                assert!(n > 0, "the client closed the circuit");
                buf.extend_from_slice(&tmp[..n]);
            }
        })
        .await
        .expect("the client sent no DESTROY_CHANNEL");
        sent
    }

    /// An op claimed on a channel whose end already ran is ended from the
    /// start: a binding would list it under a SID nothing ends again.
    // RTEMS-EXEC-MODEL-ALLOW(1): unverified - written for the exec-backend
    // suite (hand-built test runtime, mock TCP server), not yet run there.
    #[tokio::test]
    async fn an_op_claimed_on_an_ended_channel_binds_nothing() {
        let (conn, _sock) = validated_circuit().await;
        let close = registered(&conn, 1);
        conn.release_channel(1, 1, &close);
        let (ioid, mut replies) = conn.register_ioid_stream(1, Command::Put.code());
        assert!(matches!(
            replies.try_recv(),
            Err(mpsc::error::TryRecvError::Disconnected)
        ));
        assert_eq!(conn.circuit.ioid_to_sid.sid_of(ioid), None);
        assert!(!conn.circuit.ioid_to_sid.ioids.contains_key(&1));
        conn.unregister_ioid(ioid);
        assert!(!conn.circuit.by_ioid.contains_key(&ioid));
    }

    /// The server's DESTROY_CHANNEL leaves its ops' IOIDs held until each
    /// op's owner releases it, so a wrapped counter cannot give one to a new
    /// op that the stale owner's release would end.
    // RTEMS-EXEC-MODEL-ALLOW(1): unverified - written for the exec-backend
    // suite (hand-built test runtime, mock TCP server), not yet run there.
    #[tokio::test]
    async fn a_destroyed_channels_op_holds_its_ioid_until_released() {
        use tokio::io::AsyncWriteExt;
        let (conn, mut sock) = validated_circuit().await;
        let _old = register(&conn, 1, &ChanStat::new("OLD"));
        let (stale, _stale_replies) = conn.register_ioid_stream(1, Command::Put.code());
        let order = ByteOrder::Little;
        let mut bytes = Vec::new();
        PvaHeader::application(true, order, Command::DestroyChannel.code(), 8)
            .write_into(&mut bytes);
        bytes.put_u32(1, order);
        bytes.put_u32(1, order);
        sock.write_all(&bytes).await.unwrap();
        assert!(sent_before_destroy_channel(&mut sock).await.is_empty());

        let _new = register(&conn, 2, &ChanStat::new("NEW"));
        conn.next_ioid.store(stale, Ordering::Relaxed);
        let (fresh, _fresh_replies) = conn.register_ioid_stream(2, Command::Put.code());
        conn.cancel_op(stale);
        sock.write_all(&unclaimed_create_reply(3)).await.unwrap();
        assert_eq!(
            sent_before_destroy_channel(&mut sock).await,
            Vec::<u8>::new(),
            "the stale owner's release sent a request"
        );
        assert_ne!(fresh, stale);
        assert!(matches!(
            conn.circuit.by_ioid.get(&fresh).as_deref(),
            Some(IoidSlot::Gpr(_))
        ));
        assert!(!conn.circuit.by_ioid.contains_key(&stale));
    }

    /// A bad frame ends the circuit in the read that queued an update for a
    /// monitor dropped meanwhile: the reader leaves with that update in the
    /// fence and nothing of the monitor left to wake it.
    mod a_bad_frame_behind_a_dropped_monitors_update {
        use super::*;
        use crate::client_native::context::{ConnectHandle, PvaClient};
        use crate::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
        use crate::proto::BitSet;
        use crate::pvdata::encode::{encode_pv_field_with_bitset, encode_type_desc};
        use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
        use epics_base_rs::runtime::task::{TaskHandle, sleep, thread_report};
        use fact_budget::FACT_BUDGET;
        use std::io::{Read, Write};

        const ORDER: ByteOrder = ByteOrder::Little;
        const UNCLAIMED: u32 = 0x7FFF_FFFF;

        fn server_frame(cmd: Command, payload: &[u8]) -> Vec<u8> {
            let mut out = Vec::new();
            PvaHeader::application(true, ORDER, cmd.code(), payload.len() as u32)
                .write_into(&mut out);
            out.extend_from_slice(payload);
            out
        }

        fn intro() -> FieldDesc {
            FieldDesc::Structure {
                struct_id: String::new(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            }
        }

        fn structure(v: f64) -> PvField {
            let mut s = PvStructure::new("");
            s.set("value", PvField::Scalar(ScalarValue::Double(v)));
            PvField::Structure(s)
        }

        /// The value `v` for the MONITOR or GET on `ioid`.
        fn data(cmd: Command, ioid: u32, v: f64) -> Vec<u8> {
            let mut p = Vec::new();
            p.put_u32(ioid, ORDER);
            p.put_u8(0);
            if cmd == Command::Get {
                Status::ok().write_into(ORDER, &mut p);
            }
            let mut changed = BitSet::new();
            changed.set(1);
            p.extend_from_slice(&changed.encode(ORDER));
            encode_pv_field_with_bitset(&structure(v), &intro(), &changed, 0, ORDER, &mut p)
                .unwrap();
            if cmd == Command::Monitor {
                p.extend_from_slice(&BitSet::new().encode(ORDER));
            }
            server_frame(cmd, &p)
        }

        /// An op the scripted server was asked to run.
        enum Asked {
            Monitor(u32, std::net::TcpStream),
            Get(u32),
        }

        /// Answers everything but a GET, which the test answers.
        fn serve(
            mut sock: std::net::TcpStream,
            asked: &mpsc::UnboundedSender<Asked>,
        ) -> std::io::Result<()> {
            sock.write_all(&[set_byte_order(), validation_request(&["anonymous"])].concat())?;
            let (mut buf, mut chunk, mut sid) = (Vec::new(), [0; 4096], 0);
            loop {
                let n = sock.read(&mut chunk)?;
                if n == 0 {
                    return Ok(());
                }
                buf.extend_from_slice(&chunk[..n]);
                while let Ok(Some((frame, n))) = try_parse_frame_role(&buf, PeerRole::Server) {
                    buf.drain(..n);
                    if frame.header.flags.is_control() {
                        continue;
                    }
                    let word = |at| peek_u32(&frame.payload, at, ORDER).unwrap();
                    let reply = match Command::from_code(frame.header.command).unwrap() {
                        Command::ConnectionValidation => validated(&[0xFF]),
                        Command::Echo => server_frame(Command::Echo, &frame.payload),
                        Command::CreateChannel => {
                            sid += 1;
                            let mut p = Vec::new();
                            p.put_u32(word(2), ORDER);
                            p.put_u32(sid, ORDER);
                            Status::ok().write_into(ORDER, &mut p);
                            server_frame(Command::CreateChannel, &p)
                        }
                        cmd @ (Command::Monitor | Command::Get) => {
                            let ioid = word(4);
                            match (cmd, frame.payload[8]) {
                                (_, 0x08) => {
                                    let mut p = Vec::new();
                                    p.put_u32(ioid, ORDER);
                                    p.put_u8(0x08);
                                    Status::ok().write_into(ORDER, &mut p);
                                    encode_type_desc(&intro(), ORDER, &mut p);
                                    server_frame(cmd, &p)
                                }
                                (Command::Monitor, 0x44) => {
                                    let _ = asked.send(Asked::Monitor(ioid, sock.try_clone()?));
                                    data(cmd, ioid, 1.0)
                                }
                                (Command::Get, _) => {
                                    let _ = asked.send(Asked::Get(ioid));
                                    continue;
                                }
                                _ => continue,
                            }
                        }
                        _ => continue,
                    };
                    sock.write_all(&reply)?;
                }
            }
        }

        async fn within<F: Future>(what: &str, f: F) -> F::Output {
            timeout(FACT_BUDGET, f)
                .await
                .unwrap_or_else(|_| panic!("{what}"))
        }

        /// What else was on the circuit.
        struct Lost {
            client: PvaClient,
            watch: ConnectHandle,
            edges: mpsc::UnboundedReceiver<&'static str>,
            get: TaskHandle<PvaResult<PvField>>,
        }

        /// One read holds a monitor's update, a GET's reply and a bad frame,
        /// and the monitor's future is dropped while the reader is between
        /// them.
        async fn lose_the_circuit() -> Lost {
            let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
            let addr = listener.local_addr().unwrap();
            let (ask, mut asked) = mpsc::unbounded_channel();
            std::thread::spawn(move || {
                for sock in listener.incoming() {
                    let ask = ask.clone();
                    std::thread::spawn(move || serve(sock.unwrap(), &ask));
                }
            });
            let client = PvaClient::builder()
                .server_addr(addr)
                .timeout(FACT_BUDGET)
                .build();
            let (edge, mut edges) = mpsc::unbounded_channel();
            let up = edge.clone();
            let watch = client
                .connect("WATCHED")
                .on_connect(move || up.send("up").unwrap_or(()))
                .on_disconnect(move || edge.send("down").unwrap_or(()))
                .exec()
                .await
                .unwrap();
            while within("never connected", edges.recv()).await != Some("up") {}

            let (update, mut updates) = mpsc::unbounded_channel();
            let mut monitor = Box::pin({
                let client = client.clone();
                async move {
                    let on_event = move |event| {
                        if matches!(event, MonitorEvent::Data { .. }) {
                            let _ = update.send(());
                        }
                    };
                    client
                        .pvmonitor_events("MONITORED", None, MonitorEventMask::default(), on_event)
                        .await
                }
            });
            tokio::select! {
                end = &mut monitor => panic!("the monitor ended: {end:?}"),
                first = within("no first update", updates.recv()) => first.unwrap(),
            }
            let get = crate::test_reactor().spawn({
                let client = client.clone();
                async move { client.pvget("READ").await }
            });
            let Some(Asked::Monitor(updated, mut peer)) = asked.recv().await else {
                panic!("no monitor was started");
            };
            let Some(Asked::Get(read)) = within("no GET was sent", asked.recv()).await else {
                panic!("a second monitor was started");
            };
            let watched = client.channel("WATCHED").await.unwrap();
            let (conn, _) = watched.ensure_active().await.unwrap();

            let bytes = [
                data(Command::Monitor, updated, 2.0),
                data(Command::Get, read, 3.0),
                unclaimed_create_reply(UNCLAIMED),
                server_frame(Command::Monitor, &[1]),
            ]
            .concat();
            let dropped = std::thread::spawn(move || {
                // Holds the reader at the CREATE_CHANNEL reply.
                let held = conn.circuit.by_cid.entry(UNCLAIMED);
                peer.write_all(&bytes).unwrap();
                let start = std::time::Instant::now();
                while conn.circuit.fence.point().is_reached() {
                    assert!(start.elapsed() < FACT_BUDGET, "the update was never routed");
                    std::thread::yield_now();
                }
                drop(monitor);
                drop(held);
            });
            while !dropped.is_finished() {
                sleep(Duration::from_millis(1)).await;
            }
            dropped.join().unwrap();
            Lost {
                client,
                watch,
                edges,
                get,
            }
        }

        #[epics_macros_rs::epics_test]
        async fn another_channel_hears_of_the_loss_and_the_reconnect() {
            let mut lost = lose_the_circuit().await;
            for edge in ["down", "up"] {
                assert_eq!(within(edge, lost.edges.recv()).await, Some(edge));
            }
        }

        #[epics_macros_rs::epics_test]
        async fn a_get_read_with_it_has_its_value() {
            let lost = lose_the_circuit().await;
            let read = within("the GET never ended", lost.get).await.unwrap();
            assert_eq!(read.unwrap(), structure(3.0));
        }

        #[epics_macros_rs::epics_test]
        async fn the_callback_thread_ends_with_the_client() {
            let lost = lose_the_circuit().await;
            lost.get.abort();
            drop(lost.watch);
            drop(lost.client);
            let start = std::time::Instant::now();
            while thread_report().iter().any(|t| t.name() == "PVAC-cb") {
                assert!(
                    start.elapsed() < FACT_BUDGET,
                    "the callback thread outlived its client"
                );
                sleep(Duration::from_millis(10)).await;
            }
        }
    }
}
