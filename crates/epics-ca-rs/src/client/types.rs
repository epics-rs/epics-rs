use std::cell::RefCell;
use std::collections::{HashMap, HashSet, VecDeque};
use std::net::SocketAddr;
use std::num::NonZeroU64;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU64, AtomicUsize, Ordering};

use dashmap::DashMap;
use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::sync::{mpsc, oneshot};
use epics_base_rs::types::{DbFieldType, EpicsValue, PvString};

use crate::channel::AccessRights;
use crate::client::callbacks::{CallbackLane, LaneQueue};
use crate::client::state::ChannelState;
use crate::client::subscription::{Begun, SubscriptionSink};
use crate::protocol::{ECA_ALLOCMEM, ECA_NORDACCESS, ECA_NOWTACCESS, ECA_PUTFAIL};

// --- Virtual-circuit identity ---

/// Identity of one CA virtual circuit: the server address paired with
/// the CA priority the channel was created at. libca keys its circuit
/// table (`caServerID`, `caServerID.h:28-38`) on exactly this pair —
/// `(sockaddr_in, ca_uint8_t pri)` — so two channels to the same IOC at
/// different priorities open independent TCP circuits. The Rust client
/// mirrors that: every map that used to be keyed by `SocketAddr`
/// (`connections`, the per-circuit flow-control state) is keyed by
/// `CircuitKey`, and every `TransportCommand` carries the
/// `priority` so the transport manager can route to the right circuit.
///
/// `priority` is the libca CA priority (`0..=99`, `cacChannel::priorityMax`);
/// `0` is `priorityDefault` and reproduces the historical single-circuit
/// behaviour.
pub(crate) type CircuitKey = (SocketAddr, u8);

// --- Direct per-server writer sidecar (Option C, Phase E) ---

/// Queued request bytes past which a request waits for its circuit to drain
/// before it is queued: C `ca_client_context::flushBlockThreshold`.
pub(crate) const SEND_BACKLOG_WAIT_ABOVE: usize = 0x58000;

/// How far the wait drains the queue: C `comQueSend::flushBlockThreshold`.
pub(crate) const SEND_BACKLOG_RESUME_AT: usize = 16 * crate::protocol::COM_BUF_SIZE;

/// The queue a circuit's writer drains.
type WriteTx = mpsc::UnboundedSender<Vec<u8>>;

/// Cloneable write handle for an established virtual circuit.
///
/// Each channel's snapshot carries the one of the circuit it was created
/// on, so hot one-shot operations (`CaChannel::get` / `put`) enqueue
/// frames straight to that circuit's writer task, bypassing the transport
/// manager actor. Lifecycle operations still go through the transport
/// manager so connection setup/teardown remains centralized.
#[derive(Clone)]
pub(crate) struct DirectServerWriter {
    /// Private, so a frame reaches the circuit only through
    /// [`Self::send_frame`], which counts it.
    write_tx: WriteTx,
    /// The circuit's own IO table: a request sent through this writer
    /// registers here, so its answer and its disconnect come from the
    /// circuit that carries it.
    pub(crate) io: Arc<CircuitIo>,
}

impl DirectServerWriter {
    pub(crate) fn new(write_tx: WriteTx, io: Arc<CircuitIo>) -> Self {
        Self { write_tx, io }
    }

    #[cfg(all(test, tokio_backend))]
    pub(crate) fn is_closed(&self) -> bool {
        self.write_tx.is_closed()
    }

    /// Queue `frame` on the circuit, refused only once its writer is gone.
    /// Every byte the circuit sends is queued here, so the circuit's backlog
    /// counts each of them once.
    #[inline]
    pub(crate) fn send_frame(&self, frame: Vec<u8>) -> CaResult<()> {
        self.io.send.send_frame(&self.write_tx, frame)
    }

    /// The client is done with the circuit: admit no further request, and
    /// have the writer end once it has sent every one admitted.
    pub(crate) fn finish(&self) {
        self.io.send.finish();
        // Bytes of nothing, to wake a writer waiting for a frame.
        let _ = self.send_frame(Vec::new());
    }
}

/// A circuit's queued request bytes, C `comQueSend::nBytesPending`, and what
/// a request waiting for them to drain needs to know.
pub(crate) struct SendBacklog {
    bytes: AtomicUsize,
    /// The largest frame [`Self::cap`] allows for while none longer is
    /// queued: one of the largest array this client takes.
    floor: usize,
    /// The lengths of the queued frames longer than `floor`, each counted
    /// once per frame, as a send is not bounded by `EPICS_CA_MAX_ARRAY_BYTES`.
    /// A frame joins it before its bytes and leaves it after them, so the cap
    /// never leaves out a frame the bytes count.
    long: parking_lot::Mutex<std::collections::BTreeMap<usize, usize>>,
    /// C `tcpiiu::unresponsiveCircuit`, which fails the wait
    /// (`tcpiiu.cpp:1727-1736`).
    unresponsive: AtomicBool,
    /// The client is done with the circuit. Set under `admission`, so every
    /// request admitted is queued by the time it reads `true`.
    finished: AtomicBool,
    /// Held from a request's admission through its queuing, so no two
    /// requests are admitted on one reading of `bytes`: C decides and queues
    /// under the client mutex, each waiter re-checking as it leaves the wait
    /// (`tcpiiu.cpp:1725-1741`). It guards the line and what the channels hold
    /// back too, so requests reach the queue in the order made.
    admission: parking_lot::Mutex<Gate>,
}

impl SendBacklog {
    fn new() -> Self {
        Self {
            bytes: AtomicUsize::new(0),
            floor: crate::protocol::max_array_bytes_buffer(),
            long: Default::default(),
            unresponsive: AtomicBool::new(false),
            finished: AtomicBool::new(false),
            admission: Default::default(),
        }
    }

    fn finish(&self) {
        let admission = self.admission.lock();
        self.finished.store(true, Ordering::SeqCst);
        drop(admission);
        self.refuse_waiting();
    }

    /// The circuit is lost, for good or until it answers, and the requests
    /// that wait fail with it.
    fn refuse_waiting(&self) {
        let _refused = std::mem::take(&mut self.admission.lock().line.waiting);
    }

    /// Queue the requests that wait, in turn, as far as the drained queue
    /// takes them. The queue's drain is all that moves them: none is left to a
    /// caller, who may not be polled until one behind it is sent.
    fn advance(&self) {
        let mut told = Vec::new();
        {
            let gate = &mut *self.admission.lock();
            while self.bytes.load(Ordering::SeqCst) <= SEND_BACKLOG_RESUME_AT
                && let Some((_, waiting)) = gate.line.waiting.pop_first()
            {
                waiting.queue(self, &gate.holds, &mut told);
            }
        }
        for sent in told {
            let _ = sent.send(());
        }
    }

    /// Queued bytes past which a request that cannot wait is refused with
    /// `ECA_ALLOCMEM`, where libca queues it until an allocation fails
    /// (`oldChannelNotify.cpp:530-532`): twice what waiting requests leave
    /// queued, [`SEND_BACKLOG_WAIT_ABOVE`] and the largest frame still
    /// queued, so no frame, the one being written included, reaches it alone.
    fn cap(&self) -> usize {
        let largest = self
            .long
            .lock()
            .last_key_value()
            .map_or(self.floor, |(&len, _)| len);
        SEND_BACKLOG_WAIT_ABOVE
            .saturating_add(largest)
            .saturating_mul(2)
    }

    /// [`DirectServerWriter::send_frame`], on the circuit's `write_tx`.
    #[inline]
    fn send_frame(&self, write_tx: &WriteTx, frame: Vec<u8>) -> CaResult<()> {
        self.queued(frame.len());
        self.send_counted(write_tx, frame)
    }

    /// [`Self::send_frame`] for a frame counted already. Out of line, or the
    /// channel's `send` is a call for every put.
    #[inline(never)]
    fn send_counted(&self, write_tx: &WriteTx, frame: Vec<u8>) -> CaResult<()> {
        let len = frame.len();
        if write_tx.send(frame).is_err() {
            // Nothing will drain it: the writer that would has ended.
            self.uncount(&[len]);
            return Err(CaError::Disconnected);
        }
        Ok(())
    }

    #[inline]
    fn queued(&self, len: usize) {
        if len > self.floor {
            self.queued_long(len);
        }
        self.bytes.fetch_add(len, Ordering::SeqCst);
    }

    #[cold]
    fn queued_long(&self, len: usize) {
        *self.long.lock().entry(len).or_default() += 1;
    }

    /// The frames of these lengths, each joined by [`Self::queued`], have
    /// left the queue.
    fn unqueued(&self, frames: &[usize]) {
        if self.uncount(frames) {
            self.advance();
        }
    }

    /// [`Self::unqueued`] under the admission, whose holder advances the line:
    /// whether the queue is drained for it.
    fn uncount(&self, frames: &[usize]) -> bool {
        let drained = self.drained(frames.iter().sum());
        for &len in frames.iter().filter(|&&len| len > self.floor) {
            if let std::collections::btree_map::Entry::Occupied(mut n) = self.long.lock().entry(len)
            {
                *n.get_mut() -= 1;
                if *n.get() == 0 {
                    n.remove();
                }
            }
        }
        drained
    }

    /// These channels' requests go with them, unsent.
    fn drop_held(&self, channels: impl Iterator<Item = (u32, VecDeque<Held>)>) {
        for held in channels.flat_map(|(_, held)| held) {
            if let Held::Frame(frame) = held {
                self.uncount(&[frame.len()]);
            }
        }
    }

    fn drained(&self, bytes: usize) -> bool {
        let before = self.bytes.fetch_sub(bytes, Ordering::SeqCst);
        before > SEND_BACKLOG_RESUME_AT && before - bytes <= SEND_BACKLOG_RESUME_AT
    }
}

/// What a circuit's admission guards.
#[derive(Default)]
struct Gate {
    holds: RefCell<Holds>,
    line: Line,
}

/// The requests that wait for the queue to drain, by the number of their
/// place. A request that may wait goes behind them, so those of one caller
/// reach the queue in the order made, as they do in C, whose caller blocks.
#[derive(Default)]
struct Line {
    next: u64,
    waiting: std::collections::BTreeMap<u64, Waiting>,
}

impl Line {
    fn join(&mut self, circuit: &Arc<CircuitIo>, request: Request) -> LinePlace {
        let number = self.next;
        self.next += 1;
        let (queued, reached) = oneshot::channel();
        let sent = Arc::new(AtomicBool::new(false));
        let waiting = Waiting {
            request,
            queued,
            sent: sent.clone(),
        };
        self.waiting.insert(number, waiting);
        LinePlace {
            circuit: circuit.clone(),
            number,
            reached,
            sent,
        }
    }

    /// The requests of these channels alone, and each other's part of theirs.
    fn leave(&mut self, cids: &HashSet<u32>) -> (Vec<Waiting>, Vec<Act>) {
        let mut parts = Vec::new();
        let alone = self.waiting.extract_if(.., |_, waiting| {
            let Request::Made(acts) = &mut waiting.request else {
                return false;
            };
            let before = parts.len();
            parts.extend(acts.extract_if(.., |act| cids.contains(&act.cid)));
            parts.len() > before && acts.is_empty()
        });
        (alone.map(|(_, waiting)| waiting).collect(), parts)
    }

    /// The [`HeldPlace`] of `token` is given up before its turn.
    fn give_up(&mut self, token: u64) {
        for waiting in self.waiting.values_mut() {
            if let Request::Made(acts) = &mut waiting.request {
                acts.retain(|act| !matches!(&act.place, Some((this, _)) if *this == token));
            }
        }
    }
}

struct Waiting {
    request: Request,
    /// Told once the request is queued, dropped when it is not.
    queued: oneshot::Sender<()>,
    /// Set as the request is queued, under the admission; its caller is told
    /// of either end only after that.
    sent: Arc<AtomicBool>,
}

enum Request {
    /// Made as its caller did: what it queues, together.
    Made(Vec<Act>),
    /// Made as its turn comes, of what is known then.
    Late(Box<dyn FnOnce(&Admission<'_>) + Send>),
}

/// One frame a request in the line queues in its turn, on the line's own
/// circuit: it holds no [`DirectServerWriter`], which holds that circuit.
struct Act {
    write_tx: WriteTx,
    cid: u32,
    frame: Vec<u8>,
    /// The [`HeldPlace`] its channel holds behind `frame`, and whom to tell.
    place: Option<(u64, oneshot::Sender<()>)>,
}

impl Waiting {
    /// `told` is told once the admission is released.
    fn queue(
        self,
        send: &SendBacklog,
        holds: &RefCell<Holds>,
        told: &mut Vec<oneshot::Sender<()>>,
    ) {
        let admission = Admission { holds, line: None };
        let queued = match self.request {
            Request::Made(acts) => {
                let some = !acts.is_empty();
                let sent = acts
                    .into_iter()
                    .map(|act| act.queue(send, &admission, told));
                some & sent.fold(true, |all, sent| all & sent)
            }
            Request::Late(enqueue) => {
                enqueue(&admission);
                true
            }
        };
        if queued {
            self.sent.store(true, Ordering::Relaxed);
            told.push(self.queued);
        }
    }
}

impl Act {
    fn queue(
        self,
        send: &SendBacklog,
        admission: &Admission<'_>,
        told: &mut Vec<oneshot::Sender<()>>,
    ) -> bool {
        match self.place {
            None => admission
                .send_in_turn(send, &self.write_tx, self.cid, self.frame)
                .is_ok(),
            Some((token, placed)) => {
                let sent = send.send_frame(&self.write_tx, self.frame).is_ok();
                if sent {
                    admission.holds.borrow_mut().place(self.cid, token);
                    told.push(placed);
                }
                sent
            }
        }
    }
}

/// A request's place in its circuit's [`Line`]. Dropped before its turn, it
/// takes the request out, unsent. It locks the admission as it goes, so it
/// must not drop under it.
pub(crate) struct LinePlace {
    circuit: Arc<CircuitIo>,
    number: u64,
    reached: oneshot::Receiver<()>,
    sent: Arc<AtomicBool>,
}

impl LinePlace {
    /// The request is queued, or the circuit lost before it was.
    pub(crate) async fn reached(&mut self) -> Result<(), Refused> {
        (&mut self.reached).await.map_err(|_| Refused::Gone)
    }

    /// Take the request out of the line, and `unsent` if that leaves it
    /// unsent: one the drain queued is sent, though its caller was not told
    /// yet. `unsent` runs ahead of whoever else the request tells by its drop.
    pub(crate) fn leave<R>(&mut self, unsent: impl FnOnce() -> R) -> Option<R> {
        let _request = self.withdraw();
        (!self.sent.load(Ordering::Relaxed)).then(unsent)
    }

    /// Hands the request out of the admission, to be dropped after it.
    fn withdraw(&self) -> Option<Waiting> {
        let mut admission = self.circuit.send.admission.lock();
        admission.line.waiting.remove(&self.number)
    }

    /// The wait for a request [`CircuitIo::take`] took, none for one it queued.
    pub(crate) async fn queued(line: Option<Self>) -> Result<(), Refused> {
        match line {
            Some(mut place) => Box::pin(async move { place.reached().await }).await,
            None => Ok(()),
        }
    }
}

impl Drop for LinePlace {
    fn drop(&mut self) {
        self.withdraw();
    }
}

/// What a request [`CircuitIo::take`] took still waits for, and whom to tell
/// whether it was queued: `sent` is set, if it was, as this drops, for only
/// with the request out of the line is that settled.
#[derive(Default)]
pub(crate) struct Settling<'a> {
    pub(crate) line: Option<LinePlace>,
    pub(crate) sent: Option<&'a AtomicBool>,
}

impl Drop for Settling<'_> {
    fn drop(&mut self) {
        let unsent = |line: &mut LinePlace| line.leave(|| ()).is_some();
        if let Some(sent) = self.sent
            && !self.line.as_mut().is_some_and(unsent)
        {
            sent.store(true, Ordering::Relaxed);
        }
    }
}

/// Proof that a circuit's send queue admitted the request being queued, or
/// that its line did: only [`CircuitIo`] makes one, for as long as the
/// request's `enqueue` runs.
pub(crate) struct Admission<'a> {
    holds: &'a RefCell<Holds>,
    /// What the request queues, when it goes in the line.
    line: Option<&'a RefCell<Vec<Act>>>,
}

impl Admission<'_> {
    /// Queue a request frame of channel `cid`, behind what the channel holds.
    /// Every one but a [`HeldPlace`]'s own read goes through here, so the
    /// channel's requests reach the circuit in the order they were made.
    #[inline]
    pub(crate) fn send(
        &self,
        writer: &DirectServerWriter,
        cid: u32,
        frame: Vec<u8>,
    ) -> CaResult<()> {
        if self.line.is_none() && self.holds.borrow().channels.is_empty() {
            return writer.send_frame(frame);
        }
        self.send_behind(writer, cid, frame)
    }

    #[cold]
    fn send_behind(&self, writer: &DirectServerWriter, cid: u32, frame: Vec<u8>) -> CaResult<()> {
        if let Some(line) = self.line {
            line.borrow_mut().push(Act {
                write_tx: writer.write_tx.clone(),
                cid,
                frame,
                place: None,
            });
            return Ok(());
        }
        self.send_in_turn(&writer.io.send, &writer.write_tx, cid, frame)
    }

    fn send_in_turn(
        &self,
        send: &SendBacklog,
        write_tx: &WriteTx,
        cid: u32,
        frame: Vec<u8>,
    ) -> CaResult<()> {
        match self.holds.borrow_mut().channels.get_mut(&cid) {
            Some(held) => {
                send.queued(frame.len());
                held.push_back(Held::Frame(frame));
                Ok(())
            }
            None => send.send_frame(write_tx, frame),
        }
    }

    /// Whether channel `cid`'s frames go through [`Self::send`] one by one:
    /// it holds requests back, or this one goes in the line.
    pub(crate) fn sends_apart(&self, cid: u32) -> bool {
        self.line.is_some() || self.holds.borrow().channels.contains_key(&cid)
    }

    /// Queue `read` and take channel `cid`'s next place for a request whose
    /// frame waits for its answer. The place locks the admission as it goes,
    /// so it must outlive this.
    pub(crate) fn hold(
        &self,
        writer: &DirectServerWriter,
        cid: u32,
        read: Vec<u8>,
    ) -> CaResult<HeldPlace> {
        let mut holds = self.holds.borrow_mut();
        let token = holds.next;
        holds.next += 1;
        let mut in_line = None;
        if let Some(line) = self.line {
            let (placed, reached) = oneshot::channel();
            line.borrow_mut().push(Act {
                write_tx: writer.write_tx.clone(),
                cid,
                frame: read,
                place: Some((token, placed)),
            });
            in_line = Some(reached);
        } else {
            writer.send_frame(read)?;
            holds.place(cid, token);
        }
        Ok(HeldPlace {
            writer: writer.clone(),
            cid,
            token,
            in_line,
        })
    }
}

/// The requests held back on a circuit, by channel, each in the order made and
/// from its first [`HeldPlace`] on; a channel that holds none has no entry.
#[derive(Default)]
struct Holds {
    next: u64,
    channels: HashMap<u32, VecDeque<Held>>,
}

impl Holds {
    fn place(&mut self, cid: u32, token: u64) {
        let held = self.channels.entry(cid).or_default();
        held.push_back(Held::Place(token));
    }
}

enum Held {
    /// The place of the [`HeldPlace`] of this token.
    Place(u64),
    /// A frame behind one, counted in the backlog.
    Frame(Vec<u8>),
}

/// A request's place among its channel's, which every later one waits behind.
/// It ends once, under the circuit's admission: filled, given up as this
/// drops, or gone with the channel's circuit.
pub(crate) struct HeldPlace {
    writer: DirectServerWriter,
    cid: u32,
    token: u64,
    /// Told once it leaves the circuit's line, when it was taken there.
    in_line: Option<oneshot::Receiver<()>>,
}

impl HeldPlace {
    /// The read it was taken with is queued, `Disconnected` when it was not.
    pub(crate) async fn read_queued(&mut self) -> CaResult<()> {
        match self.in_line.take() {
            Some(reached) => reached.await.map_err(|_| CaError::Disconnected),
            None => Ok(()),
        }
    }

    /// Send the request in its place, `Disconnected` when that is gone.
    pub(crate) fn fill(self, frame: Vec<u8>) -> CaResult<()> {
        self.end(Some(frame))
            .then_some(())
            .ok_or(CaError::Disconnected)
    }

    fn end(&self, frame: Option<Vec<u8>>) -> bool {
        let send = &self.writer.io.send;
        let Gate { holds, line } = &mut *send.admission.lock();
        let channels = &mut holds.get_mut().channels;
        let is_this = |h: &Held| matches!(h, Held::Place(token) if *token == self.token);
        let Some((held, at)) = channels
            .get_mut(&self.cid)
            .and_then(|held| held.iter().position(is_this).map(|at| (held, at)))
        else {
            line.give_up(self.token);
            return false;
        };
        match frame {
            Some(frame) => {
                send.queued(frame.len());
                held[at] = Held::Frame(frame);
            }
            None => {
                held.remove(at);
            }
        }
        while let Some(Held::Frame(frame)) = held.front_mut() {
            let _ = send.send_counted(&self.writer.write_tx, std::mem::take(frame));
            held.pop_front();
        }
        if held.is_empty() {
            channels.remove(&self.cid);
        }
        true
    }
}

impl Drop for HeldPlace {
    fn drop(&mut self) {
        self.end(None);
        if self.writer.io.all_queued() {
            // Bytes of nothing, to wake a writer waiting for the last hold.
            let _ = self.writer.send_frame(Vec::new());
        }
    }
}

/// Why a circuit's send queue refused a request, which nothing queued.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Refused {
    /// The circuit is gone or unresponsive (`tcpiiu::flush`'s
    /// `notConnected`).
    Gone,
    /// A request that cannot wait, past the cap: `ECA_ALLOCMEM`.
    Full,
}

impl From<Refused> for CaError {
    fn from(refused: Refused) -> Self {
        match refused {
            Refused::Gone => CaError::Disconnected,
            Refused::Full => CaError::ServerError(ECA_ALLOCMEM),
        }
    }
}

// --- Channel snapshot sidecar (Option C, Phase B) ---

/// Immutable, per-channel snapshot published by the coordinator
/// whenever lifecycle state changes. CaChannel hot paths
/// (`ch.get` / `ch.put` / `ch.subscribe`) read from this map
/// directly instead of round-tripping `CoordRequest::GetChannelInfo`
/// for every operation.
///
/// The coordinator inserts/updates an entry on every relevant
/// `TransportEvent` (ChannelCreated, AccessRightsChanged, …) and
/// removes it on Drop. Stale-read window: a tiny race exists where
/// a CaChannel sees an old snapshot for one nanosecond after a
/// state change; that's acceptable because the request will either
/// fail at the server (which already knows the new state) or get
/// retried on disconnect drain.
pub(crate) struct ChannelSnapshotPublic {
    pub sid: u32,
    pub native_type: DbFieldType,
    pub element_count: u32,
    pub server_addr: SocketAddr,
    pub access_rights: AccessRights,
    pub state: ChannelState,
    /// Which of the channel's connects it is of, given by
    /// `ChannelInner::announce_connected` alone.
    pub connection: Option<NonZeroU64>,
    /// The circuit the channel was created on, which carries every request
    /// framed from this snapshot: a later circuit under the same key never
    /// sees this connection's sid.
    pub writer: DirectServerWriter,
    /// Minor protocol version of the server owning this channel's
    /// circuit, [`CircuitIo::server_minor`]. Every
    /// request framed for this channel needs it: libca's
    /// `comQueSend::insertRequestHeader` takes `bool v49Ok` from
    /// `CA_V49 ( minorProtocolVersion )` and only emits the extended
    /// (24-byte) header when the peer speaks V49 — otherwise it throws
    /// `cacChannel::outOfBounds` (`comQueSend.cpp:285-363`).
    pub server_minor: u16,
}

impl ChannelSnapshotPublic {
    /// libca's cached-rights gate, ahead of queueing (`nciu.cpp:282,329,350`).
    /// The refusal carries the status `oldChannelNotify.cpp` answers, in the
    /// variant the server's own denial of that request arrives as.
    pub(crate) fn permit_read(&self) -> CaResult<()> {
        if self.access_rights.read {
            Ok(())
        } else {
            Err(CaError::ServerError(ECA_NORDACCESS))
        }
    }

    /// The write half of [`Self::permit_read`].
    pub(crate) fn permit_write(&self) -> CaResult<()> {
        if self.access_rights.write {
            Ok(())
        } else {
            Err(CaError::WriteFailed(ECA_NOWTACCESS))
        }
    }
}

/// Shared snapshot registry. Coordinator publishes; CaChannel reads.
pub(crate) type ChannelSnapshots = Arc<DashMap<u32, ChannelSnapshotPublic>>;

/// Per-channel SEARCH attempt counter (CA-035 `ca_search_attempts`).
/// SearchEngine bumps on every fanout call (immediate first SEARCH
/// after Schedule + each bucket-tick retransmit); one bump per
/// fanout regardless of how many UDP datagrams the addr_list /
/// nameserver duplication produces. CaChannel surfaces it via
/// [`super::CaChannel::search_attempts`]. Entry is removed when
/// the channel is cancelled or its connection succeeds (matching
/// libca, which resets attempts on circuit creation).
pub(crate) type SearchAttempts = Arc<DashMap<u32, std::sync::atomic::AtomicU32>>;

// --- CA-130 ca_add_exception_event ----------------------------------

/// Out-of-band / unrecoverable error categories surfaced via the
/// per-client exception handler. Mirrors the C `caEventHandlerArgs`
/// `op` field — but typed instead of a magic-number enum.
///
/// Variants are added when a real dispatch site exists. Adding a
/// variant without a live source would create a dead API; clients
/// would `match` on it and never receive the case.
///
/// `#[non_exhaustive]` so future variants (e.g. BeaconAnomaly when
/// that path gets a real source) can be added without breaking
/// downstream `match` blocks. Clients must include a `_ => …` arm.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum CaExceptionKind {
    /// Server emitted a `CA_PROTO_ERROR` (cmd=11) with a status code
    /// for an operation that wasn't otherwise routed to a callback.
    /// `status` carries the ECA code, `message` the optional payload.
    ServerError,
    /// Server-initiated channel close (`CA_PROTO_SERVER_DISCONN`).
    /// Per-op waiters tied to the channel are released with
    /// `Disconnected`; the handler additionally fires for callers
    /// who want a global notification stream.
    ServerDisconnect,
    /// A put that `CaChannel::put_no_callback` took was not sent: its text
    /// takes the states of the channel to tell a state from a number, and they
    /// were not to be read, or have none for it. `message` is the reason.
    PutNotSent,
}

/// The operation an exception is about — libca `CA_OP_*` (`cadef.h:150-160`).
/// The numeric code is what the default handler prints as `op=%u`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum CaOp {
    Get,
    Put,
    CreateChannel,
    AddEvent,
    ClearEvent,
    /// libca `CA_OP_OTHER` — anything the exception table routes through
    /// `cac::defaultExcep`.
    Other,
}

impl CaOp {
    /// The `CA_OP_*` constant (`cadef.h`).
    pub fn code(self) -> u32 {
        match self {
            CaOp::Get => 0,
            CaOp::Put => 1,
            CaOp::CreateChannel => 2,
            CaOp::AddEvent => 3,
            CaOp::ClearEvent => 4,
            CaOp::Other => 5,
        }
    }
}

/// Single OOB-error notification delivered to a registered handler.
///
/// `#[non_exhaustive]` so additional context fields (e.g. timestamp,
/// retry-attempt count) can be added without breaking downstream
/// struct-literal construction. Construct via mutating an instance
/// from the public API or use functional update on a constructed
/// value; do not literal-init from the outside.
#[derive(Debug, Clone)]
#[non_exhaustive]
pub struct CaException {
    pub kind: CaExceptionKind,
    /// C's `pCtx`: the bytes the server or libca put there.
    pub message: Vec<u8>,
    pub server_addr: Option<SocketAddr>,
    pub pv_name: Option<PvString>,
    /// ECA status code when applicable (server-error path).
    pub status: Option<u32>,
    /// Which operation failed. libca puts this in `exception_handler_args.op`
    /// and prints it as `op=%u` in the default block.
    pub op: CaOp,
    /// DBR type of the failed request, echoed back inside the
    /// `CA_PROTO_ERROR` payload. `None` when the error carried no request
    /// echo.
    pub data_type: Option<u16>,
    /// Element count of the failed request, same source as `data_type`.
    pub count: Option<u32>,
    /// Which libca site raised this exception. See [`ExceptionSite`] — it is
    /// not an `Option`, because "no `Source File:` line" is a claim about C
    /// (that the producer passes a null file), not a field a new call site may
    /// leave unfilled. Three sites did leave it unfilled, and each dropped a
    /// line C prints.
    pub source: ExceptionSite,
}

/// The `Source File: <file> line <n>` line of a `CA.Client.Exception` block.
///
/// libca's `genLocalExcep` macro (`iocinf.h:67`) *always* passes
/// `__FILE__`/`__LINE__`, and `ca_client_context::vSignal`
/// (`ca_client_context.cpp:389-391`) prints the line whenever the file is
/// non-null — so carrying the site is the rule and omitting it is the
/// exception. Modelling that as `Option<…>` made omission the cheap default:
/// the ECA_UNRESPTMO, ECA_DBLCHNL and circuit-disconnect blocks all shipped
/// without the line. Naming the null-file case after its one C producer means
/// a new site cannot omit the line without claiming, in the type, that C omits
/// it too.
///
/// The paths are C's verbatim (`../cac.cpp`, not a Rust path): this block is a
/// user-facing diagnostic that operators grep, and its text is C's.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExceptionSite {
    /// `__FILE__` / `__LINE__` of the raising site — printed.
    At(&'static str, u32),
    /// `cac::defaultExcep` (`cac.cpp:1006-1016`) passes a null file, which
    /// suppresses the line. The only libca producer that does.
    NullFile,
}

/// The first `max` bytes, as C's fixed buffers and `%.Ns` keep them.
fn c_prefix(s: &[u8], max: usize) -> &[u8] {
    &s[..s.len().min(max)]
}

#[cfg(feature = "client")]
pub(crate) use crate::hostname::HostName;

/// `client-core` looks no name up (`getnameinfo` has no newlib backing on
/// RTEMS), so every server is one without a PTR record to it: C prints the
/// dotted address with its port then (`ipAddrToA`, `osiSock.c:97-99`).
#[cfg(not(feature = "client"))]
pub(crate) struct HostName(SocketAddr);

#[cfg(not(feature = "client"))]
impl HostName {
    pub(crate) fn look_up(addr: SocketAddr) -> Self {
        Self(addr)
    }

    #[cfg(test)]
    pub(crate) fn unasked(addr: SocketAddr) -> Self {
        Self(addr)
    }

    pub(crate) fn get(&self) -> Vec<u8> {
        self.0.to_string().into_bytes()
    }

    pub(crate) async fn answered(&self) {}

    pub(crate) fn withdraw(&self) {}
}

/// libca `oldChannelNotify::writeException` (`oldChannelNotify.cpp:158-159`) —
/// the site a server-rejected **plain** `CA_PROTO_WRITE` reaches, since
/// `cac::writeExcep` (`cac.cpp:1046-1058`) looks the channel up and there is no
/// per-op callback to complete. This is what a C `caput` prints under
/// `Source File:`.
pub(crate) const LIBCA_WRITE_EXCEPTION_SITE: ExceptionSite =
    ExceptionSite::At("../oldChannelNotify.cpp", 159);

/// libca `cac::destroyIIU` (`cac.cpp:1229-1273`) — the `genLocalExcep` a
/// virtual circuit raises when it dies with channels still on it.
///
/// The 1240 below is NOT a citation: it is the `__LINE__` the compiled
/// libca stamped into the block quoted on [`circuit_disconnect_exception`],
/// and the tests match that output byte for byte. It belongs to the
/// 7.0.10.1-DEV build that block was captured from. The invocation is
/// `cac.cpp:1238` at `R7.0.10` and `:1241` on today's checkout, so no
/// declared revision yields 1240 — see [`LIBCA_MULTIPLY_DEFINED_SITE`],
/// which is off by the same one line.
pub(crate) const LIBCA_CIRCUIT_DISCONNECT_SITE: ExceptionSite =
    ExceptionSite::At("../cac.cpp", 1240);

/// libca `tcpiiu::unresponsiveCircuitNotify` (`tcpiiu.cpp:925`) — the
/// `genLocalExcep(ECA_UNRESPTMO, hostNameTmp)` an echo timeout raises. The
/// line is the one the *invocation opens on*, which is what GCC's `__LINE__`
/// yields for a macro spanning `tcpiiu.cpp:925-926` (verified against gcc).
pub(crate) const LIBCA_UNRESPONSIVE_SITE: ExceptionSite = ExceptionSite::At("../tcpiiu.cpp", 925);

/// libca `cac::pvMultiplyDefinedNotify` (`cac.cpp:1312-1329`) — a direct
/// `this->exception(…, __FILE__, __LINE__)` call, so the line is its own.
/// Like [`LIBCA_CIRCUIT_DISCONNECT_SITE`], 1323 is the compiled build's
/// `__LINE__`, not a citation: the call is `cac.cpp:1321` at `R7.0.10`
/// and `:1324` on the checkout.
pub(crate) const LIBCA_MULTIPLY_DEFINED_SITE: ExceptionSite = ExceptionSite::At("../cac.cpp", 1323);

/// The error a server's failure `status` for a get or a put is. ECA_DISCONN
/// is a disconnect whoever reports it, a gateway relaying its upstream's
/// included, so a caller tests for [`CaError::Disconnected`] alone. A
/// subscription's status goes to `SubscriptionSink::status` instead.
pub(crate) fn server_failure(status: u32, carried: fn(u32) -> CaError) -> CaError {
    if status == crate::protocol::ECA_DISCONN {
        CaError::Disconnected
    } else {
        carried(status)
    }
}

/// The ECA_DISCONN block C prints when a circuit carrying channels dies.
/// Verified byte-for-byte against compiled `camonitor` (7.0.10.1-DEV) with
/// the IOC killed under it:
///
/// ```text
/// CA.Client.Exception...............................................
///     Warning: "Virtual circuit disconnect"
///     Context: "localhost:15064"
///     Source File: ../cac.cpp line 1240
///     Current Time: Mon Jul 13 2026 20:57:51.950625115
/// ..................................................................
/// ```
///
/// The context is the circuit's `host` ([`HostName`], C
/// `tcpiiu::getHostName`), and it is the whole context — this is the plain
/// (non-channel) `ca_client_context::exception` overload, so `data_type`
/// stays `None` and the renderer prints `message` verbatim.
pub(crate) fn circuit_disconnect_exception(server_addr: SocketAddr, host: &[u8]) -> CaException {
    CaException {
        kind: CaExceptionKind::ServerError,
        // `char hostNameTmp[64]` (cac.cpp:1239).
        message: c_prefix(host, 63).to_vec(),
        server_addr: Some(server_addr),
        pv_name: None,
        status: Some(crate::protocol::ECA_DISCONN),
        op: CaOp::Other,
        data_type: None,
        count: None,
        source: LIBCA_CIRCUIT_DISCONNECT_SITE,
    }
}

/// The ECA_UNRESPTMO block: an echo timeout on a circuit that still has
/// connected channels (C `tcpiiu::unresponsiveCircuitNotify`,
/// `tcpiiu.cpp:922-926`).
///
/// The context is `getHostName()` — the circuit's [`HostName`] and nothing
/// else. The port used to invent a sentence of its own
/// (`"circuit unresponsive: 127.0.0.1:15064 (matches libca ECA_UNRESPTMO)"`),
/// which is not a string any C tool prints, and dropped the `Source File:`
/// line that `genLocalExcep` always produces.
pub(crate) fn unresponsive_circuit_exception(server_addr: SocketAddr, host: &[u8]) -> CaException {
    CaException {
        kind: CaExceptionKind::ServerError,
        // `char hostNameTmp[128]` (tcpiiu.cpp:923).
        message: c_prefix(host, 127).to_vec(),
        server_addr: Some(server_addr),
        pv_name: None,
        status: Some(crate::protocol::ECA_UNRESPTMO),
        op: CaOp::Other,
        data_type: None,
        count: None,
        source: LIBCA_UNRESPONSIVE_SITE,
    }
}

/// The report of a put the client took and could not send.
pub(crate) fn put_not_sent_exception(
    pv_name: PvString,
    server_addr: SocketAddr,
    reason: &CaError,
) -> CaException {
    CaException {
        kind: CaExceptionKind::PutNotSent,
        message: reason.to_string().into_bytes(),
        server_addr: Some(server_addr),
        pv_name: Some(pv_name),
        status: Some(crate::protocol::ECA_PUTFAIL),
        op: CaOp::Put,
        data_type: None,
        count: None,
        source: LIBCA_WRITE_EXCEPTION_SITE,
    }
}

/// The ECA_DBLCHNL block: the same PV answered from two servers
/// (C `cac::pvMultiplyDefinedNotify`, `cac.cpp:1314-1323`). C builds the
/// context with one `epicsSnprintf` and raises it through the plain (non-
/// channel) overload, so the text prints verbatim — but it goes through
/// `exception(…, __FILE__, __LINE__)`, so the `Source File:` line is there.
pub(crate) fn multiply_defined_pv_exception(
    pv_name: PvString,
    accepted: SocketAddr,
    ignored: SocketAddr,
) -> CaException {
    CaException {
        kind: CaExceptionKind::ServerError,
        // `"Channel: \"%.64s\", Connecting to: %.64s, Ignored: %.64s"`.
        message: [
            b"Channel: \"".as_slice(),
            c_prefix(pv_name.as_bytes(), 64),
            b"\", Connecting to: ",
            c_prefix(accepted.to_string().as_bytes(), 64),
            b", Ignored: ",
            c_prefix(ignored.to_string().as_bytes(), 64),
        ]
        .concat(),
        server_addr: Some(ignored),
        pv_name: Some(pv_name),
        status: Some(crate::protocol::ECA_DBLCHNL),
        op: CaOp::Other,
        data_type: None,
        count: None,
        source: LIBCA_MULTIPLY_DEFINED_SITE,
    }
}

/// Boxed handler. Returns `()`; logs are emitted regardless so a
/// handler that panics or is slow can't suppress the existing
/// tracing diagnostics.
pub type CaExceptionHandler = Arc<dyn Fn(&CaException) + Send + Sync>;

/// Shared slot for the per-client handler. `parking_lot::RwLock`
/// keeps the read path lock-free in the common (no handler set)
/// case after the first install. One slot per CaClient instance —
/// not a process-global singleton.
pub(crate) type CaExceptionSlot = Arc<ExceptionHook>;

/// A client's exception handler, raised on its [`CallbackLane`].
pub(crate) struct ExceptionHook {
    handler: parking_lot::RwLock<Option<CaExceptionHandler>>,
    lane: CallbackLane,
}

impl ExceptionHook {
    pub(crate) fn new(lane: CallbackLane) -> Self {
        Self {
            handler: parking_lot::RwLock::new(None),
            lane,
        }
    }

    /// Install `handler`, returning the one it replaces.
    pub(crate) fn replace(&self, handler: CaExceptionHandler) -> Option<CaExceptionHandler> {
        self.handler.write().replace(handler)
    }

    pub(crate) fn take(&self) -> Option<CaExceptionHandler> {
        self.handler.write().take()
    }

    /// The lane it raises exceptions on.
    pub(crate) fn lane(&self) -> &CallbackLane {
        &self.lane
    }

    /// The job that raises `exc`, on the lane.
    fn raise(self: &Arc<Self>, exc: CaException) -> impl FnOnce() + Send + 'static {
        let hook = self.clone();
        move || {
            let handler = hook.handler.read().clone();
            match handler {
                // Catch panics so a buggy handler doesn't poison the
                // lane. We can't recover the handler's bug but we can keep
                // the rest of the client functional.
                Some(h) => {
                    let _ = epics_base_rs::runtime::background::facility::contain(
                        std::panic::AssertUnwindSafe(|| h(&exc)),
                    );
                }
                None => print_default_exception(&exc),
            }
        }
    }
}

#[cfg(test)]
impl Default for ExceptionHook {
    fn default() -> Self {
        Self::new(CallbackLane::inline())
    }
}

/// Best-effort dispatch — never panics, even if the handler does.
///
/// The slot is the ONLY gate: an exception either reaches the registered
/// handler or the C-parity default one ([`print_default_exception`]). libca
/// works the same way (`ca_client_context::exception`, `ca_client_context.cpp`
/// :289-349: `if (pFunc) (*pFunc)(args); else this->signal(...)`), so a client
/// that installs no handler still sees the `CA.Client.Exception` block. Rust
/// used to drop the no-handler case on the floor, which is why a
/// server-rejected `caput` printed nothing at all (R13-24).
///
/// It is raised on the client's lane, after the callbacks queued before it,
/// as libca raises it under the callback lock: on the client's queue here,
/// and a circuit's exception on the circuit's
/// ([`dispatch_circuit_exception`]).
pub(crate) fn dispatch_exception(slot: &CaExceptionSlot, exc: CaException) {
    slot.lane.run(slot.raise(exc));
}

/// [`dispatch_exception`] for a multiply-defined report, which is
/// `under_way` until its callback has run.
pub(crate) fn dispatch_report(slot: &CaExceptionSlot, exc: CaException, under_way: ReportUnderWay) {
    let raise = slot.raise(exc);
    slot.lane.run(move || {
        raise();
        drop(under_way);
    });
}

/// [`dispatch_exception`] for an exception circuit `queue` raises, after
/// the callbacks the circuit queued before it and none of another's, and
/// before those it queues after ([`CallbackLane::raise_on`]).
pub(crate) fn dispatch_circuit_exception(
    slot: &CaExceptionSlot,
    queue: &Arc<LaneQueue>,
    exc: CaException,
) {
    slot.lane.raise_on(queue, slot.raise(exc));
}

/// libca's default exception handler: `ca_client_context::vSignal`
/// (`ca_client_context.cpp:361-416`). Writes to stderr, in one `write` so two
/// concurrent exceptions cannot interleave mid-block:
///
/// ```text
/// CA.Client.Exception...............................................
///     Warning: "Channel write request failed"
///     Context: "op=1, channel=TST:LO, type=DBR_STRING, count=1, ctx="TST:LO""
///     Source File: ../oldChannelNotify.cpp line 159
///     Current Time: Mon Jul 13 2026 09:16:02.135621071
/// ..................................................................
/// ```
///
/// DEVIATION, deliberate: C ends `vSignal` with `abort()` for any status that
/// is neither a success nor a `CA_K_WARNING` — a library aborting the host
/// process on a server-side error is not something this port reproduces. We
/// always print the closing rule and return.
pub(crate) fn print_default_exception(exc: &CaException) {
    use std::io::Write as _;

    if let Some(block) = render_default_exception(exc, &exception_timestamp()) {
        // One `write_all`: two exceptions racing must not interleave mid-block.
        let _ = epics_libcom_rs::runtime::log::StagedStderr.write_all(&block);
    }
}

/// The block itself, split out from the stderr write so the exact C text is
/// testable. `None` means C prints nothing for this exception.
pub(crate) fn render_default_exception(exc: &CaException, now: &str) -> Option<Vec<u8>> {
    use std::io::Write as _;

    // `CA_PROTO_SERVER_DISCONN` never reaches libca's `vSignal`: it goes to
    // `cac::verifyAndDisconnectChan` and out through the channel's connection
    // callback, so C prints nothing. The [`CaExceptionKind::ServerDisconnect`]
    // notification is a port extension for library users who want a global
    // stream, and printing it would put blocks on a C tool's stderr that C
    // does not print.
    if exc.kind == CaExceptionKind::ServerDisconnect {
        return None;
    }

    // `ca_client_context.cpp:365-375`, indexed by CA_EXTRACT_SEVERITY.
    const SEVERITY: [&str; 8] = [
        "Warning", "Success", "Error", "Info", "Fatal", "Fatal", "Fatal", "Fatal",
    ];

    let status = exc.status.unwrap_or(crate::protocol::ECA_INTERNAL);
    let severity = SEVERITY[(crate::protocol::eca_severity(status) & 0x7) as usize];

    let mut block = Vec::with_capacity(320);
    block
        .extend_from_slice(b"CA.Client.Exception...............................................\n");
    let _ = writeln!(
        block,
        "    {severity}: \"{}\"",
        crate::protocol::eca_message(status)
    );
    block.extend_from_slice(b"    Context: \"");
    write_exception_context(&mut block, exc);
    block.extend_from_slice(b"\"\n");
    if let ExceptionSite::At(file, line) = exc.source {
        let _ = writeln!(block, "    Source File: {file} line {line}");
    }
    let _ = writeln!(block, "    Current Time: {now}");
    block
        .extend_from_slice(b"..................................................................\n");
    Some(block)
}

/// The `Context:` payload. libca has exactly two shapes, one per
/// `ca_client_context::exception` overload:
///
/// * channel-scoped (`ca_client_context.cpp:318-349`) — the args carry a
///   chid/type/count, and `signal` renders
///   `op=%u, channel=%s, type=%s, count=%lu, ctx="%s"`;
/// * plain (`ca_client_context.cpp:289-315`) — the ctx text is printed as-is.
///   Producers that want more in it put it there themselves, exactly as
///   `cac::defaultExcep` does with its `host=%s ctx=%.400s`.
///
/// `data_type` is the discriminator because it is set only where libca has a
/// `caHdrLargeArray` to take it from — a channel exception.
/// `channel=%s` is the name's bytes.
fn write_exception_context(out: &mut Vec<u8>, exc: &CaException) {
    use std::io::Write as _;

    match (&exc.pv_name, exc.data_type) {
        (Some(pv), Some(dbr)) => {
            let _ = write!(out, "op={}, channel=", exc.op.code());
            out.extend_from_slice(pv.as_bytes());
            let _ = write!(
                out,
                ", type={}, count={}, ctx=\"",
                epics_base_rs::types::dbr_type_to_text(dbr),
                exc.count.unwrap_or(0),
            );
            out.extend_from_slice(&exc.message);
            out.push(b'"');
        }
        _ => out.extend_from_slice(&exc.message),
    }
}

/// C `epicsTime::strftime("%a %b %d %Y %H:%M:%S.%f")` — local time, and `%f`
/// is nine digits of nanoseconds (`epicsTime.cpp:243-262`).
fn exception_timestamp() -> String {
    epics_base_rs::runtime::env::local_now("%a %b %d %Y %H:%M:%S%.9f")
}

// --- Client identity (user / host advertised on circuit handshakes) ---

/// User and host names advertised to servers on every CA virtual-circuit
/// handshake (`CA_PROTO_CLIENT_NAME` / `CA_PROTO_HOST_NAME`).
///
/// libca resolves these once at context creation — user from
/// `osiGetUserName` (`cac.cpp:176`), host from the local hostname — and the
/// `tcpiiu` constructor (`tcpiiu.cpp:755-762`) queues them on every new
/// circuit. This port keeps them in a shared slot instead so the names
/// can be overridden at runtime; the handshake builder reads the slot
/// rather than the environment.
#[derive(Clone, Debug)]
pub(crate) struct ClientIdentity {
    /// The passwd name's bytes, sent as they are.
    pub(crate) user: Vec<u8>,
    /// libca `localHostName`'s bytes, sent as they are.
    pub(crate) host: Vec<u8>,
}

impl ClientIdentity {
    /// Resolve the identity the way libca does; a failed
    /// `osiGetUserName` is an empty name (`cac.cpp:177-178`).
    pub(crate) fn from_os() -> Self {
        Self::resolve(
            epics_base_rs::runtime::env::user_name(),
            epics_base_rs::runtime::env::ca_local_host_name(),
        )
    }

    fn resolve(user: Option<Vec<u8>>, host: Vec<u8>) -> Self {
        Self {
            user: user.unwrap_or_default(),
            host,
        }
    }
}

#[cfg(test)]
mod client_identity_tests {
    use super::ClientIdentity;

    /// `cac.cpp:176-178`: a failed `osiGetUserName` sends an empty name, not
    /// pvxs's `nobody`.
    #[test]
    fn a_failed_user_name_is_empty() {
        assert_eq!(ClientIdentity::resolve(None, b"h".to_vec()).user, b"");
        assert_eq!(
            ClientIdentity::resolve(Some(b"op\xff".to_vec()), b"h".to_vec()).user,
            b"op\xff"
        );
    }
}

/// Shared, runtime-mutable [`ClientIdentity`]. Owned by the `CaClient`;
/// cloned into the transport manager so every new circuit handshake
/// reads the current value, and mutated by `CaClient::set_user_name` /
/// `set_host_name`.
pub(crate) type ClientIdentitySlot = Arc<parking_lot::RwLock<ClientIdentity>>;

// --- Direct in-flight op registries (Option C) ---

pub(crate) enum ReadReply {
    Plain {
        dbr_type: DbFieldType,
        value: EpicsValue,
    },
    Raw {
        data_type: u16,
        count: u32,
        data: Vec<u8>,
    },
}

#[derive(Clone, Copy)]
pub(crate) enum ReadReplyMode {
    Plain,
    Raw,
}

/// Reply channel type for reads.
pub(crate) type ReadReplyTx = oneshot::Sender<Answer<ReadReply>>;
/// Reply channel type for one-shot writes (write-notify completion).
pub(crate) type WriteReplyTx = oneshot::Sender<Answer<()>>;

/// A read or write reply, and the subscription updates its circuit read
/// before it. libca runs each response's callback on the receive thread in
/// wire order (`tcpiiu.cpp:1263`), so a put-callback completes after the
/// monitor callbacks for the updates the put caused. Here a reply wakes its
/// caller directly while an update's callback runs on the client's callback
/// thread, so the reply waits for those updates ([`Self::settle`]).
pub(crate) struct Answer<T> {
    result: CaResult<T>,
    after: FencePoint,
}

impl<T> Answer<T> {
    /// A reply read off a circuit at `after`.
    pub(crate) fn new(result: CaResult<T>, after: FencePoint) -> Self {
        Self { result, after }
    }

    /// A reply made here rather than read off a circuit (a local refusal):
    /// no update precedes it.
    pub(crate) fn local(result: CaResult<T>) -> Self {
        Self {
            result,
            after: FencePoint(None),
        }
    }

    /// The result, once every update read before it is in its subscription.
    /// A callback takes it at once: those updates' callbacks queue behind
    /// it, so it would wait for itself.
    pub(crate) async fn settle(self) -> CaResult<T> {
        if !super::callbacks::in_callback() {
            self.after.reached().await;
        }
        self.result
    }

    /// The result at once, for a caller that hands it to no user.
    pub(crate) fn unsettled(self) -> CaResult<T> {
        self.result
    }
}

/// A circuit's subscription updates, counted as the read loop forwards them
/// and as their callbacks are behind them. [`Self::forward`] is the only
/// counter of the first and a [`Delivery`] dropping the only counter of the
/// second, so each forwarded update is counted delivered exactly once,
/// whether it is released or dropped unreleased. The read loop delivers
/// updates in order and releases them on the circuit's lane queue in order,
/// so the delivered count is a position.
pub(crate) struct DeliveryFence {
    queue: Arc<LaneQueue>,
    forwarded: AtomicU64,
    delivered: AtomicU64,
    progressed: tokio::sync::Notify,
}

impl DeliveryFence {
    /// The fence of the circuit whose lane queue is `queue`.
    pub(crate) fn new(queue: Arc<LaneQueue>) -> Arc<Self> {
        Arc::new(Self {
            queue,
            forwarded: AtomicU64::new(0),
            delivered: AtomicU64::new(0),
            progressed: tokio::sync::Notify::new(),
        })
    }

    /// One more update leaving the read loop; the ticket rides its event.
    pub(crate) fn forward(self: &Arc<Self>) -> Delivery {
        self.forwarded.fetch_add(1, Ordering::Relaxed);
        Delivery {
            fence: self.clone(),
            updates: 1,
        }
    }

    #[cfg(test)]
    pub(crate) fn delivered(&self) -> u64 {
        self.delivered.load(Ordering::Acquire)
    }

    /// The position of a reply the read loop reads now: behind every update
    /// it has forwarded, and no update to come takes the place of one of them.
    pub(crate) fn point(self: &Arc<Self>) -> FencePoint {
        let at = self.forwarded.load(Ordering::Relaxed);
        if self.delivered.load(Ordering::Acquire) >= at {
            return FencePoint(None);
        }
        self.queue.bar();
        FencePoint(Some((self.clone(), at)))
    }
}

/// An update's place in its circuit's [`DeliveryFence`], dropped once the
/// update is in its subscription's queue or slot.
pub(crate) struct Delivery {
    fence: Arc<DeliveryFence>,
    /// The updates it stands for: its own and those merged into it.
    updates: u64,
}

impl Delivery {
    /// The lane queue of its circuit.
    pub(crate) fn queue(&self) -> &Arc<LaneQueue> {
        &self.fence.queue
    }

    /// Stand for `other` too when it is of the same circuit, so the two
    /// are counted delivered together; `other` is handed back otherwise.
    pub(crate) fn merge(&mut self, mut other: Delivery) -> Option<Delivery> {
        if !Arc::ptr_eq(&self.fence, &other.fence) {
            return Some(other);
        }
        self.updates += std::mem::take(&mut other.updates);
        None
    }
}

impl Drop for Delivery {
    fn drop(&mut self) {
        if self.updates == 0 {
            return;
        }
        self.fence
            .delivered
            .fetch_add(self.updates, Ordering::Release);
        self.fence.progressed.notify_waiters();
    }
}

/// A reply's position in its circuit's [`DeliveryFence`]; `None` when no
/// update was outstanding.
#[derive(Clone)]
pub(crate) struct FencePoint(Option<(Arc<DeliveryFence>, u64)>);

impl FencePoint {
    /// Behind nothing: settled at once.
    pub(crate) fn none() -> Self {
        Self(None)
    }

    async fn reached(self) {
        let Some((fence, at)) = self.0 else {
            return;
        };
        loop {
            let progressed = fence.progressed.notified();
            let mut progressed = std::pin::pin!(progressed);
            progressed.as_mut().enable();
            if fence.delivered.load(Ordering::Acquire) >= at {
                return;
            }
            progressed.await;
        }
    }
}

pub(crate) enum ReadWaiter {
    OneShot {
        cid: u32,
        mode: ReadReplyMode,
        reply_tx: ReadReplyTx,
    },
    /// Persistent waiter installed by `CachedRead`. Same ioid stays in
    /// the registry across calls so subsequent reads skip
    /// `alloc_ioid` + insert/remove. Each call arms it through
    /// [`CircuitIo::arm_warm_read`]; the dispatcher takes `reply_tx` on
    /// response without removing the entry. See
    /// `client::CaChannel::cached_read` for the full lifecycle.
    Warm {
        cid: u32,
        mode: ReadReplyMode,
        reply_tx: Option<ReadReplyTx>,
    },
    /// A raw get answered by its circuit's read loop, in the circuit's
    /// order among the subscription updates.
    Ordered { cid: u32, done: OrderedRead },
    /// The states a [`HeldPlace`]'s request waits for: it lasts as long as
    /// the place, where a get of the channel's fails with an unresponsive
    /// circuit.
    States { cid: u32, reply_tx: ReadReplyTx },
}

/// The completion of a request answered in its circuit's order: called once,
/// with `Disconnected` when the request ends unanswered.
pub(crate) struct OrderedReply<T: Send + 'static> {
    done: Option<Box<dyn FnOnce(CaResult<T>) + Send>>,
    /// The channel among whose deliveries on the client's lane it is called;
    /// `None`: whoever answers calls it.
    channel: Option<Arc<super::callbacks::ChannelLane>>,
}

pub(crate) type OrderedRead = OrderedReply<ReadReply>;

impl<T: Send + 'static> OrderedReply<T> {
    /// `done` runs among `channel`'s deliveries.
    pub(crate) fn new(
        channel: &super::state::ConnEventsView,
        done: impl FnOnce(CaResult<T>) + Send + 'static,
    ) -> Self {
        Self {
            done: Some(Box::new(done)),
            channel: Some(channel.lane().clone()),
        }
    }

    /// `done` runs where the request is answered: on the circuit's read loop,
    /// in the place of the answer among everything the circuit delivers. It
    /// must neither block nor panic.
    pub(crate) fn direct(done: impl FnOnce(CaResult<T>) + Send + 'static) -> Self {
        Self {
            done: Some(Box::new(done)),
            channel: None,
        }
    }

    pub(crate) fn answer(mut self, result: CaResult<T>) {
        self.complete(result);
    }

    /// The request was never sent, which its caller is told instead.
    pub(crate) fn refuse(mut self) {
        self.done = None;
    }

    fn complete(&mut self, result: CaResult<T>) {
        let Some(done) = self.done.take() else {
            return;
        };
        let Some(channel) = &self.channel else {
            return done(result);
        };
        channel.answer(move || {
            let call = std::panic::AssertUnwindSafe(move || done(result));
            if epics_base_rs::runtime::background::facility::contain(call).is_err() {
                tracing::error!("CA ordered reply callback panicked");
            }
        });
    }
}

impl<T: Send + 'static> Drop for OrderedReply<T> {
    fn drop(&mut self) {
        self.complete(Err(CaError::Disconnected));
    }
}

impl ReadWaiter {
    pub(crate) fn cid(&self) -> u32 {
        match self {
            Self::OneShot { cid, .. } => *cid,
            Self::Warm { cid, .. } => *cid,
            Self::Ordered { cid, .. } => *cid,
            Self::States { cid, .. } => *cid,
        }
    }

    /// Consume the waiter and signal `answer`. Used by the disconnect
    /// paths ([`CircuitIo::close`], [`CircuitIo::end_io_of`]) where we
    /// want both `OneShot` and `Warm` waiters notified-and-evicted.
    pub(crate) fn send(self, answer: Answer<ReadReply>) {
        match self {
            Self::OneShot { reply_tx, .. } | Self::States { reply_tx, .. } => {
                let _ = reply_tx.send(answer);
            }
            Self::Warm { reply_tx, .. } => {
                if let Some(tx) = reply_tx {
                    let _ = tx.send(answer);
                }
            }
            Self::Ordered { done, .. } => done.answer(answer.result),
        }
    }

    /// The get was never sent, which its caller is told instead.
    pub(crate) fn refuse(self) {
        if let Self::Ordered { done, .. } = self {
            done.refuse();
        }
    }
}

/// What a put-callback's completion answers.
pub(crate) struct WriteWaiter {
    /// The text of a number put to an ENUM channel.
    pub(crate) number: Option<Box<NumberText>>,
    to: WriteReplyTo,
}

enum WriteReplyTo {
    OneShot(WriteReplyTx),
    /// Answered by its circuit's read loop, as [`ReadWaiter::Ordered`] is.
    Ordered(OrderedReply<()>),
}

impl From<WriteReplyTx> for WriteWaiter {
    fn from(reply_tx: WriteReplyTx) -> Self {
        Self {
            number: None,
            to: WriteReplyTo::OneShot(reply_tx),
        }
    }
}

impl WriteWaiter {
    pub(crate) fn ordered(done: OrderedReply<()>) -> Self {
        Self {
            number: None,
            to: WriteReplyTo::Ordered(done),
        }
    }

    pub(crate) fn is_ordered(&self) -> bool {
        matches!(self.to, WriteReplyTo::Ordered(_))
    }

    pub(crate) fn send(self, mut answer: Answer<()>) {
        if let (Some(number), Err(CaError::WriteFailed(ECA_PUTFAIL))) =
            (self.number, &answer.result)
        {
            answer.result = Err(number.refused());
        }
        match self.to {
            WriteReplyTo::OneShot(reply_tx) => {
                let _ = reply_tx.send(answer);
            }
            WriteReplyTo::Ordered(done) => done.answer(answer.result),
        }
    }

    /// The put was never sent, which its caller is told instead.
    pub(crate) fn refuse(self) {
        if let WriteReplyTo::Ordered(done) = self.to {
            done.refuse();
        }
    }
}

/// A number given as text, which a server takes for a state's string first and
/// refuses with a bare ECA_PUTFAIL.
pub(crate) struct NumberText {
    pub(crate) pv_name: Arc<[u8]>,
    pub(crate) text: PvString,
}

impl NumberText {
    fn refused(&self) -> CaError {
        CaError::InvalidValue(format!(
            "{}: the record has no state {:?}, or takes no put; put a number as a number, not as text",
            String::from_utf8_lossy(&self.pv_name),
            self.text.as_str_lossy()
        ))
    }
}

/// The client's `ioid` source, and the record plain writes leave. Every
/// IO a reply completes — get, put-callback, subscription re-read —
/// registers in its circuit's [`CircuitIo`] instead; none touches the
/// coordinator's loop.
#[derive(Clone)]
pub(crate) struct InFlightOps {
    /// monotonic `ioid` source owned by the same registry
    /// that holds the live ids. Keeping the counter here (rather than
    /// a process-global static) lets [`Self::alloc_ioid`] probe
    /// the live tables so a counter that wraps through 2^32 cannot
    /// reissue an id whose request is still pending. Shared across
    /// `InFlightOps` clones (it is `Arc`), so the coordinator and all
    /// channels of one client draw from a single id space.
    next_ioid: Arc<AtomicU32>,
}

impl InFlightOps {
    pub(crate) fn new() -> Self {
        Self {
            next_ioid: Arc::new(AtomicU32::new(1)),
        }
    }

    /// Allocate an `ioid` that is not currently live in the in-flight
    /// tables. the monotonic counter alone can wrap
    /// onto an id whose operation is still pending (≈11.9 h at 100k
    /// ops/s); a late response for the stale op would then wake the
    /// wrong waiter. Probing skips any live id. Two
    /// concurrent allocations never collide because the counter is
    /// monotonic, so the probe only guards against prior-wrap
    /// survivors.
    ///
    /// An id's IO lives in its circuit's [`CircuitIo`], and only a reply on
    /// that circuit can reach it, so `taken` probes that one table.
    fn alloc_ioid(&self, taken: impl Fn(u32) -> bool) -> u32 {
        crate::channel::alloc_nonzero_probe(&self.next_ioid, taken)
    }

    /// Test-only: seed the next-ioid counter to drive the wrap path
    /// deterministically.
    #[cfg(test)]
    pub(crate) fn seed_next_ioid(&self, v: u32) {
        self.next_ioid.store(v, Ordering::Relaxed);
    }
}

/// The gets and put-callbacks one virtual circuit carries, as libca's
/// `tcpiiu` carries its own IO: a circuit that dies fails exactly its IO,
/// and an IO issued to a circuit already dead fails at once instead of
/// waiting on it.
///
/// Both pumps of a circuit and every channel issuing on it touch the
/// table, on threads of their own under the blocking transport, so it sits
/// behind one lock rather than inside an actor.
pub(crate) struct CircuitIo {
    /// Its client's lane, and its queue there, where the callbacks of what
    /// it reads and the exceptions it raises run.
    lane: CallbackLane,
    queue: Arc<LaneQueue>,
    table: parking_lot::Mutex<IoTable>,
    /// When the circuit's receive watchdog next acts, `None` while it is
    /// cancelled: libca's per-circuit `tcpRecvWatchdog` timer, read by
    /// `ca_receive_watchdog_delay`. Only the read loop that runs the
    /// watchdog writes it.
    watchdog_expiry: parking_lot::Mutex<Option<epics_base_rs::runtime::task::Instant>>,
    /// libca's `tcpiiu::minorProtocolVersion`: the minor of the search reply
    /// that found the server (`tcpiiu.cpp:697`) until the server's
    /// `CA_PROTO_VERSION` declares its own (`:2196-2199`).
    server_minor: AtomicU16,
    send: SendBacklog,
    /// How its channels search again once it closes, which its close decides
    /// before that close is sent.
    resume: parking_lot::Mutex<Resume>,
    /// Its server's name.
    pub(crate) host: HostName,
}

/// How a closed circuit's channels search again.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Resume {
    /// At once: the server, the socket or its connect ended the circuit.
    Search,
    /// On the disconnect governor's tick: this process could not build the
    /// circuit, so a dial at once would fail the same way.
    Govern,
}

enum IoTable {
    Open(OpenIo),
    /// The circuit is gone: every IO it held has been failed, and no IO
    /// registers on it again.
    Closed,
}

/// One `ioid` counter for every kind, as libca's `cac::ioTable` is one id
/// space. A reply is looked up in the table of its command only, so an id
/// a wrapped counter reissues has to be free in the table it goes in.
#[derive(Default)]
struct OpenIo {
    reads: std::collections::HashMap<u32, ReadIo>,
    writes: std::collections::HashMap<u32, (u32, WriteWaiter)>,
    subs: std::collections::HashMap<u32, Arc<SubscriptionSink>>,
    /// The `ioid` registered last.
    newest: u32,
}

/// A request that ends unanswered, and its `ioid`.
enum Unanswered {
    Read(u32, ReadWaiter),
    Write(u32, WriteWaiter),
}

impl Unanswered {
    fn ioid(&self) -> u32 {
        match self {
            Self::Read(ioid, _) | Self::Write(ioid, _) => *ioid,
        }
    }
}

/// A subscription's place in the table of the circuit its EVENT_ADD went
/// out on, given up when dropped.
pub(crate) struct Installation {
    circuit: Arc<CircuitIo>,
    subid: u32,
    sink: Arc<SubscriptionSink>,
}

impl Drop for Installation {
    fn drop(&mut self) {
        if let IoTable::Open(open) = &mut *self.circuit.table.lock()
            && open
                .subs
                .get(&self.subid)
                .is_some_and(|sink| Arc::ptr_eq(sink, &self.sink))
        {
            open.subs.remove(&self.subid);
        }
    }
}

/// What a `READ_NOTIFY` reply completes. C issues the circuit-recovery
/// re-read under the subscription's own id (`tcpiiu.cpp:1636-1641`), so
/// one `ioTable` lookup finds either; the port's `subid`s are a separate
/// space, so the subscription the re-read answers is recorded here.
enum ReadIo {
    Get(ReadWaiter),
    /// Dropped unanswered on a disconnect: the subscription's ECA_DISCONN
    /// comes from `SubscriptionRegistry::mark_disconnected`.
    SubscriptionUpdate {
        cid: u32,
        subid: u32,
    },
}

impl ReadIo {
    fn cid(&self) -> u32 {
        match self {
            Self::Get(waiter) => waiter.cid(),
            Self::SubscriptionUpdate { cid, .. } => *cid,
        }
    }

    fn into_get(self) -> Option<ReadWaiter> {
        match self {
            Self::Get(waiter) => Some(waiter),
            Self::SubscriptionUpdate { .. } => None,
        }
    }
}

/// The owner [`CircuitIo::claim_read`] found for a `READ_NOTIFY` reply.
pub(crate) enum ReadClaim {
    Get(ReadReplyMode, ReadReplyTx),
    /// A raw get answered among the circuit's updates.
    Ordered(OrderedRead),
    /// The reply is subscription `subid`'s post-recovery value.
    Subscription(u32),
}

impl OpenIo {
    fn alloc_read_ioid(&self, in_flight: &InFlightOps) -> u32 {
        in_flight.alloc_ioid(|v| self.reads.contains_key(&v))
    }

    fn alloc_write_ioid(&self, in_flight: &InFlightOps) -> u32 {
        in_flight.alloc_ioid(|v| self.writes.contains_key(&v))
    }

    /// Take out every IO of `cids`, but not what a held request waits for if
    /// it stays `held`.
    fn extract_of(&mut self, cids: &std::collections::HashSet<u32>, held: bool) -> Vec<Unanswered> {
        let stays = |io: &ReadIo| held && matches!(io, ReadIo::Get(ReadWaiter::States { .. }));
        let reads = self
            .reads
            .extract_if(|_, io| cids.contains(&io.cid()) && !stays(io));
        let writes = self.writes.extract_if(|_, (cid, _)| cids.contains(cid));
        Self::unanswered(self.newest, reads, writes)
    }

    /// The requests among them, the oldest first, as libca ends a channel's IO
    /// (`cac::disconnectAllIO`).
    fn unanswered(
        newest: u32,
        reads: impl Iterator<Item = (u32, ReadIo)>,
        writes: impl Iterator<Item = (u32, (u32, WriteWaiter))>,
    ) -> Vec<Unanswered> {
        let reads = reads.filter_map(|(ioid, io)| Some(Unanswered::Read(ioid, io.into_get()?)));
        let writes = writes.map(|(ioid, (_, waiter))| Unanswered::Write(ioid, waiter));
        let mut all: Vec<_> = reads.chain(writes).collect();
        all.sort_unstable_by_key(|io| std::cmp::Reverse(newest.wrapping_sub(io.ioid())));
        all
    }

    /// Fail each with `Disconnected`, settled at `after`.
    fn fail(unanswered: Vec<Unanswered>, after: FencePoint) {
        for io in unanswered {
            let after = after.clone();
            match io {
                Unanswered::Read(_, waiter) => {
                    waiter.send(Answer::new(Err(CaError::Disconnected), after))
                }
                Unanswered::Write(_, waiter) => {
                    waiter.send(Answer::new(Err(CaError::Disconnected), after))
                }
            }
        }
    }
}

/// Whether a request made on the calling thread is to go without a wait for
/// its circuit: see [`CircuitIo::admit_and_queue`].
fn never_waits() -> bool {
    super::callbacks::in_callback() || epics_base_rs::server::database::on_client_callback_thread()
}

impl CircuitIo {
    /// A circuit of the client of `lane` to the server a search reply
    /// carrying `minor` found, whose name is `host`.
    pub(crate) fn on_lane(lane: &CallbackLane, minor: u16, host: HostName) -> Arc<Self> {
        Arc::new(Self {
            lane: lane.clone(),
            queue: LaneQueue::new(),
            table: parking_lot::Mutex::new(IoTable::Open(OpenIo::default())),
            watchdog_expiry: parking_lot::Mutex::new(None),
            server_minor: AtomicU16::new(minor),
            send: SendBacklog::new(),
            resume: parking_lot::Mutex::new(Resume::Search),
            host,
        })
    }

    /// See [`Resume`].
    pub(crate) fn resume(&self) -> Resume {
        *self.resume.lock()
    }

    /// Its close's alone to call, before the close is sent.
    pub(crate) fn govern_on_close(&self) {
        *self.resume.lock() = Resume::Govern;
    }

    pub(crate) fn queue(&self) -> &Arc<LaneQueue> {
        &self.queue
    }

    pub(crate) fn release(&self, delivery: Delivery) {
        self.lane.release(delivery);
    }

    /// Carry `sink`'s updates as subscription `subid`'s, while the circuit
    /// is open and the returned place is held.
    pub(crate) fn install_subscription(
        self: &Arc<Self>,
        subid: u32,
        sink: &Arc<SubscriptionSink>,
    ) -> Option<Installation> {
        let IoTable::Open(open) = &mut *self.table.lock() else {
            return None;
        };
        open.subs.insert(subid, sink.clone());
        Some(Installation {
            circuit: self.clone(),
            subid,
            sink: sink.clone(),
        })
    }

    pub(crate) fn subscription(&self, subid: u32) -> Option<Arc<SubscriptionSink>> {
        match &*self.table.lock() {
            IoTable::Open(open) => open.subs.get(&subid).cloned(),
            IoTable::Closed => None,
        }
    }

    #[cfg(test)]
    pub(crate) fn waiting(&self) -> usize {
        self.send.admission.lock().line.waiting.len()
    }

    #[cfg(test)]
    pub(crate) fn queued_bytes(&self) -> usize {
        self.send.bytes.load(Ordering::SeqCst)
    }

    #[cfg(all(test, tokio_backend))]
    pub(crate) fn send_cap(&self) -> usize {
        self.send.cap()
    }

    /// The frames of these lengths, queued through
    /// [`DirectServerWriter::send_frame`], are on the wire.
    pub(crate) fn wrote(&self, frames: &[usize]) {
        self.send.unqueued(frames);
    }

    /// `bytes` of the queue are on the wire, a frame's part or several.
    #[cfg(test)]
    pub(crate) fn sent(&self, bytes: usize) {
        if self.send.drained(bytes) {
            self.send.advance();
        }
    }

    /// C `tcpiiu::unresponsiveCircuit`, as the circuit's liveness owner sets
    /// and clears it.
    pub(crate) fn set_unresponsive(&self, unresponsive: bool) {
        self.send.unresponsive.store(unresponsive, Ordering::SeqCst);
        if unresponsive {
            self.send.refuse_waiting();
        }
    }

    pub(crate) fn is_unresponsive(&self) -> bool {
        self.send.unresponsive.load(Ordering::SeqCst)
    }

    /// [`DirectServerWriter::finish`] has run.
    pub(crate) fn is_finished(&self) -> bool {
        self.send.finished.load(Ordering::SeqCst)
    }

    /// The client is done with the circuit, and every request admitted on it
    /// is in its queue: none is held back.
    pub(crate) fn all_queued(&self) -> bool {
        self.is_finished()
            && self
                .send
                .admission
                .lock()
                .holds
                .borrow()
                .channels
                .is_empty()
    }

    /// C `ca_client_context::eliminateExcessiveSendBacklog`
    /// (`ca_client_context.cpp:798-820`) with `tcpiiu::flush`
    /// (`tcpiiu.cpp:1710-1744`), and the request's queuing: past
    /// [`SEND_BACKLOG_WAIT_ABOVE`] queued, or behind a request that waits, the
    /// request goes in the circuit's line, whose requests the circuit queues
    /// itself, in turn, as it drains to [`SEND_BACKLOG_RESUME_AT`], and which
    /// fail only once it is unresponsive or gone. `enqueue` makes the request
    /// now, whichever it is, so no other is behind its caller; `line` is given
    /// the place of one in the line, and dropping that takes it out. User code
    /// running as a client callback, or on the thread an IOC's client context
    /// calls its own on, never waits, as on libca's callback thread
    /// (`tcpiiu.cpp:1719`): it would hold up every other callback of its
    /// client. A request that does not wait is refused once the queue is past
    /// its cap, and every one of a circuit given up, whatever room it has: its
    /// channels' disconnect may still be on its way, and the request would be
    /// lost with nobody told.
    #[inline]
    pub(crate) fn take<R>(
        self: &Arc<Self>,
        line: &mut Option<LinePlace>,
        enqueue: impl FnOnce(&Admission<'_>) -> R,
    ) -> Result<R, Refused> {
        if never_waits() {
            return self.admit_at_once(enqueue);
        }
        let mut gate = self.send.admission.lock();
        if self.takes_new(&gate) {
            let holds = &gate.holds;
            return Ok(enqueue(&Admission { holds, line: None }));
        }
        self.take_in_line(&mut gate, line, enqueue)
    }

    #[cold]
    fn take_in_line<R>(
        self: &Arc<Self>,
        gate: &mut Gate,
        line: &mut Option<LinePlace>,
        enqueue: impl FnOnce(&Admission<'_>) -> R,
    ) -> Result<R, Refused> {
        if self.lost() {
            return Err(Refused::Gone);
        }
        let acts = RefCell::default();
        let request = enqueue(&Admission {
            holds: &gate.holds,
            line: Some(&acts),
        });
        let acts = acts.into_inner();
        // One that queues nothing has its answer already.
        *line = (!acts.is_empty()).then(|| gate.line.join(self, Request::Made(acts)));
        Ok(request)
    }

    /// [`Self::take`], and the wait until the request is queued.
    pub(crate) async fn admit_and_queue<R>(
        self: &Arc<Self>,
        enqueue: impl FnOnce(&Admission<'_>) -> R,
    ) -> Result<R, Refused> {
        let mut line = None;
        let request = self.take(&mut line, enqueue)?;
        LinePlace::queued(line).await?;
        Ok(request)
    }

    /// [`Self::take`] for a request made only as it is queued, of what is
    /// known then.
    pub(crate) async fn take_late<R: Send + 'static>(
        self: &Arc<Self>,
        enqueue: impl FnOnce(&Admission<'_>) -> R + Send + 'static,
    ) -> Result<R, Refused> {
        if never_waits() {
            return self.admit_at_once(enqueue);
        }
        let (made, request) = oneshot::channel();
        let mut place = {
            let mut gate = self.send.admission.lock();
            if self.takes_new(&gate) {
                let holds = &gate.holds;
                return Ok(enqueue(&Admission { holds, line: None }));
            }
            if self.lost() {
                return Err(Refused::Gone);
            }
            let late = Request::Late(Box::new(move |admission| {
                let _ = made.send(enqueue(admission));
            }));
            gate.line.join(self, late)
        };
        place.reached().await?;
        request.await.map_err(|_| Refused::Gone)
    }

    /// [`Self::take`] for a request its caller cannot await: the calling
    /// thread blocks until it is queued, as libca's does, unless blocking it
    /// could hold up the drain it waits for — user code running as a client
    /// callback, or a thread whose executor cannot hand its tasks over — which
    /// is admitted at once, as on libca's callback thread.
    pub(crate) fn admit_and_queue_blocking<R>(
        self: &Arc<Self>,
        enqueue: impl FnOnce(&Admission<'_>) -> R,
    ) -> Result<R, Refused> {
        if never_waits() {
            return self.admit_at_once(enqueue);
        }
        let mut left = match self.admit_new(enqueue) {
            Ok(queued) => return Ok(queued),
            Err(enqueue) => Some(enqueue),
        };
        let waited = epics_base_rs::runtime::task::block_on_sync(async {
            let enqueue = left.take().expect("a future starts once");
            self.admit_and_queue(enqueue).await
        });
        waited.unwrap_or_else(|_| {
            self.admit_at_once(left.expect("what cannot block never starts the wait"))
        })
    }

    /// The wait of [`Self::take`], for a request queued by other means: a
    /// subscription, which no cap refuses.
    pub(crate) async fn send_backlog_drained(self: &Arc<Self>) -> Result<(), Refused> {
        if never_waits() {
            return Ok(());
        }
        self.take_late(|_| ()).await
    }

    /// Whether a request that has not waited is queued at once: never ahead of
    /// one that waits.
    #[inline]
    fn takes_new(&self, gate: &Gate) -> bool {
        !self.lost()
            && self.send.bytes.load(Ordering::SeqCst) <= SEND_BACKLOG_WAIT_ABOVE
            && gate.line.waiting.is_empty()
    }

    /// `enqueue` run at once when a new request is, given back otherwise.
    pub(crate) fn admit_new<R, F: FnOnce(&Admission<'_>) -> R>(&self, enqueue: F) -> Result<R, F> {
        let gate = self.send.admission.lock();
        if !self.takes_new(&gate) {
            return Err(enqueue);
        }
        let holds = &gate.holds;
        Ok(enqueue(&Admission { holds, line: None }))
    }

    /// A request that does not wait and passes those that do, refused only
    /// when the queue is past the cap before it, so a frame of any size is
    /// taken below it.
    fn admit_at_once<R>(&self, enqueue: impl FnOnce(&Admission<'_>) -> R) -> Result<R, Refused> {
        let cap = self.send.cap();
        let gate = self.send.admission.lock();
        if self.lost() {
            return Err(Refused::Gone);
        }
        if self.send.bytes.load(Ordering::SeqCst) > cap {
            return Err(Refused::Full);
        }
        let holds = &gate.holds;
        Ok(enqueue(&Admission { holds, line: None }))
    }

    /// The circuit can take no request until it recovers, if ever:
    /// `tcpiiu::flush`'s `notConnected` (`tcpiiu.cpp:1727-1736`).
    fn lost(&self) -> bool {
        !self.is_open() || self.is_finished() || self.is_unresponsive()
    }

    /// A circuit whose server's minor is `CA_UKN_MINOR_VERSION`.
    #[cfg(test)]
    pub(crate) fn new() -> Arc<Self> {
        Self::with_minor(crate::protocol::CA_UKN_MINOR_VERSION)
    }

    /// [`Self::on_lane`] an inline lane.
    #[cfg(test)]
    pub(crate) fn with_minor(minor: u16) -> Arc<Self> {
        let host = HostName::unasked(SocketAddr::from(([192, 0, 2, 1], 5064)));
        Self::on_lane(&CallbackLane::inline(), minor, host)
    }

    /// libca `versionRespNotify` (`tcpiiu.cpp:2196-2199`).
    pub(crate) fn set_server_minor(&self, minor: u16) {
        self.server_minor.store(minor, Ordering::Relaxed);
    }

    /// The minor requests are framed for.
    pub(crate) fn server_minor(&self) -> u16 {
        self.server_minor.load(Ordering::Relaxed)
    }

    /// Show the deadline the read loop's watchdog is waiting on.
    pub(crate) fn show_watchdog(&self, expiry: Option<epics_base_rs::runtime::task::Instant>) {
        *self.watchdog_expiry.lock() = expiry;
    }

    #[cfg(test)]
    pub(crate) fn watchdog_expiry(&self) -> Option<epics_base_rs::runtime::task::Instant> {
        *self.watchdog_expiry.lock()
    }

    /// Time left before the receive watchdog acts, zero once it is due,
    /// `None` while it is cancelled — C `epicsTimer::getExpireDelay`
    /// (`epicsTimer.h:117-128`), which returns `-DBL_MAX` for that.
    pub(crate) fn watchdog_delay(&self) -> Option<std::time::Duration> {
        let now = epics_base_rs::runtime::task::Instant::now();
        self.watchdog_expiry
            .lock()
            .map(|at| at.saturating_duration_since(now))
    }

    /// Register `waiter` under a fresh `ioid`, or hand it back when the
    /// circuit is gone — the check and the insert share the lock its close
    /// takes, so no get lands after the close has failed the rest.
    pub(crate) fn register_read(
        &self,
        in_flight: &InFlightOps,
        waiter: ReadWaiter,
    ) -> Result<u32, Unregistered> {
        let mut table = self.table.lock();
        let IoTable::Open(open) = &mut *table else {
            return Err(Unregistered(waiter));
        };
        let ioid = open.alloc_read_ioid(in_flight);
        open.reads.insert(ioid, ReadIo::Get(waiter));
        open.newest = ioid;
        Ok(ioid)
    }

    /// [`Self::register_read`] for the re-read a circuit recovery issues
    /// for channel `cid`'s subscription `subid`.
    pub(crate) fn register_sub_update(
        &self,
        in_flight: &InFlightOps,
        cid: u32,
        subid: u32,
    ) -> CaResult<u32> {
        let io = ReadIo::SubscriptionUpdate { cid, subid };
        let mut table = self.table.lock();
        let IoTable::Open(open) = &mut *table else {
            return Err(CaError::Disconnected);
        };
        let ioid = open.alloc_read_ioid(in_flight);
        open.reads.insert(ioid, io);
        open.newest = ioid;
        Ok(ioid)
    }

    /// [`Self::register_read`] for the completion of channel `cid`'s
    /// put-callback: `waiter` stays when the circuit is gone.
    pub(crate) fn register_write(
        &self,
        in_flight: &InFlightOps,
        cid: u32,
        waiter: &mut Option<WriteWaiter>,
    ) -> CaResult<u32> {
        let mut table = self.table.lock();
        let IoTable::Open(open) = &mut *table else {
            return Err(CaError::Disconnected);
        };
        let ioid = open.alloc_write_ioid(in_flight);
        open.writes
            .extend(waiter.take().map(|waiter| (ioid, (cid, waiter))));
        open.newest = ioid;
        Ok(ioid)
    }

    /// Arm the warm waiter `ioid` for one more answer, or `None` when the
    /// circuit is gone or a disconnect has failed the waiter: arming is a
    /// registration, under the lock its close takes.
    pub(crate) fn arm_warm_read(&self, ioid: u32) -> Option<oneshot::Receiver<Answer<ReadReply>>> {
        let mut table = self.table.lock();
        let IoTable::Open(open) = &mut *table else {
            return None;
        };
        let Some(ReadIo::Get(ReadWaiter::Warm {
            reply_tx: armed, ..
        })) = open.reads.get_mut(&ioid)
        else {
            return None;
        };
        let (reply_tx, reply_rx) = oneshot::channel();
        *armed = Some(reply_tx);
        Some(reply_rx)
    }

    pub(crate) fn remove_read(&self, ioid: u32) {
        if let IoTable::Open(open) = &mut *self.table.lock() {
            open.reads.remove(&ioid);
        }
    }

    /// The get `ioid`, taken out unanswered.
    pub(crate) fn take_read(&self, ioid: u32) -> Option<ReadWaiter> {
        match &mut *self.table.lock() {
            IoTable::Open(open) => open.reads.remove(&ioid)?.into_get(),
            IoTable::Closed => None,
        }
    }

    pub(crate) fn remove_write(&self, ioid: u32) {
        if let IoTable::Open(open) = &mut *self.table.lock() {
            open.writes.remove(&ioid);
        }
    }

    /// What the `READ_NOTIFY` reply `ioid` answers: a warm get stays for
    /// its next call, every other IO leaves the table.
    pub(crate) fn claim_read(&self, ioid: u32) -> Option<ReadClaim> {
        use std::collections::hash_map::Entry;
        let mut table = self.table.lock();
        let IoTable::Open(open) = &mut *table else {
            return None;
        };
        let Entry::Occupied(mut entry) = open.reads.entry(ioid) else {
            return None;
        };
        if let ReadIo::Get(ReadWaiter::Warm { mode, reply_tx, .. }) = entry.get_mut() {
            let mode = *mode;
            return reply_tx.take().map(|tx| ReadClaim::Get(mode, tx));
        }
        match entry.remove() {
            ReadIo::Get(ReadWaiter::OneShot { mode, reply_tx, .. }) => {
                Some(ReadClaim::Get(mode, reply_tx))
            }
            ReadIo::Get(ReadWaiter::States { reply_tx, .. }) => {
                Some(ReadClaim::Get(ReadReplyMode::Raw, reply_tx))
            }
            ReadIo::Get(ReadWaiter::Ordered { done, .. }) => Some(ReadClaim::Ordered(done)),
            ReadIo::SubscriptionUpdate { subid, .. } => Some(ReadClaim::Subscription(subid)),
            ReadIo::Get(ReadWaiter::Warm { .. }) => None,
        }
    }

    /// What the put-callback `ioid` answers, taken out unanswered.
    pub(crate) fn claim_write(&self, ioid: u32) -> Option<WriteWaiter> {
        match &mut *self.table.lock() {
            IoTable::Open(open) => open.writes.remove(&ioid).map(|(_, waiter)| waiter),
            IoTable::Closed => None,
        }
    }

    /// The circuit does not answer: fail the IO of `cids` with `Disconnected`,
    /// settled at `after`. What they hold back stays, as what is queued does,
    /// for the circuit to send once it answers.
    pub(crate) fn fail_io_of(&self, cids: &std::collections::HashSet<u32>, after: FencePoint) {
        let unanswered = match &mut *self.table.lock() {
            IoTable::Open(open) => open.extract_of(cids, true),
            IoTable::Closed => return,
        };
        OpenIo::fail(unanswered, after);
    }

    /// `cids` leave the circuit, which stays up: their IO fails as in
    /// [`Self::fail_io_of`], and what they hold back or have in the line goes
    /// with them.
    pub(crate) fn end_io_of(&self, cids: &std::collections::HashSet<u32>, after: FencePoint) {
        let (_unsent, io) = {
            let Gate { holds, line } = &mut *self.send.admission.lock();
            let unsent = line.leave(cids);
            let held = &mut holds.get_mut().channels;
            self.send
                .drop_held(held.extract_if(|cid, _| cids.contains(cid)));
            let io = match &mut *self.table.lock() {
                IoTable::Open(open) => Some(open.extract_of(cids, false)),
                IoTable::Closed => None,
            };
            (unsent, io)
        };
        // What they held back was in the queue's bytes.
        self.send.advance();
        if let Some(unanswered) = io {
            OpenIo::fail(unanswered, after);
        }
    }

    /// Whether [`close`](Self::close) has not run yet.
    pub(crate) fn is_open(&self) -> bool {
        matches!(*self.table.lock(), IoTable::Open(_))
    }

    /// The circuit is gone: fail every IO it holds, settled at `after`,
    /// and refuse new ones. Idempotent.
    pub(crate) fn close(&self, after: FencePoint) {
        let IoTable::Open(open) = std::mem::replace(&mut *self.table.lock(), IoTable::Closed)
        else {
            return;
        };
        self.host.withdraw();
        self.send.drop_held(
            self.send
                .admission
                .lock()
                .holds
                .borrow_mut()
                .channels
                .drain(),
        );
        self.send.refuse_waiting();
        let unanswered =
            OpenIo::unanswered(open.newest, open.reads.into_iter(), open.writes.into_iter());
        OpenIo::fail(unanswered, after);
    }

    #[cfg(test)]
    pub(crate) fn pending_reads(&self) -> Vec<u32> {
        self.pending_read_io(|io| matches!(io, ReadIo::Get(_)))
    }

    #[cfg(test)]
    pub(crate) fn pending_sub_updates(&self) -> Vec<u32> {
        self.pending_read_io(|io| matches!(io, ReadIo::SubscriptionUpdate { .. }))
    }

    #[cfg(test)]
    fn pending_read_io(&self, kind: impl Fn(&ReadIo) -> bool) -> Vec<u32> {
        match &*self.table.lock() {
            IoTable::Open(open) => open
                .reads
                .iter()
                .filter(|(_, io)| kind(io))
                .map(|(ioid, _)| *ioid)
                .collect(),
            IoTable::Closed => Vec::new(),
        }
    }

    #[cfg(test)]
    pub(crate) fn pending_writes(&self) -> Vec<u32> {
        match &*self.table.lock() {
            IoTable::Open(open) => open.writes.keys().copied().collect(),
            IoTable::Closed => Vec::new(),
        }
    }

    /// Test-only: park `waiter` under a chosen `ioid`.
    #[cfg(test)]
    pub(crate) fn insert_read(&self, ioid: u32, waiter: ReadWaiter) {
        if let IoTable::Open(open) = &mut *self.table.lock() {
            open.reads.insert(ioid, ReadIo::Get(waiter));
        }
    }

    /// Test-only: park channel `cid`'s put-callback under a chosen `ioid`.
    #[cfg(test)]
    pub(crate) fn insert_write(&self, ioid: u32, cid: u32, waiter: impl Into<WriteWaiter>) {
        if let IoTable::Open(open) = &mut *self.table.lock() {
            open.writes.insert(ioid, (cid, waiter.into()));
        }
    }
}

/// A get [`CircuitIo::register_read`] could not register, its circuit gone,
/// handed back so its caller ends it out of every lock it holds: an ordered
/// get's `done` is user code, which may send on the same circuit.
pub(crate) struct Unregistered(pub(crate) ReadWaiter);

impl std::fmt::Debug for Unregistered {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Unregistered")
    }
}

// --- ids a caller takes ---

/// Ids taken by the task that asks, whose requests carry them before the
/// coordinator hears of them: cids by [`super::CaClient::create_channel`],
/// subscription ids by [`Subids::take`]. The live set lives here, so that an
/// id still in use is skipped once the counter has wrapped.
#[derive(Clone)]
pub(crate) struct IdAllocator {
    next: Arc<AtomicU32>,
    live: Arc<DashMap<u32, ()>>,
}

impl IdAllocator {
    pub(crate) fn new() -> Self {
        Self {
            next: Arc::new(AtomicU32::new(1)),
            live: Arc::new(DashMap::new()),
        }
    }

    /// Reserve a fresh non-zero id not currently live. The monotonic
    /// counter guarantees two concurrent allocations never receive the
    /// same value, so the probe only has to guard against a prior-wrap
    /// survivor; the subsequent insert records the reservation for
    /// future probes and for [`Self::release`].
    pub(crate) fn allocate(&self) -> u32 {
        let id = crate::channel::alloc_nonzero_probe(&self.next, |v| self.live.contains_key(&v));
        self.live.insert(id, ());
        id
    }

    /// Release an id: a cid as `DropChannel` takes it out of the
    /// coordinator's `channels`, a subscription's as its [`Subid`] drops.
    /// Idempotent — a missing entry (already released) is a no-op.
    pub(crate) fn release(&self, id: u32) {
        self.live.remove(&id);
    }

    /// Test-only view of the current live-set size.
    #[cfg(test)]
    pub(crate) fn live_len(&self) -> usize {
        self.live.len()
    }

    /// Test-only: seed the next-id counter to drive the wrap path
    /// deterministically.
    #[cfg(test)]
    pub(crate) fn seed_next(&self, v: u32) {
        self.next.store(v, Ordering::Relaxed);
    }
}

/// The ids of a client's subscriptions, while the client runs.
#[derive(Clone)]
pub(crate) struct Subids {
    ids: IdAllocator,
    ended: Arc<AtomicBool>,
    begun: Begun,
}

impl Subids {
    pub(crate) fn new() -> Self {
        Self {
            ids: IdAllocator::new(),
            ended: Arc::new(AtomicBool::new(false)),
            begun: Begun::default(),
        }
    }

    pub(crate) fn begun(&self) -> &Begun {
        &self.begun
    }

    pub(crate) fn take(&self) -> CaResult<Subid> {
        if self.ended.load(Ordering::SeqCst) {
            return Err(CaError::Shutdown);
        }
        Ok(Subid {
            id: self.ids.allocate(),
            of: self.ids.clone(),
        })
    }

    /// No subscription begins once its client ends, also before the
    /// coordinator has read that it does.
    pub(crate) fn end(&self) {
        self.ended.store(true, Ordering::SeqCst);
    }

    #[cfg(test)]
    pub(crate) fn live_len(&self) -> usize {
        self.ids.live_len()
    }
}

/// A subscription's id, no other's until this is dropped.
pub(crate) struct Subid {
    id: u32,
    of: IdAllocator,
}

impl Subid {
    pub(crate) fn get(&self) -> u32 {
        self.id
    }

    #[cfg(test)]
    pub(crate) fn for_test(id: u32) -> Self {
        Self {
            id,
            of: IdAllocator::new(),
        }
    }
}

impl Drop for Subid {
    fn drop(&mut self) {
        self.of.release(self.id);
    }
}

#[cfg(test)]
mod default_exception_tests {
    use super::*;

    fn render_default_exception(exc: &CaException, now: &str) -> Option<String> {
        super::render_default_exception(exc, now)
            .map(|b| String::from_utf8(b).expect("a UTF-8 block"))
    }

    fn put_failed() -> CaException {
        CaException {
            kind: CaExceptionKind::ServerError,
            message: b"TST:LO".to_vec(),
            server_addr: Some("127.0.0.1:5064".parse().unwrap()),
            pv_name: Some("TST:LO".into()),
            status: Some(crate::protocol::ECA_PUTFAIL),
            op: CaOp::Put,
            data_type: Some(0), // DBR_STRING
            count: Some(1),
            source: LIBCA_WRITE_EXCEPTION_SITE,
        }
    }

    /// Byte-for-byte the block the compiled C `caput` (EPICS 7.0.10.1-DEV)
    /// wrote to stderr for `caput TST:LO abc` against a live softIoc, with the
    /// clock pinned.
    #[test]
    fn a_rejected_write_renders_c_s_block() {
        let got = render_default_exception(&put_failed(), "Mon Jul 13 2026 09:25:31.803490065")
            .expect("C prints a block for a channel write exception");
        assert_eq!(
            got,
            concat!(
                "CA.Client.Exception...............................................\n",
                "    Warning: \"Channel write request failed\"\n",
                "    Context: \"op=1, channel=TST:LO, type=DBR_STRING, count=1, ctx=\"TST:LO\"\"\n",
                "    Source File: ../oldChannelNotify.cpp line 159\n",
                "    Current Time: Mon Jul 13 2026 09:25:31.803490065\n",
                "..................................................................\n",
            )
        );
    }

    /// libca prints `channel=%s` from the channel's name bytes.
    #[test]
    fn a_non_utf8_channel_name_is_printed_as_its_bytes() {
        let mut exc = put_failed();
        exc.pv_name = Some(PvString::from(b"TST:\xff".as_slice()));
        let got = super::render_default_exception(&exc, "T").expect("a block");
        let needle = b"channel=TST:\xff, type=DBR_STRING";
        assert!(got.windows(needle.len()).any(|w| w == needle));
    }

    /// `Channel: "%.64s"` copies the name's bytes into the DBLCHNL context.
    #[test]
    fn a_multiply_defined_non_utf8_name_is_printed_as_its_bytes() {
        let exc = multiply_defined_pv_exception(
            PvString::from(b"TST:\xff".as_slice()),
            "127.0.0.1:15064".parse().unwrap(),
            "127.0.0.1:15065".parse().unwrap(),
        );
        assert!(exc.message.starts_with(b"Channel: \"TST:\xff\", "));
    }

    /// The server's diagnostic is C's `pCtx`: `ctx=%.400s` and the
    /// channel-write `ctx="%s"` both print its bytes.
    #[epics_macros_rs::epics_test]
    async fn a_non_utf8_server_diagnostic_reaches_the_exception_as_its_bytes() {
        let got: Vec<Vec<u8>> = [
            crate::protocol::CA_PROTO_WRITE,
            crate::protocol::CA_PROTO_SEARCH,
        ]
        .into_iter()
        .map(|cmd| {
            server_exception(ServerErrorFrame {
                eca_status: crate::protocol::ECA_PUTFAIL,
                original_request: cmd,
                message: b"bad\xff".to_vec(),
                server_addr: "127.0.0.1:5064".parse().unwrap(),
                host: b"ioc.lab:5064".to_vec(),
                data_type: 0,
                count: 1,
            })
            .expect("raised")
            .message
        })
        .collect();
        assert_eq!(got[0], b"bad\xff");
        assert_eq!(got[1], b"host=ioc.lab:5064 ctx=bad\xff");
    }

    /// C cuts each context by bytes: `%.64s` for the DBLCHNL name and
    /// `%.400s` for the server's diagnostic.
    #[epics_macros_rs::epics_test]
    async fn contexts_are_cut_at_c_s_byte_widths() {
        let name = [b'n'; 70];
        let exc = multiply_defined_pv_exception(
            PvString::from(name.as_slice()),
            "127.0.0.1:15064".parse().unwrap(),
            "127.0.0.1:15065".parse().unwrap(),
        );
        let want = [b"Channel: \"".as_slice(), &name[..64], b"\", Connecting"].concat();
        assert!(exc.message.starts_with(&want));

        let diag: Vec<u8> = (0..450).map(|i| b'a' + (i % 26) as u8).collect();
        let exc = server_exception(ServerErrorFrame {
            eca_status: crate::protocol::ECA_PUTFAIL,
            original_request: crate::protocol::CA_PROTO_SEARCH,
            message: diag.clone(),
            server_addr: "127.0.0.1:5064".parse().unwrap(),
            host: b"ioc.lab:5064".to_vec(),
            data_type: 0,
            count: 1,
        })
        .expect("raised");
        assert!(
            exc.message
                .ends_with(&[b" ctx=".as_slice(), &diag[..400]].concat())
        );
    }

    /// R18-20: the ECA_UNRESPTMO block. `tcpiiu::unresponsiveCircuitNotify`
    /// (`tcpiiu.cpp:922-926`) passes `getHostName()` — the resolved peer name,
    /// nothing else — as the whole context, and reaches `vSignal` through
    /// `genLocalExcep`, which always carries `__FILE__`/`__LINE__`
    /// (`iocinf.h:67`), so the `Source File:` line is printed. Pre-fix the port
    /// invented its own sentence for the context ("circuit unresponsive:
    /// 127.0.0.1:15064 (matches libca ECA_UNRESPTMO)") and dropped the line.
    #[test]
    fn an_unresponsive_circuit_renders_c_s_eca_unresptmo_block() {
        let addr: SocketAddr = "127.0.0.1:15064".parse().unwrap();
        let exc = unresponsive_circuit_exception(addr, b"localhost:15064");
        let got = render_default_exception(&exc, "Mon Jul 13 2026 20:57:51.950625115")
            .expect("C prints a block when a circuit stops answering echoes");
        assert_eq!(
            got,
            concat!(
                "CA.Client.Exception...............................................\n",
                "    Warning: \"Virtual circuit unresponsive\"\n",
                "    Context: \"localhost:15064\"\n",
                "    Source File: ../tcpiiu.cpp line 925\n",
                "    Current Time: Mon Jul 13 2026 20:57:51.950625115\n",
                "..................................................................\n",
            )
        );
    }

    /// R18-20: the ECA_DBLCHNL block. The context is C's `epicsSnprintf` text
    /// (`cac.cpp:1316-1317`) — the port already matched that — but the raise is
    /// `exception(…, __FILE__, __LINE__)` at `cac.cpp:1323`, so the block has a
    /// `Source File:` line the port was dropping.
    #[test]
    fn a_multiply_defined_pv_renders_c_s_eca_dblchnl_block() {
        let exc = multiply_defined_pv_exception(
            "TST:AI".into(),
            "127.0.0.1:15064".parse().unwrap(),
            "127.0.0.1:15065".parse().unwrap(),
        );
        let got = render_default_exception(&exc, "T").expect("C prints a block");
        assert_eq!(
            got,
            concat!(
                "CA.Client.Exception...............................................\n",
                "    Warning: \"Identical process variable names on multiple servers\"\n",
                "    Context: \"Channel: \"TST:AI\", Connecting to: 127.0.0.1:15064, \
                 Ignored: 127.0.0.1:15065\"\n",
                "    Source File: ../cac.cpp line 1323\n",
                "    Current Time: T\n",
                "..................................................................\n",
            )
        );
    }

    /// R18-19: byte-for-byte the block compiled `camonitor` (7.0.10.1-DEV)
    /// wrote to stderr when its softIoc was killed under it. Pre-fix the
    /// circuit-gone path raised no exception at all, so this shape had no
    /// producer.
    #[test]
    fn a_dead_circuit_renders_c_s_eca_disconn_block() {
        let addr: SocketAddr = "127.0.0.1:15064".parse().unwrap();
        let exc = circuit_disconnect_exception(addr, b"localhost:15064");
        let got = render_default_exception(&exc, "Mon Jul 13 2026 20:57:51.950625115")
            .expect("C prints a block when a circuit with channels dies");
        assert_eq!(
            got,
            concat!(
                "CA.Client.Exception...............................................\n",
                "    Warning: \"Virtual circuit disconnect\"\n",
                "    Context: \"localhost:15064\"\n",
                "    Source File: ../cac.cpp line 1240\n",
                "    Current Time: Mon Jul 13 2026 20:57:51.950625115\n",
                "..................................................................\n",
            )
        );
    }

    /// The severity word comes from the status, not from the kind
    /// (`ca_client_context.cpp:365-375`).
    #[test]
    fn the_severity_word_tracks_the_eca_status() {
        let mut exc = put_failed();
        exc.status = Some(crate::protocol::ECA_BADTYPE); // CA_K_ERROR
        let block = render_default_exception(&exc, "T").unwrap();
        assert!(
            block.contains("    Error: \"The data type specified is invalid\"\n"),
            "{block}"
        );
    }

    /// A non-channel exception takes libca's plain overload: the ctx text is
    /// printed as-is and there is NO `Source File:` line
    /// (`cac::defaultExcep` passes a null file).
    #[test]
    fn a_non_channel_exception_prints_the_bare_context() {
        let exc = CaException {
            kind: CaExceptionKind::ServerError,
            message: b"host=127.0.0.1:5064 ctx=whatever".to_vec(),
            server_addr: Some("127.0.0.1:5064".parse().unwrap()),
            pv_name: None,
            status: Some(crate::protocol::ECA_BADMASK),
            op: CaOp::Other,
            data_type: None,
            count: None,
            source: ExceptionSite::NullFile,
        };
        let block = render_default_exception(&exc, "T").unwrap();
        assert!(
            block.contains("    Context: \"host=127.0.0.1:5064 ctx=whatever\"\n"),
            "{block}"
        );
        assert!(!block.contains("Source File"), "{block}");
    }

    /// A server-initiated disconnect is a port-only notification: libca
    /// delivers it through the connection callback and prints nothing.
    #[test]
    fn a_server_disconnect_prints_nothing() {
        let exc = CaException {
            kind: CaExceptionKind::ServerDisconnect,
            message: b"server-initiated channel close".to_vec(),
            server_addr: None,
            pv_name: Some("TST:LO".into()),
            status: None,
            op: CaOp::Other,
            data_type: None,
            count: None,
            source: ExceptionSite::NullFile,
        };
        assert!(render_default_exception(&exc, "T").is_none());
    }
}

#[cfg(test)]
mod send_backlog_tests {
    //! The send-backlog wait by its boundaries: the queued bytes against
    //! `SEND_BACKLOG_WAIT_ABOVE` and `SEND_BACKLOG_RESUME_AT`, the circuit lost
    //! under a waiting request, and a request from user code.
    use super::*;
    use std::pin::{Pin, pin};
    use std::task::{Context, Poll, Waker};

    fn queued(bytes: usize) -> (Arc<CircuitIo>, mpsc::UnboundedReceiver<Vec<u8>>) {
        let io = CircuitIo::new();
        let (tx, rx) = mpsc::unbounded_channel();
        DirectServerWriter::new(tx, io.clone())
            .send_frame(vec![0; bytes])
            .unwrap();
        (io, rx)
    }

    fn poll<T>(wait: Pin<&mut impl Future<Output = T>>) -> Poll<T> {
        wait.poll(&mut Context::from_waker(Waker::noop()))
    }

    #[test]
    fn a_request_waits_only_past_the_bound_and_until_drained() {
        let (io, _frames) = queued(SEND_BACKLOG_WAIT_ABOVE);
        assert!(matches!(
            poll(pin!(io.send_backlog_drained())),
            Poll::Ready(Ok(()))
        ));

        let (io, _frames) = queued(SEND_BACKLOG_WAIT_ABOVE + 1);
        let mut wait = pin!(io.send_backlog_drained());
        assert!(poll(wait.as_mut()).is_pending());
        io.sent(SEND_BACKLOG_WAIT_ABOVE - SEND_BACKLOG_RESUME_AT);
        assert!(poll(wait.as_mut()).is_pending());
        io.sent(1);
        assert!(matches!(poll(wait.as_mut()), Poll::Ready(Ok(()))));
    }

    #[test]
    fn a_waiting_request_fails_once_the_circuit_is_lost() {
        let losses: [fn(&CircuitIo); 2] = [
            |io| io.set_unresponsive(true),
            |io| io.close(FencePoint::none()),
        ];
        for lose in losses {
            let (io, _frames) = queued(SEND_BACKLOG_WAIT_ABOVE + 1);
            let mut wait = pin!(io.send_backlog_drained());
            assert!(poll(wait.as_mut()).is_pending());
            lose(&io);
            assert!(matches!(
                poll(wait.as_mut()),
                Poll::Ready(Err(Refused::Gone))
            ));
        }
    }

    #[test]
    fn a_lost_circuit_takes_no_request_even_with_room() {
        let losses: [fn(&CircuitIo); 2] = [
            |io| io.set_unresponsive(true),
            |io| io.close(FencePoint::none()),
        ];
        for lose in losses {
            let (io, _frames) = queued(0);
            lose(&io);
            assert!(matches!(
                poll(pin!(io.admit_and_queue(|_| ()))),
                Poll::Ready(Err(Refused::Gone))
            ));
            let blocking = io.admit_and_queue_blocking(|_| ());
            assert!(matches!(blocking, Err(Refused::Gone)));
        }
    }

    #[test]
    fn a_request_from_user_code_does_not_wait() {
        let (io, _frames) = queued(SEND_BACKLOG_WAIT_ABOVE + 1);
        let (tx, rx) = std::sync::mpsc::channel();
        crate::client::callbacks::CallbackLane::inline().run(move || {
            let _ = tx.send(poll(pin!(io.send_backlog_drained())));
        });
        assert!(matches!(rx.recv().unwrap(), Poll::Ready(Ok(()))));
    }

    /// `frames` queued on one circuit, which nothing drains.
    fn queued_frames(frames: &[usize]) -> (Arc<CircuitIo>, mpsc::UnboundedReceiver<Vec<u8>>) {
        let io = CircuitIo::new();
        let (tx, rx) = mpsc::unbounded_channel();
        let writer = DirectServerWriter::new(tx, io.clone());
        for &frame in frames {
            writer.send_frame(vec![0; frame]).unwrap();
        }
        (io, rx)
    }

    /// An 8-byte request from a client callback on `io`, and a subscription's
    /// wait there; then the bytes queued.
    fn from_a_callback(
        io: Arc<CircuitIo>,
    ) -> (
        Poll<Result<CaResult<()>, Refused>>,
        Poll<Result<(), Refused>>,
        usize,
    ) {
        let (tx, _rx) = mpsc::unbounded_channel();
        let writer = DirectServerWriter::new(tx, io.clone());
        let (got_tx, got_rx) = std::sync::mpsc::channel();
        crate::client::callbacks::CallbackLane::inline().run(move || {
            let request = poll(pin!(io.admit_and_queue(|_| writer.send_frame(vec![0; 8]))));
            let subscription = poll(pin!(io.send_backlog_drained()));
            let _ = got_tx.send((request, subscription, io.queued_bytes()));
        });
        got_rx.recv().unwrap()
    }

    /// Frames, none larger than a new circuit's largest, filling its cap.
    fn at_cap() -> Vec<usize> {
        let io = CircuitIo::new();
        let (frame, cap) = (io.send.floor, io.send.cap());
        let mut frames = vec![frame; cap / frame];
        frames.extend((cap % frame != 0).then_some(cap % frame));
        frames
    }

    /// A request that cannot wait is refused only once the queue before it
    /// is past the cap, which no frame reaches alone however large; a
    /// subscription's wait is never refused.
    #[test]
    fn a_request_that_cannot_wait_is_refused_only_past_the_cap() {
        let huge = 4 * CircuitIo::new().send.cap();
        let past_huge = 2 * SEND_BACKLOG_WAIT_ABOVE + 1;
        for (frames, refused) in [
            (vec![SEND_BACKLOG_WAIT_ABOVE + 1], false),
            (at_cap(), false),
            ([at_cap(), vec![1]].concat(), true),
            (vec![huge], false),
            (vec![huge, huge, past_huge - 1], false),
            (vec![huge, huge, past_huge], true),
        ] {
            let (io, _frames) = queued_frames(&frames);
            let before = io.queued_bytes();
            let (request, subscription, after) = from_a_callback(io);
            assert!(matches!(subscription, Poll::Ready(Ok(()))), "{before}");
            if refused {
                assert!(
                    matches!(request, Poll::Ready(Err(Refused::Full))),
                    "{before}: {request:?}"
                );
                assert_eq!(after, before, "a refused request queues nothing");
            } else {
                assert!(
                    matches!(request, Poll::Ready(Ok(Ok(())))),
                    "{before}: {request:?}"
                );
                assert_eq!(after, before + 8);
            }
        }
    }

    /// The cap allows for the largest frame still queued: a long frame
    /// raises it only until written, and of two equal ones the one left
    /// keeps it raised. A frame the closed writer refused raises nothing.
    #[test]
    fn the_cap_follows_the_largest_frame_still_queued() {
        let huge = 4 * CircuitIo::new().send.cap();
        let past_cap = [at_cap(), vec![1]].concat();
        for (long, refused_as_written) in [
            (vec![huge], vec![false, true]),
            (vec![huge, huge], vec![true, false, true]),
        ] {
            let (io, _frames) = queued_frames(&[long.clone(), past_cap.clone()].concat());
            for (written, refused) in refused_as_written.into_iter().enumerate() {
                if written > 0 {
                    io.wrote(&[huge]);
                }
                let (request, _, _) = from_a_callback(io.clone());
                assert_eq!(
                    matches!(request, Poll::Ready(Err(Refused::Full))),
                    refused,
                    "{written} of {} written: {request:?}",
                    long.len()
                );
            }
        }

        let io = CircuitIo::new();
        let (tx, rx) = mpsc::unbounded_channel();
        drop(rx);
        let writer = DirectServerWriter::new(tx, io.clone());
        assert!(writer.send_frame(vec![0; huge]).is_err());
        assert_eq!(io.send.cap(), CircuitIo::new().send.cap());
    }

    /// A request that cannot wait on a circuit that is lost or unresponsive
    /// is refused as one, however much it holds queued.
    #[test]
    fn a_request_that_cannot_wait_on_a_lost_circuit_is_refused_as_gone() {
        let losses: [fn(&CircuitIo); 2] = [
            |io| io.set_unresponsive(true),
            |io| io.close(FencePoint::none()),
        ];
        for lose in losses {
            let (io, _frames) = queued_frames(&[at_cap(), vec![1]].concat());
            lose(&io);
            let (request, _, _) = from_a_callback(io);
            assert!(
                matches!(request, Poll::Ready(Err(Refused::Gone))),
                "{request:?}"
            );
        }
    }

    /// A current-thread runtime cannot hand its tasks over, so a request
    /// that cannot await is queued at once there rather than park the drain.
    #[cfg(tokio_backend)]
    #[test]
    fn a_current_thread_runtime_sends_at_once() {
        let (io, _frames) = queued(SEND_BACKLOG_WAIT_ABOVE + 1);
        let (tx, got) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let rt = tokio::runtime::Builder::new_current_thread()
                .build()
                .unwrap();
            let _ = tx.send(rt.block_on(async { io.admit_and_queue_blocking(|_| ()) }));
        });
        let got = got
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("never waits");
        assert!(matches!(got, Ok(())), "{got:?}");
    }

    /// Waiters woken together leave the wait one at a time, each on the
    /// queue the one before it left (`tcpiiu.cpp:1703-1705`, `:1757-1766`).
    #[test]
    fn waiters_woken_together_are_admitted_one_at_a_time() {
        let (io, _frames) = queued(SEND_BACKLOG_WAIT_ABOVE + 1);
        let (tx, _rx) = mpsc::unbounded_channel();
        let writer = DirectServerWriter::new(tx, io.clone());
        // Each frame takes the queue one byte past where a waiter resumes.
        let frame = vec![0; SEND_BACKLOG_RESUME_AT + 1];
        let request = || io.admit_and_queue(|line| line.send(&writer, 1, frame.clone()));
        let (mut first, mut second) = (pin!(request()), pin!(request()));
        assert!(poll(first.as_mut()).is_pending());
        assert!(poll(second.as_mut()).is_pending());
        io.sent(SEND_BACKLOG_WAIT_ABOVE + 1);
        assert!(matches!(poll(first.as_mut()), Poll::Ready(Ok(Ok(())))));
        assert!(
            poll(second.as_mut()).is_pending(),
            "admitted on the queue before the first's frame"
        );
        io.sent(SEND_BACKLOG_RESUME_AT);
        assert!(matches!(poll(second.as_mut()), Poll::Ready(Ok(Ok(())))));
    }

    #[derive(Default)]
    struct Woken(AtomicBool);

    impl std::task::Wake for Woken {
        fn wake(self: Arc<Self>) {
            self.0.store(true, Ordering::SeqCst);
        }
    }

    type Request<'a> = Pin<Box<dyn Future<Output = Result<(), Refused>> + 'a>>;

    /// Requests, by the order made, each polled once as it is made and then
    /// only when woken, the latest first; and how each was answered.
    #[derive(Default)]
    struct Requests<'a> {
        made: Vec<Option<(Request<'a>, Arc<Woken>)>>,
        answers: Vec<(usize, Result<(), Refused>)>,
    }

    impl<'a> Requests<'a> {
        fn make(&mut self, request: impl Future<Output = Result<(), Refused>> + 'a) {
            let woken = Arc::new(Woken(AtomicBool::new(true)));
            self.made.push(Some((Box::pin(request), woken)));
            self.poll_if_woken(self.made.len() - 1);
        }

        fn poll_if_woken(&mut self, n: usize) -> bool {
            let Some((request, woken)) = &mut self.made[n] else {
                return false;
            };
            if !woken.0.swap(false, Ordering::SeqCst) {
                return false;
            }
            let waker = woken.clone().into();
            if let Poll::Ready(got) = request.as_mut().poll(&mut Context::from_waker(&waker)) {
                self.answers.push((n, got));
                self.made[n] = None;
            }
            true
        }

        /// The requests admitted so far, once none is woken any more.
        fn admitted(&mut self) -> Vec<usize> {
            while (0..self.made.len()).rev().any(|n| self.poll_if_woken(n)) {}
            self.answers.sort_by_key(|(n, _)| *n);
            let admitted = self.answers.iter().filter(|(_, got)| got.is_ok());
            admitted.map(|(n, _)| *n).collect()
        }
    }

    /// Past the bound by one byte, so `io.sent(1)` takes it to the bound.
    const PAST: usize = SEND_BACKLOG_WAIT_ABOVE + 1;

    /// A circuit with `PAST` queued, whose requests each queue a frame of
    /// their number.
    struct Congested {
        io: Arc<CircuitIo>,
        writer: DirectServerWriter,
        frames: parking_lot::Mutex<mpsc::UnboundedReceiver<Vec<u8>>>,
    }

    impl Congested {
        fn new() -> Self {
            let io = CircuitIo::new();
            let (tx, frames) = mpsc::unbounded_channel();
            let writer = DirectServerWriter::new(tx, io.clone());
            writer.send_frame(vec![0; PAST]).unwrap();
            let frames = parking_lot::Mutex::new(frames);
            Self { io, writer, frames }
        }

        fn request(&self, n: u8) -> impl Future<Output = Result<(), Refused>> + use<> {
            self.request_of(1, n)
        }

        fn request_of(&self, cid: u32, n: u8) -> impl Future<Output = Result<(), Refused>> + use<> {
            let (io, writer) = (self.io.clone(), self.writer.clone());
            async move {
                let queued = io.admit_and_queue(|line| line.send(&writer, cid, vec![n]));
                queued.await.map(|sent| sent.expect("queued"))
            }
        }

        /// The requests queued since the last call, by their numbers.
        fn sent(&self) -> Vec<u8> {
            let mut queue = self.frames.lock();
            let frames = std::iter::from_fn(|| queue.try_recv().ok());
            frames.filter(|f| f.len() == 1).map(|f| f[0]).collect()
        }
    }

    /// One request waits; the queue is under the bound again when the next
    /// is made, not yet drained or drained.
    #[test]
    fn a_new_request_goes_behind_one_that_waits() {
        for sent in [1, PAST] {
            let circuit = Congested::new();
            let mut requests = Requests::default();
            requests.make(circuit.request(0));
            circuit.io.sent(sent);
            requests.make(circuit.request(1));
            if sent == 1 {
                assert!(circuit.sent().is_empty(), "overtook");
            }
            circuit.io.sent(PAST - sent);
            assert_eq!(circuit.sent(), [0, 1], "{sent}");
            assert_eq!(requests.admitted().len(), 2, "{sent}");
        }
    }

    /// A waiting request that is dropped is not sent, and holds up none
    /// behind it.
    #[test]
    fn a_dropped_request_leaves_the_line() {
        for (dropped, left) in [(0, [1, 2]), (1, [0, 2]), (2, [0, 1])] {
            let circuit = Congested::new();
            let mut requests = Requests::default();
            for n in 0..3 {
                requests.make(circuit.request(n));
            }
            requests.made[dropped] = None;
            circuit.io.sent(PAST);
            assert_eq!(circuit.sent(), left, "{dropped}");
            assert_eq!(requests.admitted().len(), 2, "{dropped}");
            assert_eq!((circuit.io.waiting(), circuit.io.queued_bytes()), (0, 2));
        }
    }

    /// The drain sends a request whose caller does not poll it again, and
    /// those behind it: the caller may be waiting for one of them itself.
    #[test]
    fn a_request_not_polled_again_holds_up_none_behind_it() {
        let circuit = Congested::new();
        let mut kept = pin!(circuit.request(0));
        assert!(poll(kept.as_mut()).is_pending());
        let mut requests = Requests::default();
        requests.make(circuit.io.send_backlog_drained());
        requests.make(circuit.request(1));
        let drain = std::thread::spawn({
            let io = circuit.io.clone();
            move || {
                while io.waiting() < 4 {
                    std::thread::yield_now();
                }
                io.sent(PAST);
            }
        });
        let blocks = |line: &Admission<'_>| line.send(&circuit.writer, 1, vec![2]);
        let got = circuit.io.admit_and_queue_blocking(blocks);
        assert!(matches!(got, Ok(Ok(()))), "{got:?}");
        drain.join().unwrap();
        assert_eq!(circuit.sent(), [0, 1, 2]);
        assert_eq!(requests.admitted().len(), 2);
        assert!(matches!(poll(kept), Poll::Ready(Ok(()))));
    }

    /// Each request finds the circuit lost, also behind one not polled again,
    /// and none is sent.
    #[test]
    fn a_lost_circuit_refuses_all_that_wait() {
        let losses: [fn(&CircuitIo); 3] = [
            |io| io.set_unresponsive(true),
            |io| io.close(FencePoint::none()),
            |io| io.send.finish(),
        ];
        for lose in losses {
            let circuit = Congested::new();
            let mut kept = pin!(circuit.request(0));
            assert!(poll(kept.as_mut()).is_pending());
            let mut requests = Requests::default();
            requests.make(circuit.request(1));
            requests.make(circuit.io.send_backlog_drained());
            lose(&circuit.io);
            assert!(requests.admitted().is_empty());
            let refused = |(_, got): &_| matches!(got, Err(Refused::Gone));
            assert_eq!(requests.answers.len(), 2);
            assert!(requests.answers.iter().all(refused));
            assert!(matches!(poll(kept), Poll::Ready(Err(Refused::Gone))));
            circuit.io.sent(PAST);
            assert_eq!((circuit.sent(), circuit.io.waiting()), (vec![], 0));
        }
    }

    /// A request the lost circuit refused is unsent already while its caller
    /// is not told yet, here as the one before it is dropped.
    #[test]
    fn a_refused_request_is_unsent_before_its_caller_is_told() {
        struct Leaves(Arc<parking_lot::Mutex<Option<LinePlace>>>);
        impl Drop for Leaves {
            fn drop(&mut self) {
                let mut place = self.0.lock().take().expect("in the line");
                assert!(place.leave(|| ()).is_some());
            }
        }
        let circuit = Congested::new();
        let behind = Arc::default();
        let first = {
            let leaves = Leaves(Arc::clone(&behind));
            let mut gate = circuit.io.send.admission.lock();
            let late = super::Request::Late(Box::new(move |_| drop(leaves)));
            let first = gate.line.join(&circuit.io, late);
            let made = super::Request::Made(Vec::new());
            *behind.lock() = Some(gate.line.join(&circuit.io, made));
            first
        };
        circuit.io.set_unresponsive(true);
        assert!(behind.lock().is_none());
        drop(first);
    }

    /// The requests of a channel that leaves the circuit go with it, its part
    /// of a request of several channels too; the queued bytes it held back may
    /// have been all that kept the others waiting.
    #[test]
    fn a_channel_that_leaves_takes_its_requests_out_of_the_line() {
        let gone = HashSet::from([1]);
        let circuit = Congested::new();
        let mut requests = Requests::default();
        requests.make(circuit.request_of(1, 0));
        requests.make(circuit.request_of(2, 1));
        requests.make(async {
            let writer = &circuit.writer;
            let both = |line: &Admission<'_>| {
                (
                    line.send(writer, 1, vec![2]).unwrap(),
                    line.send(writer, 2, vec![3]).unwrap(),
                )
            };
            circuit.io.admit_and_queue(both).await.map(drop)
        });
        circuit.io.end_io_of(&gone, FencePoint::none());
        circuit.io.sent(PAST);
        assert_eq!(requests.admitted(), [1, 2]);
        assert!(matches!(
            requests.answers[..],
            [(0, Err(Refused::Gone)), ..]
        ));
        drop(requests);
        assert_eq!(circuit.sent(), [1, 3]);

        let hold = |line: &Admission<'_>| {
            let place = line.hold(&circuit.writer, 1, vec![4]).unwrap();
            line.send(&circuit.writer, 1, vec![0; PAST]).unwrap();
            place
        };
        let Poll::Ready(Ok(_place)) = poll(pin!(circuit.io.admit_and_queue(hold))) else {
            panic!("the queue is empty");
        };
        let mut behind = pin!(circuit.request_of(2, 5));
        assert!(poll(behind.as_mut()).is_pending());
        circuit.io.end_io_of(&gone, FencePoint::none());
        assert!(matches!(poll(behind), Poll::Ready(Ok(()))));
        assert_eq!(circuit.sent(), [4, 5]);
    }

    /// A place taken in the line holds back its channel's requests from its
    /// turn on, and one given up before is not sent.
    #[test]
    fn a_place_taken_in_the_line_holds_back_its_channel_from_its_turn_on() {
        for given_up in [false, true] {
            let circuit = Congested::new();
            let hold = |line: &Admission<'_>| line.hold(&circuit.writer, 1, vec![0]).unwrap();
            let mut line = None;
            let Ok(mut held) = circuit.io.take(&mut line, hold) else {
                panic!("the circuit is up");
            };
            let mut queued = pin!(LinePlace::queued(line));
            assert!(poll(queued.as_mut()).is_pending());
            let mut requests = Requests::default();
            requests.make(circuit.request_of(1, 1));
            requests.make(circuit.request_of(2, 2));
            assert!(poll(pin!(held.read_queued())).is_pending());
            if given_up {
                drop(held);
                circuit.io.sent(PAST);
                assert!(matches!(poll(queued), Poll::Ready(Err(Refused::Gone))));
                assert_eq!(circuit.sent(), [1, 2]);
                continue;
            }
            circuit.io.sent(PAST);
            assert!(matches!(poll(queued), Poll::Ready(Ok(()))));
            assert_eq!(circuit.sent(), [0, 2]);
            held.fill(vec![3]).unwrap();
            assert_eq!(circuit.sent(), [3, 1]);
        }
    }

    /// One drain, and nothing sent after it, admits all that wait.
    #[test]
    fn one_drain_sends_every_request_in_turn() {
        let circuit = Congested::new();
        let mut requests = Requests::default();
        for n in 0..5 {
            requests.make(circuit.request(n));
        }
        circuit.io.sent(PAST);
        assert_eq!(circuit.sent(), [0, 1, 2, 3, 4]);
        assert_eq!(requests.admitted(), [0, 1, 2, 3, 4]);
        assert_eq!(circuit.io.queued_bytes(), 5);
    }

    /// A request from a client callback waits for none, as on libca's
    /// callback thread, and those that wait keep their places.
    #[test]
    fn a_request_from_a_callback_passes_those_that_wait() {
        let circuit = Congested::new();
        let mut requests = Requests::default();
        requests.make(circuit.request(0));
        requests.make(circuit.request(1));
        let (request, subscription, _) = from_a_callback(circuit.io.clone());
        assert!(matches!(request, Poll::Ready(Ok(Ok(())))), "{request:?}");
        assert!(matches!(subscription, Poll::Ready(Ok(()))));
        assert!(circuit.sent().is_empty());
        circuit.io.sent(circuit.io.queued_bytes());
        assert_eq!(circuit.sent(), [0, 1]);
        assert_eq!(requests.admitted(), [0, 1]);
    }

    /// Threads that block and threads that drive a future, in one line.
    #[test]
    fn requests_that_block_and_that_await_go_in_the_order_made() {
        let circuit = Congested::new();
        std::thread::scope(|s| {
            for n in 0..6 {
                let circuit = &circuit;
                let (io, writer, request) = (&circuit.io, &circuit.writer, circuit.request(n));
                s.spawn(move || {
                    let got = if n % 2 == 0 {
                        let enqueue = |line: &Admission<'_>| line.send(writer, 1, vec![n]);
                        io.admit_and_queue_blocking(enqueue).map(Result::unwrap)
                    } else {
                        epics_base_rs::runtime::task::block_on_sync(request)
                            .expect("a plain thread")
                    };
                    assert!(matches!(got, Ok(())), "{got:?}");
                });
                while io.waiting() <= n.into() {
                    std::thread::yield_now();
                }
            }
            circuit.io.sent(PAST);
        });
        assert_eq!(circuit.sent(), [0, 1, 2, 3, 4, 5]);
    }

    /// A request decides on the queue only after the one admitted before it
    /// has queued: C admits and queues under one mutex (`tcpiiu.cpp:1710-1744`).
    #[test]
    fn a_request_is_admitted_only_after_the_one_before_it_queued() {
        let (io, _frames) = queued(0);
        let (tx, _rx) = mpsc::unbounded_channel();
        let writer = DirectServerWriter::new(tx, io.clone());
        let (inside_tx, inside_rx) = std::sync::mpsc::channel();
        let (release_tx, release_rx) = std::sync::mpsc::channel::<()>();
        let first = std::thread::spawn({
            let (io, writer) = (io.clone(), writer.clone());
            move || {
                io.admit_and_queue_blocking(|_| {
                    inside_tx.send(()).unwrap();
                    release_rx.recv().unwrap();
                    writer.send_frame(vec![0; SEND_BACKLOG_WAIT_ABOVE + 1])
                })
            }
        });
        inside_rx.recv().unwrap();
        let decided = Arc::new(AtomicBool::new(false));
        let second = std::thread::spawn({
            let (io, writer, decided) = (io.clone(), writer.clone(), decided.clone());
            move || {
                let mut wait = pin!(io.admit_and_queue(|line| {
                    decided.store(true, Ordering::SeqCst);
                    line.send(&writer, 1, vec![0; 8])
                }));
                poll(wait.as_mut())
            }
        });
        // absence-window: a request waiting on another's admission marks no
        // point it has reached, so the second is given time to decide on the
        // first's reading, which only the admission held across `enqueue`
        // denies it.
        std::thread::sleep(std::time::Duration::from_millis(50));
        assert!(
            !decided.load(Ordering::SeqCst),
            "admitted on the first's reading"
        );
        release_tx.send(()).unwrap();
        assert!(matches!(first.join().unwrap(), Ok(Ok(()))));
        assert!(
            second.join().unwrap().is_pending(),
            "the second waits on the first's frame"
        );
    }

    #[test]
    fn a_frame_no_writer_takes_is_not_counted() {
        let io = CircuitIo::new();
        let (tx, rx) = mpsc::unbounded_channel();
        drop(rx);
        let sent = DirectServerWriter::new(tx, io.clone()).send_frame(vec![0; 64]);
        assert!(matches!(sent, Err(CaError::Disconnected)));
        assert_eq!(io.queued_bytes(), 0);
    }
}

#[cfg(test)]
mod id_alloc_tests {
    use super::*;

    #[test]
    fn ioid_alloc_is_monotonic_and_distinct() {
        let f = InFlightOps::new();
        let circuit = CircuitIo::new();
        let a = circuit.register_sub_update(&f, 1, 1).unwrap();
        let b = circuit.register_sub_update(&f, 1, 2).unwrap();
        assert_ne!(a, b);
        assert_ne!(a, 0);
        assert_ne!(b, 0);
    }

    #[test]
    fn ioid_alloc_skips_live_id_on_wrap() {
        let f = InFlightOps::new();
        let circuit = CircuitIo::new();
        // Park a live read waiter at ioid 1.
        circuit.insert_read(
            1,
            ReadWaiter::Warm {
                cid: 1,
                mode: ReadReplyMode::Plain,
                reply_tx: None,
            },
        );
        // Force the counter to wrap back onto the live id.
        f.seed_next_ioid(1);
        let id = circuit.register_sub_update(&f, 1, 1).unwrap();
        assert_ne!(
            id, 1,
            "must not reissue an ioid whose read is still in flight"
        );
        assert_eq!(circuit.pending_reads(), vec![1]);
    }

    #[test]
    fn ioid_alloc_skips_live_write_on_wrap() {
        let f = InFlightOps::new();
        let circuit = CircuitIo::new();
        let (tx, _rx) = oneshot::channel();
        circuit.insert_write(2, 7, tx);
        f.seed_next_ioid(2);
        let (tx, _rx) = oneshot::channel();
        let id = circuit.register_write(&f, 7, &mut Some(tx.into())).unwrap();
        assert_ne!(
            id, 2,
            "must not reissue an ioid whose write is still in flight"
        );
    }

    #[test]
    fn id_allocator_reserves_distinct_and_releases() {
        let a = IdAllocator::new();
        let c1 = a.allocate();
        let c2 = a.allocate();
        assert_ne!(c1, c2);
        assert_ne!(c1, 0);
        assert_eq!(a.live_len(), 2);
        a.release(c1);
        assert_eq!(a.live_len(), 1);
        // Idempotent: releasing an absent cid is a no-op.
        a.release(c1);
        assert_eq!(a.live_len(), 1);
    }

    #[test]
    fn id_allocator_skips_live_id_on_wrap() {
        let a = IdAllocator::new();
        let live = a.allocate();
        // Force the counter to wrap back onto the still-live cid.
        a.seed_next(live);
        let again = a.allocate();
        assert_ne!(
            again, live,
            "must not reissue a cid whose channel is still live"
        );
        assert_eq!(a.live_len(), 2);
    }

    #[test]
    fn id_allocator_reuses_released_id_only_after_release() {
        let a = IdAllocator::new();
        let c1 = a.allocate();
        a.release(c1);
        // After release the id is free; a wrap onto it may reuse it.
        a.seed_next(c1);
        let c2 = a.allocate();
        assert_eq!(c2, c1, "a released cid is reusable on wrap");
    }
}

// --- Search Engine messages ---

/// Why a search is being initiated — decides where the search engine puts it.
///
/// `Initial`, `Link` and `Reconnect` searches start on the engine's
/// early rungs (libca's round-trip-scaled timers below the ring's tick) and
/// join its pvxs-style 30-bucket ring only if those go unanswered; a
/// `Refused` or `Undialable` one waits for the disconnect governor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SearchReason {
    /// Fresh channel creation.
    Initial,
    /// Fresh channel of a database link. Links are created in numbers, so it
    /// waits for the rung's expiry, as every channel of C does, and the
    /// datagrams go out full.
    Link,
    /// Re-search after TCP disconnect / server disconnect.
    Reconnect,
    /// The server refused the channel it announced; it would refuse again.
    Refused,
    /// The server answered but this process could not dial it; a dial at once
    /// would fail the same way ([`Resume::Govern`]).
    Undialable,
}

pub(crate) enum SearchRequest {
    /// Schedule a PV for searching.
    Schedule {
        cid: u32,
        pv_name: PvString,
        reason: SearchReason,
    },
    /// Cancel searching for a PV (channel dropped or connected).
    Cancel { cid: u32 },
    /// The server of these channels answers: those not under way are asked
    /// from the first rung on.
    Seek(super::link_sets::Ask),
    /// A beacon anomaly, C `udpiiu::beaconAnomalyNotify`: one event for the
    /// whole engine (`SearchEngineState::beacon_anomaly`).
    #[cfg(ca_beacon_monitor)]
    BeaconAnomaly,
    /// A channel connected to `server_addr`: its search ends and the server
    /// leaves the penalty box.
    Connected { cid: u32, server_addr: SocketAddr },
    /// A dial to `server_addr` failed: one failure, however many channels
    /// waited on it.
    DialFailed { server_addr: SocketAddr },
    /// Append a unicast address to the search engine's working
    /// address list. Mirrors libca
    /// `addAddrToChannelAccessAddressList` (iocinf.cpp:45). The
    /// new entry is consulted on the next scheduled search round;
    /// already-pending searches do NOT auto-restart against the
    /// new address — they reach it at their natural retry. There is
    /// no way to force a round: [`super::CaClient`] exposes none, and
    /// neither does libca, whose `addAddrToChannelAccessAddressList`
    /// only fills a list and never touches a live `cac`.
    AddAddress(SocketAddr),
    /// What the startup scan of discovery backend `backend` found.
    #[cfg(all(feature = "client", tokio_backend))]
    Scanned {
        backend: usize,
        addrs: Vec<SocketAddr>,
    },
    /// A live update from discovery backend `backend`. Searches already
    /// scheduled run to their natural retry; only later rounds follow it.
    #[cfg(all(feature = "client", tokio_backend))]
    Discovery {
        backend: usize,
        event: crate::discovery::DiscoveryEvent,
    },
    /// Replace the entire working address list. Mirrors libca
    /// `configureChannelAccessAddressList` (iocinf.cpp:166). Use
    /// when the application has authoritative knowledge of the
    /// IOC topology and wants to override env-derived state at
    /// runtime.
    SetAddressList(Vec<SocketAddr>),
}

/// What a search reply sets up on its channel, as C
/// `nciu::searchReplySetUp` (`nciu.h:314-322`) does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ReplySetUp {
    /// The server minor the reply carried, which seeds only a circuit the
    /// find creates (`cac::findOrCreateVirtCircuit`, `cac.cpp:542-559`).
    pub(crate) minor: u16,
    /// The reply's `m_cid`, which a circuit below CA 4.4 claims by.
    pub(crate) sid: u32,
    /// The native type and count a reply below CA 4.2 carries, with which
    /// the channel connects on such a circuit; `0xffff` and 0 otherwise.
    pub(crate) type_code: u16,
    pub(crate) count: u32,
}

#[cfg(test)]
impl ReplySetUp {
    /// A current server's reply.
    pub(crate) const CURRENT: Self = Self {
        minor: crate::protocol::CA_MINOR_VERSION,
        sid: 0,
        type_code: u16::MAX,
        count: 0,
    };
}

pub(crate) enum SearchResponse {
    Found {
        cid: u32,
        server_addr: SocketAddr,
        set_up: ReplySetUp,
    },
    /// Nobody answered for an awaited channel ([`super::link_sets::Ask`]) on
    /// the first rungs. Its search goes on.
    Unanswered { cid: u32 },
    /// dispatched when a second SEARCH reply for the same cid
    /// names a different server (the libca
    /// `cac.cpp::msgForMultiplyDefinedPV` condition). The coordinator
    /// fans this out to the exception handler as `ECA_DBLCHNL`,
    /// matching libca's `pvMultiplyDefinedNotify` → `this->exception`
    /// path.
    MultiplyDefined {
        pv_name: PvString,
        prev_addr: SocketAddr,
        new_addr: SocketAddr,
        under_way: ReportUnderWay,
    },
}

/// The channels with a multiply-defined report on its way from the search
/// reply to its callback. libca raises the report in the thread that reads
/// the replies, so its callback holds the next one back; here the reader
/// goes on, and a server's replies would queue reports without end.
#[derive(Clone, Default)]
pub(crate) struct ReportsUnderWay(Arc<parking_lot::Mutex<HashSet<u32>>>);

impl ReportsUnderWay {
    /// Start the report of channel `cid`, unless it has one under way.
    pub(crate) fn start(&self, cid: u32) -> Option<ReportUnderWay> {
        self.0.lock().insert(cid).then(|| ReportUnderWay {
            cid,
            channels: self.clone(),
        })
    }
}

/// A channel's one report; dropped once its callback has run, or with the
/// queue it waited in.
pub(crate) struct ReportUnderWay {
    cid: u32,
    channels: ReportsUnderWay,
}

impl Drop for ReportUnderWay {
    fn drop(&mut self) {
        self.channels.0.lock().remove(&self.cid);
    }
}

// --- Transport Manager messages ---

pub(crate) enum TransportCommand {
    CreateChannel {
        cid: u32,
        pv_name: PvString,
        server_addr: SocketAddr,
        priority: u8,
        set_up: ReplySetUp,
    },
    /// The READ_NOTIFY a subscription re-issues under its own id when its
    /// circuit recovers. C `tcpiiu::subscriptionUpdateRequest`
    /// (`tcpiiu.cpp:1610-1641`) sends it without `nciu::read`'s gate.
    SubscriptionUpdate {
        sid: u32,
        data_type: u16,
        count: u32,
        ioid: u32,
        server_addr: SocketAddr,
        priority: u8,
        /// The circuit that assigned `sid`; the command goes out on no other.
        circuit: Arc<CircuitIo>,
    },
    Subscribe {
        sid: u32,
        data_type: u16,
        count: u32,
        subid: u32,
        mask: u16,
        server_addr: SocketAddr,
        priority: u8,
        /// The circuit that assigned `sid`; the command goes out on no other.
        circuit: Arc<CircuitIo>,
    },
    Unsubscribe {
        sid: u32,
        subid: u32,
        data_type: u16,
        /// Original requested element count from the EVENT_ADD that
        /// installed this subscription. C `libca/tcpiiu.cpp::
        /// subscriptionCancelRequest()` includes the subscription's
        /// stored count in the CANCEL request; we echo the same
        /// shape so strict CA dissectors / replay tooling see the
        /// libca-equivalent frame.
        count: u32,
        server_addr: SocketAddr,
        priority: u8,
        /// The circuit that assigned `sid`; the command goes out on no other.
        circuit: Arc<CircuitIo>,
    },
    ClearChannel {
        cid: u32,
        sid: u32,
        server_addr: SocketAddr,
        priority: u8,
        /// The circuit that assigned `sid`; the command goes out on no other.
        circuit: Arc<CircuitIo>,
    },
    /// Beacon arrival routed from the beacon monitor to the per-circuit
    /// receive watchdog. `anomaly = false` for healthy beacons (mirrors
    /// libca `tcpRecvWatchdog::beaconArrivalNotify` — pet the watchdog
    /// so a quiet circuit isn't probed unnecessarily). `anomaly = true`
    /// when the monitor classified the beacon as anomalous — a fresh
    /// sequence (`IdMismatch`) or an off-band period (libca
    /// `bhe.cpp:226-262`); the read loop only sets a
    /// flag (mirrors libca `beaconAnomalyNotify`) and lets the existing
    /// idle watchdog expire on its own schedule rather than firing an
    /// immediate echo probe — under load that immediate probe was the
    /// trigger for spurious 5-s echo timeouts and reconnect storms.
    ///
    /// a beacon is a per-server UDP signal, but the watchdog it
    /// pets lives on each circuit, so the notify fans out to every
    /// priority circuit for `server_addr` (see `process_command`).
    #[cfg(ca_beacon_monitor)]
    BeaconArrivalNotify {
        server_addr: SocketAddr,
        anomaly: bool,
    },
}

#[cfg(test)]
impl TransportEvent {
    /// Test-only: what the coordinator does once it has applied the event.
    pub(crate) fn apply(&mut self) {
        let applied = match self {
            Self::ServerException { applied, .. }
            | Self::ServerDisconnect { applied, .. }
            | Self::CircuitUnresponsive { applied, .. }
            | Self::CircuitResponsive { applied, .. } => applied,
            Self::AccessRightsChanged(update) => &mut update.applied,
            Self::ChannelCreated(created) => &mut created.applied,
            Self::ChannelRefused(refused) => &mut refused.applied,
            _ => return,
        };
        std::mem::replace(applied, applying().0).done();
    }
}

/// Held by an event its circuit's read loop reads on only once the
/// coordinator has applied it ([`Applying::wait`]): what the loop reads
/// after it is delivered after it.
pub(crate) struct Applied(oneshot::Sender<()>);

impl Applied {
    pub(crate) fn done(self) {
        let _ = self.0.send(());
    }
}

/// The read loop's end of an [`Applied`].
pub(crate) struct Applying(oneshot::Receiver<()>);

pub(crate) fn applying() -> (Applied, Applying) {
    let (tx, rx) = oneshot::channel();
    (Applied(tx), Applying(rx))
}

impl Applying {
    /// Resolved once the [`Applied`] is dropped, by the coordinator having
    /// applied its event or by the coordinator being gone.
    pub(crate) async fn wait(self) {
        let _ = self.0.await;
    }
}

/// Boxed in its event: a channel is created once, but every event
/// moves at the size of the largest variant.
pub(crate) struct ChannelCreated {
    pub(crate) cid: u32,
    /// `None` on a circuit below CA 4.4, whose reply names no sid: the
    /// channel keeps the one its search reply set up.
    pub(crate) sid: Option<u32>,
    pub(crate) native_type: DbFieldType,
    pub(crate) element_count: u32,
    pub(crate) access: AccessRights,
    pub(crate) server_addr: SocketAddr,
    /// priority of the circuit the CREATE_CH_RESP arrived
    /// on. Lets the coordinator clear a late response for an
    /// already-dropped cid on the right circuit.
    pub(crate) priority: u8,
    /// The circuit the channel is now installed on.
    pub(crate) writer: DirectServerWriter,
    /// Below CA 4.2, the claim the channel connects on, not sent yet.
    pub(crate) claim: Option<Vec<u8>>,
    pub(crate) applied: Applied,
}

/// Boxed in its event, as [`ChannelCreated`].
pub(crate) struct ChannelRefused {
    pub(crate) cid: u32,
    /// As [`ChannelCreated::sid`].
    pub(crate) sid: Option<u32>,
    pub(crate) data_type: u16,
    pub(crate) server_addr: SocketAddr,
    pub(crate) priority: u8,
    /// The circuit whose server allocated `sid`.
    pub(crate) circuit: Arc<CircuitIo>,
    pub(crate) applied: Applied,
}

/// Boxed in its event: inline, its `circuit` cost each monitor update
/// in the coordinator loop about 23 instructions of event re-packing.
pub(crate) struct AccessRightsUpdate {
    pub(crate) cid: u32,
    pub(crate) access: AccessRights,
    /// The circuit that read it, as for [`TransportEvent::ServerDisconnect`].
    pub(crate) circuit: Arc<CircuitIo>,
    pub(crate) applied: Applied,
}

pub(crate) enum TransportEvent {
    /// The CreateChannel for `cid` rides `circuit`. Sent before its
    /// CREATE_CHAN frame, so ahead of any reply to it.
    CreateQueued {
        cid: u32,
        circuit: Arc<CircuitIo>,
    },
    ChannelCreated(Box<ChannelCreated>),
    /// A CREATE_CH_RESP whose native type is no DBF type: the channel is
    /// not created, though the server allocated `sid` for it.
    ChannelRefused(Box<ChannelRefused>),
    SubscriptionGone {
        subid: u32,
    },
    /// A `CA_PROTO_ERROR` that raises the exception handler. The coordinator
    /// queues it on the lane among the circuit's other events, and its
    /// `delivery` holds the replies read after it until the handler has
    /// returned, as libca runs the handler before it reads on
    /// (`cac.cpp:1082-1119`).
    ServerException {
        exception: Box<CaException>,
        /// For a plain write's, the cid its echoed header carries: raised
        /// only while that channel is open, and named by it.
        channel: Option<u32>,
        delivery: Delivery,
        ticket: ExceptionTicket,
        applied: Applied,
    },
    AccessRightsChanged(Box<AccessRightsUpdate>),
    /// A dial to `server_addr` failed, reported once whatever it carried.
    DialFailed {
        server_addr: SocketAddr,
    },
    /// The server's `CA_PROTO_CREATE_CH_FAIL`: it refused this one channel.
    CreateChFail {
        cid: u32,
        /// The circuit that carried the create.
        circuit: Arc<CircuitIo>,
    },
    TcpClosed {
        server_addr: SocketAddr,
        /// which priority circuit closed. Only channels on
        /// `(server_addr, priority)` are torn down; sibling circuits to
        /// the same server at other priorities are untouched.
        priority: u8,
        /// The circuit that closed, from its close owner, once per circuit.
        /// The coordinator closes its IO table before any channel on it
        /// hears `Disconnected`.
        circuit: super::transport::close::Owner,
    },
    ServerDisconnect {
        cid: u32,
        server_addr: SocketAddr,
        /// The circuit that read it. A closed circuit's pumps can still
        /// emit after its `TcpClosed`, so only channels on this circuit
        /// hear it, never a same-key successor's.
        circuit: Arc<CircuitIo>,
        applied: Applied,
    },
    /// Echo timed out once — circuit may be unresponsive but TCP is still up.
    CircuitUnresponsive {
        server_addr: SocketAddr,
        priority: u8,
        /// The circuit that stalled, as for [`Self::ServerDisconnect`].
        circuit: Arc<CircuitIo>,
        applied: Applied,
    },
    /// Data received after unresponsive state — circuit recovered.
    CircuitResponsive {
        server_addr: SocketAddr,
        priority: u8,
        /// The circuit that recovered, as for [`Self::ServerDisconnect`].
        circuit: Arc<CircuitIo>,
        applied: Applied,
    },
    /// A fresh TCP circuit was just inserted into the connections map.
    /// Used by the coordinator to issue a `BeaconControl::ResetServer`
    /// to the beacon monitor (libca `bhe.cpp` "new client connect"
    /// EMA reset) so a stale steady-state period estimate doesn't
    /// misclassify the server's `online_notify_task` ramp-up as a
    /// short-period anomaly cascade after reconnect. Emitted exactly once
    /// per circuit, before any other event for that circuit.
    ///
    /// Its single consumer is the beacon EMA reset, so a build without a
    /// beacon monitor has none.
    #[cfg(ca_beacon_monitor)]
    ServerConnected {
        server_addr: SocketAddr,
    },
}

/// A decoded `CA_PROTO_ERROR` frame, the argument of [`server_exception`].
/// The channel the echoed request names is looked up when the exception is
/// raised (`raise_server_exception`), not here: one cleared by then raises
/// nothing, as libca's `cac::writeExcep` finds no channel (`cac.cpp:1049-1061`).
pub(crate) struct ServerErrorFrame {
    /// ECA status code (caerr.h) — the server's resp.cid carries this in
    /// `CA_PROTO_ERROR`. This is what `ca_extract_msg_no(stat)` would parse
    /// on the C side.
    pub(crate) eca_status: u32,
    /// Original request command that triggered the error, from the error
    /// payload's copy of the original header. Diagnostic only — distinct from
    /// `eca_status`. Not optional: a `CA_PROTO_ERROR` whose body is too short
    /// to carry the echo ends the circuit at the decoder
    /// (`transport::EchoedRequest::parse`, C `cac.cpp:1082-1101`).
    pub(crate) original_request: u16,
    pub(crate) message: Vec<u8>,
    pub(crate) server_addr: SocketAddr,
    /// The circuit's [`HostName`].
    pub(crate) host: Vec<u8>,
    /// DBR type and element count of the echoed request header — libca's
    /// `hdr.m_dataType` / `hdr.m_count`, which the exception block prints.
    pub(crate) data_type: u16,
    pub(crate) count: u32,
}

/// The exception a `CA_PROTO_ERROR` frame raises, or `None` when libca
/// completes the request's own waiter or subscription instead.
pub(crate) fn server_exception(err: ServerErrorFrame) -> Option<CaException> {
    let ServerErrorFrame {
        eca_status,
        original_request,
        message,
        server_addr,
        host,
        data_type,
        count,
    } = err;
    // libca's exception jump table (`cac.cpp:93-124`) sends READ /
    // READ_NOTIFY / WRITE_NOTIFY / EVENT_ADD to the stubs that complete the
    // pending IO or the subscription callback — the exception HOOK never
    // fires for those, and the tool prints its own per-operation diagnostic
    // instead. The caller has already completed those waiters.
    let routed_to_a_callback = matches!(
        original_request,
        crate::protocol::CA_PROTO_READ
            | crate::protocol::CA_PROTO_READ_NOTIFY
            | crate::protocol::CA_PROTO_WRITE_NOTIFY
            | crate::protocol::CA_PROTO_EVENT_ADD
    );
    if routed_to_a_callback {
        return None;
    }
    // What is left is `cac::writeExcep` (a plain CA_PROTO_WRITE has no
    // callback to complete, so libca takes it to
    // `oldChannelNotify::writeException`, `cac.cpp:1046-1058`) and
    // `cac::defaultExcep` for every other command.
    let op = if original_request == crate::protocol::CA_PROTO_WRITE {
        CaOp::Put
    } else if original_request == crate::protocol::CA_PROTO_EVENT_CANCEL {
        CaOp::ClearEvent
    } else if original_request == crate::protocol::CA_PROTO_CREATE_CHAN {
        CaOp::CreateChannel
    } else {
        CaOp::Other
    };
    let is_channel_exception = op == CaOp::Put;
    // `cac::defaultExcep` folds the host into the ctx text itself
    // (`host=%s ctx=%.400s`, `cac.cpp:1006-1016`) before raising; the channel
    // path passes the server's diagnostic through untouched. `message` stays
    // RAW — it is C's `pCtx`, and the default handler prints it as
    // `ctx="..."`; the request command is carried structurally (op / type /
    // count), not smuggled into the text.
    //
    // C's host there is `iiu.getHostName`, the source `ca_host_name` reads
    // (W10-B5).
    let message = if is_channel_exception {
        message
    } else {
        // `char hostName[64]` and `"host=%s ctx=%.400s"`.
        [
            b"host=".as_slice(),
            c_prefix(&host, 63),
            b" ctx=",
            c_prefix(&message, 400),
        ]
        .concat()
    };
    Some(CaException {
        kind: CaExceptionKind::ServerError,
        message,
        server_addr: Some(server_addr),
        // A plain write's names its channel where it is raised.
        pv_name: None,
        status: Some(eca_status),
        op,
        data_type: is_channel_exception.then_some(data_type),
        count: is_channel_exception.then_some(count),
        // `cac::defaultExcep` (`cac.cpp:1006-1016`) is libca's one
        // null-file producer, so it is the one block with no
        // `Source File:` line; the channel-write exception carries its
        // own.
        source: if is_channel_exception {
            LIBCA_WRITE_EXCEPTION_SITE
        } else {
            ExceptionSite::NullFile
        },
    })
}

/// Exceptions a circuit may hold queued and unraised; past it they are only
/// counted, so a blocked callback neither grows the lane nor stalls the read
/// loop. 32 bytes is the shortest `CA_PROTO_ERROR`: eight default reads fit.
pub(crate) const PENDING_EXCEPTIONS_PER_CIRCUIT: usize = 8 * crate::protocol::COM_BUF_SIZE / 32;

/// A circuit's server exceptions queued and not yet raised, and those it
/// folded since it last admitted one.
pub(crate) struct ExceptionGate {
    server_addr: SocketAddr,
    pending: AtomicUsize,
    folded: AtomicU64,
}

/// The place in its circuit's [`ExceptionGate`] that one exception holds,
/// with the folded count raised ahead of it, given back once both have been
/// raised.
pub(crate) type ExceptionTicket = Arc<ExceptionPlace>;

pub(crate) struct ExceptionPlace(Arc<ExceptionGate>);

impl ExceptionGate {
    pub(crate) fn new(server_addr: SocketAddr) -> Arc<Self> {
        Arc::new(Self {
            server_addr,
            pending: AtomicUsize::new(0),
            folded: AtomicU64::new(0),
        })
    }

    /// The ticket for one exception, and the count folded before it, to be
    /// raised ahead of it; `None`, the exception counted folded, while
    /// [`PENDING_EXCEPTIONS_PER_CIRCUIT`] are queued.
    pub(crate) fn admit(self: &Arc<Self>) -> Option<(ExceptionTicket, u64)> {
        let admitted = self
            .pending
            .try_update(Ordering::AcqRel, Ordering::Acquire, |n| {
                (n < PENDING_EXCEPTIONS_PER_CIRCUIT).then_some(n + 1)
            })
            .is_ok();
        if !admitted {
            self.folded.fetch_add(1, Ordering::AcqRel);
            metrics::counter!("ca_client_exceptions_folded_total").increment(1);
            return None;
        }
        let folded_before = self.folded.swap(0, Ordering::AcqRel);
        Some((Arc::new(ExceptionPlace(self.clone())), folded_before))
    }

    /// The count folded since the last exception admitted, with a ticket to
    /// raise it under as the circuit's reading ends; `None` when none was.
    pub(crate) fn end(self: &Arc<Self>) -> Option<(ExceptionTicket, u64)> {
        let folded = self.folded.swap(0, Ordering::AcqRel);
        (folded > 0).then(|| {
            self.pending.fetch_add(1, Ordering::AcqRel);
            (Arc::new(ExceptionPlace(self.clone())), folded)
        })
    }

    /// The exception that raises `folded` exceptions the gate did not.
    pub(crate) fn folded_exception(&self, folded: u64) -> CaException {
        CaException {
            kind: CaExceptionKind::ServerError,
            message: format!("{folded} server exceptions not raised: the exception handler lagged")
                .into_bytes(),
            server_addr: Some(self.server_addr),
            pv_name: None,
            status: Some(ECA_ALLOCMEM),
            op: CaOp::Other,
            data_type: None,
            count: None,
            source: ExceptionSite::NullFile,
        }
    }
}

impl Drop for ExceptionPlace {
    fn drop(&mut self) {
        self.0.pending.fetch_sub(1, Ordering::AcqRel);
    }
}

#[cfg(test)]
mod exception_gate_tests {
    use super::*;

    /// Each exception takes a place, however many one read carries. A
    /// circuit with every place held folds the next, and raises their count
    /// ahead of the next it admits once one is raised.
    #[test]
    fn the_gate_bounds_queued_exceptions_and_raises_what_it_folds() {
        let gate = ExceptionGate::new("127.0.0.1:5064".parse().unwrap());
        let mut held: Vec<_> = (0..PENDING_EXCEPTIONS_PER_CIRCUIT)
            .map(|_| gate.admit().expect("within the bound").0)
            .collect();
        assert!(gate.admit().is_none(), "admitted past the bound");
        assert!(gate.admit().is_none(), "admitted past the bound");
        drop(held.pop());
        let (_ticket, folded) = gate.admit().expect("a raised exception frees its place");
        assert_eq!(
            folded, 2,
            "the folded count is raised ahead of the exception"
        );
        assert!(gate.end().is_none(), "the count raised twice");
    }
}

/// Raise a server's exception on circuit `queue`'s lane queue, in its
/// order, giving its `ticket` back once the handler has returned.
pub(crate) fn dispatch_server_exception(
    slot: &CaExceptionSlot,
    queue: &Arc<LaneQueue>,
    exc: CaException,
    ticket: ExceptionTicket,
) {
    let raise = slot.raise(exc);
    slot.lane.raise_on(queue, move || {
        raise();
        drop(ticket);
    });
}

#[cfg(all(test, not(epics_embedded_target)))]
mod peer_name_tests {
    use super::*;

    /// C `~hostNameCache` takes the circuit's request back
    /// (`dnsTransaction.release()`), so a dead resolver is not asked for
    /// circuits that are gone.
    #[cfg(feature = "client")]
    #[test]
    fn a_closed_circuits_name_is_not_looked_up() {
        use crate::hostname::{Engine, test_dns::Dns};
        static DNS: Dns = Dns::new();
        let engine = Engine::leaked(|addr| DNS.resolve(addr));
        let circuit = |port| {
            let addr = SocketAddr::from(([192, 0, 2, 9], port));
            CircuitIo::on_lane(&CallbackLane::inline(), 13, engine.look_up(addr))
        };
        let (_asked, closed, next) = (circuit(1), circuit(2), circuit(3));
        DNS.asked(1);
        closed.close(FencePoint::none());
        DNS.answer("first.lab:1");
        let asked: Vec<u16> = DNS.asked(2).iter().map(SocketAddr::port).collect();
        assert_eq!(asked, [1, 3]);
        assert_eq!(closed.host.get(), b"192.0.2.9:2");
        assert_eq!(next.host.get(), b"192.0.2.9:3");
    }

    /// A channel's report is under way until its callback has run, if only to
    /// a panic.
    #[test]
    fn a_report_is_under_way_until_its_callback_has_run() {
        let addr: std::net::SocketAddr = "10.0.0.1:5064".parse().unwrap();
        for panics in [false, true] {
            let slot = CaExceptionSlot::default();
            let reports = ReportsUnderWay::default();
            let (free_tx, free_rx) = std::sync::mpsc::channel();
            let seen = reports.clone();
            slot.replace(Arc::new(move |_exc: &CaException| {
                free_tx.send(seen.start(7).is_some()).unwrap();
                assert!(!panics, "the handler's own");
            }));
            dispatch_report(
                &slot,
                multiply_defined_pv_exception("DBL:PV".into(), addr, addr),
                reports.start(7).expect("the first report"),
            );
            assert_eq!(free_rx.try_recv(), Ok(false), "in its callback");
            assert!(reports.start(7).is_some(), "after its callback");
        }
    }
}
