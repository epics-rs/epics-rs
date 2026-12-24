//! Per-connection wire outbox — the single sink for all server-produced
//! CA frames.
//!
//! # Why this exists (the dual-owner defect it removes)
//!
//! Before this, every emit site on a CA circuit shared one
//! `Arc<Mutex<BufWriter<W>>>`. The connection loop (`handle_client`) wrote
//! replies through it, AND the spawned monitor / put-notify completion
//! tasks reached into the SAME writer out-of-band, each taking
//! `writer.lock().await`. Two independent owners mutating one socket writer
//! is exactly the shared-mutable-writer problem: correct only by the
//! discipline of every site building a contiguous frame before locking, and
//! fragile under any future edit that splits a write.
//!
//! The structural fix (this module) removes the second owner *by
//! construction*: the raw socket writer becomes private to ONE owner, the
//! circuit's writer. Every emit site — request→reply handlers, the monitor
//! producers, put-notify completion — instead APPENDS one fully-framed
//! message to the circuit's send buffer under its lock, as C's producers
//! append to `client->send` under `SEND_LOCK`. The writer is the sole
//! draining owner: it takes everything appended in one swap and is the only
//! code that ever touches the socket.
//!
//! # Invariant
//!
//! - MUST: the socket writer is owned by exactly one task (the circuit's
//!   writer) and no other code writes the socket directly.
//! - Every producer holds only an `Outbox` handle and can do nothing but
//!   append a complete frame; it cannot observe or mutate the socket.
//!
//! A frame appended to the `Outbox` MUST be a complete, independently valid
//! CA wire message (header + padded payload). Frames sit back-to-back in the
//! buffer, so a partial frame would mis-align every following message. A
//! frame is appended in one synchronous step under the lock, so an aborted
//! producer is cut at a frame boundary.
//!
//! # Invariant: an asynchronous producer runs on credit
//!
//! - MUST: a producer that is not the connection loop MUST hold a `Credit`
//!   for every frame it appends, and only the drain owner may release one —
//!   once the batch the frame left in is written to the socket, not merely
//!   taken from the buffer, which would otherwise be backlog no ring
//!   coalesces.
//!
//! Request→reply handlers are exempt and pass `Credit::none()`: they run *in*
//! the connection loop, which the next invariant stops.
//!
//! Monitor producers are not. They pull from their own `EvQue` on their own
//! task, so with an unbounded queue a client that stops reading grows the
//! server without limit — measured at 9.34 kB/s for one 100 Hz subscription.
//! Credit is what puts the socket back in that loop: with none available the
//! producer stops taking events out of its ring, and the ring — which is
//! bounded and coalesces, replacing a monitor's last entry in place — absorbs
//! the backlog. That is C's shape, where `event_task` blocks on `SEND_LOCK` in
//! front of a bounded `dbEvent` ring. The blocking driver's event thread needs
//! no credit: it sends what is staged itself before it stages a frame that does
//! not fit (`server::blocking`).
//!
//! Credit is taken *after* an event leaves the ring, never before: a producer
//! waiting for its next event must hold nothing, or a connection with more
//! subscriptions than `MONITOR_CREDIT` would exhaust the pool with an empty
//! queue and nothing left to drain to release it.
//!
//! # Invariant: the connection loop takes a request only while little is owed
//!
//! - MUST: the connection loop takes its next request only while
//!   `Outbox::has_room`: the answers staged and the answers waiting in the
//!   circuit's event queue, which hold a `QueuedAnswer` each, are together
//!   no more than a send. Otherwise it goes through `Outbox::make_room` first:
//!   it sends what is staged, as C's `cas_copy_in_header` does
//!   (`caserverio.c:280-286`), and waits until those in the queue are no more
//!   than a send.
//! - MUST NOT: it waits for what is staged after that. Under a flood of
//!   updates the event consumer fills the buffer again before this loop looks,
//!   for as long as the flood lasts.
//!
//! A peer that reads nothing therefore costs a send's worth of answers and one
//! more, however many requests it sends and wherever their answers wait. A
//! SERVER_DISCONN answers nothing and is not counted: there is one per channel.
//!
//! # Invariant: a producer outside the connection loop flushes before it waits
//!
//! - MUST: a producer that is not the connection loop calls
//!   `Outbox::flush` before it waits for more work, and the drain owner puts
//!   every frame appended ahead of a flush request on the wire.
//!
//! The connection loop flushes once per read batch, so a frame left for it
//! would wait behind every request still in the batch, however long one of
//! them processes. C's event task flushes the client's send buffer itself
//! once it runs out of labor (`rsrv_extra_labor` and `read_reply`'s
//! `eventsRemaining`, `camessage.c:520-589,1471-1477`), so a completed
//! put-callback goes out while the receive task is still busy.

use crate::protocol::{CaHeader, MAX_TCP};
use crate::server::frame::{FrameBuf, FramePool, PooledFrame};
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
use std::task::Waker;
use tokio::sync::{OwnedSemaphorePermit, Semaphore};

/// Frames one connection's asynchronous producers may hold un-written, a frame
/// larger than a send counting for each send it fills ([`frame_credit`]).
///
/// Deep enough that a client keeping up never waits — the drain empties the
/// buffer on every send — and small enough to bound a client that
/// does not.
pub(crate) const MONITOR_CREDIT: usize = 64;

/// What staging a frame of `len` bytes costs its producer. At most half the
/// credit, so that one large frame can be built while another is written.
fn frame_credit(len: usize) -> usize {
    len.div_ceil(MAX_TCP).clamp(1, MONITOR_CREDIT / 2)
}

/// Staged bytes past which the writer sends without waiting to be asked: C's
/// `cas_copy_in_header` sends a full buffer before it stages more.
const SEND_AT: usize = MAX_TCP;

const RETAIN: usize = 4 * MAX_TCP;

/// Permission to occupy one slot in a connection's outbox.
///
/// Released by dropping, or, once spent on a staged frame, by the drain owner
/// when the batch that frame left in has been written. A producer aborted
/// while holding one releases it, so a cancelled subscription cannot strand
/// credit.
pub(crate) struct Credit {
    permit: Option<OwnedSemaphorePermit>,
}

impl Credit {
    /// For producers that run inside the connection loop and are therefore
    /// already bounded by it. See the module invariant.
    pub(crate) fn none() -> Self {
        Credit { permit: None }
    }

    /// Hand this credit to the staged frame: from here only the drain owner
    /// gives it back. `false` for [`Credit::none`].
    fn spend(self) -> bool {
        self.permit.map(OwnedSemaphorePermit::forget).is_some()
    }
}

/// Delivery capability for ONE subscription, revoked when it is cancelled.
///
/// C `db_cancel_event` (`dbEvent.c:706-742`) nulls `pevent->user_sub` under
/// LOCKEVQUE and, when a callback for that subscription is already running,
/// blocks in `db_sync_event` until the event task has passed it; only then
/// does `event_cancel_reply` (`camessage.c:2022-2040`) take SEND_LOCK and
/// write the delete-confirmed echo. So in C no monitor frame for a
/// subscription can reach the socket after its cancel confirmation, and every
/// update still queued for it is discarded rather than delivered — the
/// `user_sub` test runs under LOCKEVQUE on each drained log.
///
/// The port does not reproduce the *waiting* half. This gate keeps the half
/// a client can observe. Revocation and the delivery decision share one
/// critical section, so a producer that has not yet enqueued its frame when
/// the confirmation is queued drops it instead of emitting it late.
///
/// The deviation this leaves is one direction only: a frame C would have
/// completed (because it waited for the in-progress callback) is dropped
/// here. C already discards every *queued* update at cancel, so a client
/// loses at most the one delivery that was mid-flight on a monitor it just
/// asked to stop.
///
/// # Invariant
///
/// - MUST: [`revoke`](MonitorGate::revoke) happens-before the subscription's
///   confirmation frame is queued, and every monitor frame is enqueued inside
///   [`deliver`](MonitorGate::deliver). Nothing else may write a monitor frame
///   for a gated subscription.
/// - MUST: a delivery records what it sent in the [`LastSent`] it is handed.
///   A delivery that read the rights before a change of them has recorded its
///   frame when [`take_owed`](MonitorGate::take_owed) runs after
///   that change, and one that starts later reads the changed rights.
pub(crate) struct MonitorGate {
    /// `None` once the subscription is cancelled. A mutex and not an atomic
    /// because the state alone cannot order anything: a producer that loaded
    /// `Some` and was then descheduled would still enqueue after the
    /// confirmation. Held across the enqueue (async) or the socket write
    /// (blocking driver) so the decision and the byte hand-off are one step.
    last: parking_lot::Mutex<Option<LastSent>>,
}

/// What a monitor's client was last sent.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum LastSent {
    /// An update or an error in its place.
    Update,
    /// C `no_read_access_event`: the client holds no value it may use until
    /// the next update.
    Denied,
}

impl LastSent {
    fn under(read: bool) -> Self {
        if read { Self::Update } else { Self::Denied }
    }
}

impl MonitorGate {
    /// A live gate for a newly registered subscription, whose first event
    /// answers the read right `read`.
    pub(crate) fn open(read: bool) -> Self {
        MonitorGate {
            last: parking_lot::Mutex::new(Some(LastSent::under(read))),
        }
    }

    /// Run `deliver` — which MUST be the whole build-and-enqueue (or
    /// build-and-write) of one monitor frame — unless the subscription has
    /// been cancelled. `None` means it had been, and the frame was dropped.
    pub(crate) fn deliver<R>(&self, deliver: impl FnOnce(&mut LastSent) -> R) -> Option<R> {
        self.last.lock().as_mut().map(deliver)
    }

    /// Whether the client was last told the opposite of the read right `read`,
    /// which the caller answers by posting one event: a second call finds
    /// nothing left to answer.
    pub(crate) fn take_owed(&self, read: bool) -> bool {
        let want = LastSent::under(read);
        self.last
            .lock()
            .as_mut()
            .is_some_and(|last| std::mem::replace(last, want) != want)
    }

    /// Retire this subscription. After this returns, no further
    /// [`deliver`](MonitorGate::deliver) can emit — so the caller may queue
    /// the cancel confirmation knowing nothing can follow it.
    pub(crate) fn revoke(&self) {
        *self.last.lock() = None;
    }
}

/// Cloneable producer handle. Handed to every emit site (in-loop handlers
/// and spawned monitor / put-notify tasks). Its only capabilities are
/// appending one complete frame to the connection's send buffer
/// ([`push`](Outbox::push), [`FrameSink::frame_with`]) and asking for it to
/// be sent ([`flush`](Outbox::flush)).
#[derive(Clone)]
pub(crate) struct Outbox {
    shared: Arc<Shared>,
}

struct Shared {
    staged: parking_lot::Mutex<Staged>,
    /// Bytes of the [`QueuedAnswer`]s alive.
    queued: AtomicUsize,
    reader: parking_lot::Mutex<Reader>,
    /// How often [`Outbox::with_send_lock`] asked for `staged`.
    #[cfg(test)]
    asked: std::sync::atomic::AtomicUsize,
    credit: Arc<Semaphore>,
    pool: Arc<FramePool>,
}

impl Shared {
    /// The send lock. A holder may wait for a record, so a thread that holds
    /// one must not come here: what it owes the client goes to the event queue.
    fn send_lock(&self) -> parking_lot::MutexGuard<'_, Staged> {
        debug_assert_ne!(
            epics_base_rs::server::database::scan_lock_held(),
            Some(true),
            "the send lock is asked for under a record's lock"
        );
        self.staged.lock()
    }

    /// End the circuit. The connection loop to wake once `staged` is unlocked.
    fn close(&self, staged: &mut Staged) -> Option<Waker> {
        staged.closed = true;
        let mut reader = self.reader.lock();
        reader.closed = true;
        reader.waiting.take()
    }
}

/// C `client->send` under `SEND_LOCK`: the circuit's one send buffer, which
/// every producer appends complete frames to, so the wire order is the order
/// they were appended in.
struct Staged {
    /// Complete frames, back to back, not yet taken by the drain owner.
    buf: Vec<u8>,
    /// The frames larger than a send, each with the length of `buf` it
    /// follows: they go out of the buffer they were built in, which keeps its
    /// size for the next, as C's send buffer keeps the size
    /// `casExpandSendBuffer` gave it.
    apart: Vec<(usize, PooledFrame)>,
    /// Credit the staged frames spent.
    credited: usize,
    /// A flush was asked for the frames in `buf`, which is never empty
    /// while this is set.
    flush: bool,
    #[cfg(tokio_backend)]
    acks: Vec<tokio::sync::oneshot::Sender<()>>,
    /// The drain owner, waiting for a send to be due.
    writer: Option<Waker>,
    /// The circuit is over: appends are discarded. What was staged before
    /// still goes out, unless the drain owner is gone.
    closed: bool,
}

impl Staged {
    /// Something is waiting to go out: a flush asked for what is staged, a
    /// send's worth is staged, the circuit is over, or a flush waits to be
    /// answered.
    fn due(&self) -> bool {
        #[cfg(tokio_backend)]
        if !self.acks.is_empty() {
            return true;
        }
        self.flush
            || self.buf.len() >= SEND_AT
            || !self.apart.is_empty()
            || (self.closed && !self.buf.is_empty())
    }

    fn is_empty(&self) -> bool {
        self.buf.is_empty() && self.apart.is_empty()
    }

    /// Ask for what is staged to be sent. A frame appended later waits for
    /// its own flush or a send's worth: asked of nothing, this asks nothing.
    fn ask_flush(&mut self) {
        self.flush = !self.is_empty();
    }

    fn wake_if_due(&mut self) -> Option<Waker> {
        if self.due() { self.writer.take() } else { None }
    }
}

/// The connection loop, as whoever ends a queued answer sees it. Lock order:
/// the send lock, a record's lock, this one, since a [`QueuedAnswer`] is made
/// and may drop on a thread that holds the record of its put.
struct Reader {
    /// Waiting in [`make_room`](Outbox::make_room).
    waiting: Option<Waker>,
    /// [`Staged::closed`], set with it by [`Shared::close`].
    closed: bool,
}

/// What the drain owner takes from the send buffer in one go: every frame
/// appended since it last took, in append order.
///
/// Dropping it releases the credit its frames spent and returns the buffers
/// for the next batch; [`written`](Batch::written) first answers the flushes
/// it covers, so call that only once the bytes are on the wire.
pub(crate) struct Batch<'a> {
    drain: &'a mut OutboxDrain,
    bytes: Vec<u8>,
    apart: Vec<(usize, PooledFrame)>,
    credited: usize,
    #[cfg(tokio_backend)]
    acks: Vec<tokio::sync::oneshot::Sender<()>>,
}

impl Batch<'_> {
    /// Its bytes, in wire order.
    pub(crate) fn pieces(&self) -> impl Iterator<Item = &[u8]> {
        let mut apart = self.apart.iter();
        let mut from = Some(0);
        let mut held: Option<&PooledFrame> = None;
        std::iter::from_fn(move || {
            if let Some(frame) = held.take() {
                return Some(&frame[..]);
            }
            let start = from?;
            match apart.next() {
                Some((at, frame)) => {
                    held = Some(frame);
                    from = Some(*at);
                    Some(&self.bytes[start..*at])
                }
                None => {
                    from = None;
                    Some(&self.bytes[start..])
                }
            }
        })
        .filter(|piece| !piece.is_empty())
    }

    #[cfg(test)]
    pub(crate) fn to_vec(&self) -> Vec<u8> {
        self.pieces().collect::<Vec<_>>().concat()
    }

    pub(crate) fn written(self) {
        #[cfg(tokio_backend)]
        self.answer_flushes();
    }

    #[cfg(tokio_backend)]
    fn answer_flushes(mut self) {
        for ack in self.acks.drain(..) {
            let _ = ack.send(());
        }
    }
}

impl Drop for Batch<'_> {
    fn drop(&mut self) {
        self.drain.shared.credit.add_permits(self.credited);
        let mut bytes = std::mem::take(&mut self.bytes);
        bytes.clear();
        if bytes.capacity() > RETAIN {
            bytes.shrink_to(MAX_TCP);
        }
        self.drain.spare = bytes;
        self.apart.clear();
        self.drain.spare_apart = std::mem::take(&mut self.apart);
        #[cfg(tokio_backend)]
        {
            self.acks.clear();
            self.drain.spare_acks = std::mem::take(&mut self.acks);
        }
    }
}

/// The draining end, owned solely by the circuit's writer alongside the
/// socket. Not `Clone`: there is exactly one drain owner.
pub(crate) struct OutboxDrain {
    shared: Arc<Shared>,
    /// The buffers the next take leaves staged: the last batch's, emptied.
    spare: Vec<u8>,
    spare_apart: Vec<(usize, PooledFrame)>,
    #[cfg(tokio_backend)]
    spare_acks: Vec<tokio::sync::oneshot::Sender<()>>,
}

/// Create a linked [`Outbox`] / [`OutboxDrain`] pair for one connection.
///
/// The buffer itself is unbounded: the drain owner takes everything staged
/// at once, and once it stalls the connection loop stops at the first request
/// it finds without [room](Outbox::has_room). What bounds the out-of-loop
/// producers is [`Credit`] — see the module invariant. Bounding the buffer
/// instead would deadlock the connection loop, which is both a producer and
/// the one that waits for the drain.
pub(crate) fn channel() -> (Outbox, OutboxDrain) {
    let shared = Arc::new(Shared {
        staged: parking_lot::Mutex::new(Staged {
            buf: Vec::with_capacity(MAX_TCP),
            apart: Vec::new(),
            credited: 0,
            flush: false,
            #[cfg(tokio_backend)]
            acks: Vec::new(),
            writer: None,
            closed: false,
        }),
        queued: AtomicUsize::new(0),
        reader: parking_lot::Mutex::new(Reader {
            waiting: None,
            closed: false,
        }),
        #[cfg(test)]
        asked: Default::default(),
        credit: Arc::new(Semaphore::new(MONITOR_CREDIT)),
        pool: Arc::new(FramePool::new()),
    });
    (
        Outbox {
            shared: shared.clone(),
        },
        OutboxDrain {
            shared,
            spare: Vec::with_capacity(MAX_TCP),
            spare_apart: Vec::new(),
            #[cfg(tokio_backend)]
            spare_acks: Vec::new(),
        },
    )
}

impl Outbox {
    /// This connection's frame buffer, for [`FrameBuf::acquire`](crate::server::frame::FrameBuf::acquire),
    /// for a frame built before it is pushed.
    pub(crate) fn pool(&self) -> &Arc<FramePool> {
        &self.shared.pool
    }

    /// Run `f` holding the send buffer: what `f` decides and the frames it
    /// appends through the [`SendLocked`] sink are one step for every other
    /// producer, as C's `read_reply` checks access and builds its frame under
    /// `SEND_LOCK` (`camessage.c:493-530`). `f` MUST NOT reach this outbox
    /// any other way.
    pub(crate) fn with_send_lock<R>(&self, f: impl FnOnce(&SendLocked<'_>) -> R) -> R {
        #[cfg(test)]
        self.shared
            .asked
            .fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        let locked = SendLocked {
            staged: std::cell::RefCell::new(self.shared.send_lock()),
            pool: &self.shared.pool,
            credit: &self.shared.credit,
        };
        let result = f(&locked);
        let writer = locked.staged.borrow_mut().wake_if_due();
        drop(locked);
        if let Some(writer) = writer {
            writer.wake();
        }
        result
    }

    /// Hold the send buffer until the result drops, as a writer taking it
    /// would.
    #[cfg(test)]
    pub(crate) fn hold_send_buffer(&self) -> impl Sized + '_ {
        self.shared.send_lock()
    }

    /// How often a producer has asked for the send buffer, counted before it
    /// waits.
    #[cfg(test)]
    pub(crate) fn asked_for_send_buffer(&self) -> usize {
        self.shared.asked.load(std::sync::atomic::Ordering::SeqCst)
    }

    /// Append one complete frame. Synchronous, so a producer aborted at an
    /// await is cut at a frame boundary.
    ///
    /// Best-effort by design: once the circuit is over the frame is
    /// discarded, as a write to the torn-down socket was. Producers never
    /// observe send failures because there is nothing actionable to do with a
    /// dead circuit.
    pub(crate) fn push(&self, frame: impl Into<PooledFrame>) {
        self.push_with(frame, Credit::none());
    }

    pub(crate) fn push_with(&self, frame: impl Into<PooledFrame>, credit: Credit) {
        self.with_send_lock(|locked| locked.push_with(frame, credit));
    }

    /// A frame of `len` bytes fits in what is left of one send.
    pub(crate) fn fits(&self, len: usize) -> bool {
        let staged = self.shared.send_lock();
        staged.is_empty() || (staged.apart.is_empty() && staged.buf.len() + len <= SEND_AT)
    }

    /// The client is owed no more than a send, staged and [queued] together,
    /// so the connection loop may take its next request.
    ///
    /// [queued]: Outbox::queued
    pub(crate) fn has_room(&self) -> bool {
        let staged = self.shared.send_lock();
        staged.apart.is_empty() && self.shared.queued.load(Relaxed) + staged.buf.len() <= SEND_AT
    }

    /// Make [room](Outbox::has_room) for the connection loop's next request.
    /// `send` puts on the wire what is staged, once: what the event consumer
    /// stages meanwhile is not waited for. Then wait until the answers in the
    /// event queue are no more than a send, or the circuit is over. Only the
    /// connection loop may wait here, and holding nothing that the event
    /// consumer or the drain owner needs.
    pub(crate) async fn make_room(
        &self,
        send: impl std::future::Future<Output = std::io::Result<()>>,
    ) -> std::io::Result<()> {
        send.await?;
        std::future::poll_fn(|cx| {
            let mut reader = self.shared.reader.lock();
            if reader.closed || self.shared.queued.load(Relaxed) <= SEND_AT {
                return std::task::Poll::Ready(Ok(()));
            }
            if !reader
                .waiting
                .as_ref()
                .is_some_and(|waiting| waiting.will_wake(cx.waker()))
            {
                reader.waiting = Some(cx.waker().clone());
            }
            std::task::Poll::Pending
        })
        .await
    }

    #[cfg(test)]
    pub(crate) fn send_buffer_is_held(&self) -> bool {
        self.shared.staged.is_locked()
    }

    /// Count an answer of `len` bytes, which waits in the circuit's event
    /// queue, among what the client is owed until the result drops.
    pub(crate) fn queued(&self, len: usize) -> QueuedAnswer {
        self.shared.queued.fetch_add(len, Relaxed);
        QueuedAnswer {
            shared: self.shared.clone(),
            len,
        }
    }

    /// Ask the drain owner to put every frame appended so far on the wire,
    /// without waiting for it. See the module invariant for who must.
    pub(crate) fn flush(&self) {
        let mut staged = self.shared.send_lock();
        staged.ask_flush();
        let writer = staged.wake_if_due();
        drop(staged);
        if let Some(writer) = writer {
            writer.wake();
        }
    }

    /// The circuit is over: the drain owner sends what is staged and stops,
    /// and what is appended from now on is discarded.
    #[cfg(tokio_backend)]
    pub(crate) fn end(&self) {
        let mut staged = self.shared.send_lock();
        let reader = self.shared.close(&mut staged);
        let waiting = [staged.writer.take(), reader];
        drop(staged);
        waiting.into_iter().flatten().for_each(Waker::wake);
    }

    /// [`flush`](Outbox::flush), resolving once the frames are on the wire.
    /// An error means the circuit is over.
    #[cfg(tokio_backend)]
    pub(crate) fn flushed(&self) -> tokio::sync::oneshot::Receiver<()> {
        let (ack, acked) = tokio::sync::oneshot::channel();
        let mut staged = self.shared.send_lock();
        if staged.closed {
            return acked;
        }
        staged.acks.push(ack);
        staged.ask_flush();
        let writer = staged.wake_if_due();
        drop(staged);
        if let Some(writer) = writer {
            writer.wake();
        }
        acked
    }

    /// Await `next`, first asking for a flush if `next` has to wait and
    /// `owed` says frames were pushed since the last one.
    ///
    /// `next` has to wait only once the tasks already scheduled have run: the
    /// first pending poll with frames owed yields to them instead of flushing,
    /// and the next one flushes, in this call or a later one. C starts the
    /// event task a priority level below the CA server's
    /// (`caservertask.c:1508-1515`), so the posts a scan makes reach it
    /// together and leave in one send; a consumer polled straight after each
    /// post would send each alone.
    pub(crate) async fn flush_before_waiting<F: std::future::Future>(
        &self,
        owed: &mut Owed,
        next: F,
    ) -> F::Output {
        let mut next = std::pin::pin!(next);
        std::future::poll_fn(|cx| {
            let polled = std::future::Future::poll(next.as_mut(), cx);
            if polled.is_pending() {
                match owed {
                    Owed::Nothing => {}
                    Owed::Frames => {
                        *owed = Owed::Yielded;
                        cx.waker().wake_by_ref();
                    }
                    Owed::Yielded => {
                        *owed = Owed::Nothing;
                        self.flush();
                    }
                }
            }
            polled
        })
        .await
    }

    /// Wait for room in this connection's outbox, for a producer that runs
    /// outside the connection loop.
    ///
    /// Call this only once the event is already out of the producer's ring —
    /// see the module invariant for why holding credit while idle deadlocks.
    /// The semaphore is never closed, so this resolves to a real credit or
    /// stays pending until the drain owner releases one. Before it waits it
    /// asks for a flush, which is what releases credit.
    pub(crate) async fn reserve(&self) -> Credit {
        let permit = match Arc::clone(&self.shared.credit).try_acquire_owned() {
            Ok(permit) => Ok(permit),
            Err(_) => {
                self.flush();
                Arc::clone(&self.shared.credit).acquire_owned().await
            }
        };
        // An error is unreachable: nothing closes this semaphore. Degrade to
        // unbounded rather than dropping a client's update if that changes.
        Credit {
            permit: permit.ok(),
        }
    }
}

/// One answer waiting in its circuit's event queue; see [`Outbox::queued`].
/// It goes with the answer, so whatever takes the answer from the queue, the
/// consumer or the queue's end, takes it off what is owed.
pub(crate) struct QueuedAnswer {
    shared: Arc<Shared>,
    len: usize,
}

impl Drop for QueuedAnswer {
    fn drop(&mut self) {
        if self.shared.queued.fetch_sub(self.len, Relaxed) - self.len <= SEND_AT {
            let waiting = self.shared.reader.lock().waiting.take();
            if let Some(waiting) = waiting {
                waiting.wake();
            }
        }
    }
}

/// What a producer pushed since it last asked for a flush, for
/// [`Outbox::flush_before_waiting`].
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Owed {
    #[default]
    Nothing,
    /// Frames, not yet yielded for.
    Frames,
    /// Frames, and a yield was taken for them: the next wait flushes.
    Yielded,
}

impl Owed {
    /// Frames were pushed.
    pub(crate) fn pushed(&mut self) {
        if *self == Owed::Nothing {
            *self = Owed::Frames;
        }
    }
}

/// Where a frame builder hands the frame it sealed: a connection's [`Outbox`],
/// or the blocking driver's event thread staging it straight into the
/// client's send buffer (`tcp::run_event_task`).
pub(crate) trait FrameSink {
    /// Build one frame where it goes: `build` encodes the payload and returns
    /// the header, or `None` to drop the frame. `hdr_len` is the header
    /// [`header_len`](crate::server::frame::header_len) expects and `len_hint`
    /// the whole frame's expected size.
    fn frame_with(
        &self,
        hdr_len: usize,
        len_hint: usize,
        credit: Credit,
        build: impl FnOnce(&mut FrameBuf) -> Option<CaHeader>,
    );
    /// Hand over one complete frame, spending `credit`.
    fn push_with(&self, frame: impl Into<PooledFrame>, credit: Credit);
    /// Hand over one complete frame.
    fn push(&self, frame: impl Into<PooledFrame>) {
        self.push_with(frame, Credit::none());
    }
}

impl FrameSink for Outbox {
    /// A frame larger than a send is built in the connection's [`FramePool`]
    /// buffer before the send buffer is taken, so its encode holds up no
    /// other producer nor the writer.
    fn frame_with(
        &self,
        hdr_len: usize,
        len_hint: usize,
        credit: Credit,
        build: impl FnOnce(&mut FrameBuf) -> Option<CaHeader>,
    ) {
        if len_hint <= MAX_TCP {
            self.with_send_lock(|locked| locked.frame_with(hdr_len, len_hint, credit, build));
            return;
        }
        let mut frame = FrameBuf::acquire(self.pool(), len_hint);
        if let Some(hdr) = build(&mut frame) {
            self.push_with(frame.seal(&hdr), credit);
        }
    }

    fn push_with(&self, frame: impl Into<PooledFrame>, credit: Credit) {
        Outbox::push_with(self, frame, credit);
    }
}

/// The send buffer held by [`Outbox::with_send_lock`], as a [`FrameSink`].
pub(crate) struct SendLocked<'a> {
    staged: std::cell::RefCell<parking_lot::MutexGuard<'a, Staged>>,
    pool: &'a Arc<FramePool>,
    credit: &'a Semaphore,
}

impl SendLocked<'_> {
    /// [`Outbox::pool`], for a frame built while the buffer is held.
    pub(crate) fn pool(&self) -> &Arc<FramePool> {
        self.pool
    }

    /// Append to the held buffer, spending `credit` if `append` added a
    /// frame. A frame for a circuit that is over is discarded.
    fn append(&self, credit: Credit, append: impl FnOnce(&mut Vec<u8>)) {
        let mut staged = self.staged.borrow_mut();
        if staged.closed {
            return;
        }
        let before = staged.buf.len();
        append(&mut staged.buf);
        if staged.buf.len() > before && credit.spend() {
            staged.credited += 1;
        }
    }

    fn append_apart(&self, frame: PooledFrame, credit: Credit) {
        let mut staged = self.staged.borrow_mut();
        if staged.closed {
            return;
        }
        let at = staged.buf.len();
        let cost = frame_credit(frame.len());
        staged.apart.push((at, frame));
        if credit.spend() {
            staged.credited += 1 + self.credit.forget_permits(cost - 1);
        }
    }
}

impl FrameSink for SendLocked<'_> {
    /// Built straight into the send buffer, C `cas_copy_in_header` reserving
    /// the header and payload in `client->send` under `SEND_LOCK`; a frame
    /// larger than a send in the connection's [`FramePool`] buffer instead.
    fn frame_with(
        &self,
        hdr_len: usize,
        len_hint: usize,
        credit: Credit,
        build: impl FnOnce(&mut FrameBuf) -> Option<CaHeader>,
    ) {
        if len_hint <= MAX_TCP {
            self.append(credit, |buf| {
                buf.reserve(len_hint);
                FrameBuf::build_at_end(buf, hdr_len, build)
            });
            return;
        }
        if self.staged.borrow().closed {
            return;
        }
        let mut frame = FrameBuf::acquire(self.pool, len_hint);
        if let Some(hdr) = build(&mut frame) {
            self.push_with(frame.seal(&hdr), credit);
        }
    }

    fn push_with(&self, frame: impl Into<PooledFrame>, credit: Credit) {
        let frame = frame.into();
        if frame.len() > MAX_TCP {
            self.append_apart(frame, credit);
        } else {
            self.append(credit, |buf| buf.extend_from_slice(&frame));
        }
    }
}

impl OutboxDrain {
    /// Take everything staged, due or not. For a drain owner that sends
    /// whatever it takes: the blocking driver's `SendBuf::send`.
    pub(crate) fn take(&mut self) -> Batch<'_> {
        let mut staged = self.shared.send_lock();
        staged.flush = false;
        let bytes = std::mem::replace(&mut staged.buf, std::mem::take(&mut self.spare));
        let apart = std::mem::replace(&mut staged.apart, std::mem::take(&mut self.spare_apart));
        let credited = std::mem::take(&mut staged.credited);
        #[cfg(tokio_backend)]
        let acks = std::mem::replace(&mut staged.acks, std::mem::take(&mut self.spare_acks));
        drop(staged);
        Batch {
            drain: self,
            bytes,
            apart,
            credited,
            #[cfg(tokio_backend)]
            acks,
        }
    }

    /// Wait until a send is due — a flush was asked for, or the staged bytes
    /// fill a send — and take what is staged. `None` once the circuit is over
    /// and nothing is staged.
    ///
    /// Used only by the async driver's writer (`tcp::run_circuit_writer`).
    #[cfg(tokio_backend)]
    pub(crate) async fn next(&mut self) -> Option<Batch<'_>> {
        let due = std::future::poll_fn(|cx| {
            let mut staged = self.shared.send_lock();
            if staged.due() {
                return std::task::Poll::Ready(true);
            }
            if staged.closed {
                return std::task::Poll::Ready(false);
            }
            if !staged
                .writer
                .as_ref()
                .is_some_and(|writer| writer.will_wake(cx.waker()))
            {
                staged.writer = Some(cx.waker().clone());
            }
            std::task::Poll::Pending
        })
        .await;
        due.then(|| self.take())
    }

    /// The next staged frame, for tests that read frames one at a time.
    /// Taking the last one releases the credit the frames spent, as writing
    /// their batch would.
    #[cfg(test)]
    pub(crate) fn try_next(&mut self) -> Option<Vec<u8>> {
        let mut staged = self.shared.send_lock();
        let frame = match staged.apart.first() {
            Some((0, _)) => staged.apart.remove(0).1.to_vec(),
            _ => {
                let len = frame_len(&staged.buf)?;
                let frame = staged.buf.drain(..len).collect();
                for (at, _) in &mut staged.apart {
                    *at -= len;
                }
                frame
            }
        };
        if staged.is_empty() {
            staged.flush = false;
            let credited = std::mem::take(&mut staged.credited);
            drop(staged);
            self.shared.credit.add_permits(credited);
        }
        Some(frame)
    }
}

impl Drop for OutboxDrain {
    fn drop(&mut self) {
        let mut staged = self.shared.send_lock();
        let reader = self.shared.close(&mut staged);
        staged.buf = Vec::new();
        staged.apart = Vec::new();
        staged.writer = None;
        #[cfg(tokio_backend)]
        staged.acks.clear();
        let credited = std::mem::take(&mut staged.credited);
        drop(staged);
        if let Some(reader) = reader {
            reader.wake();
        }
        self.shared.credit.add_permits(credited);
    }
}

#[cfg(test)]
pub(crate) fn frame_len(bytes: &[u8]) -> Option<usize> {
    let (hdr, hdr_len) = CaHeader::from_bytes_extended(bytes).ok()?;
    Some(hdr_len + hdr.actual_postsize())
}

#[cfg(test)]
pub(crate) fn frames(mut bytes: &[u8]) -> Vec<&[u8]> {
    let mut out = Vec::new();
    while let Some(len) = frame_len(bytes) {
        let (frame, rest) = bytes.split_at(len);
        out.push(frame);
        bytes = rest;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[epics_macros_rs::epics_test]
    async fn push_then_drain_preserves_frame_order() {
        let (outbox, mut drain) = channel();
        let frame = |n: u16| CaHeader::new(n).to_bytes().to_vec();
        outbox.push(frame(1));
        outbox.push(frame(2));
        // A clone is an equal producer; its frames interleave in push order.
        outbox.clone().push(frame(3));

        assert_eq!(drain.try_next(), Some(frame(1)));
        assert_eq!(drain.try_next(), Some(frame(2)));
        assert_eq!(drain.try_next(), Some(frame(3)));
        assert_eq!(drain.try_next(), None);
    }

    /// A frame whose build unwinds takes no other producer's frame with it:
    /// the send buffer it was built in goes out as it was.
    #[epics_macros_rs::epics_test]
    async fn a_build_that_unwinds_loses_no_other_frame() {
        let (outbox, mut drain) = channel();
        let frame = |n: u16| CaHeader::new(n).to_bytes().to_vec();
        outbox.push(frame(1));
        let unwound = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            outbox.frame_with(16, 64, Credit::none(), |f| {
                f.dst().extend([7u8; 40]);
                panic!("the payload encoder failed");
            })
        }));
        assert!(unwound.is_err());
        outbox.push(frame(2));

        assert_eq!(drain.try_next(), Some(frame(1)));
        assert_eq!(drain.try_next(), Some(frame(2)));
        assert_eq!(drain.try_next(), None);
    }

    /// A frame larger than a send is encoded with the send buffer free: a
    /// reply appended meanwhile goes out ahead of it.
    #[epics_macros_rs::epics_test]
    async fn a_large_frame_is_encoded_with_the_send_buffer_free() {
        use crate::protocol::{CA_MINOR_VERSION, CA_PROTO_EVENT_ADD};
        const PAYLOAD: usize = 8 * MAX_TCP;
        let (outbox, mut drain) = channel();
        let reply = CaHeader::new(1).to_bytes().to_vec();
        let other = outbox.clone();
        outbox.frame_with(24, 24 + PAYLOAD, Credit::none(), |frame| {
            let free = other.shared.staged.try_lock().is_some();
            assert!(free, "the send buffer is held while the frame is encoded");
            other.push(reply.clone());
            frame.dst().extend(std::iter::repeat_n(7u8, PAYLOAD));
            let mut hdr = CaHeader::new(CA_PROTO_EVENT_ADD);
            hdr.set_payload_size(frame.payload_len(), (PAYLOAD / 8) as u32, CA_MINOR_VERSION)
                .ok()?;
            Some(hdr)
        });
        let sent = drain.take().to_vec();
        assert_eq!(&sent[..reply.len()], &reply[..]);
        assert_eq!(sent.len(), reply.len() + 24 + PAYLOAD);
    }

    /// A wait that yielded for owed frames, and was then given an event
    /// instead, leaves the next wait to flush: an event landing in each
    /// yield does not hold the frames until a send fills.
    #[epics_macros_rs::epics_test]
    async fn the_wait_after_a_yield_flushes_what_is_owed() {
        use std::future::Future;
        let (outbox, _drain) = channel();
        let frame = || CaHeader::new(1).to_bytes().to_vec();
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        let mut owed = Owed::Nothing;
        let asked = || outbox.shared.send_lock().flush;

        outbox.push(frame());
        owed.pushed();
        {
            let mut landed = false;
            let next = std::future::poll_fn(|_| {
                if std::mem::replace(&mut landed, true) {
                    std::task::Poll::Ready(())
                } else {
                    std::task::Poll::Pending
                }
            });
            let mut wait = std::pin::pin!(outbox.flush_before_waiting(&mut owed, next));
            assert!(wait.as_mut().poll(&mut cx).is_pending());
            assert!(!asked(), "the first wait yields");
            assert!(wait.as_mut().poll(&mut cx).is_ready(), "an event landed");
        }

        outbox.push(frame());
        owed.pushed();
        let mut wait =
            std::pin::pin!(outbox.flush_before_waiting(&mut owed, std::future::pending::<()>()));
        assert!(wait.as_mut().poll(&mut cx).is_pending());
        assert!(asked(), "the frames still wait for a flush");
    }

    /// An answer is owed alike whether it is staged or waits in the event queue.
    #[epics_macros_rs::epics_test]
    async fn staged_and_queued_answers_are_owed_together() {
        let (outbox, mut drain) = channel();
        outbox.push(vec![0; SEND_AT - 1]);
        let one = outbox.queued(1);
        assert!(outbox.has_room(), "a whole send may be owed");
        let another = outbox.queued(1);
        assert!(!outbox.has_room(), "and no more");
        drop(one);
        assert!(outbox.has_room());
        outbox.push(vec![0; 1]);
        assert!(!outbox.has_room());
        drain.take().written();
        assert!(outbox.has_room());
        drop(another);
    }

    /// A put may end, and its answer drop with the event queue, on a thread
    /// that holds the record a holder of the send lock waits for.
    #[test]
    fn an_answer_is_queued_and_dropped_beside_a_holder_of_the_send_lock() {
        let (outbox, _drain) = channel();
        let (dropped_tx, dropped) = std::sync::mpsc::channel();
        let ending = outbox.clone();
        outbox.with_send_lock(|_| {
            std::thread::spawn(move || {
                drop(ending.queued(1));
                dropped_tx.send(()).unwrap();
            });
            dropped
                .recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the put's end waits for the send lock");
        });
    }

    #[derive(Default)]
    struct Woken(std::sync::atomic::AtomicBool);

    impl std::task::Wake for Woken {
        fn wake(self: Arc<Self>) {
            self.0.store(true, std::sync::atomic::Ordering::Relaxed);
        }
    }

    /// The connection loop makes room with `queued` bytes of answers in the
    /// event queue, and more than a send is staged again behind the send it
    /// makes. `end` is what it waits for, or `None` if it does not wait.
    fn makes_room(
        queued: usize,
        end: Option<fn(&Outbox, &mut Option<OutboxDrain>, &mut Option<QueuedAnswer>)>,
    ) {
        use std::future::Future;
        let (outbox, drain) = channel();
        outbox.push(vec![0; SEND_AT + 1]);
        let (mut drain, mut answer) = (Some(drain), Some(outbox.queued(queued)));
        let woken = Arc::new(Woken::default());
        let waker = Waker::from(woken.clone());
        let mut cx = std::task::Context::from_waker(&waker);
        let mut sent = Vec::new();
        let send = async {
            let batch = drain.as_mut().unwrap().take();
            sent.push(batch.pieces().map(<[u8]>::len).sum::<usize>());
            batch.written();
            outbox.push(vec![0; SEND_AT + 2]);
            Ok(())
        };
        {
            let mut room = Box::pin(outbox.make_room(send));
            assert_eq!(room.as_mut().poll(&mut cx).is_ready(), end.is_none());
        }
        assert_eq!(sent, [SEND_AT + 1]);
        let Some(end) = end else { return };
        let mut room = std::pin::pin!(outbox.make_room(std::future::ready(Ok(()))));
        assert!(room.as_mut().poll(&mut cx).is_pending());
        end(&outbox, &mut drain, &mut answer);
        assert!(woken.0.load(std::sync::atomic::Ordering::Relaxed));
        assert!(room.poll(&mut cx).is_ready());
    }

    #[epics_macros_rs::epics_test]
    async fn the_connection_loop_waits_for_one_send_and_the_queued_answers() {
        makes_room(0, None);
        makes_room(SEND_AT, None);
        makes_room(SEND_AT + 1, Some(|_, _, answer| drop(answer.take())));
        makes_room(SEND_AT + 1, Some(|_, drain, _| drop(drain.take())));
        #[cfg(tokio_backend)]
        makes_room(SEND_AT + 1, Some(|outbox, _, _| outbox.end()));
    }

    fn credited_frame(outbox: &Outbox, credit: Credit) {
        outbox.push_with(CaHeader::new(1).to_bytes().to_vec(), credit);
    }

    // The invariant boundary is "credit remaining": 0 vs > 0, crossed in both
    // directions, and crossed only by the two actors allowed to move it.

    #[epics_macros_rs::epics_test]
    async fn a_reserve_below_the_bound_does_not_wait() {
        let (outbox, _drain) = channel();
        for _ in 0..MONITOR_CREDIT {
            let credit = outbox.reserve().await;
            credited_frame(&outbox, credit);
        }
        // Exactly MONITOR_CREDIT frames fit without the drain running at all.
    }

    #[epics_macros_rs::epics_test]
    async fn a_reserve_at_the_bound_waits_for_the_written_batch() {
        let (outbox, mut drain) = channel();
        for _ in 0..MONITOR_CREDIT {
            let credit = outbox.reserve().await;
            credited_frame(&outbox, credit);
        }

        // Credit is exhausted: the next producer must park, not queue.
        let mut blocked = Box::pin(outbox.reserve());
        assert!(
            futures_util::poll!(blocked.as_mut()).is_pending(),
            "reserve must park once MONITOR_CREDIT frames are un-written"
        );

        // Taken but not yet written: the drain owner still holds the bytes,
        // so credit tracks what the socket accepted, not what was taken.
        let batch = drain.take();
        assert_eq!(frames(&batch.to_vec()).len(), MONITOR_CREDIT);
        assert!(futures_util::poll!(blocked.as_mut()).is_pending());
        batch.written();
        assert!(
            futures_util::poll!(blocked.as_mut()).is_ready(),
            "writing the batch must release the credit its frames spent"
        );
    }

    /// How many frames of `len` bytes a stalled peer's producer stages.
    async fn staged_before_waiting(len: usize) -> usize {
        let (outbox, mut drain) = channel();
        let mut staged = 0;
        while let std::task::Poll::Ready(credit) =
            futures_util::poll!(std::pin::pin!(outbox.reserve()))
        {
            outbox.push_with(vec![0; len], credit);
            staged += 1;
        }
        // All of it comes back with the write, whatever the frames cost.
        drain.take().written();
        assert_eq!(outbox.shared.credit.available_permits(), MONITOR_CREDIT);
        staged
    }

    #[epics_macros_rs::epics_test]
    async fn a_large_frame_spends_credit_for_each_send_it_fills() {
        assert_eq!(staged_before_waiting(MAX_TCP).await, MONITOR_CREDIT);
        assert_eq!(staged_before_waiting(MAX_TCP + 1).await, MONITOR_CREDIT / 2);
        // One being written and one built behind it, however large.
        assert_eq!(staged_before_waiting(MAX_TCP * MONITOR_CREDIT).await, 2);
    }

    #[epics_macros_rs::epics_test]
    async fn an_in_loop_push_never_consumes_credit() {
        let (outbox, _drain) = channel();
        // Request→reply handlers are self-limiting and exempt; however many
        // they append, a monitor producer still gets its full allowance.
        for _ in 0..(MONITOR_CREDIT * 4) {
            outbox.push(CaHeader::new(1).to_bytes().to_vec());
        }
        for _ in 0..MONITOR_CREDIT {
            let credit = outbox.reserve().await;
            credited_frame(&outbox, credit);
        }
    }

    #[epics_macros_rs::epics_test]
    async fn an_aborted_producer_releases_the_credit_it_never_spent() {
        let (outbox, _drain) = channel();
        for _ in 0..(MONITOR_CREDIT - 1) {
            let credit = outbox.reserve().await;
            credited_frame(&outbox, credit);
        }
        // Reserved, then the task dies before building its frame.
        drop(outbox.reserve().await);
        // The allowance is intact: credit follows frames, not reservations.
        let credit = outbox.reserve().await;
        credited_frame(&outbox, credit);
        let mut blocked = Box::pin(outbox.reserve());
        assert!(futures_util::poll!(blocked.as_mut()).is_pending());
    }

    #[epics_macros_rs::epics_test]
    async fn a_frame_the_builder_drops_spends_no_credit() {
        let (outbox, mut drain) = channel();
        for _ in 0..MONITOR_CREDIT {
            let credit = outbox.reserve().await;
            outbox.frame_with(16, 16, credit, |_| None);
        }
        assert_eq!(drain.try_next(), None, "nothing was appended");
        let mut reserve = Box::pin(outbox.reserve());
        assert!(futures_util::poll!(reserve.as_mut()).is_ready());
    }

    /// A flush asked of an empty buffer leaves the next frame to wait for
    /// its own flush, with whatever is appended before it.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_flush_of_nothing_does_not_send_the_next_frame_alone() {
        let (outbox, mut drain) = channel();
        let frame = |n: u16| CaHeader::new(n).to_bytes().to_vec();
        let mut next = Box::pin(drain.next());
        assert!(futures_util::poll!(next.as_mut()).is_pending());
        outbox.flush();
        outbox.push(frame(1));
        assert!(
            futures_util::poll!(next.as_mut()).is_pending(),
            "the flush came before the frame"
        );
        outbox.push(frame(2));
        outbox.flush();
        let std::task::Poll::Ready(Some(batch)) = futures_util::poll!(next.as_mut()) else {
            panic!("the frames' own flush sends them");
        };
        assert_eq!(batch.to_vec(), [frame(1), frame(2)].concat());
    }

    /// What was appended before the circuit's end goes out, flushed or not,
    /// and what comes after does not.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn the_end_of_the_circuit_divides_what_goes_out() {
        let (outbox, mut drain) = channel();
        let frame = |n: u16| CaHeader::new(n).to_bytes().to_vec();
        let large = vec![7; MAX_TCP + 1];
        outbox.push(frame(1));
        outbox.push(large.clone());
        let credit = outbox.reserve().await;
        outbox.end();
        outbox.push(frame(2));
        outbox.push(large.clone());
        credited_frame(&outbox, credit);
        let batch = drain.next().await.expect("what was staged");
        assert_eq!(batch.to_vec(), [frame(1), large].concat());
        batch.written();
        assert!(drain.next().await.is_none());
        assert!(outbox.flushed().await.is_err(), "nothing to wait for");
        assert_eq!(outbox.shared.credit.available_permits(), MONITOR_CREDIT);
    }

    /// The end wakes a writer that waits for a send, and answers a flush
    /// that was asked for before it.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn the_end_of_the_circuit_wakes_its_writer() {
        let (outbox, mut drain) = channel();
        let writer = tokio::spawn(async move { drain.next().await.is_none() });
        tokio::task::yield_now().await;
        outbox.end();
        assert!(writer.await.expect("the writer"));

        let (outbox, mut drain) = channel();
        let flushed = outbox.flushed();
        outbox.end();
        drain.next().await.expect("the flush is owed").written();
        flushed.await.expect("answered");
        assert!(drain.next().await.is_none());
    }

    #[epics_macros_rs::epics_test]
    async fn dropping_the_drain_releases_the_credit_it_held() {
        let (outbox, drain) = channel();
        for _ in 0..MONITOR_CREDIT {
            let credit = outbox.reserve().await;
            credited_frame(&outbox, credit);
        }
        drop(drain);
        // No panic, no observable failure — matches best-effort socket write
        // to a torn-down circuit — and a producer that was owed credit is
        // not left parked.
        outbox.push(vec![9, 9, 9]);
        let mut reserve = Box::pin(outbox.reserve());
        assert!(futures_util::poll!(reserve.as_mut()).is_ready());
    }
}
