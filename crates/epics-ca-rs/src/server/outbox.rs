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
//! producers, put-notify completion — instead PUSHES one fully-framed
//! message into the `Outbox`. The writer is the sole draining owner: it
//! pulls framed bytes in arrival order and is the only code that ever
//! touches the socket.
//!
//! This mirrors what the PVA server already does
//! (`crates/epics-pva-rs/src/server_native/tcp.rs`: emit sites push framed
//! bytes to an mpsc channel that a single writer drains in arrival order).
//!
//! # Invariant
//!
//! - MUST: the socket writer is owned by exactly one task (the circuit's
//!   writer) and no other code writes the socket directly.
//! - Every producer holds only an `Outbox` handle and can do nothing but
//!   `push` a complete frame; it cannot observe or mutate the socket.
//!
//! A frame handed to `Outbox::push` MUST be a complete, independently
//! valid CA wire message (header + padded payload). The drain concatenates
//! frames back-to-back into the socket buffer, so a partial frame would
//! mis-align every following message. All server senders already build one
//! contiguous buffer per message for the pre-existing abort-safety
//! invariant, so this is the shape they already produce.
//!
//! Frames travel as `PooledFrame`, so the drain owner's drop of a written
//! frame is also what returns the connection's send buffer to its
//! `FramePool` for the next delivery — see `crate::server::frame`, which is
//! crate-private and so cannot be linked from this module's public docs.
//!
//! # Invariant: an asynchronous producer runs on credit
//!
//! - MUST: a producer that is not the connection loop MUST hold a `Credit`
//!   for every frame it enqueues, and only the drain owner may release one —
//!   once the frame's bytes are flushed to the socket, not merely copied into
//!   its buffer, whose capacity would otherwise be backlog no ring coalesces.
//!
//! Request→reply handlers are exempt and pass `Credit::none()`: they run *in*
//! the connection loop, which waits for the writer's flush after every read
//! batch, so a parked drain stops dispatch and no further reply can be
//! produced. They are self-limiting.
//!
//! Monitor producers are not. They pull from their own `EvQue` on their own
//! task, so with an unbounded queue a client that stops reading grows the
//! server without limit — measured at 9.34 kB/s for one 100 Hz subscription.
//! Credit is what puts the socket back in that loop: with none available the
//! producer stops taking events out of its ring, and the ring — which is
//! bounded and coalesces, replacing a monitor's last entry in place — absorbs
//! the backlog. That is C's shape, where `event_task` blocks on `SEND_LOCK` in
//! front of a bounded `dbEvent` ring, and it is what the blocking driver gets
//! for free by writing the socket directly under `send_lock`
//! (`server::blocking`).
//!
//! Credit is taken *after* an event leaves the ring, never before: a producer
//! waiting for its next event must hold nothing, or a connection with more
//! subscriptions than `MONITOR_CREDIT` would exhaust the pool with an empty
//! queue and nothing left to drain to release it.
//!
//! # Invariant: a producer outside the connection loop flushes before it waits
//!
//! - MUST: a producer that is not the connection loop calls
//!   `Outbox::flush` before it waits for more work, and the drain owner puts
//!   every frame queued ahead of a flush request on the wire.
//!
//! The connection loop flushes once per read batch, so a frame left for it
//! would wait behind every request still in the batch, however long one of
//! them processes. C's event task flushes the client's send buffer itself
//! once it runs out of labor (`rsrv_extra_labor` and `read_reply`'s
//! `eventsRemaining`, `camessage.c:520-589,1471-1477`), so a completed
//! put-callback goes out while the receive task is still busy.

use crate::protocol::CaHeader;
use crate::server::frame::{FrameBuf, FramePool, PooledFrame};
use epics_base_rs::runtime::sync::mpsc;
use std::sync::Arc;
use tokio::sync::{OwnedSemaphorePermit, Semaphore};

/// Frames one connection's asynchronous producers may hold un-written.
///
/// Deep enough that a client keeping up never waits — the drain empties the
/// queue on every loop iteration — and small enough to bound a client that
/// does not. The worst case is this many frames of the largest DBR reply the
/// client subscribed to, on top of the connection's 64 KiB `BufWriter`.
pub(crate) const MONITOR_CREDIT: usize = 64;

/// Permission to occupy one slot in a connection's outbox.
///
/// Released by dropping — which the drain owner does once the frame it rode
/// in on has been written. A producer aborted while holding one releases it
/// the same way, so a cancelled subscription cannot strand credit.
pub(crate) struct Credit {
    /// Never read: the permit exists to be *held*, and releasing it is its
    /// `Drop`. Naming it `_permit` is what says so to the dead-code lint.
    _permit: Option<OwnedSemaphorePermit>,
}

impl Credit {
    /// For producers that run inside the connection loop and are therefore
    /// already bounded by it. See the module invariant.
    pub(crate) fn none() -> Self {
        Credit { _permit: None }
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
pub(crate) struct MonitorGate {
    /// `true` until the subscription is cancelled. A mutex and not an
    /// `AtomicBool` because the flag alone cannot order anything: a producer
    /// that loaded `true` and was then descheduled would still enqueue after
    /// the confirmation. Held across the enqueue (async) or the socket write
    /// (blocking driver) so the decision and the byte hand-off are one step.
    live: parking_lot::Mutex<bool>,
}

impl MonitorGate {
    /// A live gate for a newly registered subscription.
    pub(crate) fn open() -> Self {
        MonitorGate {
            live: parking_lot::Mutex::new(true),
        }
    }

    /// Run `deliver` — which MUST be the whole build-and-enqueue (or
    /// build-and-write) of one monitor frame — unless the subscription has
    /// been cancelled. `None` means it had been, and the frame was dropped.
    pub(crate) fn deliver<R>(&self, deliver: impl FnOnce() -> R) -> Option<R> {
        let live = self.live.lock();
        if !*live {
            return None;
        }
        Some(deliver())
    }

    /// Retire this subscription. After this returns, no further
    /// [`deliver`](MonitorGate::deliver) can emit — so the caller may queue
    /// the cancel confirmation knowing nothing can follow it.
    pub(crate) fn revoke(&self) {
        *self.live.lock() = false;
    }
}

/// Cloneable producer handle. Handed to every emit site (in-loop handlers
/// and spawned monitor / put-notify tasks). Its only capabilities are
/// [`push`](Outbox::push) — enqueue one complete frame — and [`pool`](Outbox::pool),
/// the connection's send buffer to build that frame in.
#[derive(Clone)]
pub(crate) struct Outbox {
    tx: mpsc::UnboundedSender<Drained>,
    pool: Arc<FramePool>,
    credit: Arc<Semaphore>,
}

/// One queued frame, plus the [`Credit`] its producer spent to enqueue it.
///
/// Dereferences to the frame, so the drain owner writes it exactly as before;
/// dropping it is what both returns the send buffer to the [`FramePool`] and
/// releases the producer to build its next frame.
pub(crate) struct QueuedFrame {
    frame: PooledFrame,
    _credit: Credit,
}

impl std::ops::Deref for QueuedFrame {
    type Target = PooledFrame;

    fn deref(&self) -> &PooledFrame {
        &self.frame
    }
}

/// What the drain owner takes from the queue, in push order.
pub(crate) enum Drained {
    Frame(QueuedFrame),
    /// Put every frame before this on the wire. In the queue rather than
    /// beside it, so the frames a flush covers are exactly the ones pushed
    /// before it.
    Flush,
    /// [`Flush`](Drained::Flush), then answer.
    #[cfg(tokio_backend)]
    FlushAck(tokio::sync::oneshot::Sender<()>),
}

/// The draining end, owned solely by the circuit's writer alongside the
/// socket `BufWriter`. Not `Clone`: there is exactly one drain owner.
pub(crate) struct OutboxDrain {
    rx: mpsc::UnboundedReceiver<Drained>,
}

/// Create a linked [`Outbox`] / [`OutboxDrain`] pair for one connection.
///
/// The channel itself is unbounded: the sole draining owner pulls frames as
/// they arrive, and once it stalls the in-loop producers that feed it stop at
/// the loop's next flush. What bounds the queue is [`Credit`], which the
/// out-of-loop producers must hold — see the module invariant. Bounding the channel instead would deadlock the
/// connection loop, which is both a producer and the only consumer.
pub(crate) fn channel() -> (Outbox, OutboxDrain) {
    let (tx, rx) = mpsc::unbounded_channel();
    (
        Outbox {
            tx,
            pool: Arc::new(FramePool::new()),
            credit: Arc::new(Semaphore::new(MONITOR_CREDIT)),
        },
        OutboxDrain { rx },
    )
}

impl Outbox {
    /// This connection's send buffer, for [`FrameBuf::acquire`](crate::server::frame::FrameBuf::acquire).
    ///
    /// Shared by every clone of the handle, so all of a connection's producers
    /// draw on the one buffer and the drain owner's `Drop` of the written frame
    /// hands it back to whichever of them asks next.
    pub(crate) fn pool(&self) -> &Arc<FramePool> {
        &self.pool
    }

    /// Enqueue one complete frame for the connection loop to write.
    ///
    /// Best-effort by design: once the connection loop has exited it drops
    /// the [`OutboxDrain`], and a push then silently discards the frame —
    /// exactly as a write to the already-torn-down socket was previously
    /// discarded. Producers never observe send failures because there is
    /// nothing actionable to do with a dead circuit. A discarded frame still
    /// returns its buffer to the pool on drop; the pool dies with the
    /// connection either way.
    pub(crate) fn push(&self, frame: impl Into<PooledFrame>) {
        self.push_with(frame, Credit::none());
    }

    /// Enqueue one complete frame, spending `credit`.
    ///
    /// Same best-effort contract as [`push`](Outbox::push). Kept synchronous
    /// on purpose: the whole frame is handed over in one `send` with no await
    /// between sealing it and enqueuing it, so a producer aborted mid-flight
    /// can only be cut at a frame boundary.
    pub(crate) fn push_with(&self, frame: impl Into<PooledFrame>, credit: Credit) {
        let _ = self.tx.send(Drained::Frame(QueuedFrame {
            frame: frame.into(),
            _credit: credit,
        }));
    }

    /// Ask the drain owner to put every frame pushed so far on the wire,
    /// without waiting for it. See the module invariant for who must.
    pub(crate) fn flush(&self) {
        let _ = self.tx.send(Drained::Flush);
    }

    /// [`flush`](Outbox::flush), resolving once the frames are on the wire.
    /// An error means the drain owner is gone.
    #[cfg(tokio_backend)]
    pub(crate) fn flushed(&self) -> tokio::sync::oneshot::Receiver<()> {
        let (ack, acked) = tokio::sync::oneshot::channel();
        let _ = self.tx.send(Drained::FlushAck(ack));
        acked
    }

    /// Await `next`, first asking for a flush if `next` has to wait and
    /// `owed` says frames were pushed since the last one. `owed` is cleared
    /// once the flush is asked for.
    ///
    /// `next` has to wait only once the tasks already scheduled have run: the
    /// first pending poll yields to them instead of flushing. C starts the
    /// event task a priority level below the CA server's
    /// (`caservertask.c:1508-1515`), so the posts a scan makes reach it
    /// together and leave in one send; a consumer polled straight after each
    /// post would send each alone.
    pub(crate) async fn flush_before_waiting<F: std::future::Future>(
        &self,
        owed: &mut bool,
        next: F,
    ) -> F::Output {
        let mut next = std::pin::pin!(next);
        let mut yielded = false;
        std::future::poll_fn(|cx| {
            let polled = std::future::Future::poll(next.as_mut(), cx);
            if polled.is_pending() && *owed {
                if std::mem::replace(&mut yielded, true) {
                    *owed = false;
                    self.flush();
                } else {
                    cx.waker().wake_by_ref();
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
        let permit = match Arc::clone(&self.credit).try_acquire_owned() {
            Ok(permit) => Ok(permit),
            Err(_) => {
                self.flush();
                Arc::clone(&self.credit).acquire_owned().await
            }
        };
        match permit {
            Ok(permit) => Credit {
                _permit: Some(permit),
            },
            // Unreachable: nothing closes this semaphore. Degrade to unbounded
            // rather than dropping a client's update if that ever changes.
            Err(_) => Credit::none(),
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
    fn frame_with(
        &self,
        _hdr_len: usize,
        len_hint: usize,
        credit: Credit,
        build: impl FnOnce(&mut FrameBuf) -> Option<CaHeader>,
    ) {
        let mut frame = FrameBuf::acquire(&self.pool, len_hint);
        // Abort-safety: the sealed frame goes over in one synchronous push,
        // so a producer aborted at an await point is cut at a frame boundary.
        if let Some(hdr) = build(&mut frame) {
            self.push_with(frame.seal(&hdr), credit);
        }
    }

    fn push_with(&self, frame: impl Into<PooledFrame>, credit: Credit) {
        Outbox::push_with(self, frame, credit);
    }
}

impl OutboxDrain {
    /// Pull the next already-queued frame without waiting. Returns `None`
    /// when the queue is momentarily empty. For a drain owner that flushes
    /// whatever it drains, so a flush request on the way is dropped: the
    /// blocking driver calls this in a tight loop to drain a whole burst
    /// before a single send.
    pub(crate) fn try_next(&mut self) -> Option<QueuedFrame> {
        loop {
            match self.rx.try_recv().ok()? {
                Drained::Frame(frame) => return Some(frame),
                _ => continue,
            }
        }
    }

    /// Await the next frame or flush request. Resolves to `None` only if
    /// every [`Outbox`] handle has been dropped.
    ///
    /// Used only by the async driver's writer (`tcp::run_circuit_writer`);
    /// the blocking driver drains synchronously via
    /// [`OutboxDrain::try_next`]. Reactor-only (`tokio_backend`).
    #[cfg(tokio_backend)]
    pub(crate) async fn recv(&mut self) -> Option<Drained> {
        self.rx.recv().await
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The next frame's bytes, for assertions.
    fn next(drain: &mut OutboxDrain) -> Option<Vec<u8>> {
        drain.try_next().map(|f| f.to_vec())
    }

    #[epics_macros_rs::epics_test]
    async fn push_then_drain_preserves_frame_order() {
        let (outbox, mut drain) = channel();
        outbox.push(vec![1, 2, 3]);
        outbox.push(vec![4, 5]);
        // A clone is an equal producer; its frames interleave in push order.
        outbox.clone().push(vec![6]);

        assert_eq!(next(&mut drain).as_deref(), Some(&[1, 2, 3][..]));
        assert_eq!(next(&mut drain).as_deref(), Some(&[4, 5][..]));
        assert_eq!(next(&mut drain).as_deref(), Some(&[6][..]));
        assert!(next(&mut drain).is_none());
    }

    // The invariant boundary is "credit remaining": 0 vs > 0, crossed in both
    // directions, and crossed only by the two actors allowed to move it.

    #[epics_macros_rs::epics_test]
    async fn a_reserve_below_the_bound_does_not_wait() {
        let (outbox, _drain) = channel();
        for i in 0..MONITOR_CREDIT {
            let credit = outbox.reserve().await;
            outbox.push_with(vec![i as u8], credit);
        }
        // Exactly MONITOR_CREDIT frames fit without the drain running at all.
    }

    #[epics_macros_rs::epics_test]
    async fn a_reserve_at_the_bound_waits_for_the_drain() {
        let (outbox, mut drain) = channel();
        for i in 0..MONITOR_CREDIT {
            let credit = outbox.reserve().await;
            outbox.push_with(vec![i as u8], credit);
        }

        // Credit is exhausted: the next producer must park, not queue.
        let mut blocked = Box::pin(outbox.reserve());
        assert!(
            futures_util::poll!(blocked.as_mut()).is_pending(),
            "reserve must park once MONITOR_CREDIT frames are un-written"
        );

        // Only the drain owner releases credit, and only by dropping a frame
        // it has taken — draining one admits exactly one more producer.
        drop(drain.try_next().expect("a queued frame"));
        assert!(
            futures_util::poll!(blocked.as_mut()).is_ready(),
            "dropping one written frame must release exactly one credit"
        );
    }

    #[epics_macros_rs::epics_test]
    async fn holding_a_queued_frame_does_not_release_its_credit() {
        let (outbox, mut drain) = channel();
        for i in 0..MONITOR_CREDIT {
            let credit = outbox.reserve().await;
            outbox.push_with(vec![i as u8], credit);
        }
        // Taken from the queue but NOT yet written: the drain owner still
        // holds it, so the producer stays parked. This is the boundary that
        // makes credit track bytes the socket has accepted rather than
        // bytes dequeued.
        let in_flight = drain.try_next().expect("a queued frame");
        let mut blocked = Box::pin(outbox.reserve());
        assert!(futures_util::poll!(blocked.as_mut()).is_pending());
        drop(in_flight);
        assert!(futures_util::poll!(blocked.as_mut()).is_ready());
    }

    #[epics_macros_rs::epics_test]
    async fn an_in_loop_push_never_consumes_credit() {
        let (outbox, _drain) = channel();
        // Request→reply handlers are self-limiting and exempt; however many
        // they enqueue, a monitor producer still gets its full allowance.
        for i in 0..(MONITOR_CREDIT * 4) {
            outbox.push(vec![i as u8]);
        }
        for i in 0..MONITOR_CREDIT {
            let credit = outbox.reserve().await;
            outbox.push_with(vec![i as u8], credit);
        }
    }

    #[epics_macros_rs::epics_test]
    async fn an_aborted_producer_releases_the_credit_it_never_spent() {
        let (outbox, _drain) = channel();
        for i in 0..(MONITOR_CREDIT - 1) {
            let credit = outbox.reserve().await;
            outbox.push_with(vec![i as u8], credit);
        }
        // Reserved, then the task dies before building its frame.
        drop(outbox.reserve().await);
        // The allowance is intact: credit follows frames, not reservations.
        let credit = outbox.reserve().await;
        outbox.push_with(vec![0xff], credit);
        let mut blocked = Box::pin(outbox.reserve());
        assert!(futures_util::poll!(blocked.as_mut()).is_pending());
    }

    #[epics_macros_rs::epics_test]
    async fn push_after_drain_dropped_is_silently_discarded() {
        let (outbox, drain) = channel();
        drop(drain);
        // No panic, no observable failure — matches best-effort socket write
        // to a torn-down circuit.
        outbox.push(vec![9, 9, 9]);
    }
}
