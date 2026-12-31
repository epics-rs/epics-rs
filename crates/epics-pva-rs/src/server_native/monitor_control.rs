//! `MonitorControlOp` — a producer-side monitor output for custom
//! [`super::source::ChannelSource`] authors. It is *inspired by*
//! `pvxs::server::MonitorControlOp` but is deliberately a simpler
//! primitive: a bounded mpsc queue with one advisory high/low watermark
//! pair. It does NOT reproduce pvxs's full `servermon` flow control —
//! there is no separate queue-`limit` vs pipeline-`window`, no
//! coalesce-to-tail `post()`, and `force_post` cannot over-fill past the
//! channel cap (the queue has no over-fill). Source authors who need
//! exact pvxs monitor semantics must layer those on top.
//!
//! - `try_post(value)` — non-blocking send subject to the high
//!   watermark: `Err(OverHighWatermark)` when `pending` is at-or-over
//!   the configured high watermark, `Err(ChannelFull)` at the hard
//!   channel cap, `Err(ReceiverGone)` when the receiver was dropped.
//! - `force_post(value)` — send ignoring the high watermark (still
//!   `Err(ChannelFull)` / `Err(ReceiverGone)` at the hard cap or on
//!   drop).
//! - `set_high_watermark` / `set_low_watermark` — adjust the advisory
//!   thresholds at runtime. The caller is responsible for keeping
//!   `low <= high`; they are independent stores.
//! - `is_paused()` / `set_paused(bool)` — a flag the source flips in its
//!   [`super::source::ChannelSource::notify_watermark`]
//!   ([`super::source::WatermarkKind::Pause`] on the LOW edge,
//!   [`super::source::WatermarkKind::Resume`] on the HIGH edge).
//!   Producers should consult it before `try_post` to avoid spinning on
//!   a full outbox.
//!
//! `pending` is the queue's own occupancy (posted but not yet received), so
//! the high-watermark gate reopens by itself as the consumer drains. The
//! watermark is advisory: concurrent producer clones can momentarily
//! overshoot it, but never the hard channel cap (`ChannelFull` is the real
//! ceiling).
//!
//! Construct one per subscriber on the source side, hand the returned
//! [`MonitorReceiver`] to the server via the `subscribe()` return path,
//! and keep the `MonitorControlOp` for the producer side. The
//! [`MonitorControlOp::from_sender`] path is for when the source already
//! owns an mpsc `Sender` (a pre-existing fan-out registry).

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use epics_base_rs::runtime::sync::mpsc;

/// Result of a `try_post` / `force_post` attempt. `Ok(())` means
/// delivered; the error variants distinguish "receiver dropped"
/// (subscriber gone), "channel at hard cap", and "above high
/// watermark" so the caller can decide whether to discard, block, or
/// back off.
#[derive(Debug)]
pub enum PostError<T> {
    /// The receiving end of the monitor channel was dropped — the
    /// subscriber unsubscribed or its connection closed. The value
    /// is returned so the caller can decide whether to discard.
    ReceiverGone(T),
    /// The mpsc channel is at its hard cap (bounded `try_send`
    /// returned Full). Distinct from "above high watermark" — this
    /// is the unconditional ceiling beyond which `force_post` would
    /// also fail.
    ChannelFull(T),
    /// The producer-side high watermark has been reached. Caller
    /// should pause / coalesce. `force_post` ignores this gate.
    OverHighWatermark(T),
}

/// pvxs `MonitorControlOp` parity for source authors.
pub struct MonitorControlOp<T> {
    tx: mpsc::Sender<T>,
    /// Producer-side advisory ceiling. `try_post` bails when
    /// `pending >= high_watermark`. Must be ≤ the bounded channel
    /// capacity for the gate to fire before backpressure does.
    high_watermark: Arc<AtomicUsize>,
    /// See [`Self::set_low_watermark`]. Defaults to 0.
    low_watermark: Arc<AtomicUsize>,
    /// See [`Self::set_paused`].
    paused: Arc<AtomicBool>,
}

impl<T> MonitorControlOp<T> {
    /// Build a control op with a bounded mpsc channel of the given
    /// capacity. Returns the control op (give to the producer) and the
    /// [`MonitorReceiver`] (give to the server).
    pub fn channel(capacity: usize) -> (Self, MonitorReceiver<T>) {
        let (tx, rx) = mpsc::channel(capacity);
        (Self::from_sender(tx, capacity / 2), MonitorReceiver { rx })
    }

    /// Build a control op around an externally-created channel. Use
    /// when the source already owns the mpsc Sender (e.g. a
    /// pre-existing fan-out registry). [`Self::pending`] counts the whole
    /// queue, whichever sender filled it.
    pub fn from_sender(tx: mpsc::Sender<T>, watermark: usize) -> Self {
        Self {
            tx,
            high_watermark: Arc::new(AtomicUsize::new(watermark)),
            low_watermark: Arc::new(AtomicUsize::new(0)),
            paused: Arc::new(AtomicBool::new(false)),
        }
    }

    /// Non-blocking send subject to the high-watermark gate. Returns
    /// `Ok(())` when delivered, `Err(_)` when refused — caller should
    /// back off and retry once `is_paused()` clears or the consumer
    /// drains below the watermark.
    pub fn try_post(&self, value: T) -> Result<(), PostError<T>> {
        let hw = self.high_watermark.load(Ordering::Relaxed);
        if hw > 0 && self.pending() >= hw {
            return Err(PostError::OverHighWatermark(value));
        }
        self.force_post(value)
    }

    /// Send ignoring the high watermark. Unlike pvxs `forcePost` it
    /// cannot over-fill: it still fails with `ChannelFull` at the hard
    /// channel cap, since the underlying queue has no over-fill /
    /// force-overwrite semantics.
    pub fn force_post(&self, value: T) -> Result<(), PostError<T>> {
        self.tx.try_send(value).map_err(|e| match e {
            mpsc::error::TrySendError::Full(v) => PostError::ChannelFull(v),
            mpsc::error::TrySendError::Closed(v) => PostError::ReceiverGone(v),
        })
    }

    /// Adjust the producer-side high watermark. 0 disables the gate
    /// (every `try_post` falls back to channel capacity).
    pub fn set_high_watermark(&self, n: usize) {
        self.high_watermark.store(n, Ordering::Relaxed);
    }

    /// Adjust the low watermark, a level of a pipelined monitor's window for
    /// the source to return from
    /// [`ChannelSource::monitor_watermarks`](super::source::ChannelSource::monitor_watermarks):
    /// an update that leaves the window at or below it fires the pause edge.
    /// `try_post` does not look at it.
    pub fn set_low_watermark(&self, n: usize) {
        self.low_watermark.store(n, Ordering::Relaxed);
    }

    pub fn high_watermark(&self) -> usize {
        self.high_watermark.load(Ordering::Relaxed)
    }

    pub fn low_watermark(&self) -> usize {
        self.low_watermark.load(Ordering::Relaxed)
    }

    /// Values posted but not yet received; 0 once the receiver is gone.
    pub fn pending(&self) -> usize {
        self.tx.max_capacity() - self.tx.capacity()
    }

    #[deprecated(note = "does nothing: `pending` follows the queue by itself")]
    pub fn note_consumed(&self, _n: usize) {}

    /// Tell producers, through [`Self::is_paused`], whether the client is
    /// falling behind. A source sets it from its
    /// [`notify_watermark`](super::source::ChannelSource::notify_watermark):
    /// `true` on the low edge, an update having left the client's window at
    /// or below the low watermark, and `false` on the high edge, an
    /// acknowledgement having lifted it above the high one.
    pub fn set_paused(&self, paused: bool) {
        self.paused.store(paused, Ordering::Relaxed);
    }

    pub fn is_paused(&self) -> bool {
        self.paused.load(Ordering::Relaxed)
    }
}

impl<T> Clone for MonitorControlOp<T> {
    /// Cloning shares the same producer state (Arc-internal), so
    /// every clone observes a single queue and `paused` history.
    /// This matches pvxs's `shared_ptr<MonitorControlOp>` semantics.
    fn clone(&self) -> Self {
        Self {
            tx: self.tx.clone(),
            high_watermark: self.high_watermark.clone(),
            low_watermark: self.low_watermark.clone(),
            paused: self.paused.clone(),
        }
    }
}

/// Consumer end of a [`MonitorControlOp::channel`].
pub struct MonitorReceiver<T> {
    rx: mpsc::Receiver<T>,
}

impl<T> MonitorReceiver<T> {
    /// Await the next value; `None` once every producer is gone and the
    /// queue is drained.
    pub async fn recv(&mut self) -> Option<T> {
        self.rx.recv().await
    }

    /// Non-blocking pull.
    pub fn try_recv(&mut self) -> Result<T, mpsc::error::TryRecvError> {
        self.rx.try_recv()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[epics_macros_rs::epics_test]
    async fn try_post_succeeds_below_high_watermark() {
        let (op, mut rx) = MonitorControlOp::<i32>::channel(8);
        op.set_high_watermark(4);
        for i in 0..3 {
            op.try_post(i).expect("try_post");
        }
        assert_eq!(op.pending(), 3);
        let _ = rx.recv().await;
    }

    #[epics_macros_rs::epics_test]
    async fn try_post_refuses_at_high_watermark() {
        let (op, _rx) = MonitorControlOp::<i32>::channel(8);
        op.set_high_watermark(2);
        op.try_post(1).expect("first");
        op.try_post(2).expect("second");
        match op.try_post(3) {
            Err(PostError::OverHighWatermark(_)) => {}
            other => panic!("expected OverHighWatermark, got {other:?}"),
        }
    }

    #[epics_macros_rs::epics_test]
    async fn force_post_bypasses_watermark() {
        let (op, _rx) = MonitorControlOp::<i32>::channel(8);
        op.set_high_watermark(1);
        op.try_post(1).expect("first");
        op.force_post(2).expect("force_post bypasses HW");
        assert_eq!(op.pending(), 2);
    }

    #[epics_macros_rs::epics_test]
    async fn the_cap_hands_the_value_back_and_a_gone_producer_leaves_its_values() {
        let (op, mut rx) = MonitorControlOp::<i32>::channel(2);
        op.force_post(1).expect("first");
        op.force_post(2).expect("second");
        assert!(matches!(op.force_post(3), Err(PostError::ChannelFull(3))));
        assert_eq!(rx.recv().await, Some(1));
        op.force_post(4).expect("the receive made room");
        drop(op);
        assert_eq!(rx.recv().await, Some(2));
        assert_eq!(rx.recv().await, Some(4));
        assert_eq!(rx.recv().await, None);
    }

    #[epics_macros_rs::epics_test]
    async fn a_receive_reopens_the_gate_on_the_from_sender_path() {
        let (tx, mut rx) = mpsc::channel::<i32>(8);
        let op = MonitorControlOp::from_sender(tx, 2);
        op.try_post(1).expect("first");
        op.try_post(2).expect("second");
        assert!(matches!(
            op.try_post(3),
            Err(PostError::OverHighWatermark(_))
        ));
        assert_eq!(rx.recv().await, Some(1));
        assert_eq!(op.pending(), 1);
        op.try_post(3).expect("gate reopened after recv");
    }

    /// The receiver takes each value on another thread, as close to the post
    /// as it can.
    #[test]
    fn a_receiver_racing_the_post_leaves_nothing_pending() {
        const POSTS: usize = 100_000;
        let (op, mut rx) = MonitorControlOp::<usize>::channel(2);
        let consumer = std::thread::spawn(move || {
            let mut taken = 0;
            while taken < POSTS {
                match rx.try_recv() {
                    Ok(_) => taken += 1,
                    Err(mpsc::error::TryRecvError::Empty) => std::hint::spin_loop(),
                    Err(mpsc::error::TryRecvError::Disconnected) => break,
                }
            }
            rx
        });
        for i in 0..POSTS {
            while op.force_post(i).is_err() {
                std::hint::spin_loop();
            }
        }
        let _rx = consumer.join().expect("consumer");
        assert_eq!(op.pending(), 0, "every value was received");
        op.try_post(0).expect("an empty queue takes a post");
    }

    #[epics_macros_rs::epics_test]
    async fn a_receiver_dropped_at_the_watermark_is_gone_not_over_it() {
        let (op, rx) = MonitorControlOp::<i32>::channel(8);
        op.set_high_watermark(1);
        op.try_post(1).expect("first");
        drop(rx);
        assert!(matches!(op.try_post(2), Err(PostError::ReceiverGone(2))));
    }

    #[epics_macros_rs::epics_test]
    async fn recv_decrements_pending_and_reopens_gate() {
        let (op, mut rx) = MonitorControlOp::<i32>::channel(8);
        op.set_high_watermark(2);
        op.try_post(1).expect("first");
        op.try_post(2).expect("second");
        assert_eq!(op.pending(), 2);
        assert!(matches!(
            op.try_post(3),
            Err(PostError::OverHighWatermark(_))
        ));

        assert_eq!(rx.recv().await, Some(1));
        assert_eq!(op.pending(), 1, "recv must decrement pending");

        op.try_post(3).expect("gate reopened after recv");
        assert_eq!(op.pending(), 2);
    }

    #[epics_macros_rs::epics_test]
    async fn try_recv_also_decrements_pending() {
        let (op, mut rx) = MonitorControlOp::<i32>::channel(8);
        op.try_post(10).expect("post");
        assert_eq!(op.pending(), 1);
        assert_eq!(rx.try_recv().expect("try_recv"), 10);
        assert_eq!(op.pending(), 0, "try_recv must decrement pending");
        assert!(rx.try_recv().is_err(), "empty after drain");
        assert_eq!(op.pending(), 0, "empty try_recv must not underflow");
    }

    #[epics_macros_rs::epics_test]
    async fn paused_flag_observable_independently() {
        let (op, _rx) = MonitorControlOp::<i32>::channel(8);
        assert!(!op.is_paused());
        op.set_paused(true);
        assert!(op.is_paused());
        op.set_paused(false);
        assert!(!op.is_paused());
    }

    #[epics_macros_rs::epics_test]
    async fn closed_receiver_returns_receiver_gone() {
        let (op, rx) = MonitorControlOp::<i32>::channel(8);
        drop(rx);
        match op.try_post(1) {
            Err(PostError::ReceiverGone(_)) => {}
            other => panic!("expected ReceiverGone, got {other:?}"),
        }
    }
}
