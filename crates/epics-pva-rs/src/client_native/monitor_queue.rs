//! The client's bounded monitor backlog — pvxs `MonitorOp`'s
//! `std::deque<Entry> queue` (`clientmon.cpp:69`) and its tail squash.
//!
//! Every other IOID slot is a *reply* slot: an op sends one request and
//! the server answers with a bounded number of frames. A MONITOR is the
//! one slot the server drives, so it is the one slot that needs a bound.
//! pvxs holds at most `queueSize` updates (builder default 4) and, when a
//! consumer falls behind, merges the newest INTO the tail:
//!
//! ```text
//! if(update.val && mon->queue.size() >= mon->queueSize
//!    && mon->queue.back().val && !mon->pipeline) {
//!     mon->queue.back().val.assign(update.val);
//!     mon->nCliSquash++;
//! } else if(update.exc || update.val) {
//!     mon->queue.emplace_back(std::move(update));
//! }                                        // clientmon.cpp:683-699
//! ```
//!
//! Three properties of that rule are load-bearing and are reproduced here:
//!
//! 1. the bound is on VALUE updates — the `Finished` marker is
//!    `emplace_back`'d unconditionally (`:701-707`), so a terminal can
//!    never be squashed away by a later post;
//! 2. `pipeline` disables the squash (`:686`): a credit window already
//!    stops the server outrunning the consumer, and squashing under it
//!    would drop updates the client has ACK'd room for;
//! 3. the squash is `Value::assign`, a MERGE — see
//!    [`crate::pvdata::monitor_squash`] for why last-wins is not it.
//!
//! The queue holds RAW frames so the raw-forward path (a gateway) never
//! decodes in steady state; the merge decodes only on overflow.
//!
//! Each frame rides with its place in the connection's [`DeliveryFence`],
//! which a reply routed after it waits on.

use std::collections::{BTreeMap, VecDeque};
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::task::{Poll, Waker};

use epics_base_rs::runtime::background::JoinFuture;
use parking_lot::Mutex;
use tokio::sync::Notify;

use crate::decode::Frame;
use crate::proto::PvaHeader;
use crate::pvdata::FieldDesc;
use crate::pvdata::monitor_squash::{MonitorBody, Squashed, squash_monitor_bodies};

use super::channel::Channel;

/// Offset of the MONITOR body (`changed | value | overrun`) inside an
/// application frame payload: `ioid` (4) + `subcmd` (1).
const BODY_AT: usize = 5;

/// Is this a MONITOR **DATA** frame — the only squashable kind?
///
/// Subcmd `0x00`. INIT (`0x08`), FINISH (`0x10`) and any subcmd a server
/// must not send are control frames: they are appended verbatim so the
/// drain loop sees end-of-stream and protocol faults exactly as it would
/// on an unbounded channel.
fn is_data(frame: &Frame) -> bool {
    frame.payload.len() > BODY_AT && frame.payload[4] == 0x00
}

/// A subscription's queue counters, kept across its cycles and reset in
/// place: pvxs `nCliSquash` and `queueMax` (`clientmon.cpp:73-74`,
/// `:153-164`), and the armed backlog's depth, `queue.size()`.
#[derive(Default)]
pub(crate) struct MonitorCounters {
    n_squash: AtomicU64,
    max_queue: AtomicU32,
    depth: AtomicU32,
}

impl MonitorCounters {
    /// `(n_cli_squash, max_queue, n_queue)`; `reset` zeroes the first two
    /// and leaves the depth, as pvxs does.
    pub(crate) fn read(&self, reset: bool) -> (u64, u32, u32) {
        let depth = self.depth.load(Ordering::Relaxed);
        if reset {
            (
                self.n_squash.swap(0, Ordering::Relaxed),
                self.max_queue.swap(0, Ordering::Relaxed),
                depth,
            )
        } else {
            (
                self.n_squash.load(Ordering::Relaxed),
                self.max_queue.load(Ordering::Relaxed),
                depth,
            )
        }
    }
}

/// What the drain loop installs once the INIT reply is in.
#[derive(Clone)]
struct Armed {
    intro: Arc<FieldDesc>,
    counters: Arc<MonitorCounters>,
}

struct Inner {
    q: VecDeque<(Frame, Delivery)>,
    /// pvxs `MonitorOp::queueSize` (`clientmon.cpp:52`, set from
    /// `record._options.queueSize` at `:763-766`).
    limit: usize,
    /// pvxs `MonitorOp::pipeline`. See rule 2 in the module docs.
    pipeline: bool,
    /// Introspection from the MONITOR INIT reply and the subscription's
    /// counters, installed by the drain loop ([`MonitorBacklog::arm`])
    /// before it sends START.
    ///
    /// A DATA frame cannot legally arrive before START, and a server that
    /// sends one anyway is rejected by the loop's INIT-expected check
    /// (`decode_op_response` → `td.invalid`), which resets the circuit on
    /// that first frame. So "unarmed" is not a window in which the
    /// queue can grow: it holds the INIT reply and nothing else, which
    /// pvxs does not queue either.
    armed: Option<Armed>,
    closed: bool,
}

impl Inner {
    /// Every change to `q` ends here, under the lock that made it.
    fn publish_depth(&self) {
        if let Some(armed) = &self.armed {
            armed
                .counters
                .depth
                .store(self.q.len() as u32, Ordering::Relaxed);
        }
    }

    /// A squash drops the new frame's ticket: the tail keeps its own, which
    /// is older, so a reply routed after either still waits for the merge.
    fn push(&mut self, frame: Frame, delivery: Delivery) {
        if !is_data(&frame) || self.pipeline || self.q.len() < self.limit {
            self.q.push_back((frame, delivery));
            return;
        }
        // Full. pvxs squashes onto `queue.back()` only when that entry
        // holds a value (`mon->queue.back().val`); a control tail is not
        // assignable, and neither is a body we cannot decode. Every such
        // case appends, which is the pre-bound behaviour for that one
        // frame — the queue re-converges on the next DATA whose tail is
        // mergeable.
        let mergeable = self
            .armed
            .clone()
            .filter(|_| self.q.back().is_some_and(|(tail, _)| is_data(tail)));
        let Some(Armed { intro, counters }) = mergeable else {
            self.q.push_back((frame, delivery));
            return;
        };
        let (tail, _) = self.q.back().expect("filtered on `back().is_some_and`");
        let merged = squash_monitor_bodies(
            &intro,
            MonitorBody {
                bytes: &tail.payload[BODY_AT..],
                order: tail.order(),
            },
            MonitorBody {
                bytes: &frame.payload[BODY_AT..],
                order: frame.order(),
            },
            frame.order(),
        );
        match merged {
            Ok(Squashed::Newer) => {
                let tail = self.q.back_mut().expect("filtered on `back().is_some_and`");
                tail.0 = frame;
                counters.n_squash.fetch_add(1, Ordering::Relaxed);
            }
            Ok(Squashed::Body(body)) => {
                let mut payload = Vec::with_capacity(BODY_AT + body.len());
                payload.extend_from_slice(&frame.payload[..BODY_AT]);
                payload.extend_from_slice(&body);
                let header = PvaHeader::application(
                    true,
                    frame.order(),
                    frame.header.command,
                    payload.len() as u32,
                );
                let tail = self.q.back_mut().expect("filtered on `back().is_some_and`");
                tail.0 = Frame {
                    header,
                    payload: payload.into(),
                };
                counters.n_squash.fetch_add(1, Ordering::Relaxed);
            }
            Err(reason) => {
                // A malformed body cannot be merged. Deliver it: the drain
                // loop's own decode faults it and resets the circuit, which
                // is what pvxs does with a monitor message that is not good
                // (`clientmon.cpp:596`). Swallowing it here would hide an
                // upstream wire fault behind a squash.
                tracing::debug!(%reason, "monitor squash skipped — malformed body");
                self.q.push_back((frame, delivery));
            }
        }
    }
}

/// Bounded, tail-squashing backlog for one MONITOR IOID.
pub(crate) struct MonitorBacklog {
    inner: Mutex<Inner>,
    notify: Notify,
}

impl MonitorBacklog {
    fn new(limit: usize, pipeline: bool) -> Self {
        Self {
            inner: Mutex::new(Inner {
                q: VecDeque::new(),
                limit: limit.max(1),
                pipeline,
                armed: None,
                closed: false,
            }),
            notify: Notify::new(),
        }
    }

    /// Install the INIT reply's introspection and the counters this cycle
    /// adds to. Until this runs the queue cannot merge (see
    /// [`Inner::armed`]).
    pub(crate) fn arm(&self, intro: Arc<FieldDesc>, counters: Arc<MonitorCounters>) {
        let mut g = self.inner.lock();
        g.armed = Some(Armed { intro, counters });
        g.publish_depth();
    }

    /// Producer side, called from the connection reader task.
    fn push(&self, frame: Frame, delivery: Delivery) {
        {
            let mut g = self.inner.lock();
            if g.closed {
                return;
            }
            g.push(frame, delivery);
            g.publish_depth();
            if let Some(armed) = &g.armed {
                armed
                    .counters
                    .max_queue
                    .fetch_max(g.q.len() as u32, Ordering::Relaxed);
            }
        }
        self.notify.notify_one();
    }

    /// End of stream — the consumer's next [`Self::recv`] returns `None`.
    fn close(&self) {
        self.inner.lock().closed = true;
        self.notify.notify_one();
    }

    /// The consumer is gone: what it never took, and what arrives later,
    /// is discarded, releasing its tickets.
    fn abandon(&self) {
        let queued = {
            let mut g = self.inner.lock();
            g.closed = true;
            let queued = std::mem::take(&mut g.q);
            g.publish_depth();
            queued
        };
        drop(queued);
    }

    /// Pop the oldest frame, waiting for one. `None` once the backlog is
    /// closed AND drained, matching an `mpsc::UnboundedReceiver` whose
    /// senders have dropped. The consumer drops the [`Delivery`] once it
    /// has handed the frame on.
    ///
    /// Cancel-safe: the waiter is registered before the queue is
    /// inspected, so a frame pushed in between cannot be missed, and
    /// `Notify::notify_one` stores a permit when no waiter is parked.
    pub(crate) async fn recv(&self) -> Option<(Frame, Delivery)> {
        loop {
            let notified = self.notify.notified();
            tokio::pin!(notified);
            {
                let mut g = self.inner.lock();
                if let Some(f) = g.q.pop_front() {
                    g.publish_depth();
                    return Some(f);
                }
                if g.closed {
                    return None;
                }
            }
            notified.await;
        }
    }

    /// [`Self::recv`], returned on the frame's [`Delivery::turn`]. Dropped
    /// while it waits, it discards the popped frame, which is what a
    /// cancelled drain loop wants. The turn is held until the caller drops
    /// the `Delivery`, hence the [`DeliveryTask`] proof.
    pub(crate) async fn recv_in_turn(&self, _on: &DeliveryTask) -> Option<(Frame, Delivery)> {
        let (frame, delivery) = self.recv().await?;
        delivery.turn().await;
        Some((frame, delivery))
    }

    /// `(n_cli_squash, max_queue, n_queue)` as this backlog counts them.
    #[cfg(test)]
    pub(crate) fn counters(&self) -> (u64, u32, u32) {
        let g = self.inner.lock();
        let (n_squash, max_queue, _) = g
            .armed
            .as_ref()
            .map_or((0, 0, 0), |a| a.counters.read(false));
        (n_squash, max_queue, g.q.len() as u32)
    }
}

/// Producer handle held by the IOID routing slot. Dropping it closes the
/// backlog, so a slot removal — `unregister_ioid`, the channel-destroy
/// sweep, or the circuit's end (`ServerConn::close` or its reader's exit) —
/// ends the consumer exactly as dropping an `mpsc::UnboundedSender` did.
pub(crate) struct MonitorSink(Arc<MonitorBacklog>);

impl MonitorSink {
    pub(crate) fn new(limit: usize, pipeline: bool) -> (Self, MonitorStream) {
        let q = Arc::new(MonitorBacklog::new(limit, pipeline));
        (Self(q.clone()), MonitorStream(q))
    }

    pub(crate) fn push(&self, frame: Frame, delivery: Delivery) {
        self.0.push(frame, delivery);
    }
}

impl Drop for MonitorSink {
    fn drop(&mut self) {
        self.0.close();
    }
}

/// Consumer handle, owned by the subscription's drain loop. Dropping it
/// abandons the backlog, so a loop that ends on any path cannot leave
/// tickets behind for a reply to wait on while its slot stays registered.
pub(crate) struct MonitorStream(Arc<MonitorBacklog>);

impl std::ops::Deref for MonitorStream {
    type Target = MonitorBacklog;

    fn deref(&self) -> &MonitorBacklog {
        &self.0
    }
}

impl Drop for MonitorStream {
    fn drop(&mut self) {
        self.0.abandon();
    }
}

/// Proof that its holder runs on a client-owned task, the only place a
/// monitor frame may hold its [`Delivery::turn`] through a user callback.
/// Replies wait on those turns, so a drain polled by the caller's own future
/// would stall every reply that caller awaits; pvxs runs the callbacks on
/// its client worker for the same reason.
pub(crate) struct DeliveryTask(());

impl DeliveryTask {
    /// Spawn `drain` on `channel`'s client callback thread, handing it the
    /// proof, with the channel's reactor still the one its timers and sockets
    /// use. That thread is neither a runtime worker nor one a circuit's
    /// reader, writer or heartbeat runs on, so a callback that blocks stalls
    /// its client's other deliveries but no circuit's I/O nor the runtime's
    /// I/O and time drivers. Fails if that thread cannot start.
    pub(crate) fn spawn<D, Fut>(
        channel: &Channel,
        drain: D,
    ) -> std::io::Result<JoinFuture<Fut::Output>>
    where
        D: FnOnce(DeliveryTask) -> Fut,
        Fut: std::future::Future + Send + 'static,
        Fut::Output: Send + 'static,
    {
        Ok(channel
            .callbacks()?
            .spawn(channel.reactor(), drain(DeliveryTask(()))))
    }
}

/// A connection's monitor frames, as tickets the reader issues when it
/// routes one into a backlog and the drain loops release once the frame is
/// handed to its callback or discarded. pvxs runs every op's callbacks on
/// one loop thread in wire order; here the subscriptions drain on their own
/// tasks, so a drain loop calls back on its ticket's [`Delivery::turn`] and
/// a reply waits for its [`FencePoint`]. A squash or an abandoned backlog
/// releases tickets out of turn, so the fence keeps the outstanding set
/// rather than a count.
pub(crate) struct DeliveryFence {
    tickets: Mutex<Tickets>,
    released: Notify,
}

#[derive(Default)]
struct Tickets {
    next: u64,
    /// Each outstanding ticket, with the waker of a loop awaiting its turn.
    outstanding: BTreeMap<u64, Option<Waker>>,
}

impl DeliveryFence {
    pub(crate) fn new() -> Arc<Self> {
        Arc::new(Self {
            tickets: Mutex::new(Tickets::default()),
            released: Notify::new(),
        })
    }

    /// A ticket for a monitor frame the reader routes now.
    pub(crate) fn issue(self: &Arc<Self>) -> Delivery {
        let mut t = self.tickets.lock();
        let seq = t.next;
        t.next += 1;
        t.outstanding.insert(seq, None);
        Delivery {
            fence: self.clone(),
            seq,
        }
    }

    /// The place of a reply the reader routes now: behind every ticket
    /// issued so far.
    pub(crate) fn point(self: &Arc<Self>) -> FencePoint {
        let t = self.tickets.lock();
        if t.outstanding.is_empty() {
            return FencePoint(None);
        }
        FencePoint(Some((self.clone(), t.next)))
    }
}

/// A monitor frame's ticket in its connection's [`DeliveryFence`].
pub(crate) struct Delivery {
    fence: Arc<DeliveryFence>,
    seq: u64,
}

impl Delivery {
    /// Once this is the connection's oldest outstanding ticket: every frame
    /// read before it has been handed on or discarded.
    pub(crate) async fn turn(&self) {
        std::future::poll_fn(|cx| {
            let mut t = self.fence.tickets.lock();
            if t.outstanding.first_key_value().map(|(&seq, _)| seq) == Some(self.seq) {
                return Poll::Ready(());
            }
            let waiter = t
                .outstanding
                .get_mut(&self.seq)
                .expect("a live ticket is outstanding");
            *waiter = Some(cx.waker().clone());
            Poll::Pending
        })
        .await
    }
}

impl Drop for Delivery {
    fn drop(&mut self) {
        let mut t = self.fence.tickets.lock();
        let oldest = t.outstanding.first_key_value().map(|(&seq, _)| seq) == Some(self.seq);
        t.outstanding.remove(&self.seq);
        if !oldest {
            return;
        }
        // The turn passes to the new oldest ticket alone, and a point waits
        // on the oldest only.
        let next = t
            .outstanding
            .first_entry()
            .and_then(|mut e| e.get_mut().take());
        drop(t);
        if let Some(next) = next {
            next.wake();
        }
        self.fence.released.notify_waiters();
    }
}

/// A reply's place in its connection's [`DeliveryFence`]; `None` when no
/// monitor frame was outstanding as it was routed.
pub(crate) struct FencePoint(Option<(Arc<DeliveryFence>, u64)>);

impl FencePoint {
    /// Once every ticket issued before this point is released.
    pub(crate) async fn reached(self) {
        let Some((fence, at)) = self.0 else {
            return;
        };
        loop {
            let released = fence.released.notified();
            let mut released = std::pin::pin!(released);
            released.as_mut().enable();
            if fence
                .tickets
                .lock()
                .outstanding
                .first_key_value()
                .is_none_or(|(&oldest, _)| oldest >= at)
            {
                return;
            }
            released.await;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::proto::{BitSet, ByteOrder, Command, WriteExt};
    use crate::pvdata::encode::{
        changed_bitset_paths, decode_pv_field_with_bitset, encode_pv_field_with_bitset,
        marked_changed_bitset,
    };
    use crate::pvdata::{PvField, PvStructure, ScalarType, ScalarValue};

    const IOID: u32 = 77;
    const ORDER: ByteOrder = ByteOrder::Little;

    fn intro() -> FieldDesc {
        FieldDesc::Structure {
            struct_id: "test:nt/Triple:1.0".into(),
            fields: vec![
                ("a".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("b".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("c".into(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        }
    }

    fn value(a: i32, b: i32, c: i32) -> PvField {
        let mut s = PvStructure::new("test:nt/Triple:1.0");
        for (n, v) in [("a", a), ("b", b), ("c", c)] {
            s.fields
                .push((n.into(), PvField::Scalar(ScalarValue::Int(v))));
        }
        PvField::Structure(s)
    }

    fn frame(subcmd: u8, body: Vec<u8>) -> Frame {
        let mut payload = Vec::new();
        payload.put_u32(IOID, ORDER);
        payload.put_u8(subcmd);
        payload.extend_from_slice(&body);
        let header =
            PvaHeader::application(true, ORDER, Command::Monitor.code(), payload.len() as u32);
        Frame {
            header,
            payload: payload.into(),
        }
    }

    /// A MONITOR DATA frame marking `marked` with values `(a, b, c)`.
    fn data(marked: &[&str], v: (i32, i32, i32)) -> Frame {
        let d = intro();
        let paths: Vec<String> = marked.iter().map(|s| (*s).to_string()).collect();
        let changed = marked_changed_bitset(&d, &paths);
        let mut body = Vec::new();
        changed.write_into(ORDER, &mut body);
        encode_pv_field_with_bitset(&value(v.0, v.1, v.2), &d, &changed, 0, ORDER, &mut body);
        BitSet::new().write_into(ORDER, &mut body);
        frame(0x00, body)
    }

    fn read(f: &Frame) -> (Vec<String>, i32, i32, i32) {
        let d = intro();
        let mut cur = std::io::Cursor::new(&f.payload[BODY_AT..]);
        let changed = BitSet::decode(&mut cur, f.order()).expect("changed");
        let v = decode_pv_field_with_bitset(&d, &changed, 0, &mut cur, f.order()).expect("value");
        let get = |n: &str| match &v {
            PvField::Structure(s) => s
                .fields
                .iter()
                .find(|(k, _)| k == n)
                .and_then(|(_, x)| match x {
                    PvField::Scalar(ScalarValue::Int(i)) => Some(*i),
                    _ => None,
                })
                .expect("leaf"),
            _ => panic!("not a structure"),
        };
        (
            changed_bitset_paths(&d, &changed),
            get("a"),
            get("b"),
            get("c"),
        )
    }

    fn armed(limit: usize, pipeline: bool) -> (MonitorSink, MonitorStream) {
        let (sink, q) = MonitorSink::new(limit, pipeline);
        q.arm(Arc::new(intro()), Arc::default());
        (sink, q)
    }

    /// A ticket no reply waits on.
    fn untracked() -> Delivery {
        DeliveryFence::new().issue()
    }

    /// Poll `f` once: is it ready?
    fn ready<F: std::future::Future>(f: std::pin::Pin<&mut F>) -> bool {
        f.poll(&mut std::task::Context::from_waker(std::task::Waker::noop()))
            .is_ready()
    }

    /// PVX-45: the backlog stops at `queueSize` however far the consumer
    /// lags, and every overflow is a MERGE, not a drop. Pre-fix this was an
    /// unbounded `mpsc` that grew one entry per DATA frame.
    #[test]
    fn backlog_bounds_at_queue_size_and_squashes_the_tail() {
        let (sink, q) = armed(4, false);
        for i in 1..=20 {
            sink.push(data(&["a"], (i, 0, 0)), untracked());
        }
        let (n_squash, max_queue, n_queue) = q.counters();
        assert_eq!(n_queue, 4, "the backlog must stop at queueSize");
        assert_eq!(max_queue, 4, "and must never have been deeper");
        assert_eq!(n_squash, 16, "every frame past the bound is one squash");
    }

    /// The squash is `Value::assign`: the surviving tail carries the union
    /// of the merged frames' changed leaves. A last-wins squash would drop
    /// `a` and `b` here.
    #[test]
    fn the_squashed_tail_carries_the_union_of_the_merged_leaves() {
        let (sink, q) = armed(1, false);
        sink.push(data(&["a"], (1, 0, 0)), untracked());
        sink.push(data(&["b"], (0, 2, 0)), untracked());
        sink.push(data(&["c"], (0, 0, 3)), untracked());
        assert_eq!(q.counters(), (2, 1, 1));
        let (f, _) = q.inner.lock().q.pop_front().expect("one entry");
        let (changed, a, b, c) = read(&f);
        assert_eq!(
            changed,
            vec!["a".to_string(), "b".to_string(), "c".to_string()]
        );
        assert_eq!((a, b, c), (1, 2, 3));
    }

    /// pvxs `emplace_back`s the terminal unconditionally
    /// (`clientmon.cpp:701-707`). A FINISH must never be squashed away by
    /// a later post, and a DATA must never be squashed ONTO a FINISH.
    #[test]
    fn a_control_frame_is_appended_past_the_bound_and_never_squashed() {
        let (sink, q) = armed(2, false);
        sink.push(data(&["a"], (1, 0, 0)), untracked());
        sink.push(data(&["a"], (2, 0, 0)), untracked());
        sink.push(frame(0x10, Vec::new()), untracked()); // FINISH, queue already full
        sink.push(data(&["a"], (3, 0, 0)), untracked()); // tail is the FINISH
        assert_eq!(q.counters().0, 0);
        let g = q.inner.lock();
        assert_eq!(g.q.len(), 4, "the FINISH and the post-FINISH DATA append");
        assert_eq!(g.q[2].0.payload[4], 0x10, "the FINISH survives in place");
    }

    /// pvxs disables the squash under `pipeline` (`clientmon.cpp:686`) —
    /// the credit window is the bound there, and squashing would drop
    /// updates the client has already ACK'd room for.
    #[test]
    fn pipeline_disables_the_squash() {
        let (sink, q) = armed(2, true);
        for i in 1..=6 {
            sink.push(data(&["a"], (i, 0, 0)), untracked());
        }
        let (n_squash, _, n_queue) = q.counters();
        assert_eq!((n_squash, n_queue), (0, 6));
    }

    /// Dropping the routing slot ends the consumer, exactly as dropping an
    /// `mpsc::UnboundedSender` did — `unregister_ioid`, the channel-destroy
    /// sweep and the reader's `by_ioid.clear()` all rely on it. Queued
    /// frames drain first.
    #[epics_macros_rs::epics_test]
    async fn dropping_the_sink_drains_then_ends_recv() {
        let (sink, q) = armed(4, false);
        sink.push(data(&["a"], (1, 0, 0)), untracked());
        drop(sink);
        assert!(q.recv().await.is_some(), "queued frames drain first");
        assert!(q.recv().await.is_none(), "then the stream ends");
    }

    /// An unarmed backlog cannot merge, so it appends. Reachable only
    /// through a server that sends DATA before the INIT reply, which the
    /// drain loop rejects on that first frame.
    #[test]
    fn an_unarmed_backlog_appends_rather_than_merging() {
        let (sink, q) = MonitorSink::new(1, false);
        sink.push(data(&["a"], (1, 0, 0)), untracked());
        sink.push(data(&["b"], (0, 2, 0)), untracked());
        let (n_squash, _, n_queue) = q.counters();
        assert_eq!((n_squash, n_queue), (0, 2));
    }

    /// A reply waits for the tickets issued before its point and for no
    /// ticket issued after it.
    #[test]
    fn a_point_waits_for_the_tickets_issued_before_it_only() {
        let fence = DeliveryFence::new();
        let before = fence.issue();
        let point = fence.point();
        let _after = fence.issue();
        let mut reached = std::pin::pin!(point.reached());
        assert!(!ready(reached.as_mut()));
        drop(before);
        assert!(ready(reached.as_mut()));
    }

    /// Subscriptions drain on their own tasks, so tickets release out of
    /// order; a younger release does not let the point past an older one.
    #[test]
    fn a_point_holds_until_its_oldest_ticket_releases() {
        let fence = DeliveryFence::new();
        let older = fence.issue();
        let younger = fence.issue();
        let mut reached = std::pin::pin!(fence.point().reached());
        drop(younger);
        assert!(!ready(reached.as_mut()));
        drop(older);
        assert!(ready(reached.as_mut()));
    }

    #[derive(Default)]
    struct Woken(std::sync::atomic::AtomicBool);

    impl std::task::Wake for Woken {
        fn wake(self: Arc<Self>) {
            self.0.store(true, std::sync::atomic::Ordering::SeqCst);
        }
    }

    /// A ticket's turn comes once every older ticket releases, in any
    /// order, and the release that makes it the oldest wakes it; a younger
    /// release does not. Revert-verify: waking only the points fails it.
    #[test]
    fn a_turn_comes_when_every_older_ticket_releases() {
        let fence = DeliveryFence::new();
        let older = fence.issue();
        let middle = fence.issue();
        let last = fence.issue();
        let woken = Arc::new(Woken::default());
        let waker = Waker::from(woken.clone());
        let mut turn = std::pin::pin!(last.turn());
        let mut poll = || {
            turn.as_mut()
                .poll(&mut std::task::Context::from_waker(&waker))
                .is_ready()
        };
        assert!(!poll());
        drop(middle);
        assert!(!woken.0.swap(false, std::sync::atomic::Ordering::SeqCst));
        assert!(!poll());
        drop(older);
        assert!(woken.0.swap(false, std::sync::atomic::Ordering::SeqCst));
        assert!(poll());
    }

    /// A squash releases the merged frame's ticket and the tail keeps its
    /// own, the older, so a reply routed between the two still waits for
    /// the tail. Revert-verify: putting the merged frame's ticket on the
    /// tail fails it.
    #[epics_macros_rs::epics_test]
    async fn a_squash_keeps_the_tails_ticket() {
        let fence = DeliveryFence::new();
        let (sink, q) = armed(1, false);
        sink.push(data(&["a"], (1, 0, 0)), fence.issue());
        let mut reached = std::pin::pin!(fence.point().reached());
        sink.push(data(&["b"], (0, 2, 0)), fence.issue());
        assert_eq!(q.counters().0, 1, "the second frame squashed");
        assert!(!ready(reached.as_mut()));
        let (_, delivered) = q.recv().await.expect("the merged tail");
        assert!(!ready(reached.as_mut()), "taken is not yet handed on");
        drop(delivered);
        assert!(ready(reached.as_mut()));
    }

    /// A drain loop that ends leaves nothing for a reply to wait on: what
    /// it never took, and what is routed to its still-registered slot
    /// afterwards, is discarded.
    #[test]
    fn dropping_the_stream_discards_its_tickets() {
        let fence = DeliveryFence::new();
        let (sink, q) = armed(4, false);
        sink.push(data(&["a"], (1, 0, 0)), fence.issue());
        let mut reached = std::pin::pin!(fence.point().reached());
        assert!(!ready(reached.as_mut()));
        drop(q);
        assert!(ready(reached.as_mut()));
        sink.push(data(&["a"], (2, 0, 0)), fence.issue());
        assert!(fence.tickets.lock().outstanding.is_empty());
    }
}
