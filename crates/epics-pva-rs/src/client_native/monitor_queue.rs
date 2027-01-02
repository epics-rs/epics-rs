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
//! From its cycle's START on, a backlog's frames are handed on by its
//! circuit's [`DeliveryFence`]: one task on the client's callback thread that
//! runs each cycle's [`Deliver`] step in the order the reader routed the
//! frames, woken once per read, and that a reply routed after a frame waits
//! on. No merge crosses such a reply: it would reach the subscriber after a
//! newer update. So with `n` replies waiting, up to `n + 1` updates stand
//! where `queueSize` is less.

use std::collections::{BTreeMap, VecDeque};
use std::sync::atomic::{AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Weak};
use std::task::{Context, Poll, Waker};

use epics_base_rs::runtime::background::JoinFuture;
use epics_base_rs::runtime::task::Reactor;
use parking_lot::Mutex;
use tokio::sync::{Notify, oneshot};

use crate::decode::Frame;
use crate::proto::PvaHeader;
use crate::pvdata::FieldDesc;
use crate::pvdata::monitor_squash::{MonitorBody, Squashed, squash_monitor_bodies};

use super::channel::{Channel, ClientThread, ThreadWork};
use super::server_conn::Reply;

/// Offset of the MONITOR body (`changed | value | overrun`) inside an
/// application frame payload: `ioid` (4) + `subcmd` (1).
const BODY_AT: usize = 5;

/// The payload bytes that may wait in a backlog longer than its `queueSize`.
/// Without it a slow reader of 8 MB images would hold as many as its depth.
const LONG_BACKLOG_BYTES: usize = 1 << 20;

/// The places past their `queueSize` that all backlogs of a client have
/// together. Its replies wait on the callbacks of the updates before them, so
/// without this bound a lasting overload makes every get and put time out.
const CLIENT_PLACES: usize = 1024;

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

/// How many of its [`CLIENT_PLACES`] a client's backlogs have taken.
#[derive(Default)]
pub(super) struct PlacesTaken(AtomicUsize);

/// A queue longer than its `limit`, as its subscriber asked for.
struct Long {
    /// How long it may get while all that waits is within
    /// [`LONG_BACKLOG_BYTES`]. The server never learns it.
    depth: usize,
    /// Its share of `client`'s [`PlacesTaken`].
    taken: usize,
    client: Arc<ThreadWork>,
}

impl Long {
    /// Takes a place of the client's, if one is left.
    fn take_place(&mut self) -> bool {
        let count = &self.client.places.0;
        let taken = count
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |n| {
                (n < CLIENT_PLACES).then_some(n + 1)
            })
            .is_ok();
        self.taken += usize::from(taken);
        taken
    }

    /// Gives back what a queue `past` its `limit` no longer needs.
    fn keep(&mut self, past: usize) {
        if let Some(back @ 1..) = self.taken.checked_sub(past) {
            self.client.places.0.fetch_sub(back, Ordering::Relaxed);
            self.taken = past;
        }
    }
}

impl Drop for Long {
    fn drop(&mut self) {
        self.keep(0);
    }
}

struct Inner {
    /// Each frame with the number of its entry in the fence, 0 without.
    q: VecDeque<(u64, Frame)>,
    /// pvxs `MonitorOp::queueSize` (`clientmon.cpp:52`, set from
    /// `record._options.queueSize` at `:763-766`).
    limit: usize,
    long: Option<Long>,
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
    taker: Taker,
    life: Life,
}

/// Who takes a backlog's frames.
enum Taker {
    /// The cycle's own task, until its START: the INIT reply.
    Cycle,
    /// The circuit's [`DeliveryFence`], from START on, through the step
    /// attached then.
    Fence,
}

/// Which ends of a backlog are still there.
enum Life {
    Open,
    /// The routing slot is gone: nothing more arrives.
    Closed,
    /// The cycle is gone: what it never took is discarded, and so is what
    /// arrives later.
    Abandoned,
    /// The subscriber stopped: what the step never took is discarded, and
    /// the step is told once the fence reaches it.
    Cancelled,
}

impl Inner {
    /// Every change to `q` ends here, under the lock that made it.
    fn publish_depth(&mut self) {
        if let Some(long) = &mut self.long {
            long.keep(self.q.len().saturating_sub(self.limit));
        }
        if let Some(armed) = &self.armed {
            armed
                .counters
                .depth
                .store(self.q.len() as u32, Ordering::Relaxed);
        }
    }

    /// `true` when `frame` took the place `at`; `false` when it merged into
    /// the tail, whose place is older, so a reply routed after either still
    /// waits for the merge. A consumer that `waits` is behind no update, so
    /// nothing merges for it.
    fn push(&mut self, at: u64, frame: Frame, waits: bool, replies: &Replies) -> bool {
        let last = self.q.len();
        let full = last >= self.limit
            && is_data(&frame)
            && !self.pipeline
            && !waits
            && !self.lengthened(&frame);
        self.q.push_back((at, frame));
        if !full {
            return true;
        }
        // An older pair is there for sure once the pairs outnumber the replies.
        let pairs = if last > replies.len() { last } else { 1 };
        let pair = (1..=last).rev().take(pairs).find(|&i| {
            let parted = self.q[i - 1].0..self.q[i].0;
            replies.range(parted).next().is_none()
        });
        !pair.is_some_and(|i| self.merge_into(i - 1) && i == last)
    }

    /// Takes `frame` a place past `limit`, if it may have one.
    fn lengthened(&mut self, frame: &Frame) -> bool {
        let Some(long) = &mut self.long else {
            return false;
        };
        let waiting = self.q.iter().map(|(_, f)| f.payload.len());
        self.q.len() < long.depth
            && waiting.sum::<usize>() + frame.payload.len() <= LONG_BACKLOG_BYTES
            && long.take_place()
    }

    /// Merges the frame behind `i` into the one at `i`.
    ///
    /// pvxs squashes onto `queue.back()` only when that entry holds a value
    /// (`mon->queue.back().val`); a control frame is not assignable, and
    /// neither is a body we cannot decode. Those stay apart, and the queue
    /// converges on the next update that can merge.
    fn merge_into(&mut self, i: usize) -> bool {
        let Some(Armed { intro, counters }) = &self.armed else {
            return false;
        };
        let (older, newer) = (&self.q[i].1, &self.q[i + 1].1);
        if !is_data(older) || !is_data(newer) {
            return false;
        }
        let [prior, next] = [older, newer].map(|frame| MonitorBody {
            bytes: &frame.payload[BODY_AT..],
            order: frame.order(),
        });
        let body = match squash_monitor_bodies(intro, prior, next, newer.order()) {
            Ok(Squashed::Newer) => None,
            Ok(Squashed::Body(body)) => Some(body),
            Err(reason) => {
                // A malformed body cannot be merged. Deliver it: the drain
                // loop's own decode faults it and resets the circuit, which
                // is what pvxs does with a monitor message that is not good
                // (`clientmon.cpp:596`). Swallowing it here would hide an
                // upstream wire fault behind a squash.
                tracing::debug!(%reason, "monitor squash skipped — malformed body");
                return false;
            }
        };
        counters.n_squash.fetch_add(1, Ordering::Relaxed);
        let (_, mut merged) = self.q.remove(i + 1).expect("a frame behind `i`");
        if let Some(body) = body {
            let mut payload = Vec::with_capacity(BODY_AT + body.len());
            payload.extend_from_slice(&merged.payload[..BODY_AT]);
            payload.extend_from_slice(&body);
            merged.header = PvaHeader::application(
                true,
                merged.order(),
                merged.header.command,
                payload.len() as u32,
            );
            merged.payload = payload.into();
        }
        self.q[i].1 = merged;
        true
    }
}

/// One cycle's per-frame step, attached to its backlog from START until the
/// cycle ends, and run by the circuit's [`DeliveryFence`] on the client's
/// callback thread.
pub(crate) trait Deliver: Send {
    /// Hands `frame` on; `false` once the cycle has ended, which detaches
    /// the step.
    fn deliver(&mut self, frame: &Frame) -> bool;

    /// The routing slot closed behind the last frame handed on: the cycle
    /// has lost its circuit.
    fn closed(&mut self);

    /// The subscriber stopped the cycle ([`MonitorBacklog::cancel`]).
    fn cancelled(&mut self);
}

/// What the fence takes for one ready entry.
enum Next {
    Frame(Frame),
    Closed,
    Abandoned,
    Cancelled,
}

/// Bounded, tail-squashing backlog for one MONITOR IOID. Its fence is held by
/// its two ends, not here: the fence holds the backlogs it has entries for.
pub(crate) struct MonitorBacklog {
    inner: Mutex<Inner>,
    /// Wakes the cycle's task while it waits for the INIT reply.
    notify: Notify,
    step: Mutex<Option<Box<dyn Deliver>>>,
}

impl MonitorBacklog {
    fn new(limit: usize, pipeline: bool) -> Self {
        Self {
            inner: Mutex::new(Inner {
                q: VecDeque::new(),
                limit: limit.max(1),
                long: None,
                pipeline,
                armed: None,
                taker: Taker::Cycle,
                life: Life::Open,
            }),
            notify: Notify::new(),
            step: Mutex::new(None),
        }
    }

    /// Lets small updates wait `depth` deep, if that is more than `limit`,
    /// while `client` has places left.
    pub(crate) fn lengthen(&self, depth: usize, client: Arc<ThreadWork>) {
        let mut g = self.inner.lock();
        g.long = (depth > g.limit).then(|| Long {
            depth,
            taken: 0,
            client,
        });
    }

    /// Install the INIT reply's introspection and the counters this cycle
    /// adds to. Until this runs the queue cannot merge (see
    /// [`Inner::armed`]).
    pub(crate) fn arm(&self, intro: Arc<FieldDesc>, counters: Arc<MonitorCounters>) {
        let mut g = self.inner.lock();
        g.armed = Some(Armed { intro, counters });
        g.publish_depth();
    }

    /// Producer side, called from the connection reader task. A frame that
    /// takes a place of its own while the fence takes this backlog's frames
    /// is the fence's next entry; the reader wakes the fence once the read
    /// is routed. While the fence's task waits for that wake, the read's
    /// frames all take places of their own: pvxs hands each update to its
    /// callback as it routes it (`clientmon.cpp:756`), so only a consumer
    /// still busy with earlier updates is behind.
    fn push(self: &Arc<Self>, frame: Frame, fence: &DeliveryFence) {
        let mut g = self.inner.lock();
        if !matches!(g.life, Life::Open) {
            return;
        }
        match g.taker {
            Taker::Fence => {
                let mut ready = fence.ready.lock();
                let (at, waits) = (ready.appended + 1, ready.parked.is_some());
                if g.push(at, frame, waits, &ready.replies) {
                    ready.append(Arc::clone(self));
                }
            }
            Taker::Cycle => {
                g.push(0, frame, false, &Replies::new());
            }
        }
        g.publish_depth();
        if let Some(armed) = &g.armed {
            armed
                .counters
                .max_queue
                .fetch_max(g.q.len() as u32, Ordering::Relaxed);
        }
        if let Taker::Cycle = g.taker {
            drop(g);
            self.notify.notify_one();
        }
    }

    /// End of stream: the cycle's next [`Self::recv`] returns `None`, or,
    /// once a step is attached, the step is told after what is queued.
    fn close(self: &Arc<Self>, fence: &DeliveryFence) {
        let mut g = self.inner.lock();
        if !matches!(g.life, Life::Open) {
            return;
        }
        g.life = Life::Closed;
        match g.taker {
            Taker::Fence => {
                fence.append(Arc::clone(self));
                drop(g);
                fence.flush();
            }
            Taker::Cycle => {
                drop(g);
                self.notify.notify_one();
            }
        }
    }

    /// The subscriber stopped: what is queued is discarded, and the step is
    /// told after the frame the fence may be handing it now, so no update of
    /// the cycle reaches the subscriber after the end.
    fn cancel(self: &Arc<Self>, fence: &DeliveryFence) {
        let queued = {
            let mut g = self.inner.lock();
            if !matches!(g.life, Life::Open | Life::Closed) {
                return;
            }
            g.life = Life::Cancelled;
            let queued = std::mem::take(&mut g.q);
            g.publish_depth();
            match g.taker {
                Taker::Fence => {
                    fence.append(Arc::clone(self));
                }
                Taker::Cycle => self.notify.notify_one(),
            }
            queued
        };
        drop(queued);
        fence.flush();
    }

    /// The cycle is gone: what it never took, and what arrives later, is
    /// discarded, and its step is never run again.
    fn abandon(&self) {
        let queued = {
            let mut g = self.inner.lock();
            g.life = Life::Abandoned;
            let queued = std::mem::take(&mut g.q);
            g.publish_depth();
            queued
        };
        drop(queued);
        // A step the fence is running is dropped by the fence instead.
        let step = self.step.try_lock().and_then(|mut s| s.take());
        drop(step);
    }

    /// From now on the circuit's fence hands this backlog's frames to `step`,
    /// those already queued first. Called before START, so no update can have
    /// arrived for the cycle's task to take.
    fn attach(self: &Arc<Self>, step: Box<dyn Deliver>, fence: &DeliveryFence) {
        *self.step.lock() = Some(step);
        let mut g = self.inner.lock();
        g.taker = Taker::Fence;
        for queued in &mut g.q {
            queued.0 = fence.append(Arc::clone(self));
        }
        if matches!(g.life, Life::Closed) {
            fence.append(Arc::clone(self));
        }
        drop(g);
        fence.flush();
    }

    /// The ready entry numbered `at`: the oldest frame, handed to the step,
    /// unless a merge has left this entry none.
    fn hand_on(&self, at: u64) {
        let next = {
            let mut g = self.inner.lock();
            if g.q.front().is_some_and(|oldest| oldest.0 > at) {
                return;
            }
            let frame = g.q.pop_front().map(|(_, frame)| frame);
            if frame.is_some() {
                g.publish_depth();
            }
            match (frame, &g.life) {
                (_, Life::Abandoned) => Next::Abandoned,
                (_, Life::Cancelled) => Next::Cancelled,
                (Some(frame), _) => Next::Frame(frame),
                (None, Life::Closed) => Next::Closed,
                (None, Life::Open) => return,
            }
        };
        let mut slot = self.step.lock();
        let Some(step) = slot.as_mut() else {
            return;
        };
        let ended = match next {
            Next::Frame(frame) => {
                // The cycle may have gone while its callback ran.
                !step.deliver(&frame) || matches!(self.inner.lock().life, Life::Abandoned)
            }
            Next::Closed => {
                step.closed();
                true
            }
            Next::Cancelled => {
                step.cancelled();
                true
            }
            Next::Abandoned => true,
        };
        if ended {
            let step = slot.take();
            drop(slot);
            drop(step);
        }
    }

    /// Pop the oldest frame, waiting for one: the cycle's task takes the
    /// INIT reply this way. `None` once the backlog is closed AND drained,
    /// matching an `mpsc::UnboundedReceiver` whose senders have dropped.
    ///
    /// Cancel-safe: the waiter is registered before the queue is
    /// inspected, so a frame pushed in between cannot be missed, and
    /// `Notify::notify_one` stores a permit when no waiter is parked.
    pub(crate) async fn recv(&self) -> Option<Frame> {
        loop {
            let notified = self.notify.notified();
            tokio::pin!(notified);
            {
                let mut g = self.inner.lock();
                if let Some((_, f)) = g.q.pop_front() {
                    g.publish_depth();
                    return Some(f);
                }
                if !matches!(g.life, Life::Open) {
                    return None;
                }
            }
            notified.await;
        }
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
pub(crate) struct MonitorSink {
    backlog: Arc<MonitorBacklog>,
    fence: Arc<DeliveryFence>,
}

impl MonitorSink {
    /// A backlog whose frames `fence`, its circuit's, hands on once a step
    /// is attached.
    pub(crate) fn new(
        limit: usize,
        pipeline: bool,
        fence: &Arc<DeliveryFence>,
    ) -> (Self, MonitorStream) {
        let backlog = Arc::new(MonitorBacklog::new(limit, pipeline));
        let stream = MonitorStream {
            backlog: Arc::clone(&backlog),
            fence: Arc::clone(fence),
        };
        let fence = Arc::clone(fence);
        (Self { backlog, fence }, stream)
    }

    pub(crate) fn push(&self, frame: Frame) {
        self.backlog.push(frame, &self.fence);
    }
}

impl Drop for MonitorSink {
    fn drop(&mut self) {
        self.backlog.close(&self.fence);
    }
}

/// Consumer handle, owned by the subscription's cycle. Dropping it abandons
/// the backlog, so a cycle that ends on any path leaves no step running and
/// nothing queued for a reply to wait on.
pub(crate) struct MonitorStream {
    backlog: Arc<MonitorBacklog>,
    fence: Arc<DeliveryFence>,
}

impl MonitorStream {
    /// See [`MonitorBacklog::attach`]; `on` runs the circuit's fence, if it
    /// is not running yet.
    pub(crate) fn attach(&self, step: Box<dyn Deliver>, on: &DeliveryTask) {
        on.run_fence(&self.fence);
        self.backlog.attach(step, &self.fence);
    }

    /// See [`MonitorBacklog::cancel`].
    pub(crate) fn cancel(&self) {
        self.backlog.cancel(&self.fence);
    }

    #[cfg(test)]
    pub(crate) fn attach_unrun(&self, step: Box<dyn Deliver>) {
        self.backlog.attach(step, &self.fence);
    }
}

impl std::ops::Deref for MonitorStream {
    type Target = MonitorBacklog;

    fn deref(&self) -> &MonitorBacklog {
        &self.backlog
    }
}

impl Drop for MonitorStream {
    fn drop(&mut self) {
        self.backlog.abandon();
    }
}

/// A client's callback thread, held by the task that drains a subscription
/// there: the only place a monitor callback runs. Replies wait on the
/// callbacks of the updates routed before them, so a callback run by the
/// caller's own future would stall every reply that caller awaits; pvxs runs
/// the callbacks on its client worker for the same reason.
pub(crate) struct DeliveryTask {
    thread: Arc<ClientThread>,
    reactor: Reactor,
}

impl DeliveryTask {
    /// Spawn `drain` on `channel`'s client callback thread, handing it the
    /// thread, with the channel's reactor still the one its timers and
    /// sockets use. That thread is neither a runtime worker nor one a
    /// circuit's reader, writer or heartbeat runs on, so a callback that
    /// blocks stalls its client's other deliveries but no circuit's I/O nor
    /// the runtime's I/O and time drivers. Fails if that thread cannot start
    /// or its client closed.
    pub(crate) fn spawn<D, Fut>(
        channel: &Channel,
        drain: D,
    ) -> crate::error::PvaResult<JoinFuture<Fut::Output>>
    where
        D: FnOnce(DeliveryTask) -> Fut,
        Fut: std::future::Future + Send + 'static,
        Fut::Output: Send + 'static,
    {
        let thread = channel.callbacks()?;
        let on = DeliveryTask {
            thread: Arc::clone(&thread),
            reactor: channel.reactor().clone(),
        };
        Ok(thread.spawn(channel.reactor(), drain(on)))
    }

    pub(crate) fn work(&self) -> Arc<ThreadWork> {
        self.thread.work()
    }

    /// Starts `fence`'s task on this thread, once.
    fn run_fence(&self, fence: &Arc<DeliveryFence>) {
        if std::mem::replace(&mut fence.ready.lock().started, true) {
            return;
        }
        let task = deliver_ready(Arc::downgrade(fence), self.work());
        drop(self.thread.spawn_unawaited(&self.reactor, task));
    }
}

/// A circuit's monitor delivery: one task on the client's callback thread
/// hands every attached backlog's frames to its step in the order the
/// reader routed them, as pvxs runs every op's callbacks on one loop thread
/// in wire order. The reader appends an entry per frame it queues and wakes
/// the task once per read, not per frame; the task takes every entry at once,
/// handing each on in the order appended. A reply
/// routed after an entry waits until the task has handed it on.
pub(crate) struct DeliveryFence {
    ready: Mutex<Ready>,
    progress: Progress,
}

struct Progress {
    /// Entries handed on, every one in the order appended.
    handed: AtomicU64,
    /// The lowest point a reply waits for since `released` last woke the
    /// replies; `u64::MAX` while none does.
    awaited: AtomicU64,
    released: Notify,
}

/// A fence as a [`FencePoint`] holds it: kept alive, its queue unnamed.
trait Fence: Send + Sync {
    fn progress(&self) -> &Progress;
    fn leave(&self, at: u64);
}

impl Fence for DeliveryFence {
    fn progress(&self) -> &Progress {
        &self.progress
    }

    fn leave(&self, at: u64) {
        leave(&mut self.ready.lock().replies, at);
    }
}

/// How many replies wait behind the entry of each number: each has its
/// [`Place`], or stands in [`Ready::waiting`].
type Replies = BTreeMap<u64, usize>;

fn leave(replies: &mut Replies, at: u64) {
    if let Some(left) = replies.get_mut(&at) {
        *left -= 1;
        if *left == 0 {
            replies.remove(&at);
        }
    }
}

/// A reply not sent yet: its caller is woken once the entry `at` is handed on.
struct Waiting {
    at: u64,
    frame: Frame,
    to: oneshot::Sender<Reply>,
}

#[derive(Default)]
struct Ready {
    entries: VecDeque<Arc<MonitorBacklog>>,
    appended: u64,
    replies: Replies,
    /// In wire order.
    waiting: VecDeque<Waiting>,
    /// How many of `waiting` there may be before those whose caller has gone
    /// are dropped from it.
    sweep_at: usize,
    /// One taken from `waiting` is being sent: a later one goes behind it.
    sending: bool,
    /// The task, while it waits for entries.
    parked: Option<Waker>,
    started: bool,
}

impl Ready {
    fn append(&mut self, backlog: Arc<MonitorBacklog>) -> u64 {
        self.entries.push_back(backlog);
        self.appended += 1;
        self.appended
    }

    fn wait(&mut self, reply: Waiting) {
        if self.waiting.len() >= self.sweep_at {
            self.waiting.retain(|gone| {
                let kept = !gone.to.is_closed();
                if !kept {
                    leave(&mut self.replies, gone.at);
                }
                kept
            });
            self.sweep_at = 2 * self.waiting.len().max(2);
        }
        *self.replies.entry(reply.at).or_default() += 1;
        self.waiting.push_back(reply);
    }
}

impl DeliveryFence {
    pub(crate) fn new() -> Arc<Self> {
        Arc::new(Self {
            ready: Mutex::new(Ready::default()),
            progress: Progress {
                handed: AtomicU64::new(0),
                awaited: AtomicU64::new(u64::MAX),
                released: Notify::new(),
            },
        })
    }

    fn append(&self, backlog: Arc<MonitorBacklog>) -> u64 {
        self.ready.lock().append(backlog)
    }

    /// Wakes the task if entries wait for it: once per read.
    pub(crate) fn flush(&self) {
        let parked = {
            let mut r = self.ready.lock();
            if r.entries.is_empty() {
                return;
            }
            r.parked.take()
        };
        if let Some(task) = parked {
            task.wake();
        }
    }

    /// The place of a reply the reader routes now: behind every entry
    /// appended so far.
    pub(crate) fn point(self: &Arc<Self>) -> FencePoint {
        let mut ready = self.ready.lock();
        let at = ready.appended;
        if self.progress.handed.load(Ordering::Acquire) >= at {
            return FencePoint(None);
        }
        *ready.replies.entry(at).or_default() += 1;
        drop(ready);
        FencePoint(Some(Arc::new(Place {
            fence: self.clone(),
            at,
        })))
    }

    /// Wakes the caller behind `to` with `frame`, once every entry appended so
    /// far is handed on.
    pub(super) fn wake_behind(&self, frame: Frame, to: oneshot::Sender<Reply>) {
        let mut ready = self.ready.lock();
        let at = ready.appended;
        let sent = ready.waiting.is_empty() && !ready.sending;
        if !sent || self.progress.handed.load(Ordering::Acquire) < at {
            return ready.wait(Waiting { at, frame, to });
        }
        drop(ready);
        let _ = to.send(Reply::new(frame, FencePoint::default()));
    }

    /// Sends every reply that waited for an entry up to `handed`.
    fn wake_due(&self, handed: u64) {
        let mut ready = self.ready.lock();
        while ready.waiting.front().is_some_and(|next| next.at <= handed) {
            let Waiting { at, frame, to } = ready.waiting.pop_front().expect("the front");
            leave(&mut ready.replies, at);
            ready.sending = true;
            drop(ready);
            let _ = to.send(Reply::new(frame, FencePoint::default()));
            ready = self.ready.lock();
        }
        ready.sending = false;
    }

    /// Every entry appended so far into `batch`, or the task's waker kept
    /// until there is one.
    fn take(&self, batch: &mut VecDeque<Arc<MonitorBacklog>>, cx: &mut Context<'_>) -> Poll<()> {
        let mut r = self.ready.lock();
        if r.entries.is_empty() {
            if !r.parked.as_ref().is_some_and(|w| w.will_wake(cx.waker())) {
                r.parked = Some(cx.waker().clone());
            }
            return Poll::Pending;
        }
        r.parked = None;
        std::mem::swap(&mut r.entries, batch);
        Poll::Ready(())
    }

    /// One poll of the task: the entries appended so far handed on, then the
    /// task parked, or queued again behind the thread's other tasks when the
    /// reader appended more meanwhile.
    fn hand_on_once(
        &self,
        batch: &mut VecDeque<Arc<MonitorBacklog>>,
        work: &ThreadWork,
        cx: &mut Context<'_>,
    ) {
        if self.take(batch, cx).is_pending() {
            return;
        }
        self.hand_on(batch, work);
        let mut r = self.ready.lock();
        if r.entries.is_empty() {
            r.parked = Some(cx.waker().clone());
        } else {
            drop(r);
            cx.waker().wake_by_ref();
        }
    }

    fn hand_on(&self, batch: &mut VecDeque<Arc<MonitorBacklog>>, work: &ThreadWork) {
        for backlog in batch.drain(..) {
            let progress = &self.progress;
            let at = progress.handed.load(Ordering::Relaxed) + 1;
            backlog.hand_on(at);
            work.callback_returned();
            progress.handed.store(at, Ordering::SeqCst);
            if at >= progress.awaited.load(Ordering::SeqCst) {
                progress.awaited.store(u64::MAX, Ordering::SeqCst);
                progress.released.notify_waiters();
            }
            self.wake_due(at);
        }
    }

    /// An update read now, which waits for [`Self::hand_on_ready`].
    #[cfg(test)]
    pub(crate) fn hold_an_update(self: &Arc<Self>) -> MonitorStream {
        struct Update;
        impl Deliver for Update {
            fn deliver(&mut self, _: &Frame) -> bool {
                true
            }
            fn closed(&mut self) {}
            fn cancelled(&mut self) {}
        }
        let (sink, monitor) = MonitorSink::new(1, false, self);
        monitor.attach_unrun(Box::new(Update));
        let order = crate::proto::ByteOrder::Little;
        let command = crate::proto::Command::Monitor.code();
        sink.push(Frame {
            header: crate::proto::PvaHeader::application(true, order, command, 0),
            payload: bytes::Bytes::new(),
        });
        monitor
    }

    /// Hands on every entry appended so far, as the task does once woken.
    #[cfg(test)]
    pub(crate) fn hand_on_ready(&self) {
        let mut batch = std::mem::take(&mut self.ready.lock().entries);
        self.hand_on(&mut batch, &ThreadWork::default());
    }
}

/// A dropped fence ends its task, which holds it only while it hands on.
impl Drop for DeliveryFence {
    fn drop(&mut self) {
        if let Some(task) = self.ready.get_mut().parked.take() {
            task.wake();
        }
    }
}

async fn deliver_ready(fence: Weak<DeliveryFence>, work: Arc<ThreadWork>) {
    let mut batch = VecDeque::new();
    std::future::poll_fn(|cx| match fence.upgrade() {
        Some(f) => {
            f.hand_on_once(&mut batch, &work, cx);
            Poll::Pending
        }
        None => Poll::Ready(()),
    })
    .await
}

/// A reply's place in its connection's [`DeliveryFence`]; `None` when no
/// entry was waiting to be handed on as it was routed.
#[derive(Clone, Default)]
pub(crate) struct FencePoint(Option<Arc<Place>>);

/// Behind the entry appended as number `at`, until dropped.
struct Place {
    fence: Arc<dyn Fence>,
    at: u64,
}

impl Drop for Place {
    fn drop(&mut self) {
        self.fence.leave(self.at);
    }
}

impl FencePoint {
    /// The later of two places, `next` told of after this one: on another
    /// fence it is the newer circuit's.
    pub(crate) fn later(self, next: Self) -> Self {
        match (&self.0, &next.0) {
            (_, None) => self,
            (Some(a), Some(b)) if Arc::ptr_eq(&a.fence, &b.fence) && a.at > b.at => self,
            _ => next,
        }
    }

    pub(crate) fn is_reached(&self) -> bool {
        self.0
            .as_ref()
            .is_none_or(|p| p.fence.progress().handed.load(Ordering::Acquire) >= p.at)
    }

    /// Once every entry appended before this point is handed on.
    pub(crate) async fn reached(self) {
        let Some(place) = self.0 else {
            return;
        };
        let (progress, at) = (place.fence.progress(), place.at);
        loop {
            let released = progress.released.notified();
            let mut released = std::pin::pin!(released);
            released.as_mut().enable();
            progress.awaited.fetch_min(at, Ordering::SeqCst);
            if progress.handed.load(Ordering::SeqCst) >= at {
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
    use crate::pvdata::{PvField, PvStructure, ScalarType, ScalarValue, TypedScalarArray};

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
        encode_pv_field_with_bitset(&value(v.0, v.1, v.2), &d, &changed, 0, ORDER, &mut body)
            .unwrap();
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

    fn armed_on(
        fence: &Arc<DeliveryFence>,
        limit: usize,
        pipeline: bool,
    ) -> (MonitorSink, MonitorStream) {
        let (sink, q) = MonitorSink::new(limit, pipeline, fence);
        q.arm(Arc::new(intro()), Arc::default());
        (sink, q)
    }

    fn armed(limit: usize, pipeline: bool) -> (MonitorSink, MonitorStream) {
        armed_on(&DeliveryFence::new(), limit, pipeline)
    }

    /// What a step was handed, in order, tagged with the step's name.
    #[derive(Clone, Default)]
    struct Log(Arc<Mutex<Vec<String>>>);

    impl Log {
        fn step(&self, name: &'static str) -> Box<dyn Deliver> {
            Box::new(Recorder {
                name,
                log: self.clone(),
                ends_after: usize::MAX,
            })
        }

        fn taken(&self) -> Vec<String> {
            std::mem::take(&mut *self.0.lock())
        }
    }

    struct Recorder {
        name: &'static str,
        log: Log,
        ends_after: usize,
    }

    impl Deliver for Recorder {
        fn deliver(&mut self, frame: &Frame) -> bool {
            let entry = match frame.payload.get(4) {
                Some(0x00) => {
                    let (_, a, b, c) = read(frame);
                    format!("{} {a}{b}{c}", self.name)
                }
                _ => format!("{} control", self.name),
            };
            self.log.0.lock().push(entry);
            self.ends_after -= 1;
            self.ends_after > 0
        }

        fn closed(&mut self) {
            self.log.0.lock().push(format!("{} closed", self.name));
        }

        fn cancelled(&mut self) {
            self.log.0.lock().push(format!("{} cancelled", self.name));
        }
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
            sink.push(data(&["a"], (i, 0, 0)));
        }
        let (n_squash, max_queue, n_queue) = q.counters();
        assert_eq!(n_queue, 4, "the backlog must stop at queueSize");
        assert_eq!(max_queue, 4, "and must never have been deeper");
        assert_eq!(n_squash, 16, "every frame past the bound is one squash");
    }

    /// The frames left after `updates` reached a lagging consumer.
    fn left_of(
        intro: &FieldDesc,
        limit: usize,
        depth: usize,
        updates: &[Frame],
    ) -> (Vec<bytes::Bytes>, (u64, u32, u32)) {
        left_for(&Arc::default(), intro, limit, depth, updates)
    }

    /// The same for a consumer of `client`'s.
    fn left_for(
        client: &Arc<ThreadWork>,
        intro: &FieldDesc,
        limit: usize,
        depth: usize,
        updates: &[Frame],
    ) -> (Vec<bytes::Bytes>, (u64, u32, u32)) {
        let (sink, q) = MonitorSink::new(limit, false, &DeliveryFence::new());
        q.lengthen(depth, Arc::clone(client));
        q.arm(Arc::new(intro.clone()), Arc::default());
        for update in updates {
            sink.push(update.clone());
        }
        let counted = q.counters();
        let left = std::mem::take(&mut q.inner.lock().q);
        (left.into_iter().map(|(_, f)| f.payload).collect(), counted)
    }

    /// Small updates wait as deep as the subscriber asked and then merge as
    /// in a queue of that `queueSize`, overrun marks included; a depth within
    /// `queueSize` changes nothing.
    #[test]
    fn small_updates_wait_to_the_local_depth_and_merge_there() {
        let updates: Vec<Frame> = (1..=70)
            .map(|i| {
                let own = ["a", "b", "c"][i as usize % 3];
                let mut body = data(&["a", own], (i, 2 * i, 3 * i)).payload[BODY_AT..].to_vec();
                assert_eq!(body.pop(), Some(0), "no overrun");
                marked_changed_bitset(&intro(), &[own.to_string()]).write_into(ORDER, &mut body);
                frame(0x00, body)
            })
            .collect();
        for n in [4, 5, 63, 64, 65, 70] {
            let long = left_of(&intro(), 4, 64, &updates[..n]);
            assert_eq!(long, left_of(&intro(), 64, 0, &updates[..n]), "{n} updates");
            assert_eq!(long.0.len(), n.min(64));
            for depth in [0, 3, 4] {
                let plain = left_of(&intro(), 4, depth, &updates[..n]);
                assert_eq!(plain, left_of(&intro(), 4, 4, &updates[..n]));
                assert_eq!(plain.0.len(), 4);
            }
        }
    }

    /// Past `queueSize` an update has its own place only while all that
    /// waits, itself included, is at most [`LONG_BACKLOG_BYTES`].
    #[test]
    fn large_updates_wait_no_deeper_than_queue_size() {
        let image = FieldDesc::ScalarArray(ScalarType::Byte);
        let holding = |elements: usize| {
            let array = PvField::ScalarArrayTyped(TypedScalarArray::Byte(vec![7; elements].into()));
            let mut changed = BitSet::new();
            changed.set(0);
            let mut body = Vec::new();
            changed.write_into(ORDER, &mut body);
            encode_pv_field_with_bitset(&array, &image, &changed, 0, ORDER, &mut body).unwrap();
            BitSet::new().write_into(ORDER, &mut body);
            frame(0x00, body)
        };
        let around = holding(1000).payload.len() - 1000;
        let sized = |bytes: usize| holding(bytes - around);
        let places = |updates: &[Frame]| left_of(&image, 4, 64, updates).0.len();

        let camera = vec![sized(8 << 20); 7];
        let held = left_of(&image, 4, 64, &camera);
        assert!(held == left_of(&image, 4, 0, &camera));
        assert_eq!(held.0.len(), 4);

        let (quarter, eighth) = (LONG_BACKLOG_BYTES / 4, LONG_BACKLOG_BYTES / 8);
        let mut updates = [quarter, quarter, quarter, eighth, eighth].map(sized);
        assert_eq!(places(&updates), 5, "the bound itself");
        updates[4] = sized(eighth + 1);
        assert_eq!(places(&updates), 4, "a byte more");

        let mut behind_small = vec![sized(1000); 10];
        behind_small.push(sized(8 << 20));
        assert_eq!(places(&behind_small), 10, "a large one behind small ones");
    }

    fn taken(client: &ThreadWork) -> usize {
        client.places.0.load(Ordering::Relaxed)
    }

    /// A monitor of `client`'s on a circuit of its own, `queueSize` 4, as
    /// deep as its client lets it, with `n` updates waiting.
    fn long(client: &Arc<ThreadWork>, n: usize) -> (MonitorSink, MonitorStream) {
        let (sink, q) = armed(4, false);
        q.lengthen(usize::MAX, Arc::clone(client));
        push_n(&sink, n);
        (sink, q)
    }

    fn push_n(sink: &MonitorSink, n: usize) {
        for i in 1..=n {
            sink.push(data(&["a"], (i as i32, 0, 0)));
        }
    }

    fn take_n(q: &MonitorStream, n: usize) {
        for _ in 0..n {
            assert!(ready(std::pin::pin!(q.recv())), "an entry waits");
        }
    }

    /// At 1,023 taken places a client's next update has its own; at 1,024
    /// it merges as at `queueSize`, until one is given back.
    #[test]
    fn the_monitors_of_a_client_share_their_places_past_queue_size() {
        let updates: Vec<Frame> = (1..=8).map(|i| data(&["a"], (i, 0, 0))).collect();
        let size_of = |client: &Arc<ThreadWork>| {
            let left = left_for(client, &intro(), 4, 64, &updates);
            (1..=8).find(|&size| left == left_of(&intro(), size, 0, &updates))
        };
        let client = Arc::default();
        let (sink, q) = long(&client, 4 + CLIENT_PLACES - 2);
        for (places_left, size) in [(2, 6), (1, 5), (0, 4)] {
            assert_eq!(taken(&client), CLIENT_PLACES - places_left);
            assert_eq!(size_of(&client), Some(size), "{places_left} places left");
            push_n(&sink, 1);
        }
        assert_eq!(taken(&client), CLIENT_PLACES);
        assert_eq!(
            q.counters().2 as usize,
            4 + CLIENT_PLACES,
            "the last merged"
        );
        assert_eq!(
            size_of(&Arc::default()),
            Some(8),
            "another client's monitor"
        );

        take_n(&q, 1);
        assert_eq!(size_of(&client), Some(5), "one given back");
        take_n(&q, CLIENT_PLACES - 2);
        assert_eq!(taken(&client), 1);
        assert_eq!(size_of(&client), Some(8));
    }

    /// The readers of a client's circuits take places at the same time.
    #[test]
    fn circuits_reading_at_once_take_no_place_twice() {
        let client = Arc::default();
        let queues: Vec<_> = (0..8).map(|_| long(&client, 4)).collect();
        std::thread::scope(|s| {
            for (sink, _) in &queues {
                s.spawn(|| push_n(sink, 500));
            }
        });
        let past: usize = queues
            .iter()
            .map(|(_, q)| q.counters().2 as usize - 4)
            .sum();
        assert_eq!((past, taken(&client)), (CLIENT_PLACES, CLIENT_PLACES));
        drop(queues);
        assert_eq!(taken(&client), 0);
    }

    /// Ten updates hold six places; each way the queue can empty gives them
    /// back while what is left of the monitor is still there.
    #[test]
    fn every_end_of_a_wait_gives_the_places_back() {
        fn handing_to(q: &MonitorStream, ends_after: usize) {
            q.attach_unrun(Box::new(Recorder {
                name: "q",
                log: Log::default(),
                ends_after,
            }));
        }
        type Left = (Option<MonitorSink>, Option<MonitorStream>);
        let ends: [(&str, fn(MonitorSink, MonitorStream) -> Left); 10] = [
            ("taken by the cycle", |sink, q| {
                take_n(&q, 10);
                (Some(sink), Some(q))
            }),
            ("handed to the step", |sink, q| {
                handing_to(&q, usize::MAX);
                q.fence.hand_on_ready();
                (Some(sink), Some(q))
            }),
            ("FINISH", |sink, q| {
                handing_to(&q, 11);
                sink.push(frame(0x10, Vec::new()));
                q.fence.hand_on_ready();
                (Some(sink), Some(q))
            }),
            ("the step ended first", |sink, q| {
                handing_to(&q, 1);
                q.fence.hand_on_ready();
                (Some(sink), Some(q))
            }),
            ("cancelled", |sink, q| {
                q.cancel();
                push_n(&sink, 10);
                (Some(sink), Some(q))
            }),
            ("cancelled with a step", |sink, q| {
                handing_to(&q, usize::MAX);
                q.cancel();
                (Some(sink), Some(q))
            }),
            ("the cycle gone", |sink, q| {
                drop(q);
                push_n(&sink, 10);
                (Some(sink), None)
            }),
            ("disconnected, then taken", |sink, q| {
                drop(sink);
                take_n(&q, 10);
                (None, Some(q))
            }),
            ("disconnected, then gone", |sink, q| {
                drop(sink);
                drop(q);
                (None, None)
            }),
            ("no longer than queueSize from now on", |sink, q| {
                q.lengthen(4, Arc::default());
                (Some(sink), Some(q))
            }),
        ];
        for (how, end) in ends {
            let client = Arc::default();
            let (sink, q) = long(&client, 10);
            assert_eq!(taken(&client), 6);
            let left = end(sink, q);
            assert_eq!(taken(&client), 0, "{how}");
            drop(left);
            assert_eq!(taken(&client), 0, "{how}, and dropped");
        }
    }

    /// Only an update that is past `queueSize` because its subscriber asked
    /// for it takes a place.
    #[test]
    fn a_monitor_that_is_no_longer_than_queue_size_takes_no_place() {
        let client = Arc::default();
        for (depth, pipeline, waiting) in
            [(None, false, 4), (Some(4), false, 4), (Some(64), true, 50)]
        {
            let (sink, q) = armed(4, pipeline);
            if let Some(depth) = depth {
                q.lengthen(depth, Arc::clone(&client));
            }
            push_n(&sink, 50);
            assert_eq!(q.counters().2, waiting);
            assert_eq!(taken(&client), 0, "depth {depth:?}, pipeline {pipeline}");
        }
    }

    /// The squash is `Value::assign`: the surviving tail carries the union
    /// of the merged frames' changed leaves. A last-wins squash would drop
    /// `a` and `b` here.
    #[test]
    fn the_squashed_tail_carries_the_union_of_the_merged_leaves() {
        let (sink, q) = armed(1, false);
        sink.push(data(&["a"], (1, 0, 0)));
        sink.push(data(&["b"], (0, 2, 0)));
        sink.push(data(&["c"], (0, 0, 3)));
        assert_eq!(q.counters(), (2, 1, 1));
        let (_, f) = q.inner.lock().q.pop_front().expect("one entry");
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
        sink.push(data(&["a"], (1, 0, 0)));
        sink.push(data(&["a"], (2, 0, 0)));
        sink.push(frame(0x10, Vec::new())); // FINISH, queue already full
        sink.push(data(&["a"], (3, 0, 0))); // tail is the FINISH
        assert_eq!(q.counters().0, 0);
        let g = q.inner.lock();
        assert_eq!(g.q.len(), 4, "the FINISH and the post-FINISH DATA append");
        assert_eq!(g.q[2].1.payload[4], 0x10, "the FINISH survives in place");
    }

    /// pvxs disables the squash under `pipeline` (`clientmon.cpp:686`) —
    /// the credit window is the bound there, and squashing would drop
    /// updates the client has already ACK'd room for.
    #[test]
    fn pipeline_disables_the_squash() {
        let (sink, q) = armed(2, true);
        for i in 1..=6 {
            sink.push(data(&["a"], (i, 0, 0)));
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
        sink.push(data(&["a"], (1, 0, 0)));
        drop(sink);
        assert!(q.recv().await.is_some(), "queued frames drain first");
        assert!(q.recv().await.is_none(), "then the stream ends");
    }

    /// An unarmed backlog cannot merge, so it appends. Reachable only
    /// through a server that sends DATA before the INIT reply, which the
    /// drain loop rejects on that first frame.
    #[test]
    fn an_unarmed_backlog_appends_rather_than_merging() {
        let (sink, q) = MonitorSink::new(1, false, &DeliveryFence::new());
        sink.push(data(&["a"], (1, 0, 0)));
        sink.push(data(&["b"], (0, 2, 0)));
        let (n_squash, _, n_queue) = q.counters();
        assert_eq!((n_squash, n_queue), (0, 2));
    }

    /// Frames of several subscriptions reach their steps in the order the
    /// reader routed them, each subscription's in its own order, and a reply
    /// routed after them waits until the last is handed on.
    #[test]
    fn a_fence_hands_frames_on_in_wire_order_then_releases_the_reply() {
        let fence = DeliveryFence::new();
        let log = Log::default();
        let (sink_a, a) = armed_on(&fence, 4, false);
        let (sink_b, b) = armed_on(&fence, 4, false);
        a.attach_unrun(log.step("a"));
        b.attach_unrun(log.step("b"));
        sink_a.push(data(&["a"], (1, 0, 0)));
        sink_b.push(data(&["a"], (2, 0, 0)));
        sink_a.push(data(&["a"], (3, 0, 0)));
        let mut reached = std::pin::pin!(fence.point().reached());
        sink_b.push(data(&["a"], (4, 0, 0)));
        assert!(!ready(reached.as_mut()));
        fence.hand_on_ready();
        assert_eq!(log.taken(), ["a 100", "b 200", "a 300", "b 400"]);
        assert!(ready(reached.as_mut()));
    }

    /// A reply is released as the fence passes its point, not once the rest
    /// of the batch's callbacks have run.
    #[test]
    fn a_reply_is_released_before_the_callbacks_behind_its_point() {
        struct Sees(Arc<Woken>, Arc<AtomicU32>);
        impl Deliver for Sees {
            fn deliver(&mut self, _: &Frame) -> bool {
                let woken = self.0.0.load(std::sync::atomic::Ordering::SeqCst);
                self.1.store(woken as u32, Ordering::SeqCst);
                true
            }
            fn closed(&mut self) {}
            fn cancelled(&mut self) {}
        }
        let fence = DeliveryFence::new();
        let woken = Arc::new(Woken::default());
        let seen = Arc::new(AtomicU32::new(0));
        let (sink_a, a) = armed_on(&fence, 4, false);
        let (sink_b, b) = armed_on(&fence, 4, false);
        a.attach_unrun(Log::default().step("a"));
        b.attach_unrun(Box::new(Sees(woken.clone(), seen.clone())));
        sink_a.push(data(&["a"], (1, 0, 0)));
        let mut reached = std::pin::pin!(fence.point().reached());
        sink_b.push(data(&["a"], (2, 0, 0)));
        let waker = Waker::from(woken.clone());
        assert!(
            reached
                .as_mut()
                .poll(&mut Context::from_waker(&waker))
                .is_pending()
        );
        fence.hand_on_ready();
        assert_eq!(
            seen.load(Ordering::SeqCst),
            1,
            "the reply was woken before the callback behind its point ran"
        );
        assert!(ready(reached.as_mut()));
    }

    /// A squash past the bound takes no place of its own: the merged tail is
    /// handed on once, at its own older place, and a reply routed after the
    /// merge waits for it.
    #[test]
    fn a_squash_adds_no_entry_and_the_merge_is_handed_on_at_the_tails_place() {
        let fence = DeliveryFence::new();
        let log = Log::default();
        let (sink, q) = armed_on(&fence, 1, false);
        q.attach_unrun(log.step("q"));
        sink.push(data(&["a"], (1, 0, 0)));
        sink.push(data(&["b"], (0, 2, 0)));
        let mut reached = std::pin::pin!(fence.point().reached());
        assert_eq!(q.counters().0, 1, "the second frame squashed");
        assert!(!ready(reached.as_mut()));
        fence.hand_on_ready();
        assert_eq!(log.taken(), ["q 120"]);
        assert!(ready(reached.as_mut()));
    }

    /// A caller waiting for `frame`, whose wake runs `woken`.
    struct Caller(oneshot::Receiver<Reply>, Waker);

    impl Caller {
        fn new(woken: impl Fn() + Send + Sync + 'static) -> (oneshot::Sender<Reply>, Self) {
            struct Runs<F>(F);
            impl<F: Fn() + Send + Sync> std::task::Wake for Runs<F> {
                fn wake(self: Arc<Self>) {
                    (self.0)();
                }
            }
            let (to, reply) = oneshot::channel();
            let mut caller = Self(reply, Waker::from(Arc::new(Runs(woken))));
            assert!(caller.poll().is_pending());
            (to, caller)
        }

        fn poll(&mut self) -> Poll<Option<i32>> {
            std::pin::Pin::new(&mut self.0)
                .poll(&mut Context::from_waker(&self.1))
                .map(|reply| reply.ok().map(|reply| read(reply.frame()).1))
        }
    }

    /// Each waiting caller is woken once the updates read before its reply
    /// are handed on, before those read after it; with none before it, as the
    /// reply is read.
    #[test]
    fn a_caller_is_woken_between_the_updates_before_its_reply_and_those_after() {
        let fence = DeliveryFence::new();
        let log = Log::default();
        let (sink, stream) = armed_on(&fence, 4, false);
        stream.attach_unrun(log.step("a"));
        let call = |name: &'static str, a: i32| {
            let log = log.clone();
            let (to, caller) = Caller::new(move || log.0.lock().push(name.into()));
            fence.wake_behind(data(&["a"], (a, 0, 0)), to);
            caller
        };
        let mut first = call("first", 1);
        assert_eq!(log.taken(), ["first"]);
        sink.push(data(&["a"], (1, 0, 0)));
        let mut second = call("second", 2);
        let mut third = call("third", 3);
        sink.push(data(&["a"], (2, 0, 0)));
        let mut fourth = call("fourth", 4);
        sink.push(data(&["a"], (3, 0, 0)));
        assert!(log.taken().is_empty());
        fence.hand_on_ready();
        assert_eq!(
            log.taken(),
            ["a 100", "second", "third", "a 200", "fourth", "a 300"]
        );
        let mut fifth = call("fifth", 5);
        assert_eq!(log.taken(), ["fifth"]);
        let replies = [&mut first, &mut second, &mut third, &mut fourth, &mut fifth]
            .map(|caller| caller.poll());
        assert_eq!(replies, [1, 2, 3, 4, 5].map(|a| Poll::Ready(Some(a))));
        assert!(fence.ready.lock().replies.is_empty());
    }

    /// The reader may route a reply while the task still wakes the caller of
    /// an earlier one.
    #[test]
    fn a_reply_read_while_an_earlier_caller_is_woken_goes_behind_it() {
        let fence = DeliveryFence::new();
        let log = Log::default();
        let (sink, stream) = armed_on(&fence, 4, false);
        stream.attach_unrun(log.step("a"));
        sink.push(data(&["a"], (1, 0, 0)));
        let (to_later, mut later) = Caller::new({
            let log = log.clone();
            move || log.0.lock().push("later".into())
        });
        let to_later = Mutex::new(Some(to_later));
        let (to_earlier, mut earlier) = Caller::new({
            let (fence, log) = (fence.clone(), log.clone());
            move || {
                let to = to_later.lock().take().expect("woken once");
                fence.wake_behind(data(&["a"], (2, 0, 0)), to);
                log.0.lock().push("earlier".into());
            }
        });
        fence.wake_behind(data(&["a"], (1, 0, 0)), to_earlier);
        fence.hand_on_ready();
        assert_eq!(log.taken(), ["a 100", "earlier", "later"]);
        assert_eq!(earlier.poll(), Poll::Ready(Some(1)));
        assert_eq!(later.poll(), Poll::Ready(Some(2)));
    }

    /// Callers that give up while a callback keeps the fence from handing on
    /// leave no more replies in it than twice those that still wait, and hold
    /// no update back.
    #[test]
    fn a_reply_whose_caller_has_gone_is_dropped_from_the_fence() {
        let fence = DeliveryFence::new();
        let log = Log::default();
        let (sink, stream) = armed_on(&fence, 1, false);
        stream.attach_unrun(log.step("a"));
        sink.push(data(&["a"], (1, 0, 0)));
        let held = || {
            let ready = fence.ready.lock();
            (ready.waiting.len(), ready.replies.values().sum::<usize>())
        };
        let mut callers = Vec::new();
        for i in 1..=6 {
            let (to, caller) = Caller::new(|| ());
            fence.wake_behind(data(&["a"], (i, 0, 0)), to);
            callers.push(caller);
            for _ in 0..100 {
                fence.wake_behind(data(&["a"], (0, 0, 0)), oneshot::channel().0);
                let most = 2 * callers.len().max(2);
                assert!(held().0 <= most, "{} replies stand", held().0);
                assert_eq!(held().0, held().1);
            }
            sink.push(data(&["a"], (i + 1, 0, 0)));
        }
        assert_eq!(stream.counters().2, 7);
        fence.hand_on_ready();
        assert_eq!(held(), (0, 0));
        assert_eq!(
            callers.iter_mut().map(Caller::poll).collect::<Vec<_>>(),
            (1..=6).map(|i| Poll::Ready(Some(i))).collect::<Vec<_>>()
        );
    }

    /// Whatever ends the subscription an entry belongs to, the entry is
    /// passed, and a fence that goes ends the wait of its callers.
    #[test]
    fn a_caller_is_woken_though_the_updates_before_its_reply_reach_no_one() {
        let fence = DeliveryFence::new();
        let mut callers = Vec::new();
        let mut call = |a| {
            let (to, caller) = Caller::new(|| ());
            fence.wake_behind(data(&["a"], (a, 0, 0)), to);
            callers.push(caller);
        };
        let (dropped_sink, dropped) = armed_on(&fence, 4, false);
        dropped.attach_unrun(Log::default().step("a"));
        dropped_sink.push(data(&["a"], (1, 0, 0)));
        call(1);
        drop(dropped);
        let (ended_sink, ended) = armed_on(&fence, 4, false);
        ended.attach_unrun(Box::new(Recorder {
            name: "b",
            log: Log::default(),
            ends_after: 1,
        }));
        ended_sink.push(data(&["a"], (2, 0, 0)));
        ended_sink.push(data(&["a"], (3, 0, 0)));
        call(2);
        drop(ended_sink);
        call(3);
        fence.hand_on_ready();
        ended.cancel();
        let (sink, stream) = armed_on(&fence, 4, false);
        stream.attach_unrun(Log::default().step("c"));
        sink.push(data(&["a"], (4, 0, 0)));
        call(4);
        drop((sink, stream, dropped_sink, ended));
        drop(fence);
        assert_eq!(
            callers.iter_mut().map(Caller::poll).collect::<Vec<_>>(),
            [Some(1), Some(2), Some(3), None].map(Poll::Ready)
        );
    }

    /// A reply takes the updates behind it apart from those before it, on
    /// every subscription; once no one waits for it, it does not.
    #[test]
    fn an_update_behind_a_reply_merges_into_none_before_it() {
        let fence = DeliveryFence::new();
        let log = Log::default();
        let (sink_a, a) = armed_on(&fence, 1, false);
        let (sink_b, b) = armed_on(&fence, 1, false);
        a.attach_unrun(log.step("a"));
        b.attach_unrun(log.step("b"));
        sink_a.push(data(&["a"], (1, 0, 0)));
        let reply = fence.point();
        sink_b.push(data(&["a"], (5, 0, 0)));
        drop(fence.point());
        sink_a.push(data(&["b"], (0, 2, 0)));
        sink_a.push(data(&["c"], (0, 0, 3)));
        sink_b.push(data(&["b"], (0, 6, 0)));
        assert_eq!((a.counters().0, b.counters().0), (1, 1));
        drop(reply);
        sink_a.push(data(&["a"], (4, 0, 0)));
        fence.hand_on_ready();
        assert_eq!(log.taken(), ["a 100", "b 560", "a 423"]);
        assert!(fence.ready.lock().replies.is_empty());
    }

    /// Replies nobody waits for any more leave no update behind, and an entry
    /// left without its update hands on none that is behind a reply.
    #[test]
    fn at_most_one_update_more_than_waiting_replies_stands_in_the_queue() {
        let fence = DeliveryFence::new();
        let log = Log::default();
        let (sink, stream) = armed_on(&fence, 1, false);
        stream.attach_unrun(log.step("a"));
        let mut replies = Vec::new();
        for i in 1..=20 {
            sink.push(data(&["a"], (i, 0, 0)));
            let reply = fence.point();
            replies.truncate(3);
            replies.push(reply);
        }
        sink.push(data(&["a"], (21, 0, 0)));
        assert_eq!(stream.counters(), (16, 5, 5));
        let mut batch = std::mem::take(&mut fence.ready.lock().entries);
        let mut newest = batch.split_off(20);
        fence.hand_on(&mut batch, &ThreadWork::default());
        assert!(replies.iter().all(FencePoint::is_reached));
        assert_eq!(log.taken(), ["a 100", "a 200", "a 300", "a 2000"]);
        fence.hand_on(&mut newest, &ThreadWork::default());
        assert_eq!(log.taken(), ["a 2100"]);
    }

    /// A closed slot is reported to the step once, after what it queued.
    #[test]
    fn a_closed_backlog_tells_its_step_after_the_frames_it_held() {
        let fence = DeliveryFence::new();
        let log = Log::default();
        let (sink, q) = armed_on(&fence, 4, false);
        q.attach_unrun(log.step("q"));
        sink.push(data(&["a"], (1, 0, 0)));
        sink.push(data(&["a"], (2, 0, 0)));
        drop(sink);
        fence.hand_on_ready();
        assert_eq!(log.taken(), ["q 100", "q 200", "q closed"]);
        fence.hand_on_ready();
        assert!(log.taken().is_empty(), "closed is told once");
    }

    /// A slot's close is told at its own place among the circuit's frames:
    /// after another subscription's update routed before it.
    #[test]
    fn a_close_is_told_after_the_updates_routed_before_it() {
        let fence = DeliveryFence::new();
        let log = Log::default();
        let (sink_a, a) = armed_on(&fence, 4, false);
        let (sink_b, b) = armed_on(&fence, 4, false);
        a.attach_unrun(log.step("a"));
        b.attach_unrun(log.step("b"));
        sink_a.push(data(&["a"], (1, 0, 0)));
        sink_b.push(data(&["a"], (2, 0, 0)));
        drop(sink_a);
        fence.hand_on_ready();
        assert_eq!(log.taken(), ["a 100", "b 200", "a closed"]);
    }

    /// A step that reports its cycle ended is detached: what is queued
    /// behind it, and its slot's close, reach no one.
    #[test]
    fn a_step_that_ends_is_detached() {
        let fence = DeliveryFence::new();
        let log = Log::default();
        let (sink, q) = armed_on(&fence, 4, false);
        q.attach_unrun(Box::new(Recorder {
            name: "q",
            log: log.clone(),
            ends_after: 1,
        }));
        sink.push(data(&["a"], (1, 0, 0)));
        sink.push(data(&["a"], (2, 0, 0)));
        drop(sink);
        fence.hand_on_ready();
        assert_eq!(log.taken(), ["q 100"]);
    }

    /// A cycle that ends leaves nothing for a reply to wait on and its step
    /// runs no more: what it never took, and what is routed to its
    /// still-registered slot afterwards, is discarded.
    #[test]
    fn dropping_the_stream_discards_what_is_queued_and_its_step() {
        let fence = DeliveryFence::new();
        let log = Log::default();
        let (sink, q) = armed_on(&fence, 4, false);
        q.attach_unrun(log.step("q"));
        sink.push(data(&["a"], (1, 0, 0)));
        let mut reached = std::pin::pin!(fence.point().reached());
        drop(q);
        sink.push(data(&["a"], (2, 0, 0)));
        fence.hand_on_ready();
        assert!(log.taken().is_empty());
        assert!(ready(reached.as_mut()));
    }

    /// A stream dropped by its own step's callback cannot take the running
    /// step; the fence drops it once the callback returns.
    #[test]
    fn a_stream_dropped_while_its_step_runs_detaches_the_step_after() {
        struct DropsStream {
            stream: Arc<Mutex<Option<MonitorStream>>>,
            handed: Arc<AtomicU32>,
            _held: Arc<()>,
        }
        impl Deliver for DropsStream {
            fn deliver(&mut self, _: &Frame) -> bool {
                self.handed.fetch_add(1, Ordering::Relaxed);
                let stream = self.stream.lock().take();
                drop(stream);
                true
            }
            fn closed(&mut self) {}
            fn cancelled(&mut self) {}
        }
        let fence = DeliveryFence::new();
        let (sink, q) = armed_on(&fence, 4, false);
        let stream = Arc::new(Mutex::new(None));
        let handed = Arc::new(AtomicU32::new(0));
        let held = Arc::new(());
        q.attach_unrun(Box::new(DropsStream {
            stream: stream.clone(),
            handed: handed.clone(),
            _held: held.clone(),
        }));
        *stream.lock() = Some(q);
        sink.push(data(&["a"], (1, 0, 0)));
        fence.hand_on_ready();
        assert_eq!(Arc::strong_count(&held), 1);
        sink.push(data(&["a"], (2, 0, 0)));
        fence.hand_on_ready();
        assert_eq!(handed.load(Ordering::Relaxed), 1);
    }

    /// A cancelled backlog tells its step once, discarding what it held and
    /// what arrives after.
    #[test]
    fn a_cancelled_backlog_tells_its_step_once_without_what_it_held() {
        let fence = DeliveryFence::new();
        let log = Log::default();
        let (sink, q) = armed_on(&fence, 4, false);
        q.attach_unrun(log.step("q"));
        sink.push(data(&["a"], (1, 0, 0)));
        q.cancel();
        sink.push(data(&["a"], (2, 0, 0)));
        drop(sink);
        fence.hand_on_ready();
        assert_eq!(log.taken(), ["q cancelled"]);
        fence.hand_on_ready();
        assert!(log.taken().is_empty(), "cancelled is told once");
    }

    /// A stop issued while the step hands an update on is told after that
    /// update, and nothing queued behind it follows.
    #[test]
    fn a_cancel_while_the_step_runs_is_told_after_its_update() {
        struct CancelsStream {
            stream: Arc<Mutex<Option<MonitorStream>>>,
            log: Log,
        }
        impl Deliver for CancelsStream {
            fn deliver(&mut self, frame: &Frame) -> bool {
                if let Some(stream) = &*self.stream.lock() {
                    stream.cancel();
                }
                let (_, a, _, _) = read(frame);
                self.log.0.lock().push(format!("q {a}"));
                true
            }
            fn closed(&mut self) {}
            fn cancelled(&mut self) {
                self.log.0.lock().push("q cancelled".into());
            }
        }
        let fence = DeliveryFence::new();
        let log = Log::default();
        let (sink, q) = armed_on(&fence, 4, false);
        let stream = Arc::new(Mutex::new(None));
        q.attach_unrun(Box::new(CancelsStream {
            stream: stream.clone(),
            log: log.clone(),
        }));
        *stream.lock() = Some(q);
        sink.push(data(&["a"], (1, 0, 0)));
        sink.push(data(&["a"], (2, 0, 0)));
        fence.hand_on_ready();
        fence.hand_on_ready();
        assert_eq!(log.taken(), ["q 1", "q cancelled"]);
    }

    /// The reader wakes the fence's task once per read, not per frame, and
    /// only while entries wait.
    #[test]
    fn the_fence_is_woken_once_per_flush_with_entries() {
        let fence = DeliveryFence::new();
        let (sink, q) = armed_on(&fence, 4, false);
        q.attach_unrun(Log::default().step("q"));
        fence.hand_on_ready();
        let woken = Arc::new(Woken::default());
        let waker = Waker::from(woken.clone());
        let mut batch = VecDeque::new();
        let mut cx = Context::from_waker(&waker);
        assert!(fence.take(&mut batch, &mut cx).is_pending());
        fence.flush();
        assert_eq!(woken.0.load(std::sync::atomic::Ordering::SeqCst), 0);
        sink.push(data(&["a"], (1, 0, 0)));
        sink.push(data(&["a"], (2, 0, 0)));
        assert_eq!(woken.0.load(std::sync::atomic::Ordering::SeqCst), 0);
        fence.flush();
        fence.flush();
        assert_eq!(woken.0.load(std::sync::atomic::Ordering::SeqCst), 1);
        assert!(fence.take(&mut batch, &mut cx).is_ready());
        assert_eq!(batch.len(), 2);
    }

    /// A read routed while the fence's task waits is handed on whole: its
    /// updates are behind no busy consumer.
    #[test]
    fn a_read_routed_while_the_task_waits_is_handed_on_whole() {
        let fence = DeliveryFence::new();
        let log = Log::default();
        let (sink, q) = armed_on(&fence, 2, false);
        q.attach_unrun(log.step("q"));
        let mut batch = VecDeque::new();
        let mut cx = Context::from_waker(Waker::noop());
        assert!(fence.take(&mut batch, &mut cx).is_pending());
        for i in 1..=5 {
            sink.push(data(&["a"], (i, 0, 0)));
        }
        fence.flush();
        assert!(fence.take(&mut batch, &mut cx).is_ready());
        fence.hand_on(&mut batch, &ThreadWork::default());
        assert_eq!(log.taken(), ["q 100", "q 200", "q 300", "q 400", "q 500"]);
        assert_eq!(q.counters().0, 0);
    }

    /// Updates routed while the task hands on earlier ones squash past
    /// queueSize, and a task that took entries before the read's wake is
    /// busy.
    #[test]
    fn updates_routed_while_the_task_hands_on_squash_past_queue_size() {
        let fence = DeliveryFence::new();
        let log = Log::default();
        let (sink, q) = armed_on(&fence, 2, false);
        q.attach_unrun(log.step("q"));
        let mut batch = VecDeque::new();
        let mut cx = Context::from_waker(Waker::noop());
        assert!(fence.take(&mut batch, &mut cx).is_pending());
        sink.push(data(&["a"], (1, 0, 0)));
        assert!(fence.take(&mut batch, &mut cx).is_ready());
        for i in 2..=5 {
            sink.push(data(&["a"], (i, 0, 0)));
        }
        assert_eq!(q.counters(), (3, 2, 2));
        fence.hand_on(&mut batch, &ThreadWork::default());
        fence.hand_on_ready();
        assert_eq!(log.taken(), ["q 100", "q 500"]);
    }

    /// A circuit whose updates never stop leaves its client's callback thread
    /// to the thread's other tasks: another circuit's update is handed on, and
    /// the close's sync with the thread returns.
    #[epics_macros_rs::epics_test]
    async fn a_saturated_circuit_leaves_the_callback_thread_to_the_others() {
        use fact_budget::FACT_BUDGET;
        struct Refeeds(Arc<Mutex<Option<(MonitorSink, Arc<DeliveryFence>)>>>);
        impl Deliver for Refeeds {
            fn deliver(&mut self, _: &Frame) -> bool {
                if let Some((sink, fence)) = &*self.0.lock() {
                    sink.push(data(&["a"], (1, 0, 0)));
                    fence.flush();
                }
                true
            }
            fn closed(&mut self) {}
            fn cancelled(&mut self) {}
        }

        let pool = super::super::channel::ConnectionPool::new();
        let on = DeliveryTask {
            thread: pool.callbacks().expect("callback thread"),
            reactor: crate::test_reactor(),
        };
        let busy = DeliveryFence::new();
        let (sink, saturated) = armed_on(&busy, 4, false);
        sink.push(data(&["a"], (1, 0, 0)));
        let refeed = Arc::new(Mutex::new(Some((sink, busy.clone()))));
        saturated.attach(Box::new(Refeeds(refeed.clone())), &on);

        let other = DeliveryFence::new();
        let log = Log::default();
        let (sink, q) = armed_on(&other, 4, false);
        q.attach(log.step("q"), &on);
        sink.push(data(&["a"], (2, 0, 0)));
        let point = other.point();
        other.flush();
        epics_base_rs::runtime::task::timeout(FACT_BUDGET, point.reached())
            .await
            .expect("the other circuit's update is handed on");
        assert_eq!(log.taken(), ["q 200"]);

        drop(on.thread.spawn(&on.reactor, async {}));
        assert!(
            pool.sync_callbacks(FACT_BUDGET),
            "the task queued behind the saturated circuit's never ended"
        );
        drop(refeed.lock().take());
    }

    /// The close's sync does not give up between two callbacks of one batch,
    /// however long the batch takes.
    #[epics_macros_rs::epics_test]
    async fn the_sync_waits_while_a_batch_is_handed_on() {
        use super::super::channel::PacedCallbacks;

        struct Slow(Arc<PacedCallbacks>);
        impl Deliver for Slow {
            fn deliver(&mut self, _: &Frame) -> bool {
                self.0.callback();
                true
            }
            fn closed(&mut self) {}
            fn cancelled(&mut self) {}
        }
        let pool = super::super::channel::ConnectionPool::new();
        let on = DeliveryTask {
            thread: pool.callbacks().expect("callback thread"),
            reactor: crate::test_reactor(),
        };
        let fence = DeliveryFence::new();
        let (sink, q) = armed_on(&fence, PacedCallbacks::COUNT, false);
        for v in 0..PacedCallbacks::COUNT as i32 {
            sink.push(data(&["a"], (v, 0, 0)));
        }
        let paced = PacedCallbacks::new();
        q.attach(Box::new(Slow(paced.clone())), &on);
        drop(on.thread.spawn(&on.reactor, fence.point().reached()));
        paced.sync(&pool, "a batch of updates");
        assert!(fence.point().is_reached());
    }

    /// A fence nothing holds any more ends the task waiting on it.
    #[test]
    fn dropping_the_fence_wakes_its_task() {
        let fence = DeliveryFence::new();
        let woken = Arc::new(Woken::default());
        let waker = Waker::from(woken.clone());
        let mut batch = VecDeque::new();
        assert!(
            fence
                .take(&mut batch, &mut Context::from_waker(&waker))
                .is_pending()
        );
        drop(fence);
        assert_eq!(woken.0.load(std::sync::atomic::Ordering::SeqCst), 1);
    }

    /// A waiting reply keeps a fence every other holder has dropped: the task
    /// still hands the queue on and releases the reply, and ends with it.
    #[test]
    fn a_fence_only_a_waiting_reply_holds_releases_it_and_ends() {
        let fence = DeliveryFence::new();
        let (sink, q) = armed_on(&fence, 4, false);
        q.attach_unrun(Log::default().step("q"));
        sink.push(data(&["a"], (1, 0, 0)));
        let held = Arc::downgrade(&fence);
        let mut task = std::pin::pin!(deliver_ready(held.clone(), Arc::default()));
        let mut reply = std::pin::pin!(fence.point().reached());
        drop((sink, q, fence));
        assert_eq!(held.strong_count(), 1);
        assert!(!ready(reply.as_mut()));
        assert!(!ready(task.as_mut()));
        assert!(ready(reply.as_mut()));
        assert_eq!(held.strong_count(), 0);
        assert!(ready(task.as_mut()));
    }

    /// An entry never handed on keeps its backlog, but not its fence, however
    /// the monitor ended: dropped, stopped, or by its slot.
    #[test]
    fn a_queued_entry_keeps_no_fence_once_its_monitor_is_gone() {
        type End = fn(MonitorSink, MonitorStream);
        let ends: [(&str, End); 3] = [
            ("dropped", |sink, q| {
                drop(q);
                drop(sink);
            }),
            ("stopped", |sink, q| {
                q.cancel();
                drop(q);
                drop(sink);
            }),
            ("closed", |sink, q| {
                drop(sink);
                drop(q);
            }),
        ];
        for (how, end) in ends {
            let fence = DeliveryFence::new();
            let (sink, q) = armed_on(&fence, 4, false);
            q.attach_unrun(Log::default().step("q"));
            sink.push(data(&["a"], (1, 0, 0)));
            end(sink, q);
            assert!(!fence.point().is_reached(), "{how}: nothing was queued");
            assert!(Arc::into_inner(fence).is_some(), "{how}: it is still held");
        }
    }

    #[derive(Default)]
    struct Woken(std::sync::atomic::AtomicUsize);

    impl std::task::Wake for Woken {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        }
    }
}
