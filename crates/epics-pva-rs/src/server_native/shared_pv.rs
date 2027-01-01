//! [`SharedPV`] — open/post/close mailbox PV for server-side use.
//!
//! Mirrors pvxs `sharedpv.cpp::SharedPV`. A SharedPV holds the current
//! value of a single PV and exposes:
//!
//! - `open(initial)` to declare the type/value
//! - `post(value)` to push a new value to all current subscribers
//! - `close()` to drop subscriptions and reject further GETs
//!
//! Many SharedPVs can be plugged into a single server via
//! [`SharedSource`] (collection mapping name → SharedPV).
//!
//! Flow control: each subscriber owns a bounded [`MonitorInbox`] backed
//! by `Mutex<VecDeque>+AtomicWaker`. When the queue is full, a normal post
//! replaces the tail entry with the newest value (squash-to-tail;
//! pvxs `servermon.cpp:283-286`). A `maybe` post is silently dropped.
//! This matches pvxs semantics: slow subscribers converge to the latest
//! posted state after congestion clears.
//!
//! Watermarks (low/high) are levels of a pipelined monitor's window; see
//! [`WatermarkFn`].

use std::collections::{HashMap, HashSet, VecDeque};
use std::panic::AssertUnwindSafe;
use std::sync::{
    Arc, Weak,
    atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
};

use epics_base_rs::runtime::background::facility;
use epics_base_rs::runtime::sync::mpsc::error::TryRecvError;
use epics_base_rs::runtime::task::run_blocking;
use epics_base_rs::types::RecordName;
use parking_lot::{Mutex, MutexGuard};

use super::source::{Marks, MonitorStream, MonitorUpdate, ReadMarks, SourceRead};
use super::update_queue::{Posted, QueueBudget, UpdateQueue, held_bytes};
use crate::proto::BitSet;
use crate::pvdata::{FieldDesc, PvField, Renumber, RpcReply, Value};
use crate::server_native::source::{ChannelControl, OpError};

/// User-provided put handler, installed with [`SharedPV::on_put`]. Mirrors
/// pvxs `SharedPV::onPut` (sharedpv.cpp:329). Returning Err causes the
/// server to reply with a non-success Status. Nothing is stored or posted
/// unless the handler does it.
pub type OnPutFn = Arc<dyn Fn(&SharedPV, Value) -> Result<(), String> + Send + Sync>;

/// Per-PV PUT policy. Replaces the previous `Option<OnPutFn>` so the
/// three pvxs behaviours each have one unambiguous meaning instead of
/// being inferred from "handler present?" plus a side flag:
///
/// - [`PutPolicy::Reject`] — a plain `SharedPV` with no handler. A
///   client PUT fails (pvxs `sharedpv.cpp:209-227` — no `onPut`).
/// - [`PutPolicy::Mailbox`] — built-in writable store-and-post. The
///   delta merge AND the store happen under one lock, preserving the
///   atomic read-merge-write invariant for concurrent disjoint PUTs.
/// - [`PutPolicy::Readonly`] — explicit refusal with the pvxs
///   `"Read-only PV"` message (`sharedpv.cpp:135-144`).
/// - [`PutPolicy::Custom`] — a user `onPut`. It gets the client's value
///   with its marks, outside the lock (handlers may re-enter the PV).
#[derive(Clone)]
enum PutPolicy {
    Reject,
    Mailbox,
    Readonly,
    Custom(OnPutFn),
}

impl PutPolicy {
    /// Whether this policy *accepts* client writes.
    fn is_writable(&self) -> bool {
        matches!(self, PutPolicy::Mailbox | PutPolicy::Custom(_))
    }
}

/// User-provided RPC handler. Mirrors pvxs `SharedPV::onRPC`. Handler
/// receives `(request_desc, request_value)` and returns the reply or an
/// error message. The reply is an [`RpcReply`], covering both pvxs
/// `ExecOp::reply()` overloads: a `(FieldDesc, PvField)` pair converts
/// into `RpcReply::Value`, and `RpcReply::Empty` is the no-value reply.
///
/// Until it returns, nothing more is read from its client; the other clients
/// are served, and it can run for several of them at once, in a program with
/// one worker thread too: one that reads a value, changes it and writes it
/// back needs a lock of its own. Above 512 handlers standing at once, tokio's
/// limit of blocking threads, other clients wait again. Where one thread
/// serves all clients, as by default on unix without tokio, they wait for
/// each handler; `EPICS_PVA_RS_DRIVER=blocking` gives each client threads of
/// its own there.
///
/// What a program hears of one client it hears one after the other. A handler
/// that never returns is the last it hears of that client, whose monitors then
/// never stop and whose PVs never lose it, also when it has disconnected.
/// Dropping a [`BlockingPvaServer`](super::blocking::BlockingPvaServer), or a
/// `ReactorPvaServer` where there is no tokio, waits for a handler still at
/// work; `shutdown` and `PvaServer::stop` do not.
pub type OnRpcFn =
    Arc<dyn Fn(&SharedPV, FieldDesc, PvField) -> Result<RpcReply, String> + Send + Sync>;

/// Async RPC handler. Returns a boxed future the dispatch path
/// awaits, so the user's async work runs on the calling task's
/// runtime without `block_in_place`/`block_on`. Used by the
/// `#[pva_service]` framework.
pub type OnRpcAsyncFn = Arc<
    dyn Fn(
            SharedPV,
            FieldDesc,
            PvField,
        )
            -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<RpcReply, String>> + Send>>
        + Send
        + Sync,
>;

/// Lifecycle callback fired when the first subscriber connects or the
/// last one disappears. pvxs `SharedPV::onFirstConnect` /
/// `SharedPV::onLastDisconnect` (sharedpv.cpp:303-323). It holds its client
/// while it runs, as an [`OnRpcFn`] does. Another client that opens the PV
/// meanwhile has that one answer after it, and the rest at once: a callback
/// must not wait for such a client to be connected.
pub type LifecycleFn = Arc<dyn Fn(&SharedPV) + Send + Sync>;

/// Callback for a pipelined monitor's window, the number of updates that may
/// still be sent before the client acknowledges some, crossing a watermark.
/// The high mark means the client has room: an acknowledgement lifted the
/// window above `high`. The low mark means it is falling behind: an update
/// left the window at or below `low`. They alternate, starting with the low
/// one, and both levels are held below the monitor's `ackAny`. A monitor
/// without `record._options.pipeline` has no window and fires neither.
///
/// Each holds its client while it runs, as an [`OnRpcFn`] does; updates are
/// still sent to it then, up to its window.
///
/// Mirrors pvxs `MonitorControlOp::onHighMark` / `onLowMark` (`source.h`
/// `setWatermarks`), for any monitor of the PV:
///
/// ```ignore
/// shared.set_on_low_mark(Arc::new(|_pv| {
///     PRODUCER_RATE.store(LOW_RATE, Ordering::Relaxed);
/// }));
/// shared.set_on_high_mark(Arc::new(|_pv| {
///     PRODUCER_RATE.store(NORMAL_RATE, Ordering::Relaxed);
/// }));
/// ```
///
/// Of one monitor the two are called one at a time, in the order in which its
/// window crossed the marks.
pub type WatermarkFn = Arc<dyn Fn(&SharedPV) + Send + Sync>;

/// monitor start/stop callback. Fired with `true` when a
/// downstream client begins or resumes MONITOR updates and `false` when
/// it pauses, cancels, disconnects, or destroys the subscription.
/// Mirrors pvxs `MonitorControlOp::onStart(std::function<void(bool)>)`
/// (`source.h:130`). Producers gate expensive sampling / upstream
/// subscriptions on it — start work on `true`, suspend on `false`:
///
/// ```ignore
/// shared.set_on_start(Arc::new(|_pv, start| {
///     if start { SAMPLER.resume() } else { SAMPLER.suspend() }
/// }));
/// ```
///
/// The wire layer fires it exactly once per Executing<->Idle edge per
/// op (one `MonitorStartControl` per op), so a handler never sees a
/// duplicate `true`/`false` or a `false` without a preceding `true`. It holds
/// its client while it runs, as an [`OnRpcFn`] does.
pub type OnStartFn = Arc<dyn Fn(&SharedPV, bool) + Send + Sync>;

// ── Per-subscriber bounded queue with squash-to-tail semantics ──────────────

struct MonitorQueueInner<T> {
    items: UpdateQueue<T>,
    limit: usize,
    /// True once the producer side (SharedPV) signals no more data. Never set
    /// after `sealed`.
    producer_done: bool,
    /// The op this queue serves ended: the producer adds nothing more, its
    /// own end included.
    sealed: bool,
    /// The op's request mask, once the server adopted this queue.
    admission: Option<Admission<T>>,
    seat: Seat<T>,
    /// The reply the op's first post stands behind.
    opened: u64,
}

/// Where the op's first post is when the ring's reader keeps it as another
/// element type ([`MonitorRing::hold_first`]).
enum Seat<T> {
    /// Not held: every slot is `items`'.
    Free,
    /// The reader holds it, and it takes one of `limit`'s slots ahead of
    /// `items`. At `limit` 1 it is the tail too, so a post folds into it
    /// (`queue.back().assign(val)`) unless it stands behind a reply that waits:
    /// `fold` is what did, for the reader to apply as it takes the seed.
    Held { fold: Option<T> },
}

impl<T: SquashTail> MonitorQueueInner<T> {
    fn post(&mut self, value: T, maybe: bool) -> Posted {
        self.post_behind(value, maybe, self.items.last_reply())
    }

    /// [`UpdateQueue::post_behind`] on this ring, past a seat the reader holds.
    fn post_behind(&mut self, value: T, maybe: bool, behind: u64) -> Posted {
        let limit = self.limit;
        match &mut self.seat {
            Seat::Free => self.items.post_behind(limit, value, maybe, behind),
            Seat::Held { .. }
                if limit > 1
                    || value.is_terminal()
                    || value.is_rights_change()
                    || !self.items.is_empty()
                    || !self.items.is_due(behind) =>
            {
                match self.items.post_behind(limit - 1, value, maybe, behind) {
                    Posted::Queued(len) => Posted::Queued(len + 1),
                    posted => posted,
                }
            }
            Seat::Held { .. } if maybe => Posted::Dropped,
            Seat::Held { fold: Some(tail) } => {
                tail.squash(value);
                Posted::Squashed
            }
            Seat::Held { fold } => {
                *fold = Some(value);
                Posted::Squashed
            }
        }
    }
}

/// pvxs `doPost`'s `real = first || testmask(val, pvMask)`
/// (`servermon.cpp:261-265`), decided before the queue is touched.
struct Admission<T> {
    /// pvxs `MonitorOp::first`: the op's first post is exempt.
    first: bool,
    selects: Box<dyn FnMut(&T) -> bool + Send>,
}

impl<T: SquashTail> Admission<T> {
    fn admits(&mut self, value: &T) -> bool {
        value.is_rights_change()
            || std::mem::take(&mut self.first)
            || value.is_terminal()
            || (self.selects)(value)
    }
}

struct MonitorQueueShared<T> {
    inner: Mutex<MonitorQueueInner<T>>,
    /// The reader's waker, left by its last look at the ring and woken by
    /// the next post: a look that found nothing hears of every post after it.
    reader: epics_base_rs::runtime::sync::AtomicWaker,
    /// Set in MonitorInbox::drop; post() checks this to decide whether to remove
    /// the outbox from the subscriber list.
    receiver_dropped: AtomicBool,
    /// Live `MonitorOutbox` endpoints for this queue. closure
    /// (`producer_done`) must be tied to the *last* producer endpoint
    /// disappearing, not to any single cloned endpoint dropping. A
    /// temporary clone made for a lock-free post (e.g. `put_delta`'s
    /// `g.subscribers.clone()`) keeps this count above 1 while the
    /// canonical outbox lives, so its drop never closes the inbox.
    producer_count: AtomicUsize,
    /// The MONITOR op this queue serves, which reports its depth and
    /// squashes (pvxs `maxQueue`/`nSquash`).
    stat: std::sync::OnceLock<Arc<super::peers::MonitorStat>>,
}

/// A monitor's queue, a ring's own or the whole op's, as whoever ends the op
/// holds it.
pub(crate) trait SealQueue: Send + Sync {
    /// The op ended: queue nothing from now on. What is queued, the
    /// producer's end included, stays for the reader.
    fn seal(&self);
}

impl<T: Send> SealQueue for MonitorQueueShared<T> {
    fn seal(&self) {
        self.inner.lock().sealed = true;
    }
}

/// Sender half of a per-subscriber queue. Held by `SharedPV::subscribers`.
///
/// `Clone` is implemented by hand (not derived) so each clone
/// increments `producer_count`. The invariant — "a monitor queue
/// becomes `producer_done` only when its *last* `MonitorOutbox`
/// endpoint drops" — is enforced structurally here and in `Drop`,
/// so a transient clone used for lock-free delivery cannot close the
/// subscriber's inbox.
pub struct MonitorOutbox<T = PvField> {
    shared: Arc<MonitorQueueShared<T>>,
}

/// Receiver half of a per-subscriber queue — the **monitor ring**.
///
/// Generic in the element type so the one primitive serves every monitor
/// stream shape the `ChannelSource` trait carries (`PvField`,
/// `MonitorUpdate`, `RawMonitorEvent`), instead of each source bridging its
/// ring into an `mpsc` just to satisfy the trait's return type. Nothing in
/// the queue was ever `PvField`-specific — append/squash-to-tail and the
/// producer-closed flag are element-agnostic.
///
/// Returned by `SharedPV::subscribe` (as the [`MonitorInbox`] alias) and
/// carried by [`MonitorStream::Ring`](super::source::MonitorStream).
pub struct MonitorRing<T = PvField> {
    shared: Arc<MonitorQueueShared<T>>,
    /// What produces into this ring and must not outlive its reader: a
    /// source whose producer is a drain shared with other rings (its
    /// subscriptions) parks them here, so dropping the stream cancels them.
    _producers: Option<Box<dyn Send + Sync>>,
}

/// The `PvField` ring — the shape `SharedPV` hands out. Kept as a named
/// alias because that is the only element type a `SharedPV` ever queues.
pub type MonitorInbox = MonitorRing<PvField>;

/// How a full ring folds an element into the one before it — pvxs
/// `servermon.cpp:283-286` `queue.back().assign(val)`.
///
/// The rule belongs to the element type, not to the ring: a whole value
/// is simply replaced, but an element that carries its own changed set
/// has to keep the tail's marks, or the leaves only the squashed-away
/// update changed reach the client as "unchanged" and go stale there.
pub trait SquashTail {
    /// Fold `newer` into `self`, the element before it.
    fn squash(&mut self, newer: Self);

    /// Whether [`Self::squash`] of `newer`, the next element, loses a value of
    /// `self`. Two that share no leaf are joined in a full ring before a value
    /// is written over. The default folds every post into the tail, as pvxs.
    fn shares_leaf(&self, newer: &Self) -> bool {
        let _ = newer;
        true
    }

    /// pvxs's null `Value`, the end of the stream: appended even to a full
    /// ring (`servermon.cpp:273`, `|| !val`), so it never replaces the
    /// newest real update.
    fn is_terminal(&self) -> bool {
        false
    }

    /// The place in the stream at which the source's access rights changed
    /// ([`super::source::MonitorUpdate::rights_changed`]): a value posted
    /// before it never folds with one posted after it.
    fn is_rights_change(&self) -> bool {
        false
    }

    /// The bytes this element holds while it is queued, counted against the
    /// one bound over all the monitors of a connection. An element that owns
    /// heap data has to add it.
    fn queued_bytes(&self) -> usize {
        size_of_val(self)
    }
}

impl SquashTail for PvField {
    /// A `SharedPV` stores whole values, so the newest one is the state.
    fn squash(&mut self, newer: Self) {
        *self = newer;
    }

    fn queued_bytes(&self) -> usize {
        held_bytes(self)
    }
}

impl<T> MonitorRing<T> {
    /// A ring of at most `limit` queued elements (at least one) and its
    /// producer endpoint. This is how a [`ChannelSource`] outside this crate
    /// serves [`MonitorStream::Ring`] directly instead of pumping its own
    /// queue into a channel from a task per subscriber.
    ///
    /// [`ChannelSource`]: super::source::ChannelSource
    pub fn bounded(limit: usize) -> (MonitorOutbox<T>, MonitorRing<T>) {
        make_monitor_queue(limit)
    }

    /// This ring, owning `producers` until it drops, besides what it owns
    /// already.
    pub fn holding(mut self, producers: impl Send + Sync + 'static) -> Self {
        self._producers = Some(match self._producers.take() {
            Some(held) => Box::new((held, producers)),
            None => Box::new(producers),
        });
        self
    }

    /// This ring for a reader to whom all of an element counts, marked or not:
    /// none is cut down to its marked leaves, and a full ring folds into its
    /// tail without joining two before it.
    pub fn whole(self) -> Self {
        self.shared.inner.lock().items.keep_whole();
        self
    }

    /// Count this queue's depth and squashes into the op's `stat` from now on.
    pub(crate) fn report_into(&self, stat: &Arc<super::peers::MonitorStat>) {
        let _ = self.shared.stat.set(Arc::clone(stat));
    }

    /// Whether the producer has closed, so what is queued is all that will
    /// come.
    pub(crate) fn producer_done(&self) -> bool {
        self.shared.inner.lock().producer_done
    }

    /// The elements queued now.
    pub(crate) fn queued(&self) -> usize {
        self.shared.inner.lock().items.len()
    }

    /// The reply the next element stands behind.
    pub(crate) fn front_behind(&self) -> Option<u64> {
        self.shared.inner.lock().items.front_behind()
    }

    pub(crate) fn sealer(&self) -> Arc<dyn SealQueue>
    where
        T: Send + 'static,
    {
        self.shared.clone()
    }
}

impl<T: SquashTail> MonitorRing<T> {
    /// Queue only what the op's request mask `selects`, from now on and out of
    /// what is queued already, so an update outside the mask never takes a
    /// slot or squashes a real one (pvxs `servermon.cpp:261-265`). `first`:
    /// the ring's first element is the op's first post, exempt from the test.
    pub(crate) fn admit_only(&self, first: bool, selects: Box<dyn FnMut(&T) -> bool + Send>) {
        let mut inner = self.shared.inner.lock();
        let mut admission = Admission { first, selects };
        inner.items.retain(|v| admission.admits(v));
        inner.admission = Some(admission);
    }

    /// Count what this ring holds, now and from now on, against the
    /// connection's `budget`.
    pub(crate) fn charge_to(&self, budget: &Arc<QueueBudget>) {
        let mut inner = self.shared.inner.lock();
        let opened = budget.replies.latest();
        let held = inner.items.take().map(|(value, _)| (value, opened));
        inner.items.charge_to(Arc::clone(budget));
        inner.opened = opened;
        self.requeue(&mut inner, held);
    }

    /// Make `seed` the op's first post, ahead of what was posted since the
    /// ring was handed out. pvxs posts the connect-time value into the op's
    /// queue like any update (`servermon.cpp:273`), so it takes one of the
    /// `queueSize` slots, and what follows it queues and squashes behind it.
    pub(crate) fn put_first(&self, seed: T) {
        let mut inner = self.shared.inner.lock();
        let behind = inner.items.take();
        let opened = inner.opened;
        inner.post_behind(seed, false, opened);
        self.requeue(&mut inner, behind);
        drop(inner);
        self.shared.reader.wake();
    }

    /// [`Self::put_first`] for a seed the reader keeps as another element
    /// type, a mapped ring's: the ring holds its slot until
    /// [`Self::release_first`].
    pub(crate) fn hold_first(&self) {
        let mut inner = self.shared.inner.lock();
        inner.seat = Seat::Held { fold: None };
        let behind = inner.items.take();
        self.requeue(&mut inner, behind);
    }

    /// Give back the slot [`Self::hold_first`] took, as the reader takes the
    /// seed, with what folded into it meanwhile.
    pub(crate) fn release_first(&self) -> Option<T> {
        match std::mem::replace(&mut self.shared.inner.lock().seat, Seat::Free) {
            Seat::Held { fold } => fold,
            Seat::Free => None,
        }
    }

    /// Post `updates` again, after the seed, each behind the reply it stood
    /// behind.
    fn requeue(&self, inner: &mut MonitorQueueInner<T>, updates: impl Iterator<Item = (T, u64)>) {
        for (value, behind) in updates {
            let posted = inner.post_behind(value, false, behind);
            if let Some(stat) = self.shared.stat.get() {
                posted.count_into(stat);
            }
        }
    }
}

fn make_monitor_queue<T>(limit: usize) -> (MonitorOutbox<T>, MonitorRing<T>) {
    let limit = limit.max(1);
    let shared = Arc::new(MonitorQueueShared {
        inner: Mutex::new(MonitorQueueInner {
            items: UpdateQueue::new(None),
            limit,
            producer_done: false,
            sealed: false,
            admission: None,
            seat: Seat::Free,
            opened: 0,
        }),
        reader: epics_base_rs::runtime::sync::AtomicWaker::new(),
        receiver_dropped: AtomicBool::new(false),
        // Exactly one producer endpoint exists at creation.
        producer_count: AtomicUsize::new(1),
        stat: std::sync::OnceLock::new(),
    });
    (
        MonitorOutbox {
            shared: Arc::clone(&shared),
        },
        MonitorRing {
            shared,
            _producers: None,
        },
    )
}

impl<T: SquashTail> MonitorOutbox<T> {
    /// Post a value. `maybe=false`: full queue → squash tail (pvxs servermon.cpp:283-286,
    /// the element's [`SquashTail`] rule). `maybe=true`: full queue → drop silently.
    /// Returns `false` when the receiver has been dropped (caller should remove this outbox).
    pub fn post(&self, value: T, maybe: bool) -> bool {
        let mut inner = self.shared.inner.lock();
        if self.is_closed() {
            return false;
        }
        if inner.producer_done || inner.sealed {
            // Producer already closed; keep outbox alive so Drop delivers the signal.
            return true;
        }
        if let Some(admission) = inner.admission.as_mut()
            && !admission.admits(&value)
        {
            return true;
        }
        let posted = inner.post(value, maybe);
        if let Some(stat) = self.shared.stat.get() {
            posted.count_into(stat);
        }
        drop(inner);
        self.shared.reader.wake();
        !self.is_closed()
    }
}

impl<T> MonitorOutbox<T> {
    /// True once the ring's receiver was dropped: nothing posted here can
    /// be delivered any more, so the holder should drop this endpoint.
    pub fn is_closed(&self) -> bool {
        self.shared.receiver_dropped.load(Ordering::Relaxed)
    }

    #[cfg(test)]
    pub(crate) fn queued(&self) -> usize {
        self.shared.inner.lock().items.len()
    }
}

impl<T: SquashTail> MonitorOutbox<T> {
    /// [`UpdateQueue::change_last`] on this ring.
    pub(crate) fn change_last(&self, change: impl FnOnce(&mut T) -> bool) {
        self.shared.inner.lock().items.change_last(change);
    }
}

impl<T> Clone for MonitorOutbox<T> {
    fn clone(&self) -> Self {
        // every live endpoint counts. A clone made for a
        // lock-free post is a producer endpoint until it drops.
        self.shared.producer_count.fetch_add(1, Ordering::AcqRel);
        Self {
            shared: Arc::clone(&self.shared),
        }
    }
}

impl<T> Drop for MonitorOutbox<T> {
    fn drop(&mut self) {
        // signal `producer_done` only when the *last* producer
        // endpoint for this queue drops. A transient clone (e.g. the
        // `put_delta` snapshot) drops first while the canonical outbox
        // held in `SharedPV::subscribers` is still alive, so the
        // subscriber's inbox is not closed by an internal clone.
        if self.shared.producer_count.fetch_sub(1, Ordering::AcqRel) == 1 {
            let mut inner = self.shared.inner.lock();
            inner.producer_done = !inner.sealed;
            drop(inner);
            self.shared.reader.wake();
        }
    }
}

impl<T> Drop for MonitorRing<T> {
    /// Closed under the ring's lock, so no post queues, or charges the
    /// connection, behind what is dropped here.
    fn drop(&mut self) {
        let mut inner = self.shared.inner.lock();
        self.shared.receiver_dropped.store(true, Ordering::Relaxed);
        let queued = inner.items.take();
        drop(inner);
        drop(queued);
    }
}

impl<T> MonitorRing<T> {
    /// Async receive. Returns `None` when the producer closed and the queue is drained.
    pub async fn recv(&mut self) -> Option<T> {
        std::future::poll_fn(|cx| {
            self.shared.reader.register(cx.waker());
            match self.try_recv() {
                Ok(v) => std::task::Poll::Ready(Some(v)),
                Err(TryRecvError::Disconnected) => std::task::Poll::Ready(None),
                Err(TryRecvError::Empty) => std::task::Poll::Pending,
            }
        })
        .await
    }

    /// Whether the ring holds an update or its end, taking nothing; `cx` is
    /// woken by the next post.
    pub(crate) fn poll_holds(&self, cx: &std::task::Context<'_>) -> bool {
        self.shared.reader.register(cx.waker());
        let inner = self.shared.inner.lock();
        !inner.items.is_empty() || inner.producer_done
    }

    /// Non-blocking [`Self::recv`] — the port of
    /// [`EvQue::try_next`](epics_base_rs::server::event_queue) (`event_queue.rs:371`),
    /// which is what `EventReader::try_recv` exposes on the CA side.
    ///
    /// Exists so a **blocking** per-connection drain loop can poll this ring
    /// without entering async at all: the RTEMS backend has no reactor, so the
    /// operation thread takes what is queued with this and only parks (via
    /// `block_on_sync` → `park_on`) when everything is drained. The ring itself
    /// is already runtime-agnostic — `Mutex<VecDeque>` plus an `AtomicWaker`
    /// that stores no reactor state — so this method is the last piece a
    /// non-async consumer needed.
    ///
    /// **Drain-before-close, same as [`Self::recv`].** Items are inspected before
    /// `producer_done`, so a closed producer whose queue still holds values keeps
    /// yielding `Ok` and only reports `Disconnected` once empty. Reversing the two
    /// would silently swallow the tail of a monitor whose PV just closed.
    ///
    /// Unlike [`Self::recv`] this registers no waker first. Registering
    /// exists to close the check/await race — a post landing between the check
    /// and the wait still wakes the reader. There is no
    /// await here, so there is no race to close and no waker to register;
    /// `EvQue::try_next` likewise takes the lock and nothing else. The ordering
    /// discipline that *does* carry over is the one above: one lock acquisition,
    /// items examined before the closed flag.
    ///
    /// The error type is our channel's `TryRecvError` rather than a
    /// private mirror so that a consumer polling this ring and a consumer polling
    /// an mpsc-backed monitor stream read identically — the server's existing
    /// drain idiom (`tcp.rs:2245`, `while let Ok(e) = rx.try_recv()`) works over
    /// either without a conversion at the seam.
    #[inline(always)]
    pub fn try_recv(&mut self) -> Result<T, TryRecvError> {
        let mut inner = self.shared.inner.lock();
        if let Some(v) = inner.items.pop_due() {
            return Ok(v);
        }
        if inner.producer_done && inner.items.is_empty() {
            return Err(TryRecvError::Disconnected);
        }
        Err(TryRecvError::Empty)
    }
}

// ─────────────────────────────────────────────────────────────────────────────

/// Open/closed lifecycle of a SharedPV's published type + value.
///
/// pvxs keys the entire open-state on a single member, `impl->current`
/// (`sharedpv.cpp:391` `isOpen() = !!impl->current`): `open()` sets it,
/// `close()` clears it (`:404-405`), and `fetch()` throws `"open() first"`
/// whenever it is empty (`:443-469`). Modelling the descriptor and value
/// only inside the `Open` variant reproduces that single source of truth:
/// "closed ⟹ nothing readable" holds by construction, because there is no
/// desc/value field to read while `Closed`. This is what stops a closed PV
/// from surfacing a stale descriptor/value through `current()` /
/// `introspection()` (and hence GET / GET_FIELD), the way three independent
/// `desc`/`value`/`is_open` fields allowed when `close()` only flipped the
/// flag.
enum PvState {
    /// Not opened (or closed): no descriptor or value exists.
    Closed,
    /// Opened: the declared type, the most recent value, and the fields of
    /// it that `open()` and the posts since have assigned — pvxs
    /// `impl->current`'s marks, which a GET and a monitor's first update
    /// frame (`sharedpv.cpp:209-212`, `:286`). Wire bit numbering of
    /// `desc`; the root bit means every field.
    Open {
        desc: Arc<FieldDesc>,
        /// Shared with every post of it that a monitor still holds.
        value: Arc<PvField>,
        marks: BitSet,
        posted: PostedMarks,
    },
}

/// The marks the last post handed its monitors. A post that repeats them
/// hands over that same set, not a copy.
#[derive(Default)]
struct PostedMarks(Option<Marks>);

impl PostedMarks {
    /// `marks` as the set a monitor gets: `None` for every field.
    fn marks(&mut self, desc: &Arc<FieldDesc>, marks: &BitSet) -> Option<&Marks> {
        if marks.get(0) {
            return None;
        }
        if !matches!(&self.0, Some(Marks::Bits { bits, .. }) if **bits == *marks) {
            self.0 = Some(Marks::Bits {
                desc: desc.clone(),
                bits: marks.clone().into(),
            });
        }
        self.0.as_ref()
    }
}

/// The marks of a wholly-assigned value: the root bit.
fn every_field() -> BitSet {
    let mut marks = BitSet::new();
    marks.set(0);
    marks
}

/// `marks` with every field under a marked node marked, so that a field can
/// be asked for by its own path.
fn mark_subtrees(desc: &FieldDesc, marks: &BitSet) -> BitSet {
    fn walk(desc: &FieldDesc, bit: usize, marks: &BitSet, out: &mut BitSet) {
        if marks.get(bit) {
            for b in bit..bit + desc.total_bits() {
                out.set(b);
            }
        } else if let FieldDesc::Structure { fields, .. } = desc {
            let mut child_bit = bit + 1;
            for (_, child) in fields {
                walk(child, child_bit, marks, out);
                child_bit += child.total_bits();
            }
        }
    }
    let mut out = BitSet::new();
    walk(desc, 0, marks, &mut out);
    out
}

/// A monitor subscriber, in the form it subscribed for.
enum Subscriber {
    /// [`SharedPV::subscribe`]: whole values; a `PvField` carries no marks.
    Value(MonitorOutbox),
    /// [`SharedPV::subscribe_seeded`]: each post with the fields it assigned,
    /// as pvxs queues the posted `Value` itself (`sharedpv.cpp:447-452`).
    Marked(MonitorOutbox<MonitorUpdate>),
}

impl Subscriber {
    fn post(&self, value: &Arc<PvField>, marked: Option<&Marks>) {
        match self {
            Self::Value(tx) => tx.post(PvField::clone(value), false),
            Self::Marked(tx) => tx.post(
                MonitorUpdate {
                    value: Arc::clone(value).into(),
                    marked: marked.cloned(),
                    type_changed: false,
                    rights_changed: false,
                    overrun: Vec::new(),
                },
                false,
            ),
        };
    }
}

/// The monitors of a PV, in the order they subscribed. Each is here for as
/// long as its reader holds the ring: the ring's [`Subscription`] takes it out.
#[derive(Default)]
struct Subscribers {
    next_id: u64,
    live: Vec<(u64, Subscriber)>,
}

impl Subscribers {
    fn add(&mut self, subscriber: Subscriber) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        self.live.push((id, subscriber));
        id
    }

    fn remove(&mut self, id: u64) -> Option<Subscriber> {
        let at = self.live.binary_search_by_key(&id, |(id, _)| *id).ok()?;
        Some(self.live.remove(at).1)
    }

    fn clear(&mut self) {
        self.live.clear();
    }

    fn len(&self) -> usize {
        self.live.len()
    }

    /// Queue a post of `value`, which assigned `marked` (`None`: all of it),
    /// on every subscriber. A full queue squashes its tail (pvxs
    /// `servermon.cpp:283-286`).
    fn deliver(&self, value: &Arc<PvField>, marked: Option<&Marks>) {
        for (_, subscriber) in &self.live {
            subscriber.post(value, marked);
        }
    }
}

/// A ring's place in [`Subscribers`], given up when the ring drops (pvxs
/// `sharedpv.cpp:84-88`).
struct Subscription {
    pv: Weak<Mutex<Inner>>,
    id: u64,
}

impl Drop for Subscription {
    fn drop(&mut self) {
        if let Some(pv) = self.pv.upgrade() {
            let _gone = pv.lock().subscribers.remove(self.id);
        }
    }
}

/// The channels attached to a PV, as pvxs `impl->channels`.
#[derive(Default)]
struct AttachedChannels {
    open: HashSet<ChannelControl>,
    /// Closed by [`SharedPV::close`], teardown not reported yet.
    closing: HashSet<ChannelControl>,
}

impl AttachedChannels {
    /// Whether `channel` is the first. One that attaches after
    /// [`Self::close`] is, whether or not the closed ones are gone yet:
    /// pvxs `close()` moves its set out (`sharedpv.cpp:408`).
    fn attach(&mut self, channel: &ChannelControl) -> bool {
        let first = self.open.is_empty();
        self.open.insert(channel.clone()) && first
    }

    /// Whether `channel` was the last.
    fn detach(&mut self, channel: &ChannelControl) -> bool {
        (self.open.remove(channel) || self.closing.remove(channel))
            && self.open.is_empty()
            && self.closing.is_empty()
    }

    /// Closes every channel, so that none open on this opening of the PV is
    /// left when the lock that guards this set lets the next one in.
    fn close(&mut self) {
        for channel in self.open.drain() {
            channel.close();
            self.closing.insert(channel);
        }
    }

    /// The first connection of those open was told.
    fn opened(&self) {
        self.open.iter().for_each(ChannelControl::opened);
    }
}

/// A change of [`AttachedChannels`] that has a callback.
#[derive(Clone, Copy, PartialEq)]
enum LifecycleEdge {
    FirstConnect,
    LastDisconnect,
}

/// Per-PV state stored inside [`SharedPV`].
struct Inner {
    /// Published type + value, or `Closed`. Single source of truth for
    /// open-state (pvxs `impl->current`).
    state: PvState,
    subscribers: Subscribers,
    /// See [`WatermarkFn`].
    pub low_watermark: usize,
    pub high_watermark: usize,
    /// PUT policy: reject / mailbox / read-only / custom handler. The
    /// single source of truth for both write dispatch and `is_writable`
    /// (pvxs `onPut` parity — see [`PutPolicy`]).
    put_policy: PutPolicy,
    /// Optional user RPC handler; when None RPC returns "not
    /// supported". pvxs `onRPC` parity.
    on_rpc: Option<OnRpcFn>,
    /// Optional async RPC handler. Takes precedence over `on_rpc`
    /// when both are set. Used by the `service` framework
    /// (`#[pva_service]`) so dispatch can run on the calling task's
    /// own runtime without `block_in_place`/`block_on`.
    on_rpc_async: Option<OnRpcAsyncFn>,
    /// Driven by the server's CREATE_CHANNEL / channel-teardown owner, NOT
    /// by monitor subscriptions.
    channels: AttachedChannels,
    /// The edges whose callbacks have not returned yet, in the order the
    /// channel set changed. While there are any, one thread runs them, as
    /// pvxs's one server worker does.
    untold: VecDeque<LifecycleEdge>,
    /// First-channel-attached hook (pvxs `onFirstConnect`). Fires when
    /// the first channel attaches, independent of monitor subscribers.
    on_first_connect: Option<LifecycleFn>,
    /// Last-channel-detached hook (pvxs `onLastDisconnect`). Fires when
    /// the last channel detaches, independent of monitor subscribers.
    on_last_disconnect: Option<LifecycleFn>,
    on_high_mark: Option<WatermarkFn>,
    on_low_mark: Option<WatermarkFn>,
    /// monitor start/stop hook (pvxs `onStart`). See
    /// [`OnStartFn`].
    on_start: Option<OnStartFn>,
}

impl Default for Inner {
    fn default() -> Self {
        Self {
            state: PvState::Closed,
            subscribers: Subscribers::default(),
            low_watermark: 4,
            high_watermark: 64,
            put_policy: PutPolicy::Reject,
            on_rpc: None,
            on_rpc_async: None,
            channels: AttachedChannels::default(),
            untold: VecDeque::new(),
            on_first_connect: None,
            on_last_disconnect: None,
            on_high_mark: None,
            on_low_mark: None,
            on_start: None,
        }
    }
}

/// Server-side handle for a single PV's value + subscriber set.
///
/// Cheap to clone: it's just an `Arc<Mutex<...>>`.
#[derive(Clone)]
pub struct SharedPV {
    inner: Arc<Mutex<Inner>>,
    /// Woken by [`Self::open`], awaited by [`Self::wait_open`]. This is
    /// the port's `pending`/`mpending`: pvxs holds the parked ops in the
    /// PV and walks them in `open()` (`sharedpv.cpp:239-249`, `:259-275`,
    /// `:348-384`); here the parked op is a task suspended on this
    /// notify, so `open()` releases them all with one `notify_waiters`
    /// and the server never has to own a second copy of the op set.
    opened: Arc<tokio::sync::Notify>,
}

impl SharedPV {
    /// New, unopened SharedPV. open() must be called before serving GETs.
    ///
    /// A plain `SharedPV` has NO PUT handler, so it is NOT writable —
    /// a client PUT is rejected (pvxs `sharedpv.cpp:209-227`). Build a
    /// writable PV with [`Self::build_mailbox`], a read-only one that
    /// explicitly refuses writes with [`Self::build_readonly`], or
    /// install a custom [`Self::on_put`] handler.
    pub fn new() -> Self {
        Self {
            inner: Arc::new(Mutex::new(Inner::default())),
            opened: Arc::new(tokio::sync::Notify::new()),
        }
    }

    /// A writable "mailbox" PV: a client PUT stores the value and posts
    /// it to all subscribers. Mirrors pvxs `SharedPV::buildMailbox`
    /// (`sharedpv.cpp:106-132`) — it installs an `onPut` handler that
    /// `post`s the value, additionally stamping `timeStamp` with the
    /// server's current time when the client's PUT marked neither the
    /// timeStamp field nor any of its children (`sharedpv.cpp:113-121`).
    /// A client-supplied (marked) timeStamp is preserved. See
    /// `Self::fill_mailbox_timestamp`.
    pub fn build_mailbox() -> Self {
        let pv = Self::new();
        pv.inner.lock().put_policy = PutPolicy::Mailbox;
        pv
    }

    /// A read-only PV that explicitly refuses writes. Mirrors pvxs
    /// `SharedPV::buildReadonly` (`sharedpv.cpp:135-144`), whose `onPut`
    /// handler replies `"Read-only PV"`. Reports `is_writable() == false`.
    pub fn build_readonly() -> Self {
        let pv = Self::new();
        pv.inner.lock().put_policy = PutPolicy::Readonly;
        pv
    }

    /// Whether this PV *accepts* client writes. `true` only for a
    /// mailbox ([`Self::build_mailbox`]) or a custom handler
    /// ([`Self::on_put`]); `false` for a plain [`Self::new`] (PUT
    /// rejected) and for [`Self::build_readonly`] (writes refused).
    /// pvxs has no implicit-writable `SharedPV`.
    pub fn is_writable(&self) -> bool {
        self.inner.lock().put_policy.is_writable()
    }

    /// Declare the type and seed the initial value, transitioning the
    /// PV from `PvState::Closed` to `PvState::Open`.
    ///
    /// Returns `Err` if the PV is already open. pvxs `sharedpv.cpp:357-358`
    /// throws `"close() first"` when `impl->current` is already set, so a
    /// republish of the type/value requires an explicit [`Self::close`]
    /// first. The rejection keys off the `PvState::Open` discriminant that
    /// stores the descriptor and value — not a side `is_open` flag — so
    /// "open ⟺ a descriptor+value exist" holds by construction: a second
    /// `open()` cannot swap the descriptor out from under monitor
    /// operations that captured the old introspection at subscribe time.
    ///
    /// `initial` counts as wholly assigned; [`Self::open_value`] opens on a
    /// value with the marks it carries.
    pub fn open(&self, desc: FieldDesc, initial: PvField) -> crate::error::PvaResult<()> {
        self.open_marked(desc, initial, every_field())
    }

    /// [`Self::open`] on a value that keeps its marks, as pvxs `open()` keeps
    /// `initial`'s (`sharedpv.cpp:378`): only the marked fields reach a GET
    /// or a monitor's first update until a post assigns more. A value from
    /// `Value::create_from` marks nothing, as pvxs `TypeDef::create()`.
    pub fn open_value(&self, initial: Value) -> crate::error::PvaResult<()> {
        let (desc, value, marks) = initial.into_parts();
        self.open_marked(desc, value, marks)
    }

    fn open_marked(
        &self,
        desc: FieldDesc,
        initial: PvField,
        marks: BitSet,
    ) -> crate::error::PvaResult<()> {
        let mut g = self.inner.lock();
        if matches!(g.state, PvState::Open { .. }) {
            return Err(crate::error::PvaError::Protocol(
                "SharedPV already open; close() first".to_string(),
            ));
        }
        // The seeded value must fit its descriptor — the SAME guard
        // `try_post_checked`/`put_delta` enforce on every later write.
        // Without it the first value had weaker invariants than all
        // subsequent ones, so a startup-only descriptor/value mismatch
        // could be encoded under the advertised descriptor on the very
        // first GET / monitor snapshot.
        if let Err(e) = crate::pvdata::value_goes_as(&initial, &desc) {
            return Err(crate::error::PvaError::InvalidValue(format!(
                "SharedPV::open: initial value does not fit descriptor ({e})"
            )));
        }
        g.state = PvState::Open {
            desc: Arc::new(desc),
            value: Arc::new(initial),
            marks,
            posted: PostedMarks::default(),
        };
        drop(g);
        // Release every op parked on the closed PV. pvxs moves `pending`
        // and `mpending` out here and runs `connectOp`/`connectSub` on
        // each (`sharedpv.cpp:355-384`); the parked op is a suspended
        // task in this port, so waking them is the same act.
        self.opened.notify_waiters();
        Ok(())
    }

    /// Resolve to this PV's descriptor, waiting for [`Self::open`] if it
    /// has not been called yet.
    ///
    /// The awaiting side of pvxs's parked-op sets: `SharedPV::onOp`
    /// inserts a `ConnectOp` into `pending` when `!self->current`
    /// (`sharedpv.cpp:239-249`) and `onSubscribe` puts a `MonitorSetupOp`
    /// into `mpending` (`:259-275`) rather than answering an error, and
    /// `SharedPV::open` completes them all (`:348-384`). Cancelling this
    /// future is the whole of pvxs's `conn->onClose` erasing the op from
    /// the set — nothing else has to be undone.
    pub async fn wait_open(&self) -> FieldDesc {
        loop {
            // Register for the wake BEFORE re-reading the state, so an
            // `open()` landing between the two is not missed.
            let waiting = self.opened.notified();
            if let Some(desc) = self.introspection() {
                return desc;
            }
            waiting.await;
        }
    }

    /// Returns true iff the PV has been opened.
    pub fn is_open(&self) -> bool {
        matches!(self.inner.lock().state, PvState::Open { .. })
    }

    /// Close the PV: clear its descriptor and value, drop all subscribers,
    /// AND force-disconnect every attached server channel. After close,
    /// `current()` / `introspection()` (and thus GET / GET_FIELD) return
    /// `None` until `open()` is called again — pvxs `sharedpv.cpp:404-405`
    /// clears `impl->current`, which is what makes `fetch()` throw
    /// `"open() first"` afterwards (`:443-469`).
    ///
    /// The channels are the ones [`Self::attach_channel`] was given
    /// (pvxs `sharedpv.cpp:407-414`), so none is served from two openings,
    /// which may be of two types. A client that asks again reattaches:
    /// withdraw the name with [`SharedSource::remove`] to keep it out.
    pub fn close(&self) {
        let mut g = self.inner.lock();
        g.state = PvState::Closed;
        // The channels first: a subscription dropped before its channel closes
        // has ended, and the client takes its FINISH for good.
        g.channels.close();
        g.subscribers.clear();
    }

    /// Type descriptor (None while closed).
    pub fn introspection(&self) -> Option<FieldDesc> {
        match &self.inner.lock().state {
            PvState::Open { desc, .. } => Some(FieldDesc::clone(desc)),
            PvState::Closed => None,
        }
    }

    /// Current value (None while closed).
    pub fn current(&self) -> Option<PvField> {
        match &self.inner.lock().state {
            PvState::Open { value, .. } => Some(PvField::clone(value)),
            PvState::Closed => None,
        }
    }

    /// Push a new value to all subscribers; lossy semantics — drops
    /// updates when a subscriber's outbox is full. Returns the number
    /// of subscribers we successfully sent to.
    ///
    /// a descriptor/value mismatch is logged at warn level
    /// and the post is dropped (returns 0). The shape is "best
    /// effort" because `-> usize` predates Result-typed posts;
    /// internal callers that can handle a Result should use
    /// [`Self::try_post_checked`] instead, which mirrors pvxs
    /// `sharedpv.cpp:417-431` and refuses post on:
    /// (a) PV not yet opened, (b) descriptor mismatch.
    pub fn try_post(&self, value: PvField) -> usize {
        if let Err(e) = self.try_post_checked(value) {
            tracing::warn!(
                error = %e,
                "SharedPV::try_post: dropped — value does not fit opened descriptor"
            );
            return 0;
        }
        // `try_post_checked` already updated `value` + delivered to
        // every live subscriber. It does not return a count; we
        // recompute by inspecting subscriber map size after the
        // post (a transient under-count under heavy churn is
        // acceptable for the legacy `-> usize` API).
        let g = self.inner.lock();
        g.subscribers.len()
    }

    /// Result-typed post with descriptor enforcement.
    /// mirrors pvxs `sharedpv.cpp:417-431`. Returns `Err` when the
    /// PV is not yet opened, or when the value's runtime shape
    /// does not fit the opened descriptor. Subscribers see the new
    /// value only on `Ok`.
    pub fn try_post_checked(&self, value: PvField) -> crate::error::PvaResult<usize> {
        let mut g = self.inner.lock();
        let inner = &mut *g;
        let PvState::Open {
            desc,
            value: cur,
            marks,
            ..
        } = &mut inner.state
        else {
            return Err(crate::error::PvaError::Protocol(
                "SharedPV not open".to_string(),
            ));
        };
        if let Err(e) = crate::pvdata::value_goes_as(&value, desc) {
            return Err(crate::error::PvaError::InvalidValue(format!(
                "SharedPV::try_post: value does not fit opened descriptor ({e})"
            )));
        }
        let value = Arc::new(value);
        inner.subscribers.deliver(&value, None);
        *cur = value;
        *marks = every_field();
        Ok(inner.subscribers.len())
    }

    /// Post by delta: copy the leaves `marks` selects out of `delta` into
    /// the stored value, in place, and deliver the result — pvxs
    /// `SharedPV::post` (`sharedpv.cpp:417-441`), whose store step is
    /// `current.assign(val)`, a copy of the marked fields only. Where
    /// [`Self::try_post_checked`] replaces the whole value and checks all
    /// of it, this checks and copies only what is marked
    /// ([`crate::pvdata::apply_marked_delta`]): an unmarked leaf of
    /// `delta` is neither read nor checked, and `delta` is borrowed, so a
    /// producer that keeps its value pays no clone. `marks` uses the wire
    /// bit numbering of the opened descriptor. Nothing changes on `Err`.
    /// `marks` joins the stored value's marks, and a monitor gets this post
    /// with `marks` alone, as pvxs queues `val` (`sharedpv.cpp:447-452`).
    /// Returns the live subscriber count, like `try_post_checked`.
    pub fn post_delta(
        &self,
        marks: &crate::proto::BitSet,
        delta: &PvField,
    ) -> crate::error::PvaResult<usize> {
        self.post_marked(None, marks, delta)
    }

    /// [`Self::post_delta`] of a value that carries its own type and marks,
    /// such as the one an [`Self::on_put`] handler gets. `Err` when that
    /// type is not the opened one (pvxs `sharedpv.cpp:428-429`).
    pub fn post_value(&self, value: &Value) -> crate::error::PvaResult<usize> {
        self.post_marked(Some(value.desc()), value.marks(), value.field())
    }

    fn post_marked(
        &self,
        of_type: Option<&FieldDesc>,
        marks: &BitSet,
        delta: &PvField,
    ) -> crate::error::PvaResult<usize> {
        let mut g = self.inner.lock();
        let inner = &mut *g;
        let PvState::Open {
            desc,
            value: cur,
            marks: assigned,
            posted,
        } = &mut inner.state
        else {
            return Err(crate::error::PvaError::Protocol(
                "SharedPV not open".to_string(),
            ));
        };
        if of_type.is_some_and(|t| *t != **desc) {
            return Err(crate::error::PvaError::InvalidValue(
                "SharedPV::post_value: not the opened type".to_string(),
            ));
        }
        crate::pvdata::apply_marked_delta(desc, marks, 0, delta, Arc::make_mut(cur)).map_err(
            |e| {
                crate::error::PvaError::InvalidValue(format!(
                    "SharedPV::post_delta: delta does not fit opened descriptor ({e})"
                ))
            },
        )?;
        assigned.union_with(marks);
        let marked = posted.marks(desc, marks);
        inner.subscribers.deliver(cur, marked);
        Ok(inner.subscribers.len())
    }

    /// Read the opened descriptor and current value under the PV lock,
    /// cloning neither ([`Self::introspection`] and [`Self::current`]
    /// clone). `None` while closed. `f` must not touch this PV.
    pub fn with_current<R>(&self, f: impl FnOnce(&FieldDesc, &PvField) -> R) -> Option<R> {
        match &self.inner.lock().state {
            PvState::Open { desc, value, .. } => Some(f(desc, value)),
            PvState::Closed => None,
        }
    }

    /// Add a subscriber. Returns a [`MonitorInbox`] that yields posted values
    /// with squash-to-tail semantics (pvxs `servermon.cpp:283-286`) when the
    /// `limit`-deep queue is full. Drops on the receiver side translate to
    /// outbox removal on the next post.
    ///
    /// `limit` is the maximum number of unread events; pvxs default is 4
    /// (`servermon.cpp:66`). Values ≥ 1 are accepted; 0 is clamped to 1.
    pub fn subscribe(&self, limit: usize) -> Option<MonitorInbox> {
        // A monitor subscription is NOT a channel-lifecycle edge: pvxs
        // tracks monitor `subscribers` separately from `impl->channels`
        // and does NOT run onFirstConnect/onLastDisconnect off subscriber
        // counts (sharedpv.cpp:252-275). The first/last hooks are driven
        // by `attach_channel`/`detach_channel` instead.
        let mut g = self.inner.lock();
        let PvState::Open { value, .. } = &g.state else {
            return None;
        };
        // Initial value: queue is empty so limit not yet reached.
        let initial = PvField::clone(value);
        let (outbox, inbox) = make_monitor_queue(limit);
        outbox.post(initial, false);
        let id = g.subscribers.add(Subscriber::Value(outbox));
        Some(inbox.holding(self.subscription(id)))
    }

    /// Add an **updates-only** subscriber and atomically capture the
    /// current value as the connect-time monitor seed — both under one
    /// `inner` lock, so no `post`/`put` can slip between the snapshot and
    /// registration. This is the single-seed counterpart of
    /// [`Self::subscribe`]: the returned `inbox` carries only
    /// post-registration events, and the caller emits `initial` itself
    /// (the server does this via [`crate::server_native::source::SubscriptionSeed`]).
    /// Returns `None` only when the PV is not open. The seed is
    /// [`Self::read`]'s, and each queued update carries the marks of its
    /// post, as pvxs's `connectSub(current.clone())` and posted `val`.
    pub fn subscribe_seeded(
        &self,
        limit: usize,
    ) -> Option<(SourceRead, MonitorRing<MonitorUpdate>)> {
        let mut g = self.inner.lock();
        let initial = Self::read_open(&g.state)?;
        let (outbox, inbox) = make_monitor_queue(limit);
        let id = g.subscribers.add(Subscriber::Marked(outbox));
        Some((initial, inbox.holding(self.subscription(id))))
    }

    fn subscription(&self, id: u64) -> Subscription {
        Subscription {
            pv: Arc::downgrade(&self.inner),
            id,
        }
    }

    /// The current value with the fields assigned into it (None while
    /// closed): what a GET frames, pvxs `onGet`'s `current.clone()`
    /// (`sharedpv.cpp:209-212`).
    pub fn read(&self) -> Option<SourceRead> {
        Self::read_open(&self.inner.lock().state)
    }

    fn read_open(state: &PvState) -> Option<SourceRead> {
        let PvState::Open {
            desc, value, marks, ..
        } = state
        else {
            return None;
        };
        Some(SourceRead {
            value: PvField::clone(value),
            marked: (!marks.get(0)).then(|| ReadMarks::Bits {
                desc: desc.clone(),
                bits: marks.clone(),
            }),
        })
    }

    /// Apply a PUT. When [`Self::on_put`] has been set, the user
    /// handler runs and is responsible for any side-effects /
    /// re-posting. When NO handler is installed the PUT is REJECTED —
    /// pvxs `sharedpv.cpp:209-227` replies `op->error(...)` for a
    /// plain `SharedPV` with no `onPut` rather than silently storing
    /// the value. A writable PV is built with [`Self::build_mailbox`]
    /// (posting handler) or [`Self::build_readonly`] (rejecting
    /// handler), or by installing a custom [`Self::on_put`].
    pub fn put(&self, value: PvField) -> Result<(), String> {
        if !self.is_open() {
            return Err("SharedPV not open".into());
        }
        let policy = self.inner.lock().put_policy.clone();
        match policy {
            PutPolicy::Reject => Err("PUT not supported by this PV".into()),
            PutPolicy::Readonly => Err("Read-only PV".into()),
            // Mailbox: store + post (descriptor-enforced).
            PutPolicy::Mailbox => self
                .try_post_checked(value)
                .map(|_| ())
                .map_err(|e| e.to_string()),
            PutPolicy::Custom(f) => {
                let desc = self.introspection().ok_or("SharedPV not open")?;
                let marks = mark_subtrees(&desc, &every_field());
                f(self, Value::from_parts(desc, value, marks))
            }
        }
    }

    /// Apply a **BitSet-delta PUT** atomically.
    ///
    /// PVA PUT data frames carry only the changed fields plus
    /// a changed-BitSet (pvData spec §5.4). Applying such a delta
    /// requires read-merge-write: read the PV's current "complete"
    /// value, overlay the marked fields from `delta`, store the
    /// result. Doing that as a separate `current()` then `put()` on
    /// the wire layer opens a TOCTOU lost-update window — two
    /// concurrent partial PUTs with disjoint changed-fields can both
    /// read the same prior, and the second write silently drops the
    /// first's fields.
    ///
    /// This method performs the read + merge + store under a SINGLE
    /// acquisition of the inner mutex, so concurrent delta PUTs
    /// serialize: the second writer's merge sees the first writer's
    /// stored value as its prior. `desc` is the PV introspection used
    /// for per-field bit numbering; `changed` is the wire changed-
    /// BitSet; `delta` is the decoded sparse value (unmarked leaves
    /// hold type defaults).
    ///
    /// A PV with an [`Self::on_put`] handler merges nothing: the handler
    /// gets `delta` and its marks, and [`Self::post_value`] is its merge.
    ///
    /// A PV with NO handler REJECTS the PUT (pvxs `sharedpv.cpp:209-227`
    /// — a plain `SharedPV` is not implicitly writable); the merged
    /// value is neither stored nor posted. Use [`Self::build_mailbox`]
    /// for a writable PV.
    pub fn put_delta(
        &self,
        desc: &FieldDesc,
        changed: &crate::proto::BitSet,
        delta: PvField,
    ) -> Result<(), String> {
        // Under the lock, dispatch on PUT policy. The merge
        // (`fill_unmarked_from_prior`, a pure function) is safe to call
        // while holding the parking_lot mutex.
        //
        // Reject/Readonly bail BEFORE merging so a non-writable PV's
        // stored value is never touched (pvxs `sharedpv.cpp:209-227`).
        //
        // MAILBOX merge + store + deliver all happen under THIS lock.
        // Storing under the lock gives the read-merge-write invariant
        // (two concurrent disjoint delta PUTs cannot both read the same
        // prior and clobber each other). Delivering under the SAME lock
        // closes the post-and-close race: `close()`
        // also takes `inner`, so a post and a close serialize exactly as
        // pvxs serializes `post()`/`close()` on `impl->lock`
        // (`sharedpv.cpp:394-407`) — there is no window in which a value
        // is delivered to a subscriber that `close()` already cleared.
        // (The prior design cloned `inner.subscribers` under the lock and
        // posted to the clone after releasing it; a `close()` landing in
        // that gap cleared the canonical set while the live clone still
        // delivered.) `MonitorOutbox::post` only locks its own per-queue
        // mutex (never `inner`), so holding `inner` across delivery cannot
        // deadlock. This mirrors `try_post_checked`'s in-lock delivery.
        // Only a CUSTOM handler is deferred OUTSIDE the lock (it may
        // re-enter the PV — post/close — so holding `inner` across it
        // would deadlock), exactly as `put` defers it.
        let handler = {
            let mut g = self.inner.lock();
            let inner = &mut *g;
            let policy = inner.put_policy.clone();
            match policy {
                PutPolicy::Reject => return Err("PUT not supported by this PV".into()),
                PutPolicy::Readonly => return Err("Read-only PV".into()),
                PutPolicy::Mailbox => {
                    let PvState::Open {
                        desc: opened,
                        value: prior,
                        marks,
                        posted: last,
                    } = &mut inner.state
                    else {
                        return Err("SharedPV not open".into());
                    };
                    let mut merged = crate::pvdata::encode::fill_unmarked_from_prior(
                        desc, changed, 0, delta, prior,
                    );
                    // pvxs `buildMailbox` installs an `onPut` that stamps an
                    // unmarked `timeStamp` with the server's current time
                    // before posting (`sharedpv.cpp:113-121`). Do that here,
                    // in the mailbox owner, so the stored+posted value
                    // carries a fresh timestamp when the client PUT left it
                    // unset. A client-marked timeStamp is preserved. The
                    // post assigns what the client marked plus the stamp.
                    let mut posted = changed.clone();
                    Self::fill_mailbox_timestamp(desc, &mut posted, &mut merged);
                    // descriptor enforcement for the store path: the
                    // merged value must fit the opened descriptor, not a
                    // stale peer-cached `desc` (pvxs `sharedpv.cpp:417-431`).
                    if let Err(e) = crate::pvdata::value_goes_as(&merged, opened) {
                        return Err(format!(
                            "SharedPV::put_delta: merged value does not fit opened descriptor ({e})"
                        ));
                    }
                    // Store + deliver atomically under this lock — the
                    // close-race fix. pvxs servermon.cpp:283-286:
                    // squash-to-tail for a normal post; retain drops
                    // receivers that have closed.
                    let posted = Renumber::between(desc, opened).apply(&posted);
                    let marked = last.marks(opened, &posted);
                    let merged = Arc::new(merged);
                    inner.subscribers.deliver(&merged, marked);
                    *prior = merged;
                    marks.union_with(&posted);
                    return Ok(());
                }
                PutPolicy::Custom(handler) => {
                    if matches!(inner.state, PvState::Closed) {
                        return Err("SharedPV not open".into());
                    }
                    handler
                }
            }
        };
        let marks = mark_subtrees(desc, changed);
        handler(self, Value::from_parts(desc.clone(), delta, marks))
    }

    /// pvxs `SharedPV::buildMailbox` `onPut` timestamp-fill
    /// (`sharedpv.cpp:113-121`): when the merged value carries a
    /// top-level `timeStamp` structure that the client marked neither at
    /// the root, at its own bit, nor at any descendant, stamp
    /// `secondsPastEpoch` / `nanoseconds` from the server's current POSIX
    /// time. A client-supplied (marked) timeStamp is left untouched.
    ///
    /// `desc` / `changed` use the wire bit numbering (pvData §5.4); the
    /// "marked" test covers the root bit (its only parent) and
    /// `[ts_bit, ts_bit + total_bits)` — the field's own bit plus every
    /// descendant — matching pvxs `isMarked(true, true)`. A stamped leaf
    /// is marked in `changed`, as pvxs's assignment marks it. Child
    /// leaves are rewritten in place, preserving their declared integer
    /// type so the merged value still fits the opened descriptor.
    /// Mailbox-only: a custom `on_put` handler owns its own timestamp
    /// policy, exactly as pvxs installs this fill only in `buildMailbox`
    /// (a full-value `post`/[`Self::put`] is not stamped).
    fn fill_mailbox_timestamp(desc: &FieldDesc, changed: &mut BitSet, value: &mut PvField) {
        use crate::pvdata::ScalarValue;
        // Locate the top-level `timeStamp` field and its bit offset
        // (root is bit 0; the first child is bit 1, then depth-first).
        let FieldDesc::Structure { fields, .. } = desc else {
            return;
        };
        let mut ts_bit = 1usize;
        let mut ts_desc = None;
        for (name, child) in fields {
            if name == "timeStamp" {
                ts_desc = Some(child);
                break;
            }
            ts_bit += child.total_bits();
        }
        // Only a `timeStamp` *structure* is stampable (pvxs writes the two
        // child leaves of `val["timeStamp"]`).
        let Some(ts_desc @ FieldDesc::Structure { .. }) = ts_desc else {
            return;
        };
        // Client marked the root, the field or any descendant → keep its
        // timestamp.
        let total = ts_desc.total_bits();
        if changed.get(0) || (0..total).any(|i| changed.get(ts_bit + i)) {
            return;
        }
        // Stamp the two child leaves from the server's current POSIX time.
        let PvField::Structure(root) = value else {
            return;
        };
        let Some(PvField::Structure(ts)) = root.get_field_mut("timeStamp") else {
            return;
        };
        let dur = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default();
        // Overwrite preserving the declared integer width/signedness so
        // the value still matches the opened descriptor.
        fn stamp_int(slot: &mut ScalarValue, v: i64) {
            match slot {
                ScalarValue::Byte(x) => *x = v as i8,
                ScalarValue::Short(x) => *x = v as i16,
                ScalarValue::Int(x) => *x = v as i32,
                ScalarValue::Long(x) => *x = v,
                ScalarValue::UByte(x) => *x = v as u8,
                ScalarValue::UShort(x) => *x = v as u16,
                ScalarValue::UInt(x) => *x = v as u32,
                ScalarValue::ULong(x) => *x = v as u64,
                // Non-integer leaf: not a standard `time_t` field — leave.
                _ => {}
            }
        }
        if let Some(PvField::Scalar(s)) = ts.get_field_mut("secondsPastEpoch") {
            stamp_int(s, dur.as_secs() as i64);
        }
        if let Some(PvField::Scalar(s)) = ts.get_field_mut("nanoseconds") {
            stamp_int(s, dur.subsec_nanos() as i64);
        }
        let FieldDesc::Structure { fields, .. } = ts_desc else {
            return;
        };
        let mut bit = ts_bit + 1;
        for (name, child) in fields {
            if name == "secondsPastEpoch" || name == "nanoseconds" {
                changed.set(bit);
            }
            bit += child.total_bits();
        }
    }

    /// Dispatch an RPC request. With no [`Self::on_rpc`] handler installed,
    /// pvxs never sets `chan->onRPC`, and an RPC EXEC on that channel is
    /// answered with the fixed text [`super::source::RPC_NOT_IMPLEMENTED`]
    /// (serverget.cpp:482-486).
    pub fn rpc(&self, request_desc: FieldDesc, request_value: PvField) -> Result<RpcReply, String> {
        let on_rpc = self.inner.lock().on_rpc.clone();
        match on_rpc {
            Some(f) => f(self, request_desc, request_value),
            None => Err(super::source::RPC_NOT_IMPLEMENTED.into()),
        }
    }

    /// Async RPC dispatch. Tries the async handler first
    /// (registered via [`Self::on_rpc_async`]); falls back to the
    /// sync `on_rpc` handler when only that one is set; finally
    /// returns pvxs's "RPC Not Implemented" when neither is installed. The
    /// `#[pva_service]` framework uses this so user async methods
    /// run on the calling task's runtime, no `block_in_place`.
    pub async fn rpc_async(
        &self,
        request_desc: FieldDesc,
        request_value: PvField,
    ) -> Result<RpcReply, String> {
        let (sync, async_h) = {
            let g = self.inner.lock();
            (g.on_rpc.clone(), g.on_rpc_async.clone())
        };
        if let Some(f) = async_h {
            return f(self.clone(), request_desc, request_value).await;
        }
        match sync {
            Some(f) => f(self, request_desc, request_value),
            None => Err(super::source::RPC_NOT_IMPLEMENTED.into()),
        }
    }

    /// Install a put handler, making the PV writable. Mirrors pvxs
    /// `SharedPV::onPut`. Installing a handler marks the PV writable
    /// (`is_writable() == true`); for an explicitly read-only PV use
    /// [`Self::build_readonly`] instead, which installs a refusing
    /// handler while keeping `is_writable() == false`.
    ///
    /// The handler gets what the client sent: `is_marked(path)` tells
    /// whether the client wrote a field, and a field it did not write holds
    /// its type's default, not the PV's current value. Store and post it
    /// with [`Self::post_value`], which assigns the marked fields only, so
    /// that puts of different fields handled at the same time all land.
    /// The handler holds the connection while it runs, as an [`OnRpcFn`] does.
    /// A value it posts can reach the subscribers before the put is answered.
    ///
    /// ```
    /// # use epics_pva_rs::server_native::SharedPV;
    /// let pv = SharedPV::new();
    /// pv.on_put(|pv, value| {
    ///     if value.is_marked("value") && value.get_as::<f64>("value").unwrap_or(0.0) < 0.0 {
    ///         return Err("must not be negative".into());
    ///     }
    ///     pv.post_value(&value).map(drop).map_err(|e| e.to_string())
    /// });
    /// ```
    pub fn on_put<F>(&self, handler: F)
    where
        F: Fn(&SharedPV, Value) -> Result<(), String> + Send + Sync + 'static,
    {
        let held = move |pv: &SharedPV, value| run_blocking(|| handler(pv, value));
        self.inner.lock().put_policy = PutPolicy::Custom(Arc::new(held));
    }

    /// Install an RPC handler. Mirrors pvxs `SharedPV::onRPC`.
    ///
    /// The handler may return a `(FieldDesc, PvField)` pair (pvxs
    /// `ExecOp::reply(Value)`) or an [`RpcReply`] — returning
    /// [`RpcReply::Empty`] emits pvxs's no-value reply
    /// (`ExecOp::reply()`), a bare NULL type code with no body
    /// (serverget.cpp:104-112).
    ///
    /// The handler holds the connection while it runs ([`OnRpcFn`]), and a
    /// client that gets nothing for its timeout, 40 s by default, closes it.
    /// Work that may take long belongs in [`Self::on_rpc_async`].
    pub fn on_rpc<F, R>(&self, handler: F)
    where
        F: Fn(&SharedPV, FieldDesc, PvField) -> Result<R, String> + Send + Sync + 'static,
        R: Into<RpcReply>,
    {
        let held = move |pv: &SharedPV, d, v| run_blocking(|| handler(pv, d, v).map(Into::into));
        self.inner.lock().on_rpc = Some(Arc::new(held));
    }

    /// Install an async RPC handler. Used by `#[pva_service]` so the
    /// generated dispatch can `await` user code without bouncing
    /// through `block_on`. Takes a closure that returns a future.
    ///
    /// From its first wait on, the future runs in a task of its own and the
    /// connection is read again. Code in it that blocks holds other clients
    /// too: put it in [`run_blocking`], or await a
    /// [`spawn_blocking`](epics_base_rs::runtime::task::spawn_blocking).
    pub fn on_rpc_async<F, Fut, R>(&self, handler: F)
    where
        F: Fn(SharedPV, FieldDesc, PvField) -> Fut + Send + Sync + 'static,
        Fut: std::future::Future<Output = Result<R, String>> + Send + 'static,
        R: Into<RpcReply>,
    {
        let arc: OnRpcAsyncFn = Arc::new(move |pv, d, v| {
            let fut = handler(pv, d, v);
            Box::pin(async move { fut.await.map(Into::into) })
        });
        self.inner.lock().on_rpc_async = Some(arc);
    }

    /// Hook fired when the *first client channel* attaches, and again for
    /// the first one to attach after a [`Self::close`]. Mirrors pvxs
    /// `SharedPV::onFirstConnect` (`sharedpv.cpp:299-313`): applications
    /// hook here to open the PV / start a producer on demand. Driven by [`Self::attach_channel`],
    /// NOT by monitor subscriptions — a GET/PUT/RPC/GET_FIELD-only client
    /// triggers it just like a monitoring one. A client that opens the PV
    /// while the hook runs is answered after it, see [`LifecycleFn`]: a hook
    /// that opens its own PV through a client and waits for it never ends. It
    /// has the [`SharedPV`] for that; another PV of the same server may be
    /// opened.
    pub fn on_first_connect<F>(&self, handler: F)
    where
        F: Fn(&SharedPV) + Send + Sync + 'static,
    {
        let held = move |pv: &SharedPV| run_blocking(|| handler(pv));
        self.inner.lock().on_first_connect = Some(Arc::new(held));
    }

    /// Hook fired when the *last client channel* detaches. Mirrors pvxs
    /// `SharedPV::onLastDisconnect` (`sharedpv.cpp:278-296`) — pair with `on_first_connect` to gate
    /// cost-of-production on actual channel interest. Driven by
    /// [`Self::detach_channel`], NOT by monitor subscriptions. A client that
    /// opens the PV while the hook runs is answered after it, see
    /// [`LifecycleFn`].
    pub fn on_last_disconnect<F>(&self, handler: F)
    where
        F: Fn(&SharedPV) + Send + Sync + 'static,
    {
        let held = move |pv: &SharedPV| run_blocking(|| handler(pv));
        self.inner.lock().on_last_disconnect = Some(Arc::new(held));
    }

    /// Record that `channel` attached, firing `on_first_connect` for the
    /// first one (pvxs `SharedPV::attach`, `sharedpv.cpp:299-313`), and keep
    /// it so [`Self::close`] can disconnect it. [`SharedSource`] calls this;
    /// a source that wraps a `SharedPV` itself calls it from
    /// [`ChannelSource::notify_channel_open`](super::source::ChannelSource::notify_channel_open).
    ///
    /// The callback may re-enter `open`/`post`/`current`/`close`. A program
    /// hears of a PV's first connection before anything else of one: while a
    /// callback of this PV runs for another channel, this one is not open to
    /// its client, which hears that it is once its first connection was told.
    /// This call does not wait for that.
    pub fn attach_channel(&self, channel: &ChannelControl) {
        let mut g = self.inner.lock();
        let telling = !g.untold.is_empty();
        if g.channels.attach(channel) {
            g.untold.push_back(LifecycleEdge::FirstConnect);
        }
        if telling {
            channel.hold_open();
        } else {
            self.tell_lifecycle(g);
        }
    }

    /// Record that `channel` is gone, firing `on_last_disconnect` for the
    /// last one (`sharedpv.cpp:278-296`). The counterpart of
    /// [`Self::attach_channel`], from
    /// [`ChannelSource::notify_channel_close`](super::source::ChannelSource::notify_channel_close);
    /// a channel that is not attached changes nothing.
    pub fn detach_channel(&self, channel: &ChannelControl) {
        let mut g = self.inner.lock();
        let telling = !g.untold.is_empty();
        if g.channels.detach(channel) {
            g.untold.push_back(LifecycleEdge::LastDisconnect);
        }
        if !telling {
            self.tell_lifecycle(g);
        }
    }

    /// Run the untold edges' callbacks, and what is added meanwhile. A
    /// callback's panic goes on once there is none left, so it costs no other
    /// edge its callback.
    fn tell_lifecycle(&self, mut g: MutexGuard<'_, Inner>) {
        let mut panicked = None;
        while let Some(&edge) = g.untold.front() {
            let callback = match edge {
                LifecycleEdge::FirstConnect => g.on_first_connect.clone(),
                LifecycleEdge::LastDisconnect => g.on_last_disconnect.clone(),
            };
            if let Some(callback) = callback {
                let ran = MutexGuard::unlocked(&mut g, || {
                    facility::contain(AssertUnwindSafe(|| callback(self)))
                });
                if let Err(panic) = ran {
                    panicked.get_or_insert(panic);
                }
            }
            g.untold.pop_front();
            if !g.untold.contains(&LifecycleEdge::FirstConnect) {
                g.channels.opened();
            }
        }
        drop(g);
        if let Some(panic) = panicked {
            facility::resume(panic);
        }
    }

    /// Non-allocating snapshot — copies the current value into `out`
    /// without cloning if the descriptors match. Returns false when
    /// the PV isn't opened or has no value yet. Mirrors pvxs
    /// `SharedPV::fetch`.
    pub fn fetch(&self, out: &mut Option<PvField>) -> bool {
        let g = self.inner.lock();
        match &g.state {
            PvState::Open { value, .. } => {
                *out = Some(PvField::clone(value));
                true
            }
            PvState::Closed => false,
        }
    }

    /// Does nothing: a subscriber leaves the PV as its reader is dropped.
    #[deprecated(note = "a subscriber leaves the PV as its reader is dropped")]
    pub fn prune_subscribers(&self) {}

    #[cfg(test)]
    pub(crate) fn subscriber_count(&self) -> usize {
        self.inner.lock().subscribers.len()
    }

    #[cfg(test)]
    pub(crate) fn channel_count(&self) -> usize {
        self.inner.lock().channels.open.len()
    }

    /// Set the window level at or below which [`Self::set_on_low_mark`]'s
    /// callback fires, for monitors opened from now on.
    pub fn set_low_watermark(&self, low: usize) {
        self.inner.lock().low_watermark = low;
    }

    /// Set the window level above which [`Self::set_on_high_mark`]'s callback
    /// fires, for monitors opened from now on.
    pub fn set_high_watermark(&self, high: usize) {
        self.inner.lock().high_watermark = high;
    }

    /// The watermarks, `(low, high)`.
    pub fn watermarks(&self) -> (usize, usize) {
        let g = self.inner.lock();
        (g.low_watermark, g.high_watermark)
    }

    /// Install the callback for a client that has caught up: resume the
    /// normal `post()` rate. See [`WatermarkFn`].
    pub fn set_on_high_mark(&self, cb: WatermarkFn) {
        let held = move |pv: &SharedPV| run_blocking(|| cb(pv));
        self.inner.lock().on_high_mark = Some(Arc::new(held));
    }

    /// Install the callback for a client that is falling behind: throttle
    /// `post()`. See [`WatermarkFn`].
    pub fn set_on_low_mark(&self, cb: WatermarkFn) {
        let held = move |pv: &SharedPV| run_blocking(|| cb(pv));
        self.inner.lock().on_low_mark = Some(Arc::new(held));
    }

    /// Internal: snapshot the current high-mark / low-mark callbacks
    /// so the per-connection monitor task can fire them without
    /// holding the inner mutex across `.await`. Returns `(high, low)`.
    pub(crate) fn watermark_handlers(&self) -> (Option<WatermarkFn>, Option<WatermarkFn>) {
        let g = self.inner.lock();
        (g.on_high_mark.clone(), g.on_low_mark.clone())
    }

    /// install a monitor start/stop callback. Fired with
    /// `true` when a downstream client begins or resumes MONITOR updates
    /// and `false` when it pauses, cancels, disconnects, or destroys the
    /// subscription. Mirrors pvxs `MonitorControlOp::onStart`. Use it to
    /// start/stop work that only matters while a client is consuming
    /// (upstream subscriptions, hardware sampling). See [`OnStartFn`].
    pub fn set_on_start(&self, cb: OnStartFn) {
        let held = move |pv: &SharedPV, start| run_blocking(|| cb(pv, start));
        self.inner.lock().on_start = Some(Arc::new(held));
    }

    /// Internal: snapshot the current monitor start/stop callback so the
    /// per-connection control path can fire it without holding the inner
    /// mutex across the call.
    pub(crate) fn on_start_handler(&self) -> Option<OnStartFn> {
        self.inner.lock().on_start.clone()
    }
}

impl Default for SharedPV {
    fn default() -> Self {
        Self::new()
    }
}

/// Error from [`SharedSource::try_add`] / [`crate::service::add_rpc_service`]
/// when a PV name is already registered. The existing PV is left in place
/// — the served namespace is never swapped. Mirrors pvxs
/// `StaticSource::add()` throwing `"add() will not create duplicate PV"`
/// (`sharedpv.cpp:568-581`); for an intentional swap, [`SharedSource::remove`]
/// first.
#[derive(Debug, Clone, thiserror::Error)]
#[error("SharedSource: PV '{0}' is already registered (remove() it first to replace)")]
pub struct AddPvError(pub RecordName);

/// Trivial map-of-named-SharedPV adapter that implements
/// [`super::source::ChannelSource`]. Construct via `SharedSource::new()`,
/// `add(name, shared_pv)`, then pass to `super::runtime::run_pva_server`.
pub struct SharedSource {
    pvs: Mutex<HashMap<RecordName, SharedPV>>,
    /// Optional per-source access gate. When `None`, the trait
    /// default open gate is returned (back-compat). When `Some`,
    /// every wire op routes its allow/deny check through this
    /// gate — use with `AccessGate::required(acf, resolver)` to
    /// enforce a real .acf policy against PVA clients. Set via
    /// [`SharedSource::set_access_gate`].
    access_gate: std::sync::OnceLock<epics_base_rs::server::access_security::AccessGate>,
    /// Registry beacon-change counter, surfaced through
    /// [`ChannelSource::beacon_change`](super::source::ChannelSource::beacon_change).
    /// pvxs treats the built-in `StaticSource` PV registry as part of the
    /// single server `beaconChange`: `Server::addPV` / `removePV` bump it
    /// (`src/server.cpp:180,189`) just like `addSource` / `removeSource`. This
    /// is the Rust equivalent of those `addPV` / `removePV` bumps —
    /// incremented by [`Self::try_add`] on a real insert and by
    /// [`Self::remove`] on a real erase — so the UDP beacon task advances
    /// its `change_count` when a hosted PV is added or replaced even
    /// within one beacon interval (when `list_pvs()` is unchanged
    /// before/after, e.g. remove+re-add of the same name).
    beacon_change: AtomicU64,
    /// Every channel open on this source, with the name it was opened under
    /// and the PV that name served then: the name may be removed, or serve
    /// another PV, before the channel closes. Locked after `pvs`.
    channels: Mutex<HashMap<ChannelControl, (RecordName, SharedPV)>>,
}

impl SharedSource {
    pub fn new() -> Self {
        Self {
            pvs: Mutex::new(HashMap::new()),
            access_gate: std::sync::OnceLock::new(),
            beacon_change: AtomicU64::new(0),
            channels: Mutex::new(HashMap::new()),
        }
    }

    /// Install an [`AccessGate`](epics_base_rs::server::access_security::AccessGate) on this source. Subsequent wire
    /// ops use it for every allow/deny check. Idempotent — only
    /// the first call wins (the gate is stored in a `OnceLock`
    /// so subscribers can hold borrowed references without
    /// invalidation races). For dynamic ACF reload, use the
    /// existing `AccessGate::required(...)` shape whose internal
    /// `Arc<RwLock<...>>` already supports hot-swap.
    pub fn set_access_gate(
        &self,
        gate: epics_base_rs::server::access_security::AccessGate,
    ) -> Result<(), &'static str> {
        self.access_gate
            .set(gate)
            .map_err(|_| "SharedSource access gate already installed")
    }

    /// Register `pv` under `name`, rejecting a duplicate name without
    /// mutating the map (pvxs `StaticSource::add()` parity,
    /// `sharedpv.cpp:568-581`). The check-and-insert is atomic under the
    /// single map lock, so two concurrent registrations of the same name
    /// cannot both succeed. This is the single owner of insertion — every
    /// add path routes through it, so "a name is registered at most once"
    /// holds by construction and the served namespace can never silently
    /// swap underneath in-flight operations holding the old `SharedPV`.
    pub fn try_add(&self, name: impl Into<RecordName>, pv: SharedPV) -> Result<(), AddPvError> {
        use std::collections::hash_map::Entry;
        let mut pvs = self.pvs.lock();
        match pvs.entry(name.into()) {
            Entry::Occupied(e) => Err(AddPvError(e.key().clone())),
            Entry::Vacant(slot) => {
                slot.insert(pv);
                // pvxs `Server::addPV` bumps `beaconChange` only after the
                // built-in `StaticSource::add` succeeds (it throws on a
                // duplicate, skipping the bump — src/server.cpp:177-180). This
                // is the single insertion owner, so bumping here on the
                // vacant arm gives the lenient `add()` wrapper the same
                // "bump on success, not on duplicate" semantics for free.
                self.beacon_change.fetch_add(1, Ordering::Relaxed);
                Ok(())
            }
        }
    }

    /// Lenient register: [`Self::try_add`] but a duplicate is logged and
    /// the existing PV is kept (never replaced) instead of surfacing an
    /// error — for the many infallible call sites. Callers that must
    /// observe the duplicate (the service framework) use `try_add`.
    pub fn add(&self, name: impl Into<RecordName>, pv: SharedPV) {
        if let Err(e) = self.try_add(name, pv) {
            tracing::warn!(
                pv = %e.0,
                "SharedSource::add: PV already registered — keeping the \
                 existing SharedPV, ignoring the duplicate. Call \
                 SharedSource::remove first for an intentional swap."
            );
        }
    }

    /// Remove a previously-added PV by name and disconnect every client
    /// channel opened under it (pvxs `StaticSource::remove`,
    /// `sharedpv.cpp:584-604`). Returns the removed SharedPV when the name
    /// was present. Unlike pvxs it is not closed: it keeps its value, and
    /// the clients of any other name it serves, until its owner calls
    /// [`SharedPV::close`]. Used by
    /// [`crate::service::remove_rpc_service`] to tear down an RPC
    /// service registered via `add_rpc_service`; also useful for
    /// dynamic IOC topologies where PVs come and go at runtime.
    pub fn remove(&self, name: impl AsRef<[u8]>) -> Option<SharedPV> {
        let name = name.as_ref();
        let removed = {
            let mut pvs = self.pvs.lock();
            // Under `pvs`, so that no channel of this PV is open once another
            // takes the name.
            for (channel, (opened, _)) in self.channels.lock().iter() {
                if opened.as_bytes() == name {
                    channel.close();
                }
            }
            pvs.remove(name)
        };
        // pvxs `Server::removePV` bumps `beaconChange` unconditionally
        // (src/server.cpp:188-189): the `StaticSource::remove` it delegates to
        // returns without throwing when the name is absent
        // (sharedpv.cpp:593-595), so the bump is reached on the miss path
        // too. Same rule as [`CompositeSource::remove_source`]. A real
        // erase combined with a re-add of the same name within one beacon
        // interval also advances `change_count` (net `+2`) even though
        // `list_pvs()` is unchanged.
        self.beacon_change.fetch_add(1, Ordering::Relaxed);
        removed
    }

    pub fn get(&self, name: impl AsRef<[u8]>) -> Option<SharedPV> {
        self.pvs.lock().get(name.as_ref()).cloned()
    }
}

impl Default for SharedSource {
    fn default() -> Self {
        Self::new()
    }
}

impl super::source::ChannelSource for SharedSource {
    fn access(&self) -> &epics_base_rs::server::access_security::AccessGate {
        match self.access_gate.get() {
            Some(g) => g,
            None => {
                static OPEN_GATE: std::sync::OnceLock<
                    epics_base_rs::server::access_security::AccessGate,
                > = std::sync::OnceLock::new();
                OPEN_GATE.get_or_init(epics_base_rs::server::access_security::AccessGate::open)
            }
        }
    }

    /// Surface this source's PV-registry counter so the UDP beacon task
    /// advances `change_count` on an `add` / `remove` of a hosted PV —
    /// the Rust equivalent of pvxs `Server::addPV` / `removePV` bumping
    /// the single server `beaconChange` (`src/server.cpp:180,189`).
    fn beacon_change(&self) -> u64 {
        self.beacon_change.load(Ordering::Relaxed)
    }

    fn list_pvs(&self) -> Vec<RecordName> {
        self.pvs.lock().keys().cloned().collect()
    }

    /// pvxs `StaticSource::Impl::show` (`src/sharedpv.cpp:538-547`).
    fn show(&self) -> super::source::SourceShow {
        super::source::SourceShow {
            kind: "StaticProvider",
            names: self.list_pvs(),
            nested: false,
        }
    }

    fn has_pv(&self, name: &[u8]) -> impl std::future::Future<Output = bool> + Send {
        let exists = self.pvs.lock().contains_key(name);
        async move { exists }
    }

    fn get_introspection(
        &self,
        name: &[u8],
    ) -> impl std::future::Future<Output = Option<FieldDesc>> + Send {
        let pv = self.pvs.lock().get(name).cloned();
        async move { pv.and_then(|p| p.introspection()) }
    }

    /// Park until the PV is `open()`ed, instead of answering "not yet"
    /// as a refusal — pvxs `sharedpv.cpp:239-249` / `:259-275` /
    /// `:348-384`. A name this source does not host resolves `None`
    /// immediately: that IS a permanent answer.
    fn await_introspection(
        &self,
        name: &[u8],
        _ctx: super::source::ChannelContext,
    ) -> impl std::future::Future<Output = Option<FieldDesc>> + Send {
        let pv = self.pvs.lock().get(name).cloned();
        async move {
            match pv {
                Some(pv) => Some(pv.wait_open().await),
                None => None,
            }
        }
    }

    fn get_value(&self, name: &[u8]) -> impl std::future::Future<Output = Option<PvField>> + Send {
        let pv = self.pvs.lock().get(name).cloned();
        async move { pv.and_then(|p| p.current()) }
    }

    /// Frames the fields the PV's value has had assigned ([`SharedPV::read`]).
    fn read_checked(
        &self,
        checked: super::source::AccessChecked,
        ctx: super::source::ChannelContext,
    ) -> impl std::future::Future<Output = Option<SourceRead>> + Send {
        let _ = ctx;
        let pv = if checked.allows_read() {
            self.pvs.lock().get(checked.pv_name()).cloned()
        } else {
            None
        };
        async move { pv.and_then(|p| p.read()) }
    }

    fn put_value(
        &self,
        name: &[u8],
        value: PvField,
    ) -> impl std::future::Future<Output = Result<(), OpError>> + Send {
        let pv = self.pvs.lock().get(name).cloned();
        let name = RecordName::from(name);
        async move {
            match pv {
                Some(p) => p.put(value).map_err(OpError::failed),
                None => Err(OpError::failed(format!("no such PV: {name}"))),
            }
        }
    }

    /// Atomic BitSet-delta PUT: routes to [`SharedPV::put_delta`],
    /// which reads + merges + stores under a single mutex
    /// acquisition. Closes the TOCTOU lost-update window the default
    /// trait impl (`get_value` + merge + `put_value`) has under
    /// concurrent partial PUTs.
    fn put_delta_checked(
        &self,
        checked: super::source::AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        changed: crate::proto::BitSet,
        delta: &PvField,
        ctx: super::source::ChannelContext,
    ) -> impl std::future::Future<Output = Result<(), OpError>> + Send {
        let pv = self.pvs.lock().get(checked.pv_name()).cloned();
        async move {
            if !checked.allows_write() {
                return Err(OpError::denied(format!(
                    "PUT denied by access security: '{}' from {}/{}/{}",
                    checked.pv_name(),
                    ctx.creds.host,
                    ctx.creds.account,
                    ctx.creds.method,
                )));
            }
            match pv {
                Some(p) => p
                    .put_delta(&desc, &changed, delta.clone())
                    .map_err(OpError::failed),
                None => Err(OpError::failed(format!(
                    "no such PV: {}",
                    checked.pv_name()
                ))),
            }
        }
    }

    fn is_writable(&self, name: &[u8]) -> impl std::future::Future<Output = bool> + Send {
        // Per-PV write policy, not mere existence: a PV is writable only
        // when it has an `on_put` handler (built via
        // [`SharedPV::build_mailbox`] or a custom `on_put`). A plain or
        // read-only PV reports `false`, matching pvxs which has no
        // implicit-writable `SharedPV`.
        let writable = self.pvs.lock().get(name).map(|p| p.is_writable());
        async move { writable.unwrap_or(false) }
    }

    fn subscribe(
        &self,
        name: &[u8],
    ) -> impl std::future::Future<Output = Option<MonitorStream<PvField>>> + Send {
        let pv = self.pvs.lock().get(name).cloned();
        async move {
            // pvxs servermon.cpp:66: default queue limit = 4.
            let inbox = pv.and_then(|p| p.subscribe(4))?;
            // The ring IS the stream: no bridge task, no second queue.
            // Squash-to-tail semantics live in the ring itself.
            Some(MonitorStream::Ring(inbox))
        }
    }

    /// Single-seed MONITOR: atomically capture the current value as the
    /// connect-time seed and register an **updates-only** subscriber via
    /// [`SharedPV::subscribe_seeded`], returning both as one
    /// [`super::source::SubscriptionSeed`]. The default impl would subscribe (the
    /// prepend path) and ALSO seed via `get_value` — the double-seed
    /// PVA-RS closes; overriding here keeps the seed atomic with
    /// registration (no gap-duplicate) and updates-only.
    fn subscribe_seeded(
        &self,
        checked: super::source::AccessChecked,
        ctx: super::source::ChannelContext,
        opts: super::source::MonitorOptions,
    ) -> impl std::future::Future<Output = super::source::MonitorOpen<super::source::MonitorUpdate>> + Send
    {
        let _ = ctx;
        // pvxs `op->limit` (servermon.cpp:66,533-543): the negotiated per-op
        // limit — the server's default unless the client's
        // `record._options.queueSize` replaced it — sizes the source-side
        // accrual buffer, so a STOP->START or INIT->START window holds up to
        // `limit` distinct posts, not just the latest. The limit arrives
        // already resolved (never 0), so there is no second default here.
        let queue_limit = (opts.queue_size as usize).max(1);
        let pv = if checked.allows_read() {
            self.pvs.lock().get(checked.pv_name()).cloned()
        } else {
            None
        };
        async move {
            Ok(pv
                .and_then(|p| p.subscribe_seeded(queue_limit))
                .map(|(initial, inbox)| super::source::SubscriptionSeed {
                    initial: Some(initial),
                    updates: MonitorStream::Ring(inbox),
                    on_start: None,
                    rights: super::source::RightsChanges::Polled,
                    judge: None,
                }))
        }
    }

    fn rpc(
        &self,
        name: &[u8],
        request_desc: FieldDesc,
        request_value: PvField,
    ) -> impl std::future::Future<Output = Result<RpcReply, OpError>> + Send {
        let pv = self.pvs.lock().get(name).cloned();
        let name = RecordName::from(name);
        async move {
            match pv {
                // Routes through rpc_async so a SharedPV with an
                // `on_rpc_async` handler (typical of services
                // registered by `#[pva_service]`) runs the user's
                // future on this task's runtime — no block_on or
                // block_in_place needed.
                Some(p) => p
                    .rpc_async(request_desc, request_value)
                    .await
                    .map_err(OpError::failed),
                None => Err(OpError::failed(format!("no such PV: {name}"))),
            }
        }
    }

    /// Fires the PV's `on_high_mark` on `Resume` and `on_low_mark` on `Pause`.
    fn notify_watermark(
        &self,
        name: &[u8],
        _ctx: &super::source::ChannelContext,
        ev: super::source::WatermarkEvent,
    ) {
        use super::source::WatermarkKind;
        // A single-owner SharedPV serves all subscribers from one outbox,
        // so credential scoping (`_ctx`), the per-op identity (`ev.op_id`)
        // and ordering token (`ev.seq`) carry no extra meaning here — they
        // matter only to the gateway, which fans per-credential upstreams
        // into separate caches and reference-counts pause votes. There is
        // likewise no shared-upstream to strand, so `Withdraw` is a no-op.
        let cb = match ev.kind {
            WatermarkKind::Resume => self.pvs.lock().get(name).and_then(|p| {
                let (high, _low) = p.watermark_handlers();
                high.map(|cb| (cb, p.clone()))
            }),
            WatermarkKind::Pause => self.pvs.lock().get(name).and_then(|p| {
                let (_high, low) = p.watermark_handlers();
                low.map(|cb| (cb, p.clone()))
            }),
            WatermarkKind::Withdraw => None,
        };
        if let Some((cb, p)) = cb {
            cb(&p);
        }
    }

    /// override default no-op to fire the per-PV `on_start`
    /// callback so a producer can start/stop work as clients begin and
    /// stop consuming. Mirrors pvxs `MonitorControlOp::onStart`. As with
    /// the watermark callbacks, credential scoping (`_ctx`) carries no
    /// extra meaning for a single-owner SharedPV — it matters only to the
    /// gateway, which fans per-credential upstreams into separate caches.
    /// The wire layer guarantees one call per Executing<->Idle edge.
    fn notify_monitor_start(&self, name: &[u8], _ctx: &super::source::ChannelContext, start: bool) {
        let cb = self
            .pvs
            .lock()
            .get(name)
            .and_then(|p| p.on_start_handler().map(|cb| (cb, p.clone())));
        if let Some((cb, p)) = cb {
            cb(&p, start);
        }
    }

    /// Override default no-op: attach the channel to the PV `name` serves
    /// now. A GET/PUT/RPC/GET_FIELD-only channel opens the producer here, not
    /// only a monitoring one. A name [`Self::remove`]d while the channel was
    /// being created serves nothing, so the channel is closed.
    fn notify_channel_open(
        &self,
        name: &[u8],
        _ctx: &super::source::ChannelContext,
        channel: &ChannelControl,
    ) {
        let pv = {
            let pvs = self.pvs.lock();
            pvs.get_key_value(name).map(|(name, pv)| {
                self.channels
                    .lock()
                    .insert(channel.clone(), (name.clone(), pv.clone()));
                pv.clone()
            })
        };
        match pv {
            Some(pv) => pv.attach_channel(channel),
            None => channel.close(),
        }
    }

    /// Override default no-op: detach the channel from the PV it was
    /// attached to, whatever its name serves by now.
    fn notify_channel_close(
        &self,
        _name: &[u8],
        _ctx: &super::source::ChannelContext,
        channel: &ChannelControl,
    ) {
        let opened = self.channels.lock().remove(channel);
        if let Some((_, pv)) = opened {
            pv.detach_channel(channel);
        }
    }

    /// expose the per-PV `(low, high)` watermark levels so the
    /// monitor loop fires the callbacks off the pipeline window rather
    /// than server-queue occupancy.
    async fn monitor_watermarks(&self, name: &[u8]) -> Option<(usize, usize)> {
        self.pvs.lock().get(name).map(|p| p.watermarks())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pvdata::{ScalarType, ScalarValue};
    use crate::server_native::source::{ChannelContext, ChannelSource};

    fn nt_scalar_int_desc() -> FieldDesc {
        FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
        }
    }

    fn nt_scalar_int_value(v: i32) -> PvField {
        let mut s = crate::pvdata::PvStructure::new("epics:nt/NTScalar:1.0");
        s.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Int(v))));
        PvField::Structure(s)
    }

    /// A client-supplied `queueSize` must never be eagerly pre-allocated: an INIT
    /// with a hostile queueSize would otherwise force a multi-GB reservation and
    /// abort the process. The queue allocates as it fills.
    #[test]
    fn make_monitor_queue_does_not_preallocate_client_limit() {
        let huge = 1_000_000_000usize;
        let (outbox, inbox) = make_monitor_queue(huge);
        // Construction reserves nothing.
        assert_eq!(inbox.shared.inner.lock().items.capacity(), 0);
        // Posting eight values grows the deque only to serve those live items.
        for i in 0..8 {
            outbox.post(nt_scalar_int_value(i), false);
        }
        let inner = inbox.shared.inner.lock();
        assert!(inner.items.len() <= inner.limit);
        assert!(
            inner.items.capacity() < huge,
            "capacity {} must stay lazy, not track the client limit {huge}",
            inner.items.capacity(),
        );
    }

    /// NTScalar<Int> with a `time_t` `timeStamp` member. Bit numbering:
    /// root=0, value=1, timeStamp=2, secondsPastEpoch=3, nanoseconds=4,
    /// userTag=5 (so the timeStamp subtree covers bits 2..=5).
    fn nt_scalar_ts_desc() -> FieldDesc {
        let time_t = FieldDesc::Structure {
            struct_id: "time_t".into(),
            fields: vec![
                (
                    "secondsPastEpoch".into(),
                    FieldDesc::Scalar(ScalarType::Long),
                ),
                ("nanoseconds".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("userTag".into(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        };
        FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("timeStamp".into(), time_t),
            ]
            .into(),
        }
    }

    fn nt_scalar_ts_value(v: i32, secs: i64, nanos: i32) -> PvField {
        let mut ts = crate::pvdata::PvStructure::new("time_t");
        ts.fields.push((
            "secondsPastEpoch".into(),
            PvField::Scalar(ScalarValue::Long(secs)),
        ));
        ts.fields.push((
            "nanoseconds".into(),
            PvField::Scalar(ScalarValue::Int(nanos)),
        ));
        ts.fields
            .push(("userTag".into(), PvField::Scalar(ScalarValue::Int(0))));
        let mut s = crate::pvdata::PvStructure::new("epics:nt/NTScalar:1.0");
        s.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Int(v))));
        s.fields.push(("timeStamp".into(), PvField::Structure(ts)));
        PvField::Structure(s)
    }

    /// Read back `(secondsPastEpoch, nanoseconds)` from an NTScalar value.
    fn extract_timestamp(v: &PvField) -> (i64, i32) {
        let PvField::Structure(root) = v else {
            panic!("not a structure");
        };
        let Some(PvField::Structure(ts)) = root.get_field("timeStamp") else {
            panic!("no timeStamp");
        };
        let secs = match ts.get_field("secondsPastEpoch") {
            Some(PvField::Scalar(ScalarValue::Long(s))) => *s,
            other => panic!("unexpected secondsPastEpoch: {other:?}"),
        };
        let nanos = match ts.get_field("nanoseconds") {
            Some(PvField::Scalar(ScalarValue::Int(n))) => *n,
            other => panic!("unexpected nanoseconds: {other:?}"),
        };
        (secs, nanos)
    }

    #[test]
    fn shared_pv_open_then_current() {
        let pv = SharedPV::new();
        assert!(!pv.is_open());
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(42))
            .unwrap();
        assert!(pv.is_open());
        assert!(pv.current().is_some());
    }

    /// Regression: `open()` must enforce the same descriptor/value guard
    /// every later post does — a scalar-type mismatch is rejected and the
    /// PV stays Closed, so a startup-only mismatch cannot be encoded under
    /// the advertised descriptor on the first GET. The same value also
    /// fails identically through `try_post_checked`.
    #[test]
    fn shared_pv_open_rejects_descriptor_value_type_mismatch() {
        // Descriptor says NTScalar<Double>, value is NTScalar<Int>.
        let double_desc = FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        };
        let double_value = || {
            let mut s = crate::pvdata::PvStructure::new("epics:nt/NTScalar:1.0");
            s.fields
                .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
            PvField::Structure(s)
        };
        let pv = SharedPV::new();
        let err = pv
            .open(double_desc.clone(), nt_scalar_int_value(42))
            .expect_err("type mismatch must be rejected");
        assert!(matches!(err, crate::error::PvaError::InvalidValue(_)));
        assert!(!pv.is_open(), "PV must stay Closed after a rejected open");

        // The same mismatch fails identically on the post path once the
        // PV is correctly opened with a matching Double value.
        let pv2 = SharedPV::build_mailbox();
        pv2.open(double_desc, double_value()).unwrap();
        assert!(pv2.try_post_checked(nt_scalar_int_value(42)).is_err());
    }

    /// A `Variant` ("any") root is a deliberate Rust generalization for
    /// generic RPC-method slots (the service framework registers each
    /// method as a SharedPV opened with `FieldDesc::Variant`). Unlike
    /// pvxs's Struct-only root, it is accepted — but the seeded value
    /// must still fit the descriptor, so `Null` (an unset `any`) opens
    /// while a concrete value that the variant cannot faithfully carry
    /// does not.
    #[test]
    fn shared_pv_open_accepts_variant_root_with_null_value() {
        let pv = SharedPV::new();
        pv.open(FieldDesc::Variant, PvField::Null)
            .expect("variant root with null value must open");
        assert!(pv.is_open());
    }

    /// `try_add` is the single owner of insertion: a duplicate name is
    /// rejected and the originally-registered `SharedPV` is kept — the
    /// served namespace never silently swaps (pvxs `StaticSource::add()`
    /// rejects duplicates, `sharedpv.cpp:568-581`). The lenient `add`
    /// wrapper has the same keep-original effect. An intentional swap goes
    /// through `remove` first.
    #[test]
    fn try_add_rejects_duplicate_and_keeps_original() {
        let source = SharedSource::new();

        let first = SharedPV::new();
        first
            .open(nt_scalar_int_desc(), nt_scalar_int_value(1))
            .unwrap();
        source.try_add("dup", first).expect("first add succeeds");

        // A second PV under the same name is rejected; the map is untouched.
        let second = SharedPV::new();
        second
            .open(nt_scalar_int_desc(), nt_scalar_int_value(2))
            .unwrap();
        let err = source
            .try_add("dup", second)
            .expect_err("duplicate name must be rejected");
        assert_eq!(err.0, "dup");

        // The original (value 1) is still the registered PV.
        let kept = source.get("dup").expect("original PV remains");
        match kept.current() {
            Some(PvField::Structure(s)) => assert_eq!(
                s.get_field("value"),
                Some(&PvField::Scalar(ScalarValue::Int(1)))
            ),
            other => panic!("unexpected current value: {other:?}"),
        }

        // The lenient wrapper also keeps the original on a collision.
        let third = SharedPV::new();
        third
            .open(nt_scalar_int_desc(), nt_scalar_int_value(3))
            .unwrap();
        source.add("dup", third);
        let still = source.get("dup").expect("original PV still present");
        match still.current() {
            Some(PvField::Structure(s)) => assert_eq!(
                s.get_field("value"),
                Some(&PvField::Scalar(ScalarValue::Int(1)))
            ),
            other => panic!("unexpected current value: {other:?}"),
        }

        // After an explicit remove, the name is free to be re-registered.
        assert!(source.remove("dup").is_some());
        let fresh = SharedPV::new();
        fresh
            .open(nt_scalar_int_desc(), nt_scalar_int_value(9))
            .unwrap();
        source
            .try_add("dup", fresh)
            .expect("re-add after remove succeeds");
    }

    #[epics_macros_rs::epics_test]
    async fn shared_pv_subscribe_sees_initial_then_updates() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        let mut rx = pv.subscribe(8).expect("subscribe");
        // Initial value delivered immediately.
        let first = rx.recv().await.expect("first");
        assert!(matches!(first, PvField::Structure(_)));
        // Post an update.
        pv.try_post(nt_scalar_int_value(7));
        let second = rx.recv().await.expect("second");
        if let PvField::Structure(s) = second {
            assert_eq!(
                s.get_field("value"),
                Some(&PvField::Scalar(ScalarValue::Int(7)))
            );
        }
    }

    #[test]
    fn a_dropped_reader_leaves_the_pv_without_a_post() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(1))
            .unwrap();
        let first = pv.subscribe(4).unwrap();
        let (_, dropped) = pv.subscribe_seeded(4).unwrap();
        let mut last = pv.subscribe(4).unwrap();
        drop(dropped);
        assert_eq!(pv.subscriber_count(), 2);
        drop(first);
        assert_eq!(pv.subscriber_count(), 1);

        assert_eq!(pv.try_post(nt_scalar_int_value(2)), 1);
        assert_eq!(last.try_recv(), Ok(nt_scalar_int_value(1)));
        assert_eq!(last.try_recv(), Ok(nt_scalar_int_value(2)));
        drop(last);
        assert_eq!(pv.subscriber_count(), 0);
    }

    #[test]
    fn a_reader_from_before_close_takes_no_later_one_with_it() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(1))
            .unwrap();
        let before = pv.subscribe(4).unwrap();
        pv.close();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(2))
            .unwrap();
        let _after = pv.subscribe(4).unwrap();
        drop(before);
        assert_eq!(pv.subscriber_count(), 1);
    }

    #[test]
    fn a_ring_given_something_to_hold_stays_subscribed() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(1))
            .unwrap();
        let held = Arc::new(());
        let mut ring = pv.subscribe(4).unwrap().holding(held.clone());
        assert_eq!(pv.try_post(nt_scalar_int_value(2)), 1);
        assert_eq!(ring.try_recv(), Ok(nt_scalar_int_value(1)));
        assert_eq!(ring.try_recv(), Ok(nt_scalar_int_value(2)));
        assert!(matches!(ring.try_recv(), Err(TryRecvError::Empty)));
        drop(ring);
        assert_eq!(Arc::strong_count(&held), 1);
        assert_eq!(pv.subscriber_count(), 0);
    }

    #[test]
    fn shared_pv_close_drops_subscribers() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        let _rx = pv.subscribe(8);
        pv.close();
        assert!(!pv.is_open());
        assert_eq!(pv.try_post(nt_scalar_int_value(1)), 0);
    }

    type Closes = epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<ChannelControl>;

    /// Channel `sid`, and the end its connection takes its closes from.
    fn channel(sid: u32) -> (ChannelControl, Closes) {
        let (tx, rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        (ChannelControl::new(sid, tx), rx)
    }

    fn channel_context() -> ChannelContext {
        ChannelContext {
            peer: "127.0.0.1:5075".parse().unwrap(),
            creds: std::sync::Arc::new(crate::server_native::config::ClientCredentials {
                account: Default::default(),
                method: "anonymous".into(),
                host: String::new(),
                authority: String::new(),
                roles: Vec::new(),
            }),
            pv_request: None,
            log: Default::default(),
        }
    }

    /// An open int PV that counts its first-connects and last-disconnects.
    fn counted_pv() -> (SharedPV, Arc<AtomicUsize>, Arc<AtomicUsize>) {
        let pv = SharedPV::build_mailbox();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        let (first, last) = (Arc::new(AtomicUsize::new(0)), Arc::new(AtomicUsize::new(0)));
        let (f, l) = (first.clone(), last.clone());
        pv.on_first_connect(move |_| {
            f.fetch_add(1, Ordering::SeqCst);
        });
        pv.on_last_disconnect(move |_| {
            l.fetch_add(1, Ordering::SeqCst);
        });
        (pv, first, last)
    }

    #[test]
    fn close_closes_the_channels_attached_to_the_pv() {
        let src = SharedSource::new();
        let (a, _, _) = counted_pv();
        let (b, _, _) = counted_pv();
        src.add("a", a.clone());
        src.add("b", b);
        let ctx = channel_context();
        let (ch_a, mut closed_a) = channel(1);
        let (ch_b, mut closed_b) = channel(2);
        src.notify_channel_open(b"a", &ctx, &ch_a);
        src.notify_channel_open(b"b", &ctx, &ch_b);

        a.close();

        assert_eq!(closed_a.try_recv(), Ok(ch_a));
        assert!(closed_b.try_recv().is_err(), "the other PV's channel stays");
    }

    #[test]
    fn close_without_channels_withdraws_the_value() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        pv.close();
        assert!(!pv.is_open());
    }

    #[test]
    fn the_first_channel_after_close_connects_again() {
        let (pv, first, last) = counted_pv();
        let (old, _closed) = channel(1);
        let (new, _closed) = channel(2);
        pv.attach_channel(&old);
        pv.close();

        pv.attach_channel(&new);
        assert_eq!(first.load(Ordering::SeqCst), 2);

        pv.detach_channel(&old);
        assert_eq!(last.load(Ordering::SeqCst), 0, "`new` is still attached");
        pv.detach_channel(&new);
        assert_eq!(last.load(Ordering::SeqCst), 1);
    }

    /// A PV whose hooks open and close it, the last-disconnect one held in
    /// between, and the log of what ran.
    struct HeldDisconnect {
        pv: SharedPV,
        ran: Arc<Mutex<Vec<&'static str>>>,
        entered: std::sync::mpsc::Receiver<()>,
        go: std::sync::mpsc::Sender<()>,
    }

    fn held_disconnect(then: fn(&SharedPV)) -> HeldDisconnect {
        let pv = SharedPV::new();
        let ran = Arc::new(Mutex::new(Vec::new()));
        let (entered_tx, entered) = std::sync::mpsc::channel();
        let (go, go_rx) = std::sync::mpsc::channel();
        let go_rx = Mutex::new(go_rx);
        let log = ran.clone();
        pv.on_first_connect(move |p| {
            log.lock().push("first");
            let _ = p.open(nt_scalar_int_desc(), nt_scalar_int_value(1));
        });
        let log = ran.clone();
        pv.on_last_disconnect(move |p| {
            entered_tx.send(()).unwrap();
            go_rx.lock().recv().unwrap();
            log.lock().push("last");
            then(p);
        });
        HeldDisconnect {
            pv,
            ran,
            entered,
            go,
        }
    }

    impl HeldDisconnect {
        /// `a` leaves as the last one, and its callback works during
        /// `meanwhile`.
        fn leave(&self, a: &ChannelControl, meanwhile: impl FnOnce(&SharedPV)) -> bool {
            let pv = &self.pv;
            std::thread::scope(|s| {
                let detach = s.spawn(|| pv.detach_channel(a));
                self.entered.recv().unwrap();
                meanwhile(pv);
                self.go.send(()).unwrap();
                detach.join().is_ok()
            })
        }
    }

    #[test]
    fn a_channel_attached_during_last_disconnect_connects_after_it() {
        let held = held_disconnect(SharedPV::close);
        let (a, _closed) = channel(1);
        let (b, _closed) = channel(2);
        let (c, _closed) = channel(3);
        held.pv.attach_channel(&a);
        assert!(held.leave(&a, |pv| {
            pv.attach_channel(&b);
            pv.attach_channel(&c);
        }));
        assert_eq!(*held.ran.lock(), ["first", "last", "first"]);
        assert!(held.pv.is_open(), "`b` and `c` are attached to a closed PV");
    }

    #[test]
    fn a_channel_that_waits_is_opened_once_or_forgotten() {
        let held = held_disconnect(|_| ());
        let (a, _closed) = channel(1);
        let (b, mut told_b) = channel(2);
        let (c, mut told_c) = channel(3);
        held.pv.attach_channel(&a);
        assert!(!a.is_opening(), "nothing is told for another channel");
        assert!(held.leave(&a, |pv| {
            pv.attach_channel(&b);
            pv.attach_channel(&c);
            pv.detach_channel(&b);
            assert!(c.is_opening() && told_c.try_recv().is_err());
        }));
        assert_eq!(*held.ran.lock(), ["first", "last", "first"]);
        assert_eq!(told_c.try_recv(), Ok(c.clone()));
        assert!(!c.is_opening() && told_c.try_recv().is_err());
        assert!(told_b.try_recv().is_err());
        assert_eq!(held.pv.inner.lock().channels.open, HashSet::from([c]));
    }

    /// A close moves the first connection to the next channel, which its own
    /// callback opens.
    #[test]
    fn a_channel_that_waits_is_not_opened_by_an_earlier_first_connect() {
        let pv = SharedPV::new();
        let (a, _closed) = channel(1);
        let (b, mut told) = channel(2);
        let ran = Arc::new(Mutex::new(Vec::new()));
        let (log, next) = (ran.clone(), b.clone());
        pv.on_first_connect(move |pv| {
            log.lock().push(next.is_opening());
            if log.lock().len() == 1 {
                pv.close();
                pv.attach_channel(&next);
            }
        });
        pv.attach_channel(&a);
        assert_eq!(*ran.lock(), [false, true]);
        assert_eq!(told.try_recv(), Ok(b));
    }

    /// The first connection's callback attaches one more channel itself.
    #[test]
    fn a_lifecycle_callback_does_not_wait_for_its_own_end() {
        let pv = SharedPV::new();
        let (a, _closed) = channel(1);
        let (b, mut opened) = channel(2);
        let own = b.clone();
        pv.on_first_connect(move |pv| pv.attach_channel(&own));
        pv.attach_channel(&a);
        pv.detach_channel(&a);
        assert!(pv.inner.lock().channels.open.contains(&b));
        assert_eq!(opened.try_recv(), Ok(b));
    }

    #[test]
    fn a_panicking_lifecycle_callback_costs_no_other_its_run() {
        let held = held_disconnect(|p| {
            p.close();
            panic!("from the callback");
        });
        let (a, _closed) = channel(1);
        let (b, _closed) = channel(2);
        held.pv.attach_channel(&a);
        assert!(
            !held.leave(&a, |pv| pv.attach_channel(&b)),
            "the panic reaches the server"
        );
        assert_eq!(*held.ran.lock(), ["first", "last", "first"]);

        held.go.send(()).unwrap();
        let detached = facility::contain(AssertUnwindSafe(|| held.pv.detach_channel(&b)));
        assert!(detached.is_err());
        assert_eq!(held.ran.lock()[3..], ["last"]);
    }

    #[test]
    fn remove_closes_the_channels_opened_under_the_name() {
        let src = SharedSource::new();
        let (pv, _, last) = counted_pv();
        src.add("gone", pv.clone());
        src.add("alias", pv.clone());
        let ctx = channel_context();
        let (gone, mut closed_gone) = channel(1);
        let (alias, mut closed_alias) = channel(2);
        src.notify_channel_open(b"gone", &ctx, &gone);
        src.notify_channel_open(b"alias", &ctx, &alias);

        assert!(src.remove("gone").is_some());

        assert_eq!(closed_gone.try_recv(), Ok(gone.clone()));
        assert!(closed_alias.try_recv().is_err(), "`alias` is still served");
        assert!(pv.is_open());
        src.notify_channel_close(b"gone", &ctx, &gone);
        assert_eq!(last.load(Ordering::SeqCst), 0);
        src.notify_channel_close(b"alias", &ctx, &alias);
        assert_eq!(last.load(Ordering::SeqCst), 1);
    }

    #[test]
    fn a_channel_leaves_the_pv_it_was_opened_on() {
        let src = SharedSource::new();
        let ctx = channel_context();
        let (old, _, old_last) = counted_pv();
        let (new, new_first, new_last) = counted_pv();
        let (ch_old, _closed) = channel(1);
        let (ch_new, mut closed_new) = channel(2);
        src.add("dut", old.clone());
        src.notify_channel_open(b"dut", &ctx, &ch_old);
        src.remove("dut");
        src.add("dut", new);
        src.notify_channel_open(b"dut", &ctx, &ch_new);
        assert_eq!(new_first.load(Ordering::SeqCst), 1);

        src.notify_channel_close(b"dut", &ctx, &ch_old);
        assert_eq!(old_last.load(Ordering::SeqCst), 1);
        assert_eq!(new_last.load(Ordering::SeqCst), 0);

        old.close();
        assert!(
            closed_new.try_recv().is_err(),
            "closing the removed PV reached the channel of the one that replaced it"
        );
    }

    #[test]
    fn a_channel_opened_on_a_removed_name_is_closed() {
        let src = SharedSource::new();
        let ctx = channel_context();
        let (pv, first, _) = counted_pv();
        src.add("dut", pv);
        src.remove("dut");
        let (ch, mut closed) = channel(1);
        src.notify_channel_open(b"dut", &ctx, &ch);
        assert_eq!(closed.try_recv(), Ok(ch));
        assert_eq!(first.load(Ordering::SeqCst), 0);
    }

    /// In each round one thread withdraws the PV, another serves it again with
    /// the other type as soon as it can, and by the time that type shows,
    /// every channel attached before the round is marked closed. The channels
    /// are many so that closing them takes a while.
    fn another_type_shows_after_the_closed_mark(
        withdraw: fn(&SharedSource),
        serve: fn(&SharedSource, FieldDesc, PvField) -> bool,
    ) {
        const ROUNDS: usize = 200;
        let types = [ScalarValue::Int(1), ScalarValue::Double(1.0)].map(nt_scalar);
        let round = |n: usize| types[n % 2].clone();
        let src = &SharedSource::new();
        let (desc, value) = round(0);
        let pv = SharedPV::build_mailbox();
        pv.open(desc, value).unwrap();
        src.add("dut", pv);
        let ctx = channel_context();
        let start = &std::sync::Barrier::new(3);
        let unmarked: usize = std::thread::scope(|s| {
            s.spawn(|| {
                for _ in 1..ROUNDS {
                    start.wait();
                    withdraw(src);
                }
            });
            s.spawn(|| {
                for (desc, value) in (1..ROUNDS).map(round) {
                    start.wait();
                    while !serve(src, desc.clone(), value.clone()) {}
                }
            });
            let unmarked_after = |n| {
                let channels: Vec<_> = (0..256).map(channel).collect();
                for (ch, _) in &channels {
                    src.notify_channel_open(b"dut", &ctx, ch);
                }
                start.wait();
                let shown = || src.get("dut").and_then(|pv| pv.introspection());
                while shown().as_ref() != Some(&round(n).0) {}
                let unmarked = channels.iter().filter(|(ch, _)| !ch.is_closed()).count();
                for (ch, _) in &channels {
                    src.notify_channel_close(b"dut", &ctx, ch);
                }
                unmarked
            };
            (1..ROUNDS).map(unmarked_after).sum()
        });
        assert_eq!(unmarked, 0, "open channels whose name changed type");
    }

    #[test]
    fn close_marks_the_channels_before_the_pv_can_open_again() {
        another_type_shows_after_the_closed_mark(
            |src| src.get("dut").unwrap().close(),
            |src, desc, value| src.get("dut").unwrap().open(desc, value).is_ok(),
        );
    }

    #[test]
    fn remove_marks_the_channels_before_the_name_can_be_added_again() {
        another_type_shows_after_the_closed_mark(
            |src| drop(src.remove("dut")),
            |src, desc, value| {
                let pv = SharedPV::build_mailbox();
                pv.open(desc, value).unwrap();
                src.try_add("dut", pv).is_ok()
            },
        );
    }

    fn nt_scalar(value: ScalarValue) -> (FieldDesc, PvField) {
        let id = "epics:nt/NTScalar:1.0";
        let desc = FieldDesc::Structure {
            struct_id: id.into(),
            fields: vec![("value".into(), FieldDesc::Scalar(value.scalar_type()))].into(),
        };
        let mut s = crate::pvdata::PvStructure::new(id);
        s.fields.push(("value".into(), PvField::Scalar(value)));
        (desc, PvField::Structure(s))
    }

    #[test]
    fn remove_rpc_service_closes_the_channels_of_its_methods() {
        struct Ping;
        impl crate::service::PvaService for Ping {
            fn methods(self: Arc<Self>) -> Vec<crate::service::ServiceMethod> {
                vec![crate::service::ServiceMethod {
                    name: "ping".into(),
                    dispatch: Arc::new(|_| Box::pin(async { panic!("not called") })),
                }]
            }
        }
        let src = SharedSource::new();
        let names = crate::service::add_rpc_service(&src, "svc", Ping).unwrap();
        let ctx = channel_context();
        let (ch, mut closed) = channel(1);
        src.notify_channel_open(b"svc:ping", &ctx, &ch);
        crate::service::remove_rpc_service(&src, &names);
        assert_eq!(closed.try_recv(), Ok(ch));
    }

    /// Regression: pvxs runs `onFirstConnect`/`onLastDisconnect` off the
    /// *channel* set (`impl->channels`, sharedpv.cpp:278-313), which is
    /// tracked separately from monitor `subscribers` (`:252-275`). The
    /// Rust hooks previously fired off the monitor-subscriber count, so a
    /// GET/PUT/RPC/GET_FIELD-only client never opened a lazy PV and
    /// `on_last_disconnect` never fired at all. They must now key off
    /// `attach_channel`/`detach_channel` 0↔1 transitions, and a monitor
    /// `subscribe()` must NOT fire them.
    #[test]
    fn channel_lifecycle_hooks_track_channels_not_subscribers() {
        let first = Arc::new(AtomicUsize::new(0));
        let last = Arc::new(AtomicUsize::new(0));
        let pv = SharedPV::new();
        let (a, _closed) = channel(1);
        let (b, _closed) = channel(2);
        {
            let f = first.clone();
            pv.on_first_connect(move |p| {
                f.fetch_add(1, Ordering::SeqCst);
                // pvxs lazy-open pattern: open the PV when the first
                // channel attaches (testget.cpp:204-234).
                p.open(nt_scalar_int_desc(), nt_scalar_int_value(1))
                    .unwrap();
            });
        }
        {
            let l = last.clone();
            pv.on_last_disconnect(move |p| {
                l.fetch_add(1, Ordering::SeqCst);
                p.close();
            });
        }

        // A monitor subscribe on a still-closed PV returns None and must
        // NOT fire on_first_connect — it is a subscriber edge.
        assert!(pv.subscribe(4).is_none(), "closed PV: no subscription");
        assert_eq!(
            first.load(Ordering::SeqCst),
            0,
            "subscribe() must not fire on_first_connect"
        );
        assert!(!pv.is_open());

        // First channel attach fires on_first_connect → lazy open.
        pv.attach_channel(&a);
        assert_eq!(first.load(Ordering::SeqCst), 1);
        assert!(pv.is_open(), "on_first_connect opened the PV");
        // A GET-only client (no monitor) now sees the value.
        assert!(pv.current().is_some());

        // Second channel attach: no re-fire (only the 0→1 edge counts).
        pv.attach_channel(&b);
        assert_eq!(
            first.load(Ordering::SeqCst),
            1,
            "on_first_connect fires once on 0→1"
        );

        // One detach with a channel still left: on_last must NOT fire.
        pv.detach_channel(&a);
        assert_eq!(last.load(Ordering::SeqCst), 0);
        assert!(pv.is_open());

        // Last detach: on_last_disconnect fires and closes the PV.
        pv.detach_channel(&b);
        assert_eq!(
            last.load(Ordering::SeqCst),
            1,
            "on_last_disconnect fires on 1→0"
        );
        assert!(!pv.is_open());

        // A stray extra detach must not re-fire.
        pv.detach_channel(&b);
        assert_eq!(
            last.load(Ordering::SeqCst),
            1,
            "a channel already gone changes nothing"
        );
    }

    /// Regression: the server's CREATE_CHANNEL / teardown owner drives
    /// the channel lifecycle through `ChannelSource::notify_channel_open`
    /// / `notify_channel_close`. `SharedSource` must route those to the
    /// named `SharedPV`'s attach/detach so a lazy PV opens for a
    /// GET-only client (no monitor) on first channel and closes on last,
    /// matching pvxs lazy GET/PUT/RPC/GET_FIELD coverage.
    #[epics_macros_rs::epics_test]
    async fn shared_source_channel_open_close_drives_lazy_lifecycle() {
        let src = SharedSource::new();
        let pv = SharedPV::new();
        let opened = Arc::new(AtomicUsize::new(0));
        {
            let o = opened.clone();
            pv.on_first_connect(move |p| {
                o.fetch_add(1, Ordering::SeqCst);
                p.open(nt_scalar_int_desc(), nt_scalar_int_value(5))
                    .unwrap();
            });
        }
        pv.on_last_disconnect(|p| p.close());
        src.add("dut", pv);

        let ctx = channel_context();

        // No channel yet: a GET-only path sees a closed PV.
        assert!(src.get_value(b"dut").await.is_none());

        // Channel attach (the CREATE_CHANNEL owner's hook) drives lazy
        // open — no monitor subscription involved.
        let (channel, _closed) = channel(1);
        src.notify_channel_open(b"dut", &ctx, &channel);
        assert_eq!(opened.load(Ordering::SeqCst), 1);
        assert!(
            src.get_value(b"dut").await.is_some(),
            "lazy GET sees value after first channel attaches"
        );

        // Channel close drives onLastDisconnect → PV closes again.
        src.notify_channel_close(b"dut", &ctx, &channel);
        assert!(
            src.get_value(b"dut").await.is_none(),
            "PV closed after last channel detaches"
        );
    }

    /// Regression: pvxs `close()` clears `impl->current`
    /// (`sharedpv.cpp:404-405`), so afterwards the descriptor and value
    /// are gone and `fetch()` throws `"open() first"` (`:443-469`). The
    /// Rust `close()` previously only flipped `is_open` and left
    /// `desc`/`value` populated, so `current()` / `introspection()` (and
    /// the GET / GET_FIELD wire paths that read them) surfaced the stale
    /// pre-close state. After the close all of `current()`,
    /// `introspection()`, `fetch()`, and a new `subscribe()` must report
    /// withdrawn; a fresh `open()` must restore them.
    #[test]
    fn shared_pv_close_withdraws_descriptor_value_and_fetch() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(42))
            .unwrap();
        assert!(pv.current().is_some());
        assert!(pv.introspection().is_some());

        pv.close();

        assert!(!pv.is_open());
        assert!(
            pv.current().is_none(),
            "closed SharedPV must not surface a stale value"
        );
        assert!(
            pv.introspection().is_none(),
            "closed SharedPV must not surface a stale descriptor"
        );
        let mut snap = None;
        assert!(
            !pv.fetch(&mut snap),
            "fetch() on a closed SharedPV must report no value"
        );
        assert!(snap.is_none());
        assert!(
            pv.subscribe(8).is_none(),
            "subscribe() on a closed SharedPV must be rejected"
        );

        // Reopen restores the lifecycle.
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(7))
            .unwrap();
        assert!(pv.is_open());
        assert!(pv.current().is_some());
        assert!(pv.introspection().is_some());
    }

    /// Regression: pvxs `SharedPV::open()` throws `"close() first"` when
    /// `impl->current` is already set (`sharedpv.cpp:357-358`), so a second
    /// `open()` without an intervening `close()` is rejected rather than
    /// silently swapping the descriptor/value out from under attached
    /// monitors. The Rust `open()` returns `Err` off the `PvState::Open`
    /// discriminant; only after `close()` does a fresh `open()` succeed.
    #[test]
    fn shared_pv_open_while_open_is_rejected() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(42))
            .unwrap();

        // Second open without close() is refused; the original type/value
        // are left intact (no partial swap).
        let err = pv
            .open(nt_scalar_int_desc(), nt_scalar_int_value(99))
            .expect_err("open() on an already-open SharedPV must be rejected");
        assert!(
            matches!(err, crate::error::PvaError::Protocol(_)),
            "reopen rejection is a protocol/logic error, got {err:?}"
        );
        assert_eq!(
            extract_int(&pv.current().expect("still open after rejected reopen")),
            42,
            "rejected reopen must not overwrite the published value"
        );

        // close() first, then open() succeeds — the pvxs close-before-open
        // contract.
        pv.close();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(99))
            .unwrap();
        assert_eq!(extract_int(&pv.current().expect("open after close")), 99,);
    }

    /// Regression: the GET / GET_FIELD wire paths read through
    /// `SharedSource::get_value` / `get_introspection`, which forward to
    /// `SharedPV::current()` / `introspection()`. A closed PV must report
    /// `None` on both, matching pvxs withdrawing `impl->current` so a
    /// post-close fetch throws `"open() first"` (`sharedpv.cpp:443-469`).
    #[epics_macros_rs::epics_test]
    async fn shared_source_get_paths_withdraw_after_close() {
        use crate::server_native::source::ChannelSource;

        let src = SharedSource::new();
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(42))
            .unwrap();
        src.add("X", pv.clone());

        assert!(src.get_value(b"X").await.is_some());
        assert!(src.get_introspection(b"X").await.is_some());

        pv.close();

        assert!(
            src.get_value(b"X").await.is_none(),
            "GET on a closed SharedPV must not return a stale value"
        );
        assert!(
            src.get_introspection(b"X").await.is_none(),
            "GET_FIELD on a closed SharedPV must not return a stale descriptor"
        );
    }

    fn extract_int(v: &PvField) -> i32 {
        match v {
            PvField::Structure(s) => match s.get_field("value") {
                Some(PvField::Scalar(ScalarValue::Int(n))) => *n,
                other => panic!("unexpected field: {other:?}"),
            },
            other => panic!("not a structure: {other:?}"),
        }
    }

    /// Regression: when a subscriber's queue is full, a normal post
    /// must replace the queue TAIL (squash-to-tail, pvxs servermon.cpp:283-286),
    /// NOT drop the new value.
    ///
    /// Setup: subscribe with limit=2, drain initial. Post 4 updates without
    /// consuming. Expected queue contents (squash-to-tail):
    ///   post(1) → [1]
    ///   post(2) → [1, 2]  (full)
    ///   post(3) → [1, 3]  (tail 2 → 3)
    ///   post(4) → [1, 4]  (tail 3 → 4)
    /// Consumer sees 1, 4 — NOT 1, 2 (the drop-newest behaviour before the fix).
    ///
    /// Before fix: try_send returned TrySendError::Full for posts 3 and 4, so
    /// consumer saw [1, 2] and the assertion v2 == 4 failed.
    #[epics_macros_rs::epics_test]
    async fn pva_r6_squash_to_tail() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        let mut rx = pv.subscribe(2).expect("subscribe"); // queue limit = 2

        // Drain the initial value so the queue is empty.
        let _ = rx.recv().await.expect("initial value");

        // Post 4 updates while not consuming (simulates slow subscriber).
        pv.try_post(nt_scalar_int_value(1)); // queue: [1]
        pv.try_post(nt_scalar_int_value(2)); // queue: [1, 2] — full
        pv.try_post(nt_scalar_int_value(3)); // squash: [1, 3]
        pv.try_post(nt_scalar_int_value(4)); // squash: [1, 4]

        let v1 = rx.recv().await.expect("update 1");
        let v2 = rx.recv().await.expect("update 2 (squashed tail)");

        assert_eq!(extract_int(&v1), 1, "first in-order item must be 1");
        assert_eq!(
            extract_int(&v2),
            4,
            "squash-to-tail: newest value (4) must survive"
        );

        // Queue is now empty — no more posts were made.
        let empty =
            epics_base_rs::runtime::task::timeout(std::time::Duration::from_millis(50), rx.recv())
                .await;
        assert!(empty.is_err(), "queue must be empty after squash drain");
    }

    // ── MonitorInbox::try_recv — one case per invariant boundary ────────────
    //
    // `try_recv` has exactly two boundaries, and every case below pins one
    // side of one of them:
    //
    //   items.is_empty()   false → Ok(front)      true → consult producer_done
    //   producer_done      false → Err(Empty)     true → Err(Disconnected)
    //
    // The (items non-empty, producer_done true) corner is the one that a
    // "check closed first" implementation would get wrong, so it gets its own
    // case rather than riding along inside a longer scenario.

    /// Boundary `items.is_empty() == true`, `producer_done == false`:
    /// nothing queued yet but the producer is alive → `Empty`, never
    /// `Disconnected`. A drain loop must read this as "park", not "tear down".
    #[test]
    fn try_recv_empty_ring_is_empty_not_disconnected() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        let mut rx = pv.subscribe(4).expect("subscribe");
        // Drop the seed `open()` queued so the ring is genuinely empty.
        assert!(rx.try_recv().is_ok(), "seed value is queued by open()");
        assert_eq!(rx.try_recv(), Err(TryRecvError::Empty));
    }

    /// Boundary `items.is_empty() == false`: one queued value comes back
    /// without awaiting, and the ring returns to `Empty` behind it.
    #[test]
    fn try_recv_one_item_yields_it_then_empty() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        let mut rx = pv.subscribe(4).expect("subscribe");
        let _seed = rx.try_recv().expect("seed");

        pv.try_post(nt_scalar_int_value(11));

        let got = rx.try_recv().expect("posted value");
        assert_eq!(extract_int(&got), 11);
        assert_eq!(rx.try_recv(), Err(TryRecvError::Empty));
    }

    /// Same squash-to-tail rule `recv` observes (pvxs `servermon.cpp:283-286`)
    /// must hold on the non-blocking path: with `limit = 2`, posts 3 and 4
    /// overwrite the tail, so a `try_recv` drain sees `[1, 4]` — not `[1, 2]`
    /// (drop-newest) and not `[3, 4]` (drop-oldest).
    #[test]
    fn try_recv_sees_the_squashed_tail_not_the_dropped_value() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        let mut rx = pv.subscribe(2).expect("subscribe"); // queue limit = 2
        let _seed = rx.try_recv().expect("seed");

        pv.try_post(nt_scalar_int_value(1)); // [1]
        pv.try_post(nt_scalar_int_value(2)); // [1, 2] — full
        pv.try_post(nt_scalar_int_value(3)); // squash: [1, 3]
        pv.try_post(nt_scalar_int_value(4)); // squash: [1, 4]

        let drained: Vec<i32> = std::iter::from_fn(|| rx.try_recv().ok())
            .map(|v| extract_int(&v))
            .collect();
        assert_eq!(
            drained,
            vec![1, 4],
            "squash-to-tail: oldest distinct entry plus the newest value"
        );
    }

    /// The corner that ordering gets wrong: `producer_done == true` while
    /// items remain. Drain-before-close means those items are still delivered;
    /// only once the ring runs dry does the closure surface. Checking
    /// `producer_done` first would swallow the tail of a monitor whose PV just
    /// closed.
    #[test]
    fn try_recv_drains_queued_items_before_reporting_producer_done() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        let mut rx = pv.subscribe(4).expect("subscribe");
        let _seed = rx.try_recv().expect("seed");

        pv.try_post(nt_scalar_int_value(1));
        pv.try_post(nt_scalar_int_value(2));
        // `close()` clears `subscribers`, dropping the last `MonitorOutbox`
        // endpoint → `producer_done = true` with two values still queued.
        pv.close();

        assert_eq!(extract_int(&rx.try_recv().expect("queued 1")), 1);
        assert_eq!(extract_int(&rx.try_recv().expect("queued 2")), 2);
        assert_eq!(
            rx.try_recv(),
            Err(TryRecvError::Disconnected),
            "closure surfaces only after the queue drained"
        );
    }

    /// Boundary `items.is_empty() == true`, `producer_done == true`: the
    /// terminal state. Distinct from `Empty` — a drain loop ends here instead
    /// of parking forever on a ring nothing will ever post to. This is the
    /// non-blocking twin of `recv()` returning `None`.
    #[test]
    fn try_recv_empty_ring_after_close_is_disconnected() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        let mut rx = pv.subscribe(4).expect("subscribe");
        let _seed = rx.try_recv().expect("seed");
        assert_eq!(rx.try_recv(), Err(TryRecvError::Empty), "alive and empty");

        pv.close();

        assert_eq!(rx.try_recv(), Err(TryRecvError::Disconnected));
        // Terminal: repeated polls stay Disconnected, they do not flip back.
        assert_eq!(rx.try_recv(), Err(TryRecvError::Disconnected));
    }

    #[test]
    fn shared_pv_watermarks_default_to_4_and_64() {
        let pv = SharedPV::new();
        assert_eq!(pv.watermarks(), (4, 64));
        pv.set_low_watermark(8);
        pv.set_high_watermark(128);
        assert_eq!(pv.watermarks(), (8, 128));
    }

    /// the source exposes per-PV `(low, high)` watermark
    /// levels to the monitor loop (which fires the callbacks off the
    /// pipeline window), and `set_*_watermark` retunes them. An unknown
    /// PV / level-less source returns `None`.
    #[epics_macros_rs::epics_test]
    async fn shared_source_exposes_per_pv_watermark_levels() {
        use super::super::source::ChannelSource;
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        pv.set_low_watermark(2);
        pv.set_high_watermark(5);
        let src = SharedSource::new();
        src.add("wm:pv", pv);
        assert_eq!(src.monitor_watermarks(b"wm:pv").await, Some((2, 5)));
        assert_eq!(src.monitor_watermarks(b"nope").await, None);
    }

    #[epics_macros_rs::epics_test]
    async fn the_low_mark_is_the_starved_client_and_the_high_mark_the_caught_up_one() {
        use super::super::source::{WatermarkEvent, WatermarkKind};
        let pv = SharedPV::new();
        let fired = Arc::new(Mutex::new(Vec::new()));
        for (install, mark) in [
            (
                SharedPV::set_on_low_mark as fn(&SharedPV, WatermarkFn),
                "low",
            ),
            (SharedPV::set_on_high_mark, "high"),
        ] {
            let fired = fired.clone();
            install(&pv, Arc::new(move |_| fired.lock().push(mark)));
        }
        let src = SharedSource::new();
        src.add("wm:pv", pv);
        for (seq, kind) in [
            (2, WatermarkKind::Pause),
            (3, WatermarkKind::Resume),
            (0, WatermarkKind::Withdraw),
        ] {
            ChannelSource::notify_watermark(
                &src,
                b"wm:pv",
                &channel_context(),
                WatermarkEvent {
                    op_id: 1,
                    seq,
                    kind,
                },
            );
        }
        assert_eq!(*fired.lock(), ["low", "high"]);
    }

    /// Regression: consecutive `put_delta` writes to a writable
    /// (mailbox) `SharedPV` keep delivering to a live subscriber. The
    /// mailbox handler posts through `try_post_checked`, which retains
    /// the canonical subscriber set under the lock, so a subscriber
    /// survives back-to-back delta PUTs and receives every value.
    #[epics_macros_rs::epics_test]
    async fn mr_r2_put_delta_clone_drop_keeps_subscriber_alive() {
        use crate::proto::BitSet;

        let pv = SharedPV::build_mailbox();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        let mut rx = pv.subscribe(8).expect("subscribe");
        // Drain the initial value.
        let _ = rx.recv().await.expect("initial value");

        // Delta PUT marking the `value` leaf (field index 1: 0 is the
        // structure root, 1 is the first leaf).
        let desc = nt_scalar_int_desc();
        let mut changed = BitSet::new();
        changed.set(1);
        pv.put_delta(&desc, &changed, nt_scalar_int_value(11))
            .expect("first put_delta");

        // After put_delta, the temporary subscriber clone has dropped.
        // The subscriber inbox MUST still be open and deliver the value.
        let v1 = rx.recv().await;
        assert!(
            v1.is_some(),
            "subscriber inbox must survive put_delta's clone drop"
        );
        assert_eq!(extract_int(&v1.unwrap()), 11);

        // A second put_delta must also be delivered — the queue is not
        // producer-done.
        let mut changed2 = BitSet::new();
        changed2.set(1);
        pv.put_delta(&desc, &changed2, nt_scalar_int_value(22))
            .expect("second put_delta");
        let v2 = rx.recv().await;
        assert!(
            v2.is_some(),
            "subscriber inbox must keep receiving after repeated put_delta"
        );
        assert_eq!(extract_int(&v2.unwrap()), 22);
    }

    /// A mailbox PUT that marks only `value` (timeStamp left unset) must
    /// get a fresh server timestamp, mirroring pvxs `buildMailbox`'s
    /// `onPut` (`sharedpv.cpp:113-121`). The PV opened with a zero
    /// timestamp; after the value-only PUT the stored timeStamp must hold
    /// the current wall-clock time, not the stale zero.
    #[epics_macros_rs::epics_test]
    async fn r0604_mailbox_put_value_only_stamps_timestamp() {
        use crate::proto::BitSet;
        let pv = SharedPV::build_mailbox();
        pv.open(nt_scalar_ts_desc(), nt_scalar_ts_value(0, 0, 0))
            .unwrap();
        let desc = nt_scalar_ts_desc();
        // Mark only `value` (bit 1); timeStamp subtree (bits 2..=5) unset.
        let mut changed = BitSet::new();
        changed.set(1);
        pv.put_delta(&desc, &changed, nt_scalar_ts_value(11, 0, 0))
            .expect("mailbox put ok");
        let (secs, _nanos) = extract_timestamp(&pv.current().expect("has value"));
        // A real POSIX wall-clock stamp is far past this 2020 epoch; the
        // pre-fix path would leave the opened zero in place.
        assert!(
            secs > 1_600_000_000,
            "unmarked timeStamp must be stamped from current time, got {secs}"
        );
        assert_eq!(extract_int(&pv.current().unwrap()), 11, "value stored");
    }

    /// A client that marks `timeStamp.secondsPastEpoch` keeps its own
    /// timestamp — pvxs only stamps when `!isMarked(true, true)`, so a
    /// marked child suppresses the server fill.
    #[epics_macros_rs::epics_test]
    async fn r0604_mailbox_put_marked_timestamp_is_preserved() {
        use crate::proto::BitSet;
        let pv = SharedPV::build_mailbox();
        pv.open(nt_scalar_ts_desc(), nt_scalar_ts_value(0, 0, 0))
            .unwrap();
        let desc = nt_scalar_ts_desc();
        // Mark `value` (1) and `secondsPastEpoch` (3): client supplied a
        // timestamp, so the server must not overwrite it.
        let mut changed = BitSet::new();
        changed.set(1);
        changed.set(3);
        pv.put_delta(&desc, &changed, nt_scalar_ts_value(11, 12_345, 0))
            .expect("mailbox put ok");
        let (secs, _nanos) = extract_timestamp(&pv.current().expect("has value"));
        assert_eq!(
            secs, 12_345,
            "client-marked timeStamp must be preserved, not re-stamped"
        );
    }

    /// A PUT that marks the whole structure (bit 0) supplied a timeStamp:
    /// pvxs `isMarked(true, true)` sees the marked parent and keeps it.
    #[epics_macros_rs::epics_test]
    async fn mailbox_put_root_marked_timestamp_is_preserved() {
        use crate::proto::BitSet;
        let pv = SharedPV::build_mailbox();
        pv.open(nt_scalar_ts_desc(), nt_scalar_ts_value(0, 0, 0))
            .unwrap();
        let desc = nt_scalar_ts_desc();
        let mut changed = BitSet::new();
        changed.set(0);
        pv.put_delta(&desc, &changed, nt_scalar_ts_value(11, 12_345, 0))
            .expect("mailbox put ok");
        let (secs, _nanos) = extract_timestamp(&pv.current().expect("has value"));
        assert_eq!(secs, 12_345, "root-marked timeStamp must be preserved");
    }

    /// A value type with no `timeStamp` field is unaffected: the PUT
    /// stores the value and the server fabricates no timeStamp.
    #[epics_macros_rs::epics_test]
    async fn r0604_mailbox_put_no_timestamp_field_unchanged() {
        use crate::proto::BitSet;
        let pv = SharedPV::build_mailbox();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        let desc = nt_scalar_int_desc();
        let mut changed = BitSet::new();
        changed.set(1);
        pv.put_delta(&desc, &changed, nt_scalar_int_value(11))
            .expect("mailbox put ok");
        let cur = pv.current().expect("has value");
        assert_eq!(extract_int(&cur), 11, "value stored");
        let PvField::Structure(s) = cur else {
            panic!("not a structure");
        };
        assert!(
            s.get_field("timeStamp").is_none(),
            "no timeStamp must be fabricated for a type without one"
        );
    }

    /// A plain (no-handler) `SharedPV` is NOT writable: both `put` and
    /// `put_delta` are rejected, and the stored value is unchanged
    /// (pvxs `sharedpv.cpp:209-227`). `build_mailbox` makes it writable;
    /// `build_readonly` rejects with the pvxs `"Read-only PV"` message.
    #[epics_macros_rs::epics_test]
    async fn plain_shared_pv_rejects_put_mailbox_accepts_readonly_refuses() {
        use crate::proto::BitSet;

        // Plain: reject, value unchanged.
        let plain = SharedPV::new();
        plain
            .open(nt_scalar_int_desc(), nt_scalar_int_value(7))
            .unwrap();
        assert!(!plain.is_writable(), "plain PV must not be writable");
        assert!(
            plain.put(nt_scalar_int_value(9)).is_err(),
            "plain put rejected"
        );
        let mut changed = BitSet::new();
        changed.set(1);
        assert!(
            plain
                .put_delta(&nt_scalar_int_desc(), &changed, nt_scalar_int_value(9))
                .is_err(),
            "plain put_delta rejected"
        );
        assert_eq!(
            extract_int(&plain.current().unwrap()),
            7,
            "rejected PUT must not mutate the stored value"
        );

        // Mailbox: accept and store.
        let mbox = SharedPV::build_mailbox();
        mbox.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        assert!(mbox.is_writable(), "mailbox PV must be writable");
        mbox.put(nt_scalar_int_value(42)).expect("mailbox put ok");
        assert_eq!(extract_int(&mbox.current().unwrap()), 42);

        // Read-only: explicit refusal with the pvxs message.
        let ro = SharedPV::build_readonly();
        ro.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        assert!(
            !ro.is_writable(),
            "read-only PV reports not writable (still has a refusing handler)"
        );
        let err = ro.put(nt_scalar_int_value(1)).unwrap_err();
        assert_eq!(err, "Read-only PV");
    }

    /// A handler that posts what it got keeps a put of another field handled
    /// while it ran.
    #[test]
    fn a_handler_posting_its_put_keeps_the_fields_of_a_concurrent_one() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_ts_desc(), nt_scalar_ts_value(1, 100, 0))
            .unwrap();
        let (entered, in_handler) = std::sync::mpsc::channel::<()>();
        let (release, released) = std::sync::mpsc::channel::<()>();
        let (entered, released) = (Mutex::new(entered), Mutex::new(released));
        pv.on_put(move |pv, v| {
            if v.is_marked("value") {
                entered.lock().send(()).unwrap();
                released.lock().recv().unwrap();
            }
            pv.post_value(&v).map(drop).map_err(|e| e.to_string())
        });

        let desc = nt_scalar_ts_desc();
        let value_put = {
            let (pv, desc) = (pv.clone(), desc.clone());
            std::thread::spawn(move || {
                pv.put_delta(&desc, &bits(&[1]), nt_scalar_ts_value(2, 0, 0))
            })
        };
        in_handler.recv().unwrap();
        pv.put_delta(&desc, &bits(&[3]), nt_scalar_ts_value(0, 200, 0))
            .unwrap();
        release.send(()).unwrap();
        value_put.join().unwrap().unwrap();

        let cur = pv.current().unwrap();
        assert_eq!((extract_int(&cur), extract_timestamp(&cur).0), (2, 200));
    }

    /// The handler sees which fields the client wrote: one leaf, a whole
    /// substructure by its own bit, or everything.
    #[test]
    fn a_handler_gets_the_marks_of_the_put() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_ts_desc(), nt_scalar_ts_value(7, 100, 0))
            .unwrap();
        let seen = Arc::new(Mutex::new(Vec::new()));
        pv.on_put({
            let seen = seen.clone();
            move |_, v| {
                seen.lock().push((
                    v.is_marked("value"),
                    v.is_marked("timeStamp.secondsPastEpoch"),
                    v.get_as::<i32>("value").unwrap(),
                ));
                Ok(())
            }
        });
        let desc = nt_scalar_ts_desc();
        let sent = nt_scalar_ts_value(0, 5, 0);
        pv.put_delta(&desc, &bits(&[3]), sent.clone()).unwrap();
        pv.put_delta(&desc, &bits(&[2]), sent.clone()).unwrap();
        pv.put_delta(&desc, &bits(&[0]), sent.clone()).unwrap();
        pv.put(sent).unwrap();
        assert_eq!(
            *seen.lock(),
            [
                (false, true, 0),
                (false, true, 0),
                (true, true, 0),
                (true, true, 0)
            ]
        );
    }

    /// `post_value` refuses a value of another type, whose marks count other
    /// fields.
    #[test]
    fn post_value_refuses_another_type() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(1))
            .unwrap();
        let other = Value::from_parts(nt_scalar_ts_desc(), nt_scalar_ts_value(2, 0, 0), bits(&[1]));
        assert!(pv.post_value(&other).is_err());
        assert_eq!(extract_int(&pv.current().unwrap()), 1);
    }

    /// explicit `close()` must still terminate the subscriber
    /// inbox — closure is an owner action, and the invariant only
    /// forbids *internal clone drops* from closing the queue.
    #[epics_macros_rs::epics_test]
    async fn mr_r2_close_still_terminates_subscriber() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        let mut rx = pv.subscribe(8).expect("subscribe");
        let _ = rx.recv().await.expect("initial value");
        pv.close();
        // close() drops the canonical outbox (last producer endpoint),
        // so the inbox drains to `None`.
        let after = rx.recv().await;
        assert!(
            after.is_none(),
            "close() must terminate the subscriber inbox"
        );
    }

    /// Mailbox `put_delta` now stores the merged value AND delivers it to
    /// subscribers under one `inner` lock — the same lock `close()` takes
    /// (pvxs serializes `post()`/`close()` on `impl->lock`,
    /// `sharedpv.cpp:394-407`). This pins the in-lock contract: a PUT
    /// while open commits the value and the subscriber observes exactly
    /// that committed value; once `close()` runs, the inbox terminates
    /// and a later PUT is rejected with no surviving clone to deliver a
    /// post-close value.
    #[epics_macros_rs::epics_test]
    async fn r0604_put_delta_store_and_delivery_serialize_with_close() {
        use crate::proto::BitSet;
        let pv = SharedPV::build_mailbox();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
            .unwrap();
        let mut rx = pv.subscribe(8).expect("subscribe");
        let _ = rx.recv().await.expect("initial value");

        let desc = nt_scalar_int_desc();
        let mut changed = BitSet::new();
        changed.set(1);
        // PUT while open: store and delivery happen under one lock, so
        // `current()` and the delivered value are the same commit.
        pv.put_delta(&desc, &changed, nt_scalar_int_value(7))
            .expect("put while open");
        assert_eq!(extract_int(&pv.current().unwrap()), 7, "store committed");
        assert_eq!(
            extract_int(&rx.recv().await.unwrap()),
            7,
            "subscriber observes the committed value"
        );

        // close() terminates the subscriber. Because delivery is under
        // the same lock, no post can be ordered after this boundary.
        pv.close();
        assert!(rx.recv().await.is_none(), "close terminates the inbox");

        // A PUT after close is rejected; there is no surviving subscriber
        // clone (the pre-fix cross-lock clone) to receive a post-close
        // value.
        let err = pv
            .put_delta(&desc, &changed, nt_scalar_int_value(9))
            .unwrap_err();
        assert!(err.contains("not open"), "put after close rejected: {err}");
        assert!(pv.current().is_none(), "closed PV has no current value");
    }

    /// Liveness.
    /// In-lock delivery must not deadlock against `close()`. Both `put_delta`
    /// (mailbox) and `close()` take the `inner` mutex, and delivery now runs
    /// while `inner` is held; this is safe only because `MonitorOutbox::post`
    /// locks solely its own per-queue mutex (never `inner`). Race real
    /// threads: every PUT and every close must make progress (both joins
    /// return) — a deadlock would hang this test.
    #[test]
    fn r0604_put_delta_close_race_makes_progress_without_deadlock() {
        use crate::proto::BitSet;
        use std::sync::{Arc, Barrier};
        let desc = nt_scalar_int_desc();
        let mut changed = BitSet::new();
        changed.set(1);

        for iter in 0..100 {
            let pv = SharedPV::build_mailbox();
            pv.open(nt_scalar_int_desc(), nt_scalar_int_value(0))
                .unwrap();
            // Hold a live subscriber so delivery runs under the lock during
            // the race (the path that would deadlock if post() took inner).
            let _rx = pv.subscribe(8).expect("subscribe");
            let barrier = Arc::new(Barrier::new(2));

            let w_pv = pv.clone();
            let w_desc = desc.clone();
            let w_changed = changed.clone();
            let w_barrier = Arc::clone(&barrier);
            let writer = std::thread::spawn(move || {
                w_barrier.wait();
                // A PUT racing a close may be accepted or rejected; both are
                // valid serializations. We only require it to return.
                let _ = w_pv.put_delta(&w_desc, &w_changed, nt_scalar_int_value(iter));
            });
            let c_pv = pv.clone();
            let c_barrier = Arc::clone(&barrier);
            let closer = std::thread::spawn(move || {
                c_barrier.wait();
                c_pv.close();
            });
            writer.join().unwrap();
            closer.join().unwrap();
            // close() always wins eventually: the PV ends closed.
            assert!(!pv.is_open(), "PV must be closed after the race");
        }
    }

    #[epics_macros_rs::epics_test]
    async fn shared_source_serves_named_pv() {
        use super::super::source::ChannelSource;
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(123))
            .unwrap();
        let src = SharedSource::new();
        src.add("test:pv", pv);

        assert!(src.has_pv(b"test:pv").await);
        let val = src.get_value(b"test:pv").await.expect("value");
        if let PvField::Structure(s) = val {
            assert_eq!(
                s.get_field("value"),
                Some(&PvField::Scalar(ScalarValue::Int(123)))
            );
        }
    }

    /// pvxs `SharedPV::post` throws before `current.assign`
    /// (`sharedpv.cpp:417-431`): a refused post leaves the last value served
    /// and reaches no subscriber.
    #[epics_macros_rs::epics_test]
    async fn a_refused_post_keeps_the_value_and_reaches_no_subscriber() {
        use super::super::source::ChannelSource;
        let pv = SharedPV::build_readonly();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(1))
            .unwrap();
        let src = SharedSource::new();
        src.add("TEST:NTS", pv.clone());
        let mut rx = pv.subscribe(8).expect("subscribe");
        assert_eq!(rx.try_recv(), Ok(nt_scalar_int_value(1)));
        let mut bad = crate::pvdata::PvStructure::new("epics:nt/NTScalar:1.0");
        bad.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(3.0))));
        pv.try_post_checked(PvField::Structure(bad))
            .expect_err("a value off the descriptor is refused");
        assert_eq!(
            src.get_value(b"TEST:NTS").await,
            Some(nt_scalar_int_value(1))
        );
        assert_eq!(rx.try_recv(), Err(TryRecvError::Empty));
    }

    /// A PV is keyed by its name bytes: a Latin-1 name is served as added,
    /// and its lossy UTF-8 rendering names nothing.
    #[epics_macros_rs::epics_test]
    async fn a_pv_with_a_latin1_name_is_served_by_its_bytes() {
        use super::super::source::ChannelSource;
        let pv = SharedPV::new();
        pv.open(nt_scalar_int_desc(), nt_scalar_int_value(7))
            .unwrap();
        let src = SharedSource::new();
        src.add(RecordName::from(&b"TEMP:\xb0C"[..]), pv);
        assert!(src.has_pv(b"TEMP:\xb0C").await);
        assert!(src.get_value(b"TEMP:\xb0C").await.is_some());
        assert!(!src.has_pv("TEMP:\u{fffd}C".as_bytes()).await);
        assert_eq!(src.list_pvs(), vec![RecordName::from(&b"TEMP:\xb0C"[..])]);
    }

    /// A built-in `SharedSource`
    /// PV registry mutation must advance the beacon-change counter, the
    /// Rust analog of pvxs `Server::addPV` / `removePV` bumping
    /// `beaconChange` (src/server.cpp:180,189), including a remove + re-add
    /// of the SAME name, which leaves `list_pvs()` identical.
    #[epics_macros_rs::epics_test]
    async fn shared_source_beacon_change_advances_on_pv_registry_mutations() {
        use super::super::source::ChannelSource;

        let src = SharedSource::new();
        let v0 = src.beacon_change();

        // add → bump.
        src.add("a", SharedPV::new());
        let v1 = src.beacon_change();
        assert!(v1 > v0, "add must bump beacon_change: {v0} -> {v1}");

        // try_add of a DUPLICATE name → Err, must NOT bump (pvxs addPV
        // throws before the bump, src/server.cpp:177-180).
        assert!(src.try_add("a", SharedPV::new()).is_err());
        assert_eq!(
            src.beacon_change(),
            v1,
            "duplicate try_add must not advance beacon_change"
        );

        // remove of a present PV → bump.
        assert!(src.remove("a").is_some());
        let v2 = src.beacon_change();
        assert!(v2 > v1, "remove must bump beacon_change: {v1} -> {v2}");

        // remove of an absent name STILL bumps: `Server::removePV`
        // bumps unconditionally (src/server.cpp:188-189) because
        // `StaticSource::remove` returns without throwing on a miss
        // (sharedpv.cpp:593-595). Same rule as
        // CompositeSource::remove_source.
        assert!(src.remove("a").is_none());
        let v2b = src.beacon_change();
        assert!(
            v2b > v2,
            "remove of an absent name must still advance beacon_change: {v2} -> {v2b}"
        );

        // The boundary case: re-add "b", capture the PV set, then
        // remove+re-add "b" within one interval. list_pvs() is identical
        // before and after, but the counter advances (net +2).
        src.add("b", SharedPV::new());
        let before: Vec<RecordName> = src.list_pvs();
        let v3 = src.beacon_change();
        assert!(src.remove("b").is_some());
        src.add("b", SharedPV::new());
        let after: Vec<RecordName> = src.list_pvs();
        let v4 = src.beacon_change();
        assert_eq!(
            before, after,
            "list_pvs must be identical across remove+re-add"
        );
        assert!(
            v4 > v3,
            "remove+re-add of the same name within one interval must still \
             advance beacon_change even though list_pvs is unchanged: {v3} -> {v4}"
        );
    }

    /// `post_delta` stores only the marked leaves, delivers the merged value
    /// to every subscriber, and on a mismatch changes and delivers nothing.
    /// Closed, it refuses like `try_post_checked`.
    #[test]
    fn shared_pv_post_delta_applies_marked_leaves_and_delivers_the_merge() {
        let pv = SharedPV::new();
        let desc = nt_scalar_ts_desc();
        let mut marks = crate::proto::BitSet::new();
        marks.set(1); // value

        assert!(
            pv.post_delta(&marks, &nt_scalar_ts_value(1, 0, 0)).is_err(),
            "closed PV refuses a delta post"
        );
        assert!(pv.with_current(|_, _| ()).is_none());

        pv.open(desc.clone(), nt_scalar_ts_value(1, 100, 7))
            .unwrap();
        let mut inbox = pv.subscribe(4).expect("open PV subscribes");
        let _seed = inbox.try_recv().expect("seed");

        // The delta's timeStamp differs but is unmarked: not stored.
        let n = pv
            .post_delta(&marks, &nt_scalar_ts_value(2, 999, 9))
            .unwrap();
        assert_eq!(n, 1, "one live subscriber");
        let stored = pv.current().unwrap();
        assert_eq!(stored, nt_scalar_ts_value(2, 100, 7));
        assert_eq!(
            inbox.try_recv().expect("delivered"),
            stored,
            "the subscriber sees the merged value"
        );
        assert_eq!(
            pv.with_current(|d, v| (d.clone(), v.clone())).unwrap(),
            (desc, stored),
            "with_current reads the same state without a clone"
        );

        // A marked leaf of the wrong type: refused, nothing stored, nothing
        // delivered.
        let mut bad = nt_scalar_ts_value(3, 0, 0);
        if let PvField::Structure(s) = &mut bad {
            s.fields[0].1 = PvField::Scalar(ScalarValue::Double(3.0));
        }
        assert!(pv.post_delta(&marks, &bad).is_err());
        assert_eq!(pv.current().unwrap(), nt_scalar_ts_value(2, 100, 7));
        assert!(inbox.try_recv().is_err(), "a refused post reaches nobody");
    }

    fn bits(of: &[usize]) -> crate::proto::BitSet {
        let mut b = crate::proto::BitSet::new();
        for &i in of {
            b.set(i);
        }
        b
    }

    fn paths(of: &[&str]) -> Option<Vec<String>> {
        Some(of.iter().map(|p| p.to_string()).collect())
    }

    fn update_marks(u: MonitorUpdate) -> Option<Vec<String>> {
        u.marked.map(Marks::into_vec)
    }

    /// pvxs `current` keeps the marks of `open()` and of every post since
    /// (`sharedpv.cpp:378`, `:442`), and a GET or a monitor's first update
    /// frames them; each monitor update carries its own post's marks only.
    #[test]
    fn reads_frame_what_open_and_the_posts_assigned() {
        let pv = SharedPV::new();
        pv.open_value(crate::pvdata::Value::create_from(nt_scalar_ts_desc()))
            .unwrap();
        assert_eq!(
            pv.read().unwrap().marked.map(ReadMarks::into_paths),
            paths(&[])
        );
        let (seed, mut rx) = pv.subscribe_seeded(4).unwrap();
        assert_eq!(seed.marked.clone().map(ReadMarks::into_paths), paths(&[]));

        pv.post_delta(&bits(&[1]), &nt_scalar_ts_value(5, 0, 0))
            .unwrap();
        assert_eq!(
            pv.read().unwrap().marked.map(ReadMarks::into_paths),
            paths(&["value"])
        );
        assert_eq!(update_marks(rx.try_recv().unwrap()), paths(&["value"]));

        pv.post_delta(&bits(&[3]), &nt_scalar_ts_value(0, 9, 0))
            .unwrap();
        assert_eq!(
            pv.read().unwrap().marked.map(ReadMarks::into_paths),
            paths(&["value", "timeStamp.secondsPastEpoch"])
        );
        assert_eq!(
            update_marks(rx.try_recv().unwrap()),
            paths(&["timeStamp.secondsPastEpoch"])
        );

        pv.try_post_checked(nt_scalar_ts_value(6, 1, 1)).unwrap();
        assert_eq!(pv.read().unwrap().marked.map(ReadMarks::into_paths), None);
        assert_eq!(update_marks(rx.try_recv().unwrap()), None);

        // `open()` assigns every field.
        let whole = SharedPV::new();
        whole
            .open(nt_scalar_ts_desc(), nt_scalar_ts_value(0, 0, 0))
            .unwrap();
        assert_eq!(
            whole.read().unwrap().marked.map(ReadMarks::into_paths),
            None
        );
    }

    /// A put of a type with the members in another order marks the members it
    /// names, not those at its bits.
    #[test]
    fn a_mailbox_put_of_another_member_order_marks_its_own_members() {
        let of = |names: [&str; 2], value: i32| {
            let int = FieldDesc::Scalar(ScalarType::Int);
            let mut held = crate::pvdata::PvStructure::new("");
            for name in names {
                let value = ScalarValue::Int(value);
                (held.fields).push((name.into(), PvField::Scalar(value)));
            }
            let fields = names.map(|name| (name.into(), int.clone()));
            let fields = fields.into_iter().collect();
            let struct_id = String::new();
            (
                FieldDesc::Structure { struct_id, fields },
                PvField::Structure(held),
            )
        };
        let (desc, value) = of(["left", "right"], 0);
        let pv = SharedPV::build_mailbox();
        pv.open_value(crate::pvdata::Value::create_from(desc))
            .unwrap();
        let (_, mut rx) = pv.subscribe_seeded(4).unwrap();
        let (turned, delta) = of(["right", "left"], 7);
        pv.put_delta(&turned, &bits(&[1]), delta).unwrap();

        assert_eq!(update_marks(rx.try_recv().unwrap()), paths(&["right"]));
        let read = pv.read().unwrap();
        assert_eq!(read.marked.map(ReadMarks::into_paths), paths(&["right"]));
        let (PvField::Structure(now), PvField::Structure(was)) = (read.value, value) else {
            panic!("structures");
        };
        assert_eq!(now.get_field("left"), was.get_field("left"));
        assert_eq!(
            now.get_field("right"),
            Some(&PvField::Scalar(ScalarValue::Int(7)))
        );
    }

    /// A full queue folds a post into its tail with `assign`
    /// (`servermon.cpp:283-286`): the tail keeps both posts' marks.
    #[test]
    fn a_squashed_update_keeps_the_marks_of_both_posts() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_ts_desc(), nt_scalar_ts_value(0, 0, 0))
            .unwrap();
        let (_, mut rx) = pv.subscribe_seeded(1).unwrap();
        pv.post_delta(&bits(&[1]), &nt_scalar_ts_value(5, 0, 0))
            .unwrap();
        pv.post_delta(&bits(&[3]), &nt_scalar_ts_value(0, 9, 0))
            .unwrap();
        let u = rx.try_recv().unwrap();
        assert_eq!(*u.value, nt_scalar_ts_value(5, 9, 0));
        assert_eq!(
            update_marks(u),
            paths(&["value", "timeStamp.secondsPastEpoch"])
        );
        assert!(rx.try_recv().is_err());
    }

    /// A post folded into a full ring's tail over a leaf the tail also
    /// changed reports that leaf as overrun (pva2pva `moncache.cpp:160-168`),
    /// and the op the ring reports into counts the squash.
    #[test]
    fn a_squash_over_a_changed_leaf_reports_overrun() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_ts_desc(), nt_scalar_ts_value(0, 0, 0))
            .unwrap();
        let (_, mut rx) = pv.subscribe_seeded(1).unwrap();
        let stat = Arc::new(super::super::peers::MonitorStat::default());
        rx.report_into(&stat);
        pv.post_delta(&bits(&[1]), &nt_scalar_ts_value(5, 0, 0))
            .unwrap();
        pv.post_delta(&bits(&[1, 3]), &nt_scalar_ts_value(6, 9, 0))
            .unwrap();
        let u = rx.try_recv().unwrap();
        assert_eq!(u.overrun, ["value"]);
        assert_eq!(
            stat.report(0, false),
            super::super::peers::MonitorReport {
                ioid: 0,
                max_queue: 1,
                n_squash: 1,
            }
        );
    }

    /// Posts that repeat their marks hand a monitor one set, so it resolves
    /// the changed-bitset once for the run; new marks get a set of their own.
    #[test]
    fn posts_with_the_same_marks_share_one_set() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_ts_desc(), nt_scalar_ts_value(0, 0, 0))
            .unwrap();
        let (_, mut rx) = pv.subscribe_seeded(4).unwrap();
        pv.post_delta(&bits(&[1]), &nt_scalar_ts_value(5, 0, 0))
            .unwrap();
        pv.post_delta(&bits(&[1]), &nt_scalar_ts_value(6, 0, 0))
            .unwrap();
        pv.post_delta(&bits(&[3]), &nt_scalar_ts_value(6, 9, 0))
            .unwrap();
        let sets: Vec<Marks> = (0..3)
            .map(|_| rx.try_recv().unwrap().marked.unwrap())
            .collect();
        assert!(sets[0].same_set(&sets[1]));
        assert!(!sets[1].same_set(&sets[2]));
        let shown: Vec<_> = sets.into_iter().map(Marks::into_vec).collect();
        assert_eq!(shown[1], ["value"]);
        assert_eq!(shown[2], ["timeStamp.secondsPastEpoch"]);
    }

    /// Marks are the same when the same bits are set, whatever was set and
    /// cleared on the way.
    #[test]
    fn a_mark_set_and_cleared_leaves_the_set_shared() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_ts_desc(), nt_scalar_ts_value(0, 0, 0))
            .unwrap();
        let (_, mut rx) = pv.subscribe_seeded(4).unwrap();
        let mut cleared = bits(&[1, 40]);
        cleared.clear(40);
        for marks in [bits(&[1]), cleared, bits(&[1])] {
            pv.post_delta(&marks, &nt_scalar_ts_value(5, 0, 0)).unwrap();
        }
        let sets: Vec<Marks> = (0..3)
            .map(|_| rx.try_recv().unwrap().marked.unwrap())
            .collect();
        assert!(sets[0].same_set(&sets[1]));
        assert!(sets[1].same_set(&sets[2]));
    }

    /// The seed put first takes a slot, and what was posted before it queues
    /// and squashes behind it as if posted after it; a terminal stays last.
    #[test]
    fn a_seed_put_first_takes_a_slot_ahead_of_the_backlog() {
        let (post, mut rx) = MonitorRing::<MonitorUpdate>::bounded(2);
        let update = |v: i32| MonitorUpdate::from(PvField::Scalar(ScalarValue::Int(v)));
        post.post(update(1), false);
        post.post(update(2), false);
        post.post(update(3), false);
        post.post(MonitorUpdate::type_change(), false);
        rx.put_first(update(0));
        let mut got = Vec::new();
        while let Ok(u) = rx.try_recv() {
            got.push(match &*u.value {
                _ if u.type_changed => -1,
                PvField::Scalar(ScalarValue::Int(v)) => *v,
                other => panic!("not an int: {other:?}"),
            });
        }
        assert_eq!(got, [0, 3, -1]);
    }

    /// The reader may seat the op's first post long after the opening, with a
    /// reply numbered between two updates or behind them all.
    #[test]
    fn what_waits_in_a_ring_keeps_its_place_as_the_first_is_seated() {
        let update = |v: i32| MonitorUpdate::from(PvField::Scalar(ScalarValue::Int(v)));
        for (held, before, after) in [(false, 3, 1), (true, 2, 1)] {
            let (post, mut rx) = MonitorRing::<MonitorUpdate>::bounded(4);
            let budget = Arc::new(QueueBudget::new(1 << 20));
            post.post(update(1), false);
            budget.replies.set(1, None);
            rx.charge_to(&budget);
            post.post(update(2), false);
            budget.replies.set(2, Some(2));
            post.post(update(3), false);
            match held {
                true => rx.hold_first(),
                false => rx.put_first(update(0)),
            }
            assert!(rx.release_first().is_none());
            let mut due = || std::iter::from_fn(|| rx.try_recv().ok()).count();
            assert_eq!(due(), before, "posted ahead of the reply, held: {held}");
            budget.replies.set(2, None);
            assert_eq!(due(), after, "posted behind it, held: {held}");
        }
    }

    /// At `limit` 1 what is posted before the reader takes the seed folds into
    /// it, unless a reply between the two still waits.
    #[test]
    fn a_seed_goes_without_what_stands_behind_a_reply() {
        let update = |v: i32| MonitorUpdate::from(PvField::Scalar(ScalarValue::Int(v)));
        for waits in [false, true] {
            let (post, mut rx) = MonitorRing::<MonitorUpdate>::bounded(1);
            let budget = Arc::new(QueueBudget::new(1 << 20));
            rx.charge_to(&budget);
            rx.hold_first();
            budget.replies.set(1, waits.then_some(1));
            post.post(update(1), false);
            assert_eq!(rx.release_first().is_none(), waits);
            assert!(rx.try_recv().is_err());
            budget.replies.set(1, None);
            assert_eq!(rx.try_recv().is_ok(), waits);
        }
    }

    /// A ring that a connection takes over holds no more than the connection
    /// may, its backlog included, keeps the newest value, and holds nothing
    /// once closed, whoever still posts.
    #[test]
    fn a_ring_charged_to_a_connection_keeps_to_its_budget() {
        let update = |v: i32| MonitorUpdate::from(PvField::Scalar(ScalarValue::Int(v)));
        let each = update(0).queued_bytes();
        let drain = |rx: &mut MonitorRing<MonitorUpdate>| {
            std::iter::from_fn(|| rx.try_recv().ok())
                .map(|u| match &*u.value {
                    PvField::Scalar(ScalarValue::Int(v)) => *v,
                    other => panic!("not an int: {other:?}"),
                })
                .collect::<Vec<_>>()
        };
        let budget = Arc::new(QueueBudget::new(2 * each));
        let (post, mut rx) = MonitorRing::<MonitorUpdate>::bounded(100);
        for v in 1..=5 {
            post.post(update(v), false);
        }
        rx.charge_to(&budget);
        post.post(update(6), false);
        assert_eq!(budget.used(), 2 * each);
        rx.put_first(update(0));
        assert_eq!(drain(&mut rx), [0, 1, 6]);
        assert_eq!(budget.used(), 0);

        for v in 1..=3 {
            post.post(update(v), false);
        }
        assert_eq!(budget.used(), 2 * each);
        drop(rx);
        assert_eq!(budget.used(), 0);
        assert!(!post.post(update(4), false));
        assert_eq!(budget.used(), 0);
    }

    /// What a monitor has queued stays as it was posted, whatever changes the
    /// PV's value before the monitor takes it.
    #[test]
    fn a_queued_value_stays_as_it_was_posted() {
        let pv = SharedPV::build_mailbox();
        let desc = nt_scalar_ts_desc();
        pv.open(desc.clone(), nt_scalar_ts_value(0, 1, 0)).unwrap();
        let mut slow: Vec<_> = (0..2).map(|_| pv.subscribe_seeded(8).unwrap().1).collect();
        pv.try_post_checked(nt_scalar_ts_value(1, 1, 0)).unwrap();
        pv.post_delta(&bits(&[1]), &nt_scalar_ts_value(2, 0, 0))
            .unwrap();
        pv.post_delta(&bits(&[3]), &nt_scalar_ts_value(0, 5, 0))
            .unwrap();
        pv.put_delta(&desc, &bits(&[1, 3]), nt_scalar_ts_value(3, 6, 0))
            .unwrap();
        pv.close();
        pv.open(desc, nt_scalar_ts_value(9, 9, 9)).unwrap();
        for rx in &mut slow {
            let got: Vec<_> = std::iter::from_fn(|| rx.try_recv().ok())
                .map(|u| u.value.into_owned())
                .collect();
            assert_eq!(
                got,
                [(1, 1), (2, 1), (2, 5), (3, 6)].map(|(v, s)| nt_scalar_ts_value(v, s, 0))
            );
        }
        assert_eq!(pv.current().unwrap(), nt_scalar_ts_value(9, 9, 9));
    }

    /// Monitors that hold one posted value are each charged for all of it.
    #[test]
    fn a_shared_value_is_charged_to_every_monitor_that_holds_it() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_ts_desc(), nt_scalar_ts_value(0, 0, 0))
            .unwrap();
        let each = MonitorUpdate::from(nt_scalar_ts_value(0, 0, 0)).queued_bytes();
        let budget = Arc::new(QueueBudget::new(100 * each));
        let mut rings: Vec<_> = (0..2).map(|_| pv.subscribe_seeded(8).unwrap().1).collect();
        rings.iter().for_each(|rx| rx.charge_to(&budget));
        for v in 1..=3 {
            pv.try_post_checked(nt_scalar_ts_value(v, 0, 0)).unwrap();
        }
        // The value each monitor sends next is free.
        assert_eq!(budget.used(), 2 * 2 * each);
        while rings[0].try_recv().is_ok() {}
        assert_eq!(budget.used(), 2 * each);
    }

    /// A ring the server adopts with a request mask drops what the mask
    /// rejects, out of its backlog and as it is posted, so a rejected post
    /// takes no slot and squashes nothing (pvxs `servermon.cpp:261-265`).
    #[test]
    fn an_adopted_ring_queues_only_what_the_request_mask_selects() {
        let pv = SharedPV::new();
        pv.open(nt_scalar_ts_desc(), nt_scalar_ts_value(0, 0, 0))
            .unwrap();
        let (_, mut rx) = pv.subscribe_seeded(2).unwrap();
        let stamp = |v: i32, secs: i64| {
            pv.post_delta(&bits(&[3]), &nt_scalar_ts_value(v, secs, 0))
                .unwrap();
        };
        let value = |v: i32, secs: i64| {
            pv.post_delta(&bits(&[1]), &nt_scalar_ts_value(v, secs, 0))
                .unwrap();
        };
        stamp(0, 1);
        rx.admit_only(
            false,
            Box::new(|u: &MonitorUpdate| {
                u.marked
                    .clone()
                    .is_none_or(|m| m.into_vec().iter().any(|p| p == "value"))
            }),
        );
        value(5, 1);
        stamp(5, 2);
        value(6, 2);
        value(7, 2);
        let mut got = Vec::new();
        while let Ok(u) = rx.try_recv() {
            let PvField::Structure(s) = &*u.value else {
                panic!("not a structure");
            };
            got.push(s.fields[0].1.clone());
        }
        assert_eq!(
            got,
            [5, 7].map(|v| PvField::Scalar(ScalarValue::Int(v))),
            "the stamp-only posts take no slot; 7 squashes into 6"
        );
    }

    /// A mailbox PUT posts the client's value (`sharedpv.cpp:116-140`): what
    /// it marked, plus the two timeStamp leaves the server stamps when the
    /// client marked none.
    #[test]
    fn a_mailbox_put_posts_what_the_client_marked_and_the_stamp() {
        let desc = nt_scalar_ts_desc();
        let pv = SharedPV::build_mailbox();
        pv.open_value(crate::pvdata::Value::create_from(desc.clone()))
            .unwrap();
        let (_, mut rx) = pv.subscribe_seeded(4).unwrap();
        let stamped = paths(&[
            "value",
            "timeStamp.secondsPastEpoch",
            "timeStamp.nanoseconds",
        ]);

        pv.put_delta(&desc, &bits(&[1]), nt_scalar_ts_value(11, 0, 0))
            .unwrap();
        assert_eq!(update_marks(rx.try_recv().unwrap()), stamped);
        assert_eq!(
            pv.read().unwrap().marked.map(ReadMarks::into_paths),
            stamped
        );

        pv.put_delta(&desc, &bits(&[1, 3]), nt_scalar_ts_value(12, 5, 0))
            .unwrap();
        assert_eq!(
            update_marks(rx.try_recv().unwrap()),
            paths(&["value", "timeStamp.secondsPastEpoch"])
        );
    }
    /// One name and two PVs that serve it in turn, in any order of events,
    /// against a model of what must follow.
    mod walk {
        use super::*;
        use proptest::prelude::*;

        #[derive(Clone, Copy, Debug)]
        enum Act {
            Add(usize),
            Remove,
            Open(usize, ScalarType),
            Close(usize),
            Post(usize, ScalarType),
            Subscribe(usize),
            /// CREATE_CHANNEL finds the name.
            Create,
            /// The n-th channel, if it is a created one, attaches.
            Attach(usize),
            /// A client PUTs through the n-th channel, if it is open.
            Put(usize),
            /// The n-th channel is gone.
            Drop(usize),
        }

        fn act() -> impl Strategy<Value = Act> {
            let ty = || prop_oneof![Just(ScalarType::Int), Just(ScalarType::String)];
            prop_oneof![
                2 => (0..2usize).prop_map(Act::Add),
                1 => Just(Act::Remove),
                2 => (0..2usize, ty()).prop_map(|(k, ty)| Act::Open(k, ty)),
                1 => (0..2usize).prop_map(Act::Close),
                2 => (0..2usize, ty()).prop_map(|(k, ty)| Act::Post(k, ty)),
                1 => (0..2usize).prop_map(Act::Subscribe),
                3 => Just(Act::Create),
                4 => (0..8usize).prop_map(Act::Attach),
                2 => (0..8usize).prop_map(Act::Put),
                1 => (0..8usize).prop_map(Act::Drop),
            ]
        }

        #[derive(Clone, Copy, PartialEq)]
        enum Stage {
            Created,
            /// Attached to a PV; `open` until that PV closes.
            Attached {
                pv: usize,
                open: bool,
            },
            Refused,
        }

        struct Channel {
            control: ChannelControl,
            closes: Closes,
            told: bool,
            stage: Stage,
            must_be_closed: bool,
            /// The type it read first.
            ty: Option<FieldDesc>,
        }

        impl Channel {
            fn attached(&self, k: usize) -> bool {
                matches!(self.stage, Stage::Attached { pv, .. } if pv == k)
            }
            fn open_on(&self, k: usize) -> bool {
                self.stage == Stage::Attached { pv: k, open: true }
            }
        }

        #[derive(Default)]
        struct Model {
            served: Option<usize>,
            value: [Option<ScalarValue>; 2],
            subscriptions: [Vec<(MonitorRing<MonitorUpdate>, Vec<ScalarValue>)>; 2],
            channels: Vec<Channel>,
            callbacks: Vec<(usize, &'static str)>,
        }

        impl Model {
            fn posted(&mut self, k: usize, value: &ScalarValue) {
                self.value[k] = Some(value.clone());
                for (_, want) in &mut self.subscriptions[k] {
                    want.push(value.clone());
                }
            }

            fn closed(&mut self, k: usize) {
                self.value[k] = None;
                for (mut ring, _) in self.subscriptions[k].drain(..) {
                    assert!(matches!(ring.try_recv(), Err(TryRecvError::Disconnected)));
                }
                for ch in self.channels.iter_mut().filter(|ch| ch.open_on(k)) {
                    ch.stage = Stage::Attached { pv: k, open: false };
                    ch.must_be_closed = true;
                }
            }
        }

        fn scalar(ty: ScalarType, n: i32) -> ScalarValue {
            match ty {
                ScalarType::Int => ScalarValue::Int(n),
                _ => ScalarValue::String(n.to_string().into()),
            }
        }

        fn scalar_of(v: &PvField) -> ScalarValue {
            match v {
                PvField::Structure(s) => match s.get_field("value") {
                    Some(PvField::Scalar(v)) => v.clone(),
                    other => panic!("no scalar value: {other:?}"),
                },
                other => panic!("not a structure: {other:?}"),
            }
        }

        type Callbacks = Arc<Mutex<Vec<(usize, &'static str)>>>;

        /// A mailbox that opens for its first channel, if it is not open, and
        /// closes after its last.
        fn on_demand(k: usize, callbacks: &Callbacks) -> SharedPV {
            let pv = SharedPV::build_mailbox();
            let log = callbacks.clone();
            pv.on_first_connect(move |p| {
                log.lock().push((k, "first"));
                let (desc, value) = nt_scalar(ScalarValue::Int(-1));
                let _ = p.open(desc, value);
            });
            let log = callbacks.clone();
            pv.on_last_disconnect(move |p| {
                log.lock().push((k, "last"));
                p.close();
            });
            pv
        }

        fn walk(acts: Vec<Act>) {
            let src = SharedSource::new();
            let ctx = channel_context();
            let callbacks = Callbacks::default();
            let pvs = [0, 1].map(|k| on_demand(k, &callbacks));
            let mut m = Model::default();
            for (n, act) in (1..).zip(acts) {
                match act {
                    Act::Add(k) => {
                        let added = src.try_add("dut", pvs[k].clone()).is_ok();
                        assert_eq!(added, m.served.is_none());
                        m.served.get_or_insert(k);
                    }
                    Act::Remove => {
                        assert_eq!(src.remove("dut").is_some(), m.served.is_some());
                        if let Some(k) = m.served.take() {
                            for ch in m.channels.iter_mut().filter(|ch| ch.attached(k)) {
                                ch.must_be_closed = true;
                            }
                        }
                    }
                    Act::Open(k, ty) => {
                        let (desc, value) = nt_scalar(scalar(ty, n));
                        assert_eq!(pvs[k].open(desc, value).is_ok(), m.value[k].is_none());
                        m.value[k].get_or_insert(scalar(ty, n));
                    }
                    Act::Close(k) => {
                        pvs[k].close();
                        m.closed(k);
                    }
                    Act::Post(k, ty) => {
                        let fits = m.value[k].as_ref().is_some_and(|v| v.scalar_type() == ty);
                        let posted = pvs[k].try_post_checked(nt_scalar(scalar(ty, n)).1);
                        assert_eq!(posted.is_ok(), fits);
                        if fits {
                            m.posted(k, &scalar(ty, n));
                        }
                    }
                    Act::Subscribe(k) => {
                        let seeded = pvs[k].subscribe_seeded(1000);
                        let seed = seeded.as_ref().map(|(seed, _)| scalar_of(&seed.value));
                        assert_eq!(seed, m.value[k]);
                        m.subscriptions[k].extend(seeded.map(|(_, ring)| (ring, vec![])));
                    }
                    Act::Create => {
                        if src.get("dut").is_some() {
                            let (control, closes) = channel(n as u32);
                            m.channels.push(Channel {
                                control,
                                closes,
                                told: false,
                                stage: Stage::Created,
                                must_be_closed: false,
                                ty: None,
                            });
                        }
                    }
                    Act::Attach(at) => {
                        let first = |k| !m.channels.iter().any(|ch| ch.open_on(k));
                        let first = m.served.filter(|k| first(*k));
                        let Some(ch) = m.channels.get_mut(at) else {
                            continue;
                        };
                        if ch.stage != Stage::Created {
                            continue;
                        }
                        src.notify_channel_open(b"dut", &ctx, &ch.control);
                        ch.must_be_closed = m.served.is_none();
                        ch.stage = match m.served {
                            Some(pv) => Stage::Attached { pv, open: true },
                            None => Stage::Refused,
                        };
                        if let Some(k) = first {
                            m.callbacks.push((k, "first"));
                            m.value[k].get_or_insert(ScalarValue::Int(-1));
                        }
                    }
                    Act::Put(at) => {
                        let Some(ch) = m.channels.get(at) else {
                            continue;
                        };
                        let (Some(desc), false) = (&ch.ty, ch.must_be_closed) else {
                            continue;
                        };
                        let k = m.served.expect("an open channel's name is served");
                        let ty = m.value[k].as_ref().expect("its PV is open").scalar_type();
                        let mut changed = crate::proto::BitSet::new();
                        changed.set(desc.bit_for_path("value").unwrap());
                        src.get("dut")
                            .unwrap()
                            .put_delta(desc, &changed, nt_scalar(scalar(ty, n)).1)
                            .expect("a PUT of the channel's type");
                        m.posted(k, &scalar(ty, n));
                    }
                    Act::Drop(at) => {
                        if at >= m.channels.len() {
                            continue;
                        }
                        let ch = m.channels.swap_remove(at);
                        if ch.stage != Stage::Created {
                            src.notify_channel_close(b"dut", &ctx, &ch.control);
                        }
                        if let Stage::Attached { pv: k, .. } = ch.stage
                            && !m.channels.iter().any(|ch| ch.attached(k))
                        {
                            m.callbacks.push((k, "last"));
                            m.closed(k);
                        }
                    }
                }
                check(&src, &pvs, &mut m);
                assert_eq!(*callbacks.lock(), m.callbacks);
            }
        }

        fn check(src: &SharedSource, pvs: &[SharedPV; 2], m: &mut Model) {
            for (k, pv) in pvs.iter().enumerate() {
                assert_eq!(pv.current().map(|v| scalar_of(&v)), m.value[k]);
                assert_eq!(pv.subscriber_count(), m.subscriptions[k].len());
                for (ring, want) in &mut m.subscriptions[k] {
                    for want in want.drain(..) {
                        assert_eq!(scalar_of(&ring.try_recv().unwrap().value), want);
                    }
                    assert!(matches!(ring.try_recv(), Err(TryRecvError::Empty)));
                }
            }
            for ch in &mut m.channels {
                ch.told |= ch.closes.try_recv().is_ok();
                assert_eq!(ch.told, ch.must_be_closed);
                assert_eq!(ch.control.is_closed(), ch.must_be_closed);
                if let (Stage::Attached { .. }, false) = (ch.stage, ch.must_be_closed) {
                    let now = src.get("dut").and_then(|pv| pv.introspection());
                    let now = now.expect("an open channel has a type");
                    assert_eq!(*ch.ty.get_or_insert_with(|| now.clone()), now);
                }
            }
        }

        proptest! {
            #![proptest_config(ProptestConfig::with_cases(512))]
            /// A channel not told to close reads and writes one type from its
            /// attach on.
            #[test]
            fn an_open_channel_keeps_one_type(acts in proptest::collection::vec(act(), 0..60)) {
                walk(acts);
            }
        }
    }
}
