use std::collections::{HashMap, VecDeque};
use std::net::SocketAddr;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex as StdMutex, MutexGuard};
use std::task::{Context, Poll, Waker};
use std::time::SystemTime;

use epics_base_rs::runtime::sync::mpsc;

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DbFieldType, EpicsValue, decode_dbr};

use super::callbacks::ChannelLane;
use super::in_order;
use super::state::ConnEventsView;
use super::types::{CircuitIo, Installation, Subid, TransportCommand};

/// The delivery queue of one [`super::MonitorHandle`], shared between its
/// producers through [`QueueTx`] (the circuit's read loop with each update,
/// the coordinator with each disconnect) and the handle through [`QueueRx`].
///
/// # State machine
///
/// One ordered queue, its coalescing mode and one cell, written only
/// through [`QueueTx`] and [`MonitorQueue::set_paused`] and read only by
/// [`QueueRx::recv`]:
///
/// - `items` — values and errors in arrival order. Each is boxed on its
///   own, so a subscription holds memory for what it has queued, not for
///   its capacity, and for one box more: the last one taken, which the
///   next arrival is written into.
/// - `merge` — off, or coalescing with the merge slot open or closed: on
///   from the arrival that finds `capacity` queued until the take that
///   empties `items`.
/// - `gated` — the single latest value that arrived during the current
///   pause; withheld until resume.
///
/// # Invariants (each maintained by construction)
///
/// - **I1 — the consumer is invisible to the wire.** No cell here, and no
///   queue depth, feeds CA flow control. `EVENTS_OFF` / `EVENTS_ON` are
///   decided in `transport::read_loop` from OS socket-buffer occupancy
///   alone (C `tcpiiu.cpp:548-567`), so neither a client-side pause nor a
///   consumer that stops polling can freeze sibling subscriptions.
/// - **I2 — arrival order, drained before queueing resumes.** The consumer
///   takes `items` front to back through [`QueueInner::pop`], and
///   [`QueueInner::push`] is their only writer. Outside coalescing an
///   arrival is appended. Each entry carries its [`super::Arrival`] among
///   every queue of its channel, a merged one the arrival merged into it.
///   While coalescing, the newest entry is the merge
///   slot: a value or an error takes its place, so the latest state wins
///   whichever kind it is; a disconnect, the client's or a server's, is
///   appended and closes the slot, and the arrival after it is appended
///   and opens the next one. A disconnect not yet taken stands for every
///   outage after it: a later one adds nothing but drops the slot queued
///   since. Entries queued before coalescing are never replaced, so past
///   them the queue holds at most a slot, a disconnect and the slot after
///   it: `capacity + 3` entries. This is the CA flow-control cycle: libca
///   asks for `EVENTS_OFF` once reads keep finding bytes pending
///   (`tcpiiu.cpp:548-556`, ten reads by `iocinf.h:62`); rsrv then
///   replaces each subscription's last queued event instead of queueing
///   another (`camessage.c:440-445`, `dbEvent.c:1161-1167`,
///   `dbEvent.c:806-827`), and decides value or error only as it sends it
///   (`camessage.c:534-561`); only a socket buffer with nothing pending
///   sends `EVENTS_ON` (`tcpiiu.cpp:558-567`, `camessage.c:430-435`,
///   `dbEvent.c:1177-1183`). Ending at empty rather than at room is what
///   bounds a value's wait to one drain: resumed at room, a queue under
///   steady overload stays full and every value waits behind `capacity`
///   others.
/// - **I3 — pause gating is structural, not conditional.** The sole
///   invariant `gated.is_some() ⟹ paused` holds by construction:
///   `gated` is written only while paused, and resume empties it by
///   pushing it as the value that arrives then. Consequently the consumer
///   needs NO pause check: `gated` is unreachable to it until resume. A
///   value queued before a pause stays deliverable throughout the pause,
///   and an error arriving during it is queued and delivered at once, and
///   drops the value the pause holds, which would be stale behind it.
///   The producer's drop empties it too, so nothing enters `items` after
///   `recv` has seen the end.
///
/// - **I4 — no update overtakes its channel's connects and disconnects.**
///   Each entry carries the generation of the channel's newest connect or
///   disconnect when it was read ([`ChannelLane::edge`]), and `recv` takes
///   it only once the channel's receivers were sent that edge. A value read
///   after a reconnect is not handed over while a receiver can still be
///   sent the outage before it; a rights change holds nothing. A callback
///   takes at once, since the events it would wait for queue behind it.
///   Entries keep their order, as merging replaces only the newest.
///
/// The queue, the cell, the pause flag and the reader's waker live under
/// one mutex, so every producer and consumer operation is atomic against
/// the others, and a reader parks in the same critical section that found
/// nothing to take.
pub(crate) struct MonitorQueue {
    inner: StdMutex<QueueInner>,
    channel: Arc<ChannelLane>,
}

/// A queued value or error, the channel's edge generation when it was
/// read, and its place among the channel's arrivals.
struct Queued {
    generation: u64,
    arrival: u64,
    msg: Box<CaResult<Snapshot>>,
}

struct QueueInner {
    items: VecDeque<Queued>,
    capacity: usize,
    merge: Merge,
    /// The box of the entry taken last, for the next arrival. Its value is
    /// never read.
    spare: Option<Box<CaResult<Snapshot>>>,
    /// INVARIANT: `Some` ⟹ `paused` and not `tx_gone`.
    gated: Option<(u64, Box<Snapshot>)>,
    paused: bool,
    /// The [`QueueTx`] was dropped: `recv` ends once `items` is drained.
    tx_gone: bool,
    /// The [`QueueRx`] was dropped.
    rx_gone: bool,
    reader: Reader,
    /// The reader may be waiting with the channel lane for the send of an
    /// edge ([`ChannelLane::wake_when_sent`]).
    on_lane: bool,
}

/// The consumer's side of the wait.
enum Reader {
    /// Not waiting; the waker it last parked on, kept for its next wait.
    Running(Option<Waker>),
    /// Waiting for what [`QueueInner::wake`] signals.
    Parked(Waker),
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Merge {
    Off,
    /// The newest entry arrived while coalescing and is not a disconnect,
    /// so replacing it never undoes a `Delivered` or drops a disconnect.
    Open,
    /// Coalescing, and the newest entry is a disconnect.
    Closed,
}

impl QueueInner {
    fn new(capacity: usize) -> Self {
        Self {
            items: VecDeque::new(),
            capacity,
            merge: Merge::Off,
            spare: None,
            gated: None,
            paused: false,
            tx_gone: false,
            rx_gone: false,
            reader: Reader::Running(None),
            on_lane: false,
        }
    }

    /// The parked reader's waker: an entry was queued, the pause ended or
    /// the producer went. The reader keeps its own for its next wait.
    fn wake(&mut self) -> Option<Waker> {
        match std::mem::replace(&mut self.reader, Reader::Running(None)) {
            Reader::Parked(waker) => {
                let wake = waker.clone();
                self.reader = Reader::Running(Some(waker));
                Some(wake)
            }
            running => {
                self.reader = running;
                None
            }
        }
    }

    /// The reader stopped waiting: no write wakes it. It keeps its waker
    /// for its next wait.
    fn unpark(&mut self) {
        if let Reader::Parked(waker) = std::mem::replace(&mut self.reader, Reader::Running(None)) {
            self.reader = Reader::Running(Some(waker));
        }
    }

    /// Park the reader on `waker`, cloning it only when it is not the one
    /// kept.
    fn park(&mut self, waker: &Waker) {
        let kept = match std::mem::replace(&mut self.reader, Reader::Running(None)) {
            Reader::Running(Some(kept)) | Reader::Parked(kept) if kept.will_wake(waker) => kept,
            _ => waker.clone(),
        };
        self.reader = Reader::Parked(kept);
    }

    /// The front entry once its channel's events were sent (I4); `None`
    /// once the [`QueueTx`] is gone and nothing is queued.
    fn take(&mut self, sent: u64) -> Poll<Option<(super::Arrival, CaResult<Snapshot>)>> {
        match self.pop(sent) {
            Some(item) => Poll::Ready(Some(item)),
            None if self.tx_gone && self.items.is_empty() => Poll::Ready(None),
            None => Poll::Pending,
        }
    }

    fn has_room(&self) -> bool {
        self.merge == Merge::Off && self.items.len() < self.capacity
    }

    /// A value or an error (I2). `Delivered` outside coalescing, `Slotted`
    /// while coalescing. A disconnect is never merged.
    fn push(
        &mut self,
        generation: u64,
        arrival: u64,
        entry: CaResult<Snapshot>,
    ) -> MonitorDeliveryOutcome {
        if matches!(entry, Err(CaError::Disconnected)) {
            return self.push_disconnect(generation, arrival);
        }
        if self.has_room() {
            self.append(generation, arrival, entry);
            return MonitorDeliveryOutcome::Delivered;
        }
        match self.items.back_mut() {
            Some(newest) if self.merge == Merge::Open => {
                newest.generation = generation;
                newest.arrival = arrival;
                *newest.msg = entry;
            }
            _ => self.append(generation, arrival, entry),
        }
        self.merge = Merge::Open;
        MonitorDeliveryOutcome::Slotted
    }

    /// Queue `msg` last, in the spare box if there is one.
    fn append(&mut self, generation: u64, arrival: u64, msg: CaResult<Snapshot>) {
        let msg = match self.spare.take() {
            Some(mut spare) => {
                *spare = msg;
                spare
            }
            None => Box::new(msg),
        };
        self.items.push_back(Queued {
            generation,
            arrival,
            msg,
        });
    }

    /// The disconnect error (I2), never replaced; one not yet taken stands
    /// for the outages after it.
    fn push_disconnect(&mut self, generation: u64, arrival: u64) -> MonitorDeliveryOutcome {
        if self.disconnect_at(0) {
            return MonitorDeliveryOutcome::Slotted;
        }
        if self.merge == Merge::Open && self.disconnect_at(1) {
            self.items.pop_back();
            self.merge = Merge::Closed;
            return MonitorDeliveryOutcome::Slotted;
        }
        let outcome = if self.has_room() {
            MonitorDeliveryOutcome::Delivered
        } else {
            self.merge = Merge::Closed;
            MonitorDeliveryOutcome::Slotted
        };
        self.append(generation, arrival, Err(CaError::Disconnected));
        outcome
    }

    /// Whether the entry `back` places behind the newest is a disconnect.
    fn disconnect_at(&self, back: usize) -> bool {
        let entry = self
            .items
            .len()
            .checked_sub(back + 1)
            .and_then(|i| self.items.get(i));
        matches!(entry.map(|e| &*e.msg), Some(Err(CaError::Disconnected)))
    }

    /// The SOLE taker from `items` (I2), of an entry whose edge was sent by
    /// `sent` (I4); the take that empties it ends coalescing.
    fn pop(&mut self, sent: u64) -> Option<(super::Arrival, CaResult<Snapshot>)> {
        if self.items.front()?.generation > sent {
            return None;
        }
        let Queued {
            arrival, mut msg, ..
        } = self.items.pop_front()?;
        if self.items.is_empty() {
            self.merge = Merge::Off;
        }
        let taken = std::mem::replace(&mut *msg, Err(CaError::Disconnected));
        self.spare = Some(msg);
        Some((super::Arrival(arrival), taken))
    }
}

impl MonitorQueue {
    /// A queue of `channel`'s updates, at most `capacity` before it
    /// coalesces, and its two ends.
    pub fn on(channel: &ConnEventsView, capacity: usize) -> (QueueTx, QueueRx) {
        let queue = Arc::new(Self {
            inner: StdMutex::new(QueueInner::new(capacity)),
            channel: channel.lane().clone(),
        });
        (QueueTx(queue.clone()), QueueRx(queue))
    }

    /// Test-only: [`Self::on`] a channel that never announces.
    #[cfg(test)]
    pub fn pair(capacity: usize) -> (QueueTx, QueueRx) {
        let channel =
            super::state::ConnEvents::new(1, 256, super::callbacks::CallbackLane::inline()).0;
        Self::on(&channel.view(), capacity)
    }

    fn lock(&self) -> MutexGuard<'_, QueueInner> {
        self.inner.lock().expect("MonitorQueue mutex poisoned")
    }

    /// Unlock, then wake the reader `g` woke: woken under the lock, a reader
    /// on another thread can run only to block on it.
    fn unlock_waking(mut g: MutexGuard<'_, QueueInner>) {
        let waker = g.wake();
        drop(g);
        if let Some(waker) = waker {
            waker.wake();
        }
    }

    /// The edge generation sent: every one in a callback (I4).
    fn sent(&self) -> u64 {
        if super::callbacks::in_callback() {
            u64::MAX
        } else {
            self.channel.sent_generation()
        }
    }

    /// Set/clear the pause flag. Returns the previous value.
    ///
    /// RESUME pushes any `gated` value as the value that arrives now and
    /// wakes the reader. This is the SOLE place `gated` is emptied but an
    /// error, so the invariant `gated.is_some() ⟹ paused` holds.
    /// Pause ENTRY needs no special handling — `gated` is already empty by
    /// the invariant.
    pub fn set_paused(&self, paused: bool) -> bool {
        let mut g = self.lock();
        let prev = g.paused;
        g.paused = paused;
        if prev && !paused {
            if let Some((generation, value)) = g.gated.take() {
                let arrival = self.channel.next_arrival();
                g.push(generation, arrival, Ok(*value));
            }
            Self::unlock_waking(g);
        }
        prev
    }

    pub fn is_paused(&self) -> bool {
        self.lock().paused
    }

    /// Test-only: what the reader would take next, without waiting.
    #[cfg(test)]
    pub(super) fn take_deliverable(&self) -> Option<CaResult<Snapshot>> {
        self.lock().pop(self.sent()).map(|(_, msg)| msg)
    }

    /// Test-only: [`Self::take_deliverable`], then the `gated` value,
    /// ignoring pause.
    #[cfg(test)]
    pub(super) fn take_raw(&self) -> Option<CaResult<Snapshot>> {
        if let Some(msg) = self.take_deliverable() {
            return Some(msg);
        }
        self.lock().gated.take().map(|(_, v)| Ok(*v))
    }
}

/// The producers' end of a [`MonitorQueue`]. Dropping it ends the handle's
/// `recv` once the queue is drained.
pub(crate) struct QueueTx(Arc<MonitorQueue>);

impl QueueTx {
    fn is_closed(&self) -> bool {
        self.0.lock().rx_gone
    }

    /// A value is queued in arrival order (I2), or held in `gated` while
    /// paused. Only a write outside coalescing is `Delivered`; the rest are
    /// `Slotted` and out of flow control (I1). The coalesce mirrors C
    /// `db_queue_event_log`'s replace-last (`dbEvent.c:812-827`), not
    /// `db_post_events`, which only gates on the mask and calls out.
    pub(super) fn value(&self, snapshot: Snapshot) -> MonitorDeliveryOutcome {
        let generation = self.0.channel.edge();
        let mut g = self.0.lock();
        if g.rx_gone {
            return MonitorDeliveryOutcome::ConsumerGone;
        }
        if g.paused {
            match &mut g.gated {
                Some((held, value)) => {
                    *held = generation;
                    **value = snapshot;
                }
                None => g.gated = Some((generation, Box::new(snapshot))),
            }
            return MonitorDeliveryOutcome::Slotted;
        }
        let arrival = self.0.channel.next_arrival();
        let outcome = g.push(generation, arrival, Ok(snapshot));
        MonitorQueue::unlock_waking(g);
        outcome
    }

    /// Errors bypass pause and are queued as values are (I2), a disconnect
    /// never merged. A value held by a pause is dropped: released at resume
    /// it would follow the error that arrived after it.
    pub(super) fn error(&self, err: CaError) -> MonitorDeliveryOutcome {
        let generation = self.0.channel.edge();
        let mut g = self.0.lock();
        if g.rx_gone {
            return MonitorDeliveryOutcome::ConsumerGone;
        }
        g.gated = None;
        let arrival = self.0.channel.next_arrival();
        let outcome = g.push(generation, arrival, Err(err));
        MonitorQueue::unlock_waking(g);
        outcome
    }

    /// Test-only: the shared queue, for the pause calls a test makes while
    /// the handle is borrowed by a parked `recv`.
    #[cfg(test)]
    pub(super) fn queue(&self) -> &MonitorQueue {
        &self.0
    }
}

impl Drop for QueueTx {
    /// A value the pause holds goes with the producer: resumed, it would
    /// follow the `None` that ends `recv`.
    fn drop(&mut self) {
        let mut g = self.0.lock();
        g.tx_gone = true;
        g.gated = None;
        MonitorQueue::unlock_waking(g);
    }
}

/// The handle's end of a [`MonitorQueue`]. Dropping it makes the
/// subscription [gone](Consumer::is_gone) and frees what it had queued.
pub(crate) struct QueueRx(Arc<MonitorQueue>);

impl QueueRx {
    /// Test-only: [`QueueInner::take`] without parking.
    #[cfg(test)]
    fn take(&self) -> Poll<Option<CaResult<Snapshot>>> {
        let sent = self.0.sent();
        self.0
            .lock()
            .take(sent)
            .map(|taken| taken.map(|(_, msg)| msg))
    }

    /// The next update, or the task parked in the same critical section
    /// that found none: woken by the next entry, the resume, the producer's
    /// drop, or the send of the connection events the front entry waits
    /// for (I4). A value written while paused wakes nobody.
    pub(super) fn poll_arrival(
        &self,
        cx: &mut Context<'_>,
    ) -> Poll<Option<(super::Arrival, CaResult<Snapshot>)>> {
        let sent = self.0.sent();
        let mut g = self.0.lock();
        let taken = g.take(sent);
        if taken.is_ready() {
            self.stopped(g);
            return taken;
        }
        g.park(cx.waker());
        let held = g.items.front().map(|entry| entry.generation);
        g.on_lane |= held.is_some();
        drop(g);
        if let Some(generation) = held
            && !self
                .0
                .channel
                .wake_when_sent(self.reader_id(), generation, cx.waker())
        {
            cx.waker().wake_by_ref();
        }
        Poll::Pending
    }

    /// [`Self::poll_arrival`] without the arrival.
    #[cfg(test)]
    pub(super) fn poll_recv(&self, cx: &mut Context<'_>) -> Poll<Option<CaResult<Snapshot>>> {
        self.poll_arrival(cx).map(|taken| taken.map(|(_, msg)| msg))
    }

    /// [`Self::poll_arrival`] until it is ready. Dropped while it waits, it
    /// stops waiting.
    pub(super) fn recv_arrival(&self) -> Recv<'_> {
        Recv {
            rx: self,
            waiting: false,
        }
    }

    /// [`Self::recv_arrival`] without the arrival.
    pub(super) async fn recv(&self) -> Option<CaResult<Snapshot>> {
        self.recv_arrival().await.map(|(_, msg)| msg)
    }

    /// The reader stopped waiting, `g` held: no write wakes it, and the lane
    /// forgets it.
    fn stopped(&self, mut g: MutexGuard<'_, QueueInner>) {
        g.unpark();
        let on_lane = std::mem::take(&mut g.on_lane);
        drop(g);
        if on_lane {
            self.0.channel.forget_reader(self.reader_id());
        }
    }

    fn reader_id(&self) -> usize {
        Arc::as_ptr(&self.0) as usize
    }
}

/// [`QueueRx::recv_arrival`]'s future.
pub(super) struct Recv<'a> {
    rx: &'a QueueRx,
    /// Its last poll parked the reader.
    waiting: bool,
}

impl std::future::Future for Recv<'_> {
    type Output = Option<(super::Arrival, CaResult<Snapshot>)>;

    fn poll(mut self: std::pin::Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        let polled = self.rx.poll_arrival(cx);
        self.waiting = polled.is_pending();
        polled
    }
}

impl Drop for Recv<'_> {
    fn drop(&mut self) {
        if self.waiting {
            self.rx.stopped(self.rx.0.lock());
        }
    }
}

impl std::ops::Deref for QueueRx {
    type Target = MonitorQueue;
    fn deref(&self) -> &MonitorQueue {
        &self.0
    }
}

impl Drop for QueueRx {
    fn drop(&mut self) {
        let mut g = self.0.lock();
        g.rx_gone = true;
        g.items.clear();
        g.spare = None;
        g.merge = Merge::Off;
        g.gated = None;
        g.reader = Reader::Running(None);
        drop(g);
        self.0.channel.forget_reader(self.reader_id());
    }
}

/// What a delivery to a subscription did: in `transport::deliver_update`,
/// what counts a coalesced update and reports a consumer gone.
///
/// None of these feed CA flow control (invariant I1) — that is decided
/// from socket occupancy in `transport::read_loop`, never from how far
/// behind the application is.
pub(crate) enum MonitorDeliveryOutcome {
    /// Queued outside coalescing, in a [`MonitorQueue`] or among a
    /// callback's channel's deliveries.
    Delivered,
    /// Queued while the queue coalesces, or held in a [`MonitorQueue`]'s
    /// during-pause `gated` cell. Diagnostic only.
    Slotted,
    /// Nobody will read this subscription again: the application dropped
    /// its handle, a cancelled subscribe never built one, or its callback
    /// panicked. Not a lost update; the coordinator cancels the subscription.
    ConsumerGone,
    /// Not for the application: a value inside the client-side deadband, or
    /// a server's `ECA_DISCONN` (no action).
    Filtered,
    /// Subscription not found.
    NotFound,
}

/// Where a subscription's updates go.
pub(crate) enum Consumer {
    /// A [`super::MonitorHandle`]: its [`MonitorQueue`].
    Handle(QueueTx),
    /// A [`super::CallbackMonitor`]: its callback, among its channel's
    /// deliveries on the client's lane.
    Callback(CallbackSub),
    /// A sink its deliverer calls itself
    /// ([`super::CaChannel::subscribe_direct`]), and whether its handle
    /// dropped.
    Direct(DirectSink, Arc<AtomicBool>),
    /// An [`in_order::Subscription`]'s sink, told of its channel among its
    /// updates.
    InOrder(in_order::Key),
}

pub(crate) type DirectSink = Box<dyn FnMut(CaResult<Snapshot>) + Send>;

/// A subscription callback's place in its [`ChannelLane`], given up when
/// the subscription's record goes.
pub(crate) struct CallbackSub {
    channel: Arc<ChannelLane>,
    key: u64,
    gone: Arc<AtomicBool>,
}

impl Drop for CallbackSub {
    fn drop(&mut self) {
        self.channel.remove_sub(self.key);
    }
}

impl Consumer {
    /// A callback's consumer on `channel`, its updates coalescing past
    /// `capacity`.
    pub(crate) fn callback(
        callback: Box<dyn FnMut(CaResult<Snapshot>) + Send>,
        gone: Arc<AtomicBool>,
        channel: &ConnEventsView,
        capacity: usize,
    ) -> Self {
        let channel = channel.lane().clone();
        let key = channel.add_sub(callback, gone.clone(), capacity);
        Consumer::Callback(CallbackSub { channel, key, gone })
    }

    pub(crate) fn is_gone(&self) -> bool {
        match self {
            Consumer::Handle(queue) => queue.is_closed(),
            Consumer::Callback(sub) => sub.gone.load(Ordering::Acquire),
            Consumer::Direct(_, gone) => gone.load(Ordering::Acquire),
            Consumer::InOrder(key) => key.is_gone(),
        }
    }

    fn value(&mut self, snapshot: Snapshot) -> MonitorDeliveryOutcome {
        match self {
            Consumer::Handle(queue) => queue.value(snapshot),
            Consumer::Callback(sub) => sub.channel.update(sub.key, Ok(snapshot)),
            Consumer::Direct(sink, _) => {
                sink(Ok(snapshot));
                MonitorDeliveryOutcome::Delivered
            }
            Consumer::InOrder(key) => key.tell(in_order::Event::Value(Box::new(snapshot))),
        }
    }

    fn error(&mut self, err: CaError) -> MonitorDeliveryOutcome {
        match self {
            Consumer::Handle(queue) => queue.error(err),
            Consumer::Callback(sub) => sub.channel.update(sub.key, Err(err)),
            Consumer::Direct(sink, _) => {
                sink(Err(err));
                MonitorDeliveryOutcome::Delivered
            }
            Consumer::InOrder(key) => key.tell(in_order::Event::Error(err)),
        }
    }
}

/// The delivering half of a subscription: its consumer and its deadband.
/// Shared by its record and the circuit its EVENT_ADD went out on, whose
/// read loop delivers to it in the order the circuit carries the updates
/// while the coordinator delivers its disconnects; the lock orders the two.
/// Closed when its record goes, so nothing reaches the consumer after.
pub(crate) struct SubscriptionSink(parking_lot::Mutex<Option<Delivering>>);

struct Delivering {
    consumer: Consumer,
    /// Client-side deadband: suppress callback if |new - old| < deadband.
    deadband: f64,
    /// The scalar of the last update the consumer was given, `None` when
    /// that was an error, a disconnect or no scalar: the value the deadband
    /// compares with is the one the consumer still holds.
    last_value: Option<f64>,
    /// Diagnostic counter — number of overflow-coalesce events for
    /// this subscription. Mirrors `dbEvent.c::pevent->nreplace`.
    nreplace: u64,
}

impl Delivering {
    fn value(&mut self, snapshot: Snapshot) -> MonitorDeliveryOutcome {
        if self.deadband > 0.0 {
            let new = snapshot.value.to_f64();
            if let (Some(new), Some(old)) = (new, self.last_value)
                && (new - old).abs() < self.deadband
            {
                return MonitorDeliveryOutcome::Filtered;
            }
            self.last_value = new;
        }
        let outcome = self.consumer.value(snapshot);
        if let MonitorDeliveryOutcome::Slotted = outcome {
            self.nreplace = self.nreplace.saturating_add(1);
        }
        outcome
    }

    fn error(&mut self, err: CaError) -> MonitorDeliveryOutcome {
        self.last_value = None;
        self.consumer.error(err)
    }
}

/// An `EVENT_ADD` payload (or a recovery re-read's) as its subscription
/// takes it.
fn decode_update(data_type: u16, count: u32, data: &[u8]) -> CaResult<Snapshot> {
    if data_type <= 6 {
        // Same wire carrier as the read path: an EVENT_ADD payload is
        // `dbr_char_t` for the CHAR row, so a monitored CHAR waveform
        // delivers unsigned bytes.
        let dbr_type = DbFieldType::from_u16(data_type).map(DbFieldType::wire_carrier)?;
        let value = EpicsValue::from_bytes_array(dbr_type, data, count as usize)?;
        Ok(Snapshot::new(value, 0, 0, SystemTime::now()))
    } else {
        decode_dbr(data_type, data, count as usize)
    }
}

impl SubscriptionSink {
    fn new(consumer: Consumer, deadband: f64) -> Arc<Self> {
        Arc::new(Self(parking_lot::Mutex::new(Some(Delivering {
            consumer,
            deadband,
            last_value: None,
            nreplace: 0,
        }))))
    }

    fn deliver(
        &self,
        deliver: impl FnOnce(&mut Delivering) -> MonitorDeliveryOutcome,
    ) -> MonitorDeliveryOutcome {
        let mut state = self.0.lock();
        let Some(delivering) = state.as_mut() else {
            return MonitorDeliveryOutcome::NotFound;
        };
        // Checked before routing: a pause-held value goes to the slot
        // without touching the channel and would never see it closed.
        if delivering.consumer.is_gone() {
            return MonitorDeliveryOutcome::ConsumerGone;
        }
        deliver(delivering)
    }

    pub(crate) fn data(&self, data_type: u16, count: u32, data: &[u8]) -> MonitorDeliveryOutcome {
        let update = decode_update(data_type, count, data);
        self.deliver(|delivering| match update {
            Ok(snapshot) => delivering.value(snapshot),
            Err(e) => delivering.error(e),
        })
    }

    /// A server's status for this subscription, which stays installed. Its
    /// `ECA_DISCONN` goes no further, as in C `oldSubscription::exception`
    /// (`oldSubscription.cpp:80`): only the circuit's end or silence is a
    /// disconnect ([`Self::disconnected`]).
    pub(crate) fn status(&self, eca_status: u32) -> MonitorDeliveryOutcome {
        self.deliver(|delivering| match eca_status {
            crate::protocol::ECA_DISCONN => MonitorDeliveryOutcome::Filtered,
            _ => delivering.error(CaError::ServerError(eca_status)),
        })
    }

    /// The disconnect as the end of this IO, ahead of the channel's own. An
    /// in-order key is told of the channel alone ([`Self::channel_is`]).
    pub(super) fn disconnected(&self) {
        self.deliver(|delivering| match delivering.consumer {
            Consumer::InOrder(_) => MonitorDeliveryOutcome::Filtered,
            _ => delivering.error(CaError::Disconnected),
        });
    }

    /// `with` an in-order key that is not gone, and its deadband's value.
    fn in_order<R>(
        &self,
        with: impl FnOnce(&mut in_order::Key, &mut Option<f64>) -> R,
    ) -> Option<R> {
        match self.0.lock().as_mut()? {
            Delivering {
                consumer: Consumer::InOrder(key),
                last_value,
                ..
            } if !key.is_gone() => Some(with(key, last_value)),
            _ => None,
        }
    }

    pub(super) fn is_in_order(&self) -> bool {
        matches!(
            self.0.lock().as_ref(),
            Some(Delivering {
                consumer: Consumer::InOrder(_),
                ..
            })
        )
    }

    /// Tell an in-order key whether its channel is connected, and as what.
    pub(super) fn channel_is(&self, connected: Option<in_order::Connection>) {
        self.in_order(|key, last_value| {
            *last_value = None;
            key.channel_is(connected);
        });
    }

    fn rights_are(&self, rights: super::AccessRights) {
        self.in_order(|key, _| key.rights_are(rights));
    }

    /// Tell an in-order key that its monitor was not asked for.
    fn not_asked(&self, why: CaError) {
        self.in_order(|key, _| key.tell(in_order::Event::Error(why)));
    }

    /// What an [`SubscribeType::OnConnect`] key asks for on this connection.
    fn choose(&self, native: DbFieldType, count: u32) -> Option<SubscribeRequest> {
        let (dbr_type, req_count) = self.in_order(|key, _| key.choose(native, count))??;
        Some(SubscribeRequest {
            data_type: dbr_type.code(),
            count: req_count.resolve(count),
        })
    }

    pub(super) fn is_gone(&self) -> bool {
        self.0
            .lock()
            .as_ref()
            .is_none_or(|delivering| delivering.consumer.is_gone())
    }

    #[cfg(test)]
    pub(crate) fn nreplace(&self) -> u64 {
        self.0
            .lock()
            .as_ref()
            .map_or(0, |delivering| delivering.nreplace)
    }
}

/// A record's [`SubscriptionSink`], closed when the record goes.
pub(crate) struct OwnedSink(Arc<SubscriptionSink>);

impl OwnedSink {
    pub(crate) fn new(consumer: Consumer, deadband: f64) -> Self {
        Self(SubscriptionSink::new(consumer, deadband))
    }

    /// Take updates off `circuit` as subscription `subid`'s.
    pub(crate) fn install_on(
        &self,
        circuit: &Arc<CircuitIo>,
        subid: &Subid,
    ) -> Option<Installation> {
        circuit.install_subscription(subid.get(), &self.0)
    }
}

impl std::ops::Deref for OwnedSink {
    type Target = SubscriptionSink;
    fn deref(&self) -> &SubscriptionSink {
        &self.0
    }
}

impl Drop for OwnedSink {
    fn drop(&mut self) {
        let closed = self.0.0.lock().take();
        if let Some(Delivering {
            consumer: Consumer::InOrder(mut key),
            ..
        }) = closed
        {
            key.end();
        }
    }
}

/// Test-only: a subscription installed on a circuit, what its read loop
/// delivers to it taken from `rx`.
#[cfg(test)]
pub(crate) struct InstalledForTest {
    pub(crate) rx: QueueRx,
    _installed: Option<Installation>,
    _sink: OwnedSink,
}

#[cfg(test)]
pub(crate) fn install_for_test(circuit: &Arc<CircuitIo>, subid: u32) -> InstalledForTest {
    let (tx, rx) = MonitorQueue::pair(64);
    let sink = OwnedSink::new(Consumer::Handle(tx), 0.0);
    let installed = circuit.install_subscription(subid, &sink.0);
    InstalledForTest {
        rx,
        _installed: installed,
        _sink: sink,
    }
}

/// Who asks for a subscription, and so what becomes of a request its circuit
/// cannot carry.
#[derive(Clone, Copy)]
pub(crate) enum Asker {
    /// Told at once, and not subscribed (`ca_create_subscription`'s
    /// ECA_TOLARGE).
    Caller,
    /// A record link: subscribed all the same, and asked again at each connect
    /// by [`SubscriptionRecord::ask`], since the link asks once for its life.
    Link {
        /// A CP or CPP link's: its events process the record that holds it.
        processes_record: bool,
    },
}

/// A subscription as its caller asked for it, before the coordinator keeps
/// it as a [`SubscriptionRecord`].
pub(crate) struct NewSubscription {
    pub subid: Subid,
    pub cid: u32,
    /// Without the pair [`Asked::kind`] chose: a channel that has left its
    /// server since chooses again.
    pub kind: SubscribeType,
    pub mask: u16,
    pub sink: OwnedSink,
    pub processes_record: bool,
    /// `None` leaves the asking, and all that is told of the channel, to the
    /// coordinator.
    pub begun: Option<Beginning>,
}

/// The EVENT_ADD a caller queued on its channel's circuit.
pub(crate) struct Asked {
    pub kind: SubscribeType,
    pub installed: Installation,
}

/// A client's subscriptions its coordinator does not keep yet, by channel. A
/// channel lost meanwhile tells them and takes them off its circuit, ahead of
/// its own event, as it does the kept ones.
///
/// A caller enters its subscription before it reads the channel's snapshot,
/// and the coordinator retires the snapshot before it comes here: what was
/// asked of an installation hears of its end.
#[derive(Clone)]
pub(crate) struct Begun(Arc<dyn BegunTable>);

type BegunByCid = HashMap<u32, Vec<BegunSubscription>>;

/// `dyn`, as every channel and every request to the coordinator holds this
/// table and it holds circuits: the proof that a client is `Send` would take
/// 11 steps more of its holder's recursion limit.
trait BegunTable: Send + Sync {
    fn lock(&self) -> parking_lot::MutexGuard<'_, BegunByCid>;
}

impl BegunTable for parking_lot::Mutex<BegunByCid> {
    fn lock(&self) -> parking_lot::MutexGuard<'_, BegunByCid> {
        parking_lot::Mutex::lock(self)
    }
}

impl Default for Begun {
    fn default() -> Self {
        Self(Arc::new(parking_lot::Mutex::new(BegunByCid::new())))
    }
}

pub(crate) struct BegunSubscription {
    subid: u32,
    sink: Arc<SubscriptionSink>,
    /// A disconnect of its channel has been told to it.
    pub told: bool,
    /// The channel has left a circuit since: a snapshot read before is stale.
    left: bool,
    /// While the channel stays where it was asked.
    pub asked: Option<Asked>,
}

impl Begun {
    pub(crate) fn add(&self, cid: u32, subid: &Subid, sink: &OwnedSink) -> Beginning {
        let subid = subid.get();
        self.0
            .lock()
            .entry(cid)
            .or_default()
            .push(BegunSubscription {
                subid,
                sink: sink.0.clone(),
                told: false,
                left: false,
                asked: None,
            });
        Beginning {
            of: self.clone(),
            cid,
            subid,
        }
    }

    #[cfg(test)]
    pub(crate) fn len(&self) -> usize {
        self.0.lock().values().map(Vec::len).sum()
    }

    /// `each` of the channel's, under the lock: what it returns is used or
    /// dropped after.
    fn of<T>(&self, cid: u32, each: impl FnMut(&mut BegunSubscription) -> T) -> Vec<T> {
        match self.0.lock().get_mut(&cid) {
            Some(begun) => begun.iter_mut().map(each).collect(),
            None => Vec::new(),
        }
    }

    /// The sinks of the channel's, each marked as told of its loss.
    fn lost(&self, cid: u32) -> Vec<Arc<SubscriptionSink>> {
        self.of(cid, |sub| {
            sub.told = true;
            sub.sink.clone()
        })
    }

    fn leave_circuit(&self, cid: u32) {
        drop(self.of(cid, |sub| {
            sub.left = true;
            sub.asked.take()
        }));
    }
}

/// A subscription's place in [`Begun`], given up when dropped.
pub(crate) struct Beginning {
    of: Begun,
    cid: u32,
    subid: u32,
}

impl Beginning {
    /// Keep what its caller is about to ask. `false` when the channel has
    /// left that circuit.
    pub(crate) fn asks(&self, asked: Asked) -> bool {
        let mut all = self.of.0.lock();
        let entry = all
            .get_mut(&self.cid)
            .and_then(|begun| begun.iter_mut().find(|sub| sub.subid == self.subid));
        match entry {
            Some(sub) if !sub.left => {
                sub.asked = Some(asked);
                true
            }
            _ => false,
        }
    }

    /// Its entry, for the coordinator to keep.
    pub(crate) fn take(&self) -> Option<BegunSubscription> {
        let mut all = self.of.0.lock();
        let begun = all.get_mut(&self.cid)?;
        let at = begun.iter().position(|sub| sub.subid == self.subid)?;
        let entry = begun.remove(at);
        if begun.is_empty() {
            all.remove(&self.cid);
        }
        Some(entry)
    }
}

impl Drop for Beginning {
    fn drop(&mut self) {
        drop(self.take());
    }
}

/// A channel installed in its server, as its subscriptions are asked for.
pub(crate) struct AskOn<'a> {
    pub sid: u32,
    pub native_type: DbFieldType,
    pub element_count: u32,
    /// See [`SubscriptionRegistry::restore_for_channel`].
    pub native_changed: bool,
    pub server_addr: SocketAddr,
    pub circuit: &'a Arc<CircuitIo>,
    /// The channel's link set still waits: what processes a record stays
    /// unsent until [`SubscriptionRegistry::ask_held`].
    pub held: bool,
}

pub(crate) struct SubscriptionRecord {
    pub subid: Subid,
    pub cid: u32,
    /// How the DBR type and count are chosen, and the pair chosen so far.
    pub kind: SubscribeType,
    pub mask: u16,
    pub server_addr: SocketAddr,
    /// the CA priority of the channel this subscription rides.
    /// Fixed at channel creation and preserved across reconnects (only
    /// `server_addr` can change).
    pub priority: u8,
    pub sink: OwnedSink,
    /// Where its updates are read: the circuit its EVENT_ADD went out on,
    /// until the channel leaves that circuit.
    pub installed: Option<Installation>,
    /// A CP or CPP link's: its events process the record that holds the link.
    pub processes_record: bool,
    /// The channel's next connect asks for it.
    pub needs_restore: bool,
    /// Its link set holds back what this connect would have asked.
    pub held: bool,
}

impl SubscriptionRecord {
    /// Take updates off `circuit`, ahead of the EVENT_ADD that asks for
    /// them, and off no other.
    pub(crate) fn install_on(&mut self, circuit: &Arc<CircuitIo>) {
        self.installed = None;
        self.installed = self.sink.install_on(circuit, &self.subid);
    }

    /// Send its EVENT_ADD, unless its link set holds it. Returns whether the
    /// subscription lives on this connect.
    fn ask(
        &mut self,
        on: &AskOn<'_>,
        transport_tx: &mpsc::UnboundedSender<TransportCommand>,
    ) -> bool {
        self.server_addr = on.server_addr;
        // A redefined record re-derives a derived pair, the `-#`
        // cap re-clamped to the new native count; without a native
        // type change it stays locked to its first-connect value.
        let Some(request) = self.kind.connect(
            &self.sink,
            on.native_type,
            on.element_count,
            on.native_changed,
        ) else {
            return false;
        };
        self.held = on.held && self.processes_record;
        if self.held {
            return true;
        }
        self.needs_restore = false;
        let (data_type, count) = match request.wire(on.element_count, on.circuit.server_minor()) {
            Ok(wire) => wire,
            Err(e) => {
                // C `nciu::resubscribe` (`nciu.cpp:535-541`) catches
                // the throw, logs "CAC: failed to send subscription
                // request during channel connect", and leaves the
                // subscription uninstalled — the channel still
                // connects.
                tracing::error!(
                    subid = self.subid.get(),
                    error = %e,
                    "failed to send subscription request during channel connect"
                );
                self.needs_restore = true;
                self.sink.not_asked(e);
                return false;
            }
        };
        self.install_on(on.circuit);
        let _ = transport_tx.send(TransportCommand::Subscribe {
            sid: on.sid,
            data_type,
            count,
            subid: self.subid.get(),
            mask: self.mask,
            server_addr: on.server_addr,
            priority: self.priority,
            circuit: on.circuit.clone(),
        });
        true
    }
}

pub(crate) struct SubscriptionRegistry {
    subscriptions: HashMap<u32, SubscriptionRecord>,
    /// Each channel's subids in creation order. Written only by
    /// [`Self::add`] and [`Self::remove`], so it lists exactly the records
    /// in `subscriptions` whose `cid` is the key.
    by_cid: HashMap<u32, Vec<u32>>,
    begun: Begun,
}

/// Resolve a subscription's wire element count from the caller's requested
/// cap and the channel's native element count. Single owner of the
/// `reqElems → wire count` rule for monitors.
///
/// "No cap" (`None`, or an explicit `0` — C treats `reqElems == 0` the
/// same) resolves to wire `count = 0`, the CA *autosize* request, NOT the
/// native capacity. With a zero count the server reports the record's
/// CURRENT element count in every event's response header and sends only
/// that many elements: `rsrv/camessage.c:504-509` reads `m_count == 0` as
/// "all available", then `:537-538` fetches the actual `item_count` and
/// `:563-568` rewrites the response header count to it (non-autosize pads
/// the tail instead). This is exactly what the standard CA tools request
/// with no `-#`: `camonitor.c:39,168-169` and `caget.c:200` default
/// `reqElems` to `0` and pass it straight to `ca_create_subscription` /
/// `ca_array_get_callback`, and ca-gateway subscribes with count `0`
/// (`gatePv.cc:765-774`). Requesting the native capacity instead makes a
/// dynamic waveform (`NORD < NELM`) deliver a max-capacity array with a
/// padded/stale tail.
///
/// A positive cap (`camonitor -#N`) is clamped to the native element count
/// (C `camonitor.c:169` `reqElems = reqElems > nElems ? nElems : reqElems`)
/// and sent as a concrete non-zero count, so an over-large `-#` requests the
/// native count rather than triggering autosize. Run on the first connect and
/// on one that finds another native type, as C `camonitor`'s connect handler
/// does (`camonitor.c:141-180`).
pub(crate) fn resolve_subscription_count(req_count: Option<u32>, element_count: u32) -> u32 {
    match req_count {
        Some(n) if n > 0 => n.min(element_count),
        _ => 0,
    }
}

/// The type and count `ca_create_subscription` is given (C `netSubscription`
/// `type` and `count`). The count is the caller's cap, never a wire count:
/// each request resolves its own through [`Self::wire`] or
/// [`Self::wire_cancel`], as C's do through `netSubscription::getCount`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct SubscribeRequest {
    data_type: u16,
    count: u32,
}

impl SubscribeRequest {
    /// Type and count of a request for this subscription's value: its
    /// EVENT_ADD and its post-recovery READ_NOTIFY alike
    /// (`tcpiiu.cpp:1572,1622`).
    pub(crate) fn wire(self, element_count: u32, peer_minor: u16) -> CaResult<(u16, u32)> {
        let count = crate::protocol::subscription_wire_count(
            self.count,
            element_count,
            self.data_type,
            peer_minor,
        )?;
        Ok((self.data_type, count))
    }

    /// Type and count of its EVENT_CANCEL (`tcpiiu.cpp:1659`).
    pub(crate) fn wire_cancel(self, element_count: u32, peer_minor: u16) -> (u16, u32) {
        let count =
            crate::protocol::subscription_cancel_wire_count(self.count, element_count, peer_minor);
        (self.data_type, count)
    }
}

/// How a subscription chooses its DBR type and element count, kept on its
/// record across reconnects.
#[derive(Debug, Clone, Copy)]
pub(crate) enum SubscribeType {
    /// Derived from the channel's native type through
    /// [`super::subscription_readback_dbr`], for the `req_count` cap through
    /// [`resolve_subscription_count`]. `chosen` is the pair from the first
    /// connect, kept until a reconnect reports another native type.
    Derived {
        enum_readback: super::EnumReadback,
        float_as_string: bool,
        req_count: Option<u32>,
        chosen: Option<SubscribeRequest>,
    },
    /// The caller's `ca_create_subscription(type, count, ...)`, kept across
    /// reconnects as libca's `netSubscription` keeps it.
    Fixed {
        dbr_type: super::DbrType,
        count: u32,
    },
    /// An in-order key's answer at each connect
    /// ([`in_order::Form::OnConnect`]); `chosen` is the last one.
    OnConnect { chosen: Option<SubscribeRequest> },
    /// No monitor: an in-order key told of its channel alone.
    NoValues,
}

impl SubscribeType {
    /// A subscription derived from the native type, none chosen yet.
    pub(crate) fn derived(
        enum_readback: super::EnumReadback,
        float_as_string: bool,
        req_count: Option<u32>,
    ) -> Self {
        Self::Derived {
            enum_readback,
            float_as_string,
            req_count,
            chosen: None,
        }
    }

    /// `None` without a monitor and while the pair waits for a connect.
    pub(crate) fn request(&self) -> Option<SubscribeRequest> {
        match *self {
            Self::Derived { chosen, .. } | Self::OnConnect { chosen } => chosen,
            Self::NoValues => None,
            Self::Fixed { dbr_type, count } => Some(SubscribeRequest {
                data_type: dbr_type.code(),
                count,
            }),
        }
    }

    /// The request on a connect to a channel of `native_type` and
    /// `element_count`. A derived pair is chosen on the first connect and
    /// again when `native_changed`. `None` when `sink` wants no monitor.
    pub(crate) fn connect(
        &mut self,
        sink: &SubscriptionSink,
        native_type: DbFieldType,
        element_count: u32,
        native_changed: bool,
    ) -> Option<SubscribeRequest> {
        match self {
            Self::Derived {
                enum_readback,
                float_as_string,
                req_count,
                chosen,
            } => {
                if native_changed {
                    *chosen = None;
                }
                Some(*chosen.get_or_insert_with(|| SubscribeRequest {
                    data_type: super::subscription_readback_dbr(
                        native_type,
                        *enum_readback,
                        *float_as_string,
                    ),
                    count: resolve_subscription_count(*req_count, element_count),
                }))
            }
            Self::Fixed { .. } | Self::NoValues => self.request(),
            Self::OnConnect { chosen } => {
                *chosen = sink.choose(native_type, element_count);
                *chosen
            }
        }
    }
}

impl SubscriptionRegistry {
    pub fn new(begun: Begun) -> Self {
        Self {
            subscriptions: HashMap::new(),
            by_cid: HashMap::new(),
            begun,
        }
    }

    pub fn add(&mut self, rec: SubscriptionRecord) {
        let (subid, cid) = (rec.subid.get(), rec.cid);
        if let Some(old) = self.subscriptions.insert(subid, rec) {
            self.unindex(old.cid, subid);
        }
        self.by_cid.entry(cid).or_default().push(subid);
    }

    pub fn remove(&mut self, subid: u32) -> Option<SubscriptionRecord> {
        let rec = self.subscriptions.remove(&subid)?;
        self.unindex(rec.cid, subid);
        Some(rec)
    }

    fn unindex(&mut self, cid: u32, subid: u32) {
        if let Some(subids) = self.by_cid.get_mut(&cid) {
            subids.retain(|&s| s != subid);
            if subids.is_empty() {
                self.by_cid.remove(&cid);
            }
        }
    }

    #[cfg(test)]
    pub fn on_monitor_error(&mut self, subid: u32, eca_status: u32) -> MonitorDeliveryOutcome {
        self.subscriptions
            .get(&subid)
            .map_or(MonitorDeliveryOutcome::NotFound, |rec| {
                rec.sink.status(eca_status)
            })
    }

    #[cfg(test)]
    pub fn on_monitor_data(
        &mut self,
        subid: u32,
        data_type: u16,
        count: u32,
        data: &[u8],
    ) -> MonitorDeliveryOutcome {
        self.subscriptions
            .get(&subid)
            .map_or(MonitorDeliveryOutcome::NotFound, |rec| {
                rec.sink.data(data_type, count, data)
            })
    }

    /// Mark all subscriptions for a given server's channels as needing restore.
    /// Returns the cids that were affected.
    ///
    /// also deliver one `Err(CaError::Disconnected)`
    /// per affected subscription's callback channel — libca
    /// `cac::disconnectAllIO()` (`modules/ca/src/client/cac.cpp:676-696`)
    /// iterates every in-flight IO on the channel (including
    /// subscriptions) and fires `pNetIO->exception(... ECA_DISCONN ...)`.
    /// Pre-fix Rust silently flipped `needs_restore = true` and waited
    /// for reconnect, so a libca-style `MonitorHandle::recv()` saw
    /// nothing when the circuit died.
    pub fn mark_disconnected(&mut self, cids: &[u32]) {
        // Settled before anyone is told: a consumer may subscribe again in
        // its answer, and that one is not told of this loss.
        let begun: Vec<_> = cids.iter().flat_map(|cid| self.begun.lost(*cid)).collect();
        for cid in cids {
            for subid in self.by_cid.get(cid).into_iter().flatten() {
                if let Some(rec) = self.subscriptions.get_mut(subid) {
                    rec.needs_restore = true;
                    rec.sink.disconnected();
                }
            }
        }
        for sink in begun {
            sink.disconnected();
        }
    }

    /// Tell the in-order keys of `ch` what it is now.
    pub fn channel_is(&self, ch: &super::state::ChannelInner) {
        for rec in self.of(ch.cid) {
            rec.sink.channel_is(ch.connection());
        }
    }

    /// Tell them that its rights changed.
    pub fn rights_are(&self, cid: u32, rights: super::AccessRights) {
        for rec in self.of(cid) {
            rec.sink.rights_are(rights);
        }
    }

    fn of(&self, cid: u32) -> impl Iterator<Item = &SubscriptionRecord> {
        (self.by_cid.get(&cid).into_iter().flatten())
            .filter_map(|subid| self.subscriptions.get(subid))
    }

    /// The channels `cids` left the circuits they were on: no update read
    /// there reaches their subscriptions again.
    pub fn leave_circuit(&mut self, cids: &[u32]) {
        for cid in cids {
            for subid in self.by_cid.get(cid).into_iter().flatten() {
                if let Some(rec) = self.subscriptions.get_mut(subid) {
                    rec.installed = None;
                }
            }
            self.begun.leave_circuit(*cid);
        }
    }

    /// Generate restore commands for subscriptions tied to the given cid,
    /// using the new sid.
    /// Restore subscriptions after reconnect. Returns (restored, failed) counts.
    ///
    /// `native_changed` is `true` when this (re)connection reports a
    /// native DBR type different from the one observed before (the IOC
    /// redefined the record, or the channel reconnected to a different
    /// IOC). When set, a derived pair is chosen again from the fresh
    /// `native_type`; a fixed one is kept.
    #[allow(clippy::too_many_arguments)]
    pub fn restore_for_channel(
        &mut self,
        cid: u32,
        new_sid: u32,
        native_type: DbFieldType,
        element_count: u32,
        native_changed: bool,
        server_addr: std::net::SocketAddr,
        // The circuit this restore rides. C resolves the wire count per
        // request from its minor protocol version
        // (`subscr.getCount(guard, CA_V413(minorProtocolVersion))`,
        // `tcpiiu.cpp:1573`), so a reconnect to a peer with a different
        // version re-resolves rather than replaying the old wire count.
        circuit: &Arc<CircuitIo>,
        // See [`AskOn::held`].
        held: bool,
        transport_tx: &mpsc::UnboundedSender<TransportCommand>,
    ) -> (u32, u32) {
        let on = AskOn {
            sid: new_sid,
            native_type,
            element_count,
            native_changed,
            server_addr,
            circuit,
            held,
        };
        let mut restored = 0u32;
        let mut failed = 0u32;
        // Collect stale subids first (callback receiver dropped)
        let stale: Vec<u32> = self
            .for_cid(cid)
            .into_iter()
            .filter(|subid| {
                self.subscriptions
                    .get(subid)
                    .is_some_and(|rec| rec.needs_restore && rec.sink.is_gone())
            })
            .collect();
        for subid in stale {
            self.remove(subid);
            failed += 1;
        }
        for subid in self.by_cid.get(&cid).into_iter().flatten() {
            let Some(rec) = self.subscriptions.get_mut(subid) else {
                continue;
            };
            if rec.needs_restore && rec.ask(&on, transport_tx) {
                restored += 1;
            }
        }
        (restored, failed)
    }

    /// Ask for `subid` alone. The channel's others are left: one marked
    /// `needs_restore` on an unresponsive circuit is still its server's.
    pub fn ask_for(
        &mut self,
        subid: u32,
        on: &AskOn<'_>,
        transport_tx: &mpsc::UnboundedSender<TransportCommand>,
    ) {
        if let Some(rec) = self.subscriptions.get_mut(&subid) {
            rec.ask(on, transport_tx);
        }
    }

    /// Ask for those of `cid` that its link set held back and now lets go. One
    /// this connect has asked for already, or could not, is not asked again.
    pub fn ask_held(
        &mut self,
        cid: u32,
        on: &AskOn<'_>,
        transport_tx: &mpsc::UnboundedSender<TransportCommand>,
    ) {
        for subid in self.by_cid.get(&cid).into_iter().flatten() {
            if let Some(rec) = self.subscriptions.get_mut(subid)
                && rec.held
            {
                rec.ask(on, transport_tx);
            }
        }
    }

    /// Number of active subscriptions.
    #[allow(dead_code)]
    pub fn count(&self) -> usize {
        self.subscriptions.len()
    }

    /// Remove subscriptions whose callback receiver has been dropped.
    /// Returns the subids that were removed.
    ///
    /// Not currently called — channel drop sends ClearChannel to the IOC
    /// which cleans up server-side subscriptions automatically.
    #[allow(dead_code)]
    pub fn cleanup_closed(&mut self) -> Vec<u32> {
        let closed: Vec<u32> = self
            .subscriptions
            .iter()
            .filter(|(_, rec)| rec.sink.is_gone())
            .map(|(&subid, _)| subid)
            .collect();
        for &subid in &closed {
            self.remove(subid);
        }
        closed
    }

    /// Get subscription info for generating CANCEL commands
    pub fn get(&self, subid: u32) -> Option<&SubscriptionRecord> {
        self.subscriptions.get(&subid)
    }

    /// Get all subscriptions for a given cid
    pub fn for_cid(&self, cid: u32) -> Vec<u32> {
        self.by_cid.get(&cid).cloned().unwrap_or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use epics_base_rs::error::eca::ECA_DISCONN;
    use std::sync::atomic::AtomicU32;

    fn addr() -> SocketAddr {
        "127.0.0.1:5064".parse().unwrap()
    }

    /// A circuit whose server declared CA minor `minor`.
    fn circuit(minor: u16) -> Arc<CircuitIo> {
        let io = CircuitIo::new();
        io.set_server_minor(minor);
        io
    }

    /// Builds a record plus its queue's consumer end. The caller must keep
    /// the returned end alive — `restore_for_channel` drops any
    /// subscription whose consumer has gone.
    fn record(subid: u32, cid: u32, kind: SubscribeType) -> (SubscriptionRecord, QueueRx) {
        let (tx, rx) = MonitorQueue::pair(8);
        let rec = SubscriptionRecord {
            subid: Subid::for_test(subid),
            cid,
            kind,
            mask: 1,
            server_addr: addr(),
            priority: 0,
            sink: OwnedSink::new(Consumer::Handle(tx), 0.0),
            installed: None,
            processes_record: false,
            needs_restore: true,
            held: false,
        };
        (rec, rx)
    }

    /// A derived subscription with native readback and the `-#` cap `cap`.
    fn derived(cap: Option<u32>) -> SubscribeType {
        SubscribeType::derived(crate::client::EnumReadback::Native, false, cap)
    }

    /// The caller's own `(dbr_type, count)`.
    fn fixed(dbr_type: u16, count: u32) -> SubscribeType {
        SubscribeType::Fixed {
            dbr_type: crate::client::DbrType::new(dbr_type).unwrap(),
            count,
        }
    }

    /// Drains a `TransportCommand::Subscribe` and returns its
    /// `(data_type, count)`.
    fn drained_type(rx: &mut mpsc::UnboundedReceiver<TransportCommand>) -> (u16, u32) {
        match rx.try_recv() {
            Ok(TransportCommand::Subscribe {
                data_type, count, ..
            }) => (data_type, count),
            Ok(_) => panic!("expected Subscribe command, got a different TransportCommand"),
            Err(e) => panic!("expected Subscribe command, channel error: {e:?}"),
        }
    }

    fn subscribed_subids(rx: &mut mpsc::UnboundedReceiver<TransportCommand>) -> Vec<u32> {
        std::iter::from_fn(|| match rx.try_recv() {
            Ok(TransportCommand::Subscribe { subid, .. }) => Some(subid),
            Ok(_) => panic!("expected only Subscribe commands"),
            Err(_) => None,
        })
        .collect()
    }

    fn restore(
        reg: &mut SubscriptionRegistry,
        cid: u32,
        tx: &mpsc::UnboundedSender<TransportCommand>,
    ) -> (u32, u32) {
        reg.restore_for_channel(
            cid,
            7,
            DbFieldType::Double,
            1,
            false,
            addr(),
            &circuit(13),
            false,
            tx,
        )
    }

    #[test]
    fn a_connect_restores_only_its_own_channels_subscriptions() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (a, _a) = record(1, 100, derived(None));
        let (b, _b) = record(2, 200, derived(None));
        let (c, _c) = record(3, 100, derived(None));
        reg.add(a);
        reg.add(b);
        reg.add(c);
        let (tx, mut rx) = mpsc::unbounded_channel();

        assert_eq!(restore(&mut reg, 100, &tx), (2, 0));
        assert_eq!(subscribed_subids(&mut rx), [1, 3]);
        assert!(reg.get(2).unwrap().needs_restore);
        assert_eq!(restore(&mut reg, 100, &tx), (0, 0));
        assert_eq!(restore(&mut reg, 200, &tx), (1, 0));
        assert_eq!(subscribed_subids(&mut rx), [2]);
    }

    #[test]
    fn a_subscription_leaves_its_channel_when_removed_replaced_or_stale() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (tx, mut rx) = mpsc::unbounded_channel();

        let (a, _a) = record(1, 100, derived(None));
        reg.add(a);
        reg.remove(1);
        assert!(reg.for_cid(100).is_empty());

        let (b, _b) = record(2, 100, derived(None));
        reg.add(b);
        let (moved, _moved) = record(2, 300, derived(None));
        reg.add(moved);
        assert!(reg.for_cid(100).is_empty());
        assert_eq!(reg.for_cid(300), [2]);

        let (gone, gone_rx) = record(4, 100, derived(None));
        reg.add(gone);
        drop(gone_rx);
        assert_eq!(restore(&mut reg, 100, &tx), (0, 1));
        assert!(reg.get(4).is_none());
        assert!(reg.for_cid(100).is_empty());
        assert!(subscribed_subids(&mut rx).is_empty());
    }

    #[test]
    fn a_disconnect_reaches_only_the_listed_channels() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (a, a_rx) = record(1, 100, derived(None));
        let (b, b_rx) = record(2, 200, derived(None));
        reg.add(a);
        reg.add(b);
        let (tx, _rx) = mpsc::unbounded_channel();
        restore(&mut reg, 100, &tx);
        restore(&mut reg, 200, &tx);

        reg.mark_disconnected(&[200]);
        assert!(!reg.get(1).unwrap().needs_restore);
        assert!(reg.get(2).unwrap().needs_restore);
        assert!(drain(&a_rx).is_empty());
        assert_eq!(drain(&b_rx), [Err(ECA_DISCONN)]);
    }

    /// An auto-derived subscription must re-derive `data_type`/`count`
    /// when the channel reports its native type changed on reconnect.
    /// Without the reset, monitor frames would decode against the
    /// stale DBR type locked in by the first connect.
    #[test]
    fn auto_derived_type_resets_on_native_change() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (rec, _cb_rx) = record(1, 100, derived(None));
        reg.add(rec);
        let (tx, mut rx) = mpsc::unbounded_channel();

        // First connect: native type DBR_SHORT(1), count 1.
        // data_type derives to STS-class 1 + 14 = 15. This record has no
        // `-#` cap, so the wire count is 0 (autosize) regardless of native.
        let (restored, failed) = reg.restore_for_channel(
            100,
            7,
            DbFieldType::Short,
            1,
            false,
            addr(),
            &circuit(crate::protocol::CA_MINOR_VERSION),
            false,
            &tx,
        );
        assert_eq!((restored, failed), (1, 0));
        assert_eq!(drained_type(&mut rx), (15, 0));

        // IOC redefines the record: reconnect with native type
        // DBR_DOUBLE(6), count 3, native_changed = true.
        reg.subscriptions.get_mut(&1).unwrap().needs_restore = true;
        let (restored, failed) = reg.restore_for_channel(
            100,
            8,
            DbFieldType::Double,
            3,
            true,
            addr(),
            &circuit(crate::protocol::CA_MINOR_VERSION),
            false,
            &tx,
        );
        assert_eq!((restored, failed), (1, 0));
        // data_type must re-derive to 6 + 14 = 20; count stays 0 (autosize).
        assert_eq!(drained_type(&mut rx), (20, 0));
    }

    /// `camonitor` parity for a native type change across reconnect
    /// (`camonitor.c:143-180`): C compares `ppv->dbfType` against
    /// `ca_field_type(chid)` in its CONN_UP handler, clears the old
    /// subscription, and re-subscribes with the type re-derived through the
    /// SAME substitution chain — so a PV that comes back as an ENUM is
    /// monitored as `DBR_TIME_STRING` (state labels) and not as the numeric
    /// type frozen at first connect.
    ///
    /// The port does that re-derivation here, in the ONE subscribe-time
    /// owner: `ChannelCreated` computes `native_changed`
    /// (`client/mod.rs:3721-3725`), passes it to `restore_for_channel`
    /// (`:3832-3844`), which derives the pair again via
    /// `subscription_readback_dbr` with the record's stored `enum_readback`. The camonitor front-end therefore needs no
    /// clear/re-subscribe of its own.
    #[test]
    fn label_readback_re_derives_to_dbr_time_string_when_the_pv_returns_as_enum() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        // `camonitor` without `-n`: ENUM fields are monitored as labels.
        let (rec, _cb_rx) = record(
            1,
            100,
            SubscribeType::derived(crate::client::EnumReadback::Label, false, None),
        );
        reg.add(rec);
        let (tx, mut rx) = mpsc::unbounded_channel();

        // First connect: native DBR_DOUBLE(6) → DBR_TIME_DOUBLE (6 + 14 = 20).
        let (restored, failed) = reg.restore_for_channel(
            100,
            7,
            DbFieldType::Double,
            1,
            false,
            addr(),
            &circuit(crate::protocol::CA_MINOR_VERSION),
            false,
            &tx,
        );
        assert_eq!((restored, failed), (1, 0));
        assert_eq!(drained_type(&mut rx), (20, 0));

        // The IOC comes back with the record redefined as an ENUM(3).
        reg.subscriptions.get_mut(&1).unwrap().needs_restore = true;
        let (restored, failed) = reg.restore_for_channel(
            100,
            8,
            DbFieldType::Enum,
            1,
            true,
            addr(),
            &circuit(crate::protocol::CA_MINOR_VERSION),
            false,
            &tx,
        );
        assert_eq!((restored, failed), (1, 0));
        // NOT the frozen 20, and NOT the native DBR_TIME_ENUM (17): the ENUM
        // substitution re-applies, so the re-subscribe asks for
        // DBR_TIME_STRING (14) and camonitor keeps printing state labels.
        assert_eq!(
            drained_type(&mut rx),
            (epics_base_rs::types::DBR_TIME_STRING, 0),
            "reconnect must re-derive the ENUM label substitution, not reuse the pre-change type"
        );
    }

    /// The record's count is C's `netSubscription::count` (the user's
    /// cap); the WIRE count is re-resolved per request from the circuit's
    /// minor version (`subscr.getCount(guard, CA_V413(minor))`,
    /// `tcpiiu.cpp:1573`). So the same registry, restored onto a pre-V413
    /// circuit, must put the native count on the wire where a V413 circuit
    /// gets the bare 0 — and the cached cap must not be rewritten by either.
    #[test]
    fn restore_resolves_the_wire_count_from_the_peer_version() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (rec, _cb_rx) = record(1, 100, derived(None));
        reg.add(rec); // no `-#` cap ⇒ cached count resolves to 0 (autosize)
        let (tx, mut rx) = mpsc::unbounded_channel();

        // Pre-V413 peer: the autosize 0 has no meaning there, so the
        // channel's native count (4) goes on the wire instead.
        let (restored, _) = reg.restore_for_channel(
            100,
            7,
            DbFieldType::Short,
            4,
            false,
            addr(),
            &circuit(12),
            false,
            &tx,
        );
        assert_eq!(restored, 1);
        assert_eq!(drained_type(&mut rx).1, 4);
        // The cached cap itself is untouched — only the wire count changed.
        assert_eq!(
            reg.get(1).unwrap().kind.request(),
            Some(SubscribeRequest {
                data_type: 15,
                count: 0
            })
        );

        // Same registry, reconnect onto a V413 peer: the 0 travels verbatim.
        reg.subscriptions.get_mut(&1).unwrap().needs_restore = true;
        let (restored, _) = reg.restore_for_channel(
            100,
            8,
            DbFieldType::Short,
            4,
            false,
            addr(),
            &circuit(13),
            false,
            &tx,
        );
        assert_eq!(restored, 1);
        assert_eq!(drained_type(&mut rx).1, 0);
    }

    /// `getCount`'s second collapse (`netIO.h:249`): a cap above the native
    /// count resolves to the native count on the wire, on every peer version
    /// — the cached cap is what the user asked for, not what is sent.
    #[test]
    fn restore_clamps_an_over_large_cap_to_native_on_the_wire() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        // The user asked for more elements than the record has.
        let (rec, _cb_rx) = record(1, 100, fixed(19, 99));
        reg.add(rec);
        let (tx, mut rx) = mpsc::unbounded_channel();

        let (restored, _) = reg.restore_for_channel(
            100,
            7,
            DbFieldType::Short,
            4,
            false,
            addr(),
            &circuit(13),
            false,
            &tx,
        );
        assert_eq!(restored, 1);
        assert_eq!(drained_type(&mut rx), (19, 4));
        assert_eq!(
            reg.get(1).unwrap().kind.request(),
            Some(SubscribeRequest {
                data_type: 19,
                count: 99
            })
        );
    }

    /// A subscription created with an explicit user-chosen type keeps
    /// that type across a native-type change — only auto-derived ones
    /// are reset.
    #[test]
    fn user_supplied_type_preserved_on_native_change() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (rec, _cb_rx) = record(1, 100, fixed(19, 2)); // explicit DBR_TIME_LONG
        reg.add(rec);
        let (tx, mut rx) = mpsc::unbounded_channel();

        let (restored, _) = reg.restore_for_channel(
            100,
            8,
            DbFieldType::Double,
            5,
            true,
            addr(),
            &circuit(crate::protocol::CA_MINOR_VERSION),
            false,
            &tx,
        );
        assert_eq!(restored, 1);
        // User-supplied type/count survive the native-type change.
        assert_eq!(drained_type(&mut rx), (19, 2));
    }

    /// `camonitor -#` requested cap is clamped to the native element count
    /// at the first connect — mirrors C `camonitor.c:169`
    /// `reqElems = reqElems > nElems ? nElems : reqElems`. Boundary: a cap
    /// below the native count requests the cap; a cap above requests the
    /// native count.
    #[test]
    fn auto_derived_count_clamps_req_count_to_native() {
        // cap (2) < native (5) ⇒ request the cap.
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (rec, _cb_rx) = record(1, 100, derived(Some(2)));
        reg.add(rec);
        let (tx, mut rx) = mpsc::unbounded_channel();
        let (restored, _) = reg.restore_for_channel(
            100,
            7,
            DbFieldType::Double,
            5,
            false,
            addr(),
            &circuit(crate::protocol::CA_MINOR_VERSION),
            false,
            &tx,
        );
        assert_eq!(restored, 1);
        assert_eq!(drained_type(&mut rx).1, 2, "cap below native ⇒ cap");

        // Separate record: cap (4) > native (1) ⇒ clamp DOWN to native.
        let mut reg2 = SubscriptionRegistry::new(Begun::default());
        let (rec2, _cb_rx2) = record(2, 200, derived(Some(4)));
        reg2.add(rec2);
        let (tx2, mut rx2) = mpsc::unbounded_channel();
        let (restored, _) = reg2.restore_for_channel(
            200,
            9,
            DbFieldType::Double,
            1,
            false,
            addr(),
            &circuit(crate::protocol::CA_MINOR_VERSION),
            false,
            &tx2,
        );
        assert_eq!(restored, 1);
        assert_eq!(drained_type(&mut rx2).1, 1, "cap above native ⇒ native");
    }

    /// The `-#` cap re-clamps to the FRESH native element count when a
    /// native-type change forces re-derivation (C `camonitor.c:169` re-runs
    /// the clamp on each connect; here the type-change reset is what triggers
    /// the recompute, consistent with the auto-derived `data_type` rule).
    #[test]
    fn auto_derived_count_reclamps_on_native_change() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (rec, _cb_rx) = record(1, 100, derived(Some(4)));
        reg.add(rec);
        let (tx, mut rx) = mpsc::unbounded_channel();
        // First connect: native count 5, cap 4 ⇒ request 4.
        let (restored, _) = reg.restore_for_channel(
            100,
            7,
            DbFieldType::Short,
            5,
            false,
            addr(),
            &circuit(crate::protocol::CA_MINOR_VERSION),
            false,
            &tx,
        );
        assert_eq!(restored, 1);
        assert_eq!(drained_type(&mut rx).1, 4, "cap below native ⇒ cap");
        // Native-type change, array now 2 elements: cap 4 > native 2 ⇒ 2.
        reg.subscriptions.get_mut(&1).unwrap().needs_restore = true;
        let (restored, _) = reg.restore_for_channel(
            100,
            8,
            DbFieldType::Double,
            2,
            true,
            addr(),
            &circuit(crate::protocol::CA_MINOR_VERSION),
            false,
            &tx,
        );
        assert_eq!(restored, 1);
        assert_eq!(drained_type(&mut rx).1, 2, "native change re-clamps cap");
    }

    /// Direct branch coverage for the wire-count owner: no cap and an
    /// explicit `0` both autosize (wire 0); a positive cap clamps to the
    /// native count (C `camonitor.c:168-169`). The `element_count` argument
    /// is consulted only on the positive-cap branch.
    #[test]
    fn resolve_subscription_count_autosizes_no_cap_and_clamps_positive() {
        assert_eq!(resolve_subscription_count(None, 7), 0, "no cap ⇒ autosize");
        assert_eq!(
            resolve_subscription_count(Some(0), 7),
            0,
            "explicit 0 ⇒ autosize (C reqElems==0)"
        );
        assert_eq!(
            resolve_subscription_count(Some(3), 7),
            3,
            "cap below native ⇒ cap"
        );
        assert_eq!(
            resolve_subscription_count(Some(9), 7),
            7,
            "cap above native ⇒ native (concrete, not autosize)"
        );
    }

    /// No `-#` cap (`req_count == None`) requests wire count 0 (CA
    /// autosize), NOT the native capacity — even when the native count is
    /// non-trivial (4 here). Matches C `camonitor.c:168-169` / `caget.c:200`
    /// (default `reqElems == 0`) so a dynamic waveform reports `NORD`, not a
    /// padded `NELM` array.
    #[test]
    fn auto_derived_count_without_cap_requests_autosize_zero() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (rec, _cb_rx) = record(1, 100, derived(None));
        reg.add(rec);
        let (tx, mut rx) = mpsc::unbounded_channel();
        let (restored, _) = reg.restore_for_channel(
            100,
            7,
            DbFieldType::Double,
            4,
            false,
            addr(),
            &circuit(crate::protocol::CA_MINOR_VERSION),
            false,
            &tx,
        );
        assert_eq!(restored, 1);
        assert_eq!(drained_type(&mut rx).1, 0, "no cap ⇒ autosize (wire 0)");
    }

    /// Regression: pre-fix `on_monitor_data` did `try_send → drop` on a
    /// full callback channel, losing terminal transitions like DMOV
    /// 1→0 under burst load (ophyd MoveStatus stuck forever). The fix
    /// coalesces the latest pending snapshot into a [`MonitorQueue`] cell
    /// and [`MonitorHandle::recv`] takes it after the FIFO empties.
    // A small fixture record builder for the slot/flow-control tests.
    fn slotted_record(tx: QueueTx) -> SubscriptionRecord {
        long_record(1, Consumer::Handle(tx))
    }

    fn long_record(subid: u32, consumer: Consumer) -> SubscriptionRecord {
        deadband_record(subid, consumer, 0.0)
    }

    fn deadband_record(subid: u32, consumer: Consumer, deadband: f64) -> SubscriptionRecord {
        const DBR_TIME_LONG: u16 = 19;
        SubscriptionRecord {
            subid: Subid::for_test(subid),
            cid: 100,
            kind: fixed(DBR_TIME_LONG, 1),
            mask: 1,
            server_addr: addr(),
            priority: 0,
            sink: OwnedSink::new(consumer, deadband),
            installed: None,
            processes_record: false,
            needs_restore: false,
            held: false,
        }
    }

    fn long_snap(v: i32) -> Snapshot {
        Snapshot::new(EpicsValue::Long(v), 0, 0, SystemTime::now())
    }

    fn post_long(reg: &mut SubscriptionRegistry, v: i32) -> MonitorDeliveryOutcome {
        post_long_to(reg, 1, v)
    }

    fn post_long_to(reg: &mut SubscriptionRegistry, subid: u32, v: i32) -> MonitorDeliveryOutcome {
        const DBR_TIME_LONG: u16 = 19;
        let bytes = epics_base_rs::types::encode_dbr(DBR_TIME_LONG, &long_snap(v)).expect("encode");
        reg.on_monitor_data(subid, DBR_TIME_LONG, 1, &bytes)
    }

    /// Below capacity a value is queued; the one that finds the queue at
    /// capacity is appended and starts coalescing, so a queued value is
    /// never replaced and the latest survives.
    #[test]
    fn coalesce_on_overflow_preserves_latest_dmov_transition() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (tx, rx) = MonitorQueue::pair(2);
        reg.add(slotted_record(tx));

        // Burst [1, 2, 3, 4, 0] — the trailing 0 stands in for a DMOV
        // 1→0 transition that the pre-fix encoder dropped.
        for (i, v) in [1_i32, 2, 3, 4, 0].iter().enumerate() {
            let outcome = post_long(&mut reg, *v);
            match (i, &outcome) {
                // 1, 2 are queued below capacity.
                (0..=1, MonitorDeliveryOutcome::Delivered) => {}
                // 3 finds 2 queued; 3, 4, 0 coalesce (out of flow control).
                (2..=4, MonitorDeliveryOutcome::Slotted) => {}
                _ => panic!("unexpected outcome at i={i}"),
            }
        }

        // C `dbEvent.c::nreplace` parity — 3 overflow events.
        assert_eq!(reg.get(1).expect("rec").sink.nreplace(), 3);

        // The first two values, in order, then the LATEST (the DMOV
        // transition); 3 and 4 were coalesced into it as designed.
        let values: Vec<_> = std::iter::from_fn(|| rx.take_raw())
            .map(|v| v.expect("Ok").value)
            .collect();
        assert_eq!(
            values,
            [
                EpicsValue::Long(1),
                EpicsValue::Long(2),
                EpicsValue::Long(0)
            ],
            "the terminal DMOV 1→0 transition must survive overflow",
        );
    }

    fn drain(rx: &QueueRx) -> Vec<Result<EpicsValue, u32>> {
        std::iter::from_fn(|| rx.take_raw())
            .map(|msg| match msg {
                Ok(snap) => Ok(snap.value),
                Err(CaError::Disconnected) => Err(ECA_DISCONN),
                Err(CaError::ServerError(code)) if code != ECA_DISCONN => Err(code),
                Err(other) => panic!("unexpected error {other:?}"),
            })
            .collect()
    }

    /// Room made by a partial drain does not end coalescing; only the take
    /// that empties the queue does, and queueing then resumes.
    #[test]
    fn coalescing_lasts_until_the_queue_is_drained() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (tx, rx) = MonitorQueue::pair(2);
        reg.add(slotted_record(tx));
        for v in [1, 2, 3] {
            post_long(&mut reg, v);
        }

        for v in [1, 2] {
            assert_eq!(
                rx.take_deliverable().expect("queued").expect("Ok").value,
                EpicsValue::Long(v)
            );
        }
        assert!(
            matches!(post_long(&mut reg, 4), MonitorDeliveryOutcome::Slotted),
            "one entry left: 4 takes the place of 3"
        );
        assert_eq!(
            rx.take_deliverable().expect("4").expect("Ok").value,
            EpicsValue::Long(4)
        );

        for v in [5, 6] {
            assert!(
                matches!(post_long(&mut reg, v), MonitorDeliveryOutcome::Delivered),
                "drained: {v} is queued"
            );
        }
        assert_eq!(
            drain(&rx),
            [Ok(EpicsValue::Long(5)), Ok(EpicsValue::Long(6))]
        );
        assert_eq!(reg.get(1).expect("rec").sink.nreplace(), 2);
    }

    /// While coalescing a value or an error takes the place of the newest
    /// entry, whichever kind either is: the latest state wins.
    #[test]
    fn an_error_while_coalescing_takes_the_merge_slot() {
        use epics_base_rs::error::eca::{ECA_GETFAIL, ECA_NORDACCESS};
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (tx, rx) = MonitorQueue::pair(2);
        reg.add(slotted_record(tx));
        for v in [1, 2, 3] {
            post_long(&mut reg, v);
        }

        assert!(matches!(
            reg.on_monitor_error(1, ECA_GETFAIL),
            MonitorDeliveryOutcome::Slotted
        ));
        post_long(&mut reg, 4);
        reg.on_monitor_error(1, ECA_NORDACCESS);

        assert_eq!(
            drain(&rx),
            [
                Ok(EpicsValue::Long(1)),
                Ok(EpicsValue::Long(2)),
                Err(ECA_NORDACCESS),
            ]
        );
    }

    /// A stalled consumer under an alternating value/error stream holds at
    /// most `capacity + 1` entries.
    #[test]
    fn an_alternating_stream_into_a_stalled_consumer_stays_bounded() {
        use epics_base_rs::error::eca::ECA_GETFAIL;
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (tx, rx) = MonitorQueue::pair(2);
        reg.add(slotted_record(tx));
        for v in 0..=1000 {
            if v % 2 == 0 {
                post_long(&mut reg, v);
            } else {
                reg.on_monitor_error(1, ECA_GETFAIL);
            }
        }

        assert_eq!(
            drain(&rx),
            [
                Ok(EpicsValue::Long(0)),
                Err(ECA_GETFAIL),
                Ok(EpicsValue::Long(1000)),
            ]
        );
    }

    /// A disconnect while coalescing goes behind the value it found and is
    /// not replaced by the values that follow it.
    #[test]
    fn a_disconnect_while_coalescing_follows_the_values_before_it() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (tx, rx) = MonitorQueue::pair(2);
        reg.add(slotted_record(tx));
        for v in [1, 2, 3] {
            post_long(&mut reg, v);
        }

        reg.mark_disconnected(&[100]);
        for v in [4, 5] {
            post_long(&mut reg, v);
        }

        assert_eq!(
            drain(&rx),
            [
                Ok(EpicsValue::Long(1)),
                Ok(EpicsValue::Long(2)),
                Ok(EpicsValue::Long(3)),
                Err(ECA_DISCONN),
                Ok(EpicsValue::Long(5)),
            ]
        );
    }

    /// A server's `ECA_DISCONN` in an event is neither queued nor put in the
    /// place of the value held while coalescing.
    #[test]
    fn a_servers_disconn_status_leaves_the_queue_as_it_is() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (tx, rx) = MonitorQueue::pair(1);
        reg.add(slotted_record(tx));
        reg.on_monitor_error(1, ECA_DISCONN);
        assert!(rx.take_raw().is_none());

        post_long(&mut reg, 1);
        post_long(&mut reg, 2);
        reg.on_monitor_error(1, ECA_DISCONN);
        assert_eq!(
            drain(&rx),
            [Ok(EpicsValue::Long(1)), Ok(EpicsValue::Long(2))]
        );
    }

    /// Outages while the consumer is behind add one disconnect, not one per
    /// outage: the values between them are coalesced away with the later
    /// disconnects, and the latest value follows the one kept.
    #[test]
    fn outages_while_coalescing_keep_one_disconnect() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (tx, rx) = MonitorQueue::pair(2);
        reg.add(slotted_record(tx));
        for v in [1, 2, 3] {
            post_long(&mut reg, v);
        }

        for v in 4..100 {
            reg.mark_disconnected(&[100]);
            post_long(&mut reg, v);
        }

        assert_eq!(
            drain(&rx),
            [
                Ok(EpicsValue::Long(1)),
                Ok(EpicsValue::Long(2)),
                Ok(EpicsValue::Long(3)),
                Err(ECA_DISCONN),
                Ok(EpicsValue::Long(99)),
            ]
        );
    }

    /// A paused handle that misses many outages holds one disconnect, and
    /// the value the pause holds after it.
    #[test]
    fn outages_while_paused_keep_one_disconnect() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (tx, rx) = MonitorQueue::pair(4);
        reg.add(slotted_record(tx));
        rx.set_paused(true);
        for v in 0..100 {
            reg.mark_disconnected(&[100]);
            post_long(&mut reg, v);
        }
        assert_eq!(drain(&rx), [Err(ECA_DISCONN), Ok(EpicsValue::Long(99))]);
    }

    /// A stalled consumer holds at most `capacity + 3` entries, whatever
    /// mix of values, errors and disconnects arrives.
    #[test]
    fn a_stalled_queue_holds_at_most_capacity_plus_three() {
        use epics_base_rs::error::eca::ECA_GETFAIL;
        const CAPACITY: usize = 3;
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (tx, rx) = MonitorQueue::pair(CAPACITY);
        reg.add(slotted_record(tx));
        let mut seed = 0x2545_f491_u32;
        for v in 0..20_000 {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            match seed % 8 {
                0 => reg.mark_disconnected(&[100]),
                1 => {
                    reg.on_monitor_error(1, ECA_GETFAIL);
                }
                2 => {
                    rx.take_deliverable();
                }
                _ => {
                    post_long(&mut reg, v);
                }
            }
            let len = rx.lock().items.len();
            assert!(len <= CAPACITY + 3, "{len} queued after arrival {v}");
        }
    }

    /// The deadband compares within one connection: the first update after
    /// an outage passes it, as rsrv sends the current value on every
    /// `EVENT_ADD` (`camessage.c:1907`), however close it is to the last
    /// one before.
    #[test]
    fn the_first_update_after_an_outage_passes_the_deadband() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (tx, rx) = MonitorQueue::pair(4);
        reg.add(deadband_record(1, Consumer::Handle(tx), 5.0));
        post_long(&mut reg, 10);
        assert!(matches!(
            post_long(&mut reg, 12),
            MonitorDeliveryOutcome::Filtered
        ));

        reg.mark_disconnected(&[100]);
        assert!(matches!(
            post_long(&mut reg, 11),
            MonitorDeliveryOutcome::Delivered
        ));

        assert_eq!(
            drain(&rx),
            [
                Ok(EpicsValue::Long(10)),
                Err(ECA_DISCONN),
                Ok(EpicsValue::Long(11)),
            ]
        );
    }

    /// Revoked and restored read access: rsrv sends ECA_NORDACCESS, then the
    /// current value again (`camessage.c:1117-1124`), often the one the
    /// subscriber last had.
    #[test]
    fn the_first_update_after_an_error_passes_the_deadband() {
        use epics_base_rs::error::eca::ECA_NORDACCESS;
        const UNDECODABLE: u16 = 99;
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (tx, rx) = MonitorQueue::pair(8);
        reg.add(deadband_record(1, Consumer::Handle(tx), 5.0));
        post_long(&mut reg, 10);
        reg.on_monitor_error(1, ECA_NORDACCESS);
        post_long(&mut reg, 10);
        assert!(matches!(
            post_long(&mut reg, 14),
            MonitorDeliveryOutcome::Filtered
        ));
        reg.on_monitor_data(1, UNDECODABLE, 1, &[0; 8]);
        post_long(&mut reg, 14);

        let seen: Vec<_> = std::iter::from_fn(|| rx.take_raw())
            .map(|update| update.map(|s| s.value).ok())
            .collect();
        assert_eq!(
            seen,
            [
                Some(EpicsValue::Long(10)),
                None,
                Some(EpicsValue::Long(10)),
                None,
                Some(EpicsValue::Long(14)),
            ]
        );
    }

    /// A′ (2a): while paused, a value is held in the `gated` cell
    /// (Slotted) and the recv-side gate (`take_deliverable`) withholds
    /// it until resume.
    #[test]
    fn paused_value_held_and_gated() {
        let (tx, slot) = MonitorQueue::pair(0);
        slot.set_paused(true);

        assert!(
            matches!(tx.value(long_snap(7)), MonitorDeliveryOutcome::Slotted),
            "paused value must be held in slot, not routed to FIFO"
        );
        assert!(
            slot.take_deliverable().is_none(),
            "recv-side gate must withhold a value held during pause"
        );
        assert!(slot.set_paused(false), "was paused");
        let released = slot.take_deliverable().expect("released after resume");
        assert_eq!(released.expect("Ok").value, EpicsValue::Long(7));
    }

    /// A value arriving during pause must NOT overwrite or hide
    /// a pending error. The error sits in its own slot and bypasses the
    /// pause gate.
    #[test]
    fn paused_value_does_not_clobber_pending_error() {
        let (tx, slot) = MonitorQueue::pair(0);
        // An error parks in the error slot (FIFO-full path).
        tx.error(CaError::Disconnected);
        slot.set_paused(true);
        // A value arrives during pause → `gated` cell (separate from error).
        assert!(matches!(
            tx.value(long_snap(5)),
            MonitorDeliveryOutcome::Slotted
        ));

        // Error is delivered first, even while paused.
        match slot.take_deliverable().expect("error bypasses pause") {
            Err(CaError::Disconnected) => {}
            other => panic!("expected the disconnect first, got {other:?}"),
        }
        // The held value is still withheld (paused) — not lost, not
        // delivered yet.
        assert!(
            slot.take_deliverable().is_none(),
            "held value remains gated after the error drains"
        );
        slot.set_paused(false);
        assert_eq!(
            slot.take_deliverable()
                .expect("value after resume")
                .expect("Ok")
                .value,
            EpicsValue::Long(5),
            "the held value survived the error and resumes intact"
        );
    }

    /// A value buffered BEFORE pause (overflow) stays
    /// deliverable while paused; only during-pause values are gated.
    #[test]
    fn prepause_overflow_value_deliverable_while_paused() {
        let (tx, slot) = MonitorQueue::pair(0);
        // Overflow value buffered while active (not paused).
        tx.value(long_snap(11));
        // Now pause.
        slot.set_paused(true);
        // The pre-pause value is still deliverable (3a backlog).
        let v = slot
            .take_deliverable()
            .expect("pre-pause overflow value deliverable while paused");
        assert_eq!(v.expect("Ok").value, EpicsValue::Long(11));
        // A value arriving DURING pause is gated.
        assert!(matches!(
            tx.value(long_snap(22)),
            MonitorDeliveryOutcome::Slotted
        ));
        assert!(
            slot.take_deliverable().is_none(),
            "during-pause value is withheld until resume"
        );
    }

    /// I3 (the precise repro): a pre-pause `ready` value and a
    /// during-pause value coexist. The during-pause value must land in
    /// the SEPARATE `gated` cell, NOT overwrite `ready`. take_deliverable
    /// yields the pre-pause value; the during-pause one surfaces only
    /// after resume.
    #[test]
    fn prepause_ready_not_clobbered_by_concurrent_during_pause_value() {
        let (tx, slot) = MonitorQueue::pair(0);
        tx.value(long_snap(11)); // pre-pause ready
        slot.set_paused(true);
        // During pause a new value arrives — must NOT overwrite ready.
        assert!(matches!(
            tx.value(long_snap(22)),
            MonitorDeliveryOutcome::Slotted
        ));
        // While still paused, the deliverable item is the PRE-PAUSE 11.
        let v = slot
            .take_deliverable()
            .expect("pre-pause value still deliverable");
        assert_eq!(
            v.expect("Ok").value,
            EpicsValue::Long(11),
            "during-pause 22 must not clobber pre-pause 11"
        );
        // 22 stays gated until resume, then surfaces.
        assert!(slot.take_deliverable().is_none(), "22 gated while paused");
        slot.set_paused(false);
        assert_eq!(
            slot.take_deliverable()
                .expect("22 after resume")
                .expect("Ok")
                .value,
            EpicsValue::Long(22),
        );
    }

    /// Boundary: `mark_disconnected` on an idle subscription delivers the
    /// DISCONN alone.
    #[test]
    fn mark_disconnected_on_an_empty_queue_delivers_it_alone() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (tx, rx) = MonitorQueue::pair(4);
        reg.add(slotted_record(tx));

        reg.mark_disconnected(&[100]);
        match rx.take_deliverable().expect("DISCONN") {
            Err(CaError::Disconnected) => {}
            other => panic!("expected the disconnect, got {other:?}"),
        }
        assert!(rx.take_raw().is_none());
    }

    /// An error arriving while coalescing takes the place of the overflow
    /// value: `recv` gives the values queued before it, then the error,
    /// and nothing after it.
    #[epics_macros_rs::epics_test]
    async fn an_error_takes_the_place_of_the_overflow_value() {
        use epics_base_rs::error::eca::ECA_GETFAIL;
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (tx, rx) = MonitorQueue::pair(2);
        reg.add(slotted_record(tx));
        for v in [1, 2, 3] {
            post_long(&mut reg, v);
        }
        let mut got = vec![rx.recv().await.expect("Some")];
        reg.on_monitor_error(1, ECA_GETFAIL);
        loop {
            let mut next = std::pin::pin!(rx.recv());
            let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
            match std::future::Future::poll(next.as_mut(), &mut cx) {
                std::task::Poll::Ready(msg) => got.push(msg.expect("Some")),
                std::task::Poll::Pending => break,
            }
        }
        let got: Vec<_> = got
            .into_iter()
            .map(|msg| msg.map(|s| s.value).map_err(|e| e.to_string()))
            .collect();
        assert_eq!(
            got,
            [
                Ok(EpicsValue::Long(1)),
                Ok(EpicsValue::Long(2)),
                Err(CaError::ServerError(ECA_GETFAIL).to_string()),
            ]
        );
    }

    /// An error queued within capacity is never replaced: the value that
    /// finds the queue full is appended behind it.
    #[test]
    fn an_error_within_capacity_stays_ahead_of_later_values() {
        use epics_base_rs::error::eca::ECA_GETFAIL;

        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (tx, rx) = MonitorQueue::pair(2);
        reg.add(slotted_record(tx));

        post_long(&mut reg, 1);
        assert!(matches!(
            reg.on_monitor_error(1, ECA_GETFAIL),
            MonitorDeliveryOutcome::Delivered
        ));
        for v in [2, 3] {
            assert!(matches!(
                post_long(&mut reg, v),
                MonitorDeliveryOutcome::Slotted
            ));
        }

        assert_eq!(
            drain(&rx),
            [
                Ok(EpicsValue::Long(1)),
                Err(ECA_GETFAIL),
                Ok(EpicsValue::Long(3))
            ]
        );
    }

    /// Resume coalesces an UNDRAINED pre-pause `ready` with the
    /// during-pause `gated` value (uniform latest-wins). The older value
    /// is superseded — standard monitor latest-value semantics for a
    /// consumer that didn't drain during the pause. (A consumer that
    /// DOES recv during the pause gets 11 — see
    /// `prepause_ready_not_clobbered_by_concurrent_during_pause_value`.)
    #[test]
    fn resume_coalesces_undrained_ready_to_latest() {
        let (tx, slot) = MonitorQueue::pair(0);
        tx.value(long_snap(11)); // ready = 11 (active)
        slot.set_paused(true);
        assert!(matches!(
            tx.value(long_snap(22)),
            MonitorDeliveryOutcome::Slotted
        )); // gated = 22
        // Do NOT drain during pause; resume directly.
        slot.set_paused(false); // resume → gated(22) promoted into ready
        assert_eq!(
            slot.take_deliverable().expect("22").expect("Ok").value,
            EpicsValue::Long(22),
            "latest (22) survives; undrained 11 coalesced away",
        );
        assert!(
            slot.take_deliverable().is_none(),
            "single deliverable value"
        );
    }

    /// After resume the deliverable value lives in `ready` (the coalesced
    /// latest); a fresh active value coalesces into it (uniform).
    #[test]
    fn post_resume_value_coalesces_into_ready() {
        let (tx, slot) = MonitorQueue::pair(0);
        tx.value(long_snap(11)); // ready = 11
        slot.set_paused(true);
        tx.value(long_snap(22)); // gated = 22
        slot.set_paused(false); // resume → ready = 22
        assert!(matches!(
            tx.value(long_snap(33)),
            MonitorDeliveryOutcome::Slotted
        )); // ready = 33
        assert_eq!(
            slot.take_deliverable().expect("33").expect("Ok").value,
            EpicsValue::Long(33),
            "uniform coalesce to latest",
        );
        assert!(slot.take_deliverable().is_none());
    }

    /// A value made deliverable by a PRIOR resume is pre-(this-)pause
    /// backlog and must stay deliverable across a second pause. Because
    /// resume promotes `gated` into `ready`, the value sits in `ready`
    /// (never gated) and a later pause leaves it alone — the invariant
    /// `gated.is_some() ⟹ paused` makes re-gating structurally
    /// impossible.
    #[test]
    fn held_backlog_stays_deliverable_across_second_pause() {
        let (tx, slot) = MonitorQueue::pair(0);
        slot.set_paused(true); // pause 1
        tx.value(long_snap(1)); // gated = 1 (during pause 1)
        slot.set_paused(false); // resume 1 → gated promoted into ready = 1
        // No recv. Pause again; ready=1 is untouched (gated is empty).
        slot.set_paused(true); // pause 2 (gated empty)
        let v = slot
            .take_deliverable()
            .expect("post-resume backlog must survive a new pause (I3)");
        assert_eq!(v.expect("Ok").value, EpicsValue::Long(1));
    }

    /// Multi-cycle bound: across pause/resume cycles the deliverable
    /// backlog coalesces to the latest at each resume (it never grows
    /// past one `ready` + one `gated`). Older intermediate values are
    /// dropped as designed (uniform latest-wins); the newest survives.
    #[test]
    fn repeated_pause_cycles_coalesce_to_latest() {
        let (tx, slot) = MonitorQueue::pair(0);
        tx.value(long_snap(11)); // ready = 11 (active)
        slot.set_paused(true); // pause1 (gated empty → ready stays 11)
        tx.value(long_snap(22)); // gated = 22 (during pause1)
        slot.set_paused(false); // resume1 → ready = 22 (11 coalesced away)
        slot.set_paused(true); // pause2 (gated empty, ready stays 22)
        // 11 was the older backlog — coalesced away; 22 is deliverable.
        let v = slot.take_deliverable().expect("latest backlog deliverable");
        assert_eq!(v.expect("Ok").value, EpicsValue::Long(22));
        assert!(
            slot.take_deliverable().is_none(),
            "only the latest survived the cycle"
        );
    }

    /// An error that arrives while a value is held by a pause drops that
    /// value: released at resume, it would follow the newer error.
    #[test]
    fn an_error_during_a_pause_drops_the_value_it_holds() {
        use epics_base_rs::error::eca::ECA_GETFAIL;
        let (tx, rx) = MonitorQueue::pair(4);
        rx.set_paused(true);
        tx.value(long_snap(5));
        tx.error(CaError::ServerError(ECA_GETFAIL));
        rx.set_paused(false);
        assert!(matches!(
            rx.take_deliverable(),
            Some(Err(CaError::ServerError(ECA_GETFAIL)))
        ));
        assert!(rx.take_raw().is_none(), "the held value was dropped");
    }

    /// A disconnect after the handle is gone queues nothing.
    #[test]
    fn a_disconnect_queues_nothing_once_the_handle_is_gone() {
        let (tx, rx) = MonitorQueue::pair(4);
        drop(rx);
        tx.error(CaError::Disconnected);
        tx.error(CaError::Disconnected);
        assert!(tx.queue().lock().items.is_empty());
    }

    /// A′ error policy: errors bypass pause — `take_deliverable` yields
    /// an `Err` from the error slot even while paused.
    #[test]
    fn paused_error_bypasses_gate() {
        let (tx, slot) = MonitorQueue::pair(0);
        slot.set_paused(true);
        tx.error(CaError::Disconnected);
        let got = slot.take_deliverable().expect("error must bypass pause");
        assert!(
            matches!(got, Err(CaError::Disconnected)),
            "the disconnect delivered while paused"
        );
    }

    /// A closed consumer is reported as gone on every route, a pause-held
    /// value included, and the record is left for the coordinator to cancel.
    #[test]
    fn a_closed_consumer_is_gone_on_every_route() {
        for paused in [false, true] {
            let mut reg = SubscriptionRegistry::new(Begun::default());
            let (tx, rx) = MonitorQueue::pair(2);
            rx.set_paused(paused);
            reg.add(slotted_record(tx));
            drop(rx);
            assert!(
                matches!(post_long(&mut reg, 1), MonitorDeliveryOutcome::ConsumerGone),
                "value, paused={paused}"
            );
            assert!(
                matches!(
                    reg.on_monitor_error(1, 192),
                    MonitorDeliveryOutcome::ConsumerGone
                ),
                "error, paused={paused}"
            );
            assert!(reg.get(1).is_some());
        }
    }

    /// Not paused, with room: a value is queued, and the one a resume
    /// releases is queued behind it and ahead of the next.
    #[test]
    fn values_with_room_are_queued_in_arrival_order() {
        let (tx, rx) = MonitorQueue::pair(4);
        assert!(
            matches!(tx.value(long_snap(1)), MonitorDeliveryOutcome::Delivered),
            "empty queue, not paused → queued"
        );
        rx.set_paused(true);
        tx.value(long_snap(2));
        rx.set_paused(false);
        assert!(matches!(
            tx.value(long_snap(3)),
            MonitorDeliveryOutcome::Delivered
        ));
        let values: Vec<_> = std::iter::from_fn(|| rx.take_raw())
            .map(|v| v.expect("Ok").value)
            .collect();
        assert_eq!(
            values,
            [
                EpicsValue::Long(1),
                EpicsValue::Long(2),
                EpicsValue::Long(3)
            ]
        );
    }

    /// A parked `recv` wakes for a queued update, and ends with `None` once
    /// the producer is gone and the FIFO is drained.
    #[epics_macros_rs::epics_test]
    async fn recv_wakes_for_an_update_and_ends_after_the_producer() {
        let (tx, rx) = MonitorQueue::pair(4);
        let mut parked = std::pin::pin!(rx.recv());
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        assert!(std::future::Future::poll(parked.as_mut(), &mut cx).is_pending());
        assert!(matches!(
            tx.value(long_snap(1)),
            MonitorDeliveryOutcome::Delivered
        ));
        let got = parked.await.expect("Some").expect("Ok");
        assert_eq!(got.value, EpicsValue::Long(1));
        tx.value(long_snap(2));
        drop(tx);
        assert_eq!(
            rx.recv()
                .await
                .expect("queued before the drop")
                .expect("Ok")
                .value,
            EpicsValue::Long(2)
        );
        assert!(rx.recv().await.is_none(), "producer gone, FIFO drained");
    }

    /// A reader parks on its waker once however often it polls, a write
    /// wakes it once, and a write while it is not parked wakes nobody.
    #[test]
    fn a_write_wakes_only_a_parked_reader() {
        use std::sync::atomic::AtomicUsize;
        struct Wakes(AtomicUsize);
        impl std::task::Wake for Wakes {
            fn wake(self: Arc<Self>) {
                self.0.fetch_add(1, Ordering::SeqCst);
            }
        }
        let wakes = Arc::new(Wakes(AtomicUsize::new(0)));
        let waker = Waker::from(wakes.clone());
        let mut cx = Context::from_waker(&waker);
        let woken = || wakes.0.load(Ordering::SeqCst);
        let (tx, rx) = MonitorQueue::pair(4);

        assert!(rx.poll_recv(&mut cx).is_pending());
        assert!(rx.poll_recv(&mut cx).is_pending());
        assert_eq!(
            Arc::strong_count(&wakes),
            3,
            "one waker kept, not one per poll"
        );
        tx.value(long_snap(1));
        assert_eq!(woken(), 1, "the parked reader is woken");
        tx.value(long_snap(2));
        assert_eq!(woken(), 1, "a reader not parked again is not woken");
        for want in [1, 2] {
            let Poll::Ready(Some(Ok(got))) = rx.poll_recv(&mut cx) else {
                panic!("queued values are taken in order");
            };
            assert_eq!(got.value, EpicsValue::Long(want));
        }
        assert!(rx.poll_recv(&mut cx).is_pending());
        assert_eq!(
            Arc::strong_count(&wakes),
            3,
            "parked again on the waker it kept"
        );
        drop(tx);
        assert_eq!(woken(), 2, "the producer's end wakes the parked reader");
        assert!(matches!(rx.poll_recv(&mut cx), Poll::Ready(None)));
    }

    /// A value a pause holds when the producer goes is never delivered:
    /// `recv` ends with `None` and stays ended across a resume.
    #[epics_macros_rs::epics_test]
    async fn a_held_value_never_follows_the_end() {
        let (tx, rx) = MonitorQueue::pair(4);
        rx.set_paused(true);
        tx.value(long_snap(1));
        drop(tx);
        assert!(rx.recv().await.is_none(), "producer gone, nothing queued");
        rx.set_paused(false);
        assert!(rx.recv().await.is_none(), "the end stays the end");
    }

    /// Without a native-type change, an auto-derived type stays locked
    /// to its first-connect value (the established reconnect behaviour).
    #[test]
    fn auto_derived_type_stable_without_native_change() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (rec, _cb_rx) = record(1, 100, derived(None));
        reg.add(rec);
        let (tx, mut rx) = mpsc::unbounded_channel();

        let (restored, _) = reg.restore_for_channel(
            100,
            7,
            DbFieldType::Short,
            1,
            false,
            addr(),
            &circuit(crate::protocol::CA_MINOR_VERSION),
            false,
            &tx,
        );
        assert_eq!(restored, 1);
        // No `-#` cap → count is autosize (0); type derives to 15.
        assert_eq!(drained_type(&mut rx), (15, 0));

        reg.subscriptions.get_mut(&1).unwrap().needs_restore = true;
        let (restored, _) = reg.restore_for_channel(
            100,
            8,
            DbFieldType::Double,
            3,
            false,
            addr(),
            &circuit(crate::protocol::CA_MINOR_VERSION),
            false,
            &tx,
        );
        assert_eq!(restored, 1);
        // native_changed = false → type stays at the first-connect value;
        // count stays autosize (0).
        assert_eq!(drained_type(&mut rx), (15, 0));
    }

    type CallLog = Arc<StdMutex<Vec<(u32, CaResult<i32>)>>>;

    /// A channel whose deliveries run where they are queued.
    fn inline_channel() -> ConnEventsView {
        crate::client::state::ConnEvents::new(
            16,
            256,
            crate::client::callbacks::CallbackLane::inline(),
        )
        .0
        .view()
    }

    fn callback_record(subid: u32, log: &CallLog) -> (SubscriptionRecord, Arc<AtomicBool>) {
        let gone = Arc::new(AtomicBool::new(false));
        let log = log.clone();
        let callback = move |msg: CaResult<Snapshot>| {
            let msg = msg.map(|snap| match snap.value {
                EpicsValue::Long(v) => v,
                other => panic!("unexpected value {other:?}"),
            });
            log.lock().unwrap().push((subid, msg));
        };
        let consumer = Consumer::callback(Box::new(callback), gone.clone(), &inline_channel(), 8);
        (long_record(subid, consumer), gone)
    }

    fn logged(log: &CallLog) -> Vec<(u32, i32)> {
        log.lock()
            .unwrap()
            .iter()
            .map(|(subid, msg)| (*subid, *msg.as_ref().expect("value")))
            .collect()
    }

    /// Each update is queued for its callback before `on_monitor_data`
    /// returns, so the callbacks of different subscriptions run in wire
    /// order.
    #[test]
    fn callbacks_run_in_wire_order_across_subscriptions() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let log = CallLog::default();
        let (a, _) = callback_record(1, &log);
        let (b, _) = callback_record(2, &log);
        reg.add(a);
        reg.add(b);
        let mut expected = Vec::new();
        for (subid, v) in [(1, 1), (2, 10), (1, 2), (2, 11)] {
            assert!(matches!(
                post_long_to(&mut reg, subid, v),
                MonitorDeliveryOutcome::Delivered
            ));
            expected.push((subid, v));
            assert_eq!(logged(&log), expected);
        }
    }

    /// A dropped `CallbackMonitor` is gone on every route and its callback
    /// is never called again, a disconnect included.
    #[test]
    fn a_gone_callback_is_never_called() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let log = CallLog::default();
        let (rec, gone) = callback_record(1, &log);
        reg.add(rec);
        gone.store(true, Ordering::Release);
        assert!(matches!(
            post_long(&mut reg, 1),
            MonitorDeliveryOutcome::ConsumerGone
        ));
        assert!(matches!(
            reg.on_monitor_error(1, 192),
            MonitorDeliveryOutcome::ConsumerGone
        ));
        reg.mark_disconnected(&[100]);
        assert!(log.lock().unwrap().is_empty());
    }

    /// A panicking callback is gone instead of unwinding through the lane,
    /// is not called again, and its next update cancels it.
    #[test]
    fn a_panicking_callback_is_gone() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let calls = Arc::new(AtomicU32::new(0));
        let gone = Arc::new(AtomicBool::new(false));
        let counted = calls.clone();
        reg.add(long_record(
            1,
            Consumer::callback(
                Box::new(move |_| {
                    counted.fetch_add(1, Ordering::Relaxed);
                    panic!("callback bug");
                }),
                gone.clone(),
                &inline_channel(),
                8,
            ),
        ));
        assert!(matches!(
            post_long(&mut reg, 1),
            MonitorDeliveryOutcome::Delivered
        ));
        assert!(gone.load(Ordering::Acquire));
        assert!(matches!(
            post_long(&mut reg, 2),
            MonitorDeliveryOutcome::ConsumerGone
        ));
        assert_eq!(calls.load(Ordering::Relaxed), 1);
    }

    /// A disconnect's connection events follow the callbacks queued before
    /// them and the `Disconnected` it hands each callback, as libca runs
    /// them all under its callback lock (`nciu.cpp:168-177`): a callback
    /// still busy sees no event announced ahead of its own.
    #[epics_macros_rs::epics_test]
    async fn a_disconnect_is_announced_after_its_callbacks() {
        use crate::channel::AccessRights;
        use crate::client::callbacks::CallbackThread;
        use crate::client::state::{ChannelInner, ConnEvents, ConnectionEvent, Link};
        use fact_budget::FACT_BUDGET;

        let reactor = epics_base_rs::runtime::task::Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();
        let (open, gate) = std::sync::mpsc::channel::<()>();
        let log = Arc::new(StdMutex::new(Vec::new()));
        let calls = log.clone();
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let (conn_tx, mut conn_rx) = ConnEvents::new(16, 256, lane.clone());
        reg.add(long_record(
            1,
            Consumer::callback(
                Box::new(move |msg: CaResult<Snapshot>| {
                    if msg.is_ok() {
                        let _ = gate.recv_timeout(FACT_BUDGET);
                    }
                    calls.lock().unwrap().push(msg.map(|snap| snap.value));
                }),
                Arc::default(),
                &conn_tx.view(),
                8,
            ),
        ));
        let mut channels = crate::client::Channels::from([(
            100,
            ChannelInner {
                cid: 100,
                pv_name: "TEST:PV".into(),
                priority: 0,
                link: Link::connected(DbFieldType::Double, CircuitIo::new()),
                sid: 7,
                last_native: Some(DbFieldType::Double),
                element_count: 1,
                server_addr: Some(addr()),
                access_rights: AccessRights {
                    read: true,
                    write: true,
                },
                conn_tx,
                connections: 0,
                last_connected_at: None,
            },
        )]);
        let snapshots: crate::client::types::ChannelSnapshots = Arc::new(dashmap::DashMap::new());
        channels
            .get_mut(&100)
            .unwrap()
            .announce_connected(&snapshots, None);
        for _ in 0..2 {
            epics_base_rs::runtime::task::timeout(FACT_BUDGET, conn_rx.recv())
                .await
                .expect("the connect is sent")
                .expect("event");
        }

        post_long(&mut reg, 1);
        crate::client::disconnect_channels(
            &mut channels,
            &mut reg,
            &snapshots,
            &lane,
            crate::client::DisconnectKind::CircuitGone,
            |_| true,
        );
        assert!(
            conn_rx.try_recv().is_err(),
            "announced while the callback of the update before it ran"
        );

        open.send(()).unwrap();
        let event = epics_base_rs::runtime::task::timeout(FACT_BUDGET, conn_rx.recv())
            .await
            .expect("announced")
            .expect("event");
        assert_eq!(event, ConnectionEvent::Disconnected);
        let log = log.lock().unwrap();
        assert!(
            matches!(
                log.as_slice(),
                [Ok(EpicsValue::Long(1)), Err(CaError::Disconnected)]
            ),
            "announced before the callback had its disconnect: {log:?}"
        );
    }

    /// A callback that falls behind is handed what a handle's queue would
    /// hold: the updates queued with room, then the latest, not one call per
    /// update read.
    #[epics_macros_rs::epics_test]
    async fn a_callback_behind_coalesces_as_a_handle_does() {
        use crate::client::callbacks::CallbackThread;
        use fact_budget::FACT_BUDGET;
        const CAPACITY: usize = 4;

        let reactor = epics_base_rs::runtime::task::Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();
        let (open, gate) = std::sync::mpsc::channel::<()>();
        let log = Arc::new(StdMutex::new(Vec::new()));
        let calls = log.clone();
        let mut first = true;
        let mut reg = SubscriptionRegistry::new(Begun::default());
        reg.add(long_record(
            1,
            Consumer::callback(
                Box::new(move |msg: CaResult<Snapshot>| {
                    if std::mem::take(&mut first) {
                        let _ = gate.recv_timeout(FACT_BUDGET);
                    }
                    match msg.expect("value").value {
                        EpicsValue::Long(v) => calls.lock().unwrap().push(v),
                        other => panic!("unexpected value {other:?}"),
                    }
                }),
                Arc::default(),
                &crate::client::state::ConnEvents::new(16, 256, lane.clone())
                    .0
                    .view(),
                CAPACITY,
            ),
        ));
        for v in 0..10_000 {
            post_long(&mut reg, v);
        }
        open.send(()).unwrap();
        epics_base_rs::runtime::task::timeout(FACT_BUDGET, lane.drained())
            .await
            .expect("the lane drained");

        let log = log.lock().unwrap();
        assert!(log.len() <= CAPACITY + 2, "{} calls", log.len());
        assert_eq!(log.first(), Some(&0));
        assert_eq!(log.last(), Some(&9_999), "the latest is delivered");
        assert!(log.windows(2).all(|w| w[0] < w[1]), "{log:?}");
    }

    /// A handle's value read after its channel's reconnect is not handed
    /// over until the channel's receivers were sent the reconnect (I4).
    #[epics_macros_rs::epics_test]
    async fn a_value_waits_for_the_connection_events_before_it() {
        use crate::channel::AccessRights;
        use crate::client::callbacks::CallbackThread;
        use crate::client::state::ConnEvents;
        use fact_budget::FACT_BUDGET;

        let reactor = epics_base_rs::runtime::task::Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();
        let (open, gate) = std::sync::mpsc::channel::<()>();
        let (entered_tx, entered) = tokio::sync::oneshot::channel();
        lane.run(move || {
            let _ = entered_tx.send(());
            let _ = gate.recv_timeout(FACT_BUDGET);
        });
        entered.await.unwrap();
        let (conn, mut events) = ConnEvents::new(16, 256, lane);
        let view = conn.view();
        let (tx, rx) = MonitorQueue::on(&view, 4);
        let all = AccessRights {
            read: true,
            write: true,
        };
        view.lane()
            .announce(|s| s.connected(all, Some(DbFieldType::Long), 1));
        tx.value(long_snap(1));
        assert!(
            rx.take().is_pending(),
            "handed over before the connect was sent"
        );
        open.send(()).unwrap();
        let value = epics_base_rs::runtime::task::timeout(FACT_BUDGET, rx.recv())
            .await
            .expect("delivered once the connect was sent");
        assert!(matches!(value, Some(Ok(_))));
        assert!(events.try_recv().is_ok(), "the connect was sent first");
    }

    /// A reader dropped while its value waits for the reconnect before it
    /// gives up its waker at once, not once the reconnect is sent.
    #[epics_macros_rs::epics_test]
    async fn a_reader_dropped_while_its_value_waits_gives_up_its_waker() {
        use crate::channel::AccessRights;
        use crate::client::callbacks::CallbackThread;
        use crate::client::state::ConnEvents;
        use fact_budget::FACT_BUDGET;
        struct Task(std::sync::atomic::AtomicBool);
        impl std::task::Wake for Task {
            fn wake(self: Arc<Self>) {
                self.0.store(true, Ordering::SeqCst);
            }
        }

        let reactor = epics_base_rs::runtime::task::Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();
        let (open, gate) = std::sync::mpsc::channel::<()>();
        let (entered_tx, entered) = tokio::sync::oneshot::channel();
        lane.run(move || {
            let _ = entered_tx.send(());
            let _ = gate.recv_timeout(FACT_BUDGET);
        });
        entered.await.unwrap();
        let (conn, _events) = ConnEvents::new(16, 256, lane);
        let view = conn.view();
        let (tx, rx) = MonitorQueue::on(&view, 4);
        let all = AccessRights {
            read: true,
            write: true,
        };
        view.lane()
            .announce(|s| s.connected(all, Some(DbFieldType::Long), 1));
        tx.value(long_snap(1));
        let task = Arc::new(Task(std::sync::atomic::AtomicBool::new(false)));
        let waker = Waker::from(task.clone());
        assert!(rx.poll_recv(&mut Context::from_waker(&waker)).is_pending());
        drop(waker);
        drop(rx);
        assert_eq!(Arc::strong_count(&task), 1, "a waker outlives its reader");
        open.send(()).unwrap();
    }

    /// A waker that counts its wakes and signals each.
    struct Wakes {
        count: std::sync::atomic::AtomicUsize,
        woken: tokio::sync::Notify,
    }

    impl std::task::Wake for Wakes {
        fn wake(self: Arc<Self>) {
            self.count.fetch_add(1, Ordering::SeqCst);
            self.woken.notify_one();
        }
    }

    impl Wakes {
        fn new() -> Arc<Self> {
            Arc::new(Self {
                count: std::sync::atomic::AtomicUsize::new(0),
                woken: tokio::sync::Notify::new(),
            })
        }

        fn count(&self) -> usize {
            self.count.load(Ordering::SeqCst)
        }
    }

    /// The queues of one channel order their updates by arrival, an update
    /// merged under flow control standing where it arrived.
    #[test]
    fn arrivals_order_the_updates_of_a_channels_queues() {
        let channel = super::super::state::ConnEvents::new(
            1,
            256,
            super::super::callbacks::CallbackLane::inline(),
        )
        .0;
        let (a_tx, a_rx) = MonitorQueue::on(&channel.view(), 1);
        let (b_tx, b_rx) = MonitorQueue::on(&channel.view(), 4);
        for (tx, v) in [(&a_tx, 1), (&b_tx, 2), (&a_tx, 3), (&b_tx, 4), (&a_tx, 5)] {
            tx.value(long_snap(v));
        }
        let mut cx = Context::from_waker(Waker::noop());
        let mut take = |rx: &QueueRx| match rx.poll_arrival(&mut cx) {
            Poll::Ready(Some((arrival, Ok(snap)))) => (arrival, snap.value),
            _ => panic!("an update"),
        };
        let mut taken = [take(&a_rx), take(&a_rx), take(&b_rx), take(&b_rx)];
        taken.sort_by_key(|(arrival, _)| *arrival);
        assert_eq!(
            taken.map(|(_, value)| value),
            [1, 2, 4, 5].map(EpicsValue::Long),
            "5 merged into 3's place"
        );
    }

    /// A queue whose channel's connect is announced and held on its lane
    /// until `open` is sent, so a value written now waits for it (I4).
    async fn behind_a_held_connect() -> (
        crate::client::callbacks::CallbackThread,
        crate::client::state::ConnEvents,
        QueueTx,
        QueueRx,
        std::sync::mpsc::Sender<()>,
    ) {
        use crate::channel::AccessRights;
        use crate::client::callbacks::CallbackThread;
        use crate::client::state::ConnEvents;
        use fact_budget::FACT_BUDGET;

        let reactor = epics_base_rs::runtime::task::Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();
        let (open, gate) = std::sync::mpsc::channel::<()>();
        let (entered_tx, entered) = tokio::sync::oneshot::channel();
        lane.run(move || {
            let _ = entered_tx.send(());
            let _ = gate.recv_timeout(FACT_BUDGET);
        });
        entered.await.unwrap();
        let (conn, _events) = ConnEvents::new(16, 256, lane);
        let view = conn.view();
        let (tx, rx) = MonitorQueue::on(&view, 4);
        let all = AccessRights {
            read: true,
            write: true,
        };
        view.lane()
            .announce(|s| s.connected(all, Some(DbFieldType::Long), 1));
        (thread, conn, tx, rx, open)
    }

    /// A reader the send of its connect woke, and that took the value it
    /// waited for, is not woken again by the next write: it is no longer
    /// waiting.
    #[epics_macros_rs::epics_test]
    async fn a_reader_that_took_its_value_is_not_woken_by_the_next() {
        use fact_budget::FACT_BUDGET;
        let (_thread, _conn, tx, rx, open) = behind_a_held_connect().await;
        tx.value(long_snap(1));
        let wakes = Wakes::new();
        let waker = Waker::from(wakes.clone());
        let mut cx = Context::from_waker(&waker);
        let woken = wakes.woken.notified();
        assert!(rx.poll_recv(&mut cx).is_pending());
        open.send(()).unwrap();
        epics_base_rs::runtime::task::timeout(FACT_BUDGET, woken)
            .await
            .expect("woken by the connect's send");
        assert!(matches!(rx.poll_recv(&mut cx), Poll::Ready(Some(Ok(_)))));
        tx.value(long_snap(2));
        assert_eq!(wakes.count(), 1, "woken while it was not waiting");
    }

    /// A `recv` dropped while it waits for its value's connect leaves its
    /// task: neither the connect's send nor a later write wakes it.
    #[epics_macros_rs::epics_test]
    async fn a_cancelled_recv_is_not_woken() {
        let (thread, _conn, tx, rx, open) = behind_a_held_connect().await;
        tx.value(long_snap(1));
        let wakes = Wakes::new();
        let waker = Waker::from(wakes.clone());
        {
            let mut recv = std::pin::pin!(rx.recv());
            assert!(
                std::future::Future::poll(recv.as_mut(), &mut Context::from_waker(&waker))
                    .is_pending()
            );
        }
        open.send(()).unwrap();
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, thread.lane().drained())
            .await
            .expect("the lane drained");
        tx.value(long_snap(2));
        assert_eq!(wakes.count(), 0, "a cancelled recv's task was woken");
    }

    /// A handle's value read after a rights change is handed over while the
    /// change is still queued behind a busy callback: only connects and
    /// disconnects hold values (I4).
    #[epics_macros_rs::epics_test]
    async fn a_value_is_not_held_by_a_queued_rights_change() {
        use crate::channel::AccessRights;
        use crate::client::callbacks::CallbackThread;
        use crate::client::state::{Announce, ConnEvents};
        use fact_budget::FACT_BUDGET;

        let reactor = epics_base_rs::runtime::task::Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();
        let (conn, _events) = ConnEvents::new(16, 256, lane.clone());
        let view = conn.view();
        let (tx, rx) = MonitorQueue::on(&view, 4);
        let all = AccessRights {
            read: true,
            write: true,
        };
        view.lane()
            .announce(|s| s.connected(all, Some(DbFieldType::Long), 1));
        epics_base_rs::runtime::task::timeout(FACT_BUDGET, lane.drained())
            .await
            .expect("the connect was sent");
        let (open, gate) = std::sync::mpsc::channel::<()>();
        let (entered_tx, entered) = tokio::sync::oneshot::channel();
        lane.run(move || {
            let _ = entered_tx.send(());
            let _ = gate.recv_timeout(FACT_BUDGET);
        });
        entered.await.unwrap();
        view.lane().announce(|s| {
            s.after(Announce::Rights(AccessRights {
                read: false,
                write: false,
            }))
        });
        tx.value(long_snap(1));
        assert!(
            matches!(rx.take(), Poll::Ready(Some(Ok(_)))),
            "held by a rights change"
        );
        open.send(()).unwrap();
    }

    /// A callback takes a value read after a reconnect at once: the
    /// reconnect it would wait for is queued behind the callback (I4).
    #[epics_macros_rs::epics_test]
    async fn a_callback_takes_a_value_without_waiting_for_its_reconnect() {
        use crate::channel::AccessRights;
        use crate::client::callbacks::{CallbackLane, CallbackThread};
        use crate::client::state::ConnEvents;
        use fact_budget::FACT_BUDGET;

        let reactor = epics_base_rs::runtime::task::Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();
        let (open, gate) = std::sync::mpsc::channel::<()>();
        let (entered_tx, entered) = tokio::sync::oneshot::channel();
        lane.run(move || {
            let _ = entered_tx.send(());
            let _ = gate.recv_timeout(FACT_BUDGET);
        });
        entered.await.unwrap();
        let (conn, _events) = ConnEvents::new(16, 256, lane);
        let view = conn.view();
        let (tx, rx) = MonitorQueue::on(&view, 4);
        let all = AccessRights {
            read: true,
            write: true,
        };
        view.lane()
            .announce(|s| s.connected(all, Some(DbFieldType::Long), 1));
        tx.value(long_snap(1));
        let (took_tx, took) = std::sync::mpsc::channel();
        CallbackLane::inline().run(move || {
            let _ = took_tx.send(matches!(rx.take(), Poll::Ready(Some(Ok(_)))));
        });
        assert!(took.recv().unwrap(), "a callback waited for its reconnect");
        open.send(()).unwrap();
    }

    /// A disconnect calls a live callback with `Disconnected`, as libca's
    /// `disconnectAllIO` calls the subscription's exception path.
    #[test]
    fn disconnect_calls_the_callback_with_disconnected() {
        let mut reg = SubscriptionRegistry::new(Begun::default());
        let log = CallLog::default();
        let (rec, _gone) = callback_record(1, &log);
        reg.add(rec);
        reg.mark_disconnected(&[100]);
        let log = log.lock().unwrap();
        assert!(matches!(log.as_slice(), [(1, Err(CaError::Disconnected))]));
    }
}
