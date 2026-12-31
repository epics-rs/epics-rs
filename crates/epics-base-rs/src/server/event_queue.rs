//! The CA server monitor event queue — a port of C `dbEvent.c`'s
//! `event_user` / `event_que` / `evSubscrip` triple.
//!
//! # Why this exists as its own primitive
//!
//! The port used to model a monitor as a bounded `mpsc` channel plus a side
//! "coalesce slot" holding the newest event once the channel filled. That
//! shape cannot express C's queue, and three review rounds (R8-21, R8-22,
//! R8-23) found separate divergences that all trace back to it:
//!
//! * the slot's value means "newer than everything queued", so a consumer that
//!   finds it set has to discard the whole backlog — C instead replaces the
//!   monitor's *last* queued entry in place and keeps the earlier distinct
//!   ones (R8-22);
//! * the queue was per-subscription, so C's `nDuplicates` — a field of the
//!   *queue*, shared by every subscription attached to it — had no home, and
//!   the EVENTS_OFF drain gate was evaluated per subscription (R8-23).
//!
//! So the primitive here is C's, not a patched channel:
//!
//! * [`EventUser`] == C `event_user`: one per CA circuit (C: one per
//!   `db_init_events` client). Owns `flowCtrlMode` (EVENTS_OFF) and the chain
//!   of queues.
//! * [`EvQue`] == C `event_que`: a ring of `EVENTQUESIZE` entries shared by up
//!   to `EVENTQUESIZE/EVENTENTRIES - 1` subscriptions (the `quota` rule,
//!   `dbEvent.c:450-469`), carrying the queue-level `nDuplicates`.
//! * `SubQ` == C `evSubscrip`: `npend` (queued entry count), `nreplace`, and
//!   `pLastLog` — the entry a post *replaces* rather than appending.
//!
//! # Invariants (all enforced by [`EvQue`], the single owner)
//!
//! * MUST: `n_duplicates == Σ over subscriptions of max(0, npend - 1)`. Only
//!   the append branch of [`EventSink::post`] raises it and only
//!   `QueInner::release` lowers it — C `db_queue_event_log`
//!   (`dbEvent.c:837-839`) and `event_remove` (`dbEvent.c:542-558`).
//! * MUST: `n_one_place` is the number of subscriptions marked `one_place`, and
//!   each of them has one entry. The append branch of [`EventSink::post`] sets
//!   the mark with a first entry that gives way to the next like it, and clears
//!   it with a second entry; `QueInner::release` clears it with the last.
//! * MUST: `n_sharers` is the number of attached subscriptions that are
//!   `sharer`, which attach fixes. It moves where `quota` moves, so a cancelled
//!   one counts until its entries drain.
//! * MUST: the ring is C's `evque`: `used` entries from `getix`, each a
//!   [`PostLog`] and the slot it was posted to, made once at queue creation;
//!   `used == Σ npend` and a post writes into it, never allocates.
//! * MUST: `used < ring.len()` — the `quota` reservation is what guarantees
//!   the ring can never fill: past the replace threshold each attached
//!   subscription can add at most one more entry, and attachment is capped so
//!   that always fits (C asserts the free slot at `dbEvent.c:833`). A
//!   cancelled subscription keeps its slot and its quota until its entries
//!   drain (`dbEvent.c:601-640`, `:999-1002`).
//! * MUST: an entry's number is the place of its first post among all posts to
//!   its `event_user`, and it keeps it while later posts are taken into it. So
//!   a ring's entries stand in the order of their numbers.
//! * MUST: a subscription is reached through the slab slot its [`AttachId`]
//!   names, never by a search or a hash; a handle whose slot was freed and
//!   reused finds another `generation` there and is refused (C holds the
//!   `evSubscrip*`, `dbEvent.c:776`).
//! * MUST: a subscription's [`LogKind`] is fixed at attach, from the field's
//!   declaration — C `useValque` (`dbEvent.c:493-500`). A [`LogKind::Ref`]
//!   subscription's entries copy no value: the consumer reads the field at
//!   delivery, so a queued one is never stale and a second is never queued
//!   (`dbEvent.c:794-800`). That is what bounds the queue in **bytes**: a
//!   1 MiB waveform monitor costs one fixed-size entry, as in C. A value
//!   posted alone, which the field does not hold, takes that entry's place,
//!   so such a monitor holds at most one copy.
//!
//! # The two decisions, each in exactly one place
//!
//! * **Append or replace** — [`EventSink::post`], C `db_queue_event_log`
//!   (`dbEvent.c:812-852`): with an entry already queued for this monitor AND
//!   (`flowCtrlMode` OR the ring within `EVENTSPERQUE` of full OR the user
//!   behind and this monitor at the user's limit), overwrite `*pLastLog` in
//!   place; otherwise append and grow the ring.
//! * **Drain or suspend** — [`EventReader::recv`] / [`EventReader::try_recv`],
//!   C `event_read` (`dbEvent.c:932-1014`): suspend only while `flowCtrlMode &&
//!   nDuplicates == 0`; otherwise drain the queue to empty, for the circuit to
//!   the last entry posted before its pass began. Once started, that runs to its
//!   end without re-checking the gate (C's `while (evque[getix] != EVENTQEMPTY)`
//!   loop), which is what `draining` tracks for a monitor's own reader.
//!
//! Those two are the ONLY ways in and out of the queue: [`EvQue`] hands out no
//! mutating method of its own, so no caller can enqueue past the replace rule
//! or dequeue past the EVENTS_OFF gate.
//!
//! # Two consumers
//!
//! * [`EventUser::poll_next`] is C's `event_task`: one consumer per circuit
//!   taking the oldest entry of all its queues — the order the posts were queued
//!   in, across every monitor on the circuit. The CA server delivers through it.
//! * [`EventReader::recv`] takes one monitor's entries only. It is for an
//!   in-process consumer that owns its `EventUser`, where the queue holds one
//!   monitor and the two orders coincide.
//!
//! # Documented deviations from C
//!
//! * When a post replaces `*pLastLog`, or C's early-drop discards it, C frees
//!   the incoming or displaced field log and with it its `mask`. The port ORs
//!   that mask into the survivor so a class-narrowing consumer still learns
//!   which `DBE_*` classes changed since its last delivery (pre-existing
//!   deliberate deviation, 446e0d4a); the surviving *value* is C's.
//! * C's early-drop keeps the alarm and the time of the first post its entry
//!   stands for beside the value of the last one: an alarm that is over stays
//!   shown. Here the entry has those of the last post (`LogSource::over`).
//! * The early-drop raises no `nreplace`, as in C, but the port counts it in
//!   [`EvQue::ncollapse`] so an operator can see a by-reference monitor
//!   shedding posts.
//! * A per-monitor [`EventReader`] on a shared queue may take its oldest
//!   entry from behind the ring's head; the entries ahead of it move up one
//!   place, so the ring stays contiguous. C has one reader per queue.
//! * C's `event_task` reads one queue after the other, each until it is empty
//!   (`dbEvent.c:952`, `:1056-1061`): with more monitors than a queue holds a post
//!   overtakes an older one, and a queue filled as fast as it is read keeps the
//!   others waiting for good. Here the queues of one `event_user` are read as one
//!   ring. What EVENTS_OFF withholds therefore begins with the first post after
//!   the pass began, not with the queue's next emptiness.
//! * C asks at each post whether the ring has room. A place freed in a full ring
//!   goes to whoever posts next, and a ring with few monitors is never full: the
//!   first posters and the last ring take what the others lose. Here one full
//!   ring makes its `event_user` behind until its reader finds nothing to take,
//!   and the monitors of a user that is behind have one limit, by which none of
//!   its rings stays full: from three entries, where all those of a ring have
//!   some, to C's for a monitor alone on its ring.

use crate::runtime::sync::{
    CMutex, PinnedPriorityInheritanceMutex, PriorityInheritanceMutex as Mutex,
    PriorityInheritanceMutexGuard, UnlistedPriorityInheritanceMutex,
};
use std::pin::Pin;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};

use crate::runtime::sync::Arc;
use crate::runtime::turn;
use crate::server::pv::{LogData, LogParts, MonitorEvent, PostLog};
use crate::server::recgbl::EventMask;
use crate::server::record::{FieldDesc, Special};
use crate::sync::{RetireGuard, RetiringSwap};
use crate::types::EpicsValue;

/// C `EVENTENTRIES` (`dbEvent.c:62`) — ring entries reserved per attached
/// subscription.
pub const EVENT_ENTRIES: usize = 4;

/// C `EVENTSPERQUE` (`dbEvent.c:61`) — the ring-space threshold at or below
/// which a post replaces the monitor's last entry instead of appending, sized
/// by C from the Ethernet MTU. Operators scale the queue with
/// `EPICS_CAS_MAX_EVENTS_PER_CHAN`, set once by [`configure_events_per_que`];
/// until then, and in a process that starts no CA server, it is C's 36,
/// giving C's 144-entry ring. A queue keeps the size it was created with.
pub fn events_per_que() -> usize {
    EVENTS_PER_QUE.load(Ordering::Relaxed)
}

static EVENTS_PER_QUE: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(36);

/// Read and clamp `EPICS_CAS_MAX_EVENTS_PER_CHAN` once per process. The CA
/// server calls it on its way up, where `rsrv_init` reads and reports
/// `EPICS_CA_MAX_ARRAY_BYTES` (`caservertask.c:510-530`), so neither the read
/// nor the report runs on the attach path under a record's lock.
pub fn configure_events_per_que() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| {
        let raw = crate::runtime::env::get_lossy("EPICS_CAS_MAX_EVENTS_PER_CHAN");
        EVENTS_PER_QUE.store(events_per_que_from(raw.as_deref()), Ordering::Relaxed);
    });
}

/// Every value outside `EVENT_ENTRIES..=MAX_EVENTS_PER_QUE` is replaced and
/// said so, in the shape of C's `EPICS_CA_MAX_ARRAY_BYTES` lines; both bounds
/// are constants, so each line is a literal.
fn events_per_que_from(raw: Option<&str>) -> usize {
    const _: () = assert!(EVENT_ENTRIES == 4 && MAX_EVENTS_PER_QUE == 65535);
    let Some(raw) = raw.filter(|v| !v.is_empty()) else {
        return 36;
    };
    let (n, line) = match raw.trim().parse::<usize>() {
        Err(_) => (
            36,
            "CAS: EPICS_CAS_MAX_EVENTS_PER_CHAN was not a positive integer\n",
        ),
        Ok(n) if n < EVENT_ENTRIES => (
            EVENT_ENTRIES,
            "CAS: EPICS_CAS_MAX_EVENTS_PER_CHAN was rounded up to 4\n",
        ),
        Ok(n) if n > MAX_EVENTS_PER_QUE => (
            MAX_EVENTS_PER_QUE,
            "CAS: EPICS_CAS_MAX_EVENTS_PER_CHAN was rounded down to 65535\n",
        ),
        Ok(n) => return n,
    };
    crate::runtime::log::errlog_printf(line);
    n
}

/// A queue holds at most `events_per_que()` monitors, each in a slot an
/// [`AttachId`] names in 16 bits.
pub const MAX_EVENTS_PER_QUE: usize = u16::MAX as usize;

/// C `EVENTQUESIZE` (`dbEvent.c:63`) — total ring entries in one queue.
pub fn event_que_size() -> usize {
    EVENT_ENTRIES * events_per_que()
}

/// C `event_user::flowCtrlMode` (`dbEvent.c:101`) — the circuit-wide EVENTS_OFF
/// flag — `ppendsem`, the one wakeup of the circuit consumer, and the numbers of
/// its entries. Held behind its own `Arc` so an [`EvQue`] can reach them without a
/// back-pointer to the [`EventUser`] that owns the chain.
#[derive(Debug)]
struct FlowCtrl {
    /// [`Self::EVENTS_OFF`], and above it the limit of a user that is behind: a
    /// monitor with as many queued entries has its last one replaced. Zero while
    /// it is not. One word, for the one load of a post.
    mode: AtomicUsize,
    /// The last number given, to an entry of any of the queues or to a mark
    /// behind all of them.
    numbered: AtomicU64,
    /// Unlisted: C's `ppendsem` is an `epicsEvent` (`dbEvent.c:314`), whose
    /// mutex is `osdPosixMutexInit`'s (`posix/osdEvent.c:54`) and is not on
    /// `epicsMutexShowAll`'s list.
    ppendsem: UnlistedPriorityInheritanceMutex<Pend>,
}

/// What `ppendsem` guards: the consumer's parked waker, and which queues it
/// has something to take from.
#[derive(Debug, Default)]
struct Pend {
    /// The parked waker of this `event_user`'s one consumer — the circuit's
    /// [`EventUser::poll_next`], or the sole reader of an in-process
    /// subscription's private user. One slot for the whole chain, so a burst
    /// touching several queues wakes the consumer once, and a wake moves the
    /// waker out rather than freeing a list.
    waker: Option<std::task::Waker>,
    /// Bit `at` is set while the queue at chain place `at` is
    /// [`QueInner::listed`], and changes only with it, under that queue's
    /// lock. Sized as the chain grows, so a post never allocates.
    listed: Vec<u64>,
}

impl Pend {
    /// Park `cx`, returning the waker it displaces: the last waker of a task
    /// drops its future, so the caller drops it after its locks.
    fn park(&mut self, cx: &std::task::Context<'_>) -> Option<std::task::Waker> {
        if self.waker.as_ref().is_some_and(|w| w.will_wake(cx.waker())) {
            return None;
        }
        self.waker.replace(cx.waker().clone())
    }

    fn hold(&mut self, ques: usize) {
        let words = ques.div_ceil(64);
        if self.listed.len() < words {
            self.listed.resize(words, 0);
        }
    }

    fn set(&mut self, at: usize, on: bool) {
        let bit = 1 << (at % 64);
        if on {
            self.listed[at / 64] |= bit;
        } else {
            self.listed[at / 64] &= !bit;
        }
    }

    /// The listed places.
    fn places(&self) -> impl Iterator<Item = usize> + '_ {
        self.listed.iter().enumerate().flat_map(|(word, &bits)| {
            let mut rest = bits;
            std::iter::from_fn(move || {
                let at = (rest != 0).then(|| word * 64 + rest.trailing_zeros() as usize)?;
                rest &= rest - 1;
                Some(at)
            })
        })
    }
}

impl FlowCtrl {
    /// Changed only under the chain lock: a pass begins with it on, or with
    /// everything listed again that it withheld.
    const EVENTS_OFF: usize = 1;

    fn new() -> Arc<Self> {
        Arc::new(Self {
            mode: AtomicUsize::new(0),
            numbered: AtomicU64::new(0),
            ppendsem: UnlistedPriorityInheritanceMutex::new(Pend::default()),
        })
    }

    fn is_on(&self) -> bool {
        self.mode.load(Ordering::Acquire) & Self::EVENTS_OFF != 0
    }

    /// Whether a post in `mode` replaces the last of its monitor's `npend`
    /// entries, whatever room the queue has.
    fn replaces(mode: usize, npend: usize) -> bool {
        mode != 0 && (mode & Self::EVENTS_OFF != 0 || npend >= mode >> 1)
    }

    /// A post found its queue with no room for a second entry of its monitor.
    /// The user is behind until a reader finds nothing to take: one that has
    /// seen this queue empty, under the lock the post holds.
    #[cold]
    fn fall_behind(&self, q: &QueInner) {
        self.lower(q, true);
    }

    /// A post gave its monitor a first entry, or a second to one that had one
    /// place. If a reader found nothing to take since the post read the mode, the
    /// user is behind no more and stays so.
    #[cold]
    fn divide(&self, q: &QueInner) {
        self.lower(q, false);
    }

    /// The queues of the user have one limit, the least of theirs: with two, the
    /// monitors of one would take what those of the other lose.
    fn lower(&self, q: &QueInner, begins: bool) {
        let Some(limit) = q.limit() else {
            return;
        };
        let _ = self
            .mode
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |mode| {
                let lowers = match mode >> 1 {
                    0 => begins,
                    held => limit < held,
                };
                lowers.then_some(limit << 1 | mode & Self::EVENTS_OFF)
            });
    }

    /// A reader found nothing to take.
    fn caught_up(&self) {
        if self.mode.load(Ordering::Relaxed) > Self::EVENTS_OFF {
            self.mode.fetch_and(Self::EVENTS_OFF, Ordering::Relaxed);
        }
    }

    /// The number of a post, taken under its queue's lock and before the queue
    /// is listed, or of a mark behind every post made before.
    fn number(&self) -> u64 {
        self.numbered.fetch_add(1, Ordering::Relaxed) + 1
    }

    fn ppendsem(&self) -> PriorityInheritanceMutexGuard<'_, Pend> {
        self.ppendsem.lock()
    }
}

/// One producer's run of posts — C's `db_post_events` calls made under one
/// `dbScanLock` — whose readers are woken once, when it drops, after its last
/// post. [`EventSink::post_in`] is the only way to post into one, so a post is
/// always followed by its wake.
///
/// The queues it made non-empty — C's `firstEventFlag` — are chained through themselves
/// (`QueInner::burst_next`), so a burst allocates nothing, and woken in the
/// order they were chained: C signals each at its post. A queue already
/// in another producer's burst stays there: that burst's drop wakes it, after
/// this post.
#[derive(Default)]
pub struct PostBurst {
    head: Option<Pin<Arc<EvQue>>>,
    tail: Option<Pin<Arc<EvQue>>>,
}

impl PostBurst {
    pub fn new() -> Self {
        Self::default()
    }

    /// Chain `que`, which its post has just marked `in_burst`. Called with
    /// no queue's lock held, so taking the tail's nests no lock.
    fn push(&mut self, que: &Pin<Arc<EvQue>>) {
        match self.tail.replace(que.clone()) {
            Some(tail) => tail.lock().burst_next = Some(que.clone()),
            None => self.head = Some(que.clone()),
        }
    }

    #[inline(never)]
    fn wake_chain(&mut self) {
        self.tail = None;
        while let Some(que) = self.head.take() {
            self.head = {
                let mut q = que.lock();
                q.in_burst = false;
                q.burst_next.take()
            };
            que.wake_readers();
        }
    }
}

/// Most bursts post nothing — a put to a field no one monitors — and their
/// drop is inlined down to this test.
impl Drop for PostBurst {
    #[inline]
    fn drop(&mut self) {
        if self.head.is_some() {
            self.wake_chain();
        }
    }
}

/// What [`EventSink::post`] did, for the caller to account for. The queue
/// applies every change to its own state itself (it is the single owner); this
/// reports the part that lives outside it — the dropped-monitor-event counter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PostOutcome {
    /// C append branch (`dbEvent.c:832-852`): the event took a new ring entry.
    /// `first_event` mirrors C's `firstEventFlag` — the ring was empty before
    /// this post.
    Appended { first_event: bool },
    /// C replace branch (`dbEvent.c:812-827`): the monitor already had an entry
    /// queued and a condition of "Append or replace" (module docs) held, or one
    /// of two latest-only logs holds a value, so `*pLastLog` was overwritten.
    /// The displaced value is never delivered — one lost monitor event (C
    /// `nreplace`).
    Replaced,
    /// C early-drop branch (`dbEvent.c:794-800`): this monitor's last entry
    /// and the post both read the field at delivery, so no value is lost.
    /// Not counted in `nreplace` — C does not count it either.
    Collapsed,
    /// The subscription is gone (reader dropped, or never attached). Nothing was
    /// queued — the `mpsc::Sender::try_send`-on-closed-channel case.
    Closed,
}

/// One subscription, unique for the life of the process, and the slab slot
/// its queue holds it in — C's `evSubscrip*`. Never the client's
/// subscription id, which a client may reuse — and a record's subscriber list
/// holds every circuit's — while the earlier slot still drains. `generation`
/// is what refuses a handle whose slot has since been reused. It is drawn
/// process-wide, not per slot: every circuit's first queue has a slot 0, and
/// a record's subscriber list removes by this id across circuits. Two live
/// ids are distinct unless one outlives 2^48 (2.8e14) later attaches, when
/// the 48-bit generation wraps onto it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct AttachId(u64);

static NEXT_GENERATION: AtomicU64 = AtomicU64::new(0);

impl AttachId {
    const SLOT_BITS: u32 = 16;

    fn new(generation: u64, slot: u16) -> Self {
        Self((generation << Self::SLOT_BITS) | u64::from(slot))
    }

    fn slot(self) -> u16 {
        self.0 as u16
    }

    /// The shift drops the bits past 48, so the generation wraps without
    /// reaching the slot.
    fn next_generation() -> u64 {
        NEXT_GENERATION.fetch_add(1, Ordering::Relaxed)
    }
}

/// C `useValque` (`dbEvent.c:493-500`): whether a subscription's entries copy
/// the value, decided once at attach from the field's declaration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogKind {
    /// One element, not `SPC_DBADDR`, no wider than `union native_value`:
    /// each entry holds its scalar.
    Val,
    /// Anything else: an entry holds no value, the consumer reads the field.
    Ref,
}

impl LogKind {
    /// C's test on the record field `field` declares. A record type with no
    /// field table declares its fields by the value they store (`stored`).
    pub fn of_field(
        field: Option<&'static FieldDesc>,
        stored: impl FnOnce() -> Option<EpicsValue>,
    ) -> Self {
        match field {
            Some(fd)
                if fd.special != Special::DbAddr
                    && fd.dbf_type.element_size() <= crate::types::NATIVE_VALUE_BYTES =>
            {
                Self::Val
            }
            Some(_) => Self::Ref,
            None => stored().map_or(Self::Ref, |v| Self::of_value(&v)),
        }
    }

    /// A simple PV, whose declaration is its value.
    pub fn of_value(value: &EpicsValue) -> Self {
        if value.queues_by_value() {
            Self::Val
        } else {
            Self::Ref
        }
    }
}

/// C `evSubscrip` — one subscription's state inside a queue.
struct SubQ {
    /// The handle this slot was attached under.
    id: AttachId,
    /// The client's id for this monitor, which its frames carry.
    sid: u32,
    kind: LogKind,
    /// C `npend` — this monitor's entries in the ring.
    npend: usize,
    /// C `pLastLog`: the ring index of this monitor's newest entry, while
    /// `npend > 0`.
    last: usize,
    /// Counted in [`QueInner::n_one_place`].
    one_place: bool,
    /// Counted in [`QueInner::n_sharers`]: a monitor by value, and not of
    /// DBE_PROPERTY alone.
    sharer: bool,
    /// C `nreplace` — posts that overwrote `*pLastLog`.
    nreplace: u64,
    /// Posts absorbed by C's early-drop, which keeps no counter of its own.
    ncollapse: u64,
    /// [`SubQ::PRODUCER_GONE`] and [`SubQ::READER_GONE`]; a post is accepted
    /// only while it is 0, one test on the cycle path.
    gone: u8,
    /// [`EventUser::poll_next`] has reported this monitor's end of stream.
    end_reported: bool,
    /// C `user_sub`/`user_arg`, fixed at attach as `db_add_event` fixes them:
    /// handed to the circuit consumer with each entry. `None` once the reader
    /// is gone, as C's `user_sub` is then: it can own the PV, whose list can
    /// still hold this queue.
    context: Option<DeliveryContext>,
}

impl SubQ {
    /// The producer row (`EventSink`) is closed: no further posts land. The
    /// reader still drains what is queued and then sees end-of-stream, exactly
    /// as an `mpsc::Receiver` does when the last `Sender` drops.
    const PRODUCER_GONE: u8 = 1;
    /// The reader (`EventReader`) is gone (C `user_sub == NULL`): posts are
    /// refused, its entries are dropped as the ring drains, and the slot is
    /// freed after the last.
    const READER_GONE: u8 = 2;

    fn producer_gone(&self) -> bool {
        self.gone & Self::PRODUCER_GONE != 0
    }

    fn reader_gone(&self) -> bool {
        self.gone & Self::READER_GONE != 0
    }

    fn new(
        id: AttachId,
        sid: u32,
        kind: LogKind,
        mask: EventMask,
        context: DeliveryContext,
    ) -> Self {
        let updates = EventMask::VALUE | EventMask::LOG | EventMask::ALARM;
        Self {
            id,
            sid,
            kind,
            npend: 0,
            last: 0,
            one_place: false,
            sharer: kind == LogKind::Val && mask.intersects(updates),
            nreplace: 0,
            ncollapse: 0,
            gone: 0,
            end_reported: false,
            context: Some(context),
        }
    }

    /// C `pevent->user_sub = NULL`: the reader is gone, and its context with
    /// it.
    fn end_reader(&mut self) -> Option<DeliveryContext> {
        self.gone |= Self::READER_GONE;
        self.context.take()
    }
}

/// One ring entry: C's `evque[i]` and the `valque[i]` it points at.
struct Entry {
    id: AttachId,
    /// [`FlowCtrl::number`] of the post that appended it.
    number: u64,
    log: PostLog,
}

/// Ring index `i` of a `size`-entry ring, for any `i < 2 * size`: no divide
/// on the post path.
fn wrap(i: usize, size: usize) -> usize {
    debug_assert!(i < 2 * size);
    if i >= size { i - size } else { i }
}

/// What a post writes into its ring slot: a [`LogParts`] the slot's log is
/// built from in place, or a log a pre chain already made.
pub(crate) trait LogSource {
    fn value(&self) -> &LogData;
    /// Make a copied scalar a reference.
    fn drop_val(&mut self);
    /// The log, its mask widened by `also`.
    fn into_log_or(self, also: EventMask) -> PostLog;

    /// Put this post in the place of `held`, a log read at delivery and not
    /// delivered yet: the marks are this post's, the classes those of both,
    /// and it is an echo only if both posts are.
    #[inline]
    fn over(self, held: &mut PostLog)
    where
        Self: Sized,
    {
        let (mask, origin) = (held.mask(), held.origin);
        *held = self.into_log_or(mask);
        if held.origin != origin {
            held.origin = 0;
        }
    }
}

impl LogSource for PostLog {
    fn value(&self) -> &LogData {
        PostLog::value(self)
    }
    fn drop_val(&mut self) {
        if matches!(self.value, LogData::Val(_)) {
            self.value = LogData::Ref;
        }
    }
    fn into_log_or(mut self, also: EventMask) -> PostLog {
        self.set_mask_or(also);
        self
    }
}

impl LogSource for LogParts<'_> {
    fn value(&self) -> &LogData {
        &self.value
    }
    fn drop_val(&mut self) {
        if matches!(self.value, LogData::Val(_)) {
            self.value = LogData::Ref;
        }
    }
    #[inline]
    fn into_log_or(mut self, also: EventMask) -> PostLog {
        self.mask |= also;
        self.into_log()
    }
}

/// The queue's mutable state. Everything here moves under one lock — C's
/// `LOCKEVQUE`.
struct QueInner {
    /// C `evque`/`valque`, `size` entries made at queue creation; `used` of
    /// them from `getix` are occupied, oldest first.
    ring: Box<[Option<Entry>]>,
    getix: usize,
    used: usize,
    /// C `event_que::nDuplicates` (`dbEvent.c:80`) — entries queued beyond the
    /// first for their monitor, summed over every subscription attached HERE.
    /// This is what makes a duplicate on subscription B unblock the drain of
    /// subscription A's entry under EVENTS_OFF.
    n_duplicates: usize,
    /// Monitors whose one entry gives way to their next post, as that of an
    /// array does ([`LogData::latest_only`]).
    n_one_place: usize,
    /// Monitors that can come to need several places: while they are more than
    /// those that wait, of any kind, a share is held back for one of them.
    n_sharers: usize,
    /// C `event_read`'s drain loop is in flight in a monitor's own reader: it
    /// does not re-consult `flowCtrlMode` per entry, and ends with the queue
    /// empty.
    draining: bool,
    /// This queue is on a [`PostBurst`]'s chain, owed one wake.
    in_burst: bool,
    /// The circuit consumer may have something to take here: an entry, or an
    /// end to report. Set by whatever gives it one, cleared only by that
    /// consumer once it finds none it may take, so a pass skips the rest.
    listed: bool,
    /// The next queue on that chain.
    burst_next: Option<Pin<Arc<EvQue>>>,
    /// C's `evSubscrip`s attached here, each in the slot its handles name.
    /// Sized at queue creation for the quota's monitor cap, so neither attach
    /// nor detach allocates, and never moved: [`EvQue::slab`] is its address.
    subs: Box<[Option<SubQ>]>,
    /// Slots free for the next attach.
    free: Vec<u16>,
    /// C `event_que::quota` (`dbEvent.c:79`) — ring entries reserved by the
    /// subscriptions attached here, `EVENT_ENTRIES` each. A subscription may
    /// attach while `quota < size - EVENT_ENTRIES` (`dbEvent.c:453`); this is
    /// what caps a queue at `size / EVENT_ENTRIES - 1` monitors and guarantees
    /// the ring cannot fill.
    quota: usize,
    size: usize,
    /// How many queued entries make a post replace its monitor's last one: C
    /// `ringSpace <= EVENTSPERQUE`.
    replace_from: usize,
    /// Subscriptions whose producer is gone and whose end is not reported
    /// yet: [`Self::take_ended`] scans the slab only while this is nonzero,
    /// not on every empty poll.
    unreported_ends: usize,
}

impl QueInner {
    /// The live subscription `id` names, or `None` once its slot was freed —
    /// even if another subscription has taken the slot since.
    fn sub(&self, id: AttachId) -> Option<&SubQ> {
        self.subs[usize::from(id.slot())]
            .as_ref()
            .filter(|s| s.id == id)
    }

    fn sub_mut(&mut self, id: AttachId) -> Option<&mut SubQ> {
        self.subs[usize::from(id.slot())]
            .as_mut()
            .filter(|s| s.id == id)
    }

    /// The ring index `k`, at most the ring's length, entries past `getix`.
    fn ix(&self, k: usize) -> usize {
        wrap(self.getix + k, self.ring.len())
    }

    /// The entries each monitor may have while the user is behind: the places
    /// below `replace_from`, for the monitors that have an entry and, while there
    /// are more than those in `n_sharers`, for one more, so that the next to be
    /// posted to twice finds room for both. It may not beside a flood of
    /// DBE_PROPERTY posts or of copies a filter made: those wait and are not
    /// in `n_sharers`, so they can take that share. Never under
    /// `EVENT_ENTRIES - 1`, what every monitor of a full queue has.
    ///
    /// One of `n_one_place` has its place and no share. A queue sets no limit while
    /// no monitor that can have several entries waits on it; that of the post, which
    /// has its entry by now, counts.
    fn limit(&self) -> Option<usize> {
        let waiting = self.used - self.n_duplicates - self.n_one_place;
        let places = self.replace_from - self.n_one_place;
        (waiting > 0).then(|| places / (waiting + usize::from(self.n_sharers > waiting)))
    }

    /// C `event_remove`'s accounting for one entry of `id` leaving the ring
    /// (`dbEvent.c:542-558`), and `db_cancel_event`'s deferred free once a
    /// cancelled subscription's last entry has left (`dbEvent.c:999-1002`).
    /// The ONLY place `npend` falls.
    fn release(&mut self, id: AttachId) {
        let Some(sub) = self.sub_mut(id) else {
            debug_assert!(false, "a slot is held while it has entries");
            return;
        };
        sub.npend -= 1;
        let (duplicate, gone, drained) = (sub.npend > 0, sub.reader_gone(), sub.npend == 0);
        if sub.one_place {
            sub.one_place = false;
            self.n_one_place -= 1;
        }
        if duplicate {
            debug_assert!(self.n_duplicates >= 1, "nDuplicates underflow");
            self.n_duplicates -= 1;
        }
        if gone && drained {
            self.free_slot(id);
        }
    }

    /// End `id`'s reader, handing back what its slot and its entries held.
    /// The context can own the last reference to a PV whose subscribers close
    /// their sinks on this queue, so the caller drops it after the lock (C
    /// frees no user state under `LOCKEVQUE`). The entries keep their places,
    /// and the slot its quota, until a drain passes them.
    #[must_use]
    fn end_reader(&mut self, id: AttachId) -> (Option<DeliveryContext>, Vec<LogData>) {
        let Some(sub) = self.sub_mut(id) else {
            return Default::default();
        };
        let (context, drained) = (sub.end_reader(), sub.npend == 0);
        let values = self.empty_entries(id);
        if drained {
            self.free_slot(id);
        }
        (context, values)
    }

    /// Take out what `id`'s entries hold, for the caller to drop after the
    /// lock. The entries keep their places.
    #[must_use]
    fn empty_entries(&mut self, id: AttachId) -> Vec<LogData> {
        let npend = self.sub(id).map_or(0, |sub| sub.npend);
        let mut values = Vec::with_capacity(npend);
        for k in 0..self.used {
            if values.len() == npend {
                break;
            }
            let at = self.ix(k);
            let entry = self.ring[at].as_mut().expect("occupied");
            if entry.id == id {
                values.push(entry.log.empty());
            }
        }
        values
    }

    /// Detach `id`'s subscription, which its reader's end has emptied.
    fn free_slot(&mut self, id: AttachId) {
        if let Some(sub) = self.subs[usize::from(id.slot())].take() {
            self.n_sharers -= usize::from(sub.sharer);
            self.unreported_ends -= usize::from(sub.producer_gone() && !sub.end_reported);
        }
        self.free.push(id.slot());
        self.quota -= EVENT_ENTRIES;
    }

    /// Retire the ring's head entry, whoever it belongs to: the slot it
    /// sits in and its monitor. The entry is left in that slot for the caller
    /// to take before it lets go of `self`, so its log moves once, straight
    /// into what the caller builds.
    fn advance(&mut self) -> (usize, AttachId) {
        let at = self.getix;
        let id = self.ring[at].as_ref().expect("occupied").id;
        self.getix = self.ix(1);
        self.used -= 1;
        self.release(id);
        // C's drain loop ends at `EVENTQEMPTY`.
        self.draining &= self.used > 0;
        (at, id)
    }

    /// The log of the entry [`Self::advance`] retired from slot `at`.
    fn take_log(&mut self, at: usize) -> PostLog {
        self.ring[at].take().expect("occupied").log
    }

    /// The number of the ring's oldest entry; `u64::MAX` if it has none.
    fn oldest(&self) -> u64 {
        self.ring[self.getix]
            .as_ref()
            .map_or(u64::MAX, |entry| entry.number)
    }

    /// C `event_read`'s `evque[getix]`: the ring's oldest live entry, if its
    /// number is below `until`; a cancelled subscription's entries are dropped
    /// on the way, as C frees them (`dbEvent.c:969-1002`). Written into `out`;
    /// returns its number.
    fn take_oldest(&mut self, until: u64, out: &mut Option<CircuitEvent>) -> Option<u64> {
        loop {
            let number = self.oldest();
            if number >= until {
                return None;
            }
            let (at, id) = self.advance();
            let live = self
                .sub(id)
                .and_then(|sub| Some((sub.sid, sub.context.clone()?)));
            let Some((sid, context)) = live else {
                self.ring[at] = None;
                continue;
            };
            // Emptied first: no drop of a previous value between the take
            // and the store, so the log is copied from its slot into `out`
            // once.
            *out = None;
            let log = self.take_log(at);
            *out = Some(CircuitEvent::Event {
                id,
                sid,
                context,
                event: MonitorEvent::of_log(log),
                // C `eventsRemaining`: the next ring slot, a cancelled
                // monitor's entry included (`dbEvent.c:965`).
                remaining: self.used > 0,
            });
            return Some(number);
        }
    }

    /// Monitor `id`'s oldest entry, for its own reader. A cancelled
    /// subscription's entries at the head go first, as the circuit consumer
    /// would drop them; an entry further back is moved to the head, the
    /// entries ahead of it one place down.
    fn take_for(&mut self, id: AttachId) -> Option<PostLog> {
        while self.used > 0 {
            let head = self.ring[self.getix].as_ref().expect("occupied").id;
            if self.sub(head).is_some_and(|s| !s.reader_gone()) {
                break;
            }
            let (at, _) = self.advance();
            self.ring[at] = None;
        }
        let k =
            (0..self.used).find(|&k| self.ring[self.ix(k)].as_ref().is_some_and(|e| e.id == id))?;
        if k > 0 {
            for j in (1..=k).rev() {
                let (a, b) = (self.ix(j), self.ix(j - 1));
                self.ring.swap(a, b);
            }
            let (getix, size) = (self.getix, self.ring.len());
            for sub in self.subs.iter_mut().flatten() {
                if sub.npend > 0 && wrap(sub.last + size - getix, size) < k {
                    sub.last = wrap(sub.last + 1, size);
                }
            }
        }
        let (at, taken) = self.advance();
        debug_assert!(taken == id);
        Some(self.take_log(at))
    }

    /// A monitor whose producer is gone and whose entries are all delivered,
    /// reported to the circuit consumer once — the end of stream
    /// [`EventReader::recv`] answers with `None`.
    fn take_ended(&mut self) -> Option<CircuitEvent> {
        if self.unreported_ends == 0 {
            return None;
        }
        let sub = self
            .subs
            .iter_mut()
            .flatten()
            .find(|s| s.producer_gone() && !s.end_reported && s.npend == 0)?;
        sub.end_reported = true;
        let id = sub.id;
        self.unreported_ends -= 1;
        Some(CircuitEvent::Ended(id))
    }

    /// Subscription `id`'s producer row is gone; `false` if it is detached.
    fn close_producer(&mut self, id: AttachId) -> bool {
        let Some(sub) = self.sub_mut(id) else {
            return false;
        };
        if !sub.producer_gone() {
            sub.gone |= SubQ::PRODUCER_GONE;
            self.unreported_ends += 1;
        }
        true
    }

    /// C `db_add_event`'s attach test (`dbEvent.c:451-457`): take this queue if
    /// it still has room for one more monitor's reservation.
    /// The handle names the slot it was given.
    fn try_attach(
        &mut self,
        generation: u64,
        sid: u32,
        kind: LogKind,
        mask: EventMask,
        context: &DeliveryContext,
    ) -> Option<AttachId> {
        if self.quota >= self.size - EVENT_ENTRIES {
            return None;
        }
        self.quota += EVENT_ENTRIES;
        let slot = self
            .free
            .pop()
            .expect("the quota caps monitors at the slab's size");
        let id = AttachId::new(generation, slot);
        let sub = SubQ::new(id, sid, kind, mask, context.clone());
        self.n_sharers += usize::from(sub.sharer);
        self.subs[usize::from(slot)] = Some(sub);
        Some(id)
    }

    /// May a reader take an entry right now? C `event_read`'s gate
    /// (`dbEvent.c:947`), plus the in-pass stickiness of its drain loop.
    fn may_drain(&self, flow_ctrl_on: bool) -> bool {
        self.draining || !flow_ctrl_on || self.n_duplicates > 0
    }
}

/// C `event_que` (`dbEvent.c:69-82`) — one ring, shared by every subscription
/// attached to it.
///
/// Exposes no mutating method: events enter through [`EventSink::post`] and
/// leave through [`EventUser::poll_next`] or [`EventReader::recv`] /
/// [`EventReader::try_recv`], which are the sole owners of C's two decisions. The accessors below are read-only
/// views of C's counters for diagnostics and tests.
pub struct EvQue {
    flow: Arc<FlowCtrl>,
    /// This queue's place in its user's chain, which it never leaves.
    at: usize,
    inner: PinnedPriorityInheritanceMutex<QueInner>,
    /// The address of `inner`'s `subs`, for a prefetch hint taken without
    /// the lock.
    slab: usize,
}

impl EvQue {
    fn new(flow: Arc<FlowCtrl>, at: usize, threshold: usize) -> Pin<Arc<Self>> {
        let size = EVENT_ENTRIES * threshold;
        // The quota admits at most `size / EVENT_ENTRIES - 1` monitors.
        let slots = u16::try_from(size / EVENT_ENTRIES)
            .expect("events_per_que() is capped at MAX_EVENTS_PER_QUE");
        let subs: Box<[Option<SubQ>]> = (0..slots).map(|_| None).collect();
        flow.ppendsem().hold(at + 1);
        let que = Arc::pin(Self {
            flow,
            at,
            slab: subs.as_ptr().addr(),
            inner: PinnedPriorityInheritanceMutex::new(QueInner {
                ring: (0..size).map(|_| None).collect(),
                getix: 0,
                used: 0,
                n_duplicates: 0,
                n_one_place: 0,
                n_sharers: 0,
                draining: false,
                in_burst: false,
                listed: false,
                burst_next: None,
                subs,
                free: (0..slots).rev().collect(),
                quota: 0,
                size,
                replace_from: size - threshold,
                unreported_ends: 0,
            }),
        });
        // SAFETY: nothing moves `inner` out of a pinned `EvQue`.
        unsafe { que.as_ref().map_unchecked(|q| &q.inner) }.register(CMutex::EvQueWriteLock);
        que
    }

    fn lock(&self) -> PriorityInheritanceMutexGuard<'_, QueInner> {
        self.inner.lock()
    }

    /// Mark `q`, this queue's state under its lock, as holding something for
    /// the circuit consumer.
    fn list(&self, q: &mut QueInner) {
        if !q.listed {
            q.listed = true;
            self.flow.ppendsem().set(self.at, true);
        }
    }

    /// C `epicsEventSignal(ppendsem)`: wake the consumer parked on this
    /// queue's `event_user`.
    ///
    /// SINGLE OWNER of reader wakeup: every transition that can make a parked
    /// read Ready (a burst's posts, a producer/reader teardown, an EVENTS_ON
    /// release) comes through here. It frees nothing and allocates nothing,
    /// because a [`PostBurst`] drops under the record hold.
    fn wake_readers(&self) {
        // Woken after the guard drops: a parker contending for `ppendsem`
        // would otherwise be woken into the still-held lock.
        let waker = self.flow.ppendsem().waker.take();
        if let Some(waker) = waker {
            waker.wake();
        }
    }

    /// C `db_queue_event_log` (`dbEvent.c:776-868`), minus its
    /// `epicsEventSignal(ppendsem)`: the wake is `burst`'s, at its drop, and
    /// owed only for C's `firstEventFlag` (`:842-867`). A reader parked on a
    /// ring that already held an entry is parked by EVENTS_OFF, whose release
    /// wakes it; any other reader has that entry still to take.
    fn post(
        self: &Pin<Arc<Self>>,
        burst: &mut PostBurst,
        id: AttachId,
        mut log: impl LogSource,
    ) -> PostOutcome {
        let mut guard = self.lock();
        let mode = self.flow.mode.load(Ordering::Acquire);
        let q = &mut *guard;
        let used = q.used;
        let mut chain = false;
        let Some(sub) = q.subs[usize::from(id.slot())]
            .as_mut()
            .filter(|s| s.id == id && s.gone == 0)
        else {
            return PostOutcome::Closed;
        };
        // A by-reference subscription copies no value (`dbEvent.c:727-730`);
        // a copy a filter made is the filter's (M7).
        if sub.kind == LogKind::Ref {
            log.drop_val();
        }
        let npend = sub.npend;
        let ring_len = q.ring.len();
        let last = q.ring[sub.last].as_mut().filter(|_| npend > 0);
        let outcome = match last {
            // C's early-drop (`dbEvent.c:794-800`), which leaves the entry the
            // marks of its first post.
            Some(last) if log.value().is_ref() && last.log.value.is_ref() => {
                log.over(&mut last.log);
                sub.ncollapse += 1;
                PostOutcome::Collapsed
            }
            // C: `db_delete_field_log(*pLastLog); *pLastLog = pLog;` — the
            // ring does not grow and the earlier distinct entries stay put.
            Some(last)
                if (log.value().latest_only() && last.log.value.latest_only())
                    || FlowCtrl::replaces(mode, npend)
                    || used >= q.replace_from =>
            {
                last.log = log.into_log_or(last.log.mask());
                sub.nreplace += 1;
                if used >= q.replace_from && !FlowCtrl::replaces(mode, npend) {
                    self.flow.fall_behind(q);
                }
                PostOutcome::Replaced
            }
            _ => {
                let one_place = log.value().latest_only();
                let at = wrap(q.getix + used, ring_len);
                debug_assert!(q.ring[at].is_none(), "the ring is contiguous");
                q.ring[at] = Some(Entry {
                    id,
                    number: self.flow.number(),
                    log: log.into_log_or(EventMask::NONE),
                });
                sub.npend += 1;
                sub.last = at;
                // C: an entry appended while the monitor already had one
                // queued is a duplicate — the queue-level count the
                // EVENTS_OFF gate reads (`dbEvent.c:837-839`).
                q.used += 1;
                let mut shares = npend == 0;
                if npend > 0 {
                    q.n_duplicates += 1;
                    if sub.one_place {
                        sub.one_place = false;
                        q.n_one_place -= 1;
                        shares = true;
                    }
                } else if one_place {
                    sub.one_place = true;
                    q.n_one_place += 1;
                }
                if shares && mode > FlowCtrl::EVENTS_OFF {
                    self.flow.divide(q);
                }
                debug_assert!(
                    q.used < ring_len,
                    "the quota reservation must keep the ring from filling"
                );
                let first_event = used == 0;
                if first_event && !q.in_burst {
                    q.in_burst = true;
                    chain = true;
                }
                PostOutcome::Appended { first_event }
            }
        };
        if matches!(outcome, PostOutcome::Appended { .. }) {
            self.list(&mut guard);
        }
        drop(guard);
        if chain {
            burst.push(self);
        }
        outcome
    }

    /// C `event_read` (`dbEvent.c:932-1014`), reader half, for one poll of
    /// [`EventReader::recv`]: deliver, or park `cx` as the `event_user`'s
    /// consumer and return [`Poll::Pending`](std::task::Poll::Pending).
    ///
    /// This is what lets ONE task await MANY subscriptions — the QSRV group
    /// drain polls each of its member readers in turn and parks once, its
    /// waker held by each one's private `event_user`. Parking happens under
    /// the queue lock, so a post landing between the check and the `Pending`
    /// return finds it parked.
    ///
    /// [`Poll::Ready`](std::task::Poll::Ready)`(None)` matches `recv`'s `None`: the
    /// subscription is detached, or its producer is gone and the queue
    /// drained. An entry withheld by EVENTS_OFF parks exactly where
    /// `recv` suspends (`flowCtrlMode && nDuplicates == 0`, no drain
    /// pass in flight) and is released by the same [`Self::wake_readers`]
    /// call `flow_ctrl_off` makes.
    fn poll_next(
        &self,
        id: AttachId,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<Option<MonitorEvent>> {
        use std::task::Poll;
        let mut q = self.lock();
        let flow_on = self.flow.is_on();
        let Some(sub) = q.sub(id) else {
            return Poll::Ready(None);
        };
        let has_entry = sub.npend > 0;
        let producer_gone = sub.producer_gone();
        if has_entry {
            if q.may_drain(flow_on) {
                q.draining = true;
                return Poll::Ready(q.take_for(id).map(MonitorEvent::of_log));
            }
            // Suspended by EVENTS_OFF: park, C's event_read returns without
            // delivering.
        } else if producer_gone {
            return Poll::Ready(None);
        }
        self.flow.caught_up();
        let displaced = self.flow.ppendsem().park(cx);
        drop(q);
        drop(displaced);
        Poll::Pending
    }

    /// The circuit consumer's read of this queue: the ring's oldest entry
    /// whichever monitor it belongs to, if its number is `last` at most, else a
    /// monitor's end of stream, into `out`. `from` is the queue's
    /// [`InPass::from`]: the EVENTS_OFF gate is asked at the pass's first look. A
    /// queue with nothing the next pass may take is unlisted.
    fn circuit_take<'f>(
        &self,
        flow: &'f FlowCtrl,
        events_off: bool,
        from: u64,
        until: u64,
        out: &mut Option<CircuitEvent>,
    ) -> CircuitTake<'f> {
        let mut q = self.lock();
        let open = from > 0 || q.may_drain(events_off);
        if open && let Some(number) = q.take_oldest(until, out) {
            return CircuitTake::Taken(number);
        }
        if let Some(ended) = q.take_ended() {
            *out = Some(ended);
            return CircuitTake::Taken(from);
        }
        if open && q.used > 0 {
            return CircuitTake::Waits(q.oldest());
        }
        q.listed = false;
        let mut pend = flow.ppendsem();
        pend.set(self.at, false);
        CircuitTake::Empty(pend)
    }

    /// Non-blocking [`Self::poll_next`]: same gate, no suspension.
    fn try_next(&self, id: AttachId) -> Result<MonitorEvent, TryRecvError> {
        let mut q = self.lock();
        let flow_on = self.flow.is_on();
        let Some(sub) = q.sub(id) else {
            return Err(TryRecvError::Disconnected);
        };
        if sub.npend == 0 {
            if sub.producer_gone() {
                return Err(TryRecvError::Disconnected);
            }
            self.flow.caught_up();
            return Err(TryRecvError::Empty);
        }
        if !q.may_drain(flow_on) {
            // Suspended by EVENTS_OFF — nothing is deliverable to this monitor.
            self.flow.caught_up();
            return Err(TryRecvError::Empty);
        }
        q.draining = true;
        q.take_for(id)
            .map(MonitorEvent::of_log)
            .ok_or(TryRecvError::Empty)
    }

    /// Does this subscription refuse posts — its reader gone (C: the monitor
    /// was cancelled) or its producer closed? Producer rows are reaped on
    /// this, replacing `mpsc::Sender::is_closed`.
    fn refuses_posts(&self, id: AttachId) -> bool {
        self.lock().sub(id).is_none_or(|s| s.gone != 0)
    }

    /// The producer row for `id` is gone: no more posts, but what is already
    /// queued is still delivered.
    fn close_producer(&self, id: AttachId) {
        let closed = {
            let mut q = self.lock();
            let closed = q.close_producer(id);
            if closed {
                self.list(&mut q);
            }
            closed
        };
        if closed {
            self.wake_readers();
        }
    }

    /// C `db_cancel_event` (`dbEvent.c:601-640`): the reader for `id` is gone.
    /// Its queued entries stay in the ring, emptied, until a drain passes
    /// them, and the slot keeps its quota until the last has gone.
    fn close_reader(&self, id: AttachId) {
        let held = self.lock().end_reader(id);
        drop(held);
        self.wake_readers();
    }

    /// C `nDuplicates` — entries queued beyond the first for their monitor,
    /// across every subscription on this queue.
    pub fn n_duplicates(&self) -> usize {
        self.lock().n_duplicates
    }

    /// C `nreplace` for one monitor — posts that overwrote its last entry.
    pub fn nreplace(&self, id: AttachId) -> u64 {
        self.lock().sub(id).map_or(0, |s| s.nreplace)
    }

    /// C `npend` for one monitor — entries queued and not yet delivered.
    pub fn npend(&self, id: AttachId) -> usize {
        self.lock().sub(id).map_or(0, |s| s.npend)
    }

    /// Posts this monitor absorbed by C's uncounted early-drop
    /// (`dbEvent.c:794-800`).
    pub fn ncollapse(&self, id: AttachId) -> u64 {
        self.lock().sub(id).map_or(0, |s| s.ncollapse)
    }

    /// C `useValque == FALSE` for one monitor: a [`LogKind::Ref`] attach. C
    /// reports it as "queueing disabled" in `dbel` (`dbEvent.c:224-226`).
    pub fn latest_only(&self, id: AttachId) -> bool {
        self.lock().sub(id).is_some_and(|s| s.kind == LogKind::Ref)
    }

    /// C `quota` — ring entries reserved by the monitors attached here.
    pub fn quota(&self) -> usize {
        self.lock().quota
    }

    /// Everything `dbel` prints about one monitor's queue, read under a
    /// single `LOCKEVQUE`.
    ///
    /// C takes that lock twice — once in its `level > 1` block for
    /// `ringSpace`, again in its `level > 2` block for `nDuplicates`
    /// (`dbEvent.c:198-233`) — so its two halves can disagree about a queue
    /// a producer is filling between them. One snapshot cannot.
    pub fn report(&self, id: AttachId) -> QueReport {
        let q = self.lock();
        let sub = q.sub(id);
        QueReport {
            npend: sub.map_or(0, |s| s.npend),
            ring_space: q.size.saturating_sub(q.used),
            ring_size: q.size,
            nreplace: sub.map_or(0, |s| s.nreplace),
            latest_only: sub.is_some_and(|s| s.kind == LogKind::Ref),
            n_duplicates: q.n_duplicates,
        }
    }
}

/// One consistent read of a monitor's queue state — the fields C's `dbel`
/// reaches for through `pevent` and `pevent->ev_que` (`dbEvent.c:181-246`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueReport {
    /// C `pevent->npend` — entries queued for this monitor, undelivered.
    pub npend: usize,
    /// C `ringSpace(pevent->ev_que)` — unused entries in the shared ring.
    pub ring_space: usize,
    /// C `EVENTQUESIZE`, the constant `ringSpace` is compared against to
    /// decide "queue empty".
    pub ring_size: usize,
    /// C `pevent->nreplace` — posts that overwrote this monitor's last entry.
    pub nreplace: u64,
    /// C `! pevent->useValque`, which `dbel` reports as "queueing disabled".
    pub latest_only: bool,
    /// C `pevent->ev_que->nDuplicates`, shared by every monitor on the queue.
    pub n_duplicates: usize,
}

/// What the circuit consumer delivers a monitor's entries with — C
/// `user_sub`/`user_arg` — given to [`attach_with`].
pub type DeliveryContext = Arc<dyn std::any::Any + Send + Sync>;

/// What [`EventUser::poll_next`] took off the circuit's queues.
pub enum CircuitEvent {
    /// The oldest queued entry, the monitor (`id`) it was posted to, and
    /// that monitor's [`DeliveryContext`].
    Event {
        id: AttachId,
        /// The client's id for that monitor.
        sid: u32,
        context: DeliveryContext,
        event: MonitorEvent,
        /// C `eventsRemaining`: this queue holds another entry. A consumer
        /// flushes its send buffer on `false`, as `read_reply` does
        /// (`camessage.c:525`, `:536`, `:593`).
        remaining: bool,
    },
    /// Monitor `id`'s producer is gone and its entries are delivered.
    Ended(AttachId),
    /// A frame [`EventUser::post_reply`] queued, due now. The consumer drops
    /// `hold` once the frame is staged for the wire.
    Reply {
        frame: Vec<u8>,
        hold: Option<ReplyHold>,
    },
}

/// What a reply's poster is released by: [`EventUser::post_reply`] hands it to
/// the consumer with the frame, and dropping it is the release.
pub type ReplyHold = Box<dyn std::any::Any + Send>;

/// C `event_user` (`dbEvent.c:84-105`) — one per CA circuit. Owns the EVENTS_OFF
/// flag and the chain of queues subscriptions attach to.
pub struct EventUser {
    flow: Arc<FlowCtrl>,
    /// C `firstque` + `nextque`: a subscription attaches to the first queue with
    /// spare quota, and a new queue is chained when none has
    /// (`dbEvent.c:450-469`). This — not the client — is the sharing granularity
    /// of `nDuplicates`.
    ques: Mutex<QueChain>,
    /// The per-PV subscriber cap a subscription on this user is refused at,
    /// fixed when the user is made.
    subscriber_cap: usize,
}

/// The queue chain and where the circuit consumer's drain pass stands on it.
struct QueChain {
    ques: Vec<Pin<Arc<EvQue>>>,
    /// The drain pass: the queues it is still to read, the one with the oldest
    /// entry last. It takes the entries whose number is below `mark`, so it
    /// ends, however fast its queues are filled.
    pass: Vec<InPass>,
    /// The next number to give when the pass began; 0 if it was broken off.
    mark: u64,
    /// [`FlowCtrl::EVENTS_OFF`] when the pass began, for all its queues: withholding the
    /// older entry of one and not the newer one of the next would turn them round.
    events_off: bool,
    /// C `putNotifyQue`, the extra labor `event_task` runs: frames owed to
    /// the circuit in the order they were posted.
    replies: std::collections::VecDeque<OwedReply>,
    /// How many of `replies` have been taken.
    replies_taken: u64,
    /// The consumer has taken a reply and not come back for its next event:
    /// the frame may not be staged for the wire yet.
    staging: bool,
    /// [`EventUser::close_replies`] ran: the consumer is gone, and a frame
    /// posted now could only wait forever.
    closed: bool,
}

/// A queue in the drain pass.
#[derive(Clone, Copy)]
struct InPass {
    at: usize,
    /// None of the queue's entries has a lower number: that of the one taken
    /// last, or of the oldest where the pass turned to another queue; 0 before
    /// the pass has looked.
    from: u64,
}

/// What [`EvQue::circuit_take`] found, with the queue's next [`InPass::from`].
enum CircuitTake<'f> {
    Taken(u64),
    /// Its oldest entry is not due yet.
    Waits(u64),
    Empty(PriorityInheritanceMutexGuard<'f, Pend>),
}

/// A frame [`EventUser::post_reply`] queued, due once no entry with a lower
/// number than `number` is to be taken.
struct OwedReply {
    frame: Vec<u8>,
    hold: Option<ReplyHold>,
    number: u64,
}

/// What a circuit had queued when [`EventUser::turn`] was called.
pub struct QueueTurn {
    /// The [`FlowCtrl::number`] behind all its entries.
    entries: u64,
    /// The [`QueChain::replies_taken`] count at which its last reply has left.
    replies: u64,
}

impl OwedReply {
    fn into_event(self) -> CircuitEvent {
        CircuitEvent::Reply {
            frame: self.frame,
            hold: self.hold,
        }
    }
}

impl QueChain {
    fn take_reply(&mut self) -> Option<CircuitEvent> {
        let reply = self.replies.pop_front()?;
        self.replies_taken += 1;
        self.staging = true;
        Some(reply.into_event())
    }

    /// Begin a drain pass over the queues `pend` lists; `false` if there are
    /// none. A post made before one that has a number below `mark` has listed its
    /// queue, so the pass has both.
    fn begin_pass(&mut self, flow: &FlowCtrl, pend: &Pend) -> bool {
        self.mark = flow.numbered.load(Ordering::Relaxed) + 1;
        self.events_off = flow.is_on();
        self.pass
            .extend(pend.places().map(|at| InPass { at, from: 0 }));
        !self.pass.is_empty()
    }

    /// The queue read last has nothing older than `from`: put it in its place.
    fn read_to(&mut self, from: u64) {
        let mut i = self.pass.len() - 1;
        while i > 0 && self.pass[i - 1].from < from {
            self.pass.swap(i - 1, i);
            i -= 1;
        }
        self.pass[i].from = from;
    }

    /// Whether every entry with a number up to `number` has been taken, or is
    /// withheld by EVENTS_OFF, which C's extra labor does not wait on. Until the
    /// pass has looked, `false`.
    fn is_past(&self, number: u64) -> bool {
        number < self.mark && self.pass.last().is_none_or(|que| que.from > number)
    }
}

impl Default for EventUser {
    fn default() -> Self {
        Self::new()
    }
}

impl EventUser {
    /// C `db_init_events`, with the subscriber cap
    /// [`max_subscribers_per_pv`](crate::server::pv::max_subscribers_per_pv)
    /// reads now.
    pub fn new() -> Self {
        Self::with_subscriber_cap(crate::server::pv::max_subscribers_per_pv())
    }

    /// C `db_init_events` with the subscriber cap its server read when built.
    pub fn with_subscriber_cap(subscriber_cap: usize) -> Self {
        let flow = FlowCtrl::new();
        Self {
            ques: Mutex::new(
                QueChain {
                    ques: vec![EvQue::new(flow.clone(), 0, events_per_que())],
                    pass: Vec::new(),
                    mark: 0,
                    events_off: false,
                    replies: std::collections::VecDeque::new(),
                    replies_taken: 0,
                    staging: false,
                    closed: false,
                },
                CMutex::EvUserLock,
            ),
            flow,
            subscriber_cap,
        }
    }

    /// The per-PV subscriber cap a subscription on this user is refused at.
    pub fn subscriber_cap(&self) -> usize {
        self.subscriber_cap
    }

    /// C `db_add_event`'s queue-selection loop (`dbEvent.c:450-469`): walk the
    /// chain for the first queue whose `quota` still admits a monitor, and chain
    /// a fresh one only when none does.
    ///
    /// The sharing this produces is not an implementation detail — it is where
    /// `nDuplicates` lives (R8-23). A duplicate queued for any monitor on the
    /// queue releases the EVENTS_OFF drain of every monitor on it, which
    /// per-subscription rings cannot express.
    fn attach_que(
        &self,
        sid: u32,
        kind: LogKind,
        mask: EventMask,
        context: &DeliveryContext,
    ) -> (Pin<Arc<EvQue>>, AttachId) {
        let mut chain = self.ques.lock();
        let ques = &mut chain.ques;
        let generation = AttachId::next_generation();
        for que in ques.iter() {
            if let Some(id) = que.lock().try_attach(generation, sid, kind, mask, context) {
                return (que.clone(), id);
            }
        }
        let que = EvQue::new(self.flow.clone(), ques.len(), events_per_que());
        let id = que
            .lock()
            .try_attach(generation, sid, kind, mask, context)
            .expect("a fresh queue must admit its first monitor");
        // No wake: `ppendsem` is one slot for the whole chain, so a consumer
        // parked before this queue existed is woken by its first post, and C's
        // `db_add_event` signals nothing.
        ques.push(que.clone());
        (que, id)
    }

    /// C `event_task` (`dbEvent.c:1056-1061`): the oldest entry of all queues.
    /// The pass visits only the queues listed as holding something for it, so its
    /// cost follows the posts, not the circuit's monitor count.
    ///
    /// The single consumer of a circuit whose monitors are
    /// delivered in the order they were posted; per-monitor
    /// [`EventReader::recv`] calls on the same queues would take entries out
    /// of that order.
    #[inline]
    pub fn poll_next(&self, cx: &mut std::task::Context<'_>) -> std::task::Poll<CircuitEvent> {
        let mut out = None;
        std::task::ready!(self.poll_next_into(cx, &mut out));
        std::task::Poll::Ready(out.expect("a ready poll fills its slot"))
    }

    /// [`Self::poll_next`], the entry moved from its ring slot straight into
    /// `out`: the circuit consumer keeps one slot across polls, so the event
    /// is not copied through every return on the way out (C hands
    /// `event_read`'s callback a pointer). `Ready(())` leaves `out` `Some`.
    ///
    /// A full `out` is an event its consumer has not taken yet, so it is
    /// `Ready` at once and the queues are not touched: overwriting it would
    /// lose that event and drop it under the queue lock.
    pub fn poll_next_into(
        &self,
        cx: &mut std::task::Context<'_>,
        out: &mut Option<CircuitEvent>,
    ) -> std::task::Poll<()> {
        if out.is_some() {
            return std::task::Poll::Ready(());
        }
        let (poll, displaced) = self.take_or_park(cx, out);
        drop(displaced);
        poll
    }

    /// [`Self::poll_next_into`] under the chain lock, handing back the
    /// waker parking displaced: the last waker of a task drops its future,
    /// whose drop may take the chain lock.
    fn take_or_park(
        &self,
        cx: &mut std::task::Context<'_>,
        out: &mut Option<CircuitEvent>,
    ) -> (std::task::Poll<()>, Option<std::task::Waker>) {
        let mut chain = self.ques.lock();
        chain.staging = false;
        let displaced = loop {
            let owed = chain.replies.front().map_or(u64::MAX, |r| r.number);
            if chain.is_past(owed) {
                *out = chain.take_reply();
                return (std::task::Poll::Ready(()), None);
            }
            let mut pend = match *chain.pass {
                [] => self.flow.ppendsem(),
                [ref rest @ .., InPass { at, from }] => {
                    let next = rest.last().map_or(u64::MAX, |que| que.from);
                    let until = next.min(chain.mark).min(owed);
                    let off = chain.events_off;
                    match chain.ques[at].circuit_take(&self.flow, off, from, until, out) {
                        CircuitTake::Taken(number) => {
                            if let Some(que) = chain.pass.last_mut() {
                                que.from = number;
                            }
                            return (std::task::Poll::Ready(()), None);
                        }
                        CircuitTake::Waits(from) => {
                            if from < chain.mark {
                                chain.read_to(from);
                            } else {
                                chain.pass.pop();
                            }
                            continue;
                        }
                        CircuitTake::Empty(pend) => {
                            chain.pass.pop();
                            if !chain.pass.is_empty() {
                                continue;
                            }
                            pend
                        }
                    }
                }
            };
            if !chain.begin_pass(&self.flow, &pend) {
                self.flow.caught_up();
                break pend.park(cx);
            }
        };
        // Nothing listed is left, so nothing a reply could wait for either.
        if let Some(reply) = chain.take_reply() {
            *out = Some(reply);
            return (std::task::Poll::Ready(()), displaced);
        }
        (std::task::Poll::Pending, displaced)
    }

    /// C `db_post_extra_labor` for a frame the circuit owes, a put
    /// callback's completion above all: [`Self::poll_next`] returns it as
    /// [`CircuitEvent::Reply`] once every entry queued on the circuit now has
    /// been taken, or is withheld by EVENTS_OFF.
    ///
    /// So a client that sees the reply has seen the monitor updates its put
    /// posted. C runs extra labor ahead of `event_read` on each wake
    /// (`dbEvent.c:1038-1053`) and keeps that order only when the event task
    /// wins the race to the posts.
    ///
    /// After [`Self::close_replies`] the frame and `hold` are dropped here.
    pub fn post_reply(&self, frame: Vec<u8>, hold: Option<ReplyHold>) {
        self.queue_reply(frame, hold, FlowCtrl::number);
    }

    /// pcas `casEventSys::addToEventQueue` for an asynchronous I/O's
    /// completion: [`Self::post_reply`], but ahead of the monitor updates
    /// queued now, since `casEventSys::process` empties `ioQue` before
    /// `eventLogQue`. Replies still leave in the order they were posted.
    pub fn post_io_reply(&self, frame: Vec<u8>, hold: Option<ReplyHold>) {
        self.queue_reply(frame, hold, |_| 0);
    }

    /// A posted reply has not reached the consumer's send buffer yet. A frame
    /// put on the wire past this queue now could overtake it.
    pub fn owes_reply(&self) -> bool {
        let chain = self.ques.lock();
        chain.staging || !chain.replies.is_empty()
    }

    /// The turn of everything queued on the circuit now, entries and replies.
    pub fn turn(&self) -> QueueTurn {
        let chain = self.ques.lock();
        QueueTurn {
            entries: self.flow.number(),
            replies: chain.replies_taken + chain.replies.len() as u64,
        }
    }

    /// Whether all of `turn` has been taken, but for entries EVENTS_OFF
    /// withholds. `false` too where [`Self::poll_next`] has yet to look.
    pub fn turn_over(&self, turn: &QueueTurn) -> bool {
        let mut chain = self.ques.lock();
        if let [.., InPass { at, from }] = *chain.pass
            && (1..=turn.entries).contains(&from)
        {
            let from = chain.ques[at].lock().oldest();
            chain.read_to(from);
        }
        chain.replies_taken >= turn.replies
            && (chain.is_past(turn.entries)
                || chain.pass.is_empty() && self.flow.ppendsem().places().next().is_none())
    }

    fn queue_reply(
        &self,
        frame: Vec<u8>,
        hold: Option<ReplyHold>,
        number: impl FnOnce(&FlowCtrl) -> u64,
    ) {
        {
            let mut chain = self.ques.lock();
            if chain.closed {
                drop(chain);
                return;
            }
            let number = number(&self.flow);
            chain.replies.push_back(OwedReply {
                frame,
                hold,
                number,
            });
        }
        // After the chain lock: a consumer polling meanwhile parked under it.
        let waker = self.flow.ppendsem().waker.take();
        if let Some(waker) = waker {
            waker.wake();
        }
    }

    /// The circuit's consumer is gone: drop every reply still owed, releasing
    /// its hold, and every one posted from now on.
    pub fn close_replies(&self) {
        let owed = {
            let mut chain = self.ques.lock();
            chain.closed = true;
            std::mem::take(&mut chain.replies)
        };
        // A hold's drop runs its poster's release; not under the chain lock.
        drop(owed);
    }

    /// The context monitor `id` was attached with, for the consumer of its
    /// [`CircuitEvent::Ended`]: the row outlives that report until the
    /// monitor's [`EventReader`] drops.
    pub fn context(&self, id: AttachId) -> Option<DeliveryContext> {
        let chain = self.ques.lock();
        chain.ques.iter().find_map(|que| {
            // Queues chained before and after `configure_events_per_que`
            // can differ in slot count.
            let q = que.lock();
            (usize::from(id.slot()) < q.subs.len())
                .then(|| q.sub(id)?.context.clone())
                .flatten()
        })
    }

    /// C `db_event_flow_ctrl_mode_on` — EVENTS_OFF. Posts now replace each
    /// monitor's last queued entry in place, and a reader suspends once its
    /// queue holds no duplicates.
    pub fn flow_ctrl_on(&self) {
        let _chain = self.ques.lock();
        self.flow
            .mode
            .fetch_or(FlowCtrl::EVENTS_OFF, Ordering::Release);
    }

    /// C `db_event_flow_ctrl_mode_off` — EVENTS_ON. Releases every suspended
    /// reader on this circuit; C posts `ppendsem` for the same reason.
    pub fn flow_ctrl_off(&self) {
        let mut chain = self.ques.lock();
        self.flow
            .mode
            .fetch_and(!FlowCtrl::EVENTS_OFF, Ordering::Release);
        // What was withheld is older than the rest of the pass.
        chain.pass.clear();
        chain.mark = 0;
        for que in chain.ques.iter() {
            {
                let mut q = que.lock();
                if q.used > 0 {
                    que.list(&mut q);
                }
            }
            que.wake_readers();
        }
    }

    pub fn is_flow_ctrl_on(&self) -> bool {
        self.flow.is_on()
    }
}

/// Why a non-blocking take found nothing. Mirrors `mpsc::error::TryRecvError` so
/// consumers of the channel this replaced read unchanged.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TryRecvError {
    /// Nothing deliverable to this monitor right now — either its queue is empty
    /// or EVENTS_OFF is suspending the drain.
    Empty,
    /// The producer row is gone and everything queued has been delivered.
    Disconnected,
}

impl std::fmt::Display for TryRecvError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Empty => write!(f, "no monitor event available"),
            Self::Disconnected => write!(f, "monitor producer gone"),
        }
    }
}

impl std::error::Error for TryRecvError {}

/// The consumer half of one subscription — C's per-monitor view of `event_read`,
/// and the single owner of the EVENTS_OFF drain-or-suspend decision. Both CA
/// server monitor loops and every in-process consumer reach the gate through
/// here, so they cannot disagree about what a pause does.
///
/// Dropping it cancels the subscription's queue slot (C `db_cancel_event`),
/// releasing its ring entries and its quota.
pub struct EventReader {
    que: Pin<Arc<EvQue>>,
    id: AttachId,
    /// The monitor list holding this subscription's row, which the drop
    /// unlinks it from (C `db_cancel_event`'s `ellDelete`), so the list a
    /// post walks never holds a row whose reader is gone.
    owner: Option<std::sync::Weak<dyn RowOwner>>,
}

/// A monitor list an [`EventReader`]'s drop unlinks its row from.
pub(crate) trait RowOwner: Send + Sync {
    fn remove_row(&self, id: AttachId);
}

impl EventReader {
    /// Unlink this subscription's row from `owner` when the reader drops.
    pub(crate) fn owned_by(mut self, owner: std::sync::Weak<dyn RowOwner>) -> Self {
        self.owner = Some(owner);
        self
    }

    /// Await this subscription's next event, suspending exactly where C's
    /// `event_read` does (`flowCtrlMode && nDuplicates == 0`, no drain pass in
    /// flight). `None` = producer gone and queue drained.
    pub async fn recv(&mut self) -> Option<MonitorEvent> {
        std::future::poll_fn(|cx| self.poll_recv(cx)).await
    }

    /// Non-blocking [`Self::recv`].
    pub fn try_recv(&mut self) -> Result<MonitorEvent, TryRecvError> {
        self.que.try_next(self.id)
    }

    /// Poll-based [`Self::recv`]: `Poll::Ready(None)` where `recv()` returns
    /// `None`, `Poll::Pending` with `cx`'s waker registered on the queue
    /// where `recv()` suspends. For consumers that multiplex many
    /// subscriptions from one task (the QSRV group drain) — the waker stays
    /// registered until `EvQue::wake_readers` flushes it, so a caller that
    /// polled several readers and parked is woken by whichever queue changes
    /// first.
    pub fn poll_recv(
        &mut self,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<Option<MonitorEvent>> {
        turn::poll(cx, |cx| self.que.poll_next(self.id, cx))
    }

    /// The queue this subscription is attached to — a read-only handle for
    /// diagnostics and tests (`n_duplicates`, `npend`, `nreplace`).
    pub fn queue(&self) -> Pin<Arc<EvQue>> {
        self.que.clone()
    }

    /// This subscription's slot.
    pub fn id(&self) -> AttachId {
        self.id
    }

    /// C `npend` for this subscription.
    pub fn npend(&self) -> usize {
        self.que.npend(self.id)
    }
}

impl Drop for EventReader {
    fn drop(&mut self) {
        if let Some(owner) = self.owner.take().and_then(|o| o.upgrade()) {
            owner.remove_row(self.id);
        }
        self.que.close_reader(self.id);
    }
}

/// The producer half of one subscription, held by the record / PV that posts to
/// it. Dropping it is the end-of-stream signal a monitor gets when its channel
/// goes away.
pub struct EventSink {
    que: Pin<Arc<EvQue>>,
    id: AttachId,
    /// The slot's [`LogKind`], fixed at attach.
    kind: LogKind,
}

impl EventSink {
    /// Name this monitor's queue and slot, which a post reads.
    #[inline(always)]
    pub(crate) fn publish_hints(
        &self,
        que: &crate::server::record::Hint,
        slot: &crate::server::record::Hint,
    ) {
        const SLOT: usize = std::mem::size_of::<Option<SubQ>>();
        que.set_pin_arc(&self.que);
        let at = self.que.slab + usize::from(self.id.slot()) * SLOT;
        slot.set(
            std::ptr::without_provenance(at),
            SLOT,
            std::mem::align_of::<Option<SubQ>>(),
        );
    }

    /// C `db_queue_event_log` for this subscription: append, or replace this
    /// monitor's last queued entry in place. The single owner of that decision.
    pub fn post(&self, event: MonitorEvent) -> PostOutcome {
        self.post_in(&mut PostBurst::new(), event)
    }

    /// [`Self::post`] as one of `burst`'s posts, woken when `burst` drops.
    pub fn post_in(&self, burst: &mut PostBurst, event: MonitorEvent) -> PostOutcome {
        self.que.post(burst, self.id, event.into_log())
    }

    /// [`Self::post_in`] of a log the queue builds in its ring slot.
    pub(crate) fn post_parts(&self, burst: &mut PostBurst, parts: LogParts<'_>) -> PostOutcome {
        self.que.post(burst, self.id, parts)
    }

    /// Empty what this monitor has queued and its consumer has yet to take.
    pub(crate) fn take_back(&self) {
        let values = self.que.lock().empty_entries(self.id);
        drop(values);
    }

    /// This subscription's slot — what its producer row is removed by.
    pub fn id(&self) -> AttachId {
        self.id
    }

    /// The kind every log posted here holds, fixed at attach.
    pub fn kind(&self) -> LogKind {
        self.kind
    }

    /// The queue refuses this sink's posts — the producer row can be reaped.
    /// Replaces `mpsc::Sender::is_closed`.
    pub fn is_closed(&self) -> bool {
        self.que.refuses_posts(self.id)
    }

    /// End this monitor's stream now: later posts are refused and the reader
    /// gets end-of-stream once what is queued is delivered. The owner that
    /// removed the monitor calls it — a [`SubscriberList`] map retired by
    /// that removal can still hold this sink until a later store.
    pub(crate) fn close(&self) {
        self.que.close_producer(self.id);
    }

    /// This monitor's queue state, for `dbel`.
    pub fn report(&self) -> QueReport {
        self.que.report(self.id)
    }
}

impl Drop for EventSink {
    fn drop(&mut self) {
        self.close();
    }
}

/// [`attach_with`] for a monitor of DBE_VALUE read through its own
/// [`EventReader`], which needs no delivery context.
pub fn attach(user: &EventUser, sid: u32, kind: LogKind) -> (EventSink, EventReader) {
    attach_with(user, sid, kind, EventMask::VALUE, no_context())
}

/// The context of a monitor nobody delivers through [`EventUser::poll_next`].
pub fn no_context() -> &'static DeliveryContext {
    static NONE: std::sync::LazyLock<DeliveryContext> = std::sync::LazyLock::new(|| Arc::new(()));
    &NONE
}

/// C `db_add_event`: attach client monitor `sid` of the events `mask` to
/// `user`'s queue chain in a fresh slot of `kind` that carries `context` to the
/// circuit consumer, and hand back the producer and consumer halves. The slot is
/// deliverable at once, as a C `evSubscrip` is to `event_read` before
/// `db_event_enable`.
pub fn attach_with(
    user: &EventUser,
    sid: u32,
    kind: LogKind,
    mask: EventMask,
    context: &DeliveryContext,
) -> (EventSink, EventReader) {
    let (que, id) = user.attach_que(sid, kind, mask, context);
    (
        EventSink {
            que: que.clone(),
            id,
            kind,
        },
        EventReader {
            que,
            id,
            owner: None,
        },
    )
}

/// A record's monitors keyed by field index, C's `mlis` — read lock-free by
/// the cycle, replaced whole by EVENT_ADD/CANCEL without the record lock.
///
/// Entries are sorted by field and in attach order within a field, so a post
/// walks only its field's run. Readers get a [`RetireGuard`]: the map they
/// see is freed by a later writer, never by their guard's drop.
pub struct SubscriberList<T> {
    map: RetiringSwap<SubscriberMap<T>>,
    /// Never below the published map's length — [`Self::publish`] raises it
    /// before the store and lowers it after — so a reader that sees 0 sees an
    /// empty map. A nonzero count does not say the map holds anyone.
    count: AtomicUsize,
    /// Serialises the copy-modify-store, so only [`Self::close`], inside
    /// this section, can close the list and every add reads `closed` in the
    /// section it publishes in. A cycle thread never takes it.
    writer: parking_lot::Mutex<()>,
    /// Stored by [`Self::close`] after its empty map; [`Self::is_closed`]
    /// reads it without the writer mutex, so a put's test takes no lock.
    closed: AtomicBool,
}

/// A [`SubscriberList`] add refused because [`SubscriberList::close`] ran.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Closed;

/// One version of a [`SubscriberList`]'s map.
///
/// The map owns each monitor through an `Arc` a reader never sees: it gets
/// `&T`, so no cycle thread can clone the owning handle out of a guard and
/// keep the monitor alive past its removal.
///
/// ```
/// use std::sync::Arc;
/// use epics_base_rs::server::event_queue::SubscriberList;
/// let list = SubscriberList::default();
/// list.add(0, Arc::new(1u32), || ());
/// let _seen: &u32 = list.load().of(0).next().unwrap();
/// ```
///
/// ```compile_fail
/// use std::sync::Arc;
/// use epics_base_rs::server::event_queue::SubscriberList;
/// let list = SubscriberList::default();
/// list.add(0, Arc::new(1u32), || ());
/// let _owned: Arc<u32> = list.load().of(0).next().unwrap().clone();
/// ```
///
/// ```compile_fail
/// use std::sync::Arc;
/// use epics_base_rs::server::event_queue::SubscriberList;
/// let list = SubscriberList::default();
/// list.add(0, Arc::new(1u32), || ());
/// let _owned: Arc<u32> = list.load().iter().next().unwrap().1.clone();
/// ```
pub struct SubscriberMap<T> {
    entries: Vec<(u16, Arc<T>)>,
}

impl<T> SubscriberMap<T> {
    /// The run of `field`'s monitors, in attach order.
    pub fn of(&self, field: u16) -> impl Iterator<Item = &T> {
        let start = self.entries.partition_point(|(f, _)| *f < field);
        self.entries[start..]
            .iter()
            .take_while(move |(f, _)| *f == field)
            .map(|(_, s)| &**s)
    }

    /// Every monitor with its field index, by field then attach order.
    pub fn iter(&self) -> impl Iterator<Item = (u16, &T)> {
        self.entries.iter().map(|(f, s)| (*f, &**s))
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}

impl<T> Default for SubscriberList<T> {
    fn default() -> Self {
        Self {
            map: RetiringSwap::new(Arc::new(SubscriberMap {
                entries: Vec::new(),
            })),
            count: AtomicUsize::new(0),
            writer: parking_lot::Mutex::new(()),
            closed: AtomicBool::new(false),
        }
    }
}

impl<T> SubscriberList<T> {
    /// The current map, for one phase on this thread.
    ///
    /// A post loads it inside the record hold that wrote the value; loaded
    /// after the release, a late post can queue an older value behind a newer
    /// one. Every cycle thread runs [`crate::sync::prime_current_thread`]
    /// first, or its first load allocates.
    pub fn load(&self) -> RetireGuard<'_, SubscriberMap<T>> {
        self.map.load()
    }

    /// No map load: the cycle's "anyone watching" test. `true` means the map
    /// is empty; `false` does not mean it holds anyone.
    pub fn is_empty(&self) -> bool {
        self.count.load(Ordering::Acquire) == 0
    }

    /// C `db_event_enable`'s `ellAdd` onto `mlis` (`dbEvent.c:515`), behind
    /// `field`'s earlier monitors, then `seed` — EVENT_ADD's first value, read
    /// and queued inside one scan-lock hold (C `db_post_single_event`'s
    /// `dbScanLock`).
    ///
    /// The seed runs once `sub` is published and the writer mutex released.
    /// The publish alone orders nothing: the seed must read and queue under
    /// the hold a change takes, or a change between its read and its queue
    /// lands first and the seed's older value arrives last. C seeds before the
    /// enable (`camessage.c:1907`, `:1913`) and can lose a change.
    ///
    /// For an owner whose list is live for every add; one that can close it
    /// adds with [`Self::try_add`], which refuses as [`Closed`].
    pub fn add<R>(&self, field: u16, sub: Arc<T>, seed: impl FnOnce() -> R) -> R {
        self.try_add(field, sub, |_| Ok::<(), Closed>(()), seed)
            .expect("SubscriberList::add on a closed list")
    }

    /// [`Self::add`] behind `check`, which runs under the writer mutex on the
    /// current map after the closed test: the owner's own refusal (the
    /// monitor cap) is decided in the same writer section that would
    /// publish. A refusal publishes nothing, runs no seed, and drops `sub`
    /// after the release.
    pub fn try_add<R, E: From<Closed>>(
        &self,
        field: u16,
        sub: Arc<T>,
        check: impl FnOnce(&SubscriberMap<T>) -> Result<(), E>,
        seed: impl FnOnce() -> R,
    ) -> Result<R, E> {
        let w = self.writer.lock();
        if self.closed.load(Ordering::Relaxed) {
            return Err(Closed.into());
        }
        let cur = self.map.load();
        check(&cur)?;
        let at = cur.entries.partition_point(|(f, _)| *f <= field);
        let mut entries = Vec::with_capacity(cur.entries.len() + 1);
        entries.extend_from_slice(&cur.entries[..at]);
        entries.push((field, sub));
        entries.extend_from_slice(&cur.entries[at..]);
        drop(cur);
        let freed = self.publish(entries, 1, 0);
        drop(w);
        drop(freed);
        Ok(seed())
    }

    /// Close the list: remove every monitor and refuse every later add, in
    /// one writer section. The closing call gets the removed monitors, to
    /// drop once every lock is released; a later call gets `None`.
    pub fn close(&self) -> Option<Vec<Arc<T>>> {
        let w = self.writer.lock();
        if self.closed.load(Ordering::Relaxed) {
            return None;
        }
        let cur = self.map.load();
        let gone: Vec<Arc<T>> = cur.entries.iter().map(|(_, s)| s.clone()).collect();
        drop(cur);
        let freed = (!gone.is_empty()).then(|| self.publish(Vec::new(), 0, gone.len()));
        self.closed.store(true, Ordering::Release);
        drop(w);
        drop(freed);
        Some(gone)
    }

    /// Whether [`Self::close`] has run.
    pub fn is_closed(&self) -> bool {
        self.closed.load(Ordering::Acquire)
    }

    /// Remove every monitor `keep` refuses, returning them so their drops run
    /// after the writer mutex is released, as do the drops of the maps the
    /// store frees. No store when nothing goes.
    pub fn retain(&self, mut keep: impl FnMut(u16, &T) -> bool) -> Vec<Arc<T>> {
        let mut gone = Vec::new();
        let _freed = {
            let _w = self.writer.lock();
            let cur = self.map.load();
            let kept: Vec<bool> = cur.entries.iter().map(|(f, s)| keep(*f, s)).collect();
            if kept.iter().all(|k| *k) {
                return gone;
            }
            let mut entries = Vec::with_capacity(cur.entries.len());
            for (entry, kept) in cur.entries.iter().zip(kept) {
                if kept {
                    entries.push(entry.clone());
                } else {
                    gone.push(entry.1.clone());
                }
            }
            drop(cur);
            self.publish(entries, 0, gone.len())
        };
        gone
    }

    /// Store `entries` with the count raised by `added` before and lowered by
    /// `removed` after, which keeps it at or above the map's length.
    fn publish(
        &self,
        entries: Vec<(u16, Arc<T>)>,
        added: usize,
        removed: usize,
    ) -> crate::sync::Freed<SubscriberMap<T>> {
        self.count.fetch_add(added, Ordering::Release);
        #[cfg(test)]
        self.midpoint(true);
        let freed = self.map.store_deferred(Arc::new(SubscriberMap { entries }));
        #[cfg(test)]
        self.midpoint(false);
        self.count.fetch_sub(removed, Ordering::Release);
        freed
    }

    /// The count and the published map's length between `publish`'s steps,
    /// and a test's hook just before the store.
    #[cfg(test)]
    fn midpoint(&self, before_store: bool) {
        let seen = (self.count.load(Ordering::Acquire), self.map.load().len());
        subscriber_list_tests::MIDPOINTS.with(|m| m.borrow_mut().push(seen));
        if before_store && let Some(hook) = subscriber_list_tests::BEFORE_STORE.take() {
            hook();
        }
    }
}

#[cfg(test)]
mod subscriber_list_tests {
    use super::*;
    use std::sync::Mutex as StdMutex;
    use std::thread::{self, ThreadId};

    type Drops = Arc<StdMutex<Vec<(u32, ThreadId)>>>;

    thread_local! {
        pub(super) static MIDPOINTS: std::cell::RefCell<Vec<(usize, usize)>> =
            const { std::cell::RefCell::new(Vec::new()) };
        pub(super) static BEFORE_STORE: std::cell::Cell<Option<Box<dyn FnOnce()>>> =
            const { std::cell::Cell::new(None) };
    }

    /// A record whose posts load the list inside the hold that wrote the
    /// value, and whose monitors each queue what they are sent.
    #[derive(Default)]
    struct Rec {
        hold: StdMutex<i32>,
        list: SubscriberList<StdMutex<Vec<i32>>>,
    }

    impl Rec {
        fn post(&self, v: i32) {
            let mut val = self.hold.lock().unwrap();
            *val = v;
            for q in self.list.load().of(0) {
                q.lock().unwrap().push(v);
            }
        }

        /// EVENT_ADD: attach a monitor and seed it inside one hold.
        fn event_add(&self) -> Arc<StdMutex<Vec<i32>>> {
            let q = Arc::<StdMutex<Vec<i32>>>::default();
            self.list.add(0, q.clone(), || {
                let val = self.hold.lock().unwrap();
                q.lock().unwrap().push(*val);
            });
            q
        }
    }

    /// The C-loss case: a post after the seed's read but before the monitor
    /// is published. Seeding after the publish reads it instead.
    #[test]
    fn a_post_racing_the_add_is_not_lost() {
        let rec = Arc::new(Rec::default());
        rec.post(1);
        let poster = rec.clone();
        BEFORE_STORE.set(Some(Box::new(move || poster.post(2))));
        let q = rec.event_add();
        assert_eq!(*q.lock().unwrap(), [2], "the monitor's last value is stale");
    }

    /// A post between the publish and the seed: delivered, and the seed
    /// repeats it — the at-most-twice bound. The writer mutex stays a leaf.
    #[test]
    fn a_post_between_the_publish_and_the_seed_is_delivered_at_most_twice() {
        let rec = Rec::default();
        rec.post(1);
        let q = Arc::<StdMutex<Vec<i32>>>::default();
        rec.list.add(0, q.clone(), || {
            assert!(
                !rec.list.writer.is_locked(),
                "the seed ran under the writer"
            );
            rec.post(2);
            let val = rec.hold.lock().unwrap();
            q.lock().unwrap().push(*val);
        });
        assert_eq!(*q.lock().unwrap(), [2, 2]);
    }

    /// A post after the seed: delivered once.
    #[test]
    fn a_post_after_the_seed_is_delivered_once() {
        let rec = Rec::default();
        rec.post(1);
        let q = rec.event_add();
        rec.post(2);
        assert_eq!(*q.lock().unwrap(), [1, 2]);
    }

    /// Between the count update and the store of every add and removal, the
    /// count is at or above the published map's length.
    #[test]
    fn the_count_never_falls_below_the_published_map() {
        let drops = Drops::default();
        let list = SubscriberList::default();
        for id in 0..3 {
            list.add(id as u16, probe(id, &drops), || ());
        }
        drop(list.retain(|f, _| f != 1));
        drop(list.retain(|_, _| false));
        let seen = MIDPOINTS.with(|m| m.take());
        assert_eq!(seen.len(), 10);
        assert!(seen.iter().all(|(count, len)| count >= len), "{seen:?}");
        assert!(list.is_empty() && list.load().is_empty());
    }

    /// Records its drop and the thread it ran on: the last holder of a
    /// removed monitor's `Arc`.
    struct Probe {
        id: u32,
        drops: Drops,
    }

    impl Drop for Probe {
        fn drop(&mut self) {
            self.drops
                .lock()
                .unwrap()
                .push((self.id, thread::current().id()));
        }
    }

    fn probe(id: u32, drops: &Drops) -> Arc<Probe> {
        Arc::new(Probe {
            id,
            drops: drops.clone(),
        })
    }

    fn ids(map: &SubscriberMap<Probe>, field: u16) -> Vec<u32> {
        map.of(field).map(|p| p.id).collect()
    }

    #[test]
    fn empty_to_one_and_attach_order_within_a_field() {
        let drops = Drops::default();
        let list = SubscriberList::default();
        assert!(list.is_empty() && list.load().is_empty());
        list.add(3, probe(1, &drops), || ());
        assert!(!list.is_empty());
        assert_eq!(ids(&list.load(), 3), [1]);
        assert!(ids(&list.load(), 2).is_empty());
        list.add(3, probe(2, &drops), || ());
        list.add(1, probe(3, &drops), || ());
        list.add(5, probe(4, &drops), || ());
        let map = list.load();
        assert_eq!(ids(&map, 3), [1, 2]);
        let order: Vec<_> = map.iter().map(|(f, p)| (f, p.id)).collect();
        assert_eq!(order, [(1, 3), (3, 1), (3, 2), (5, 4)]);
    }

    #[test]
    fn last_removed_empties_and_a_no_op_retain_stores_nothing() {
        let drops = Drops::default();
        let list = SubscriberList::default();
        list.add(0, probe(1, &drops), || ());
        MIDPOINTS.with(|m| m.take());
        assert!(list.retain(|_, _| true).is_empty());
        assert!(
            MIDPOINTS.with(|m| m.take()).is_empty(),
            "the no-op retain stored"
        );
        list.add(0, probe(2, &drops), || ());
        let gone = list.retain(|_, _| false);
        assert_eq!(gone.iter().map(|p| p.id).collect::<Vec<_>>(), [1, 2]);
        assert!(list.is_empty() && list.load().is_empty());
    }

    /// A reader's guard keeps the removed monitor visible; its drop frees
    /// nothing, and the next writer frees the old map on its own thread.
    #[test]
    fn remove_during_a_load() {
        let drops = Drops::default();
        let list = SubscriberList::default();
        list.add(7, probe(1, &drops), || ());
        let (to_writer, from_reader) = std::sync::mpsc::channel();
        let (to_reader, from_writer) = std::sync::mpsc::channel::<()>();
        let reader = thread::scope(|s| {
            let list = &list;
            let reader = s.spawn(move || {
                let guard = list.load();
                to_writer.send(()).unwrap();
                from_writer.recv().unwrap();
                assert_eq!(ids(&guard, 7), [1], "the guard's map changed");
                drop(guard);
                to_writer.send(()).unwrap();
                thread::current().id()
            });
            from_reader.recv().unwrap();
            let gone = list.retain(|_, p| p.id != 1);
            assert!(list.load().is_empty());
            drop(gone);
            to_reader.send(()).unwrap();
            from_reader.recv().unwrap();
            reader.join().unwrap()
        });
        let held = drops.lock().unwrap().len();
        list.add(7, probe(2, &drops), || ());
        let drops = drops.lock().unwrap().clone();
        assert!(drops.len() > held, "the next writer freed nothing");
        assert!(drops.iter().all(|(_, t)| *t != reader), "{drops:?}");
    }

    /// Two writers' copy-modify-stores serialise: no add is lost, and each
    /// writer's field keeps its attach order.
    #[test]
    fn two_writers_lose_no_add() {
        let drops = Drops::default();
        let list = SubscriberList::default();
        thread::scope(|s| {
            for field in [1u16, 2] {
                let (list, drops) = (&list, &drops);
                s.spawn(move || {
                    for id in 0..300 {
                        list.add(field, probe(id, drops), || ());
                    }
                });
            }
        });
        let map = list.load();
        assert_eq!(map.len(), 600);
        for field in [1, 2] {
            assert_eq!(ids(&map, field), (0..300).collect::<Vec<_>>());
        }
        drop(map);
        assert_eq!(list.retain(|f, _| f == 2).len(), 300);
        assert!(!list.is_empty());
        assert_eq!(list.retain(|_, _| false).len(), 300);
        assert!(list.is_empty());
    }

    /// The last reference to a monitor removed while a reader had the map sits
    /// in the map the removal replaced; the store that frees that map drops it
    /// after the writer mutex is released, from `add` and from `retain` alike.
    #[test]
    fn a_freed_map_drops_after_the_writer_mutex_is_released() {
        struct Chk;
        static LIST: std::sync::OnceLock<&'static SubscriberList<Chk>> = std::sync::OnceLock::new();
        static LOCKED_AT_DROP: StdMutex<Vec<bool>> = StdMutex::new(Vec::new());
        impl Drop for Chk {
            fn drop(&mut self) {
                if let Some(list) = LIST.get() {
                    LOCKED_AT_DROP.lock().unwrap().push(list.writer.is_locked());
                }
            }
        }
        let list = *LIST.get_or_init(|| Box::leak(Box::default()));
        // add's store frees the map that held the first.
        list.add(0, Arc::new(Chk), || ());
        let guard = list.load();
        drop(list.retain(|_, _| false));
        drop(guard);
        assert_eq!(LOCKED_AT_DROP.lock().unwrap().len(), 0);
        list.add(0, Arc::new(Chk), || ());
        assert_eq!(LOCKED_AT_DROP.lock().unwrap().len(), 1);
        // A guard keeps the second's map past add's sweep, so retain frees it,
        // before its caller drops the third.
        let guard = list.load();
        drop(list.retain(|_, _| false));
        list.add(0, Arc::new(Chk), || ());
        drop(guard);
        let third = list.retain(|_, _| false);
        assert_eq!(*LOCKED_AT_DROP.lock().unwrap(), [false, false]);
        drop(third);
        assert_eq!(LOCKED_AT_DROP.lock().unwrap().len(), 3);
    }

    #[test]
    fn an_add_after_close_is_refused_and_publishes_nothing() {
        let list = SubscriberList::<u32>::default();
        assert_eq!(list.close().map(|g| g.len()), Some(0));
        assert!(list.is_closed());
        assert!(list.close().is_none(), "only the first close closes");
        MIDPOINTS.with(|m| m.take());
        let mut seeded = false;
        let added = list.try_add(0, Arc::new(1), |_| Ok::<(), Closed>(()), || seeded = true);
        assert_eq!(added, Err(Closed));
        // The owner's check is not consulted: the list refuses first.
        let checked = list.try_add(
            0,
            Arc::new(2),
            |_| -> Result<(), Closed> { panic!() },
            || (),
        );
        assert_eq!(checked, Err(Closed));
        assert!(!seeded, "a refused add ran its seed");
        assert!(
            MIDPOINTS.with(|m| m.take()).is_empty(),
            "a refused add stored"
        );
        assert!(list.is_empty() && list.load().is_empty());
    }

    #[test]
    fn an_add_before_close_is_in_what_close_returns() {
        let list = SubscriberList::<u32>::default();
        list.add(0, Arc::new(1), || ());
        let gone = list.close().expect("the first close");
        assert_eq!(gone.iter().map(|g| **g).collect::<Vec<_>>(), [1]);
        assert!(list.is_empty() && list.load().is_empty());
    }

    /// A close started while an add is in its writer section waits for the
    /// publish and returns the add: no live entry survives a close.
    #[test]
    fn a_close_racing_an_add_in_flight_returns_the_add() {
        let list = SubscriberList::<u32>::default();
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let gone = thread::scope(|s| {
            let mut closer = None;
            let added = list.try_add(
                0,
                Arc::new(7),
                |_| -> Result<(), Closed> {
                    let list = &list;
                    let done_tx = done_tx.clone();
                    closer = Some(s.spawn(move || {
                        let gone = list.close();
                        done_tx.send(()).unwrap();
                        gone
                    }));
                    let raced = done_rx
                        .recv_timeout(std::time::Duration::from_millis(200))
                        .is_ok();
                    assert!(!raced, "the close finished inside the add's section");
                    Ok(())
                },
                || (),
            );
            assert_eq!(added, Ok(()));
            closer.unwrap().join().unwrap().expect("the first close")
        });
        assert_eq!(gone.iter().map(|g| **g).collect::<Vec<_>>(), [7]);
        assert!(list.load().is_empty(), "a live entry after close");
    }

    /// Unordered: every add is either refused or in close's set.
    #[test]
    fn a_close_racing_adds_leaves_none_live() {
        for _ in 0..300 {
            let list = SubscriberList::<u32>::default();
            let (added, gone) = thread::scope(|s| {
                let adder =
                    s.spawn(|| list.try_add(0, Arc::new(9), |_| Ok::<(), Closed>(()), || ()));
                let gone = list.close().expect("the first close");
                (adder.join().unwrap(), gone)
            });
            assert!(list.load().is_empty(), "a live entry after close");
            assert_eq!(added.is_ok(), gone.len() == 1, "{added:?} {gone:?}");
        }
    }

    /// The close's removed monitors reach the caller alive and as their only
    /// owner, and the map the close frees — the last owner of a monitor an
    /// earlier retain removed — drops after the writer mutex is released.
    #[test]
    fn close_drops_after_the_writer_mutex_is_released() {
        struct Chk(u16);
        static LIST: std::sync::OnceLock<&'static SubscriberList<Chk>> = std::sync::OnceLock::new();
        static DROPS: StdMutex<Vec<(u16, bool)>> = StdMutex::new(Vec::new());
        impl Drop for Chk {
            fn drop(&mut self) {
                if let Some(list) = LIST.get() {
                    DROPS
                        .lock()
                        .unwrap()
                        .push((self.0, list.writer.is_locked()));
                }
            }
        }
        let list = *LIST.get_or_init(|| Box::leak(Box::default()));
        list.add(0, Arc::new(Chk(1)), || ());
        list.add(0, Arc::new(Chk(2)), || ());
        // 1's last owner is now the map this retain displaced.
        let guard = list.load();
        drop(list.retain(|_, c| c.0 != 1));
        drop(guard);
        assert!(DROPS.lock().unwrap().is_empty());
        let gone = list.close().expect("the first close");
        assert_eq!(*DROPS.lock().unwrap(), [(1, false)], "close freed the map");
        assert_eq!(gone.iter().map(|g| g.0).collect::<Vec<_>>(), [2]);
        drop(gone);
        assert_eq!(*DROPS.lock().unwrap(), [(1, false), (2, false)]);
    }

    /// CANCEL / circuit close: the removed monitor's drop is its end of
    /// stream, so it reaches the caller alive and neither it nor the freed
    /// map drops under the writer mutex.
    #[test]
    fn retain_drops_after_the_writer_mutex_is_released() {
        struct Chk(u16);
        static LIST: std::sync::OnceLock<&'static SubscriberList<Chk>> = std::sync::OnceLock::new();
        static DROPS: StdMutex<Vec<(u16, bool)>> = StdMutex::new(Vec::new());
        impl Drop for Chk {
            fn drop(&mut self) {
                if let Some(list) = LIST.get() {
                    DROPS
                        .lock()
                        .unwrap()
                        .push((self.0, list.writer.is_locked()));
                }
            }
        }
        let list = *LIST.get_or_init(|| Box::leak(Box::default()));
        list.add(0, Arc::new(Chk(1)), || ());
        list.add(0, Arc::new(Chk(2)), || ());
        let gone = list.retain(|_, c| c.0 != 1);
        assert_eq!(gone.iter().map(|g| g.0).collect::<Vec<_>>(), [1]);
        assert!(DROPS.lock().unwrap().is_empty(), "dropped before return");
        drop(gone);
        // A removed monitor's last owner can be a map version the next
        // store frees.
        let guard = list.load();
        drop(list.retain(|_, _| false));
        drop(guard);
        list.add(0, Arc::new(Chk(3)), || ());
        assert_eq!(*DROPS.lock().unwrap(), [(1, false), (2, false)]);
    }

    /// A reader loading and walking the map while a writer adds and removes
    /// never frees a map version: every free lands on the writer's thread.
    #[test]
    fn a_racing_reader_never_frees_a_map() {
        let drops = Drops::default();
        let list = SubscriberList::default();
        let stop = AtomicBool::new(false);
        let (reader, writer) = thread::scope(|s| {
            let (list, stop, drops) = (&list, &stop, &drops);
            let reader = s.spawn(move || {
                crate::sync::prime_current_thread();
                let mut walked = 0usize;
                while !stop.load(Ordering::Acquire) {
                    let map = list.load();
                    walked += map.of(4).count();
                }
                std::hint::black_box(walked);
                thread::current().id()
            });
            let writer = s.spawn(move || {
                for id in 0..2000 {
                    list.add(4, probe(id, drops), || ());
                    if id % 2 == 1 {
                        drop(list.retain(|_, p| p.id != id - 1));
                    }
                }
                stop.store(true, Ordering::Release);
                thread::current().id()
            });
            (reader.join().unwrap(), writer.join().unwrap())
        });
        let drops = drops.lock().unwrap().clone();
        assert!(drops.iter().any(|(_, t)| *t == writer));
        assert!(drops.iter().all(|(_, t)| *t != reader), "a reader freed");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server::recgbl::EventMask;
    use crate::server::snapshot::Snapshot;
    use crate::types::EpicsValue;

    fn ev(v: i32) -> MonitorEvent {
        MonitorEvent::read_log(
            &mut Snapshot::new(EpicsValue::Long(v), 0, 0, std::time::SystemTime::UNIX_EPOCH),
            EventMask::VALUE,
        )
    }

    fn val(e: &MonitorEvent) -> i32 {
        match e.value().as_value().cloned().unwrap() {
            EpicsValue::Long(v) => v,
            ref other => panic!("expected Long, got {other:?}"),
        }
    }

    /// A monitor whose posts come faster than it is read, first of two tasks
    /// on one worker.
    #[test]
    fn a_monitor_that_always_has_an_update_does_not_keep_its_worker() {
        use crate::runtime::background::{CallbackPool, CallbackPriority, spawn_future};
        use crate::runtime::task::block_on_sync;
        const BAND: CallbackPriority = CallbackPriority::Medium;
        let pool = CallbackPool::with_config(16, 1);
        let (queued, both_queued) = std::sync::mpsc::channel::<()>();
        pool.request(BAND, Box::new(move || both_queued.recv().expect("queued")))
            .expect("request");
        let user = EventUser::new();
        let (sink, mut reader) = attach(&user, 1, LogKind::Val);
        let read = Arc::new(AtomicUsize::new(0));
        let seen = Arc::clone(&read);
        let monitor = spawn_future(&pool.handle(), BAND, async move {
            for v in 0..5 * i32::from(turn::UNITS) {
                sink.post(ev(v));
                assert_eq!(val(&reader.recv().await.expect("open")), v);
                read.fetch_add(1, Ordering::Relaxed);
            }
        });
        let next = spawn_future(
            &pool.handle(),
            BAND,
            async move { seen.load(Ordering::Relaxed) },
        );
        queued.send(()).expect("the worker waits");
        assert_eq!(
            block_on_sync(next).unwrap().expect("next"),
            usize::from(turn::UNITS)
        );
        block_on_sync(monitor).unwrap().expect("monitor");
    }

    /// Boundary `npend == 0`: C appends (`dbEvent.c:832-852`) — there is no last
    /// log to replace — even under flow control, and flags the ring's
    /// empty→non-empty transition (C `firstEventFlag`).
    #[epics_macros_rs::epics_test]
    async fn npend_zero_appends_even_under_flow_control() {
        let user = EventUser::new();
        user.flow_ctrl_on();
        let (sink, reader) = attach(&user, 1, LogKind::Val);
        assert_eq!(
            sink.post(ev(1)),
            PostOutcome::Appended { first_event: true }
        );
        assert_eq!(reader.npend(), 1);
        assert_eq!(
            reader.queue().n_duplicates(),
            0,
            "a monitor's first entry is not a duplicate"
        );
    }

    /// Boundary `npend > 0` with flow control ON: C replaces `*pLastLog` in
    /// place (`dbEvent.c:812-827`). The queue does not grow and no duplicate is
    /// created — which is exactly why the reader stays suspended.
    #[epics_macros_rs::epics_test]
    async fn npend_positive_under_flow_control_replaces_in_place() {
        let user = EventUser::new();
        user.flow_ctrl_on();
        let (sink, mut reader) = attach(&user, 1, LogKind::Val);
        sink.post(ev(1));
        assert_eq!(sink.post(ev(2)), PostOutcome::Replaced);
        assert_eq!(sink.post(ev(3)), PostOutcome::Replaced);
        assert_eq!(reader.npend(), 1, "the queue never grew past one entry");
        assert_eq!(reader.queue().nreplace(reader.id()), 2);
        assert_eq!(reader.queue().n_duplicates(), 0);
        user.flow_ctrl_off();
        assert_eq!(
            val(&reader.recv().await.unwrap()),
            3,
            "the latest value survives in the held entry"
        );
        assert!(matches!(reader.try_recv(), Err(TryRecvError::Empty)));
    }

    /// Boundary `npend > 0`, flow control OFF, ring space ABOVE the threshold:
    /// C appends (`dbEvent.c:832-852`), so distinct updates each get their own
    /// entry and each is delivered.
    #[epics_macros_rs::epics_test]
    async fn ring_space_above_threshold_appends_distinct_entries() {
        let user = EventUser::new();
        let (sink, mut reader) = attach(&user, 1, LogKind::Val);
        for v in 1..=3 {
            assert!(matches!(sink.post(ev(v)), PostOutcome::Appended { .. }));
        }
        assert_eq!(reader.npend(), 3);
        assert_eq!(reader.queue().n_duplicates(), 2, "npend 3 ⇒ 2 duplicates");
        let got: Vec<i32> = (0..3).map(|_| val(&reader.try_recv().unwrap())).collect();
        assert_eq!(got, vec![1, 2, 3]);
        assert_eq!(reader.queue().n_duplicates(), 0, "symmetric on drain");
    }

    /// R8-22 boundary — `npend > 0`, flow control OFF, ring space AT/BELOW the
    /// threshold: C replaces ONLY the monitor's last entry (`dbEvent.c:812-827`)
    /// and keeps every earlier distinct entry, so burst delivery is
    /// {earlier distinct backlog…, coalesced tail}. The old primitive parked the
    /// newest event in a side slot and the consumer then discarded the whole
    /// backlog, delivering only the newest.
    #[epics_macros_rs::epics_test]
    async fn ring_space_at_threshold_replaces_only_the_last_entry() {
        let user = EventUser::new();
        let (sink, mut reader) = attach(&user, 1, LogKind::Val);
        let appended = event_que_size() - events_per_que();
        for v in 0..appended as i32 {
            assert!(
                matches!(sink.post(ev(v)), PostOutcome::Appended { .. }),
                "post {v} must append while ring space is above the threshold"
            );
        }
        assert_eq!(reader.npend(), appended);
        // Ring space is now AT the threshold: every further post replaces the
        // tail in place.
        for v in 100..110 {
            assert_eq!(sink.post(ev(v)), PostOutcome::Replaced);
        }
        assert_eq!(reader.npend(), appended, "the backlog did not grow");
        assert_eq!(reader.queue().nreplace(reader.id()), 10);
        let got: Vec<i32> = (0..appended)
            .map(|_| val(&reader.try_recv().unwrap()))
            .collect();
        let mut want: Vec<i32> = (0..appended as i32 - 1).collect();
        want.push(109);
        assert_eq!(
            got, want,
            "earlier distinct entries survive; only the tail coalesced"
        );
        assert!(matches!(reader.try_recv(), Err(TryRecvError::Empty)));
    }

    /// A reader dropped with entries queued (C `db_cancel_event` with
    /// `npend > 0`, `dbEvent.c:601-640`): the next post is refused, the
    /// entries stay until the drain drops them through the accounting every
    /// removal uses (`event_remove`, `dbEvent.c:542-558`), and the slot and
    /// its quota come back only then (`dbEvent.c:623`, `:999-1002`).
    /// A sink closed while something still holds it — a retired
    /// `SubscriberList` map — refuses every later post, and its reader ends
    /// after what was queued before the close.
    #[test]
    fn a_closed_sink_refuses_posts_and_ends_after_its_queue() {
        let user = EventUser::new();
        let (sink, mut reader) = attach(&user, 1, LogKind::Val);
        assert!(matches!(sink.post(ev(1)), PostOutcome::Appended { .. }));
        sink.close();
        assert_eq!(sink.post(ev(2)), PostOutcome::Closed);
        assert!(
            reader.try_recv().is_ok(),
            "the entry queued before the close"
        );
        assert!(matches!(reader.try_recv(), Err(TryRecvError::Disconnected)));
        drop(sink);
        assert!(matches!(reader.try_recv(), Err(TryRecvError::Disconnected)));
    }

    /// A closed producer with its reader still attached reads closed, so the
    /// post walk's `reap_closed` drops the row rather than keep posting into
    /// a refused slot.
    #[epics_macros_rs::epics_test]
    async fn a_producer_closed_sink_reads_closed_while_its_reader_lives() {
        let user = EventUser::new();
        let (sink, _reader) = attach(&user, 1, LogKind::Val);
        assert!(!sink.is_closed());
        sink.close();
        assert!(sink.is_closed());
        assert_eq!(sink.post(ev(1)), PostOutcome::Closed);
    }

    #[epics_macros_rs::epics_test]
    async fn detach_with_queued_entries_keeps_the_duplicate_count_symmetric() {
        let user = EventUser::new();
        let (sink, reader) = attach(&user, 1, LogKind::Val);
        let que = reader.queue();
        let id = reader.id();
        for v in 1..=3 {
            sink.post(ev(v)); // npend 3 ⇒ 2 duplicates
        }
        assert_eq!(que.n_duplicates(), 2);
        assert_eq!(que.npend(id), 3);
        drop(reader);
        assert_eq!(sink.post(ev(4)), PostOutcome::Closed);
        assert!(sink.is_closed());
        assert_eq!(que.npend(id), 3, "cancel leaves the entries queued");
        assert_eq!(que.quota(), EVENT_ENTRIES, "and the quota reserved");
        assert!(
            circuit_now(&user).is_pending(),
            "a dead entry is never delivered"
        );
        assert_eq!(que.n_duplicates(), 0, "the drain removed its duplicates");
        assert_eq!(que.npend(id), 0, "its entries left the ring");
        assert_eq!(que.quota(), 0, "the quota comes back after the last");
    }

    /// Producer gone with entries still queued: the reader drains them and only
    /// then sees end-of-stream — the `mpsc` contract every consumer was written
    /// against.
    #[epics_macros_rs::epics_test]
    async fn producer_drop_drains_then_ends_the_stream() {
        let user = EventUser::new();
        let (sink, mut reader) = attach(&user, 1, LogKind::Val);
        sink.post(ev(1));
        sink.post(ev(2));
        drop(sink);
        assert_eq!(val(&reader.recv().await.unwrap()), 1);
        assert_eq!(val(&reader.recv().await.unwrap()), 2);
        assert!(reader.recv().await.is_none(), "drained ⇒ end of stream");
        assert!(matches!(reader.try_recv(), Err(TryRecvError::Disconnected)));
    }

    /// A reader suspended by EVENTS_OFF wakes on EVENTS_ON without needing a
    /// further post (C signals `ppendsem` from `db_event_flow_ctrl_mode_off`).
    /// A lost wake here would strand the monitor for good.
    #[epics_macros_rs::epics_test]
    async fn flow_ctrl_off_wakes_a_suspended_reader() {
        let user = Arc::new(EventUser::new());
        user.flow_ctrl_on();
        let (sink, mut reader) = attach(&user, 1, LogKind::Val);
        sink.post(ev(1));
        sink.post(ev(2)); // replaces in place: still one entry, no duplicate
        let u2 = user.clone();
        let waker = crate::runtime::task::Reactor::current()
            .expect("the test driver enters an executor")
            .spawn(async move {
                crate::runtime::task::yield_now().await;
                u2.flow_ctrl_off();
            });
        let got = crate::runtime::task::timeout(fact_budget::FACT_BUDGET, reader.recv())
            .await
            .expect("EVENTS_ON must wake the suspended reader")
            .expect("the held entry is delivered");
        waker.await.unwrap();
        assert_eq!(val(&got), 2, "the held entry carries the latest value");
    }

    /// R8-23 boundary — a duplicate on a SIBLING subscription. C's `nDuplicates`
    /// is a field of the queue (`dbEvent.c:80`), so `event_read`'s gate
    /// (`flowCtrlMode && nDuplicates == 0`, `dbEvent.c:947`) is answered by the
    /// queue as a whole: a duplicate queued for monitor B releases the drain of
    /// monitor A's entry even though A has no duplicate of its own.
    ///
    /// The per-subscription queues this replaced evaluated the gate per monitor,
    /// so A stayed suspended until EVENTS_ON.
    #[epics_macros_rs::epics_test]
    async fn duplicate_on_a_sibling_subscription_releases_the_events_off_drain() {
        let user = EventUser::new();
        let (sink_a, mut reader_a) = attach(&user, 1, LogKind::Val);
        let (sink_b, _reader_b) = attach(&user, 2, LogKind::Val);
        assert!(
            std::ptr::eq(&*reader_a.queue(), &*_reader_b.queue()),
            "the quota admits both monitors to one queue — C's sharing granularity"
        );

        sink_a.post(ev(1)); // A: npend 1, no duplicate of its own
        sink_b.post(ev(10));
        sink_b.post(ev(11)); // B: npend 2 ⇒ the queue holds one duplicate
        assert_eq!(reader_a.queue().n_duplicates(), 1);

        user.flow_ctrl_on();
        let got = crate::runtime::task::timeout(fact_budget::FACT_BUDGET, reader_a.recv())
            .await
            .expect("a duplicate anywhere on the queue must release the drain")
            .expect("A's entry is delivered");
        assert_eq!(val(&got), 1);
    }

    /// The complement of the boundary above — EVENTS_OFF with the queue holding
    /// NO duplicate on any subscription: every reader on it suspends, and
    /// EVENTS_ON releases them all.
    #[epics_macros_rs::epics_test]
    async fn flow_control_without_duplicates_suspends_every_reader_on_the_queue() {
        let user = EventUser::new();
        user.flow_ctrl_on();
        let (sink_a, mut reader_a) = attach(&user, 1, LogKind::Val);
        let (sink_b, mut reader_b) = attach(&user, 2, LogKind::Val);
        sink_a.post(ev(1));
        sink_b.post(ev(2));
        assert_eq!(reader_a.queue().n_duplicates(), 0);
        assert!(matches!(reader_a.try_recv(), Err(TryRecvError::Empty)));
        assert!(matches!(reader_b.try_recv(), Err(TryRecvError::Empty)));
        user.flow_ctrl_off();
        assert_eq!(val(&reader_a.try_recv().unwrap()), 1);
        assert_eq!(val(&reader_b.try_recv().unwrap()), 2);
    }

    /// Boundary `quota == size - EVENT_ENTRIES`: C chains a new queue rather than
    /// overbooking the ring (`dbEvent.c:450-469`), so a circuit's monitors past
    /// the cap share a *different* `nDuplicates`.
    #[epics_macros_rs::epics_test]
    async fn quota_exhaustion_chains_a_second_queue() {
        let user = EventUser::new();
        let cap = event_que_size() / EVENT_ENTRIES - 1;
        let mut held = Vec::new();
        for sid in 0..cap as u32 {
            held.push(attach(&user, sid, LogKind::Val));
        }
        let first = held[0].1.queue();
        for (_, reader) in &held {
            assert!(std::ptr::eq(&*reader.queue(), &*first), "all within quota");
        }
        assert_eq!(first.quota(), event_que_size() - EVENT_ENTRIES);

        let (_sink, overflow) = attach(&user, cap as u32, LogKind::Val);
        assert!(
            !std::ptr::eq(&*overflow.queue(), &*first),
            "the {cap}th monitor exhausts the quota; the next one chains a queue"
        );
        assert_eq!(overflow.queue().quota(), EVENT_ENTRIES);
    }

    /// C releases the cancelled monitor's quota (`dbEvent.c:999-1002`), so the
    /// freed slot is reusable — the next attach lands back on the first queue
    /// instead of chaining forever.
    #[epics_macros_rs::epics_test]
    async fn detaching_a_monitor_releases_its_quota() {
        let user = EventUser::new();
        let cap = event_que_size() / EVENT_ENTRIES - 1;
        let mut held: Vec<_> = (0..cap as u32)
            .map(|sid| attach(&user, sid, LogKind::Val))
            .collect();
        let first = held[0].1.queue();
        assert_eq!(first.quota(), event_que_size() - EVENT_ENTRIES);
        held.pop(); // cancel one monitor: sink and reader both go
        assert_eq!(first.quota(), event_que_size() - 2 * EVENT_ENTRIES);
        let (_sink, reader) = attach(&user, 900, LogKind::Val);
        assert!(
            std::ptr::eq(&*reader.queue(), &*first),
            "the released quota must be reusable"
        );
    }

    /// Teardown symmetry on a SHARED queue: cancelling one monitor removes only
    /// its own duplicates from the queue-level count; its sibling's stay.
    #[epics_macros_rs::epics_test]
    async fn detaching_one_monitor_leaves_a_siblings_duplicates_counted() {
        let user = EventUser::new();
        let (sink_a, reader_a) = attach(&user, 1, LogKind::Val);
        let (sink_b, mut reader_b) = attach(&user, 2, LogKind::Val);
        let que = reader_a.queue();
        for v in 1..=3 {
            sink_a.post(ev(v)); // A: npend 3 ⇒ 2 duplicates
        }
        for v in 10..=11 {
            sink_b.post(ev(v)); // B: npend 2 ⇒ 1 duplicate
        }
        assert_eq!(que.n_duplicates(), 3);
        drop(reader_a);
        drop(sink_a);
        assert_eq!(que.n_duplicates(), 3, "A's entries wait for the drain");
        assert_eq!(val(&reader_b.try_recv().unwrap()), 10);
        assert_eq!(
            que.n_duplicates(),
            0,
            "A's duplicates left on the way to B's first entry, then B's own"
        );
        assert_eq!(que.npend(reader_b.id()), 1, "B's second entry is untouched");
        drop(reader_b);
        drop(sink_b);
        assert_eq!(
            que.quota(),
            EVENT_ENTRIES,
            "B's entry holds its reservation"
        );
        assert!(circuit_now(&user).is_pending());
        assert_eq!(que.n_duplicates(), 0);
        assert_eq!(que.quota(), 0, "both monitors released their reservation");
    }

    // -- poll_recv: the poll-based reader the QSRV group drain multiplexes on

    /// A waker that counts its wakes, for driving `poll_recv` without a
    /// runtime. `std::task::Wake` gives the `RawWaker` plumbing for free.
    struct CountWaker(std::sync::atomic::AtomicUsize);

    impl std::task::Wake for CountWaker {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, Ordering::SeqCst);
        }
    }

    fn count_waker() -> (Arc<CountWaker>, std::task::Waker) {
        let counter = Arc::new(CountWaker(std::sync::atomic::AtomicUsize::new(0)));
        let waker = std::task::Waker::from(counter.clone());
        (counter, waker)
    }

    /// C `eventsRemaining`: an entry is told whether its queue holds another,
    /// so the last of a drained queue reads `false`.
    #[test]
    fn the_last_entry_of_a_drained_queue_reports_none_remaining() {
        let user = EventUser::new();
        let (a, _ra) = attach(&user, 1, LogKind::Val);
        let (b, _rb) = attach(&user, 2, LogKind::Val);
        a.post(ev(1));
        b.post(ev(2));
        let mut got = Vec::new();
        while let std::task::Poll::Ready(CircuitEvent::Event {
            event, remaining, ..
        }) = circuit_now(&user)
        {
            got.push((val(&event), remaining));
        }
        assert_eq!(got, [(1, true), (2, false)]);
        b.post(ev(3));
        assert!(matches!(
            circuit_now(&user),
            std::task::Poll::Ready(CircuitEvent::Event {
                remaining: false,
                ..
            })
        ));
    }

    /// C reads `evque[getix]` before the dead-entry skip (`dbEvent.c:965`), so
    /// a cancelled monitor's entry next in the ring still counts as remaining.
    #[test]
    fn a_cancelled_monitors_next_entry_counts_as_remaining() {
        let user = EventUser::new();
        let (a, _ra) = attach(&user, 1, LogKind::Val);
        let (b, rb) = attach(&user, 2, LogKind::Val);
        a.post(ev(1));
        b.post(ev(2));
        drop(rb);
        assert!(matches!(
            circuit_now(&user),
            std::task::Poll::Ready(CircuitEvent::Event {
                sid: 1,
                remaining: true,
                ..
            })
        ));
        assert!(circuit_now(&user).is_pending());
    }

    /// The queue lock is on `epicsMutexShowAll`'s list, as C's `writelock`,
    /// for as long as the queue lives. `ppendsem`, an event in C, is an
    /// unlisted type and cannot be.
    #[test]
    fn the_queue_lock_is_listed_as_its_writelock() {
        let listed = |addr: usize| {
            crate::runtime::sync::mutex_report(false)
                .shown
                .iter()
                .find(|e| e.addr() == addr)
                .map(|e| e.c_mutex())
        };
        let user = EventUser::new();
        let (sink, reader) = attach(&user, 1, LogKind::Val);
        let que = reader.queue().inner.registered_addr();
        assert_eq!(listed(que), Some(CMutex::EvQueWriteLock));
        drop((sink, reader, user));
        assert_eq!(listed(que), None, "a dropped lock is still listed");
    }

    /// Records whether `ppendsem` was held when it was woken.
    struct HeldAtWake(Arc<FlowCtrl>, std::sync::atomic::AtomicBool);

    impl std::task::Wake for HeldAtWake {
        fn wake(self: Arc<Self>) {
            let held = self.0.ppendsem.try_lock().is_none();
            self.1.store(held, Ordering::SeqCst);
        }
    }

    /// The wake runs with `ppendsem` released, so the woken consumer's park
    /// does not contend with the waker's release.
    #[test]
    fn wake_readers_wakes_after_releasing_ppendsem() {
        let user = EventUser::new();
        let (sink, mut reader) = attach(&user, 7, LogKind::Val);
        let probe = Arc::new(HeldAtWake(
            user.flow.clone(),
            std::sync::atomic::AtomicBool::new(true),
        ));
        let waker = std::task::Waker::from(probe.clone());
        let mut cx = std::task::Context::from_waker(&waker);
        assert!(reader.poll_recv(&mut cx).is_pending());
        sink.post(ev(1));
        assert!(!probe.1.load(Ordering::SeqCst), "woken under ppendsem");
    }

    /// Boundary empty→posted: a parked `poll_recv` registers its waker, a
    /// post wakes it exactly through `wake_readers`, and the re-poll drains
    /// the entry then parks again. Also proves the waker is NOT re-woken by
    /// its own drain (no self-wake loop for the group drain to spin on).
    #[test]
    fn poll_recv_parks_then_delivers_on_post() {
        let user = EventUser::new();
        let (sink, mut reader) = attach(&user, 7, LogKind::Val);
        let (counter, waker) = count_waker();
        let mut cx = std::task::Context::from_waker(&waker);

        assert!(reader.poll_recv(&mut cx).is_pending(), "empty queue parks");
        assert_eq!(counter.0.load(Ordering::SeqCst), 0);

        sink.post(ev(41));
        assert_eq!(
            counter.0.load(Ordering::SeqCst),
            1,
            "the post must flush the registered waker"
        );
        match reader.poll_recv(&mut cx) {
            std::task::Poll::Ready(Some(event)) => assert_eq!(val(&event), 41),
            other => panic!("expected the posted event, got {other:?}"),
        }
        assert!(
            reader.poll_recv(&mut cx).is_pending(),
            "drained queue parks"
        );
        // Delivering must not have woken the waker again.
        assert_eq!(counter.0.load(Ordering::SeqCst), 1);
    }

    /// Boundary producer-gone: queued entries still drain through
    /// `poll_recv`, then the stream ends with `Ready(None)` — same contract
    /// as `recv()` — and the teardown itself wakes a parked poller.
    #[test]
    fn poll_recv_drains_backlog_then_reports_disconnect() {
        let user = EventUser::new();
        let (sink, mut reader) = attach(&user, 7, LogKind::Val);
        let (counter, waker) = count_waker();
        let mut cx = std::task::Context::from_waker(&waker);

        sink.post(ev(1));
        sink.post(ev(2));
        match reader.poll_recv(&mut cx) {
            std::task::Poll::Ready(Some(event)) => assert_eq!(val(&event), 1),
            other => panic!("expected first entry, got {other:?}"),
        }
        match reader.poll_recv(&mut cx) {
            std::task::Poll::Ready(Some(event)) => assert_eq!(val(&event), 2),
            other => panic!("expected second entry, got {other:?}"),
        }
        assert!(reader.poll_recv(&mut cx).is_pending());
        let woken_before = counter.0.load(Ordering::SeqCst);
        drop(sink);
        assert!(
            counter.0.load(Ordering::SeqCst) > woken_before,
            "producer teardown must wake the parked poller"
        );
        assert!(
            matches!(reader.poll_recv(&mut cx), std::task::Poll::Ready(None)),
            "producer gone + queue drained ⇒ end of stream"
        );
    }

    /// Boundary EVENTS_OFF: an entry withheld by flow control parks
    /// `poll_recv` exactly where `recv()` suspends (`flowCtrlMode &&
    /// nDuplicates == 0`), and EVENTS_ON releases it through
    /// `wake_readers`.
    #[test]
    fn poll_recv_respects_events_off_and_wakes_on_events_on() {
        let user = EventUser::new();
        let (sink, mut reader) = attach(&user, 7, LogKind::Val);
        let (counter, waker) = count_waker();
        let mut cx = std::task::Context::from_waker(&waker);

        user.flow_ctrl_on();
        sink.post(ev(5)); // npend 0 → appends even under flow control
        assert!(
            reader.poll_recv(&mut cx).is_pending(),
            "EVENTS_OFF with no duplicates suspends the poll-based reader too"
        );
        user.flow_ctrl_off();
        assert_eq!(
            counter.0.load(Ordering::SeqCst),
            1,
            "the post preceded registration (woke nobody); EVENTS_ON must wake \
             the parked poller"
        );
        match reader.poll_recv(&mut cx) {
            std::task::Poll::Ready(Some(event)) => assert_eq!(val(&event), 5),
            other => panic!("expected the withheld entry after EVENTS_ON, got {other:?}"),
        }
    }

    // -- the post path wakes on C's `firstEventFlag` only (`dbEvent.c:842-867`)

    /// An armed consumer slot sees every `ppendsem` take a post makes. Only
    /// the post that makes the ring non-empty takes it.
    /// Three laps of the ring, a sibling's entry taken ahead of the older one
    /// each time, keep both monitors' order.
    #[test]
    fn entries_keep_their_order_across_the_ring_wrap() {
        let user = EventUser::new();
        let (sink_a, mut reader_a) = attach(&user, 1, LogKind::Val);
        let (sink_b, mut reader_b) = attach(&user, 2, LogKind::Val);
        let size = reader_a.queue().report(reader_a.id()).ring_size;
        for v in 0..3 * size as i32 {
            sink_a.post(ev(v));
            sink_a.post(ev(v + 1));
            sink_b.post(ev(-v));
            assert_eq!(val(&reader_b.try_recv().unwrap()), -v);
            assert_eq!(val(&reader_a.try_recv().unwrap()), v);
            assert_eq!(val(&reader_a.try_recv().unwrap()), v + 1);
        }
        assert_eq!(reader_a.queue().report(reader_a.id()).ring_space, size);
    }

    /// Run `f` on its own thread; a deadlock fails the test instead of
    /// hanging it.
    fn finishes(f: impl FnOnce() + Send + 'static) {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            f();
            let _ = tx.send(());
        });
        rx.recv_timeout(fact_budget::FACT_BUDGET)
            .expect("deadlocked: user state dropped under the EvQue lock");
    }

    /// A PV whose monitor context is its own last owner, and a second
    /// monitor of it on the same queue whose sink closes when the PV drops.
    fn pv_owned_by_its_slot(user: &EventUser) -> (EventReader, EventReader) {
        use crate::server::pv::ProcessVariable;
        use crate::types::DbFieldType;
        let pv = Arc::new(ProcessVariable::new("EVQ:LAST", EpicsValue::Double(1.0)));
        let mask = (EventMask::VALUE | EventMask::LOG).bits();
        let ctx: DeliveryContext = Arc::new(pv.clone());
        let owner = pv
            .add_subscriber_on(user, 1, DbFieldType::Double, mask, &ctx)
            .unwrap();
        let other = pv
            .add_subscriber_on(user, 2, DbFieldType::Double, mask, no_context())
            .unwrap();
        (owner, other)
    }

    /// A monitor cancelled with an update queued gives up its context, which
    /// held the last PV reference, and its slot stays for the drain.
    #[test]
    fn a_slot_kept_for_its_entries_drops_its_context_after_the_lock() {
        let user = EventUser::new();
        let (owner, other) = pv_owned_by_its_slot(&user);
        let pv = user.context(owner.id()).unwrap();
        pv.downcast_ref::<Arc<crate::server::pv::ProcessVariable>>()
            .unwrap()
            .set(EpicsValue::Double(2.0))
            .expect("a value of the PV's type");
        drop(pv);
        assert_eq!(owner.npend(), 1);
        finishes(move || {
            drop(owner);
            let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
            while user.poll_next(&mut cx).is_ready() {}
            drop(other);
        });
    }

    /// A monitor cancelled with nothing queued frees its slot at once.
    #[test]
    fn a_slot_freed_by_its_reader_drops_its_context_after_the_lock() {
        let user = EventUser::new();
        let (owner, other) = pv_owned_by_its_slot(&user);
        assert_eq!(owner.npend(), 0);
        finishes(move || {
            drop(owner);
            drop(other);
            drop(user);
        });
    }

    /// A parked waker displaced by the next park can be its task's last
    /// reference, whose drop drops the task's readers.
    #[test]
    fn a_displaced_waker_drops_after_the_lock() {
        struct HoldsReader(std::sync::Mutex<Option<EventReader>>);
        impl std::task::Wake for HoldsReader {
            fn wake(self: Arc<Self>) {
                self.0.lock().unwrap().take();
            }
        }
        let user = EventUser::new();
        let (_sink, mut reader) = attach(&user, 1, LogKind::Val);
        let (_held_sink, held) = attach(&user, 2, LogKind::Val);
        let first =
            std::task::Waker::from(Arc::new(HoldsReader(std::sync::Mutex::new(Some(held)))));
        assert!(
            reader
                .poll_recv(&mut std::task::Context::from_waker(&first))
                .is_pending()
        );
        drop(first);
        finishes(move || {
            let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
            assert!(reader.poll_recv(&mut cx).is_pending());
        });
    }

    /// Records whether the queue lock was held when it was woken or dropped.
    struct HeldAtDrop(Pin<Arc<EvQue>>, Arc<std::sync::atomic::AtomicBool>);

    impl HeldAtDrop {
        fn record(&self) {
            self.1
                .store(self.0.inner.try_lock().is_none(), Ordering::SeqCst);
        }
    }

    impl std::task::Wake for HeldAtDrop {
        fn wake(self: Arc<Self>) {
            self.record();
        }
    }

    impl Drop for HeldAtDrop {
        fn drop(&mut self) {
            self.record();
        }
    }

    /// The fast form of the test above: the displaced waker drops with the
    /// queue lock free, so a drop under it fails instead of deadlocking.
    #[test]
    fn a_displaced_waker_drops_with_the_queue_unlocked() {
        let user = EventUser::new();
        let (_sink, mut reader) = attach(&user, 1, LogKind::Val);
        let held = Arc::new(std::sync::atomic::AtomicBool::new(true));
        let first = std::task::Waker::from(Arc::new(HeldAtDrop(reader.queue(), held.clone())));
        assert!(
            reader
                .poll_recv(&mut std::task::Context::from_waker(&first))
                .is_pending()
        );
        drop(first);
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        assert!(reader.poll_recv(&mut cx).is_pending());
        assert!(
            !held.load(Ordering::SeqCst),
            "displaced waker dropped under the lock"
        );
    }

    /// Records whether the chain lock was held when it was woken or dropped.
    struct ChainHeldAtDrop(Arc<EventUser>, Arc<std::sync::atomic::AtomicBool>);

    impl ChainHeldAtDrop {
        fn record(&self) {
            self.1
                .store(self.0.ques.try_lock().is_none(), Ordering::SeqCst);
        }
    }

    impl std::task::Wake for ChainHeldAtDrop {
        fn wake(self: Arc<Self>) {
            self.record();
        }
    }

    impl Drop for ChainHeldAtDrop {
        fn drop(&mut self) {
            self.record();
        }
    }

    /// The circuit consumer's displaced waker drops with the chain lock
    /// free, so a future whose drop closes the circuit's replies does not
    /// deadlock on it.
    #[test]
    fn a_displaced_circuit_waker_drops_with_the_chain_unlocked() {
        let user = Arc::new(EventUser::new());
        let held = Arc::new(std::sync::atomic::AtomicBool::new(true));
        let first = std::task::Waker::from(Arc::new(ChainHeldAtDrop(user.clone(), held.clone())));
        assert!(
            user.poll_next(&mut std::task::Context::from_waker(&first))
                .is_pending()
        );
        drop(first);
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        assert!(user.poll_next(&mut cx).is_pending());
        assert!(
            !held.load(Ordering::SeqCst),
            "displaced waker dropped under the chain lock"
        );
    }

    #[test]
    fn only_the_post_that_fills_an_empty_ring_wakes() {
        let user = EventUser::new();
        let (sink, _reader) = attach(&user, 1, LogKind::Val);
        let (counter, waker) = count_waker();
        let cx = std::task::Context::from_waker(&waker);
        drop(sink.que.flow.ppendsem().park(&cx));
        sink.post(ev(1));
        assert_eq!(
            counter.0.load(Ordering::SeqCst),
            1,
            "empty ring: first post wakes"
        );
        for v in 2..10 {
            drop(sink.que.flow.ppendsem().park(&cx));
            sink.post(ev(v));
        }
        assert_eq!(
            counter.0.load(Ordering::SeqCst),
            1,
            "a non-empty ring wakes no one"
        );
    }

    /// EVENTS_OFF parks the reader on a non-empty ring: a replace-last post
    /// leaves it parked, and EVENTS_ON is its one wake.
    /// A log built in its ring slot from the poster's parts is the log a
    /// built event would have queued, on append, replace and collapse.
    #[test]
    fn parts_land_as_the_log_they_make() {
        use crate::server::pv::{LogHead, NativeValue};
        let head = LogHead::of(&Snapshot::new(
            EpicsValue::Long(0),
            3,
            2,
            std::time::SystemTime::UNIX_EPOCH,
        ));
        let parts = |v: i32, mask| LogParts {
            head: &head,
            value: LogData::Val(NativeValue::Long(v)),
            origin: 9,
            mask,
        };
        for kind in [LogKind::Val, LogKind::Ref] {
            let taken = |by_parts: bool| {
                let user = EventUser::new();
                user.flow_ctrl_on();
                let (sink, mut reader) = attach(&user, 1, kind);
                let mut outcomes = Vec::new();
                for (v, mask) in [(1, EventMask::VALUE), (2, EventMask::LOG)] {
                    let mut burst = PostBurst::new();
                    outcomes.push(if by_parts {
                        sink.post_parts(&mut burst, parts(v, mask))
                    } else {
                        sink.post_in(&mut burst, MonitorEvent::of_log(parts(v, mask).into_log()))
                    });
                }
                user.flow_ctrl_off();
                (outcomes, format!("{:?}", reader.try_recv().unwrap()))
            };
            let (outcomes, log) = taken(true);
            assert_eq!((outcomes.clone(), log.clone()), taken(false), "{kind:?}");
            assert_eq!(
                outcomes[1],
                match kind {
                    LogKind::Val => PostOutcome::Replaced,
                    LogKind::Ref => PostOutcome::Collapsed,
                },
            );
        }
    }

    #[test]
    fn a_replace_under_events_off_wakes_no_one() {
        let user = EventUser::new();
        let (sink, mut reader) = attach(&user, 1, LogKind::Val);
        let (counter, waker) = count_waker();
        let mut cx = std::task::Context::from_waker(&waker);
        user.flow_ctrl_on();
        sink.post(ev(1));
        assert!(reader.poll_recv(&mut cx).is_pending());
        assert_eq!(sink.post(ev(2)), PostOutcome::Replaced);
        assert_eq!(counter.0.load(Ordering::SeqCst), 0);
        user.flow_ctrl_off();
        assert_eq!(counter.0.load(Ordering::SeqCst), 1);
    }

    /// The latest-only drop (`dbEvent.c:794-800`) wakes no one either, nor
    /// does a sibling's first entry appended to the same non-empty ring.
    #[test]
    fn a_collapse_or_a_siblings_append_to_a_held_ring_wakes_no_one() {
        let user = EventUser::new();
        let (sink, mut reader) = attach(&user, 1, LogKind::Ref);
        let (sibling, _rs) = attach(&user, 2, LogKind::Val);
        let (counter, waker) = count_waker();
        let mut cx = std::task::Context::from_waker(&waker);
        user.flow_ctrl_on();
        sink.post(wide_ref());
        assert!(reader.poll_recv(&mut cx).is_pending());
        assert_eq!(sink.post(wide_ref()), PostOutcome::Collapsed);
        assert_eq!(
            sibling.post(ev(3)),
            PostOutcome::Appended { first_event: false }
        );
        assert_eq!(counter.0.load(Ordering::SeqCst), 0);
    }

    /// A value too wide for C's `union native_value`: a 32-element waveform
    /// copied into the log as a filter's copy (`arr`), tagged with `v` in
    /// element 0 so delivery order is checkable.
    fn wide(v: i32) -> MonitorEvent {
        let mut arr = vec![0.0f64; 32];
        arr[0] = v as f64;
        MonitorEvent::read_log(
            &mut Snapshot::new(
                EpicsValue::DoubleArray(arr.into()),
                0,
                0,
                std::time::SystemTime::UNIX_EPOCH,
            ),
            EventMask::VALUE,
        )
    }

    /// The log a producer posts for that waveform: no value, read at
    /// delivery (`dbfl_type_ref`).
    fn wide_ref() -> MonitorEvent {
        MonitorEvent::post_log(
            &Snapshot::new(
                EpicsValue::DoubleArray(vec![0.0; 32].into()),
                0,
                0,
                std::time::SystemTime::UNIX_EPOCH,
            ),
            0,
            EventMask::VALUE,
        )
    }

    fn wide_val(e: &MonitorEvent) -> i32 {
        match e.value().as_value().cloned().unwrap() {
            EpicsValue::DoubleArray(ref arr) => arr[0] as i32,
            ref other => panic!("expected DoubleArray, got {other:?}"),
        }
    }

    /// The consumer reads a waiting reference's value at delivery, so the
    /// alarm, the message, the time, the tag and the place beside it are the
    /// last post's, and the classes those of every post the entry holds. A
    /// copied scalar keeps its own.
    #[test]
    fn a_waiting_reference_speaks_for_the_last_post_it_holds() {
        use crate::server::pv::{LogHead, NativeValue};
        let at = |n: u16| crate::types::WallTime::from_unix(n.into(), 0);
        let head = |n: u16| {
            let mut post = Snapshot::new(EpicsValue::Long(n.into()), 10 + n, n, at(n));
            post.alarm.amsg = format!("post {n}").into();
            post.user_tag = n.into();
            post.place = std::num::NonZeroU64::new(n.into());
            LogHead::of(&post)
        };
        let told = |log: MonitorEvent| {
            (
                (log.stat(), log.sevr(), log.amsg().to_string()),
                (log.time(), log.utag(), log.place()),
                log.mask(),
            )
        };
        let of = |n: u16, mask| {
            let place = std::num::NonZeroU64::new(n.into());
            let alarm = (10 + n, n, format!("post {n}"));
            (alarm, (at(n), n.into(), place), mask)
        };
        let (value, alarm) = (EventMask::VALUE, EventMask::ALARM);
        let (log, property) = (EventMask::LOG, EventMask::PROPERTY);
        for held in [false, true] {
            for masks in [
                [value, value, value],
                [value | alarm, value, log],
                [value, log, value | alarm],
                [value, alarm, property],
                [EventMask::READ, value, alarm],
            ] {
                for kind in [LogKind::Ref, LogKind::Val] {
                    let user = EventUser::new();
                    let (sink, mut reader) = attach(&user, 1, kind);
                    if held {
                        user.flow_ctrl_on();
                    }
                    for (n, mask) in (1..).zip(masks) {
                        let value = match kind {
                            LogKind::Ref => LogData::Ref,
                            LogKind::Val => LogData::Val(NativeValue::Long(n.into())),
                        };
                        let head = &head(n);
                        let parts = LogParts {
                            head,
                            value,
                            origin: 0,
                            mask,
                        };
                        sink.post_parts(&mut PostBurst::new(), parts);
                    }
                    user.flow_ctrl_off();
                    let got: Vec<_> =
                        std::iter::from_fn(|| reader.try_recv().ok().map(told)).collect();
                    let [a, b, c] = masks;
                    let all = a | b | c;
                    let expected = match (kind, held) {
                        (LogKind::Ref, _) | (LogKind::Val, true) => vec![of(3, all)],
                        (LogKind::Val, false) => vec![of(1, a), of(2, b), of(3, c)],
                    };
                    assert_eq!(got, expected, "{kind:?}, held: {held}, {masks:?}");
                }
            }
        }
    }

    /// An entry is the echo of its reader's own put only where every post it
    /// holds is one: `DbSubscription` skips an echo, and the other writer's
    /// post would go with it.
    #[test]
    fn a_waiting_reference_is_an_echo_only_where_every_post_is() {
        for (origins, expected) in [
            ([7, 7], 7),
            ([7, 0], 0),
            ([0, 7], 0),
            ([7, 9], 0),
            ([9, 7], 0),
        ] {
            let user = EventUser::new();
            let (sink, mut reader) = attach(&user, 1, LogKind::Ref);
            for origin in origins {
                let value = EpicsValue::String("x".into());
                let post = Snapshot::new(value, 0, 0, std::time::SystemTime::UNIX_EPOCH);
                sink.post(MonitorEvent::post_log(&post, origin, EventMask::VALUE));
            }
            assert_eq!(reader.try_recv().unwrap().origin(), expected, "{origins:?}");
        }
    }

    /// The memory bound, at the boundary that used to break it: ring space is
    /// ABOVE the replace threshold, which is precisely where a by-value monitor
    /// appends (see `ring_space_above_threshold_appends_distinct_entries`).
    /// A by-reference monitor must NOT append there — C's early-drop
    /// (`dbEvent.c:794-800`) caps it at one entry regardless of ring space.
    #[epics_macros_rs::epics_test]
    async fn a_ref_monitor_holds_one_entry_however_much_ring_space_is_free() {
        let user = EventUser::new();
        let (sink, mut reader) = attach(&user, 1, LogKind::Ref);
        assert_eq!(
            sink.post(wide_ref()),
            PostOutcome::Appended { first_event: true },
            "npend == 0 appends: C has no queued log to drop against"
        );
        let posts = event_que_size() * 4;
        for v in 1..posts {
            assert_eq!(
                sink.post(wide_ref()),
                PostOutcome::Collapsed,
                "post {v} landed on a non-empty by-reference monitor"
            );
        }
        assert_eq!(reader.npend(), 1);
        assert_eq!(reader.queue().n_duplicates(), 0);
        assert_eq!(
            reader.queue().nreplace(reader.id()),
            0,
            "C's early-drop is not a replacement and raises no nreplace"
        );
        assert_eq!(reader.queue().ncollapse(reader.id()), posts as u64 - 1);
        assert_eq!(
            reader.recv().await.unwrap().value(),
            crate::server::pv::LogValue::Ref,
            "the entry holds no value: the consumer reads the field"
        );
        assert!(matches!(reader.try_recv(), Err(TryRecvError::Empty)));
    }

    /// The kind is fixed at attach, as C's `useValque` is (`dbEvent.c:493-500`):
    /// a by-reference monitor stores no value even when a post carries a
    /// scalar, so its second post is dropped; a by-value monitor keeps
    /// queueing.
    #[epics_macros_rs::epics_test]
    async fn the_kind_is_fixed_at_attach() {
        let user = EventUser::new();
        let (sink, reader) = attach(&user, 1, LogKind::Ref);
        assert!(reader.queue().latest_only(reader.id()));
        assert!(matches!(sink.post(ev(7)), PostOutcome::Appended { .. }));
        assert_eq!(sink.post(ev(8)), PostOutcome::Collapsed);
        assert_eq!(reader.npend(), 1);
        let mut reader = reader;
        assert_eq!(
            reader.try_recv().unwrap().value(),
            crate::server::pv::LogValue::Ref
        );
        let (sink, reader) = attach(&user, 2, LogKind::Val);
        assert!(!reader.queue().latest_only(reader.id()));
        sink.post(ev(7));
        sink.post(ev(8));
        assert_eq!(reader.npend(), 2);
    }

    /// A filter's copy (`arr`, C `dbfl_type_ref` with a `dtor`) is not a
    /// reference, so it is never dropped against one: it queues and replaces
    /// as a value does, and the consumer gets the copy.
    #[epics_macros_rs::epics_test]
    async fn a_filter_copy_on_a_ref_monitor_queues_as_a_value() {
        let user = EventUser::new();
        let (sink, mut reader) = attach(&user, 1, LogKind::Ref);
        assert!(matches!(sink.post(wide(1)), PostOutcome::Appended { .. }));
        assert!(matches!(sink.post(wide(2)), PostOutcome::Appended { .. }));
        user.flow_ctrl_on();
        assert_eq!(sink.post(wide(3)), PostOutcome::Replaced);
        user.flow_ctrl_off();
        assert_eq!(wide_val(&reader.try_recv().unwrap()), 1);
        assert_eq!(wide_val(&reader.try_recv().unwrap()), 3);
    }

    /// Churn without a drain: every cancelled monitor keeps its slot and
    /// quota while its entries are queued (`dbEvent.c:623`, `:999-1002`), so
    /// attaches move on to chained queues instead of reusing a slot whose
    /// entries are still in the ring, and no ring ever fills. Returning the
    /// quota at cancel overfills the first ring.
    #[test]
    fn a_cancelled_monitor_holds_its_quota_until_its_entries_drain() {
        let user = EventUser::new();
        let first = attach(&user, 0, LogKind::Val).1.queue();
        for sid in 1..4 * event_que_size() as u32 {
            let (sink, reader) = attach(&user, sid, LogKind::Val);
            sink.post(ev(sid as i32));
            sink.post(ev(sid as i32));
            drop(reader);
            assert_eq!(sink.post(ev(0)), PostOutcome::Closed);
        }
        assert!(
            first.quota() > EVENT_ENTRIES,
            "dead monitors still hold theirs"
        );
        assert!(
            circuit_now(&user).is_pending(),
            "no dead entry is delivered"
        );
        assert_eq!(
            first.quota(),
            0,
            "every reservation came back with its entries"
        );
        let (sink, reader) = attach(&user, 7, LogKind::Val);
        assert!(
            std::ptr::eq(&*reader.queue(), &*first),
            "a freed slot is reused"
        );
        sink.post(ev(70));
        assert_eq!(circuit_event(&user), (7, 70), "and sees only its own entry");
        assert!(circuit_now(&user).is_pending());
    }

    /// C `db_cancel_event` waits out a callback in progress
    /// (`dbEvent.c:601-640`). The port does not: an entry the consumer took
    /// before cancel returns is the consumer's and can still be delivered
    /// after; an entry still queued at cancel never is.
    #[test]
    fn an_entry_taken_before_cancel_is_still_the_consumers() {
        let user = EventUser::new();
        let (sink, reader) = attach(&user, 1, LogKind::Val);
        sink.post(ev(1));
        sink.post(ev(2));
        let taken = circuit_now(&user);
        drop(reader);
        match taken {
            std::task::Poll::Ready(CircuitEvent::Event { sid: 1, event, .. }) => {
                assert_eq!(val(&event), 1)
            }
            _ => panic!("the first entry was taken"),
        }
        assert!(circuit_now(&user).is_pending(), "the queued one is dropped");
    }

    /// A monitor that never carries a wide value is untouched by the rule —
    /// `latest_only` stays clear and the C append/replace ring is unchanged.
    #[epics_macros_rs::epics_test]
    async fn narrow_only_monitor_keeps_the_ring_discipline() {
        let user = EventUser::new();
        let (sink, reader) = attach(&user, 1, LogKind::Val);
        for v in 1..=3 {
            assert!(matches!(sink.post(ev(v)), PostOutcome::Appended { .. }));
        }
        assert!(!reader.queue().latest_only(reader.id()));
        assert_eq!(reader.queue().ncollapse(reader.id()), 0);
        assert_eq!(reader.npend(), 3);
    }

    /// One poll of the circuit consumer with a waker nobody watches.
    fn circuit_now(user: &EventUser) -> std::task::Poll<CircuitEvent> {
        user.poll_next(&mut std::task::Context::from_waker(std::task::Waker::noop()))
    }

    fn circuit_now_with(
        user: &EventUser,
        waker: &std::task::Waker,
    ) -> std::task::Poll<CircuitEvent> {
        user.poll_next(&mut std::task::Context::from_waker(waker))
    }

    fn circuit_event(user: &EventUser) -> (u32, i32) {
        match circuit_now(user) {
            std::task::Poll::Ready(CircuitEvent::Event { sid, event, .. }) => (sid, val(&event)),
            std::task::Poll::Ready(CircuitEvent::Ended(id)) => panic!("{id:?} ended"),
            std::task::Poll::Ready(CircuitEvent::Reply { frame, .. }) => {
                panic!("reply {frame:?} came first")
            }
            std::task::Poll::Pending => panic!("nothing to take"),
        }
    }

    /// The frame of the reply the circuit consumer takes now.
    fn circuit_reply(user: &EventUser) -> Vec<u8> {
        match circuit_now(user) {
            std::task::Poll::Ready(CircuitEvent::Reply { frame, .. }) => frame,
            std::task::Poll::Ready(_) => panic!("an entry came before the reply"),
            std::task::Poll::Pending => panic!("no reply to take"),
        }
    }

    /// Boundary: nothing queued at the post. The reply is due at once.
    #[epics_macros_rs::epics_test]
    async fn a_reply_with_nothing_queued_is_due_at_once() {
        let user = EventUser::new();
        let (a, _ra) = attach(&user, 1, LogKind::Val);
        user.post_reply(vec![1], None);
        a.post(ev(10));
        assert_eq!(circuit_reply(&user), [1]);
        assert_eq!(circuit_event(&user), (1, 10));
        assert!(circuit_now(&user).is_pending());
    }

    /// An I/O's completion passes the entries queued before it, but no reply:
    /// one that waits for its entries holds the completion behind it too.
    #[epics_macros_rs::epics_test]
    async fn an_io_reply_passes_entries_but_no_reply() {
        let user = EventUser::new();
        let (a, _ra) = attach(&user, 1, LogKind::Val);
        a.post(ev(10));
        user.post_io_reply(vec![1], None);
        assert_eq!(circuit_reply(&user), [1]);
        user.post_reply(vec![2], None);
        user.post_io_reply(vec![3], None);
        assert_eq!(circuit_event(&user), (1, 10));
        assert_eq!(circuit_reply(&user), [2]);
        assert_eq!(circuit_reply(&user), [3]);
        assert!(circuit_now(&user).is_pending());
    }

    /// A reply is owed from its post until the consumer comes back for its
    /// next event, which is when it has staged the one it took.
    #[epics_macros_rs::epics_test]
    async fn a_reply_is_owed_until_the_consumer_comes_back() {
        let user = EventUser::new();
        assert!(!user.owes_reply());
        user.post_reply(vec![1], None);
        assert!(user.owes_reply());
        assert_eq!(circuit_reply(&user), [1]);
        assert!(user.owes_reply(), "taken, not staged");
        assert!(circuit_now(&user).is_pending());
        assert!(!user.owes_reply());
        user.post_reply(vec![2], None);
        user.close_replies();
        assert!(!user.owes_reply(), "a closed circuit owes nothing");
    }

    /// A turn is what is queued when it is asked for, entries and replies.
    #[test]
    fn a_turn_is_over_once_all_that_was_queued_is_taken() {
        let user = EventUser::new();
        let (a, _ra) = attach(&user, 1, LogKind::Val);
        assert!(user.turn_over(&user.turn()), "nothing was queued");
        a.post(ev(10));
        user.post_reply(vec![1], None);
        let turn = user.turn();
        a.post(ev(11));
        user.post_reply(vec![2], None);
        assert!(!user.turn_over(&turn));
        assert_eq!(circuit_event(&user), (1, 10));
        assert!(!user.turn_over(&turn), "its reply is queued");
        assert_eq!(circuit_reply(&user), [1]);
        assert!(user.turn_over(&turn), "what came later is of the next turn");
    }

    #[test]
    fn a_turn_does_not_wait_for_withheld_entries_and_owes_no_reply() {
        let user = EventUser::new();
        let (a, _ra) = attach(&user, 1, LogKind::Val);
        user.flow_ctrl_on();
        a.post(ev(10));
        let turn = user.turn();
        assert!(!user.owes_reply());
        assert!(circuit_now(&user).is_pending());
        assert!(user.turn_over(&turn));
        user.flow_ctrl_off();
        assert!(!user.turn_over(&turn));
        assert_eq!(circuit_event(&user), (1, 10));
        assert!(user.turn_over(&turn));
    }

    /// Boundary: entries queued at the post. The reply goes out after them
    /// and ahead of what was posted after it, and replies keep their order.
    #[epics_macros_rs::epics_test]
    async fn a_reply_follows_the_entries_queued_before_it() {
        let user = EventUser::new();
        let (a, _ra) = attach(&user, 1, LogKind::Val);
        let (b, _rb) = attach(&user, 2, LogKind::Val);
        a.post(ev(10));
        b.post(ev(20));
        user.post_reply(vec![1], None);
        user.post_reply(vec![2], None);
        a.post(ev(11));
        assert_eq!(circuit_event(&user), (1, 10));
        assert_eq!(circuit_event(&user), (2, 20));
        assert_eq!(circuit_reply(&user), [1]);
        assert_eq!(circuit_reply(&user), [2]);
        assert_eq!(circuit_event(&user), (1, 11));
        assert!(circuit_now(&user).is_pending());
    }

    /// An entry EVENTS_OFF withholds does not hold a reply back: C's extra
    /// labor runs while `event_read` is off (`dbEvent.c:1038-1053`).
    #[epics_macros_rs::epics_test]
    async fn a_reply_passes_entries_withheld_by_events_off() {
        let user = EventUser::new();
        let (a, _ra) = attach(&user, 1, LogKind::Val);
        user.flow_ctrl_on();
        a.post(ev(10));
        user.post_reply(vec![1], None);
        assert_eq!(circuit_reply(&user), [1]);
        assert!(circuit_now(&user).is_pending());
        user.flow_ctrl_off();
        assert_eq!(circuit_event(&user), (1, 10));
    }

    /// A reply waits for every queue of the chain that held entries at the
    /// post, not only the one being read.
    #[epics_macros_rs::epics_test]
    async fn a_reply_waits_for_every_queue_of_the_chain() {
        let user = EventUser::new();
        let (cap, held) = two_queues(&user);
        let (first, late) = (&held[0].0, &held[cap as usize].0);
        first.post(ev(1));
        late.post(ev(10));
        user.post_reply(vec![1], None);
        first.post(ev(2));
        assert_eq!(circuit_event(&user), (0, 1));
        assert_eq!(circuit_event(&user), (cap, 10));
        assert_eq!(circuit_reply(&user), [1]);
        assert_eq!(circuit_event(&user), (0, 2));
        assert!(circuit_now(&user).is_pending());
    }

    /// A post wakes a parked consumer, and the hold travels with its frame.
    #[epics_macros_rs::epics_test]
    async fn a_reply_wakes_the_consumer_and_carries_its_hold() {
        let user = EventUser::new();
        let (count, waker) = count_waker();
        assert!(circuit_now_with(&user, &waker).is_pending());
        let hold = Arc::new(());
        user.post_reply(vec![1], Some(Box::new(hold.clone())));
        assert_eq!(count.0.load(Ordering::SeqCst), 1);
        assert_eq!(Arc::strong_count(&hold), 2);
        let std::task::Poll::Ready(CircuitEvent::Reply { hold: Some(h), .. }) = circuit_now(&user)
        else {
            panic!("the reply with its hold");
        };
        assert_eq!(Arc::strong_count(&hold), 2, "the consumer owns it now");
        drop(h);
        assert_eq!(Arc::strong_count(&hold), 1);
    }

    /// Boundary: replies owed when the consumer goes, and replies posted
    /// after. Both drop with their holds, so no poster waits on a reply
    /// nobody will send.
    #[epics_macros_rs::epics_test]
    async fn closing_drops_owed_and_later_replies_with_their_holds() {
        let user = EventUser::new();
        let (a, _ra) = attach(&user, 1, LogKind::Val);
        a.post(ev(10));
        let hold = Arc::new(());
        user.post_reply(vec![1], Some(Box::new(hold.clone())));
        user.close_replies();
        assert_eq!(Arc::strong_count(&hold), 1, "an owed reply kept its hold");
        user.post_reply(vec![2], Some(Box::new(hold.clone())));
        assert_eq!(Arc::strong_count(&hold), 1, "a later reply kept its hold");
        assert_eq!(circuit_event(&user), (1, 10));
        assert!(circuit_now(&user).is_pending());
    }

    /// C `event_read` walks `evque[getix]` (`dbEvent.c:957-1006`): a circuit's
    /// monitors are delivered in the order their posts were queued, not one
    /// monitor's backlog after another's.
    #[epics_macros_rs::epics_test]
    async fn the_circuit_takes_monitors_in_post_order() {
        let user = EventUser::new();
        let (a, _ra) = attach(&user, 1, LogKind::Val);
        let (b, _rb) = attach(&user, 2, LogKind::Val);
        a.post(ev(10));
        b.post(ev(20));
        a.post(ev(11));
        b.post(ev(21));
        let got: Vec<_> = (0..4).map(|_| circuit_event(&user)).collect();
        assert_eq!(got, [(1, 10), (2, 20), (1, 11), (2, 21)]);
        assert!(circuit_now(&user).is_pending());
    }

    /// C replaces `*pLastLog` where it sits (`dbEvent.c:812-827`): the
    /// replacing value goes out from the replaced entry's ring slot, ahead of
    /// another monitor's entry posted in between.
    #[epics_macros_rs::epics_test]
    async fn a_replaced_entry_keeps_its_ring_slot() {
        let user = EventUser::new();
        let (a, _ra) = attach(&user, 1, LogKind::Val);
        let (b, _rb) = attach(&user, 2, LogKind::Val);
        user.flow_ctrl_on();
        a.post(ev(10));
        b.post(ev(20));
        assert_eq!(a.post(ev(11)), PostOutcome::Replaced);
        user.flow_ctrl_off();
        assert_eq!(circuit_event(&user), (1, 11));
        assert_eq!(circuit_event(&user), (2, 20));
    }

    /// A per-monitor take on a shared queue removes that monitor's ring slot,
    /// so the circuit consumer still sees the rest in post order.
    #[epics_macros_rs::epics_test]
    async fn a_per_monitor_take_leaves_the_ring_order_of_the_rest() {
        let user = EventUser::new();
        let (a, _ra) = attach(&user, 1, LogKind::Val);
        let (b, mut rb) = attach(&user, 2, LogKind::Val);
        a.post(ev(10));
        b.post(ev(20));
        a.post(ev(11));
        assert_eq!(val(&rb.try_recv().unwrap()), 20);
        assert_eq!(circuit_event(&user), (1, 10));
        assert_eq!(circuit_event(&user), (1, 11));
        assert!(circuit_now(&user).is_pending());
    }

    /// What a lock displaces is released once the lock is let go, not
    /// leaked: an ended reader's context, whether its slot stays for an entry
    /// or is freed, and a parked waker the next park replaced.
    #[epics_macros_rs::epics_test]
    async fn a_displaced_context_or_waker_is_released() {
        let user = EventUser::new();
        let ctx: DeliveryContext = Arc::new(7u32);
        // Its slot stays for the drain of its last entry.
        let (a, ra) = attach_with(&user, 1, LogKind::Val, EventMask::VALUE, &ctx);
        a.post(ev(10));
        drop(ra);
        drop(a);
        assert_eq!(Arc::strong_count(&ctx), 1, "a kept slot kept its context");
        assert!(circuit_now(&user).is_pending());
        // Freed by its reader's drop with nothing queued.
        let (b, rb) = attach_with(&user, 2, LogKind::Val, EventMask::VALUE, &ctx);
        drop(rb);
        drop(b);
        assert_eq!(
            Arc::strong_count(&ctx),
            1,
            "a cancelled slot kept its context"
        );
        // A parked waker replaced by the next park.
        let (counter, waker) = count_waker();
        assert!(circuit_now_with(&user, &waker).is_pending());
        drop(waker);
        assert!(circuit_now(&user).is_pending());
        assert_eq!(Arc::strong_count(&counter), 1, "a displaced waker leaked");
    }

    /// A monitor whose producer went away is reported ended once, after the
    /// entries it had queued.
    #[epics_macros_rs::epics_test]
    async fn a_monitor_ends_once_after_its_backlog() {
        let user = EventUser::new();
        let (a, ra) = attach(&user, 1, LogKind::Val);
        a.post(ev(10));
        drop(a);
        assert_eq!(circuit_event(&user), (1, 10));
        assert!(matches!(
            circuit_now(&user),
            std::task::Poll::Ready(CircuitEvent::Ended(id)) if id == ra.id()
        ));
        assert!(circuit_now(&user).is_pending());
    }

    /// `unreported_ends` counts exactly the monitors `take_ended` would find,
    /// on every path a slot can leave by: reported, freed by its reader's
    /// drop with nothing queued, or freed by the drain of its last entry.
    #[epics_macros_rs::epics_test]
    async fn unreported_ends_counts_every_ended_slot_once() {
        fn check(que: &EvQue) -> usize {
            let q = que.lock();
            let scanned = q
                .subs
                .iter()
                .flatten()
                .filter(|s| s.producer_gone() && !s.end_reported)
                .count();
            assert_eq!(q.unreported_ends, scanned);
            scanned
        }
        let user = EventUser::new();
        // Reported after its backlog.
        let (a, ra) = attach(&user, 1, LogKind::Val);
        let que = ra.queue();
        a.post(ev(10));
        drop(a);
        assert_eq!(check(&que), 1);
        assert_eq!(circuit_event(&user), (1, 10));
        assert!(matches!(
            circuit_now(&user),
            std::task::Poll::Ready(CircuitEvent::Ended(_))
        ));
        assert_eq!(check(&que), 0);
        drop(ra);
        // Freed by the reader's drop with nothing queued.
        let (b, rb) = attach(&user, 2, LogKind::Val);
        drop(b);
        assert_eq!(check(&que), 1);
        drop(rb);
        assert_eq!(check(&que), 0);
        // Freed by the drain of its last entry, never reported.
        let (c, rc) = attach(&user, 3, LogKind::Val);
        c.post(ev(30));
        drop(c);
        drop(rc);
        assert_eq!(check(&que), 1);
        assert!(circuit_now(&user).is_pending());
        assert_eq!(check(&que), 0);
        // Reader first, entry queued: the producer's close still counts.
        let (d, rd) = attach(&user, 4, LogKind::Val);
        d.post(ev(40));
        drop(rd);
        drop(d);
        assert_eq!(check(&que), 1);
        assert!(circuit_now(&user).is_pending());
        assert_eq!(check(&que), 0);
        assert_eq!(que.quota(), 0);
    }

    /// [`QueInner::advance`] leaves the retired entry in its slot for the
    /// caller: every path out of the head — delivered to the circuit, dropped
    /// for a cancelled reader, taken by a monitor's own reader — empties that
    /// slot, so the ring holds exactly `used` entries.
    #[epics_macros_rs::epics_test]
    async fn every_retired_head_slot_is_emptied() {
        fn occupied(que: &EvQue) -> (usize, usize) {
            let q = que.lock();
            (q.ring.iter().filter(|e| e.is_some()).count(), q.used)
        }
        let user = EventUser::new();
        let (a, ra) = attach(&user, 1, LogKind::Val);
        let (b, rb) = attach(&user, 2, LogKind::Val);
        let (c, mut rc) = attach(&user, 3, LogKind::Val);
        let que = ra.queue();
        b.post(ev(20));
        a.post(ev(10));
        c.post(ev(30));
        a.post(ev(11));
        drop(rb);
        // A cancelled head entry dropped on the way to a monitor's own take.
        assert_eq!(val(&rc.try_recv().unwrap()), 30);
        assert_eq!(occupied(&que), (2, 2));
        assert_eq!(circuit_event(&user), (1, 10));
        assert_eq!(occupied(&que), (1, 1));
        b.post(ev(21));
        let (d, rd) = attach(&user, 4, LogKind::Val);
        d.post(ev(40));
        drop(rd);
        // A cancelled entry behind a live one, dropped on the circuit's drain.
        assert_eq!(circuit_event(&user), (1, 11));
        assert!(circuit_now(&user).is_pending());
        assert_eq!(occupied(&que), (0, 0));
        drop((a, c, d, ra, rc));
    }

    /// [`EventUser::poll_next_into`] is the one circuit read: it fills the
    /// consumer's slot on `Ready`, leaves it empty on `Pending`, and delivers
    /// what [`EventUser::poll_next`] would — ring order across monitors, then
    /// an end of stream.
    #[epics_macros_rs::epics_test]
    async fn poll_next_into_fills_the_slot_in_ring_order() {
        let user = EventUser::new();
        let (a, ra) = attach(&user, 1, LogKind::Val);
        let (b, _rb) = attach(&user, 2, LogKind::Val);
        a.post(ev(10));
        b.post(ev(20));
        a.post(ev(11));
        drop(a);
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        let mut slot = None;
        let mut taken = Vec::new();
        while user.poll_next_into(&mut cx, &mut slot).is_ready() {
            match slot.take().expect("Ready fills the slot") {
                CircuitEvent::Event { sid, event, .. } => taken.push((sid, val(&event))),
                CircuitEvent::Ended(id) => {
                    assert_eq!(id, ra.id());
                    taken.push((0, 0));
                }
                CircuitEvent::Reply { .. } => panic!("no reply was posted"),
            }
        }
        assert!(slot.is_none(), "Pending leaves the slot empty");
        assert_eq!(taken, [(1, 10), (2, 20), (1, 11), (0, 0)]);
    }

    /// Records how its last reference went: 1 with the queue lock free, 2
    /// under it.
    struct DroppedUnder(Pin<Arc<EvQue>>, Arc<std::sync::atomic::AtomicU8>);

    impl Drop for DroppedUnder {
        fn drop(&mut self) {
            let held = self.0.inner.try_lock().is_none();
            self.1.store(if held { 2 } else { 1 }, Ordering::SeqCst);
        }
    }

    /// A slot the consumer has not emptied is handed back as it was: its
    /// event is neither overwritten nor dropped under the lock, and the
    /// queued entry waits for the next poll.
    #[epics_macros_rs::epics_test]
    async fn poll_next_into_hands_a_full_slot_back_untouched() {
        let user = EventUser::new();
        let (a, ra) = attach(&user, 1, LogKind::Val);
        a.post(ev(10));
        let dropped = Arc::new(std::sync::atomic::AtomicU8::new(0));
        let mut slot = Some(CircuitEvent::Event {
            id: ra.id(),
            sid: 99,
            context: Arc::new(DroppedUnder(ra.queue(), dropped.clone())),
            event: ev(1),
            remaining: false,
        });
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        assert!(user.poll_next_into(&mut cx, &mut slot).is_ready());
        assert_eq!(
            dropped.load(Ordering::SeqCst),
            0,
            "the slot's event was dropped"
        );
        assert!(matches!(slot, Some(CircuitEvent::Event { sid: 99, .. })));
        drop(slot.take());
        assert_eq!(dropped.load(Ordering::SeqCst), 1);
        assert!(user.poll_next_into(&mut cx, &mut slot).is_ready());
        assert!(
            matches!(&slot, Some(CircuitEvent::Event { sid: 1, event, .. }) if val(event) == 10)
        );
    }

    /// Boundary: the entry a monitor's attach queued first (C
    /// `db_post_single_event` before `db_event_enable`) is deliverable at
    /// once, in post order with every other monitor's.
    #[epics_macros_rs::epics_test]
    async fn a_just_attached_monitor_is_deliverable_at_once() {
        let user = EventUser::new();
        let (a, _ra) = attach(&user, 1, LogKind::Val);
        a.post(ev(10));
        let (b, _rb) = attach(&user, 2, LogKind::Val);
        b.post(ev(20));
        a.post(ev(11));
        assert_eq!(circuit_event(&user), (1, 10));
        assert_eq!(circuit_event(&user), (2, 20));
        assert_eq!(circuit_event(&user), (1, 11));
    }

    /// Boundary: a client sub_id re-added while its cancelled reader has not
    /// dropped yet (the blocking driver hands the cancel to its event thread).
    /// Each attach owns its slot, so the new monitor posts, the circuit takes
    /// both in post order, and the late drop releases only the old reservation.
    #[epics_macros_rs::epics_test]
    async fn a_sub_id_re_added_before_the_old_reader_drops_keeps_both_slots() {
        let user = EventUser::new();
        let (old, old_r) = attach_with(
            &user,
            9,
            LogKind::Val,
            EventMask::VALUE,
            &(Arc::new("old") as DeliveryContext),
        );
        old.post(ev(1));
        drop(old);
        let que = old_r.queue();
        let (new, new_r) = attach_with(
            &user,
            9,
            LogKind::Val,
            EventMask::VALUE,
            &(Arc::new("new") as DeliveryContext),
        );
        assert_ne!(new.post(ev(2)), PostOutcome::Closed);
        assert_eq!(que.quota(), 2 * EVENT_ENTRIES);
        assert_eq!(circuit_event(&user), (9, 1));
        assert_eq!(circuit_event(&user), (9, 2));
        assert!(matches!(
            circuit_now(&user),
            std::task::Poll::Ready(CircuitEvent::Ended(id)) if id == old_r.id()
        ));
        drop(old_r);
        assert_eq!(que.quota(), EVENT_ENTRIES);
        assert_ne!(new.post(ev(3)), PostOutcome::Closed);
        assert_eq!(circuit_event(&user), (9, 3));
        drop(new_r);
    }

    /// A monitor id reused after its reader dropped carries the new
    /// monitor's context, never the cancelled one's, and none of the
    /// cancelled monitor's entries.
    #[epics_macros_rs::epics_test]
    async fn a_reused_monitor_id_delivers_with_its_own_context() {
        let user = EventUser::new();
        let (old, old_r) = attach_with(
            &user,
            5,
            LogKind::Val,
            EventMask::VALUE,
            &(Arc::new("old") as DeliveryContext),
        );
        old.post(ev(1));
        drop(old_r);
        let (new, _new_r) = attach_with(
            &user,
            5,
            LogKind::Val,
            EventMask::VALUE,
            &(Arc::new("new") as DeliveryContext),
        );
        new.post(ev(2));
        match circuit_now(&user) {
            std::task::Poll::Ready(CircuitEvent::Event {
                sid: 5,
                context,
                event,
                ..
            }) => {
                assert_eq!(context.downcast_ref::<&str>(), Some(&"new"));
                assert_eq!(val(&event), 2);
            }
            _ => panic!("expected monitor 5's entry"),
        }
        assert!(circuit_now(&user).is_pending());
    }

    /// A consumer parked before the quota chained a second queue is not woken
    /// by the chaining (`db_add_event` `dbEvent.c:426-503`) but by the first
    /// post on the new queue.
    #[epics_macros_rs::epics_test]
    async fn a_chained_queue_reaches_a_parked_consumer() {
        let user = EventUser::new();
        let (count, waker) = count_waker();
        assert!(
            user.poll_next(&mut std::task::Context::from_waker(&waker))
                .is_pending()
        );
        let cap = event_que_size() / EVENT_ENTRIES - 1;
        let held: Vec<_> = (0..cap as u32)
            .map(|sid| attach(&user, sid, LogKind::Val))
            .collect();
        let woken = count.0.load(Ordering::SeqCst);
        let (late, _late_r) = attach(&user, cap as u32, LogKind::Val);
        assert_eq!(
            count.0.load(Ordering::SeqCst),
            woken,
            "chaining a queue does not wake the parked consumer"
        );
        late.post(ev(99));
        assert_eq!(
            count.0.load(Ordering::SeqCst),
            woken + 1,
            "the first post on the chained queue wakes it"
        );
        held[0].0.post(ev(1));
        assert_eq!(circuit_event(&user), (cap as u32, 99));
        assert_eq!(circuit_event(&user), (0, 1));
    }

    /// Monitors `0..=cap` attached: `0..cap` fill `firstque`,
    /// `cap` is chained onto `nextque`.
    fn two_queues(user: &EventUser) -> (u32, Vec<(EventSink, EventReader)>) {
        let cap = (event_que_size() / EVENT_ENTRIES - 1) as u32;
        let held: Vec<_> = (0..=cap)
            .map(|sid| attach(user, sid, LogKind::Val))
            .collect();
        assert!(!std::ptr::eq(
            &*held[0].1.queue(),
            &*held[cap as usize].1.queue()
        ));
        (cap, held)
    }

    /// Monitors `0..=2 * cap` attached, `0`, `cap` and `2 * cap` the first of
    /// three queues.
    fn three_queues(user: &EventUser) -> (usize, Vec<(EventSink, EventReader)>) {
        let cap = event_que_size() / EVENT_ENTRIES - 1;
        let held = (0..=2 * cap)
            .map(|sid| attach(user, sid as u32, LogKind::Val))
            .collect();
        (cap, held)
    }

    /// What leaves is the oldest of all queues, wherever a queue ends: with
    /// every monitor posted to twice, in an order that has nothing to do with
    /// the order they were attached in.
    #[test]
    fn the_queues_of_a_user_are_read_in_the_order_of_the_posts() {
        for monitors in [1, 35, 36, 70, 71, 300] {
            let user = EventUser::new();
            let held: Vec<_> = (0..monitors)
                .map(|sid| attach(&user, sid, LogKind::Val))
                .collect();
            let stride = 101;
            let posts: Vec<_> = (1..=2 * monitors)
                .map(|k| (k * stride % monitors, k as i32))
                .collect();
            for &(sid, v) in &posts {
                let outcome = held[sid as usize].0.post(ev(v));
                assert!(matches!(outcome, PostOutcome::Appended { .. }));
            }
            let taken: Vec<_> = posts.iter().map(|_| circuit_event(&user)).collect();
            assert_eq!(taken, posts, "{monitors} monitors");
            assert!(circuit_now(&user).is_pending());
        }
    }

    /// A post made while the pass runs waits for what is older, in the queue
    /// that is read as in the others.
    #[epics_macros_rs::epics_test]
    async fn a_post_during_a_pass_waits_for_what_is_older() {
        let user = EventUser::new();
        let (cap, held) = two_queues(&user);
        let (first, late) = (&held[0].0, &held[cap as usize].0);
        first.post(ev(1));
        late.post(ev(10));
        late.post(ev(11));
        assert_eq!(circuit_event(&user), (0, 1));
        first.post(ev(2));
        assert_eq!(circuit_event(&user), (cap, 10));
        assert_eq!(circuit_event(&user), (cap, 11));
        assert_eq!(circuit_event(&user), (0, 2));
        assert!(circuit_now(&user).is_pending());
    }

    /// The queue that is read has reached the oldest entry of the other one,
    /// again and again.
    #[test]
    fn a_queue_at_its_limit_yields_to_the_older_entry() {
        let user = EventUser::new();
        let (cap, held) = two_queues(&user);
        let posts = [(0, 1), (0, 2), (cap, 3), (0, 4), (cap, 5), (cap, 6), (0, 7)];
        for &(sid, v) in &posts {
            held[sid as usize].0.post(ev(v));
        }
        assert_eq!(posts.map(|_| circuit_event(&user)), posts);
        assert!(circuit_now(&user).is_pending());
    }

    /// The limit came from an entry that has left with its monitor: the queue
    /// that is read goes on, whether the other one has a younger entry or none.
    #[test]
    fn a_queue_at_its_limit_goes_on_where_nothing_is_older() {
        for younger in [true, false] {
            let user = EventUser::new();
            let (cap, mut held) = two_queues(&user);
            held.push(attach(&user, cap + 1, LogKind::Val));
            held[0].0.post(ev(1));
            held[cap as usize].0.post(ev(2));
            held[0].0.post(ev(3));
            if younger {
                held[cap as usize + 1].0.post(ev(4));
            }
            held[0].0.post(ev(5));
            assert_eq!(circuit_event(&user), (0, 1));
            drop(held.remove(cap as usize));
            assert_eq!(circuit_event(&user), (0, 3));
            if younger {
                assert_eq!(circuit_event(&user), (cap + 1, 4));
            }
            assert_eq!(circuit_event(&user), (0, 5));
            assert!(circuit_now(&user).is_pending());
        }
    }

    /// The queue that is read is empty after its last entry: what is posted to
    /// it before the next look, or after it was left, waits its turn.
    #[test]
    fn a_queue_emptied_just_now_takes_its_turn_anew() {
        let user = EventUser::new();
        let (cap, held) = two_queues(&user);
        let (first, late) = (&held[0].0, &held[cap as usize].0);
        first.post(ev(1));
        late.post(ev(2));
        late.post(ev(3));
        assert_eq!(circuit_event(&user), (0, 1));
        first.post(ev(4));
        assert_eq!(circuit_event(&user), (cap, 2));
        assert_eq!(circuit_event(&user), (cap, 3));
        late.post(ev(5));
        assert_eq!(circuit_event(&user), (0, 4));
        assert_eq!(circuit_event(&user), (cap, 5));
        first.post(ev(6));
        assert_eq!(circuit_event(&user), (0, 6));
        assert!(circuit_now(&user).is_pending());
        late.post(ev(7));
        first.post(ev(8));
        assert_eq!(circuit_event(&user), (cap, 7));
        assert_eq!(circuit_event(&user), (0, 8));
        assert!(circuit_now(&user).is_pending());
    }

    /// A monitor closed with its events still queued, and one opened in its
    /// slot: what the others were posted keeps its order.
    #[epics_macros_rs::epics_test]
    async fn a_monitor_closed_and_opened_again_moves_no_other_event() {
        let user = EventUser::new();
        let (cap, mut held) = two_queues(&user);
        held[cap as usize].0.post(ev(1));
        held[2].0.post(ev(2));
        held[3].0.post(ev(3));
        held[cap as usize].0.post(ev(4));
        assert_eq!(circuit_event(&user), (cap, 1));
        let slot = held[2].1.id().slot();
        drop(held.remove(2));
        held.push(attach(&user, 2 * cap, LogKind::Val));
        held[cap as usize].0.post(ev(5));
        held[2].0.post(ev(6));
        assert_eq!(circuit_event(&user), (3, 3));
        assert_eq!(circuit_event(&user), (cap, 4));
        assert_eq!(circuit_event(&user), (2 * cap, 5));
        assert_eq!(circuit_event(&user), (3, 6));
        assert!(circuit_now(&user).is_pending());
        held.push(attach(&user, 2 * cap + 1, LogKind::Val));
        assert_eq!(held.last().expect("attached").1.id().slot(), slot);
    }

    /// A pass reads only the queues something was posted to: an idle queue's
    /// lock, held elsewhere, does not stall the consumer.
    #[test]
    fn a_pass_leaves_a_queue_with_nothing_queued_alone() {
        let user = Arc::new(EventUser::new());
        let (cap, held) = two_queues(&user);
        let idle = held[cap as usize].1.queue();
        let idle_lock = idle.lock();
        held[0].0.post(ev(1));
        let (done, finished) = std::sync::mpsc::channel();
        let consumer = std::thread::spawn({
            let user = user.clone();
            move || {
                let taken = circuit_event(&user);
                let parked = circuit_now(&user).is_pending();
                done.send((taken, parked)).expect("the test waits");
            }
        });
        let read = finished.recv_timeout(fact_budget::FACT_BUDGET);
        drop(idle_lock);
        consumer.join().expect("consumer");
        assert_eq!(read, Ok(((0, 1), true)));
    }

    /// A queue refilled as fast as it is read holds back neither what waits in
    /// the next one nor the reply behind both.
    #[test]
    fn a_queue_that_never_empties_does_not_keep_the_pass() {
        let user = EventUser::new();
        let (cap, held) = two_queues(&user);
        let (first, late) = (&held[0].0, &held[cap as usize].0);
        let mut posted = 0..;
        let mut refill = || first.post(ev(posted.next().expect("endless")));
        refill();
        late.post(ev(10));
        late.post(ev(11));
        user.post_reply(vec![1], None);
        assert_eq!(circuit_event(&user), (0, 0));
        refill();
        assert_eq!(circuit_event(&user), (cap, 10));
        assert_eq!(circuit_event(&user), (cap, 11));
        assert_eq!(circuit_reply(&user), [1]);
        late.post(ev(12));
        for v in 1..100 {
            refill();
            assert_eq!(circuit_event(&user), (0, v));
            if v == 1 {
                assert_eq!(circuit_event(&user), (cap, 12));
            }
        }
    }

    /// 400 monitors posted to four times as fast as their events are taken, so
    /// every queue is full. What is not an entry has its turn behind the entries
    /// queued before it, never behind those that come after: a reply, a turn, the
    /// end of a monitor, what EVENTS_OFF withheld.
    #[test]
    fn what_is_no_entry_has_its_turn_behind_the_full_queues() {
        let user = EventUser::new();
        let mut held: Vec<_> = (0..400)
            .map(|sid| attach(&user, sid, LogKind::Val))
            .collect();
        let (ending, _reader) = attach(&user, 400, LogKind::Val);
        let mut posted = 0..;
        let mut post = |times: usize| {
            for v in posted.by_ref().take(times) {
                held[v as usize * 7 % 400].0.post(ev(v));
            }
        };
        let queued = || {
            let chain = user.ques.lock();
            chain.ques.iter().map(|que| que.lock().used).sum::<usize>()
        };
        post(20_000);
        let full = queued();
        assert!(full > 1000, "{full}");
        let mut until = |what: &str, bound: usize, done: &mut dyn FnMut(CircuitEvent) -> bool| {
            for _ in 0..=bound {
                post(4);
                let std::task::Poll::Ready(event) = circuit_now(&user) else {
                    panic!("the queues are full");
                };
                if done(event) {
                    return;
                }
            }
            panic!("{what}: not after {bound} events");
        };

        user.post_reply(vec![1], None);
        until("reply", full, &mut |event| {
            matches!(event, CircuitEvent::Reply { .. })
        });
        let turn = user.turn();
        until("turn", queued(), &mut |_| user.turn_over(&turn));
        drop(ending);
        until("end", 2 * queued(), &mut |event| {
            matches!(event, CircuitEvent::Ended(_))
        });
        user.flow_ctrl_on();
        user.post_reply(vec![2], None);
        until("reply under EVENTS_OFF", queued(), &mut |event| {
            matches!(event, CircuitEvent::Reply { .. })
        });
        let mut rest = 0;
        while circuit_now(&user).is_ready() {
            rest += 1;
        }
        assert!(rest <= full, "{rest}");
        let withheld = queued();
        assert!(withheld > 0);
        user.flow_ctrl_off();
        let last = user.turn();
        until("what was withheld", withheld, &mut |_| {
            user.turn_over(&last)
        });
        held.clear();
        user.post_reply(vec![3], None);
        assert_eq!(circuit_reply(&user), [3]);
        assert!(circuit_now(&user).is_pending());
    }

    /// An entry that takes a later post goes out in the turn of its first: a
    /// reference read at delivery, a properties event, a value under EVENTS_OFF.
    #[test]
    fn an_entry_that_takes_a_later_post_keeps_its_turn() {
        let user = EventUser::new();
        let (cap, held) = two_queues(&user);
        let (first, late) = (&held[0].0, &held[cap as usize].0);
        let (reference, _reader) = attach(&user, cap + 1, LogKind::Ref);
        first.post(ev(1));
        reference.post(wide_ref());
        first.post(ev(2));
        assert_eq!(reference.post(wide_ref()), PostOutcome::Collapsed);
        late.post(ev(10));
        first.post(ev(3));
        user.flow_ctrl_on();
        assert_eq!(late.post(ev(11)), PostOutcome::Replaced);
        user.flow_ctrl_off();
        assert_eq!(circuit_event(&user), (0, 1));
        assert!(matches!(
            circuit_now(&user),
            std::task::Poll::Ready(CircuitEvent::Event { sid, .. }) if sid == cap + 1
        ));
        assert_eq!(circuit_event(&user), (0, 2));
        assert_eq!(circuit_event(&user), (cap, 11));
        assert_eq!(circuit_event(&user), (0, 3));
        assert!(circuit_now(&user).is_pending());
    }

    /// The post that finds one of two queues nearly full replaces, in the turn
    /// of the entry it replaces, and the other queue's events keep their order
    /// around it. Behind `firstque` as in it.
    #[test]
    fn a_nearly_full_queue_keeps_its_order_with_the_other() {
        for full in [0, 1] {
            let user = EventUser::new();
            let (cap, held) = two_queues(&user);
            let mut ends = [&held[0], &held[cap as usize]];
            ends.rotate_left(full);
            let [(busy, reader), (other, _)] = ends;
            let mut values = 0..;
            let mut post = |sink: &EventSink| {
                let v = values.next().expect("a value");
                (sink.post(ev(v)), v)
            };
            let mut posts = std::collections::VecDeque::new();
            let [busy_sid, other_sid] = if full == 0 { [0, cap] } else { [cap, 0] };
            let que = reader.queue();
            for turn in 0.. {
                if que.report(reader.id()).ring_space == events_per_que() {
                    break;
                }
                let ends = [(busy, busy_sid), (other, other_sid)];
                for (sink, sid) in ends.into_iter().take(1 + turn % 2) {
                    let (outcome, v) = post(sink);
                    assert!(matches!(outcome, PostOutcome::Appended { .. }));
                    posts.push_back((sid, v));
                }
                if other.que.report(other.id).npend > 3 {
                    assert_eq!(Some(circuit_event(&user)), posts.pop_front());
                }
            }
            let (outcome, v) = post(busy);
            assert_eq!(outcome, PostOutcome::Replaced);
            let last = posts.iter_mut().rfind(|post| post.0 == busy_sid);
            last.expect("queued").1 = v;
            for want in posts {
                assert_eq!(circuit_event(&user), want);
            }
            assert!(circuit_now(&user).is_pending());
        }
    }

    /// Post to the monitors `held` in turn until their queue has no room for a
    /// second entry of one.
    fn overrun(held: &[(EventSink, EventReader)]) {
        while !held
            .iter()
            .any(|(sink, _)| sink.post(ev(0)) == PostOutcome::Replaced)
        {}
    }

    /// Which of the posts of `values` to `sink` had an entry of its own.
    fn appended(sink: &EventSink, values: std::ops::RangeInclusive<i32>) -> Vec<i32> {
        values
            .filter(|&v| matches!(sink.post(ev(v)), PostOutcome::Appended { .. }))
            .collect()
    }

    /// Everything the circuit consumer has to take of monitor `sid`.
    fn rest_of(user: &EventUser, sid: u32) -> Vec<i32> {
        std::iter::from_fn(|| match circuit_now(user) {
            std::task::Poll::Ready(CircuitEvent::Event { sid, event, .. }) => {
                Some((sid, val(&event)))
            }
            std::task::Poll::Ready(_) => panic!("no entry"),
            std::task::Poll::Pending => None,
        })
        .filter(|taken| taken.0 == sid)
        .map(|taken| taken.1)
        .collect()
    }

    /// Monitors posted to in one order, four times as fast as they are read:
    /// each is delivered as often as the others, but for what one of them has
    /// queued, whichever queue it is on, how many share that queue and whoever
    /// filled it.
    #[test]
    fn the_monitors_of_a_user_that_is_behind_have_equal_shares() {
        const BACKLOG: usize = 100;
        let room = event_que_size() - events_per_que();
        let scenes = [8, 35, 36, 50, 70, 80].map(|monitors| (monitors, EventMask::VALUE));
        let properties = [8, 35, 50].map(|monitors| (monitors, EventMask::PROPERTY));
        for (monitors, mask) in scenes.into_iter().chain(properties) {
            for filled_by in [None, Some(0), Some(monitors as usize - 1)] {
                let user = EventUser::new();
                let held: Vec<_> = (0..monitors)
                    .map(|sid| attach_with(&user, sid, LogKind::Val, mask, no_context()))
                    .collect();
                if let Some(one) = filled_by {
                    overrun(&held[one..=one]);
                }
                let mut taken = vec![0; held.len()];
                for round in 0..BACKLOG + 300 {
                    for (at, (sink, _)) in held.iter().enumerate() {
                        sink.post(ev(1));
                        sink.post(ev(2));
                        if at % 2 == 0 {
                            let sid = circuit_event(&user).0 as usize;
                            taken[sid] += usize::from(round >= BACKLOG);
                        }
                    }
                }
                let (least, most) = (taken.iter().min(), taken.iter().max());
                assert!(
                    most.unwrap() - least.unwrap() <= room / held.len().min(35),
                    "{monitors} monitors of {mask:?}, filled by {filled_by:?}: {taken:?}"
                );
            }
        }
    }

    /// Beside monitors posted to faster than they are read, one that is posted
    /// to twice now and then: both values arrive, on their queue as on another.
    #[test]
    fn a_quiet_monitor_beside_a_flood_loses_no_value() {
        let user = EventUser::new();
        let (cap, held) = two_queues(&user);
        let (flooded, quiet) = held.split_at(cap as usize - 1);
        let mut taken = [vec![], vec![]];
        let mut take = || {
            let (sid, v) = circuit_event(&user);
            if sid > cap - 2 {
                taken[(sid + 1 - cap) as usize].push(v);
            }
        };
        let mut pulses = (0..20).step_by(2);
        for round in 0..400 {
            for (at, (sink, _)) in flooded.iter().enumerate() {
                sink.post(ev(-1));
                sink.post(ev(-2));
                if at % 2 == 0 {
                    take();
                }
            }
            if round >= 100
                && round % 20 == 0
                && let Some(v) = pulses.next()
            {
                for (sink, _) in quiet {
                    sink.post(ev(v));
                    sink.post(ev(v + 1));
                }
            }
        }
        let all: Vec<i32> = (0..20).collect();
        assert_eq!(taken, [all.clone(), all]);
    }

    /// The first pulse of all of them at once may find no room for its second
    /// value. That lowers the limit: both values of every later one arrive.
    #[test]
    fn every_quiet_monitor_of_a_queue_keeps_its_pulses() {
        let cap = event_que_size() / EVENT_ENTRIES - 1;
        for flooding in [1, 10, 20] {
            let user = EventUser::new();
            let held: Vec<_> = (0..cap)
                .map(|sid| attach(&user, sid as u32, LogKind::Val))
                .collect();
            let mut taken = vec![vec![]; cap];
            for round in 0..2000 {
                for (sink, _) in &held[..flooding] {
                    sink.post(ev(-1));
                    sink.post(ev(-2));
                    let (sid, v) = circuit_event(&user);
                    taken[sid as usize].push(v);
                }
                if round % 200 == 100 {
                    for (sink, _) in &held[flooding..] {
                        sink.post(ev(round));
                        sink.post(ev(round + 1));
                    }
                }
            }
            let all: Vec<i32> = (300..2000)
                .step_by(200)
                .flat_map(|round| [round, round + 1])
                .collect();
            for (sid, taken) in taken.iter().enumerate().skip(flooding) {
                let later = taken.iter().position(|&v| v >= 300).expect("a pulse");
                assert_eq!(taken[later..], all, "{flooding} flooding, monitor {sid}");
            }
        }
    }

    /// The first `short` monitors have a queue of their own, with fewer places
    /// than the next.
    #[test]
    fn the_monitors_of_queues_of_two_lengths_have_equal_shares() {
        for (short, long) in [(1, 35), (7, 1), (7, 7), (7, 35)] {
            let user = EventUser::new();
            user.ques.lock().ques[0] = EvQue::new(user.flow.clone(), 0, short + 1);
            let held: Vec<_> = (0..short + long)
                .map(|sid| attach(&user, sid as u32, LogKind::Val))
                .collect();
            assert!(held[short].1.queue().at == 1 && held[short - 1].1.queue().at == 0);
            let mut taken = vec![0_usize; held.len()];
            for round in 0..400 {
                for (at, (sink, _)) in held.iter().enumerate() {
                    sink.post(ev(1));
                    sink.post(ev(2));
                    if at % 2 == 0 {
                        let (sid, _) = circuit_event(&user);
                        taken[sid as usize] += usize::from(round >= 200);
                    }
                }
            }
            let (least, most) = (taken.iter().min(), taken.iter().max());
            assert!(
                most.unwrap() - least.unwrap() < EVENT_ENTRIES,
                "{short} and {long}: {taken:?}"
            );
        }
    }

    /// As in C, where only the queue bounds it.
    #[test]
    fn a_monitor_alone_with_its_user_has_every_free_place() {
        let user = EventUser::new();
        let held = [attach(&user, 1, LogKind::Val)];
        overrun(&held);
        circuit_event(&user);
        assert_eq!(appended(&held[0].0, 1..=2), [1]);
    }

    /// A string, an array and the half of a PVA monitor that is of DBE_PROPERTY
    /// alone: no share is held back for one of them. A property update that waits
    /// is counted as any other.
    #[test]
    fn an_idle_monitor_that_needs_one_place_takes_none() {
        for (kind, mask) in [
            (LogKind::Ref, EventMask::VALUE),
            (LogKind::Ref, EventMask::PROPERTY),
            (LogKind::Val, EventMask::PROPERTY),
        ] {
            let user = EventUser::new();
            let (idle, _reader) = attach_with(&user, 2, kind, mask, no_context());
            let held = [attach(&user, 1, LogKind::Val)];
            overrun(&held);
            circuit_event(&user);
            assert_eq!(appended(&held[0].0, 1..=2), [1], "{kind:?} {mask:?}");
            if kind == LogKind::Val {
                idle.post(ev(0));
                for _ in 0..108 {
                    circuit_event(&user);
                }
                assert_eq!(appended(&held[0].0, 1..=60).len(), 54);
            }
        }
    }

    /// Both halves of a PVA monitor of an array wait, on a queue of their own and
    /// on that of a number.
    #[test]
    fn the_halves_of_an_array_take_a_place_each() {
        for (places, number_at) in [(3, 1), (events_per_que(), 0)] {
            let user = EventUser::new();
            user.ques.lock().ques[0] = EvQue::new(user.flow.clone(), 0, places);
            let halves = [EventMask::VALUE, EventMask::PROPERTY]
                .map(|mask| attach_with(&user, 1, LogKind::Ref, mask, no_context()));
            let number = [attach(&user, 2, LogKind::Val)];
            assert_eq!(number[0].1.queue().at, number_at);
            overrun(&number);
            for (half, _) in &halves {
                half.post(wide_ref());
            }
            for _ in 0..108 {
                assert_eq!(circuit_event(&user).0, 2);
            }
            let left = [106, 108][number_at];
            assert_eq!(appended(&number[0].0, 1..=109).len(), left);
        }
    }

    /// Those that wait share all the places: none is held back for the others.
    #[test]
    fn monitors_of_properties_alone_have_equal_parts_of_a_queue() {
        for (flooding, limit) in [(1, 108), (2, 54), (8, 13), (35, 3)] {
            let user = EventUser::new();
            let held: Vec<_> = (0..35)
                .map(|sid| attach_with(&user, sid, LogKind::Val, EventMask::PROPERTY, no_context()))
                .collect();
            let (other, reader) = attach(&user, 35, LogKind::Val);
            assert_eq!(reader.queue().at, 1);
            overrun(&held[..flooding]);
            assert_eq!(appended(&other, 1..=109).len(), limit, "{flooding} flood");
        }
    }

    /// The monitors of the first queue that filled it have the places of it by
    /// equal parts, one part free: so has every monitor of the user, until all
    /// entries are taken. The next to fill it are counted anew.
    #[test]
    fn a_full_queue_limits_every_monitor_of_the_user_until_all_is_taken() {
        let user = EventUser::new();
        let (cap, held) = two_queues(&user);
        let (first, other) = (&held[..cap as usize], &held[cap as usize].0);
        assert_eq!(appended(other, 1..=10).len(), 10);
        overrun(first);
        assert_eq!(rest_of(&user, cap).len(), 10);
        for (filled_by, limit) in [(35, 3), (1, 54), (35, 3), (8, 12), (2, 36), (34, 3)] {
            overrun(&first[..filled_by]);
            let kept = appended(other, 1..=109);
            assert_eq!(kept.len(), limit, "{filled_by} filled the first queue");
            let taken = rest_of(&user, cap);
            assert_eq!((taken.len(), taken.last()), (limit, Some(&109)));
        }
    }

    /// Not by its own posts, which find room, but by each first entry of another
    /// monitor of a queue. It does not rise while the user is behind.
    #[test]
    fn every_monitor_more_that_waits_lowers_the_limit_of_the_user() {
        let user = EventUser::new();
        let (cap, held) = two_queues(&user);
        let other = &held[cap as usize].0;
        overrun(&held[..1]);
        for (more, limit) in [(1, 36), (4, 21), (8, 12), (34, 3), (1, 3)] {
            for (sink, _) in &held[1..=more] {
                sink.post(ev(0));
            }
            assert_eq!(appended(other, 1..=109).len(), limit, "{more} more");
            while other.report().npend > 0 {
                circuit_event(&user);
            }
        }
    }

    /// Entries that waited before their user was behind, on a queue that had
    /// room: once it has none, they are counted.
    #[test]
    fn a_second_full_queue_lowers_the_limit_of_the_user() {
        let user = EventUser::new();
        let (cap, held) = three_queues(&user);
        for (sink, _) in &held[..9] {
            sink.post(ev(0));
        }
        overrun(&held[cap..=cap]);
        let other = &held[2 * cap].0;
        assert_eq!(appended(other, 1..=60).len(), 54);
        overrun(&held[..2]);
        while other.report().npend > 0 {
            circuit_event(&user);
        }
        assert_eq!(appended(other, 1..=60).len(), 10);
    }

    /// Entries of before leave a queue no room when the limit of the user is
    /// lower already than this queue asks for.
    #[test]
    fn a_full_queue_with_few_that_wait_raises_no_limit() {
        let user = EventUser::new();
        let (cap, held) = three_queues(&user);
        assert_eq!(appended(&held[0].0, 1..=100).len(), 100);
        overrun(&held[cap..2 * cap]);
        for (sink, _) in &held[1..=8] {
            sink.post(ev(0));
        }
        overrun(&held[1..2]);
        assert_eq!(appended(&held[2 * cap].0, 1..=60).len(), 3);
    }

    /// The limit goes with the mode: a post that has read the mode when a reader
    /// finds nothing to take does not bring it back.
    #[test]
    fn a_first_entry_puts_no_user_behind() {
        let user = EventUser::new();
        let held = [1, 2, 3].map(|sid| attach(&user, sid, LogKind::Val));
        held[0].0.post(ev(0));
        held[1].0.post(ev(0));
        user.flow.divide(&held[0].1.queue().lock());
        assert_eq!(appended(&held[2].0, 1..=40).len(), 40);
    }

    /// EVENTS_OFF replaces from the first entry of a monitor, whether its user
    /// is behind or not, and neither changes the other.
    #[test]
    fn events_off_keeps_one_entry_of_a_monitor_of_a_user_that_is_behind() {
        let user = EventUser::new();
        let (cap, held) = two_queues(&user);
        let other = &held[cap as usize].0;
        overrun(&held[..1]);
        user.flow_ctrl_on();
        assert_eq!(appended(&held[1].0, 1..=3), [1]);
        assert_eq!(appended(other, 1..=3), [1]);
        user.flow_ctrl_off();
        assert_eq!(appended(other, 4..=99).len(), 35);
        let taken = rest_of(&user, cap);
        assert_eq!((taken.len(), taken[0], taken.last()), (36, 3, Some(&99)));
    }

    /// The places of a cancelled monitor are taken until its entries have left:
    /// the one that comes in its stead has the other half of them, then all.
    #[test]
    fn a_monitor_that_follows_a_cancelled_one_has_what_that_one_leaves() {
        let user = EventUser::new();
        let (sink, reader) = attach(&user, 1, LogKind::Val);
        let held = [(sink, reader)];
        overrun(&held);
        drop(held);
        let (sink, _reader) = attach(&user, 2, LogKind::Val);
        assert_eq!(appended(&sink, 1..=2), [1]);
        assert_eq!(circuit_event(&user), (2, 2));
        assert_eq!(appended(&sink, 3..=110).len(), 54);
        assert_eq!(rest_of(&user, 2).len(), 54);
        assert_eq!(appended(&sink, 1..=110).len(), 108);
    }

    /// Of a monitor whose value is read at delivery one entry waits: it takes
    /// one place, and the others have the rest, not a share less for each.
    #[test]
    fn a_monitor_beside_references_has_every_place_they_leave() {
        let user = EventUser::new();
        let cap = event_que_size() / EVENT_ENTRIES - 1;
        let references: Vec<_> = (1..cap)
            .map(|sid| attach(&user, sid as u32, LogKind::Ref))
            .collect();
        let (sink, _reader) = attach(&user, 0, LogKind::Val);
        for (reference, _) in &references {
            reference.post(wide_ref());
        }
        assert_eq!(appended(&sink, 1..=109).len(), 74);
        for (reference, _) in &references {
            assert!(circuit_now(&user).is_ready());
            assert_eq!(
                reference.post(wide_ref()),
                PostOutcome::Appended { first_event: false }
            );
        }
        for v in 1..=50 {
            assert_eq!(circuit_event(&user), (0, v));
        }
        assert_eq!(appended(&sink, 1..=109).len(), 50);
    }

    /// While no other of their queue waits, they take nothing from a monitor of
    /// the next.
    #[test]
    fn a_queue_of_references_sets_no_limit() {
        let user = EventUser::new();
        let cap = event_que_size() / EVENT_ENTRIES - 1;
        let references: Vec<_> = (0..cap)
            .map(|sid| attach(&user, sid as u32, LogKind::Ref))
            .collect();
        let other = [attach(&user, cap as u32, LogKind::Val)];
        assert_eq!(other[0].1.queue().at, 1);
        overrun(&other);
        for (reference, _) in &references {
            reference.post(wide_ref());
            circuit_event(&user);
            assert_eq!(appended(&other[0].0, 1..=2), [1]);
        }
    }

    /// A copy that a filter made of such a value is no reference: the next waits
    /// behind it, and its monitor has the share of any other, also where the
    /// copies come behind a reference.
    #[test]
    fn a_monitor_of_copies_a_filter_makes_has_an_equal_share() {
        for reference_first in [false, true] {
            let user = EventUser::new();
            let (copies, _reader) = attach(&user, 1, LogKind::Ref);
            let _idle = [3, 4].map(|sid| attach(&user, sid, LogKind::Val));
            let flood = [attach(&user, 2, LogKind::Val)];
            overrun(&flood);
            for _ in 0..60 {
                circuit_event(&user);
            }
            if reference_first {
                copies.post(wide_ref());
            }
            let copied = (0..60).filter(|&v| copies.post(wide(v)) != PostOutcome::Replaced);
            assert_eq!(copied.count() + usize::from(reference_first), 36);
        }
    }

    /// It takes them from the others of its queue as one that waits does, and a
    /// monitor attached meanwhile gets a place on the next queue.
    #[test]
    fn a_cancelled_monitor_is_counted_while_its_entries_wait() {
        let user = EventUser::new();
        let (cap, mut held) = two_queues(&user);
        overrun(&held[..1]);
        drop(held.remove(0));
        held[0].0.post(ev(0));
        let (sink, reader) = attach(&user, cap + 1, LogKind::Val);
        assert_eq!(reader.queue().at, 1);
        assert_eq!(appended(&sink, 1..=60).len(), 36);
    }

    /// `take` finds nothing left of the queue its two monitors filled, or nothing
    /// but what EVENTS_OFF withholds: then one of them has all its places. `take`
    /// is told whose entry is the next.
    fn a_burst_is_kept_after_the_last_take(
        user: &EventUser,
        held: &mut [(EventSink, EventReader)],
        mut take: impl FnMut(&mut EventReader) -> bool,
    ) {
        let room = event_que_size() - events_per_que();
        for withheld in 0..=1 {
            overrun(held);
            for at in 0..room {
                assert!(take(&mut held[at % 2].1));
            }
            if withheld == 1 {
                user.flow_ctrl_on();
                held[0].0.post(ev(0));
            }
            assert!(!take(&mut held[0].1));
            user.flow_ctrl_off();
            let kept = appended(&held[0].0, 1..=room as i32);
            assert_eq!(kept.len(), room - withheld);
            while take(&mut held[0].1) {}
        }
    }

    #[test]
    fn a_circuit_that_took_everything_is_behind_no_more() {
        let user = EventUser::new();
        let mut held = [1, 2].map(|sid| attach(&user, sid, LogKind::Val));
        a_burst_is_kept_after_the_last_take(&user, &mut held, |_| circuit_now(&user).is_ready());
    }

    #[test]
    fn a_reader_that_parks_is_behind_no_more() {
        let user = EventUser::new();
        let mut held = [1, 2].map(|sid| attach(&user, sid, LogKind::Val));
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        a_burst_is_kept_after_the_last_take(&user, &mut held, |reader| {
            reader.poll_recv(&mut cx).is_ready()
        });
    }

    #[test]
    fn a_reader_told_there_is_nothing_is_behind_no_more() {
        let user = EventUser::new();
        let mut held = [1, 2].map(|sid| attach(&user, sid, LogKind::Val));
        a_burst_is_kept_after_the_last_take(&user, &mut held, |reader| reader.try_recv().is_ok());
    }

    /// Posts, replies, attaches, cancels and EVENTS_OFF between any two reads,
    /// with rings filled until a post replaces its monitor's queued entry,
    /// against the rule written down as one list: it stands in the order of the
    /// posts, a replacement in the place of the entry it replaced. A pass marks
    /// what it may take where it begins, and what leaves is the first it marked;
    /// where it begins is read from the queue's own mark.
    /// Which post replaces follows from the monitor's entries, the room on its
    /// queue, EVENTS_OFF, and the least limit a queue has set since one was full
    /// and the consumer last found nothing; or it is a reference, and so is what
    /// waits of its monitor.
    #[test]
    fn what_leaves_is_the_oldest_a_pass_may_take() {
        #[derive(Debug, PartialEq)]
        struct Waiting {
            /// `None` for a reply.
            que: Option<usize>,
            sid: u32,
            /// 0 for a reference.
            v: i32,
            live: bool,
            marked: bool,
        }
        fn counts_hold(que: &EvQue) {
            let q = que.lock();
            let subs = || q.subs.iter().flatten();
            assert_eq!(q.used, subs().map(|s| s.npend).sum::<usize>());
            let duplicates: usize = subs().map(|s| s.npend.saturating_sub(1)).sum();
            assert_eq!(q.n_duplicates, duplicates);
            assert_eq!(q.n_one_place, subs().filter(|s| s.one_place).count());
            assert!(subs().all(|s| !s.one_place || s.npend == 1));
            assert_eq!(q.n_sharers, subs().filter(|s| s.sharer).count());
        }
        let user = EventUser::new();
        let mut state = 0x9E37_79B9_7F4A_7C15_u64;
        let mut below = |n: usize| {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state % n as u64) as usize
        };
        let mut held: Vec<(u32, EventSink, EventReader)> = Vec::new();
        let mut waiting: Vec<Waiting> = Vec::new();
        let (mut replaced, mut last_queue, mut withheld) = (0, 0, 0);
        let room = event_que_size() - events_per_que();
        let mut limit = usize::MAX;
        let mut limits = [const { std::collections::BTreeSet::new() }; 2];
        // The monitors whose one entry came as a reference.
        let mut one_place = std::collections::BTreeSet::new();
        // Those by value that are posted to for more than a property.
        let mut sharers = std::collections::BTreeSet::new();
        for step in 0..60_000 {
            if let Some((_, _, reader)) = held.get(below(held.len().max(1))) {
                counts_hold(&reader.queue());
            }
            match below(20) {
                0 if held.len() < 120 => {
                    let kind = [LogKind::Val, LogKind::Ref][below(2)];
                    let property = EventMask::PROPERTY;
                    let mask = [EventMask::VALUE, property, EventMask::ALARM | property][below(3)];
                    if kind == LogKind::Val && mask != property {
                        sharers.insert(step);
                    }
                    let (sink, reader) = attach_with(&user, step, kind, mask, no_context());
                    held.push((step, sink, reader));
                }
                1 if held.len() > 90 => {
                    let (sid, _, reader) = held.swap_remove(below(held.len()));
                    drop(reader);
                    for entry in waiting.iter_mut().filter(|entry| entry.sid == sid) {
                        entry.live = entry.que.is_none();
                    }
                }
                2 if !held.is_empty() => {
                    // To a few of them or to most.
                    let (from, among) = (below(held.len()), 1 << below(8));
                    for v in 0..below(200) as i32 {
                        let at = (from + below(among)) % held.len();
                        let (sid, sink, reader) = &held[at];
                        let que = reader.queue().at;
                        let copy = sink.kind() == LogKind::Ref && sid % 4 == 0 && below(9) > 0;
                        let reference = sink.kind() == LogKind::Ref && !copy;
                        let v = if reference {
                            0
                        } else {
                            step as i32 * 200 + v + 1
                        };
                        last_queue = last_queue.max(que);
                        let of_que = |entry: &&Waiting| entry.que == Some(que);
                        let used = waiting.iter().filter(of_que).count();
                        let of_sid = |entry: &&Waiting| entry.sid == *sid;
                        let npend = waiting.iter().filter(of_sid).count();
                        let full = used >= room;
                        let off = user.is_flow_ctrl_on();
                        let last = waiting.iter().rfind(of_sid).map(|last| last.v);
                        let collapses = reference && last == Some(0);
                        let replaces = npend > 0 && (collapses || off || full || npend >= limit);
                        let at_mark = replaces && !collapses && !off && npend < limit;
                        let counted = !replaces
                            && if npend == 0 && reference {
                                one_place.insert(*sid)
                            } else {
                                one_place.remove(sid) || npend == 0
                            };
                        if at_mark || counted && limit < usize::MAX {
                            let mut sids: Vec<_> =
                                waiting.iter().filter(of_que).map(|e| e.sid).collect();
                            sids.push(*sid);
                            sids.sort_unstable();
                            sids.dedup();
                            let ones = sids.iter().filter(|sid| one_place.contains(sid)).count();
                            let waits = sids.len() - ones;
                            sids.extend(held.iter().filter(|m| m.2.que.at == que).map(|m| m.0));
                            sids.sort_unstable();
                            sids.dedup();
                            let sharers = sids.iter().filter(|sid| sharers.contains(sid)).count();
                            let shares = if sharers > waits { waits + 1 } else { waits };
                            if waits > 0 && (room - ones) / shares < limit {
                                limit = (room - ones) / shares;
                                limits[usize::from(at_mark)].insert(limit);
                            }
                        }
                        let outcome = sink.post(match sink.kind() {
                            LogKind::Val => ev(v),
                            LogKind::Ref if copy => wide(v),
                            LogKind::Ref => wide_ref(),
                        });
                        assert_eq!(
                            !matches!(outcome, PostOutcome::Appended { .. }),
                            replaces,
                            "step {step}: {npend} of {used}, limit {limit}"
                        );
                        if replaces {
                            let old = waiting.iter_mut().rfind(|old| old.sid == *sid);
                            old.expect("replaced while it waits").v = v;
                            replaced += 1;
                        } else {
                            waiting.push(Waiting {
                                que: Some(que),
                                sid: *sid,
                                v,
                                live: true,
                                marked: false,
                            });
                        }
                    }
                }
                3 => {
                    user.post_reply(step.to_be_bytes().into(), None);
                    waiting.push(Waiting {
                        que: None,
                        sid: u32::MAX,
                        v: step as i32,
                        live: true,
                        marked: false,
                    });
                }
                4 if user.is_flow_ctrl_on() => {
                    user.flow_ctrl_off();
                    waiting.iter_mut().for_each(|entry| entry.marked = false);
                }
                4 => user.flow_ctrl_on(),
                _ => loop {
                    let mark = user.ques.lock().mark;
                    let taken = match circuit_now(&user) {
                        std::task::Poll::Ready(CircuitEvent::Event { sid, event, .. }) => {
                            let v = match event.value().as_value() {
                                None => 0,
                                Some(EpicsValue::Long(v)) => *v,
                                Some(_) => wide_val(&event),
                            };
                            Some((sid, v))
                        }
                        std::task::Poll::Ready(CircuitEvent::Reply { frame, .. }) => Some((
                            u32::MAX,
                            i32::from_be_bytes(frame.try_into().expect("a step")),
                        )),
                        std::task::Poll::Ready(CircuitEvent::Ended(_)) => {
                            panic!("no producer has gone")
                        }
                        std::task::Poll::Pending => None,
                    };
                    let due = |waiting: &[Waiting]| waiting.iter().position(|e| e.marked && e.live);
                    if due(&waiting).is_none() || user.ques.lock().mark != mark {
                        waiting.retain(|entry| entry.live || !entry.marked);
                        let open: Vec<bool> = (0..=last_queue)
                            .map(|que| {
                                let mut sids: Vec<_> = waiting
                                    .iter()
                                    .filter(|entry| entry.que == Some(que))
                                    .map(|entry| entry.sid)
                                    .collect();
                                let entries = sids.len();
                                sids.sort_unstable();
                                sids.dedup();
                                !user.is_flow_ctrl_on() || entries > sids.len()
                            })
                            .collect();
                        for entry in &mut waiting {
                            entry.marked = entry.que.is_none_or(|que| open[que]);
                        }
                    }
                    let nth = due(&waiting);
                    let want = nth.map(|nth| (waiting[nth].sid, waiting[nth].v));
                    assert_eq!(taken, want, "step {step}");
                    withheld += usize::from(want.is_none() && !waiting.is_empty());
                    let end = nth.unwrap_or(waiting.len());
                    let mut at = 0;
                    waiting.retain(|entry| {
                        at += 1;
                        !entry.marked || at > end + 1
                    });
                    one_place.retain(|sid| waiting.iter().any(|entry| entry.sid == *sid));
                    let idle = user.is_flow_ctrl_on()
                        || !waiting.iter().any(|e| e.live && e.que.is_some());
                    match taken {
                        None => limit = usize::MAX,
                        // Taken ahead of the rest, or after nothing else was found.
                        Some((u32::MAX, _)) if idle => continue,
                        Some(_) => {}
                    }
                    break;
                },
            }
        }
        assert!(
            replaced > 0 && last_queue > 2 && withheld > 0 && limits.iter().all(|l| l.len() > 2),
            "{replaced} {last_queue} {withheld} {limits:?}"
        );
    }

    /// Two threads that post by turns, each to its own queue: the numbers of
    /// their posts tell the turns apart, whatever the consumer does meanwhile.
    #[test]
    fn posts_of_two_threads_by_turns_keep_their_order() {
        const TURNS: i32 = 5_000;
        let user = EventUser::new();
        let (cap, held) = two_queues(&user);
        let ends = [(0, &held[0].0), (cap, &held[cap as usize].0)];
        let (to_second, second) = std::sync::mpsc::channel();
        let (to_first, first) = std::sync::mpsc::channel();
        // Behind by less than what makes a queue replace its last entry.
        let ahead = (event_que_size() - event_que_size() / 2) as i32;
        let taken = std::sync::atomic::AtomicI32::new(-1);
        std::thread::scope(|s| {
            for (odd, turn, next) in [(0, first, to_second), (1, second, to_first.clone())] {
                let (taken, sink) = (&taken, ends[odd as usize].1);
                s.spawn(move || {
                    for v in (odd..TURNS).step_by(2) {
                        turn.recv().expect("the other thread's post");
                        while v - taken.load(Ordering::SeqCst) > ahead {
                            std::thread::yield_now();
                        }
                        assert!(matches!(sink.post(ev(v)), PostOutcome::Appended { .. }));
                        let _ = next.send(());
                    }
                });
            }
            to_first.send(()).expect("the first thread waits");
            let mut last = -1;
            while last < TURNS - 2 {
                if let std::task::Poll::Ready(event) = circuit_now(&user) {
                    let CircuitEvent::Event { sid, event, .. } = event else {
                        panic!("only entries were posted");
                    };
                    let v = val(&event);
                    assert_eq!(sid, ends[(v % 2) as usize].0);
                    assert!(v > last, "{v} after {last}");
                    last = v;
                    taken.store(v, Ordering::SeqCst);
                } else {
                    std::thread::yield_now();
                }
            }
        });
    }

    /// Posts that land while a pass looks at its queues: one that is in time for
    /// a later queue leaves no older one of an earlier queue behind.
    #[test]
    fn posts_while_a_pass_begins_keep_their_order() {
        for _ in 0..200 {
            let user = EventUser::new();
            let (cap, held) = three_queues(&user);
            let [first, middle, last] = [0, cap, 2 * cap].map(|at| &held[at]);
            for (sink, _) in [last, first, middle] {
                sink.post(ev(0));
            }
            let middle = middle.1.queue();
            let read = middle.lock();
            let taken = std::thread::scope(|s| {
                let consumer = s.spawn(|| [(); 5].map(|()| circuit_event(&user)));
                while user.ques.try_lock().is_some() {
                    std::thread::yield_now();
                }
                first.0.post(ev(1));
                last.0.post(ev(1));
                drop(read);
                consumer.join().expect("consumer")
            });
            let [first, middle, last] = [0, cap as u32, 2 * cap as u32];
            assert_eq!(
                taken,
                [(last, 0), (first, 0), (middle, 0), (first, 1), (last, 1)]
            );
        }
    }

    /// An entry that EVENTS_OFF withholds keeps neither a reply nor a turn
    /// waiting while another queue is read, and is the first to go out at
    /// EVENTS_ON, ahead of the rest of the pass.
    #[test]
    fn a_withheld_entry_is_not_waited_for_beside_a_queue_that_is_read() {
        let user = EventUser::new();
        let (cap, held) = two_queues(&user);
        let (withheld, busy) = (&held[0].0, &held[cap as usize].0);
        withheld.post(ev(10));
        busy.post(ev(0));
        busy.post(ev(1));
        user.post_reply(vec![1], None);
        let turn = user.turn();
        busy.post(ev(2));
        busy.post(ev(3));
        user.flow_ctrl_on();
        assert_eq!(circuit_event(&user), (cap, 0));
        assert_eq!(circuit_event(&user), (cap, 1));
        assert!(!user.turn_over(&turn));
        assert_eq!(circuit_reply(&user), [1]);
        assert!(user.turn_over(&turn));
        assert_eq!(circuit_event(&user), (cap, 2));
        user.flow_ctrl_off();
        assert_eq!(circuit_event(&user), (0, 10));
        assert_eq!(circuit_event(&user), (cap, 3));
        assert!(circuit_now(&user).is_pending());
    }

    /// EVENTS_OFF lets a pass go on to its end, as C does, and withholds what
    /// was posted after it began.
    #[test]
    fn events_off_withholds_what_was_posted_after_the_pass_began() {
        let user = EventUser::new();
        let (_, held) = two_queues(&user);
        let post = |v: i32| held[v as usize % 3].0.post(ev(v));
        for v in 0..3 {
            post(v);
        }
        assert_eq!(circuit_event(&user), (0, 0));
        user.flow_ctrl_on();
        post(3);
        for v in [1, 2] {
            assert_eq!(circuit_event(&user), (v as u32, v));
            post(v + 3);
        }
        assert!(circuit_now(&user).is_pending());
        user.flow_ctrl_off();
        for v in 3..6 {
            assert_eq!(circuit_event(&user), (v as u32 % 3, v));
        }
        assert!(circuit_now(&user).is_pending());
    }

    /// EVENTS_OFF before a pass has looked at all its queues, as a monitor's end
    /// lets it come, leaves the pass to its end like any other.
    #[test]
    fn events_off_between_two_looks_of_a_pass_withholds_nothing_of_it() {
        let user = EventUser::new();
        let (cap, mut held) = three_queues(&user);
        let (ending, _ended) = held.remove(cap + 1);
        let [first, middle, last] = [0, cap, held.len() - 1].map(|at| &held[at]);
        middle.0.post(ev(1));
        last.0.post(ev(2));
        first.0.post(ev(3));
        drop(ending);
        assert!(matches!(
            circuit_now(&user),
            std::task::Poll::Ready(CircuitEvent::Ended(_))
        ));
        user.flow_ctrl_on();
        let taken = [(); 3].map(|()| circuit_event(&user).1);
        assert_eq!(taken, [1, 2, 3]);
        assert!(circuit_now(&user).is_pending());
    }

    /// EVENTS_ON while the reader looks at its queues: nothing of a queue it has
    /// yet to look at, or of its next pass, leaves ahead of what it withheld.
    #[test]
    fn events_on_while_a_pass_begins_keeps_the_order() {
        let user = EventUser::new();
        let (cap, held) = three_queues(&user);
        let [first, middle, last] = [0, cap, 2 * cap].map(|at| &held[at]);
        last.0.post(ev(0));
        middle.0.post(ev(1));
        user.flow_ctrl_on();
        let queue = middle.1.queue();
        let read = queue.lock();
        let called = AtomicBool::new(false);
        let taken = std::thread::scope(|s| {
            let consumer = s.spawn(|| {
                let mut taken = Vec::new();
                while taken.len() < 3 {
                    match circuit_now(&user) {
                        std::task::Poll::Ready(CircuitEvent::Event { event, .. }) => {
                            taken.push(val(&event));
                        }
                        _ => std::thread::yield_now(),
                    }
                }
                taken
            });
            while last.1.queue().lock().listed {
                std::thread::yield_now();
            }
            s.spawn(|| {
                called.store(true, Ordering::SeqCst);
                user.flow_ctrl_off();
            });
            while !called.load(Ordering::SeqCst) {
                std::thread::yield_now();
            }
            // It may not take effect before the pass has let go of the chain.
            for _ in 0..1000 {
                if !user.is_flow_ctrl_on() {
                    break;
                }
                std::thread::yield_now();
            }
            first.0.post(ev(2));
            drop(read);
            consumer.join().expect("consumer")
        });
        assert_eq!(taken, [0, 1, 2]);
    }

    /// Asking whether a turn is over is no look at what EVENTS_OFF withholds.
    #[test]
    fn a_turn_asked_about_before_the_look_releases_nothing() {
        let user = EventUser::new();
        let (a, _ra) = attach(&user, 1, LogKind::Val);
        let (b, _rb) = attach(&user, 2, LogKind::Val);
        user.flow_ctrl_on();
        a.post(ev(1));
        drop(b);
        let turn = user.turn();
        assert!(matches!(
            circuit_now(&user),
            std::task::Poll::Ready(CircuitEvent::Ended(_))
        ));
        assert!(!user.turn_over(&turn));
        assert!(circuit_now(&user).is_pending());
        assert!(user.turn_over(&turn));
        user.flow_ctrl_off();
        assert_eq!(circuit_event(&user), (1, 1));
    }

    /// A burst spanning both queues reaches a parked circuit consumer as ONE
    /// wake, after its last post, and the consumer then takes it in the order
    /// of the posts.
    #[epics_macros_rs::epics_test]
    async fn a_burst_across_two_queues_wakes_the_consumer_once() {
        let user = EventUser::new();
        let (cap, held) = two_queues(&user);
        let (first, late) = (&held[0].0, &held[cap as usize].0);
        let (count, waker) = count_waker();
        let mut cx = std::task::Context::from_waker(&waker);
        assert!(user.poll_next(&mut cx).is_pending());
        {
            let mut burst = PostBurst::new();
            first.post_in(&mut burst, ev(1));
            late.post_in(&mut burst, ev(10));
            first.post_in(&mut burst, ev(2));
            late.post_in(&mut burst, ev(11));
            assert_eq!(count.0.load(Ordering::SeqCst), 0, "no wake mid-burst");
        }
        assert_eq!(count.0.load(Ordering::SeqCst), 1, "one wake per burst");
        assert_eq!(circuit_event(&user), (0, 1));
        assert_eq!(circuit_event(&user), (cap, 10));
        assert_eq!(circuit_event(&user), (0, 2));
        assert_eq!(circuit_event(&user), (cap, 11));
        assert!(circuit_now(&user).is_pending());
    }

    /// C signals a queue's `ppendsem` at its first event (`dbEvent.c:842-867`),
    /// so the readers a burst made ready wake in post order.
    #[test]
    fn a_burst_wakes_its_queues_in_post_order() {
        struct Woken(Arc<std::sync::Mutex<Vec<u32>>>, u32);
        impl std::task::Wake for Woken {
            fn wake(self: Arc<Self>) {
                self.0.lock().unwrap().push(self.1);
            }
        }
        let woken = Arc::new(std::sync::Mutex::new(Vec::new()));
        let users: Vec<_> = (0..3).map(|_| EventUser::new()).collect();
        let mut held = Vec::new();
        for (sid, user) in (1..).zip(&users) {
            let (sink, mut reader) = attach(user, sid, LogKind::Val);
            let waker = std::task::Waker::from(Arc::new(Woken(woken.clone(), sid)));
            let mut cx = std::task::Context::from_waker(&waker);
            assert!(reader.poll_recv(&mut cx).is_pending());
            held.push((sink, reader));
        }
        {
            let mut burst = PostBurst::new();
            for (sink, _) in &held {
                sink.post_in(&mut burst, ev(1));
            }
        }
        assert_eq!(*woken.lock().unwrap(), [1, 2, 3]);
    }

    /// The posting path has nothing to hash: the queue holds no map. The
    /// handle stays `Hash` for the CA server's per-circuit registries, which
    /// only EVENT_ADD/EVENT_CANCEL consult.
    #[test]
    fn a_post_reaches_its_slot_without_a_hash() {
        let src = source_guard::production(
            include_str!("event_queue.rs"),
            source_guard::Comments::Strip,
        );
        for token in ["HashMap", "HashSet", "BTreeMap", "BuildHasher"] {
            assert!(!src.contains(token), "event_queue.rs ships `{token}`");
        }
    }

    /// A slot freed by its reader is reused by the next attach, and the old
    /// producer half finds the new subscription there and is refused.
    #[test]
    fn a_reused_slot_refuses_the_old_sink() {
        let user = EventUser::new();
        let (old_sink, old_reader) = attach(&user, 1, LogKind::Val);
        let slot = old_sink.id().slot();
        drop(old_reader);
        let (new_sink, mut new_reader) = attach(&user, 2, LogKind::Val);
        assert_eq!(new_sink.id().slot(), slot, "the freed slot is reused");
        assert_ne!(new_sink.id(), old_sink.id());
        assert!(old_sink.is_closed());
        assert_eq!(old_sink.post(ev(1)), PostOutcome::Closed);
        assert!(matches!(new_reader.try_recv(), Err(TryRecvError::Empty)));
        assert_eq!(old_sink.report().npend, 0);
        drop(old_sink);
        assert!(!new_sink.is_closed(), "the old sink's drop spares the slot");
        new_sink.post(ev(2));
        assert_eq!(new_reader.try_recv().map(|e| val(&e)), Ok(2));
    }

    /// Every circuit's first monitor takes slot 0 of its own queue; the ids
    /// still differ, because a record's subscriber list holds both.
    #[test]
    fn the_same_slot_on_two_circuits_is_two_ids() {
        let (one, two) = (EventUser::new(), EventUser::new());
        let (a, _ra) = attach(&one, 1, LogKind::Val);
        let (b, _rb) = attach(&two, 1, LogKind::Val);
        assert_eq!(a.id().slot(), b.id().slot());
        assert_ne!(a.id(), b.id());
    }

    /// Two live monitors on slot 0 of two circuits, attached 2^32 generations
    /// apart — the distance at which a 32-bit generation gave both one id.
    /// The generations are handed to `try_attach` as `attach_que` hands it
    /// the counter's, so the process-wide `NEXT_GENERATION` other tests draw
    /// from is never written.
    #[test]
    fn two_live_ids_never_collide_across_a_32_bit_wrap() {
        let que = || EvQue::new(FlowCtrl::new(), 0, events_per_que());
        let attach_at = |q: &EvQue, generation: u64| {
            q.lock()
                .try_attach(generation, 1, LogKind::Val, EventMask::VALUE, no_context())
                .expect("a fresh queue admits a monitor")
        };
        let a = attach_at(&que(), (1 << 48) - 1);
        let b = attach_at(&que(), (1 << 48) - 1 + (1 << 32));
        assert_eq!((a.slot(), b.slot()), (0, 0));
        assert_ne!(a, b);
        // The 48-bit wrap lands on generation 0, still slot 0.
        let c = attach_at(&que(), 1 << 48);
        assert_eq!(c, AttachId::new(0, 0));
        assert_ne!(c, a);
    }

    /// A queue's slots must fit the 16-bit slot of an [`AttachId`], and a
    /// queue needs `EVENT_ENTRIES` of them; each bound is kept, not defaulted.
    #[test]
    fn events_per_que_is_clamped_to_both_bounds() {
        assert_eq!(events_per_que_from(Some("65535")), 65535);
        assert_eq!(events_per_que_from(Some("65536")), MAX_EVENTS_PER_QUE);
        assert_eq!(events_per_que_from(Some("4")), EVENT_ENTRIES);
        assert_eq!(events_per_que_from(Some("3")), EVENT_ENTRIES);
        assert_eq!(events_per_que_from(Some("x")), 36);
        assert_eq!(events_per_que_from(Some("")), 36);
        assert_eq!(events_per_que_from(None), 36);
    }

    #[test]
    fn an_attach_id_is_eight_bytes() {
        assert_eq!(std::mem::size_of::<AttachId>(), 8);
    }

    fn free_slots(sink: &EventSink) -> usize {
        sink.que.lock().free.len()
    }

    /// Producer first: the reader drains, sees the end, and only its drop
    /// frees the slot.
    #[test]
    fn a_slot_outlives_its_producer_until_the_reader_drops() {
        let user = EventUser::new();
        let (keep, _keep_reader) = attach(&user, 9, LogKind::Val);
        let (sink, mut reader) = attach(&user, 1, LogKind::Val);
        let free = free_slots(&keep);
        sink.post(ev(1));
        drop(sink);
        assert_eq!(free_slots(&keep), free);
        assert_eq!(reader.try_recv().map(|e| val(&e)), Ok(1));
        assert!(matches!(reader.try_recv(), Err(TryRecvError::Disconnected)));
        drop(reader);
        assert_eq!(free_slots(&keep), free + 1);
    }

    /// Reader first, nothing queued: the slot is freed at once and the
    /// producer is refused.
    #[test]
    fn a_slot_is_freed_when_its_reader_drops_first() {
        let user = EventUser::new();
        let (sink, reader) = attach(&user, 1, LogKind::Val);
        let free = free_slots(&sink);
        drop(reader);
        assert_eq!(free_slots(&sink), free + 1);
        assert_eq!(sink.post(ev(2)), PostOutcome::Closed);
        assert_eq!(sink.que.n_duplicates(), 0);
        drop(sink);
        assert_eq!(free_slots_of(&user), free + 1);
    }

    /// 8000 doubles in a log of their own, and what tells whether it is held.
    fn holding(held: &Arc<EpicsValue>) -> MonitorEvent {
        let mut log = ev(0).into_log();
        log.value = LogData::Latest(crate::server::pv::Latest::Posted(held.clone()));
        MonitorEvent::of_log(log)
    }

    /// Cancelled with entries still queued, which nothing may ever drain: the
    /// slot keeps the monitor's quota and the entries their places, and that
    /// is all either keeps.
    #[test]
    fn a_cancelled_monitor_leaves_its_quota_and_nothing_else() {
        let user = EventUser::new();
        let ctx: DeliveryContext = Arc::new(7u32);
        let held = Arc::new(EpicsValue::DoubleArray(vec![1.5; 8000].into()));
        let (a, ra) = attach(&user, 1, LogKind::Val);
        let (b, rb) = attach_with(&user, 2, LogKind::Val, EventMask::VALUE, &ctx);
        let (que, id) = (rb.queue(), rb.id());
        a.post(ev(1));
        b.post(ev(10));
        a.post(ev(2));
        b.post(holding(&held));
        b.post(holding(&held));
        assert_eq!((que.npend(id), que.nreplace(id)), (2, 1));
        assert_eq!((Arc::strong_count(&ctx), Arc::strong_count(&held)), (2, 2));

        drop(rb);
        assert_eq!(Arc::strong_count(&ctx), 1, "the slot kept its context");
        assert_eq!(Arc::strong_count(&held), 1, "an entry kept its value");
        assert_eq!(b.post(holding(&held)), PostOutcome::Closed);
        assert_eq!((que.npend(id), que.nreplace(id)), (2, 1));
        assert_eq!((que.npend(ra.id()), que.n_duplicates()), (2, 2));
        assert_eq!(que.quota(), 2 * EVENT_ENTRIES);

        assert_eq!(circuit_event(&user), (1, 1));
        assert_eq!((que.npend(id), que.n_duplicates()), (2, 1));
        assert_eq!(circuit_event(&user), (1, 2));
        assert!(circuit_now(&user).is_pending());
        assert_eq!((que.npend(id), que.n_duplicates()), (0, 0));
        assert_eq!(que.quota(), EVENT_ENTRIES);
        a.post(ev(3));
        assert_eq!(circuit_event(&user), (1, 3));
    }

    /// A removed PV whose client left it an update to send, as EVENTS_OFF or
    /// a full socket does, goes with its last owner, whichever side ended
    /// first: no later monitor, post or drain is waited for.
    #[test]
    fn a_removed_pv_is_freed_with_an_update_still_queued() {
        use crate::server::pv::ProcessVariable;
        use crate::types::DbFieldType;
        #[derive(Clone, Copy, Debug)]
        enum Ends {
            ClientFirst,
            PvFirst,
            CancelOnly,
        }
        let mask = (EventMask::VALUE | EventMask::LOG).bits();
        for ends in [Ends::ClientFirst, Ends::PvFirst, Ends::CancelOnly] {
            for len in [1, 8000] {
                let of = |v: f64| match len {
                    1 => EpicsValue::Double(v),
                    n => EpicsValue::DoubleArray(vec![v; n].into()),
                };
                let new = |name| Arc::new(ProcessVariable::new(name, of(1.0)));
                let user = EventUser::new();
                let monitor = |pv: &Arc<ProcessVariable>, sid| {
                    let ctx: DeliveryContext = Arc::new(pv.clone());
                    pv.add_subscriber_on(&user, sid, DbFieldType::Double, mask, &ctx)
                        .expect("a live PV")
                };
                // The same client watches a PV that stays.
                let (stays, goes) = (new("EVQ:STAYS"), new("EVQ:GOES"));
                let (of_stays, of_goes) = (monitor(&stays, 1), monitor(&goes, 2));
                user.flow_ctrl_on();
                for v in [2.0, 3.0] {
                    stays.set(of(v)).expect("a value of the PV's type");
                    goes.set(of(v)).expect("a value of the PV's type");
                }
                assert_eq!(of_goes.npend(), 1);
                let weak = Arc::downgrade(&goes);
                let queues = Arc::downgrade(&user.flow);
                let mut user = Some(user);
                match ends {
                    Ends::ClientFirst => {
                        drop((of_stays, of_goes, user.take()));
                        goes.destroy();
                    }
                    Ends::PvFirst => {
                        goes.destroy();
                        drop((of_stays, of_goes, user.take()));
                    }
                    Ends::CancelOnly => {
                        drop(of_goes);
                        goes.destroy();
                    }
                }
                drop(goes);
                assert!(weak.upgrade().is_none(), "{ends:?}, {len} elements");
                // Nor does the PV that stays keep a gone client's queues.
                let kept = queues.upgrade().is_some();
                assert_eq!(kept, user.is_some(), "{ends:?}, {len} elements");
            }
        }
    }

    /// A PV that lives on after its last monitor left keeps nothing of that
    /// monitor's queue.
    #[test]
    fn an_idle_pv_keeps_no_queue_of_a_monitor_that_left() {
        use crate::server::pv::ProcessVariable;
        use crate::types::DbFieldType;
        let pv = Arc::new(ProcessVariable::new("EVQ:IDLE", EpicsValue::Double(1.0)));
        let mask = (EventMask::VALUE | EventMask::LOG).bits();
        let reader = pv
            .add_subscriber(1, DbFieldType::Double, mask)
            .expect("a live PV");
        pv.set(EpicsValue::Double(2.0)).expect("the PV's type");
        let queue = Arc::downgrade(&reader.que.flow);
        drop(reader);
        assert!(queue.upgrade().is_none(), "the PV kept the queue");
    }

    fn free_slots_of(user: &EventUser) -> usize {
        user.ques.lock().ques[0].lock().free.len()
    }

    /// `dbel` reads each monitor's own slot on a shared queue.
    #[test]
    fn report_reads_each_monitors_own_slot() {
        let user = EventUser::new();
        let (a, _ra) = attach(&user, 1, LogKind::Val);
        let (b, _rb) = attach(&user, 2, LogKind::Val);
        user.flow_ctrl_on();
        a.post(ev(1));
        a.post(ev(2));
        b.post(ev(3));
        let (ra, rb) = (a.report(), b.report());
        assert_eq!((ra.npend, ra.nreplace), (1, 1));
        assert_eq!((rb.npend, rb.nreplace), (1, 0));
        assert_eq!(ra.ring_space, rb.ring_space);
    }
}
