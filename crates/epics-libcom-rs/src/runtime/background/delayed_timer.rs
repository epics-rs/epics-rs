//! Delayed-callback timer facility — RTEMS-safe port of
//! `callbackRequestDelayed` and its `epicsTimerQueue` usage in
//! `modules/database/src/ioc/db/callback.c`.
//!
//! # C parity
//!
//! `callbackInit` allocates one timer queue for delayed requests
//! (`timerQueue = epicsTimerQueueAllocate(...)`, `callback.c:300`).
//! `callbackRequestDelayed(pcallback, seconds)` (`callback.c:410-419`) starts a
//! per-callback `epicsTimer` on that queue; when the timer expires, the queue's
//! worker calls `notify` (`callback.c:404-408`), which simply hands the
//! callback to `callbackRequest` — i.e. the timer's only job is to defer the
//! enqueue by `seconds`, after which the normal callback executor runs it.
//!
//! The Rust port keeps that split of responsibility: **one timer thread** owns
//! a deadline-ordered queue and, on expiry, submits the callback into the
//! [`CallbackHandle`] executor pool. It waits on the nearest deadline with
//! plain `std` parking — no tokio timer wheel — so it runs on RTEMS.
//!
//! C's split of *primitives* is kept too: the queue is a
//! [`PriorityInheritanceMutex`] because C guards its timer queue with an
//! `epicsMutex` (`timerPrivate.h:115`), and the thread sleeps on a separate
//! [`Event`] because C waits on a separate `epicsEvent` (`:188`). A `Mutex` +
//! `Condvar` would fuse the two, and every caller of
//! `callbackRequestDelayed` — a record at High, a scan thread — would be
//! blocking on a non-PI lock held by this one ScanHigh thread.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock, Weak};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use super::callback_executor::{Callback, CallbackHandle, CallbackPriority, CellRun, Taken};
use super::facility::{run_facility_loop, run_isolated};
use crate::runtime::sync::{
    CMutex, Event, PriorityInheritanceMutex, PriorityInheritanceMutexGuard,
    UnlistedPriorityInheritanceMutex,
};
use crate::runtime::task::{MandatoryThread, ThreadPriority};

/// What this facility is called when it has to report something about itself.
const FACILITY: &str = "delayed-callback timer";

/// One scheduled entry awaiting its deadline, and what is done with it when
/// the deadline arrives. Its deadline and sequence live in the [`WakeKey`] it
/// is filed under.
enum TimerEntry {
    /// Run the callback **inline on the timer thread**. For a non-blocking
    /// wakeup only — a `sleep`/`interval` waker (`Thread::unpark` for a
    /// `park_on` driver, a `future_exec` task re-enqueue, or a tokio
    /// task-schedule). A wakeup needs no worker, so it does not take one: the
    /// timer thread runs it directly rather than queueing it on a callback
    /// band. That keeps a band's sole job "run futures" and never "wake them",
    /// which is what stopped the sleep-wake self-deadlock a `spawn`ed future
    /// awaiting `sleep` used to hit (`bug_pattern
    /// rtems-exec-sleep-wake-band-deadlock`; the executor no longer parks a
    /// worker per future, but routing wakes off the band is still the rule).
    /// The callback must never block or do real work: it runs on the single
    /// timer thread and delays every later deadline until it returns.
    Inline(Callback),
    /// Hand the callback to the executor pool at this band — C
    /// `callbackRequestDelayed` → `callbackRequest` (`callback.c:404-419`). For
    /// genuine deferred *work* (ODLY watchdog, SDLY reprocess) that must run on a
    /// callback-band worker rather than the timer thread.
    Pool(CallbackPriority, Callback),
    /// Request a [`CallbackCell`](super::CallbackCell) at this band, if the
    /// cell is still armed with this entry: C `notify` → `callbackRequest`
    /// (`callback.c:404-408`) on the callback's own timer. Weak, so an armed
    /// cell's owner still decides when the cell is dropped.
    Cell(CallbackPriority, Weak<dyn CellRun>),
}

/// Identifies one queued entry, and orders the queue: earliest deadline first,
/// ties broken by submission order. Being a *key* rather than a field of the
/// entry is what makes an entry addressable — a [`BinaryHeap`](std::collections::BinaryHeap)
/// can only pop its top, so an entry it holds is reachable by nobody and lives
/// until its deadline no matter who has lost interest.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
pub struct WakeKey {
    deadline: Instant,
    /// Tie-breaker so equal deadlines fire in submission order and the key is a
    /// total order (the callback itself is not comparable).
    seq: u64,
}

mod queue {
    use std::collections::BTreeMap;
    use std::time::Instant;

    use super::{TimerEntry, WakeKey};

    /// The queue, deadline-ordered and *addressable*:
    /// [`Inner::cancel`](super::Inner::cancel) removes one entry by key, which
    /// a heap cannot do.
    ///
    /// The head is held out of the map, so filing an entry is the one
    /// comparison that also says whether it became the head — the only
    /// deadline the timer thread sleeps on. `rest` holds only later entries,
    /// and is empty while `head` is; the fields are private to keep it so.
    pub(super) struct TimerQueue {
        head: Option<(WakeKey, TimerEntry)>,
        rest: BTreeMap<WakeKey, TimerEntry>,
    }

    impl TimerQueue {
        pub(super) const fn new() -> Self {
            Self {
                head: None,
                rest: BTreeMap::new(),
            }
        }

        /// File `entry` under `key`; whether it is the new head.
        pub(super) fn insert(&mut self, key: WakeKey, entry: TimerEntry) -> bool {
            match &mut self.head {
                None => self.head = Some((key, entry)),
                Some((head, _)) if *head < key => {
                    self.rest.insert(key, entry);
                    return false;
                }
                Some(slot) => {
                    let (old, entry) = std::mem::replace(slot, (key, entry));
                    self.rest.insert(old, entry);
                }
            }
            true
        }

        pub(super) fn first_deadline(&self) -> Option<Instant> {
            self.head.as_ref().map(|(key, _)| key.deadline)
        }

        pub(super) fn pop_first(&mut self) -> Option<(WakeKey, TimerEntry)> {
            // `rest` is empty while `head` is: popping it first costs nothing then.
            let next = self.rest.pop_first();
            std::mem::replace(&mut self.head, next)
        }

        pub(super) fn remove(&mut self, key: &WakeKey) -> Option<TimerEntry> {
            if self.head.as_ref().is_some_and(|(head, _)| head == key) {
                self.pop_first().map(|(_, entry)| entry)
            } else {
                self.rest.remove(key)
            }
        }

        pub(super) fn len(&self) -> usize {
            self.rest.len() + usize::from(self.head.is_some())
        }

        #[cfg(test)]
        pub(super) fn into_entries(self) -> impl Iterator<Item = (WakeKey, TimerEntry)> {
            self.head.into_iter().chain(self.rest)
        }
    }
}

use queue::TimerQueue;

struct TimerState {
    queue: TimerQueue,
    next_seq: u64,
}

struct Inner {
    state: PriorityInheritanceMutex<TimerState>,
    /// The thread has stopped, so nothing filed is fired. Set under `state`,
    /// so a filer and the thread see it in one order with the queue; a zero
    /// start, which files nothing, reads it without.
    shutdown: AtomicBool,
    /// C's `epicsEvent` on the timer queue (`timerPrivate.h:161`) — separate
    /// from `state`, which is what leaves `state` free to be the PI one.
    wake: Event,
    sink: CallbackHandle,
}

/// An entry [`Inner::restart`] filed, and whether the timer thread must be
/// woken for it. The filer wakes it with [`Inner::wake_for`] once it holds no
/// lock the thread's fire takes, or the thread blocks on that lock as it runs.
#[must_use]
struct Filed {
    key: WakeKey,
    wake: bool,
}

impl Inner {
    fn shut_down(&self) {
        let _st = self.state.lock();
        self.shutdown.store(true, Ordering::Relaxed);
    }

    fn is_shut_down(&self) -> bool {
        // Orders nothing but itself: no state is published with it.
        self.shutdown.load(Ordering::Relaxed)
    }

    /// File a new entry. Port of `epicsTimerStartDelay` (`callback.c:418`)
    /// on a timer that is not pending.
    fn schedule(&self, delay: Duration, entry: TimerEntry) -> Option<WakeKey> {
        self.restart(None, delay, entry)
            .map(|filed| self.wake_for(filed))
    }

    /// Wake the timer thread if `filed` needs it; its key.
    fn wake_for(&self, filed: Filed) -> WakeKey {
        if filed.wake {
            self.wake.signal();
        }
        filed.key
    }

    /// File `entry` `delay` from now in place of the entry under `old`, in
    /// one hold of the queue: C `timer::privateStart` on a pending timer
    /// removes and reinserts it under `timerQueue::mutex` (`timer.cpp:65-126`).
    /// An `old` already gone (fired, cancelled) removes nothing. `None` when
    /// the timer has shut down and `entry` was dropped.
    // Always: `schedule`'s `None` folds away, and as a mere hint LLVM traded it
    // for outlining `cancel`'s queue search, +13 instructions a cancelled wake.
    #[inline(always)]
    fn restart(&self, old: Option<WakeKey>, delay: Duration, entry: TimerEntry) -> Option<Filed> {
        let deadline = crate::runtime::time::deadline_from_now(delay);
        let mut st = self.state.lock();
        if self.is_shut_down() {
            // Timer thread stopped: match C dropping late delayed requests
            // during shutdown. Drop `entry` (never scheduled or fired) instead
            // of filing it in a queue no worker will ever drain.
            drop(st);
            drop(entry);
            tracing::trace!(
                target: "epics_base_rs::runtime::delayed_timer",
                "callbackRequestDelayed after shutdown dropped"
            );
            return None;
        }
        // Woken only when the earliest deadline moved earlier: the thread
        // sleeps on the one it last sampled, and a later one it finds when
        // that passes. A new entry is the head only if it is earlier than
        // the old head; a restart can also take the old head out, so it
        // compares with that. C reschedules for any push at the head
        // (`timer.cpp:99-126`), so a restart that keeps a lone timer at the
        // head moving later wakes C's thread each time; behind it, or
        // later, a wake is two context switches for nothing.
        let asleep_on = old.and_then(|_| st.queue.first_deadline());
        let removed = old.and_then(|key| st.queue.remove(&key));
        let key = WakeKey {
            deadline,
            seq: st.next_seq,
        };
        st.next_seq += 1;
        let head = st.queue.insert(key, entry);
        drop(st);
        drop(removed);
        Some(Filed {
            key,
            wake: head && asleep_on.is_none_or(|earliest| deadline < earliest),
        })
    }

    /// Remove the entry filed under `key`, dropping its callback now rather
    /// than at its deadline. A key whose entry has already fired is a no-op.
    fn cancel(&self, key: WakeKey) {
        // Taken out of the lock before it drops: a callback's drop glue is
        // arbitrary user code and must never run while the queue is held.
        let entry = {
            let mut st = self.state.lock();
            st.queue.remove(&key)
        };
        // Dropped by its parts: dropped whole, the enum is first copied by a
        // 16-byte load that spans two stores of its removal, and stalls.
        match entry {
            Some(TimerEntry::Inline(cb) | TimerEntry::Pool(_, cb)) => drop(cb),
            Some(TimerEntry::Cell(_, cell)) => drop(cell),
            None => {}
        }
    }
}

/// Port of the timer-queue worker: sleep until the nearest deadline, then hand
/// every due callback to the executor pool via `notify`
/// (`callback.c:404-408`).
fn timer_loop(inner: &Inner) {
    let parked = inner.wake.waiter();
    loop {
        // What the thread does next is decided from one sample of the queue,
        // and the lock is held across none of it: not across a callback, and
        // not across a sleep.
        let next = {
            let mut st = inner.state.lock();
            if inner.is_shut_down() {
                return;
            }
            match st.queue.first_deadline() {
                Some(deadline) if deadline <= Instant::now() => {
                    Some(st.queue.pop_first().expect("the entry just sampled"))
                }
                earliest => {
                    drop(st);
                    // The two things worth waking for: the earliest deadline
                    // is no longer the one being slept on (a nearer request,
                    // or this one cancelled), or shutdown.
                    let changed = || {
                        let st = inner.state.lock();
                        inner.is_shut_down() || st.queue.first_deadline() != earliest
                    };
                    match earliest {
                        // Not yet due: sleep until it is, or until a nearer
                        // request wakes us.
                        Some(deadline) => {
                            parked.wait_until_deadline(deadline, changed);
                        }
                        // Nothing scheduled: sleep until a request or shutdown.
                        None => parked.wait_until(changed),
                    }
                    None
                }
            }
        };
        // Due: run it. A wakeup (`Inline`) runs here on the timer thread — it
        // only unparks a driver, needs no worker, and must not queue on the
        // callback pool (that is the sleep-wake self-deadlock). A
        // deferred-work callback (`Pool`) is handed to the executor pool.
        match next {
            None => {}
            Some((_, TimerEntry::Inline(cb))) => {
                run_isolated(FACILITY, cb);
            }
            Some((_, TimerEntry::Pool(priority, cb))) => {
                let _ = inner.sink.request(priority, cb);
            }
            Some((key, TimerEntry::Cell(priority, cell))) => {
                if let Some(cell) = cell.upgrade() {
                    // The request runs the body's `admits`, which may panic.
                    run_isolated(FACILITY, || {
                        cell.delayed().fire(inner, key.seq, || {
                            inner.sink.request_dyn_cell(priority, &cell).ok().flatten()
                        });
                    });
                }
            }
        }
    }
}

/// Cheap, clonable submission side of a [`DelayedTimer`] — the seam route for
/// deferred (SDLY/ODLY/watchdog-style) hand-offs.
#[derive(Clone)]
pub struct TimerHandle {
    inner: Arc<Inner>,
}

impl TimerHandle {
    /// Schedule deferred *work* `cb` to be enqueued on `priority` after `delay`.
    /// Returns immediately — the callback runs on a pool worker no earlier than
    /// `delay` from now. Port of `callbackRequestDelayed` (`callback.c:410`).
    pub fn schedule(&self, delay: Duration, priority: CallbackPriority, cb: Callback) {
        self.inner.schedule(delay, TimerEntry::Pool(priority, cb));
    }

    /// Schedule a **non-blocking wakeup** `cb` to run inline on the timer thread
    /// after `delay` — the `sleep`/`interval` waker path. `cb` MUST be trivial
    /// and non-blocking (only a waker `wake()`: an `unpark` or a tokio
    /// task-schedule); it runs on the single timer thread and delays every later
    /// deadline until it returns.
    ///
    /// This exists so a `spawn`ed future that awaits `sleep` is never blocked by
    /// its own wake: running it on the timer thread frees the band from the dual
    /// role of "run futures" AND "wake them". It is what closed the sleep-wake
    /// self-deadlock (`bug_pattern rtems-exec-sleep-wake-band-deadlock`), back
    /// when `future_exec` parked a worker per future for the future's whole
    /// life; that executor is now cooperative and holds a worker only across a
    /// single poll, but a wake still costs no worker here.
    ///
    /// The returned [`WakeKey`] is the caller's claim on the queued entry, and
    /// the caller MUST pass it to [`cancel_wake`](Self::cancel_wake) when it
    /// stops caring about the wakeup. `None` means the timer had already shut
    /// down and `cb` was dropped unscheduled — there is nothing to cancel.
    #[must_use = "a wake entry lives until its deadline unless its key is cancelled"]
    pub fn schedule_wake(&self, delay: Duration, cb: Callback) -> Option<WakeKey> {
        self.inner.schedule(delay, TimerEntry::Inline(cb))
    }

    /// Drop the wake entry filed under `key` now, instead of leaving it queued
    /// until its deadline. Cancelling an entry that has already fired is a
    /// no-op, so a caller never has to know which happened first.
    ///
    /// Unlike [`schedule`](Self::schedule), which is C's fire-and-forget
    /// `callbackRequestDelayed`, a wake belongs to the sleeper that armed it:
    /// the entry holds a clone of the sleeper's shared cell, so an uncancelled
    /// entry keeps that cell — and the OS mutex inside it — alive for the whole
    /// remaining delay even though the sleeper is long gone.
    pub fn cancel_wake(&self, key: WakeKey) {
        self.inner.cancel(key);
    }

    /// The executor pool this timer fires into.
    pub(super) fn sink(&self) -> &CallbackHandle {
        &self.inner.sink
    }

    /// How many entries are queued. For tests and on-target probes: the
    /// per-sleep retention this queue used to carry is only visible as a count.
    pub fn scheduled_count(&self) -> usize {
        self.inner.state.lock().queue.len()
    }

    /// How many entries have ever been queued. A loop that arms a timer per
    /// pass and cancels the last one keeps [`scheduled_count`](Self::scheduled_count)
    /// flat; this is where that churn shows.
    pub fn scheduled_total(&self) -> u64 {
        self.inner.state.lock().next_seq
    }
}

#[cfg(test)]
impl TimerHandle {
    /// Make every queued entry due now and wake the timer thread to fire it,
    /// so a test decides when the timer fires instead of racing a deadline.
    /// The entries are re-keyed: a key held for one no longer cancels it.
    pub(crate) fn expire_all(&self) {
        let now = Instant::now();
        let mut st = self.inner.state.lock();
        let old = std::mem::replace(&mut st.queue, TimerQueue::new());
        for (key, entry) in old.into_entries() {
            let deadline = key.deadline.min(now);
            st.queue.insert(WakeKey { deadline, ..key }, entry);
        }
        drop(st);
        self.inner.wake.signal();
    }
}

/// A [`CallbackCell`](super::CallbackCell)'s one timer — C
/// `epicsCallback.timer`, made by the cell's first delayed request
/// (`callback.c:414-417`) and restarted by every later one.
///
/// C keeps a timer's state in the timer and guards it with
/// `timerQueue::mutex`; here the queue holds only the entry, and the cell's
/// side is under its own lock, which every transition takes and which is
/// taken before the queue's. The cell's entry on the queue changes only
/// under it, so `Armed` names the one entry the cell has, pending or just
/// popped. A fire makes its request under it too, so no other transition
/// sees the cell between the fire's request and its mark.
pub(super) struct CellTimer(
    OnceLock<UnlistedPriorityInheritanceMutex<CellState>>,
    /// The threads that found the lock held and wait for it, which a test
    /// cannot otherwise see.
    #[cfg(test)]
    std::sync::atomic::AtomicUsize,
);

struct CellState {
    arm: Arm,
    /// A fire's request was taken, and its run has not taken this mark. Set
    /// only by such a fire, and cleared only by the run's take or a cancel.
    /// C's `notify` has queued the callback by then (`callback.c:404-408`),
    /// and it runs whatever the timer does next, so only `arm` restarts.
    due: bool,
}

impl CellState {
    /// A fire's request, made with the arm retired: the cell is due if a run
    /// will take it. A refused one leaves the mark as it was, which is an
    /// earlier fire's run's if set.
    fn request<'q>(&mut self, request: impl FnOnce() -> Option<Taken<'q>>) -> Option<Taken<'q>> {
        let taken = request();
        self.due |= taken.is_some();
        taken
    }
}

enum Arm {
    Idle,
    /// Filed on `timer` under `key`.
    Armed {
        timer: TimerHandle,
        key: WakeKey,
    },
}

impl CellTimer {
    pub(super) const fn new() -> Self {
        Self(
            OnceLock::new(),
            #[cfg(test)]
            std::sync::atomic::AtomicUsize::new(0),
        )
    }

    fn state(&self) -> &UnlistedPriorityInheritanceMutex<CellState> {
        self.0.get_or_init(|| {
            UnlistedPriorityInheritanceMutex::new(CellState {
                arm: Arm::Idle,
                due: false,
            })
        })
    }

    #[cfg(not(test))]
    #[inline]
    fn lock<'s>(
        &self,
        state: &'s UnlistedPriorityInheritanceMutex<CellState>,
    ) -> PriorityInheritanceMutexGuard<'s, CellState> {
        state.lock()
    }

    #[cfg(test)]
    fn lock<'s>(
        &self,
        state: &'s UnlistedPriorityInheritanceMutex<CellState>,
    ) -> PriorityInheritanceMutexGuard<'s, CellState> {
        if let Some(st) = state.try_lock() {
            return st;
        }
        self.1.fetch_add(1, Ordering::SeqCst);
        let st = state.lock();
        self.1.fetch_sub(1, Ordering::SeqCst);
        st
    }

    #[cfg(test)]
    fn waiters(&self) -> usize {
        self.1.load(Ordering::SeqCst)
    }

    /// C `epicsTimerStartDelay` on the cell's timer (`callback.c:418`): file
    /// the cell's entry on `timer` `delay` from now, in place of the one it
    /// has. `cell` is the entry's claim on the cell.
    pub(super) fn start(
        &self,
        timer: &TimerHandle,
        priority: CallbackPriority,
        delay: Duration,
        cell: impl FnOnce() -> Weak<dyn CellRun>,
    ) {
        let mut st = self.lock(self.state());
        // A handle is dropped only once the lock is released: the last one
        // takes its queue, and the closures in it, with it.
        let mut retired = None;
        let (filer, old) = match std::mem::replace(&mut st.arm, Arm::Idle) {
            Arm::Armed { timer: t, key } if Arc::ptr_eq(&t.inner, &timer.inner) => (t, Some(key)),
            Arm::Armed { timer: t, key } => {
                t.inner.cancel(key);
                retired = Some(t);
                (timer.clone(), None)
            }
            Arm::Idle => (timer.clone(), None),
        };
        let entry = TimerEntry::Cell(priority, cell());
        match filer.inner.restart(old, delay, entry) {
            Some(filed) => {
                st.arm = Arm::Armed {
                    timer: filer,
                    key: filed.key,
                };
                drop(st);
                timer.inner.wake_for(filed);
            }
            None => {
                drop(st);
                drop(filer);
            }
        }
        drop(retired);
    }

    /// C `epicsTimerCancel` on the cell's timer (`callback.c:421-428`), and
    /// the due mark of a fire whose run has not taken it.
    pub(super) fn cancel(&self) {
        let Some(state) = self.0.get() else {
            return;
        };
        let mut st = self.lock(state);
        st.due = false;
        let armed = std::mem::replace(&mut st.arm, Arm::Idle);
        if let Arm::Armed { timer, key } = &armed {
            timer.inner.cancel(*key);
        }
        drop(st);
        drop(armed);
    }

    /// Whether a fire is due and untaken; taking it clears the mark.
    #[inline]
    pub(super) fn take_due(&self) -> bool {
        self.0
            .get()
            .is_some_and(|state| std::mem::take(&mut self.lock(state).due))
    }

    /// [`take_due`](Self::take_due), but `false` once a start has armed the
    /// cell after the fire; the mark is taken either way.
    pub(super) fn take_due_unless_restarted(&self) -> bool {
        self.0.get().is_some_and(|state| {
            let mut st = self.lock(state);
            std::mem::take(&mut st.due) && matches!(st.arm, Arm::Idle)
        })
    }

    /// The timer thread's half, for entry `seq` just popped from `timer`: if
    /// it is still the cell's arm, retire it and make `request`. An entry a
    /// restart or cancel replaced while it was being popped is not the arm.
    fn fire<'q>(&self, timer: &Inner, seq: u64, request: impl FnOnce() -> Option<Taken<'q>>) {
        let Some(state) = self.0.get() else {
            return;
        };
        // Declared before the guard, so they drop after it, unwinding too:
        // a handle's last drop takes its queue's closures with it, and the
        // worker a taken request recruits runs on this lock.
        let _retired;
        let _taken;
        let mut st = self.lock(state);
        match &st.arm {
            Arm::Armed { timer: t, key } if key.seq == seq && std::ptr::eq(&*t.inner, timer) => {}
            _ => return,
        }
        _retired = std::mem::replace(&mut st.arm, Arm::Idle);
        _taken = st.request(request);
    }

    /// A start of zero delay on `timer`, which is its own fire: the entry
    /// the cell has, if any, comes off its queue, and `request` is made as
    /// [`fire`](Self::fire) makes it, unless `timer` has shut down.
    pub(super) fn fire_now<'q>(
        &self,
        timer: &TimerHandle,
        request: impl FnOnce() -> Option<Taken<'q>>,
    ) {
        // As in `fire`.
        let retired;
        let _taken;
        let mut st = self.lock(self.state());
        retired = std::mem::replace(&mut st.arm, Arm::Idle);
        if let Arm::Armed { timer: t, key } = &retired {
            t.inner.cancel(*key);
        }
        if timer.inner.is_shut_down() {
            return;
        }
        _taken = st.request(request);
    }
}

impl Drop for CellTimer {
    /// A cell dropped armed takes its entry off the queue, rather than
    /// leaving it there until a deadline that may be days away.
    fn drop(&mut self) {
        self.cancel();
    }
}

/// The delayed-callback timer: one thread draining a deadline-ordered queue
/// into the callback executor pool. Port of the `timerQueue` half of
/// `callback.c`.
///
/// Dropping the timer stops and joins its thread.
pub struct DelayedTimer {
    inner: Arc<Inner>,
    worker: Option<JoinHandle<()>>,
}

impl DelayedTimer {
    /// Create a timer that fires callbacks into `sink` (the callback executor
    /// pool). Mirrors `callbackInit`'s single `epicsTimerQueueAllocate`
    /// (`callback.c:300`) whose `notify` routes to `callbackRequest`.
    pub fn new(sink: CallbackHandle) -> Self {
        let inner = Arc::new(Inner {
            state: PriorityInheritanceMutex::new(
                TimerState {
                    queue: TimerQueue::new(),
                    next_seq: 0,
                },
                CMutex::TimerQueue,
            ),
            shutdown: AtomicBool::new(false),
            wake: Event::new(),
            sink,
        });
        let worker_inner = Arc::clone(&inner);
        // Every timed facility in this runtime — `sleep`, `interval`, scan
        // periods, `callbackRequestDelayed` — funnels through the loop below,
        // on this one thread. Losing it stops all of them at once while the IOC
        // goes on serving, so its loss is the one that must never be inferred
        // from work that quietly stops happening — neither after start-up
        // (`run_facility_loop`) nor at start-up (`MandatoryThread`).
        let worker = MandatoryThread::new(
            "cbTimer",
            // callback.c:300 — the delayed-callback queue is allocated with
            // `epicsTimerQueueAllocate(0, epicsThreadPriorityScanHigh)`. That
            // puts the timer above the Low (59) and Medium (64) bands it feeds
            // but just below High (71), matching C: a due deadline preempts
            // ordinary callback work, and a High callback still preempts the
            // timer. Best effort, and only when the RT switch is on
            // (`runtime::task::C_RT_PRIORITY_ENV`).
            ThreadPriority::ScanHigh,
            // C allocates the timer queue's thread with
            // `epicsThreadGetStackSize(epicsThreadStackMedium)`
            // (`libcom/src/timer/timerQueueActive.cpp:48`). This thread only
            // fires expirations onto the callback bands; the arbitrary work
            // runs on those, which are Big.
            crate::runtime::task::StackSizeClass::Medium,
        )
        .spawn(move || {
            run_facility_loop(
                FACILITY,
                || timer_loop(&worker_inner),
                || worker_inner.shut_down(),
            );
        });
        DelayedTimer {
            inner,
            worker: Some(worker),
        }
    }

    /// A cheap, clonable scheduling handle (see [`TimerHandle`]).
    pub fn handle(&self) -> TimerHandle {
        TimerHandle {
            inner: Arc::clone(&self.inner),
        }
    }

    /// Schedule `cb` after `delay` — convenience wrapper over
    /// [`TimerHandle::schedule`] (pool-dispatched deferred work).
    pub fn schedule(&self, delay: Duration, priority: CallbackPriority, cb: Callback) {
        self.inner.schedule(delay, TimerEntry::Pool(priority, cb));
    }
}

impl Drop for DelayedTimer {
    fn drop(&mut self) {
        self.inner.shut_down();
        self.inner.wake.wake();
        if let Some(w) = self.worker.take() {
            let _ = w.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::background::callback_executor::CallbackPool;
    use std::sync::mpsc;

    const T: Duration = Duration::from_secs(5);

    /// `callbackRequestDelayed` with a delay past `Duration`'s range must
    /// file a deadline that never arrives, not unwind the caller.
    /// A caller may pass `Duration::MAX` as its own "no bound", and
    /// `Instant + Duration::MAX` panics.
    #[test]
    fn an_unrepresentable_delay_schedules_instead_of_panicking() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        timer.schedule(Duration::MAX, CallbackPriority::High, Box::new(|| {}));
        assert_eq!(timer.handle().scheduled_count(), 1);
    }

    #[test]
    fn delayed_callback_fires_no_earlier_than_delay() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());

        let delay = Duration::from_millis(80);
        let (tx, rx) = mpsc::channel();
        let start = Instant::now();
        timer.schedule(
            delay,
            CallbackPriority::High,
            Box::new(move || tx.send(Instant::now()).unwrap()),
        );

        let fired_at = rx.recv_timeout(T).unwrap();
        assert!(
            fired_at.duration_since(start) >= delay,
            "callback fired after {:?}, earlier than the {:?} delay",
            fired_at.duration_since(start),
            delay
        );
    }

    #[test]
    fn earlier_deadline_fires_before_later_one() {
        // Invariant: the queue is deadline-ordered, not insertion-ordered.
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let (tx, rx) = mpsc::channel();

        // Schedule the *longer* delay first, then a shorter one.
        let tx_long = tx.clone();
        timer.schedule(
            Duration::from_millis(150),
            CallbackPriority::Medium,
            Box::new(move || tx_long.send("long").unwrap()),
        );
        timer.schedule(
            Duration::from_millis(30),
            CallbackPriority::Medium,
            Box::new(move || tx.send("short").unwrap()),
        );

        assert_eq!(rx.recv_timeout(T).unwrap(), "short");
        assert_eq!(rx.recv_timeout(T).unwrap(), "long");
    }

    /// Boundary: a request that becomes the head while the thread sleeps on a
    /// later one. Unwoken, it would fire at the later deadline.
    #[test]
    fn a_new_head_wakes_a_timer_asleep_on_a_later_one() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        timer.schedule(
            Duration::from_secs(60),
            CallbackPriority::Medium,
            Box::new(|| {}),
        );
        std::thread::sleep(Duration::from_millis(50));
        let (tx, rx) = mpsc::channel();
        timer.schedule(
            Duration::from_millis(10),
            CallbackPriority::Medium,
            Box::new(move || tx.send(()).unwrap()),
        );
        rx.recv_timeout(T)
            .expect("the new head fires at its own deadline, not the 60 s one");
    }

    /// Boundary: a request behind the head. The thread sleeps on the head
    /// deadline, so waking it for this one is a context switch for nothing.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_request_behind_the_head_leaves_the_timer_asleep() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let handle = timer.handle();

        // The timer thread's tid, read on that thread by an inline wake.
        let (tx, rx) = mpsc::channel();
        let key = handle.schedule_wake(
            Duration::ZERO,
            Box::new(move || {
                let link = std::fs::read_link("/proc/thread-self").unwrap();
                tx.send(link.file_name().unwrap().to_owned()).unwrap();
            }),
        );
        let tid = rx.recv_timeout(T).unwrap();
        handle.cancel_wake(key.unwrap());
        let status = format!("/proc/self/task/{}/status", tid.to_str().unwrap());
        let switches = || -> u64 {
            let s = std::fs::read_to_string(&status).unwrap();
            let line = s
                .lines()
                .find_map(|l| l.strip_prefix("voluntary_ctxt_switches:"))
                .unwrap();
            line.trim().parse().unwrap()
        };

        timer.schedule(
            Duration::from_secs(60),
            CallbackPriority::Medium,
            Box::new(|| {}),
        );
        // Parked on the head: the count stops moving.
        let mut before = switches();
        let settle = Instant::now() + T;
        loop {
            std::thread::sleep(Duration::from_millis(20));
            let now = switches();
            if now == before {
                break;
            }
            assert!(Instant::now() < settle, "the timer thread never parked");
            before = now;
        }

        for _ in 0..100 {
            timer.schedule(
                Duration::from_secs(120),
                CallbackPriority::Medium,
                Box::new(|| {}),
            );
        }
        std::thread::sleep(Duration::from_millis(50));
        assert_eq!(
            switches(),
            before,
            "a request behind the head woke the timer thread"
        );
    }

    /// Boundary: a wake that panics. It runs inline on the timer thread, so
    /// before this it took every later deadline in the IOC with it — sleep,
    /// interval, scan periods, `callbackRequestDelayed` — and said nothing.
    #[test]
    fn a_panicking_wake_does_not_stop_the_timer() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let h = timer.handle();

        let _key = h.schedule_wake(
            Duration::from_millis(10),
            Box::new(|| panic!("a waker panicked on the timer thread")),
        );

        let (tx, rx) = mpsc::channel();
        timer.schedule(
            Duration::from_millis(40),
            CallbackPriority::High,
            Box::new(move || tx.send(()).unwrap()),
        );

        assert_eq!(
            rx.recv_timeout(T),
            Ok(()),
            "the deadline after a panicking wake never fired: the timer thread died with it"
        );
    }

    /// Boundary: a caller panics while holding the state lock. With a
    /// `std::sync::Mutex` that poisoned the lock and every later scheduling
    /// path propagated it, so one caller's panic stopped all timed work; the
    /// lock the facility uses now cannot be poisoned, and the panic costs the
    /// lock window and nothing else.
    #[test]
    fn a_panic_under_the_state_lock_still_leaves_the_timer_scheduling() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());

        let inner = Arc::clone(&timer.inner);
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _held = inner.state.lock();
            panic!("unwind out of the lock window");
        }));
        // Taken, not try-locked: the timer thread polls its own queue under
        // this lock, so a `try_lock` here races it. Blocking is the honest
        // probe — a lock the panic leaked never comes back and the test times
        // out instead of flaking.
        drop(timer.inner.state.lock());

        let (tx, rx) = mpsc::channel();
        timer.schedule(
            Duration::from_millis(10),
            CallbackPriority::High,
            Box::new(move || tx.send(()).unwrap()),
        );
        assert_eq!(
            rx.recv_timeout(T),
            Ok(()),
            "a panic under the state lock stopped the timer facility"
        );
    }

    /// Boundary: a wake whose owner loses interest before the deadline. The
    /// queue used to be a `BinaryHeap`, which can only pop its top, so an entry
    /// it held was reachable by nobody and stayed until its deadline — with
    /// everything the callback captured.
    #[test]
    fn cancelling_a_wake_drops_its_entry_before_the_deadline() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let h = timer.handle();

        // An hour out: nothing but cancellation can retire this.
        let key = h
            .schedule_wake(Duration::from_secs(3600), Box::new(|| ()))
            .expect("a live timer must queue the wake");
        assert_eq!(h.scheduled_count(), 1, "the wake was not queued");

        h.cancel_wake(key);
        assert_eq!(
            h.scheduled_count(),
            0,
            "the cancelled wake is still queued and will hold its callback for an hour"
        );
    }

    /// Cancelling twice, or cancelling a wake that already fired, must be a
    /// no-op — the owner cannot know which happened first, so it always calls.
    #[test]
    fn cancelling_an_already_gone_wake_is_a_no_op() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let h = timer.handle();

        let key = h
            .schedule_wake(Duration::from_secs(3600), Box::new(|| ()))
            .expect("a live timer must queue the wake");
        h.cancel_wake(key);
        h.cancel_wake(key);
        assert_eq!(h.scheduled_count(), 0);

        // And one that fired on its own.
        let (tx, rx) = mpsc::channel();
        let fired = h
            .schedule_wake(
                Duration::from_millis(10),
                Box::new(move || tx.send(()).unwrap()),
            )
            .expect("a live timer must queue the wake");
        assert_eq!(rx.recv_timeout(T), Ok(()));
        h.cancel_wake(fired);
        assert_eq!(h.scheduled_count(), 0);
    }

    /// Boundary: cancelling behind the head, then the head itself, which the
    /// queue holds apart from the rest. The entry behind it must take its place.
    #[test]
    fn cancelling_the_head_leaves_the_next_entry_to_fire() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let h = timer.handle();
        let (tx, rx) = mpsc::channel();

        let keys: Vec<WakeKey> = [100, 150, 200]
            .into_iter()
            .map(|ms| {
                let tx = tx.clone();
                h.schedule_wake(
                    Duration::from_millis(ms),
                    Box::new(move || tx.send(ms).unwrap()),
                )
                .expect("a live timer must queue the wake")
            })
            .collect();
        h.cancel_wake(keys[1]);
        h.cancel_wake(keys[0]);
        assert_eq!(h.scheduled_count(), 1);
        assert_eq!(rx.recv_timeout(T), Ok(200));
        assert_eq!(h.scheduled_count(), 0);
        assert!(rx.try_recv().is_err(), "a cancelled wake fired");
    }

    /// The ordering the key encodes is the ordering the queue had: earliest
    /// deadline first, ties in submission order. `BinaryHeap` got that from a
    /// reversed `Ord` on the entry; the map gets it from the key's natural one.
    #[test]
    fn equal_deadlines_fire_in_submission_order() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let (tx, rx) = mpsc::channel();

        for n in 0..4 {
            let tx = tx.clone();
            timer.schedule(
                Duration::from_millis(20),
                CallbackPriority::Medium,
                Box::new(move || tx.send(n).unwrap()),
            );
        }
        let got: Vec<i32> = (0..4).map(|_| rx.recv_timeout(T).unwrap()).collect();
        assert_eq!(got, vec![0, 1, 2, 3]);
    }

    #[test]
    fn schedule_after_shutdown_never_fires() {
        // Boundary: a TimerHandle that outlives the timer must drop late
        // requests silently — the callback must never reach the sink pool.
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let h = timer.handle();
        drop(timer); // sets shutdown, joins the timer thread.

        let (tx, rx) = mpsc::channel::<()>();
        h.schedule(
            Duration::from_millis(0),
            CallbackPriority::High,
            Box::new(move || tx.send(()).unwrap()),
        );
        // The callback (and its `tx`) is dropped synchronously inside
        // schedule()'s shutdown branch — never scheduled, never fired. The
        // receiver therefore sees the sender gone (Disconnected), and never a
        // delivered `()`.
        assert_eq!(
            rx.recv_timeout(fact_budget::FACT_BUDGET),
            Err(mpsc::RecvTimeoutError::Disconnected),
            "a delayed callback fired after shutdown; it must be dropped"
        );
    }

    use crate::runtime::background::callback_executor::{CallbackBody, CallbackCell};
    use std::sync::Mutex;
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

    /// A cell body that reports, from each run, whether that run took a
    /// delayed request's due mark.
    struct Probe {
        me: OnceLock<Weak<CallbackCell<Probe>>>,
        admits: AtomicBool,
        tx: std::sync::Mutex<mpsc::Sender<bool>>,
    }

    impl CallbackBody for Probe {
        fn run(&self) {
            let cell = self.me.get().and_then(Weak::upgrade);
            let due = cell.is_some_and(|cell| cell.take_due());
            self.tx.lock().unwrap().send(due).unwrap();
        }

        fn admits(&self) -> bool {
            self.admits.load(Ordering::SeqCst)
        }
    }

    fn probe() -> (Arc<CallbackCell<Probe>>, mpsc::Receiver<bool>) {
        let (tx, rx) = mpsc::channel();
        let cell = CallbackCell::new(Probe {
            me: OnceLock::new(),
            admits: AtomicBool::new(true),
            tx: std::sync::Mutex::new(tx),
        });
        cell.body().me.set(Arc::downgrade(&cell)).unwrap();
        (cell, rx)
    }

    /// Fire everything due on `handle` now: an inline wake filed after it
    /// fires after it, on the same thread.
    fn drain(handle: &TimerHandle) {
        let (tx, rx) = mpsc::channel();
        let key = handle.schedule_wake(Duration::ZERO, Box::new(move || tx.send(()).unwrap()));
        assert!(key.is_some());
        rx.recv_timeout(T).unwrap();
    }

    /// A marker run on `priority` after every run owed there: the timer
    /// thread fires what is due in deadline order, and the band's one worker
    /// runs its requests in order. A shut-down timer's thread has been
    /// joined and owes nothing.
    fn marker(handle: &TimerHandle, priority: CallbackPriority) -> mpsc::Receiver<()> {
        if !handle.inner.is_shut_down() {
            drain(handle);
        }
        let (tx, rx) = mpsc::channel();
        handle
            .sink()
            .request(priority, Box::new(move || tx.send(()).unwrap()))
            .unwrap();
        rx
    }

    #[derive(Debug)]
    enum Seen<V> {
        Run(V),
        Marker,
    }

    /// Fail if `rx` sees a run before `priority`'s [`marker`].
    fn no_run_before_the_marker<V: std::fmt::Debug>(
        what: &str,
        rx: &mpsc::Receiver<V>,
        handle: &TimerHandle,
        priority: CallbackPriority,
    ) {
        let marker = marker(handle, priority);
        fact_budget::barrier::until(
            what,
            |seen| matches!(seen, Seen::Run(_)),
            |seen| matches!(seen, Seen::Marker),
            |remaining| {
                marker.recv_timeout(remaining).ok()?;
                Some(rx.try_recv().map_or(Seen::Marker, Seen::Run))
            },
        );
    }

    /// The two ways a start fires: on the timer thread at its deadline, and
    /// at once for a zero delay.
    type Fire = fn(&Arc<CallbackCell<Probe>>, &TimerHandle, CallbackPriority);
    const FIRES: [Fire; 2] = [
        |cell, handle, priority| {
            cell.start(handle, priority, Duration::from_secs(60));
            handle.expire_all();
            drain(handle);
        },
        |cell, handle, priority| cell.start(handle, priority, Duration::ZERO),
    ];

    /// Pin `priority`'s only worker until the returned sender drops.
    fn hold_band(pool: &CallbackPool, priority: CallbackPriority) -> mpsc::Sender<()> {
        let (started_tx, started_rx) = mpsc::channel();
        let (gate_tx, gate_rx) = mpsc::channel::<()>();
        pool.request(
            priority,
            Box::new(move || {
                started_tx.send(()).unwrap();
                let _ = gate_rx.recv();
            }),
        )
        .unwrap();
        started_rx.recv_timeout(T).unwrap();
        gate_tx
    }

    /// The timer thread's voluntary context switches, read from procfs.
    #[cfg(target_os = "linux")]
    fn timer_thread_switches(handle: &TimerHandle) -> impl Fn() -> u64 {
        let (tx, rx) = mpsc::channel();
        let key = handle.schedule_wake(
            Duration::ZERO,
            Box::new(move || {
                let link = std::fs::read_link("/proc/thread-self").unwrap();
                tx.send(link.file_name().unwrap().to_owned()).unwrap();
            }),
        );
        let tid = rx.recv_timeout(T).unwrap();
        handle.cancel_wake(key.unwrap());
        let status = format!("/proc/self/task/{}/status", tid.to_str().unwrap());
        move || {
            let s = std::fs::read_to_string(&status).unwrap();
            let line = s
                .lines()
                .find_map(|l| l.strip_prefix("voluntary_ctxt_switches:"))
                .unwrap();
            line.trim().parse().unwrap()
        }
    }

    /// The count once it stops moving: the thread has parked.
    #[cfg(target_os = "linux")]
    fn parked(switches: &impl Fn() -> u64) -> u64 {
        let mut before = switches();
        let settle = Instant::now() + T;
        loop {
            std::thread::sleep(Duration::from_millis(20));
            let now = switches();
            if now == before {
                return now;
            }
            assert!(Instant::now() < settle, "the timer thread never parked");
            before = now;
        }
    }

    #[test]
    fn a_started_cell_runs_once_and_takes_its_due_mark() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let handle = timer.handle();
        let (cell, rx) = probe();
        cell.start(&handle, CallbackPriority::Medium, Duration::from_millis(10));
        assert_eq!(rx.recv_timeout(T), Ok(true));
        no_run_before_the_marker(
            "a started cell ran twice",
            &rx,
            &handle,
            CallbackPriority::Medium,
        );
        assert_eq!(handle.scheduled_count(), 0);
        assert!(!cell.take_due());
    }

    /// Boundary: a start of a pending cell. C restarts the timer the callback
    /// already has (`timer.cpp:65-126`); an entry per start grows the queue
    /// with every re-arm of a delay that is never let pass.
    #[test]
    fn restarting_a_pending_cell_keeps_one_entry() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let handle = timer.handle();
        let (cell, rx) = probe();
        for _ in 0..1000 {
            cell.start(&handle, CallbackPriority::Medium, Duration::from_secs(60));
        }
        assert_eq!(handle.scheduled_count(), 1);
        handle.expire_all();
        assert_eq!(rx.recv_timeout(T), Ok(true));
        no_run_before_the_marker(
            "a restarted arm fired more than once",
            &rx,
            &handle,
            CallbackPriority::Medium,
        );
        assert_eq!(handle.scheduled_count(), 0);
    }

    /// Boundary: a restart that moves the earliest deadline earlier while the
    /// thread sleeps on the old one. Unwoken, it fires a minute late.
    #[test]
    fn restarting_a_cell_earlier_wakes_the_timer() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let handle = timer.handle();
        let (cell, rx) = probe();
        cell.start(&handle, CallbackPriority::Medium, Duration::from_secs(60));
        std::thread::sleep(Duration::from_millis(50));
        cell.start(&handle, CallbackPriority::Medium, Duration::from_millis(10));
        assert_eq!(rx.recv_timeout(T), Ok(true));
    }

    /// Boundary: restarts that do not move the earliest deadline earlier — of
    /// a cell behind the head, and of the head itself to later. The thread
    /// finds a later deadline when the one it sleeps on passes.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_restart_that_keeps_the_earliest_deadline_leaves_the_timer_asleep() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let handle = timer.handle();
        let switches = timer_thread_switches(&handle);
        let (head, _head_rx) = probe();
        let (behind, _behind_rx) = probe();
        head.start(&handle, CallbackPriority::Medium, Duration::from_secs(60));
        behind.start(&handle, CallbackPriority::Medium, Duration::from_secs(120));
        let before = parked(&switches);
        for n in 0..100 {
            behind.start(
                &handle,
                CallbackPriority::Medium,
                Duration::from_secs(120 + n),
            );
            head.start(
                &handle,
                CallbackPriority::Medium,
                Duration::from_secs(60 + n),
            );
        }
        std::thread::sleep(Duration::from_millis(50));
        assert_eq!(switches(), before, "a restart woke the timer thread");
        assert_eq!(handle.scheduled_count(), 2);
    }

    #[test]
    fn cancelling_a_pending_cell_drops_its_entry() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let handle = timer.handle();
        let (cell, _rx) = probe();
        cell.start(&handle, CallbackPriority::Medium, Duration::from_secs(60));
        assert_eq!(handle.scheduled_count(), 1);
        cell.cancel();
        assert_eq!(handle.scheduled_count(), 0);
        assert!(!cell.take_due());
    }

    /// Boundary: a start after the fire and before the run it requested. C's
    /// `notify` has already queued the callback, which runs whatever its
    /// timer does next (`callback.c:404-408`, `timer.cpp:65-126`): that run
    /// is still due, and the restarted entry fires once more.
    #[test]
    fn a_start_after_the_fire_leaves_its_run_due() {
        for fire in FIRES {
            let pool = CallbackPool::with_config(16, 1);
            let timer = DelayedTimer::new(pool.handle());
            let handle = timer.handle();
            let (cell, rx) = probe();
            let gate = hold_band(&pool, CallbackPriority::Low);
            fire(&cell, &handle, CallbackPriority::Low);
            assert!(cell.is_queued(), "the fire requested the cell");
            cell.start(&handle, CallbackPriority::Low, Duration::from_secs(60));
            drop(gate);
            assert_eq!(
                rx.recv_timeout(T),
                Ok(true),
                "the restart took the fired run"
            );
            assert_eq!(handle.scheduled_count(), 1);
            handle.expire_all();
            assert_eq!(rx.recv_timeout(T), Ok(true));
            assert_eq!(handle.scheduled_count(), 0);
        }
    }

    /// Boundary: a cancel after the fire and before the run it requested.
    /// That run finds no due mark, where C's queued callback still runs
    /// (`callback.c:421-428`): a caller cancels to stop the run.
    #[test]
    fn a_cancel_after_the_fire_takes_the_due_mark_from_its_run() {
        for fire in FIRES {
            let pool = CallbackPool::with_config(16, 1);
            let timer = DelayedTimer::new(pool.handle());
            let handle = timer.handle();
            let (cell, rx) = probe();
            let gate = hold_band(&pool, CallbackPriority::Low);
            fire(&cell, &handle, CallbackPriority::Low);
            assert!(cell.is_queued(), "the fire requested the cell");
            cell.cancel();
            drop(gate);
            assert_eq!(rx.recv_timeout(T), Ok(false));
            assert_eq!(handle.scheduled_count(), 0);
        }
    }

    /// Boundary: a start after the fire, for an owner whose start begins a
    /// new wait. `take_due_unless_restarted` finds that fire's mark stale and
    /// takes it; the restarted entry's own fire, and a fire no start came
    /// after, it finds fresh.
    #[test]
    fn a_start_after_the_fire_makes_its_mark_stale() {
        let pool = CallbackPool::with_config(16, 1);
        let timer = DelayedTimer::new(pool.handle());
        let handle = timer.handle();
        let (cell, rx) = probe();
        let gate = hold_band(&pool, CallbackPriority::Low);
        cell.start(&handle, CallbackPriority::Low, Duration::ZERO);
        drain(&handle);
        cell.start(&handle, CallbackPriority::Low, Duration::from_secs(60));
        assert!(
            !cell.take_due_unless_restarted(),
            "the replaced fire is fresh"
        );
        assert!(!cell.take_due(), "the stale mark was left");
        handle.expire_all();
        drain(&handle);
        assert!(
            cell.take_due_unless_restarted(),
            "the restarted fire is stale"
        );
        cell.start(&handle, CallbackPriority::Low, Duration::ZERO);
        drain(&handle);
        assert!(
            cell.take_due_unless_restarted(),
            "an unrestarted fire is stale"
        );
        drop(gate);
        assert_eq!(rx.recv_timeout(T), Ok(false));
    }

    /// Boundary: the fire of an entry a restart or cancel replaced after it
    /// was popped, or of one from another timer. Only the armed entry's fire
    /// requests the cell, once, and its run finds the mark.
    #[test]
    fn only_the_armed_entry_s_fire_requests_the_cell() {
        let pool = CallbackPool::with_config(16, 1);
        let timer = DelayedTimer::new(pool.handle());
        let other = DelayedTimer::new(pool.handle());
        let handle = timer.handle();
        let (cell, rx) = probe();
        let gate = hold_band(&pool, CallbackPriority::Low);
        cell.start(&handle, CallbackPriority::Low, Duration::from_secs(60));
        let seq = handle.scheduled_total() - 1;
        let delayed = CellRun::delayed(&*cell);
        let dyn_cell = Arc::clone(&cell) as Arc<dyn CellRun>;
        let requests = std::cell::Cell::new(0);
        let fire = |timer: &TimerHandle, seq| {
            delayed.fire(&timer.inner, seq, || {
                requests.set(requests.get() + 1);
                handle
                    .sink()
                    .request_dyn_cell(CallbackPriority::Low, &dyn_cell)
                    .ok()
                    .flatten()
            });
        };
        fire(&other.handle(), seq);
        fire(&handle, seq + 1);
        assert_eq!(requests.get(), 0, "a stale entry's fire requested the cell");
        fire(&handle, seq);
        assert_eq!(requests.get(), 1);
        fire(&handle, seq);
        assert_eq!(requests.get(), 1, "one entry fired twice");
        drop(gate);
        assert_eq!(rx.recv_timeout(T), Ok(true));
        no_run_before_the_marker(
            "the armed entry's fire ran the cell twice",
            &rx,
            &handle,
            CallbackPriority::Low,
        );
    }

    /// Boundary: a fire whose request is refused. No run will take its mark,
    /// so a later run requested without a delay must not find it due.
    #[test]
    fn a_refused_fire_leaves_the_cell_idle() {
        for fire in FIRES {
            let pool = CallbackPool::new();
            let timer = DelayedTimer::new(pool.handle());
            let handle = timer.handle();
            let (cell, rx) = probe();
            cell.body().admits.store(false, Ordering::SeqCst);
            fire(&cell, &handle, CallbackPriority::Medium);
            assert!(!cell.is_queued());
            cell.body().admits.store(true, Ordering::SeqCst);
            pool.request_cell(CallbackPriority::Medium, &cell).unwrap();
            assert_eq!(rx.recv_timeout(T), Ok(false));
        }
    }

    /// Boundary: a refused fire of a cell an earlier fire already marked,
    /// whose run is still queued. The mark is that run's.
    #[test]
    fn a_refused_fire_leaves_an_earlier_fire_s_mark() {
        for fire in FIRES {
            let pool = CallbackPool::with_config(16, 1);
            let timer = DelayedTimer::new(pool.handle());
            let handle = timer.handle();
            let (cell, rx) = probe();
            let gate = hold_band(&pool, CallbackPriority::Low);
            fire(&cell, &handle, CallbackPriority::Low);
            assert!(cell.is_queued(), "the fire requested the cell");
            cell.body().admits.store(false, Ordering::SeqCst);
            fire(&cell, &handle, CallbackPriority::Low);
            drop(gate);
            assert_eq!(rx.recv_timeout(T), Ok(true));
            no_run_before_the_marker(
                "a refused fire ran the cell",
                &rx,
                &handle,
                CallbackPriority::Low,
            );
        }
    }

    /// Boundary: a zero delay, which has no deadline for the timer to keep.
    /// The start fires at once and files nothing; the entry an armed cell
    /// had comes off the queue, so the cell runs once.
    #[test]
    fn a_zero_delay_start_fires_without_the_timer() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let handle = timer.handle();
        let (cell, rx) = probe();
        cell.start(&handle, CallbackPriority::Medium, Duration::from_secs(60));
        let filed = handle.scheduled_total();
        cell.start(&handle, CallbackPriority::Medium, Duration::ZERO);
        assert_eq!(handle.scheduled_total(), filed, "a zero delay was filed");
        assert_eq!(handle.scheduled_count(), 0, "the armed entry stayed");
        assert_eq!(rx.recv_timeout(T), Ok(true));
        handle.expire_all();
        no_run_before_the_marker(
            "the armed entry a zero start replaced fired",
            &rx,
            &handle,
            CallbackPriority::Medium,
        );
    }

    /// Boundary: a start on a timer that has shut down, with a delay and
    /// without. Neither runs the cell, and the entry the cell had on a live
    /// timer comes off, as any start's does: C's callback has one timer.
    #[test]
    fn starting_a_cell_on_a_shut_down_timer_starts_nothing() {
        for delay in [Duration::from_millis(1), Duration::ZERO] {
            let pool = CallbackPool::new();
            let dead = DelayedTimer::new(pool.handle());
            let dead_handle = dead.handle();
            drop(dead);
            let timer = DelayedTimer::new(pool.handle());
            let handle = timer.handle();
            let (cell, rx) = probe();
            cell.start(&handle, CallbackPriority::Medium, Duration::from_secs(60));
            cell.start(&dead_handle, CallbackPriority::Medium, delay);
            assert_eq!(dead_handle.scheduled_count(), 0);
            assert_eq!(handle.scheduled_count(), 0, "the live entry stayed");
            no_run_before_the_marker(
                &format!("a {delay:?} start on a shut-down timer ran the cell"),
                &rx,
                &handle,
                CallbackPriority::Medium,
            );
            cell.start(&handle, CallbackPriority::Medium, Duration::from_millis(1));
            assert_eq!(rx.recv_timeout(T), Ok(true));
            no_run_before_the_marker(
                &format!("a {delay:?} start's 1 ms restart ran twice"),
                &rx,
                &handle,
                CallbackPriority::Medium,
            );
        }
    }

    /// Boundary: a start on another timer than the one the cell is armed on.
    /// C's callback has one timer, so its entry moves.
    #[test]
    fn starting_a_cell_on_another_timer_moves_its_entry() {
        let pool = CallbackPool::new();
        let a = DelayedTimer::new(pool.handle());
        let b = DelayedTimer::new(pool.handle());
        let (cell, _rx) = probe();
        cell.start(
            &a.handle(),
            CallbackPriority::Medium,
            Duration::from_secs(60),
        );
        cell.start(
            &b.handle(),
            CallbackPriority::Medium,
            Duration::from_secs(60),
        );
        assert_eq!(a.handle().scheduled_count(), 0);
        assert_eq!(b.handle().scheduled_count(), 1);
    }

    #[test]
    fn dropping_an_armed_cell_removes_its_entry() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let handle = timer.handle();
        let (cell, _rx) = probe();
        cell.start(&handle, CallbackPriority::Medium, Duration::from_secs(60));
        drop(cell);
        assert_eq!(handle.scheduled_count(), 0);
    }

    /// Its first `admits` waits for the verdict the test sends; later ones admit.
    struct Gated {
        me: OnceLock<Weak<CallbackCell<Gated>>>,
        calls: AtomicUsize,
        entered: Mutex<mpsc::Sender<()>>,
        verdict: Mutex<mpsc::Receiver<bool>>,
        ran: Mutex<mpsc::Sender<bool>>,
    }

    impl CallbackBody for Gated {
        fn run(&self) {
            let due = self
                .me
                .get()
                .and_then(Weak::upgrade)
                .is_some_and(|c| c.take_due());
            self.ran.lock().unwrap().send(due).unwrap();
        }
        fn admits(&self) -> bool {
            if self.calls.fetch_add(1, Ordering::SeqCst) == 0 {
                self.entered.lock().unwrap().send(()).unwrap();
                return self.verdict.lock().unwrap().recv().unwrap();
            }
            true
        }
    }

    /// Boundary: a zero start made while a fire's request is being judged.
    /// The fire is refused and the start admitted; the start's run must find
    /// its mark, whichever of the two the cell lets go first.
    #[test]
    fn a_refused_fire_does_not_take_the_mark_an_admitted_zero_start_runs_on() {
        let pool = CallbackPool::with_config(16, 1);
        let timer = DelayedTimer::new(pool.handle());
        let handle = timer.handle();
        let (entered_tx, entered_rx) = mpsc::channel();
        let (verdict_tx, verdict_rx) = mpsc::channel();
        let (ran_tx, ran_rx) = mpsc::channel();
        let cell = CallbackCell::new(Gated {
            me: OnceLock::new(),
            calls: AtomicUsize::new(0),
            entered: Mutex::new(entered_tx),
            verdict: Mutex::new(verdict_rx),
            ran: Mutex::new(ran_tx),
        });
        cell.body().me.set(Arc::downgrade(&cell)).unwrap();
        // The admitted run waits on the band, so it cannot take the mark
        // before the refusal.
        let gate = hold_band(&pool, CallbackPriority::Low);

        // The fire, on the timer thread, waits in `admits`.
        cell.start(&handle, CallbackPriority::Low, Duration::from_secs(60));
        handle.expire_all();
        entered_rx.recv_timeout(T).unwrap();
        // The zero start, while the fire is judged.
        let start = {
            let (c, h) = (Arc::clone(&cell), handle.clone());
            behind_the_fire(&*cell, move || {
                c.start(&h, CallbackPriority::Low, Duration::ZERO)
            })
        };
        verdict_tx.send(false).unwrap();
        start.join().unwrap();
        drain(&handle);
        drop(gate);
        assert_eq!(
            ran_rx.recv_timeout(T),
            Ok(true),
            "the admitted run lost its mark"
        );
        no_run_before_the_marker(
            "the refused fire ran the cell",
            &ran_rx,
            &handle,
            CallbackPriority::Low,
        );
    }

    /// Starts itself again, at zero delay, from its first run.
    struct Again {
        me: OnceLock<Weak<CallbackCell<Again>>>,
        timer: TimerHandle,
        runs: AtomicUsize,
        ran: Mutex<mpsc::Sender<bool>>,
    }

    impl CallbackBody for Again {
        fn run(&self) {
            let cell = self.me.get().and_then(Weak::upgrade).unwrap();
            let due = cell.take_due();
            if self.runs.fetch_add(1, Ordering::SeqCst) == 0 {
                cell.start(&self.timer, CallbackPriority::Low, Duration::ZERO);
            }
            self.ran.lock().unwrap().send(due).unwrap();
        }
    }

    fn again(
        handle: &TimerHandle,
        runs: usize,
    ) -> (Arc<CallbackCell<Again>>, mpsc::Receiver<bool>) {
        let (tx, rx) = mpsc::channel();
        let cell = CallbackCell::new(Again {
            me: OnceLock::new(),
            timer: handle.clone(),
            runs: AtomicUsize::new(runs),
            ran: Mutex::new(tx),
        });
        cell.body().me.set(Arc::downgrade(&cell)).unwrap();
        (cell, rx)
    }

    /// A zero start from the cell's own run requests one more run, which
    /// finds its mark.
    #[test]
    fn a_zero_start_from_its_own_run_runs_again() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let handle = timer.handle();
        let (cell, rx) = again(&handle, 0);
        cell.start(&handle, CallbackPriority::Low, Duration::ZERO);
        assert_eq!(rx.recv_timeout(T), Ok(true));
        assert_eq!(rx.recv_timeout(T), Ok(true));
        no_run_before_the_marker(
            "a zero start from its own run ran more than once more",
            &rx,
            &handle,
            CallbackPriority::Low,
        );
        assert_eq!(handle.scheduled_count(), 0);
    }

    /// Cancel, then a zero start: one run that finds its mark, and no arm
    /// left.
    #[test]
    fn cancel_then_zero_start_leaves_no_arm() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let handle = timer.handle();
        let (cell, rx) = again(&handle, 1);
        cell.start(&handle, CallbackPriority::Low, Duration::from_secs(60));
        cell.cancel();
        cell.start(&handle, CallbackPriority::Low, Duration::ZERO);
        assert_eq!(handle.scheduled_count(), 0);
        assert_eq!(rx.recv_timeout(T), Ok(true));
        handle.expire_all();
        no_run_before_the_marker(
            "the cancelled arm fired",
            &rx,
            &handle,
            CallbackPriority::Low,
        );
    }

    fn gated() -> (
        Arc<CallbackCell<Gated>>,
        mpsc::Receiver<()>,
        mpsc::Sender<bool>,
        mpsc::Receiver<bool>,
    ) {
        let (entered_tx, entered_rx) = mpsc::channel();
        let (verdict_tx, verdict_rx) = mpsc::channel();
        let (ran_tx, ran_rx) = mpsc::channel();
        let cell = CallbackCell::new(Gated {
            me: OnceLock::new(),
            calls: AtomicUsize::new(0),
            entered: Mutex::new(entered_tx),
            verdict: Mutex::new(verdict_rx),
            ran: Mutex::new(ran_tx),
        });
        cell.body().me.set(Arc::downgrade(&cell)).unwrap();
        (cell, entered_rx, verdict_tx, ran_rx)
    }

    fn wait_for(what: &str, fact: impl Fn() -> bool) {
        let by = Instant::now() + fact_budget::FACT_BUDGET;
        while !fact() {
            assert!(Instant::now() < by, "never: {what}");
            std::thread::yield_now();
        }
    }

    /// Run `f` on a thread of its own, once it waits on `cell`'s lock, which
    /// the fire in `admits` holds.
    fn behind_the_fire(
        cell: &dyn CellRun,
        f: impl FnOnce() + Send + 'static,
    ) -> std::thread::JoinHandle<()> {
        let t = std::thread::spawn(f);
        wait_for("a thread waits on the cell's lock", || {
            cell.delayed().waiters() > 0
        });
        t
    }

    /// A cancel while the timer thread's fire is in `admits`.
    #[test]
    fn cancel_during_a_fire_s_request() {
        for verdict in [true, false] {
            let pool = CallbackPool::with_config(16, 1);
            let timer = DelayedTimer::new(pool.handle());
            let handle = timer.handle();
            let (cell, entered, verdict_tx, ran) = gated();
            let gate = hold_band(&pool, CallbackPriority::Low);
            cell.start(&handle, CallbackPriority::Low, Duration::from_secs(60));
            handle.expire_all();
            entered.recv_timeout(T).unwrap();
            let c = Arc::clone(&cell);
            let t = behind_the_fire(&*cell, move || c.cancel());
            verdict_tx.send(verdict).unwrap();
            t.join().unwrap();
            drain(&handle);
            assert_eq!(handle.scheduled_count(), 0);
            drop(gate);
            if verdict {
                // The cancel came after the fire's request: that run is taken.
                assert_eq!(ran.recv_timeout(T), Ok(false), "verdict {verdict}");
            }
            no_run_before_the_marker(
                &format!("verdict {verdict}: extra run"),
                &ran,
                &handle,
                CallbackPriority::Low,
            );
            assert!(!cell.is_queued());
        }
    }

    /// A nonzero start while the fire is in `admits`.
    #[test]
    fn nonzero_start_during_a_fire_s_request() {
        for verdict in [true, false] {
            let pool = CallbackPool::with_config(16, 1);
            let timer = DelayedTimer::new(pool.handle());
            let handle = timer.handle();
            let (cell, entered, verdict_tx, ran) = gated();
            let gate = hold_band(&pool, CallbackPriority::Low);
            cell.start(&handle, CallbackPriority::Low, Duration::from_secs(60));
            handle.expire_all();
            entered.recv_timeout(T).unwrap();
            let (c, h) = (Arc::clone(&cell), handle.clone());
            let t = behind_the_fire(&*cell, move || {
                c.start(&h, CallbackPriority::Low, Duration::from_secs(60))
            });
            verdict_tx.send(verdict).unwrap();
            t.join().unwrap();
            drain(&handle);
            assert_eq!(
                handle.scheduled_count(),
                1,
                "verdict {verdict}: the restart's entry"
            );
            drop(gate);
            if verdict {
                assert_eq!(ran.recv_timeout(T), Ok(true), "verdict {verdict}");
            }
            no_run_before_the_marker(
                &format!("verdict {verdict}: the fire ran the restarted cell twice"),
                &ran,
                &handle,
                CallbackPriority::Low,
            );
            // The restart's own fire runs once and finds its mark.
            handle.expire_all();
            assert_eq!(
                ran.recv_timeout(T),
                Ok(true),
                "verdict {verdict}: restart's fire"
            );
            no_run_before_the_marker(
                &format!("verdict {verdict}: the restart's fire ran twice"),
                &ran,
                &handle,
                CallbackPriority::Low,
            );
            assert_eq!(handle.scheduled_count(), 0);
        }
    }

    /// A zero start while an admitted or refused fire is in `admits`.
    #[test]
    fn zero_start_during_a_fire_s_request() {
        for verdict in [true, false] {
            let pool = CallbackPool::with_config(16, 1);
            let timer = DelayedTimer::new(pool.handle());
            let handle = timer.handle();
            let (cell, entered, verdict_tx, ran) = gated();
            let gate = hold_band(&pool, CallbackPriority::Low);
            cell.start(&handle, CallbackPriority::Low, Duration::from_secs(60));
            handle.expire_all();
            entered.recv_timeout(T).unwrap();
            let (c, h) = (Arc::clone(&cell), handle.clone());
            let t = behind_the_fire(&*cell, move || {
                c.start(&h, CallbackPriority::Low, Duration::ZERO)
            });
            verdict_tx.send(verdict).unwrap();
            t.join().unwrap();
            drain(&handle);
            drop(gate);
            assert_eq!(ran.recv_timeout(T), Ok(true), "verdict {verdict}");
            no_run_before_the_marker(
                &format!("verdict {verdict}: the zero start ran twice"),
                &ran,
                &handle,
                CallbackPriority::Low,
            );
            assert_eq!(handle.scheduled_count(), 0);
        }
    }

    /// The timer shuts down while its fire is in `admits`; a zero and a
    /// nonzero start made meanwhile on the shutting-down timer start nothing.
    #[test]
    fn shutdown_during_a_fire_s_request() {
        for verdict in [true, false] {
            for delay in [Duration::ZERO, Duration::from_millis(1)] {
                let pool = CallbackPool::with_config(16, 1);
                let timer = DelayedTimer::new(pool.handle());
                let handle = timer.handle();
                let (cell, entered, verdict_tx, ran) = gated();
                let gate = hold_band(&pool, CallbackPriority::Low);
                cell.start(&handle, CallbackPriority::Low, Duration::from_secs(60));
                handle.expire_all();
                entered.recv_timeout(T).unwrap();
                let stop = std::thread::spawn(move || drop(timer));
                wait_for("the timer shuts down", || handle.inner.is_shut_down());
                let (c, h) = (Arc::clone(&cell), handle.clone());
                let start =
                    behind_the_fire(&*cell, move || c.start(&h, CallbackPriority::Low, delay));
                verdict_tx.send(verdict).unwrap();
                stop.join().unwrap();
                start.join().unwrap();
                assert_eq!(handle.scheduled_count(), 0, "{verdict} {delay:?}");
                drop(gate);
                if verdict {
                    assert_eq!(ran.recv_timeout(T), Ok(true), "{verdict} {delay:?}");
                }
                no_run_before_the_marker(
                    &format!("{verdict} {delay:?}: a start on the shut-down timer ran"),
                    &ran,
                    &handle,
                    CallbackPriority::Low,
                );
            }
        }
    }

    /// The zero start is in `admits` with the cell locked when the timer
    /// thread pops the entry that start retired (re-keyed by `expire_all`,
    /// so its cancel missed it): the fire finds the arm gone.
    #[test]
    fn a_fire_popped_during_a_zero_start_s_request() {
        for verdict in [true, false] {
            let pool = CallbackPool::with_config(16, 1);
            let timer = DelayedTimer::new(pool.handle());
            let handle = timer.handle();
            let (cell, entered, verdict_tx, ran) = gated();
            let gate = hold_band(&pool, CallbackPriority::Low);
            cell.start(&handle, CallbackPriority::Low, Duration::from_secs(60));
            // Block the timer thread in a wake.
            let (in_tx, in_rx) = mpsc::channel();
            let (go_tx, go_rx) = mpsc::channel::<()>();
            let key = handle.schedule_wake(
                Duration::ZERO,
                Box::new(move || {
                    in_tx.send(()).unwrap();
                    let _ = go_rx.recv();
                }),
            );
            assert!(key.is_some());
            in_rx.recv_timeout(T).unwrap();
            handle.expire_all();
            let (c, h) = (Arc::clone(&cell), handle.clone());
            let start =
                std::thread::spawn(move || c.start(&h, CallbackPriority::Low, Duration::ZERO));
            entered.recv_timeout(T).unwrap();
            drop(go_tx);
            wait_for("the timer thread's fire waits on the cell's lock", || {
                cell.delayed().waiters() > 0
            });
            verdict_tx.send(verdict).unwrap();
            start.join().unwrap();
            drain(&handle);
            assert_eq!(handle.scheduled_count(), 0);
            drop(gate);
            if verdict {
                assert_eq!(ran.recv_timeout(T), Ok(true), "verdict {verdict}");
            }
            no_run_before_the_marker(
                &format!("verdict {verdict}: the retired entry's fire ran the cell"),
                &ran,
                &handle,
                CallbackPriority::Low,
            );
        }
    }

    /// Panics in its first `admits`.
    struct PanickyAdmits {
        me: OnceLock<Weak<CallbackCell<PanickyAdmits>>>,
        calls: AtomicUsize,
        ran: Mutex<mpsc::Sender<bool>>,
    }

    impl CallbackBody for PanickyAdmits {
        fn run(&self) {
            let due = self
                .me
                .get()
                .and_then(Weak::upgrade)
                .is_some_and(|c| c.take_due());
            self.ran.lock().unwrap().send(due).unwrap();
        }
        fn admits(&self) -> bool {
            if self.calls.fetch_add(1, Ordering::SeqCst) == 0 {
                panic!("admits panics");
            }
            true
        }
    }

    /// A fire whose `admits` panics with the cell locked leaves the cell
    /// and the timer usable.
    #[test]
    fn a_panicking_admits_leaves_the_cell_usable() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let handle = timer.handle();
        let (tx, rx) = mpsc::channel();
        let cell = CallbackCell::new(PanickyAdmits {
            me: OnceLock::new(),
            calls: AtomicUsize::new(0),
            ran: Mutex::new(tx),
        });
        cell.body().me.set(Arc::downgrade(&cell)).unwrap();
        cell.start(&handle, CallbackPriority::Low, Duration::from_millis(1));
        drain(&handle);
        std::thread::sleep(Duration::from_millis(20));
        no_run_before_the_marker(
            "a fire whose admits panicked ran the cell",
            &rx,
            &handle,
            CallbackPriority::Low,
        );
        cell.start(&handle, CallbackPriority::Low, Duration::from_millis(1));
        assert_eq!(rx.recv_timeout(T), Ok(true));
        cell.start(&handle, CallbackPriority::Low, Duration::ZERO);
        assert_eq!(rx.recv_timeout(T), Ok(true));
        no_run_before_the_marker(
            "a zero start ran the cell twice",
            &rx,
            &handle,
            CallbackPriority::Low,
        );
    }

    /// Many threads start, zero-start and cancel one cell while its timer
    /// fires: every run that finds a mark is one a fire's request was taken
    /// for, and the cell ends idle with no entry once cancelled.
    #[test]
    fn stress_start_zero_cancel_fire() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let handle = timer.handle();
        let (cell, rx) = probe();
        let stop = Arc::new(AtomicBool::new(false));
        let mut ts = Vec::new();
        for i in 0..6 {
            let (c, h, s) = (Arc::clone(&cell), handle.clone(), Arc::clone(&stop));
            ts.push(std::thread::spawn(move || {
                let mut n = 0u64;
                while !s.load(Ordering::Relaxed) {
                    match (i + n) % 4 {
                        0 => c.start(&h, CallbackPriority::Low, Duration::ZERO),
                        1 => c.start(&h, CallbackPriority::Low, Duration::from_micros(50)),
                        2 => c.start(&h, CallbackPriority::Medium, Duration::from_micros(1)),
                        _ => c.cancel(),
                    }
                    n += 1;
                }
            }));
        }
        // not-a-wait: how long the threads contend; any length is a valid run.
        std::thread::sleep(Duration::from_millis(1500));
        stop.store(true, Ordering::Relaxed);
        for t in ts {
            t.join().unwrap();
        }
        cell.cancel();
        // Let every queued run finish.
        for priority in [CallbackPriority::Low, CallbackPriority::Medium] {
            marker(&handle, priority)
                .recv_timeout(fact_budget::FACT_BUDGET)
                .unwrap();
        }
        rx.try_iter().for_each(drop);
        assert_eq!(handle.scheduled_count(), 0);
        assert!(!cell.is_queued());
        assert!(!cell.take_due());
        // Still usable.
        cell.start(&handle, CallbackPriority::Low, Duration::from_millis(1));
        assert_eq!(rx.recv_timeout(T), Ok(true));
        cell.start(&handle, CallbackPriority::Low, Duration::ZERO);
        assert_eq!(rx.recv_timeout(T), Ok(true));
    }
}
