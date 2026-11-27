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

use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use super::callback_executor::{Callback, CallbackHandle, CallbackPriority};
use super::facility::{run_facility_loop, run_isolated};
use crate::runtime::sync::{CMutex, Event, PriorityInheritanceMutex};
use crate::runtime::task::{MandatoryThread, ThreadPriority};

/// What this facility is called when it has to report something about itself.
const FACILITY: &str = "delayed-callback timer";

/// How a due timer entry is run when its deadline arrives.
enum TimerAction {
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
    Inline,
    /// Hand the callback to the executor pool at this band — C
    /// `callbackRequestDelayed` → `callbackRequest` (`callback.c:404-419`). For
    /// genuine deferred *work* (ODLY watchdog, SDLY reprocess) that must run on a
    /// callback-band worker rather than the timer thread.
    Pool(CallbackPriority),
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

/// One scheduled callback awaiting its deadline. Its deadline and sequence live
/// in the [`WakeKey`] it is filed under.
struct TimerEntry {
    action: TimerAction,
    cb: Callback,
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

        pub(super) fn pop_first(&mut self) -> Option<TimerEntry> {
            // `rest` is empty while `head` is: popping it first costs nothing then.
            let next = self.rest.pop_first();
            std::mem::replace(&mut self.head, next).map(|(_, entry)| entry)
        }

        pub(super) fn remove(&mut self, key: &WakeKey) -> Option<TimerEntry> {
            if self.head.as_ref().is_some_and(|(head, _)| head == key) {
                self.pop_first()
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
    shutdown: bool,
}

struct Inner {
    state: PriorityInheritanceMutex<TimerState>,
    /// C's `epicsEvent` on the timer queue (`timerPrivate.h:161`) — separate
    /// from `state`, which is what leaves `state` free to be the PI one.
    wake: Event,
    sink: CallbackHandle,
}

impl Inner {
    /// Insert a scheduled callback, and wake the timer thread when it is the
    /// new head — the only deadline the thread sleeps on. Port of
    /// `epicsTimerStartDelay`
    /// (`callback.c:418`). Returns the key the entry is filed under, or `None`
    /// when the timer has already shut down and the callback was dropped.
    fn schedule(&self, delay: Duration, action: TimerAction, cb: Callback) -> Option<WakeKey> {
        let deadline = crate::runtime::time::deadline_from_now(delay);
        let mut st = self.state.lock();
        if st.shutdown {
            // Timer thread stopped: match C dropping late delayed requests
            // during shutdown. Drop `cb` (never scheduled or fired) instead of
            // filing it in a queue no worker will ever drain.
            drop(st);
            tracing::trace!(
                target: "epics_base_rs::runtime::delayed_timer",
                "callbackRequestDelayed after shutdown dropped"
            );
            return None;
        }
        let key = WakeKey {
            deadline,
            seq: st.next_seq,
        };
        st.next_seq += 1;
        // C `timer::privateStart` reschedules only for a push at the list
        // head (`timer.cpp:99-126`); behind it, a wake is two context switches.
        let head = st.queue.insert(key, TimerEntry { action, cb });
        drop(st);
        if head {
            self.wake.signal();
        }
        Some(key)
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
        drop(entry);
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
            if st.shutdown {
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
                        st.shutdown || st.queue.first_deadline() != earliest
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
        if let Some(entry) = next {
            match entry.action {
                TimerAction::Inline => {
                    run_isolated(FACILITY, entry.cb);
                }
                TimerAction::Pool(priority) => {
                    let _ = inner.sink.request(priority, entry.cb);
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
        self.inner.schedule(delay, TimerAction::Pool(priority), cb);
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
        self.inner.schedule(delay, TimerAction::Inline, cb)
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
                    shutdown: false,
                },
                CMutex::TimerQueue,
            ),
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
                || worker_inner.state.lock().shutdown = true,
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
        self.inner.schedule(delay, TimerAction::Pool(priority), cb);
    }
}

impl Drop for DelayedTimer {
    fn drop(&mut self) {
        {
            let mut st = self.inner.state.lock();
            st.shutdown = true;
        }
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
            rx.recv_timeout(Duration::from_millis(200)),
            Err(mpsc::RecvTimeoutError::Disconnected),
            "a delayed callback fired after shutdown; it must be dropped"
        );
    }
}
