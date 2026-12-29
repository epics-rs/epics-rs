//! General-purpose callback executor pool — RTEMS-safe port of
//! `modules/database/src/ioc/db/callback.c`.
//!
//! # C parity
//!
//! C `callback.c` runs `NUM_CALLBACK_PRIORITIES == 3` (`callback.h:40`)
//! independent priority bands — `priorityLow`/`priorityMedium`/`priorityHigh`
//! = 0/1/2 (`callback.h:41-43`) — each with its own bounded ring buffer, its
//! own wake-up event, and `callbackThreadsDefault == 1` worker thread(s)
//! (`callback.c:66`, sized by `threadsConfigured`). `callbackRequest`
//! (`callback.c:341`) pushes an `epicsCallback` onto the band's ring and
//! signals the band's event; `callbackTask` (`callback.c:210`) waits on the
//! event, drains the ring, and invokes each callback.
//!
//! This module keeps that structure but with **plain `std` threads and a
//! lock-free band queue** and boxed closures instead of C function pointers,
//! so it carries **no tokio-runtime dependency** and runs on RTEMS
//! (armv7-rtems-eabihf). The OS thread priority per band is applied
//! best-effort via the existing [`apply_to_current_thread`](crate::runtime::task::apply_to_current_thread) abstraction in
//! [`crate::runtime::task`] — this module does **not** duplicate that logic.
//!
//! ## No lock on the band (epics-base PR #996)
//!
//! A band is crossed by every priority in the IOC, so whatever guards it is a
//! priority-inversion site. C guards its ring with `epicsSpin`, which on Linux
//! is a priority-inheriting `pthread_mutex` whenever POSIX thread priority
//! scheduling is available (`osdSpin.c:126`); inheritance bounds the inversion
//! by boosting the holder. This port has nothing to boost on that path: a
//! `callbackRequest` is one CAS onto `callback_queue::BandQueue`'s inbox and
//! owns nothing, so a requester descheduled anywhere in it delays no one,
//! whatever its priority. Inside the band, one worker does briefly own the
//! root it is refilling — see that module for why that window is not an
//! inversion site, and for why the queue is addressed by arena index rather
//! than by pointer.
//!
//! C also signals the band's event on every push (`callback.c:375`) and
//! re-triggers it on every pop that leaves work behind (`callback.c:224`), so
//! a band pays a wake-up per entry whether or not a worker is actually asleep.
//! That is the other half of what epics-base PR #996 attacks, with a wake-up
//! token per worker. Here a push wakes a worker only while one is parked, and
//! the announce/poll pair that makes that safe is in
//! `callback_queue::Parking`.
//!
//! What PR #996 shows is worth taking is the take-all inbox; what it keeps
//! that this does not is the *private* batch. A batch that becomes the
//! property of the worker that took it strands its tail behind one callback
//! that blocks, even while other workers of the band sit idle — two callbacks
//! that have to meet then deadlock, which C's shared ring does not
//! (`a_blocked_callback_does_not_strand_its_neighbours`). The private batch
//! was implemented here, measured against that invariant, and withdrawn; the
//! band now takes the inbox all at once and publishes it to a stack every
//! worker pops from, so an entry becomes a worker's property only as that
//! worker takes it.
//!
//! ## A full band (`callback.c:855-863` as of epics-base PR #996)
//!
//! Whether a band is full is the slot supply's answer and nothing else's
//! (`callback_queue::Pool`): a request that gets no slot, even after taking
//! back the nodes a worker holds, is refused, and the next request is
//! accepted the moment a slot comes back. Only the report is latched: the
//! first refusal since a slot last came back is counted against
//! `queueOverflows` and named on the log, and the rest of that episode are
//! not (`callback_queue::Refused::first`).
//!
//! Older base latches the refusal itself, `cbQueueSet.queueOverflow`, and
//! turns the next `callbackRequest` away on it without attempting a push
//! (`callback.c:365` pre-#996), until a worker pops an entry and clears it
//! (`:227`). That flag is raised *after* the push it failed, so a worker
//! draining the ring in between clears it first and the raise lands on an
//! empty ring — from then on every `callbackRequest` is refused with every
//! slot free, the only writer of the clear is a pop, and a pop needs a push.
//! The band never recovers, and it goes quiet while dead, because the message
//! sits past the gate too. PR #996's latch gates the report alone, and so
//! does this one: raised that late, it silences the next episode's report
//! until a slot comes back, and refuses nothing.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::mem::ManuallyDrop;
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU8, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, LazyLock};
use std::thread::JoinHandle;

use super::callback_queue::{BandQueue, Crew, Parking, Push, ReadyCursor, Returns};
use super::delayed_timer::{CellTimer, TimerHandle};
use super::facility::{run_facility_loop, run_isolated};
use super::future_exec::OwnedTasks;
use crate::runtime::exit::EndWait;
use crate::runtime::sync::UnlistedPriorityInheritanceMutex;
use crate::runtime::task::{MandatoryThread, StackSizeClass, ThreadPriority};

/// A unit of deferred work. The C `epicsCallback` is a function pointer plus
/// user data; the Rust port boxes a `FnOnce` closure that already captures its
/// context.
pub type Callback = Box<dyn FnOnce() + Send + 'static>;

/// Number of callback priority bands — C `NUM_CALLBACK_PRIORITIES`
/// (`callback.h:40`).
pub const NUM_CALLBACK_PRIORITIES: usize = 3;

/// Default per-band ring capacity — C `callbackQueueSize` (`callback.c:51`).
pub const DEFAULT_QUEUE_SIZE: usize = 2000;

/// Default worker threads per band — C `callbackThreadsDefault`
/// (`callback.c:66`).
pub const DEFAULT_THREADS_PER_PRIORITY: usize = 1;

/// The sizing [`CallbackPool::new`] will use — C's `callbackQueueSize`
/// and `callbackQueue[i].threadsConfigured` file-statics
/// (`callback.c:51`, `:60`), which `callbackSetQueueSize` and
/// `callbackParallelThreads` write before `callbackInit` reads them.
///
/// They are module state for the same reason C's are: the pool is built
/// once, from a `OnceLock` initialiser that takes no arguments. The
/// process's own pool reads them when it is first armed, however long it has
/// carried spawned tasks by then. Writing one after that changes nothing,
/// which is why both commands refuse from then on.
static CONFIGURED_QUEUE_SIZE: AtomicUsize = AtomicUsize::new(DEFAULT_QUEUE_SIZE);
static CONFIGURED_THREADS: [AtomicUsize; NUM_CALLBACK_PRIORITIES] = [
    AtomicUsize::new(DEFAULT_THREADS_PER_PRIORITY),
    AtomicUsize::new(DEFAULT_THREADS_PER_PRIORITY),
    AtomicUsize::new(DEFAULT_THREADS_PER_PRIORITY),
];

/// C `callbackSetQueueSize` (`callback.c:101-113`) minus its two
/// diagnostics: the caller owns those, because C prints them from the
/// same function only because C has nowhere else to put them.
///
/// A size of zero or less is the caller's error to report; this clamps
/// to at least 1 so the pool can never be built with an unusable ring.
pub fn set_queue_size(size: usize) {
    CONFIGURED_QUEUE_SIZE.store(size.max(1), Ordering::Relaxed);
}

/// C `callbackParallelThreads(count, prio)` (`callback.c:160-208`) for
/// one band, or for all three when `priority` is `None` — C's
/// `NULL`/`""`/`"*"` case. `count` is clamped to at least 1 exactly as
/// `callback.c:171` does.
pub fn set_parallel_threads(count: usize, priority: Option<CallbackPriority>) {
    let count = count.max(1);
    match priority {
        Some(p) => CONFIGURED_THREADS[p.index()].store(count, Ordering::Relaxed),
        None => {
            for slot in &CONFIGURED_THREADS {
                slot.store(count, Ordering::Relaxed);
            }
        }
    }
}

/// C `epicsThreadGetCPUs()` (`osdThread.c`), the live processor count.
///
/// **Post-pin forward-port: this tracks epics-base HEAD, not R7.0.10.** At
/// the pin (`osdThread.c:1123-1137`) the function is `sysconf` of
/// `_SC_NPROCESSORS_ONLN`, then `_SC_NPROCESSORS_CONF`, then a hardcoded 1
/// — none of which consults the calling thread's CPU affinity mask, so a C
/// IOC pinned to 2 of 64 processors still sizes its callback pool for 64.
/// `556de06ff` ("avoid overreporting available CPUs", 2026-02-06, branch
/// 7.0, in no tag) puts a `sched_getaffinity` + `CPU_COUNT` arm ahead of
/// both `sysconf` calls. `std::thread::available_parallelism` is that
/// behaviour, so this has been carrying the fix rather than the pin.
/// Deliberately kept — reverting onto a number upstream itself calls
/// overreporting buys no parity worth having — and named here because
/// until now it was silent.
///
/// One divergence beyond that forward-port, stated rather than folded into
/// it: `available_parallelism` also clamps to the cgroup CPU quota, which
/// `556de06ff` does not. In a container limited to 2 CPUs with no affinity
/// mask set this returns 2 where even post-`556de06ff` C returns the host
/// count. Same direction as the upstream fix, so it stays.
///
/// Distinct from [`parallel_threads_default`], which is a settable knob
/// merely SEEDED from this. `callbackParallelThreads` reads the two on
/// different arms — a negative count is relative to the processor count,
/// a zero count means the knob (`callback.c:167-170`) — so collapsing
/// them into one accessor makes `var callbackParallelThreadsDefault N`
/// silently move the negative arm too.
pub fn cpu_count() -> i32 {
    std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1) as i32
}

/// C `callbackParallelThreadsDefault` (`callback.c:69`) — the value
/// `callbackParallelThreads(0, ...)` resolves to (`callback.c:170`).
///
/// C declares it `2` and then overwrites it with `epicsThreadGetCPUs()`
/// in `dbIocRegister` (`dbIocRegister.c:638-639`), commented there
/// "Needed before callback system is initialized". That assignment runs
/// during registration, so `2` is never a value an IOC can observe and
/// this seeds the processor count directly rather than reproducing a
/// registration phase that has no counterpart here.
///
/// It is an `iocshVar` (`dbCore.dbd:32`, `variable(...,int)`), so a
/// startup script may write it, and C reads it at the point of use, not
/// at init. `i32` because C's is an `int`: a negative value is writable
/// and reaches `callback.c:171`'s floor, which `usize` could not carry.
static PARALLEL_THREADS_DEFAULT: LazyLock<AtomicI32> =
    LazyLock::new(|| AtomicI32::new(cpu_count()));

/// Read C `callbackParallelThreadsDefault`.
pub fn parallel_threads_default() -> i32 {
    PARALLEL_THREADS_DEFAULT.load(Ordering::Relaxed)
}

/// Write C `callbackParallelThreadsDefault` — the `var` command's setter.
pub fn set_parallel_threads_default(value: i32) {
    PARALLEL_THREADS_DEFAULT.store(value, Ordering::Relaxed);
}

/// Callback priority band — C `priorityLow`/`priorityMedium`/`priorityHigh`
/// (`callback.h:41-43`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum CallbackPriority {
    /// `priorityLow` (0).
    Low,
    /// `priorityMedium` (1).
    Medium,
    /// `priorityHigh` (2).
    High,
}

impl CallbackPriority {
    /// All bands in index order — mirrors the `for (i = 0; i <
    /// NUM_CALLBACK_PRIORITIES; i++)` loops in `callback.c`.
    pub const ALL: [CallbackPriority; NUM_CALLBACK_PRIORITIES] = [
        CallbackPriority::Low,
        CallbackPriority::Medium,
        CallbackPriority::High,
    ];

    /// The `0..3` band index — C `priorityValue` (`callback.c:98`).
    pub fn index(self) -> usize {
        match self {
            CallbackPriority::Low => 0,
            CallbackPriority::Medium => 1,
            CallbackPriority::High => 2,
        }
    }

    /// The band a record's `PRIO` field selects — C `callbackSetPriority`
    /// (`callback.h:91-92`), which copies the record's `menuPriority` index
    /// (`menuPriority.dbd.pod:24-28` — `LOW`/`MEDIUM`/`HIGH` = 0/1/2, the same
    /// three values as `priorityLow`/`priorityMedium`/`priorityHigh`,
    /// `callback.h:41-43`) straight into `CALLBACK.priority`.
    ///
    /// C validates the copied value only when the callback is queued:
    /// `callbackRequest` drops it with "Bad priority" (`callback.c:355-357`)
    /// when it is outside `0..NUM_CALLBACK_PRIORITIES`. Dropping a record's
    /// deferred work loses that cycle outright, so an out-of-range `PRIO`
    /// lands on `Low` here instead — the band a record whose `PRIO` was never
    /// written already has.
    pub fn from_record_prio(prio: i16) -> CallbackPriority {
        match prio {
            1 => CallbackPriority::Medium,
            2 => CallbackPriority::High,
            _ => CallbackPriority::Low,
        }
    }

    /// Worker-thread name prefix — C `threadNamePrefix` (`callback.c:86-88`).
    pub fn name_prefix(self) -> &'static str {
        match self {
            CallbackPriority::Low => "cbLow",
            CallbackPriority::Medium => "cbMedium",
            CallbackPriority::High => "cbHigh",
        }
    }

    /// OS thread priority for this band — C `threadPriority`
    /// (`callback.c:93-97`): `epicsThreadPriorityScanLow - 1`,
    /// `epicsThreadPriorityScanLow + 4`, `epicsThreadPriorityScanHigh + 1`.
    /// Values are derived from [`ThreadPriority`] so the parity link to
    /// `epicsThread.h` stays in one place.
    pub fn os_priority(self) -> ThreadPriority {
        let scan_low = ThreadPriority::ScanLow.value(); // 60 (epicsThread.h:84)
        let scan_high = ThreadPriority::ScanHigh.value(); // 70 (epicsThread.h:85)
        match self {
            CallbackPriority::Low => ThreadPriority::Custom(scan_low - 1),
            CallbackPriority::Medium => ThreadPriority::Custom(scan_low + 4),
            CallbackPriority::High => ThreadPriority::Custom(scan_high + 1),
        }
    }
}

/// Why a request was refused. A refused request never runs, and one answered
/// `Ok` does: C also returns success between `callbackStop` and
/// `callbackCleanup`, for a push onto a ring no worker drains any more
/// (`callback.c:237-284`), which here is [`NotInit`](Self::NotInit).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CallbackError {
    /// The band's ring was full — C `S_db_bufFull` (`callback.c:373`): the
    /// push found every slot of the ring taken.
    QueueFull,
    /// Nothing will run it. The band is not yet armed by `callbackInit` — C
    /// `S_db_notInit` (`callback.c:360-363`) — or was drained by
    /// `callbackStop` or a shutdown, or the cell's body declined the request
    /// ([`CallbackBody::admits`]).
    NotInit,
}

/// C `cbState` (`callback.c:69-71`) for one band, with `callbackStop`'s
/// drain as a state of its own: the low bits of a band's
/// [`PriorityQueue::word`], whose other bits count the requests it was given.
/// It follows the pool's [`pool_state`]: only the pool method that moved
/// that moves it, and a seal ends a drain.
mod band_state {
    /// C `cbRun`.
    pub(super) const RUN: u64 = 0;
    /// Inside `callbackStop`: requests still run, until the band is found
    /// with all it was given run.
    pub(super) const STOPPING: u64 = 1;
    /// C `cbInit`: requests are refused with `S_db_notInit`.
    pub(super) const INIT: u64 = 2;
    /// C `cbStop`, the band drained: requests are refused.
    pub(super) const STOPPED: u64 = 3;
    /// The state's bits of the word.
    pub(super) const MASK: u64 = 3;
    /// The band's workers are told to exit: requests are refused.
    pub(super) const SHUTDOWN: u64 = 4;
    /// Every bit that refuses a request: `INIT`, `STOPPED` and `SHUTDOWN`,
    /// so admitting one is a single test of the word.
    pub(super) const REFUSE: u64 = 6;
    /// One request in the word's count.
    pub(super) const ONE: u64 = 8;
}

/// C `cbState` for the pool, the one gate every move of its bands' state
/// passes, with the bands armed before any `callbackInit` as a state of its
/// own so that only a repeated `callbackInit` warns.
mod pool_state {
    /// C `cbInit`.
    pub(super) const INIT: u8 = 0;
    /// A start, left only once every band runs, so `ARMED` and `RUN` mean
    /// running bands; whoever finds it waits it out. C starts its bands
    /// from `iocInit`'s one thread, here any thread may.
    pub(super) const STARTING: u8 = 1;
    /// The bands run, armed by something that needed them before any
    /// `callbackInit` ran; C starts its bands only in `callbackInit`.
    pub(super) const ARMED: u8 = 2;
    /// C `cbRun`: `callbackInit` has run.
    pub(super) const RUN: u8 = 3;
    /// Inside `callbackStop`, until every band is sealed.
    pub(super) const STOPPING: u8 = 4;
    /// C `cbStop`.
    pub(super) const STOPPED: u8 = 5;
}

/// Test-only: a closure run once on this thread inside a start it holds,
/// and one run once where it finds a start another thread holds.
#[cfg(test)]
mod start_hook {
    use std::cell::Cell;

    type Hook = Cell<Option<Box<dyn FnOnce()>>>;

    thread_local! {
        static INSIDE: Hook = const { Cell::new(None) };
        static WAITING: Hook = const { Cell::new(None) };
    }

    pub(super) fn inside(f: impl FnOnce() + 'static) {
        INSIDE.set(Some(Box::new(f)));
    }

    pub(super) fn waiting(f: impl FnOnce() + 'static) {
        WAITING.set(Some(Box::new(f)));
    }

    pub(super) fn fire_inside() {
        if let Some(f) = INSIDE.take() {
            f();
        }
    }

    pub(super) fn fire_waiting() {
        if let Some(f) = WAITING.take() {
            f();
        }
    }
}

/// Test-only: a closure run once on this thread between a submission's count
/// on its band word and its push.
#[cfg(test)]
mod admit_hook {
    use std::cell::Cell;

    thread_local! {
        static ADMITTED: Cell<Option<Box<dyn FnOnce()>>> = const { Cell::new(None) };
    }

    pub(super) fn set(f: impl FnOnce() + 'static) {
        ADMITTED.set(Some(Box::new(f)));
    }

    pub(super) fn fire() {
        if let Some(f) = ADMITTED.take() {
            f();
        }
    }
}

/// One worker's count of the requests it has run, on a line of its own so
/// the count costs its worker one store and nobody else anything.
#[derive(Default)]
#[repr(align(128))]
struct Finished(AtomicU64);

std::thread_local! {
    /// The band this thread works for, as its queue's address: the one band
    /// whose drain [`CallbackPool::stop`] cannot wait for from here.
    static WORKER_OF: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

pub(crate) fn on_worker() -> bool {
    WORKER_OF.get() != 0
}

/// One FIFO entry of a band.
enum Queued {
    /// A `callbackRequest` — holds one of the ring's `capacity` slots.
    Ring(Callback),
    /// A spawned future's run-queue entry. A task has at most one at a time
    /// (its `SCHEDULED` state is the claim), so these are bounded by the live
    /// task count and take no ring slot: a wake that the ring could reject
    /// would strand a long-lived task forever.
    Task(TaskEntry),
    /// A [`CallbackCell`] request. Like [`Queued::Task`] it takes no ring
    /// slot: the cell's `queued` flag is the claim, so these are bounded by
    /// the live cell count, and a record completion is never refused.
    Cell(CellEntry),
}

/// What a [`CallbackCell`] runs — C `epicsCallback.callback` with its `user`
/// pointer already bound, since the body is the cell's own field.
pub trait CallbackBody: Send + Sync + 'static {
    /// One run of the request. The cell is idle again before this is called,
    /// so a request made from inside it queues the cell once more.
    fn run(&self);

    /// Whether a request of the cell made now is taken, judged as it is made:
    /// for a delayed one, when its timer fires, which is when C's `notify`
    /// calls `callbackRequest` (`callback.c:404-408`). One it declines is
    /// refused with [`CallbackError::NotInit`].
    ///
    /// A fire asks it with the cell's timer state locked, so the fire's due
    /// mark lands with its request. It must not start, cancel or take the
    /// cell, nor wait on a lock the cell's owner holds while doing so.
    fn admits(&self) -> bool {
        true
    }
}

/// A preallocated, re-armable callback request — C's `epicsCallback` in its
/// intrusive form (epics-base `proto/callback-intrusive`): the requester owns
/// it, a request queues the cell itself, and nothing is allocated per request.
///
/// A request while the cell is queued is taken by the run already pending and
/// returns `Ok`, as the prototype does (`callback.c:865-868`). This deviates
/// from released C, where an `epicsCallback` "may be queued multiple times"
/// (`callback.h:108`) and each request runs it once. The cell goes idle just
/// before its body runs (`:635-638`), so a request from the body, or one that
/// arrives while it runs, queues it again. Either way the run sees what the
/// requester wrote before requesting: the claim and the clear are both
/// read-modify-writes of one flag, so every request is ordered against the
/// clear.
pub struct CallbackCell<B> {
    queued: AtomicBool,
    delayed: CellTimer,
    body: B,
}

impl<B: CallbackBody> CallbackCell<B> {
    /// A cell running `body`, idle. Allocated here, once, by its owner.
    pub fn new(body: B) -> Arc<Self> {
        Self::new_cyclic(|_| body)
    }

    /// [`new`](Self::new) for a body that requests its own cell: a run serves
    /// one of its waiting items and requests the next, which goes behind what
    /// the band has queued meanwhile, as each item's own `callbackRequest`
    /// does in C. For a queue without a limit see
    /// [`QueueTurns`](super::QueueTurns).
    pub fn new_cyclic(body: impl FnOnce(&std::sync::Weak<Self>) -> B) -> Arc<Self> {
        Arc::new_cyclic(|cell| CallbackCell {
            queued: AtomicBool::new(false),
            delayed: CellTimer::new(),
            body: body(cell),
        })
    }

    /// C `callbackRequestDelayed` (`callback.c:410-419`): request the cell on
    /// `priority` once `delay` has passed on `timer`. A pending one is
    /// restarted, as `epicsTimerStartDelay` restarts its pending timer
    /// (`timer.cpp:65-126`), so a cell holds one entry however often it is
    /// started, and nothing is allocated per start.
    ///
    /// The run a fire requests finds [`take_due`](Self::take_due) `true`
    /// unless the cell is cancelled first. A start after the fire leaves it
    /// so: C's `notify` has queued the callback by then, and it runs whatever
    /// its timer does next (`callback.c:404-408`).
    ///
    /// A zero delay fires here, on the caller's thread: it has no deadline
    /// for the timer to keep, and the hop through the timer thread is all
    /// the timer would add. A start on a timer that has shut down starts
    /// nothing, whatever its delay.
    pub(crate) fn start(
        self: &Arc<Self>,
        timer: &TimerHandle,
        priority: CallbackPriority,
        delay: std::time::Duration,
    ) {
        if delay.is_zero() {
            self.delayed.fire_now(timer, || {
                timer.sink().request_cell_taken(priority, self).ok()
            });
            return;
        }
        self.delayed.start(timer, priority, delay, || {
            Arc::downgrade(self) as std::sync::Weak<dyn CellRun>
        });
    }

    /// C `callbackCancelDelayed` (`callback.c:421-428`): drop the pending
    /// delayed request. One that fired and whose run has not taken it is
    /// cancelled too: that run finds [`take_due`](Self::take_due) `false`.
    pub fn cancel(&self) {
        self.delayed.cancel();
    }

    /// Whether a delayed request fired and was not cancelled since; `true`
    /// once, to the run the fire requested. The body asks it under the lock
    /// its owner starts and cancels the cell under, so the answer holds for
    /// the rest of the run.
    #[inline]
    pub fn take_due(&self) -> bool {
        self.delayed.take_due()
    }

    /// [`take_due`](Self::take_due) for an owner whose start begins a new
    /// wait, which an expiry fired for the one it replaced must not end:
    /// `false` too once a start has armed the cell after the fire. The mark
    /// is taken either way.
    pub fn take_due_unless_restarted(&self) -> bool {
        self.delayed.take_due_unless_restarted()
    }

    /// The body, for the owner that keeps state in it.
    pub fn body(&self) -> &B {
        &self.body
    }

    /// Whether a run of this cell is pending on a band.
    pub fn is_queued(&self) -> bool {
        self.queued.load(Ordering::Acquire)
    }
}

/// A cell as its band and its timer hold it, type-erased so every body shares
/// one entry.
pub(super) trait CellRun: Send + Sync {
    fn admits(&self) -> bool;
    /// Mark the cell queued; whether it already was.
    fn claim(&self) -> bool;
    fn idle(&self);
    fn run_body(&self);
    fn delayed(&self) -> &CellTimer;
}

impl<B: CallbackBody> CellRun for CallbackCell<B> {
    fn admits(&self) -> bool {
        self.body.admits()
    }

    fn claim(&self) -> bool {
        // A swap, not a compare-exchange: a coalesced request must still
        // write, so the run pending for it acquires what it published.
        self.queued.swap(true, Ordering::AcqRel)
    }

    fn idle(&self) {
        self.queued.swap(false, Ordering::AcqRel);
    }

    fn run_body(&self) {
        self.body.run();
    }

    fn delayed(&self) -> &CellTimer {
        &self.delayed
    }
}

/// A queued cell. Dropped un-run — refused by a band that shut down under it,
/// or left in one that is torn down — it puts the cell back to idle, so a later
/// request is not taken by a run that will never come.
struct CellEntry(Option<Arc<dyn CellRun>>);

impl CellEntry {
    fn run(mut self) {
        if let Some(cell) = self.0.take() {
            cell.idle();
            cell.run_body();
        }
    }
}

impl Drop for CellEntry {
    fn drop(&mut self) {
        if let Some(cell) = self.0.take() {
            cell.idle();
        }
    }
}

/// A [`CallbackCell`] request a run will take. A push owes its band the
/// requester's wake decision (`Parking::recruit`), and dropping this makes it:
/// the holder drops it once it holds no lock the run takes, or the woken
/// worker blocks on that.
pub(super) struct Taken<'a>(Option<(&'a PriorityQueue, Push)>);

impl Drop for Taken<'_> {
    fn drop(&mut self) {
        if let Some((pq, push)) = self.0 {
            pq.recruit(push);
        }
    }
}

/// A spawned task as its band holds it, so a wake queues the task's own `Arc`
/// rather than a closure it would have to allocate.
pub(super) trait Run: Send + Sync {
    /// Poll the task once.
    fn run(self: Arc<Self>);
    /// The entry was dropped without running: the band shut down under it.
    fn cancel_unrun(&self);
}

/// A task's run-queue entry. The task's state stays `SCHEDULED` while the
/// entry exists, so no later wake re-queues it: dropped un-run — queued past
/// shutdown, left in a band that is torn down, refused by an exhausted arena —
/// the entry cancels the task ([`cancel_refused`]), or its handle would never
/// resolve.
pub(super) struct TaskEntry(Option<Arc<dyn Run>>);

impl TaskEntry {
    pub(super) fn new(task: Arc<dyn Run>) -> Self {
        TaskEntry(Some(task))
    }

    fn run(mut self) {
        if let Some(task) = self.0.take() {
            task.run();
        }
    }
}

impl Drop for TaskEntry {
    fn drop(&mut self) {
        if let Some(task) = self.0.take() {
            cancel_refused(task);
        }
    }
}

/// The refused tasks that wait for the cancel in progress; `None` outside one.
type Waiting = Option<VecDeque<Arc<dyn Run>>>;

thread_local! {
    /// This thread's. Without a destructor, so that a cancel made by another
    /// local's destructor still finds it.
    static REFUSED: RefCell<ManuallyDrop<Waiting>> =
        const { RefCell::new(ManuallyDrop::new(None)) };
}

/// Cancel a task whose band dropped its entry, behind the cancel in progress
/// on this thread if there is one: a cancelled task may wake the next as it is
/// dropped, and a chain of them would otherwise nest once per task. So a
/// destructor must not wait for a task that a stopped band refuses it.
#[cold]
fn cancel_refused(task: Arc<dyn Run>) {
    let mut task = Some(task);
    let _ = REFUSED.try_with(|refused| {
        if let Some(waiting) = refused.borrow_mut().as_mut() {
            waiting.extend(task.take());
        }
    });
    if let Some(task) = task {
        cancel_in_turn(move || task.cancel_unrun());
    }
}

/// Run `cancel`, and after it each task refused meanwhile. Inside another
/// `cancel_in_turn` those are left to the outer one.
fn cancel_in_turn(cancel: impl FnOnce()) {
    let outermost = REFUSED.try_with(|refused| {
        let mut refused = refused.borrow_mut();
        let outermost = refused.is_none();
        if outermost {
            **refused = Some(VecDeque::new());
        }
        outermost
    });
    run_isolated(FACILITY, cancel);
    if outermost != Ok(true) {
        return;
    }
    while let Some(task) = next_refused() {
        run_isolated(FACILITY, move || task.cancel_unrun());
    }
}

/// The next task to cancel; the turn is over when there is none.
fn next_refused() -> Option<Arc<dyn Run>> {
    REFUSED.with_borrow_mut(|refused| {
        let next = refused.as_mut().and_then(VecDeque::pop_front);
        if next.is_none() {
            **refused = None;
        }
        next
    })
}

/// One priority band: a bounded lock-free FIFO plus the park slots its workers
/// sleep in. Mirrors C `cbQueueSet` (`callback.c:53-62`).
struct PriorityQueue {
    queue: BandQueue<Queued>,
    /// The deepest the ring has been since the last reset — C
    /// `epicsRingPointerGetHighWaterMark`, which `callbackQueueShow` reports
    /// and `callbackQueueStatus(reset=1)` clears (`callback.c:115-139`). Not
    /// derivable after the fact, so it is latched on the pushes that deepen
    /// the ring; a push that does not deepen it only reads.
    high_water: AtomicUsize,
    /// C `cbQueueSet.queueOverflows` — lifetime overflow count
    /// (`callback.c:57`).
    overflows: AtomicU64,
    /// The band's [`band_state`] and shutdown bit and, above them, the
    /// entries taken onto the band, requests and task entries alike — counted
    /// before the push and given back when the push is refused or coalesced.
    /// One word, so no request is counted once the band is `STOPPED`, the
    /// band is `STOPPED` only with every counted entry run, and an entry
    /// counted before `SHUTDOWN` runs before the workers exit.
    word: AtomicU64,
    /// What each worker has run of them; the count equal to their sum is a
    /// drained band.
    finished: Crew<Finished>,
    /// A worker's loop unwound, maybe holding a request it never counts as
    /// run: the rest exit on an empty band instead of on the count.
    lost: AtomicBool,
    /// C `cbQueueSet.semWakeUp` (`callback.c:54`), as one park slot per
    /// worker. Cache-line aligned, and kept out of `used`'s line — see
    /// `callback_queue::Parking`.
    parking: Parking,
    /// The spawned futures parked on this band.
    tasks: OwnedTasks,
    /// Test-only: run by a worker, with its ordinal, once its poll has ended
    /// its park and before it says that it is awake.
    #[cfg(test)]
    leaving: std::sync::OnceLock<Box<dyn Fn(usize) + Send + Sync>>,
}

impl PriorityQueue {
    fn new(capacity: usize, workers: usize, state: u64) -> Self {
        PriorityQueue {
            queue: BandQueue::new(capacity, workers),
            high_water: AtomicUsize::new(0),
            overflows: AtomicU64::new(0),
            word: AtomicU64::new(state),
            finished: Crew::new(workers),
            lost: AtomicBool::new(false),
            parking: Parking::new(workers),
            tasks: OwnedTasks::new(),
            #[cfg(test)]
            leaving: std::sync::OnceLock::new(),
        }
    }

    #[cfg(test)]
    fn leaving_park(&self, slot: usize) {
        if let Some(f) = self.leaving.get() {
            f(slot);
        }
    }

    /// Size a band made with no ring and one worker, which runs meanwhile.
    fn open(&self, capacity: usize, workers: usize) {
        self.finished.widen(workers);
        self.parking.widen(workers);
        self.queue.open(capacity, workers);
    }

    /// The band's answer to a request. An admitted one is counted here, and
    /// neither [`Self::seal`] nor [`Self::may_exit`] lets the band go before
    /// every count has run or been given back.
    #[inline]
    fn admit(&self, name: &str) -> Result<(), CallbackError> {
        // One RMW counts the request and reads the state it was counted in.
        // The count never carries into the low bits, and a count given back
        // only delays a seal, which needs every count run.
        let word = self.word.fetch_add(band_state::ONE, Ordering::AcqRel);
        if word & band_state::REFUSE == 0 {
            return Ok(());
        }
        Err(self.refuse(name, word))
    }

    /// [`Self::admit`]'s refusal, its count given back.
    #[cold]
    fn refuse(&self, name: &str, word: u64) -> CallbackError {
        self.unadmit();
        if word & band_state::MASK == band_state::INIT {
            tracing::error!(
                target: "epics_base_rs::runtime::callback",
                band = name,
                "callbackRequest: ERROR Callbacks not initialized"
            );
        } else {
            // Expected of a teardown, where the delayed timer or another
            // band's callback may still request: the answer is enough.
            tracing::trace!(
                target: "epics_base_rs::runtime::callback",
                band = name,
                "callbackRequest refused: the band has stopped"
            );
        }
        CallbackError::NotInit
    }

    /// The band's workers may exit: told to, with every count on the word run
    /// or given back — or, with a worker lost, with nothing queued.
    fn may_exit(&self) -> bool {
        let word = self.word.load(Ordering::SeqCst);
        if word & band_state::SHUTDOWN == 0 {
            return false;
        }
        if self.lost.load(Ordering::Acquire) {
            return self.queue.is_empty();
        }
        word / band_state::ONE == self.runs()
    }

    /// Give back the count of an entry the band did not keep — refused, full
    /// or coalesced. Past `SHUTDOWN` a worker may be parked on it.
    fn unadmit(&self) {
        if self.word.fetch_sub(band_state::ONE, Ordering::AcqRel) & band_state::SHUTDOWN != 0 {
            self.parking.wake_all();
        }
    }

    /// Move the band from state `from` to `to`, keeping its count; `false`
    /// when it was not in `from`.
    fn transition(&self, from: u64, to: u64) -> bool {
        let mut word = self.word.load(Ordering::Acquire);
        while word & band_state::MASK == from {
            match self.word.compare_exchange_weak(
                word,
                (word & !band_state::MASK) | to,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => return true,
                Err(now) => word = now,
            }
        }
        false
    }

    #[cfg(test)]
    fn state(&self) -> u64 {
        self.word.load(Ordering::Acquire) & band_state::MASK
    }

    /// Worker `slot` ran one entry.
    fn finish(&self, slot: usize) {
        let count = &self.finished[slot].0;
        count.store(count.load(Ordering::Relaxed) + 1, Ordering::Release);
    }

    /// The entries the band's workers have run.
    fn runs(&self) -> u64 {
        self.finished
            .iter()
            .map(|f| f.0.load(Ordering::Acquire))
            .sum()
    }

    /// Every request the band was given before this call has run. The
    /// finishes are read first, so one counted since is never among them.
    fn drained(&self) -> bool {
        let finished = self.runs() * band_state::ONE;
        self.word.load(Ordering::Acquire) & !(band_state::ONE - 1) == finished
    }

    /// `STOPPING` to `STOPPED`, if every request the band was given has
    /// run; true once the band is `STOPPED`, whoever sealed it. The finishes
    /// are read first: a request made from a callback is counted before that
    /// callback's finish, so it is seen with it; one counted after the read
    /// fails the exchange.
    fn seal(&self) -> bool {
        match self.word.load(Ordering::Acquire) & band_state::MASK {
            band_state::STOPPING => {}
            state => return state == band_state::STOPPED,
        }
        let draining = (self.runs() * band_state::ONE) | band_state::STOPPING;
        let mut word = self.word.load(Ordering::Acquire);
        while word & !band_state::SHUTDOWN == draining {
            match self.word.compare_exchange_weak(
                word,
                (word & !band_state::MASK) | band_state::STOPPED,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => return true,
                Err(now) => word = now,
            }
        }
        word & band_state::MASK == band_state::STOPPED
    }

    /// Deepen the high-water mark if `depth` — the ring's depth as the push
    /// that just succeeded saw it — is the deepest yet.
    ///
    /// In the steady state one relaxed load: the mark only moves while the
    /// ring is reaching depths it has not reached since the last reset. The
    /// depth is the pusher's own, not a load, because by now the entry may
    /// already have run.
    fn deepen_high_water(&self, depth: usize) {
        if depth > self.high_water.load(Ordering::Relaxed) {
            self.high_water.fetch_max(depth, Ordering::AcqRel);
        }
    }

    /// Count the full band and name it, once per episode: only for the
    /// first refusal since a ring slot last came back (`Refused::first`), as
    /// PR #996 reports it (`callback.c:855-863`) and the ring buffer code did
    /// before it. A band saturated for a second by a 1 kHz producer reports
    /// once, not a thousand times: `numOverflow` counts the times it filled.
    fn report_full(&self, name: &str) {
        self.overflows.fetch_add(1, Ordering::Relaxed);
        // `fullMessage[priority]`.
        tracing::error!(
            target: "epics_base_rs::runtime::callback",
            band = name,
            "callbackRequest: ERROR {} ring buffer full",
            name
        );
    }

    /// The wake decision a landed push owes the band — `Parking::recruit`.
    fn recruit(&self, push: Push) {
        self.parking.recruit(push, || self.queue.inbox_stalled());
    }

    /// Port of `callbackRequest` for a single band (`callback.c:341-377`).
    fn request(&self, name: &str, cb: Callback) -> Result<(), CallbackError> {
        self.admit(name)?;
        #[cfg(test)]
        admit_hook::fire();
        // callback.c:869-891 — the push's own CAS says whether it began the
        // batch or joined one (`BandQueue::publish`).
        let depth = match self
            .queue
            .push_ring(Queued::Ring(cb), |push| self.recruit(push))
        {
            Ok(depth) => depth,
            // No ring slot was free: the band is full, the one place that
            // decides it. Dropping the entry deallocates the callback that
            // was never queued.
            Err(refused) => {
                drop(refused.value);
                self.unadmit();
                if refused.first {
                    self.report_full(name);
                }
                return Err(CallbackError::QueueFull);
            }
        };
        self.deepen_high_water(depth);
        Ok(())
    }

    /// [`Self::request`] for a [`CallbackCell`], queued on the run-queue
    /// supply ([`Queued::Cell`]). Never refused for a full band: C loses a
    /// full ring's request (`callback.c:367-373`), and with it a record's
    /// completion; a cell already queued is taken by the run pending for it
    /// (`callback.c:865-868`, intrusive form).
    fn request_cell<C: CellRun + ?Sized>(
        &self,
        name: &str,
        cell: &C,
        entry: impl FnOnce() -> Arc<dyn CellRun>,
    ) -> Result<Taken<'_>, CallbackError> {
        if !cell.admits() {
            return Err(CallbackError::NotInit);
        }
        self.admit(name)?;
        if cell.claim() {
            self.unadmit();
            return Ok(Taken(None));
        }
        let entry = Queued::Cell(CellEntry(Some(entry())));
        let mut owed = None;
        if let Err(entry) = self.queue.push_task(entry, |push| owed = Some(push)) {
            // Only reachable with the whole 4 G index space queued; dropping
            // the entry idles the cell.
            drop(entry);
            self.unadmit();
            tracing::error!(
                target: "epics_base_rs::runtime::callback",
                band = name,
                "callback band queue arena exhausted; cell request refused"
            );
            return Err(CallbackError::QueueFull);
        }
        Ok(Taken(owed.map(|push| (self, push))))
    }

    /// Queue a spawned future's run-queue entry. Never refused for capacity —
    /// see [`Queued::Task`]. After shutdown `entry` is dropped un-run, which
    /// is how the task learns it was cancelled. Counted on the word until a
    /// worker runs it, as a request is, so `SHUTDOWN` either refuses the
    /// entry or keeps a worker for it.
    fn schedule_task(&self, entry: TaskEntry) {
        if self.word.fetch_add(band_state::ONE, Ordering::AcqRel) & band_state::SHUTDOWN != 0 {
            self.unadmit();
            return;
        }
        #[cfg(test)]
        admit_hook::fire();
        if let Err(entry) = self
            .queue
            .push_task(Queued::Task(entry), |push| self.recruit(push))
        {
            // Only reachable with the whole 4 G index space queued; dropping
            // the entry finalizes its task rather than stranding it.
            drop(entry);
            self.unadmit();
            tracing::error!(
                target: "epics_base_rs::runtime::callback",
                "callback band queue arena exhausted; task entry dropped"
            );
        }
    }

    /// C `callbackQueueStatus` for one band (`callback.c:115-139`):
    /// sample size/used/high-water/overflows, then reset the high-water mark
    /// when asked — in that order, as C does, so the row reports the mark the
    /// reset is about to drop.
    ///
    /// A reset leaves the mark at the entries still queued, not at zero:
    /// `epicsRingPointerResetHighWaterMark` is
    /// `highWaterMark = getUsedNoLock()` (`epicsRingPointer.h:339-343`). The
    /// mark is the deepest the ring has been *since the reset*, and the ring
    /// is already that deep at the moment the reset happens.
    fn stats(&self, reset: bool) -> CallbackQueueStats {
        // `used` and the mark are two words, so a row is sampled until they
        // agree — a push raises `used` before the mark and would otherwise be
        // caught between the two, reporting a mark below the depth. The retry
        // is on this side because it is `callbackQueueStatus`, run from iocsh,
        // and the alternative is a CAS loop on every request.
        let (used, mark) = loop {
            let used = self.queue.ring_used();
            let mark = self.high_water.load(Ordering::Acquire);
            if mark >= used {
                if !reset {
                    break (used, mark);
                }
                // The mark the reset drops is the one reported, and the one it
                // installs is the depth the ring is at right now
                // (`epicsRingPointer.h:339-343`).
                if self
                    .high_water
                    .compare_exchange_weak(mark, used, Ordering::AcqRel, Ordering::Acquire)
                    .is_ok()
                {
                    break (used, mark);
                }
            }
        };
        CallbackQueueStats {
            size: self.queue.capacity(),
            num_used: used,
            max_used: mark,
            num_overflow: self.overflows.load(Ordering::Relaxed),
        }
    }

    /// Lifetime overflow count — C `queueOverflows` (`callback.c:57`).
    fn overflow_count(&self) -> u64 {
        self.overflows.load(Ordering::Relaxed)
    }

    /// Every worker of this band is parked and the band holds nothing —
    /// queued, running, or run and not yet given back. C `testCallbackIdle`
    /// (`callback.c:1038-1060`) asks the same of the worker states, `nAwake`,
    /// the sleeper bits and the in-use count; here a parked worker IS a
    /// sleeper and a running one is not, so the two loads answer all of it.
    ///
    /// Read in this order: the sleeper count last, so a worker that has just
    /// taken an entry out of the ring cannot be counted asleep against a ring
    /// reading that already excludes its entry.
    #[cfg(test)]
    fn is_idle(&self) -> bool {
        let empty = self.queue.is_empty() && self.queue.ring_used() == 0;
        empty && self.parking.sleepers() == self.parking.workers()
    }

    /// Stop the band and wake every worker so each re-tests its exit
    /// condition, then cancel the futures parked on it. Idempotent.
    fn request_shutdown(&self) {
        self.word.fetch_or(band_state::SHUTDOWN, Ordering::SeqCst);
        self.parking.wake_all();
        cancel_in_turn(|| self.tasks.close());
    }

    /// A worker's loop unwound: shut the band down, its drain no longer
    /// countable.
    fn lose(&self) {
        self.lost.store(true, Ordering::Release);
        self.request_shutdown();
    }
}

/// One band's row of C's `callbackQueueStats` (`callback.h`), as
/// `callbackQueueShow` prints it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CallbackQueueStats {
    /// Ring capacity — C `stats.size`.
    pub size: usize,
    /// Entries **in use** right now — C `stats.numUsed`
    /// (`callback.h:79-83`): waiting, or handed to a callback and not yet
    /// given back, because a worker of a multi-worker band returns its
    /// nodes in batches (`callback_queue::return_batch`). A request that
    /// finds none free takes those back, so the band is full when `size`
    /// requests are waiting. A one-worker band — the
    /// `callbackParallelThreads` default — returns each node as it dequeues
    /// it, so there the count is exactly the entries waiting.
    pub num_used: usize,
    /// Deepest the ring has been since the last reset — C `stats.maxUsed`.
    pub max_used: usize,
    /// Lifetime overflow count — C `stats.numOverflow`.
    pub num_overflow: u64,
}

/// What this facility is called when it has to report something about itself.
pub(super) const FACILITY: &str = "callback band";

/// Run one worker of one band, with the band's own answer to whether its
/// workers chain the nodes they have run ([`BandQueue::returns`]) decided here
/// and nowhere else: the chain handle and the loop that fills it are picked
/// together, so a worker cannot run a loop that disagrees with its handle.
/// Decided again when the band has been widened under its first worker.
fn worker_loop(pq: &PriorityQueue, slot: usize) {
    loop {
        // callback.c:618-620 — the nodes this worker has run and not yet given
        // back. Holding the handle is what guarantees they are given back.
        let returns = pq.queue.returns(slot);
        let done = if returns.is_batched() {
            drain_band::<true>(pq, slot, returns)
        } else {
            drain_band::<false>(pq, slot, returns)
        };
        if done {
            return;
        }
    }
}

/// C `callbackTask` (`callback.c:210-235`) for one worker of one band.
/// `slot` is the worker's ordinal within the band — its park slot.
///
/// `BATCHED` is the band's chain decision made constant, so the band that does
/// not chain pays nothing for the one that does: threading it through as a
/// runtime field instead costs a single worker's drain 11% (62.5 → 67.7 ns per
/// entry on this box), which is more than chaining ever saved it.
///
/// `true` when the worker is to exit, `false` when the band has outgrown
/// `returns`.
fn drain_band<const BATCHED: bool>(
    pq: &PriorityQueue,
    slot: usize,
    mut returns: Returns<'_, Queued>,
) -> bool {
    let parked = pq.parking.waiter(slot);
    // callback.c:617 — the root as this worker last left it.
    let mut at = ReadyCursor::new();
    let mut owes_wake = false;
    loop {
        // callback.c:223 — take the next entry.
        let Some(popped) = pq.queue.pop_into::<BATCHED>(&mut returns, &mut at) else {
            // callback.c:220-221 — nothing to run: exit if the band has
            // stopped and is drained, otherwise sleep until a push arrives.
            // callback.c:662-668 — give the slots back before sleeping, so a
            // band that has caught up is holding none of its ring.
            returns.flush();
            // callback.c:217-226 — inside `callbackStop` a band is drained
            // when its worker finds it empty. Left to `stop`'s polling, a
            // steady requester could keep every sampled instant short of it.
            pq.seal();
            if pq.may_exit() {
                // The run that settled the count woke nobody, and a co-worker
                // may be parked on it.
                pq.parking.wake_all();
                return true;
            }
            if returns.is_outgrown() {
                return false;
            }
            owes_wake = parked.park_until(|| {
                let ready = !pq.queue.is_empty() || pq.may_exit();
                #[cfg(test)]
                if ready {
                    pq.leaving_park(slot);
                }
                ready
            });
            // callback.c:695 — a sleep makes the carried root worthless: every
            // entry this worker could have taken from it was taken by whoever
            // emptied the band, so the next pop starts from a fresh read
            // rather than from a word whose compare-exchange can only fail.
            at = ReadyCursor::new();
            continue;
        };
        // callback.c:638-640 — a pop that leaves work behind wakes a sleeper,
        // so a second worker is not left asleep beside a queue that is not
        // empty. Spreading a taken batch is the workers' job (see `Parking`),
        // and this is where they do it. The answer comes out of the pop's own
        // CAS (`Popped::more`): reading the roots again here instead costs a
        // drain 7% at four workers and 11% at two.
        if popped.more {
            pq.parking.wake_one();
        }
        // The claim this worker's park ended on may have been for an entry
        // still in the inbox, which `more` does not speak of. A second wake
        // and not the same one: `more`'s goes to an entry in `ready`.
        if std::mem::take(&mut owes_wake) && !pq.queue.is_empty() {
            pq.parking.wake_one();
        }
        // callback.c:228 — run the callback owning no band state.
        pq.parking.in_callback(slot, true);
        match popped.value {
            Queued::Ring(cb) => run_isolated(FACILITY, cb),
            Queued::Task(entry) => run_isolated(FACILITY, move || entry.run()),
            Queued::Cell(entry) => run_isolated(FACILITY, move || entry.run()),
        };
        pq.parking.in_callback(slot, false);
        pq.finish(slot);
    }
}

/// Cheap, clonable submission side of a [`CallbackPool`] — the seam route for
/// RTEMS synchronous-tail hand-offs (increment W3a, decision A2). Holds only
/// `Arc`s to the bands, so cloning is free and it can be handed to the delayed
/// timer, scanOnce worker, and future engine wiring.
#[derive(Clone)]
pub struct CallbackHandle {
    queues: [Arc<PriorityQueue>; NUM_CALLBACK_PRIORITIES],
}

impl CallbackHandle {
    /// Enqueue `cb` on `priority` — port of `callbackRequest`
    /// (`callback.c:341`). Returns immediately: `Ok` when a band worker will
    /// run the callback, or why none will.
    pub fn request(&self, priority: CallbackPriority, cb: Callback) -> Result<(), CallbackError> {
        let pq = &self.queues[priority.index()];
        pq.request(priority.name_prefix(), cb)
    }

    /// Queue `cell` on `priority` — `callbackRequest` of a requester-owned
    /// `epicsCallback`. Allocates nothing, and takes no ring slot, so a full
    /// band never refuses it: `Err` is [`CallbackError::NotInit`]. See
    /// [`CallbackCell`].
    pub fn request_cell<B: CallbackBody>(
        &self,
        priority: CallbackPriority,
        cell: &Arc<CallbackCell<B>>,
    ) -> Result<(), CallbackError> {
        self.request_cell_taken(priority, cell).map(drop)
    }

    /// [`Self::request_cell`], with the wake it owes the band.
    fn request_cell_taken<B: CallbackBody>(
        &self,
        priority: CallbackPriority,
        cell: &Arc<CallbackCell<B>>,
    ) -> Result<Taken<'_>, CallbackError> {
        self.queues[priority.index()].request_cell(priority.name_prefix(), &**cell, || {
            Arc::clone(cell) as Arc<dyn CellRun>
        })
    }

    /// [`Self::request_cell_taken`] for the cell a delayed request fired.
    pub(super) fn request_dyn_cell(
        &self,
        priority: CallbackPriority,
        cell: &Arc<dyn CellRun>,
    ) -> Result<Taken<'_>, CallbackError> {
        self.queues[priority.index()]
            .request_cell(priority.name_prefix(), &**cell, || Arc::clone(cell))
    }

    /// Queue a spawned future's run-queue entry on `priority`. Unlike
    /// [`request`](Self::request) this cannot fail: the entry takes no ring
    /// slot. The caller guarantees at most one such entry per task.
    pub(super) fn schedule_task(&self, priority: CallbackPriority, entry: TaskEntry) {
        self.queues[priority.index()].schedule_task(entry);
    }

    /// The list that holds a future parked on `priority`.
    pub(super) fn owned_tasks(&self, priority: CallbackPriority) -> &OwnedTasks {
        &self.queues[priority.index()].tasks
    }

    /// Lifetime overflow count for a band — C `queueOverflows`
    /// (`callback.c:57`).
    pub fn overflow_count(&self, priority: CallbackPriority) -> u64 {
        self.queues[priority.index()].overflow_count()
    }

    /// One band's `callbackQueueStatus` row (`callback.c:115-139`);
    /// `reset` clears the high-water mark, as C's does.
    pub fn stats(&self, priority: CallbackPriority, reset: bool) -> CallbackQueueStats {
        self.queues[priority.index()].stats(reset)
    }
}

impl std::fmt::Debug for CallbackHandle {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CallbackHandle").finish_non_exhaustive()
    }
}

/// The callback executor pool: three independent priority bands, each with its
/// own bounded ring and worker thread(s). Port of the `callbackQueue[]` +
/// `callbackTask` machinery in `callback.c`.
///
/// Dropping the pool shuts every band down and joins its workers (parity with
/// `callbackStop`/`callbackCleanup`, `callback.c:237-284`).
pub struct CallbackPool {
    queues: [Arc<PriorityQueue>; NUM_CALLBACK_PRIORITIES],
    /// The pool's [`pool_state`].
    state: AtomicU8,
    /// Held by the one thread in [`pool_state::STARTING`] or in
    /// [`Self::cleanup`]'s band move; waiting out a start is taking it.
    workers: UnlistedPriorityInheritanceMutex<Vec<JoinHandle<()>>>,
}

#[cfg(test)]
impl CallbackPool {
    /// Every band of the pool is idle — see [`PriorityQueue::is_idle`].
    fn is_idle(&self) -> bool {
        self.queues.iter().all(|pq| pq.is_idle())
    }
}

impl CallbackPool {
    /// Build a pool with the C defaults: `callbackQueueSize` capacity per band
    /// (`callback.c:51`) and `callbackThreadsDefault` worker(s) per band
    /// (`callback.c:66`).
    pub fn new() -> Self {
        Self::with_per_priority_config(
            CONFIGURED_QUEUE_SIZE.load(Ordering::Relaxed),
            CallbackPriority::ALL.map(|p| CONFIGURED_THREADS[p.index()].load(Ordering::Relaxed)),
        )
    }

    /// Build a pool with an explicit ring capacity and worker count per band.
    /// `threads_per_priority` is clamped to at least 1 (C `callbackParallelThreads`
    /// forces `count >= 1`, `callback.c:171`).
    pub fn with_config(queue_size: usize, threads_per_priority: usize) -> Self {
        Self::with_per_priority_config(queue_size, [threads_per_priority; NUM_CALLBACK_PRIORITIES])
    }

    /// Build a pool whose bands may carry DIFFERENT worker counts — C
    /// `callbackQueue[i].threadsConfigured` is per band
    /// (`callback.c:60`, `:177`, `:205`), so
    /// `callbackParallelThreads(4, "HIGH")` widens one band only.
    pub fn with_per_priority_config(
        queue_size: usize,
        threads_per_priority: [usize; NUM_CALLBACK_PRIORITIES],
    ) -> Self {
        Self::build(queue_size.max(1), threads_per_priority, pool_state::RUN)
    }

    /// The IOC's own pool, whose bands wait at C `cbInit`
    /// for [`Self::init`]: constructing it is not `callbackInit`. Until then
    /// a band is one worker for spawned tasks, and [`Self::start`] sizes it.
    pub(super) fn new_uninitialized() -> Self {
        Self::build(0, [1; NUM_CALLBACK_PRIORITIES], pool_state::INIT)
    }

    /// A pool at `state`, [`pool_state::INIT`] or [`pool_state::RUN`].
    fn build(
        queue_size: usize,
        threads_per_priority: [usize; NUM_CALLBACK_PRIORITIES],
        state: u8,
    ) -> Self {
        let bands = match state {
            pool_state::INIT => band_state::INIT,
            _ => band_state::RUN,
        };
        let mut workers = Vec::new();
        let queues = CallbackPriority::ALL.map(|prio| {
            let threads = threads_per_priority[prio.index()].max(1);
            let pq = Arc::new(PriorityQueue::new(queue_size, threads, bands));
            Self::spawn_workers(&pq, prio, 0..threads, &mut workers);
            pq
        });
        CallbackPool {
            queues,
            state: AtomicU8::new(state),
            workers: UnlistedPriorityInheritanceMutex::new(workers),
        }
    }

    /// Start the workers `ordinals` of a band that is `ordinals.end` wide.
    fn spawn_workers(
        pq: &Arc<PriorityQueue>,
        prio: CallbackPriority,
        ordinals: std::ops::Range<usize>,
        workers: &mut Vec<JoinHandle<()>>,
    ) {
        let threads = ordinals.end;
        for j in ordinals {
            // callback.c:324-327 — `cbLow` when single, `cbLow-<n>` when
            // parallel.
            let name = if threads > 1 {
                format!("{}-{}", prio.name_prefix(), j)
            } else {
                prio.name_prefix().to_string()
            };
            let pq = Arc::clone(pq);
            let watched_name = name.clone();
            let (started, wait) = crate::runtime::sync::start_latch();
            // A band with no worker is a band whose queued callbacks never
            // run again — deferred record processing, delayed callbacks,
            // monitor tails. There is no error path out of a constructor
            // reached through a `OnceLock` initialiser, so the failure is
            // fatal by `MandatoryThread` rather than a panic that would
            // unwind on whichever thread happened to touch the pool first.
            let handle = MandatoryThread::new(
                name,
                // callback.c:322 — `opts.priority = threadPriority[i]`,
                // applied best-effort to this OS thread.
                prio.os_priority(),
                // callback.c:323 — `opts.stackSize = epicsThreadStackBig`.
                StackSizeClass::Big,
            )
            .spawn(move || {
                // C `callbackTask` registers itself and removes on the way
                // out (`callback.c:215`, `:234`). Unbounded: a callback
                // band with an empty queue is parked on its semaphore, and
                // an idle IOC is not a fault.
                let _watched = crate::runtime::taskwd::taskwd_insert(
                    watched_name,
                    crate::runtime::taskwd::CheckIn::Unbounded,
                    None,
                );
                WORKER_OF.set(Arc::as_ptr(&pq) as usize);
                drop(started);
                run_facility_loop(FACILITY, || worker_loop(&pq, j), || pq.lose());
            });
            // callback.c:216, :333 — `callbackInit` waits on
            // `startStopEvent` until the thread has registered.
            wait.wait();
            workers.push(handle);
        }
    }

    /// Whether the bands have their configured sizes: from their first
    /// arming on, whatever [`Self::cleanup`] does later.
    pub(crate) fn is_sized(&self) -> bool {
        self.queues.iter().all(|pq| pq.queue.capacity() != 0)
    }

    /// `callbackInit`'s reading of what `callbackSetQueueSize` and
    /// `callbackParallelThreads` left (`callback.c:300-335`).
    fn size_bands(&self, workers: &mut Vec<JoinHandle<()>>) {
        let capacity = CONFIGURED_QUEUE_SIZE.load(Ordering::Relaxed);
        for prio in CallbackPriority::ALL {
            let threads = CONFIGURED_THREADS[prio.index()].load(Ordering::Relaxed);
            let pq = &self.queues[prio.index()];
            pq.open(capacity, threads);
            Self::spawn_workers(pq, prio, 1..threads, workers);
        }
    }

    /// C `callbackInit`'s state half (`callback.c:292-295`): `cbInit` to
    /// `cbRun`, or C's warning when `callbackInit` has run since the last
    /// cleanup. Bands [`Self::arm`] armed are taken as they are.
    pub fn init(&self) {
        if !self.start(pool_state::RUN) {
            crate::stderr_println!("Warning: callbackInit called again before callbackCleanup")
        }
    }

    /// Arm the bands from `cbInit` without being `callbackInit`, which then
    /// still runs as the first; `false` when they were not in `cbInit`.
    pub fn arm(&self) -> bool {
        self.start(pool_state::ARMED)
    }

    /// The pool to `to`, `ARMED` or `RUN`, from `cbInit` through
    /// `STARTING` with the bands started, or from `ARMED` to `RUN`; `false`
    /// from any other state.
    fn start(&self, to: u8) -> bool {
        loop {
            match self.settled() {
                pool_state::INIT => {
                    let mut workers = self.workers.lock();
                    if self.move_pool(pool_state::INIT, pool_state::STARTING) {
                        #[cfg(test)]
                        start_hook::fire_inside();
                        if !self.is_sized() {
                            self.size_bands(&mut workers);
                        }
                        self.move_bands(band_state::INIT, band_state::RUN);
                        self.state.store(to, Ordering::Release);
                        return true;
                    }
                }
                pool_state::ARMED if to == pool_state::RUN => {
                    if self.move_pool(pool_state::ARMED, pool_state::RUN) {
                        return true;
                    }
                }
                _ => return false,
            }
        }
    }

    /// [`Self::state`], a start another thread holds waited out.
    fn settled(&self) -> u8 {
        loop {
            match self.state.load(Ordering::Acquire) {
                pool_state::STARTING => {
                    #[cfg(test)]
                    start_hook::fire_waiting();
                    drop(self.workers.lock());
                }
                state => return state,
            }
        }
    }

    fn move_pool(&self, from: u8, to: u8) -> bool {
        self.state
            .compare_exchange(from, to, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
    }

    /// Every band from `from` to `to`, by the one pool method whose move of
    /// [`Self::state`] owns this one.
    fn move_bands(&self, from: u64, to: u64) {
        for pq in &self.queues {
            pq.transition(from, to);
        }
    }

    /// C `callbackStop` (`callback.c:237-260`): from running only, wait
    /// until every band has been found with all it was given run, a request
    /// made before then included, and refuse anything more. Each band does so
    /// on its own, as each `callbackTask` leaves its loop (`:217-226`): a
    /// callback still draining may request its own band, but another one may
    /// already refuse it. The workers stay up for the spawned tasks they also
    /// carry. A band this thread works for is not waited for: C's
    /// `callbackStop` would be joining itself.
    pub fn stop(&self) {
        loop {
            let state = self.settled();
            if !matches!(state, pool_state::ARMED | pool_state::RUN) {
                return;
            }
            if self.move_pool(state, pool_state::STOPPING) {
                break;
            }
        }
        self.move_bands(band_state::RUN, band_state::STOPPING);
        let own = WORKER_OF.get();
        for (prio, pq) in CallbackPriority::ALL.iter().zip(&self.queues) {
            if Arc::as_ptr(pq) as usize == own {
                pq.transition(band_state::STOPPING, band_state::STOPPED);
                continue;
            }
            let what = format!("the callbacks of '{}'", prio.name_prefix());
            EndWait::new(what).wait(|_| pq.seal());
        }
        self.state.store(pool_state::STOPPED, Ordering::Release);
    }

    /// C `callbackCleanup`'s state half (`callback.c:262-268`): `cbStop` back
    /// to `cbInit`, the only way the bands are armed again.
    pub fn cleanup(&self) {
        let _moving = self.workers.lock();
        if self.state.load(Ordering::Acquire) == pool_state::STOPPED {
            // Bands first: a starter that finds `cbInit` finds them there.
            self.move_bands(band_state::STOPPED, band_state::INIT);
            self.state.store(pool_state::INIT, Ordering::Release);
        } else {
            crate::stderr_println!("callbackCleanup() but not stopped");
        }
    }

    /// A cheap, clonable submission handle (see [`CallbackHandle`]).
    pub fn handle(&self) -> CallbackHandle {
        CallbackHandle {
            queues: self.queues.clone(),
        }
    }

    /// Enqueue `cb` on `priority` — convenience wrapper over
    /// [`CallbackHandle::request`].
    pub fn request(&self, priority: CallbackPriority, cb: Callback) -> Result<(), CallbackError> {
        self.queues[priority.index()].request(priority.name_prefix(), cb)
    }

    /// See [`CallbackHandle::request_cell`].
    pub fn request_cell<B: CallbackBody>(
        &self,
        priority: CallbackPriority,
        cell: &Arc<CallbackCell<B>>,
    ) -> Result<(), CallbackError> {
        self.queues[priority.index()]
            .request_cell(priority.name_prefix(), &**cell, || {
                Arc::clone(cell) as Arc<dyn CellRun>
            })
            .map(drop)
    }

    /// Whether every request the pool was given before this call has run. A
    /// callback that asks is one still running.
    pub fn drained(&self) -> bool {
        self.queues.iter().all(|pq| pq.drained())
    }

    /// Lifetime overflow count for a band — C `queueOverflows`
    /// (`callback.c:57`).
    pub fn overflow_count(&self, priority: CallbackPriority) -> u64 {
        self.queues[priority.index()].overflow_count()
    }

    /// One band's `callbackQueueStatus` row (`callback.c:115-139`);
    /// `reset` clears the high-water mark, as C's does.
    pub fn stats(&self, priority: CallbackPriority, reset: bool) -> CallbackQueueStats {
        self.queues[priority.index()].stats(reset)
    }

    /// Stop every band and join its workers — port of the shutdown half of
    /// `callbackStop`/`callbackCleanup` (`callback.c:237-284`). Idempotent.
    pub fn shutdown(&mut self) {
        for pq in &self.queues {
            pq.request_shutdown();
        }
        let workers = std::mem::take(&mut *self.workers.lock());
        for w in workers {
            let _ = w.join();
        }
    }
}

impl Default for CallbackPool {
    fn default() -> Self {
        Self::new()
    }
}

/// A task executor of a server's own, at a priority the server chooses.
///
/// # Why this exists beside [`CallbackPool`]
///
/// `CallbackPool` is the port of `callback.c`, so its three bands carry C's
/// thread priorities and nothing else: `epicsThreadPriorityScanLow - 1`, `+ 4`,
/// `epicsThreadPriorityScanHigh + 1` — 59, 64, 71. That ladder is parity, not a
/// preference, and it must not become configurable.
///
/// A network server's band is set against the *other servers* in the IOC, not
/// against record processing: pvxs runs its TCP reactor at `CAServerLow-2` =
/// 18, CA's rsrv its own ladder from `caservertask.c`. Before this type the
/// only executor a future could be spawned onto was the callback pool, so
/// every server's connection future ran at 64 — in the band C reserves for
/// deferred record processing, sharing its rings. Two consequences, and the
/// second is the one that bites: the pvxs band layout was not reproduced, and
/// a slow connection and a deferred record tail could starve each other.
///
/// # One ring, whatever band is named
///
/// A dedicated executor has one priority by construction, so the
/// [`CallbackPriority`] a caller names on [`handle`](Self::handle) selects
/// nothing — all three slots are the same ring. That is deliberate: it keeps
/// the handle type shared with the callback pool, so
/// [`spawn_future`](crate::runtime::background::spawn_future) needs no second
/// form, and it makes naming a band here impossible to get wrong rather than
/// silently routing work to a ring with no worker.
pub struct DedicatedExecutor {
    queue: Arc<PriorityQueue>,
    workers: Vec<JoinHandle<()>>,
}

impl DedicatedExecutor {
    /// Start `threads` workers named `name` at `priority`.
    ///
    /// Fallible, unlike [`CallbackPool`]'s `MandatoryThread` workers: this
    /// executor belongs to one server, so a thread that cannot start is that
    /// server's `bind` failing, not the process aborting. `threads` is clamped
    /// to at least 1 — an executor with no worker is a queue whose tasks never
    /// run.
    pub fn new(name: &str, priority: ThreadPriority, threads: usize) -> std::io::Result<Self> {
        let threads = threads.max(1);
        // A server's executor is no `callback.c` band: always armed.
        let queue = Arc::new(PriorityQueue::new(
            CONFIGURED_QUEUE_SIZE.load(Ordering::Relaxed).max(1),
            threads,
            band_state::RUN,
        ));
        let mut workers = Vec::with_capacity(threads);
        for j in 0..threads {
            // `callback.c:324-327`'s naming rule, applied to this executor's
            // own name: bare when single, `-<n>` when parallel.
            let worker_name = if threads > 1 {
                format!("{name}-{j}")
            } else {
                name.to_string()
            };
            let pq = Arc::clone(&queue);
            let watched_name = worker_name.clone();
            let spawned = crate::runtime::task::spawn_dedicated_thread(
                worker_name,
                priority,
                StackSizeClass::Big,
                move || {
                    let _watched = crate::runtime::taskwd::taskwd_insert(
                        watched_name,
                        crate::runtime::taskwd::CheckIn::Unbounded,
                        None,
                    );
                    run_facility_loop(FACILITY, || worker_loop(&pq, j), || pq.lose());
                },
            );
            match spawned {
                Ok(handle) => workers.push(handle),
                Err(e) => {
                    // The workers already started have to go before the error
                    // leaves, or they outlive the executor nobody now holds.
                    let mut partial = DedicatedExecutor { queue, workers };
                    partial.shutdown();
                    return Err(e);
                }
            }
        }
        Ok(DedicatedExecutor { queue, workers })
    }

    /// A submission handle. Every band names the same ring — see the type doc.
    pub fn handle(&self) -> CallbackHandle {
        CallbackHandle {
            queues: [
                Arc::clone(&self.queue),
                Arc::clone(&self.queue),
                Arc::clone(&self.queue),
            ],
        }
    }

    /// Stop the workers and join them. Idempotent; [`Drop`] calls it. On one
    /// of its own workers, from a task whose owner held it, it joins none:
    /// each exits when its task returns, and a sibling's task may be waiting
    /// on this one.
    pub fn shutdown(&mut self) {
        self.queue.request_shutdown();
        let me = std::thread::current().id();
        if self.workers.iter().any(|w| w.thread().id() == me) {
            self.workers.clear();
            return;
        }
        for w in self.workers.drain(..) {
            let _ = crate::runtime::task::join_unless_current(w);
        }
    }

    /// Stop the workers without waiting for them: each exits once it has run
    /// what is queued. For an owner whose drop can land on any thread, among
    /// them one that a running task is waiting on.
    pub fn release(mut self) {
        self.queue.request_shutdown();
        self.workers.clear();
    }
}

impl std::fmt::Debug for DedicatedExecutor {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("DedicatedExecutor")
            .field("workers", &self.workers.len())
            .finish()
    }
}

impl Drop for DedicatedExecutor {
    fn drop(&mut self) {
        self.shutdown();
    }
}

impl Drop for CallbackPool {
    fn drop(&mut self) {
        self.shutdown();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A band state at C `cbRun`.
    fn armed() -> u64 {
        band_state::RUN
    }

    /// A closure as a task entry, for the band tests that only need one run.
    struct OnceRun(std::sync::Mutex<Option<Callback>>);

    impl OnceRun {
        fn entry(f: impl FnOnce() + Send + 'static) -> TaskEntry {
            TaskEntry::new(Arc::new(OnceRun(std::sync::Mutex::new(Some(Box::new(f))))))
        }
    }

    impl Run for OnceRun {
        fn run(self: Arc<Self>) {
            if let Some(f) = self.0.lock().unwrap().take() {
                f();
            }
        }

        fn cancel_unrun(&self) {}
    }
    use std::sync::atomic::{AtomicBool, AtomicI64, Ordering};
    use std::sync::mpsc;
    use std::time::{Duration, Instant};

    /// C `callbackInit` waits for each band thread's `taskwdInsert`
    /// (`callback.c:216`, `:333`), so a pool that exists has every band
    /// registered and none still starting up.
    #[test]
    fn every_band_is_registered_when_the_pool_is_built() {
        let _pool = CallbackPool::with_config(4, 1);
        let out = std::cell::RefCell::new(String::new());
        crate::runtime::taskwd::taskwd_show(1, &|line| {
            out.borrow_mut().push_str(line);
            out.borrow_mut().push('\n');
        });
        let out = out.into_inner();
        for prio in CallbackPriority::ALL {
            assert!(
                out.contains(prio.name_prefix()),
                "{} was not registered when the pool was built:\n{out}",
                prio.name_prefix()
            );
        }
    }

    const T: Duration = Duration::from_secs(5);

    /// The property the type exists for: work submitted to a dedicated
    /// executor runs on a thread at the priority its owner asked for, not on
    /// C's `cbMedium` band.
    #[test]
    fn a_dedicated_executor_runs_its_work_at_the_priority_it_was_given() {
        let exec = DedicatedExecutor::new("TESTEXEC", ThreadPriority::Custom(18), 1)
            .expect("executor starts");
        let (tx, rx) = mpsc::channel();
        exec.handle()
            .request(
                CallbackPriority::Medium,
                Box::new(move || {
                    let name = std::thread::current()
                        .name()
                        .unwrap_or_default()
                        .to_string();
                    tx.send(name).expect("send");
                }),
            )
            .expect("enqueue");
        assert_eq!(rx.recv_timeout(T).expect("callback ran"), "TESTEXEC");
    }

    /// Naming a band on a dedicated executor selects nothing — all three reach
    /// the one ring. A band that silently had no worker would hang instead.
    #[test]
    fn every_band_on_a_dedicated_executor_names_the_same_ring() {
        let exec = DedicatedExecutor::new("BANDEXEC", ThreadPriority::Custom(18), 1)
            .expect("executor starts");
        for band in CallbackPriority::ALL {
            let (tx, rx) = mpsc::channel();
            exec.handle()
                .request(band, Box::new(move || tx.send(()).expect("send")))
                .expect("enqueue");
            rx.recv_timeout(T)
                .unwrap_or_else(|_| panic!("{band:?} reached a worker"));
        }
    }

    /// Parallel workers get C's `callbackTask` naming rule, and all of them
    /// drain the one ring.
    #[test]
    fn parallel_workers_share_the_ring_and_are_numbered() {
        let exec = DedicatedExecutor::new("PAREXEC", ThreadPriority::Custom(18), 2)
            .expect("executor starts");
        let (tx, rx) = mpsc::channel();
        for _ in 0..8 {
            let tx = tx.clone();
            exec.handle()
                .request(
                    CallbackPriority::Medium,
                    Box::new(move || {
                        let name = std::thread::current()
                            .name()
                            .unwrap_or_default()
                            .to_string();
                        tx.send(name).expect("send");
                    }),
                )
                .expect("enqueue");
        }
        drop(tx);
        let names: Vec<String> = rx.iter().take(8).collect();
        assert_eq!(names.len(), 8, "every task ran");
        for name in &names {
            assert!(
                name == "PAREXEC-0" || name == "PAREXEC-1",
                "unexpected worker {name}"
            );
        }
    }

    /// `shutdown` is what `Drop` calls, so a second call must not hang on
    /// workers that are already joined.
    #[test]
    fn shutting_a_dedicated_executor_down_twice_is_a_no_op() {
        let mut exec = DedicatedExecutor::new("DUPEXEC", ThreadPriority::Custom(18), 1)
            .expect("executor starts");
        exec.shutdown();
        exec.shutdown();
        assert_eq!(
            exec.handle()
                .request(CallbackPriority::Medium, Box::new(|| {})),
            Err(CallbackError::NotInit)
        );
    }

    /// A released executor returns while its task runs, and its worker still
    /// runs what is queued and then exits, so no thread outlives its work.
    #[test]
    fn a_released_executor_waits_for_no_task_and_its_worker_exits() {
        struct OnExit(mpsc::Sender<()>);
        impl Drop for OnExit {
            fn drop(&mut self) {
                let _ = self.0.send(());
            }
        }
        thread_local!(static EXIT: std::cell::RefCell<Option<OnExit>> = const {
            std::cell::RefCell::new(None)
        });
        let exec = DedicatedExecutor::new("RELEXEC", ThreadPriority::Custom(18), 1)
            .expect("executor starts");
        let (entered, running) = mpsc::channel();
        let (release, held) = mpsc::channel::<()>();
        let (exited_tx, exited) = mpsc::channel();
        let (queued_tx, queued) = mpsc::channel();
        exec.handle()
            .request(
                CallbackPriority::Medium,
                Box::new(move || {
                    EXIT.with(|e| *e.borrow_mut() = Some(OnExit(exited_tx)));
                    entered.send(()).unwrap();
                    let _ = held.recv();
                }),
            )
            .expect("enqueue");
        exec.handle()
            .request(
                CallbackPriority::Medium,
                Box::new(move || queued_tx.send(()).unwrap()),
            )
            .expect("enqueue");
        running.recv_timeout(T).expect("the task never ran");
        exec.release();
        drop(release);
        queued.recv_timeout(T).expect("the queued task never ran");
        exited
            .recv_timeout(T)
            .expect("the worker outlived its work");
    }

    /// An executor whose last owner is one of its own callbacks is dropped
    /// on its own worker, which must not join itself.
    #[test]
    fn an_executor_dropped_on_its_own_worker_does_not_join_itself() {
        let exec = DedicatedExecutor::new("SELFEXEC", ThreadPriority::Custom(18), 1)
            .expect("executor starts");
        let handle = exec.handle();
        let (tx, rx) = std::sync::mpsc::channel();
        handle
            .request(
                CallbackPriority::Medium,
                Box::new(move || {
                    drop(exec);
                    let _ = tx.send(());
                }),
            )
            .expect("request queued");
        rx.recv_timeout(T)
            .expect("the callback that dropped its own executor did not return");
    }

    /// The same drop beside a sibling worker whose callback waits on the
    /// dropping one: joining that sibling from there deadlocks both.
    #[test]
    fn an_executor_dropped_on_its_own_worker_joins_no_sibling() {
        let exec = DedicatedExecutor::new("SIBEXEC", ThreadPriority::Custom(18), 2)
            .expect("executor starts");
        let handle = exec.handle();
        let (entered_tx, entered_rx) = mpsc::channel();
        let (release_tx, release_rx) = mpsc::channel::<()>();
        handle
            .request(
                CallbackPriority::Medium,
                Box::new(move || {
                    entered_tx.send(()).unwrap();
                    let _ = release_rx.recv();
                }),
            )
            .expect("request queued");
        entered_rx
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the sibling's callback started");
        let (done_tx, done_rx) = mpsc::channel();
        handle
            .request(
                CallbackPriority::Medium,
                Box::new(move || {
                    drop(exec);
                    let _ = release_tx.send(());
                    let _ = done_tx.send(());
                }),
            )
            .expect("request queued");
        done_rx
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the worker that dropped its executor joined a sibling waiting on it");
    }

    /// Boundary: a callback that panics. It runs on the band's own worker, so
    /// before this one panicking callback silently retired the band and every
    /// later callback on it — deferred processing, delayed callbacks, monitor
    /// tails — simply never ran.
    #[test]
    fn a_panicking_callback_does_not_stop_the_band() {
        let pool = CallbackPool::new();
        pool.request(
            CallbackPriority::Medium,
            Box::new(|| panic!("a callback panicked on its band")),
        )
        .expect("enqueue the panicking callback");

        let (tx, rx) = mpsc::channel();
        pool.request(
            CallbackPriority::Medium,
            Box::new(move || tx.send(42u32).unwrap()),
        )
        .expect("enqueue the next callback");
        assert_eq!(
            rx.recv_timeout(T).unwrap(),
            42,
            "the callback after a panicking one never ran: the band worker died with it"
        );
    }

    #[test]
    fn enqueued_callback_runs() {
        let pool = CallbackPool::new();
        let (tx, rx) = mpsc::channel();
        pool.request(
            CallbackPriority::Medium,
            Box::new(move || tx.send(42u32).unwrap()),
        )
        .unwrap();
        assert_eq!(rx.recv_timeout(T).unwrap(), 42);
    }

    #[test]
    fn priority_bands_are_independent() {
        // Invariant: a blocked Low worker MUST NOT stall the High band.
        let pool = CallbackPool::new();

        let (started_tx, started_rx) = mpsc::channel();
        let (gate_tx, gate_rx) = mpsc::channel::<()>();
        // Occupy the single Low worker and hold it inside the callback.
        pool.request(
            CallbackPriority::Low,
            Box::new(move || {
                started_tx.send(()).unwrap();
                gate_rx.recv().unwrap();
            }),
        )
        .unwrap();
        started_rx.recv_timeout(T).unwrap(); // Low worker is now blocked.

        // High must still run despite Low being wedged.
        let (high_tx, high_rx) = mpsc::channel();
        pool.request(
            CallbackPriority::High,
            Box::new(move || high_tx.send(()).unwrap()),
        )
        .unwrap();
        high_rx
            .recv_timeout(T)
            .expect("High band stalled behind a blocked Low worker");

        gate_tx.send(()).unwrap(); // release Low so shutdown can join.
    }

    #[test]
    fn a_full_ring_refuses_every_request_and_counts_the_episode_once() {
        // Boundary: capacity-1 ring, worker pinned busy → the second live
        // entry fills the ring and every request after it is refused.
        let mut pool = CallbackPool::with_config(1, 1);
        let (started_tx, started_rx) = mpsc::channel();
        let (gate_tx, gate_rx) = mpsc::channel::<()>();

        // Worker picks this up and blocks; ring is now empty again.
        pool.request(
            CallbackPriority::Low,
            Box::new(move || {
                started_tx.send(()).unwrap();
                gate_rx.recv().unwrap();
            }),
        )
        .unwrap();
        started_rx.recv_timeout(T).unwrap();

        // Fill the single ring slot (worker is busy, cannot drain).
        pool.request(CallbackPriority::Low, Box::new(|| {}))
            .unwrap();
        // Every push now finds the ring full, and they are one episode.
        for _ in 0..2 {
            assert_eq!(
                pool.request(CallbackPriority::Low, Box::new(|| {})),
                Err(CallbackError::QueueFull)
            );
        }
        assert_eq!(pool.overflow_count(CallbackPriority::Low), 1);

        gate_tx.send(()).unwrap(); // release the worker so it drains.
        pool.shutdown();
    }

    #[test]
    fn a_request_after_shutdown_is_refused() {
        // A handle may outlive its pool, as the delayed timer's does in
        // teardown.
        let pool = CallbackPool::new();
        let h = pool.handle();
        drop(pool);
        let ran = Arc::new(AtomicBool::new(false));
        assert_eq!(
            h.request(CallbackPriority::High, runs(&ran)),
            Err(CallbackError::NotInit)
        );
        assert_eq!(Arc::strong_count(&ran), 1, "the callback was kept");
        assert!(!ran.load(Ordering::SeqCst));
    }

    /// `cpu_count()` must report the processors the calling thread may
    /// actually run on, not the host's — epics-base `556de06ff`, which the
    /// reference pin R7.0.10 does not carry (see [`cpu_count`]). At the pin
    /// this returns the host count for a pinned thread, which is exactly the
    /// overreporting that commit removed.
    ///
    /// The mask is set on a thread of this test's own: on Linux affinity is
    /// per-thread and `sched_getaffinity(0, ..)` — what
    /// `available_parallelism` calls — reads the caller's, so no other
    /// test's thread is disturbed.
    #[cfg(target_os = "linux")]
    #[test]
    fn cpu_count_respects_the_threads_affinity_mask() {
        let host = cpu_count();
        if host < 2 {
            // Already pinned to one processor: nothing left to restrict, and
            // the assertion below would hold for the pin's behaviour too.
            return;
        }
        let pinned = std::thread::spawn(|| {
            // SAFETY: both calls address pid 0 (this thread) and a
            // `cpu_set_t` owned by this frame; nothing else is observed or
            // mutated.
            unsafe {
                let mut have: libc::cpu_set_t = std::mem::zeroed();
                if libc::sched_getaffinity(0, size_of::<libc::cpu_set_t>(), &mut have) != 0 {
                    return None;
                }
                // Keep the lowest processor already permitted — CPU 0 need
                // not be in the mask this process inherited.
                let first = (0..libc::CPU_SETSIZE as usize).find(|&c| libc::CPU_ISSET(c, &have))?;
                let mut one: libc::cpu_set_t = std::mem::zeroed();
                libc::CPU_ZERO(&mut one);
                libc::CPU_SET(first, &mut one);
                if libc::sched_setaffinity(0, size_of::<libc::cpu_set_t>(), &one) != 0 {
                    return None;
                }
            }
            Some(cpu_count())
        })
        .join()
        .expect("the pinned thread must not panic");
        let Some(pinned) = pinned else {
            // The sandbox forbids setting affinity; nothing measurable here.
            return;
        };
        assert_eq!(
            pinned, 1,
            "cpu_count() reported {host} for a thread pinned to one \
             processor — that is the pre-556de06ff sysconf behaviour"
        );
    }

    /// Waiter boundary: a worker is parked in `wait`, so the push has to
    /// signal. Four rounds, each starting from a band that has gone quiet.
    #[test]
    fn a_push_into_a_parked_band_wakes_it() {
        let pool = CallbackPool::with_config(16, 1);
        for round in 0..4u32 {
            let (tx, rx) = mpsc::channel();
            pool.request(
                CallbackPriority::Low,
                Box::new(move || tx.send(round).unwrap()),
            )
            .unwrap();
            assert_eq!(
                rx.recv_timeout(T).unwrap(),
                round,
                "round {round} never ran: the push did not wake the parked band"
            );
            // The worker is now draining nothing and on its way back to a
            // park, so the next round starts from the parked state again.
            assert_eq!(pool.stats(CallbackPriority::Low, false).num_used, 0);
        }
    }

    /// Waiter boundary: no worker is in `wait` — the only one is busy inside
    /// a callback — so the push signals nobody and the entry has to be picked
    /// up by the worker's own next look at the queue.
    #[test]
    fn work_pushed_at_a_busy_band_runs_without_a_wake_up() {
        let mut pool = CallbackPool::with_config(16, 1);
        let (started_tx, started_rx) = mpsc::channel();
        let (gate_tx, gate_rx) = mpsc::channel::<()>();
        pool.request(
            CallbackPriority::Low,
            Box::new(move || {
                started_tx.send(()).unwrap();
                gate_rx.recv().unwrap();
            }),
        )
        .unwrap();
        started_rx.recv_timeout(T).unwrap();

        let (tx, rx) = mpsc::channel();
        pool.request(
            CallbackPriority::Low,
            Box::new(move || tx.send(7u32).unwrap()),
        )
        .unwrap();
        gate_tx.send(()).unwrap();
        assert_eq!(
            rx.recv_timeout(T).unwrap(),
            7,
            "the entry pushed while the worker was busy was never taken"
        );
        pool.shutdown();
    }

    /// One entry out of the ring is one slot back, and the next request takes
    /// it — the recovery half of
    /// [`a_full_ring_refuses_every_request_and_counts_the_episode_once`].
    #[test]
    fn one_drained_entry_frees_one_slot() {
        let mut pool = CallbackPool::with_config(1, 1);
        let (started_tx, started_rx) = mpsc::channel();
        let (gate_tx, gate_rx) = mpsc::channel::<()>();
        pool.request(
            CallbackPriority::Low,
            Box::new(move || {
                started_tx.send(()).unwrap();
                gate_rx.recv().unwrap();
            }),
        )
        .unwrap();
        started_rx.recv_timeout(T).unwrap();

        let (ran_tx, ran_rx) = mpsc::channel();
        pool.request(
            CallbackPriority::Low,
            Box::new(move || ran_tx.send(1u32).unwrap()),
        )
        .unwrap();
        assert_eq!(
            pool.request(CallbackPriority::Low, Box::new(|| {})),
            Err(CallbackError::QueueFull)
        );

        gate_tx.send(()).unwrap();
        // The worker returns the slot when it takes the entry out of the
        // ring, before it runs it, so this signal is proof the slot is back
        // and the next push has to be accepted.
        assert_eq!(ran_rx.recv_timeout(T).unwrap(), 1);
        let (tx, rx) = mpsc::channel();
        assert_eq!(
            pool.request(
                CallbackPriority::Low,
                Box::new(move || tx.send(2u32).unwrap())
            ),
            Ok(()),
            "a slot came back and the band still refused the request"
        );
        assert_eq!(rx.recv_timeout(T).unwrap(), 2);
        assert_eq!(pool.overflow_count(CallbackPriority::Low), 1);
        pool.shutdown();
    }

    /// One episode is counted once, however many threads are refused in it at
    /// once: the latch has one winner.
    #[test]
    fn refusals_racing_in_one_episode_count_one_overflow() {
        let mut pool = CallbackPool::with_config(1, 1);
        let (started_tx, started_rx) = mpsc::channel();
        let (gate_tx, gate_rx) = mpsc::channel::<()>();
        pool.request(
            CallbackPriority::Low,
            Box::new(move || {
                started_tx.send(()).unwrap();
                gate_rx.recv().unwrap();
            }),
        )
        .unwrap();
        started_rx.recv_timeout(T).unwrap();
        pool.request(CallbackPriority::Low, Box::new(|| {}))
            .unwrap();

        let h = pool.handle();
        let threads: Vec<_> = (0..8)
            .map(|_| {
                let h = h.clone();
                std::thread::spawn(move || {
                    for _ in 0..64 {
                        let _ = h.request(CallbackPriority::Low, Box::new(|| {}));
                    }
                })
            })
            .collect();
        for t in threads {
            t.join().unwrap();
        }
        assert_eq!(
            pool.overflow_count(CallbackPriority::Low),
            1,
            "512 pushes refused by one full ring"
        );
        gate_tx.send(()).unwrap();
        pool.shutdown();
    }

    /// `numUsed` counts entries that have not run, not entries still in the
    /// inbox: a batch a worker has taken is still in C's ring until each
    /// entry runs.
    #[test]
    fn num_used_counts_the_entries_that_have_not_run_yet() {
        let mut pool = CallbackPool::with_config(10, 1);
        let (started_tx, started_rx) = mpsc::channel();
        let (gate_tx, gate_rx) = mpsc::channel::<()>();
        pool.request(
            CallbackPriority::Medium,
            Box::new(move || {
                started_tx.send(()).unwrap();
                gate_rx.recv().unwrap();
            }),
        )
        .unwrap();
        started_rx.recv_timeout(T).unwrap();

        for _ in 0..6 {
            pool.request(CallbackPriority::Medium, Box::new(|| {}))
                .unwrap();
        }
        let st = pool.stats(CallbackPriority::Medium, false);
        assert_eq!(st.size, 10);
        assert_eq!(
            st.num_used, 6,
            "queued-but-not-run entries are the ring's use"
        );
        assert_eq!(st.max_used, 6);

        // The seventh has to be claimed while the band is still gated, or the
        // worker may already have drained some of the six and the mark would
        // never reach seven.
        let (tx, rx) = mpsc::channel();
        pool.request(
            CallbackPriority::Medium,
            Box::new(move || tx.send(()).unwrap()),
        )
        .unwrap();
        assert_eq!(pool.stats(CallbackPriority::Medium, false).num_used, 7);

        // One worker, so FIFO makes the seventh the last to run and its own
        // slot the last to be released.
        gate_tx.send(()).unwrap();
        rx.recv_timeout(T).unwrap();
        let st = pool.stats(CallbackPriority::Medium, true);
        assert_eq!(st.num_used, 0, "every entry ran, so the ring is empty");
        assert_eq!(
            st.max_used, 7,
            "the mark holds the deepest the ring ever was"
        );
        assert_eq!(
            pool.stats(CallbackPriority::Medium, false).max_used,
            0,
            "callbackQueueStatus(reset=1) must put the mark back to the \
             entries still queued, and the ring is drained here"
        );
        pool.shutdown();
    }

    /// FIFO across 300 entries, pushed both while the band's worker is held
    /// and after it is released.
    #[test]
    fn a_single_worker_band_runs_entries_in_push_order() {
        let mut pool = CallbackPool::with_config(2000, 1);
        let (started_tx, started_rx) = mpsc::channel();
        let (gate_tx, gate_rx) = mpsc::channel::<()>();
        pool.request(
            CallbackPriority::High,
            Box::new(move || {
                started_tx.send(()).unwrap();
                gate_rx.recv().unwrap();
            }),
        )
        .unwrap();
        started_rx.recv_timeout(T).unwrap();

        let (tx, rx) = mpsc::channel();
        for i in 0..200u32 {
            let tx = tx.clone();
            pool.request(
                CallbackPriority::High,
                Box::new(move || tx.send(i).unwrap()),
            )
            .unwrap();
        }
        gate_tx.send(()).unwrap();
        for i in 200..300u32 {
            let tx = tx.clone();
            pool.request(
                CallbackPriority::High,
                Box::new(move || tx.send(i).unwrap()),
            )
            .unwrap();
        }
        drop(tx);
        let seen: Vec<u32> = rx.iter().take(300).collect();
        assert_eq!(
            seen,
            (0..300).collect::<Vec<u32>>(),
            "entries ran out of order"
        );
        pool.shutdown();
    }

    /// A band widened by `callbackParallelThreads`: with four workers and
    /// four pushers, no entry may be left queued with nobody woken for it.
    #[test]
    fn a_parallel_band_loses_no_entry_however_its_workers_are_parked() {
        let mut pool = CallbackPool::with_per_priority_config(4000, [4, 1, 1]);
        let h = pool.handle();
        let (tx, rx) = mpsc::channel();
        let pushers: Vec<_> = (0..4)
            .map(|_| {
                let h = h.clone();
                let tx = tx.clone();
                std::thread::spawn(move || {
                    for _ in 0..250 {
                        let tx = tx.clone();
                        h.request(
                            CallbackPriority::Low,
                            Box::new(move || tx.send(()).unwrap()),
                        )
                        .expect("a 4000-slot ring takes 1000 entries");
                        std::thread::yield_now();
                    }
                })
            })
            .collect();
        for t in pushers {
            t.join().unwrap();
        }
        drop(tx);
        for i in 0..1000 {
            rx.recv_timeout(T)
                .unwrap_or_else(|e| panic!("only {i} of 1000 entries ran: {e}"));
        }
        // Four workers chain their nodes (`return_batch`), so the last entry
        // having run does not mean every node is back yet: each worker returns
        // its chain when it next finds the queue empty, just before parking.
        let gave_back = Instant::now();
        while pool.stats(CallbackPriority::Low, false).num_used != 0 {
            assert!(
                gave_back.elapsed() < T,
                "a parked worker is still holding nodes it ran"
            );
            std::thread::yield_now();
        }
        pool.shutdown();
    }

    /// The boundary the ring's accounting has to hold at: zero, with a worker
    /// consuming one entry while a requester takes the slot for the next.
    ///
    /// Counted from outside the band — raised after the push, lowered after
    /// the pop — the two are not ordered against each other, because the entry
    /// is a worker's to run from the moment it is linked: the decrement lands
    /// before its own increment and the count reads `usize::MAX`. That showed
    /// up as 5 failures in 25 runs of
    /// `a_parallel_band_loses_no_entry_however_its_workers_are_parked`, and
    /// `stats` would have spun forever on it rather than reported it. The
    /// count is the slot supply's own, so this holds by construction.
    /// Refusal follows the slots and nothing else: a band that has just
    /// refused a request takes the next one as soon as the ring drains, with
    /// no state left over from the refusal. Pre-#996 base keeps that state
    /// (`callback.c:365`) and a requester can raise it after the pop that
    /// would have cleared it, which shuts the band for the life of the IOC.
    #[test]
    fn a_drained_ring_takes_requests_again() {
        let pq = PriorityQueue::new(2, 1, armed());
        for _ in 0..2 {
            assert!(pq.request("cbLow", Box::new(|| {})).is_ok());
        }
        assert_eq!(
            pq.request("cbLow", Box::new(|| {})),
            Err(CallbackError::QueueFull),
            "a ring of two holds two"
        );

        while pq
            .queue
            .pop_into::<true>(&mut pq.queue.returns(0), &mut ReadyCursor::new())
            .is_some()
        {}
        assert_eq!(pq.queue.ring_used(), 0, "the ring drained");

        for _ in 0..2 {
            assert!(
                pq.request("cbLow", Box::new(|| {})).is_ok(),
                "every slot is free, so the band is not full"
            );
        }
        assert_eq!(pq.overflow_count(), 1, "one request was lost, and one only");
    }

    #[test]
    fn the_ring_count_never_reads_below_the_entries_queued() {
        const CAPACITY: usize = 4;
        const TOTAL: usize = 20_000;
        let pq = Arc::new(PriorityQueue::new(CAPACITY, 2, armed()));
        let claimed = Arc::new(AtomicUsize::new(0));
        let popped = Arc::new(AtomicUsize::new(0));
        // A broken count panics the thread that reads it, and the remaining
        // threads would then wait out the harness timeout for entries nobody
        // is pushing any more. Every loop watches for that, so a regression
        // reports in milliseconds.
        let broken = Arc::new(AtomicBool::new(false));
        let deep = |pq: &PriorityQueue, broken: &AtomicBool| {
            let used = pq.queue.ring_used();
            if used > CAPACITY {
                broken.store(true, Ordering::SeqCst);
                panic!("the ring of {CAPACITY} reported {used} entries queued");
            }
        };

        std::thread::scope(|s| {
            for _ in 0..2 {
                let (pq, claimed, broken) =
                    (Arc::clone(&pq), Arc::clone(&claimed), Arc::clone(&broken));
                s.spawn(move || {
                    // An entry is claimed before it is pushed, so exactly
                    // `TOTAL` reach the ring however the two pushers
                    // interleave. Counting pushes afterwards instead lets both
                    // read one short of `TOTAL`, push, and leave an entry
                    // behind that the poppers have already stopped counting.
                    while claimed.fetch_add(1, Ordering::Relaxed) < TOTAL {
                        while pq.request("cbLow", Box::new(|| {})).is_err() {
                            deep(&pq, &broken);
                            // A full ring is the poppers' turn: spinning on it
                            // instead starves them on an oversubscribed box.
                            std::thread::yield_now();
                        }
                        deep(&pq, &broken);
                        if broken.load(Ordering::SeqCst) {
                            return;
                        }
                    }
                });
            }
            for slot in 0..2 {
                let (pq, popped, broken) =
                    (Arc::clone(&pq), Arc::clone(&popped), Arc::clone(&broken));
                s.spawn(move || {
                    loop {
                        match pq
                            .queue
                            .pop_into::<true>(&mut pq.queue.returns(slot), &mut ReadyCursor::new())
                        {
                            Some(took) => {
                                drop(took.value);
                                popped.fetch_add(1, Ordering::Relaxed);
                            }
                            // `TOTAL` pops can only have happened after
                            // `TOTAL` pushes, so nothing can still arrive.
                            None if popped.load(Ordering::Relaxed) >= TOTAL => return,
                            None if broken.load(Ordering::SeqCst) => return,
                            None => std::thread::yield_now(),
                        }
                        deep(&pq, &broken);
                    }
                });
            }
        });

        assert!(!broken.load(Ordering::SeqCst), "see the panic above");
        assert_eq!(
            pq.queue.ring_used(),
            0,
            "every entry ran and the ring still holds slots"
        );
    }

    /// Work queued behind a callback that blocks must run on another worker
    /// as soon as one is free — epics-base `callbackBlockedTest.c` (PR #996,
    /// `070d333ec`). A worker that took a whole batch instead of one entry
    /// would hold the short callbacks behind the blocking one, and freeing a
    /// different worker would not release them.
    #[test]
    fn work_behind_a_blocked_callback_runs_on_a_freed_worker() {
        const NWORKERS: usize = 3;
        const NSHORT: usize = 20;
        let mut pool = CallbackPool::with_per_priority_config(64, [NWORKERS, 1, 1]);

        // C's `gate`: a callback that reports it started, then waits.
        let gate = |pool: &CallbackPool| {
            let (started_tx, started_rx) = mpsc::channel();
            let (release_tx, release_rx) = mpsc::channel::<()>();
            pool.request(
                CallbackPriority::Low,
                Box::new(move || {
                    started_tx.send(()).unwrap();
                    release_rx.recv().unwrap();
                }),
            )
            .unwrap();
            (started_rx, release_tx)
        };

        // Hold every worker inside a callback.
        let held: Vec<_> = (0..NWORKERS - 1)
            .map(|_| {
                let g = gate(&pool);
                g.0.recv_timeout(T).unwrap();
                g
            })
            .collect();
        let hold = gate(&pool);
        hold.0.recv_timeout(T).unwrap();

        // Nobody is free: a blocking callback and the short ones queue up, so
        // they land in one batch.
        let blocked = gate(&pool);
        let ran = Arc::new(AtomicUsize::new(0));
        let (done_tx, done_rx) = mpsc::channel();
        for _ in 0..NSHORT {
            let (ran, done_tx) = (Arc::clone(&ran), done_tx.clone());
            pool.request(
                CallbackPriority::Low,
                Box::new(move || {
                    if ran.fetch_add(1, Ordering::SeqCst) + 1 == NSHORT {
                        done_tx.send(()).unwrap();
                    }
                }),
            )
            .unwrap();
        }

        // The released worker takes the blocking callback — it is the oldest
        // of the batch — and blocks in it.
        hold.1.send(()).unwrap();
        blocked.0.recv_timeout(T).unwrap();

        // Free one worker: it has to run the short ones while the worker that
        // took them out of the inbox stays blocked.
        held[0].1.send(()).unwrap();
        done_rx
            .recv_timeout(T)
            .expect("the short callbacks behind the blocked one never ran");
        assert_eq!(ran.load(Ordering::SeqCst), NSHORT);

        for h in &held[1..] {
            h.1.send(()).unwrap();
        }
        blocked.1.send(()).unwrap();
        pool.shutdown();
    }

    /// A task entry takes no ring slot, so a full ring must not refuse it:
    /// a refused wake would strand the task forever.
    #[test]
    fn a_full_ring_still_takes_a_task_entry() {
        let mut pool = CallbackPool::with_config(1, 1);
        let (started_tx, started_rx) = mpsc::channel();
        let (gate_tx, gate_rx) = mpsc::channel::<()>();
        pool.request(
            CallbackPriority::Low,
            Box::new(move || {
                started_tx.send(()).unwrap();
                gate_rx.recv().unwrap();
            }),
        )
        .unwrap();
        started_rx.recv_timeout(T).unwrap();
        pool.request(CallbackPriority::Low, Box::new(|| {}))
            .unwrap();
        assert_eq!(
            pool.request(CallbackPriority::Low, Box::new(|| {})),
            Err(CallbackError::QueueFull)
        );

        let (tx, rx) = mpsc::channel();
        pool.handle().schedule_task(
            CallbackPriority::Low,
            OnceRun::entry(move || tx.send(99u32).unwrap()),
        );
        gate_tx.send(()).unwrap();
        assert_eq!(
            rx.recv_timeout(T).unwrap(),
            99,
            "a task entry was lost on a band whose ring was full"
        );
        pool.shutdown();
    }

    /// `submit` on the Medium band of a one-worker pool, with the band shut
    /// down between the submission's count and its push, and the push held
    /// until the worker, let out of a callback into the empty band, has
    /// exited or parked. Returns with the band's worker joined.
    fn submit_across_shutdown(submit: impl FnOnce(&CallbackHandle)) {
        let mut pool = CallbackPool::with_config(8, 1);
        let handle = pool.handle();
        let medium = Arc::clone(&pool.queues[CallbackPriority::Medium.index()]);
        let worker = Arc::new(pool.workers.lock().remove(CallbackPriority::Medium.index()));
        let (held_tx, held) = mpsc::channel();
        let (go, release) = mpsc::channel::<()>();
        pool.request(
            CallbackPriority::Medium,
            Box::new(move || {
                held_tx.send(()).unwrap();
                let _ = release.recv();
            }),
        )
        .unwrap();
        held.recv_timeout(T).unwrap();
        let exited = Arc::clone(&worker);
        admit_hook::set(move || {
            medium.request_shutdown();
            go.send(()).unwrap();
            while !exited.is_finished() && medium.parking.sleepers() == 0 {
                std::thread::yield_now();
            }
        });
        submit(&handle);
        let worker = Arc::try_unwrap(worker).expect("the submission reached its push");
        let deadline = crate::runtime::time::deadline_from_now(T);
        while !worker.is_finished() {
            assert!(Instant::now() < deadline, "the worker never exited");
            std::thread::yield_now();
        }
        worker.join().unwrap();
        pool.shutdown();
    }

    /// A task entry counted before `SHUTDOWN` keeps the band's worker until
    /// it lands, so the worker runs it rather than leaving it queued with
    /// its task's handle unresolved.
    #[test]
    fn a_task_pushed_across_shutdown_is_run() {
        let (tx, rx) = mpsc::channel();
        submit_across_shutdown(|handle| {
            handle.schedule_task(
                CallbackPriority::Medium,
                OnceRun::entry(move || tx.send(()).unwrap()),
            );
        });
        assert!(
            rx.try_recv().is_ok(),
            "the task entry was stranded by the shutdown"
        );
    }

    /// The same for a request, counted until it is run.
    #[test]
    fn a_request_pushed_across_shutdown_is_run() {
        let ran = Arc::new(AtomicBool::new(false));
        submit_across_shutdown(|handle| {
            handle
                .request(CallbackPriority::Medium, runs(&ran))
                .unwrap();
        });
        assert!(
            ran.load(Ordering::SeqCst),
            "the request was stranded by the shutdown"
        );
    }

    /// A band with two workers must let the second entry through while the
    /// first callback is still blocked inside its own. C keeps queued entries
    /// where every worker of the band can see them; a worker that claimed a
    /// whole batch for itself would strand the rest behind its own callback,
    /// and two callbacks that have to meet would deadlock.
    #[test]
    fn a_blocked_callback_does_not_strand_its_neighbours() {
        let mut pool = CallbackPool::with_per_priority_config(16, [2, 1, 1]);
        let (a_started_tx, a_started_rx) = mpsc::channel();
        let (a_release_tx, a_release_rx) = mpsc::channel::<()>();
        let (b_started_tx, b_started_rx) = mpsc::channel();
        pool.request(
            CallbackPriority::Low,
            Box::new(move || {
                a_started_tx.send(()).unwrap();
                // Bounded, so even a failing run joins its workers.
                let _ = a_release_rx.recv_timeout(T * 2);
            }),
        )
        .unwrap();
        pool.request(
            CallbackPriority::Low,
            Box::new(move || b_started_tx.send(()).unwrap()),
        )
        .unwrap();

        a_started_rx
            .recv_timeout(T)
            .expect("the first callback never ran");
        let second = b_started_rx.recv_timeout(T);
        let _ = a_release_tx.send(());
        pool.shutdown();
        second.expect(
            "the second entry never ran while the first callback was blocked \
             and a worker of the band was idle",
        );
    }

    /// The CPUs the calling thread may run on.
    #[cfg(target_os = "linux")]
    fn allowed_cpus() -> Vec<usize> {
        // SAFETY: reads this thread's mask into a `cpu_set_t` this frame owns.
        unsafe {
            let mut set: libc::cpu_set_t = std::mem::zeroed();
            if libc::sched_getaffinity(0, size_of::<libc::cpu_set_t>(), &mut set) != 0 {
                return Vec::new();
            }
            (0..libc::CPU_SETSIZE as usize)
                .filter(|&c| libc::CPU_ISSET(c, &set))
                .collect()
        }
    }

    /// Pin thread `tid` (0: the caller) to `cpu`.
    #[cfg(target_os = "linux")]
    fn pin(tid: libc::pid_t, cpu: usize) -> Result<(), String> {
        // SAFETY: writes the mask of one thread of this process from a
        // `cpu_set_t` this frame owns.
        unsafe {
            let mut set: libc::cpu_set_t = std::mem::zeroed();
            libc::CPU_SET(cpu, &mut set);
            if libc::sched_setaffinity(tid, size_of::<libc::cpu_set_t>(), &set) != 0 {
                return Err(format!(
                    "pinning thread {tid} to CPU {cpu}: {}",
                    std::io::Error::last_os_error()
                ));
            }
        }
        Ok(())
    }

    /// The thread of this process named `name`.
    #[cfg(target_os = "linux")]
    fn thread_named(name: &str) -> Option<libc::pid_t> {
        std::fs::read_dir("/proc/self/task").ok()?.find_map(|t| {
            let t = t.ok()?;
            let comm = std::fs::read_to_string(t.path().join("comm")).ok()?;
            if comm.trim_end() != name {
                return None;
            }
            t.file_name().to_str()?.parse().ok()
        })
    }

    /// A SCHED_FIFO spinner holding `cpu` for `len` at the highest priority
    /// this process may take, returned once it holds the CPU. `Err` names
    /// why it could not, which is the caller's reason to skip.
    #[cfg(target_os = "linux")]
    fn fifo_hog(cpu: usize, len: Duration) -> Result<(std::thread::JoinHandle<()>, i32), String> {
        let (tx, rx) = mpsc::channel();
        let hog = std::thread::spawn(move || {
            let held = pin(0, cpu).and_then(|()| {
                // SAFETY: plain scheduler calls on the calling thread.
                let prio = unsafe { libc::sched_get_priority_max(libc::SCHED_FIFO) };
                let param = libc::sched_param {
                    sched_priority: prio,
                };
                match unsafe {
                    libc::pthread_setschedparam(libc::pthread_self(), libc::SCHED_FIFO, &param)
                } {
                    0 => Ok(prio),
                    rc => Err(format!(
                        "SCHED_FIFO {prio} refused ({}); `ulimit -r` must allow it",
                        std::io::Error::from_raw_os_error(rc)
                    )),
                }
            });
            let held_ok = held.is_ok();
            let until = crate::runtime::time::deadline_from_now(len);
            let _ = tx.send(held);
            while held_ok && Instant::now() < until {
                std::hint::spin_loop();
            }
        });
        match rx.recv().expect("the hog thread reports") {
            Ok(prio) => Ok((hog, prio)),
            Err(why) => {
                hog.join().unwrap();
                Err(why)
            }
        }
    }

    /// Wait until all of `pq`'s workers are parked, then have each stop as it
    /// leaves its park until its gate is dropped. The receiver names each
    /// worker that has stopped there.
    fn hold_leaving_workers(pq: &PriorityQueue) -> (mpsc::Receiver<usize>, Vec<mpsc::Sender<()>>) {
        let start = Instant::now();
        while !pq.parking.every_slot_asleep() {
            assert!(
                start.elapsed() < fact_budget::FACT_BUDGET,
                "the band's workers never parked"
            );
            std::thread::yield_now();
        }
        let (stopped_tx, stopped) = mpsc::channel();
        let (gates, shut): (Vec<_>, Vec<_>) = (0..pq.parking.workers())
            .map(|_| {
                let (gate, shut) = mpsc::channel::<()>();
                (gate, std::sync::Mutex::new(shut))
            })
            .unzip();
        assert!(
            pq.leaving
                .set(Box::new(move |slot| {
                    let _ = stopped_tx.send(slot);
                    let _ = shut[slot].lock().unwrap().recv();
                }))
                .is_ok()
        );
        (stopped, gates)
    }

    /// A request whose requester found the band's running workers enough and
    /// woke none.
    fn request_waking_nobody(pq: &PriorityQueue, cb: Callback) {
        pq.admit("test").unwrap();
        assert!(pq.queue.push_ring(Queued::Ring(cb), |_| {}).is_ok());
    }

    /// A band of `workers`, its second held as it leaves its park for the
    /// `workers - 2` entries the first left in `ready`. The request made then
    /// claims it, and every entry before that request blocks until it has run.
    ///
    /// With three workers the held one takes the last entry of `ready`; with
    /// four it leaves one there, and the wake for that one is not the wake it
    /// owes for the claim.
    #[test]
    fn a_request_whose_claim_hits_a_worker_leaving_its_park_is_run() {
        for workers in [3, 4] {
            for prio in CallbackPriority::ALL {
                let pool = CallbackPool::with_config(8, workers);
                let pq = &pool.queues[prio.index()];
                let (stopped, mut gates) = hold_leaving_workers(pq);
                let (entered_tx, entered) = mpsc::channel();
                let mut blocked = Vec::new();
                for _ in 1..workers {
                    let (release, held) = mpsc::channel::<()>();
                    blocked.push(release);
                    let entered = entered_tx.clone();
                    request_waking_nobody(
                        pq,
                        Box::new(move || {
                            entered.send(()).unwrap();
                            let _ = held.recv();
                        }),
                    );
                }
                pq.parking.wake_one();
                assert_eq!(stopped.recv_timeout(fact_budget::FACT_BUDGET), Ok(0));
                drop(gates.remove(0));
                assert_eq!(entered.recv_timeout(fact_budget::FACT_BUDGET), Ok(()));
                assert_eq!(stopped.recv_timeout(fact_budget::FACT_BUDGET), Ok(1));

                let (ran_tx, ran) = mpsc::channel();
                pool.request(prio, Box::new(move || ran_tx.send(()).unwrap()))
                    .unwrap();
                assert!(!pq.parking.slot_asleep(1), "the request claimed worker 1");
                drop(gates);
                assert_eq!(
                    ran.recv_timeout(fact_budget::FACT_BUDGET),
                    Ok(()),
                    "{} of {workers}: stranded beside {} parked worker(s)",
                    prio.name_prefix(),
                    pq.parking.sleepers()
                );
            }
        }
    }

    /// The other side of the rule: the claim was for the entry its worker
    /// takes, so nobody else is woken for it.
    #[test]
    fn a_claim_on_a_worker_leaving_its_park_wakes_nobody_for_an_empty_band() {
        for prio in CallbackPriority::ALL {
            let pool = CallbackPool::with_config(8, 3);
            let pq = &pool.queues[prio.index()];
            let (stopped, gates) = hold_leaving_workers(pq);
            let (ran_tx, ran) = mpsc::channel();
            request_waking_nobody(pq, Box::new(move || ran_tx.send(()).unwrap()));
            pq.parking.wake_one();
            assert_eq!(stopped.recv_timeout(fact_budget::FACT_BUDGET), Ok(0));
            pq.parking.wake_one();
            assert!(!pq.parking.slot_asleep(0), "the second claim hit worker 0");
            let wakes = pq.parking.wakes_for_test();
            drop(gates);
            assert_eq!(ran.recv_timeout(fact_budget::FACT_BUDGET), Ok(()));
            assert_eq!(pq.parking.wakes_for_test(), wakes, "{}", prio.name_prefix());
        }
    }

    /// The rescue case: a band of `WORKERS`, one per CPU, `busy` of them held
    /// inside callbacks and the rest parked, and a SCHED_FIFO hog holding the
    /// CPU of the worker the next wake goes to for `HOG`. Then `requests`
    /// requests, `pace` apart, from a thread on another CPU. Returns the worst
    /// request-to-run latency, or `None` with the reason printed when this
    /// machine cannot pin threads or enter SCHED_FIFO.
    #[cfg(target_os = "linux")]
    fn worst_latency_behind_a_preempted_wakee(
        name: &str,
        busy: usize,
        requests: usize,
        pace: Duration,
    ) -> Option<Duration> {
        const WORKERS: usize = 4;
        const HOG: Duration = Duration::from_millis(100);
        let skip = |why: String| {
            eprintln!("SKIPPED: {name}: {why}");
            None
        };
        let cpus = allowed_cpus();
        if cpus.len() < WORKERS + 1 {
            return skip(format!(
                "needs {} CPUs, this thread may use {cpus:?}",
                WORKERS + 1
            ));
        }
        if let Err(why) = pin(0, cpus[WORKERS]) {
            return skip(why);
        }
        let exec = DedicatedExecutor::new(name, ThreadPriority::Custom(18), WORKERS)
            .expect("executor starts");
        // Parked, so each has named itself; a parked worker takes the new
        // mask when it is next woken.
        let parked = Instant::now();
        while !(exec.queue.is_idle() && exec.queue.parking.every_slot_asleep()) {
            assert!(
                parked.elapsed() < fact_budget::FACT_BUDGET,
                "the band's workers never parked"
            );
            std::thread::yield_now();
        }
        for (j, &cpu) in cpus.iter().take(WORKERS).enumerate() {
            let Some(tid) = thread_named(&format!("{name}-{j}")) else {
                return skip(format!("worker {name}-{j} not found under /proc/self/task"));
            };
            if let Err(why) = pin(tid, cpu) {
                return skip(why);
            }
        }

        let handle = exec.handle();
        // Each held callback is entered before the next is pushed, so each
        // holds a worker of its own: slots 0 to `busy`, the lowest asleep
        // first, as every wake scan goes.
        let mut held = Vec::new();
        for j in 0..busy {
            let (entered_tx, entered_rx) = mpsc::channel();
            let (release_tx, release_rx) = mpsc::channel::<()>();
            held.push(release_tx);
            handle
                .request(
                    CallbackPriority::Low,
                    Box::new(move || {
                        entered_tx.send(()).unwrap();
                        let _ = release_rx.recv();
                    }),
                )
                .unwrap();
            entered_rx
                .recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the held callback started");
            assert!(!exec.queue.parking.slot_asleep(j), "held on worker {j}");
        }
        let settled = Instant::now();
        while !(exec.queue.queue.is_empty()
            && (busy..WORKERS).all(|j| exec.queue.parking.slot_asleep(j)))
        {
            assert!(
                settled.elapsed() < fact_budget::FACT_BUDGET,
                "the free workers never parked"
            );
            std::thread::yield_now();
        }
        let (hog, hog_prio) = match fifo_hog(cpus[busy], HOG) {
            Ok(h) => h,
            Err(why) => return skip(why),
        };
        let wakee = thread_named(&format!("{name}-{busy}")).expect("the wakee is alive");
        // SAFETY: reads the scheduling class of a thread of this process.
        let (policy, prio) = unsafe {
            let mut param: libc::sched_param = std::mem::zeroed();
            libc::sched_getparam(wakee, &mut param);
            (libc::sched_getscheduler(wakee), param.sched_priority)
        };
        if (policy == libc::SCHED_FIFO || policy == libc::SCHED_RR) && prio >= hog_prio {
            hog.join().unwrap();
            return skip(format!(
                "worker {busy} runs at real-time priority {prio}, which a hog at \
                 {hog_prio} does not preempt"
            ));
        }

        let worst_us = Arc::new(AtomicU64::new(0));
        let (ran_tx, ran_rx) = mpsc::channel();
        for i in 0..requests {
            if i > 0 {
                // not-a-wait: the spacing between requests is the stimulus; a
                // longer gap adds to no request's latency.
                std::thread::sleep(pace);
            }
            let (worst_us, ran_tx) = (Arc::clone(&worst_us), ran_tx.clone());
            let asked = Instant::now();
            handle
                .request(
                    CallbackPriority::Low,
                    Box::new(move || {
                        worst_us.fetch_max(asked.elapsed().as_micros() as u64, Ordering::SeqCst);
                        ran_tx.send(()).unwrap();
                    }),
                )
                .unwrap();
        }
        for i in 0..requests {
            ran_rx
                .recv_timeout(fact_budget::FACT_BUDGET)
                .unwrap_or_else(|_| panic!("only {i} of {requests} requests ran"));
        }
        hog.join().unwrap();
        drop(held);
        let worst = Duration::from_micros(worst_us.load(Ordering::SeqCst));
        eprintln!("{name}: worst latency {worst:?} behind a {HOG:?} hog");
        Some(worst)
    }

    /// The bound both rescue cases are held to: well clear of the 1 ms pace
    /// and of scheduling noise on a loaded host, well short of the 100 ms
    /// the hog holds a stranded batch for.
    #[cfg(target_os = "linux")]
    const RESCUED_WITHIN: Duration = Duration::from_millis(25);

    /// Requests 1 ms apart: the request after the one whose wakee is held off
    /// its CPU must bring another worker, not join the stranded batch.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_preempted_wakee_does_not_strand_requests_a_millisecond_apart() {
        let Some(worst) =
            worst_latency_behind_a_preempted_wakee("cbpaced", 0, 20, Duration::from_millis(1))
        else {
            return;
        };
        assert!(
            worst < RESCUED_WITHIN,
            "worst latency {worst:?} behind a preempted wakee"
        );
    }

    /// 21 requests at once: every request after the first lands in the batch
    /// the preempted wakee was woken for, so no later request comes to
    /// notice that it stalled.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_preempted_wakee_does_not_strand_a_burst() {
        let Some(worst) = worst_latency_behind_a_preempted_wakee("cbburst", 0, 21, Duration::ZERO)
        else {
            return;
        };
        assert!(
            worst < RESCUED_WITHIN,
            "worst latency {worst:?} behind a preempted wakee"
        );
    }

    /// Two workers held inside callbacks and the wakee held off its CPU: the
    /// requests joining its batch must wake the fourth, not trust the two
    /// that will not read the inbox until their callbacks return.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_preempted_wakee_beside_busy_workers_does_not_strand_a_burst() {
        let Some(worst) = worst_latency_behind_a_preempted_wakee("cbheld", 2, 21, Duration::ZERO)
        else {
            return;
        };
        assert!(
            worst < RESCUED_WITHIN,
            "worst latency {worst:?} behind a preempted wakee beside two busy workers"
        );
    }

    /// `used` and the high-water mark share one word, so the two boundaries of
    /// that word are worth separating: a reset must not disturb the count, and
    /// it must leave the mark at that count rather than at zero —
    /// `epicsRingPointerResetHighWaterMark` is `highWaterMark = used`
    /// (`epicsRingPointer.h:339-343`), and `callbackQueueStatus` is called on
    /// a live band, not a drained one.
    ///
    /// Tested on the band directly: a band with a worker has no state a test
    /// can hold still.
    #[test]
    fn a_high_water_reset_leaves_the_queued_entries_counted() {
        let pq = PriorityQueue::new(4, 1, armed());
        for _ in 0..3 {
            pq.request("cbLow", Box::new(|| {})).unwrap();
        }
        let st = pq.stats(false);
        assert_eq!((st.num_used, st.max_used), (3, 3));

        let st = pq.stats(true);
        assert_eq!(
            (st.num_used, st.max_used),
            (3, 3),
            "the reset sampled first"
        );
        let st = pq.stats(false);
        assert_eq!(st.num_used, 3, "the reset dropped the entries' count");
        assert_eq!(
            st.max_used, 3,
            "the reset put the mark below the entries already queued"
        );

        pq.request("cbLow", Box::new(|| {})).unwrap();
        let st = pq.stats(false);
        assert_eq!((st.num_used, st.max_used), (4, 4));
    }

    /// The ring's capacity boundary, on the band itself: `capacity` pushes go
    /// in and every one after that is refused by the slot supply, the episode
    /// counted once.
    #[test]
    fn the_capacity_boundary_refuses_every_push_past_it() {
        let pq = PriorityQueue::new(2, 1, armed());
        assert!(pq.request("cbLow", Box::new(|| {})).is_ok());
        assert!(pq.request("cbLow", Box::new(|| {})).is_ok());
        assert_eq!(
            pq.request("cbLow", Box::new(|| {})),
            Err(CallbackError::QueueFull)
        );
        assert_eq!(
            pq.request("cbLow", Box::new(|| {})),
            Err(CallbackError::QueueFull)
        );
        assert_eq!(pq.overflow_count(), 1);
        assert_eq!(pq.stats(false).num_used, 2, "a refused push took no slot");
    }

    /// A full band is counted and reported once per episode: the first
    /// refusal since a ring slot last came back, none of the rest, and the
    /// first again once a slot is back — #996's `queueOverflow`, which
    /// `nodesRan` clears.
    #[test]
    fn a_full_band_reports_once_until_a_slot_comes_back() {
        let pq = PriorityQueue::new(1, 1, armed());
        let refused = || pq.request("cbLow", Box::new(|| {})) == Err(CallbackError::QueueFull);
        pq.request("cbLow", Box::new(|| {})).unwrap();
        assert!((0..3).all(|_| refused()));
        assert_eq!(pq.overflow_count(), 1, "three refusals in one episode");

        assert!(
            pq.queue
                .pop_into::<false>(&mut pq.queue.returns(0), &mut ReadyCursor::new())
                .is_some()
        );
        pq.request("cbLow", Box::new(|| {})).unwrap();
        assert!(refused());
        assert_eq!(pq.overflow_count(), 2, "a slot came back between the two");
    }

    /// A task entry takes no ring slot, so a full band still accepts one —
    /// the property `Queued::Task` exists for. The band-level twin of
    /// `a_full_ring_still_takes_a_task_entry`, at the boundary where the ring
    /// is exactly full.
    #[test]
    fn a_full_band_still_takes_a_task_entry() {
        let pq = PriorityQueue::new(1, 1, armed());
        pq.request("cbLow", Box::new(|| {})).unwrap();
        assert_eq!(
            pq.request("cbLow", Box::new(|| {})),
            Err(CallbackError::QueueFull)
        );
        pq.schedule_task(OnceRun::entry(|| {}));
        assert_eq!(
            pq.stats(false).num_used,
            1,
            "the task entry was charged to the ring"
        );
    }

    /// An entry left queued when its band is torn down never ran, so it
    /// cancels its task.
    #[test]
    fn a_task_entry_dropped_with_its_band_cancels_the_task() {
        struct Flag(AtomicBool);
        impl Run for Flag {
            fn run(self: Arc<Self>) {}
            fn cancel_unrun(&self) {
                self.0.store(true, Ordering::SeqCst);
            }
        }
        let flag = Arc::new(Flag(AtomicBool::new(false)));
        let pq = PriorityQueue::new(1, 1, armed());
        pq.schedule_task(TaskEntry::new(Arc::clone(&flag) as Arc<dyn Run>));
        assert!(!flag.0.load(Ordering::SeqCst), "cancelled while queued");
        drop(pq);
        assert!(
            flag.0.load(Ordering::SeqCst),
            "the un-run entry was dropped silently"
        );
    }

    /// A cell body that counts its runs and reports each one.
    struct Count {
        runs: AtomicUsize,
        tx: std::sync::Mutex<mpsc::Sender<usize>>,
        /// Requests the body makes of its own cell, once each.
        requeue: std::sync::Mutex<Option<(CallbackHandle, Arc<CallbackCell<Count>>)>>,
    }

    impl CallbackBody for Count {
        fn run(&self) {
            let n = self.runs.fetch_add(1, Ordering::SeqCst) + 1;
            if let Some((h, cell)) = self.requeue.lock().unwrap().take() {
                assert!(!cell.is_queued(), "the cell runs while still queued");
                h.request_cell(CallbackPriority::Low, &cell).unwrap();
            }
            self.tx.lock().unwrap().send(n).unwrap();
        }
    }

    fn count_cell() -> (Arc<CallbackCell<Count>>, mpsc::Receiver<usize>) {
        let (tx, rx) = mpsc::channel();
        let cell = CallbackCell::new(Count {
            runs: AtomicUsize::new(0),
            tx: std::sync::Mutex::new(tx),
            requeue: std::sync::Mutex::new(None),
        });
        (cell, rx)
    }

    fn hold_worker(pool: &CallbackPool) -> mpsc::Sender<()> {
        hold_worker_of(pool, CallbackPriority::Low)
    }

    /// Pin the band's only worker inside a callback until the sender drops.
    fn hold_worker_of(pool: &CallbackPool, priority: CallbackPriority) -> mpsc::Sender<()> {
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

    #[test]
    fn a_pool_is_drained_when_what_any_band_was_given_has_run() {
        let mut pool = CallbackPool::with_config(4, 1);
        assert!(pool.drained(), "given nothing");

        for priority in CallbackPriority::ALL {
            let gate = hold_worker_of(&pool, priority);
            assert!(!pool.drained(), "running at {priority:?}");
            let (cell, rx) = count_cell();
            pool.request_cell(priority, &cell).unwrap();
            drop(gate);
            rx.recv_timeout(T).unwrap();
            while !pool.drained() {
                std::thread::yield_now();
            }
        }
        pool.shutdown();
        assert!(pool.drained(), "stopped");
    }

    /// Requests of a queued cell are taken by its pending run: one run.
    #[test]
    fn a_queued_cell_takes_a_second_request_into_its_pending_run() {
        let mut pool = CallbackPool::with_config(4, 1);
        let gate = hold_worker(&pool);
        let (cell, rx) = count_cell();
        for _ in 0..3 {
            assert_eq!(pool.request_cell(CallbackPriority::Low, &cell), Ok(()));
        }
        assert!(cell.is_queued());
        drop(gate);
        assert_eq!(rx.recv_timeout(T).unwrap(), 1);
        assert!(rx.recv_timeout(Duration::from_millis(100)).is_err());
        assert!(!cell.is_queued());
        pool.shutdown();
    }

    /// The cell is idle when its body runs, so the body's own request queues
    /// it once more, and a request after a run queues it again.
    #[test]
    fn a_cell_requested_from_its_own_run_runs_again() {
        let mut pool = CallbackPool::with_config(4, 1);
        let (cell, rx) = count_cell();
        *cell.body().requeue.lock().unwrap() = Some((pool.handle(), Arc::clone(&cell)));
        pool.request_cell(CallbackPriority::Low, &cell).unwrap();
        assert_eq!(rx.recv_timeout(T).unwrap(), 1);
        assert_eq!(rx.recv_timeout(T).unwrap(), 2);
        pool.request_cell(CallbackPriority::Low, &cell).unwrap();
        assert_eq!(rx.recv_timeout(T).unwrap(), 3);
        pool.shutdown();
    }

    /// A band of one ring slot, its worker held and the slot taken by an
    /// ad-hoc request whose run is reported on the returned receiver.
    fn full_band(pool: &CallbackPool) -> (mpsc::Sender<()>, mpsc::Receiver<()>) {
        let gate = hold_worker(pool);
        let (ran_tx, ran_rx) = mpsc::channel();
        pool.request(
            CallbackPriority::Low,
            Box::new(move || ran_tx.send(()).unwrap()),
        )
        .unwrap();
        (gate, ran_rx)
    }

    /// A cell takes no ring slot: requested on a full band it is queued, runs
    /// after the ring entry ahead of it, and no overflow is counted.
    #[test]
    fn a_cell_request_on_a_full_band_still_runs() {
        let mut pool = CallbackPool::with_config(1, 1);
        let (gate, ring_ran) = full_band(&pool);
        let (cell, rx) = count_cell();
        assert_eq!(pool.request_cell(CallbackPriority::Low, &cell), Ok(()));
        assert!(cell.is_queued());
        drop(gate);
        assert_eq!(rx.recv_timeout(T).unwrap(), 1);
        assert!(
            ring_ran.try_recv().is_ok(),
            "the cell ran before the ring entry ahead of it"
        );
        assert_eq!(pool.overflow_count(CallbackPriority::Low), 0);
        pool.shutdown();
    }

    /// Requests of a cell already queued on a full band are taken by its
    /// pending run: one run, however many requests.
    #[test]
    fn a_cell_queued_on_a_full_band_is_not_queued_twice() {
        let mut pool = CallbackPool::with_config(1, 1);
        let (gate, _ring_ran) = full_band(&pool);
        let (cell, rx) = count_cell();
        for _ in 0..3 {
            assert_eq!(pool.request_cell(CallbackPriority::Low, &cell), Ok(()));
        }
        drop(gate);
        // `stop` returns once every request the band took has run.
        pool.stop();
        assert_eq!(rx.try_iter().collect::<Vec<_>>(), [1]);
        assert!(!cell.is_queued());
        pool.shutdown();
    }

    /// The ring stays bounded beside the cells: an ad-hoc request on a full
    /// band is refused and never run, with a cell queued or not, and a cell
    /// entry returns no ring slot, so the episode is counted once.
    #[test]
    fn an_ad_hoc_request_on_a_full_band_is_still_refused() {
        let mut pool = CallbackPool::with_config(1, 1);
        let (gate, _ring_ran) = full_band(&pool);
        let (cell, cell_rx) = count_cell();
        let (refused_tx, refused_rx) = mpsc::channel();
        let refused = refused_tx.clone();
        assert_eq!(
            pool.request(
                CallbackPriority::Low,
                Box::new(move || refused.send(()).unwrap())
            ),
            Err(CallbackError::QueueFull)
        );
        pool.request_cell(CallbackPriority::Low, &cell).unwrap();
        assert_eq!(
            pool.request(
                CallbackPriority::Low,
                Box::new(move || refused_tx.send(()).unwrap())
            ),
            Err(CallbackError::QueueFull)
        );
        assert_eq!(pool.overflow_count(CallbackPriority::Low), 1);
        drop(gate);
        pool.stop();
        assert_eq!(cell_rx.try_iter().collect::<Vec<_>>(), [1]);
        assert!(refused_rx.try_recv().is_err());
        pool.shutdown();
    }

    /// A cell left in a band that is torn down, or refused, is idle
    /// afterwards and never runs.
    #[test]
    fn a_cell_dropped_with_its_band_is_idle_again() {
        let (cell, rx) = count_cell();
        let pq = PriorityQueue::new(1, 1, armed());
        let entry = || Arc::clone(&cell) as Arc<dyn CellRun>;
        assert!(pq.request_cell("test", &*cell, entry).is_ok());
        assert!(cell.is_queued());
        drop(pq);
        assert!(!cell.is_queued(), "the un-run entry left the cell claimed");

        let pool = CallbackPool::new();
        let h = pool.handle();
        drop(pool);
        assert_eq!(
            h.request_cell(CallbackPriority::Low, &cell),
            Err(CallbackError::NotInit)
        );
        assert!(!cell.is_queued());
        assert!(rx.try_recv().is_err());
    }

    /// A request its body declines is refused, not answered as one that a
    /// run will take.
    #[test]
    fn a_declined_cell_request_is_refused() {
        struct Declines;
        impl CallbackBody for Declines {
            fn admits(&self) -> bool {
                false
            }
            fn run(&self) {
                unreachable!("a declined request ran");
            }
        }
        let pool = CallbackPool::with_config(1, 1);
        let cell = CallbackCell::new(Declines);
        assert_eq!(
            pool.request_cell(CallbackPriority::Low, &cell),
            Err(CallbackError::NotInit)
        );
        assert!(!cell.is_queued());
    }

    /// A body that panics leaves the band running and the cell requestable.
    #[test]
    fn a_panicking_cell_body_leaves_the_cell_idle() {
        struct Boom(AtomicUsize, std::sync::Mutex<mpsc::Sender<()>>);
        impl CallbackBody for Boom {
            fn run(&self) {
                let first = self.0.fetch_add(1, Ordering::SeqCst) == 0;
                self.1.lock().unwrap().send(()).unwrap();
                if first {
                    panic!("first run");
                }
            }
        }
        let mut pool = CallbackPool::with_config(4, 1);
        let (tx, rx) = mpsc::channel();
        let cell = CallbackCell::new(Boom(AtomicUsize::new(0), std::sync::Mutex::new(tx)));
        for _ in 0..2 {
            pool.request_cell(CallbackPriority::Low, &cell).unwrap();
            rx.recv_timeout(T).unwrap();
            let deadline = crate::runtime::time::deadline_from_now(T);
            while cell.is_queued() {
                assert!(Instant::now() < deadline, "the cell stayed queued");
                std::thread::yield_now();
            }
        }
        assert_eq!(cell.body().0.load(Ordering::SeqCst), 2);
        pool.shutdown();
    }

    /// A request taken by the pending run is served by it: the run sees what
    /// the requester wrote first. Probabilistic — store buffering loses one
    /// request in ~600k trials under a plain-store clear — and time-bounded.
    #[test]
    fn a_coalesced_request_is_seen_by_the_pending_run() {
        struct Latest {
            latest: AtomicUsize,
            seen: AtomicUsize,
        }
        impl CallbackBody for Latest {
            fn run(&self) {
                let v = self.latest.load(Ordering::Acquire);
                self.seen.fetch_max(v, Ordering::AcqRel);
            }
        }
        const N: usize = 50;
        let mut pool = CallbackPool::with_config(1024, 1);
        let budget = crate::runtime::time::deadline_from_now(Duration::from_secs(2));
        let (mut trials, mut lost) = (0usize, 0usize);
        while Instant::now() < budget {
            let cell = CallbackCell::new(Latest {
                latest: AtomicUsize::new(0),
                seen: AtomicUsize::new(0),
            });
            for i in 1..=N {
                cell.body().latest.store(i, Ordering::Release);
                pool.request_cell(CallbackPriority::Low, &cell).unwrap();
            }
            let deadline = crate::runtime::time::deadline_from_now(T);
            while cell.body().seen.load(Ordering::Acquire) != N && Instant::now() < deadline {
                std::thread::yield_now();
            }
            lost += usize::from(cell.body().seen.load(Ordering::Acquire) != N);
            trials += 1;
        }
        pool.shutdown();
        assert_eq!(
            lost, 0,
            "{lost} of {trials} trials left the last request unserved"
        );
    }

    /// One slot of the stress test below: a callback identity the band is
    /// asked to run thousands of times from several threads at once.
    struct StressSlot {
        priority: CallbackPriority,
        /// Pushes the band ACCEPTED. Raised by whoever pushed, never by a
        /// worker, so a run can never inflate it.
        accepted: AtomicUsize,
        ran: AtomicUsize,
        /// Requeue myself from inside the callback while this is positive.
        chain: AtomicI64,
    }

    /// One push, counted only if the band took it; `Err` is a full ring, which
    /// the caller decides what to do about. The callback it queues is the
    /// stress load: it holds its worker now and then, and while `chain` lasts
    /// it queues itself again — so a worker is a requester too.
    fn stress_request(
        h: CallbackHandle,
        slots: Arc<Vec<StressSlot>>,
        j: usize,
    ) -> Result<(), CallbackError> {
        let inner = h.clone();
        let mine = Arc::clone(&slots);
        let priority = slots[j].priority;
        let cb = Box::new(move || {
            let again = {
                let s = &mine[j];
                // Hold this worker, so the rest of the batch has to find the
                // others — C's `slotCallback` sleeps on the same cadence.
                if s.ran.fetch_add(1, Ordering::AcqRel).is_multiple_of(128) {
                    std::thread::sleep(Duration::from_millis(1));
                }
                s.chain.fetch_sub(1, Ordering::AcqRel) > 0
            };
            if again {
                // A refusal here loses a chain link, not an entry: nothing was
                // accepted, so nothing is owed a run.
                let _ = stress_request(inner, mine, j);
            }
        });
        h.request(priority, cb)?;
        slots[j].accepted.fetch_add(1, Ordering::AcqRel);
        Ok(())
    }

    /// The whole band under the load it was built for, as C's
    /// `callbackStressTest` runs it (PR #996): four requester threads each
    /// pushing to six slots spread over the three priorities, four workers per
    /// band, callbacks that sleep inside so their worker is held, and
    /// callbacks that queue themselves again.
    ///
    /// Two properties, and they are the two a lost wake-up or a leaked slot
    /// breaks: **every accepted request runs exactly once**, and once the
    /// requesters are done **every band returns to idle and stays there**.
    /// Counted per slot, because a lost entry and a double run cancel in a
    /// sum.
    ///
    /// Three rounds, each starting from that idle state, so a round also
    /// covers the first request into a fully-asleep band — the one case where
    /// the requester's own wake is all that can start the work.
    ///
    /// A full ring is not what this measures: a refused push backs off and
    /// retries, and only an accepted one is owed a run.
    #[test]
    fn the_band_runs_every_accepted_request_once_and_returns_to_idle() {
        const WORKERS: usize = 4;
        const REQUESTERS: usize = 4;
        const SLOTS: usize = 6;
        const REQUESTS: usize = 4000;
        const CHAIN: i64 = 50;
        const ROUNDS: usize = 3;

        let pool = CallbackPool::with_per_priority_config(2048, [WORKERS; NUM_CALLBACK_PRIORITIES]);
        let h = pool.handle();
        let slots: Arc<Vec<StressSlot>> = Arc::new(
            (0..SLOTS)
                .map(|j| StressSlot {
                    priority: CallbackPriority::ALL[j % NUM_CALLBACK_PRIORITIES],
                    accepted: AtomicUsize::new(0),
                    ran: AtomicUsize::new(0),
                    chain: AtomicI64::new(0),
                })
                .collect(),
        );

        for round in 1..=ROUNDS {
            for s in slots.iter() {
                s.accepted.store(0, Ordering::Release);
                s.ran.store(0, Ordering::Release);
                s.chain.store(CHAIN, Ordering::Release);
            }

            let threads: Vec<_> = (0..REQUESTERS)
                .map(|t| {
                    let h = h.clone();
                    let slots = Arc::clone(&slots);
                    std::thread::spawn(move || {
                        let mut seed = t as u32 + 1;
                        for _ in 0..REQUESTS {
                            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
                            let j = (seed >> 16) as usize % SLOTS;
                            while stress_request(h.clone(), Arc::clone(&slots), j).is_err() {
                                std::thread::sleep(Duration::from_millis(1));
                            }
                        }
                    })
                })
                .collect();
            for t in threads {
                t.join().expect("a requester thread");
            }

            let deadline = crate::runtime::time::deadline_from_now(T);
            while !pool.is_idle() {
                assert!(
                    Instant::now() < deadline,
                    "round {round}: the band never returned to idle"
                );
                std::thread::yield_now();
            }
            // Idle once is not idle: a worker could be between its park and
            // its next look at the queue. Nothing is pushing any more, so
            // this has to still hold.
            std::thread::sleep(Duration::from_millis(50));
            assert!(
                pool.is_idle(),
                "round {round}: the band left idle with nothing to run"
            );

            for (j, s) in slots.iter().enumerate() {
                assert_eq!(
                    s.ran.load(Ordering::Acquire),
                    s.accepted.load(Ordering::Acquire),
                    "round {round} slot {j}: an accepted request did not run exactly once"
                );
            }
            for p in CallbackPriority::ALL {
                assert_eq!(
                    pool.stats(p, false).num_used,
                    0,
                    "round {round}: {p:?} still holds entries"
                );
            }
        }
    }

    /// A flag a callback sets when it runs.
    fn runs(flag: &Arc<AtomicBool>) -> Callback {
        let flag = flag.clone();
        Box::new(move || flag.store(true, Ordering::SeqCst))
    }

    /// C `callbackRequest` refuses with `S_db_notInit` before `callbackInit`
    /// (`callback.c:360-363`).
    #[test]
    fn a_request_before_init_is_refused() {
        let pool = CallbackPool::new_uninitialized();
        let ran = Arc::new(AtomicBool::new(false));
        assert_eq!(
            pool.request(CallbackPriority::Low, runs(&ran)),
            Err(CallbackError::NotInit)
        );
        pool.init();
        pool.request(CallbackPriority::Low, runs(&ran)).unwrap();
        pool.stop();
        assert!(ran.load(Ordering::SeqCst));
    }

    /// Boundary: a band part of the way through [`PriorityQueue::open`]. Its
    /// first worker, idle, sleeps there as before and after it.
    #[test]
    fn an_idle_worker_sleeps_while_its_band_is_being_widened() {
        let pq = Arc::new(PriorityQueue::new(0, 1, band_state::INIT));
        pq.finished.widen(2);
        pq.parking.widen(2);
        let band = pq.clone();
        let worker = std::thread::spawn(move || worker_loop(&band, 0));
        let started = Instant::now();
        while pq.parking.sleepers() == 0 {
            assert!(
                started.elapsed() < fact_budget::FACT_BUDGET,
                "the worker circles instead of sleeping"
            );
            std::thread::yield_now();
        }
        pq.request_shutdown();
        worker.join().unwrap();
    }

    /// `callbackInit` reads the sizes (`callback.c:300-335`): the first arming
    /// does, under the futures already on the bands, and nothing after it.
    #[test]
    fn the_first_arming_sizes_the_bands_under_what_runs_on_them() {
        use super::super::future_exec::spawn_future;
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        const BUDGET: Duration = fact_budget::FACT_BUDGET;
        const LOW: CallbackPriority = CallbackPriority::Low;
        const SIZE: usize = 5;
        const WORKERS: usize = 3;
        let pool = CallbackPool::new_uninitialized();
        let sizes = |pool: &CallbackPool| CallbackPriority::ALL.map(|p| pool.stats(p, false).size);

        let (done_tx, done_rx) = mpsc::channel();
        let (go, gone) = tokio::sync::oneshot::channel::<()>();
        let held = done_tx.clone();
        let _held = spawn_future(&pool.handle(), LOW, async move {
            gone.await.unwrap();
            held.send(()).unwrap();
        });
        let ran = done_tx.clone();
        let _ran = spawn_future(&pool.handle(), LOW, async move { ran.send(()).unwrap() });
        assert_eq!(done_rx.recv_timeout(BUDGET), Ok(()), "a future before init");
        assert!(!pool.is_sized());

        set_queue_size(SIZE);
        set_parallel_threads(WORKERS, Some(LOW));
        const SPAWNS: usize = 2_000;
        let (spawned_tx, spawned_rx) = mpsc::channel();
        std::thread::scope(|s| {
            for _ in 0..4 {
                s.spawn(|| {
                    for _ in 0..SPAWNS {
                        let tx = spawned_tx.clone();
                        drop(spawn_future(&pool.handle(), LOW, async move {
                            tx.send(()).unwrap()
                        }));
                    }
                });
            }
            spawned_rx.recv_timeout(BUDGET).unwrap();
            pool.init();
        });
        for n in 1..4 * SPAWNS {
            let ran = spawned_rx.recv_timeout(BUDGET);
            assert_eq!(ran, Ok(()), "future {n} spawned beside the arming");
        }
        assert_eq!(sizes(&pool), [SIZE; NUM_CALLBACK_PRIORITIES]);
        go.send(()).unwrap();
        assert_eq!(done_rx.recv_timeout(BUDGET), Ok(()), "the held future");

        // Every worker of the widened band takes a callback of its own.
        let inside = Arc::new(AtomicUsize::new(0));
        let (met_tx, met_rx) = mpsc::channel();
        for _ in 0..WORKERS {
            let (inside, met) = (inside.clone(), met_tx.clone());
            let all_in = move || {
                inside.fetch_add(1, Ordering::SeqCst);
                let deadline = crate::runtime::time::deadline_from_now(BUDGET);
                while inside.load(Ordering::SeqCst) < WORKERS && Instant::now() < deadline {
                    std::thread::yield_now();
                }
                met.send(inside.load(Ordering::SeqCst)).unwrap();
            };
            pool.request(LOW, Box::new(all_in)).unwrap();
        }
        for _ in 0..WORKERS {
            assert_eq!(met_rx.recv(), Ok(WORKERS), "workers inside a callback");
        }

        // A band of one holds its size, and one more is an overflow.
        let (in_tx, in_rx) = mpsc::channel();
        let (out_tx, out_rx) = mpsc::channel::<()>();
        let pin = move || {
            in_tx.send(()).unwrap();
            let _ = out_rx.recv();
        };
        let high = CallbackPriority::High;
        pool.request(high, Box::new(pin)).unwrap();
        in_rx.recv_timeout(BUDGET).unwrap();
        for _ in 0..SIZE {
            pool.request(high, Box::new(|| {})).unwrap();
        }
        assert_eq!(
            pool.request(high, Box::new(|| {})),
            Err(CallbackError::QueueFull)
        );
        drop(out_tx);

        set_queue_size(SIZE + 1);
        set_parallel_threads(WORKERS + 1, None);
        pool.stop();
        pool.cleanup();
        pool.init();
        assert_eq!(sizes(&pool), [SIZE; NUM_CALLBACK_PRIORITIES]);
        assert_eq!(pool.workers.lock().len(), WORKERS + 2);
    }

    /// A second `callbackInit` warns and changes nothing (`callback.c:292-295`).
    #[test]
    fn a_second_init_leaves_the_bands_armed() {
        let pool = CallbackPool::new_uninitialized();
        pool.init();
        pool.init();
        assert!(pool.queues.iter().all(|pq| pq.state() == band_state::RUN));
        assert!(!pool.arm());
    }

    /// A starter that arrives while another is held inside its start, here
    /// `IoIntrPump::start`'s arm and first wake behind an `iocBuild`'s
    /// `callbackInit`, waits that start out: the wake is served, never
    /// refused as one made before `callbackInit`.
    #[test]
    fn a_wake_behind_a_held_start_is_served() {
        let pool = Arc::new(CallbackPool::new_uninitialized());
        let (inside_tx, inside_rx) = mpsc::channel();
        let (release_tx, release_rx) = mpsc::channel::<()>();
        let first = {
            let pool = pool.clone();
            std::thread::spawn(move || {
                start_hook::inside(move || {
                    inside_tx.send(()).unwrap();
                    let _ = release_rx.recv();
                });
                pool.init();
            })
        };
        inside_rx.recv_timeout(T).expect("the first start was held");

        let (cell, ran) = count_cell();
        let (seen_tx, seen_rx) = mpsc::channel();
        let second = {
            let pool = pool.clone();
            let cell = cell.clone();
            std::thread::spawn(move || {
                let waiting = seen_tx.clone();
                start_hook::waiting(move || waiting.send(None).unwrap());
                pool.arm();
                let wake = pool.request_cell(CallbackPriority::High, &cell);
                seen_tx.send(Some(wake)).unwrap();
            })
        };
        let mut seen = seen_rx.recv_timeout(T).expect("the second starter");
        release_tx.send(()).unwrap();
        first.join().unwrap();
        if seen.is_none() {
            seen = seen_rx.recv_timeout(T).expect("the wake after the wait");
        }
        second.join().unwrap();
        assert_eq!(seen, Some(Ok(())), "the wake was refused");
        assert_eq!(ran.recv_timeout(T), Ok(1), "the wake was not run");
        pool.stop();
    }

    /// `callbackStop` returns once work queued before it has run: each
    /// `callbackTask` empties its ring before it sees the stop
    /// (`callback.c:210-235`).
    #[test]
    fn a_request_before_the_stop_runs_before_it_returns() {
        let pool = CallbackPool::with_config(8, 1);
        let ran = Arc::new(AtomicBool::new(false));
        let flag = ran.clone();
        pool.request(
            CallbackPriority::Low,
            Box::new(move || {
                std::thread::sleep(Duration::from_millis(50));
                flag.store(true, Ordering::SeqCst);
            }),
        )
        .unwrap();
        pool.stop();
        assert!(ran.load(Ordering::SeqCst));
    }

    /// A band is not drained while a callback of its own runs, however many
    /// co-workers find it empty, so what that callback requests of it runs
    /// before `callbackStop` returns.
    #[test]
    fn a_request_to_the_band_being_drained_runs_before_the_stop_returns() {
        for workers in [1, 2] {
            let pool = CallbackPool::with_config(8, workers);
            let ran = Arc::new(AtomicBool::new(false));
            let (band, handle, inner) = (
                Arc::clone(&pool.queues[CallbackPriority::Medium.index()]),
                pool.handle(),
                runs(&ran),
            );
            pool.request(
                CallbackPriority::Medium,
                Box::new(move || {
                    while band.state() != band_state::STOPPING {
                        std::thread::yield_now();
                    }
                    handle.request(CallbackPriority::Medium, inner).unwrap();
                }),
            )
            .unwrap();
            pool.stop();
            assert!(ran.load(Ordering::SeqCst), "{workers} workers");
        }
    }

    /// Takes one item a run and requests the next one's.
    struct Turns {
        cell: std::sync::Weak<CallbackCell<Turns>>,
        band: CallbackHandle,
        left: AtomicUsize,
        order: mpsc::Sender<&'static str>,
    }

    impl CallbackBody for Turns {
        fn run(&self) {
            self.order.send("item").unwrap();
            if self.left.fetch_sub(1, Ordering::SeqCst) > 1 {
                let cell = self.cell.upgrade().unwrap();
                self.band
                    .request_cell(CallbackPriority::Low, &cell)
                    .unwrap();
            }
        }
    }

    /// A cell that requests itself for each item left goes behind what the
    /// band has queued, and every item runs before `callbackStop` returns.
    #[test]
    fn a_cell_taking_turns_alternates_with_the_band_and_ends_before_the_stop() {
        let pool = CallbackPool::with_config(8, 1);
        let gate = hold_worker(&pool);
        let (order_tx, order) = mpsc::channel();
        let turns = CallbackCell::new_cyclic(|cell| Turns {
            cell: cell.clone(),
            band: pool.handle(),
            left: AtomicUsize::new(3),
            order: order_tx.clone(),
        });
        pool.request_cell(CallbackPriority::Low, &turns).unwrap();
        for _ in 0..2 {
            let (handle, order) = (pool.handle(), order_tx.clone());
            let again = Box::new(move || {
                order.send("other").unwrap();
                let last = Box::new(move || order.send("last").unwrap());
                handle.request(CallbackPriority::Low, last).unwrap();
            });
            pool.request(CallbackPriority::Low, again).unwrap();
        }
        drop(gate);
        pool.stop();
        let ran: Vec<_> = order.try_iter().collect();
        assert_eq!(
            ran,
            ["item", "other", "other", "item", "last", "last", "item"]
        );
    }

    /// A band drained before another refuses what that one's callbacks still
    /// request of it: `Ok` is only for a request a run will take.
    #[test]
    fn a_request_to_a_band_already_drained_is_refused() {
        let pool = CallbackPool::with_config(8, 1);
        let high = Arc::clone(&pool.queues[CallbackPriority::High.index()]);
        let busy = Arc::clone(&high);
        // A worker parked before the stop would leave its band unsealed.
        pool.request(
            CallbackPriority::High,
            Box::new(move || {
                while busy.state() != band_state::STOPPING {
                    std::thread::yield_now();
                }
            }),
        )
        .unwrap();
        let ran = Arc::new(AtomicBool::new(false));
        let (handle, late) = (pool.handle(), runs(&ran));
        let (cell, _) = count_cell();
        let late_cell = Arc::clone(&cell);
        let (answer_tx, answer) = mpsc::channel();
        pool.request(
            CallbackPriority::Medium,
            Box::new(move || {
                while high.state() != band_state::STOPPED {
                    std::thread::yield_now();
                }
                let _ = answer_tx.send(handle.request(CallbackPriority::High, late));
                let _ = answer_tx.send(handle.request_cell(CallbackPriority::High, &late_cell));
            }),
        )
        .unwrap();
        pool.stop();
        let answers: Vec<_> = answer.iter().collect();
        assert_eq!(answers, [Err(CallbackError::NotInit); 2]);
        assert!(!ran.load(Ordering::SeqCst));
        assert!(
            !cell.is_queued(),
            "the refused request left the cell claimed"
        );
    }

    /// C `callbackTask` leaves its drain the first time it finds its band
    /// empty (`callback.c:217-226`), whatever another band is doing: a
    /// band is not held open to requests while `callbackStop` waits on
    /// another one.
    #[test]
    fn a_band_found_empty_is_sealed_while_the_stop_waits_on_another() {
        let pool = Arc::new(CallbackPool::with_config(8, 1));
        let (low_started_tx, low_started) = std::sync::mpsc::channel();
        let (release_low, low_held) = std::sync::mpsc::channel::<()>();
        pool.request(
            CallbackPriority::Low,
            Box::new(move || {
                low_started_tx.send(()).unwrap();
                let _ = low_held.recv();
            }),
        )
        .unwrap();
        low_started.recv_timeout(T).unwrap();
        let medium = Arc::clone(&pool.queues[CallbackPriority::Medium.index()]);
        let band = Arc::clone(&medium);
        pool.request(
            CallbackPriority::Medium,
            Box::new(move || {
                while band.state() != band_state::STOPPING {
                    std::thread::yield_now();
                }
            }),
        )
        .unwrap();
        let stopper = {
            let pool = Arc::clone(&pool);
            std::thread::spawn(move || pool.stop())
        };
        let deadline = crate::runtime::time::deadline_from_now(T);
        while medium.state() != band_state::STOPPED {
            assert!(
                std::time::Instant::now() < deadline,
                "Medium left open while the stop waits on Low"
            );
            std::thread::sleep(Duration::from_millis(1));
        }
        release_low.send(()).unwrap();
        stopper.join().unwrap();
    }

    /// `callbackStop` on a band whose workers were told to exit (the
    /// `run_facility_loop` exit path's `request_shutdown`) seals it on the
    /// count alone: the shutdown bit is not part of the drain test.
    #[test]
    fn a_stop_seals_a_shut_down_band() {
        let pool = CallbackPool::with_config(8, 1);
        let ran = Arc::new(AtomicBool::new(false));
        pool.request(CallbackPriority::Medium, runs(&ran)).unwrap();
        let band = Arc::clone(&pool.queues[CallbackPriority::Medium.index()]);
        let finished = || -> u64 {
            band.finished
                .iter()
                .map(|f| f.0.load(Ordering::Acquire))
                .sum()
        };
        while finished() != 1 {
            std::thread::yield_now();
        }
        band.request_shutdown();
        let (done, stopped) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            pool.stop();
            let _ = done.send(());
        });
        assert!(
            stopped.recv_timeout(Duration::from_secs(5)).is_ok(),
            "callbackStop spun on the shut-down band"
        );
        assert_eq!(band.state(), band_state::STOPPED);
    }

    /// The workers stay up past `callbackStop`, and still a request is
    /// refused rather than taken by one.
    #[test]
    fn a_request_after_the_stop_is_refused() {
        let pool = CallbackPool::with_config(8, 1);
        pool.stop();
        let ran = Arc::new(AtomicBool::new(false));
        for priority in CallbackPriority::ALL {
            assert_eq!(
                pool.request(priority, runs(&ran)),
                Err(CallbackError::NotInit)
            );
        }
        assert_eq!(Arc::strong_count(&ran), 1, "a refused callback was kept");
        assert!(!ran.load(Ordering::SeqCst));
    }

    /// `callbackCleanup` is the way back to `cbInit`, and the next
    /// `callbackInit` arms the bands for a second IOC.
    #[test]
    fn cleanup_rearms_the_bands_for_a_second_ioc() {
        let pool = CallbackPool::new_uninitialized();
        pool.init();
        pool.stop();
        pool.cleanup();
        let ran = Arc::new(AtomicBool::new(false));
        assert_eq!(
            pool.request(CallbackPriority::Low, runs(&ran)),
            Err(CallbackError::NotInit)
        );
        pool.init();
        pool.request(CallbackPriority::Low, runs(&ran)).unwrap();
        pool.stop();
        assert!(ran.load(Ordering::SeqCst));
    }
}

#[cfg(test)]
mod rv_stop_race {
    use super::*;
    use std::sync::atomic::AtomicUsize;
    use std::time::Duration;

    /// RV: C callbackStop joins its workers, so no callback runs after it
    /// returns (callback.c:237-260).
    #[test]
    fn rv_nothing_runs_after_stop_returns() {
        // Like C's, `stop` returns once the band is found drained
        // (callback.c:217-226), which a requester outpacing the worker puts
        // off for as long as it keeps going: the hammer requests this many
        // times inside `stop`, then waits for it to return.
        const BUDGET_IN_STOP: usize = 4096;
        let mut late_total = 0;
        for _ in 0..300 {
            let pool = Arc::new(CallbackPool::with_config(1024, 1));
            let stopping = Arc::new(AtomicBool::new(false));
            let stopped = Arc::new(AtomicBool::new(false));
            let late = Arc::new(AtomicUsize::new(0));
            let quit = Arc::new(AtomicBool::new(false));
            let hammer = {
                let (pool, stopping, stopped, late, quit) = (
                    pool.clone(),
                    stopping.clone(),
                    stopped.clone(),
                    late.clone(),
                    quit.clone(),
                );
                std::thread::spawn(move || {
                    let mut budget = BUDGET_IN_STOP;
                    while !quit.load(Ordering::SeqCst) {
                        if stopping.load(Ordering::SeqCst) && !stopped.load(Ordering::SeqCst) {
                            if budget == 0 {
                                std::thread::yield_now();
                                continue;
                            }
                            budget -= 1;
                        }
                        let (s, l) = (stopped.clone(), late.clone());
                        let _ = pool.request(
                            CallbackPriority::Low,
                            Box::new(move || {
                                if s.load(Ordering::SeqCst) {
                                    l.fetch_add(1, Ordering::SeqCst);
                                }
                            }),
                        );
                    }
                })
            };
            std::thread::sleep(Duration::from_micros(200));
            stopping.store(true, Ordering::SeqCst);
            pool.stop();
            stopped.store(true, Ordering::SeqCst);
            std::thread::sleep(Duration::from_millis(2));
            quit.store(true, Ordering::SeqCst);
            hammer.join().unwrap();
            late_total += late.load(Ordering::SeqCst);
        }
        assert_eq!(late_total, 0, "callbacks ran after callbackStop returned");
    }
}

#[cfg(test)]
mod cancelled_in_turn {
    use super::*;
    use crate::runtime::background::{JoinFuture, spawn_future};
    use std::pin::Pin;
    use std::sync::mpsc;
    use std::task::{Context, Poll};
    use std::time::Instant;

    /// What the [`Parks`] tasks of one test have been through.
    struct Dropped {
        times: Vec<AtomicUsize>,
        /// The most drops open at once on one thread.
        deepest: AtomicUsize,
        wakers: Vec<std::sync::OnceLock<std::task::Waker>>,
    }

    impl Dropped {
        fn new(tasks: usize) -> Arc<Self> {
            Arc::new(Dropped {
                times: (0..tasks).map(|_| AtomicUsize::new(0)).collect(),
                deepest: AtomicUsize::new(0),
                wakers: (0..tasks).map(|_| std::sync::OnceLock::new()).collect(),
            })
        }

        fn times(&self) -> Vec<usize> {
            let times = self.times.iter();
            times.map(|t| t.load(Ordering::SeqCst)).collect()
        }

        /// Each task dropped once, none inside another's drop.
        fn assert_in_turn(&self) {
            let wrong = self.times().into_iter().filter(|t| *t != 1).count();
            assert_eq!(wrong, 0, "tasks not dropped exactly once");
            assert_eq!(self.deepest.load(Ordering::SeqCst), 1, "drops nested");
        }
    }

    thread_local! {
        static OPEN_DROPS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    }

    /// A task that never ends by itself; its drop is counted and runs `last`.
    struct Parks {
        dropped: Arc<Dropped>,
        at: usize,
        joins: Option<JoinFuture<()>>,
        last: Option<Callback>,
    }

    impl Parks {
        fn new(dropped: &Arc<Dropped>, at: usize, last: impl FnOnce() + Send + 'static) -> Self {
            Parks {
                dropped: Arc::clone(dropped),
                at,
                joins: None,
                last: Some(Box::new(last)),
            }
        }
    }

    impl Future for Parks {
        type Output = ();

        fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<()> {
            let _ = self.dropped.wakers[self.at].set(cx.waker().clone());
            match &mut self.joins {
                Some(joins) => Pin::new(joins).poll(cx).map(|_| ()),
                None => Poll::Pending,
            }
        }
    }

    impl Drop for Parks {
        fn drop(&mut self) {
            struct Open;
            impl Drop for Open {
                fn drop(&mut self) {
                    OPEN_DROPS.with(|open| open.set(open.get() - 1));
                }
            }
            let open = OPEN_DROPS.with(|open| {
                open.set(open.get() + 1);
                open.get()
            });
            let _open = Open;
            self.dropped.deepest.fetch_max(open, Ordering::SeqCst);
            self.dropped.times[self.at].fetch_add(1, Ordering::SeqCst);
            if let Some(last) = self.last.take() {
                last();
            }
        }
    }

    fn one_worker(name: &str) -> DedicatedExecutor {
        DedicatedExecutor::new(name, ThreadPriority::Custom(18), 1).expect("executor starts")
    }

    fn until_idle(exec: &DedicatedExecutor) {
        let by = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !exec.queue.is_idle() {
            assert!(Instant::now() < by, "the band never went idle");
            std::thread::yield_now();
        }
    }

    const CHAIN: usize = 100_000;

    fn on_a_small_stack(body: impl FnOnce() + Send + 'static) {
        let small = std::thread::Builder::new().stack_size(256 << 10);
        small.spawn(body).unwrap().join().unwrap();
    }

    /// Spawn the chain's `at`th task on a band that is shut down; its drop
    /// spawns the next.
    fn spawn_refused(band: CallbackHandle, dropped: Arc<Dropped>, at: usize) {
        let (next, seen) = (band.clone(), Arc::clone(&dropped));
        let parks = Parks::new(&dropped, at, move || {
            if at + 1 < seen.times.len() {
                spawn_refused(next, seen, at + 1);
            }
        });
        spawn_future(&band, CallbackPriority::Medium, parks);
    }

    #[test]
    fn a_shutdown_ends_a_long_chain_of_tasks_that_each_wake_the_next() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let mut exec = one_worker("WAKECHAIN");
        let dropped = Dropped::new(CHAIN);
        for at in 0..CHAIN {
            let seen = Arc::clone(&dropped);
            let parks = Parks::new(&dropped, at, move || {
                if let Some(next) = seen.wakers.get(at + 1) {
                    next.get().expect("polled").wake_by_ref();
                }
            });
            spawn_future(&exec.handle(), CallbackPriority::Medium, parks);
        }
        until_idle(&exec);
        on_a_small_stack(move || exec.shutdown());
        dropped.assert_in_turn();
    }

    #[test]
    fn a_shutdown_ends_a_long_chain_of_tasks_that_each_join_the_last() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let mut exec = one_worker("JOINCHAIN");
        let dropped = Dropped::new(CHAIN);
        let mut joins = None;
        for at in 0..CHAIN {
            let mut parks = Parks::new(&dropped, at, || {});
            parks.joins = joins.take();
            let task = spawn_future(&exec.handle(), CallbackPriority::Medium, parks);
            joins = Some(task);
        }
        until_idle(&exec);
        on_a_small_stack(move || exec.shutdown());
        dropped.assert_in_turn();
        assert!(joins.unwrap().is_finished());
    }

    #[test]
    fn a_long_chain_of_spawns_refused_in_each_others_drop_ends() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let mut exec = one_worker("SPAWNCHAIN");
        exec.shutdown();
        let dropped = Dropped::new(CHAIN);
        let (band, seen) = (exec.handle(), Arc::clone(&dropped));
        on_a_small_stack(move || spawn_refused(band, seen, 0));
        dropped.assert_in_turn();
    }

    /// Whether the thread's other locals are registered before the first
    /// cancel or after it, their destructors may drop a task.
    #[test]
    fn a_task_refused_in_a_thread_locals_destructor_is_cancelled_in_turn() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        struct AtExit(Option<(CallbackHandle, Arc<Dropped>)>);
        impl Drop for AtExit {
            fn drop(&mut self) {
                if let Some((band, dropped)) = self.0.take() {
                    spawn_refused(band, dropped, 0);
                }
            }
        }
        thread_local! {
            static AT_EXIT: std::cell::RefCell<AtExit> =
                const { std::cell::RefCell::new(AtExit(None)) };
        }
        let mut exec = one_worker("EXITCHAIN");
        exec.shutdown();
        for cancel_first in [false, true] {
            let (dropped, before) = (Dropped::new(CHAIN), Dropped::new(2));
            let (band, seen, first) = (exec.handle(), Arc::clone(&dropped), Arc::clone(&before));
            on_a_small_stack(move || {
                if cancel_first {
                    spawn_refused(band.clone(), Arc::clone(&first), 0);
                }
                AT_EXIT.with(|at_exit| at_exit.borrow_mut().0 = Some((band.clone(), seen)));
                if !cancel_first {
                    spawn_refused(band, first, 0);
                }
            });
            before.assert_in_turn();
            dropped.assert_in_turn();
        }
    }

    /// Only ever refused; tells it by calling the closure.
    struct Refused<F>(F);

    impl<F: Fn() + Send + Sync> Run for Refused<F> {
        fn run(self: Arc<Self>) {
            unreachable!("refused");
        }

        fn cancel_unrun(&self) {
            (self.0)();
        }
    }

    fn refuse(cancelled: impl Fn() + Send + Sync + 'static) {
        drop(TaskEntry::new(Arc::new(Refused(cancelled))));
    }

    #[test]
    fn a_panicking_cancel_ends_neither_the_turn_nor_the_tasks_behind_it() {
        let (tx, rx) = mpsc::channel();
        let tell = tx.clone();
        refuse(move || {
            for at in [1, 2] {
                let tell = tell.clone();
                refuse(move || {
                    tell.send(at).unwrap();
                    assert_ne!(at, 1, "the second's cancel");
                });
            }
            tell.send(0).unwrap();
            panic!("the first's cancel");
        });
        assert_eq!(rx.try_iter().collect::<Vec<_>>(), [0, 1, 2]);
        refuse(move || tx.send(3).unwrap());
        assert_eq!(rx.try_iter().collect::<Vec<_>>(), [3]);
    }

    /// An owner that shuts its executor down in its own drop finds the
    /// executor's tasks gone, as every other caller of `shutdown` does.
    #[test]
    fn a_shutdown_inside_a_tasks_drop_leaves_no_task_of_its_band() {
        let (mut outer, mut inner) = (one_worker("OUTEREXEC"), one_worker("INNEREXEC"));
        let dropped = Dropped::new(2);
        let of_inner = Parks::new(&dropped, 1, || {});
        spawn_future(&inner.handle(), CallbackPriority::Medium, of_inner);
        until_idle(&inner);
        let (tx, rx) = mpsc::channel();
        let seen = Arc::clone(&dropped);
        let owner = Parks::new(&dropped, 0, move || {
            inner.shutdown();
            tx.send(seen.times()).expect("send");
        });
        spawn_future(&outer.handle(), CallbackPriority::Medium, owner);
        until_idle(&outer);
        outer.shutdown();
        assert_eq!(rx.try_recv().expect("dropped by the shutdown"), [1, 1]);
    }
}
