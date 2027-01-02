//! Runtime-free future executor over the callback pool — the RTEMS backend for
//! [`crate::runtime::task::Reactor::spawn`] / [`crate::runtime::task::spawn_blocking`]
//! (decision A2, increment W3b).
//!
//! # Model — cooperative, not worker-per-future
//!
//! A hosted build runs a spawned async *tail* as a tokio task. RTEMS has no
//! tokio runtime, so this module runs each spawned future as a **task object
//! multiplexed over the [`CallbackPool`](super::callback_executor::CallbackPool)**:
//!
//! 1. `spawn` builds a `Task` and pushes it onto its band's ring.
//! 2. A band worker pops it and polls it **once**.
//! 3. `Ready` → the outcome is published and the task is done.
//! 4. `Pending` → the worker **releases the task and moves on**. The waker
//!    handed to the poll is the task itself: waking it pushes the task back
//!    onto the ring (at the tail), where some worker picks it up and polls it
//!    again.
//!
//! So a band's workers are held only for the duration of a single poll, and a
//! bounded worker set multiplexes an unbounded number of mostly-idle tails. All
//! primitives the future awaits must still be runtime-agnostic (`tokio::sync`
//! locks/channels/notifies, [`super::timer_sleep`]) — nothing here drives a
//! reactor or a timer wheel — which is precisely the A2 precondition.
//!
//! This replaces the original design, where a worker ran
//! `park_on_interruptible` for
//! the *whole life* of the future and stayed parked between polls. That model
//! had a structural defect: N concurrent long-lived tails exhausted the band's
//! N workers, after which every further task on that band starved until one
//! finished. Memory note `rtems-exec-worker-per-future-fragility`; it mattered
//! more once PVA started sharing this backend.
//!
//! ## Task state machine
//!
//! One [`AtomicU8`] is the single owner of "may this task be polled, and by
//! whom":
//!
//! | State | Meaning | Who leaves it |
//! |---|---|---|
//! | `IDLE` | not queued, not running — waiting for a wake | a waker, an abort, or the band's shutdown |
//! | `SCHEDULED` | sitting on a band ring, or woken and refused by a band that shuts down | the worker that pops it, its entry dropped un-run, or the band's shutdown |
//! | `RUNNING` | being polled right now | the polling worker |
//! | `RUNNING_NOTIFIED` | being polled, and a wake landed mid-poll | the polling worker (re-enqueues) |
//! | `DONE` | terminal | nobody |
//!
//! `RUNNING_NOTIFIED` is what makes a wake that races the poll safe: it is
//! never dropped, it is deferred to the end of the current poll and turned into
//! a re-enqueue. A wake arriving in any other state either enqueues (`IDLE`) or
//! is redundant (`SCHEDULED` — already queued; `DONE` — nothing to run). Every
//! transition and every redundant wake but `DONE` is a read-modify-write of
//! the state, so the poll a wake joins acquires what the waker wrote first.
//!
//! ## Abort
//!
//! [`JoinFuture::abort`] / [`AbortHandle::abort`] latch a flag and then
//! **schedule** the task, so an idle task is polled once more and observes the
//! flag at the top of that poll — before the future is polled again. That is
//! the same "cancel is observed at the next suspension point" contract the
//! previous park-driver had (there, the abort unparked the parked worker); only
//! the wake-up mechanism changed.
//!
//! ## A wake drops no future
//!
//! A waker, and who aborts, may hold a lock that the task's destructors take.
//! So a wake that a shut-down band refuses leaves the task to the shutdown,
//! which ends every listed task (`OwnedTasks::close`), as tokio's does.
//! Only a spawn drops the future it was given where it is called, and a band
//! with 4 G entries queued the one it has no entry for.
//!
//! ## Handle surface
//!
//! Unchanged. [`JoinFuture<T>`] mirrors the subset of `tokio::task::JoinHandle`
//! the CA/PVA call sites actually use (see the W3b call-site map): `impl
//! Future<Output = Result<T, JoinError>>`, [`abort`](JoinFuture::abort),
//! [`is_finished`](JoinFuture::is_finished), and
//! [`abort_handle`](JoinFuture::abort_handle) returning a non-generic
//! [`AbortHandle`] with [`abort`](AbortHandle::abort) /
//! [`is_finished`](AbortHandle::is_finished). [`JoinError`] mirrors only
//! [`is_cancelled`](JoinError::is_cancelled) — the one `JoinError` method any
//! call site consumes.
//!
//! ## Every handle resolves
//!
//! A task is always held by what will run or end it, as tokio's owned task
//! list holds every task: its run-queue entry while `SCHEDULED`, its worker
//! while `RUNNING`, and from its first park its band's `OwnedTasks`. A task
//! parked with no waker anywhere is therefore kept until it completes, its
//! handle aborts it, or the band shuts down. `Task::finish` is the only way
//! out, run once by whoever claims `DONE`: the poll that produced
//! `Ready`/cancel/panic or whose park the shut-down band refused, the queued
//! entry dropped without ever running, or the band's shutdown
//! (`OwnedTasks::close`). It takes the task off the list and publishes the
//! outcome. A [`JoinFuture`] therefore never strands.
//!
//! ## Panic isolation
//!
//! C `callbackTask` (`callback.c:210-235`, cited in
//! [`super::callback_executor`]) is a bare drain loop: it calls each callback
//! and loops, with no exception machinery (C has none). A Rust callback *can*
//! unwind, and an unwind out of the worker closure would tear down the band's
//! worker thread — breaking that drain-loop invariant. So each poll is run
//! under [`contain`]: a panicking task is reported as a panicked
//! [`JoinError`] and the worker keeps draining, preserving the C loop's
//! "one callback never stops the worker" property.

use std::cell::Cell;
use std::future::Future;
use std::panic::AssertUnwindSafe;
use std::pin::Pin;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, Weak};
use std::task::{Context, Poll, Wake, Waker};

use super::callback_executor::{
    Callback, CallbackError, CallbackHandle, CallbackPriority, FACILITY, Run, TaskEntry,
};
use super::delayed_timer::TimerHandle;
use super::facility::{contain, run_isolated};
use crate::runtime::offload::{OffloadJob, OffloadPool};
use crate::runtime::turn;

/// Default band for a general spawned tail. C routes general deferred work
/// through `callbackRequest` at `priorityMedium` (`callback.h:42`) — the middle
/// of the three bands (`callback.h:41-43`) — so a spawned async tail lands
/// there unless a caller picks another band.
pub const DEFAULT_SPAWN_PRIORITY: CallbackPriority = CallbackPriority::Medium;

// --- Task states (see the module docs' state table) -------------------------

/// Not queued and not running; only a wake or an abort moves it on.
const IDLE: u8 = 0;
/// Sitting on a band ring, waiting for a worker to pop it.
const SCHEDULED: u8 = 1;
/// Being polled right now by a band worker.
const RUNNING: u8 = 2;
/// Being polled, and a wake landed during the poll — re-enqueue when it ends.
const RUNNING_NOTIFIED: u8 = 3;
/// Terminal: the outcome has been (or is being) published.
const DONE: u8 = 4;

/// `Task::list_key` of a task that has never parked.
const UNLISTED: usize = usize::MAX;

/// Why awaiting a [`JoinFuture`] yielded an error instead of the task output —
/// the seam-owned mirror of `tokio::task::JoinError`.
///
/// Only [`is_cancelled`](Self::is_cancelled) is exposed: it is the one
/// `JoinError` method any seam call site consumes (the W3b map shows
/// `is_cancelled()` in ca/pva shutdown paths; no site calls `is_panic()` /
/// `into_panic()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JoinError {
    kind: JoinErrorKind,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum JoinErrorKind {
    /// The task was [`abort`](JoinFuture::abort)ed before it completed.
    Cancelled,
    /// The task's future (or blocking closure) panicked; the worker survived.
    Panicked,
}

impl JoinError {
    fn cancelled() -> Self {
        JoinError {
            kind: JoinErrorKind::Cancelled,
        }
    }

    fn panicked() -> Self {
        JoinError {
            kind: JoinErrorKind::Panicked,
        }
    }

    /// `true` when the task was aborted before completing — mirrors
    /// `tokio::task::JoinError::is_cancelled`. A panicked task returns `false`
    /// here (as tokio does).
    pub fn is_cancelled(&self) -> bool {
        matches!(self.kind, JoinErrorKind::Cancelled)
    }
}

impl std::fmt::Display for JoinError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self.kind {
            JoinErrorKind::Cancelled => f.write_str("task was cancelled"),
            JoinErrorKind::Panicked => f.write_str("task panicked"),
        }
    }
}

impl std::error::Error for JoinError {}

/// The non-generic half of a task, so [`AbortHandle`] can be non-generic —
/// exactly like `tokio::task::AbortHandle`, which ca/pva store in
/// `Vec<(_, AbortHandle)>` fields that name no task type.
trait Schedulable: Send + Sync {
    /// Push the task onto its band ring if it is not already queued or running.
    fn schedule(self: Arc<Self>);
    /// The band is shutting down: cancel the task, now if it is idle or
    /// queued, else at the end of the poll in flight.
    fn shut_down(self: Arc<Self>);
}

/// The parked tasks of one band — tokio's `OwnedTasks`, for the one state in
/// which nothing else holds a task. A task is listed at its first park and
/// stays listed until `Task::finish`; [`close`](Self::close) cancels the tasks
/// listed when the band shuts down and refuses every later park.
pub(super) struct OwnedTasks {
    /// `None` once closed.
    list: Mutex<Option<Slab>>,
}

/// A key is used only by its own task's `finish`, once, and a closed list is
/// discarded whole, so a reused slot can never be reached by a stale key.
#[derive(Default)]
struct Slab {
    tasks: Vec<Option<Arc<dyn Schedulable>>>,
    free: Vec<usize>,
}

impl OwnedTasks {
    pub(super) fn new() -> Self {
        OwnedTasks {
            list: Mutex::new(Some(Slab::default())),
        }
    }

    /// List `task` and return its key; `None` once the band has shut down.
    fn bind(&self, task: Arc<dyn Schedulable>) -> Option<usize> {
        let mut list = self.list.lock().unwrap();
        let slab = list.as_mut()?;
        Some(match slab.free.pop() {
            Some(key) => {
                slab.tasks[key] = Some(task);
                key
            }
            None => {
                slab.tasks.push(Some(task));
                slab.tasks.len() - 1
            }
        })
    }

    fn release(&self, key: usize) {
        let task = match self.list.lock().unwrap().as_mut() {
            Some(slab) => {
                slab.free.push(key);
                slab.tasks[key].take()
            }
            None => None,
        };
        drop(task);
    }

    /// Refuse every later park and cancel every task listed. Called by the
    /// band's shutdown after it stops taking entries, so a task whose poll is in
    /// flight is cancelled when that poll's re-enqueue is refused.
    pub(super) fn close(&self) {
        let list = self.list.lock().unwrap().take();
        for task in list.into_iter().flat_map(|slab| slab.tasks).flatten() {
            task.shut_down();
        }
    }
}

/// Non-generic control block shared by a [`JoinFuture`] and every
/// [`AbortHandle`] cloned from it.
struct Control {
    /// Set by [`AbortHandle::abort`] / [`JoinFuture::abort`]; read at the top of
    /// every poll.
    abort: AtomicBool,
    /// Set once the task has produced its result (completed, cancelled, or
    /// panicked). Backs `is_finished`.
    finished: AtomicBool,
    /// The task, for waking it so it can observe an abort. `None` for a
    /// blocking closure, which has nothing to wake. `Weak`, or the task would
    /// own itself through `shared`; whatever holds the task until it ends keeps
    /// this upgradable, and the schedule of an ended task is a no-op.
    task: Option<Weak<dyn Schedulable>>,
}

impl Control {
    fn new(task: Option<Weak<dyn Schedulable>>) -> Arc<Self> {
        Arc::new(Control {
            abort: AtomicBool::new(false),
            finished: AtomicBool::new(false),
            task,
        })
    }
}

/// Request cancellation on a control block: latch the abort flag, then schedule
/// the task so it is polled once more and observes the flag at the top of that
/// poll. A no-op once the task has finished (a `DONE` task ignores schedules).
fn request_abort(control: &Control) {
    control.abort.store(true, Ordering::Release);
    if let Some(task) = control.task.as_ref().and_then(Weak::upgrade) {
        task.schedule();
    }
}

/// Generic result slot plus the joiner's waker.
struct Slot<T> {
    /// The task's outcome, taken by the first [`JoinFuture::poll`] that sees it.
    result: Option<Result<T, JoinError>>,
    /// Whether an outcome has ever been published. Distinct from
    /// `result.is_some()`, which goes back to `None` once the joiner takes it —
    /// this is what makes [`Shared::finalize`] idempotent.
    finalized: bool,
    /// Waker of the task awaiting this [`JoinFuture`], if it polled before the
    /// task finished.
    join_waker: Option<Waker>,
}

struct Shared<T> {
    control: Arc<Control>,
    slot: Mutex<Slot<T>>,
}

impl<T> Shared<T> {
    fn new(task: Option<Weak<dyn Schedulable>>) -> Arc<Self> {
        Arc::new(Shared {
            control: Control::new(task),
            slot: Mutex::new(Slot {
                result: None,
                finalized: false,
                join_waker: None,
            }),
        })
    }

    /// Publish the task's outcome and wake any joiner — **the single owner of
    /// the "task has an outcome" transition**, and idempotent: the first caller
    /// wins and every later one is a no-op.
    ///
    /// Sets the result under the slot lock, then the `finished` flag (still
    /// under the lock, so a concurrent `is_finished()` never observes
    /// `finished` before the result is visible to a `poll`), then wakes outside
    /// it — waking may run arbitrary code, including a re-entrant spawn.
    fn finalize(&self, result: Result<T, JoinError>) {
        let waker = {
            let mut slot = self.slot.lock().unwrap();
            if slot.finalized {
                return;
            }
            slot.finalized = true;
            slot.result = Some(result);
            let waker = slot.join_waker.take();
            self.control.finished.store(true, Ordering::Release);
            waker
        };
        if let Some(w) = waker {
            w.wake();
        }
    }
}

type TaskFuture<T> = Pin<Box<dyn Future<Output = T> + Send>>;

static TASKS: AtomicUsize = AtomicUsize::new(1);

thread_local! {
    /// 0 until the thread has a number of its own.
    static POLLED: Cell<usize> = const { Cell::new(0) };
}

/// The number of the task this thread is polling, or else the thread's own,
/// which no task and no other thread has.
pub(crate) fn polled_task_or_thread() -> usize {
    if POLLED.get() == 0 {
        POLLED.set(TASKS.fetch_add(1, Ordering::Relaxed));
    }
    POLLED.get()
}

/// A spawned future plus everything needed to re-schedule it: the executor's
/// unit of work, and the [`Waker`] handed to its own polls.
struct Task<T> {
    /// The state machine (see the module docs).
    state: AtomicU8,
    /// The future, taken out for the duration of a poll and put back on
    /// `Pending`. `None` means "consumed" — completed, cancelled, or panicked.
    future: Mutex<Option<TaskFuture<T>>>,
    shared: Arc<Shared<T>>,
    /// Where to push ourselves on wake.
    callbacks: CallbackHandle,
    priority: CallbackPriority,
    /// The task's key in its band's [`OwnedTasks`] from its first park on,
    /// `UNLISTED` before. Written by the poller and read by the `DONE`
    /// claimant, both ordered by `state`.
    list_key: AtomicUsize,
    /// See [`polled_task_or_thread`].
    number: usize,
    /// Test-only: how many times this task has been pushed onto a band ring.
    /// Backs the "a synchronously-completing future never round-trips the
    /// queue" boundary test. Not compiled into a production build.
    #[cfg(test)]
    enqueues: std::sync::atomic::AtomicUsize,
}

impl<T: Send + 'static> Task<T> {
    /// Push this task onto its band ring, or hand the entry back if the band
    /// has shut down. The caller must have just claimed the `SCHEDULED` state,
    /// so exactly one ring entry exists per task at a time.
    fn enqueue(self: &Arc<Self>) -> Result<(), TaskEntry> {
        self.callbacks.schedule_task(self.priority, self.entry())
    }

    /// The task's one run-queue entry for the `SCHEDULED` its caller claimed.
    fn entry(self: &Arc<Self>) -> TaskEntry {
        #[cfg(test)]
        self.enqueues.fetch_add(1, Ordering::Relaxed);

        // The entry is this task's own `Arc`, so a wake allocates nothing under
        // whatever lock its waker holds. Dropped without running it cancels the
        // task (`cancel_unrun`). It holds no ring slot, so a full ring cannot
        // turn a wake into the silent end of a long-lived task.
        TaskEntry::new(Arc::clone(self) as Arc<dyn Run>)
    }

    /// End the task, for its poller or whoever claimed `DONE`: drop its future,
    /// take it off its band's list, then publish `result`. A panic of the
    /// future's destructor ends here, or nobody would publish, and takes the
    /// result's place, as in tokio.
    fn finish(&self, fut: Option<TaskFuture<T>>, result: Result<T, JoinError>) {
        let dropped = run_isolated(FACILITY, || drop(fut));
        self.state.store(DONE, Ordering::Release);
        let key = self.list_key.load(Ordering::Relaxed);
        if key != UNLISTED {
            self.callbacks.owned_tasks(self.priority).release(key);
        }
        self.shared.finalize(if dropped {
            result
        } else {
            Err(JoinError::panicked())
        });
    }

    /// [`Self::finish`] as cancelled, for a claimant other than the poller,
    /// which finds the future still stored.
    fn cancel(&self) {
        let fut = self.future.lock().unwrap().take();
        self.finish(fut, Err(JoinError::cancelled()));
    }

    /// List the task the first time it is about to park, when nothing else
    /// will hold it; `false` when its band has shut down.
    fn bind(self: &Arc<Self>) -> bool {
        if self.list_key.load(Ordering::Relaxed) != UNLISTED {
            return true;
        }
        let owner = self.callbacks.owned_tasks(self.priority);
        let Some(key) = owner.bind(Arc::clone(self) as Arc<dyn Schedulable>) else {
            return false;
        };
        self.list_key.store(key, Ordering::Relaxed);
        true
    }

    /// Poll the task once on the calling worker, then either publish its
    /// outcome or release the worker.
    fn poll_once(self: Arc<Self>) {
        // SCHEDULED → RUNNING. Anything else means the task was finalized out
        // from under this ring entry; there is nothing left to poll.
        if self
            .state
            .compare_exchange(SCHEDULED, RUNNING, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return;
        }

        let Some(mut fut) = self.future.lock().unwrap().take() else {
            // Already consumed by a terminal path.
            self.finish(None, Err(JoinError::cancelled()));
            return;
        };

        // Cancel is checked here, before the poll — the same point the previous
        // park-driver checked it, so "the task is dropped at its next
        // suspension point" is unchanged. Dropping `fut` here runs its
        // destructors, exactly as a cancelled tokio task's does.
        if self.shared.control.abort.load(Ordering::Acquire) {
            self.finish(Some(fut), Err(JoinError::cancelled()));
            return;
        }

        // The waker IS the task: waking re-enqueues it (module docs).
        let waker = Waker::from(Arc::clone(&self));
        // callback.c:210-235 drain-loop invariant: a panicking future must not
        // tear down the band worker.
        let outer = POLLED.replace(self.number);
        let polled = contain(AssertUnwindSafe(|| {
            turn::run(&mut Context::from_waker(&waker), |cx| fut.as_mut().poll(cx))
        }));
        POLLED.set(outer);

        match polled {
            Ok(Poll::Ready(value)) => self.finish(Some(fut), Ok(value)),
            Err(_panic) => self.finish(Some(fut), Err(JoinError::panicked())),
            Ok(Poll::Pending) => {
                // A task a wake has already deferred to this poll re-queues
                // instead of parking.
                if self.state.load(Ordering::Acquire) == RUNNING && !self.bind() {
                    // Its band has shut down and refuses the park.
                    self.finish(Some(fut), Err(JoinError::cancelled()));
                    return;
                }
                // Put the future back BEFORE announcing we are schedulable
                // again, or the worker that picks us up next could find an
                // empty slot.
                *self.future.lock().unwrap() = Some(fut);
                if self
                    .state
                    .compare_exchange(RUNNING, IDLE, Ordering::AcqRel, Ordering::Acquire)
                    .is_err()
                {
                    // RUNNING_NOTIFIED: a wake (or an abort) landed mid-poll.
                    // It was deliberately not enqueued then — that is this
                    // path's job, and re-enqueueing at the tail is what keeps a
                    // self-waking task from monopolising the worker.
                    // A swap: a wake joining this deferral after the failed
                    // exchange above is acquired here, not overwritten.
                    self.state.swap(SCHEDULED, Ordering::AcqRel);
                    // Refused, it ends here: the shutdown left it to this poll.
                    drop(self.enqueue());
                }
            }
        }
    }
}

impl<T: Send + 'static> Schedulable for Task<T> {
    fn schedule(self: Arc<Self>) {
        loop {
            match self.state.load(Ordering::Acquire) {
                IDLE => {
                    if self
                        .state
                        .compare_exchange(IDLE, SCHEDULED, Ordering::AcqRel, Ordering::Acquire)
                        .is_ok()
                    {
                        // An idle task is listed, and its refused wake leaves it
                        // to `OwnedTasks::close`: ended here, its future would
                        // be dropped under whatever lock the waker holds.
                        if let Err(refused) = self.enqueue() {
                            refused.leave();
                        }
                        return;
                    }
                }
                RUNNING => {
                    // Defer to the poll that is in flight — it re-enqueues.
                    if self
                        .state
                        .compare_exchange(
                            RUNNING,
                            RUNNING_NOTIFIED,
                            Ordering::AcqRel,
                            Ordering::Acquire,
                        )
                        .is_ok()
                    {
                        return;
                    }
                }
                // SCHEDULED: already on a ring. RUNNING_NOTIFIED: already
                // deferred. Either way the wake still writes, or the poll it
                // joins could read state older than the wake.
                s @ (SCHEDULED | RUNNING_NOTIFIED) => {
                    if self
                        .state
                        .compare_exchange(s, s, Ordering::AcqRel, Ordering::Acquire)
                        .is_ok()
                    {
                        return;
                    }
                }
                // DONE: nothing to run.
                _ => return,
            }
        }
    }

    fn shut_down(self: Arc<Self>) {
        loop {
            match self.state.load(Ordering::Acquire) {
                s @ (IDLE | SCHEDULED) => {
                    if self
                        .state
                        .compare_exchange(s, DONE, Ordering::AcqRel, Ordering::Acquire)
                        .is_ok()
                    {
                        self.cancel();
                        return;
                    }
                }
                // A poll is in flight. The write defers to it, as a wake's
                // does, and makes its re-enqueue see the band shut down, so
                // that refused entry cancels the task.
                s @ (RUNNING | RUNNING_NOTIFIED) => {
                    if self
                        .state
                        .compare_exchange(s, RUNNING_NOTIFIED, Ordering::AcqRel, Ordering::Acquire)
                        .is_ok()
                    {
                        return;
                    }
                }
                _ => return,
            }
        }
    }
}

impl<T: Send + 'static> Wake for Task<T> {
    fn wake(self: Arc<Self>) {
        Schedulable::schedule(self);
    }

    fn wake_by_ref(self: &Arc<Self>) {
        Schedulable::schedule(Arc::clone(self));
    }
}

impl<T: Send + 'static> Run for Task<T> {
    fn run(self: Arc<Self>) {
        self.poll_once();
    }

    fn cancel_unrun(&self) {
        // A band's shutdown may have ended the task first.
        if self
            .state
            .compare_exchange(SCHEDULED, DONE, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
        {
            self.cancel();
        }
    }
}

/// A handle over a spawned task — the RTEMS-side mirror of
/// `tokio::task::JoinHandle`. `await` it for `Result<T, JoinError>`.
pub struct JoinFuture<T> {
    shared: Arc<Shared<T>>,
}

impl<T> JoinFuture<T> {
    /// Request cancellation — mirrors `tokio::task::JoinHandle::abort`.
    /// Best-effort: the task is dropped at its next suspension point (or before
    /// its first poll if not yet started). A task already inside a synchronous
    /// stretch runs to its next `await` before the cancel is observed.
    pub fn abort(&self) {
        request_abort(&self.shared.control);
    }

    /// `true` once the task has produced its result — mirrors
    /// `tokio::task::JoinHandle::is_finished`.
    pub fn is_finished(&self) -> bool {
        self.shared.control.finished.load(Ordering::Acquire)
    }

    /// A non-generic abort handle for this task — mirrors
    /// `tokio::task::JoinHandle::abort_handle`.
    pub fn abort_handle(&self) -> AbortHandle {
        AbortHandle {
            control: Arc::clone(&self.shared.control),
        }
    }
}

impl<T> Future for JoinFuture<T> {
    type Output = Result<T, JoinError>;

    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        let mut slot = self.shared.slot.lock().unwrap();
        match slot.result.take() {
            Some(result) => Poll::Ready(result),
            None => {
                // Re-register the latest waker (the joiner may have moved).
                slot.join_waker = Some(cx.waker().clone());
                Poll::Pending
            }
        }
    }
}

/// A cancellation handle detached from a [`JoinFuture`] — the mirror of
/// `tokio::task::AbortHandle`. Cloneable and non-generic, so it can be stored in
/// heterogeneous collections (as ca/pva store `AbortHandle`s).
#[derive(Clone)]
pub struct AbortHandle {
    control: Arc<Control>,
}

// `tokio::task::AbortHandle` is `Debug`, and call sites rely on it: pva's
// `server_native::tcp::AbortOnDrop` is a `#[derive(Debug)]` newtype over
// whichever handle the seam selected. `Control` also holds the task's `Weak`,
// which shows nothing, so the mirror is written out — the two flags are the
// whole observable state of the handle.
impl std::fmt::Debug for AbortHandle {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AbortHandle")
            .field("aborted", &self.control.abort.load(Ordering::Relaxed))
            .field("finished", &self.control.finished.load(Ordering::Acquire))
            .finish()
    }
}

impl AbortHandle {
    /// Request cancellation — mirrors `tokio::task::AbortHandle::abort`.
    pub fn abort(&self) {
        request_abort(&self.control);
    }

    /// `true` once the task has finished — mirrors
    /// `tokio::task::AbortHandle::is_finished`.
    pub fn is_finished(&self) -> bool {
        self.control.finished.load(Ordering::Acquire)
    }
}

/// Spawn `fut` onto the callback pool behind `callbacks`, polled on
/// `priority`-band workers. Returns immediately with a [`JoinFuture`].
///
/// The task occupies a worker only for the duration of each poll; between polls
/// it holds nothing (module docs). If the band's ring is full (C
/// `S_db_bufFull`) the task cannot be enqueued and the returned handle resolves
/// as cancelled with an error logged — mirroring the fact that a tokio spawn
/// never fails while still giving the caller a handle that resolves.
pub fn spawn_future<F>(
    callbacks: &CallbackHandle,
    priority: CallbackPriority,
    fut: F,
) -> JoinFuture<F::Output>
where
    F: Future + Send + 'static,
    F::Output: Send + 'static,
{
    spawn_task(callbacks, priority, fut).0
}

/// [`spawn_future`] whose first enqueue waits `delay` on `timer` — C
/// `callbackRequestDelayed` (`callback.c:404-419`): the timer starts at this
/// call and the task joins the band's tail when it fires, so the delay runs
/// from the request, not from when a busy band reaches the task. A zero delay
/// fires at once on the calling thread, as C's timer queue fires it straight
/// into `callbackRequest`.
///
/// The fire is the task's `callbackRequest` (the timer's `notify`,
/// `callback.c:404-408`): `admit` is asked there, and a `false` cancels the
/// task unrun, as a request no band will run. An abort lands at the fire, the
/// task's first chance to be polled.
pub fn spawn_future_after<F, A>(
    callbacks: &CallbackHandle,
    timer: &TimerHandle,
    priority: CallbackPriority,
    delay: std::time::Duration,
    admit: A,
    fut: F,
) -> JoinFuture<F::Output>
where
    F: Future + Send + 'static,
    F::Output: Send + 'static,
    A: FnOnce() -> bool + Send + 'static,
{
    let (join, task) = new_task(callbacks, priority, fut);
    // A refused or panicking `admit`, or a timer that drops `fire` unfired,
    // drops the entry un-run, which cancels the task.
    let entry = task.entry();
    let fire = move || {
        if admit() {
            drop(task.callbacks.schedule_task(task.priority, entry));
        }
    };
    if delay.is_zero() {
        fire();
    } else {
        // The entry owns the task until it fires, so nothing cancels its key;
        // a timer already shut down drops it, which cancels the task.
        let _ = timer.schedule_wake(delay, Box::new(fire));
    }
    join
}

/// [`spawn_future`], also handing back the task itself so a test can inspect
/// its scheduling. Dropping the extra `Arc` is harmless: its entry, its worker
/// or its band's [`OwnedTasks`] holds the task until it ends.
fn spawn_task<F>(
    callbacks: &CallbackHandle,
    priority: CallbackPriority,
    fut: F,
) -> (JoinFuture<F::Output>, Arc<Task<F::Output>>)
where
    F: Future + Send + 'static,
    F::Output: Send + 'static,
{
    let (join, task) = new_task(callbacks, priority, fut);
    drop(task.enqueue());
    (join, task)
}

/// A task already claimed `SCHEDULED` and not yet on its band: the caller's
/// first enqueue is the spawn. Always inlined, so [`spawn_task`] stays one
/// body when [`spawn_future_after`] spawns the same future type.
#[inline(always)]
fn new_task<F>(
    callbacks: &CallbackHandle,
    priority: CallbackPriority,
    fut: F,
) -> (JoinFuture<F::Output>, Arc<Task<F::Output>>)
where
    F: Future + Send + 'static,
    F::Output: Send + 'static,
{
    let task = Arc::new_cyclic(|task: &Weak<Task<F::Output>>| Task {
        // Claimed immediately: the spawn itself is the first schedule.
        state: AtomicU8::new(SCHEDULED),
        future: Mutex::new(Some(Box::pin(fut))),
        shared: Shared::new(Some(task.clone() as Weak<dyn Schedulable>)),
        callbacks: callbacks.clone(),
        priority,
        list_key: AtomicUsize::new(UNLISTED),
        number: TASKS.fetch_add(1, Ordering::Relaxed),
        #[cfg(test)]
        enqueues: std::sync::atomic::AtomicUsize::new(0),
    });
    let shared = Arc::clone(&task.shared);
    (JoinFuture { shared }, task)
}

/// Proof that the code holding it runs on a callback band (C
/// `callbackRequest`), handed to a band closure by [`spawn_blocking_on`]. A
/// function that must run there takes one.
///
/// Only the band machinery makes one, and it is neither `Send` nor `Clone`,
/// so it cannot leave the band it was handed on. A band-run function is
/// therefore unreachable through the blocking seam:
///
/// ```compile_fail
/// use epics_libcom_rs::runtime::task::{
///     CallbackPriority, OnBand, spawn_blocking, spawn_blocking_background,
/// };
/// fn band_only(_: OnBand) {}
/// spawn_blocking_background(CallbackPriority::Low, |on| {
///     spawn_blocking(move || band_only(on));
/// });
/// ```
pub struct OnBand(std::marker::PhantomData<*const ()>);

/// Run a blocking closure `f` on a callback-pool worker of `priority`'s band,
/// handing it the [`OnBand`] that proves it. Returns a [`JoinFuture`] resolving
/// to `f`'s return value.
///
/// A blocking closure has no suspension point, so it cannot be aborted
/// mid-run (as `tokio::task::spawn_blocking` also cannot); `abort` before it
/// starts still cancels it. A panic is isolated exactly as for
/// [`spawn_future`]. It holds its worker for its whole run — that is what
/// "blocking" means, and unlike a spawned future there is nothing to yield at.
pub fn spawn_blocking_on<F, R>(
    callbacks: &CallbackHandle,
    priority: CallbackPriority,
    f: F,
) -> JoinFuture<R>
where
    F: FnOnce(OnBand) -> R + Send + 'static,
    R: Send + 'static,
{
    let shared = Shared::new(None);
    let task_shared = Arc::clone(&shared);
    // Same "the pool may drop a callback instead of calling it" hazard as a
    // spawned future's ring entry: resolve the handle either way.
    let mut guard = FinalizeOnDrop {
        shared: Some(Arc::clone(&shared)),
    };
    let callback: Callback = Box::new(move || {
        guard.defuse();
        // Honor an abort that landed before we started running.
        if task_shared.control.abort.load(Ordering::Acquire) {
            task_shared.finalize(Err(JoinError::cancelled()));
            return;
        }
        let outcome = contain(AssertUnwindSafe(|| f(OnBand(std::marker::PhantomData))));
        let result = match outcome {
            Ok(value) => Ok(value),
            Err(_panic) => Err(JoinError::panicked()),
        };
        task_shared.finalize(result);
    });

    // Either way the handle resolves cancelled. `NotInit` is the band's to
    // report: past `callbackStop` it is expected.
    if callbacks.request(priority, callback) == Err(CallbackError::QueueFull) {
        tracing::error!(
            target: "epics_base_rs::runtime::future_exec",
            "spawn_blocking_on: callback ring full; closure dropped, handle resolves cancelled"
        );
    }
    JoinFuture { shared }
}

/// [`spawn_blocking_on`] onto an [`OffloadPool`] instead of a band: the
/// `exec_backend` [`crate::runtime::task::spawn_blocking`]. Same handle, same
/// abort-before-start and panic isolation; the closure holds a pool worker,
/// never a callback band. A pool that cannot create a worker resolves the
/// handle cancelled.
pub fn spawn_blocking_offloaded<F, R>(pool: &'static OffloadPool, f: F) -> JoinFuture<R>
where
    F: FnOnce() -> R + Send + 'static,
    R: Send + 'static,
{
    let shared = Shared::new(None);
    let task_shared = Arc::clone(&shared);
    let mut guard = FinalizeOnDrop {
        shared: Some(Arc::clone(&shared)),
    };
    let job: OffloadJob = Box::new(move |release| {
        guard.defuse();
        let result = if task_shared.control.abort.load(Ordering::Acquire) {
            Err(JoinError::cancelled())
        } else {
            contain(AssertUnwindSafe(f)).map_err(|_panic| JoinError::panicked())
        };
        release();
        task_shared.finalize(result);
    });

    if let Err(e) = pool.submit(job) {
        tracing::error!(
            target: "epics_base_rs::runtime::future_exec",
            "spawn_blocking_offloaded: no worker ({e}); closure dropped, handle resolves cancelled"
        );
    }
    JoinFuture { shared }
}

/// Resolves a handle as cancelled unless [`defuse`](Self::defuse)d — the
/// blocking-closure counterpart of [`TaskEntry`]'s `Drop`.
struct FinalizeOnDrop<R> {
    shared: Option<Arc<Shared<R>>>,
}

impl<R> FinalizeOnDrop<R> {
    fn defuse(&mut self) {
        self.shared = None;
    }
}

impl<R> Drop for FinalizeOnDrop<R> {
    fn drop(&mut self) {
        if let Some(shared) = self.shared.take() {
            shared.finalize(Err(JoinError::cancelled()));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::background::callback_executor::{
        CallbackPool, DEFAULT_QUEUE_SIZE, DEFAULT_THREADS_PER_PRIORITY, DedicatedExecutor,
    };
    use crate::runtime::background::delayed_timer::DelayedTimer;
    use crate::runtime::background::timer_sleep::sleep;
    use crate::runtime::task::{ThreadPriority, park_on_interruptible as drive};
    use std::sync::mpsc;
    use std::time::Duration;

    const T: Duration = Duration::from_secs(5);

    /// Block the test thread on a `JoinFuture`, returning its `Result`.
    fn join<T>(jf: JoinFuture<T>) -> Result<T, JoinError> {
        drive(jf, || false).expect("uncancelled join returned None")
    }

    // `JoinFuture` is single-await; several tests need both a method call and a
    // join. Re-expose the shared handle by cloning the Arc so the test can do
    // both without moving the handle into `join`.
    fn jf_reborrow<T>(jf: &JoinFuture<T>) -> JoinFuture<T> {
        JoinFuture {
            shared: Arc::clone(&jf.shared),
        }
    }

    /// Wait for `task` to park between polls: a task starts SCHEDULED, so
    /// IDLE means it has polled and is waiting for a wake.
    fn parked<T>(task: &Task<T>) {
        let by = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while task.state.load(Ordering::Acquire) != IDLE {
            assert!(std::time::Instant::now() < by, "the task never parked");
            std::thread::yield_now();
        }
    }

    /// Suspends, waking itself each poll, until the flag is set — the
    /// unbounded [`YieldN`]. For tests whose subject is *that* a task is
    /// suspended rather than how often: a fixed count makes the test thread
    /// race the worker, because the worker may exhaust every yield before the
    /// thread reaches its next statement.
    struct YieldUntil(Arc<AtomicBool>);

    impl Future for YieldUntil {
        type Output = ();

        fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<()> {
            if self.0.load(Ordering::Acquire) {
                return Poll::Ready(());
            }
            cx.waker().wake_by_ref();
            Poll::Pending
        }
    }

    /// Returns `Pending` `n` times, waking itself each time, then `Ready`.
    /// Exercises the wake-during-poll (`RUNNING_NOTIFIED`) edge on every step.
    struct YieldN(usize);

    impl Future for YieldN {
        type Output = ();

        fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<()> {
            if self.0 == 0 {
                return Poll::Ready(());
            }
            self.0 -= 1;
            cx.waker().wake_by_ref();
            Poll::Pending
        }
    }

    // -- basic execution ----------------------------------------------------

    /// A wake that finds the task already scheduled or deferred is served by
    /// the poll it joins: that poll sees what the waker wrote first.
    /// Probabilistic and time-bounded. A plain-load wake loses that on x86
    /// too: the waker's store of `latest` may wait in its store buffer past
    /// its own load of `state` (StoreLoad), which the poll's exchange does not
    /// order. This probe's poll path outlasts the drain, so it caught none in
    /// ~700k release trials; a `store(SCHEDULED)` re-enqueue loses it only
    /// under the C11 model.
    #[test]
    fn a_coalesced_wake_is_seen_by_the_poll_it_joins() {
        use std::sync::OnceLock;
        use std::sync::atomic::{AtomicBool, AtomicUsize};
        use std::task::Waker;
        use std::time::Instant;
        struct Probe {
            latest: AtomicUsize,
            waker: OnceLock<Waker>,
            done: AtomicBool,
        }
        struct Wait(Arc<Probe>);
        impl Future for Wait {
            type Output = ();
            fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<()> {
                if self.0.latest.load(Ordering::Acquire) == N {
                    self.0.done.store(true, Ordering::Release);
                    return Poll::Ready(());
                }
                let _ = self.0.waker.set(cx.waker().clone());
                Poll::Pending
            }
        }
        const N: usize = 50;
        let pool = CallbackPool::with_config(1024, 1);
        let budget = crate::runtime::time::deadline_from_now(Duration::from_secs(2));
        let (mut trials, mut lost) = (0usize, 0usize);
        while Instant::now() < budget {
            let p = Arc::new(Probe {
                latest: AtomicUsize::new(0),
                waker: OnceLock::new(),
                done: AtomicBool::new(false),
            });
            let jf = spawn_future(&pool.handle(), CallbackPriority::Low, Wait(Arc::clone(&p)));
            let waker = loop {
                if let Some(w) = p.waker.get() {
                    break w.clone();
                }
                std::thread::yield_now();
            };
            for i in 1..=N {
                p.latest.store(i, Ordering::Release);
                waker.wake_by_ref();
            }
            let deadline = crate::runtime::time::deadline_from_now(Duration::from_secs(1));
            while !p.done.load(Ordering::Acquire) && Instant::now() < deadline {
                std::thread::yield_now();
            }
            if !p.done.load(Ordering::Acquire) {
                lost += 1;
                waker.wake_by_ref();
            }
            join(jf).unwrap();
            trials += 1;
        }
        assert_eq!(
            lost, 0,
            "{lost} of {trials} trials left the last wake unserved"
        );
    }

    #[test]
    fn future_runs_to_completion() {
        let pool = CallbackPool::new();
        let jf = spawn_future(&pool.handle(), DEFAULT_SPAWN_PRIORITY, async { 42u32 });
        assert_eq!(join(jf).unwrap(), 42);
    }

    #[test]
    fn future_awaiting_cross_thread_primitive_completes() {
        // The A2 precondition: a spawned tail that awaits a runtime-agnostic
        // tokio::sync primitive, woken from ANOTHER thread, must complete with
        // no tokio runtime present.
        let pool = CallbackPool::new();
        let (tx, rx) = tokio::sync::oneshot::channel::<u32>();
        let (jf, task) = spawn_task(&pool.handle(), DEFAULT_SPAWN_PRIORITY, async move {
            rx.await.unwrap()
        });
        // Send from the test thread once the task has polled rx and parked.
        parked(&task);
        tx.send(7).unwrap();
        assert_eq!(join(jf).unwrap(), 7);
    }

    #[test]
    fn panic_in_task_does_not_kill_the_worker() {
        // callback.c:210-235 drain-loop invariant: one bad callback must not
        // stop the band. The panicked task reports a non-cancelled JoinError,
        // and a subsequent task on the SAME pool still runs.
        let pool = CallbackPool::new();

        let jf = spawn_future(&pool.handle(), CallbackPriority::Medium, async {
            panic!("boom");
        });
        let err = join(jf).unwrap_err();
        assert!(!err.is_cancelled(), "a panic is not a cancellation");

        // Same pool, same band — the worker survived and drains the next task.
        let jf2 = spawn_future(&pool.handle(), CallbackPriority::Medium, async { 99u32 });
        assert_eq!(join(jf2).unwrap(), 99);
    }

    #[test]
    fn panic_after_a_yield_is_isolated_too() {
        // Boundary partner to the above: the panic happens on a LATER poll, so
        // it unwinds out of a re-enqueued run rather than the first one.
        let pool = CallbackPool::new();
        let jf = spawn_future(&pool.handle(), CallbackPriority::Medium, async {
            YieldN(3).await;
            panic!("late boom");
        });
        assert!(!join::<()>(jf).unwrap_err().is_cancelled());

        let jf2 = spawn_future(&pool.handle(), CallbackPriority::Medium, async { 7u32 });
        assert_eq!(join(jf2).unwrap(), 7);
    }

    // -- invariant 4: a synchronous completion never round-trips the queue ---

    #[test]
    fn synchronously_ready_future_is_enqueued_exactly_once() {
        // Boundary: zero suspensions. The spawn itself is one enqueue; a task
        // that is Ready on its first poll must add no more.
        let pool = CallbackPool::new();
        let (jf, task) = spawn_task(&pool.handle(), CallbackPriority::Medium, async { 1u8 });
        assert_eq!(join(jf).unwrap(), 1);
        assert_eq!(
            task.enqueues.load(Ordering::Relaxed),
            1,
            "a future that completes on its first poll must not round-trip the ring"
        );
    }

    #[test]
    fn each_suspension_costs_exactly_one_re_enqueue() {
        // The other side of the same boundary: N suspensions → N re-enqueues,
        // i.e. the queue is used once per wake and never speculatively.
        let pool = CallbackPool::new();
        let (jf, task) = spawn_task(&pool.handle(), CallbackPriority::Medium, YieldN(3));
        join(jf).unwrap();
        assert_eq!(
            task.enqueues.load(Ordering::Relaxed),
            4,
            "expected 1 spawn + 3 wakes"
        );
    }

    // -- invariant 3: a released worker is reused; a woken task does not starve

    #[test]
    fn a_yielding_task_releases_the_worker_to_a_queued_task() {
        // Single worker, two tasks. `slow` stays suspended until this thread
        // releases it; `quick` is queued behind it. Under the old
        // park-a-worker design `quick` could not run until `slow` finished, so
        // it would never arrive at all.
        //
        // The gate is what makes the order an assertion rather than a race.
        // Holding `slow` for a fixed number of yields instead leaves the
        // executor free to burn all of them before this thread has enqueued
        // `quick` — then "slow" arrives first through no fault of the
        // executor, which is the flake this shape removes. Gated, `slow`
        // *cannot* finish before "quick" is received, so "quick" arriving is
        // itself the proof that a suspended task released the band's only
        // worker.
        assert_eq!(DEFAULT_THREADS_PER_PRIORITY, 1);
        let pool = CallbackPool::new();
        let (tx, rx) = mpsc::channel::<&'static str>();
        let gate = Arc::new(AtomicBool::new(false));

        let tx_slow = tx.clone();
        let gate_slow = Arc::clone(&gate);
        let slow = spawn_future(&pool.handle(), CallbackPriority::Medium, async move {
            YieldUntil(gate_slow).await;
            tx_slow.send("slow").unwrap();
        });
        let quick = spawn_future(&pool.handle(), CallbackPriority::Medium, async move {
            tx.send("quick").unwrap();
        });

        assert_eq!(
            rx.recv_timeout(T).unwrap(),
            "quick",
            "a suspended task must not hold the band's only worker"
        );
        gate.store(true, Ordering::Release);
        assert_eq!(
            rx.recv_timeout(T).unwrap(),
            "slow",
            "a repeatedly re-enqueued task must still make progress"
        );
        join(quick).unwrap();
        join(slow).unwrap();
    }

    #[test]
    fn many_self_waking_tasks_all_finish_on_one_worker() {
        // No-starvation under contention: 8 tasks, each waking itself 25 times,
        // multiplexed over a single worker. Tail re-enqueue makes this fair
        // enough that every one of them terminates.
        assert_eq!(DEFAULT_THREADS_PER_PRIORITY, 1);
        let pool = CallbackPool::new();
        let handles: Vec<_> = (0..8)
            .map(|i| {
                spawn_future(&pool.handle(), CallbackPriority::Medium, async move {
                    YieldN(25).await;
                    i
                })
            })
            .collect();
        for (i, jf) in handles.into_iter().enumerate() {
            assert_eq!(join(jf).unwrap(), i);
        }
    }

    // -- invariant 1: the sleep-wake inline path ----------------------------

    #[test]
    fn spawned_future_awaiting_sleep_does_not_self_deadlock() {
        // Regression for the sleep-wake self-deadlock (bug_pattern
        // rtems-exec-sleep-wake-band-deadlock): a future SPAWNED ON THE POOL
        // that awaits `timer_sleep::sleep` must complete. This is the exact
        // `spawn(async { sleep().await })` shape that ODLY/SDLY async-record
        // reprocessing uses on the RTEMS backend.
        //
        // Why the existing `timer_sleep` unit tests did NOT catch it: they
        // `drive()` the Sleep on the TEST thread, leaving the pool's single
        // Medium worker free to run the wake callback. Here the future runs on
        // the pool worker (via `spawn_future`) — so with the old behavior, where
        // the sleep-wake was `sink.request(Medium, ...)`, the wake queued behind
        // the very worker parked on this future (one worker per band) and never
        // ran. We must OBSERVE completion via a channel, NOT `join()`/`drive()`
        // on the test thread, or we would re-introduce the free-worker escape
        // hatch and stop reproducing the deadlock.
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let th = timer.handle();

        let (done_tx, done_rx) = mpsc::channel::<()>();
        let jf = spawn_future(&pool.handle(), CallbackPriority::Medium, async move {
            sleep(&th, Duration::from_millis(50)).await;
            done_tx.send(()).unwrap();
        });

        // With the fix (inline wake on the timer thread) the sleep fires and the
        // future finishes well inside T. With the pre-fix band-dispatch wake this
        // recv times out because the wake starves behind the parked worker.
        done_rx.recv_timeout(T).expect(
            "spawned future awaiting sleep deadlocked (wake starved behind its own worker)",
        );
        assert!(join(jf).is_ok());
    }

    #[test]
    fn a_sleep_wake_needs_no_pool_worker() {
        // The inline-wake guarantee, stated directly: pin the band's ONLY
        // worker inside an unrelated blocking callback, and a sleeping task's
        // wake must still land. If the wake needed a worker it would sit behind
        // the pinned one and `fired` would stay false.
        assert_eq!(DEFAULT_THREADS_PER_PRIORITY, 1);
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());

        let (pinned_tx, pinned_rx) = mpsc::channel::<()>();
        let (release_tx, release_rx) = mpsc::channel::<()>();
        pool.request(
            CallbackPriority::Medium,
            Box::new(move || {
                pinned_tx.send(()).unwrap();
                release_rx.recv().unwrap();
            }),
        )
        .unwrap();
        pinned_rx.recv_timeout(T).unwrap(); // the sole Medium worker is busy

        let (woke_tx, woke_rx) = mpsc::channel::<()>();
        // Drive the Sleep on the TEST thread — no pool worker involved at all,
        // so what this observes is purely "did the wake arrive".
        let th = timer.handle();
        let sleeper = std::thread::spawn(move || {
            drive(sleep(&th, Duration::from_millis(30)), || false).unwrap();
            woke_tx.send(()).unwrap();
        });
        woke_rx
            .recv_timeout(T)
            .expect("sleep wake did not arrive while the band's worker was pinned");

        release_tx.send(()).unwrap();
        sleeper.join().unwrap();
    }

    #[test]
    fn three_sleeping_tails_share_one_worker() {
        // The old failure mode, gone. DEFAULT_THREADS_PER_PRIORITY is 1, so
        // under the park-a-worker-per-future design these three tails would
        // have needed three workers: #1 would hold the only one for its whole
        // sleep, and #2 and #3 could not even START until it finished.
        //
        // The assertion is structural, not a stopwatch: every task announces
        // Started before it sleeps and Done after. All three Starteds must
        // arrive before the first Done — which is only possible if each task
        // handed the worker back at its suspension point.
        assert_eq!(DEFAULT_THREADS_PER_PRIORITY, 1);
        let pool = CallbackPool::with_config(DEFAULT_QUEUE_SIZE, DEFAULT_THREADS_PER_PRIORITY);
        let timer = DelayedTimer::new(pool.handle());

        #[derive(Debug, PartialEq, Eq)]
        enum Ev {
            Started,
            Done(u8),
        }

        let (tx, rx) = mpsc::channel::<Ev>();
        let handles: Vec<_> = (0..3u8)
            .map(|i| {
                let th = timer.handle();
                let tx = tx.clone();
                spawn_future(&pool.handle(), CallbackPriority::Medium, async move {
                    tx.send(Ev::Started).unwrap();
                    sleep(&th, Duration::from_millis(120)).await;
                    tx.send(Ev::Done(i)).unwrap();
                    i
                })
            })
            .collect();
        drop(tx);

        for n in 0..3 {
            assert_eq!(
                rx.recv_timeout(T).unwrap(),
                Ev::Started,
                "task {n} had not started before the first task finished — the \
                 worker was held across a suspension"
            );
        }
        let mut done: Vec<u8> = (0..3)
            .map(|_| match rx.recv_timeout(T).unwrap() {
                Ev::Done(i) => i,
                Ev::Started => panic!("only three tasks exist"),
            })
            .collect();
        done.sort_unstable();
        assert_eq!(done, vec![0, 1, 2], "all three tails must complete");

        for (i, jf) in handles.into_iter().enumerate() {
            assert_eq!(join(jf).unwrap() as usize, i);
        }
    }

    // -- invariant 2: abort ------------------------------------------------

    #[test]
    fn abort_while_idle_cancels_cleanly() {
        // Boundary: the task is IDLE — parked between polls on a primitive that
        // will never fire, holding no worker. Nothing but the abort can wake
        // it, so this is what proves `request_abort` schedules.
        let pool = CallbackPool::new();
        let (_tx, rx) = tokio::sync::oneshot::channel::<()>();
        let (jf, task) = spawn_task(&pool.handle(), CallbackPriority::Medium, async move {
            let _ = rx.await;
        });
        parked(&task);

        jf.abort();
        let err = join(jf_reborrow(&jf)).unwrap_err();
        assert!(err.is_cancelled(), "aborted task must report cancelled");
        assert!(jf.is_finished());
    }

    #[test]
    fn abort_before_the_first_poll_cancels_without_running() {
        // Boundary: the task is SCHEDULED but not yet RUNNING. Pin the band's
        // only worker so the task cannot start, abort it, then release. It must
        // resolve cancelled and its body must never have executed.
        assert_eq!(DEFAULT_THREADS_PER_PRIORITY, 1);
        let pool = CallbackPool::new();
        let (pinned_tx, pinned_rx) = mpsc::channel::<()>();
        let (release_tx, release_rx) = mpsc::channel::<()>();
        pool.request(
            CallbackPriority::Medium,
            Box::new(move || {
                pinned_tx.send(()).unwrap();
                release_rx.recv().unwrap();
            }),
        )
        .unwrap();
        pinned_rx.recv_timeout(T).unwrap();

        let ran = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&ran);
        let jf = spawn_future(&pool.handle(), CallbackPriority::Medium, async move {
            flag.store(true, Ordering::SeqCst);
        });
        jf.abort();
        release_tx.send(()).unwrap();

        assert!(join(jf_reborrow(&jf)).unwrap_err().is_cancelled());
        assert!(
            !ran.load(Ordering::SeqCst),
            "an abort observed before the first poll must not run the future"
        );
    }

    #[test]
    fn abort_during_a_poll_is_observed_at_the_next_one() {
        // Boundary: the abort lands while the task is RUNNING, i.e. inside a
        // synchronous stretch. tokio's contract (and the previous park-driver's)
        // is that it is observed at the NEXT suspension point, not mid-poll —
        // so the current poll finishes and the following one cancels.
        let pool = CallbackPool::new();
        let (in_poll_tx, in_poll_rx) = mpsc::channel::<()>();
        let (go_tx, go_rx) = mpsc::channel::<()>();
        let polls = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let counter = Arc::clone(&polls);

        let jf = spawn_future(&pool.handle(), CallbackPriority::Medium, async move {
            counter.fetch_add(1, Ordering::SeqCst);
            // Synchronous stretch: tell the test we are inside the poll and
            // block here until it has aborted us.
            in_poll_tx.send(()).unwrap();
            go_rx.recv().unwrap();
            YieldN(1).await; // the suspension point the cancel is observed at
            counter.fetch_add(100, Ordering::SeqCst);
        });

        in_poll_rx.recv_timeout(T).unwrap();
        jf.abort(); // lands while the task is RUNNING
        go_tx.send(()).unwrap();

        assert!(join(jf_reborrow(&jf)).unwrap_err().is_cancelled());
        assert_eq!(
            polls.load(Ordering::SeqCst),
            1,
            "the code after the suspension point must not have run"
        );
    }

    #[test]
    fn abort_during_a_poll_that_parks_with_no_waker_cancels() {
        // Boundary: the abort lands before the task's first park, when no list
        // holds it yet, and that park leaves no waker anywhere.
        let pool = CallbackPool::new();
        let (in_poll_tx, in_poll_rx) = mpsc::channel::<()>();
        let (go_tx, go_rx) = mpsc::channel::<()>();
        let jf = spawn_future(&pool.handle(), CallbackPriority::Medium, async move {
            in_poll_tx.send(()).unwrap();
            go_rx.recv().unwrap();
            std::future::pending::<()>().await;
        });
        in_poll_rx.recv_timeout(T).unwrap();
        jf.abort();
        go_tx.send(()).unwrap();
        assert!(join(jf).unwrap_err().is_cancelled());
    }

    #[test]
    fn abort_handle_cancels_the_task() {
        let pool = CallbackPool::new();
        let (_tx, rx) = tokio::sync::oneshot::channel::<()>();
        let (jf, task) = spawn_task(&pool.handle(), CallbackPriority::Medium, async move {
            let _ = rx.await;
        });
        let ah = jf.abort_handle();
        parked(&task);
        assert!(!ah.is_finished());
        ah.abort();
        assert!(join(jf).unwrap_err().is_cancelled());
        assert!(ah.is_finished());
    }

    #[test]
    fn abort_after_completion_does_not_rewrite_the_outcome() {
        // Boundary: DONE. `finalize` is idempotent, so a late abort must not
        // turn a delivered value into a cancellation.
        let pool = CallbackPool::new();
        let jf = spawn_future(&pool.handle(), CallbackPriority::Medium, async { 5u32 });
        while !jf.is_finished() {
            std::thread::sleep(Duration::from_millis(2));
        }
        jf.abort();
        assert_eq!(join(jf).unwrap(), 5);
    }

    // -- every handle resolves ---------------------------------------------

    /// Pin the band's single worker and fill its single ring slot, so the
    /// next `callbackRequest` is refused. Returns the release for the worker.
    fn saturate(pool: &CallbackPool) -> mpsc::Sender<()> {
        let (pinned_tx, pinned_rx) = mpsc::channel::<()>();
        let (release_tx, release_rx) = mpsc::channel::<()>();
        pool.request(
            CallbackPriority::Medium,
            Box::new(move || {
                pinned_tx.send(()).unwrap();
                release_rx.recv().unwrap();
            }),
        )
        .unwrap();
        pinned_rx.recv_timeout(T).unwrap();
        pool.request(CallbackPriority::Medium, Box::new(|| {}))
            .unwrap();
        assert!(
            pool.request(CallbackPriority::Medium, Box::new(|| {}))
                .is_err()
        );
        release_tx
    }

    #[test]
    fn a_spawn_onto_a_full_ring_still_runs() {
        // Boundary: ring at capacity when the task is first queued.
        let pool = CallbackPool::with_config(1, 1);
        let release = saturate(&pool);
        let jf = spawn_future(&pool.handle(), CallbackPriority::Medium, async { 1u32 });
        release.send(()).unwrap();
        assert_eq!(join(jf).unwrap(), 1);
    }

    #[test]
    fn a_wake_onto_a_full_ring_is_not_lost() {
        // Boundary: ring at capacity when a suspended task is woken. A
        // long-lived consumer loop dies silently if this wake is refused.
        let pool = CallbackPool::with_config(1, 1);
        let (tx, rx) = tokio::sync::oneshot::channel::<u32>();
        let (polled_tx, polled_rx) = mpsc::channel::<()>();
        let jf = spawn_future(&pool.handle(), CallbackPriority::Medium, async move {
            polled_tx.send(()).unwrap();
            rx.await.unwrap()
        });
        polled_rx.recv_timeout(T).unwrap();

        let release = saturate(&pool);
        tx.send(7).unwrap();
        release.send(()).unwrap();
        assert_eq!(join(jf).unwrap(), 7);
    }

    #[test]
    fn spawn_blocking_returns_value_and_isolates_panic() {
        let pool = CallbackPool::new();
        let jf = spawn_blocking_on(&pool.handle(), CallbackPriority::Medium, |_| 123u32);
        assert_eq!(join(jf).unwrap(), 123);

        let jf = spawn_blocking_on(&pool.handle(), CallbackPriority::Medium, |_| {
            panic!("blocking boom")
        });
        assert!(!join::<()>(jf).unwrap_err().is_cancelled());

        // Worker survived the panic.
        let jf = spawn_blocking_on(&pool.handle(), CallbackPriority::Medium, |_| 5u32);
        assert_eq!(join(jf).unwrap(), 5);
    }

    #[test]
    fn spawn_blocking_offloaded_returns_value_and_isolates_panic() {
        use crate::runtime::task::ThreadPriority;
        static POOL: OffloadPool = OffloadPool::new("test-sbo", ThreadPriority::Low);
        assert_eq!(
            join(spawn_blocking_offloaded(&POOL, || 123u32)).unwrap(),
            123
        );
        let jf = spawn_blocking_offloaded(&POOL, || panic!("offloaded boom"));
        assert!(!join::<()>(jf).unwrap_err().is_cancelled());
        assert_eq!(join(spawn_blocking_offloaded(&POOL, || 5u32)).unwrap(), 5);
        assert_eq!(POOL.worker_count(), 1, "the panic cost the pool its worker");
    }

    /// An abort that lands while the job is still queued cancels it unrun.
    #[test]
    fn spawn_blocking_offloaded_abort_before_start_cancels_unrun() {
        use crate::runtime::offload::MAX_OFFLOAD_WORKERS;
        use crate::runtime::task::ThreadPriority;
        static POOL: OffloadPool = OffloadPool::new("test-sboa", ThreadPriority::Low);
        let (release, held) = mpsc::channel::<()>();
        let held = Arc::new(Mutex::new(held));
        let busy: Vec<_> = (0..MAX_OFFLOAD_WORKERS)
            .map(|_| {
                let held = Arc::clone(&held);
                spawn_blocking_offloaded(&POOL, move || {
                    let _ = held.lock().unwrap().recv_timeout(T);
                })
            })
            .collect();
        let ran = Arc::new(AtomicBool::new(false));
        let queued = spawn_blocking_offloaded(&POOL, {
            let ran = Arc::clone(&ran);
            move || ran.store(true, Ordering::Release)
        });
        queued.abort();
        for _ in &busy {
            release.send(()).unwrap();
        }
        assert!(join(queued).unwrap_err().is_cancelled());
        assert!(!ran.load(Ordering::Acquire), "an aborted job ran");
        for jf in busy {
            join(jf).unwrap();
        }
    }

    /// A wake runs under whatever lock its waker holds — a record's, when a
    /// post notifies a parked tail — so it must not allocate. Counted on the
    /// waking thread only, an IOC thread as a record's is, over wakes that each
    /// re-queued a parked task.
    #[test]
    fn a_wake_of_a_parked_task_allocates_nothing() {
        crate::runtime::task::test_ioc_thread(wakes_allocate_nothing);
    }

    fn wakes_allocate_nothing() {
        let pool = CallbackPool::new();
        let notify = Arc::new(tokio::sync::Notify::new());
        let woken = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let (_jf, task) = spawn_task(&pool.handle(), CallbackPriority::Medium, {
            let (notify, woken) = (Arc::clone(&notify), Arc::clone(&woken));
            async move {
                loop {
                    notify.notified().await;
                    woken.fetch_add(1, Ordering::AcqRel);
                }
            }
        });
        let wait = |cond: &dyn Fn() -> bool| {
            let start = std::time::Instant::now();
            while !cond() {
                assert!(start.elapsed() < T, "the task never got there");
                std::thread::yield_now();
            }
        };
        // One wake of a task that is parked on `notify`: it re-queues the task.
        let wake = |round: usize| {
            wait(&|| task.state.load(Ordering::Acquire) == IDLE);
            counting::arm();
            notify.notify_one();
            let allocs = counting::disarm();
            wait(&|| woken.load(Ordering::Acquire) == round);
            allocs
        };
        // The first wakes may grow the band's node arena to its working size.
        for round in 1..=10 {
            wake(round);
        }
        let enqueues = task.enqueues.load(Ordering::Relaxed);
        let allocs: usize = (11..=110).map(wake).sum();
        assert_eq!(
            task.enqueues.load(Ordering::Relaxed) - enqueues,
            100,
            "a counted wake did not re-queue a parked task"
        );
        assert_eq!(allocs, 0, "allocations in 100 wakes of a parked task");
    }

    #[test]
    fn a_task_spawned_onto_a_shut_down_band_resolves_cancelled() {
        let mut pool = CallbackPool::new();
        let handle = pool.handle();
        pool.shutdown();
        let jf = spawn_future(&handle, CallbackPriority::Medium, async { 1u32 });
        assert!(join(jf).unwrap_err().is_cancelled());
    }

    #[test]
    fn a_task_parked_with_no_waker_lives_until_its_band_shuts_down() {
        // The marker runs after the poll that parked the task: one worker
        // serves the band in order.
        assert_eq!(DEFAULT_THREADS_PER_PRIORITY, 1);
        let mut pool = CallbackPool::new();
        let (alive_tx, alive_rx) = tokio::sync::oneshot::channel::<()>();
        let (polled_tx, polled_rx) = mpsc::channel::<()>();
        let jf = spawn_future(&pool.handle(), CallbackPriority::Medium, async move {
            let _alive = alive_tx;
            polled_tx.send(()).unwrap();
            std::future::pending::<()>().await;
        });
        polled_rx.recv_timeout(T).unwrap();
        let (marker_tx, marker_rx) = mpsc::channel();
        pool.request(
            CallbackPriority::Medium,
            Box::new(move || marker_tx.send(()).unwrap()),
        )
        .unwrap();
        #[derive(Debug)]
        enum Seen {
            Finished,
            Marker,
        }
        fact_budget::barrier::until(
            "the parked task ended with its band up",
            |s| matches!(s, Seen::Finished),
            |s| matches!(s, Seen::Marker),
            |remaining| {
                marker_rx.recv_timeout(remaining).ok()?;
                Some(if jf.is_finished() {
                    Seen::Finished
                } else {
                    Seen::Marker
                })
            },
        );

        pool.shutdown();
        assert!(join(jf).unwrap_err().is_cancelled());
        assert!(
            alive_rx.blocking_recv().is_err(),
            "the cancelled task's future was not dropped"
        );
    }

    /// Runs the closure as it is dropped.
    struct AtDrop<F: FnMut()>(F);

    impl<F: FnMut()> Drop for AtDrop<F> {
        fn drop(&mut self) {
            (self.0)();
        }
    }

    /// Whoever wakes or aborts a task may hold a lock its destructor takes,
    /// and a band that shuts down refuses the wake.
    #[test]
    fn a_wake_or_an_abort_of_a_band_that_shuts_down_drops_no_future() {
        for abort in [false, true] {
            let pool = DedicatedExecutor::new("REFUSEDWAKE", ThreadPriority::Custom(18), 1);
            let pool = pool.expect("executor starts");
            let (in_drop_tx, in_drop_rx) = mpsc::channel::<()>();
            let (go_tx, go_rx) = mpsc::channel::<()>();
            // Listed first: the shutdown is held in its drop, short of the second.
            let holds = AtDrop(move || {
                in_drop_tx.send(()).unwrap();
                go_rx.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
            });
            let (_first, first) =
                spawn_task(&pool.handle(), CallbackPriority::Medium, async move {
                    let _holds = holds;
                    std::future::pending::<()>().await;
                });
            parked(&first);
            let lock = Arc::new(Mutex::new(()));
            let (found_tx, found_rx) = mpsc::channel();
            let takes = Arc::clone(&lock);
            let takes = AtDrop(move || found_tx.send(takes.try_lock().is_ok()).unwrap());
            let (join_second, second) =
                spawn_task(&pool.handle(), CallbackPriority::Medium, async move {
                    let _takes = takes;
                    std::future::pending::<()>().await;
                });
            parked(&second);

            let release = std::thread::spawn(move || pool.release());
            in_drop_rx.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
            let held = lock.lock().unwrap();
            if abort {
                join_second.abort();
            } else {
                second.schedule();
            }
            drop(held);
            go_tx.send(()).unwrap();
            assert!(join(join_second).unwrap_err().is_cancelled());
            assert!(
                found_rx.try_recv().unwrap(),
                "dropped under the lock of who woke it (abort: {abort})"
            );
            release.join().unwrap();
        }
    }

    #[test]
    fn a_first_park_after_its_band_shut_down_cancels_the_task() {
        // Boundary: the band shuts down while the task's first poll is in
        // flight, so the task is not listed when the list closes.
        assert_eq!(DEFAULT_THREADS_PER_PRIORITY, 1);
        let mut pool = CallbackPool::new();
        let handle = pool.handle();
        let (alive_tx, alive_rx) = tokio::sync::oneshot::channel::<()>();
        let (in_poll_tx, in_poll_rx) = mpsc::channel::<()>();
        let (go_tx, go_rx) = mpsc::channel::<()>();
        let jf = spawn_future(&handle, CallbackPriority::Medium, async move {
            let _alive = alive_tx;
            in_poll_tx.send(()).unwrap();
            go_rx.recv().unwrap();
            std::future::pending::<()>().await;
        });
        in_poll_rx.recv_timeout(T).unwrap();
        let shutdown = std::thread::spawn(move || pool.shutdown());
        // Only a shut-down band resolves a spawn before its worker is free.
        while !spawn_future(&handle, CallbackPriority::Medium, async {}).is_finished() {
            std::thread::sleep(Duration::from_millis(1));
        }
        go_tx.send(()).unwrap();
        assert!(join(jf).unwrap_err().is_cancelled());
        assert!(
            alive_rx.blocking_recv().is_err(),
            "the cancelled task's future was not dropped"
        );
        shutdown.join().unwrap();
    }

    /// Panics as it is dropped.
    struct Breaks;

    impl Drop for Breaks {
        fn drop(&mut self) {
            panic!("a destructor's panic");
        }
    }

    #[test]
    fn a_destructors_panic_leaves_a_shutdown_the_tasks_behind_it() {
        let mut pool = CallbackPool::new();
        let (parked_tx, parked_rx) = mpsc::channel::<()>();
        let tasks: Vec<_> = (0..3)
            .map(|at| {
                let parked = parked_tx.clone();
                spawn_future(&pool.handle(), CallbackPriority::Medium, async move {
                    let _breaks = (at == 0).then(|| Breaks);
                    parked.send(()).unwrap();
                    std::future::pending::<()>().await;
                })
            })
            .collect();
        for _ in &tasks {
            parked_rx.recv_timeout(T).unwrap();
        }
        pool.shutdown();
        let finished: Vec<bool> = tasks.iter().map(JoinFuture::is_finished).collect();
        assert_eq!(finished, [true, true, true]);
        let ends = tasks.into_iter().map(|task| join(task).unwrap_err());
        let cancelled: Vec<bool> = ends.map(|end| end.is_cancelled()).collect();
        assert_eq!(cancelled, [false, true, true]);
    }

    /// Ready with 7 once `ends`, else never.
    struct EndsOrParks {
        ends: bool,
        polled: Option<mpsc::Sender<()>>,
        _breaks: Breaks,
    }

    impl Future for EndsOrParks {
        type Output = u32;

        fn poll(mut self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<u32> {
            self.polled.take().unwrap().send(()).unwrap();
            if self.ends {
                Poll::Ready(7)
            } else {
                Poll::Pending
            }
        }
    }

    /// The build's own `spawn`: the tokio build holds this to tokio's answer.
    #[epics_macros_rs::epics_test]
    async fn a_destructors_panic_reads_as_the_tasks_whether_it_finished_or_was_aborted() {
        use crate::runtime::task;
        let reactor = task::Reactor::current().expect("inside the test runtime");
        for ends in [true, false] {
            let (polled_tx, polled_rx) = mpsc::channel();
            let task = reactor.spawn(EndsOrParks {
                ends,
                polled: Some(polled_tx),
                _breaks: Breaks,
            });
            while polled_rx.try_recv().is_err() {
                task::yield_now().await;
            }
            if !ends {
                task.abort();
            }
            let end = task::timeout(T, task).await.expect("resolved");
            assert!(!end.expect_err("no value").is_cancelled());
        }
    }

    #[test]
    fn a_delayed_spawn_onto_a_shut_down_timer_resolves_cancelled() {
        let pool = CallbackPool::new();
        let timer = DelayedTimer::new(pool.handle());
        let th = timer.handle();
        drop(timer);
        let jf = spawn_future_after(
            &pool.handle(),
            &th,
            CallbackPriority::Medium,
            Duration::from_secs(1),
            || true,
            async { 1u32 },
        );
        assert!(join(jf).unwrap_err().is_cancelled());
    }

    /// The allocations of the thread that armed it, in this test binary.
    mod counting {
        use std::alloc::{GlobalAlloc, Layout, System};
        use std::cell::Cell;

        thread_local! {
            static ARMED: Cell<bool> = const { Cell::new(false) };
            static ALLOCS: Cell<usize> = const { Cell::new(0) };
        }

        pub fn arm() {
            ALLOCS.with(|n| n.set(0));
            ARMED.with(|a| a.set(true));
        }

        pub fn disarm() -> usize {
            ARMED.with(|a| a.set(false));
            assert!(
                crate::runtime::task::in_test_ioc_thread(),
                "counted off an IOC thread"
            );
            ALLOCS.with(Cell::get)
        }

        struct Counting;

        unsafe impl GlobalAlloc for Counting {
            unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
                if ARMED.with(Cell::get) {
                    ALLOCS.with(|n| n.set(n.get() + 1));
                }
                // SAFETY: forwarded unchanged.
                unsafe { System.alloc(layout) }
            }

            unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
                // SAFETY: forwarded unchanged.
                unsafe { System.dealloc(ptr, layout) }
            }
        }

        #[global_allocator]
        static GLOBAL: Counting = Counting;
    }
}
