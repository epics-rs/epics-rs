//! The work one turn of a task may do on a shared worker.
//!
//! A [`background`](super::background) worker polls its tasks in turn, so a
//! task whose poll never ends keeps the others waiting for good. What hands
//! work to a task takes a unit here for each piece, and once the turn's units
//! are gone it wakes the task and is [`Poll::Pending`]: the poll ends and the
//! task goes to the end of its worker's queue. This is tokio's `coop` budget,
//! which tokio sets only for its own runtime's tasks; there a unit is one of
//! tokio's, whatever waker it is asked for with.
//!
//! The units are for ops polled with the task's own waker, or with one that
//! stands for it ([`poll_under`]). One polled with any other waker is neither
//! refused nor charged: its poller takes [`Poll::Pending`] for "nothing is
//! there", or keeps the worker until the op is ready.
//!
//! A refusal only makes the task wait for its next turn; it is no answer.
//! So a deadline that is due in a spent turn counts from the next one
//! (`poll_due`), and a poll that is not repeated is made [`outside`].

use std::cell::Cell;
use std::task::{Context, Poll};

/// tokio's number.
pub const UNITS: u8 = 128;

struct Turn {
    /// The data pointer of the polled task's waker, or [`NO_TASK`].
    task: Cell<*const ()>,
    left: Cell<u8>,
}

/// An address no waker holds; [`Waker::noop`](std::task::Waker::noop) holds null.
const NO_TASK: *const () = (&raw const NOT_A_TASK).cast();
static NOT_A_TASK: u8 = 0;

thread_local! {
    static TURN: Turn = const { Turn { task: Cell::new(NO_TASK), left: Cell::new(0) } };
}

/// Run one poll of the task `cx` wakes as a turn.
pub(crate) fn run<R>(cx: &mut Context<'_>, poll: impl FnOnce(&mut Context<'_>) -> R) -> R {
    TURN.with(|turn| {
        turn.left.set(UNITS);
        turn.task.set(cx.waker().data());
        let _end = Back(turn, NO_TASK);
        poll(cx)
    })
}

/// Sets the turn's waker on drop.
struct Back<'a>(&'a Turn, *const ());

impl Drop for Back<'_> {
    fn drop(&mut self) {
        self.0.task.set(self.1);
    }
}

/// Take one unit for a piece of work that cannot be refused; what the task
/// asks [`poll`] for next is, once none is left.
#[inline]
pub fn take() {
    count();
    // The waker is for a refusal, and nothing is refused here.
    #[cfg(tokio_backend)]
    if let Poll::Ready(unit) =
        tokio::task::coop::poll_proceed(&mut Context::from_waker(std::task::Waker::noop()))
    {
        unit.made_progress();
    }
}

#[inline]
fn count() {
    // `Err`: a thread-local's destructor runs after this one's, in no turn.
    let _ = TURN.try_with(|turn| turn.left.set(turn.left.get().saturating_sub(1)));
}

/// Poll `op` for one unit of the turn. A pending `op` costs nothing, or the
/// idle sources a task polls first would use up the turn of the ready one
/// behind them.
#[inline]
pub fn poll<T>(cx: &mut Context<'_>, op: impl FnOnce(&mut Context<'_>) -> Poll<T>) -> Poll<T> {
    if refuses(cx) {
        return refuse(cx);
    }
    #[cfg(tokio_backend)]
    let unit = std::task::ready!(tokio::task::coop::poll_proceed(cx));
    let waker = cx.waker().data();
    let polled = uncharged(cx, op);
    if polled.is_ready() {
        #[cfg(tokio_backend)]
        unit.made_progress();
        if TURN.try_with(|turn| turn.task.get() == waker) == Ok(true) {
            count();
        }
    }
    polled
}

/// Poll `op` once with nothing in it refused or charged by tokio.
#[inline]
fn uncharged<T>(cx: &mut Context<'_>, op: impl FnOnce(&mut Context<'_>) -> Poll<T>) -> Poll<T> {
    #[cfg(tokio_backend)]
    {
        let mut op = Some(op);
        let op = std::future::poll_fn(|cx| op.take().expect("polled once")(cx));
        std::pin::pin!(tokio::task::coop::unconstrained(op)).poll(cx)
    }
    #[cfg(not(tokio_backend))]
    op(cx)
}

/// Whether `cx` is a turn with no unit left.
#[inline]
fn refuses(cx: &Context<'_>) -> bool {
    // The units first: comparing the waker costs every poll of every source.
    TURN.try_with(|turn| turn.left.get() == 0 && turn.task.get() == cx.waker().data()) == Ok(true)
}

/// Whether the turn, or tokio's budget, refuses what the task asks for next:
/// [`Poll::Pending`] then says nothing about the source.
#[inline]
pub fn spent(cx: &Context<'_>) -> bool {
    #[cfg(tokio_backend)]
    if !tokio::task::coop::has_budget_remaining() {
        return true;
    }
    refuses(cx)
}

/// Complete a wait whose deadline is due. In a spent turn the op it bounds may
/// have been refused, so the wait is put off to the next turn: once, or an op
/// that spends every turn would have no deadline.
pub(crate) fn poll_due(cx: &mut Context<'_>, put_off: &mut bool) -> Poll<()> {
    if spent(cx) && !std::mem::replace(put_off, true) {
        return refuse(cx);
    }
    Poll::Ready(())
}

/// Poll `op` with nothing in it refused or charged. For a poll that is not
/// repeated: there [`Poll::Pending`] must mean that `op` has to wait.
#[inline]
pub fn outside<T>(cx: &mut Context<'_>, op: impl FnMut(&mut Context<'_>) -> Poll<T>) -> Poll<T> {
    TURN.with(|turn| {
        let _back = Back(turn, turn.task.replace(NO_TASK));
        uncharged(cx, op)
    })
}

/// What `op` says when it is polled once, [`outside`]: `None` if it has to
/// wait. That is an answer either way, so a look takes a unit of the turn, or
/// a task that only takes looks would have no end of its turn. In a spent turn
/// it is put off like a wait that is due ([`poll_due`]).
pub(crate) async fn look<T>(mut op: impl FnMut(&mut Context<'_>) -> Poll<T>) -> Option<T> {
    let mut put_off = false;
    std::future::poll_fn(|cx| {
        std::task::ready!(poll_due(cx, &mut put_off));
        if TURN.try_with(|turn| turn.task.get() == cx.waker().data()) == Ok(true) {
            count();
        }
        #[cfg(tokio_backend)]
        if let Poll::Ready(unit) = tokio::task::coop::poll_proceed(cx) {
            unit.made_progress();
        }
        Poll::Ready(match outside(cx, &mut op) {
            Poll::Ready(said) => Some(said),
            Poll::Pending => None,
        })
    })
    .await
}

/// Poll `op` with a waker of the caller's own that stands for the task `task`
/// wakes: what `op` polls with it is part of the task's turn. A caller that
/// tells its sources apart by their wakers polls each with this.
#[inline]
pub fn poll_under<T>(
    task: &Context<'_>,
    own: &mut Context<'_>,
    op: impl FnOnce(&mut Context<'_>) -> Poll<T>,
) -> Poll<T> {
    #[cfg(tokio_backend)]
    if !tokio::task::coop::has_budget_remaining() {
        drop(std::task::ready!(tokio::task::coop::poll_proceed(own)));
    }
    TURN.with(|turn| {
        let before = turn.task.get();
        if before == task.waker().data() {
            if turn.left.get() == 0 {
                return refuse(own);
            }
            turn.task.set(own.waker().data());
        }
        let _back = Back(turn, before);
        op(own)
    })
}

#[cold]
fn refuse<T>(cx: &mut Context<'_>) -> Poll<T> {
    cx.waker().wake_by_ref();
    Poll::Pending
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::runtime::background::{CallbackPool, CallbackPriority, spawn_future};
    use crate::runtime::task::{
        Elapsed, Instant, deadline_from_now, park_on_interruptible, timeout, timeout_at,
    };
    use std::future::poll_fn;
    use std::pin::Pin;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::task::Waker;
    use std::time::Duration;

    fn block_on<F: Future>(future: F) -> F::Output {
        park_on_interruptible(future, || false).expect("never cancelled")
    }

    /// What polls the tasks of [`done_when_the_next_task_runs`].
    #[derive(Clone, Copy, Debug)]
    pub(in crate::runtime) enum Worker {
        Callback,
        #[cfg(tokio_backend)]
        Tokio,
    }

    pub(in crate::runtime) const WORKERS: &[Worker] = &[
        Worker::Callback,
        #[cfg(tokio_backend)]
        Worker::Tokio,
    ];

    /// The pieces of `work` its task has done when the task queued behind it
    /// on the same worker first runs. `work` counts each piece it did.
    pub(in crate::runtime) fn done_when_the_next_task_runs<F>(
        worker: Worker,
        work: impl FnOnce(Arc<AtomicUsize>) -> F,
    ) -> usize
    where
        F: Future<Output = ()> + Send + 'static,
    {
        match worker {
            Worker::Callback => on_a_callback_worker(work),
            #[cfg(tokio_backend)]
            Worker::Tokio => on_a_tokio_worker(work),
        }
    }

    #[cfg(tokio_backend)]
    fn on_a_tokio_worker<F>(work: impl FnOnce(Arc<AtomicUsize>) -> F) -> usize
    where
        F: Future<Output = ()> + Send + 'static,
    {
        let runtime = tokio::runtime::Builder::new_current_thread()
            .build()
            .expect("runtime");
        let done = Arc::new(AtomicUsize::new(0));
        runtime.block_on(async {
            let busy = tokio::spawn(work(Arc::clone(&done)));
            let next = tokio::spawn(async move { done.load(Ordering::Relaxed) });
            let seen = next.await.expect("next");
            busy.await.expect("busy");
            seen
        })
    }

    fn on_a_callback_worker<F>(work: impl FnOnce(Arc<AtomicUsize>) -> F) -> usize
    where
        F: Future<Output = ()> + Send + 'static,
    {
        const BAND: CallbackPriority = CallbackPriority::Medium;
        let pool = CallbackPool::with_config(16, 1);
        let (queued, both_queued) = std::sync::mpsc::channel::<()>();
        pool.request(BAND, Box::new(move || both_queued.recv().expect("queued")))
            .expect("request");
        let done = Arc::new(AtomicUsize::new(0));
        let busy = spawn_future(&pool.handle(), BAND, work(Arc::clone(&done)));
        let next = spawn_future(
            &pool.handle(),
            BAND,
            async move { done.load(Ordering::Relaxed) },
        );
        queued.send(()).expect("the worker waits");
        let seen = block_on(next).expect("next");
        block_on(busy).expect("busy");
        seen
    }

    async fn ready_op() {
        poll_fn(|cx| poll(cx, |_| Poll::Ready(()))).await
    }

    #[test]
    fn a_task_gives_way_after_its_units() {
        let units = UNITS as usize;
        for &worker in WORKERS {
            for (work, before_next) in [
                (units - 1, units - 1),
                (units, units),
                (units + 1, units),
                (10 * units, units),
            ] {
                let seen = done_when_the_next_task_runs(worker, |done| async move {
                    for _ in 0..work {
                        ready_op().await;
                        done.fetch_add(1, Ordering::Relaxed);
                    }
                });
                assert_eq!(seen, before_next, "{work} pieces of work, {worker:?}");
            }
        }
    }

    /// A frame that was read with others is such a piece, taken under the
    /// waker of the arm that reads.
    #[test]
    fn work_that_cannot_be_refused_ends_the_turn_at_the_next_poll() {
        let units = UNITS as usize;
        for &worker in WORKERS {
            for (at_a_time, before_next) in [(1, units), (units - 1, 2 * (units - 1)), (300, 300)] {
                let seen = done_when_the_next_task_runs(worker, |done| async move {
                    while done.load(Ordering::Relaxed) < 10 * units {
                        poll_fn(|cx| {
                            let arm = cx.waker().clone();
                            poll_under(cx, &mut Context::from_waker(&arm), |_| Poll::Ready(()))
                        })
                        .await;
                        for _ in 0..at_a_time {
                            take();
                            done.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                });
                assert_eq!(seen, before_next, "{at_a_time} at a time, {worker:?}");
            }
        }
    }

    /// Or a task that polls many idle sources before the ready one would be
    /// refused at the ready one in every turn.
    #[test]
    fn a_pending_op_takes_no_unit() {
        run(&mut Context::from_waker(Waker::noop()), |cx| {
            for _ in 0..10 * UNITS as usize {
                assert!(poll(cx, |_| Poll::<()>::Pending).is_pending());
            }
            for _ in 0..UNITS {
                assert!(poll(cx, |_| Poll::Ready(())).is_ready());
            }
            assert!(poll(cx, |_| Poll::Ready(())).is_pending());
        });
    }

    fn use_up(cx: &mut Context<'_>) {
        while poll(cx, |_| Poll::Ready(())).is_ready() {}
    }

    #[test]
    fn nothing_is_refused_outside_a_turn() {
        let cx = &mut Context::from_waker(Waker::noop());
        let goes_on = |cx: &mut Context<'_>| {
            (0..10 * UNITS as usize).all(|_| poll(cx, |_| Poll::Ready(())).is_ready())
        };
        assert!(goes_on(cx));
        let panicked = std::panic::catch_unwind(|| {
            run(&mut Context::from_waker(Waker::noop()), |cx| {
                use_up(cx);
                panic!("a poll that panics")
            })
        });
        assert!(panicked.is_err());
        assert!(goes_on(cx), "a panic left its turn behind");
    }

    /// Its answer is not the task's: a refusal would reach whoever polls it
    /// as "nothing is there".
    #[test]
    fn an_op_polled_with_another_waker_is_outside_the_turn() {
        struct Other;
        impl std::task::Wake for Other {
            fn wake(self: Arc<Self>) {
                panic!("woken by a refusal");
            }
        }
        let other = Waker::from(Arc::new(Other));
        run(&mut Context::from_waker(Waker::noop()), |cx| {
            let other = &mut Context::from_waker(&other);
            for _ in 0..10 * UNITS as usize {
                assert!(poll(other, |_| Poll::Ready(())).is_ready());
            }
            assert!(poll(cx, |_| Poll::Ready(())).is_ready(), "it took a unit");
            use_up(cx);
            assert!(poll(other, |_| Poll::Ready(())).is_ready());
        });
    }

    #[test]
    fn a_poll_made_outside_is_not_refused_and_the_turn_goes_on() {
        run(&mut Context::from_waker(Waker::noop()), |cx| {
            use_up(cx);
            assert!(spent(cx));
            let polled = outside(cx, |cx| {
                assert!(!spent(cx));
                poll(cx, |_| Poll::Ready(()))
            });
            assert!(polled.is_ready());
            assert!(spent(cx));
        });
    }

    #[test]
    fn a_waker_that_stands_for_the_task_shares_its_turn() {
        struct Arm(AtomicUsize);
        impl std::task::Wake for Arm {
            fn wake(self: Arc<Self>) {
                self.0.fetch_add(1, Ordering::Relaxed);
            }
        }
        let arm = Arc::new(Arm(AtomicUsize::new(0)));
        let own = Waker::from(Arc::clone(&arm));
        let own = &mut Context::from_waker(&own);
        let woken = || arm.0.load(Ordering::Relaxed);
        run(&mut Context::from_waker(Waker::noop()), |cx| {
            for _ in 0..UNITS / 2 {
                assert!(poll(cx, |_| Poll::Ready(())).is_ready());
                assert!(poll_under(cx, own, |own| poll(own, |_| Poll::Ready(()))).is_ready());
            }
            assert_eq!(woken(), 0);
            assert!(poll(cx, |_| Poll::Ready(())).is_pending(), "back to `cx`");
            let refused = poll_under(cx, own, |_| -> Poll<()> { panic!("polled") });
            assert!(refused.is_pending());
            assert_eq!(woken(), 1);
        });
        run(&mut Context::from_waker(Waker::noop()), |cx| {
            let within = poll_under(cx, own, |own| {
                use_up(own);
                poll(own, |_| Poll::Ready(()))
            });
            assert!(within.is_pending());
            assert!(poll(cx, |_| Poll::Ready(())).is_pending());
        });
        let outside = &Context::from_waker(Waker::noop());
        for _ in 0..10 * UNITS as usize {
            assert!(poll_under(outside, own, |own| poll(own, |_| Poll::Ready(()))).is_ready());
        }
    }

    /// A blocking drive inside a task keeps the worker whatever it is
    /// refused, so it must go on rather than wait for a turn that cannot come.
    #[test]
    fn a_drive_nested_in_a_turn_goes_on() {
        let work = 10 * UNITS as usize;
        let seen = done_when_the_next_task_runs(Worker::Callback, |done| async move {
            block_on(async {
                for _ in 0..work {
                    ready_op().await;
                    done.fetch_add(1, Ordering::Relaxed);
                }
            });
        });
        assert_eq!(seen, work);
    }

    /// The same inside a tokio task whose budget is spent.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    async fn a_drive_nested_in_a_tokio_task_goes_on() {
        tokio::spawn(poll_fn(|cx| {
            use_up(cx);
            let driven = crate::runtime::task::block_on_sync(async {
                for _ in 0..10 * usize::from(UNITS) {
                    ready_op().await;
                }
            });
            driven.expect("a worker may block");
            Poll::Ready(())
        }))
        .await
        .expect("driven");
    }

    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_unconstrained_poll_is_not_refused() {
        let work = async {
            for _ in 0..10 * usize::from(UNITS) {
                ready_op().await;
            }
        };
        let mut work = std::pin::pin!(tokio::task::coop::unconstrained(work));
        poll_fn(|cx| {
            use_up(cx);
            assert!(work.as_mut().poll(cx).is_ready());
            Poll::Ready(())
        })
        .await;
    }

    /// `timeout(ZERO, ..)` asks whether the work is done, in whatever turn.
    type Unit = fn(&mut Context<'_>) -> Poll<()>;
    type Wait = Pin<Box<dyn Future<Output = Result<(), Elapsed>> + Send>>;

    /// A refused op has not answered, so a wait for it does not end at its
    /// deadline either: the op has its poll in the next turn. `on_task` runs
    /// a wait on a task, whose turn is made of `unit`s.
    fn a_wait_outlasts_a_spent_turn(unit: Unit, on_task: impl Fn(Wait) -> Result<(), Elapsed>) {
        const AFTER: Duration = Duration::from_millis(50);
        let spend = move || {
            poll_fn(move |cx| {
                while unit(cx).is_ready() {}
                Poll::Ready(())
            })
        };
        let due_at_once = async move {
            spend().await;
            timeout(Duration::ZERO, poll_fn(unit)).await
        };
        assert_eq!(on_task(Box::pin(due_at_once)), Ok(()));

        // Begun in one turn, and due in a later one that is spent.
        let late = |mut wait: Wait| {
            on_task(Box::pin(async move {
                assert!(poll_fn(|cx| Poll::Ready(wait.as_mut().poll(cx).is_pending())).await);
                let due = deadline_from_now(AFTER);
                while Instant::now() < due {
                    std::thread::yield_now();
                }
                spend().await;
                wait.await
            }))
        };
        let second_poll = || {
            let mut polled = false;
            poll_fn(move |cx| match std::mem::replace(&mut polled, true) {
                true => unit(cx),
                false => Poll::Pending,
            })
        };
        assert_eq!(late(Box::pin(timeout(AFTER, second_poll()))), Ok(()));
        let op = second_poll();
        let due_at = async move { timeout_at(deadline_from_now(AFTER), op).await };
        assert_eq!(late(Box::pin(due_at)), Ok(()));
        assert!(late(Box::pin(timeout(AFTER, std::future::pending()))).is_err());

        // Every poll of this op ends in a refusal, of its own doing.
        let spends_every_turn = async move {
            loop {
                poll_fn(unit).await;
            }
        };
        assert!(on_task(Box::pin(timeout(AFTER, spends_every_turn))).is_err());

        // One that is due is put off by it once.
        let (mut turns, mut due) = (0, Box::pin(timeout(Duration::ZERO, poll_fn(unit))));
        let beside = poll_fn(move |cx| {
            turns += 1;
            assert!(turns <= 2, "put off in every turn");
            while unit(cx).is_ready() {}
            due.as_mut().poll(cx)
        });
        assert_eq!(on_task(Box::pin(beside)), Ok(()));
    }

    #[test]
    fn a_wait_on_a_worker_outlasts_a_spent_turn() {
        let pool = CallbackPool::with_config(16, 1);
        a_wait_outlasts_a_spent_turn(
            |cx| poll(cx, |_| Poll::Ready(())),
            |wait| {
                let task = spawn_future(&pool.handle(), CallbackPriority::Medium, wait);
                let ended = block_on(timeout(fact_budget::FACT_BUDGET, task));
                ended.expect("the wait never ends").expect("task")
            },
        );
    }

    #[cfg(tokio_backend)]
    #[test]
    fn a_wait_on_a_runtime_outlasts_a_spent_budget() {
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_time()
            .build()
            .expect("runtime");
        a_wait_outlasts_a_spent_turn(
            |cx| tokio::task::coop::poll_proceed(cx).map(|unit| unit.made_progress()),
            |wait| {
                let task = runtime.spawn(wait);
                let ended = runtime.block_on(timeout(fact_budget::FACT_BUDGET, task));
                ended.expect("the wait never ends").expect("task")
            },
        );
    }

    /// A wait past its deadline answers in its first turn, whatever its op
    /// says: a loop of them has no other end of its turn.
    #[test]
    fn an_expired_wait_takes_a_unit() {
        fn seen_of<F>(worker: Worker, op: fn() -> F) -> usize
        where
            F: Future<Output = ()> + Send + 'static,
        {
            done_when_the_next_task_runs(worker, move |done| async move {
                for _ in 0..10 * UNITS as usize {
                    let _ = timeout(Duration::ZERO, op()).await;
                    done.fetch_add(1, Ordering::Relaxed);
                }
            })
        }
        for &worker in WORKERS {
            for seen in [
                seen_of(worker, ready_op),
                seen_of(worker, std::future::pending::<()>),
            ] {
                assert_eq!(seen, UNITS as usize, "{worker:?}");
            }
        }
    }

    #[test]
    fn a_task_that_always_has_work_can_be_stopped() {
        let pool = CallbackPool::with_config(16, 1);
        let flood = spawn_future(&pool.handle(), CallbackPriority::Medium, async {
            loop {
                ready_op().await;
            }
        });
        flood.abort_handle().abort();
        assert!(block_on(flood).unwrap_err().is_cancelled());
    }
}
