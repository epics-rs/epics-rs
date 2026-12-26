use std::collections::VecDeque;
use std::future::{Future, poll_fn};
use std::pin::Pin;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::task::{Context, Poll, Wake, Waker};

use tokio::task::coop::has_budget_remaining;

use crate::runtime::sync::AtomicWaker;

const BITS: usize = usize::BITS as usize;

/// Waits for all of `futures`; their outputs come in the order of these. Each
/// is polled once at first, and then only when it was woken.
///
/// `futures_util`'s, from 31 futures on, wakes its own task as long as another
/// thread is half-way through a wake: a caller of a higher priority on the same
/// CPU then polls for ever, and that thread never goes on.
pub async fn join_all<F: Future>(futures: impl IntoIterator<Item = F>) -> Vec<F::Output> {
    let futures: Vec<_> = futures.into_iter().map(Box::pin).collect();
    let woken = Arc::new(Woken {
        futures: (0..futures.len().div_ceil(BITS))
            .map(|_| AtomicUsize::new(0))
            .collect(),
        task: AtomicWaker::new(),
    });
    let mut left = futures.len();
    let mut due: VecDeque<usize> = (0..left).collect();
    let mut futures: Vec<_> = futures
        .into_iter()
        .enumerate()
        .map(|(at, future)| {
            let woken = Arc::clone(&woken);
            One::Runs(future, Arc::new(Wakes { woken, at }).into())
        })
        .collect();
    poll_fn(|cx| {
        woken.task.register(cx.waker());
        let mut looked = false;
        loop {
            let Some(at) = due.pop_front() else {
                if looked {
                    break;
                }
                looked = true;
                due.extend(woken.take());
                continue;
            };
            if let One::Runs(future, waker) = &mut futures[at]
                && let Poll::Ready(output) = future.as_mut().poll(&mut Context::from_waker(waker))
            {
                futures[at] = One::Ended(output);
                left -= 1;
            }
            if !has_budget_remaining() {
                cx.waker().wake_by_ref();
                break;
            }
        }
        if left == 0 {
            Poll::Ready(())
        } else {
            Poll::Pending
        }
    })
    .await;
    let ended = |one| match one {
        One::Ended(output) => output,
        One::Runs(..) => unreachable!("none is left"),
    };
    futures.into_iter().map(ended).collect()
}

enum One<F: Future> {
    Runs(Pin<Box<F>>, Waker),
    Ended(F::Output),
}

/// The futures woken since they were looked for, a bit each, and the task to
/// tell.
struct Woken {
    futures: Box<[AtomicUsize]>,
    task: AtomicWaker,
}

impl Woken {
    fn take(&self) -> impl Iterator<Item = usize> {
        let woken = self.futures.iter().enumerate();
        // Most hold none, and a look is less than a swap.
        let woken = woken.filter(|(_, bits)| bits.load(Ordering::Relaxed) != 0);
        woken.flat_map(|(at, bits)| {
            let mut bits = bits.swap(0, Ordering::Acquire);
            std::iter::from_fn(move || {
                let lowest = bits.trailing_zeros() as usize;
                bits &= bits.checked_sub(1)?;
                Some(at * BITS + lowest)
            })
        })
    }
}

struct Wakes {
    woken: Arc<Woken>,
    at: usize,
}

impl Wake for Wakes {
    fn wake(self: Arc<Self>) {
        self.wake_by_ref();
    }

    fn wake_by_ref(self: &Arc<Self>) {
        let bits = &self.woken.futures[self.at / BITS];
        bits.fetch_or(1 << (self.at % BITS), Ordering::Release);
        self.woken.task.wake();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::pin::pin;
    use std::sync::Mutex;
    use std::thread::{self, ThreadId};

    /// Ends with its number once `ends`, and counts its polls.
    #[derive(Default)]
    struct Told {
        polls: AtomicUsize,
        ends: Mutex<(bool, Option<Waker>)>,
    }

    impl Told {
        async fn ended(&self, n: usize) -> usize {
            poll_fn(|cx| {
                self.polls.fetch_add(1, Ordering::Relaxed);
                let mut ends = self.ends.lock().unwrap();
                ends.1 = Some(cx.waker().clone());
                if ends.0 {
                    Poll::Ready(n)
                } else {
                    Poll::Pending
                }
            })
            .await
        }

        fn end(&self) {
            let mut ends = self.ends.lock().unwrap();
            ends.0 = true;
            ends.1.take().unwrap().wake();
        }

        fn wake(&self) {
            let waker = self.ends.lock().unwrap().1.clone();
            waker.unwrap().wake();
        }

        fn polls(&self) -> usize {
            self.polls.load(Ordering::Relaxed)
        }
    }

    fn told<const N: usize>() -> [Told; N] {
        std::array::from_fn(|_| Told::default())
    }

    fn all(told: &[Told]) -> impl Future<Output = Vec<usize>> {
        join_all(told.iter().enumerate().map(|(n, told)| told.ended(n)))
    }

    #[test]
    fn the_outputs_come_in_order_whichever_ends_first() {
        let mut cx = Context::from_waker(Waker::noop());
        assert_eq!(pin!(all(&[])).poll(&mut cx), Poll::Ready(vec![]));
        let told = told::<{ BITS + 1 }>();
        let mut all = pin!(all(&told));
        for told in told.iter().rev() {
            assert!(all.as_mut().poll(&mut cx).is_pending());
            told.end();
        }
        assert_eq!(all.poll(&mut cx), Poll::Ready((0..=BITS).collect()));
    }

    #[test]
    fn only_one_that_was_woken_is_polled_again() {
        let mut cx = Context::from_waker(Waker::noop());
        let told = told::<{ 2 * BITS }>();
        let mut all = pin!(all(&told));
        assert!(all.as_mut().poll(&mut cx).is_pending());
        for at in [0, BITS - 1, BITS, 2 * BITS - 1] {
            told[at].wake();
            assert!(all.as_mut().poll(&mut cx).is_pending());
            assert!(all.as_mut().poll(&mut cx).is_pending());
            assert_eq!(told[at].polls(), 2);
        }
        assert_eq!(told.iter().map(Told::polls).sum::<usize>(), 2 * BITS + 4);
    }

    struct WokenBy(ThreadId);

    impl Wake for WokenBy {
        fn wake(self: Arc<Self>) {
            assert_ne!(self.0, thread::current().id(), "woken by its own poll");
        }
    }

    #[test]
    fn a_poll_while_one_is_woken_wakes_nobody() {
        let told = told::<BITS>();
        let mut all = pin!(all(&told));
        let waker = Arc::new(WokenBy(thread::current().id())).into();
        let mut cx = Context::from_waker(&waker);
        assert!(all.as_mut().poll(&mut cx).is_pending());
        let rounds = if cfg!(miri) { 10 } else { 5_000 };
        thread::scope(|scope| {
            let wakes = scope.spawn(|| (0..rounds).for_each(|_| told.iter().for_each(Told::wake)));
            while !wakes.is_finished() {
                assert!(all.as_mut().poll(&mut cx).is_pending());
            }
        });
    }

    /// It ends as soon as they all did, and lets other tasks of its worker run
    /// in between; what the budget did not reach is not polled for nothing.
    #[test]
    fn many_that_are_ready_give_the_worker_away() {
        const MANY: usize = 1_000;
        let polls = AtomicUsize::new(0);
        let ready = (0..MANY).map(|n| {
            let (tx, mut rx) = tokio::sync::oneshot::channel();
            tx.send(n).unwrap();
            let polls = &polls;
            poll_fn(move |cx| {
                polls.fetch_add(1, Ordering::Relaxed);
                Pin::new(&mut rx).poll(cx).map(Result::unwrap)
            })
        });
        // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the
        // exec-backend suite; the turns it counts are a tokio task's.
        let rt = tokio::runtime::Builder::new_current_thread()
            .build()
            .unwrap();
        let (outputs, turns) = rt.block_on(async {
            let turns = Arc::new(AtomicUsize::new(0));
            let counts = Arc::clone(&turns);
            tokio::spawn(async move {
                loop {
                    counts.fetch_add(1, Ordering::Relaxed);
                    tokio::task::yield_now().await;
                }
            });
            let outputs = join_all(ready).await;
            (outputs, turns.load(Ordering::Relaxed))
        });
        assert_eq!(outputs, (0..MANY).collect::<Vec<_>>());
        assert_eq!(polls.into_inner(), MANY);
        assert!(turns >= MANY / 128, "{turns}");
    }
}
