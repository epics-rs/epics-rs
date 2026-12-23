//! Callbacks that serve a queue without a limit of its own, a turn a run.
//!
//! C bounds such a queue by its ring and loses what does not fit. Here nothing
//! is lost, so a run serves all that was queued as it began, and what arrives
//! meanwhile waits for the next: any fixed number a run falls ever further
//! behind once more than that arrives between two runs, and serving until the
//! queue is empty keeps the band's worker for as long as the producer keeps up.
//! A run also ends after 10 ms: when the items cost more than the time between
//! them, each run would find more queued than the one before it.

use std::ops::Deref;
use std::sync::{Arc, Weak};
use std::time::{Duration, Instant};

use super::{CallbackBody, CallbackCell, CallbackPriority};
use crate::runtime::task::request_cell;

/// How long a run goes on taking items. One under way is served to its end.
const TURN_LIMIT: Duration = Duration::from_millis(10);

/// What one run serves: the items queued as it began, the first of them
/// always, the others while 10 ms have not passed.
pub struct Turn {
    left: usize,
    began: Option<Instant>,
}

impl Turn {
    /// The turn of a run that finds `queued` items. A turn of one reads no
    /// clock.
    pub fn of(queued: usize) -> Self {
        Self {
            left: queued,
            began: (queued > 1).then(Instant::now),
        }
    }

    /// Whether the item just served was the run's last.
    pub fn is_over(&mut self) -> bool {
        self.left = self.left.saturating_sub(1);
        self.left == 0
            || self
                .began
                .is_some_and(|began| began.elapsed() >= TURN_LIMIT)
    }
}

/// A queue without a limit of its own, served by the runs of its
/// [`QueueCell`].
pub trait QueueBody: Send + Sync + 'static {
    /// How many items are queued.
    fn queued(&self) -> usize;

    /// Serve the oldest item, if there is one. The band to serve the next on,
    /// `None` when none is queued behind it.
    fn serve_oldest(&self) -> Option<CallbackPriority>;

    /// The run of the items left was refused, and no other will take them.
    fn refused(&self) {}
}

/// The body of a [`QueueCell`]: a run serves its [`Turn`] and requests the next
/// if items are left.
pub struct QueueTurns<Q> {
    cell: Weak<CallbackCell<Self>>,
    queue: Q,
}

/// The cell whose runs serve `Q`. Whoever queues an item requests it.
pub type QueueCell<Q> = CallbackCell<QueueTurns<Q>>;

impl<Q: QueueBody> QueueTurns<Q> {
    /// An idle cell serving `queue`.
    pub fn cell(queue: Q) -> Arc<QueueCell<Q>> {
        CallbackCell::new_cyclic(|cell| Self {
            cell: cell.clone(),
            queue,
        })
    }
}

impl<Q> Deref for QueueTurns<Q> {
    type Target = Q;

    fn deref(&self) -> &Q {
        &self.queue
    }
}

impl<Q: QueueBody> CallbackBody for QueueTurns<Q> {
    fn run(&self) {
        let queued = self.queue.queued();
        if queued == 0 {
            return;
        }
        let mut turn = Turn::of(queued);
        while let Some(priority) = self.queue.serve_oldest() {
            if turn.is_over() {
                if let Some(cell) = self.cell.upgrade()
                    && request_cell(priority, &cell).is_err()
                {
                    self.queue.refused();
                }
                return;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::task::{
        BackgroundTaskHandle, background_arm, requeue_background, spawn_background,
    };
    use parking_lot::Mutex;
    use std::sync::mpsc;

    const BAND: CallbackPriority = CallbackPriority::Medium;

    /// `waiting` items of `lasting` each, each of which queues another as it is
    /// served while `arriving`.
    #[derive(Default)]
    struct Count {
        waiting: usize,
        lasting: Duration,
        arriving: bool,
    }

    impl QueueBody for Mutex<Count> {
        fn queued(&self) -> usize {
            self.lock().waiting
        }

        fn serve_oldest(&self) -> Option<CallbackPriority> {
            let mut count = self.lock();
            count.waiting = count.waiting.checked_sub(1)?;
            // not-a-wait: how long the item takes
            std::thread::sleep(count.lasting);
            count.waiting += usize::from(count.arriving);
            (count.waiting > 0).then_some(BAND)
        }
    }

    /// Queues a callback that reads how many are waiting at each of its `N`
    /// turns on the band.
    fn waiting_at_its_turns<const N: usize>(
        cell: &Arc<QueueCell<Mutex<Count>>>,
    ) -> BackgroundTaskHandle<[usize; N]> {
        let cell = cell.clone();
        spawn_background(BAND, async move {
            let mut waiting = [0; N];
            for at_turn in &mut waiting {
                *at_turn = cell.body().queued();
                requeue_background().await;
            }
            waiting
        })
    }

    /// What a callback queued right behind the first run finds waiting then
    /// and behind each of the next runs.
    async fn left_by_the_first_runs<const N: usize>(
        cell: &Arc<QueueCell<Mutex<Count>>>,
        count: Count,
    ) -> [usize; N] {
        *cell.body().lock() = count;
        let (started_tx, started) = mpsc::channel();
        let (release, held) = mpsc::channel::<()>();
        drop(spawn_background(BAND, async move {
            started_tx.send(()).unwrap();
            let _ = held.recv();
        }));
        started.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        request_cell(BAND, cell).unwrap();
        let behind = waiting_at_its_turns(cell);
        drop(release);
        behind.await.unwrap()
    }

    /// Fails unless the first runs leave `expected`. A run ends early when the
    /// machine takes its thread away for 10 ms, so a miss that took that long is
    /// tried again.
    async fn first_runs_leave<const N: usize>(
        waiting: usize,
        arriving: bool,
        expected: [usize; N],
    ) -> Arc<QueueCell<Mutex<Count>>> {
        loop {
            let cell = QueueTurns::cell(Mutex::default());
            let count = Count {
                waiting,
                arriving,
                ..Count::default()
            };
            let began = Instant::now();
            let left = left_by_the_first_runs(&cell, count).await;
            if left == expected {
                return cell;
            }
            assert!(
                began.elapsed() >= TURN_LIMIT,
                "{waiting} queued, {left:?} left, not {expected:?}"
            );
            cell.body().lock().arriving = false;
        }
    }

    #[test]
    fn a_turn_is_what_was_queued_until_its_time_is_up() {
        let served = |left, began| {
            let mut turn = Turn { left, began };
            1 + (0..).take_while(|_| !turn.is_over()).count()
        };
        let long_ago = Instant::now().checked_sub(TURN_LIMIT);
        assert!(long_ago.is_some());
        for queued in [1, 2, 10_000] {
            assert_eq!(served(queued, None), queued);
            assert_eq!(served(queued, long_ago), 1, "{queued} queued");
        }
    }

    #[test]
    fn a_turn_of_one_reads_no_clock() {
        assert!(Turn::of(1).began.is_none());
        assert!(Turn::of(2).began.is_some());
    }

    #[epics_macros_rs::epics_test]
    async fn a_run_serves_all_that_was_queued() {
        background_arm();
        for queued in [0, 1, 2, 50, 51] {
            first_runs_leave(queued, false, [0]).await;
        }
    }

    /// Each item lasts longer than a run may, so each run serves one and the
    /// band's other callbacks come between two of them.
    #[epics_macros_rs::epics_test]
    async fn a_run_whose_time_is_up_leaves_the_rest_to_the_next() {
        background_arm();
        let cell = QueueTurns::cell(Mutex::default());
        let count = Count {
            waiting: 3,
            lasting: TURN_LIMIT,
            ..Count::default()
        };
        assert_eq!(left_by_the_first_runs(&cell, count).await, [2, 1, 0]);
    }

    /// A producer that keeps up with the runs holds up nobody: every callback
    /// of the band comes to its turn between two of them.
    #[epics_macros_rs::epics_test]
    async fn an_item_queued_during_a_run_waits_for_the_next() {
        background_arm();
        for queued in [1, 2, 50, 51] {
            let cell = first_runs_leave(queued, true, [queued; 4]).await;
            cell.body().lock().arriving = false;
            // Each run serves one item at the least.
            let [.., left] = waiting_at_its_turns::<53>(&cell).await.unwrap();
            assert_eq!(left, 0);
        }
    }
}
