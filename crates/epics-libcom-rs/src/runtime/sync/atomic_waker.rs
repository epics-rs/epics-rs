//! [`AtomicWaker`], the waker of the one task that waits for something.

use std::ptr::null_mut;
use std::sync::atomic::{AtomicPtr, Ordering};
use std::task::Waker;

/// The waker of one waiting task, to be called from any thread. The task
/// registers first and then looks at what it waits for; who changes that wakes
/// after the change.
///
/// All that is done to it is one swap at a time, so a thread preempted
/// anywhere leaves nothing half done. `futures_util`'s cell has a state for
/// that, in which `register` wakes the task at once: one of a higher priority
/// on the same CPU then polls for ever, and the preempted thread never goes on.
#[derive(Debug, Default)]
pub struct AtomicWaker {
    waker: Place,
    /// The box [`Self::take`] emptied, for the next [`Self::register`].
    spare: Place,
}

/// Owns the box it points to, unless null.
#[derive(Debug, Default)]
struct Place(AtomicPtr<Option<Waker>>);

impl AtomicWaker {
    pub const fn new() -> Self {
        Self {
            waker: Place::new(),
            spare: Place::new(),
        }
    }

    /// Has the next [`Self::wake`] call `waker`. One that came before is not
    /// kept: what it told of is seen by who looks after this.
    pub fn register(&self, waker: &Waker) {
        let kept = self.waker.swap(None).or_else(|| self.spare.swap(None));
        let mut held = kept.unwrap_or_default();
        match &mut *held {
            Some(held) => held.clone_from(waker),
            None => *held = Some(waker.clone()),
        }
        drop(self.waker.swap(Some(held)));
    }

    /// Calls the waker registered last, if none did since.
    pub fn wake(&self) {
        if let Some(waker) = self.take() {
            waker.wake();
        }
    }

    /// Takes the waker out, so that no wake calls it.
    pub fn take(&self) -> Option<Waker> {
        let mut held = self.waker.swap(None)?;
        let waker = held.take();
        drop(self.spare.swap(Some(held)));
        waker
    }
}

impl Place {
    const fn new() -> Self {
        Self(AtomicPtr::new(null_mut()))
    }

    /// Release and acquire: who takes a box out sees what was done before it
    /// was put in, and `register` what was done before every earlier `take`.
    fn swap(&self, held: Option<Box<Option<Waker>>>) -> Option<Box<Option<Waker>>> {
        let held = held.map_or(null_mut(), Box::into_raw);
        let was = self.0.swap(held, Ordering::AcqRel);
        // SAFETY: only this function writes the pointer, always with null or a
        // box given up to it, and the swap hands each one out once. It may have
        // come from another thread: a `Waker` is `Send`.
        (!was.is_null()).then(|| unsafe { Box::from_raw(was) })
    }
}

impl Drop for Place {
    fn drop(&mut self) {
        drop(self.swap(None));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::future::poll_fn;
    use std::pin::pin;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    use std::task::{Context, Poll, Wake};
    use std::thread::{self, Thread, ThreadId};

    #[derive(Default)]
    struct Woken(AtomicUsize);

    impl Wake for Woken {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, Relaxed);
        }
    }

    fn woken() -> (Arc<Woken>, Waker) {
        let woken = Arc::new(Woken::default());
        (woken.clone(), woken.into())
    }

    #[test]
    fn a_wake_calls_the_waker_registered_last_once() {
        let cell = AtomicWaker::new();
        cell.wake();
        let ((first, first_waker), (last, last_waker)) = (woken(), woken());
        for wakes in 1..4 {
            cell.register(&first_waker);
            cell.register(&last_waker);
            cell.wake();
            cell.wake();
            assert_eq!([first.0.load(Relaxed), last.0.load(Relaxed)], [0, wakes]);
        }
    }

    #[test]
    fn a_waker_taken_out_is_not_called() {
        let cell = AtomicWaker::new();
        let (woken, waker) = woken();
        cell.register(&waker);
        let taken = cell.take().unwrap();
        assert!(cell.take().is_none());
        cell.wake();
        assert_eq!(woken.0.load(Relaxed), 0);
        taken.wake();
        assert_eq!(woken.0.load(Relaxed), 1);
    }

    /// What it keeps for the next time holds no task.
    #[test]
    fn it_holds_the_task_only_while_that_waits() {
        let cell = AtomicWaker::new();
        let (woken, waker) = woken();
        let held = || Arc::strong_count(&woken) - 2;
        cell.register(&waker);
        cell.register(&waker);
        assert_eq!(held(), 1);
        cell.wake();
        assert_eq!(held(), 0);
        cell.register(&waker);
        drop(cell.take());
        assert_eq!(held(), 0);
        cell.register(&waker);
        drop(cell);
        assert_eq!(held(), 0);
    }

    struct WokenBy(ThreadId);

    impl Wake for WokenBy {
        fn wake(self: Arc<Self>) {
            assert_ne!(self.0, thread::current().id(), "woken by its own register");
        }
    }

    #[test]
    fn a_register_wakes_nobody() {
        let cell = AtomicWaker::new();
        thread::scope(|scope| {
            let wakes = scope.spawn(|| (0..ROUNDS).for_each(|_| cell.wake()));
            let waker = Arc::new(WokenBy(thread::current().id())).into();
            while !wakes.is_finished() {
                cell.register(&waker);
            }
        });
    }

    const ROUNDS: usize = if cfg!(miri) { 50 } else { 200_000 };

    struct Unpark(Thread);

    impl Wake for Unpark {
        fn wake(self: Arc<Self>) {
            self.0.unpark();
        }
    }

    /// `told` and `seen` are relaxed: the cell alone orders them.
    #[test]
    fn no_wake_is_lost() {
        let cells = [const { AtomicWaker::new() }; 2];
        let told = [const { AtomicUsize::new(0) }; 2];
        let wait = |me: usize, count: usize| {
            let mut seen = pin!(poll_fn(|cx| {
                cells[me].register(cx.waker());
                match told[me].load(Relaxed) {
                    now if now == count => Poll::Ready(()),
                    _ => Poll::Pending,
                }
            }));
            let waker = Arc::new(Unpark(thread::current())).into();
            while seen
                .as_mut()
                .poll(&mut Context::from_waker(&waker))
                .is_pending()
            {
                thread::park();
            }
        };
        let tell = |other: usize, count: usize| {
            told[other].store(count, Relaxed);
            cells[other].wake();
        };
        thread::scope(|scope| {
            scope.spawn(|| {
                for count in 1..=ROUNDS / 10 {
                    wait(1, count);
                    tell(0, count);
                }
            });
            for count in 1..=ROUNDS / 10 {
                tell(1, count);
                wait(0, count);
            }
        });
    }
}
