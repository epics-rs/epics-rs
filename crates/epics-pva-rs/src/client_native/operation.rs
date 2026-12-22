//! Explicit-handle wrappers around the convenience PvaClient operations.
//!
//! Rust's async/await covers most of pvxs `client::Operation`'s job
//! implicitly (drop a future to cancel, `.await` to wait), but a
//! handle-style API is occasionally useful when:
//!
//! - You want to start an operation now and `.wait(timeout)` for it
//!   later from a different task.
//! - You want a `cancel()` that mirrors pvxs `Operation::cancel`: it
//!   reports whether the operation was still active and acts as a
//!   synchronization point, blocking until the spawned task has fully
//!   torn down before it returns (pvxs `client.h:127-130`).
//! - You want an `interrupt()`, callable from any task through
//!   [`PvaOperation::interrupter`], that wakes a `wait()` without
//!   cancelling the underlying operation, mirroring pvxs
//!   `Operation::interrupt`.
//!
//! The handle is constructed from any future that returns
//! `PvaResult<T>`.

use std::sync::{Arc, OnceLock};
use std::time::Duration;

use epics_base_rs::runtime::task::TaskHandle;
use tokio::sync::{Notify, oneshot, watch};

use crate::error::{PvaError, PvaResult};

/// Outcome of a single `wait` body, computed while the result receiver
/// is borrowed; the result state is updated afterwards so the borrow
/// never overlaps the `&mut self` write.
enum WaitOutcome<T> {
    /// The operation completed and produced a result.
    Completed(PvaResult<T>),
    /// The sender was dropped without sending (task aborted).
    Aborted,
    /// `interrupt()` woke the waiter; the operation keeps running.
    Interrupted,
}

/// Interrupts one operation's current or next [`PvaOperation::wait`], from
/// any task: the handle's `wait` borrows it mutably for the whole await.
#[derive(Clone)]
pub struct Interrupter(Arc<Notify>);

impl Interrupter {
    /// See [`PvaOperation::interrupt`].
    pub fn interrupt(&self) {
        self.0.notify_one();
    }
}

/// The op's final result, as `wait` has seen it.
enum ResultState<T> {
    /// The task may still send one.
    Pending(oneshot::Receiver<PvaResult<T>>),
    /// A `wait` returned it (single-consumer final-result policy).
    Consumed,
    /// The task ended without one; the receiver is spent and never polled
    /// again, as pvxs `ResultWaiter::wait` throws for an aborted outcome on
    /// every call (`client.cpp:288-299`).
    Aborted,
}

/// How an operation ended. Its first setter decides: the published result, a
/// [`PvaOperation::cancel`], or the task's end without either.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum End {
    Completed,
    Cancelled,
    Aborted,
}

/// Handle to an in-flight operation. Pairs with the operation type
/// returned by `PvaClient::start_*` async methods.
pub struct PvaOperation<T: Send + 'static> {
    /// Spawned task running the underlying op. The seam's handle type
    /// (`tokio::task::JoinHandle` hosted, the runtime-free mirror on RTEMS) —
    /// it is what [`crate::client_native::operation`]'s `spawn` hands back and
    /// the only three methods used here (`abort`, `is_finished`, `await`) are
    /// the ones the mirror reproduces.
    join: TaskHandle<()>,
    /// Where the op's final result stands for `wait`. A `wait` that times
    /// out or is interrupted leaves it `Pending`, so a later `wait` can
    /// still collect the result — matching pvxs `Operation::wait(timeout)`,
    /// which can be retried after a timeout.
    result: ResultState<T>,
    /// Holds at most one interrupt no `wait` has taken yet; `wait` selects
    /// on it and returns `PvaError::Interrupted` — a distinct variant
    /// from `PvaError::Timeout` so callers can tell an operator-driven
    /// wake-up from a real deadline.
    interrupt: Arc<Notify>,
    /// Unset while the operation is active.
    end: Arc<OnceLock<End>>,
    /// Receiver whose paired `watch::Sender` lives **inside** the spawned
    /// task. The sender is the operation's RAII termination guard: when
    /// the task's future stops running for any reason (normal completion,
    /// `abort()`, or panic-unwind) the sender drops and this receiver
    /// observes the channel as closed.
    ///
    /// Its **one** job is to be the synchronization point [`Self::cancel`]
    /// awaits, giving pvxs's "blocks until the in-progress callback has
    /// completed" guarantee. It is deliberately NOT the answer to "did this
    /// operation end": that is [`Self::end`], which is set strictly before
    /// this channel closes. `watch` is lost-wakeup-safe: a closure that
    /// races registration is reported by the next `changed()`/`has_changed()`
    /// rather than missed.
    terminated_rx: watch::Receiver<()>,
}

/// The spawned task's body: the operation future and the RAII termination
/// guard bound into **one value whose drop order the language fixes**.
///
/// This type exists because an `async move` block does not have *a* drop
/// order — it has two, and they are opposites:
///
/// - A generator that has been polled at least once drops its **saved
///   locals** in reverse declaration order. Writing `let _guard = guard;`
///   ahead of `fut.await` therefore drops the operation future *first* and
///   the guard *second* — the order the contract needs.
/// - A generator that has **never been polled** still holds its captures as
///   **upvars**, and upvars drop in *capture* order. The same source text
///   then drops the guard *first* and the operation future *second*.
///
/// The exec-model backend takes that second path routinely: `abort()` is
/// latched and the task scheduled, and the flag is observed at the top of
/// the task's *first* `run()` — so the generator is dropped un-started
/// (`future_exec.rs` `Task::run`'s abort arm, and `Entry::drop` for a ring
/// entry dropped un-run). The guard then closed the watch channel while the
/// operation future and everything it captured were still alive, waking
/// [`PvaOperation::cancel`] early and breaking its synchronization-point
/// contract. Hosted, the task is almost always polled before the abort
/// lands, which is why the same code passes on tokio.
///
/// Struct fields drop in declaration order, and that rule holds in **every**
/// state, polled or not. `fut` is declared first and `_guard` second, so
/// "the operation future has been dropped" and "the channel has closed" are
/// the same event by construction — one uniform rule instead of a
/// per-state one.
struct Terminating {
    /// Dropped **first**. Boxed so this struct is `Unpin` and [`Future::poll`]
    /// needs no unsafe pin projection.
    fut: std::pin::Pin<Box<dyn std::future::Future<Output = ()> + Send>>,
    /// Dropped **last**, closing the watch channel [`PvaOperation::cancel`]
    /// awaits as its synchronization point. Never read directly — its `Drop`
    /// is the entire point, so it must stay the final field.
    _guard: TerminationGuard,
}

struct TerminationGuard {
    end: Arc<OnceLock<End>>,
    _open: watch::Sender<()>,
}

impl Drop for TerminationGuard {
    fn drop(&mut self) {
        let _ = self.end.set(End::Aborted);
    }
}

/// The one and only way the spawned task publishes its result: a result that
/// lost to a [`PvaOperation::cancel`] is dropped, so none can follow a cancel
/// that reported the operation active.
struct ResultPublisher<T> {
    tx: oneshot::Sender<PvaResult<T>>,
    end: Arc<OnceLock<End>>,
}

impl<T> ResultPublisher<T> {
    fn publish(self, v: PvaResult<T>) {
        if self.end.set(End::Completed).is_ok() {
            let _ = self.tx.send(v);
        }
    }
}

impl std::future::Future for Terminating {
    type Output = ();

    fn poll(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<()> {
        // `Pin<Box<_>>` and `watch::Sender` are both `Unpin`, so `Self` is
        // `Unpin` and `get_mut` is safe: the boxed future owns its own
        // stable address, independent of where this struct lives.
        self.get_mut().fut.as_mut().poll(cx)
    }
}

impl<T: Send + 'static> PvaOperation<T> {
    /// Spawn `fut` and return a handle. Dropping the handle aborts the
    /// spawned task — pvxs RAII `~Operation` performs the same implied
    /// cancel (src/client.cpp:314-320). [`Self::cancel`] is the explicit,
    /// awaitable form that also reports whether the operation was still
    /// active and blocks until the task has terminated.
    pub fn spawn<F>(reactor: &epics_base_rs::runtime::task::Reactor, fut: F) -> Self
    where
        F: std::future::Future<Output = PvaResult<T>> + Send + 'static,
    {
        let (tx, rx) = oneshot::channel();
        // The sender is the task's RAII termination guard: it drops exactly
        // when the future stops running (completion, abort, or panic-unwind),
        // closing the channel. It is paired with the operation future inside
        // `Terminating` rather than bound by a `let` inside an async block,
        // because only a struct gives the two a drop order that holds whether
        // or not the task was ever polled — see `Terminating`'s docs.
        let (term_tx, terminated_rx) = watch::channel(());
        let end = Arc::new(OnceLock::new());
        let publisher = ResultPublisher {
            tx,
            end: end.clone(),
        };
        let join = reactor.spawn(Terminating {
            // The result publish stays *inside* the guarded future, so a
            // normal completion still publishes strictly before the channel
            // closes.
            fut: Box::pin(async move {
                let v = fut.await;
                publisher.publish(v);
            }),
            _guard: TerminationGuard {
                end: end.clone(),
                _open: term_tx,
            },
        });
        Self {
            join,
            result: ResultState::Pending(rx),
            interrupt: Arc::new(Notify::new()),
            end,
            terminated_rx,
        }
    }

    /// Block until the operation completes (matching pvxs
    /// `Operation::wait()`). Times out per-call: pass `None` to wait
    /// forever, or `Some(d)` for a deadline. Returns
    /// `PvaError::Timeout` when the deadline expires and the distinct
    /// `PvaError::Interrupted` when woken by [`Self::interrupt`]
    ///. Neither consumes the result — a later `wait` can
    /// still collect it.
    pub async fn wait(&mut self, timeout: Option<Duration>) -> PvaResult<T> {
        let rx = match &mut self.result {
            ResultState::Pending(rx) => rx,
            ResultState::Consumed => {
                return Err(PvaError::Protocol(
                    "Operation result already consumed".into(),
                ));
            }
            ResultState::Aborted => return Err(self.abort_error()),
        };
        match rx.try_recv() {
            Ok(r) => {
                self.result = ResultState::Consumed;
                return r;
            }
            Err(oneshot::error::TryRecvError::Closed) => {
                self.result = ResultState::Aborted;
                return Err(self.abort_error());
            }
            Err(oneshot::error::TryRecvError::Empty) => {}
        }
        if self.end.get() == Some(&End::Cancelled) {
            return Err(self.abort_error());
        }

        let interrupt = self.interrupt.clone();
        // Borrow the receiver by `&mut` so a timeout/interrupt leaves it
        // in place for a later `wait`. `oneshot::Receiver`
        // is `Unpin`, so `&mut rx` is itself a `Future`.
        let body = async {
            tokio::select! {
                biased;
                v = &mut *rx => match v {
                    Ok(r) => WaitOutcome::Completed(r),
                    Err(_) => WaitOutcome::Aborted,
                },
                _ = interrupt.notified() => WaitOutcome::Interrupted,
            }
        };
        let outcome = match timeout {
            // On timeout the body (and its `&mut` borrow of the receiver)
            // is dropped, leaving the receiver intact in `self`.
            Some(d) => match epics_base_rs::runtime::task::timeout(d, body).await {
                Ok(o) => o,
                Err(_) => return Err(PvaError::Timeout),
            },
            None => body.await,
        };
        match outcome {
            WaitOutcome::Completed(r) => {
                self.result = ResultState::Consumed;
                r
            }
            // Interrupt/timeout do not consume; a later `wait` retries.
            // interrupt is its own variant, not Timeout.
            WaitOutcome::Interrupted => Err(PvaError::Interrupted),
            WaitOutcome::Aborted => {
                self.result = ResultState::Aborted;
                Err(self.abort_error())
            }
        }
    }

    /// What `wait` reports for a task that ended without a result.
    fn abort_error(&self) -> PvaError {
        match self.end.get_or_init(|| End::Aborted) {
            End::Cancelled => PvaError::Protocol("Operation cancelled".into()),
            End::Completed | End::Aborted => PvaError::Protocol("Operation aborted".into()),
        }
    }

    /// Cancel the operation. Idempotent. Mirrors pvxs `Operation::cancel`
    /// (client.h:127-130, clientget.cpp:173-203):
    ///
    /// - Returns whether the operation was **still active** — `true` iff
    ///   it had neither already ended nor already been cancelled.
    /// - Acts as a **synchronization point**: it `.await`s until the
    ///   spawned task has fully torn down, so once it returns no callback
    ///   captured by the operation future can still be running. When it
    ///   returned `true`, a later [`Self::wait`] reports
    ///   `PvaError::Protocol("Operation cancelled")`; otherwise it reports
    ///   the end the operation had already come to.
    pub async fn cancel(&self) -> bool {
        let was_active = self.end.set(End::Cancelled).is_ok();
        self.join.abort();
        // Synchronization point: wait until the task's `watch::Sender` has
        // dropped (channel closed), so cancel() returning means the
        // operation future is provably no longer running. We never send a
        // value, so `changed()` resolves only with `Err` on close.
        let mut rx = self.terminated_rx.clone();
        while rx.changed().await.is_ok() {}
        was_active
    }

    /// Wake the pending [`Self::wait`], or the next one, without cancelling
    /// the operation — that wait returns `PvaError::Interrupted` and the
    /// underlying op keeps running. Latched as pvxs `Operation::interrupt`
    /// is (`client.cpp:302-311,334-338`), but taken by the one wait it
    /// wakes, so a later wait can still collect the result.
    pub fn interrupt(&self) {
        self.interrupter().interrupt();
    }

    /// An [`Interrupter`] for this operation, for a task other than the
    /// one waiting.
    pub fn interrupter(&self) -> Interrupter {
        Interrupter(self.interrupt.clone())
    }

    /// True once the operation has ended: it produced a result, was
    /// cancelled, or its task was torn down without a result. This is exactly
    /// when [`Self::cancel`] would report it not active.
    ///
    /// It is **not** "the spawned task's future has been dropped", a later
    /// instant that only `cancel()` waits for.
    pub fn is_done(&self) -> bool {
        self.end.get().is_some()
    }
}

impl<T: Send + 'static> Drop for PvaOperation<T> {
    fn drop(&mut self) {
        // Drop without cancel still aborts the task to avoid orphan
        // background work. pvxs's RAII `~Operation` does the same
        // (calls cancel internally).
        self.join.abort();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DONE_WAIT: Duration = Duration::from_secs(10);

    /// An operation whose task is played by hand: what publishes its result,
    /// and what its end drops.
    fn in_hand<T: Send>() -> (PvaOperation<T>, ResultPublisher<T>, TerminationGuard) {
        let (tx, result_rx) = oneshot::channel();
        let (term_tx, terminated_rx) = watch::channel(());
        let end = Arc::new(OnceLock::new());
        let op = PvaOperation {
            join: crate::test_reactor().spawn(std::future::pending::<()>()),
            result: ResultState::Pending(result_rx),
            interrupt: Arc::new(Notify::new()),
            end: end.clone(),
            terminated_rx,
        };
        let publisher = ResultPublisher {
            tx,
            end: end.clone(),
        };
        (
            op,
            publisher,
            TerminationGuard {
                end,
                _open: term_tx,
            },
        )
    }

    #[epics_macros_rs::epics_test]
    async fn wait_returns_value() {
        let mut op = PvaOperation::spawn(&crate::test_reactor(), async { Ok::<i32, _>(42) });
        let v = op.wait(Some(DONE_WAIT)).await.unwrap();
        assert_eq!(v, 42);
        assert!(op.is_done());
    }

    #[epics_macros_rs::epics_test]
    async fn wait_times_out() {
        let mut op = PvaOperation::<()>::spawn(&crate::test_reactor(), async {
            epics_base_rs::runtime::task::sleep(Duration::from_secs(60)).await;
            Ok(())
        });
        let r = op.wait(Some(Duration::from_millis(50))).await;
        assert!(matches!(r, Err(PvaError::Timeout)));
    }

    #[epics_macros_rs::epics_test]
    async fn interrupt_wakes_waiter_op_continues() {
        let (release, gate) = oneshot::channel::<()>();
        let mut op = PvaOperation::<i32>::spawn(&crate::test_reactor(), async move {
            let _ = gate.await;
            Ok(7)
        });
        let interrupter = op.interrupter();
        let (r, ()) =
            futures_util::future::join(
                op.wait(Some(DONE_WAIT)),
                async move { interrupter.interrupt() },
            )
            .await;
        // interrupt is its own variant, not Timeout.
        assert!(matches!(r, Err(PvaError::Interrupted)));
        assert!(
            !matches!(r, Err(PvaError::Timeout)),
            "interrupt must not be reported as a deadline timeout"
        );
        // interrupt does NOT consume the result. The op
        // completes and a second wait still collects its value.
        release.send(()).unwrap();
        let v = op.wait(Some(DONE_WAIT)).await.unwrap();
        assert_eq!(v, 7);
        assert!(op.is_done());
    }

    /// An interrupt with no wait pending is kept for the next wait, and only
    /// for that one.
    #[epics_macros_rs::epics_test]
    async fn an_interrupt_before_wait_interrupts_the_next_wait() {
        let (release, gate) = oneshot::channel::<()>();
        let mut op = PvaOperation::<i32>::spawn(&crate::test_reactor(), async move {
            let _ = gate.await;
            Ok(3)
        });
        op.interrupt();
        op.interrupt();
        assert!(matches!(
            op.wait(Some(DONE_WAIT)).await,
            Err(PvaError::Interrupted)
        ));
        release.send(()).unwrap();
        assert_eq!(op.wait(Some(DONE_WAIT)).await.unwrap(), 3);
    }

    /// a real deadline expiry and an explicit interrupt must
    /// surface as distinct variants so timeout-specific caller logic
    /// does not match an interrupt.
    #[epics_macros_rs::epics_test]
    async fn timeout_and_interrupt_are_distinct_variants() {
        // Real deadline: op never completes within the window.
        let mut slow = PvaOperation::<()>::spawn(&crate::test_reactor(), async {
            epics_base_rs::runtime::task::sleep(Duration::from_secs(60)).await;
            Ok(())
        });
        let deadline = slow.wait(Some(Duration::from_millis(30))).await;
        assert!(matches!(deadline, Err(PvaError::Timeout)));
        assert!(!matches!(deadline, Err(PvaError::Interrupted)));

        // Interrupt path: woken before completion.
        let (_release, gate) = oneshot::channel::<()>();
        let mut op = PvaOperation::<i32>::spawn(&crate::test_reactor(), async move {
            let _ = gate.await;
            Ok(1)
        });
        let interrupter = op.interrupter();
        let (interrupted, ()) =
            futures_util::future::join(
                op.wait(Some(DONE_WAIT)),
                async move { interrupter.interrupt() },
            )
            .await;
        assert!(matches!(interrupted, Err(PvaError::Interrupted)));
        assert!(!matches!(interrupted, Err(PvaError::Timeout)));
    }

    #[epics_macros_rs::epics_test]
    async fn cancel_aborts_op() {
        let mut op = PvaOperation::<i32>::spawn(&crate::test_reactor(), async {
            epics_base_rs::runtime::task::sleep(Duration::from_secs(60)).await;
            Ok(0)
        });
        // Cancelling an in-flight op reports it was active and, as a
        // synchronization point, returns only after the task has stopped.
        let was_active = op.cancel().await;
        assert!(
            was_active,
            "cancel of a running op must report it was active"
        );
        assert!(
            op.is_done(),
            "cancel() must not return until the spawned task has terminated"
        );
        let r = op.wait(Some(Duration::from_secs(1))).await;
        assert!(matches!(r, Err(PvaError::Protocol(_))));
    }

    /// pvxs `Operation::cancel()` returns `false` once the operation has
    /// already completed (clientget.cpp:173-184 reports the prior active
    /// state). A second cancel is also `false` (idempotent).
    #[epics_macros_rs::epics_test]
    async fn cancel_after_completion_reports_not_active() {
        let mut op = PvaOperation::spawn(&crate::test_reactor(), async { Ok::<i32, _>(11) });
        assert_eq!(op.wait(Some(DONE_WAIT)).await.unwrap(), 11);
        // Already completed → not active.
        assert!(
            !op.cancel().await,
            "cancel after a completed op must report not-active"
        );
        // Idempotent: a second cancel is also not-active.
        assert!(!op.cancel().await, "repeated cancel must be idempotent");
    }

    /// A published result is terminal **immediately**, without waiting for
    /// the termination guard to close — asserted deterministically in the
    /// exact window that used to be decided the other way.
    ///
    /// The result is published strictly before the guard drops (the ordering
    /// `Terminating` preserves on purpose), so between those two instants an
    /// operation is finished from every caller-visible angle while its
    /// channel is still open. Deciding activeness from the guard there
    /// reported "still active" for a completed operation, which is what made
    /// `cancel_after_completion_reports_not_active` fail intermittently on
    /// the exec backend. The state is built by hand so the window is held
    /// open for as long as the assertions need, rather than raced for.
    #[epics_macros_rs::epics_test]
    async fn a_published_result_is_terminal_while_the_guard_is_still_open() {
        let (op, publisher, guard) = in_hand::<i32>();

        // Nothing has happened yet: neither terminal event.
        assert!(!op.is_done(), "an un-finished operation is not terminal");

        // The operation produces its result. `guard` is still held here —
        // this IS the window between publish and task teardown.
        publisher.publish(Ok(11));
        assert!(
            op.terminated_rx.has_changed().is_ok(),
            "the termination guard must still be open — that is the window under test"
        );
        assert!(
            op.is_done(),
            "a published result is terminal even though the guard is still open"
        );

        // `cancel()` decides activeness before it parks on the guard, so poll
        // it once while the guard is still held: the answer it computed in
        // the window is the one it must return.
        let mut cancel = Box::pin(op.cancel());
        let waker = futures_util::task::noop_waker();
        let mut cx = std::task::Context::from_waker(&waker);
        assert!(
            cancel.as_mut().poll(&mut cx).is_pending(),
            "cancel() parks on the still-open termination guard"
        );
        // Release the guard so the synchronization point can complete.
        drop(guard);
        assert!(
            !cancel.await,
            "cancel of an operation that already published its result must \
             report not-active, even though the guard was open when it was called"
        );
    }

    /// A result produced after a cancel that found the operation active is
    /// not handed out: `cancel()` and `wait()` agree on how it ended.
    #[epics_macros_rs::epics_test]
    async fn a_result_after_an_active_cancel_is_not_returned() {
        let (mut op, publisher, guard) = in_hand::<i32>();
        let was_active = {
            let mut cancel = Box::pin(op.cancel());
            assert!(
                futures_util::poll!(cancel.as_mut()).is_pending(),
                "cancel() waits for the operation's task to end"
            );
            publisher.publish(Ok(42));
            drop(guard);
            cancel.await
        };
        assert!(was_active, "the operation had not ended when cancelled");
        let r = op.wait(Some(DONE_WAIT)).await;
        assert!(
            matches!(r, Err(PvaError::Protocol(ref m)) if m.contains("cancelled")),
            "{r:?}"
        );
    }

    /// cancel() is a synchronization point: a resource held by the
    /// operation future must be observably released by the time cancel()
    /// returns (pvxs "blocks until any in-progress callback has finished").
    #[epics_macros_rs::epics_test]
    async fn cancel_is_a_sync_point_resource_released() {
        use std::sync::Arc as StdArc;
        let held = StdArc::new(());
        let inner = held.clone();
        let op = PvaOperation::<()>::spawn(&crate::test_reactor(), async move {
            // Keep the Arc alive until the task is dropped/aborted.
            let _inner = inner;
            epics_base_rs::runtime::task::sleep(Duration::from_secs(60)).await;
            Ok(())
        });
        assert_eq!(StdArc::strong_count(&held), 2, "task holds the resource");
        let was_active = op.cancel().await;
        assert!(was_active);
        // After cancel() returns, the task future (and its captured Arc)
        // is gone — strong count is back to 1.
        assert_eq!(
            StdArc::strong_count(&held),
            1,
            "cancel() must block until the operation future has been dropped"
        );
    }

    /// The drop-order invariant `cancel()` rests on, asserted directly and
    /// backend-independently: **the operation future must be dropped while the
    /// termination channel is still open**, so the channel closing is proof
    /// the future is already gone.
    ///
    /// Both generator states are covered, because they used to disagree. A
    /// bare `async move { let _guard = guard; fut.await }` gets this right
    /// only once it has been polled — un-started, its upvars drop in capture
    /// order and the guard goes first. That un-started case is the one the
    /// exec-model backend hits when `abort()` is observed before the first
    /// poll, and it is what made
    /// `cancel_is_a_sync_point_resource_released` fail intermittently.
    #[test]
    fn guard_closes_only_after_the_operation_future_is_dropped() {
        use std::sync::atomic::{AtomicBool, Ordering};

        /// Reports, from inside the operation future's own drop, whether the
        /// termination channel was still open at that instant.
        struct Witness(watch::Receiver<()>, Arc<AtomicBool>);
        impl Drop for Witness {
            fn drop(&mut self) {
                self.1.store(self.0.has_changed().is_ok(), Ordering::SeqCst);
            }
        }

        // Build exactly what `spawn` builds, and drop it in a given state.
        fn probe(poll_first: bool) -> (bool, bool) {
            let (term_tx, terminated_rx) = watch::channel(());
            let open_at_future_drop = Arc::new(AtomicBool::new(false));
            let witness = Witness(terminated_rx.clone(), open_at_future_drop.clone());
            let mut body = Terminating {
                fut: Box::pin(async move {
                    let _witness = witness;
                    std::future::pending::<()>().await
                }),
                _guard: TerminationGuard {
                    end: Arc::new(OnceLock::new()),
                    _open: term_tx,
                },
            };
            if poll_first {
                let waker = futures_util::task::noop_waker();
                let mut cx = std::task::Context::from_waker(&waker);
                let polled = std::pin::Pin::new(&mut body).poll(&mut cx);
                assert!(polled.is_pending(), "the probe future never completes");
            }
            drop(body);
            (
                open_at_future_drop.load(Ordering::SeqCst),
                terminated_rx.has_changed().is_err(),
            )
        }

        // Un-started — the state the exec backend drops an aborted-before-
        // first-poll task in.
        let (open_at_drop, closed_after) = probe(false);
        assert!(
            open_at_drop,
            "un-started: the operation future must be dropped while the \
             termination channel is still open"
        );
        assert!(
            closed_after,
            "un-started: the guard must close the channel once the future is gone"
        );

        // Polled once — the state the hosted backend almost always drops in.
        let (open_at_drop, closed_after) = probe(true);
        assert!(
            open_at_drop,
            "polled: the operation future must be dropped while the \
             termination channel is still open"
        );
        assert!(
            closed_after,
            "polled: the guard must close the channel once the future is gone"
        );
    }

    /// Dropping an in-flight handle aborts the spawned task (pvxs RAII
    /// `~Operation`). The captured resource is released after the task is
    /// scheduled off — assert the abort actually happens.
    #[epics_macros_rs::epics_test]
    async fn drop_aborts_in_flight_op() {
        let (held, released) = oneshot::channel::<()>();
        let op = PvaOperation::<()>::spawn(&crate::test_reactor(), async move {
            let _held = held;
            epics_base_rs::runtime::task::sleep(Duration::from_secs(60)).await;
            Ok(())
        });
        drop(op);
        assert!(
            epics_base_rs::runtime::task::timeout(DONE_WAIT, released)
                .await
                .is_ok(),
            "dropping the handle must abort the task and release its resources"
        );
    }

    /// Regression: a `wait` that times out while the op is
    /// still in-progress must leave the result recoverable by a later
    /// `wait` (pvxs `Operation::wait` is retriable after a timeout).
    #[epics_macros_rs::epics_test]
    async fn timeout_then_wait_again_recovers_result() {
        let (release, gate) = oneshot::channel::<()>();
        let mut op = PvaOperation::<i32>::spawn(&crate::test_reactor(), async move {
            let _ = gate.await;
            Ok(99)
        });
        // First wait deadline expires before the op completes.
        let r1 = op.wait(Some(Duration::from_millis(30))).await;
        assert!(matches!(r1, Err(PvaError::Timeout)), "first wait times out");
        release.send(()).unwrap();
        // Second wait (no deadline) collects the eventual result.
        let v = op.wait(None).await.unwrap();
        assert_eq!(v, 99, "result survives the earlier timeout");
    }

    /// Repeated short timeouts (polling pattern) must not consume the
    /// result; only actual completion does.
    #[epics_macros_rs::epics_test]
    async fn repeated_timeouts_do_not_consume() {
        let (release, gate) = oneshot::channel::<()>();
        let mut op = PvaOperation::<i32>::spawn(&crate::test_reactor(), async move {
            let _ = gate.await;
            Ok(5)
        });
        for _ in 0..3 {
            assert!(matches!(
                op.wait(Some(Duration::from_millis(20))).await,
                Err(PvaError::Timeout)
            ));
        }
        release.send(()).unwrap();
        let v = op.wait(Some(DONE_WAIT)).await.unwrap();
        assert_eq!(v, 5);
    }

    /// `cancel()` used as idempotent cleanup after an operation has already
    /// completed (but before its result is consumed) must report not-active
    /// and must NOT poison the buffered `Ok` result for a later `wait()`.
    #[epics_macros_rs::epics_test]
    async fn cancel_after_complete_preserves_ok_result() {
        let mut op = PvaOperation::spawn(&crate::test_reactor(), async { Ok::<i32, _>(42) });
        // Let the task fully terminate without consuming the result: once
        // it is finished the result has been sent and is buffered.
        while !op.is_done() {
            epics_base_rs::runtime::task::sleep(Duration::from_millis(2)).await;
        }
        // Completed → cancel reports not-active and is a no-op for the result.
        assert!(
            !op.cancel().await,
            "cancel of a completed op must report not-active"
        );
        assert_eq!(
            op.wait(Some(Duration::from_secs(1))).await.unwrap(),
            42,
            "cancel after completion must not replace the buffered Ok result"
        );
    }

    /// The same precedence holds for an operation that completed with an
    /// `Err`: the real error survives a post-completion `cancel()`.
    #[epics_macros_rs::epics_test]
    async fn cancel_after_complete_preserves_err_result() {
        let mut op = PvaOperation::<i32>::spawn(&crate::test_reactor(), async {
            Err(PvaError::Protocol("boom".into()))
        });
        while !op.is_done() {
            epics_base_rs::runtime::task::sleep(Duration::from_millis(2)).await;
        }
        assert!(!op.cancel().await);
        let r = op.wait(Some(Duration::from_secs(1))).await;
        assert!(
            matches!(r, Err(PvaError::Protocol(ref m)) if m.contains("boom")),
            "cancel after completion must surface the real error, not `Operation cancelled`, got {r:?}"
        );
    }

    /// A task that ends without a result, with no `cancel()`, is reported
    /// as aborted by every `wait`, before or after its end.
    #[epics_macros_rs::epics_test]
    async fn every_wait_after_a_resultless_end_reports_the_abort() {
        let mut op = PvaOperation::<i32>::spawn(
            &crate::test_reactor(),
            std::future::pending::<PvaResult<i32>>(),
        );
        op.join.abort();
        while !op.is_done() {
            epics_base_rs::runtime::task::sleep(Duration::from_millis(2)).await;
        }
        for _ in 0..2 {
            let r = op.wait(Some(DONE_WAIT)).await;
            assert!(
                matches!(r, Err(PvaError::Protocol(ref m)) if m.contains("aborted")),
                "{r:?}"
            );
        }

        let (mut op, publisher, _guard) = in_hand::<i32>();
        let (pending, ()) =
            futures_util::future::join(op.wait(Some(DONE_WAIT)), async move { drop(publisher) })
                .await;
        assert!(matches!(pending, Err(PvaError::Protocol(ref m)) if m.contains("aborted")));
        let retry = op.wait(Some(DONE_WAIT)).await;
        assert!(matches!(retry, Err(PvaError::Protocol(ref m)) if m.contains("aborted")));
    }

    /// After one successful result read the single-consumer policy
    /// holds: a second `wait` reports the result already consumed.
    #[epics_macros_rs::epics_test]
    async fn second_wait_after_success_is_already_consumed() {
        let mut op = PvaOperation::spawn(&crate::test_reactor(), async { Ok::<i32, _>(1) });
        assert_eq!(op.wait(Some(DONE_WAIT)).await.unwrap(), 1);
        let r2 = op.wait(Some(Duration::from_secs(1))).await;
        assert!(
            matches!(r2, Err(PvaError::Protocol(ref m)) if m.contains("already consumed")),
            "second wait after success must report already-consumed, got {r2:?}"
        );
    }
}
