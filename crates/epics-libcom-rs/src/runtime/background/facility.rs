//! What keeps a facility thread alive, and what is said when one dies.
//!
//! Three single-purpose worker threads carry every deferred and timed
//! operation this runtime offers: the delayed-callback timer
//! ([`super::delayed_timer`]) behind `sleep`, `interval`, scan periods and
//! `callbackRequestDelayed`; the scanOnce worker ([`super::scan_once`]) behind
//! FLNK and `scanOnce`; and the callback bands
//! ([`super::callback_executor`]). Each owns a queue and runs callbacks its
//! callers supplied. Two defects follow from that shape, and they were the
//! same defect in all three files:
//!
//! * `.lock().unwrap()` propagates a poisoned mutex. Poison means "a thread
//!   panicked while holding this", not "the data is broken" — these queues are
//!   plain collections whose invariants survive a panic — so propagating turns
//!   one caller's panic into the loss of the whole facility. The three
//!   facilities no longer have a poisonable lock at all: their queues are a
//!   [`PriorityInheritanceMutex`](crate::runtime::sync::PriorityInheritanceMutex)
//!   and an [`Event`](crate::runtime::sync::Event) apiece, taken for C's
//!   priority-inheritance parity, and neither poisons.
//!   `no_facility_propagates_a_poisoned_lock` is what keeps a
//!   `std::sync::Mutex` from coming back into one of them; [`recover`] stays
//!   for the `std` locks elsewhere in the IOC that do poison.
//! * A caller-supplied callback runs **on the facility thread**. An unwinding
//!   callback therefore unwinds the loop and the thread ends. Nothing
//!   announces it: submitters keep enqueueing, the IOC keeps answering CA and
//!   PVA, and every timed operation has simply stopped. An operator sees a
//!   healthy IOC whose records no longer process.
//!
//! C reaches neither state: there is no unwinding, and `callbackTask`
//! (`callback.c:210-235`) cannot be ended by the callback it invoked.
//!
//! On a target built with `panic = "abort"` the two `catch_unwind`s here never
//! catch and the process aborts instead. That is a different outcome but not a
//! silent one, which is the property being defended.

use std::any::Any;
use std::cell::Cell;
use std::future::Future;
use std::panic::{AssertUnwindSafe, UnwindSafe, catch_unwind};
use std::task::Poll;

use crate::runtime::log::{ErrlogSevEnum, errlog_sev_vprintf};

thread_local! {
    /// Whether this thread is inside a [`contain`]. Written only by
    /// [`contain`]. `const` and without a destructor, so it is a plain
    /// thread-local static, readable from a panic hook.
    static INSIDE_CONTAIN: Cell<bool> = const { Cell::new(false) };
}

/// Will the panic now being raised on this thread stop at a boundary on this
/// thread? Asked once per panic before its unwind: by the panic hook, or by
/// [`resume`] for a panic raised again, which runs no hook.
///
/// Every panic inside a boundary is contained, a second one included. A panic
/// raised while an earlier one unwinds aborts the process, which `std`
/// announces; one raised after a bare `catch_unwind` nested in the boundary
/// caught the earlier one is caught by the boundary. On stable the hook
/// cannot tell those two apart, so no panic reserves the boundary for itself.
///
/// Under `panic = "abort"` no boundary catches, so the answer is no.
pub(crate) fn panic_is_contained() -> bool {
    cfg!(panic = "unwind") && (INSIDE_CONTAIN.get() || task_catches())
}

/// Outside every [`contain`], a tokio task's poll or drop is the boundary:
/// tokio's harness catches its panic and hands it to the task's join handle,
/// and the worker thread runs the next task.
#[cfg(tokio_backend)]
fn task_catches() -> bool {
    tokio::task::try_id().is_some()
}

/// No tokio task polls on this backend: its executor's polls are [`contain`]s.
#[cfg(not(tokio_backend))]
fn task_catches() -> bool {
    false
}

/// [`catch_unwind`] that the panic hook knows about: a panic inside `f` is
/// announced as contained, not as the loss of its thread.
///
/// For a boundary whose thread goes on after the catch. A catch that ends
/// its thread anyway, as `run_facility_loop`'s does, uses `catch_unwind`.
pub fn contain<R>(f: impl FnOnce() -> R + UnwindSafe) -> std::thread::Result<R> {
    let outer = INSIDE_CONTAIN.replace(true);
    // No guard: `catch_unwind` returns from every unwind, or the process aborts.
    #[expect(clippy::disallowed_methods, reason = "contain is the boundary")]
    let caught = catch_unwind(f);
    INSIDE_CONTAIN.set(outer);
    caught
}

/// [`contain`] for a future, in place of `FutureExt::catch_unwind`: each poll
/// is a boundary, and a panic in one resolves to `Err` with its payload.
pub fn contain_future<F: Future + UnwindSafe>(
    fut: F,
) -> impl Future<Output = std::thread::Result<F::Output>> {
    Contained { fut }
}

/// [`contain_future`]'s future, which is `F` alone: an `async fn` keeps its
/// argument for its whole life beside the pinned copy it polls, twice `F`.
struct Contained<F> {
    fut: F,
}

impl<F: Future + UnwindSafe> Future for Contained<F> {
    type Output = std::thread::Result<F::Output>;

    fn poll(self: std::pin::Pin<&mut Self>, cx: &mut std::task::Context<'_>) -> Poll<Self::Output> {
        // SAFETY: `fut` is structurally pinned: `Contained` has no `Drop`, is
        // not `Unpin` unless `F` is, and nothing moves the field out.
        let fut = unsafe { self.map_unchecked_mut(|c| &mut c.fut) };
        match contain(AssertUnwindSafe(|| fut.poll(cx))) {
            Ok(polled) => polled.map(Ok),
            Err(payload) => Poll::Ready(Err(payload)),
        }
    }
}

/// `resume_unwind` that the panic hook's line goes with: a panic another
/// thread caught, raised again here, is announced as contained or as the loss
/// of this thread, as a raised one is.
#[track_caller]
pub fn resume(payload: Box<dyn Any + Send>) -> ! {
    let contained = panic_is_contained();
    crate::runtime::log::announce_resumed_panic(
        contained,
        std::panic::Location::caller(),
        &*payload,
    );
    #[expect(
        clippy::disallowed_methods,
        reason = "resume is the announced re-raise"
    )]
    std::panic::resume_unwind(payload)
}

thread_local! {
    /// Set for the whole life of a facility worker loop — see
    /// [`on_facility_thread`].
    ///
    /// Private to this module on purpose: [`run_facility_loop`] is the only
    /// thing that can set it, and every facility worker thread runs its loop
    /// through that function (`no_facility_propagates_a_poisoned_lock` pins
    /// that for all three), so "this thread is a facility worker" cannot be
    /// asserted by anything that is not one, and cannot be *missed* by
    /// anything that is.
    static ON_FACILITY_THREAD: Cell<bool> = const { Cell::new(false) };
}

/// Is the calling thread a background-facility worker — a callback band
/// ([`super::callback_executor`]), the delayed-callback timer
/// ([`super::delayed_timer`]) or the scanOnce worker ([`super::scan_once`])?
///
/// **The invariant this exists for.** Each facility has a bounded worker set
/// (one thread per band by default, C `callbackThreadsDefault`, and exactly one
/// for the timer and for scanOnce), and every unit of work it carries is
/// enqueued *for that worker*. A worker that parks waiting for async progress
/// is therefore waiting for something only it could have run: the deferred
/// callbacks, the FLNK tails, the monitor tails and — on RTEMS, where
/// [`crate::runtime::task::Reactor::spawn`] routes here — every other spawned future on
/// that band. Parking the delayed timer is worse still: it stops every `sleep`,
/// `interval` and scan period in the process, so a future waiting on a timeout
/// waits forever.
///
/// [`crate::runtime::task::block_on_sync`] is the single gate that consults
/// this, and refuses rather than deadlocking;
/// [`crate::runtime::task::on_plain_thread`] asks the same question first.
pub(crate) fn on_facility_thread() -> bool {
    ON_FACILITY_THREAD.with(Cell::get)
}

/// Marks the calling thread a facility worker until it is dropped.
struct FacilityThreadMark(bool);

impl FacilityThreadMark {
    fn set() -> Self {
        FacilityThreadMark(ON_FACILITY_THREAD.with(|f| f.replace(true)))
    }
}

impl Drop for FacilityThreadMark {
    fn drop(&mut self) {
        ON_FACILITY_THREAD.with(|f| f.set(self.0));
    }
}

/// Latch for the poison announcement below: set on the first recovery.
///
/// Announced once per process, not once per recovery — poisoning is sticky, so
/// every later lock in that facility would repeat it forever on a console that
/// on RTEMS is a serial line.
static POISON_ANNOUNCED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// True exactly once per process — for the first poisoned lock recovered.
fn poison_should_be_announced() -> bool {
    !POISON_ANNOUNCED.swap(true, std::sync::atomic::Ordering::Relaxed)
}

/// Take a lock whose data outlives a panic — the only lock accessor these
/// facilities use.
///
/// Every queue behind these mutexes is a `VecDeque`/`BinaryHeap` of pending
/// work plus a `bool`; none has an invariant that a panic elsewhere could have
/// broken. Recovering is therefore not a shortcut around poisoning, it is the
/// correct reading of it.
///
/// Recovering is not silent, or a degraded IOC would read exactly like a
/// healthy one. The panic that *caused* the poisoning is announced where it
/// happened ([`run_isolated`], `run_facility_loop`) for the two paths that
/// run on a facility thread; a panic under the lock on a *submitter's* thread
/// — inside `schedule`/`request`, on whatever thread called it — has no such
/// site, and this is what reports it.
pub fn recover<T>(facility: &str, result: std::sync::LockResult<T>) -> T {
    match result {
        Ok(guard) => guard,
        Err(poisoned) => {
            if poison_should_be_announced() {
                errlog_sev_vprintf(
                    ErrlogSevEnum::Minor,
                    format_args!(
                        "{facility}: recovered a lock poisoned by a panic elsewhere; \
                         the queued work is intact and the facility continues. Later \
                         recoveries are not repeated.\n"
                    ),
                );
            }
            poisoned.into_inner()
        }
    }
}

/// Run one caller-supplied callback on a facility thread so that a panic
/// inside it costs that callback and nothing else.
///
/// Returns `false` when the callback unwound.
pub fn run_isolated(facility: &str, cb: impl FnOnce()) -> bool {
    match contain(AssertUnwindSafe(cb)) {
        Ok(()) => true,
        Err(payload) => {
            errlog_sev_vprintf(
                ErrlogSevEnum::Major,
                format_args!(
                    "{facility}: a callback panicked ({}); the callback was abandoned, \
                     the facility continues\n",
                    panic_text(&*payload)
                ),
            );
            false
        }
    }
}

/// Run a facility's worker loop, announcing the facility's loss if the loop
/// itself unwinds.
///
/// `on_lost` runs first and marks the facility stopped, so submitters take the
/// same drop-late-requests path they take at shutdown instead of queueing onto
/// a ring no thread will ever drain. Then the loss is stated — at `Fatal`,
/// because from this point the facility is gone for the life of the process
/// while everything around it still looks well.
///
/// This is also where the thread marks itself a facility worker
/// ([`on_facility_thread`]): every worker loop already comes through here, so
/// no facility — present or future — can acquire a worker thread that has not
/// been marked. The mark covers the loop's dynamic extent and is restored on
/// the way out (including on an unwind), so a caller that runs a loop inline on
/// a borrowed thread does not leave that thread marked afterwards.
#[expect(
    clippy::disallowed_methods,
    reason = "the catch ends its thread: the hook announces a lost thread"
)]
pub(super) fn run_facility_loop(facility: &str, body: impl FnOnce(), on_lost: impl FnOnce()) {
    let _marked = FacilityThreadMark::set();
    if let Err(payload) = catch_unwind(AssertUnwindSafe(body)) {
        on_lost();
        errlog_sev_vprintf(
            ErrlogSevEnum::Fatal,
            format_args!(
                "{facility}: the worker thread has STOPPED ({}). Every operation this \
                 facility carries has stopped with it; the IOC keeps serving requests.\n",
                panic_text(&*payload)
            ),
        );
    }
}

/// The panic message, when the payload is one of the two shapes `panic!`
/// produces.
fn panic_text(payload: &(dyn Any + Send)) -> &str {
    if let Some(s) = payload.downcast_ref::<&'static str>() {
        s
    } else if let Some(s) = payload.downcast_ref::<String>() {
        s.as_str()
    } else {
        "non-string panic payload"
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use source_guard::{Comments, production};
    use std::sync::atomic::{AtomicBool, Ordering};

    #[test]
    fn a_poisoned_lock_still_yields_its_data() {
        let m = std::sync::Mutex::new(7u32);
        let _ = catch_unwind(AssertUnwindSafe(|| {
            let _g = m.lock().expect("first lock");
            panic!("poison it");
        }));
        assert!(m.lock().is_err(), "the mutex must actually be poisoned");
        assert_eq!(
            *recover("test-facility", m.lock()),
            7,
            "the data survived the panic"
        );
    }

    #[test]
    fn an_unwinding_callback_is_contained_and_reported() {
        assert!(!run_isolated("test-facility", || panic!(
            "callback blew up"
        )));
        assert!(run_isolated("test-facility", || {}));
    }

    /// What [`panic_is_contained`] told a panic hook for each panic `f` raised
    /// on this thread, in order.
    fn contained_at_the_hook(f: impl FnOnce()) -> Vec<bool> {
        use std::sync::{Arc, Mutex};
        let here = std::thread::current().id();
        let seen = Arc::new(Mutex::new(Vec::new()));
        let sink = Arc::clone(&seen);
        let previous = std::panic::take_hook();
        std::panic::set_hook(Box::new(move |_| {
            if std::thread::current().id() == here {
                let contained = panic_is_contained();
                sink.lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .push(contained);
            }
        }));
        f();
        std::panic::set_hook(previous);
        let seen = seen.lock().unwrap_or_else(|e| e.into_inner());
        seen.clone()
    }

    /// Boundary: outside, inside, nested inside, back inside the outer one
    /// after the inner caught, and outside again.
    #[test]
    #[serial_test::serial(errlog)]
    fn only_a_thread_inside_contain_is_contained() {
        let seen = contained_at_the_hook(|| {
            let _ = catch_unwind(|| panic!("outside"));
            let _ = contain(|| {
                let _ = contain(|| panic!("nested"));
                panic!("outer, after the nested one was caught");
            });
            let _ = catch_unwind(|| panic!("outside again"));
        });
        assert_eq!(seen, [false, true, true, false]);
    }

    /// Boundary: a panic in a `contain` entered by a destructor that a
    /// contained unwind runs is contained, and so is the next panic after
    /// that unwind was caught.
    #[test]
    #[serial_test::serial(errlog)]
    fn a_destructor_may_contain_its_own_panic_during_an_unwind() {
        struct CatchesInDrop;
        impl Drop for CatchesInDrop {
            fn drop(&mut self) {
                let _ = contain(|| panic!("in the destructor, caught there"));
            }
        }
        let seen = contained_at_the_hook(|| {
            let _ = contain(|| {
                let _unwound = CatchesInDrop;
                panic!("first");
            });
            let _ = contain(|| panic!("after"));
        });
        assert_eq!(seen, [true, true, true]);
    }

    /// Boundary: a bare `catch_unwind` nested in `contain` catches the first
    /// panic, and the next one, which `contain` catches, is contained too.
    #[test]
    #[serial_test::serial(errlog)]
    fn a_bare_catch_inside_contain_leaves_the_next_panic_contained() {
        let seen = contained_at_the_hook(|| {
            let _ = contain(|| {
                let _ = catch_unwind(|| panic!("caught by the bare catch"));
                panic!("caught by contain");
            });
        });
        assert_eq!(seen, [true, true]);
    }

    /// Boundary: the hook runs before the unwind, inside `contain` and inside
    /// the loop catch that ends its thread.
    #[test]
    #[serial_test::serial(errlog)]
    fn the_hook_sees_contain_and_not_a_lost_loop() {
        let isolated = contained_at_the_hook(|| {
            run_isolated("test-facility", || panic!("contained"));
        });
        assert_eq!(isolated, [true]);
        let lost = contained_at_the_hook(|| {
            run_facility_loop("test-facility", || panic!("loop blew up"), || {});
        });
        assert_eq!(lost, [false]);
    }

    /// Boundary: a panic in a poll resolves the future to `Err`, announced as
    /// contained; a future that does not panic resolves to its output.
    #[test]
    #[serial_test::serial(errlog)]
    fn contain_future_contains_a_panicking_poll() {
        fn poll_once<F: Future>(fut: F) -> Poll<F::Output> {
            let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
            std::pin::pin!(fut).poll(&mut cx)
        }
        let mut ok = Poll::Pending;
        let mut caught = Poll::Pending;
        let seen = contained_at_the_hook(|| {
            ok = poll_once(contain_future(async { 7 }));
            caught = poll_once(contain_future(async {
                std::future::ready(()).await;
                panic!("in a poll")
            }));
        });
        assert_eq!(seen, [true]);
        assert!(matches!(ok, Poll::Ready(Ok(7))));
        assert!(matches!(caught, Poll::Ready(Err(_))));
    }

    #[test]
    fn a_contained_future_is_the_size_of_its_future() {
        let fut = async {
            let held = [7u8; 1024];
            std::future::ready(()).await;
            held.len()
        };
        let size = std::mem::size_of_val(&fut);
        assert!(size >= 1024);
        assert_eq!(std::mem::size_of_val(&contain_future(fut)), size);
    }

    #[test]
    fn a_lost_loop_marks_the_facility_before_it_announces() {
        let marked = AtomicBool::new(false);
        run_facility_loop(
            "test-facility",
            || panic!("loop blew up"),
            || marked.store(true, Ordering::SeqCst),
        );
        assert!(
            marked.load(Ordering::SeqCst),
            "a lost facility must be marked stopped, or submitters queue into a \
             ring with no worker"
        );
    }

    #[test]
    fn a_loop_that_returns_normally_is_not_announced() {
        let marked = AtomicBool::new(false);
        run_facility_loop(
            "test-facility",
            || {},
            || marked.store(true, Ordering::SeqCst),
        );
        assert!(
            !marked.load(Ordering::SeqCst),
            "an orderly shutdown is not a loss"
        );
    }

    /// The treatment is uniform across the three facilities, or it is not a
    /// treatment. A `.lock().unwrap()` reintroduced in any of them is one
    /// caller's panic away from taking that facility down — and a
    /// `std::sync::Mutex` or `Condvar` is what would bring the `.unwrap()`
    /// back, as well as putting a non-PI lock between a requester and this
    /// facility's own lower-priority worker.
    #[test]
    fn no_facility_propagates_a_poisoned_lock() {
        let files = [
            (
                "delayed_timer.rs",
                include_str!("delayed_timer.rs"),
                "delayed-callback timer",
            ),
            (
                "scan_once.rs",
                include_str!("scan_once.rs"),
                "scanOnce worker",
            ),
            (
                "callback_executor.rs",
                include_str!("callback_executor.rs"),
                "callback band",
            ),
        ];

        // Split so this file's own needles do not match when it is read.
        let poison = concat!(".lock()", ".unwrap()");
        let wait_poison = concat!(".wait(", "st).unwrap()");
        let poisonable = [concat!("std::sync::", "Mutex"), concat!("Cond", "var")];

        let mut offences = Vec::new();
        for (label, src, facility) in files {
            let prod = production(src, Comments::Strip);
            for (n, line) in prod.lines().enumerate() {
                if line.contains(poison)
                    || line.contains(wait_poison)
                    || poisonable.iter().any(|n| line.contains(n))
                {
                    offences.push(format!("{label}:{}", n + 1));
                }
            }
            assert!(
                prod.contains("run_facility_loop("),
                "{label} does not guard its worker loop: its loss would be silent, \
                 and its thread would not be marked a facility worker — so \
                 `block_on_sync` would hand it a blocking bridge that parks the \
                 facility"
            );
            assert!(
                prod.contains("run_isolated("),
                "{label} runs a caller's callback unprotected on its own thread"
            );
            assert!(
                prod.contains(facility),
                "{label} must name itself ({facility:?}) in what it reports"
            );
        }

        assert!(
            offences.is_empty(),
            "these lock sites propagate poisoning instead of recovering: {offences:?}"
        );
    }

    /// A recovered poisoning is stated once and then not again — a degraded
    /// facility must not read as a healthy one, and must not fill a serial
    /// console either.
    #[test]
    #[serial_test::serial]
    fn the_first_poison_recovery_is_the_one_announced() {
        POISON_ANNOUNCED.store(false, Ordering::SeqCst);
        assert!(poison_should_be_announced(), "the first is announced");
        assert!(!poison_should_be_announced(), "the second is not");
        assert!(!poison_should_be_announced(), "nor any later one");
    }

    #[test]
    fn the_panic_message_survives_into_the_report() {
        let payload = catch_unwind(|| panic!("a formatted {}", "message")).expect_err("panics");
        assert_eq!(panic_text(&*payload), "a formatted message");
        let payload = catch_unwind(|| panic!("a literal")).expect_err("panics");
        assert_eq!(panic_text(&*payload), "a literal");
    }
}
