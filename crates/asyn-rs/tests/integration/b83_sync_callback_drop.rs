//! Dropping a `SyncCallbackSubscription` waits out its callback running on
//! another thread, as C `removeInterruptUser` waits out the interrupt walk
//! (asynManager.c:2616-2625) that `interruptEnd` ends (:2662-2671), so no
//! callback runs once it returns. A callback dropping its own subscription
//! returns, as a timer expire's own cancel does (timer.cpp:156); C
//! deadlocks there.

use std::sync::mpsc::channel;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use asyn_rs::interrupt::{InterruptFilter, InterruptManager, InterruptValue};
use asyn_rs::param::ParamValue;

fn value() -> InterruptValue {
    InterruptValue {
        value: ParamValue::Int32(1),
        ..Default::default()
    }
}

#[test]
fn a_dropped_sync_callback_waits_out_a_running_callback() {
    let interrupts = InterruptManager::new();
    let (marks, marked) = channel();
    let (release, hold) = channel::<()>();
    let in_callback = Mutex::new(marks.clone());
    let hold = Mutex::new(hold);
    let subscription = interrupts
        .register_sync_callback(InterruptFilter::default(), move |_| {
            let _ = in_callback.lock().unwrap().send("begun");
            let _ = hold.lock().unwrap().recv_timeout(fact_budget::FACT_BUDGET);
            let _ = in_callback.lock().unwrap().send("ended");
        })
        .unwrap();
    std::thread::scope(|s| {
        s.spawn(|| interrupts.notify(value()));
        assert_eq!(marked.recv_timeout(fact_budget::FACT_BUDGET), Ok("begun"));
        let dropper = s.spawn(move || {
            drop(subscription);
            let _ = marks.send("dropped");
        });
        // absence-window: only a drop that does not wait can mark within the
        // hold, and a drop that waits gives no sign until it is released.
        let early = marked.recv_timeout(Duration::from_millis(200));
        release.send(()).unwrap();
        dropper.join().unwrap();
        let rest: Vec<_> = marked.try_iter().collect();
        assert!(
            early.is_err(),
            "{early:?} while the callback held, then {rest:?}"
        );
        assert_eq!(rest, ["ended", "dropped"]);
    });
}

#[test]
fn a_sync_callback_dropping_its_own_subscription_returns() {
    let interrupts = Arc::new(InterruptManager::new());
    let slot = Arc::new(Mutex::new(None));
    let (marks, marked) = channel();
    let marks = Mutex::new(marks);
    let own = slot.clone();
    let subscription = interrupts
        .register_sync_callback(InterruptFilter::default(), move |_| {
            drop(own.lock().unwrap().take());
            let _ = marks.lock().unwrap().send("returned");
        })
        .unwrap();
    *slot.lock().unwrap() = Some(subscription);
    // Not joined: a drop waiting for its own callback hangs this thread, and
    // the test must fail rather than hang with it.
    std::thread::spawn(move || interrupts.notify(value()));
    assert_eq!(
        marked.recv_timeout(fact_budget::FACT_BUDGET),
        Ok("returned")
    );
}

#[test]
fn a_sync_callback_dropping_its_own_subscription_from_a_nested_call_returns() {
    let interrupts = Arc::new(InterruptManager::new());
    let again = Arc::downgrade(&interrupts);
    let slot = Arc::new(Mutex::new(None));
    let (marks, marked) = channel();
    let marks = Mutex::new(marks);
    let own = slot.clone();
    let depth = std::sync::atomic::AtomicUsize::new(0);
    let subscription = interrupts
        .register_sync_callback(InterruptFilter::default(), move |_| {
            use std::sync::atomic::Ordering::Relaxed;
            if depth.fetch_add(1, Relaxed) == 0 {
                again.upgrade().unwrap().notify(value());
                let _ = marks.lock().unwrap().send("outer");
            } else {
                // Two calls of this callback are on this thread's stack.
                drop(own.lock().unwrap().take());
                let _ = marks.lock().unwrap().send("inner");
            }
        })
        .unwrap();
    *slot.lock().unwrap() = Some(subscription);
    std::thread::spawn(move || interrupts.notify(value()));
    assert_eq!(marked.recv_timeout(fact_budget::FACT_BUDGET), Ok("inner"));
    assert_eq!(marked.recv_timeout(fact_budget::FACT_BUDGET), Ok("outer"));
}

#[test]
fn a_sync_callback_dropped_during_a_walk_is_not_called_after() {
    let interrupts = InterruptManager::new();
    let (marks, marked) = channel();
    let (release, hold) = channel::<()>();
    let first = Mutex::new(marks.clone());
    let hold = Mutex::new(hold);
    let _first = interrupts
        .register_sync_callback(InterruptFilter::default(), move |_| {
            let _ = first.lock().unwrap().send("first");
            let _ = hold.lock().unwrap().recv_timeout(fact_budget::FACT_BUDGET);
        })
        .unwrap();
    let second = Mutex::new(marks);
    let second = interrupts
        .register_sync_callback(InterruptFilter::default(), move |_| {
            let _ = second.lock().unwrap().send("second");
        })
        .unwrap();
    std::thread::scope(|s| {
        let notifier = s.spawn(|| interrupts.notify(value()));
        assert_eq!(marked.recv_timeout(fact_budget::FACT_BUDGET), Ok("first"));
        // Not running: the drop returns while the walk holds `second`.
        drop(second);
        release.send(()).unwrap();
        notifier.join().unwrap();
    });
    assert_eq!(marked.try_iter().collect::<Vec<_>>(), Vec::<&str>::new());
}

#[test]
fn a_panicking_sync_callback_leaves_its_drop_free_to_return() {
    let interrupts = Arc::new(InterruptManager::new());
    let subscription = interrupts
        .register_sync_callback(InterruptFilter::default(), |_| panic!("b83 probe"))
        .unwrap();
    let (done, finished) = channel();
    // Not joined, as above.
    std::thread::spawn(move || {
        let notify = std::panic::AssertUnwindSafe(|| interrupts.notify(value()));
        let caught = epics_libcom_rs::runtime::background::facility::contain(notify).is_err();
        drop(subscription);
        let _ = done.send(caught);
    });
    assert_eq!(finished.recv_timeout(fact_budget::FACT_BUDGET), Ok(true));
}
