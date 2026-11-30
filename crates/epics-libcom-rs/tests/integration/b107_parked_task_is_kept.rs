//! B107: a spawned task that parks with no waker held anywhere must stay
//! alive until it completes or its handle aborts it, as on tokio.
//!
//! Install as `crates/epics-libcom-rs/tests/integration/b107_parked_task_is_kept.rs`
//! and add `mod b107_parked_task_is_kept;` to that directory's `main.rs`.
//! Fails on the thread backend (`EPICS_RS_BUILD_EXEC_BACKEND=thread`), passes
//! on tokio.

use epics_libcom_rs::runtime::task::{Reactor, test_block_on, timeout};
use std::time::Duration;

#[test]
fn a_spawned_task_parked_with_no_waker_stays_alive() {
    test_block_on(async {
        let (polled_tx, polled_rx) = tokio::sync::oneshot::channel::<()>();
        // Dropped only when the task's future is dropped.
        let (alive_tx, alive_rx) = tokio::sync::oneshot::channel::<()>();
        let handle = Reactor::current().expect("a reactor").spawn(async move {
            let _alive = alive_tx;
            let _ = polled_tx.send(());
            std::future::pending::<()>().await;
        });
        polled_rx.await.expect("the task was polled");
        assert!(
            timeout(Duration::from_millis(500), alive_rx).await.is_err(),
            "the parked task was dropped while its handle was alive"
        );
        assert!(!handle.is_finished(), "the parked task finished");
        handle.abort();
        assert!(handle.await.unwrap_err().is_cancelled());
    });
}
