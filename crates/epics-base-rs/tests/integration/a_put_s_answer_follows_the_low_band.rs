//! C hands the answer of a processed put-notify to callback band Low
//! (`dbNotify.c:131`, `:461-470`), behind the I/O Intr passes the put's own
//! write requested there: a client that reads once it is answered reads what
//! they wrote.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;

use epics_base_rs::runtime::background::CallbackError;
use epics_base_rs::runtime::background::callback_executor::{set_parallel_threads, set_queue_size};
use epics_base_rs::runtime::sync::oneshot::error::TryRecvError;
use epics_base_rs::runtime::task::{CallbackPriority, request_callback, timeout};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::ProcessCompletion;
use epics_base_rs::types::EpicsValue;

const DB: &str = r#"
record(ao, "A") {}
record(ao, "S") { field(SCAN, "10 second") }
record(calcout, "CO") { field(ODLY, "100") field(CALC, "VAL+1") field(OOPT, "Every Time") }
"#;

async fn build(low_workers: usize) -> Arc<PvDatabase> {
    set_parallel_threads(low_workers, Some(CallbackPriority::Low));
    IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

/// Keeps one worker of the band in a callback until the sender drops.
fn hold_low_worker() -> mpsc::Sender<()> {
    let (running_tx, running) = mpsc::channel();
    let (hold, held) = mpsc::channel::<()>();
    request_callback(CallbackPriority::Low, move || {
        running_tx.send(()).unwrap();
        let _ = held.recv();
    })
    .unwrap();
    running.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
    hold
}

/// A pass requested now, and whether it has run.
fn request_pass() -> Arc<AtomicBool> {
    let passed = Arc::new(AtomicBool::new(false));
    let pass = passed.clone();
    request_callback(CallbackPriority::Low, move || {
        pass.store(true, Ordering::SeqCst)
    })
    .unwrap();
    passed
}

async fn put(db: &PvDatabase, record: &str, field: &str, value: f64) -> ProcessCompletion {
    db.put_record_field_from_ca(record, field, EpicsValue::Double(value))
        .await
        .unwrap()
}

async fn answer(put: ProcessCompletion) {
    if let Some(owed) = put.into_handle() {
        timeout(fact_budget::FACT_BUDGET, owed)
            .await
            .expect("the put is answered")
            .expect("the put succeeded");
    }
}

#[epics_macros_rs::epics_test]
async fn a_put_is_answered_behind_the_pass_queued_before_its_end() {
    let db = build(1).await;
    let hold = hold_low_worker();
    let passed = request_pass();

    let mut owed = put(&db, "A", "VAL", 1.0).await.into_handle().unwrap();
    assert_eq!(owed.try_recv(), Err(TryRecvError::Empty));
    assert!(!passed.load(Ordering::SeqCst));

    drop(hold);
    answer(ProcessCompletion::Async(owed)).await;
    assert!(passed.load(Ordering::SeqCst), "answered before the pass");
}

/// C carries the refusal in the same callback (`dbNotify.c:528-530`).
#[epics_macros_rs::epics_test]
async fn a_refused_put_is_answered_like_one_taken() {
    let db = build(1).await;
    let refused = async || {
        db.put_record_field_notify("A", "VAL", EpicsValue::String("nope".into()))
            .await
            .unwrap_err()
            .completion
    };
    if let Some(ended) = refused().await.into_handle() {
        assert!(ended.await.is_err());
    }

    let hold = hold_low_worker();
    let passed = request_pass();
    let owed = refused().await.into_handle().unwrap();
    drop(hold);
    let ended = timeout(fact_budget::FACT_BUDGET, owed).await.unwrap();
    assert!(ended.is_err() && passed.load(Ordering::SeqCst));
}

/// The refusal of a full ring is for `callbackRequest`; the answer takes no
/// slot of it.
#[epics_macros_rs::epics_test]
async fn a_full_ring_takes_the_answer() {
    set_queue_size(4);
    let db = build(1).await;
    let hold = hold_low_worker();
    while request_callback(CallbackPriority::Low, || {}) != Err(CallbackError::QueueFull) {}

    let owed = put(&db, "A", "VAL", 1.0).await;
    assert!(!owed.is_sync());
    drop(hold);
    answer(owed).await;
}

/// Its place in the queue is what the answer waits for, not an idle band: a
/// second worker gives it while the first is still in a callback.
#[epics_macros_rs::epics_test]
async fn a_second_worker_gives_the_answer_while_the_first_is_held() {
    let db = build(2).await;
    let hold = hold_low_worker();
    let passed = request_pass();

    answer(put(&db, "A", "VAL", 1.0).await).await;
    assert!(passed.load(Ordering::SeqCst));
    drop(hold);
}

/// C runs `callDone` itself where nothing processes (`dbNotify.c:263-270`).
#[epics_macros_rs::epics_test]
async fn a_put_that_processes_nothing_is_answered_beside_a_held_band() {
    let db = build(1).await;
    let _hold = hold_low_worker();
    assert!(!put(&db, "A", "ADEL", 1.0).await.is_async());
    assert!(!put(&db, "S", "VAL", 1.0).await.is_async());
    let get = db.process_record_with_notify("S").await.unwrap();
    assert!(!get.is_async(), "not Passive");
}

/// The record is handed on with the last `leave`, not with the answer (C
/// `restartCheck` before `callbackRequest`), so a client that gives up while
/// its answer waits takes nothing from the next one.
#[epics_macros_rs::epics_test]
async fn the_record_is_free_while_the_answer_waits() {
    let db = build(1).await;
    let hold = hold_low_worker();
    let first = put(&db, "CO", "ODLY", 0.0).await;
    assert!(!first.is_async(), "ODLY processes nothing");
    let first = put(&db, "CO", "PROC", 1.0).await;
    assert!(first.is_async());
    let co = db.get_record("CO").unwrap();
    assert!(!co.read().has_notify());

    put(&db, "CO", "ODLY", 100.0).await;
    let _second = put(&db, "CO", "PROC", 1.0).await;
    drop(first);
    drop(hold);
    let after = request_pass();
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !after.load(Ordering::SeqCst) {
        assert!(std::time::Instant::now() < deadline);
        epics_base_rs::runtime::task::yield_now().await;
    }
    assert!(
        co.read().has_notify(),
        "the second put still owns the record"
    );
}
