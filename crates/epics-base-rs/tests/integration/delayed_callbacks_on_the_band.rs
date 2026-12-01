//! C `callbackRequestDelayed` (`callback.c:410-419`) starts an `epicsTimer` at
//! the request, and the timer's `callbackRequest` is the callback's one band
//! request: it joins the tail of the band however small the delay, and runs
//! as soon as the band frees once the delay has lapsed.

use std::time::Duration;

use epics_base_rs::runtime::task::{
    CallbackPriority, spawn_background, spawn_background_after_admitted,
};
use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

async fn build(db: &str) -> std::sync::Arc<PvDatabase> {
    IocBuilder::new()
        .db_string(db, &std::collections::HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

/// Wait until the delayed-callback timer has fired every entry due within
/// `delay` of now: its one thread fires in deadline order, ties in submission
/// order, so a probe started now with `delay` fires after them.
async fn timer_passes(delay: Duration) {
    let (fired, rx) = epics_base_rs::runtime::sync::oneshot::channel::<()>();
    let probe = spawn_background_after_admitted(
        CallbackPriority::Low,
        delay,
        move || {
            let _ = fired.send(());
            false
        },
        async {},
    );
    epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, rx)
        .await
        .expect("the timer never reached the probe")
        .unwrap();
    drop(probe);
}

fn val(db: &PvDatabase, rec: &str) -> Option<f64> {
    db.get_record(rec)
        .unwrap()
        .read()
        .record
        .val()
        .and_then(|v| v.to_f64())
}

/// C `wdogCallback` re-arms with `callbackRequestDelayed(.., prec->sdel)`
/// (`histogramRecord.c:119-121`), so a `seq` group requested meanwhile runs
/// between two ticks. C softIoc on this db reads T = 1.
#[epics_macros_rs::epics_test]
async fn a_lapsed_watchdog_rearm_leaves_the_band_to_a_seq_group() {
    let db = build(
        r#"
record(histogram, "H") { field(SDEL, "1e-9") }
record(calc, "T") { field(CALC, "VAL+1") }
record(seq, "S") { field(SELM, "All") field(LNK0, "T.PROC") }
"#,
    )
    .await;
    db.process_record_with_links("S", &mut ProcStack::new())
        .await
        .unwrap();

    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while val(&db, "T") != Some(1.0) {
        assert!(
            std::time::Instant::now() < deadline,
            "S's group never ran: the 1 ns watchdog re-arm held the Low band"
        );
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

/// The SDLY defer of an output's `writeValue` is
/// `callbackRequestProcessCallbackDelayed` (`aoRecord.c:585`), whose timer
/// request is the completing pass itself: on a band held past SDLY the pass
/// runs as soon as the band frees, ahead of a request queued after the delay
/// lapsed.
#[epics_macros_rs::epics_test]
async fn an_sdly_pass_runs_on_its_timer_request() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    const SDLY: Duration = Duration::from_millis(200);
    let db = build(
        r#"
record(ao, "S") {}
record(ao, "A") { field(VAL, "5") field(SIMM, "YES") field(SIOL, "S") field(SDLY, "0.2") }
"#,
    )
    .await;
    let (started_tx, started) = std::sync::mpsc::channel();
    let (release, held) = std::sync::mpsc::channel::<()>();
    drop(spawn_background(CallbackPriority::Low, async move {
        started_tx.send(()).unwrap();
        let _ = held.recv();
    }));
    started.recv_timeout(fact_budget::FACT_BUDGET).unwrap();

    db.process_record_with_links("A", &mut ProcStack::new())
        .await
        .unwrap();
    timer_passes(SDLY).await;
    let probe = db.clone();
    let seen = spawn_background(CallbackPriority::Low, async move { val(&probe, "S") });
    release.send(()).unwrap();
    assert_eq!(
        seen.await.unwrap(),
        Some(5.0),
        "the SDLY pass waited from the band's pick-up, or queued a second request"
    );
}

/// A fire's `callbackRequest` has queued `myCallbackFunc` by the time a
/// re-request restarts the bo's one timer (`callback.c:404-418`), so the
/// queued run still resets VAL (`boRecord.c:115-117`) once the band frees.
#[epics_macros_rs::epics_test]
async fn a_bo_rearm_after_its_fire_leaves_the_reset_queued() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    const HIGH: Duration = Duration::from_millis(50);
    let db = build(r#"record(bo, "B") { field(HIGH, "0.05") }"#).await;
    let (started_tx, started) = std::sync::mpsc::channel();
    let (release, held) = std::sync::mpsc::channel::<()>();
    drop(spawn_background(CallbackPriority::Low, async move {
        started_tx.send(()).unwrap();
        let _ = held.recv();
    }));
    started.recv_timeout(fact_budget::FACT_BUDGET).unwrap();

    db.put_record_field_from_ca("B", "VAL", EpicsValue::Enum(1))
        .await
        .unwrap();
    timer_passes(HIGH).await;
    // The re-request's timer lapses long after the test's budget.
    db.put_record_field_from_ca("B", "HIGH", EpicsValue::Double(1e5))
        .await
        .unwrap();
    db.put_record_field_from_ca("B", "VAL", EpicsValue::Enum(1))
        .await
        .unwrap();
    release.send(()).unwrap();

    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while val(&db, "B") != Some(0.0) {
        assert!(
            std::time::Instant::now() < deadline,
            "the re-request dropped the reset its fire had queued"
        );
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}
