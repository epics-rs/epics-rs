//! `dbProcess` of a record that is active leaves its put-callback alone
//! (`dbAccess.c:536-556`, `:619-622`): a chain that comes back to a record
//! still in it does not answer for the cycle that is running.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::runtime::task;
use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::PutCallback;
use epics_base_rs::types::EpicsValue;

async fn serve(records: &str) -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .db_string(records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    task::background_init();
    db.initialize_link_locality().await;
    db.scan_control().run();
    db
}

/// `caput -c RECORD.PROC`.
async fn put(db: &PvDatabase, record: &str) -> PutCallback {
    db.put_record_field_from_ca(record, "PROC", EpicsValue::Char(1))
        .await
        .unwrap()
        .into_handle()
        .expect("the chain waits")
}

/// Ends the ODLY `record` is in, too long to end by itself.
async fn end_delay(db: &PvDatabase, record: &str) {
    db.process_record_continuation(record, &mut ProcStack::new())
        .await
        .unwrap();
}

async fn answered(what: &str, put: PutCallback) {
    let answer = task::timeout(fact_budget::FACT_BUDGET, put).await;
    assert!(matches!(answer, Ok(Ok(_))), "{what}: answered");
}

async fn until(what: &str, holds: impl Fn() -> bool) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !holds() {
        assert!(std::time::Instant::now() < deadline, "never {what}");
        task::yield_now().await;
    }
}

fn busy(db: &PvDatabase, record: &str) -> bool {
    db.get_record(record).unwrap().read().is_processing()
}

fn number(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

/// `E` drives `B`, which comes back to `E`, and then the slow `S`.
#[epics_macros_rs::epics_test]
async fn a_put_callback_waits_for_what_follows_the_loop() {
    for head in [
        r#"record(calcout, "E") { field(CALC, "VAL+1") field(OUT, "B.A PP") field(FLNK, "S") }"#,
        r#"record(ao, "E") { field(OUT, "B.A PP") field(FLNK, "S") }"#,
        r#"record(dfanout, "E") { field(OUTA, "B.A PP") field(FLNK, "S") }"#,
        r#"record(fanout, "E") { field(LNK1, "B") field(LNK2, "S") }"#,
        r#"record(calc, "E") { field(FLNK, "D") }
           record(fanout, "D") { field(LNK1, "B") field(LNK2, "S") }"#,
    ] {
        for back in [r#"field(INPB, "E PP")"#, r#"field(FLNK, "E")"#] {
            let what = format!("{head} {back}");
            let db = serve(&format!(
                r#"{head}
                   record(calc, "B") {{ field(CALC, "VAL+1") {back} }}
                   record(calcout, "S") {{ field(CALC, "VAL+1") field(ODLY, "1000") }}"#
            ))
            .await;
            let mut first = put(&db, "E").await;
            assert!(busy(&db, "S") && !busy(&db, "E"), "{what}");
            assert!(first.try_recv().is_err(), "{what}: answered early");
            end_delay(&db, "S").await;
            answered(&what, first).await;
            assert_eq!((number(&db, "B"), number(&db, "S")), (1.0, 1.0), "{what}");
        }
    }
}

/// `H` reads `X`, which comes back to `H`, ahead of its delay: each of the
/// callbacks queued on it is answered at the end of its own cycle.
#[epics_macros_rs::epics_test]
async fn an_async_head_answers_each_put_callback_at_its_own_end() {
    let db = serve(
        r#"record(calcout, "H") { field(CALC, "VAL+1") field(INPA, "X PP") field(ODLY, "1000") }
           record(calc, "X") { field(CALC, "VAL+1") field(FLNK, "H") }"#,
    )
    .await;
    let mut queued = std::collections::VecDeque::new();
    for _ in 0..5 {
        queued.push_back(put(&db, "H").await);
    }
    for cycle in 1..=5 {
        until("in its delay", || busy(&db, "H")).await;
        for later in &mut queued {
            assert!(later.try_recv().is_err(), "cycle {cycle}: answered early");
        }
        end_delay(&db, "H").await;
        answered("in turn", queued.pop_front().unwrap()).await;
        assert!(number(&db, "H") >= f64::from(cycle));
    }
    until("idle", || !busy(&db, "H")).await;
    assert_eq!((number(&db, "H"), number(&db, "X")), (5.0, 5.0));
}

/// `A`'s process-and-read of `B`, asked for from inside `B`'s cycle, waits for
/// that cycle and has one of its own (`dbNotify.c:225-231`), whether or not a
/// put-callback drives `B`.
#[epics_macros_rs::epics_test]
async fn a_process_get_from_inside_a_cycle_is_one_more_after_it() {
    for (b, a) in [
        (r#"field(FLNK, "A")"#, ""),
        (r#"field(INPA, "A PP")"#, ""),
        (r#"field(FLNK, "A")"#, r#"field(FLNK, "N")"#),
    ] {
        let what = format!("B {b} A {a}");
        let db = serve(&format!(
            r#"record(calc, "B") {{ field(CALC, "VAL+1") {b} }}
               record(ai, "A") {{ field(DTYP, "Async Soft Channel") field(INP, "B") {a} }}
               record(calc, "N") {{ field(CALC, "VAL+1") }}"#
        ))
        .await;
        db.process_record("B").await.unwrap();
        until(&what, || !busy(&db, "A")).await;
        assert_eq!((number(&db, "B"), number(&db, "A")), (2.0, 2.0), "{what}");
        let put = db
            .put_record_field_from_ca("B", "PROC", EpicsValue::Char(1))
            .await
            .unwrap();
        if let Some(put) = put.into_handle() {
            answered(&what, put).await;
        }
        until(&what, || !busy(&db, "A") && number(&db, "A") == 4.0).await;
        assert_eq!(number(&db, "B"), 4.0, "{what}");
        let b = db.get_record("B").unwrap();
        assert!(!b.read().has_notify() && !b.read().common.putf, "{what}");
    }
}

/// The same with a delay in `B`: the read waits for its end.
#[epics_macros_rs::epics_test]
async fn a_process_get_from_inside_a_delayed_cycle_waits_for_its_end() {
    let db = serve(
        r#"record(calcout, "B") { field(CALC, "VAL+1") field(INPA, "A PP") field(ODLY, "1000") }
           record(longin, "A") { field(DTYP, "Async Soft Channel") field(INP, "B") }"#,
    )
    .await;
    db.process_record("B").await.unwrap();
    for cycle in 1..=2 {
        until("in its delay", || {
            busy(&db, "B") && number(&db, "B") == f64::from(cycle)
        })
        .await;
        assert!(busy(&db, "A"), "cycle {cycle}: read early");
        end_delay(&db, "B").await;
    }
    until("read", || !busy(&db, "A")).await;
    assert_eq!((number(&db, "B"), number(&db, "A")), (2.0, 2.0));
}
