//! `processNotifyCommon` sets PUTF on a record it reaches first
//! (dbNotify.c:252-255), so a `dbtpn` with no value hands PUTF down the
//! chain through `processTarget` like any put does.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::runtime::sync::oneshot::Receiver;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::ProcessCompletion;
use epics_base_rs::types::EpicsValue;

use crate::calink_ioc::until;

const DB: &str = r#"
record(calc, "H") { field(FLNK, "T") }
record(calcout, "T") { field(ODLY, "0.5") field(CALC, "1") }
"#;

#[epics_macros_rs::epics_test]
async fn a_process_notify_hands_putf_to_its_flnk_target() {
    let (db, _) = IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    let _completion = db.process_record_with_notify("H").await.unwrap();
    let t = db.get_record("T").unwrap();
    let t = t.read();
    assert!(t.is_processing(), "H's FLNK started T's ODLY");
    assert!(t.common.putf, "processTarget copied H's PUTF");
}

/// `A` ends its cycle long before `Z` does, so a second cycle of `A` finds
/// its target busy.
const CHAIN: &str = r#"
record(calcout, "A") { field(ODLY, "0.1") field(CALC, "B") field(FLNK, "Z") }
record(calcout, "Z") { field(ODLY, "30") field(CALC, "1") }
"#;

async fn chain() -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .db_string(CHAIN, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db
}

fn busy(db: &PvDatabase, record: &str) -> bool {
    db.get_record(record).unwrap().read().is_processing()
}

/// Whether `Z` was asked to process again while busy.
fn z_reruns(db: &PvDatabase) -> bool {
    assert!(busy(db, "Z"));
    db.get_record("Z").unwrap().read().common.rpro != 0
}

async fn notify_put(db: &PvDatabase, field: &str, value: EpicsValue) -> Receiver<()> {
    match db.put_record_field_from_ca("A", field, value).await {
        Ok(ProcessCompletion::Async(done)) => done,
        other => panic!("A's cycle waits out its ODLY: {other:?}"),
    }
}

/// Waits out the put-notify; a refused one drops its sender.
async fn landed(done: Receiver<()>) -> bool {
    epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, done)
        .await
        .expect("the put-notify never ended")
        .is_ok()
}

/// C sets PUTF on a put-notify's first try only (dbNotify.c:252-254), so one
/// that had to wait does not make a busy target run again
/// (dbDbLink.c:479-488), whatever it puts and whether the put lands.
#[epics_macros_rs::epics_test]
async fn a_put_notify_that_waited_leaves_a_busy_target_alone() {
    for (field, value, lands) in [
        ("PROC", EpicsValue::Short(1), true),
        ("B", EpicsValue::Double(2.0), true),
        ("B", EpicsValue::String("no number".into()), false),
    ] {
        let db = chain().await;
        let _first = notify_put(&db, "PROC", EpicsValue::Short(1)).await;
        let second = notify_put(&db, field, value.clone()).await;
        assert_eq!(landed(second).await, lands, "{field} {value:?}");
        assert!(!z_reruns(&db), "{field} {value:?}");
    }
}

/// The same for one that waited out a cycle no put-notify owned.
#[epics_macros_rs::epics_test]
async fn a_put_notify_that_waited_for_pact_leaves_a_busy_target_alone() {
    let db = chain().await;
    db.put_record_field_from_ca_no_notify("A", "PROC", EpicsValue::Short(1))
        .await
        .unwrap();
    assert!(busy(&db, "A"));
    assert!(landed(notify_put(&db, "PROC", EpicsValue::Short(1)).await).await);
    assert!(!z_reruns(&db));
}

/// A put-notify that finds the record free is on its first try.
#[epics_macros_rs::epics_test]
async fn a_put_notify_that_did_not_wait_runs_a_busy_target_again() {
    let db = chain().await;
    let _first = notify_put(&db, "PROC", EpicsValue::Short(1)).await;
    until("A's cycle ends", || !busy(&db, "A")).await;
    assert!(landed(notify_put(&db, "PROC", EpicsValue::Short(1)).await).await);
    assert!(z_reruns(&db));
}
