//! C `valuePut` reads VAL, puts it, processes the forward link and only then
//! reads the delay that holds the next put (`throttleRecord.c:541-613`);
//! `process` compares OVAL after that (`:296-306`).

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::task;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;

fn read(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

/// `T` puts into `O`; `W` is what a chain or a client processes to write into `T`.
async fn ioc(dly: &str, o: &str, w: &str) -> (Arc<PvDatabase>, ScanOwner) {
    let (name, factory) = std_rs::throttle_record_factory();
    crate::common::serve(
        IocBuilder::new()
            .register_record_type(name, factory)
            .db_string(
                &format!(
                    r#"record(throttle, "T") {{ field(DLY, "{dly}") field(OUT, "O PP") }}
                       record(ao, "O") {{ {o} }}
                       {w}"#
                ),
                &HashMap::new(),
            )
            .unwrap(),
    )
    .await
}

type Answer = Option<epics_base_rs::server::record::PutCallback>;

async fn put(db: &PvDatabase, record: &str, field: &str, value: f64) -> Answer {
    db.put_record_field_from_ca(record, field, EpicsValue::Double(value))
        .await
        .unwrap()
        .into_handle()
}

/// A put with no completion, which no put in progress holds back.
async fn write(db: &PvDatabase, pv: &str, value: EpicsValue) {
    let (record, field) = pv.split_once('.').unwrap();
    db.put_record_field_from_ca_no_notify(record, field, value)
        .await
        .unwrap();
}

async fn answered(answer: Answer) {
    if let Some(answer) = answer {
        let answer = task::timeout(fact_budget::FACT_BUDGET, answer).await;
        assert!(matches!(answer, Ok(Ok(_))), "the put is answered");
    }
}

#[epics_base_rs::epics_test]
async fn a_held_put_sends_the_value_it_finds() {
    let (db, _scan) = ioc("600", "", r#"record(ao, "W") { field(OUT, "T.VAL") }"#).await;
    answered(put(&db, "T", "VAL", 1.0).await).await;
    let held = put(&db, "T", "VAL", 2.0).await;
    answered(put(&db, "W", "VAL", 3.0).await).await;
    assert_eq!((read(&db, "T.WAIT"), read(&db, "O")), (1.0, 1.0));
    write(&db, "T.DLY", EpicsValue::Double(0.0)).await;
    answered(held).await;
    assert_eq!((read(&db, "T.SENT"), read(&db, "O")), (3.0, 3.0));
}

#[epics_base_rs::epics_test]
async fn a_delay_written_by_the_puts_chain_holds_the_next_put() {
    let (db, _scan) = ioc(
        "0",
        r#"field(FLNK, "W")"#,
        r#"record(ao, "W") { field(VAL, "600") field(OUT, "T.DLY") }"#,
    )
    .await;
    answered(put(&db, "T", "VAL", 1.0).await).await;
    let held = put(&db, "T", "VAL", 2.0).await;
    assert_eq!((read(&db, "T.WAIT"), read(&db, "O")), (1.0, 1.0));
    write(&db, "T.DLY", EpicsValue::Double(0.0)).await;
    answered(held).await;
    assert_eq!(read(&db, "O"), 2.0);
}

#[epics_base_rs::epics_test]
async fn a_delay_written_by_a_held_puts_chain_holds_the_next_put() {
    let (db, _scan) = ioc(
        "600",
        "",
        r#"record(calcout, "W") { field(CALC, "VAL+600") field(OUT, "T.DLY") }"#,
    )
    .await;
    answered(put(&db, "T", "VAL", 1.0).await).await;
    let held = put(&db, "T", "VAL", 2.0).await;
    write(&db, "O.FLNK", EpicsValue::String("W".into())).await;
    write(&db, "T.DLY", EpicsValue::Double(0.0)).await;
    answered(held).await;
    assert_eq!((read(&db, "O"), read(&db, "W")), (2.0, 600.0));
    let held = put(&db, "T", "VAL", 3.0).await;
    assert_eq!((read(&db, "T.WAIT"), read(&db, "O")), (1.0, 2.0));
    write(&db, "T.DLY", EpicsValue::Double(0.0)).await;
    answered(held).await;
    assert_eq!((read(&db, "O"), read(&db, "W")), (3.0, 1200.0));
}

#[epics_base_rs::epics_test]
async fn a_delay_taken_away_by_the_puts_chain_holds_nothing() {
    let (db, _scan) = ioc(
        "600",
        r#"field(FLNK, "W")"#,
        r#"record(ao, "W") { field(VAL, "0.5") field(OUT, "T.DLY") }"#,
    )
    .await;
    answered(put(&db, "T", "VAL", 1.0).await).await;
    answered(put(&db, "T", "VAL", 2.0).await).await;
    assert_eq!((read(&db, "T.WAIT"), read(&db, "O")), (0.0, 2.0));
}

#[epics_base_rs::epics_test]
async fn a_put_after_a_delay_that_ended_idle_goes_at_once() {
    let (db, _scan) = ioc("600", "", "").await;
    answered(put(&db, "T", "VAL", 1.0).await).await;
    let time = || db.get_record("T").unwrap().read().common.time;
    let sent = time();
    write(&db, "T.DLY", EpicsValue::Double(0.0)).await;
    let idle = async {
        while time() == sent {
            task::sleep(Duration::from_millis(1)).await;
        }
    };
    let idle = task::timeout(fact_budget::FACT_BUDGET, idle).await;
    assert!(idle.is_ok(), "the delay ends");
    answered(put(&db, "T", "VAL", 2.0).await).await;
    assert_eq!((read(&db, "T.SENT"), read(&db, "T.WAIT")), (2.0, 0.0));
}

#[epics_base_rs::epics_test]
async fn a_value_written_by_the_puts_chain_is_posted() {
    let (db, _scan) = ioc(
        "0",
        "",
        r#"record(ao, "W") { field(VAL, "9") field(OUT, "T.VAL") }"#,
    )
    .await;
    let mut val = DbSubscription::subscribe(&db, "T").await.unwrap();
    answered(put(&db, "T", "VAL", 1.0).await).await;
    write(&db, "O.FLNK", EpicsValue::String("W".into())).await;
    answered(put(&db, "T", "VAL", 1.0).await).await;
    let mut posted = Vec::new();
    while posted.last() != Some(&9.0) {
        let next = task::timeout(fact_budget::FACT_BUDGET, val.recv_f64()).await;
        posted.push(
            next.unwrap_or_else(|_| panic!("only {posted:?} posted"))
                .unwrap(),
        );
    }
    assert_eq!(posted, [1.0, 9.0]);
    assert_eq!((read(&db, "T.OVAL"), read(&db, "T.SENT")), (9.0, 1.0));
}

/// `processTarget` holds the source of a put active over the target's chain
/// (`dbDbLink.c:434-500`), also out of `delayFuncCallback`: what the chain
/// puts into it with PP stays in VAL.
#[epics_base_rs::epics_test]
async fn a_value_processed_by_a_held_puts_chain_is_not_sent() {
    let (db, _scan) = ioc(
        "600",
        "",
        r#"record(calcout, "W") {
            field(INPA, "O") field(CALC, "A<3?A+1:A") field(OOPT, "On Change") field(OUT, "T PP")
        }"#,
    )
    .await;
    answered(put(&db, "T", "VAL", 1.0).await).await;
    write(&db, "T.VAL", EpicsValue::Double(2.0)).await;
    assert_eq!((read(&db, "T.WAIT"), read(&db, "O")), (1.0, 1.0));
    write(&db, "O.FLNK", EpicsValue::String("W".into())).await;
    let mut sent = DbSubscription::subscribe(&db, "T.SENT").await.unwrap();
    let mut next_sent = async || {
        let next = task::timeout(fact_budget::FACT_BUDGET, sent.recv_f64()).await;
        next.expect("SENT is posted").unwrap()
    };
    write(&db, "T.DLY", EpicsValue::Double(0.0)).await;
    // C posts SENT twice for one put (`throttleRecord.c:567`, `:612`).
    assert_eq!([next_sent().await, next_sent().await], [2.0, 2.0]);
    let state = ["O", "T.VAL", "T.OVAL", "T.WAIT"].map(|pv| read(&db, pv));
    assert_eq!(state, [2.0, 3.0, 2.0, 0.0]);
    answered(put(&db, "T", "VAL", 5.0).await).await;
    assert_eq!(next_sent().await, 5.0);
}
