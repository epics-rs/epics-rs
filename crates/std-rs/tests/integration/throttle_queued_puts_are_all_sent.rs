//! `valuePut` calls `recGblFwdLink` from the delay's callback
//! (`throttleRecord.c:530-538`, `:578`), and `dbNotifyCompletion` there gives
//! the record to the put-callback queued behind the one it answers
//! (`dbNotify.c:466-468`).

use std::collections::HashMap;

use epics_base_rs::runtime::task;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

/// `S` appends each value `T` sends as a digit.
#[epics_base_rs::epics_test]
async fn every_put_callback_at_once_is_sent_and_answered() {
    let (name, factory) = std_rs::throttle_record_factory();
    let (db, _scan) = crate::common::serve(
        IocBuilder::new()
            .register_record_type(name, factory)
            .db_string(
                r#"record(ao, "O") { }
                   record(throttle, "T") { field(DLY, "0.05") field(OUT, "O PP")
                     field(FLNK, "S") }
                   record(calc, "S") { field(CALC, "B*10+A") field(INPA, "T.SENT")
                     field(INPB, "S") }"#,
                &HashMap::new(),
            )
            .unwrap(),
    )
    .await;
    let mut puts = Vec::new();
    for v in 1..=5 {
        puts.extend(
            db.put_record_field_from_ca("T", "VAL", EpicsValue::Double(v.into()))
                .await
                .unwrap()
                .into_handle(),
        );
    }
    assert!(puts.len() >= 3, "the delay holds the puts");
    for (i, put) in puts.into_iter().enumerate() {
        let answer = task::timeout(fact_budget::FACT_BUDGET, put).await;
        assert!(matches!(answer, Ok(Ok(_))), "put {i} is answered");
    }
    assert_eq!(db.get_pv("S").unwrap().to_f64(), Some(12345.0));
    assert_eq!(db.get_pv("O").unwrap().to_f64(), Some(5.0));
}
