//! `restartCheck` (`dbNotify.c:149-170`) runs wherever a record leaves its
//! put-callback, so a queue behind a record that waits is worked off to its
//! end, each put applied once.

use std::collections::HashMap;

use epics_base_rs::runtime::task;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::{
    acalcout::AcalcoutRecord, busy::BusyRecord, scalcout::ScalcoutRecord, sseq::SseqRecord,
    swait::SwaitRecord,
};
use epics_base_rs::types::EpicsValue;

const PUTS: usize = 5;

/// `PUTS` put-callbacks at once to `field` of the record `R`, a `rtype` with
/// `fields`. `X` is a target that takes 20 ms, `F` counts R's cycles.
async fn all_answered(rtype: &str, fields: &str, field: &str) {
    let what = format!("{rtype} {fields}");
    let db = format!(
        r#"record({rtype}, "R") {{ field(FLNK, "F") {fields} }}
           record(calc, "F") {{ field(CALC, "VAL+1") }}
           record(ai, "V") {{ field(VAL, "3") }}
           record(calcout, "X") {{ field(CALC, "VAL+1") field(ODLY, "0.02") }}"#
    );
    let (db, _) = IocBuilder::new()
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .register_record_type("acalcout", || Box::new(AcalcoutRecord::default()))
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .register_record_type("sseq", || Box::new(SseqRecord::default()))
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .db_string(&db, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    task::background_init();
    db.initialize_link_locality().await;
    db.scan_control().run();
    let mut queued = Vec::new();
    for _ in 0..PUTS {
        queued.extend(
            db.put_record_field_from_ca("R", field, EpicsValue::Long(1))
                .await
                .unwrap()
                .into_handle(),
        );
    }
    assert!(!queued.is_empty(), "{what}: nothing waited");
    for (i, put) in queued.into_iter().enumerate() {
        let answer = task::timeout(fact_budget::FACT_BUDGET, put).await;
        assert!(matches!(answer, Ok(Ok(_))), "{what}: put {i} is answered");
    }
    let cycles = db.get_pv("F.VAL").unwrap().to_f64().unwrap();
    assert_eq!(cycles, PUTS as f64, "{what}");
    let r = db.get_record("R").unwrap();
    assert!(!r.read().has_notify() && !r.read().common.putf, "{what}");
}

#[epics_macros_rs::epics_test]
async fn behind_an_output_delay() {
    for (rtype, out) in [
        ("calcout", "OUT"),
        ("scalcout", "OUT"),
        ("acalcout", "OUT"),
        ("swait", "OUTN"),
    ] {
        let fields = format!(r#"field(CALC, "VAL+1") field(ODLY, "0.02") field({out}, "V.VAL")"#);
        all_answered(rtype, &fields, "PROC").await;
    }
    for rtype in ["seq", "sseq"] {
        let fields = r#"field(DLY1, "0.02") field(DO1, "1") field(LNK1, "V.VAL")"#;
        all_answered(rtype, fields, "PROC").await;
    }
    all_answered("busy", r#"field(HIGH, "0.02")"#, "VAL").await;
}

#[epics_macros_rs::epics_test]
async fn behind_a_simulation_delay() {
    for rtype in ["ai", "ao"] {
        let fields = r#"field(SIMM, "YES") field(SDLY, "0.02") field(SIOL, "V.VAL")"#;
        all_answered(rtype, fields, "PROC").await;
    }
}

#[epics_macros_rs::epics_test]
async fn behind_an_async_device_or_put() {
    let soft = r#"field(DTYP, "Async Soft Channel")"#;
    all_answered("ai", &format!(r#"{soft} field(INP, "X")"#), "PROC").await;
    all_answered("ao", &format!(r#"{soft} field(OUT, "X PP")"#), "PROC").await;
    let calc = r#"field(CALC, "VAL+1") field(OUT, "X PP")"#;
    let wait = r#"field(WAIT, "Wait")"#;
    for (rtype, how) in [("calcout", soft), ("scalcout", wait), ("acalcout", wait)] {
        for odly in ["0", "0.02"] {
            let fields = format!(r#"{how} {calc} field(ODLY, "{odly}")"#);
            all_answered(rtype, &fields, "PROC").await;
        }
    }
    let step = r#"field(DO1, "1") field(LNK1, "X.A PP") field(WAIT1, "Wait")"#;
    all_answered("sseq", step, "PROC").await;
}
