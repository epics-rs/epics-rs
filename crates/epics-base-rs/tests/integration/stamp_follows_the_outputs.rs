//! `sCalcoutRecord.c:439`, `aCalcoutRecord.c:437`, `busyRecord.c:257`,
//! `fanoutRecord.c:145` and `lsoRecord.c:154` stamp after the outputs, on a
//! completing pass too, and a pass that returns before its outputs does not
//! stamp. calcout stamps first (`calcoutRecord.c:249`).

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{EpicsValue, WallTime};

use crate::module_records;

/// `T` stamps whenever an output processes it; each record takes its own
/// stamp from `T.TIME`.
const DB: &str = r#"
record(calc, "T") { field(CALC, "A") }
record(sub, "BAD") { field(SNAM, "minusOne") }
record(scalcout, "SC") { field(CALC, "7") field(OUT, "T.A PP") field(TSEL, "T.TIME") }
record(acalcout, "AC") { field(CALC, "7") field(OUT, "T.A PP") field(TSEL, "T.TIME") }
record(busy, "BU") { field(OUT, "T.A PP") field(TSEL, "T.TIME") }
record(fanout, "FO") { field(LNK1, "T") field(TSEL, "T.TIME") }
record(calcout, "CO") { field(CALC, "7") field(OUT, "T.A PP") field(TSEL, "T.TIME") }

record(scalcout, "SCD") { field(CALC, "7") field(OUT, "T.A PP") field(TSEL, "T.TIME") field(ODLY, "0.02") }
record(acalcout, "ACD") { field(CALC, "7") field(OUT, "T.A PP") field(TSEL, "T.TIME") field(ODLY, "0.02") }
record(lso, "LSD") {
    field(SIMM, "YES") field(SIOL, "TL PP") field(SDLY, "0.02") field(TSEL, "TL.TIME")
}
record(lsi, "TL") {}

record(scalcout, "SCH") { field(CALC, "7") field(OUT, "T.A PP") field(ODLY, "1000") }
record(acalcout, "ACH") { field(CALC, "7") field(OUT, "T.A PP") field(ODLY, "1000") }
record(calcout, "COH") { field(CALC, "7") field(OUT, "T.A PP") field(ODLY, "1000") }

record(scalcout, "SCF") { field(CALC, "7") field(OUT, "BAD.A PP") }
record(busy, "BUF") { field(OUT, "BAD.A PP") }

record(fanout, "FOS") { field(SELM, "Specified") field(SELN, "20") field(TSEL, "NOPE:X CA") }
"#;

async fn ioc() -> Arc<PvDatabase> {
    let mut ioc = IocBuilder::new().register_subroutine("minusOne", |_| Ok(-1));
    for (name, factory) in module_records::factories() {
        ioc = ioc.register_record_type(&name, factory);
    }
    let (db, _) = ioc
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db
}

async fn process(db: &PvDatabase, rec: &str) {
    let _ = db
        .put_record_field_from_ca_no_notify(rec, "PROC", EpicsValue::Short(1))
        .await;
}

fn time(db: &PvDatabase, rec: &str) -> WallTime {
    db.get_record(rec).unwrap().read().common.time
}

fn stat(db: &PvDatabase, rec: &str) -> f64 {
    db.get_pv(format!("{rec}.STAT")).unwrap().to_f64().unwrap()
}

#[epics_macros_rs::epics_test]
async fn the_stamp_sees_what_the_output_did() {
    let db = ioc().await;
    for rec in ["SC", "AC", "BU", "FO"] {
        let before = time(&db, "T");
        process(&db, rec).await;
        assert_ne!(time(&db, "T"), before, "{rec} processed T");
        assert_eq!(time(&db, rec), time(&db, "T"), "{rec}");
    }
}

#[epics_macros_rs::epics_test]
async fn calcout_stamps_ahead_of_its_output() {
    let db = ioc().await;
    let before = time(&db, "T");
    process(&db, "CO").await;
    assert_ne!(time(&db, "T"), before);
    assert_eq!(time(&db, "CO"), before);
}

#[epics_macros_rs::epics_test]
async fn a_completing_pass_stamps_after_its_output() {
    let db = ioc().await;
    for (rec, target) in [("SCD", "T"), ("ACD", "T"), ("LSD", "TL")] {
        let before = time(&db, target);
        process(&db, rec).await;
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while time(&db, target) == before || db.get_record(rec).unwrap().read().is_processing()
            {
                epics_base_rs::runtime::task::sleep(Duration::from_millis(2)).await;
            }
        })
        .await
        .unwrap_or_else(|_| panic!("{rec} never put {target}"));
        assert_eq!(time(&db, rec), time(&db, target), "{rec}");
    }
}

#[epics_macros_rs::epics_test]
async fn a_pass_that_arms_odly_leaves_time() {
    let db = ioc().await;
    for (rec, stamps) in [("SCH", false), ("ACH", false), ("COH", true)] {
        let before = time(&db, rec);
        process(&db, rec).await;
        assert!(db.get_record(rec).unwrap().read().is_processing(), "{rec}");
        assert_eq!(time(&db, rec) != before, stamps, "{rec}");
    }
}

#[epics_macros_rs::epics_test]
async fn a_failed_put_does_not_skip_the_stamp() {
    let db = ioc().await;
    for rec in ["SCF", "BUF"] {
        let before = time(&db, rec);
        process(&db, rec).await;
        assert_ne!(time(&db, rec), before, "{rec}");
    }
}

/// SOFT/INVALID of the link walk (`fanoutRecord.c:112`) is raised ahead of
/// the TSEL read's LINK/INVALID, so it holds the tie.
#[epics_macros_rs::epics_test]
async fn a_bad_seln_outranks_a_failed_tsel() {
    let db = ioc().await;
    process(&db, "FOS").await;
    assert_eq!(stat(&db, "FOS"), 15.0, "SOFT");
}
