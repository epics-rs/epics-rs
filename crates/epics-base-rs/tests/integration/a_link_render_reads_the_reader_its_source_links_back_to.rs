//! A `DBR_STRING` DB link read renders a link-backed source at its link's
//! precision (`calcRecord.c:184-203`, `dbDbLink.c:316-329`). When that link
//! leads back to the reader, C's `dbScanLock` re-enters the lock set the
//! reader's cycle already holds (`dbDbLink.c:253`) and reads the reader's
//! precision; the cycle is the reader's, so the read goes through its own
//! view.

use std::collections::HashMap;

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{EpicsValue, PvString};

const DB: &str = r#"
record(calc, "T") { field(INPA, "R.HOPR") field(CALC, "A") }
record(waveform, "R") {
    field(FTVL, "STRING") field(NELM, "1") field(INP, "T.A NPP")
    field(PREC, "2") field(HOPR, "1.5")
}
record(calc, "TA") { field(INPA, "AS.B") field(CALC, "A") }
record(aSub, "AS") {
    field(INPA, "TA.A NPP") field(FTA, "STRING") field(NOA, "1")
    field(FTB, "DOUBLE") field(PREC, "2")
}
"#;

async fn process(db: &PvDatabase, rec: &str) {
    db.process_record_with_links(rec, &mut ProcStack::new())
        .await
        .unwrap();
}

#[epics_macros_rs::epics_test]
async fn a_link_render_reads_the_reader_its_source_links_back_to() {
    let (db, _) = IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    for rec in ["T", "R", "TA", "AS"] {
        process(&db, rec).await;
    }
    let first = |pv: &str| match db.get_pv(pv).unwrap() {
        EpicsValue::StringArray(a) => a.first().map(PvString::to_string),
        EpicsValue::String(s) => Some(s.to_string()),
        other => panic!("{pv} is {other:?}"),
    };
    // The soft INP read, and a multi-input read.
    assert_eq!(first("R.VAL").as_deref(), Some("1.50"));
    assert_eq!(first("AS.A").as_deref(), Some("0.00"));
}
