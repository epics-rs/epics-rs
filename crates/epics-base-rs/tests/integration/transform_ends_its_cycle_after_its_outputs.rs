//! `transformRecord.c:608` puts the outputs and `:615-621` stamps, checks the
//! alarms, monitors and forwards after them; the pass that an INVALID input
//! ends early (`:554-560`) puts nothing and stamps all the same.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::AlarmSeverity;
use epics_base_rs::server::records::transform::TransformRecord;
use epics_base_rs::types::WallTime;

const DB: &str = r#"
record(calc, "T") { field(CALC, "A") }
record(ao, "UNDEFINED") {}
record(transform, "X") {
    field(CLCA, "A+1") field(OUTA, "T.A PP") field(TSEL, "T.TIME")
}
record(transform, "I") {
    field(CLCA, "A+1") field(OUTA, "T.A PP") field(TSEL, "T.TIME")
    field(INPB, "UNDEFINED MS") field(IVLA, "Do Nothing")
}
"#;

async fn ioc() -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .register_record_type("transform", || Box::new(TransformRecord::new()))
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db
}

async fn process(db: &PvDatabase, rec: &str) {
    db.process_record_with_links(rec, &mut ProcStack::new())
        .await
        .unwrap();
}

fn time(db: &PvDatabase, rec: &str) -> WallTime {
    db.get_record(rec).unwrap().read().common.time
}

#[epics_macros_rs::epics_test]
async fn the_stamp_sees_what_the_outputs_did() {
    let db = ioc().await;
    process(&db, "X").await;
    assert_eq!(time(&db, "X"), time(&db, "T"));
}

#[epics_macros_rs::epics_test]
async fn a_pass_ended_by_its_input_stamps_and_puts_nothing() {
    let db = ioc().await;
    process(&db, "T").await;
    let before = time(&db, "T");
    process(&db, "I").await;
    assert_eq!(time(&db, "T"), before, "OUTA is not put");
    assert_eq!(time(&db, "I"), before);
    let cell = db.get_record("I").unwrap();
    assert_eq!(cell.read().common.sevr, AlarmSeverity::Invalid);
}
