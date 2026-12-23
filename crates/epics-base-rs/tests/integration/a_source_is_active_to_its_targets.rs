//! `processTarget` holds `psrc->pact` while the target runs
//! (`dbDbLink.c:457`, `:514`), whoever calls it: a `recGblFwdLink` made
//! outside a process, as swait's `notifyCallback` makes it
//! (`swaitRecord.c:378-386`), never comes back to the record it is made for.
//!
//! softIoc on `W`, one `dbpf W.PROC 1`: `W` 1, `W.LCNT` 1.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::swait::SwaitRecord;
use epics_base_rs::types::EpicsValue;

async fn ioc(records: &str) -> Arc<PvDatabase> {
    let ioc = IocBuilder::new()
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .db_string(records, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await);
    db
}

fn num(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

#[epics_macros_rs::epics_test]
async fn a_record_that_forwards_to_itself_runs_once() {
    let db = ioc(r#"record(ao, "OUT") {}
           record(swait, "W") { field(INAN, "W") field(CALC, "A+1") field(OUTN, "OUT")
                                field(OOPT, "Every Time") field(FLNK, "W") }"#)
    .await;
    crate::autosave_pass::until_seen("links up", || {
        ["W.INAV", "W.OUTV"].iter().all(|pv| num(&db, pv) == 0.0)
    })
    .await;
    db.put_record_field_from_ca_no_notify("W", "PROC", EpicsValue::Double(1.0))
        .await
        .unwrap();
    crate::autosave_pass::until_seen("refused", || num(&db, "W.LCNT") == 1.0).await;
    assert_eq!((num(&db, "W"), num(&db, "W.RPRO")), (1.0, 0.0));
}

#[epics_macros_rs::epics_test]
async fn a_chain_back_to_its_source_ends_there() {
    let db = ioc(
        r#"record(calc, "S") { field(CALC, "VAL+1") field(FLNK, "T") }
           record(calc, "T") { field(CALC, "VAL+1") field(FLNK, "S") }"#,
    )
    .await;
    for runs in [1.0, 2.0] {
        db.async_handle().with_held("S", |held| held.fwd_link());
        assert_eq!((num(&db, "S"), num(&db, "T")), (0.0, runs));
    }
    db.put_record_field_from_ca_no_notify("S", "PROC", EpicsValue::Double(1.0))
        .await
        .unwrap();
    assert_eq!((num(&db, "S"), num(&db, "T")), (1.0, 3.0), "idle again");
}
