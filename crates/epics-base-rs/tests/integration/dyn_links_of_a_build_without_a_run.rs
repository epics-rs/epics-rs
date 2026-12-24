//! C's `recDynLink` tasks serve no command before `iocRun`
//! (`recDynLink.c:830,930`). A database whose build no `iocRun` follows
//! serves them from the build's end, and one whose build fails does too.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::error::CaError;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::db_server::{DbServer, db_register_server, server_init};
use epics_base_rs::server::ioc_app::ServerInitArgs;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::swait::SwaitRecord;
use epics_base_rs::types::EpicsValue;

const DB: &str = r#"
record(ao, "IN") { field(VAL, "4") }
record(ao, "T") { }
record(swait, "W") { field(CALC, "A+1") field(INAN, "IN") field(OUTN, "T") }
"#;

fn builder() -> IocBuilder {
    IocBuilder::new()
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .db_string(DB, &HashMap::new())
        .unwrap()
}

fn num(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn wait_for(db: &PvDatabase, pv: &str, value: f64) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while num(db, pv) != value {
        assert!(
            Instant::now() < deadline,
            "{pv} is {}, not {value}",
            num(db, pv)
        );
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

async fn put(db: &PvDatabase, record: &str, field: &str, value: EpicsValue) {
    db.put_record_field_from_ca(record, field, value)
        .await
        .unwrap();
}

/// Process `record`, once its links are up, until its value is in `target`:
/// a pass ahead of the input's first value has none to put.
async fn puts(db: &PvDatabase, record: &str, target: &str) {
    wait_for(db, &format!("{record}.INAV"), 0.0).await;
    wait_for(db, &format!("{record}.OUTV"), 0.0).await;
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while num(db, target) != 5.0 {
        assert!(Instant::now() < deadline, "{target} is {}", num(db, target));
        put(db, record, "PROC", EpicsValue::Double(1.0)).await;
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

#[epics_macros_rs::epics_test]
async fn a_pass_right_after_the_build_reads_and_puts() {
    let (db, _) = builder().build().await.unwrap();
    put(&db, "W", "PROC", EpicsValue::Double(1.0)).await;
    assert_eq!(num(&db, "W"), 5.0);
    wait_for(&db, "T", 5.0).await;
}

#[epics_macros_rs::epics_test]
async fn a_record_added_after_the_build_opens_its_links() {
    let (db, _) = builder().build().await.unwrap();
    db.add_record("W2", Box::new(SwaitRecord::default()))
        .await
        .unwrap();
    for (field, text) in [("CALC", "A+1"), ("INAN", "IN"), ("OUTN", "T")] {
        put(&db, "W2", field, EpicsValue::String(text.into())).await;
    }
    puts(&db, "W2", "T").await;
}

/// The hold is a database's own: another one's build neither ends it nor
/// takes part in it.
#[epics_macros_rs::epics_test]
async fn only_the_database_an_ioc_run_follows_waits_for_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = builder().build_ioc().await.unwrap();
    let (other, _) = builder().build().await.unwrap();
    puts(&other, "W", "T").await;
    let db = ioc.database().clone();
    // absence-window: a link that does not wait for the run opens within it.
    let deadline = epics_base_rs::runtime::time::deadline_from_now(Duration::from_millis(200));
    while num(&db, "W.INAV") != 0.0 && Instant::now() < deadline {
        epics_base_rs::runtime::task::sleep(Duration::from_millis(1)).await;
    }
    assert_eq!(num(&db, "W.INAV"), 1.0, "open before iocRun");
    assert!(ioc.run().await);
    puts(&db, "W", "T").await;
}

/// The database of an `iocBuild` that fails still serves its links.
async fn a_failed_build_ends_the_hold(builder: IocBuilder) {
    let db = Arc::new(PvDatabase::new());
    let failed = builder.with_database(db.clone()).build_ioc().await;
    assert!(failed.is_err());
    puts(&db, "W", "T").await;
}

#[epics_macros_rs::epics_test]
async fn a_failed_as_init_ends_the_hold() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    a_failed_build_ends_the_hold(builder().as_set_filename("/no/such/directory/nope.acf")).await;
}

#[epics_macros_rs::epics_test]
async fn a_failed_server_init_ends_the_hold() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    assert!(db_register_server(DbServer {
        name: "probe",
        report: None,
        client: None,
        init: Some(server_init(|_args: ServerInitArgs| async {
            Err::<(), _>(CaError::InvalidValue("probe: port held".into()))
        })),
    }));
    a_failed_build_ends_the_hold(builder()).await;
}
