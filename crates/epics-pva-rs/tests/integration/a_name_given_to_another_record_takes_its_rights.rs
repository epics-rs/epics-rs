//! The rights a client has under a name are those of what the name leads to
//! now: a server keeps none it found while the name led to something else.

use std::sync::Arc;

use epics_base_rs::server::access_security::{parse_acf, serve_acf};
use epics_base_rs::server::database::{PvDatabase, RecordLoad};
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::server::native_source::PvDatabaseSource;
use epics_pva_rs::server_native::ChannelSource;

const ACF: &str = "ASG(DEFAULT) { RULE(1,READ) }
    ASG(OPEN) { RULE(1,WRITE) }
    ASG(SHUT) { RULE(1,NONE) }";

async fn served() -> (Arc<PvDatabase>, PvDatabaseSource) {
    let db = Arc::new(PvDatabase::new());
    serve_acf(&db, Some(parse_acf(ACF).unwrap()));
    let source = PvDatabaseSource::new(db.clone());
    (db, source)
}

async fn add(db: &PvDatabase, name: &str, asg: &str) {
    let record = epics_base_rs::server::db_loader::create_record("ai").unwrap();
    let asg = vec![("ASG".to_string(), EpicsValue::String(asg.into()))];
    db.add_loaded_record(name, record, RecordLoad::from_common_fields(asg))
        .await
        .unwrap();
}

/// Whether `source` lets a client read and write `name`.
async fn rights(source: &PvDatabaseSource, name: &str) -> (bool, bool) {
    let checked = source.access().check(name, "h", "u", "ca", "").await;
    (checked.allows_read(), checked.allows_write())
}

const DEFAULT: (bool, bool) = (true, false);
const OPEN: (bool, bool) = (true, true);
const SHUT: (bool, bool) = (false, false);

#[epics_macros_rs::epics_test]
async fn a_record_put_in_place_of_another() {
    let (db, source) = served().await;
    add(&db, "R", "OPEN").await;
    assert_eq!(rights(&source, "R").await, OPEN);

    assert!(db.remove_record("R").await);
    assert_eq!(rights(&source, "R").await, DEFAULT);
    add(&db, "R", "SHUT").await;

    assert_eq!(rights(&source, "R").await, SHUT);
}

#[epics_macros_rs::epics_test]
async fn a_record_put_in_place_of_an_alias() {
    let (db, source) = served().await;
    add(&db, "R", "OPEN").await;
    db.add_alias("AL", "R").await.unwrap();
    assert_eq!(rights(&source, "AL").await, OPEN);

    assert!(db.remove_record("AL").await);
    add(&db, "AL", "SHUT").await;

    assert_eq!(rights(&source, "AL").await, SHUT);
    assert_eq!(rights(&source, "R").await, OPEN);
}

#[epics_macros_rs::epics_test]
async fn an_alias_led_to_another_record() {
    let (db, source) = served().await;
    add(&db, "R", "OPEN").await;
    add(&db, "S", "SHUT").await;
    db.add_alias("AL", "R").await.unwrap();
    assert_eq!(rights(&source, "AL").await, OPEN);

    assert!(db.remove_record("AL").await);
    db.add_alias("AL", "S").await.unwrap();

    assert_eq!(rights(&source, "AL").await, SHUT);
}

#[epics_macros_rs::epics_test]
async fn a_pv_in_place_of_a_record_s_field() {
    let (db, source) = served().await;
    add(&db, "R", "SHUT").await;
    assert_eq!(rights(&source, "R.DESC").await, SHUT);

    db.add_pv("R.DESC", EpicsValue::Double(1.0)).await.unwrap();
    assert_eq!(rights(&source, "R.DESC").await, DEFAULT);
    assert!(db.remove_simple_pv("R.DESC").await.is_some());

    assert_eq!(rights(&source, "R.DESC").await, SHUT);
}
