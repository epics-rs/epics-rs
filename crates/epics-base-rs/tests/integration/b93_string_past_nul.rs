//! C `dbPutString` measures a DBF_STRING value with `strlen` and `strncpy`s
//! it (dbStaticLib.c:2589-2592), so both stop at the first NUL. A `.db` value
//! reaches it after `dbTranslateEscape` turns `\x00` into a NUL
//! (dbLexRoutines.c:1398-1405), and a boot restore after
//! `epicsStrnRawFromEscaped` turns `\000` into one (dbrestore.c:222-268).

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::types::EpicsValue;

fn desc(db: &PvDatabase, name: &str) -> String {
    match db.get_pv(name).unwrap() {
        EpicsValue::String(s) => s.as_bytes().escape_ascii().to_string(),
        other => panic!("expected String, got {other:?}"),
    }
}

/// A value whose bytes reach the field size but whose C string does not
/// fits, and stores up to its NUL.
#[epics_macros_rs::epics_test]
async fn b93_a_static_put_measures_a_string_up_to_its_nul() {
    let db = PvDatabase::new();
    db.add_record("A1", Box::new(AoRecord::new(0.0)))
        .await
        .unwrap();
    let text = format!("ab\0{}", "x".repeat(40));
    let put = db.put_pv_static("A1.DESC", &*text).await;
    assert_eq!(
        (put.map_err(|e| e.to_string()), desc(&db, "A1.DESC")),
        (Ok(()), "ab".to_string())
    );
}

/// A static put stores no byte past the NUL.
#[epics_macros_rs::epics_test]
async fn b93_a_static_put_stores_a_string_up_to_its_nul() {
    let db = PvDatabase::new();
    db.add_record("A1", Box::new(AoRecord::new(0.0)))
        .await
        .unwrap();
    let put = db.put_pv_static("A1.DESC", "ab\0cd").await;
    assert_eq!(
        (put.map_err(|e| e.to_string()), desc(&db, "A1.DESC")),
        (Ok(()), "ab".to_string())
    );
}

/// A `.db` value's `\x00` ends the string the loader stores.
#[epics_macros_rs::epics_test]
async fn b93_a_db_value_stores_up_to_its_escaped_nul() {
    let text = r#"record(ao, "A1") { field(DESC, "ab\x00cd") }"#;
    let built = epics_base_rs::server::ioc_builder::IocBuilder::new()
        .db_string(text, &std::collections::HashMap::new())
        .expect("parse")
        .build()
        .await;
    let db = match built {
        Ok(built) => built.0,
        Err(e) => panic!("load: {e}"),
    };
    assert_eq!(desc(&db, "A1.DESC"), "ab");
}
