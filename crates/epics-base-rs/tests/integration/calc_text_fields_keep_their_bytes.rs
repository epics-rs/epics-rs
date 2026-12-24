//! CALC, OCAL, CLCx and CMTx are `char` arrays in C, which `dbPut` fills and
//! `postfix()` reads byte by byte: a byte that is no UTF-8 stays that byte in
//! the field, in a string literal and in a macro name.

use std::sync::Arc;

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::acalcout::AcalcoutRecord;
use epics_base_rs::server::records::scalcout::ScalcoutRecord;
use epics_base_rs::server::records::swait::SwaitRecord;
use epics_base_rs::server::records::transform::TransformRecord;
use epics_base_rs::types::{EpicsValue, PvString};

const DB: &str = r#"
record(calc, "C") {}
record(calcout, "CO") {}
record(scalcout, "S") { field(AA, "25") }
record(acalcout, "A") {}
record(swait, "W") {}
record(transform, "T") { field(COPT, "Always") field(A, "3") field(B, "5") }
"#;

async fn build() -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .register_record_type("acalcout", || Box::new(AcalcoutRecord::default()))
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .register_record_type("transform", || Box::new(TransformRecord::default()))
        .db_string(DB, &Default::default())
        .unwrap()
        .build()
        .await
        .unwrap();
    db
}

async fn put(db: &PvDatabase, record: &str, field: &str, text: &[u8]) -> bool {
    let value = EpicsValue::String(PvString::from_bytes(text));
    db.put_record_field_from_ca_no_notify(record, field, value)
        .await
        .is_ok()
}

async fn process(db: &PvDatabase, record: &str) {
    db.process_record_with_links(record, &mut ProcStack::new())
        .await
        .unwrap();
}

fn text(db: &PvDatabase, pv: &str) -> PvString {
    match db.get_pv(pv).unwrap() {
        EpicsValue::String(s) => s,
        other => panic!("{pv} is {other:?}"),
    }
}

#[epics_macros_rs::epics_test]
async fn a_byte_that_is_no_utf8_reads_back_as_put() {
    let db = build().await;
    for (record, field) in [
        ("C", "CALC"),
        ("CO", "CALC"),
        ("CO", "OCAL"),
        ("S", "CALC"),
        ("S", "OCAL"),
        ("A", "CALC"),
        ("A", "OCAL"),
        ("W", "CALC"),
        ("T", "CLCB"),
        ("T", "CMTB"),
    ] {
        let stored = put(&db, record, field, b"\"\xb0C\"").await;
        // calc alone refuses an expression it cannot compile, once stored.
        assert_eq!(stored, record != "C", "{record}.{field}");
        assert_eq!(
            text(&db, &format!("{record}.{field}")).as_bytes(),
            b"\"\xb0C\"",
            "{record}.{field}"
        );
    }
}

#[epics_macros_rs::epics_test]
async fn a_string_literal_keeps_its_bytes() {
    let db = build().await;
    assert!(put(&db, "S", "CALC", b"AA+\"\xb0C\"").await);
    assert_eq!(text(&db, "S.SVAL").as_bytes(), b"25\xb0C");
    assert!(put(&db, "T", "CLCB", b"LEN(\"\xb0C\")").await);
    process(&db, "T").await;
    assert_eq!(db.get_pv("T.B").unwrap(), EpicsValue::Double(2.0));
}

#[epics_macros_rs::epics_test]
async fn a_macro_name_keeps_its_bytes() {
    let db = build().await;
    assert!(put(&db, "T", "CMTA", b"$\xb0").await);
    assert!(put(&db, "T", "CMTB", b"$\xb1").await);
    assert!(put(&db, "T", "CLCC", b"$\xb1*2").await);
    process(&db, "T").await;
    assert_eq!(db.get_pv("T.C").unwrap(), EpicsValue::Double(10.0));
}
