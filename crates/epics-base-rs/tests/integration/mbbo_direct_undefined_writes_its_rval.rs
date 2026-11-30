//! An undefined mbboDirect takes `else if (prec->udf) goto CONTINUE` past
//! `convert` (mbboDirectRecord.c:190-192), so a Raw Soft Channel record loaded
//! with `field(RVAL,"5")` and no VAL writes 5 and keeps RVAL 5. softIoc R7.0.10:
//! `dbpf M.PROC 1` reads RVAL 5, SINK 5; after `dbpf M.VAL 3`, RVAL 3, SINK 3.

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use std::collections::HashMap;

async fn caput(db: &PvDatabase, rec: &str, field: &str, text: &str) {
    db.put_record_field_from_ca(rec, field, EpicsValue::String(text.into()))
        .await
        .unwrap();
}

fn field(db: &PvDatabase, rec: &str, field: &str) -> Option<EpicsValue> {
    db.get_record(rec).unwrap().read().record.get_field(field)
}

#[epics_macros_rs::epics_test]
async fn an_undefined_mbbo_direct_writes_its_rval() {
    let (db, _) = IocBuilder::new()
        .db_string(
            r#"
record(mbboDirect, "M") { field(DTYP, "Raw Soft Channel") field(OUT, "SINK PP") field(RVAL, "5") }
record(longout, "SINK") {}
"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();

    caput(&db, "M", "PROC", "1").await;
    assert_eq!(
        (field(&db, "M", "RVAL"), field(&db, "SINK", "VAL")),
        (Some(EpicsValue::ULong(5)), Some(EpicsValue::Long(5))),
        "undefined: no convert, the loaded RVAL is written"
    );

    caput(&db, "M", "VAL", "3").await;
    assert_eq!(
        (field(&db, "M", "RVAL"), field(&db, "SINK", "VAL")),
        (Some(EpicsValue::ULong(3)), Some(EpicsValue::Long(3))),
        "defined: RVAL follows VAL"
    );
}
