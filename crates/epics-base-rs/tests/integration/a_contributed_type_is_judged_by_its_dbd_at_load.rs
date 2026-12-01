//! A `.db` record of a type a contributed `.dbd` declares is judged against
//! that declaration, as C's `dbRecordHead` / `dbPutString` judge it against
//! `pdbbase` (`dbLexRoutines.c:1160-1166`, `dbStaticLib.c:2646-2650`).

use std::collections::HashMap;

use epics_base_rs::error::CaResult;
use epics_base_rs::server::db_loader::{apply_fields, create_record, parse_db};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{ContributedDbd, FieldDesc, Record, register_contributed_dbd};
use epics_base_rs::types::{DbFieldType, EpicsValue};

const TYPE: &str = "contribL";

static FIELDS: [FieldDesc; 1] = [FieldDesc::new("VAL", DbFieldType::Double, false)];

/// `PRIV` is a `DBF_NOACCESS` internal: declared, carried by no row.
static DBD: ContributedDbd = ContributedDbd {
    record_types: &[TYPE],
    record_declaration_order: |t| (t == TYPE).then_some(&["NAME", "VAL", "PRIV"]),
    record_fields: |t| (t == TYPE).then_some(&FIELDS),
    record_no_prompt: |t| (t == TYPE).then_some(0),
    menus: &[],
};

struct ContribRecord;

impl Record for ContribRecord {
    fn record_type(&self) -> &'static str {
        TYPE
    }
    fn get_field(&self, _name: &str) -> Option<EpicsValue> {
        None
    }
    fn put_field(&mut self, _name: &str, _value: EpicsValue) -> CaResult<()> {
        Ok(())
    }
}

/// The type is declared, so what is missing is its support, not the type.
#[epics_macros_rs::epics_test]
async fn a_declared_type_with_no_support_is_named_unregistered() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    register_contributed_dbd(&DBD);
    let Err(err) = create_record(TYPE) else {
        panic!("{TYPE} has no factory");
    };
    assert!(
        err.to_string()
            .contains(&format!("register_record_type(\"{TYPE}\"")),
        "{err}"
    );
}

#[epics_macros_rs::epics_test]
async fn a_contributed_noaccess_field_is_refused_from_a_db_file() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    register_contributed_dbd(&DBD);
    let apply = |field: &str| {
        let defs = parse_db(
            &format!(r#"record({TYPE}, "R") {{ field({field}, "1") }}"#),
            &HashMap::new(),
        )
        .unwrap();
        let mut record: Box<dyn Record> = Box::new(ContribRecord);
        apply_fields(&mut record, &defs[0].fields, &mut Vec::new()).map_err(|e| e.to_string())
    };
    let refused = apply("PRIV").expect_err("PRIV is DBF_NOACCESS");
    assert!(refused.contains("DBF_NOACCESS"), "{refused}");
    assert_eq!(apply("VAL"), Ok(()));

    let load = IocBuilder::new()
        .register_record_type(TYPE, || Box::new(ContribRecord))
        .db_string(
            &format!(r#"record({TYPE}, "R") {{ field(PRIV, "1") }}"#),
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await;
    assert!(load.is_err(), "the load kept R.PRIV");
}
