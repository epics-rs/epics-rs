//! A field a contributed `.dbd` declares resolves for C `dbNameToAddr` even
//! when the record serves no value for it, so a read fails in `dbGet` with
//! `S_db_badDbrtype` rather than as a name that does not exist.

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::record::{ContributedDbd, FieldDesc, Record, register_contributed_dbd};
use epics_base_rs::types::{DbFieldType, EpicsValue};

const TYPE: &str = "contribPriv";

static FIELDS: [FieldDesc; 1] = [FieldDesc::new("VAL", DbFieldType::Double, false)];

static DBD: ContributedDbd = ContributedDbd {
    record_types: &[TYPE],
    record_declaration_order: |t| (t == TYPE).then_some(&["NAME", "VAL", "PRIV"]),
    record_fields: |t| (t == TYPE).then_some(&FIELDS),
    record_no_prompt: |t| (t == TYPE).then_some(0),
    menus: &[],
};

struct PrivRecord;

impl Record for PrivRecord {
    fn record_type(&self) -> &'static str {
        TYPE
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        (name == "VAL").then_some(EpicsValue::Double(0.0))
    }
    fn put_field(&mut self, _name: &str, _value: EpicsValue) -> CaResult<()> {
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        &FIELDS
    }
    fn declared_noaccess_fields(&self) -> &'static [&'static str] {
        &["PRIV"]
    }
}

#[epics_macros_rs::epics_test]
async fn a_declared_field_with_no_value_is_a_bad_type_not_a_missing_channel() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    register_contributed_dbd(&DBD);
    let db = PvDatabase::new();
    db.add_record("C:PRIV", Box::new(PrivRecord)).await.unwrap();
    assert!(
        matches!(db.get_pv("C:PRIV.PRIV"), Err(CaError::BadDbrType(_))),
        "{:?}",
        db.get_pv("C:PRIV.PRIV")
    );
    assert!(matches!(
        db.get_pv("C:PRIV.NOSUCH"),
        Err(CaError::ChannelNotFound(_))
    ));
}
