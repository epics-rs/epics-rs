//! A link field only a contributed `.dbd` declares is a link by name before
//! any record support for its type is registered: C's `dbFldDes` comes from
//! `dbLoadDatabase`, so lock sets and `iocInit`'s link open see it for a
//! record however it was created.

use epics_base_rs::server::record::{ContributedDbd, FieldDesc, register_contributed_dbd};
use epics_base_rs::types::{DbFieldType, DbfCode, DbfLinkClass, dbf_link_class};

const TYPE: &str = "contribLinked";

static FIELDS: [FieldDesc; 1] = [FieldDesc {
    declared_dbf: DbfCode::Inlink,
    ..FieldDesc::new("INP", DbFieldType::String, false)
}];

static DBD: ContributedDbd = ContributedDbd {
    record_types: &[TYPE],
    record_declaration_order: |t| (t == TYPE).then_some(&["NAME", "INP"]),
    record_fields: |t| (t == TYPE).then_some(&FIELDS),
    record_no_prompt: |t| (t == TYPE).then_some(0),
    menus: &[],
};

#[test]
fn a_type_with_no_factory_answers_its_link_class() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    register_contributed_dbd(&DBD);
    assert_eq!(dbf_link_class(TYPE, "INP"), Some(DbfLinkClass::InLink));
}
