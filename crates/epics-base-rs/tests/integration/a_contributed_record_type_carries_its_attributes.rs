//! A record type only a contributed `.dbd` declares is in C's
//! `recordTypeList` from `dbLoadDatabase` alone, so `dbDumpField` prints its
//! `Attribute:` block (`dbStaticLib.c:3416-3423`) and `dbPutAttribute` finds
//! it before any record support for it is registered.

use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::record::{ContributedDbd, FieldDesc, register_contributed_dbd};

const TYPE: &str = "contribOnly";

fn declaration_order(record_type: &str) -> Option<&'static [&'static str]> {
    (record_type == TYPE).then_some(&["NAME", "DESC", "VAL"])
}

fn fields(record_type: &str) -> Option<&'static [FieldDesc]> {
    (record_type == TYPE).then_some(&[])
}

fn no_prompt(record_type: &str) -> Option<u16> {
    (record_type == TYPE).then_some(0)
}

static DBD: ContributedDbd = ContributedDbd {
    record_types: &[TYPE],
    record_declaration_order: declaration_order,
    record_fields: fields,
    record_no_prompt: no_prompt,
    menus: &[],
};

fn run(db: &Arc<PvDatabase>, line: &str) -> String {
    let out = tempfile::NamedTempFile::new().unwrap();
    let line = format!("{line} > \"{}\"", out.path().display());
    let bridge = epics_base_rs::runtime::task::BlockingBridge::capture();
    let shell_db = Arc::clone(db);
    std::thread::spawn(move || IocShell::new(shell_db, bridge).execute_line(line))
        .join()
        .unwrap()
        .unwrap();
    std::fs::read_to_string(out.path()).unwrap()
}

#[epics_macros_rs::epics_test]
async fn a_type_with_no_factory_dumps_its_attributes() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    register_contributed_dbd(&DBD);
    let db = Arc::new(PvDatabase::new());
    assert_eq!(
        run(&db, &format!("dbDumpField pdbbase {TYPE} NOFIELD")),
        format!(
            "recordtype({TYPE}) \n\
             Attribute: name RTYP value {TYPE}\n\
             Attribute: name VERS value none specified\n"
        )
    );
    run(&db, &format!("dbPutAttribute {TYPE} ADDED x"));
    assert_eq!(
        run(&db, &format!("dbDumpField pdbbase {TYPE} NOFIELD")),
        format!(
            "recordtype({TYPE}) \n\
             Attribute: name ADDED value x\n\
             Attribute: name RTYP value {TYPE}\n\
             Attribute: name VERS value none specified\n"
        )
    );
}
