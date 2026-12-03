//! A record type a contributed `.dbd` declares is in C's `recordTypeList`
//! (epid in a softIoc that loaded `stdSupport.dbd`), so `dbnr 1` prints its
//! row whether or not it has records (`dbTest.c:224-233`) and `dbl` walks its
//! records where the type sits in that list (`dbTest.c:174-193`).

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::error::CaResult;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::record::{ContributedDbd, Record, register_contributed_dbd};
use epics_base_rs::types::EpicsValue;

/// Between base's `compress` and `dfanout` in `strcmp` order.
const TYPE: &str = "contribT";

static DBD: ContributedDbd = ContributedDbd {
    record_types: &[TYPE],
    record_declaration_order: |t| (t == TYPE).then_some(&["NAME", "VAL"]),
    record_fields: |t| (t == TYPE).then_some(&[]),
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

async fn ioc(db: &str) -> Arc<PvDatabase> {
    IocBuilder::new()
        .register_record_type(TYPE, || Box::new(ContribRecord))
        .db_string(db, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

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
async fn dbnr_1_lists_a_contributed_type_with_no_records_in_its_place() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    register_contributed_dbd(&DBD);
    let db = ioc("").await;
    let out = run(&db, "dbnr 1");
    let rows = [
        "     0        0    compress",
        format!("     0        0    {TYPE}").as_str(),
        "     0        0    dfanout",
    ]
    .join("\n");
    assert!(out.contains(&rows), "{out}");
}

#[epics_macros_rs::epics_test]
async fn dbl_walks_a_contributed_type_s_records_in_its_place() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    register_contributed_dbd(&DBD);
    let db = ioc(&format!(
        r#"
record(event, "EV") {{}}
record({TYPE}, "TT") {{}}
record(calc, "CA") {{}}
"#
    ))
    .await;
    assert_eq!(run(&db, "dbl"), "CA\nTT\nEV\n");
}
