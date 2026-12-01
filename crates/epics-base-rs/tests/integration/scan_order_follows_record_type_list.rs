//! A periodic scan walks same-`PHAS` records in C's `recordTypeList` order,
//! which is name order: an IOC loads its expanded `.dbd`, whose record types
//! `dbdExpand.pl` writes sorted (`DBD/Output.pm:61`). softIoc R7.0.10 on the
//! fixture below, stdout, one period:
//!
//! ```text
//! scan-1: dbProcess of 'X3'
//! scan-1: dbProcess of 'X2'
//! scan-1: dbProcess of 'X1'
//! scan-1: dbProcess of 'X4'
//! ```
//!
//! `aSub` sorts before `aai` and `ai`; `stdRecords.dbd` include order puts it
//! after both. The context is the scan thread's name, which differs, so the pin
//! is the order of the records the lines name.
//!
//! Unix only: what is asserted is the process stdout, reached by pointing fd 1
//! at a file and putting it back.

#![cfg(unix)]

use std::collections::HashMap;
use std::time::Duration;

use epics_base_rs::server::ioc_builder::IocBuilder;

const DB: &str = r#"
record(ai, "X1") { field(SCAN, "1 second") field(TPRO, "1") }
record(aai, "X2") { field(SCAN, "1 second") field(TPRO, "1") }
record(aSub, "X3") { field(SCAN, "1 second") field(TPRO, "1") }
record(ai, "X4") { field(SCAN, "1 second") field(TPRO, "1") }
"#;

const SOFTIOC: [&str; 4] = ["X3", "X2", "X1", "X4"];

#[epics_macros_rs::epics_test]
async fn same_phas_records_scan_in_record_type_list_order() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;

    let out_sink = own_process::FdCapture::new(1);
    let owner = epics_base_rs::server::scan::ScanOwner::start(db.clone());
    epics_base_rs::runtime::task::sleep(Duration::from_millis(1500)).await;
    drop(owner);
    let out = out_sink.finish();
    let scanned: Vec<&str> = out
        .lines()
        .filter_map(|l| l.split_once(": dbProcess of '")?.1.strip_suffix('\''))
        .collect();
    assert!(scanned.len() >= 4, "stdout was:\n{out}");
    assert_eq!(scanned[..4], SOFTIOC, "stdout was:\n{out}");
}
