//! A string put to the DTYP of a record type with no device support is
//! refused by `cvt_st_device` (`dbFastLinkConv.c:330-348`: no menu, no
//! choice), and `cvt_device_st` reads that DTYP back as "" (`:1615-1618`).
//! softIoc R7.0.10.1 on `calc C`, `stringout SO` (OUT `C.DTYP`):
//!
//! ```text
//! dbgf C.DTYP         DBF_STRING:         ""
//! dbpf C.DTYP Bogus   recGblDbaddrError: dbFastLinkConv(cvt_st_device) Illegal choice PV: C.DTYP
//! dbpf C.DTYP 0       recGblDbaddrError: dbFastLinkConv(cvt_st_device) Illegal choice PV: C.DTYP
//! dbpf SO Bogus       the same line, then SO LINK/INVALID
//! dbpf SO 0           the same line
//! ```
//!
//! Unix only: the `dbgf` rendering asserted is the process console.

#![cfg(unix)]

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::runtime::log::ErrlogCapture;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::types::EpicsValue;

const DB: &str = r#"
record(calc, "C") {}
record(stringout, "SO") { field(OUT, "C.DTYP") }
"#;

const LINE: &str = "recGblDbaddrError: dbFastLinkConv(cvt_st_device) Illegal choice PV: C.DTYP";

#[epics_macros_rs::epics_test]
async fn a_dtyp_with_no_device_menu_refuses_every_string() {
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
    let mut errlog = ErrlogCapture::start();
    let mut heard = move || {
        errlog
            .take()
            .iter()
            .map(|m| m.trim_end().to_string())
            .filter(|m| m.starts_with("recGbl"))
            .collect::<Vec<String>>()
    };
    heard();
    for put in ["Bogus", "0"] {
        let refused = db
            .put_record_field_from_ca("C", "DTYP", EpicsValue::String(put.into()))
            .await;
        assert!(refused.is_err(), "CA {put}: {refused:?}");
        assert_eq!(heard(), [LINE], "CA {put}");

        db.put_record_field_from_ca("SO", "VAL", EpicsValue::String(put.into()))
            .await
            .unwrap();
        assert_eq!(heard(), [LINE], "link {put}");
        let num = |f: &str| db.get_pv(format!("SO.{f}")).unwrap().to_f64();
        assert_eq!(
            [num("STAT"), num("SEVR")],
            [Some(14.0), Some(3.0)],
            "link {put}"
        );
    }
}

fn strip_ansi(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut rest = s;
    while let Some(at) = rest.find('\x1b') {
        out.push_str(&rest[..at]);
        rest = match rest[at..].find('m') {
            Some(end) => &rest[at + end + 1..],
            None => "",
        };
    }
    out.push_str(rest);
    out
}

/// What the shell printed on stdout running `lines` after the load.
fn console(lines: &str) -> String {
    let dir = tempfile::tempdir().expect("tempdir");
    std::fs::write(dir.path().join("t.db"), DB).expect("write the .db");
    let script = dir.path().join("t.cmd");
    std::fs::write(
        &script,
        format!("dbLoadRecords(\"t.db\")\niocInit\n{lines}"),
    )
    .expect("write the script");

    // SAFETY: each caller's process runs this once, before any thread but libtest's waiting one.
    unsafe { own_process::set_in_own_process("EPICS_DB_INCLUDE_PATH", dir.path()) };
    let out_sink = own_process::FdCapture::new(1);
    let db = Arc::new(PvDatabase::new());
    let bridge = epics_base_rs::runtime::task::BlockingBridge::capture();
    let path = script.display().to_string();
    let ran = std::thread::spawn(move || IocShell::new(db, bridge).execute_script(&path)).join();
    let stdout = out_sink.finish();
    assert!(ran.is_ok(), "the shell panicked");
    strip_ansi(&stdout)
}

#[epics_macros_rs::epics_test]
async fn a_dtyp_with_no_device_menu_reads_empty() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let out = console("dbgf C.DTYP\n");
    let want = "dbgf C.DTYP\nDBF_STRING:         \"\"        \n";
    assert!(out.contains(want), "dbgf C.DTYP:\n{out}");
}
