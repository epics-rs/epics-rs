//! Every `alias(...)` goes through C `createAlias` (`dbLexRoutines.c:1451-1483`):
//! a name already aliasing the same record is silent, one aliasing another
//! record or naming a record is refused in its own words, and an alias of
//! an alias names the real record (`dbStaticLib.c:1675-1677`). Lines and
//! values are softIoc R7.0.10.1 (8f5015b66).
//!
//! Unix only: what is asserted is the process console.

#![cfg(unix)]

use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::iocsh::IocShell;

const DB: &str = r#"record(ai, "A") { alias("A2") }
record(ai, "B") { alias("A2") }
record(ai, "C") { alias("A") }
alias("A", "A2")
alias("B", "B")
alias("A2", "A3")
"#;

const WANT: &str = r#"ERROR: Alias 'A2' for record 'B' already aliases 'A'
ERROR:  at or before ')' in path "{dir}"  file "aw.db" line 2

 2 | record(ai, "B") { alias("A2") }

ERROR: Alias 'A' for record 'C' is already a record name.
ERROR: 
 3 | record(ai, "C") { alias("A") }

ERROR: Alias 'B' for record 'B' is already a record name.
ERROR: 
 5 | alias("B", "B")

ERROR: Failed to load 'aw.db'
"#;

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

#[epics_macros_rs::epics_test]
async fn alias_refusals_are_create_alias_s() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }

    let dir = tempfile::tempdir().expect("tempdir");
    std::fs::write(dir.path().join("aw.db"), DB).expect("write the .db");
    let db = Arc::new(PvDatabase::new());
    // SAFETY: nothing else in this test's process reads the env meanwhile.
    unsafe { own_process::set_in_own_process("EPICS_DB_INCLUDE_PATH", dir.path()) };
    let err_sink = own_process::FdCapture::new(2);
    let bridge = epics_base_rs::runtime::task::BlockingBridge::capture();
    let shell_db = Arc::clone(&db);
    let ran = std::thread::spawn(move || {
        IocShell::new(shell_db, bridge).execute_line("dbLoadRecords(\"aw.db\")")
    })
    .join();
    let stderr = err_sink.finish();
    ran.expect("the shell thread").ok();
    let err = strip_ansi(&stderr);
    let want = WANT.replace("{dir}", &dir.path().display().to_string());
    assert_eq!(err, want);

    // softIoc: `dbgf A3.NAME` is "A".
    assert_eq!(db.resolve_alias("A3").as_deref(), Some(&b"A"[..]));
    assert_eq!(db.resolve_alias("A2").as_deref(), Some(&b"A"[..]));
}
