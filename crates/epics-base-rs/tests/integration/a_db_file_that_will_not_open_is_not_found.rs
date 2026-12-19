//! A file that is there but will not open is not found, as C's `fopen`
//! decides in `dbOpenFile` (`dbLexRoutines.c:166-193`): an `include` walks
//! on to the next path entry, or else is `Can't open include file` and the
//! load goes on; a top-level file is `Can't open file`. A socket opens for
//! nobody, root included. softIoc R7.0.10.1 on these files prints the lines
//! pinned below and lists TOP1, L2, AFTER1, TOP2 and AFTER2.
//!
//! Unix only: what is asserted is the process console.

#![cfg(unix)]

use std::os::unix::net::UnixListener;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::iocsh::IocShell;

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

/// Re-run in a process whose `EPICS_DB_INCLUDE_PATH` lists `entries` under a
/// directory the parent holds; the child gets back the entries.
#[must_use = "the test returns on None: its body already ran in the child"]
fn rerun_on_path(entries: &'static [&'static str]) -> Option<Vec<PathBuf>> {
    if own_process::rerun_holding(|| {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = std::env::join_paths(entries.iter().map(|e| dir.path().join(e)))
            .expect("path list")
            .into_string()
            .expect("a UTF-8 path list");
        (dir, vec![("EPICS_DB_INCLUDE_PATH", path)])
    }) {
        return None;
    }
    let path = std::env::var_os("EPICS_DB_INCLUDE_PATH").expect("the parent names the path");
    Some(std::env::split_paths(&path).collect())
}

/// The files both tests load: `d1` holds the tops and two sockets, `d2` a
/// `locked.db` that opens. The sockets go with what this returns.
fn fixture(d1: &Path) -> [UnixListener; 2] {
    let d2 = d1.with_file_name("d2");
    std::fs::create_dir_all(d1).expect("d1");
    std::fs::create_dir_all(&d2).expect("d2");
    let sockets =
        [d1.join("locked.db"), d1.join("sock.db")].map(|p| UnixListener::bind(p).expect("socket"));
    for n in [1, 2] {
        std::fs::write(
            d1.join(format!("top{n}.db")),
            format!("record(ai, \"TOP{n}\") {{}}\ninclude \"locked.db\"\nrecord(ai, \"AFTER{n}\") {{}}\n"),
        )
        .expect("write top.db");
    }
    std::fs::write(d2.join("locked.db"), "record(ai, \"L2\") {}\n").expect("write locked.db");
    sockets
}

/// Run `lines` in a shell over a fresh database; give back the database and
/// what the shell wrote on stderr.
fn load(lines: &'static [&'static str]) -> (Arc<PvDatabase>, String) {
    let err_sink = own_process::FdCapture::new(2);
    let db = Arc::new(PvDatabase::new());
    let shell_db = Arc::clone(&db);
    let bridge = epics_base_rs::runtime::task::BlockingBridge::capture();
    std::thread::spawn(move || {
        let shell = IocShell::new(shell_db, bridge);
        for line in lines {
            let _ = shell.execute_line(line);
        }
    })
    .join()
    .expect("the shell thread");
    (db, strip_ansi(&err_sink.finish()))
}

#[epics_macros_rs::epics_test]
async fn an_include_that_will_not_open_walks_on_to_the_next_entry() {
    let Some(path) = rerun_on_path(&["d1", "d2"]) else {
        return;
    };
    let _sockets = fixture(&path[0]);
    let (db, err) = load(&["dbLoadRecords(\"top1.db\")"]);
    assert_eq!(err, "");
    for name in ["TOP1", "L2", "AFTER1"] {
        assert!(db.get_record(name).is_some(), "{name} is loaded");
    }
}

#[epics_macros_rs::epics_test]
async fn a_db_file_that_will_not_open_is_not_found() {
    let Some(path) = rerun_on_path(&["d1"]) else {
        return;
    };
    let _sockets = fixture(&path[0]);
    let (db, err) = load(&["dbLoadRecords(\"top2.db\")", "dbLoadRecords(\"sock.db\")"]);
    let d1 = path[0].display();
    let want = format!(
        "\
ERROR: Can't open include file 'locked.db'
ERROR:  at or before '\"locked.db\"' in path \"{d1}\"  file \"top2.db\" line 2

 2 | include \"locked.db\"

ERROR: Failed to load 'top2.db'
ERROR: Can't open file 'sock.db'
ERROR: Failed to load 'sock.db'
"
    );
    assert_eq!(err, want);
    for name in ["TOP2", "AFTER2"] {
        assert!(db.get_record(name).is_some(), "{name} is loaded");
    }
}
