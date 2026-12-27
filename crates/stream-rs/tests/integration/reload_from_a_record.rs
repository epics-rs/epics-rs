//! `streamReload` asked for by a record: as a sub record's function
//! (StreamEpics.cc:166-169, 263-267) and by a protocol's `exec`. The reload
//! waits for the callbacks and the locks of the records it re-initialises,
//! which the thread that asks for it holds up.

use crate::{common, redirect};

use std::path::Path;
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{sleep, test_block_on};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::types::EpicsValue;
use redirect::{WRITES, db_path, get, ioc, process, start};
use stream_rs::epics::{iocsh_commands, stream_reload, stream_report_record};
use stream_rs::error::STREAM_ERROR;

/// `p` writes `says`, `w` as well after an @init that a timer ends, and `e`
/// reloads every protocol.
fn protocol(file: &Path, says: &str) {
    let text = format!(
        "Terminator = LF;\np {{ out \"{says}\"; }}\nw {{ @init {{ wait 20; }} out \"{says}\"; }}\ne {{ exec \"streamReload\"; }}\n"
    );
    std::fs::write(file, text).unwrap();
}

fn stream(file: &Path, name: &str, protocol: &str, more: &str) -> String {
    let file = db_path(file);
    format!(
        "record(longout, \"{name}\") {{ field(DTYP, \"stream\") field(OUT, \"@{file} {protocol} R\") field(VAL, \"1\") {more} }}\n"
    )
}

/// Process the first of `records`, each the forward link of the one before,
/// and give back what they wrote. A record starts its forward link before
/// its own cycle ends.
async fn chain(db: &PvDatabase, records: &[&str]) -> Vec<String> {
    let before = WRITES.lock().len();
    start(db, records[0]).await;
    for record in records {
        common::cycle_ended(db, record, |_| true).await;
    }
    WRITES.lock()[before..].to_vec()
}

#[test]
fn a_subs_forward_link_finds_the_new_protocol() {
    if redirect::ran_in_own_process() {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("p.proto");
    protocol(&file, "old");
    test_block_on(async {
        let subs = [
            ("s0", "sub", "streamReload"),
            ("s1", "sub", "streamReloadSub"),
            ("s2", "aSub", "streamReload"),
        ];
        let mut text = stream(&file, "x", "p", "") + &stream(&file, "w", "w", "");
        for (name, record_type, snam) in subs {
            text += &format!(
                "record({record_type}, \"{name}\") {{ field(SNAM, \"{snam}\") field(FLNK, \"x\") }}\n"
            );
        }
        let db = ioc(&text).await;
        assert_eq!(process(&db, "x").await, ["old"]);
        for (name, ..) in subs {
            let says = format!("new {name}");
            protocol(&file, &says);
            assert_eq!(chain(&db, &[name, "x"]).await, [says]);
            for record in [name, "x"] {
                let sevr = get(&db, &format!("{record}.SEVR"));
                assert_eq!(sevr.to_f64(), Some(0.0), "{record}");
            }
        }
    });
}

/// The sub runs in `x`'s process callback, which the reload waits for.
#[test]
fn a_sub_reloads_the_record_that_forwards_to_it() {
    if redirect::ran_in_own_process() {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("p.proto");
    protocol(&file, "old");
    test_block_on(async {
        let text = stream(&file, "x", "p", "field(FLNK, \"s\")")
            + &stream(&file, "y", "p", "")
            + "record(sub, \"s\") { field(SNAM, \"streamReload\") field(FLNK, \"y\") }\n";
        let db = ioc(&text).await;
        protocol(&file, "new");
        assert_eq!(chain(&db, &["x", "s", "y"]).await, ["old", "new"]);
        assert_eq!(chain(&db, &["x", "s", "y"]).await, ["new", "new"]);
    });
}

/// `e`'s line runs on the callback thread that would end `w`'s @init and
/// `x`'s aborted run.
#[test]
fn an_exec_line_reloads_the_record_that_runs_it() {
    if redirect::ran_in_own_process() {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("p.proto");
    protocol(&file, "old");
    for command in iocsh_commands() {
        epics_base_rs::server::iocsh::register_command(command);
    }
    test_block_on(async {
        let text = stream(&file, "x", "e", "")
            + &stream(&file, "w", "w", "")
            + &stream(&file, "z", "p", "");
        let db = ioc(&text).await;
        protocol(&file, "new");
        process(&db, "x").await;
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        loop {
            let mut report = Vec::new();
            stream_report_record(Some("z"), &mut report);
            if String::from_utf8_lossy(&report).contains("new") {
                break;
            }
            assert!(Instant::now() < deadline, "the reload never came to z");
            sleep(Duration::from_millis(2)).await;
        }
        assert_eq!(process(&db, "z").await, ["new"]);
        assert_eq!(process(&db, "w").await, ["new"]);
    });
}

/// Reloads from two subs and a shell at once end, and leave `streamError`
/// as it was.
#[test]
fn reloads_at_once_leave_stream_error_as_it_was() {
    if redirect::ran_in_own_process() {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("p.proto");
    protocol(&file, "old");
    test_block_on(async {
        let text = stream(&file, "x", "p", "")
            + "record(sub, \"s\") { field(SNAM, \"streamReload\") }\n"
            + "record(sub, \"t\") { field(SNAM, \"streamReloadSub\") }\n";
        let db = ioc(&text).await;
        STREAM_ERROR.store(0, Ordering::Relaxed);
        for _ in 0..50 {
            let shell = std::thread::spawn(|| stream_reload(Some("x"), &mut std::io::sink()));
            let (s, t) = (start(&db, "s").await, start(&db, "t").await);
            s.completed().await;
            t.completed().await;
            assert_eq!(shell.join().unwrap(), 0);
            assert_eq!(STREAM_ERROR.load(Ordering::Relaxed), 0);
        }
    });
}

/// A put while the reload runs is made up for behind it, as for any active
/// record.
#[test]
fn a_put_to_a_reloading_sub_runs_it_again() {
    if redirect::ran_in_own_process() {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("p.proto");
    protocol(&file, "old");
    test_block_on(async {
        let text = stream(&file, "w", "w", "")
            + "record(sub, \"s\") { field(SNAM, \"streamReload\") field(FLNK, \"n\") }\n"
            + "record(calc, \"n\") { field(INPA, \"n\") field(CALC, \"A+1\") }\n";
        let db = ioc(&text).await;
        let run = start(&db, "s").await;
        db.put_record_field_from_ca_no_notify("s", "PROC", EpicsValue::Long(1))
            .await
            .unwrap();
        run.completed().await;
        common::cycle_ended(&db, "n", |n| {
            n.record.get_field("VAL").and_then(|v| v.to_f64()) == Some(2.0)
        })
        .await;
    });
}
