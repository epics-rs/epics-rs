//! C `enable_list` searches a triggered list's trigger channel and waits
//! for it in `ca_pend_io(2.0)` (save_restore.c:1440-1444), so a trigger no
//! record answers holds the task 2 s each pass. The task then waits
//! MIN_DELAY for ops from the end of the pass (:1129-1131). The C oracle
//! IOC printed its list's "1 of 1 PV's connected" at 0.545 s and "timeout
//! on search of NOPE" at 2.731 s, 5.731 s, 8.732 s and 11.732 s.

use std::collections::HashMap;
use std::io::BufRead;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::server::autosave::backup::BackupConfig;
use epics_base_rs::server::autosave::manager::AutosaveBuilder;
use epics_base_rs::server::autosave::save_set::{SaveSetConfig, SaveStrategy};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ao::AoRecord;

const TIMEOUT: &str = "save_restore:enable_list: timeout on search of NOPE";

/// A list triggered by `NOPE`, which no record answers, in the child only.
#[epics_macros_rs::epics_test]
async fn child_task() {
    if !own_process::is_child() {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let db = Arc::new(PvDatabase::new());
    db.add_record("A", Box::new(AoRecord::new(0.0)))
        .await
        .unwrap();
    let cfg = SaveSetConfig {
        name: "t".into(),
        save_path: dir.path().join("t.sav"),
        request_file: None,
        request_pvs: vec!["A".into()],
        backup: BackupConfig::default(),
        macros: HashMap::new(),
        macro_string: None,
        search_paths: Vec::new(),
    };
    let mgr = Arc::new(
        AutosaveBuilder::new()
            .add_set(
                cfg,
                SaveStrategy::Triggered {
                    trigger_pv: "NOPE".into(),
                },
            )
            .build()
            .await,
    );
    let task = mgr.clone().start(db);
    // not-a-wait: the parent kills this child once it has read enough.
    epics_base_rs::runtime::task::sleep(fact_budget::FACT_BUDGET).await;
    mgr.shutdown();
    drop(task);
}

/// When the parent read each of the child's first `n` timeout lines, counted
/// from before the child started. A parent held up reads a line late, never
/// early, so each is no less than what the task had waited by then; the time
/// between two lines is not, once the first of them was read late.
fn timeouts_read(n: usize) -> Vec<Duration> {
    let mut child = own_process::Child::new("autosave_trigger_search::child_task");
    // Nothing reads a piped stderr until the kill, so a full pipe would stall
    // the child's stdout.
    child.command().stderr(std::process::Stdio::inherit());
    let start = Instant::now();
    let mut child = child.spawn();
    let mut connected = false;
    let mut out = Vec::new();
    for line in std::io::BufReader::new(child.process().stdout.take().unwrap()).lines() {
        let line = line.unwrap();
        connected |= line.contains("1 of 1 PV's connected");
        if line.contains(TIMEOUT) {
            assert!(connected, "the list connects before its trigger's search");
            out.push(start.elapsed());
        }
        if out.len() == n {
            break;
        }
    }
    child.process().kill().unwrap();
    child.wait_with_output();
    assert_eq!(out.len(), n, "{out:?}");
    out
}

#[test]
fn a_trigger_search_that_times_out_holds_the_pass_two_seconds() {
    let read = timeouts_read(1);
    assert!(read[0] >= Duration::from_secs(2), "{read:?}");
}

#[test]
fn the_next_pass_starts_a_second_after_the_held_one_ends() {
    let read = timeouts_read(3);
    // Two seconds held in each pass and a second before each but the first.
    for (at, waited) in read.iter().zip([2, 5, 8]) {
        assert!(*at >= Duration::from_secs(waited), "{read:?}");
    }
}
