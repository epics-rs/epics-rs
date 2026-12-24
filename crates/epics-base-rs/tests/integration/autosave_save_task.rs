//! C's one save_restore task (save_restore.c:782-1260): each method's
//! timer or CA monitor sets a bit in the list's `save_state`, and a pass,
//! at most once per `MIN_DELAY` (1 s), turns the bits into one save.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::time::Duration;

use epics_base_rs::server::autosave::backup::BackupConfig;
use epics_base_rs::server::autosave::manager::{AutosaveBuilder, AutosaveManager};
use epics_base_rs::server::autosave::save_set::{SaveSetConfig, SaveStrategy};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::types::EpicsValue;

use crate::autosave_pass::{add_probe_record, denied_before_a_later_pass, probe_list, until_seen};

fn config(dir: &std::path::Path) -> SaveSetConfig {
    SaveSetConfig {
        name: "task".into(),
        save_path: dir.join("task.sav"),
        request_file: None,
        request_pvs: vec!["TEMP".into()],
        backup: BackupConfig { enable_savb: false },
        macros: HashMap::new(),
        macro_string: None,
        search_paths: Vec::new(),
    }
}

async fn db() -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    for name in ["TEMP", "TRIG"] {
        db.add_record(name, Box::new(AoRecord::new(0.0)))
            .await
            .unwrap();
    }
    add_probe_record(&db).await;
    db
}

async fn start(
    dir: &std::path::Path,
    db: &Arc<PvDatabase>,
    methods: Vec<SaveStrategy>,
) -> Arc<AutosaveManager> {
    let mut builder = AutosaveBuilder::new();
    for m in methods {
        builder = builder.add_set(config(dir), m);
    }
    let (probe, probe_method) = probe_list(dir);
    builder = builder.add_set(probe, probe_method);
    let mgr = Arc::new(builder.build().await);
    // Detached; `shutdown` ends the task.
    drop(mgr.clone().start(db.clone()));
    mgr
}

fn saves(mgr: &AutosaveManager) -> u64 {
    mgr.sets()[0].0.stats().save_count.load(Ordering::Relaxed)
}

/// A CA put: `dbPutField`, so the record processes and posts.
async fn caput(db: &PvDatabase, name: &str, v: f64) {
    db.put_record_field_from_ca_no_notify(name, "VAL", EpicsValue::Double(v))
        .await
        .unwrap();
}

async fn sleep(ms: u64) {
    epics_base_rs::runtime::task::sleep(Duration::from_millis(ms)).await;
}

async fn wait_for_saves(mgr: &AutosaveManager, n: u64) -> u64 {
    until_seen(&format!("{n} saves"), || saves(mgr) >= n).await;
    saves(mgr)
}

/// `ca_add_event` delivers the trigger's value when the list is enabled,
/// and `triggered_save` saves on it: no change to the trigger is needed.
#[epics_macros_rs::epics_test]
async fn a_triggered_set_saves_on_the_triggers_first_event() {
    let dir = tempfile::tempdir().unwrap();
    let db = db().await;
    let mgr = start(
        dir.path(),
        &db,
        vec![SaveStrategy::Triggered {
            trigger_pv: "TRIG".into(),
        }],
    )
    .await;
    assert_eq!(wait_for_saves(&mgr, 1).await, 1);
    mgr.shutdown();
}

/// `on_change_save` counts events, not differences: a member that goes
/// A, B and back to A inside one window has changed.
#[epics_macros_rs::epics_test]
async fn a_member_that_returns_to_its_value_within_a_window_still_saves() {
    let dir = tempfile::tempdir().unwrap();
    let db = db().await;
    let mgr = start(
        dir.path(),
        &db,
        vec![SaveStrategy::OnChange {
            min_interval: Duration::from_millis(20),
        }],
    )
    .await;
    // The first window saves the values the monitors delivered at enable.
    assert_eq!(wait_for_saves(&mgr, 1).await, 1);
    caput(&db, "TEMP", 5.0).await;
    caput(&db, "TEMP", 0.0).await;
    assert_eq!(wait_for_saves(&mgr, 2).await, 2);
    denied_before_a_later_pass(
        "a save with no event",
        &mgr,
        &db,
        dir.path(),
        |n| *n > 2,
        || saves(&mgr),
    )
    .await;
    mgr.shutdown();
}

/// Two methods firing in the same pass cost the list one save: the bits
/// share one `save_state`.
#[epics_macros_rs::epics_test]
async fn methods_due_in_one_pass_save_the_set_once() {
    let dir = tempfile::tempdir().unwrap();
    let db = db().await;
    // Passes are MIN_DELAY apart from the task's first, so a window opened
    // before the task and closed after the count holds every pass counted.
    let begun = std::time::Instant::now();
    let mgr = start(
        dir.path(),
        &db,
        vec![
            SaveStrategy::Periodic {
                interval: Duration::from_millis(20),
            },
            SaveStrategy::Triggered {
                trigger_pv: "TRIG".into(),
            },
        ],
    )
    .await;
    let mut v = 0.0;
    while begun.elapsed() < Duration::from_millis(3500) {
        v += 1.0;
        caput(&db, "TRIG", v).await;
        sleep(50).await;
    }
    let n = wait_for_saves(&mgr, 1).await;
    let passes = begun.elapsed().as_secs() + 1;
    assert!(
        (1..=passes).contains(&n),
        "{n} saves in {passes} passes: more than one save a pass"
    );
    mgr.shutdown();
}

/// A save that has fetched its values and waits for a file, until the
/// returned sender is used or dropped: a FIFO stands where the `.savB` it
/// checks and then copies would be. Its other end closes only once the copy
/// is reading: an open that has just found the name would wait for ever.
#[cfg(unix)]
async fn save_held_at_its_backup(
    dir: &std::path::Path,
    db: &Arc<PvDatabase>,
    method: SaveStrategy,
) -> (Arc<AutosaveManager>, std::sync::mpsc::Sender<()>) {
    let fifo = dir.join("task.savB");
    let c = std::ffi::CString::new(fifo.to_str().unwrap()).unwrap();
    assert_eq!(unsafe { libc::mkfifo(c.as_ptr(), 0o600) }, 0);
    // Both ways, so that neither open waits.
    let mut both = std::fs::OpenOptions::new();
    let mut end = both.read(true).write(true).open(&fifo).unwrap();
    let (held_tx, held) = tokio::sync::oneshot::channel();
    let (release, released) = std::sync::mpsc::channel::<()>();
    std::thread::spawn(move || {
        // More than a pipe takes, so this ends when the copy has read.
        std::io::Write::write_all(&mut end, &[0; 4 << 20]).unwrap();
        let _ = held_tx.send(());
        let _ = released.recv();
        std::fs::remove_file(&fifo).unwrap();
        drop(end);
    });
    let mut set = config(dir);
    set.backup.enable_savb = true;
    let mgr = Arc::new(AutosaveBuilder::new().add_set(set, method).build().await);
    drop(mgr.clone().start(db.clone()));
    epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, held)
        .await
        .expect("no save reached its .savB")
        .unwrap();
    (mgr, release)
}

#[cfg(unix)]
async fn saved_temp(dir: &std::path::Path) -> String {
    let file = epics_base_rs::server::autosave::save_file::read_save_file(&dir.join("task.sav"))
        .await
        .unwrap()
        .unwrap();
    file.entries[0].value.to_string()
}

/// The save in progress does not hold a change made after its fetch, so the
/// change's event is the next save's.
#[cfg(unix)]
#[epics_macros_rs::epics_test]
async fn a_change_while_the_file_is_written_is_saved_by_the_next_save() {
    let dir = tempfile::tempdir().unwrap();
    let db = db().await;
    let method = SaveStrategy::OnChange {
        min_interval: Duration::from_millis(20),
    };
    let (mgr, release) = save_held_at_its_backup(dir.path(), &db, method).await;
    caput(&db, "TEMP", 5.0).await;
    release.send(()).unwrap();
    assert_eq!(wait_for_saves(&mgr, 1).await, 1);
    assert_eq!(wait_for_saves(&mgr, 2).await, 2);
    assert_eq!(saved_temp(dir.path()).await, "5");
    mgr.shutdown();
}

/// As a change's: a trigger during the write asks for the values as they
/// are at the trigger.
#[cfg(unix)]
#[epics_macros_rs::epics_test]
async fn a_trigger_while_the_file_is_written_saves_again() {
    let dir = tempfile::tempdir().unwrap();
    let db = db().await;
    let method = SaveStrategy::Triggered {
        trigger_pv: "TRIG".into(),
    };
    let (mgr, release) = save_held_at_its_backup(dir.path(), &db, method).await;
    caput(&db, "TEMP", 5.0).await;
    caput(&db, "TRIG", 1.0).await;
    release.send(()).unwrap();
    assert_eq!(wait_for_saves(&mgr, 1).await, 1);
    assert_eq!(wait_for_saves(&mgr, 2).await, 2);
    assert_eq!(saved_temp(dir.path()).await, "5");
    mgr.shutdown();
}
