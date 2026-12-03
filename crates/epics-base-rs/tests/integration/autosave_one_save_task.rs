//! C runs one save_restore task per IOC (save_restore.c:782). A runner that
//! serves CA and PVA hands the manager to both servers, and each starts it:
//! the list must still be served by one task, or a second pass saves it
//! again a moment after the first, rotating `.sav0` and clearing C's
//! ".savB file was bad".

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::time::Duration;

use epics_base_rs::server::autosave::backup::BackupConfig;
use epics_base_rs::server::autosave::manager::AutosaveBuilder;
use epics_base_rs::server::autosave::save_set::{SaveSetConfig, SaveStrategy, SrStatus};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ao::AoRecord;

use crate::autosave_pass::{add_probe_record, denied_before_a_later_pass, probe_list, until_seen};

#[epics_macros_rs::epics_test]
async fn a_manager_started_twice_saves_its_list_once() {
    let dir = tempfile::tempdir().unwrap();
    let db = Arc::new(PvDatabase::new());
    db.add_record("TEMP", Box::new(AoRecord::new(0.0)))
        .await
        .unwrap();
    add_probe_record(&db).await;
    let (probe, probe_method) = probe_list(dir.path());
    let mgr = Arc::new(
        AutosaveBuilder::new()
            .add_set(
                SaveSetConfig {
                    name: "s".into(),
                    save_path: dir.path().join("s.sav"),
                    request_file: None,
                    request_pvs: vec!["TEMP".into()],
                    backup: BackupConfig::default(),
                    macros: HashMap::new(),
                    macro_string: None,
                    search_paths: Vec::new(),
                },
                SaveStrategy::OnChange {
                    min_interval: Duration::from_millis(500),
                },
            )
            .add_set(probe, probe_method)
            .build()
            .await,
    );
    let first = mgr.clone().start(db.clone());
    let second = mgr.clone().start(db.clone());
    let set = mgr.sets()[0].0.clone();
    let want = (SrStatus::Warn, ".savB file was bad");
    let seen = || {
        let status = set.list_status();
        (
            set.stats().save_count.load(Ordering::Relaxed),
            (status.code, status.text),
            dir.path().join("s.sav0").exists(),
        )
    };
    until_seen("the first save's status", || {
        let (_, (code, text), _) = seen();
        (code, text.as_str()) == want
    })
    .await;
    denied_before_a_later_pass(
        "a second save of the list",
        &mgr,
        &db,
        dir.path(),
        |(saves, (code, text), sav0)| *saves > 1 || (*code, text.as_str()) != want || *sav0,
        seen,
    )
    .await;
    mgr.shutdown();
    drop((first, second));
}
