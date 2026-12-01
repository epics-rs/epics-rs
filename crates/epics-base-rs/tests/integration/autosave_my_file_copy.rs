//! C `myFileCopy` (dbrestore.c:169-219) names the file it could not open on
//! the error log, through `ERRLOG`'s `__FILE__:__func__` prefix:
//!
//! ```text
//! ../dbrestore.c:myFileCopy Can't open file '/dir/set.savB'
//! ```

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::runtime::log::ErrlogCapture;
use epics_base_rs::server::autosave::backup::BackupConfig;
use epics_base_rs::server::autosave::manager::AutosaveBuilder;
use epics_base_rs::server::autosave::save_set::{SaveSetConfig, SaveStrategy};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ao::AoRecord;

/// The `.savB` copy after a good save, onto a destination that cannot be
/// opened.
#[epics_macros_rs::epics_test]
async fn an_unopenable_destination_is_named_as_c() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let good = "# autosave-rs V1.0\nTEMP 1.0\n<END>\n";
    std::fs::write(dir.path().join("set.sav"), good).unwrap();
    std::fs::write(dir.path().join("set.savB"), good).unwrap();
    // The copy is published through `set.savB.tmp`.
    let tmp = dir.path().join("set.savB.tmp");
    std::fs::create_dir(&tmp).unwrap();
    std::fs::write(tmp.join("x"), "").unwrap();

    let db = Arc::new(PvDatabase::new());
    db.add_record("TEMP", Box::new(AoRecord::new(25.5)))
        .await
        .unwrap();
    let mgr = AutosaveBuilder::new()
        .add_set(
            SaveSetConfig {
                name: "set".into(),
                save_path: dir.path().join("set.sav"),
                request_file: None,
                request_pvs: vec!["TEMP".into()],
                backup: BackupConfig { enable_savb: true },
                macros: HashMap::new(),
                macro_string: None,
                search_paths: Vec::new(),
            },
            SaveStrategy::Manual,
        )
        .build()
        .await;

    let capture = ErrlogCapture::start();
    assert!(mgr.manual_save("set", &db).await.is_err());
    let text = capture.finish().concat();
    let want = format!(
        "../dbrestore.c:myFileCopy Can't open file '{}'",
        dir.path().join("set.savB").display()
    );
    assert!(text.contains(&want), "{text:?}");
    assert!(!text.contains("autosave: backup"), "{text:?}");
}
