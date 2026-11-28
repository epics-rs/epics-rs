//! C autosave restores from a `void` init hook (`initHooks.c:73-81`,
//! `initHooks.h:162`), so a save file it cannot restore is reported and
//! `iocInit` goes on. An `IocBuilder` builds past one as an `IocApplication`
//! does.

use std::collections::HashMap;
use std::path::Path;

use epics_base_rs::server::autosave::backup::BackupConfig;
use epics_base_rs::server::autosave::save_set::{SaveSetConfig, SaveStrategy};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

async fn build_with_save_file(dir: &Path, text: &str) -> Option<EpicsValue> {
    let save_path = dir.join("s.sav");
    std::fs::write(&save_path, text).unwrap();
    let config = SaveSetConfig {
        name: "s".into(),
        save_path,
        request_file: None,
        request_pvs: vec!["AO".into()],
        backup: BackupConfig { enable_savb: false },
        macros: HashMap::new(),
        macro_string: None,
        search_paths: Vec::new(),
    };
    let (db, _) = IocBuilder::new()
        .db_string(r#"record(ao, "AO") { field(VAL, "3") }"#, &HashMap::new())
        .unwrap()
        .autosave(config, SaveStrategy::Manual)
        .build()
        .await
        .ok()?;
    Some(db.get_pv("AO").unwrap())
}

#[epics_macros_rs::epics_test]
async fn a_save_file_restores_at_build() {
    let dir = tempfile::tempdir().unwrap();
    assert_eq!(
        build_with_save_file(dir.path(), "# h\nAO 7\n<END>\n").await,
        Some(EpicsValue::Double(7.0))
    );
}

/// A file without `<END>` is not trusted, so nothing is restored from it.
#[epics_macros_rs::epics_test]
async fn a_corrupt_save_file_does_not_fail_the_build() {
    let dir = tempfile::tempdir().unwrap();
    assert_eq!(
        build_with_save_file(dir.path(), "# h\nAO 7\n").await,
        Some(EpicsValue::Double(3.0))
    );
}
