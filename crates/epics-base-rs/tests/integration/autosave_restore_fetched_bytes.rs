//! A manual restore of the file a list last saved puts back the values its
//! last fetch read, with no file read: a one-element array goes back as the
//! `DBR_STRING` text its channel holds, which is the field's bytes.

use std::collections::HashMap;

use epics_base_rs::server::autosave::backup::BackupConfig;
use epics_base_rs::server::autosave::manager::AutosaveBuilder;
use epics_base_rs::server::autosave::save_set::{
    ManualSource, SaveSetConfig, SaveStrategy, do_manual_restore,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{EpicsValue, PvString};

#[epics_macros_rs::epics_test]
async fn a_one_element_string_waveform_restores_its_saved_bytes() {
    let dir = tempfile::tempdir().unwrap();
    let db = IocBuilder::new()
        .db_string(
            r#"record(waveform, "W") { field(FTVL, "STRING") field(NELM, "1") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;
    let saved: Vec<PvString> = vec![b"\xb0"[..].into()];
    db.put_pv("W", EpicsValue::StringArray(saved.into()))
        .await
        .unwrap();
    let mgr = AutosaveBuilder::new()
        .add_set(
            SaveSetConfig {
                name: "s".into(),
                save_path: dir.path().join("s.sav"),
                request_file: None,
                request_pvs: vec!["W".into()],
                backup: BackupConfig { enable_savb: false },
                macros: HashMap::new(),
                macro_string: None,
                search_paths: Vec::new(),
            },
            SaveStrategy::Manual,
        )
        .build()
        .await;
    let set = mgr.sets()[0].0.clone();
    set.save_once(&db).await.unwrap();
    assert_eq!(set.last_save_file(), "s.sav");
    let other: Vec<PvString> = vec![b"z"[..].into()];
    db.put_pv("W", EpicsValue::StringArray(other.into()))
        .await
        .unwrap();
    let status = do_manual_restore(
        &db,
        &mgr,
        "s.sav",
        &dir.path().join("s.sav"),
        ManualSource::SaveFile,
        "",
    )
    .await;
    let got = match db.get_pv("W").unwrap() {
        EpicsValue::StringArray(a) => a[0].as_bytes().escape_ascii().to_string(),
        v => format!("{v:?}"),
    };
    assert_eq!((status, got.as_str()), (0, "\\xb0"));
}
