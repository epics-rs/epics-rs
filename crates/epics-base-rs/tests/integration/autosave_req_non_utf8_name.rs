//! C reads a .req line with `fgets` and connects by the name `sscanf` took
//! from its bytes (save_restore.c:3576-3650); `do_manual_restore` puts by
//! the name `sscanf` took from the .sav line (:3321-3362). A record name may
//! hold any byte but space, tab, `"`, `'`, `.` and `$`
//! (dbLexRoutines.c:1106-1115), so a record whose name is not UTF-8 is
//! saved from a .req and restored by hand.

use std::path::Path;

use epics_base_rs::server::autosave::backup::BackupConfig;
use epics_base_rs::server::autosave::manager::AutosaveBuilder;
use epics_base_rs::server::autosave::save_set::{
    ManualSource, SaveSet, SaveSetConfig, do_manual_restore,
};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::server::records::stringout::StringoutRecord;
use epics_base_rs::types::EpicsValue;

const NAME: &[u8] = b"S\xb0X";

async fn db_holding(value: &str) -> PvDatabase {
    let db = PvDatabase::new();
    db.add_record("OK", Box::new(StringoutRecord::new("ok")))
        .await
        .unwrap();
    db.add_record(NAME, Box::new(StringoutRecord::new(value)))
        .await
        .unwrap();
    db
}

fn stored(db: &PvDatabase) -> String {
    match db.get_pv(NAME).unwrap() {
        EpicsValue::String(s) => s.as_bytes().escape_ascii().to_string(),
        other => panic!("expected String, got {other:?}"),
    }
}

async fn restore_by_hand(db: &PvDatabase, path: &Path, from: ManualSource) -> i32 {
    let mgr = AutosaveBuilder::new().build().await;
    let name = path.file_name().unwrap().to_str().unwrap();
    do_manual_restore(db, &mgr, name, path, from, "").await
}

/// The .req member is saved under its bytes, and the file the save wrote
/// restores it by hand.
#[epics_macros_rs::epics_test]
async fn a_non_utf8_req_member_is_saved_and_restored_by_hand() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("n.req"), [b"OK\n", NAME, b"\n"].concat()).unwrap();
    let sav = dir.path().join("n.sav");
    let set = SaveSet::new(SaveSetConfig {
        name: "n".into(),
        save_path: sav.clone(),
        request_file: Some("n.req".into()),
        request_pvs: Vec::new(),
        backup: BackupConfig::default(),
        macros: Default::default(),
        macro_string: None,
        search_paths: vec![dir.path().to_path_buf()],
    })
    .await
    .expect("one non-UTF-8 line must not refuse the .req");
    set.save_once(&db_holding("saved").await).await.unwrap();
    let text = std::fs::read(&sav).unwrap();
    let body: Vec<String> = text
        .split(|&b| b == b'\n')
        .filter(|l| !l.is_empty() && !l.starts_with(b"#"))
        .map(|l| l.escape_ascii().to_string())
        .collect();
    assert_eq!(body, ["OK ok", "S\\xb0X saved", "<END>"]);

    let db = db_holding("before").await;
    assert_eq!(restore_by_hand(&db, &sav, ManualSource::SaveFile).await, 0);
    assert_eq!(stored(&db), "saved");
}

/// A .sav file and an ASCII file each restore the record by hand.
#[epics_macros_rs::epics_test]
async fn either_file_restores_a_non_utf8_name_by_hand() {
    let dir = tempfile::tempdir().unwrap();
    let header = b"# save/restore V5.x\tAutomatically generated - DO NOT MODIFY - 261130-120000\n";
    for (from, text) in [
        (
            ManualSource::SaveFile,
            [&header[..], NAME, b" restored\n<END>\n"].concat(),
        ),
        (ManualSource::AsciiFile, [NAME, b" restored\n"].concat()),
    ] {
        let path = dir.path().join(format!("{from:?}"));
        std::fs::write(&path, text).unwrap();
        let db = db_holding("before").await;
        let errors = restore_by_hand(&db, &path, from).await;
        assert_eq!((from, errors, stored(&db)), (from, 0, "restored".into()));
    }
}

/// `do_manual_restore` `ca_search`es the name's bytes (save_restore.c:3321,
/// :3364), so a record whose name is not UTF-8 restores as `OK` does.
#[epics_macros_rs::epics_test]
async fn manual_restore_finds_a_non_utf8_record_name() {
    let db = PvDatabase::new();
    db.add_record(b"OK", Box::new(AoRecord::default()))
        .await
        .unwrap();
    db.add_record(b"S\xffX", Box::new(AoRecord::default()))
        .await
        .unwrap();
    let mgr = AutosaveBuilder::new().build().await;
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("m.sav");
    let mut sav = b"# save/restore V5.1\tgenerated\nOK 7\n".to_vec();
    sav.extend_from_slice(b"S\xffX 42\n<END>\n");
    std::fs::write(&path, &sav).unwrap();
    let n = do_manual_restore(&db, &mgr, "m.sav", &path, ManualSource::SaveFile, "").await;
    assert_eq!(db.get_pv("OK").unwrap().to_f64(), Some(7.0));
    assert_eq!(
        db.get_pv(b"S\xffX").unwrap().to_f64(),
        Some(42.0),
        "status {n}"
    );
    assert_eq!(n, 0);
}
