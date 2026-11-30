//! A record name may hold any byte but space, tab, `"`, `'`, `.` and `$`
//! (`dbRecordNameValidate`, dbLexRoutines.c:1106-1115). `reboot_restore`
//! reads a .sav line's name as raw bytes (`sscanf "%80s"`, dbrestore.c:889)
//! and finds it with `dbFindRecord` (:967), so such a record restores.

use epics_base_rs::server::autosave::save_set::{RestorePass, restore_boot_file};
use epics_base_rs::server::autosave::settings::SrSettings;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ao::AoRecord;

/// A record whose name is not UTF-8 restores from its .sav line, and the
/// file's other records restore with it.
#[epics_macros_rs::epics_test]
async fn a_non_utf8_record_name_restores_from_its_sav_line() {
    let db = PvDatabase::new();
    db.add_record(b"OK", Box::new(AoRecord::default()))
        .await
        .unwrap();
    db.add_record(b"S\xffX", Box::new(AoRecord::default()))
        .await
        .unwrap();
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("b87.sav");
    let mut sav = b"# save/restore V5.1\tgenerated\nOK 7\n".to_vec();
    sav.extend_from_slice(b"S\xffX 42\n<END>\n");
    std::fs::write(&path, &sav).unwrap();

    let r = restore_boot_file(&db, &path, RestorePass::One, "", &SrSettings::default())
        .await
        .expect("one non-UTF-8 name must not refuse the whole file");
    assert_eq!(db.get_pv("OK").unwrap().to_f64(), Some(7.0));
    assert!(
        r.not_found.is_empty(),
        "looked up by a lossy name: {:?}",
        r.not_found
    );
    assert_eq!(db.get_pv(b"S\xffX").unwrap().to_f64(), Some(42.0));
}
