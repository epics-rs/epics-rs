//! CA4-2: every line of a `.sav` file that names a PV is an entry,
//! whatever follows the name, as C's `sscanf` makes it one
//! (dbrestore.c:889-890, save_restore.c:3322-3323). A line that is not
//! is a PV silently not restored.

use std::sync::Arc;

use epics_base_rs::server::autosave::save_file::read_save_file;
use epics_base_rs::server::autosave::save_set::restore_from_entries;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::server::records::stringin::StringinRecord;
use epics_base_rs::types::EpicsValue;

/// Write a `.sav` body verbatim, header and `<END>` included.
async fn write_sav(dir: &std::path::Path, body: &str) -> std::path::PathBuf {
    let path = dir.join("t.sav");
    let content = format!("# save/restore V1.7\t2026-08-22 00:00:00\n{body}<END>\n");
    std::fs::write(&path, content).unwrap();
    path
}

async fn setup_db() -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    db.add_record("SR:STR", Box::new(StringinRecord::new("before")))
        .await
        .unwrap();
    db.add_record("SR:NUM", Box::new(AoRecord::new(1.0)))
        .await
        .unwrap();
    db
}

/// Boundary: the value is the empty string. The separator is still
/// there, so the line declares an entry whose value is empty.
#[epics_macros_rs::epics_test]
async fn an_empty_value_is_an_entry_not_a_drop() {
    let dir = tempfile::tempdir().unwrap();
    let path = write_sav(dir.path(), "SR:STR \nSR:NUM 42\n").await;

    let contents = read_save_file(&path).await.unwrap().unwrap();

    assert_eq!(contents.entries.len(), 2, "{:?}", contents.entries);
    assert_eq!(contents.entries[0].pv_name, "SR:STR");
    assert_eq!(contents.entries[0].value, "");
    assert_eq!(contents.entries[1].value, "42");
}

/// Boundary: the value is whitespace. It is the value, not padding.
#[epics_macros_rs::epics_test]
async fn a_whitespace_value_survives_verbatim() {
    let dir = tempfile::tempdir().unwrap();
    let path = write_sav(dir.path(), "SR:STR   \n").await;

    let contents = read_save_file(&path).await.unwrap().unwrap();

    assert_eq!(contents.entries.len(), 1, "{:?}", contents.entries);
    assert_eq!(contents.entries[0].value, "  ");
}

/// Boundary: no separator at all. The line end is C's separator, so the
/// name is an entry whose value is empty.
#[epics_macros_rs::epics_test]
async fn a_name_without_a_value_is_an_entry() {
    let dir = tempfile::tempdir().unwrap();
    let path = write_sav(dir.path(), "SR:NUM 42\nTRUNCATED\n").await;

    let contents = read_save_file(&path).await.unwrap().unwrap();

    assert_eq!(contents.entries.len(), 2, "{:?}", contents.entries);
    assert_eq!(contents.entries[1].pv_name, "TRUNCATED");
    assert_eq!(contents.entries[1].value, "");
}

/// Boundary: an `@array@` line whose braces do not close is an entry, as
/// C's is: its restore reads on through the lines after it to the `}`
/// (`SR_array_restore`, dbrestore.c:477-602; `autosave_array_read_on`).
#[epics_macros_rs::epics_test]
async fn a_truncated_array_line_is_an_entry() {
    let dir = tempfile::tempdir().unwrap();
    let path = write_sav(dir.path(), "SR:STR @array@ { \"a\" \"b\"\n").await;

    let contents = read_save_file(&path).await.unwrap().unwrap();

    assert_eq!(contents.entries.len(), 1, "{:?}", contents.entries);
    assert_eq!(contents.entries[0].value, "@array@ { \"a\" \"b\"");
}

/// A bare name restores "" onto its PV, and one the database lacks is
/// reported as not found rather than silently skipped.
#[epics_macros_rs::epics_test]
async fn a_name_without_a_value_restores_empty() {
    let dir = tempfile::tempdir().unwrap();
    let path = write_sav(dir.path(), "SR:NUM 42\nSR:STR\nTRUNCA\n").await;
    let db = setup_db().await;

    let result = restore_from_entries(&db, &path).await.unwrap();

    assert_eq!(result.restored, 2);
    match db.get_pv("SR:STR").unwrap() {
        EpicsValue::String(s) => assert_eq!(s.as_str_lossy(), ""),
        other => panic!("expected String, got {other:?}"),
    }
    assert_eq!(result.not_found, ["TRUNCA"]);
    assert!(result.parse_failed.is_empty());
    assert!(result.failed_puts.is_empty());
    assert!(result.disconnected_skipped.is_empty());
}

/// The empty value reaches the PV, rather than the PV keeping its old
/// value while the restore reports success.
#[epics_macros_rs::epics_test]
async fn an_empty_value_restores_onto_the_pv() {
    let dir = tempfile::tempdir().unwrap();
    let path = write_sav(dir.path(), "SR:STR \n").await;
    let db = setup_db().await;

    let result = restore_from_entries(&db, &path).await.unwrap();

    assert_eq!(result.restored, 1);
    match db.get_pv("SR:STR").unwrap() {
        EpicsValue::String(s) => assert_eq!(s.as_str_lossy(), ""),
        other => panic!("expected String, got {other:?}"),
    }
}
