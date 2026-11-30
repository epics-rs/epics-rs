//! A restore stores a `.sav` value's bytes as a CA DBR_STRING put of the
//! same bytes does: C copies what `fgets` read, so `X:a \xb0` stores 0xB0,
//! and the 40-byte field takes a 39-byte value however it decodes.

use epics_base_rs::server::autosave::backup::fopen_and_check;
use epics_base_rs::server::autosave::manager::AutosaveBuilder;
use epics_base_rs::server::autosave::save_set::{
    ManualSource, RestorePass, do_manual_restore, restore_boot_file, restore_from_entries,
};
use epics_base_rs::server::autosave::settings::SrSettings;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::stringout::StringoutRecord;
use epics_base_rs::types::EpicsValue;

const HEADER: &[u8] =
    b"# save/restore V5.x\tAutomatically generated - DO NOT MODIFY - 261130-120000\n";

/// What each restore stores in `X:a` from a file whose line is
/// `X:a <value>`, for each of `values`.
async fn stored(values: &[Vec<u8>]) -> Vec<(&'static str, String)> {
    let dir = tempfile::tempdir().unwrap();
    let settings = SrSettings::default();
    let mgr = AutosaveBuilder::new().build().await;
    let mut heard = Vec::new();
    for (i, value) in values.iter().enumerate() {
        let name = format!("{i}.sav");
        let path = dir.path().join(&name);
        std::fs::write(&path, [HEADER, b"X:a ", value, b"\n<END>\n"].concat()).unwrap();
        for reader in ["boot", "entries", "manual"] {
            let db = PvDatabase::new();
            db.add_record("X:a", Box::new(StringoutRecord::new("before")))
                .await
                .unwrap();
            match reader {
                "boot" => {
                    let (file, _) = fopen_and_check(&path, &settings).await.unwrap();
                    restore_boot_file(&db, &file, RestorePass::One, "", &settings)
                        .await
                        .unwrap();
                }
                "entries" => restore_from_entries(&db, &path).await.map(drop).unwrap(),
                _ => {
                    do_manual_restore(&db, &mgr, &name, &path, ManualSource::SaveFile, "").await;
                }
            }
            let stored = match db.get_pv("X:a").unwrap() {
                EpicsValue::String(s) => s.as_bytes().to_vec(),
                other => panic!("expected String, got {other:?}"),
            };
            heard.push((reader, stored.escape_ascii().to_string()));
        }
    }
    heard
}

/// `stored`'s answer when every restore stores each of `values`.
fn every_restore(values: &[Vec<u8>]) -> Vec<(&'static str, String)> {
    values
        .iter()
        .flat_map(|v| {
            let v = v.escape_ascii().to_string();
            ["boot", "entries", "manual"].map(|r| (r, v.clone()))
        })
        .collect()
}

#[epics_macros_rs::epics_test]
async fn every_restore_stores_the_saved_bytes() {
    let values = [b"\xb0".to_vec(), [&[b'a'; 38][..], b"\xb0"].concat()];
    assert_eq!(stored(&values).await, every_restore(&values));
}

/// C writes a byte `isprint` refuses as `\xNN` (`epicsStrPrintEscaped`,
/// save_restore.c:1861) and its restore puts the byte back
/// (dbrestore.c:235), so the file C writes restores the same bytes.
#[epics_macros_rs::epics_test]
async fn every_restore_stores_the_escaped_bytes_c_writes() {
    let escaped = [b"\\xb0".to_vec(), [&[b'a'; 38][..], b"\\xb0"].concat()];
    let bytes = [b"\xb0".to_vec(), [&[b'a'; 38][..], b"\xb0"].concat()];
    assert_eq!(stored(&escaped).await, every_restore(&bytes));
}
