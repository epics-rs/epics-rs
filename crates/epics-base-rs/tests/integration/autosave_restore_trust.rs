//! Every reader of a `.sav` trusts the files a boot restore trusts, and
//! reads the bytes boot judges: C `checkFile` wants `<END>` 6 or 7 bytes
//! before the end, unless the first line names a version below 1.8
//! (dbrestore.c:1162-1219), and its `fgets` reads any byte.

use epics_base_rs::server::autosave::backup::fopen_and_check;
use epics_base_rs::server::autosave::manager::AutosaveBuilder;
use epics_base_rs::server::autosave::save_file::{read_partial_save_file, validate_save_file};
use epics_base_rs::server::autosave::save_set::{
    ManualSource, RestorePass, do_manual_restore, restore_boot_file, restore_from_entries,
};
use epics_base_rs::server::autosave::settings::SrSettings;
use epics_base_rs::server::database::PvDatabase;

const HEADER: &str =
    "# save/restore V5.x\tAutomatically generated - DO NOT MODIFY - 261130-120000\n";

#[epics_macros_rs::epics_test]
async fn every_reader_trusts_what_a_boot_restore_trusts() {
    let saved = |body: &str| format!("{HEADER}{body}").into_bytes();
    let cases = [
        (saved("X:a 1\n<END>"), false),
        (saved("X:a 1\n<END>\n"), true),
        (saved("X:a 1\n<END>x\n"), true),
        (saved("X:a 1\n<END>\n\n\n"), false),
        (saved("X:a 1\n"), false),
        (b"# V1.7\nX:a 1\n".to_vec(), true),
        // `PV1`'s `V` reads as version 1.
        (b"PV1 1.0\n".to_vec(), true),
        ([HEADER.as_bytes(), b"X:a \xb0\n<END>\n"].concat(), true),
    ];
    let dir = tempfile::tempdir().unwrap();
    let settings = SrSettings::default();
    let db = PvDatabase::new();
    let mgr = AutosaveBuilder::new().build().await;
    let mut heard = Vec::new();
    for (i, (text, _)) in cases.iter().enumerate() {
        let name = format!("{i}.sav");
        let path = dir.path().join(&name);
        std::fs::write(&path, text).unwrap();
        let boot = match fopen_and_check(&path, &settings).await {
            Some((file, _)) => restore_boot_file(&db, &file, RestorePass::One, "", &settings)
                .await
                .is_ok(),
            None => false,
        };
        let validated = validate_save_file(&path).await.is_ok_and(|t| t);
        let complete = read_partial_save_file(&path)
            .await
            .is_ok_and(|r| r.complete);
        let restored = restore_from_entries(&db, &path).await.is_ok();
        let manual =
            do_manual_restore(&db, &mgr, &name, &path, ManualSource::SaveFile, "").await != -1;
        let label = text.escape_ascii().to_string();
        heard.push((label, [boot, validated, complete, restored, manual]));
    }
    let want: Vec<_> = cases
        .iter()
        .map(|(text, t)| (text.escape_ascii().to_string(), [*t; 5]))
        .collect();
    assert_eq!(heard, want);
}
