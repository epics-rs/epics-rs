//! asVerify reads a .sav line's name as the bytes `sscanf("%80s")` took
//! (verify.c:133), connects by them (`ca_create_channel`, :143), and writes
//! its trial restore file with `fprintf`: a comment line as read (:129), a
//! string-array element byte by byte (`%1c`, :417).

use std::collections::HashMap;

use epics_base_rs::server::autosave::verify::do_as_verify;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::types::{EpicsValue, PvString};

/// The trial restore file asVerify writes for `sav`, after its header line.
async fn trial(db: &PvDatabase, sav: &[u8]) -> Vec<u8> {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("v.sav");
    std::fs::write(&path, sav).unwrap();
    let restore = dir.path().join("v.asVerify");
    do_as_verify(db, &path, 0, Some(&restore)).await;
    let mut name = restore.into_os_string();
    name.push("B");
    let bytes = std::fs::read(name).unwrap();
    let at = bytes.iter().position(|&b| b == b'\n').unwrap();
    bytes[at + 1..].to_vec()
}

async fn ioc(db_text: &str) -> std::sync::Arc<PvDatabase> {
    IocBuilder::new()
        .db_string(db_text, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

#[epics_macros_rs::epics_test]
async fn as_verify_connects_a_non_utf8_record_name() {
    let db = ioc(r#"record(ao, "ao") { field(VAL, "1.5") }"#).await;
    db.add_record(b"S\xffX", Box::new(AoRecord::new(2.0)))
        .await
        .unwrap();
    let body = trial(&db, b"S\xffX 2\n<END>\n").await;
    assert_eq!(body.escape_ascii().to_string(), "S\\xffX 2\\n<END>\\n");
}

#[epics_macros_rs::epics_test]
async fn as_verify_copies_a_comment_line_as_read() {
    let db = ioc(r#"record(ao, "ao") { field(VAL, "1.5") }"#).await;
    let body = trial(&db, b"# note \xb0\nao 1.5\n<END>\n").await;
    assert_eq!(
        body.escape_ascii().to_string(),
        "# note \\xb0\\nao 1.5\\n<END>\\n"
    );
}

#[epics_macros_rs::epics_test]
async fn as_verify_writes_a_string_array_element_as_bytes() {
    let db = ioc(r#"record(waveform, "W") { field(FTVL, "STRING") field(NELM, "2") }"#).await;
    let live: Vec<PvString> = vec![b"\xb0"[..].into(), b"a"[..].into()];
    db.put_pv("W", EpicsValue::StringArray(live.into()))
        .await
        .unwrap();
    let body = trial(&db, b"W @array@ { \"\xb0\" \"a\" }\n<END>\n").await;
    assert_eq!(
        body.escape_ascii().to_string(),
        "W @array@ { \\\"\\xb0\\\" \\\"a\\\" }\\n<END>\\n"
    );
}
