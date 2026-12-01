//! `IocBuilder::db_file` is `softIoc -d`, i.e. `dbLoadRecords`: the file is
//! opened through `dbOpenFile` on the include path list and its `include`s
//! resolve there (`dbLexRoutines.c:245-286`). softIoc R7.0.10.1 (8f5015b66)
//! loads `top2.db`'s included record and fails a missing file's load with
//! `ERROR: Can't open file 'nope.db'` then `ERROR: Failed to load 'nope.db'`.
//!
//! Unix only: what is asserted is the process console.

#![cfg(unix)]

use std::collections::HashMap;

use epics_base_rs::server::ioc_builder::IocBuilder;

#[epics_macros_rs::epics_test]
#[serial_test::serial(db_load_stderr)]
async fn db_file_resolves_its_includes_on_the_path_list() {
    let dir = tempfile::tempdir().expect("tempdir");
    std::fs::write(dir.path().join("top2.db"), "include \"ok.db\"\n").expect("write");
    std::fs::write(
        dir.path().join("ok.db"),
        "record(ai, \"OK\") { field(DESC, \"ok\") }\n",
    )
    .expect("write");
    // SAFETY: the process-global env is why this test is `serial`.
    unsafe { std::env::set_var("EPICS_DB_INCLUDE_PATH", dir.path()) };
    let builder = IocBuilder::new().db_file("top2.db", &HashMap::new());
    // SAFETY: as above.
    unsafe { std::env::remove_var("EPICS_DB_INCLUDE_PATH") };
    let (db, _) = builder
        .expect("top2.db is found on the path")
        .build()
        .await
        .expect("top2.db loads");
    let rec = db.get_record("OK").expect("the included record loads");
    assert_eq!(rec.read().resolve_field("DESC").unwrap().text_g(), "ok");
}

#[epics_macros_rs::epics_test]
async fn db_file_names_a_file_it_cannot_open() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let dir = tempfile::tempdir().expect("tempdir");
    // SAFETY: nothing else in this test's process reads the env meanwhile.
    unsafe { own_process::set_in_own_process("EPICS_DB_INCLUDE_PATH", dir.path()) };
    let err_sink = own_process::FdCapture::new(2);
    let built = IocBuilder::new()
        .db_file("nope.db", &HashMap::new())
        .expect("an unopened file is the load's failure, not the read's")
        .build()
        .await;
    let err = err_sink.finish();
    assert!(built.is_err());
    // softIoc colours the prefix on a terminal only; strip what this port adds.
    let err = err.replace("\x1b[31;1mERROR\x1b[0m", "ERROR");
    assert_eq!(
        err,
        "ERROR: Can't open file 'nope.db'\nERROR: Failed to load 'nope.db'\n"
    );
}
