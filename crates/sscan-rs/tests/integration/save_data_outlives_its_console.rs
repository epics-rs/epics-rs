//! saveData's thread tells each failed write on the console. The console is
//! gone once the terminal the IOC was started from has closed; the thread goes
//! on, and the scans after the failed one are saved.
#![cfg(target_os = "linux")]

use std::collections::HashMap;
use std::fs::File;
use std::io::{BufRead, BufReader};
use std::os::fd::{FromRawFd, OwnedFd};
use std::path::Path;
use std::time::Duration;

use epics_base_rs::runtime::task::{BlockingBridge, sleep};
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use own_process::FdRedirect;

const DB: &str = r#"
record(calc, "$(P)D") { field(CALC, "A+1") }
record(waveform, "$(P)names") {
  field(FTVL, "STRING")
  field(NELM, "3")
  field(INP, ["first of them", "second", "third"])
}
record(sscan, "$(P)scan1") {
  field(MPTS, "10")
  field(NPTS, "3")
  field(D01PV, "$(P)D")
}
"#;

const REQ: &str = "\
[prefix]
$(P)
[status]
$(P)saveData_status
[message]
$(P)saveData_message
[fullPathName]
$(P)saveData_fullPathName
[counter]
$(P)saveData_scanNumber
[fileSystem]
$(P)saveData_fileSystem
[subdir]
$(P)saveData_subDir
[basename]
$(P)saveData_baseName
[scanRecord]
$(P)scan1
[extraPV]
$(P)names \"three names\"
";

const P: &str = "sd:";

/// A terminal's two ends.
fn terminal() -> (File, OwnedFd) {
    let (mut master, mut slave) = (0, 0);
    let null = std::ptr::null_mut();
    // SAFETY: openpty fills both descriptors, which are ours from then on.
    unsafe {
        let opened = libc::openpty(&mut master, &mut slave, null, null.cast(), null.cast());
        assert_eq!(opened, 0);
        (File::from_raw_fd(master), OwnedFd::from_raw_fd(slave))
    }
}

fn text(db: &PvDatabase, pv: &str) -> String {
    db.get_pv(format!("{P}{pv}")).unwrap().text_g()
}

async fn until(what: &str, mut holds: impl FnMut() -> bool) {
    let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
    while !holds() {
        assert!(std::time::Instant::now() < deadline, "never: {what}");
        sleep(Duration::from_millis(10)).await;
    }
}

async fn put(db: &PvDatabase, record: &str, field: &str, value: EpicsValue) {
    db.put_record_field_from_ca_no_notify(format!("{P}{record}"), field, value)
        .await
        .unwrap();
}

/// Data goes to `dir` from here on. The status alone may be 1 before it does:
/// root may write to `/`, the directory of an empty name.
async fn save_to(db: &PvDatabase, dir: &Path) {
    let name = dir.to_str().unwrap();
    put(
        db,
        "saveData_fileSystem",
        "VAL$",
        EpicsValue::CharArray(name.as_bytes().to_vec().into()),
    )
    .await;
    let path = format!("{name}/");
    until("saveData takes the directory", || {
        text(db, "saveData_fullPathName") == path && text(db, "saveData_status") == "1"
    })
    .await;
}

/// A whole scan. Its end sets `AWAIT`, which saveData clears once it is done
/// with the scan's file.
async fn scan(db: &PvDatabase) {
    put(db, "scan1", "EXSC", EpicsValue::Short(1)).await;
    until("saveData is done with the scan", || {
        ["scan1.EXSC", "scan1.BUSY", "scan1.AWAIT"]
            .iter()
            .all(|field| text(db, field) == "0")
    })
    .await;
}

#[epics_base_rs::epics_test]
async fn scans_are_saved_after_a_failed_write_nobody_can_read_of() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let (lost, kept) = (dir.path().join("lost"), dir.path().join("kept"));
    std::fs::create_dir(&lost).unwrap();
    std::fs::create_dir(&kept).unwrap();
    // C keeps 39 characters of the name and of the macros.
    let req = dir.path().join("a_name_of_more_than_39_characters.req");
    std::fs::write(&req, REQ).unwrap();
    let req = req.into_os_string().into_encoded_bytes();
    let past_39 = format!("OTHER={},P={P}", "x".repeat(39));

    let (name, factory) = sscan_rs::sscan_record_factory();
    let save_data = std::fs::read_to_string(format!("{}/saveData.db", sscan_rs::SSCAN_DB_DIR));
    let macros = HashMap::from([("P".to_string(), P.to_string())]);
    let (db, _) = IocBuilder::new()
        .register_record_type(name, factory)
        .db_string(&format!("{}{DB}", save_data.unwrap()), &macros)
        .unwrap()
        .build()
        .await
        .unwrap();
    // One write a scan: no retry of a failed one.
    put(
        &db,
        "saveData_maxAllowedRetries",
        "VAL",
        EpicsValue::Long(0),
    )
    .await;

    let (master, slave) = terminal();
    let _console = FdRedirect::new(1, slave);
    let (ctx, bridge) = (db.ca_client(), BlockingBridge::capture());
    let init = std::thread::spawn(move || {
        sscan_rs::save_data::task::save_data_init(req, past_39, ctx, bridge)
    });
    until("saveData_Init returns", || init.is_finished()).await;
    init.join().unwrap();
    let mut console = BufReader::new(master);
    let mut line = String::new();
    while !line.starts_with("saveData: section [filename]") {
        line.clear();
        console.read_line(&mut line).unwrap();
    }

    save_to(&db, &lost).await;
    drop(console);
    std::fs::remove_dir(&lost).unwrap();
    scan(&db).await;
    assert_eq!(text(&db, "saveData_status"), "3", "the write failed");

    save_to(&db, &kept).await;
    scan(&db).await;
    let saved: Vec<_> = std::fs::read_dir(&kept)
        .unwrap()
        .map(|file| file.unwrap().path())
        .collect();
    assert_eq!(saved.len(), 1, "a later scan is saved: {saved:?}");
    let bytes = std::fs::read(&saved[0]).unwrap();
    let first = b"first of them";
    assert!(
        bytes.windows(first.len()).any(|w| w == first),
        "an extra PV that is an array of strings is saved as its first"
    );
}
