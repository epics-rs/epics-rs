//! C `write_it`'s steps on a full disk (save_restore.c:1800-1981): an
//! `fprintf` whose buffer flush fails gives up, naming the set's own file;
//! a failed `fflush` or `fsync` is only printed, and the file-check after
//! the close fails the write. The expected lines are the C oracle IOC's for
//! a monitor set whose `s.sav` is a symlink to `/dev/full`, as here. Where
//! the file to be replaced is a plain one, its size has a limit instead.

// `/dev/full` is Linux's.
#![cfg(target_os = "linux")]

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::Arc;

use epics_base_rs::server::autosave::backup::BackupConfig;
use epics_base_rs::server::autosave::manager::AutosaveBuilder;
use epics_base_rs::server::autosave::save_set::{SaveSetConfig, SaveStrategy};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::record::Record;
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::server::records::waveform::WaveformRecord;
use epics_base_rs::types::{DbFieldType, EpicsValue};

const CHILD: &str = "AUTOSAVE_WRITE_IT_FAILURE_DIR";
const RECORDS: &str = "AUTOSAVE_WRITE_IT_FAILURE_RECORDS";
const ELEMENTS: &str = "AUTOSAVE_WRITE_IT_FAILURE_ELEMENTS";

/// One manual save into `$CHILD/s.sav` of a DOUBLE waveform `W` of
/// `ELEMENTS` elements when set, then `RECORDS` ao records, in the child
/// only.
#[epics_macros_rs::epics_test]
async fn child_save() {
    if !own_process::is_child() {
        return;
    }
    let dir = std::env::var_os(CHILD).map(PathBuf::from).unwrap();
    let n: usize = std::env::var(RECORDS).unwrap().parse().unwrap();
    let db = Arc::new(PvDatabase::new());
    let mut names: Vec<String> = (0..n)
        .map(|i| format!("PADDING_RECORD_NAME_{i:04}"))
        .collect();
    for name in &names {
        db.add_record(name, Box::new(AoRecord::new(1.2345678901234e-100)))
            .await
            .unwrap();
    }
    if let Ok(elements) = std::env::var(ELEMENTS) {
        let elements: usize = elements.parse().unwrap();
        let mut wf = WaveformRecord::new(elements as i32, DbFieldType::Double);
        wf.put_field(
            "VAL",
            EpicsValue::DoubleArray(vec![1.2345678901234e-100; elements].into()),
        )
        .unwrap();
        db.add_record("W", Box::new(wf)).await.unwrap();
        names.insert(0, "W".into());
    }
    let mgr = AutosaveBuilder::new()
        .add_set(
            SaveSetConfig {
                name: "s".into(),
                save_path: dir.join("s.sav"),
                request_file: None,
                request_pvs: names,
                backup: BackupConfig { enable_savb: true },
                macros: HashMap::new(),
                macro_string: None,
                search_paths: Vec::new(),
            },
            SaveStrategy::Manual,
        )
        .build()
        .await;
    let _ = mgr.manual_save("s", &db).await;
    epics_base_rs::runtime::log::errlog_flush();
}

/// The child's stdout lines from autosave and its errlog lines, each
/// `[yymmdd-HHMMSS]` written `[DATE]`.
fn run_child(dir: &Path, records: usize) -> (Vec<String>, Vec<String>) {
    run_child_with(dir, records, |_| ())
}

fn run_child_with(
    dir: &Path,
    records: usize,
    prepare: impl FnOnce(&mut Command),
) -> (Vec<String>, Vec<String>) {
    let mut child = own_process::Child::new("autosave_write_it_failure::child_save");
    let cmd = child.command();
    cmd.env(CHILD, dir).env(RECORDS, records.to_string());
    prepare(cmd);
    let out = child.output();
    assert!(out.status.success(), "{out:?}");
    let lines = |bytes: &[u8], keep: fn(&str) -> bool| -> Vec<String> {
        String::from_utf8_lossy(bytes)
            .lines()
            .filter(|l| keep(l))
            .map(stamp)
            .collect()
    };
    (
        lines(&out.stdout, |l| {
            l.contains("save_restore") || l.starts_with("***")
        }),
        lines(&out.stderr, |l| l.contains("save_restore.c")),
    )
}

/// Lets no file `cmd`'s process writes grow past `bytes`: EFBIG, where a full
/// disk gives ENOSPC.
pub(super) fn limit_files(cmd: &mut Command, bytes: u64) {
    use std::os::unix::process::CommandExt;
    let limit = libc::rlimit {
        rlim_cur: bytes,
        rlim_max: libc::RLIM_INFINITY,
    };
    // SAFETY: both calls are allowed between fork and exec.
    unsafe {
        cmd.pre_exec(move || {
            libc::signal(libc::SIGXFSZ, libc::SIG_IGN);
            match libc::setrlimit(libc::RLIMIT_FSIZE, &limit) {
                0 => Ok(()),
                _ => Err(std::io::Error::last_os_error()),
            }
        });
    }
}

fn stamp(line: &str) -> String {
    let mut out = line.to_string();
    let bytes = line.as_bytes();
    for at in (0..bytes.len().saturating_sub(14)).rev() {
        let s = &bytes[at..at + 15];
        let digits = |r: std::ops::Range<usize>| s[r].iter().all(u8::is_ascii_digit);
        if s[0] == b'[' && digits(1..7) && s[7] == b'-' && digits(8..14) && s[14] == b']' {
            out.replace_range(at..at + 15, "[DATE]");
        }
    }
    out
}

/// A directory with a good `s.savB`, whose `s.sav` is `/dev/full`.
fn full_disk() -> tempfile::TempDir {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("s.savB"), "# x\n<END>\n").unwrap();
    std::os::unix::fs::symlink("/dev/full", dir.path().join("s.sav")).unwrap();
    dir
}

fn banner(line: &str) -> [String; 3] {
    let stars = "*** ".repeat(16) + "***";
    [stars.clone(), line.to_string(), stars]
}

#[test]
fn a_failed_fflush_is_printed_and_the_file_check_fails() {
    let dir = full_disk();
    let (stdout, errlog) = run_child(dir.path(), 3);
    let mut expected = vec!["save_restore:write_it: fflush returned -1 [DATE]".to_string()];
    expected.extend(banner(
        "save_restore:write_save_file: Can't write save file. [DATE]",
    ));
    assert_eq!(stdout, expected);
    assert_eq!(
        errlog,
        [
            "../save_restore.c(1899): [0x1c]=write_it:No space left on device",
            "../save_restore.c:write_it fsync returned -1 [DATE]",
            "../save_restore.c(1925): [0x16]=write_it:Invalid argument",
            "../save_restore.c:write_it file-check failure [DATE], check_file=1",
        ]
    );
}

#[test]
fn a_failed_fprintf_gives_up() {
    let dir = full_disk();
    let (stdout, errlog) = run_child(dir.path(), 295);
    let mut expected = vec!["save_restore:write_it: fprintf returned -1 [DATE].".to_string()];
    expected.extend(banner(
        "save_restore:write_save_file: Can't write save file. [DATE]",
    ));
    assert_eq!(stdout, expected);
    assert_eq!(
        errlog,
        [
            "../save_restore.c(1870): [0x1c]=write_it:No space left on device",
            "../save_restore.c:write_it Giving up on this attempt to write 's.sav'. [DATE]",
        ]
    );
}

/// C names `plist->save_file` however `write_it` was reached
/// (save_restore.c:1981), here for the `.savB` it writes first.
#[test]
fn giving_up_on_the_backup_names_the_save_file() {
    let dir = tempfile::tempdir().unwrap();
    let (stdout, errlog) = run_child_with(dir.path(), 295, |cmd| limit_files(cmd, 4096));
    let stars = "*** ".repeat(18) + "***";
    assert_eq!(
        stdout[2..],
        [
            &stars,
            "save_restore:write_save_file: Can't write new backup file. [DATE]",
            &stars
        ]
    );
    assert_eq!(
        errlog,
        [
            "../save_restore.c(1870): [0x1b]=write_it:File too large",
            "../save_restore.c:write_it Giving up on this attempt to write 's.sav'. [DATE]",
        ]
    );
}

/// The oracle's 1000-element DOUBLE waveform and one ao. C only adds the
/// array's failed flushes to `SR_write_array_data`'s sum and goes on
/// (dbrestore.c:1385-1448), to replace the good files when a later write
/// succeeds; a C defect, not copied.
#[test]
fn a_failed_fprintf_inside_an_array_gives_up() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("s.savB"), "# x\n<END>\n").unwrap();
    std::fs::write(dir.path().join("s.sav"), "# y\n<END>\n").unwrap();
    let (stdout, errlog) = run_child_with(dir.path(), 1, |cmd| {
        limit_files(cmd.env(ELEMENTS, "1000"), 4096)
    });
    let mut expected = vec!["save_restore:write_it: fprintf returned -1 [DATE].".to_string()];
    expected.extend(banner(
        "save_restore:write_save_file: Can't write save file. [DATE]",
    ));
    assert_eq!(stdout, expected);
    assert_eq!(
        errlog,
        [
            "../save_restore.c(1870): [0x1b]=write_it:File too large",
            "../save_restore.c:write_it Giving up on this attempt to write 's.sav'. [DATE]",
        ]
    );
    let read = |f: &str| std::fs::read_to_string(dir.path().join(f)).unwrap();
    assert_eq!(read("s.sav"), "# y\n<END>\n");
    assert_eq!(read("s.savB"), "# x\n<END>\n");
}
