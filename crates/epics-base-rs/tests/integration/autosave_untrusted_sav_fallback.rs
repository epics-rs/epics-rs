//! The restore fallbacks C `fopen_and_check` (dbrestore.c:1236-1311)
//! takes from a `.sav` with no `<END>`: `.savB`, then the newest sequence
//! file, at boot and for `fdbrestore`. rs never leaves such a `.sav` after
//! a failed write, as C's in-place `write_it` does, so these are reached
//! from a file torn some other way. The expected lines, values and files
//! are the C oracle IOC's.

use std::path::Path;
use std::sync::{Arc, Mutex};

use epics_base_rs::server::autosave::AutosaveStartupConfig;
use epics_base_rs::server::ioc_app::IocApplication;

use crate::autosave_wait;

const CHILD: &str = "AUTOSAVE_UNTRUSTED_SAV_FALLBACK_SCRIPT";

/// The script, in the child only.
#[epics_macros_rs::epics_test]
async fn child_boot() {
    if !own_process::is_child() {
        return;
    }
    let script = std::env::var_os(CHILD).unwrap();
    let holder = Arc::new(Mutex::new(AutosaveStartupConfig::new()));
    IocApplication::new()
        .port(0)
        .autosave_startup(holder.clone())
        .register_startup_command(autosave_wait::wait_ops_served(holder))
        .startup_script(script.to_str().unwrap())
        .run(|_| async move {
            epics_base_rs::runtime::log::errlog_flush();
            Ok(())
        })
        .await
        .unwrap();
}

/// The child's `dbrestore.c` errlog lines with the save directory written
/// `DIR`, `A` as the script's closing `dbpr` shows it, and the files left
/// in the save directory, in byte order.
pub(super) fn run(d: &Path, seq_files: usize, tail: &str) -> (Vec<String>, f64, Vec<String>) {
    std::fs::write(d.join("a.db"), "record(ao, \"A\") { }\n").unwrap();
    let script = format!(
        "dbLoadRecords(\"{d}/a.db\")\n\
         set_savefile_path(\"{d}/sav\")\n\
         save_restoreSet_DatedBackupFiles(0)\n\
         save_restoreSet_NumSeqFiles({seq_files})\n\
         {tail}\
         dbpr A\n",
        d = d.display()
    );
    std::fs::write(d.join("st.cmd"), script).unwrap();
    let mut child = own_process::Child::new("autosave_untrusted_sav_fallback::child_boot");
    child.command().env(CHILD, d.join("st.cmd"));
    let out = child.output();
    assert!(out.status.success(), "{out:?}");
    // The script's own spelling, which C extends with `/`.
    let sav = format!("{}/sav", d.display());
    let errlog = String::from_utf8_lossy(&out.stderr)
        .lines()
        .filter(|l| l.contains("dbrestore.c"))
        .map(|l| l.replace(&sav, "DIR"))
        .collect();
    let stdout = String::from_utf8_lossy(&out.stdout);
    let a = stdout
        .lines()
        .find_map(|l| l.split_once("VAL : ").map(|(_, v)| v.trim()))
        .unwrap_or_else(|| panic!("{stdout}"))
        .parse()
        .unwrap();
    let mut files: Vec<String> = std::fs::read_dir(d.join("sav"))
        .unwrap()
        .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
        .collect();
    files.sort();
    (errlog, a, files)
}

fn sav_dir(files: &[(&str, &str)]) -> tempfile::TempDir {
    let dir = tempfile::tempdir().unwrap();
    std::fs::create_dir_all(dir.path().join("sav")).unwrap();
    for (name, text) in files {
        std::fs::write(dir.path().join("sav").join(name), text).unwrap();
    }
    dir
}

fn lines(lines: &[&str]) -> Vec<String> {
    lines.iter().map(|l| l.to_string()).collect()
}

#[test]
fn a_boot_restore_of_an_untrusted_sav_reads_the_savb() {
    let dir = sav_dir(&[
        ("s.sav", "# V5.0\nA 5\n"),
        ("s.savB", "# V5.0\nA 6\n<END>\n"),
    ]);
    let got = run(dir.path(), 0, "set_pass1_restoreFile(\"s.sav\")\niocInit\n");
    assert_eq!(
        got,
        (
            lines(&[
                "../dbrestore.c:checkFile File 'DIR/s.sav' is not trusted.",
                "../dbrestore.c:fopen_and_check Trying backup file 'DIR/s.savB'",
            ]),
            6.0,
            lines(&["s.sav", "s.sav.bu", "s.savB", "s.sav_RBAD_"]),
        )
    );
}

#[test]
fn a_boot_restore_of_an_untrusted_sav_and_savb_reads_the_newest_seq_file() {
    let dir = sav_dir(&[
        ("s.sav", "# V5.0\nA 5\n"),
        ("s.savB", "# V5.0\nA 6\n"),
        ("s.sav0", "# V5.0\nA 7\n<END>\n"),
        ("s.sav1", "# V5.0\nA 8\n<END>\n"),
    ]);
    let hour_ago = std::time::SystemTime::now() - std::time::Duration::from_secs(3600);
    std::fs::File::options()
        .write(true)
        .open(dir.path().join("sav/s.sav0"))
        .unwrap()
        .set_modified(hour_ago)
        .unwrap();
    let got = run(dir.path(), 2, "set_pass1_restoreFile(\"s.sav\")\niocInit\n");
    assert_eq!(
        got,
        (
            lines(&[
                "../dbrestore.c:checkFile File 'DIR/s.sav' is not trusted.",
                "../dbrestore.c:fopen_and_check Trying backup file 'DIR/s.savB'",
                "../dbrestore.c:checkFile File 'DIR/s.savB' is not trusted.",
                "../dbrestore.c:fopen_and_check Trying backup file 'DIR/s.sav1'",
            ]),
            8.0,
            lines(&[
                "s.sav",
                "s.sav.bu",
                "s.sav0",
                "s.sav1",
                "s.savB",
                "s.savB_RBAD_",
                "s.sav_RBAD_",
            ]),
        )
    );
}

#[test]
fn fdbrestore_of_an_untrusted_file_reads_its_savb() {
    let dir = sav_dir(&[
        ("f.sav", "# V5.0\nA 5\n"),
        ("f.savB", "# V5.0\nA 6\n<END>\n"),
        ("s.req", "A\n"),
    ]);
    let got = run(
        dir.path(),
        0,
        // The oracle finds `s.req` in its working directory.
        &format!(
            "set_requestfile_path(\"{}/sav\")\n\
             iocInit\ncreate_manual_set(\"s.req\")\nwait_ops_served\nfdbrestore(\"f.sav\")\nwait_ops_served\n",
            dir.path().display()
        ),
    );
    assert_eq!(
        got,
        (
            lines(&[
                "../dbrestore.c:checkFile File 'DIR/f.sav' is not trusted.",
                "../dbrestore.c:fopen_and_check Trying backup file 'DIR/f.savB'",
            ]),
            6.0,
            lines(&["f.sav", "f.sav.bu", "f.savB", "f.sav_RBAD_", "s.req"]),
        )
    );
}

const BAD: &str = "# V5.0\nA 5\n";
const GOOD: &str = "# V5.0\nA 6\n<END>\n";

/// What a boot restores of a save file `name` that is bad: 6 from a good
/// backup among `others`, or the record's own 0.
fn boot_of_a_bad(name: &str, others: &[(&str, &str)]) -> f64 {
    let files: Vec<_> = [(name, BAD)]
        .into_iter()
        .chain(others.iter().copied())
        .collect();
    let dir = sav_dir(&files);
    run(
        dir.path(),
        2,
        &format!("set_pass1_restoreFile(\"{name}\")\niocInit\n"),
    )
    .1
}

/// Release 0.38 and before put `.sav` in place of a name's extension when
/// they wrote a backup, and read it under the name C gives it.
#[test]
fn a_boot_finds_the_backup_an_older_release_wrote() {
    for (name, others) in [
        ("f.x", &[("f.savB", GOOD)][..]),
        ("f.x", &[("f.savB", BAD), ("f.sav1", GOOD)]),
        ("f", &[("f.savB", GOOD)]),
        // An earlier pass kept a copy of the bad `f.sav0`.
        (
            "f.x",
            &[("f.sav0", BAD), ("f.sav0_RBAD_1", BAD), ("f.sav1", GOOD)],
        ),
        // None of these is another set's save file.
        (
            "f.x",
            &[
                ("f.savB", GOOD),
                ("f.savB_SBAD_1", BAD),
                ("f.x_1", BAD),
                ("f.req", "A\n"),
                ("f.tmp", BAD),
                ("g.y", GOOD),
            ],
        ),
    ] {
        assert_eq!(boot_of_a_bad(name, others), 6.0, "{name} {others:?}");
    }
}

#[test]
fn a_boot_leaves_a_backup_that_may_be_another_sets_or_older() {
    for (name, others) in [
        // `f.y`, `f` and `f.sav` had the same backup file.
        ("f.x", [("f.savB", GOOD), ("f.y", GOOD)]),
        ("f.x", [("f.savB", GOOD), ("f", GOOD)]),
        ("f.x", [("f.savB", GOOD), ("f.sav", GOOD)]),
        ("f", [("f.savB", GOOD), ("f.y", GOOD)]),
        // A backup under the present name was written since.
        ("f.x", [("f.savB", GOOD), ("f.xB", BAD)]),
        ("f.x", [("f.savB", GOOD), ("f.x1", BAD)]),
    ] {
        assert_eq!(boot_of_a_bad(name, &others), 0.0, "{name} {others:?}");
    }
}
