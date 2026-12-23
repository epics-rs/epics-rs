// RTEMS-EXEC-MODEL-ALLOW(1): checked, not waived — its one hand-built tokio runtime ran in a suite that passed under `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p epics-base-rs -E 'binary(integration) & test(/^autosave_req_build::/)'` (7/7).
//! C `makeAutosaveFileFromDbInfo(fileBaseName, info_name)` and
//! `makeAutosaveFiles()` (dbrestore.c:1460-1554, :1739-1743) write a request
//! file from the records' info items; `eraseFile` and `appendToFile`
//! (:1557-1592) build one by hand, and `autosaveBuild` (:1612-1734) from
//! each `dbLoadRecords` through `dbLoadRecordsHook`. The expected files and lines are the
//! C oracle IOC's for the same database without `N`: C never clears its
//! `long_string` flag, so it would refuse `N.PREC` as not found after
//! `N.OUT$`, a C defect the port does not copy.

use std::path::{Path, PathBuf};
use std::sync::Arc;

use epics_base_rs::server::autosave::AutosaveStartupConfig;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::iocsh::IocShell;

const CHILD: &str = "AUTOSAVE_REQ_BUILD_DIR";
const LINE: &str = "AUTOSAVE_REQ_BUILD_LINE";

const DB: &str = r#"record(stringout, "S") {
    info(autosaveFields, "VAL$ OUT$  DESC")
}
record(ao, "A") {
    alias("AA")
    info(autosaveFields, "  PREC DESC NOPE ")
}
record(ao, "L") {
    info(autosaveFields, "VAL$")
}
record(ao, "N") {
    info(autosaveFields, "OUT$ PREC")
}
record(ao, "U") {
    info(autosaveFields, "ÄÄÄÄÄÄÄÄÄÄÄÄÄÄÄ PREC")
}
record(bo, "B") {
    info(autosaveFields_pass0, "VAL")
    info(autosaveFields, "ZNAM")
}
"#;

/// The child's stdout lines naming the command, and its errlog lines naming
/// dbrestore.c, for `line` run in `dir`.
pub(super) fn outputs_of(dir: &Path, line: &str) -> (Vec<String>, Vec<String>) {
    run_child(dir, line, |_| ())
}

/// [`outputs_of`] with the child as `prepare` leaves it.
fn run_child(
    dir: &Path,
    line: &str,
    prepare: impl FnOnce(&mut std::process::Command),
) -> (Vec<String>, Vec<String>) {
    std::fs::write(dir.join("t.db"), DB).unwrap();
    let name = "autosave_req_build::child_req_build";
    let mut child = own_process::Child::new(name);
    let cmd = child.command();
    cmd.current_dir(dir).env(CHILD, dir).env(LINE, line);
    prepare(cmd);
    let out = child.output();
    assert!(out.status.success(), "{out:?}");
    let pick = |bytes: &[u8], needle: &str| -> Vec<String> {
        String::from_utf8_lossy(bytes)
            .lines()
            .filter(|l| l.contains(needle))
            .map(str::to_owned)
            .collect()
    };
    (
        pick(&out.stdout, "makeAutosaveFileFromDbInfo:")
            .into_iter()
            .chain(pick(&out.stdout, "autosaveBuild:"))
            .chain(pick(&out.stdout, "myDbLoadRecordsHook:"))
            .collect(),
        pick(&out.stderr, "../dbrestore.c"),
    )
}

/// `$LINE`, `;`-separated, in an iocsh that has loaded [`DB`].
#[test]
fn child_req_build() {
    if !own_process::is_child() {
        return;
    }
    let dir = std::env::var_os(CHILD).map(PathBuf::from).unwrap();
    let db_file = dir.join("t.db");
    let rt = tokio::runtime::Runtime::new().unwrap();
    let db = Arc::new(PvDatabase::new());
    let line = std::env::var(LINE).unwrap();
    let bridge = {
        let _guard = rt.enter();
        epics_base_rs::runtime::task::BlockingBridge::capture()
    };
    let holder = Arc::new(std::sync::Mutex::new(AutosaveStartupConfig::new()));
    std::thread::spawn(move || {
        epics_base_rs::runtime::task::set_thread_ok_to_block(true);
        let shell = IocShell::new(db, bridge);
        for cmd in AutosaveStartupConfig::register_startup_commands(holder) {
            shell.register(cmd);
        }
        shell
            .execute_line(format!("dbLoadRecords(\"{}\")", db_file.display()))
            .unwrap();
        for line in line.split(';') {
            shell.execute_line(line).unwrap();
        }
    })
    .join()
    .unwrap();
    epics_base_rs::runtime::log::errlog_flush();
}

const SETTINGS: &str = "A.PREC\nA.DESC\nN.OUT$\nN.PREC\nU.PREC\nB.ZNAM\nS.VAL$\nS.OUT$\nS.DESC\n";

/// Records by type, then load order, an alias once; a field the record
/// lacks, or a `$` on a field that is neither a string nor a link, is
/// named and left out, cut at 29 bytes even inside a character; ".req"
/// is appended.
#[test]
fn a_request_file_from_the_info_items() {
    let dir = tempfile::tempdir().unwrap();
    let (out, errlog) = outputs_of(
        dir.path(),
        "makeAutosaveFileFromDbInfo(\"x\", \"autosaveFields\")",
    );
    assert_eq!(
        std::fs::read_to_string(dir.path().join("x.req")).unwrap(),
        SETTINGS
    );
    assert_eq!(
        out,
        [
            "makeAutosaveFileFromDbInfo: A.NOPE not found",
            "makeAutosaveFileFromDbInfo: L.VAL$ not found",
            &format!(
                "makeAutosaveFileFromDbInfo: U.{}\u{FFFD} not found",
                "Ä".repeat(14)
            ),
        ]
    );
    assert_eq!(errlog, Vec::<String>::new());
}

#[test]
fn make_autosave_files_writes_settings_and_positions() {
    let dir = tempfile::tempdir().unwrap();
    outputs_of(dir.path(), "makeAutosaveFiles");
    let read = |f: &str| std::fs::read_to_string(dir.path().join(f)).unwrap();
    assert_eq!(read("info_settings.req"), SETTINGS);
    assert_eq!(read("info_positions.req"), "B.VAL\n");
}

#[test]
fn an_unopenable_file_is_refused() {
    let dir = tempfile::tempdir().unwrap();
    let (_, errlog) = outputs_of(
        dir.path(),
        "makeAutosaveFileFromDbInfo(\"no/x.req\", \"autosaveFields\")",
    );
    assert_eq!(
        errlog,
        ["../dbrestore.c:makeAutosaveFileFromDbInfo unable to open file 'no/x.req'"]
    );
}

/// On a full disk the request file of the last boot stays, where C leaves
/// it empty (dbrestore.c:1480), and what was not written is named.
#[cfg(target_os = "linux")]
#[test]
fn a_file_that_cannot_be_written_stays_as_it_was() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("x.req"), "old\n").unwrap();
    std::os::unix::fs::symlink("/dev/full", dir.path().join("a.txt")).unwrap();
    let (_, errlog) = run_child(
        dir.path(),
        "makeAutosaveFileFromDbInfo(\"x\", \"autosaveFields\");appendToFile(\"a.txt\", \"x\")",
        |cmd| super::autosave_write_it_failure::limit_files(cmd, 8),
    );
    assert_eq!(
        std::fs::read_to_string(dir.path().join("x.req")).unwrap(),
        "old\n"
    );
    assert!(std::fs::symlink_metadata(dir.path().join("x.req.tmp")).is_err());
    assert_eq!(
        errlog,
        [
            "../dbrestore.c:makeAutosaveFileFromDbInfo unable to write file 'x.req': \
             File too large (os error 27)",
            "../dbrestore.c:appendToFile Can't write file 'a.txt': \
             No space left on device (os error 28)",
        ]
    );
}

/// A request file that may be written, in a folder where no other may be
/// made, is written in place as C does (dbrestore.c:1484).
#[cfg(unix)]
#[test]
fn a_file_in_a_folder_closed_to_new_files_is_written_in_place() {
    use std::os::unix::fs::PermissionsExt;
    let dir = tempfile::tempdir().unwrap();
    let closed = dir.path().join("closed");
    let mode = |m| std::fs::set_permissions(&closed, PermissionsExt::from_mode(m)).unwrap();
    std::fs::create_dir(&closed).unwrap();
    std::fs::write(closed.join("x.req"), "old\n".repeat(100)).unwrap();
    mode(0o555);
    let (_, errlog) = outputs_of(
        dir.path(),
        "makeAutosaveFileFromDbInfo(\"closed/x\", \"autosaveFields\");\
         makeAutosaveFileFromDbInfo(\"closed/none\", \"autosaveFields\")",
    );
    mode(0o755);
    assert_eq!(
        std::fs::read_to_string(closed.join("x.req")).unwrap(),
        SETTINGS
    );
    assert!(!closed.join("x.req.tmp").exists());
    // Root may make files everywhere.
    if !closed.join("none.req").exists() {
        assert_eq!(
            errlog,
            ["../dbrestore.c:makeAutosaveFileFromDbInfo unable to open file 'closed/none.req'"]
        );
    }
}

/// A request file without write permission stays, as with C's `fopen`,
/// though its folder would let another take its place.
#[cfg(unix)]
#[test]
fn a_write_protected_file_stays_as_it_was() {
    use std::os::unix::fs::PermissionsExt;
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("x.req");
    std::fs::write(&file, "mine\n").unwrap();
    std::fs::set_permissions(&file, PermissionsExt::from_mode(0o444)).unwrap();
    if std::fs::File::options().write(true).open(&file).is_ok() {
        return; // root
    }
    let (_, errlog) = outputs_of(
        dir.path(),
        "makeAutosaveFileFromDbInfo(\"x\", \"autosaveFields\")",
    );
    assert_eq!(std::fs::read_to_string(&file).unwrap(), "mine\n");
    assert_eq!(
        errlog,
        ["../dbrestore.c:makeAutosaveFileFromDbInfo unable to open file 'x.req'"]
    );
}

/// Each line on a line of its own after what was there; an erased file is
/// empty; a file that cannot be opened is named.
#[test]
fn append_to_file_and_erase_file() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("b.txt"), "old\n").unwrap();
    let (_, errlog) = outputs_of(
        dir.path(),
        "appendToFile(\"a.txt\", \"hi there\");appendToFile(\"a.txt\", \"2\");\
         eraseFile(\"b.txt\");appendToFile(\"nodir/a\", \"x\");eraseFile(\"nodir/a\")",
    );
    let read = |f: &str| std::fs::read_to_string(dir.path().join(f)).unwrap();
    assert_eq!(read("a.txt"), "hi there\n2\n");
    assert_eq!(read("b.txt"), "");
    assert_eq!(
        errlog,
        ["../dbrestore.c:appendToFile Can't open file 'nodir/a'"]
    );
}

/// `a.db`, `b.template` and `c.txt`, with request files for `a`'s settings
/// and `b`'s settings and positions, and a stale `built.req`.
fn build_dir() -> tempfile::TempDir {
    let dir = tempfile::tempdir().unwrap();
    let p = dir.path();
    std::fs::create_dir(p.join("req")).unwrap();
    std::fs::write(p.join("a.db"), "record(ao, \"$(P)A\") {}\n").unwrap();
    std::fs::write(p.join("b.template"), "record(ao, \"$(P)B$(N)\") {}\n").unwrap();
    std::fs::write(p.join("c.txt"), "record(ao, \"$(P)C\") {}\n").unwrap();
    for req in ["a_settings", "b_settings", "b_positions"] {
        std::fs::write(p.join("req").join(format!("{req}.req")), "x\n").unwrap();
    }
    std::fs::write(p.join("built.req"), "stale\n").unwrap();
    std::fs::write(
        p.join("b.substitutions"),
        "file \"b.template\" {\npattern {P, N, M}\n{t:, 1, \"m$(N)\"}\n}\n",
    )
    .unwrap();
    dir
}

/// The C oracle IOC's `built.req` and lines for the same script: a row's
/// definitions expanded among themselves, a request file not on the path
/// skipped, a disabled suffix skipped.
#[test]
fn autosave_build_writes_a_file_line_per_load() {
    let dir = build_dir();
    let (out, _) = outputs_of(
        dir.path(),
        "set_requestfile_path(\"req\");autosaveBuild(\"\", \"_settings.req\", 1);\
         autosaveBuild(\"built.req\", \"\", 1);autosaveBuild(\"built.req\", \"_settings.req\", 1);\
         autosaveBuild(\"built.req\", \"_positions.req\", 1);dbLoadRecords(\"a.db\", \"P=x:\");\
         dbLoadTemplate(\"b.substitutions\", \"G=g\");dbLoadRecords(\"c.txt\", \"P=c:\");\
         autosaveBuild(\"built.req\", \"_positions.req\", 0);\
         dbLoadRecords(\"b.template\", \"P=y:,N=2\")",
    );
    assert_eq!(
        std::fs::read_to_string(dir.path().join("built.req")).unwrap(),
        "file a_settings.req P=x:\n\
         file b_settings.req G=g,P=t:,N=1,M=\"m1\"\n\
         file b_positions.req G=g,P=t:,N=1,M=\"m1\"\n\
         file b_settings.req P=y:,N=2\n"
    );
    assert_eq!(
        out,
        [
            "autosaveBuild: bad filename",
            "autosaveBuild: bad suffix",
            "myDbLoadRecordsHook: Can't make request-file name from 'c.txt'",
        ]
    );
}

/// C toggles only the first suffix a `*` matches; each is toggled here.
#[test]
fn autosave_build_star_toggles_every_suffix() {
    let dir = build_dir();
    outputs_of(
        dir.path(),
        "set_requestfile_path(\"req\");autosaveBuild(\"built.req\", \"_settings.req\", 1);\
         autosaveBuild(\"built.req\", \"_positions.req\", 1);autosaveBuild(\"built.req\", \"*\", 0);\
         dbLoadRecords(\"b.template\", \"P=y:,N=2\")",
    );
    assert_eq!(
        std::fs::read_to_string(dir.path().join("built.req")).unwrap(),
        ""
    );
}
