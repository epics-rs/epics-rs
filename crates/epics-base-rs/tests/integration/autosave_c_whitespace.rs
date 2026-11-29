//! A restored file's whitespace is C `isspace`'s six characters, `\v`
//! among them: `%s` skips it before a name and ends the name at it
//! (dbrestore.c:889, save_restore.c:3322), so a line of it is blank, and a
//! name the `<END>` marker begins ends the file (dbrestore.c:896,
//! save_restore.c:3324). The expected lines are the C oracle IOC's for the
//! same records, file and script, but for A after the manual restore: C
//! puts "" to the name before a blank line, which rs does not copy.

use std::sync::{Arc, Mutex};

use epics_base_rs::server::autosave::AutosaveStartupConfig;
use epics_base_rs::server::ioc_app::IocApplication;

const CHILD: &str = "AUTOSAVE_C_WHITESPACE_SCRIPT";

const DB: &str = r#"
record(ao, "A") {}
record(ao, "B") {}
record(ao, "C") {}
record(ao, "D") {}
"#;

const SAV: &str = "# save/restore V5.x\tAutomatically generated - DO NOT MODIFY - 261020-120000\n\
A 3\n\
\u{0b}\n\
\u{0b}B 4\n\
C\t5\n\
<END>\u{a0}\n\
D 6\n\
<END>\n";

/// The st.cmd, in the child only.
#[epics_macros_rs::epics_test]
async fn child_script() {
    let Some(script) = std::env::var_os(CHILD) else {
        return;
    };
    IocApplication::new()
        .port(0)
        .autosave_startup(Arc::new(Mutex::new(AutosaveStartupConfig::new())))
        .startup_script(script.to_str().unwrap())
        .run(|config| async move {
            if let Some(mgr) = config.autosave_manager {
                mgr.shutdown();
            }
            Ok(())
        })
        .await
        .unwrap();
}

/// The child's markers, `dbgf`/`dbpf` lines and manual-restore names.
fn console() -> Vec<String> {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path();
    std::fs::write(d.join("a.db"), DB).unwrap();
    std::fs::write(d.join("x.req"), "A\n").unwrap();
    std::fs::write(d.join("m.sav"), SAV).unwrap();
    let dbgf = "dbgf A\ndbgf B\ndbgf C\ndbgf D\n";
    let script = format!(
        "dbLoadRecords(\"{d}/a.db\")\n\
         set_requestfile_path(\"{d}\")\n\
         set_savefile_path(\"{d}\")\n\
         save_restoreSet_DatedBackupFiles(0)\n\
         set_pass1_restoreFile(\"m.sav\")\n\
         iocInit\n\
         echo ==boot\n\
         {dbgf}\
         create_manual_set(\"x.req\")\n\
         epicsThreadSleep 1\n\
         dbpf A 0\ndbpf B 0\ndbpf C 0\ndbpf D 0\n\
         save_restoreSet_Debug(5)\n\
         echo ==manual\n\
         fdbrestore(\"m.sav\")\n\
         epicsThreadSleep 2\n\
         {dbgf}\
         echo ==end\n",
        d = d.display()
    );
    std::fs::write(d.join("st.cmd"), script).unwrap();
    let out = std::process::Command::new(std::env::current_exe().unwrap())
        .args([
            "--exact",
            "autosave_c_whitespace::child_script",
            "--nocapture",
            "--test-threads=1",
        ])
        .env(CHILD, d.join("st.cmd"))
        .output()
        .unwrap();
    assert!(out.status.success(), "{out:?}");
    String::from_utf8_lossy(&out.stdout)
        .lines()
        .map(|l| {
            l.strip_prefix("test autosave_c_whitespace::child_script ... ")
                .unwrap_or(l)
        })
        .filter(|l| {
            l.starts_with("==")
                || l.starts_with("DBF_")
                || l.starts_with("save_restore:do_manual_restore: PVname=")
        })
        .map(|l| l.trim_end().to_string())
        .collect()
}

#[test]
fn only_c_whitespace_frames_a_restored_line() {
    let mut expected = vec!["==boot"];
    expected.extend([
        "DBF_DOUBLE:         3",
        "DBF_DOUBLE:         4",
        "DBF_DOUBLE:         5",
        "DBF_DOUBLE:         0",
    ]);
    // The `dbpf`s.
    expected.extend(["DBF_DOUBLE:         0"; 4]);
    expected.extend([
        "==manual",
        "save_restore:do_manual_restore: PVname='A'",
        "save_restore:do_manual_restore: PVname='A'",
        "save_restore:do_manual_restore: PVname='B'",
        "save_restore:do_manual_restore: PVname='C'",
        "DBF_DOUBLE:         3",
        "DBF_DOUBLE:         4",
        "DBF_DOUBLE:         5",
        "DBF_DOUBLE:         0",
        "==end",
    ]);
    assert_eq!(console(), expected);
}
