//! A name with no value restores "": C's `sscanf` reads the line end as
//! the separator and empties the value when it matched fewer than three
//! (dbrestore.c:889-890, save_restore.c:3322-3323). The expected lines are
//! the C oracle IOC's for the same records, file and script.

use std::sync::{Arc, Mutex};

use epics_base_rs::server::autosave::AutosaveStartupConfig;
use epics_base_rs::server::ioc_app::IocApplication;

const CHILD: &str = "AUTOSAVE_NAME_WITHOUT_VALUE_SCRIPT";

const DB: &str = r#"
record(stringin, "S1") { field(VAL, "x") }
record(stringin, "S2") { field(VAL, "x") }
record(stringin, "S3") { field(VAL, "x") }
"#;

const SAV: &str = "# save/restore V5.x\tAutomatically generated - DO NOT MODIFY - 261020-120000\n\
S1\n\
S2\r\n\
S3 \n\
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

/// The child's markers and `dbgf` lines.
fn console() -> Vec<String> {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path();
    std::fs::write(d.join("a.db"), DB).unwrap();
    std::fs::write(d.join("x.req"), "S1\n").unwrap();
    std::fs::write(d.join("m.sav"), SAV).unwrap();
    let dbgf = "dbgf S1\ndbgf S2\ndbgf S3\n";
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
         dbpf S1 y\ndbpf S2 y\ndbpf S3 y\n\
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
            "autosave_name_without_value::child_script",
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
            l.strip_prefix("test autosave_name_without_value::child_script ... ")
                .unwrap_or(l)
        })
        .filter(|l| l.starts_with("==") || l.starts_with("DBF_"))
        .map(|l| l.trim_end().to_string())
        .collect()
}

#[test]
fn a_name_without_a_value_restores_empty() {
    let empty = "DBF_STRING:         \"\"";
    let mut expected = vec!["==boot"];
    expected.extend([empty; 3]);
    // The `dbpf`s.
    expected.extend(["DBF_STRING:         \"y\""; 3]);
    expected.push("==manual");
    expected.extend([empty; 3]);
    expected.push("==end");
    assert_eq!(console(), expected);
}
