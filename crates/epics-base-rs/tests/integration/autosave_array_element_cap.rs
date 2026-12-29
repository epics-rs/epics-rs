//! An `@array@` element keeps its first 39 characters and skips the rest to
//! its closing quote (`SR_array_restore`, dbrestore.c:571;
//! `manual_array_restore`, save_restore.c:3045), so 39 zeros then `12` restores
//! 0. The expected lines are the C oracle IOC's for the same record, files
//! and script.

use std::sync::{Arc, Mutex};

use epics_base_rs::server::autosave::AutosaveStartupConfig;
use epics_base_rs::server::ioc_app::IocApplication;

use crate::autosave_wait;

const CHILD: &str = "AUTOSAVE_ARRAY_ELEMENT_CAP_SCRIPT";

const DB: &str = r#"
record(waveform, "W") { field(FTVL, "DOUBLE") field(NELM, "4") }
"#;

const HEADER: &str =
    "# save/restore V5.x\tAutomatically generated - DO NOT MODIFY - 261020-120000\n";

/// The st.cmd, in the child only.
#[epics_macros_rs::epics_test]
async fn child_script() {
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
        .run(|config| async move {
            if let Some(mgr) = config.autosave_manager {
                mgr.shutdown();
            }
            Ok(())
        })
        .await
        .unwrap();
}

#[test]
fn an_element_keeps_its_first_39_characters() {
    let dir = tempfile::tempdir().unwrap();
    let d = dir.path();
    let sav = format!(
        "{HEADER}W @array@ {{ \"{}12\" \"7\" }}\n<END>\n",
        "0".repeat(39)
    );
    std::fs::write(d.join("a.db"), DB).unwrap();
    std::fs::write(d.join("x.req"), "W\n").unwrap();
    std::fs::write(d.join("b.sav"), &sav).unwrap();
    std::fs::write(d.join("m.sav"), &sav).unwrap();
    let script = format!(
        "dbLoadRecords(\"{d}/a.db\")\n\
         set_requestfile_path(\"{d}\")\n\
         set_savefile_path(\"{d}\")\n\
         save_restoreSet_DatedBackupFiles(0)\n\
         set_pass1_restoreFile(\"b.sav\")\n\
         iocInit\n\
         echo ==boot\n\
         dbgf W\n\
         create_manual_set(\"x.req\")\n\
         wait_ops_served\n\
         dbpf W 9\n\
         echo ==manual\n\
         fdbrestore(\"m.sav\")\n\
         wait_ops_served\n\
         dbgf W\n\
         echo ==end\n",
        d = d.display()
    );
    std::fs::write(d.join("st.cmd"), script).unwrap();
    let mut child = own_process::Child::new("autosave_array_element_cap::child_script");
    child.command().env(CHILD, d.join("st.cmd"));
    let out = child.output();
    assert!(out.status.success(), "{out:?}");
    let stdout: Vec<String> = String::from_utf8_lossy(&out.stdout)
        .lines()
        .filter(|l| l.starts_with("==") || l.starts_with("DBF_"))
        .map(|l| l.trim_end().to_string())
        .collect();
    assert_eq!(
        stdout,
        [
            "==boot",
            "DBF_DOUBLE[2]:      0         7",
            "DBF_DOUBLE:         9",
            "==manual",
            "DBF_DOUBLE[2]:      0         7",
            "==end",
        ],
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
}
