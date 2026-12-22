//! `ca-lint-rs` exits 0 on a setup the tools and an IOC run with, and still
//! names the faults it is there to find.

use std::collections::BTreeSet;
use std::path::Path;

/// The exit code and stdout of `ca-lint-rs args` with only `env` for its
/// `EPICS_CA*` variables.
fn lint(args: &[&str], env: &[(&str, &str)]) -> (Option<i32>, String) {
    let mut cmd = own_process::command(env!("CARGO_BIN_EXE_ca-lint-rs"));
    for (name, _) in std::env::vars_os() {
        if name.to_string_lossy().starts_with("EPICS_CA") {
            cmd.env_remove(name);
        }
    }
    let out = cmd
        .args(args)
        .envs(env.iter().copied())
        .output()
        .expect("spawn ca-lint-rs");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
    )
}

fn lint_file(option: &str, text: &str) -> (Option<i32>, String) {
    let dir = tempfile::tempdir().expect("temp dir");
    let file = dir.path().join("linted");
    std::fs::write(&file, text).expect("write the linted file");
    lint(&[option, file.to_str().expect("a UTF-8 path")], &[])
}

#[test]
fn an_environment_the_client_runs_with_is_clean() {
    for env in [
        &[
            ("EPICS_CA_ADDR_LIST", "10.0.0.1"),
            ("EPICS_CA_AUTO_ADDR_LIST", "NO"),
        ][..],
        &[("EPICS_CA_ADDR_LIST", "localhost ioc-1:5070 10.0.0.255")],
        &[("EPICS_CA_CONN_TMO", " 30 ")],
    ] {
        let (code, out) = lint(&["--env"], env);
        assert_eq!(code, Some(0), "{env:?}: {out}");
    }
}

#[test]
fn an_environment_fault_is_named() {
    for (env, code, said) in [
        (
            ("EPICS_CAS_ATUO_BEACON_ADDR_LIST", "NO"),
            1,
            "EPICS_CAS_ATUO_BEACON_ADDR_LIST is not a recognized",
        ),
        (("EPICS_CA_ADDR_LIST", "10,0,0,1"), 1, "\"10,0,0,1\""),
        (("EPICS_CA_CONN_TMO", "30s"), 2, "is not a number"),
    ] {
        let (got, out) = lint(&["--env"], &[env]);
        assert_eq!(got, Some(code), "{env:?}: {out}");
        assert!(out.contains(said), "{env:?}: {out}");
    }
}

/// Every `"EPICS_CA…"` literal of the workspace's sources is a variable some
/// crate reads.
#[test]
fn every_variable_the_crates_read_is_recognized() {
    let crates = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap();
    let mut names = BTreeSet::new();
    let mut dirs: Vec<_> = std::fs::read_dir(crates)
        .expect("list the crates")
        .map(|e| e.expect("a crate directory").path().join("src"))
        .filter(|src| src.is_dir())
        .collect();
    while let Some(dir) = dirs.pop() {
        for entry in std::fs::read_dir(&dir).expect("list a source directory") {
            let path = entry.expect("a source file").path();
            if path.is_dir() {
                dirs.push(path);
            } else if path.extension().is_some_and(|e| e == "rs") {
                let text = std::fs::read_to_string(&path).expect("read a source file");
                names.extend(
                    text.split('"')
                        .filter(|s| s.starts_with("EPICS_CA_") || s.starts_with("EPICS_CAS_"))
                        .filter(|s| {
                            s.bytes()
                                .all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_')
                        })
                        .map(str::to_owned),
                );
            }
        }
    }
    assert!(names.contains("EPICS_CAS_SEND_TMO"), "{names:?}");
    let env: Vec<(&str, &str)> = names.iter().map(|n| (n.as_str(), "1.")).collect();
    let (code, out) = lint(&["--env"], &env);
    assert_eq!(code, Some(0), "{out}");
}

#[test]
fn a_database_an_ioc_loads_is_clean() {
    for db in [
        r#"record(ai, "A") {} record(ai, "A") { field(DESC, "more") }"#,
        r#"record(ai, "A") {} record("*", "A") { field(DESC, "more") }"#,
        r##"record(ai, "A") {} record("#", "A") {} record(bo, "A") {}"##,
        r#"record(ai, "XF:1-OP{Mono}E+I[1]<a>;") {}"#,
    ] {
        let (code, out) = lint_file("--db", db);
        assert_eq!(code, Some(0), "{db}: {out}");
    }
}

#[test]
fn a_database_fault_is_named() {
    for (db, code, said) in [
        (
            r#"record(ai, "A") {} record(bo, "A") {}"#,
            2,
            "declared as ai and again as bo",
        ),
        (r#"record(ai, "A/B") {}"#, 1, "unusual character '/'"),
    ] {
        let (got, out) = lint_file("--db", db);
        assert_eq!(got, Some(code), "{db}: {out}");
        assert!(out.contains(said), "{db}: {out}");
    }
}

#[test]
fn an_acf_whose_default_group_grants_nothing_warns() {
    let (code, out) = lint_file("--acf", "ASG(DEFAULT) { RULE(1, READ) }");
    assert_eq!(code, Some(0), "{out}");
    for acf in [
        "ASG(OPS) { RULE(1, WRITE) }",
        "ASG(DEFAULT) ASG(OPS) { RULE(1, WRITE) }",
    ] {
        let (code, out) = lint_file("--acf", acf);
        assert_eq!(code, Some(1), "{acf}: {out}");
        assert!(out.contains("ASG DEFAULT has no RULE"), "{acf}: {out}");
    }
}
