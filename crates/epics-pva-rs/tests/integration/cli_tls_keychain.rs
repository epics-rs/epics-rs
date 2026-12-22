//! A tool whose environment names a TLS keychain that cannot be loaded says
//! why once and exits 1. Two of them, pvmonitor and pvlist, otherwise exit 0
//! whatever happens to their operations.

// Host-only: drives the built CLI binaries out of process, and those are
// the tokio-backend builds.
#![cfg(tokio_backend)]

use std::process::Command;

#[test]
fn a_tool_with_an_unloadable_keychain_says_so_and_exits_1() {
    let missing = std::env::temp_dir().join("no-such-dir").join("client.p12");
    for (exe, args) in [
        (env!("CARGO_BIN_EXE_pvget-rs"), &["TST:PV"][..]),
        (env!("CARGO_BIN_EXE_pvput-rs"), &["TST:PV", "1"]),
        (env!("CARGO_BIN_EXE_pvinfo-rs"), &["TST:PV"]),
        (env!("CARGO_BIN_EXE_pvcall-rs"), &["TST:PV"]),
        (env!("CARGO_BIN_EXE_pvmonitor-rs"), &["TST:PV"]),
        (env!("CARGO_BIN_EXE_pvlist-rs"), &["127.0.0.1:1"]),
    ] {
        let out = Command::new(exe)
            .args(args)
            .env("EPICS_PVA_TLS_KEYCHAIN", &missing)
            .output()
            .expect("run CLI");
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert_eq!(out.status.code(), Some(1), "{exe}: {stderr:?}");
        assert_eq!(stderr.lines().count(), 1, "{exe}: {stderr:?}");
        assert!(stderr.contains("TLS configuration"), "{exe}: {stderr:?}");
        assert!(
            stderr.contains(&*missing.to_string_lossy()),
            "{exe}: {stderr:?}"
        );
    }
}
