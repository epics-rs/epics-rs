//! A tool whose environment names a TLS keychain that cannot be loaded says
//! why once and exits 1. Two of them, pvmonitor and pvlist, otherwise exit 0
//! whatever happens to their operations.

// Host-only: drives the built CLI binaries out of process, and those are
// the tokio-backend builds.
#![cfg(tokio_backend)]

use std::process::Command;
use std::sync::Arc;

use epics_pva_rs::nt::typed::TypedNT;
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};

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

/// pvxs's `intermediateCA.p12` is such a keychain. The tools go on, and a
/// server without TLS answers them.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_ca_with_its_key_as_the_keychain_reads_a_plaintext_server() {
    let ca = |cn: &str| {
        let mut params = rcgen::CertificateParams::new(Vec::new()).unwrap();
        params
            .distinguished_name
            .push(rcgen::DnType::CommonName, cn);
        params.is_ca = rcgen::IsCa::Ca(rcgen::BasicConstraints::Unconstrained);
        (params, rcgen::KeyPair::generate().unwrap())
    };
    let (root, root_key) = ca("rootCA");
    let root = root.self_signed(&root_key).unwrap();
    let (issuing, key) = ca("intermediateCA");
    let issuing = issuing.signed_by(&key, &root, &root_key).unwrap();
    let dir = tempfile::tempdir().unwrap();
    let keychain = dir.path().join("intermediateCA.pem");
    std::fs::write(
        &keychain,
        issuing.pem() + &key.serialize_pem() + &root.pem(),
    )
    .unwrap();

    let pv = SharedPV::new();
    pv.open(f64::descriptor(), f64::to_pv_field(&6.5)).unwrap();
    let source = SharedSource::new();
    source.add("TST:PV", pv);
    let server = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).unwrap();

    let out = tokio::process::Command::new(env!("CARGO_BIN_EXE_pvget-rs"))
        .args(["-w", "60", "TST:PV"])
        .env("EPICS_PVA_TLS_KEYCHAIN", &keychain)
        .env("EPICS_PVA_NAME_SERVERS", server.tcp_addr().to_string())
        .env("EPICS_PVA_ADDR_LIST", "")
        .env("EPICS_PVA_AUTO_ADDR_LIST", "NO")
        .output()
        .await
        .expect("run CLI");
    server.stop();
    let stdout = String::from_utf8_lossy(&out.stdout);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(out.status.success(), "{stderr}");
    assert!(stdout.contains("6.5"), "{stdout}");
    assert_eq!(
        stderr.matches("EPICS_PVA_TLS_KEYCHAIN").count(),
        1,
        "{stderr}"
    );
}
