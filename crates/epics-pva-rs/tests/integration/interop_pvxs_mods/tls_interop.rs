//! TLS handshake cross-impl.
//!
//! The master pvxs build (used by every other interop test) is
//! linked WITHOUT OpenSSL — the TLS feature lives on the
//! `origin/tls` branch and is built into a separate worktree
//! (`PVXS_TLS_HOME`, or a `pvxs-tls` sibling — see
//! `interop_helpers::pvxs_tls_home`). We prefer that build when present; if
//! neither install exposes the `EPICS_PVA_TLS_KEYCHAIN` env var
//! in `pvxinfo -D` output, the test fails.
//!
//! When pvxs DOES have TLS:
//! - Generate a self-signed cert + private key via `rcgen`.
//! - Write a PKCS#12 keychain (pvxs's only on-disk format).
//! - Build a Rust `TlsServerConfig` from the rustls primitives.
//! - Spin up a Rust PVA server with that config.
//! - Run pvxs `pvxget` with `EPICS_PVA_TLS_KEYCHAIN=<p12>`.
//! - Assert pvxget succeeds and round-trips the value.
//!
//! The other way round, a client on the environment's keychain reads a TLS
//! softIocPVX that runs on the certificates pvxs makes for its own tests.
//!
//! The Rust↔Rust handshake is already covered by `tests/integration/tls.rs`.

#![cfg(tokio_backend)]

use super::interop_helpers::{PvxsOutput, pvxs_command};
use std::path::PathBuf;
use std::process::Stdio;
use std::sync::Arc;
use std::time::Duration;

fn locate_tls_binary(name: &str) -> PathBuf {
    find_tls_binary(name).unwrap_or_else(|| {
        panic!(
            "TLS-enabled pvxs binary `{name}` not found (set PVXS_TLS_HOME, or keep the \
             worktree as a `pvxs-tls` sibling)"
        )
    })
}

fn find_tls_binary(name: &str) -> Option<PathBuf> {
    if let Some(root) = super::interop_helpers::pvxs_tls_home() {
        let p = root
            .join("bin")
            .join(super::interop_helpers::pvxs_arch())
            .join(name);
        if p.is_file() {
            return Some(p);
        }
    }
    super::interop_helpers::locate_pvxs(name)
}

/// Probe the located pvxs binary for TLS support. `pvxinfo -D` of
/// a TLS-enabled build shows `EPICS_PVA_TLS_KEYCHAIN=` (env var
/// printed even when empty); the non-TLS build has neither the
/// env var nor any TLS markers in its config dump.
///
/// `false` means ONE thing: there is no TLS-enabled pvxs to test against.
/// It used to mean that OR "the binary is there and will not run", and the
/// second reading turned a broken tree into a skip, which reports as a pass
/// and verifies nothing.
fn pvxs_has_tls() -> bool {
    let pvxinfo = locate_tls_binary("pvxinfo");
    let mut cmd = pvxs_command(&pvxinfo);
    cmd.arg("-D").stdout(Stdio::piped()).stderr(Stdio::piped());
    // Located, so a refusal to run is a broken checkout, not a missing one.
    let out = cmd
        .pvxs_output()
        .unwrap_or_else(|e| panic!("{} was located but would not run: {e}", pvxinfo.display()));
    let s =
        String::from_utf8_lossy(&out.stdout).to_string() + &String::from_utf8_lossy(&out.stderr);
    s.contains("EPICS_PVA_TLS_KEYCHAIN")
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn interop_tls_a_pvxget_over_tls_to_rust_server() {
    assert!(
        pvxs_has_tls(),
        "the located pvxs has no TLS support (`pvxinfo -D` lacks EPICS_PVA_TLS_KEYCHAIN); \
         rebuild pvxs on the `origin/tls` branch with libevent+OpenSSL, or set PVXS_TLS_HOME. \
         Rust-side TLS is covered by tests/integration/tls.rs"
    );
    let pvxget = locate_tls_binary("pvxget");

    // CA cert + leaf cert signed by CA. pvxs's TLS client refuses
    // a bare self-signed leaf ("invalid cert chain"); both sides
    // must trust a root CA, and the leaf must chain to it.
    let mut ca_params = rcgen::CertificateParams::new(Vec::new()).expect("ca params");
    ca_params
        .distinguished_name
        .push(rcgen::DnType::CommonName, "rust-pva-test-ca");
    ca_params.is_ca = rcgen::IsCa::Ca(rcgen::BasicConstraints::Unconstrained);
    let ca_key = rcgen::KeyPair::generate().expect("ca key");
    let ca_cert = ca_params.self_signed(&ca_key).expect("ca self-signed");

    let mut leaf_params =
        rcgen::CertificateParams::new(vec!["localhost".into(), "127.0.0.1".into()])
            .expect("leaf params");
    leaf_params
        .distinguished_name
        .push(rcgen::DnType::CommonName, "rust-pva-server".to_string());
    leaf_params.is_ca = rcgen::IsCa::ExplicitNoCa;
    let leaf_key = rcgen::KeyPair::generate().expect("leaf key");
    let leaf_cert = leaf_params
        .signed_by(&leaf_key, &ca_cert, &ca_key)
        .expect("leaf signed by ca");
    let cert_der_vec = leaf_cert.der().to_vec();
    let key_der_vec = leaf_key.serialize_der();

    // Not a skip: a scratch directory is this test's own artefact, not an
    // absent prerequisite, so failing to make one is a failure.
    let dir = tempfile::tempdir().expect("tempdir");

    // pvxs's keychain loader expects PKCS#12 — its OpenSSL backend
    // calls `d2i_PKCS12_bio` (`ossl.cpp:241`, pvxs `tls` `b3a10bf0`), which rejects PEM
    // input with `wrong tag`. Write the leaf PEM (cert + key) and
    // the CA cert PEM, then bundle into PKCS#12 via openssl CLI.
    let leaf_pem_path = dir.path().join("leaf.pem");
    let leaf_pem = format!("{}\n{}\n", leaf_cert.pem(), leaf_key.serialize_pem());
    std::fs::write(&leaf_pem_path, &leaf_pem).expect("write leaf pem");
    let ca_pem_path = dir.path().join("ca.pem");
    std::fs::write(&ca_pem_path, ca_cert.pem()).expect("write ca pem");
    let p12_path = dir.path().join("server.p12");
    let p12_out = std::process::Command::new("openssl")
        .args(["pkcs12", "-export", "-out"])
        .arg(&p12_path)
        .args(["-inkey"])
        .arg(&leaf_pem_path)
        .args(["-in"])
        .arg(&leaf_pem_path)
        .args(["-certfile"])
        .arg(&ca_pem_path)
        .args(["-passout", "pass:"])
        .output();
    // `Err` is the openssl CLI being absent -- a missing prerequisite, so a
    // skip. `Ok(!success)` is the CLI running and refusing our own PEM: that
    // is this test's artefact failing to build, and a skip would report it
    // as a pass.
    match p12_out {
        Ok(o) if o.status.success() => {}
        Ok(o) => panic!(
            "openssl pkcs12 -export failed: {}",
            String::from_utf8_lossy(&o.stderr)
        ),
        Err(e) => panic!("openssl CLI not available: {e}"),
    }

    // Build Rust TlsServerConfig from the in-memory cert/key.
    use rustls::pki_types::{CertificateDer, PrivateKeyDer, PrivatePkcs8KeyDer};
    use rustls::{RootCertStore, ServerConfig};
    let cert_der = CertificateDer::from(cert_der_vec);
    let key_der: PrivateKeyDer<'static> = PrivatePkcs8KeyDer::from(key_der_vec).into();
    let rustls_cfg = ServerConfig::builder()
        .with_no_client_auth()
        .with_single_cert(vec![cert_der], key_der)
        .expect("rustls server cfg");
    let tls_cfg = epics_pva_rs::auth::TlsServerConfig {
        config: Arc::new(rustls_cfg),
        require_client_cert: false,
        trust_roots: std::sync::Arc::new(RootCertStore::empty()),
    };

    use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
    use epics_pva_rs::server_native::PvaServer;
    use epics_pva_rs::server_native::{PvaServerConfig, SharedPV, SharedSource};

    let pv = SharedPV::new();
    pv.open(
        FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
        },
        PvField::Structure(PvStructure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), PvField::Scalar(ScalarValue::Int(777)))],
        }),
    )
    .unwrap();
    let src = SharedSource::new();
    src.add("TLS:PV", pv);

    let cfg = PvaServerConfig {
        tcp_port: 0,
        tls: Some(Arc::new(tls_cfg)),
        ..PvaServerConfig::isolated()
    };
    let server = PvaServer::start(Arc::new(src), cfg).expect("server start");
    let addr = server.tcp_addr();
    let server_str = format!("127.0.0.1:{}", addr.port());

    // pvxs client name-server flow needs a plain-TCP query
    // BEFORE doing TLS, which our TLS-only Rust listener refuses.
    // Switch to UDP search: Rust's UDP responder advertises "tls"
    // protocol + tcp_port; pvxs client then opens a fresh TCP →
    // TLS connection to that port.
    let pvxget_p = pvxget.clone();
    let server_udp_port = server.report().udp_port;
    let server_addr_list = format!("127.0.0.1:{server_udp_port}");
    let server_tcp_port = addr.port();
    let _ = server_str;
    let cert_path = p12_path.clone();
    let out = tokio::task::spawn_blocking(move || {
        pvxs_command(&pvxget_p)
            .arg("-w")
            .arg("3")
            .arg("TLS:PV")
            .env("EPICS_PVA_AUTO_ADDR_LIST", "NO")
            .env("EPICS_PVA_ADDR_LIST", &server_addr_list)
            .env("EPICS_PVA_BROADCAST_PORT", server_udp_port.to_string())
            .env("EPICS_PVA_SERVER_PORT", server_tcp_port.to_string())
            .env("EPICS_PVA_NAME_SERVERS", "")
            .env("EPICS_PVA_TLS_KEYCHAIN", cert_path.display().to_string())
            .env("EPICS_PVA_TLS_OPTIONS", "")
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .pvxs_output()
            .expect("pvxget exec")
    })
    .await
    .expect("join pvxget");

    server.stop();
    tokio::time::sleep(Duration::from_millis(50)).await;

    let stdout = String::from_utf8_lossy(&out.stdout).to_string();
    let stderr = String::from_utf8_lossy(&out.stderr).to_string();
    assert!(
        out.status.success(),
        "pvxget over TLS failed exit={:?}\nstdout: {stdout}\nstderr: {stderr}",
        out.status,
    );
    assert!(
        stdout.contains("value int32_t = 777"),
        "TLS round-trip missing expected value.\n{stdout}",
    );
}

/// pvxs's certificates have a CommonName and no subjectAltName.
#[test]
fn interop_tls_an_environment_client_reads_a_pvxs_tls_server() {
    use super::interop_helpers::{PvxsLogs, SOFT_IOC_PVX, ioc_ready, soft_ioc_pvx_command};
    use super::interop_helpers::{pvxs_arch, pvxs_tls_home, start_pvxs};
    use epics_pva_rs::pvdata::ScalarValue;

    let root = pvxs_tls_home().expect("a TLS-enabled pvxs tree (set PVXS_TLS_HOME)");
    let certs = root.join("test").join(format!("O.{}", pvxs_arch()));
    let ca = certs.join("ca.p12");
    let keychain = ca.to_str().unwrap();
    if own_process::rerun_with_env(&[("EPICS_PVA_TLS_KEYCHAIN", keychain)]) {
        return;
    }
    let dir = tempfile::tempdir().expect("tempdir");
    let db = dir.path().join("t.db");
    std::fs::write(&db, "record(ai, \"TLS:AI\") { field(VAL, \"4.5\") }\n").expect("write db");
    // One signed by an intermediate, one by the root.
    for server in ["server1.p12", "superserver1.p12"] {
        let logs = PvxsLogs::in_dir(dir.path(), server);
        let build = || {
            let ca = named_port::HeldPort::tcp_and_udp();
            let tls = named_port::HeldPort::tcp();
            let bin = locate_tls_binary(SOFT_IOC_PVX);
            let (mut cmd, [tcp, search]) = soft_ioc_pvx_command(&bin, &db, ca.port);
            cmd.env("EPICS_PVAS_TLS_KEYCHAIN", certs.join(server))
                .env("EPICS_PVAS_TLS_PORT", tls.port.to_string());
            (cmd, [tls, tcp, search, ca])
        };
        let at = |ports: &[named_port::HeldPort; 4]| ([127, 0, 0, 1], ports[0].port).into();
        let (_ioc, ports) =
            start_pvxs(&logs, build, |ports, text| ioc_ready(&at(ports), text)).unwrap();
        let env = epics_pva_rs::auth::load_client_config().unwrap().unwrap();
        let client = epics_pva_rs::client_native::context::PvaClient::builder()
            .timeout(fact_budget::FACT_BUDGET)
            .server_addr(at(&ports))
            .with_tls(Arc::new(env))
            .try_build()
            .unwrap();
        let got = tokio::runtime::Runtime::new()
            .unwrap()
            .block_on(client.pvget("TLS:AI"))
            .unwrap_or_else(|e| panic!("{server}: {e}\n{}", logs.text()));
        let epics_pva_rs::pvdata::PvField::Structure(got) = got else {
            panic!("{server}: {got:?}");
        };
        assert_eq!(got.get_value(), Some(&ScalarValue::Double(4.5)), "{server}");
    }
}
