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

    // pvxget binds the number on the wildcard for beacons.
    let search = named_port::HeldPort::udp();
    let cfg = PvaServerConfig {
        tcp_port: 0,
        udp_port: search.port,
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

fn pvxs_test_certificates() -> PathBuf {
    super::interop_helpers::pvxs_tls_home()
        .expect("a TLS-enabled pvxs tree (set PVXS_TLS_HOME)")
        .join("test")
        .join(format!("O.{}", super::interop_helpers::pvxs_arch()))
}

/// A softIocPVX that serves `TLS:AI` as 4.5 on the keychain `server`, and
/// where it serves it over TLS and takes a SEARCH.
fn tls_soft_ioc_pvx(
    dir: &std::path::Path,
    certs: &std::path::Path,
    server: &str,
) -> (
    impl Sized + use<>,
    std::net::SocketAddr,
    u16,
    super::interop_helpers::PvxsLogs,
) {
    use super::interop_helpers::{PvxsLogs, SOFT_IOC_PVX, ioc_ready, soft_ioc_pvx_command};

    let db = dir.join("t.db");
    std::fs::write(&db, "record(ai, \"TLS:AI\") { field(VAL, \"4.5\") }\n").expect("write db");
    let logs = PvxsLogs::in_dir(dir, server);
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
    let (ioc, ports) =
        super::interop_helpers::start_pvxs(&logs, build, |ports, text| ioc_ready(&at(ports), text))
            .unwrap();
    let (addr, search) = (at(&ports), ports[2].port);
    ((ioc, ports), addr, search, logs)
}

/// pvxs's certificates have a CommonName and no subjectAltName.
#[test]
fn interop_tls_an_environment_client_reads_a_pvxs_tls_server() {
    use epics_pva_rs::config::Endpoint;
    use epics_pva_rs::pvdata::ScalarValue;

    let certs = pvxs_test_certificates();
    let ca = certs.join("ca.p12");
    let keychain = ca.to_str().unwrap();
    if own_process::rerun_with_env(&[("EPICS_PVA_TLS_KEYCHAIN", keychain)]) {
        return;
    }
    let dir = tempfile::tempdir().expect("tempdir");
    // One signed by an intermediate, one by the root.
    for server in ["server1.p12", "superserver1.p12"] {
        let (_ioc, at, search, logs) = tls_soft_ioc_pvx(dir.path(), &certs, server);
        let builder = || {
            let env = epics_pva_rs::auth::load_client_config().unwrap().unwrap();
            epics_pva_rs::client_native::context::PvaClient::builder()
                .timeout(fact_budget::FACT_BUDGET)
                .auto_addr_list(false)
                .with_tls(Arc::new(env))
        };
        let search = Endpoint::parse("127.0.0.1", search).unwrap();
        for (found, client) in [
            ("by its address", builder().server_addr(at)),
            ("by UDP", builder().addr_list(vec![search])),
        ] {
            let got = tokio::runtime::Runtime::new()
                .unwrap()
                .block_on(client.try_build().unwrap().pvget("TLS:AI"))
                .unwrap_or_else(|e| panic!("{server} {found}: {e}\n{}", logs.text()));
            let epics_pva_rs::pvdata::PvField::Structure(got) = got else {
                panic!("{server} {found}: {got:?}");
            };
            assert_eq!(got.get_value(), Some(&ScalarValue::Double(4.5)), "{server}");
        }
    }
}

/// pvxs `tls` takes no TLS session up again (`ossl.cpp:351` sets no session id
/// context), so a client that offered one was refused.
#[test]
fn interop_tls_a_cut_client_is_back_at_a_pvxs_tls_server_by_its_next_circuit() {
    use std::sync::atomic::{AtomicUsize, Ordering};

    let certs = pvxs_test_certificates();
    let keychain = certs.join("client1.p12");
    if own_process::rerun_with_env(&[("EPICS_PVA_TLS_KEYCHAIN", keychain.to_str().unwrap())]) {
        return;
    }
    let dir = tempfile::tempdir().expect("tempdir");
    let (_ioc, server, _, logs) = tls_soft_ioc_pvx(dir.path(), &certs, "server1.p12");
    let env = epics_pva_rs::auth::load_client_config().unwrap().unwrap();
    tokio::runtime::Runtime::new().unwrap().block_on(async {
        let relay = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let client = epics_pva_rs::client_native::context::PvaClient::builder()
            .timeout(fact_budget::FACT_BUDGET)
            .server_addr(relay.local_addr().unwrap())
            .with_tls(Arc::new(env))
            .try_build()
            .unwrap();
        let circuits = Arc::new(AtomicUsize::new(0));
        let cut = Arc::new(tokio::sync::Notify::new());
        tokio::spawn({
            let (circuits, cut) = (circuits.clone(), cut.clone());
            async move {
                loop {
                    let (mut client, _) = relay.accept().await.unwrap();
                    circuits.fetch_add(1, Ordering::SeqCst);
                    let cut = cut.clone();
                    tokio::spawn(async move {
                        let mut server = tokio::net::TcpStream::connect(server).await.unwrap();
                        tokio::select! {
                            _ = tokio::io::copy_bidirectional(&mut client, &mut server) => {}
                            () = cut.notified() => {}
                        }
                    });
                }
            }
        });
        let (up, mut watched) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let down = up.clone();
        let _watch = client
            .connect("TLS:AI")
            .on_connect(move || up.send(true).unwrap_or_default())
            .on_disconnect(move || down.send(false).unwrap_or_default())
            .exec()
            .await
            .unwrap();
        for circuit in 1..=3 {
            client
                .pvget("TLS:AI")
                .await
                .unwrap_or_else(|e| panic!("circuit {circuit}: {e}\n{}", logs.text()));
            assert_eq!(circuits.load(Ordering::SeqCst), circuit, "{}", logs.text());
            while watched.recv().await != Some(true) {}
            cut.notify_waiters();
            while watched.recv().await != Some(false) {}
        }
    });
}

/// The certificate is valid when `openssl` saves its session, and has expired
/// when it offers it.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn interop_tls_an_openssl_client_is_verified_again_with_a_saved_session() {
    use crate::tls::{Clock, expiring_leaf, make_ca, make_leaf, roots_of};
    use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedSource};
    use std::io::{BufRead as _, BufReader, Read as _};

    let _ = rustls::crypto::ring::default_provider().install_default();
    let (ca, ca_key) = make_ca("Site CA");
    let (leaf, leaf_key) = expiring_leaf(&ca, &ca_key);
    let dir = tempfile::tempdir().expect("tempdir");
    let identity = dir.path().join("client.pem");
    std::fs::write(&identity, leaf.pem() + &leaf_key.serialize_pem()).unwrap();

    for version in rustls::ALL_VERSIONS {
        for require_client_cert in [true, false] {
            let what = format!("{:?}, require {require_client_cert}", version.version);
            let clients = rustls::server::WebPkiClientVerifier::builder(roots_of(&[&ca]));
            let clients = if require_client_cert {
                clients.build()
            } else {
                clients.allow_unauthenticated().build()
            };
            let (server_cert, server_key) = make_leaf("server", &ca, &ca_key);
            let clock = Clock::before_the_end();
            let mut config = rustls::ServerConfig::builder_with_protocol_versions(&[version])
                .with_client_cert_verifier(clients.unwrap())
                .with_single_cert(vec![server_cert], server_key)
                .unwrap();
            config.time_provider = clock.clone();
            let server = PvaServer::start(
                Arc::new(SharedSource::new()),
                PvaServerConfig {
                    tls: Some(Arc::new(epics_pva_rs::auth::TlsServerConfig {
                        config: Arc::new(config),
                        require_client_cert,
                        trust_roots: roots_of(&[&ca]),
                    })),
                    ..PvaServerConfig::isolated()
                },
            )
            .unwrap();
            let session = dir
                .path()
                .join(format!("{require_client_cert}-{version:?}"));
            let connect = |with_session: &str| {
                let mut openssl = std::process::Command::new("openssl");
                openssl
                    .args(["s_client", "-ign_eof", "-connect"])
                    .arg(server.tls_addr().unwrap().to_string())
                    .arg(match version.version {
                        rustls::ProtocolVersion::TLSv1_2 => "-tls1_2",
                        _ => "-tls1_3",
                    })
                    .arg("-cert")
                    .arg(&identity)
                    .arg("-key")
                    .arg(&identity)
                    .stdin(Stdio::null())
                    .stdout(Stdio::piped())
                    .stderr(Stdio::piped());
                if with_session == "-sess_out" || session.exists() {
                    openssl.arg(with_session).arg(&session);
                }
                let mut openssl = openssl.spawn().expect("the openssl CLI");
                // A server that lets it in starts with the magic of PVA.
                let mut said = Vec::new();
                BufReader::new(openssl.stdout.take().unwrap())
                    .read_until(0xCA, &mut said)
                    .unwrap();
                let _ = openssl.kill();
                openssl.wait().unwrap();
                let let_in = said.last() == Some(&0xCA);
                let mut said = String::from_utf8_lossy(&said).into_owned();
                let mut stderr = openssl.stderr.take().unwrap();
                stderr.read_to_string(&mut said).unwrap();
                (let_in, said)
            };
            let (let_in, said) = tokio::task::block_in_place(|| connect("-sess_out"));
            assert!(let_in, "{what}: {said}");
            clock.pass_the_end();
            let (let_in, said) = tokio::task::block_in_place(|| connect("-sess_in"));
            assert!(!let_in, "{what}: {said}");
            assert!(said.contains("certificate expired"), "{what}: {said}");
            server.stop();
        }
    }
}
