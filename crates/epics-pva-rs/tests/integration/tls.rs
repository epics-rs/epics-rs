//! TLS end-to-end test.
//!
//! Generates a self-signed certificate at runtime, spins up a server that
//! accepts TLS-only, then connects a client that trusts that exact cert
//! and performs a GET. Confirms that the TCP-over-TLS plumbing in
//! `client_native::server_conn::connect_tls` and the `tokio_rustls`
//! acceptor in `server_native::tcp` actually shake hands and exchange
//! frames.
//!
//! Compiled only with the `tls` feature (ON by default) — without it the
//! crate links no rustls, so there is nothing here to exercise.

#![cfg(tokio_backend)]
#![cfg(feature = "tls")]
#![allow(clippy::manual_async_fn)]
#![cfg(feature = "client")]

use epics_base_rs::types::RecordName;
use epics_pva_rs::server_native::MonitorStream;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use fact_budget::FACT_BUDGET;
use rustls::client::danger::HandshakeSignatureValid;
use rustls::pki_types::{CertificateDer, PrivateKeyDer, PrivatePkcs8KeyDer};
use rustls::server::danger::{ClientCertVerified, ClientCertVerifier};
use rustls::{ClientConfig, RootCertStore, ServerConfig};
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};
use tokio::net::TcpStream;
use tokio::sync::Mutex;

use epics_pva_rs::auth::{TlsClientConfig, TlsServerConfig};
use epics_pva_rs::client_native::context::{AssertedIdentity, PvaClient};
use epics_pva_rs::error::PvaError;
use epics_pva_rs::proto::{Command, WriteExt, encode_string_into};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::PvaServer;
use epics_pva_rs::server_native::{ChannelSource, OpError, PvaServerConfig};

use crate::interop_helpers_raw_client::{ORDER, RawClient, message};

/// Server-side hook invoked once a peer's credentials are resolved.
type AuthCompleteHook = Arc<
    dyn Fn(std::net::SocketAddr, &epics_pva_rs::server_native::tcp::ClientCredentials)
        + Send
        + Sync,
>;

// Generate a self-signed cert + matching key pair for tests.
fn generate_self_signed() -> (CertificateDer<'static>, PrivateKeyDer<'static>) {
    let cert = rcgen::generate_simple_self_signed(vec!["127.0.0.1".to_string()])
        .expect("self-signed cert");
    let cert_der = CertificateDer::from(cert.cert.der().to_vec());
    let key_der: PrivateKeyDer<'static> =
        PrivatePkcs8KeyDer::from(cert.key_pair.serialize_der()).into();
    (cert_der, key_der)
}

// Build a self-signed root CA with the given CommonName.
fn make_ca(cn: &str) -> (rcgen::Certificate, rcgen::KeyPair) {
    let mut params = rcgen::CertificateParams::new(Vec::new()).expect("ca params");
    params.distinguished_name = rcgen::DistinguishedName::new();
    params
        .distinguished_name
        .push(rcgen::DnType::CommonName, cn);
    params.is_ca = rcgen::IsCa::Ca(rcgen::BasicConstraints::Unconstrained);
    let key = rcgen::KeyPair::generate().expect("ca key");
    let cert = params.self_signed(&key).expect("ca self-signed");
    (cert, key)
}

// Build a leaf cert (CN + 127.0.0.1 SAN) signed by `ca`.
fn make_leaf(
    cn: &str,
    ca: &rcgen::Certificate,
    ca_key: &rcgen::KeyPair,
) -> (CertificateDer<'static>, PrivateKeyDer<'static>) {
    let mut params =
        rcgen::CertificateParams::new(vec!["127.0.0.1".to_string()]).expect("leaf params");
    params.distinguished_name = rcgen::DistinguishedName::new();
    params
        .distinguished_name
        .push(rcgen::DnType::CommonName, cn);
    params.is_ca = rcgen::IsCa::ExplicitNoCa;
    let key = rcgen::KeyPair::generate().expect("leaf key");
    let cert = params.signed_by(&key, ca, ca_key).expect("leaf signed");
    let cert_der = CertificateDer::from(cert.der().to_vec());
    let key_der: PrivateKeyDer<'static> = PrivatePkcs8KeyDer::from(key.serialize_der()).into();
    (cert_der, key_der)
}

// Build a CA with the given CommonName, signed by `ca`.
fn make_intermediate(
    cn: &str,
    ca: &rcgen::Certificate,
    ca_key: &rcgen::KeyPair,
) -> (rcgen::Certificate, rcgen::KeyPair) {
    let mut params = rcgen::CertificateParams::new(Vec::new()).expect("intermediate params");
    params.distinguished_name = rcgen::DistinguishedName::new();
    params
        .distinguished_name
        .push(rcgen::DnType::CommonName, cn);
    params.is_ca = rcgen::IsCa::Ca(rcgen::BasicConstraints::Unconstrained);
    let key = rcgen::KeyPair::generate().expect("intermediate key");
    let cert = params
        .signed_by(&key, ca, ca_key)
        .expect("intermediate signed");
    (cert, key)
}

/// A client that trusts `trusted` and presents `identity`.
fn client_config(trusted: &[&rcgen::Certificate], identity: Option<Identity>) -> TlsClientConfig {
    let trust_roots = roots_of(trusted);
    let builder = ClientConfig::builder().with_root_certificates(trust_roots.clone());
    let config = match identity {
        Some(Identity { chain, key }) => builder.with_client_auth_cert(chain, key).unwrap(),
        None => builder.with_no_client_auth(),
    };
    TlsClientConfig {
        config: Arc::new(config),
        trust_roots,
    }
}

#[derive(Clone)]
struct StaticSource {
    inner: Arc<parking_lot::Mutex<std::collections::HashMap<RecordName, PvField>>>,
}

impl StaticSource {
    fn new() -> Self {
        Self {
            inner: Arc::new(parking_lot::Mutex::new(std::collections::HashMap::new())),
        }
    }
    async fn put(&self, name: &str, value: f64) {
        let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
        s.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(value))));
        self.inner
            .lock()
            .insert(RecordName::from(name), PvField::Structure(s));
    }
}

fn nt_scalar_desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

impl ChannelSource for StaticSource {
    fn list_pvs(&self) -> Vec<RecordName> {
        self.inner.lock().keys().cloned().collect::<Vec<_>>()
    }
    fn has_pv(&self, name: &[u8]) -> impl std::future::Future<Output = bool> + Send {
        let inner = self.inner.clone();
        let n = RecordName::from(name);
        async move { inner.lock().contains_key(&n) }
    }
    fn get_introspection(
        &self,
        name: &[u8],
    ) -> impl std::future::Future<Output = Option<FieldDesc>> + Send {
        let inner = self.inner.clone();
        let n = RecordName::from(name);
        async move {
            if inner.lock().contains_key(&n) {
                Some(nt_scalar_desc())
            } else {
                None
            }
        }
    }
    fn get_value(&self, name: &[u8]) -> impl std::future::Future<Output = Option<PvField>> + Send {
        let inner = self.inner.clone();
        let n = RecordName::from(name);
        async move { inner.lock().get(&n).cloned() }
    }
    fn put_value(
        &self,
        _name: &[u8],
        _value: PvField,
    ) -> impl std::future::Future<Output = Result<(), OpError>> + Send {
        async { Ok(()) }
    }
    fn is_writable(&self, _name: &[u8]) -> impl std::future::Future<Output = bool> + Send {
        async { false }
    }
    fn subscribe(
        &self,
        _name: &[u8],
    ) -> impl std::future::Future<Output = Option<MonitorStream<PvField>>> + Send {
        async { None }
    }
}

#[tokio::test]
async fn tls_client_to_tls_server_full_handshake() {
    // Reseed the global rustls crypto provider with ring (otherwise
    // ServerConfig::builder() panics on default-features=false rustls).
    let _ = rustls::crypto::ring::default_provider().install_default();

    let (cert, key) = generate_self_signed();

    // Build server-side TLS config (no client-cert auth).
    let server_cfg = ServerConfig::builder()
        .with_no_client_auth()
        .with_single_cert(vec![cert.clone()], key)
        .expect("server tls config");
    let server_tls = Arc::new(TlsServerConfig {
        config: Arc::new(server_cfg),
        require_client_cert: false,
        trust_roots: Arc::new(RootCertStore::empty()),
    });

    // Build client-side TLS config trusting the server cert.
    let mut roots = RootCertStore::empty();
    roots.add(cert).unwrap();
    let roots = Arc::new(roots);
    let client_cfg = ClientConfig::builder()
        .with_root_certificates(roots.clone())
        .with_no_client_auth();
    let client_tls = Arc::new(TlsClientConfig {
        config: Arc::new(client_cfg),
        trust_roots: roots,
    });

    // Server source.
    let source = Arc::new(StaticSource::new());
    source.put("TLS:PV", 12.5).await;

    let cfg = PvaServerConfig {
        tcp_port: 0,
        udp_port: 0,
        tls_port: 0,
        idle_timeout: Duration::from_secs(60),
        max_connections: 16,
        monitor_queue_depth: 8,
        tls: Some(server_tls),
        ..PvaServerConfig::isolated()
    };
    let server = PvaServer::start(source, cfg).expect("server start");
    tokio::time::sleep(Duration::from_millis(100)).await;

    // Client targeting the TLS server explicitly.
    let server_addr = server.tcp_addr();
    let client = PvaClient::builder()
        .timeout(Duration::from_secs(3))
        .server_addr(server_addr)
        .with_tls(client_tls)
        .build();

    let v = tokio::time::timeout(Duration::from_secs(5), client.pvget("TLS:PV"))
        .await
        .expect("pvget timed out")
        .expect("pvget failed");
    match v {
        PvField::Structure(s) => {
            assert_eq!(s.struct_id, "epics:nt/NTScalar:1.0");
            assert!(matches!(
                s.get_value(),
                Some(ScalarValue::Double(d)) if (d - 12.5).abs() < 1e-9
            ));
        }
        other => panic!("expected NTScalar structure, got {other:?}"),
    }

    server.stop();
}

/// A TLS-enabled server must bind a DEDICATED TLS listener on its own
/// port (default `EPICS_PVAS_TLS_PORT` 5076 / ephemeral when 0),
/// distinct from the plaintext `tcp_port`, and a client addressed
/// straight at that port must complete a TLS handshake + GET. pvxs binds
/// a separate per-interface TLS socket on `effective.tls_port`
/// (src/server.cpp:580-594, `tls` `b3a10bf0`) and advertises it for protoTLS
/// SEARCH (src/server.cpp:835-844). Pre-fix the Rust server had no
/// `tls_port` at all — EPICS_PVAS_TLS_PORT was ignored and TLS was
/// reachable only on the plaintext port.
#[tokio::test]
async fn tls_server_binds_dedicated_tls_port_distinct_from_plaintext() {
    let _ = rustls::crypto::ring::default_provider().install_default();

    let (cert, key) = generate_self_signed();
    let server_cfg = ServerConfig::builder()
        .with_no_client_auth()
        .with_single_cert(vec![cert.clone()], key)
        .expect("server tls config");
    let server_tls = Arc::new(TlsServerConfig {
        config: Arc::new(server_cfg),
        require_client_cert: false,
        trust_roots: Arc::new(RootCertStore::empty()),
    });

    let mut roots = RootCertStore::empty();
    roots.add(cert).unwrap();
    let roots = Arc::new(roots);
    let client_cfg = ClientConfig::builder()
        .with_root_certificates(roots.clone())
        .with_no_client_auth();
    let client_tls = Arc::new(TlsClientConfig {
        config: Arc::new(client_cfg),
        trust_roots: roots,
    });

    let source = Arc::new(StaticSource::new());
    source.put("TLS:PV", 7.5).await;

    // Ephemeral plaintext AND TLS ports (both 0 via `isolated()`): the
    // runtime must bind two DISTINCT TCP listeners and stamp both back.
    let cfg = PvaServerConfig {
        tls: Some(server_tls),
        ..PvaServerConfig::isolated()
    };
    let server = epics_pva_rs::server_native::PvaServer::start(source, cfg).expect("server start");

    let report = server.report();
    assert!(report.tls_enabled, "TLS must be enabled");
    assert_ne!(report.tls_port, 0, "a dedicated TLS port must be bound");
    assert_ne!(
        report.tls_port, report.tcp_port,
        "the TLS listener must bind a port distinct from the plaintext port"
    );

    // The dedicated TLS endpoint must actually serve TLS: connect straight
    // at tls_addr() (NOT the plaintext tcp port) and GET.
    let tls_addr = server.tls_addr().expect("tls_addr present when TLS on");
    assert_eq!(
        tls_addr.port(),
        report.tls_port,
        "tls_addr() must report the bound TLS port"
    );
    let client = PvaClient::builder()
        .timeout(Duration::from_secs(3))
        .server_addr(tls_addr)
        .with_tls(client_tls)
        .build();
    let v = tokio::time::timeout(Duration::from_secs(5), client.pvget("TLS:PV"))
        .await
        .expect("pvget timed out")
        .expect("pvget over the dedicated TLS port failed");
    match v {
        PvField::Structure(s) => assert!(matches!(
            s.get_value(),
            Some(ScalarValue::Double(d)) if (d - 7.5).abs() < 1e-9
        )),
        other => panic!("expected NTScalar structure, got {other:?}"),
    }

    server.stop();
}

/// Each interface gets a TLS listener on `tls_port`, not on the interface
/// entry's own (plaintext) port, which keeps its plaintext listener.
#[tokio::test]
async fn tls_listener_on_every_interface_uses_tls_port() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (cert, key) = generate_self_signed();
    let server_cfg = ServerConfig::builder()
        .with_no_client_auth()
        .with_single_cert(vec![cert], key)
        .expect("server tls config");
    let server_tls = Arc::new(TlsServerConfig {
        config: Arc::new(server_cfg),
        require_client_cert: false,
        trust_roots: Arc::new(RootCertStore::empty()),
    });
    // Explicit numbers on both: an entry on port 0 hands its TLS listener
    // `tls_port` anyway, so TLS bound on the entries' own port would pass.
    // A leased number a program binds by name first fails the start or moves
    // the listener, so the pair is retried with fresh numbers.
    let mut tries = 0;
    let (_leases, server, report) = loop {
        tries += 1;
        let leases = [named_port::HeldPort::tcp(), named_port::HeldPort::tcp()];
        let [tcp, tls] = leases.each_ref().map(|held| held.port);
        let cfg = PvaServerConfig {
            interfaces: vec![
                std::net::SocketAddr::from(([127, 0, 0, 1], tcp)).into(),
                std::net::SocketAddr::from(([127, 0, 0, 2], tcp)).into(),
            ],
            tls_port: tls,
            tls: Some(server_tls.clone()),
            ..PvaServerConfig::isolated()
        };
        let started =
            epics_pva_rs::server_native::PvaServer::start(Arc::new(StaticSource::new()), cfg);
        let got = match started {
            Ok(server) => {
                let report = server.report();
                if tcp != tls && (report.tcp_port, report.tls_port) == (tcp, tls) {
                    break (leases, server, report);
                }
                server.stop();
                format!("tcp {} tls {}", report.tcp_port, report.tls_port)
            }
            Err(e) => e.to_string(),
        };
        assert!(
            tries < 5,
            "asked for tcp {tcp} tls {tls}, got {got}, {tries} times"
        );
    };
    let (tcp, tls) = (report.tcp_port, report.tls_port);
    assert_ne!(tls, tcp, "TLS must have its own listener");
    let a = std::net::SocketAddr::from(([127, 0, 0, 1], tcp));
    let b = std::net::SocketAddr::from(([127, 0, 0, 2], tcp));
    for addr in [
        a,
        b,
        std::net::SocketAddr::new(a.ip(), tls),
        std::net::SocketAddr::new(b.ip(), tls),
    ] {
        assert!(
            std::net::TcpStream::connect(addr).is_ok(),
            "nothing listens on {addr}"
        );
    }
    server.stop();
}

/// `max_connections` counts the TLS listener's connections with the
/// plaintext one's.
#[tokio::test]
async fn max_connections_spans_the_plain_and_the_tls_listener() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (cert, key) = generate_self_signed();
    let server_cfg = ServerConfig::builder()
        .with_no_client_auth()
        .with_single_cert(vec![cert], key)
        .expect("server tls config");
    let cfg = PvaServerConfig {
        max_connections: 1,
        // A client let in and not greeted must outstay the wait below.
        tls_handshake_timeout: 2 * fact_budget::FACT_BUDGET,
        tls: Some(Arc::new(TlsServerConfig {
            config: Arc::new(server_cfg),
            require_client_cert: false,
            trust_roots: Arc::new(RootCertStore::empty()),
        })),
        ..PvaServerConfig::isolated()
    };
    let server = PvaServer::start(Arc::new(StaticSource::new()), cfg).expect("server start");
    let first_byte = async |addr: std::net::SocketAddr| {
        let mut sock = tokio::net::TcpStream::connect(addr).await.expect("connect");
        let mut byte = [0u8; 1];
        let got = tokio::time::timeout(fact_budget::FACT_BUDGET, sock.read(&mut byte))
            .await
            .expect("neither served nor refused")
            .expect("read");
        (sock, got)
    };
    let (_held, got) = first_byte(server.tcp_addr()).await;
    assert_eq!(got, 1, "the server speaks first to a client it serves");
    let (_, got) = first_byte(server.tls_addr().expect("TLS is on")).await;
    assert_eq!(got, 0, "the only place is taken, so this one is refused");
    server.stop();
}

/// With `disable_plaintext` set the server must REFUSE a plaintext peer
/// (anti-downgrade) while still serving a TLS client. pvxs carries
/// `tls_disable_plaintext` in the shared config and refuses the downgrade
/// client-side (it drops a plaintext SEARCH reply, src/client.cpp:944); the
/// Rust server takes no plaintext peer on any port. Pre-fix the option was
/// never parsed and a plain client was always served.
#[tokio::test]
async fn disable_plaintext_server_refuses_plain_but_serves_tls() {
    let _ = rustls::crypto::ring::default_provider().install_default();

    let (cert, key) = generate_self_signed();
    let server_cfg = ServerConfig::builder()
        .with_no_client_auth()
        .with_single_cert(vec![cert.clone()], key)
        .expect("server tls config");
    let server_tls = Arc::new(TlsServerConfig {
        config: Arc::new(server_cfg),
        require_client_cert: false,
        trust_roots: Arc::new(RootCertStore::empty()),
    });

    let mut roots = RootCertStore::empty();
    roots.add(cert).unwrap();
    let roots = Arc::new(roots);
    let client_cfg = ClientConfig::builder()
        .with_root_certificates(roots.clone())
        .with_no_client_auth();
    let client_tls = Arc::new(TlsClientConfig {
        config: Arc::new(client_cfg),
        trust_roots: roots,
    });

    let source = Arc::new(StaticSource::new());
    source.put("SECURE:PV", 3.25).await;

    let cfg = PvaServerConfig {
        tls: Some(server_tls),
        disable_plaintext: true,
        ..PvaServerConfig::isolated()
    };
    let server = epics_pva_rs::server_native::PvaServer::start(source, cfg).expect("server start");

    // A plaintext client (no TLS) must be refused: the server waits for a
    // TLS handshake, and never speaks first.
    let plain = PvaClient::builder()
        .timeout(Duration::from_millis(800))
        .server_addr(server.tcp_addr())
        .build();
    match tokio::time::timeout(Duration::from_secs(3), plain.pvget("SECURE:PV")).await {
        Ok(Err(_)) | Err(_) => {} // pvget errored / timed out — refused
        Ok(Ok(v)) => panic!("plaintext GET must be refused under disable_plaintext, got {v:?}"),
    }

    // A TLS client on the dedicated TLS port is still served.
    let tls_addr = server.tls_addr().expect("tls_addr present when TLS on");
    let secure = PvaClient::builder()
        .timeout(Duration::from_secs(3))
        .server_addr(tls_addr)
        .with_tls(client_tls)
        .build();
    let v = tokio::time::timeout(Duration::from_secs(5), secure.pvget("SECURE:PV"))
        .await
        .expect("tls pvget timed out")
        .expect("tls pvget failed");
    match v {
        PvField::Structure(s) => assert!(matches!(
            s.get_value(),
            Some(ScalarValue::Double(d)) if (d - 3.25).abs() < 1e-9
        )),
        other => panic!("expected NTScalar structure, got {other:?}"),
    }

    server.stop();
}

/// a client presenting an X.509 client certificate over mTLS must
/// have its connection credentials populated with `method = "x509"`,
/// `account` = the client leaf cert's subject CommonName, and
/// `authority` = the root CA's CommonName. Mirrors pvxs
/// `SSLContext::fill_credentials`.
#[tokio::test]
async fn mtls_client_cert_populates_x509_credentials() {
    let _ = rustls::crypto::ring::default_provider().install_default();

    // One root CA signs both the server and the client leaf certs.
    let (ca_cert, ca_key) = make_ca("EPICS Test Root CA");
    let ca_der = CertificateDer::from(ca_cert.der().to_vec());
    let (server_cert, server_key) = make_leaf("pva-test-server", &ca_cert, &ca_key);
    let (client_cert, client_key) = make_leaf("operator-bob", &ca_cert, &ca_key);

    // Server: present the server leaf chain (leaf + root) and require a
    // client cert verified against the CA.
    let mut client_ca_roots = RootCertStore::empty();
    client_ca_roots.add(ca_der.clone()).unwrap();
    let client_ca_roots = Arc::new(client_ca_roots);
    let client_verifier = rustls::server::WebPkiClientVerifier::builder(client_ca_roots.clone())
        .build()
        .expect("client verifier");
    let server_cfg = ServerConfig::builder()
        .with_client_cert_verifier(client_verifier)
        .with_single_cert(vec![server_cert.clone(), ca_der.clone()], server_key)
        .expect("server tls config");
    let server_tls = Arc::new(TlsServerConfig {
        config: Arc::new(server_cfg),
        require_client_cert: true,
        trust_roots: client_ca_roots,
    });

    // Client: trust the CA, present its own leaf chain (leaf + root).
    let mut server_ca_roots = RootCertStore::empty();
    server_ca_roots.add(ca_der.clone()).unwrap();
    let server_ca_roots = Arc::new(server_ca_roots);
    let client_cfg = ClientConfig::builder()
        .with_root_certificates(server_ca_roots.clone())
        .with_client_auth_cert(vec![client_cert, ca_der.clone()], client_key)
        .expect("client tls config");
    let client_tls = Arc::new(TlsClientConfig {
        config: Arc::new(client_cfg),
        trust_roots: server_ca_roots,
    });

    let source = Arc::new(StaticSource::new());
    source.put("MTLS:PV", 7.0).await;

    // `auth_complete` hook captures the credentials the server derived
    // for the connecting peer.
    let captured: Arc<Mutex<Option<(String, String, String)>>> = Arc::new(Mutex::new(None));
    let captured_hook = captured.clone();
    let auth_complete: AuthCompleteHook = Arc::new(move |_peer, cred| {
        if let Ok(mut g) = captured_hook.try_lock() {
            *g = Some((
                cred.method.clone(),
                cred.account.to_string(),
                cred.authority.clone(),
            ));
        }
    });

    let cfg = PvaServerConfig {
        tcp_port: 0,
        udp_port: 0,
        tls_port: 0,
        idle_timeout: Duration::from_secs(60),
        max_connections: 16,
        monitor_queue_depth: 8,
        tls: Some(server_tls),
        auth_complete: Some(auth_complete),
        ..PvaServerConfig::isolated()
    };
    let server = PvaServer::start(source, cfg).expect("server start");
    tokio::time::sleep(Duration::from_millis(100)).await;

    let server_addr = server.tcp_addr();
    let client = PvaClient::builder()
        .timeout(Duration::from_secs(3))
        .server_addr(server_addr)
        .with_tls(client_tls)
        .build();

    let v = tokio::time::timeout(Duration::from_secs(5), client.pvget("MTLS:PV"))
        .await
        .expect("pvget timed out")
        .expect("pvget failed");
    match v {
        PvField::Structure(s) => {
            assert_eq!(s.struct_id, "epics:nt/NTScalar:1.0");
            assert!(matches!(
                s.get_value(),
                Some(ScalarValue::Double(d)) if (d - 7.0).abs() < 1e-9
            ));
        }
        other => panic!("expected NTScalar structure, got {other:?}"),
    }

    // The server must have mapped the client cert to x509 credentials.
    let creds = captured
        .lock()
        .await
        .clone()
        .expect("auth_complete hook should have fired");
    assert_eq!(creds.0, "x509", "method must be x509 for mTLS peer");
    assert_eq!(
        creds.1, "operator-bob",
        "account must be the client leaf cert CommonName"
    );
    assert_eq!(
        creds.2, "EPICS Test Root CA",
        "authority must be the root CA CommonName"
    );

    server.stop();
}

/// when the client sends only the leaf cert (no root CA in the chain),
/// the server must still populate `authority` by walking its trust store.
/// This mirrors pvxs `SSL_get0_verified_chain` which appends the root from
/// the trust store even when the peer omits it.
#[tokio::test]
async fn mtls_partial_chain_authority_resolved_from_trust_roots() {
    let _ = rustls::crypto::ring::default_provider().install_default();

    let (ca_cert, ca_key) = make_ca("EPICS Test Root CA");
    let ca_der = CertificateDer::from(ca_cert.der().to_vec());
    let (server_cert, server_key) = make_leaf("pva-test-server", &ca_cert, &ca_key);
    let (client_cert, client_key) = make_leaf("operator-alice", &ca_cert, &ca_key);

    // Server trust store for client verification.
    let mut client_ca_roots = RootCertStore::empty();
    client_ca_roots.add(ca_der.clone()).unwrap();
    let trust_roots = Arc::new(client_ca_roots);

    let client_verifier = rustls::server::WebPkiClientVerifier::builder(trust_roots.clone())
        .build()
        .expect("client verifier");
    let server_cfg = ServerConfig::builder()
        .with_client_cert_verifier(client_verifier)
        .with_single_cert(vec![server_cert.clone(), ca_der.clone()], server_key)
        .expect("server tls config");
    let server_tls = Arc::new(TlsServerConfig {
        config: Arc::new(server_cfg),
        require_client_cert: true,
        trust_roots,
    });

    // Client sends only [leaf] — NO root CA in the chain (partial-chain scenario).
    let mut server_ca_roots = RootCertStore::empty();
    server_ca_roots.add(ca_der.clone()).unwrap();
    let server_ca_roots = Arc::new(server_ca_roots);
    let client_cfg = ClientConfig::builder()
        .with_root_certificates(server_ca_roots.clone())
        .with_client_auth_cert(vec![client_cert], client_key)
        .expect("client tls config");
    let client_tls = Arc::new(TlsClientConfig {
        config: Arc::new(client_cfg),
        trust_roots: server_ca_roots,
    });

    let source = Arc::new(StaticSource::new());
    source.put("R68:PV", 99.0).await;

    let captured: Arc<Mutex<Option<(String, String, String)>>> = Arc::new(Mutex::new(None));
    let captured_hook = captured.clone();
    let auth_complete: AuthCompleteHook = Arc::new(move |_peer, cred| {
        if let Ok(mut g) = captured_hook.try_lock() {
            *g = Some((
                cred.method.clone(),
                cred.account.to_string(),
                cred.authority.clone(),
            ));
        }
    });

    let cfg = PvaServerConfig {
        tcp_port: 0,
        udp_port: 0,
        tls_port: 0,
        idle_timeout: Duration::from_secs(60),
        max_connections: 16,
        monitor_queue_depth: 8,
        tls: Some(server_tls),
        auth_complete: Some(auth_complete),
        ..PvaServerConfig::isolated()
    };
    let server = PvaServer::start(source, cfg).expect("server start");
    tokio::time::sleep(Duration::from_millis(100)).await;

    let server_addr = server.tcp_addr();
    let client = PvaClient::builder()
        .timeout(Duration::from_secs(3))
        .server_addr(server_addr)
        .with_tls(client_tls)
        .build();

    let v = tokio::time::timeout(Duration::from_secs(5), client.pvget("R68:PV"))
        .await
        .expect("pvget timed out")
        .expect("pvget failed");
    match v {
        PvField::Structure(s) => {
            assert!(matches!(
                s.get_value(),
                Some(ScalarValue::Double(d)) if (d - 99.0).abs() < 1e-9
            ));
        }
        other => panic!("expected NTScalar structure, got {other:?}"),
    }

    let creds = captured
        .lock()
        .await
        .clone()
        .expect("auth_complete hook should have fired");
    assert_eq!(creds.0, "x509", "method must be x509 for mTLS peer");
    assert_eq!(creds.1, "operator-alice", "account from leaf CN");
    assert_eq!(
        creds.2, "EPICS Test Root CA",
        "authority from trust store when peer sends partial chain"
    );

    server.stop();
}

/// PVA item #5: the client must extract the *server*'s X.509 identity
/// from the verified TLS chain and expose it via
/// `pvinfo_full_with_credentials` — the credentials pvxs `pvxinfo -v`
/// prints. The server presents a leaf cert (CN `pva-test-server`)
/// signed by the root CA `EPICS Test Root CA`, so the client must see
/// `account = "pva-test-server"` and `authority = "EPICS Test Root CA"`.
#[tokio::test]
async fn client_extracts_server_x509_identity() {
    let _ = rustls::crypto::ring::default_provider().install_default();

    // Root CA → server leaf. The client trusts the CA and (server-only
    // TLS, no client cert) just verifies the server.
    let (ca_cert, ca_key) = make_ca("EPICS Test Root CA");
    let ca_der = CertificateDer::from(ca_cert.der().to_vec());
    let (server_cert, server_key) = make_leaf("pva-test-server", &ca_cert, &ca_key);

    // Server presents leaf + root so the client can build the chain.
    let server_cfg = ServerConfig::builder()
        .with_no_client_auth()
        .with_single_cert(vec![server_cert.clone(), ca_der.clone()], server_key)
        .expect("server tls config");
    let server_tls = Arc::new(TlsServerConfig {
        config: Arc::new(server_cfg),
        require_client_cert: false,
        trust_roots: Arc::new(RootCertStore::empty()),
    });

    let mut roots = RootCertStore::empty();
    roots.add(ca_der.clone()).unwrap();
    let roots = Arc::new(roots);
    let client_cfg = ClientConfig::builder()
        .with_root_certificates(roots.clone())
        .with_no_client_auth();
    let client_tls = Arc::new(TlsClientConfig {
        config: Arc::new(client_cfg),
        trust_roots: roots,
    });

    let source = Arc::new(StaticSource::new());
    source.put("SRVID:PV", 3.0).await;

    let cfg = PvaServerConfig {
        tcp_port: 0,
        udp_port: 0,
        tls_port: 0,
        idle_timeout: Duration::from_secs(60),
        max_connections: 16,
        monitor_queue_depth: 8,
        tls: Some(server_tls),
        ..PvaServerConfig::isolated()
    };
    let server = PvaServer::start(source, cfg).expect("server start");
    let tcp = server.report().tcp_port;
    tokio::time::sleep(Duration::from_millis(100)).await;

    let server_addr = server.tcp_addr();
    let client = PvaClient::builder()
        .timeout(Duration::from_secs(3))
        .server_addr(server_addr)
        .with_tls(client_tls)
        .build();

    let (_desc, addr, cred) = tokio::time::timeout(
        Duration::from_secs(5),
        client.pvinfo_full_with_credentials("SRVID:PV"),
    )
    .await
    .expect("pvinfo timed out")
    .expect("pvinfo failed");

    assert_eq!(addr.port(), tcp, "must report the queried server's port");
    let cred = cred.expect("TLS connection must yield a server X.509 identity");
    assert_eq!(
        cred.account, "pva-test-server",
        "account must be the server leaf cert CommonName"
    );
    assert_eq!(
        cred.authority, "EPICS Test Root CA",
        "authority must be the root CA CommonName"
    );

    server.stop();
}

/// A plain `pva://` (non-TLS) connection has no peer certificate, so
/// the client must report `None` for the server identity — the
/// `pvinfo -v` path then prints the anonymous credential line.
#[tokio::test]
async fn plain_connection_has_no_server_identity() {
    let _ = rustls::crypto::ring::default_provider().install_default();

    let source = Arc::new(StaticSource::new());
    source.put("PLAIN:PV", 1.0).await;

    let cfg = PvaServerConfig {
        tcp_port: 0,
        udp_port: 0,
        idle_timeout: Duration::from_secs(60),
        max_connections: 16,
        monitor_queue_depth: 8,
        tls: None,
        ..PvaServerConfig::isolated()
    };
    let server = PvaServer::start(source, cfg).expect("server start");
    tokio::time::sleep(Duration::from_millis(100)).await;

    let server_addr = server.tcp_addr();
    let client = PvaClient::builder()
        .timeout(Duration::from_secs(3))
        .server_addr(server_addr)
        .build();

    let (_desc, _addr, cred) = tokio::time::timeout(
        Duration::from_secs(5),
        client.pvinfo_full_with_credentials("PLAIN:PV"),
    )
    .await
    .expect("pvinfo timed out")
    .expect("pvinfo failed");

    assert!(
        cred.is_none(),
        "a plain pva:// connection must have no server X.509 identity"
    );

    server.stop();
}

/// TLS-NAMESERVER regression: a single TCP port configured with TLS must
/// accept BOTH TLS clients and plain PVA clients (e.g. a pvxs name-server
/// redirect). Pre-fix: the TLS-only listener rejected the plain connection
/// with a TLS handshake error. Post-fix: first-byte peek (0x16 → TLS,
/// else → plain) dispatches correctly and both clients GET successfully.
#[tokio::test]
async fn pva_tls_nameserver_mixed_mode_listener() {
    let _ = rustls::crypto::ring::default_provider().install_default();

    let (cert, key) = generate_self_signed();

    let server_cfg = ServerConfig::builder()
        .with_no_client_auth()
        .with_single_cert(vec![cert.clone()], key)
        .expect("server tls config");
    let server_tls = Arc::new(TlsServerConfig {
        config: Arc::new(server_cfg),
        require_client_cert: false,
        trust_roots: Arc::new(RootCertStore::empty()),
    });

    let source = Arc::new(StaticSource::new());
    source.put("MIXED:PV", 42.0).await;

    let cfg = PvaServerConfig {
        tcp_port: 0,
        udp_port: 0,
        tls_port: 0,
        idle_timeout: Duration::from_secs(60),
        max_connections: 16,
        monitor_queue_depth: 8,
        tls: Some(server_tls),
        ..PvaServerConfig::isolated()
    };
    let server = PvaServer::start(source, cfg).expect("server start");
    tokio::time::sleep(Duration::from_millis(100)).await;

    let server_addr = server.tcp_addr();

    // ── TLS client ────────────────────────────────────────────────────────────
    let mut roots = RootCertStore::empty();
    roots.add(cert).unwrap();
    let roots = Arc::new(roots);
    let client_cfg = ClientConfig::builder()
        .with_root_certificates(roots.clone())
        .with_no_client_auth();
    let client_tls = Arc::new(TlsClientConfig {
        config: Arc::new(client_cfg),
        trust_roots: roots,
    });
    let tls_client = PvaClient::builder()
        .timeout(Duration::from_secs(3))
        .server_addr(server_addr)
        .with_tls(client_tls)
        .build();

    let tls_val = tokio::time::timeout(Duration::from_secs(5), tls_client.pvget("MIXED:PV"))
        .await
        .expect("TLS pvget timed out")
        .expect("TLS pvget failed");
    match tls_val {
        PvField::Structure(s) => assert!(
            matches!(s.get_value(), Some(ScalarValue::Double(d)) if (d - 42.0).abs() < 1e-9),
            "TLS client: unexpected value"
        ),
        other => panic!("TLS client: expected NTScalar, got {other:?}"),
    }

    // ── Plain PVA client (name-server scenario) ───────────────────────────────
    // Connects with 0xCA (PVA magic); first-byte peek routes to plain path.
    let plain_client = PvaClient::builder()
        .timeout(Duration::from_secs(3))
        .server_addr(server_addr)
        .build();

    let plain_val = tokio::time::timeout(Duration::from_secs(5), plain_client.pvget("MIXED:PV"))
        .await
        .expect("plain pvget timed out; mixed-mode dispatch may be broken")
        .expect("plain pvget failed; server may have rejected plain connection");
    match plain_val {
        PvField::Structure(s) => assert!(
            matches!(s.get_value(), Some(ScalarValue::Double(d)) if (d - 42.0).abs() < 1e-9),
            "plain client: unexpected value"
        ),
        other => panic!("plain client: expected NTScalar, got {other:?}"),
    }

    server.stop();
}

/// A SEARCH for `HAS:PV` offering `offered`, then one for a name nobody has
/// that asks for a reply all the same: with that reply in, an answer to the
/// first is in too.
fn searches(offered: &[&str], reply_port: u16) -> [Vec<u8>; 2] {
    [(1u32, 0u8, "HAS:PV"), (2, 1, "NO:PV")].map(|(seq, must_reply, name)| {
        let mut p = Vec::new();
        p.put_u32(seq, ORDER);
        p.put_u8(must_reply);
        p.extend_from_slice(&[0; 3 + 16]);
        p.put_u16(reply_port, ORDER);
        p.put_u8(offered.len() as u8);
        for proto in offered {
            encode_string_into(proto, ORDER, &mut p);
        }
        p.put_u16(1, ORDER);
        p.put_u32(seq, ORDER);
        encode_string_into(name, ORDER, &mut p);
        message(Command::Search, &p)
    })
}

/// Read a reply to [`searches`] into `told`; whether it was the last.
fn read_reply(frame: &[u8], told: &mut Option<(String, u16)>) -> bool {
    use epics_pva_rs::decode::{decode_search_response, try_parse_frame};

    let (frame, _) = try_parse_frame(frame).unwrap().unwrap();
    let reply = decode_search_response(&frame).unwrap();
    assert_eq!(reply.found, reply.seq == 1);
    if reply.found {
        let old = told.replace((reply.protocol, reply.server_addr.port()));
        assert_eq!(old, None, "answered twice");
    }
    !reply.found
}

/// The transport and port a UDP SEARCH offering `offered` is told of.
async fn told_over_udp(server: &PvaServer, offered: &[&str]) -> Option<(String, u16)> {
    let udp = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
    let responder = (std::net::Ipv4Addr::LOCALHOST, server.report().udp_port);
    for frame in searches(offered, udp.local_addr().unwrap().port()) {
        udp.send_to(&frame, responder).await.unwrap();
    }
    let mut told = None;
    let mut buf = [0; 2048];
    loop {
        let got = tokio::time::timeout(FACT_BUDGET, udp.recv(&mut buf)).await;
        let len = got.expect("no UDP reply").unwrap();
        if read_reply(&buf[..len], &mut told) {
            return told;
        }
    }
}

/// The same over `circuit`.
async fn told_over_tcp(
    mut circuit: RawClient<impl AsyncRead + AsyncWrite + Unpin>,
    offered: &[&str],
) -> Option<(String, u16)> {
    for frame in searches(offered, 0) {
        circuit.write(&frame).await;
    }
    let mut told = None;
    loop {
        let reply = circuit.next(Command::SearchResponse).await;
        if read_reply(&message(Command::SearchResponse, &reply), &mut told) {
            return told;
        }
    }
}

/// A client is sent to TLS only if its SEARCH offered it: one without TLS
/// drops a `tls` reply and never connects.
#[tokio::test]
async fn a_search_is_told_of_a_transport_its_client_has() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (server_tls, connector) = self_signed_tls();
    let source = Arc::new(StaticSource::new());
    source.put("HAS:PV", 1.5).await;
    let start = |disable_plaintext| {
        let cfg = PvaServerConfig {
            tls: Some(server_tls.clone()),
            disable_plaintext,
            ..PvaServerConfig::isolated()
        };
        PvaServer::start(source.clone(), cfg).expect("server start")
    };

    let server = start(false);
    let report = server.report();
    let tcp = Some(("tcp".to_string(), report.tcp_port));
    let tls = Some(("tls".to_string(), report.tls_port));
    assert_ne!(report.tcp_port, report.tls_port);
    for (offered, want) in [
        (&["tcp"][..], &tcp),
        (&["tls"], &tls),
        (&["tcp", "tls"], &tls),
    ] {
        assert_eq!(&told_over_udp(&server, offered).await, want, "{offered:?}");
        let plain = RawClient::connect(server.tcp_addr()).await;
        assert_eq!(&told_over_tcp(plain, offered).await, want, "{offered:?}");
        let sock = TcpStream::connect(server.tls_addr().unwrap()).await;
        let secure = connector.connect(server_name(), sock.unwrap()).await;
        let secure = RawClient::over(secure.expect("TLS handshake")).await;
        assert_eq!(&told_over_tcp(secure, offered).await, want, "{offered:?}");
    }

    let client = PvaClient::builder()
        .timeout(FACT_BUDGET)
        .name_servers(vec![server.tcp_addr()])
        .addr_list(Vec::new())
        .auto_addr_list(false)
        .build();
    client
        .pvget("HAS:PV")
        .await
        .expect("a client without TLS finds the PV through a TLS server");
    server.stop();

    let secure = start(true);
    let tls = Some(("tls".to_string(), secure.report().tls_port));
    assert_eq!(told_over_udp(&secure, &["tcp"]).await, None);
    assert_eq!(told_over_udp(&secure, &["tcp", "tls"]).await, tls);
    // Over TLS a client has shown that it can use the one transport there is.
    for offered in [&["tcp"][..], &["tls"], &[]] {
        let sock = TcpStream::connect(secure.tls_addr().unwrap()).await;
        let circuit = connector.connect(server_name(), sock.unwrap()).await;
        let circuit = RawClient::over(circuit.expect("TLS handshake")).await;
        assert_eq!(told_over_tcp(circuit, offered).await, tls, "{offered:?}");
    }
    secure.stop();
}

/// A server's self-signed identity, and a client's connector that trusts it.
fn self_signed_tls() -> (Arc<TlsServerConfig>, tokio_rustls::TlsConnector) {
    let (cert, key) = generate_self_signed();
    let server = ServerConfig::builder()
        .with_no_client_auth()
        .with_single_cert(vec![cert.clone()], key)
        .expect("server tls config");
    let mut roots = RootCertStore::empty();
    roots.add(cert).unwrap();
    let client = ClientConfig::builder()
        .with_root_certificates(roots)
        .with_no_client_auth();
    let server = TlsServerConfig {
        config: Arc::new(server),
        require_client_cert: false,
        trust_roots: Arc::new(RootCertStore::empty()),
    };
    (Arc::new(server), Arc::new(client).into())
}

fn server_name() -> rustls::pki_types::ServerName<'static> {
    std::net::IpAddr::from([127, 0, 0, 1]).into()
}

/// A busy or distant client may begin its handshake later than a port that
/// serves plaintext too waits for one.
#[tokio::test]
async fn a_tls_client_may_begin_late_where_only_tls_is_served() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (tls, connector) = self_signed_tls();
    let start = |disable_plaintext| {
        let cfg = PvaServerConfig {
            tls: Some(tls.clone()),
            disable_plaintext,
            ..PvaServerConfig::isolated()
        };
        PvaServer::start(Arc::new(StaticSource::new()), cfg).expect("server start")
    };
    let mixed = start(false);
    let secure = start(true);
    for addr in [
        mixed.tls_addr().unwrap(),
        secure.tls_addr().unwrap(),
        secure.tcp_addr(),
    ] {
        let late = TcpStream::connect(addr).await.expect("connect");
        // Served as plaintext once the wait of a port for both is over.
        RawClient::connect(mixed.tcp_addr()).await;
        let stream = connector
            .connect(server_name(), late)
            .await
            .unwrap_or_else(|e| panic!("the handshake with {addr}: {e}"));
        RawClient::over(stream).await;
    }
    mixed.stop();
    secure.stop();
}

/// A client that never begins gets `tls_handshake_timeout`, and no plaintext
/// greeting before the end of the stream.
#[tokio::test]
async fn a_silent_client_of_the_tls_port_is_dropped_unserved() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let cfg = PvaServerConfig {
        tls: Some(self_signed_tls().0),
        tls_handshake_timeout: Duration::from_millis(200),
        ..PvaServerConfig::isolated()
    };
    let server = PvaServer::start(Arc::new(StaticSource::new()), cfg).expect("server start");
    let mut silent = TcpStream::connect(server.tls_addr().unwrap())
        .await
        .expect("connect");
    let read = tokio::time::timeout(FACT_BUDGET, silent.read(&mut [0])).await;
    assert_eq!(read.expect("never dropped").expect("read"), 0);
    server.stop();
}

/// `tls_port` given the plaintext port's number is one port for both.
#[tokio::test]
async fn a_tls_port_that_is_the_plaintext_port_serves_both() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (tls, connector) = self_signed_tls();
    let (_lease, server) = named_port::on_a_named_port(|port| {
        let cfg = PvaServerConfig {
            tcp_port: port,
            tls_port: port,
            tls: Some(tls.clone()),
            ..PvaServerConfig::isolated()
        };
        let server = PvaServer::start(Arc::new(StaticSource::new()), cfg).expect("server start");
        (server.report().tcp_port == port).then_some(server)
    });
    assert_eq!(server.report().tls_port, server.report().tcp_port);
    RawClient::connect(server.tcp_addr()).await;
    let sock = TcpStream::connect(server.tcp_addr())
        .await
        .expect("connect");
    let stream = connector.connect(server_name(), sock).await;
    RawClient::over(stream.expect("TLS handshake")).await;
    server.stop();
}

/// The certificates a peer presents, leaf first, and the leaf's key.
struct Identity {
    chain: Vec<CertificateDer<'static>>,
    key: PrivateKeyDer<'static>,
}

fn roots_of(cas: &[&rcgen::Certificate]) -> Arc<RootCertStore> {
    let mut roots = RootCertStore::empty();
    for ca in cas {
        roots.add(ca.der().clone()).unwrap();
    }
    Arc::new(roots)
}

/// The `(method, account, authority)` a server trusting `trusted` derives
/// for a client presenting `client`.
async fn client_as_server_sees_it(
    trusted: &[&rcgen::Certificate],
    client: Identity,
) -> (String, String, String) {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (site_ca, site_key) = make_ca("Server Site CA");
    let (server_cert, server_key) = make_leaf("pva-test-server", &site_ca, &site_key);

    let trust_roots = roots_of(trusted);
    let verifier = rustls::server::WebPkiClientVerifier::builder(trust_roots.clone())
        .build()
        .unwrap();
    let server_tls = TlsServerConfig {
        config: Arc::new(
            ServerConfig::builder()
                .with_client_cert_verifier(verifier)
                .with_single_cert(vec![server_cert], server_key)
                .unwrap(),
        ),
        require_client_cert: true,
        trust_roots,
    };
    let (seen_tx, mut seen_rx) = tokio::sync::mpsc::unbounded_channel();
    let auth_complete: AuthCompleteHook = Arc::new(move |_peer, cred| {
        let _ = seen_tx.send((
            cred.method.clone(),
            cred.account.to_string(),
            cred.authority.clone(),
        ));
    });
    let source = Arc::new(StaticSource::new());
    source.put("WHO:PV", 1.0).await;
    let server = PvaServer::start(
        source,
        PvaServerConfig {
            tls: Some(Arc::new(server_tls)),
            auth_complete: Some(auth_complete),
            ..PvaServerConfig::isolated()
        },
    )
    .expect("server start");

    let client = PvaClient::builder()
        .timeout(FACT_BUDGET)
        .server_addr(server.tcp_addr())
        .with_tls(Arc::new(client_config(&[&site_ca], Some(client))))
        .build();
    client.pvget("WHO:PV").await.expect("the client is trusted");
    let seen = seen_rx.recv().await.expect("the server resolved the peer");
    server.stop();
    seen
}

/// A certificate for `cn` issued by `ca`, with the issuers it is sent with.
fn issued_by(
    cn: &str,
    (ca, ca_key): (&rcgen::Certificate, &rcgen::KeyPair),
    sent_along: Vec<CertificateDer<'static>>,
) -> Identity {
    let (leaf, key) = make_leaf(cn, ca, ca_key);
    Identity {
        chain: std::iter::once(leaf).chain(sent_along).collect(),
        key,
    }
}

/// The authority names the CA that vouched for the client. A root the
/// client made itself and sent along vouches for nobody.
#[tokio::test]
async fn a_root_the_client_sends_along_is_not_its_authority() {
    let (site, site_key) = make_ca("Site A CA");
    let (fake, _) = make_ca("Ops Root CA");
    let mallory = issued_by("mallory", (&site, &site_key), vec![fake.der().clone()]);
    let seen = client_as_server_sees_it(&[&site], mallory).await;
    assert_eq!(seen, ("x509".into(), "mallory".into(), "Site A CA".into()));
}

/// A name is not a signature: with both CAs trusted, a certificate whose
/// issuer only reads "Ops Root CA" does not move the client under that CA.
#[tokio::test]
async fn an_issuer_name_the_client_sends_along_is_not_its_authority() {
    let (site, site_key) = make_ca("Site A CA");
    let (ops, _) = make_ca("Ops Root CA");
    let (fake_ops, fake_ops_key) = make_ca("Ops Root CA");
    let (junk, _) = make_leaf("junk", &fake_ops, &fake_ops_key);
    let mallory = issued_by("mallory", (&site, &site_key), vec![junk]);
    let seen = client_as_server_sees_it(&[&site, &ops], mallory).await;
    assert_eq!(seen, ("x509".into(), "mallory".into(), "Site A CA".into()));
}

/// The path runs through the intermediate the client sends to the root the
/// server holds.
#[tokio::test]
async fn an_intermediate_leads_to_the_root_the_server_trusts() {
    let (site, site_key) = make_ca("Site A CA");
    let (group, group_key) = make_intermediate("Group CA", &site, &site_key);
    let alice = issued_by("alice", (&group, &group_key), vec![group.der().clone()]);
    let seen = client_as_server_sees_it(&[&site], alice).await;
    assert_eq!(seen, ("x509".into(), "alice".into(), "Site A CA".into()));
}

/// What `pvinfo-rs -v` prints: the CA that vouched for the server, not one
/// the server sends along.
#[tokio::test]
async fn a_root_the_server_sends_along_is_not_its_authority() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (site, site_key) = make_ca("Site A CA");
    let (fake, _) = make_ca("Ops Root CA");
    let Identity { chain, key } = issued_by(
        "pva-test-server",
        (&site, &site_key),
        vec![fake.der().clone()],
    );
    let source = Arc::new(StaticSource::new());
    source.put("WHO:PV", 1.0).await;
    let server = PvaServer::start(
        source,
        PvaServerConfig {
            tls: Some(Arc::new(TlsServerConfig {
                config: Arc::new(
                    ServerConfig::builder()
                        .with_no_client_auth()
                        .with_single_cert(chain, key)
                        .unwrap(),
                ),
                require_client_cert: false,
                trust_roots: Arc::new(RootCertStore::empty()),
            })),
            ..PvaServerConfig::isolated()
        },
    )
    .expect("server start");
    let client = PvaClient::builder()
        .timeout(FACT_BUDGET)
        .server_addr(server.tcp_addr())
        .with_tls(Arc::new(client_config(&[&site], None)))
        .build();
    let (_, _, seen) = client.pvinfo_full_with_credentials("WHO:PV").await.unwrap();
    let seen = seen.expect("a pvas:// server has an identity");
    assert_eq!(seen.account, "pva-test-server");
    assert_eq!(seen.authority, "Site A CA");
    server.stop();
}

/// Writes a PEM keychain into `dir` and names it in `variable`.
fn name_keychain(variable: &str, dir: &std::path::Path, pem: &[String]) {
    let path = dir.join(format!("{variable}.pem"));
    std::fs::write(&path, pem.concat()).unwrap();
    // SAFETY: this crate and std read the environment through `std::env`.
    unsafe { own_process::set_in_own_process(variable, &path) };
}

fn value_of(got: PvField) -> f64 {
    match got {
        PvField::Structure(s) => match s.get_value() {
            Some(ScalarValue::Double(d)) => *d,
            other => panic!("expected a double, got {other:?}"),
        },
        other => panic!("expected NTScalar structure, got {other:?}"),
    }
}

fn runtime() -> tokio::runtime::Runtime {
    tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .unwrap()
}

#[test]
fn the_server_environment_serves_tls_and_requires_client_certificates() {
    let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
        return;
    };
    let (ca, ca_key) = make_ca("Env CA");
    let mut params = rcgen::CertificateParams::new(vec!["127.0.0.1".to_string()]).unwrap();
    params.is_ca = rcgen::IsCa::ExplicitNoCa;
    let key = rcgen::KeyPair::generate().unwrap();
    let leaf = params.signed_by(&key, &ca, &ca_key).unwrap();
    name_keychain(
        "EPICS_PVAS_TLS_KEYCHAIN",
        &dir,
        &[leaf.pem(), key.serialize_pem(), ca.pem()],
    );
    // SAFETY: as in `name_keychain`.
    unsafe {
        own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", "client_cert=require");
    }

    let (cert, key) = make_leaf("alice", &ca, &ca_key);
    let known = client_config(
        &[&ca],
        Some(Identity {
            chain: vec![cert],
            key,
        }),
    );
    let unknown = client_config(&[&ca], None);
    runtime().block_on(async {
        let source = Arc::new(StaticSource::new());
        source.put("ENV:PV", 4.5).await;
        let config = PvaServerConfig::isolated().with_env().unwrap();
        let server = PvaServer::start(source, config).unwrap();
        let addr = server.tls_addr().expect("a TLS listener");
        let client = PvaClient::builder()
            .timeout(FACT_BUDGET)
            .server_addr(addr)
            .with_tls(Arc::new(known))
            .build();
        assert_eq!(value_of(client.pvget("ENV:PV").await.unwrap()), 4.5);

        let tcp = tokio::net::TcpStream::connect(addr).await.unwrap();
        let alert = match tokio_rustls::TlsConnector::from(unknown.config)
            .connect(addr.ip().into(), tcp)
            .await
        {
            // In TLS 1.3 the client is done before the server has judged it.
            Ok(mut tls) => tls.read_u8().await.unwrap_err(),
            Err(e) => e,
        };
        assert!(alert.to_string().contains("CertificateRequired"), "{alert}");
        server.stop();
    });
}

#[test]
fn a_client_keychain_that_cannot_be_loaded_dials_nothing() {
    if own_process::rerun_with_env(&[("EPICS_PVA_TLS_KEYCHAIN", "/no-such-dir/client.p12")]) {
        return;
    }
    let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    listener.set_nonblocking(true).unwrap();
    let addr = listener.local_addr().unwrap();
    let refused = |what: &str, e: epics_pva_rs::error::PvaError| {
        let e = e.to_string();
        assert!(e.contains("/no-such-dir/client.p12"), "{what}: {e}");
    };
    refused("new", PvaClient::new().err().unwrap());
    refused("try_build", PvaClient::builder().try_build().err().unwrap());

    runtime().block_on(async {
        let builder = || PvaClient::builder().timeout(FACT_BUDGET);
        for client in [
            builder().server_addr(addr).build(),
            builder().name_servers(vec![addr]).build(),
        ] {
            refused("start", client.start().await.unwrap_err());
            refused("get", client.pvget("ENV:PV").await.unwrap_err());
            refused(
                "get from",
                client.pvget_from("ENV:PV", addr).await.unwrap_err(),
            );
            refused("put", client.pvput("ENV:PV", "1").await.unwrap_err());
            refused(
                "monitor",
                client
                    .pvmonitor_events("ENV:PV", None, Default::default(), |_| ())
                    .await
                    .unwrap_err(),
            );
            refused("rpc", client.pvrpc_null("ENV:PV").await.unwrap_err());
            for got in client.pvget_many(&["ENV:PV"]).await {
                refused("get many", got.unwrap_err());
            }
        }
    });
    let nobody = listener.accept().unwrap_err();
    assert_eq!(nobody.kind(), std::io::ErrorKind::WouldBlock);
}

/// A plaintext server's value as `builder`'s client reads it.
fn read_in_plaintext(
    builder: impl FnOnce() -> epics_pva_rs::client_native::context::PvaClientBuilder,
) -> f64 {
    runtime().block_on(async {
        let source = Arc::new(StaticSource::new());
        source.put("ENV:PV", 6.5).await;
        let server = PvaServer::start(source, PvaServerConfig::isolated()).unwrap();
        let client = builder()
            .timeout(FACT_BUDGET)
            .server_addr(server.tcp_addr())
            .try_build()
            .unwrap();
        let got = client.pvget("ENV:PV").await.unwrap();
        server.stop();
        value_of(got)
    })
}

#[test]
fn a_client_keychain_in_the_environment_still_reaches_a_plaintext_server() {
    let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
        return;
    };
    name_keychain("EPICS_PVA_TLS_KEYCHAIN", &dir, &[make_ca("Env CA").0.pem()]);
    assert_eq!(read_in_plaintext(PvaClient::builder), 6.5);
}

#[test]
fn disabled_tls_ignores_a_client_keychain_that_cannot_be_loaded() {
    if own_process::rerun_with_env(&[
        ("EPICS_PVA_TLS_KEYCHAIN", "/no-such-dir/client.p12"),
        ("EPICS_PVA_TLS_DISABLE", "YES"),
    ]) {
        return;
    }
    assert_eq!(read_in_plaintext(PvaClient::builder), 6.5);
}

#[test]
fn with_tls_replaces_what_the_environment_names() {
    if own_process::rerun_with_env(&[("EPICS_PVA_TLS_KEYCHAIN", "/no-such-dir/client.p12")]) {
        return;
    }
    let (ca, ca_key) = make_ca("Given CA");
    let (cert, key) = make_leaf("server", &ca, &ca_key);
    let tls = TlsServerConfig {
        config: Arc::new(
            ServerConfig::builder()
                .with_no_client_auth()
                .with_single_cert(vec![cert], key)
                .unwrap(),
        ),
        require_client_cert: false,
        trust_roots: Arc::new(RootCertStore::empty()),
    };
    runtime().block_on(async {
        let source = Arc::new(StaticSource::new());
        source.put("ENV:PV", 8.5).await;
        let config = PvaServerConfig {
            tls: Some(Arc::new(tls)),
            disable_plaintext: true,
            ..PvaServerConfig::isolated()
        };
        let server = PvaServer::start(source, config).unwrap();
        let client = PvaClient::builder()
            .timeout(FACT_BUDGET)
            .server_addr(server.tls_addr().unwrap())
            .with_tls(Arc::new(client_config(&[&ca], None)))
            .try_build()
            .unwrap();
        assert_eq!(value_of(client.pvget("ENV:PV").await.unwrap()), 8.5);
        server.stop();
    });
}

/// A server of `name` with a certificate from `ca`, on loopback ports of its
/// own, and in plaintext unless `disable_plaintext`.
async fn serve(
    name: &str,
    value: f64,
    (ca, ca_key): (&rcgen::Certificate, &rcgen::KeyPair),
    disable_plaintext: bool,
) -> PvaServer {
    let (cert, key) = make_leaf("server", ca, ca_key);
    let tls = TlsServerConfig {
        config: Arc::new(
            ServerConfig::builder()
                .with_no_client_auth()
                .with_single_cert(vec![cert], key)
                .unwrap(),
        ),
        require_client_cert: false,
        trust_roots: Arc::new(RootCertStore::empty()),
    };
    serve_from(
        name,
        value,
        PvaServerConfig {
            tls: Some(Arc::new(tls)),
            disable_plaintext,
            ..PvaServerConfig::isolated()
        },
    )
    .await
}

async fn serve_from(name: &str, value: f64, config: PvaServerConfig) -> PvaServer {
    let source = StaticSource::new();
    source.put(name, value).await;
    PvaServer::start(Arc::new(source), config).unwrap()
}

/// A client that searches `servers` over UDP and nothing else.
fn searching(servers: &[&PvaServer]) -> epics_pva_rs::client_native::context::PvaClientBuilder {
    let targets = servers.iter().map(|server| {
        epics_pva_rs::config::Endpoint::parse("127.0.0.1", server.report().udp_port).unwrap()
    });
    PvaClient::builder()
        .timeout(FACT_BUDGET)
        .auto_addr_list(false)
        .addr_list(targets.collect())
}

/// A client whose keychain comes from the environment uses TLS with a server
/// that has it and plaintext with one that has not, found by UDP or through a
/// name server.
#[test]
fn a_client_offering_tls_finds_tls_and_plaintext_servers() {
    let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
        return;
    };
    let (ca, ca_key) = make_ca("Env CA");
    name_keychain("EPICS_PVA_TLS_KEYCHAIN", &dir, &[ca.pem()]);
    runtime().block_on(async {
        let secure = serve("SECURE:PV", 1.5, (&ca, &ca_key), true).await;
        let plain = serve_from("PLAIN:PV", 2.5, PvaServerConfig::isolated()).await;
        let client = searching(&[&secure, &plain]).build();
        assert_eq!(value_of(client.pvget("SECURE:PV").await.unwrap()), 1.5);
        assert_eq!(value_of(client.pvget("PLAIN:PV").await.unwrap()), 2.5);
        let client = searching(&[]).name_servers(vec![plain.tcp_addr()]).build();
        assert_eq!(value_of(client.pvget("PLAIN:PV").await.unwrap()), 2.5);
        secure.stop();
        plain.stop();
    });
}

/// `with_tls` makes every connection TLS and still finds its servers by
/// itself, by UDP or through a name server.
#[test]
fn a_client_requiring_tls_finds_a_tls_server() {
    let (ca, ca_key) = make_ca("Given CA");
    runtime().block_on(async {
        let server = serve("SECURE:PV", 1.5, (&ca, &ca_key), true).await;
        let by_name = searching(&[]).name_servers(vec![server.tls_addr().unwrap()]);
        for builder in [searching(&[&server]), by_name] {
            let client = builder
                .with_tls(Arc::new(client_config(&[&ca], None)))
                .build();
            assert_eq!(value_of(client.pvget("SECURE:PV").await.unwrap()), 1.5);
        }
        server.stop();
    });
}

/// A client under an asserted identity is that user to a TLS server too, the
/// certificate of the gateway it came from notwithstanding, whether the
/// certificate is from the environment or was given to `with_tls`.
#[test]
fn an_asserted_identity_is_not_overridden_by_a_certificate() {
    let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
        return;
    };
    let (ca, ca_key) = make_ca("Site CA");
    let mut params = rcgen::CertificateParams::new(vec!["127.0.0.1".to_string()]).unwrap();
    params.distinguished_name = rcgen::DistinguishedName::new();
    params
        .distinguished_name
        .push(rcgen::DnType::CommonName, "gateway");
    params.is_ca = rcgen::IsCa::ExplicitNoCa;
    let key = rcgen::KeyPair::generate().unwrap();
    let leaf = params.signed_by(&key, &ca, &ca_key).unwrap();
    name_keychain(
        "EPICS_PVA_TLS_KEYCHAIN",
        &dir,
        &[leaf.pem(), key.serialize_pem(), ca.pem()],
    );
    let given = client_config(
        &[&ca],
        Some(Identity {
            chain: vec![leaf.der().clone()],
            key: PrivatePkcs8KeyDer::from(key.serialize_der()).into(),
        }),
    );

    let (server_cert, server_key) = make_leaf("server", &ca, &ca_key);
    let trust_roots = roots_of(&[&ca]);
    let verifier = rustls::server::WebPkiClientVerifier::builder(trust_roots.clone())
        .allow_unauthenticated()
        .build()
        .unwrap();
    let tls = TlsServerConfig {
        config: Arc::new(
            ServerConfig::builder()
                .with_client_cert_verifier(verifier)
                .with_single_cert(vec![server_cert], server_key)
                .unwrap(),
        ),
        require_client_cert: false,
        trust_roots,
    };
    let (seen_tx, mut seen_rx) = tokio::sync::mpsc::unbounded_channel();
    let auth_complete: AuthCompleteHook = Arc::new(move |_peer, cred| {
        let _ = seen_tx.send((cred.method.clone(), cred.account.to_string()));
    });
    let config = PvaServerConfig {
        tls: Some(Arc::new(tls)),
        disable_plaintext: true,
        auth_complete: Some(auth_complete),
        ..PvaServerConfig::isolated()
    };
    runtime().block_on(async {
        let server = serve_from("WHO:PV", 1.5, config).await;
        let from_env = searching(&[&server]).build();
        let from_with_tls = searching(&[&server]).with_tls(Arc::new(given)).build();
        for gateway in [from_env, from_with_tls] {
            gateway.pvget("WHO:PV").await.unwrap();
            assert_eq!(
                seen_rx.recv().await.unwrap(),
                ("x509".to_string(), "gateway".to_string())
            );
            let alice = gateway.with_asserted_identity(
                "alice",
                "peer-host",
                AssertedIdentity {
                    downstream_method: "x509".into(),
                    downstream_authority: "Site CA".into(),
                },
            );
            alice.pvget("WHO:PV").await.unwrap();
            assert_eq!(
                seen_rx.recv().await.unwrap(),
                ("ca".to_string(), "alice".to_string())
            );
        }
        server.stop();
    });
}

/// What `peer` answers to a CONNECTION_VALIDATION offering `methods`: the
/// method and the credential, as sent.
async fn login_answered(
    mut peer: impl tokio::io::AsyncRead + tokio::io::AsyncWrite + Unpin,
    methods: &[&str],
) -> Vec<u8> {
    let mut offer = vec![0x00, 0x00, 0x01, 0x00, 0xFF, 0x7F, methods.len() as u8];
    for method in methods {
        offer.push(method.len() as u8);
        offer.extend_from_slice(method.as_bytes());
    }
    let mut hello = vec![0xCA, 2, 0x41, 2, 0, 0, 0, 0, 0xCA, 2, 0x40, 1];
    hello.extend_from_slice(&(offer.len() as u32).to_le_bytes());
    hello.extend_from_slice(&offer);
    peer.write_all(&hello).await.unwrap();
    peer.flush().await.unwrap();
    loop {
        let mut header = [0; 8];
        peer.read_exact(&mut header).await.unwrap();
        if header[2] & 1 != 0 {
            continue;
        }
        let mut payload = vec![0; u32::from_le_bytes(header[4..].try_into().unwrap()) as usize];
        peer.read_exact(&mut payload).await.unwrap();
        if header[3] == 1 {
            // Past the buffer size, the registry size and the QoS.
            return payload.split_off(8);
        }
    }
}

/// A client that logs in as anonymous claims no account and presents no
/// certificate, to a server and to a name server, over TCP and TLS, and when
/// `ca` is all it is offered.
#[tokio::test]
async fn an_anonymous_identity_sends_no_account_and_no_certificate() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (ca, ca_key) = make_ca("Site CA");
    let (server_cert, server_key) = make_leaf("server", &ca, &ca_key);
    let verifier = rustls::server::WebPkiClientVerifier::builder(roots_of(&[&ca]))
        .allow_unauthenticated()
        .build()
        .unwrap();
    let acceptor = tokio_rustls::TlsAcceptor::from(Arc::new(
        ServerConfig::builder()
            .with_client_cert_verifier(verifier)
            .with_single_cert(vec![server_cert], server_key)
            .unwrap(),
    ));
    let gateway_tls = Arc::new(client_config(
        &[&ca],
        Some(issued_by("gateway", (&ca, &ca_key), Vec::new())),
    ));
    let beacons = named_port::HeldPort::udp();

    for methods in [&["anonymous", "ca"][..], &["ca"]] {
        for by_name_server in [false, true] {
            for over_tls in [false, true] {
                let case = format!("{methods:?}, name server: {by_name_server}, TLS: {over_tls}");
                let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
                let addr = listener.local_addr().unwrap();
                let mut builder = PvaClient::builder()
                    .timeout(FACT_BUDGET)
                    .auto_addr_list(false)
                    .addr_list(Vec::new())
                    .broadcast_port(beacons.port)
                    .user("gateway")
                    .host("gwhost");
                builder = match by_name_server {
                    false => builder.server_addr(addr),
                    true => builder.name_servers(vec![addr]),
                };
                if over_tls {
                    builder = builder.with_tls(gateway_tls.clone());
                }
                let gateway = builder.build();
                let anonymous = gateway.with_anonymous_identity(AssertedIdentity {
                    downstream_method: "anonymous".into(),
                    downstream_authority: String::new(),
                });

                let accepted = async |client: &PvaClient| {
                    let answer = async {
                        let (tcp, _) = listener.accept().await.unwrap();
                        if !over_tls {
                            return (login_answered(tcp, methods).await, false);
                        }
                        let mut tls = acceptor.accept(tcp).await.unwrap();
                        let answer = login_answered(&mut tls, methods).await;
                        (answer, tls.get_ref().1.peer_certificates().is_some())
                    };
                    tokio::select! {
                        got = client.pvget("WHO:PV") => panic!("{case}: {got:?}"),
                        answer = tokio::time::timeout(FACT_BUDGET, answer) => answer.expect(&case),
                    }
                };
                let (answer, certificate) = accepted(&gateway).await;
                assert!(answer.starts_with(b"\x02ca\xFD"), "{case}: {answer:?}");
                assert!(
                    answer.ends_with(b"\x07gateway\x06gwhost"),
                    "{case}: {answer:?}"
                );
                assert_eq!(certificate, over_tls, "{case}");
                gateway.close();

                let (answer, certificate) = accepted(&anonymous).await;
                assert_eq!(answer, b"\x09anonymous\xFF", "{case}");
                assert!(!certificate, "{case}");
                anonymous.close();
            }
        }
    }
}

/// Verifies as `trusting` does, and takes a client without a certificate
/// only once `waived`.
#[derive(Debug)]
struct RequiredUntilWaived {
    trusting: Arc<dyn ClientCertVerifier>,
    waived: Arc<AtomicBool>,
}

impl ClientCertVerifier for RequiredUntilWaived {
    fn client_auth_mandatory(&self) -> bool {
        !self.waived.load(Ordering::SeqCst)
    }
    fn root_hint_subjects(&self) -> &[rustls::DistinguishedName] {
        self.trusting.root_hint_subjects()
    }
    fn verify_client_cert(
        &self,
        end_entity: &CertificateDer<'_>,
        intermediates: &[CertificateDer<'_>],
        now: rustls::pki_types::UnixTime,
    ) -> Result<ClientCertVerified, rustls::Error> {
        self.trusting
            .verify_client_cert(end_entity, intermediates, now)
    }
    fn verify_tls12_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &rustls::DigitallySignedStruct,
    ) -> Result<HandshakeSignatureValid, rustls::Error> {
        self.trusting.verify_tls12_signature(message, cert, dss)
    }
    fn verify_tls13_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &rustls::DigitallySignedStruct,
    ) -> Result<HandshakeSignatureValid, rustls::Error> {
        self.trusting.verify_tls13_signature(message, cert, dss)
    }
    fn supported_verify_schemes(&self) -> Vec<rustls::SignatureScheme> {
        self.trusting.supported_verify_schemes()
    }
}

/// Behind a server that requires a client certificate a gateway still reads
/// under its own, while what it puts or calls for a user ends with the
/// reason and not with a timeout. A connector waits, and connects once the
/// server takes the user.
#[tokio::test]
async fn a_client_acting_for_a_user_says_why_the_server_refused_it() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (ca, ca_key) = make_ca("Site CA");
    let (server_cert, server_key) = make_leaf("server", &ca, &ca_key);
    let trust_roots = roots_of(&[&ca]);
    let waived = Arc::new(AtomicBool::new(false));
    let verifier = RequiredUntilWaived {
        trusting: rustls::server::WebPkiClientVerifier::builder(trust_roots.clone())
            .build()
            .unwrap(),
        waived: waived.clone(),
    };
    let tls = TlsServerConfig {
        config: Arc::new(
            ServerConfig::builder()
                .with_client_cert_verifier(Arc::new(verifier))
                .with_single_cert(vec![server_cert], server_key)
                .unwrap(),
        ),
        require_client_cert: true,
        trust_roots,
    };
    let config = PvaServerConfig {
        tls: Some(Arc::new(tls)),
        disable_plaintext: true,
        ..PvaServerConfig::isolated()
    };
    let server = serve_from("WHO:PV", 1.5, config).await;
    let gateway_tls = Arc::new(client_config(
        &[&ca],
        Some(issued_by("gateway", (&ca, &ca_key), Vec::new())),
    ));
    let forced = PvaClient::builder()
        .timeout(FACT_BUDGET)
        .server_addr(server.tls_addr().unwrap());

    let mut connected = Vec::new();
    for (how, builder) in [("searched", searching(&[&server])), ("forced", forced)] {
        let gateway = builder.with_tls(gateway_tls.clone()).build();
        assert_eq!(value_of(gateway.pvget("WHO:PV").await.unwrap()), 1.5);
        let asserted = || AssertedIdentity {
            downstream_method: "ca".into(),
            downstream_authority: String::new(),
        };
        let alice = gateway.with_asserted_identity("alice", "peer-host", asserted());
        let anonymous = gateway.with_anonymous_identity(asserted());
        for (client, who) in [(alice, "user 'alice'"), (anonymous, "an anonymous user")] {
            let (tx, rx) = tokio::sync::oneshot::channel();
            let tx = Mutex::new(Some(tx));
            let connector = client
                .connect("WHO:PV")
                .on_connect(move || {
                    if let Some(tx) = tx.try_lock().unwrap().take() {
                        let _ = tx.send(());
                    }
                })
                .exec()
                .await
                .unwrap();
            let refused = |op: &str, got: Result<(), PvaError>| {
                let said = got
                    .expect_err("the server requires a certificate")
                    .to_string();
                assert!(
                    said.contains("requires a client certificate") && said.contains(who),
                    "{how} {op} for {who}: {said}"
                );
            };
            refused("put", client.pvput("WHO:PV", "2.5").await);
            // Before the channel tries again.
            refused("put", client.pvput("WHO:PV", "2.5").await);
            let argument = PvField::Structure(PvStructure::new(""));
            let desc = argument.descriptor();
            let called = client.pvrpc("WHO:PV", &desc, &argument).await;
            refused("rpc", called.map(drop));
            connected.push((client, connector, rx));
        }
        assert_eq!(value_of(gateway.pvget("WHO:PV").await.unwrap()), 1.5);
    }

    waived.store(true, Ordering::SeqCst);
    for (client, _connector, connects) in connected {
        tokio::time::timeout(FACT_BUDGET, connects)
            .await
            .expect("a refused connector gave up")
            .unwrap();
        assert_eq!(value_of(client.pvget("WHO:PV").await.unwrap()), 1.5);
    }
    server.stop();
}
