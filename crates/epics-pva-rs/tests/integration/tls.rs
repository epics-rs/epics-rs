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
use rustls::pki_types::{CertificateDer, PrivateKeyDer, PrivatePkcs8KeyDer, UnixTime};
use rustls::server::WebPkiClientVerifier;
use rustls::server::danger::{ClientCertVerified, ClientCertVerifier};
use rustls::{ClientConfig, RootCertStore, ServerConfig};
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};
use tokio::net::TcpStream;
use tokio::sync::Mutex;

use epics_pva_rs::auth::{TlsClientConfig, TlsServerConfig};
use epics_pva_rs::client_native::context::{AssertedIdentity, PvaClient};
use epics_pva_rs::error::PvaError;
use epics_pva_rs::proto::{Command, PvaHeader, WriteExt, encode_string_into};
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
pub(crate) fn make_ca(cn: &str) -> (rcgen::Certificate, rcgen::KeyPair) {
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
pub(crate) fn make_leaf(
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

/// A stop frees `tls_port` as it frees the plaintext port: on one thread, no
/// task of the server has run between the stop and the bind.
#[tokio::test(flavor = "current_thread")]
async fn a_stopped_server_frees_its_tls_port() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (tls, _) = self_signed_tls();
    let (_lease, (port, server)) =
        named_port::on_a_named_port_from(named_port::HeldPort::tcp, |port| {
            let cfg = PvaServerConfig {
                tls_port: port,
                tls: Some(tls.clone()),
                ..PvaServerConfig::isolated()
            };
            let server = PvaServer::start(Arc::new(StaticSource::new()), cfg).ok()?;
            (server.report().tls_port == port).then_some((port, server))
        });
    server.stop();
    std::net::TcpListener::bind(("127.0.0.1", port)).expect("the TLS port is free");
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

/// What a SEARCH offering TLS is told and what one offering plaintext, on a
/// plaintext circuit to `plain` and on a TLS one to `tls`.
async fn told_at(
    plain: std::net::SocketAddr,
    tls: std::net::SocketAddr,
    connector: &tokio_rustls::TlsConnector,
) -> [[Option<(String, u16)>; 2]; 2] {
    let mut told = [[None, None], [None, None]];
    for (slot, offered) in [&["tls"][..], &["tcp"]].into_iter().enumerate() {
        told[0][slot] = told_over_tcp(RawClient::connect(plain).await, offered).await;
        let sock = TcpStream::connect(tls)
            .await
            .unwrap_or_else(|e| panic!("connect to {tls}: {e}"));
        let secure = connector
            .connect(server_name(), sock)
            .await
            .unwrap_or_else(|e| panic!("the handshake with {tls}: {e}"));
        told[1][slot] = told_over_tcp(RawClient::over(secure).await, offered).await;
    }
    told
}

/// The lines of `logged` on a port that fell back.
fn fallbacks(logged: &[String]) -> Vec<&String> {
    let fell = |line: &&String| line.contains("unable to bind") || line.contains(" fails");
    logged.iter().filter(fell).collect()
}

/// `run_tcp_server` serves TLS on `tls_port` of its one interface: on its own
/// listener if that has the port, else beside it, on a free port if another
/// program has `tls_port`.
#[tokio::test]
async fn run_tcp_server_serves_tls_on_the_port_it_names() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (tls, connector) = self_signed_tls();
    let source = Arc::new(StaticSource::new());
    source.put("HAS:PV", 1.5).await;
    for (case, own, taken) in [
        ("its own", true, false),
        ("another", false, false),
        ("one another program has", false, true),
    ] {
        let leases = [(); 2].map(|()| named_port::HeldPort::tcp());
        let [port, other] = leases.each_ref().map(|lease| lease.port);
        let asked = if own { port } else { other };
        let _holder = taken.then(|| std::net::TcpListener::bind(("127.0.0.1", asked)).unwrap());
        let addr = std::net::SocketAddr::from(([127, 0, 0, 1], port));
        let cfg = PvaServerConfig {
            tls_port: asked,
            tls: Some(tls.clone()),
            ..PvaServerConfig::isolated()
        };
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let serving = epics_pva_rs::server_native::tcp::run_tcp_server(source.clone(), addr, cfg);
        let used = async {
            while TcpStream::connect(addr).await.is_err() {
                tokio::task::yield_now().await;
            }
            let told = told_over_tcp(RawClient::connect(addr).await, &["tls"]).await;
            let (_, tls_port) = told.expect("TLS is served");
            assert_eq!(tls_port != asked, taken, "{case}");
            let told = [
                Some(("tls".to_string(), tls_port)),
                Some(("tcp".to_string(), port)),
            ];
            let at = told_at(addr, (addr.ip(), tls_port).into(), &connector).await;
            assert_eq!(at, [told.clone(), told], "{case}");
        };
        tokio::select! {
            ended = serving => panic!("{case}: the server ended: {ended:?}"),
            used = tokio::time::timeout(FACT_BUDGET, used) => used.expect("served"),
        }
        let logged = errlog.finish();
        assert_eq!(fallbacks(&logged).len(), usize::from(taken), "{logged:?}");
    }
}

/// Every interface serves TLS on the one port that searches name, and
/// plaintext on its own: `tls_port`, whichever plaintext listeners have it,
/// unless another program has it on one of them. Then it is a free one on all
/// of them, which one warning names.
#[tokio::test]
async fn every_interface_serves_tls_on_the_port_searches_name() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (tls, connector) = self_signed_tls();
    let v4 = |last| std::net::IpAddr::from([127, 0, 0, last]);
    let v6 = std::net::IpAddr::from(std::net::Ipv6Addr::LOCALHOST);
    let any4 = std::net::IpAddr::from([0, 0, 0, 0]);
    let any6 = std::net::IpAddr::from(std::net::Ipv6Addr::UNSPECIFIED);
    let two = || vec![(v4(1), 0), (v4(2), 1)];
    // Ports are given as an index into the leases: those of the interfaces,
    // then `tls_port`, then where another program has that one.
    let mut cases = vec![
        ("the first one's", two(), 0, None),
        ("a later one's", two(), 1, None),
        ("every one's", vec![(v4(1), 0), (v4(2), 0)], 0, None),
        ("no one's", two(), 2, None),
        (
            "an interface's second one",
            vec![(v4(1), 0), (v4(1), 1), (v4(2), 0)],
            1,
            None,
        ),
        ("a wildcard's", vec![(any4, 0)], 0, None),
        ("taken on the first", two(), 2, Some(v4(1))),
        ("taken on a later one", two(), 2, Some(v4(2))),
        (
            "the first one's, taken on a later one",
            two(),
            0,
            Some(v4(2)),
        ),
        ("a later one's, taken on the first", two(), 1, Some(v4(1))),
    ];
    // Elsewhere a wildcard binds beside another program's specific address.
    if cfg!(target_os = "linux") {
        let any = vec![(any4, 0)];
        cases.push(("taken on an address of a wildcard", any, 2, Some(v4(2))));
    }
    if std::net::TcpListener::bind((v6, 0)).is_ok() {
        let v6_later = || vec![(v4(1), 0), (v6, 1)];
        cases.extend([
            ("the v6 one's", vec![(v6, 0)], 0, None),
            ("a later v6 one's", v6_later(), 1, None),
            ("a later v4 one's", vec![(v6, 0), (v4(1), 1)], 1, None),
            ("no one's, v6", v6_later(), 2, None),
            ("taken on a later v6 one", v6_later(), 2, Some(v6)),
            ("the v6 wildcard's", vec![(any6, 0)], 0, None),
        ]);
    } else {
        epics_base_rs::stderr_println!("the IPv6 cases are skipped: this host has no ::1");
    }
    for (case, interfaces, tls_lease, taken_on) in cases {
        let source = Arc::new(StaticSource::new());
        source.put("HAS:PV", 1.5).await;
        let leases = [(); 3].map(|()| named_port::HeldPort::tcp());
        let ports = leases.each_ref().map(|lease| lease.port);
        let asked = ports[tls_lease];
        let _holder = taken_on.map(|ip| std::net::TcpListener::bind((ip, asked)).unwrap());
        let cfg = PvaServerConfig {
            interfaces: interfaces
                .iter()
                .map(|&(ip, lease)| std::net::SocketAddr::new(ip, ports[lease]).into())
                .collect(),
            tcp_port: ports[0],
            tls_port: asked,
            tls: Some(tls.clone()),
            ..PvaServerConfig::isolated()
        };
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let server = PvaServer::start(source, cfg).unwrap_or_else(|e| panic!("{case}: {e}"));
        let logged = errlog.finish();
        let report = server.report();
        assert_eq!(report.tcp_port, ports[0], "{case}");
        assert_eq!(report.tls_port != asked, taken_on.is_some(), "{case}");
        assert_eq!(server.tls_addr().unwrap().port(), report.tls_port, "{case}");

        let fell = fallbacks(&logged);
        assert_eq!(
            fell.len(),
            usize::from(taken_on.is_some()),
            "{case}: {logged:?}"
        );
        for line in fell {
            let from = format!("WARN pvxs.tcp.setup Server unable to bind port {asked}, ");
            assert!(line.contains(&from), "{case}: {line}");
            let to = format!(":{}\n", report.tls_port);
            assert!(line.ends_with(&to), "{case}: {line}");
        }

        for &(interface, lease) in &interfaces {
            let reached = match interface {
                ip if ip == any4 => vec![v4(1), v4(2)],
                ip if ip == any6 => vec![v4(1), v6],
                ip => vec![ip],
            };
            let shared = interfaces
                .iter()
                .any(|&(ip, lease)| (ip, ports[lease]) == (interface, report.tls_port));
            let beside_tls = if shared { asked } else { report.tcp_port };
            for ip in reached {
                let own = std::net::SocketAddr::new(ip, ports[lease]);
                let tls_addr = std::net::SocketAddr::new(ip, report.tls_port);
                let told = told_at(own, tls_addr, &connector).await;
                let want = [own.port(), beside_tls].map(|plain| {
                    [("tls", report.tls_port), ("tcp", plain)]
                        .map(|(protocol, port)| Some((protocol.to_string(), port)))
                });
                assert_eq!(told, want, "{case}: {own}, {tls_addr}");
                // One port for both is one on every interface.
                if report.tls_port == report.tcp_port {
                    RawClient::connect(tls_addr).await;
                }
            }
        }
        server.stop();
    }
}

/// `disable_plaintext` holds on a plaintext listener that has `tls_port` as on
/// every other: a client that never begins is dropped without a greeting.
#[tokio::test]
async fn disable_plaintext_holds_on_a_shared_port() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (tls, connector) = self_signed_tls();
    let leases = [(); 2].map(|()| named_port::HeldPort::tcp());
    let ports = leases.each_ref().map(|lease| lease.port);
    let addrs = [(1, ports[0]), (2, ports[1])]
        .map(|(last, port)| std::net::SocketAddr::from(([127, 0, 0, last], port)));
    for tls_port in ports {
        let start = |tls_handshake_timeout| {
            let cfg = PvaServerConfig {
                interfaces: addrs.map(Into::into).to_vec(),
                tls_port,
                tls: Some(tls.clone()),
                tls_handshake_timeout,
                disable_plaintext: true,
                ..PvaServerConfig::isolated()
            };
            PvaServer::start(Arc::new(StaticSource::new()), cfg).expect("server start")
        };
        let served = addrs.map(|addr| [addr, std::net::SocketAddr::new(addr.ip(), tls_port)]);
        let server = start(2 * FACT_BUDGET);
        for &addr in served.as_flattened() {
            assert_serves_tls(addr, &connector).await;
        }
        server.stop();
        // Too short a time for a handshake on a starved machine.
        let server = start(Duration::from_millis(200));
        for &addr in served.as_flattened() {
            let mut silent = TcpStream::connect(addr).await.expect("connect");
            let read = tokio::time::timeout(FACT_BUDGET, silent.read(&mut [0])).await;
            assert_eq!(read.expect("never dropped").expect("read"), 0, "{addr}");
        }
        server.stop();
    }
}

/// A TLS handshake at `addr` with a server of [`self_signed_tls`], and a
/// validated circuit over it.
async fn assert_serves_tls(addr: std::net::SocketAddr, connector: &tokio_rustls::TlsConnector) {
    let sock = TcpStream::connect(addr)
        .await
        .unwrap_or_else(|e| panic!("connect to {addr}: {e}"));
    let stream = connector
        .connect(server_name(), sock)
        .await
        .unwrap_or_else(|e| panic!("the handshake with {addr}: {e}"));
    RawClient::over(stream).await;
}

/// With `tls_port` taken on the first interface, the later ones take the port
/// the first one fell back to: searches and beacons name one TLS port.
#[tokio::test]
async fn every_interface_serves_tls_on_the_port_the_first_fell_back_to() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (tls, connector) = self_signed_tls();
    let addrs = [[127, 0, 0, 1], [127, 0, 0, 2]].map(|ip| std::net::SocketAddr::from((ip, 0)));
    let (_lease, (_taken, taken_port, server)) = named_port::on_a_named_port(|port| {
        let taken = std::net::TcpListener::bind(("127.0.0.1", port)).ok()?;
        let cfg = PvaServerConfig {
            interfaces: addrs.map(Into::into).to_vec(),
            tls_port: port,
            tls: Some(tls.clone()),
            ..PvaServerConfig::isolated()
        };
        let server = PvaServer::start(Arc::new(StaticSource::new()), cfg).ok()?;
        Some((taken, port, server))
    });
    let tls_port = server.report().tls_port;
    assert_ne!(tls_port, taken_port);
    for addr in addrs {
        assert_serves_tls((addr.ip(), tls_port).into(), &connector).await;
    }
    server.stop();
}

/// An interface listed with two plaintext ports has one TLS listener.
#[tokio::test]
async fn an_interface_with_two_plaintext_ports_serves_tls_once() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (tls, connector) = self_signed_tls();
    let (_lease, (server, second)) = named_port::on_a_named_port(|second| {
        let addrs = [0, second].map(|port| std::net::SocketAddr::from(([127, 0, 0, 1], port)));
        let tls_lease = named_port::HeldPort::tcp();
        let cfg = PvaServerConfig {
            interfaces: addrs.map(Into::into).to_vec(),
            tls_port: tls_lease.port,
            tls: Some(tls.clone()),
            ..PvaServerConfig::isolated()
        };
        let server = PvaServer::start(Arc::new(StaticSource::new()), cfg).ok()?;
        Some((server, second))
    });
    RawClient::connect(server.tcp_addr()).await;
    RawClient::connect(([127, 0, 0, 1], second).into()).await;
    let tls_addr = server.tls_addr().expect("a TLS server");
    assert!(![server.tcp_addr().port(), second].contains(&tls_addr.port()));
    assert_serves_tls(tls_addr, &connector).await;
    server.stop();
}

/// `PvaServerConfig::tcp_listeners` names the addresses the server then
/// listens on, for each way its ports can be given.
#[tokio::test]
async fn a_server_listens_where_its_config_says() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (tls, _) = self_signed_tls();
    let ip = |last| std::net::IpAddr::from([127, 0, 0, last]);
    let leases = [(); 3].map(|()| named_port::HeldPort::tcp());
    let [port, own, tls_port] = leases.each_ref().map(|lease| lease.port);
    let both = [(ip(1), 0), (ip(2), own)];
    let twice = [(ip(1), 0), (ip(1), own)];
    let first_own = [(ip(1), own), (ip(2), 0)];
    let base = || PvaServerConfig {
        tcp_port: port,
        tls_port,
        ..PvaServerConfig::isolated()
    };
    let with_tls = || PvaServerConfig {
        tls: Some(tls.clone()),
        ..base()
    };
    type Addrs<'a> = &'a [(std::net::IpAddr, u16)];
    let cases: [(&str, PvaServerConfig, Addrs, Addrs); 9] = [
        (
            "no list",
            with_tls(),
            &[],
            &[(ip(1), port), (ip(1), tls_port)],
        ),
        (
            "no TLS",
            PvaServerConfig {
                tls_port: own,
                ..base()
            },
            &both,
            &[(ip(1), port), (ip(2), own)],
        ),
        (
            "TLS",
            with_tls(),
            &both,
            &[
                (ip(1), port),
                (ip(2), own),
                (ip(1), tls_port),
                (ip(2), tls_port),
            ],
        ),
        (
            "TLS alone",
            PvaServerConfig {
                disable_plaintext: true,
                ..with_tls()
            },
            &both,
            &[
                (ip(1), port),
                (ip(2), own),
                (ip(1), tls_port),
                (ip(2), tls_port),
            ],
        ),
        (
            "one interface twice",
            with_tls(),
            &twice,
            &[(ip(1), port), (ip(1), own), (ip(1), tls_port)],
        ),
        (
            "TLS on the first one's own port",
            PvaServerConfig {
                tls_port: own,
                ..with_tls()
            },
            &first_own,
            &[(ip(1), own), (ip(2), port), (ip(2), own)],
        ),
        (
            "TLS on a later one's own port",
            PvaServerConfig {
                tls_port: own,
                ..with_tls()
            },
            &both,
            &[(ip(1), port), (ip(2), own), (ip(1), own)],
        ),
        (
            "TLS on every one's port",
            PvaServerConfig {
                tls_port: port,
                ..with_tls()
            },
            &[(ip(1), 0), (ip(2), 0)],
            &[(ip(1), port), (ip(2), port)],
        ),
        (
            "ports for the system to pick",
            PvaServerConfig {
                tcp_port: 0,
                tls_port: 0,
                ..with_tls()
            },
            &[],
            &[(ip(1), 0), (ip(1), 0)],
        ),
    ];
    for (case, cfg, interfaces, want) in cases {
        let cfg = PvaServerConfig {
            interfaces: interfaces
                .iter()
                .map(|&addr| std::net::SocketAddr::from(addr).into())
                .collect(),
            ..cfg
        };
        let want: Vec<std::net::SocketAddr> = want.iter().map(|&addr| addr.into()).collect();
        assert_eq!(cfg.tcp_listeners().expect("interfaces"), want, "{case}");
        let server = PvaServer::start(Arc::new(StaticSource::new()), cfg)
            .unwrap_or_else(|e| panic!("{case}: {e}"));
        for addr in want.iter().filter(|addr| addr.port() != 0) {
            TcpStream::connect(addr)
                .await
                .unwrap_or_else(|e| panic!("{case}: connect to {addr}: {e}"));
        }
        server.stop();
    }
}

/// `[fe80::1%lo]`, without a port of its own, serves plaintext and TLS.
#[tokio::test]
async fn a_link_local_interface_serves_plaintext_and_tls() {
    let nics = epics_base_rs::net::all_external().unwrap_or_default();
    let Some((name, addr)) = nics.into_iter().find_map(|nic| {
        let ip = nic.v6.filter(std::net::Ipv6Addr::is_unicast_link_local)?;
        let addr = std::net::SocketAddrV6::new(ip, 0, 0, nic.index);
        std::net::TcpListener::bind(addr)
            .ok()
            .map(|_| (nic.name, addr))
    }) else {
        epics_base_rs::stderr_println!("skipped: this host has no link-local IPv6 address");
        return;
    };
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (tls, connector) = self_signed_tls();
    let interface = format!("[{}%{name}]", addr.ip());
    let cfg = PvaServerConfig {
        interfaces: vec![epics_pva_rs::config::Endpoint::parse(&interface, 0).unwrap()],
        tls: Some(tls),
        ..PvaServerConfig::isolated()
    };
    let server = PvaServer::start(Arc::new(StaticSource::new()), cfg).expect(&interface);
    RawClient::connect(server.tcp_addr()).await;
    assert_serves_tls(server.tls_addr().expect("a TLS server"), &connector).await;
    server.stop();
}

/// The addresses a server gives out are ones it listens on, with loopback
/// among its interfaces or not.
#[tokio::test]
async fn a_server_on_one_address_gives_that_address() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (tls, connector) = self_signed_tls();
    let only = std::net::IpAddr::from([127, 0, 0, 2]);
    let listed = PvaServerConfig {
        interfaces: vec![std::net::SocketAddr::new(only, 0).into()],
        ..PvaServerConfig::isolated()
    };
    let bound = PvaServerConfig {
        interfaces: Vec::new(),
        bind_ip: only,
        ..PvaServerConfig::isolated()
    };
    for config in [listed, bound] {
        let source = Arc::new(StaticSource::new());
        source.put("ONE:PV", 1.5).await;
        let cfg = PvaServerConfig {
            tls: Some(tls.clone()),
            ..config
        };
        let server = PvaServer::start(source, cfg).expect("server start");
        RawClient::connect(server.tcp_addr()).await;
        assert_serves_tls(server.tls_addr().expect("a TLS server"), &connector).await;
        let client = server.client_config();
        let got = tokio::time::timeout(FACT_BUDGET, client.pvget("ONE:PV")).await;
        got.expect("no reply").expect("pvget");
        server.stop();
    }
}

/// The certificates a peer presents, leaf first, and the leaf's key.
struct Identity {
    chain: Vec<CertificateDer<'static>>,
    key: PrivateKeyDer<'static>,
}

pub(crate) fn roots_of(cas: &[&rcgen::Certificate]) -> Arc<RootCertStore> {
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
    let (seen_tx, mut seen_rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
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

/// Why the server at `addr` ends the connection of `client`; a server that
/// takes it says something else first.
async fn refusal_of(client: &TlsClientConfig, addr: std::net::SocketAddr) -> String {
    let tcp = TcpStream::connect(addr).await.unwrap();
    let tls = tokio_rustls::TlsConnector::from(client.config.clone())
        .connect(addr.ip().into(), tcp)
        .await;
    match tls {
        // In TLS 1.3 the client is done before the server has judged it.
        Ok(mut tls) => match tls.read_u8().await {
            Ok(_) => "none: the server speaks PVA".into(),
            Err(alert) => alert.to_string(),
        },
        Err(e) => e.to_string(),
    }
}

/// The time by which a server verifies clients, for a test to move on.
#[derive(Debug)]
pub(crate) struct Clock(std::sync::atomic::AtomicI64);

impl Clock {
    /// The end of the certificates of [`expiring_leaf`].
    fn end() -> i64 {
        rcgen::date_time_ymd(2100, 1, 1).unix_timestamp()
    }

    pub(crate) fn before_the_end() -> Arc<Self> {
        Arc::new(Self((Self::end() - 5).into()))
    }

    pub(crate) fn pass_the_end(&self) {
        self.0
            .store(Self::end() + 5, std::sync::atomic::Ordering::SeqCst);
    }
}

impl rustls::time_provider::TimeProvider for Clock {
    fn current_time(&self) -> Option<UnixTime> {
        let now = self.0.load(std::sync::atomic::Ordering::SeqCst);
        Some(UnixTime::since_unix_epoch(Duration::from_secs(
            now.unsigned_abs(),
        )))
    }
}

/// A certificate that ends as [`Clock`] says.
pub(crate) fn expiring_leaf(
    ca: &rcgen::Certificate,
    ca_key: &rcgen::KeyPair,
) -> (rcgen::Certificate, rcgen::KeyPair) {
    let mut params = rcgen::CertificateParams::new(Vec::new()).unwrap();
    params.not_after = rcgen::date_time_ymd(2100, 1, 1);
    params.serial_number = Some(7.into());
    let key = rcgen::KeyPair::generate().unwrap();
    let cert = params.signed_by(&key, ca, ca_key).unwrap();
    (cert, key)
}

/// The verifier of a program that reads its CAs and revocation lists again
/// while its server runs.
#[derive(Debug)]
struct Reread(parking_lot::Mutex<Arc<dyn ClientCertVerifier>>);

impl Reread {
    fn now(&self) -> Arc<dyn ClientCertVerifier> {
        self.0.lock().clone()
    }
}

impl ClientCertVerifier for Reread {
    fn client_auth_mandatory(&self) -> bool {
        self.now().client_auth_mandatory()
    }
    fn root_hint_subjects(&self) -> &[rustls::DistinguishedName] {
        &[]
    }
    fn verify_client_cert(
        &self,
        end_entity: &CertificateDer<'_>,
        intermediates: &[CertificateDer<'_>],
        now: UnixTime,
    ) -> Result<ClientCertVerified, rustls::Error> {
        self.now()
            .verify_client_cert(end_entity, intermediates, now)
    }
    fn verify_tls12_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &rustls::DigitallySignedStruct,
    ) -> Result<rustls::client::danger::HandshakeSignatureValid, rustls::Error> {
        self.now().verify_tls12_signature(message, cert, dss)
    }
    fn verify_tls13_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &rustls::DigitallySignedStruct,
    ) -> Result<rustls::client::danger::HandshakeSignatureValid, rustls::Error> {
        self.now().verify_tls13_signature(message, cert, dss)
    }
    fn supported_verify_schemes(&self) -> Vec<rustls::SignatureScheme> {
        self.now().supported_verify_schemes()
    }
}

/// rustls resumes a session without asking its verifier, so a server that
/// kept one would let in a client whose certificate is good no more.
#[tokio::test]
async fn a_client_certificate_is_verified_for_every_circuit() {
    let _ = rustls::crypto::ring::default_provider().install_default();
    let [(ca, ca_key), (new_ca, _)] = ["Site CA", "New Site CA"].map(make_ca);
    let (leaf, leaf_key) = expiring_leaf(&ca, &ca_key);
    let crl = rcgen::CertificateRevocationListParams {
        this_update: rcgen::date_time_ymd(2020, 1, 1),
        next_update: rcgen::date_time_ymd(2200, 1, 1),
        crl_number: 1.into(),
        issuing_distribution_point: None,
        revoked_certs: vec![rcgen::RevokedCertParams {
            serial_number: 7.into(),
            revocation_time: rcgen::date_time_ymd(2020, 1, 1),
            reason_code: None,
            invalidity_date: None,
        }],
        key_identifier_method: rcgen::KeyIdMethod::Sha256,
    }
    .signed_by(&ca, &ca_key)
    .unwrap();

    let cases = rustls::ALL_VERSIONS
        .iter()
        .flat_map(|version| [true, false].map(|require| (*version, require)))
        .flat_map(|(version, require)| {
            ["CertificateExpired", "UnknownCA", "CertificateRevoked"]
                .map(|since| (version, require, since))
        })
        .flat_map(|(version, require, since)| {
            [false, true].map(|tickets| (version, require, since, tickets))
        });
    let (ca, ca_key, new_ca, leaf, leaf_key, crl) = (&ca, &ca_key, &new_ca, &leaf, &leaf_key, &crl);
    futures_util::future::join_all(cases.map(
        |(version, require_client_cert, since, tickets)| async move {
            let what = format!(
                "{:?}, require {require_client_cert}, {since}, tickets {tickets}",
                version.version
            );
            let verifier = |ca, crls: &[_]| {
                let verifier =
                    WebPkiClientVerifier::builder(roots_of(&[ca])).with_crls(crls.iter().cloned());
                if require_client_cert {
                    verifier.build().unwrap()
                } else {
                    verifier.allow_unauthenticated().build().unwrap()
                }
            };
            let clock = Clock::before_the_end();
            let clients = Arc::new(Reread(parking_lot::Mutex::new(verifier(ca, &[]))));
            let (server_cert, server_key) = make_leaf("server", ca, ca_key);
            let mut config = ServerConfig::builder_with_protocol_versions(&[version])
                .with_client_cert_verifier(clients.clone())
                .with_single_cert(vec![server_cert], server_key)
                .unwrap();
            config.time_provider = clock.clone();
            if tickets {
                config.ticketer = rustls::crypto::ring::Ticketer::new().unwrap();
            }
            let source = Arc::new(StaticSource::new());
            source.put("AGAIN:PV", 1.5).await;
            let server = PvaServer::start(
                source,
                PvaServerConfig {
                    tls: Some(Arc::new(TlsServerConfig {
                        config: Arc::new(config),
                        require_client_cert,
                        trust_roots: roots_of(&[ca]),
                    })),
                    ..PvaServerConfig::isolated()
                },
            )
            .unwrap();
            let addr = server.tls_addr().unwrap();
            // Ours, and in `refusal_of` one that offers the sessions it was given.
            let client = Arc::new(client_config(
                &[ca],
                Some(Identity {
                    chain: vec![leaf.der().clone()],
                    key: PrivatePkcs8KeyDer::from(leaf_key.serialize_der()).into(),
                }),
            ));
            let ours = |timeout| {
                PvaClient::builder()
                    .timeout(timeout)
                    .server_addr(addr)
                    .with_tls(client.clone())
                    .build()
            };
            for _ in 0..2 {
                let refused = refusal_of(&client, addr).await;
                assert_eq!(refused, "none: the server speaks PVA", "{what}");
            }
            let got = ours(FACT_BUDGET).pvget("AGAIN:PV").await.unwrap();
            assert_eq!(value_of(got), 1.5, "{what}");

            match since {
                "CertificateExpired" => clock.pass_the_end(),
                "UnknownCA" => *clients.0.lock() = verifier(new_ca, &[]),
                _ => *clients.0.lock() = verifier(ca, std::slice::from_ref(crl.der())),
            }
            let refused = refusal_of(&client, addr).await;
            assert!(refused.contains(since), "{what}: {refused}");
            let got = ours(Duration::from_millis(500)).pvget("AGAIN:PV").await;
            assert!(got.is_err(), "{what}: {got:?}");
            server.stop();
        },
    ))
    .await;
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

        let refused = refusal_of(&unknown, addr).await;
        assert!(refused.contains("CertificateRequired"), "{refused}");
        server.stop();
    });
}

/// The keychain says nothing of client certificates, so what the program set
/// counts.
#[test]
fn a_keychain_named_over_a_tls_that_requires_client_certificates_requires_them() {
    let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
        return;
    };
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (ca, ca_key) = make_ca("Env CA");
    let mut params = rcgen::CertificateParams::new(vec!["127.0.0.1".to_string()]).unwrap();
    params.is_ca = rcgen::IsCa::ExplicitNoCa;
    let key = rcgen::KeyPair::generate().unwrap();
    let leaf = params.signed_by(&key, &ca, &ca_key).unwrap();
    let pems = [leaf.pem(), key.serialize_pem(), ca.pem()];

    let trust_roots = roots_of(&[&ca]);
    let verifier = rustls::server::WebPkiClientVerifier::builder(trust_roots.clone())
        .build()
        .unwrap();
    let (cert, key) = make_leaf("in-code", &ca, &ca_key);
    let in_code = Arc::new(TlsServerConfig {
        config: Arc::new(
            ServerConfig::builder()
                .with_client_cert_verifier(verifier)
                .with_single_cert(vec![cert], key)
                .unwrap(),
        ),
        require_client_cert: true,
        trust_roots,
    });
    let (cert, key) = make_leaf("alice", &ca, &ca_key);
    let chain = vec![cert];
    let known = Arc::new(client_config(&[&ca], Some(Identity { chain, key })));
    let unknown = client_config(&[&ca], None);
    // Once named, the server's own variable is the one that is read.
    for variable in ["EPICS_PVA_TLS_KEYCHAIN", "EPICS_PVAS_TLS_KEYCHAIN"] {
        name_keychain(variable, &dir, &pems);
        runtime().block_on(async {
            let source = Arc::new(StaticSource::new());
            source.put("ENV:PV", 4.5).await;
            let config = PvaServerConfig {
                tls: Some(in_code.clone()),
                ..PvaServerConfig::isolated()
            };
            let server = PvaServer::start(source, config.with_env().unwrap()).unwrap();
            let addr = server.tls_addr().expect("a TLS listener");
            let client = PvaClient::builder()
                .timeout(FACT_BUDGET)
                .server_addr(addr)
                .with_tls(known.clone())
                .build();
            assert_eq!(value_of(client.pvget("ENV:PV").await.unwrap()), 4.5);
            let refused = refusal_of(&unknown, addr).await;
            assert!(
                refused.contains("CertificateRequired"),
                "{variable}: {refused}"
            );
            server.stop();
        });
    }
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

/// A client on a host whose `EPICS_PVA_TLS_KEYCHAIN` is set up for its IOC.
#[test]
fn a_server_keychain_in_the_environment_still_reaches_a_plaintext_server() {
    let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
        return;
    };
    let ioc = rcgen::generate_simple_self_signed(vec!["127.0.0.1".into()]).unwrap();
    name_keychain(
        "EPICS_PVA_TLS_KEYCHAIN",
        &dir,
        &[ioc.cert.pem(), ioc.key_pair.serialize_pem()],
    );
    assert_eq!(read_in_plaintext(PvaClient::builder), 6.5);
}

/// An IOC on a host whose `EPICS_PVA_TLS_KEYCHAIN` is set up for clients.
#[test]
fn a_client_keychain_in_the_environment_leaves_a_server_in_plaintext() {
    let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
        return;
    };
    name_keychain("EPICS_PVA_TLS_KEYCHAIN", &dir, &[make_ca("Env CA").0.pem()]);
    runtime().block_on(async {
        let source = Arc::new(StaticSource::new());
        source.put("ENV:PV", 2.5).await;
        let config = PvaServerConfig::isolated().with_env().unwrap();
        let server = PvaServer::start(source, config).unwrap();
        assert_eq!(server.tls_addr(), None);
        let client = PvaClient::builder()
            .timeout(FACT_BUDGET)
            .server_addr(server.tcp_addr())
            .try_build()
            .unwrap();
        assert_eq!(value_of(client.pvget("ENV:PV").await.unwrap()), 2.5);
        server.stop();
    });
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

/// Of two servers with one name, `with_tls` takes the one that has TLS,
/// whichever is asked first.
#[test]
fn a_client_requiring_tls_takes_the_server_that_has_it() {
    let (ca, ca_key) = make_ca("Given CA");
    runtime().block_on(async {
        let secure = serve("BOTH:PV", 1.5, (&ca, &ca_key), false).await;
        let plain = serve_from("BOTH:PV", 2.5, PvaServerConfig::isolated()).await;
        for servers in [[&plain, &secure], [&secure, &plain]] {
            let client = searching(&servers)
                .with_tls(Arc::new(client_config(&[&ca], None)))
                .build();
            assert_eq!(value_of(client.pvget("BOTH:PV").await.unwrap()), 1.5);
        }
        secure.stop();
        plain.stop();
    });
}

/// The answer to the UDP `search` for one channel, `name`: it is served over
/// `protocol` on `port` of the host that answers.
fn search_reply(search: &[u8], name: &str, protocol: &str, port: u16) -> Vec<u8> {
    let at = search
        .windows(name.len())
        .position(|w| w == name.as_bytes());
    let id = at.expect("the name") - 5;
    let mut p = vec![0xA5; 12];
    p.extend_from_slice(&search[8..12]);
    p.extend_from_slice(&[0; 16]);
    p.put_u16(port, ORDER);
    encode_string_into(protocol, ORDER, &mut p);
    p.put_u8(1);
    p.put_u16(1, ORDER);
    p.extend_from_slice(&search[id..id + 4]);
    let mut frame = Vec::new();
    let command = Command::SearchResponse.code();
    PvaHeader::application(true, ORDER, command, p.len() as u32).write_into(&mut frame);
    frame.extend_from_slice(&p);
    frame
}

/// `with_tls` never dials a server that answers for `tcp`, in plaintext or
/// over TLS, and searches on until one answers for `tls`.
#[test]
fn a_client_requiring_tls_never_dials_a_server_without_it() {
    let (ca, ca_key) = make_ca("Given CA");
    runtime().block_on(async {
        let secure = serve("LATE:PV", 1.5, (&ca, &ca_key), true).await;
        let plain = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        plain.set_nonblocking(true).unwrap();
        let responder = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let port = responder.local_addr().unwrap().port();
        let client = PvaClient::builder()
            .timeout(FACT_BUDGET)
            .auto_addr_list(false)
            .addr_list(vec![
                epics_pva_rs::config::Endpoint::parse("127.0.0.1", port).unwrap(),
            ])
            .with_tls(Arc::new(client_config(&[&ca], None)))
            .build();
        let plain_port = plain.local_addr().unwrap().port();
        let answers = async {
            for (protocol, port) in [
                ("tcp", plain_port),
                ("tcp", plain_port),
                ("tls", secure.report().tls_port),
            ] {
                let mut search = [0; 2048];
                let (len, from) = responder.recv_from(&mut search).await.unwrap();
                let reply = search_reply(&search[..len], "LATE:PV", protocol, port);
                responder.send_to(&reply, from).await.unwrap();
            }
        };
        let (got, ()) = tokio::join!(client.pvget("LATE:PV"), answers);
        assert_eq!(value_of(got.unwrap()), 1.5);
        let dialled = plain.accept().map(|(_, from)| from);
        assert_eq!(
            dialled.unwrap_err().kind(),
            std::io::ErrorKind::WouldBlock,
            "dialled a server without TLS"
        );
        secure.stop();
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
    let (seen_tx, mut seen_rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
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

/// A client under an asserted identity searches with its gateway's engine and
/// connects by itself: whatever the gateway does about TLS, the user finds
/// what the gateway would and is that user there, before the gateway has
/// searched and after it has closed.
#[test]
fn an_asserted_identity_finds_what_its_gateway_would_over_its_transport() {
    let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
        return;
    };
    let (ca, ca_key) = make_ca("Site CA");
    let trust_roots = roots_of(&[&ca]);
    let (cert, key) = make_leaf("server", &ca, &ca_key);
    let verifier = rustls::server::WebPkiClientVerifier::builder(trust_roots.clone())
        .allow_unauthenticated()
        .build()
        .unwrap();
    let tls = TlsServerConfig {
        config: Arc::new(
            ServerConfig::builder()
                .with_client_cert_verifier(verifier)
                .with_single_cert(vec![cert], key)
                .unwrap(),
        ),
        require_client_cert: false,
        trust_roots,
    };
    let (seen_tx, mut seen) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let auth_complete: AuthCompleteHook = Arc::new(move |_peer, cred| {
        let _ = seen_tx.send((cred.method.clone(), cred.account.to_string()));
    });
    let plain = PvaServerConfig {
        auth_complete: Some(auth_complete),
        ..PvaServerConfig::isolated()
    };
    let secure = PvaServerConfig {
        tls: Some(Arc::new(tls)),
        disable_plaintext: true,
        ..plain.clone()
    };
    runtime().block_on(async {
        let source = Arc::new(StaticSource::new());
        source.put("FIRST:PV", 1.5).await;
        source.put("LATER:PV", 2.5).await;
        let plain = PvaServer::start(source.clone(), plain).unwrap();
        let secure = PvaServer::start(source, secure).unwrap();

        let without_tls = searching(&[&plain]).build();
        name_keychain("EPICS_PVA_TLS_KEYCHAIN", &dir, &[ca.pem()]);
        let offering_tls = searching(&[&secure]).build();
        let mut params = rcgen::CertificateParams::new(Vec::<String>::new()).unwrap();
        params
            .distinguished_name
            .push(rcgen::DnType::CommonName, "gateway");
        let key = rcgen::KeyPair::generate().unwrap();
        let leaf = params.signed_by(&key, &ca, &ca_key).unwrap();
        name_keychain(
            "EPICS_PVA_TLS_KEYCHAIN",
            &dir,
            &[leaf.pem(), key.serialize_pem(), ca.pem()],
        );
        let offering_its_certificate = searching(&[&secure]).build();
        let requiring = |identity| {
            let tls = client_config(&[&ca], identity);
            searching(&[&secure]).with_tls(Arc::new(tls)).build()
        };
        let certified = issued_by("gateway", (&ca, &ca_key), Vec::new());
        for (case, gateway) in [
            ("no TLS", without_tls),
            ("offers TLS", offering_tls),
            ("offers TLS, a certificate", offering_its_certificate),
            ("requires TLS", requiring(None)),
            ("requires TLS, a certificate", requiring(Some(certified))),
        ] {
            let asserted = AssertedIdentity {
                downstream_method: "ca".into(),
                downstream_authority: String::new(),
            };
            let alice = gateway.with_asserted_identity("alice", "peer-host", asserted.clone());
            let bob = gateway.with_asserted_identity("bob", "peer-host", asserted);
            let got = alice.pvget("FIRST:PV").await.expect(case);
            assert_eq!(value_of(got), 1.5, "{case}");
            assert_eq!(seen.recv().await.unwrap(), ("ca".into(), "alice".into()));
            gateway.close();
            let got = bob.pvget("LATER:PV").await.expect(case);
            assert_eq!(value_of(got), 2.5, "{case}");
            assert_eq!(seen.recv().await.unwrap(), ("ca".into(), "bob".into()));
        }
        plain.stop();
        secure.stop();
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
/// certificate to a server, over TCP and TLS, and when `ca` is all it is
/// offered. It searches with its parent's engine, whose connection to a name
/// server is the parent's, also once the parent has closed.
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
                if by_name_server {
                    assert!(answer.ends_with(b"\x07gateway\x06gwhost"), "{case}");
                    assert_eq!(certificate, over_tls, "{case}");
                } else {
                    assert_eq!(answer, b"\x09anonymous\xFF", "{case}");
                    assert!(!certificate, "{case}");
                }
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

/// What a client on the environment's `Site CA` reads over TLS, dialling
/// 127.0.0.1, from a server with the certificate `leaf` signed by `ca`.
async fn read_over_tls(
    leaf: rcgen::CertificateParams,
    (ca, ca_key): &(rcgen::Certificate, rcgen::KeyPair),
) -> Result<f64, String> {
    let key = rcgen::KeyPair::generate().unwrap();
    let cert = leaf.signed_by(&key, ca, ca_key).unwrap();
    let key = PrivatePkcs8KeyDer::from(key.serialize_der());
    let tls = TlsServerConfig {
        config: Arc::new(
            ServerConfig::builder()
                .with_no_client_auth()
                .with_single_cert(vec![cert.der().clone()], key.into())
                .unwrap(),
        ),
        require_client_cert: false,
        trust_roots: Arc::new(RootCertStore::empty()),
    };
    let source = Arc::new(StaticSource::new());
    source.put("ENV:PV", 3.5).await;
    let config = PvaServerConfig {
        tls: Some(Arc::new(tls)),
        ..PvaServerConfig::isolated()
    };
    let server = PvaServer::start(source, config).unwrap();
    let addr = server.tls_addr().unwrap();
    let env = epics_pva_rs::auth::load_client_config().unwrap().unwrap();
    let tcp = TcpStream::connect(addr).await.unwrap();
    let shaken = tokio_rustls::TlsConnector::from(env.config.clone())
        .connect(addr.ip().into(), tcp)
        .await;
    let got = match shaken {
        Ok(_) => {
            let client = PvaClient::builder()
                .timeout(FACT_BUDGET)
                .server_addr(addr)
                .with_tls(Arc::new(env))
                .try_build()
                .unwrap();
            Ok(value_of(client.pvget("ENV:PV").await.unwrap()))
        }
        Err(e) => Err(e.to_string()),
    };
    server.stop();
    got
}

/// The certificate of a server at `sans`.
fn server_at(sans: &[&str]) -> rcgen::CertificateParams {
    let sans: Vec<String> = sans.iter().map(|san| san.to_string()).collect();
    let mut params = rcgen::CertificateParams::new(sans).unwrap();
    params.is_ca = rcgen::IsCa::ExplicitNoCa;
    params.extended_key_usages = vec![rcgen::ExtendedKeyUsagePurpose::ServerAuth];
    params
}

#[test]
fn an_environment_client_takes_a_server_the_site_ca_vouches_for() {
    let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
        return;
    };
    let site = make_ca("Site CA");
    name_keychain("EPICS_PVA_TLS_KEYCHAIN", &dir, &[site.0.pem()]);
    runtime().block_on(async {
        for sans in [
            &[][..],
            &["ioc.example"],
            &["127.0.0.1"],
            &["ioc.example", "192.0.2.1", "127.0.0.1"],
            &["::ffff:127.0.0.1"],
        ] {
            assert_eq!(
                read_over_tls(server_at(sans), &site).await,
                Ok(3.5),
                "{sans:?}"
            );
        }
    });
}

#[test]
fn an_environment_client_refuses_a_server_the_site_ca_does_not_vouch_for() {
    let Some(dir) = own_process::rerun_in_temp_dir("KEYCHAIN_DIR") else {
        return;
    };
    let site = make_ca("Site CA");
    name_keychain("EPICS_PVA_TLS_KEYCHAIN", &dir, &[site.0.pem()]);
    let mut client_only = server_at(&[]);
    client_only.extended_key_usages = vec![rcgen::ExtendedKeyUsagePurpose::ClientAuth];
    let mut expired = server_at(&[]);
    expired.not_after = rcgen::date_time_ymd(2020, 1, 1);
    let elsewhere = server_at(&["192.0.2.1", "2001:db8::1", "ioc.example"]);
    runtime().block_on(async {
        for (leaf, ca, why) in [
            (
                elsewhere,
                &site,
                &["\"127.0.0.1\"", "192.0.2.1", "2001:db8::1"][..],
            ),
            (client_only, &site, &["key usage for server authentication"]),
            (expired, &site, &["certificate expired"]),
            (server_at(&[]), &make_ca("Other CA"), &["UnknownIssuer"]),
        ] {
            let refusal = read_over_tls(leaf, ca).await.unwrap_err();
            assert!(why.iter().all(|part| refusal.contains(part)), "{refusal}");
        }
    });
}

/// Reads and events of a scalar and of an array longer than a TLS record.
#[tokio::test]
async fn a_tls_client_sees_no_event_ahead_of_an_older_read() {
    use epics_pva_rs::codec::PvaCodec;
    use epics_pva_rs::pv_request::build_pv_request_value_only;
    use epics_pva_rs::pvdata::TypedScalarArray;
    use epics_pva_rs::server_native::{SharedPV, SharedSource};
    const LONG: usize = 4000;
    const READS: u32 = 32;
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (tls, connector) = self_signed_tls();
    let desc = |value| FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![("value".into(), value)].into(),
    };
    let with = |value| {
        let mut all = PvStructure::new("");
        all.fields.push(("value".into(), value));
        PvField::Structure(all)
    };
    let short = move |v| with(PvField::Scalar(ScalarValue::Double(v)));
    let long = move |v| {
        let value = TypedScalarArray::Double(vec![v; LONG].into());
        with(PvField::ScalarArrayTyped(value))
    };
    let (source, pvs) = (SharedSource::new(), [SharedPV::new(), SharedPV::new()]);
    pvs[0]
        .open(desc(FieldDesc::Scalar(ScalarType::Double)), short(0.0))
        .expect("open");
    pvs[1]
        .open(desc(FieldDesc::ScalarArray(ScalarType::Double)), long(0.0))
        .expect("open");
    source.add("short", pvs[0].clone());
    source.add("long", pvs[1].clone());
    let cfg = PvaServerConfig {
        tls: Some(tls),
        ..PvaServerConfig::isolated()
    };
    let server = PvaServer::start(Arc::new(source), cfg).expect("server start");
    let addr = server.tls_addr().expect("a TLS port");
    let plain = TcpStream::connect(addr).await.expect("connect");
    let stream = connector.connect(server_name(), plain).await;
    let mut client = RawClient::over(stream.expect("the handshake")).await;

    let (codec, request) = (PvaCodec::new(), build_pv_request_value_only(false));
    let mut sids = Vec::new();
    for (pv, name) in (0u32..).zip(["short", "long"]) {
        let sid = client.create_channel(pv, name).await;
        client
            .write(&codec.build_monitor_init(sid, pv, &request, None))
            .await;
        assert!(
            client
                .next_reply(Command::Monitor)
                .await
                .status
                .is_success()
        );
        for ioid in (2 + pv..2 + READS).step_by(2) {
            client
                .write(&codec.build_get_init(sid, ioid, &request))
                .await;
            assert!(client.next_reply(Command::Get).await.status.is_success());
        }
        sids.push(sid);
    }
    let over = Arc::new(AtomicBool::new(false));
    let poster = std::thread::spawn({
        let over = over.clone();
        move || {
            for v in 1.. {
                pvs[0].try_post(short(v.into()));
                pvs[1].try_post(long(v.into()));
                if over.load(Ordering::Relaxed) {
                    break;
                }
            }
        }
    });
    let mut asks = Vec::new();
    for pv in 0..2 {
        asks.extend(codec.build_monitor_start(sids[pv as usize], pv));
    }
    for ioid in 2..2 + READS {
        asks.extend(codec.build_get(sids[ioid as usize % 2], ioid));
    }
    client.write(&asks).await;
    let (mut newest, mut events, mut older) = ([-1.0; 2], [0; 2], Vec::new());
    let mut reads = 0;
    while reads < 4000 {
        let got = client.poll(FACT_BUDGET).await.expect("an open circuit");
        let (_, body) = got.expect("a reply");
        let ioid = u32::from_le_bytes(body[..4].try_into().unwrap());
        let (pv, is_read) = (ioid as usize % 2, ioid > 1);
        // Behind the ioid, the subcommand, a reply's status and one byte of
        // changed fields with its length; an array's length takes five.
        let at = 7 + usize::from(is_read) + 5 * pv;
        let (values, rest) = body[at..].as_chunks::<8>();
        // An event ends with its overruns.
        let after = usize::from(!is_read);
        assert_eq!((values.len(), rest.len()), ([1, LONG][pv], after));
        assert!(values.iter().all(|v| *v == values[0]), "a torn array");
        let value = f64::from_le_bytes(values[0]);
        if is_read {
            older.extend((value < newest[pv]).then_some((ioid, value, newest[pv])));
            reads += 1;
            client.write(&codec.build_get(sids[pv], ioid)).await;
        } else {
            assert!(value > newest[pv], "{value} behind {}", newest[pv]);
            (newest[pv], events[pv]) = (value, events[pv] + 1);
        }
    }
    over.store(true, Ordering::Relaxed);
    poster.join().expect("the poster");
    assert_eq!(older, [], "ioid, its value, the event ahead of it");
    assert!(events.iter().all(|n| *n > 10), "{events:?}");
    server.stop();
}

/// A client that has not read for a while: its read waits for some of the updates
/// that stand before it, not for all, whether they are of the PV it reads or not.
#[tokio::test]
async fn a_read_over_tls_does_not_wait_for_the_whole_backlog() {
    use epics_pva_rs::codec::PvaCodec;
    use epics_pva_rs::pv_request::build_pv_request_value_only;
    use epics_pva_rs::pvdata::TypedScalarArray;
    use epics_pva_rs::server_native::{SharedPV, SharedSource};
    /// 26 MB in all, more than two sockets hold.
    const MONITORS: u32 = 64;
    const UPDATES: u32 = 4;
    const LONG: usize = 12_800;
    const READS: [u32; 2] = [5, MONITORS];
    let _ = rustls::crypto::ring::default_provider().install_default();
    let (tls, connector) = self_signed_tls();
    let value = |v: u32| {
        let mut all = PvStructure::new("");
        let value = TypedScalarArray::Double(vec![v.into(); LONG].into());
        all.fields
            .push(("value".into(), PvField::ScalarArrayTyped(value)));
        PvField::Structure(all)
    };
    let desc = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![("value".into(), FieldDesc::ScalarArray(ScalarType::Double))].into(),
    };
    let source = SharedSource::new();
    let pvs: Vec<_> = (0..=MONITORS).map(|_| SharedPV::new()).collect();
    for (n, pv) in pvs.iter().enumerate() {
        pv.open(desc.clone(), value(0)).expect("open");
        source.add(n.to_string(), pv.clone());
    }
    let cfg = PvaServerConfig {
        tls: Some(tls),
        ..PvaServerConfig::isolated()
    };
    let server = PvaServer::start(Arc::new(source), cfg).expect("server start");
    let addr = server.tls_addr().expect("a TLS port");
    let plain = TcpStream::connect(addr).await.expect("connect");
    let stream = connector.connect(server_name(), plain).await;
    let mut client = RawClient::over(stream.expect("the handshake")).await;

    let (codec, request) = (PvaCodec::new(), build_pv_request_value_only(false));
    let mut asks = Vec::new();
    for pv in 0..=MONITORS {
        let sid = client.create_channel(pv, &pv.to_string()).await;
        if READS.contains(&pv) {
            let init = codec.build_get_init(sid, MONITORS + pv, &request);
            client.write(&init).await;
            assert!(client.next_reply(Command::Get).await.status.is_success());
            asks.extend(codec.build_get(sid, MONITORS + pv));
        }
        if pv < MONITORS {
            let mut monitor = codec.build_monitor_init(sid, pv, &request, None);
            monitor.extend(codec.build_monitor_start(sid, pv));
            client.write(&monitor).await;
            assert!(
                client
                    .next_reply(Command::Monitor)
                    .await
                    .status
                    .is_success()
            );
            client.poll(FACT_BUDGET).await.expect("an open circuit");
        }
    }
    for v in 1..=UPDATES {
        for pv in &pvs {
            pv.try_post(value(v));
        }
    }
    let asked = || {
        let report = server.report();
        let channels = report.peers.iter().flat_map(|peer| &peer.1.channels_detail);
        let read = channels.filter(|channel| READS.iter().any(|pv| channel.name == pv.to_string()));
        read.map(|channel| channel.rx).sum::<u64>()
    };
    let before = asked();
    client.write(&asks).await;
    let all = before + asks.len() as u64;
    epics_base_rs::runtime::task::timeout(FACT_BUDGET, async {
        while asked() < all {
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    })
    .await
    .expect("the server reads what it is asked");

    let mut order = Vec::new();
    while order.len() < (MONITORS * UPDATES) as usize + READS.len() {
        let got = client.poll(FACT_BUDGET).await.expect("an open circuit");
        let (_, body) = got.expect("a reply");
        order.push(u32::from_le_bytes(body[..4].try_into().unwrap()));
    }
    for pv in READS {
        let read = order.iter().position(|id| *id == MONITORS + pv).unwrap();
        let behind = &order[read + 1..];
        assert!(
            behind.len() > READS.len(),
            "PV {pv} waited for every update"
        );
    }
}
