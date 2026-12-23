//! A circuit begins with a full TLS handshake, in a config set in code too:
//! rustls resumes a session without asking its verifier, so a certificate
//! that has expired since would still be let in.

#![cfg(feature = "experimental-rust-tls")]

use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

use epics_ca_rs::tls::TlsConfig;
use tokio_rustls::rustls;
use tokio_rustls::rustls::pki_types::{CertificateDer, PrivateKeyDer, UnixTime};
use tokio_rustls::rustls::{ClientConfig, HandshakeKind, RootCertStore, ServerConfig};

/// The time the verifying side goes by, for a test to move on.
#[derive(Debug)]
struct Clock(AtomicU64);

impl Clock {
    /// The end of every [`Identity`].
    fn end() -> rcgen::CertificateParams {
        let mut params = rcgen::CertificateParams::new(vec!["127.0.0.1".into()]).unwrap();
        params.not_after = rcgen::date_time_ymd(2100, 1, 1);
        params
    }

    fn seconds() -> u64 {
        Self::end().not_after.unix_timestamp().unsigned_abs()
    }

    fn before_the_end() -> Arc<Self> {
        Arc::new(Self(AtomicU64::new(Self::seconds() - 5)))
    }

    fn pass_the_end(&self) {
        self.0.store(Self::seconds() + 5, Ordering::SeqCst);
    }
}

impl rustls::time_provider::TimeProvider for Clock {
    fn current_time(&self) -> Option<UnixTime> {
        let now = Duration::from_secs(self.0.load(Ordering::SeqCst));
        Some(UnixTime::since_unix_epoch(now))
    }
}

/// A self-signed certificate for 127.0.0.1.
struct Identity {
    cert: CertificateDer<'static>,
    key: PrivateKeyDer<'static>,
}

impl Identity {
    fn new() -> Self {
        let _ = rustls::crypto::ring::default_provider().install_default();
        let key = rcgen::KeyPair::generate().unwrap();
        Self {
            cert: Clock::end().self_signed(&key).unwrap().der().clone(),
            key: PrivateKeyDer::Pkcs8(key.serialize_der().into()),
        }
    }

    fn roots(&self) -> RootCertStore {
        let mut roots = RootCertStore::empty();
        roots.add(self.cert.clone()).unwrap();
        roots
    }

    fn shown(&self) -> (Vec<CertificateDer<'static>>, PrivateKeyDer<'static>) {
        (vec![self.cert.clone()], self.key.clone_key())
    }
}

/// A server that keeps sessions and one that hands out tickets, each asked by
/// a client that offers what it was given.
#[cfg(tokio_backend)]
#[tokio::test]
async fn a_server_verifies_its_client_for_every_circuit() {
    use epics_ca_rs::server::CaServer;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio_rustls::rustls::server::WebPkiClientVerifier;

    if own_process::rerun_on_loopback() {
        return;
    }
    let (server, client) = (&Identity::new(), &Identity::new());
    let cases = rustls::ALL_VERSIONS
        .iter()
        .flat_map(|version| [true, false].map(|require| (*version, require)))
        .flat_map(|(version, require)| [false, true].map(|tickets| (version, require, tickets)));
    for (version, require, tickets) in cases {
        let what = format!(
            "{:?}, require {require}, tickets {tickets}",
            version.version
        );
        let clients = WebPkiClientVerifier::builder(Arc::new(client.roots()));
        let clients = if require {
            clients
        } else {
            clients.allow_unauthenticated()
        };
        let (chain, key) = server.shown();
        let mut config = ServerConfig::builder_with_protocol_versions(&[version])
            .with_client_cert_verifier(clients.build().unwrap())
            .with_single_cert(chain, key)
            .unwrap();
        let clock = Clock::before_the_end();
        config.time_provider = clock.clone();
        if tickets {
            config.ticketer = rustls::crypto::ring::Ticketer::new().unwrap();
        }
        let served = CaServer::builder()
            .port(0)
            .tcp_port(0)
            .with_tls(TlsConfig::Server(Arc::new(config)))
            .build()
            .await
            .unwrap();
        let port = served.tcp_port();
        let mut running = tokio::task::JoinSet::new();
        running.spawn(async move { served.run().await });

        let (chain, key) = client.shown();
        let config = Arc::new(
            ClientConfig::builder()
                .with_root_certificates(server.roots())
                .with_client_auth_cert(chain, key)
                .unwrap(),
        );
        let echo = || async {
            let tcp = tokio::net::TcpStream::connect(("127.0.0.1", port)).await?;
            let mut circuit = tokio_rustls::TlsConnector::from(config.clone())
                .connect("127.0.0.1".try_into().unwrap(), tcp)
                .await?;
            let mut header = [0u8; 16];
            header[1] = 23;
            circuit.write_all(&header).await?;
            circuit.read_exact(&mut header).await?;
            std::io::Result::Ok(circuit.get_ref().1.handshake_kind())
        };
        for _ in 0..2 {
            let kind = echo().await.unwrap();
            assert_eq!(kind, Some(HandshakeKind::Full), "{what}");
        }
        clock.pass_the_end();
        let refused = echo().await.map_err(|e| e.to_string());
        assert!(
            refused
                .as_ref()
                .is_err_and(|e| e.contains("CertificateExpired")),
            "{what}: {refused:?}"
        );
    }
}

/// Our client at a server that keeps sessions and cuts each circuit once its
/// channel is up.
#[cfg(feature = "client-core")]
#[epics_macros_rs::epics_test]
async fn a_client_verifies_its_server_for_every_circuit() {
    use epics_ca_rs::client::{CaClient, CaClientConfig};
    use epics_ca_rs::protocol::{
        CA_MINOR_VERSION, CA_PROTO_ACCESS_RIGHTS, CA_PROTO_CREATE_CHAN, CA_PROTO_SEARCH,
        CA_PROTO_VERSION, CaHeader,
    };
    use std::io::{Read, Write};
    use std::net::{Ipv4Addr, TcpListener, UdpSocket};

    /// The next frame's header, its payload skipped.
    fn next(from: &mut impl Read) -> std::io::Result<CaHeader> {
        let mut header = [0; CaHeader::SIZE];
        from.read_exact(&mut header)?;
        let header = CaHeader::from_bytes(&header).unwrap();
        from.read_exact(&mut vec![0; header.postsize.into()])?;
        Ok(header)
    }

    let Some([search_port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let own = Identity::new();
    for version in rustls::ALL_VERSIONS {
        let udp = UdpSocket::bind((Ipv4Addr::LOCALHOST, search_port)).unwrap();
        let tcp = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let tcp_port = tcp.local_addr().unwrap().port();
        let told = udp.try_clone().unwrap();
        // An empty datagram ends it.
        let searches = std::thread::spawn(move || {
            let mut asked = [0; 4096];
            while let Ok((n @ 1.., from)) = told.recv_from(&mut asked) {
                let mut frames = &asked[..n];
                while let Ok(header) = next(&mut frames) {
                    if header.cmmd == CA_PROTO_SEARCH {
                        let mut reply = CaHeader::new(CA_PROTO_SEARCH);
                        reply.postsize = 8;
                        reply.data_type = tcp_port;
                        reply.cid = u32::MAX;
                        reply.available = header.available;
                        let mut reply = reply.to_bytes().to_vec();
                        reply.extend(CA_MINOR_VERSION.to_be_bytes());
                        reply.extend([0; 6]);
                        told.send_to(&reply, from).unwrap();
                    }
                }
            }
        });

        let (chain, key) = own.shown();
        let config = Arc::new(
            ServerConfig::builder_with_protocol_versions(&[version])
                .with_no_client_auth()
                .with_single_cert(chain, key)
                .unwrap(),
        );
        let clock = Clock::before_the_end();
        let servers = clock.clone();
        let circuits = std::thread::spawn(move || {
            [1, 2, 3].map(|circuit| {
                let (mut sock, _) = tcp.accept().unwrap();
                let mut tls = rustls::ServerConnection::new(config.clone()).unwrap();
                let mut tls = rustls::Stream::new(&mut tls, &mut sock);
                let mut serve = || {
                    let mut version = CaHeader::new(CA_PROTO_VERSION);
                    version.count = CA_MINOR_VERSION;
                    tls.write_all(&version.to_bytes())?;
                    let asked = loop {
                        let header = next(&mut tls)?;
                        if header.cmmd == CA_PROTO_CREATE_CHAN {
                            break header;
                        }
                    };
                    let mut rights = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
                    rights.cid = asked.cid;
                    rights.available = 3;
                    let mut created = CaHeader::new(CA_PROTO_CREATE_CHAN);
                    created.data_type = 6;
                    created.count = 1;
                    created.cid = asked.cid;
                    created.available = 1;
                    tls.write_all(&[rights.to_bytes(), created.to_bytes()].concat())
                };
                let served = serve().map_err(|e| e.to_string());
                if circuit == 2 {
                    servers.pass_the_end();
                }
                served.map(|()| tls.conn.handshake_kind())
            })
        });

        let mut config = ClientConfig::builder()
            .with_root_certificates(own.roots())
            .with_no_client_auth();
        config.time_provider = clock;
        let client = CaClient::new_with_config(CaClientConfig {
            tls: Some(TlsConfig::Client(Arc::new(config))),
            ..Default::default()
        })
        .await
        .unwrap();
        let _channel = client.create_channel("AGAIN:PV");
        let circuits = epics_base_rs::runtime::task::spawn_blocking(move || circuits.join())
            .await
            .unwrap()
            .unwrap();
        client.shutdown().await;
        let waker = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        waker.send_to(&[], udp.local_addr().unwrap()).unwrap();
        searches.join().unwrap();

        let full = Ok(Some(HandshakeKind::Full));
        assert_eq!(circuits[..2], [full.clone(), full], "{version:?}");
        assert!(circuits[2].is_err(), "{version:?}: {circuits:?}");
    }
}
