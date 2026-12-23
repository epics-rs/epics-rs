//! What a `CaServer` does with the TLS setup it is given: it serves that
//! setup, or it does not start. It never serves plaintext instead.

#![cfg(all(feature = "experimental-rust-tls", tokio_backend))]

use epics_ca_rs::server::CaServer;
use epics_ca_rs::server::blocking_serving::BlockingRsrvSockets;
use epics_ca_rs::tls::{self, TlsConfig};
use std::io::Write;
use std::path::Path;
use std::sync::Arc;
use tempfile::NamedTempFile;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio_rustls::rustls::pki_types::ServerName;

const CERT: &str = "EPICS_CAS_TLS_CERT_FILE";
const KEY: &str = "EPICS_CAS_TLS_KEY_FILE";
const CLIENT_CA: &str = "EPICS_CAS_TLS_CLIENT_CA_FILE";

/// A self-signed certificate and its key, each in a PEM file.
struct Pem {
    cert: NamedTempFile,
    key: NamedTempFile,
}

fn pem() -> Pem {
    let made = rcgen::generate_simple_self_signed(vec!["ca-rs-test".into()]).expect("rcgen");
    let file = |text: String| {
        let mut file = NamedTempFile::new().unwrap();
        file.write_all(text.as_bytes()).unwrap();
        file
    };
    Pem {
        cert: file(made.cert.pem()),
        key: file(made.key_pair.serialize_pem()),
    }
}

fn path(file: &NamedTempFile) -> &str {
    file.path().to_str().unwrap()
}

/// Whether a client that trusts the certificate in `server`, and shows `client` when given, has
/// its CA_PROTO_ECHO answered.
async fn answers(port: u16, server: impl AsRef<Path>, client: Option<&Pem>) -> bool {
    let roots = tls::load_root_store(server.as_ref()).unwrap();
    let config = match client {
        None => TlsConfig::client_from_roots(roots),
        Some(own) => TlsConfig::client_mtls(
            roots,
            tls::load_certs(own.cert.path()).unwrap(),
            tls::load_private_key(own.key.path()).unwrap(),
        )
        .unwrap(),
    };
    let TlsConfig::Client(config) = config else {
        unreachable!()
    };
    let echo = async {
        let tcp = tokio::net::TcpStream::connect(("127.0.0.1", port)).await?;
        let name = ServerName::try_from("ca-rs-test").unwrap();
        let mut circuit = tokio_rustls::TlsConnector::from(config)
            .connect(name, tcp)
            .await?;
        let mut header = [0u8; 16];
        header[1] = 23;
        circuit.write_all(&header).await?;
        circuit.read_exact(&mut header).await
    };
    tokio::time::timeout(fact_budget::FACT_BUDGET, echo)
        .await
        .expect("the server answers or closes")
        .is_ok()
}

/// A client that hangs up behind its requests gets every answer, then the
/// server's `close_notify`: without it, a TLS peer cannot tell the end from a
/// cut.
#[epics_macros_rs::epics_test]
async fn a_circuit_ends_with_its_last_answer_and_close_notify() {
    use epics_ca_rs::protocol::{CA_MINOR_VERSION, CA_PROTO_ECHO, CA_PROTO_VERSION, CaHeader};
    const ECHOS: usize = 100;
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let own = pem();
    let chain = tls::load_certs(own.cert.path()).unwrap();
    let key = tls::load_private_key(own.key.path()).unwrap();
    let tls = TlsConfig::server_from_pem(chain, key).unwrap();
    let (server, _running) = serve(builder().with_tls(tls).build().await.unwrap());
    let roots = tls::load_root_store(own.cert.path()).unwrap();
    let TlsConfig::Client(config) = TlsConfig::client_from_roots(roots) else {
        unreachable!()
    };
    let answers = async {
        let tcp = tokio::net::TcpStream::connect(("127.0.0.1", server.tcp_port())).await?;
        let name = ServerName::try_from("ca-rs-test").unwrap();
        let mut circuit = tokio_rustls::TlsConnector::from(config)
            .connect(name, tcp)
            .await?;
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        circuit.write_all(&version.to_bytes()).await?;
        let echo = CaHeader::new(CA_PROTO_ECHO).to_bytes();
        circuit.write_all(&echo.repeat(ECHOS)).await?;
        circuit.shutdown().await?;
        let mut answers = Vec::new();
        circuit.read_to_end(&mut answers).await?;
        std::io::Result::Ok(answers)
    };
    let answers = tokio::time::timeout(fact_budget::FACT_BUDGET, answers)
        .await
        .expect("the server ends the circuit")
        .expect("a close_notify ends it");
    // The server's VERSION comes first.
    assert_eq!(answers.len(), CaHeader::SIZE * (1 + ECHOS));
}

fn builder() -> epics_ca_rs::server::CaServerBuilder {
    CaServer::builder().port(0).tcp_port(0)
}

/// Run `server` for as long as the returned guard lives.
fn serve(server: CaServer) -> (Arc<CaServer>, tokio::task::JoinSet<()>) {
    let server = Arc::new(server);
    let mut running = tokio::task::JoinSet::new();
    let run = server.clone();
    running.spawn(async move {
        let _ = run.run().await;
    });
    (server, running)
}

#[epics_macros_rs::epics_test]
async fn an_environment_that_cannot_serve_tls_stops_the_start() {
    let good = pem();
    let (cert, key) = (path(&good.cert), path(&good.key));
    let empty = NamedTempFile::new().unwrap();
    let cases = [
        (Some(cert), None, None),
        (None, Some(key), None),
        (None, None, Some(cert)),
        (Some(cert), None, Some(cert)),
        (Some("/nonexistent/cert.pem"), Some(key), None),
        (Some(cert), Some("/nonexistent/key.pem"), None),
        (Some(cert), Some(key), Some("/nonexistent/ca.pem")),
        (Some(cert), Some(key), Some(path(&empty))),
        (Some(path(&empty)), Some(key), None),
        (Some(cert), Some(""), None),
        (Some(""), Some(key), Some("")),
    ];
    for (cert, key, client_ca) in cases {
        if own_process::rerun_with_env(&[(CERT, cert), (KEY, key), (CLIENT_CA, client_ca)]) {
            continue;
        }
        let server = builder().build().await.unwrap();
        let refused = server.run().await.expect_err("nothing is served");
        assert!(refused.to_string().contains("TLS"), "{refused}");
        return;
    }
}

/// An empty variable is an unset one: with every one empty the server is a
/// plaintext one, and with an empty client CA it asks for no client
/// certificate.
#[epics_macros_rs::epics_test]
async fn an_empty_variable_is_an_unset_one() {
    let own = pem();
    let (cert, key) = (path(&own.cert), path(&own.key));
    for (cert, key) in [("", ""), (cert, key)] {
        if own_process::rerun_with_env(&[(CERT, cert), (KEY, key), (CLIENT_CA, "")]) {
            continue;
        }
        let (server, _running) = serve(builder().build().await.unwrap());
        let port = server.tcp_port();
        match std::env::var(CERT).unwrap().as_str() {
            "" => drop(
                tokio::task::spawn_blocking(move || {
                    raw_ca::connect_and_handshake(([127, 0, 0, 1], port).into())
                })
                .await
                .unwrap(),
            ),
            cert => assert!(answers(port, cert, None).await),
        }
        return;
    }
}

/// The client's three variables follow the same rule.
#[epics_macros_rs::epics_test]
async fn an_empty_client_variable_is_an_unset_one() {
    let roots = pem();
    for roots in ["", path(&roots.cert)] {
        if own_process::rerun_with_env(&[
            ("EPICS_CA_TLS_ROOTS_FILE", roots),
            ("EPICS_CA_TLS_CLIENT_CERT", ""),
            ("EPICS_CA_TLS_CLIENT_KEY", ""),
        ]) {
            continue;
        }
        let given = !std::env::var("EPICS_CA_TLS_ROOTS_FILE").unwrap().is_empty();
        assert_eq!(tls::client_from_env().unwrap().is_some(), given);
        return;
    }
}

/// `set_tls` on a server built from its parts, which is how the CA gateway
/// makes its own, comes after the build and still keeps the environment out.
#[epics_macros_rs::epics_test]
async fn a_given_config_keeps_an_incomplete_environment_out() {
    let other = pem();
    let file = path(&other.cert);
    let cases = [(Some(file), None, None), (None, None, Some(file))];
    for (cert, key, client_ca) in cases {
        if own_process::rerun_with_env(&[(CERT, cert), (KEY, key), (CLIENT_CA, client_ca)]) {
            continue;
        }
        let own = pem();
        let given = || {
            TlsConfig::server_from_pem(
                tls::load_certs(own.cert.path()).unwrap(),
                tls::load_private_key(own.key.path()).unwrap(),
            )
            .unwrap()
        };
        let before = builder().with_tls(given()).build().await.unwrap();
        let db = Arc::new(epics_base_rs::server::database::PvDatabase::new());
        let mut after = CaServer::from_parts(db, 0, None, None, None).await.unwrap();
        let TlsConfig::Server(config) = given() else {
            unreachable!()
        };
        after.set_tls(config);
        for server in [before, after] {
            let (server, _running) = serve(server);
            assert!(answers(server.tcp_port(), &own.cert, None).await);
        }
        return;
    }
}

/// The blocking driver has no TLS, so it refuses a complete setup too.
#[test]
fn the_blocking_server_does_not_start_where_tls_is_asked_for() {
    let good = pem();
    let (cert, key) = (path(&good.cert), path(&good.key));
    for key in [Some(key), None] {
        if own_process::rerun_with_env(&[(CERT, Some(cert)), (KEY, key), (CLIENT_CA, None)]) {
            continue;
        }
        let refused = BlockingRsrvSockets::bind(0, 0).err().expect("no server");
        assert!(refused.to_string().contains("TLS"), "{refused}");
        return;
    }
}

#[epics_macros_rs::epics_test]
async fn a_client_config_stops_the_start() {
    if own_process::rerun_on_loopback() {
        return;
    }
    let roots = tls::load_root_store(pem().cert.path()).unwrap();
    let given = TlsConfig::client_from_roots(roots);
    assert!(builder().with_tls(given).build().await.is_err());
}

#[epics_macros_rs::epics_test]
async fn a_server_with_tls_from_the_environment_reloads_its_files() {
    let old = pem();
    if own_process::rerun_with_env(&[
        (CERT, Some(path(&old.cert))),
        (KEY, Some(path(&old.key))),
        (CLIENT_CA, None),
    ]) {
        return;
    }
    let served = [CERT, KEY].map(|var| std::path::PathBuf::from(std::env::var_os(var).unwrap()));
    let (server, _running) = serve(builder().build().await.unwrap());
    let port = server.tcp_port();

    let new = pem();
    // An accepted connection means the files were read.
    assert!(!answers(port, &new.cert, None).await);
    std::fs::copy(new.cert.path(), &served[0]).unwrap();
    std::fs::copy(new.key.path(), &served[1]).unwrap();
    server.reload_tls().expect("reload");
    assert!(answers(port, &new.cert, None).await);

    std::fs::write(&served[1], "").unwrap();
    assert!(server.reload_tls().is_err());
    assert!(answers(port, &new.cert, None).await, "the config is kept");
}

/// softioc-rs with `args`, its server up, serving TCP on `port`. Killed on
/// drop.
struct Ioc(std::process::Child);

impl Drop for Ioc {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn softioc(port: u16, args: &[&str], env: &[(&str, &str)]) -> Ioc {
    use std::io::BufRead;
    // The server starts in iocInit, which runs only over a loaded database.
    let mut db = NamedTempFile::new().unwrap();
    writeln!(db, "record(ai, \"TLS:AI\") {{}}").unwrap();
    let (out, writer) = std::io::pipe().unwrap();
    let child = own_process::command(env!("CARGO_BIN_EXE_softioc-rs"))
        .args(["-d", path(&db)])
        .args(args)
        .env("EPICS_CA_SERVER_PORT", port.to_string())
        .envs(env.iter().copied())
        // Held open: at EOF the shell ends and the IOC exits.
        .stdin(std::process::Stdio::piped())
        .stdout(writer.try_clone().unwrap())
        .stderr(writer)
        .spawn()
        .expect("spawn softioc-rs");
    let ioc = Ioc(child);
    let up = std::io::BufReader::new(out)
        .lines()
        .map_while(Result::ok)
        .any(|line| line.contains("iocRun: All initialization complete"));
    assert!(up, "softioc-rs ended before iocRun");
    ioc
}

/// Whether the flags are complete is known once the script has run, so an
/// incomplete set fails the start of the server, not argv.
#[test]
fn a_client_ca_flag_without_a_certificate_serves_nothing() {
    let ca = pem();
    let mut db = NamedTempFile::new().unwrap();
    writeln!(db, "record(ai, \"TLS:AI\") {{}}").unwrap();
    let out = own_process::command(env!("CARGO_BIN_EXE_softioc-rs"))
        .args(["--port", "0", "-d", path(&db)])
        .args(["--tls-client-ca", path(&ca.cert)])
        .stdin(std::process::Stdio::null())
        .output()
        .unwrap();
    let said = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(1), "{out:?}");
    assert!(said.contains(CERT), "{said}");
}

/// A script's variables complete the command line's files, whichever is
/// missing.
#[epics_macros_rs::epics_test]
async fn a_startup_script_completes_the_files_of_the_command_line() {
    let Some([ca_port, key_port]) = named_port::rerun_holding_ports(
        [named_port::HeldPort::tcp_and_udp; 2],
        own_process::ca_search,
    ) else {
        return;
    };
    let (own, client) = (pem(), pem());
    let script = |lines: &[(&str, &NamedTempFile)]| {
        let mut script = NamedTempFile::new().unwrap();
        for (var, file) in lines {
            writeln!(script, "epicsEnvSet(\"{var}\", \"{}\")", path(file)).unwrap();
        }
        script
    };
    let cert = ["--tls-cert", path(&own.cert)];

    let st_cmd = script(&[(CLIENT_CA, &client.cert)]);
    let key = ["--tls-key", path(&own.key)];
    let _mtls = softioc(ca_port, &[&cert[..], &key, &[path(&st_cmd)]].concat(), &[]);
    assert!(!answers(ca_port, &own.cert, None).await);
    assert!(answers(ca_port, &own.cert, Some(&client)).await);

    let st_cmd = script(&[(KEY, &own.key)]);
    let _keyed = softioc(key_port, &[&cert[..], &[path(&st_cmd)]].concat(), &[]);
    assert!(answers(key_port, &own.cert, None).await);
}

#[epics_macros_rs::epics_test]
async fn a_client_ca_of_the_environment_binds_a_certificate_of_the_command_line() {
    let Some([port]) = named_port::rerun_holding_ports(
        [named_port::HeldPort::tcp_and_udp],
        own_process::ca_search,
    ) else {
        return;
    };
    let (own, client) = (pem(), pem());
    let _ioc = softioc(
        port,
        &["--tls-cert", path(&own.cert), "--tls-key", path(&own.key)],
        &[(CLIENT_CA, path(&client.cert))],
    );
    assert!(!answers(port, &own.cert, None).await);
    assert!(answers(port, &own.cert, Some(&client)).await);
}

/// The files a reload reads are the command line's, not the environment's,
/// and they keep the client CA.
#[epics_macros_rs::epics_test]
async fn a_reload_reads_the_files_of_the_command_line() {
    let Some([port, admin]) = named_port::rerun_holding_ports(
        [named_port::HeldPort::tcp_and_udp, named_port::HeldPort::tcp],
        |[port, _]| own_process::ca_search([port]),
    ) else {
        return;
    };
    let (own, client, other) = (pem(), pem(), pem());
    let _ioc = softioc(
        port,
        &[
            "--tls-cert",
            path(&own.cert),
            "--tls-key",
            path(&own.key),
            "--tls-client-ca",
            path(&client.cert),
        ],
        &[
            (
                "EPICS_CAS_INTROSPECTION_ADDR",
                &format!("127.0.0.1:{admin}"),
            ),
            (CERT, path(&other.cert)),
            (KEY, path(&other.key)),
        ],
    );
    let new = pem();
    // An answered connection means the files were read.
    assert!(!answers(port, &new.cert, Some(&client)).await);
    std::fs::copy(new.cert.path(), own.cert.path()).unwrap();
    std::fs::copy(new.key.path(), own.key.path()).unwrap();
    assert!(!answers(port, &new.cert, Some(&client)).await);

    let reply = post(admin, "/reload-tls").await;
    assert!(reply.starts_with("HTTP/1.1 200"), "{reply}");
    assert!(answers(port, &new.cert, Some(&client)).await);
    assert!(!answers(port, &new.cert, None).await);
}

/// A server given a config has no files, whatever the environment names.
#[epics_macros_rs::epics_test]
async fn a_reload_of_a_given_config_reads_nothing() {
    let other = pem();
    if own_process::rerun_with_env(&[
        (CERT, Some(path(&other.cert))),
        (KEY, Some(path(&other.key))),
        (CLIENT_CA, None),
    ]) {
        return;
    }
    let own = pem();
    let given = TlsConfig::server_from_pem(
        tls::load_certs(own.cert.path()).unwrap(),
        tls::load_private_key(own.key.path()).unwrap(),
    )
    .unwrap();
    let (server, _running) = serve(builder().with_tls(given).build().await.unwrap());
    assert!(server.reload_tls().is_err());
    assert!(answers(server.tcp_port(), &own.cert, None).await);
}

async fn post(port: u16, route: &str) -> String {
    let mut http = tokio::net::TcpStream::connect(("127.0.0.1", port))
        .await
        .unwrap();
    let request = format!("POST {route} HTTP/1.1\r\nHost: ioc\r\nContent-Length: 0\r\n\r\n");
    http.write_all(request.as_bytes()).await.unwrap();
    let mut reply = String::new();
    http.read_to_string(&mut reply).await.unwrap();
    reply
}
