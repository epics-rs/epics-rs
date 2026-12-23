//! What `CaClient` does with the TLS setup it is given: it uses that setup,
//! or it does not start. It never dials plaintext instead.

#![cfg(all(feature = "client-core", feature = "experimental-rust-tls"))]

use epics_ca_rs::client::{CaClient, CaClientConfig};
use epics_ca_rs::tls::{self, TlsConfig};
use std::io::Write;
use tempfile::NamedTempFile;

const ROOTS: &str = "EPICS_CA_TLS_ROOTS_FILE";
const CERT: &str = "EPICS_CA_TLS_CLIENT_CERT";
const KEY: &str = "EPICS_CA_TLS_CLIENT_KEY";
const NAME: &str = "EPICS_CA_TLS_SERVER_NAME";

/// A self-signed certificate and its key, each in a PEM file.
fn pem() -> (NamedTempFile, NamedTempFile) {
    let made = rcgen::generate_simple_self_signed(vec!["ca-rs-test".into()]).expect("rcgen");
    let file = |text: String| {
        let mut file = NamedTempFile::new().unwrap();
        file.write_all(text.as_bytes()).unwrap();
        file
    };
    (file(made.cert.pem()), file(made.key_pair.serialize_pem()))
}

fn path(file: &NamedTempFile) -> &str {
    file.path().to_str().unwrap()
}

type Setup<'a> = [Option<&'a str>; 4];

fn vars([roots, cert, key, name]: Setup<'_>) -> [(&'static str, Option<&str>); 4] {
    [(ROOTS, roots), (CERT, cert), (KEY, key), (NAME, name)]
}

#[epics_macros_rs::epics_test]
async fn an_environment_no_circuit_could_use_stops_the_start() {
    let (cert, key) = pem();
    let (cert, key) = (path(&cert), path(&key));
    let empty = NamedTempFile::new().unwrap();
    let missing = Some("/nonexistent/file.pem");
    for setup in [
        [missing, None, None, None],
        [Some(path(&empty)), None, None, None],
        [None, Some(cert), Some(key), None],
        [Some(""), Some(cert), Some(key), None],
        [Some(cert), Some(cert), None, None],
        [Some(cert), None, Some(key), None],
        [Some(cert), Some(""), Some(key), None],
        [Some(cert), Some(cert), Some(""), None],
        [Some(cert), missing, Some(key), None],
        [Some(cert), Some(cert), missing, None],
        [None, None, None, Some("ioc.example.com")],
        [Some(""), None, None, Some("ioc.example.com")],
        [Some(cert), None, None, Some("not a name")],
    ] {
        if own_process::rerun_with_env(&vars(setup)) {
            continue;
        }
        let refused = CaClient::new().await.err().expect("no client");
        assert!(refused.to_string().contains("TLS"), "{refused}");
        return;
    }
}

#[epics_macros_rs::epics_test]
async fn a_usable_environment_or_none_starts() {
    let (cert, key) = pem();
    let (cert, key) = (path(&cert), path(&key));
    for setup in [
        [None; 4],
        [Some(cert), None, None, None],
        [Some(cert), Some(cert), Some(key), Some("ioc.example.com")],
        [Some(cert), None, None, Some("127.0.0.1")],
        [Some(""), None, None, None],
        [Some(cert), Some(""), None, None],
        [Some(cert), None, Some(""), None],
        [Some(cert), None, None, Some("")],
        [Some(""); 4],
    ] {
        if own_process::rerun_with_env(&vars(setup)) {
            continue;
        }
        assert!(CaClient::new().await.is_ok());
        return;
    }
}

#[epics_macros_rs::epics_test]
async fn a_config_no_circuit_could_use_stops_the_start() {
    if own_process::rerun_on_loopback() {
        return;
    }
    let (cert, key) = pem();
    let server = TlsConfig::server_from_pem(
        tls::load_certs(cert.path()).unwrap(),
        tls::load_private_key(key.path()).unwrap(),
    )
    .unwrap();
    let config = CaClientConfig {
        tls: Some(server),
        ..Default::default()
    };
    assert!(CaClient::new_with_config(config).await.is_err());

    let config = CaClientConfig {
        tls_server_name: Some("ioc.example.com".into()),
        ..Default::default()
    };
    assert!(CaClient::new_with_config(config).await.is_err());
}
