//! ca-gateway-rs with its own `--tls-cert` and `--tls-key` reads none of the
//! `EPICS_CAS_TLS_*` variables, so a set of them that could serve nothing does
//! not stop it. Without the flags the same set does.
#![cfg(all(feature = "ca-gateway-tls", tokio_backend, unix))]

use epics_ca_rs::client::{CaClient, CaClientConfig};
use epics_ca_rs::tls::{self, TlsConfig};
use fact_budget::FACT_BUDGET;
use named_port::HeldPort;

/// Killed on drop.
struct Gateway(std::process::Child);

impl Drop for Gateway {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn gateway(port: u16, partial: (&str, &std::path::Path)) -> std::process::Command {
    let mut command = own_process::command(env!("CARGO_BIN_EXE_ca-gateway-rs"));
    command
        .args(["--port", &port.to_string(), "--cip", "127.0.0.1:1"])
        .args(["--no-report", "--stats-prefix", "gw"])
        .env(partial.0, partial.1);
    command
}

#[tokio::test(flavor = "multi_thread")]
async fn a_gateway_with_its_own_certificate_starts_in_an_incomplete_environment() {
    let Some(ports) =
        named_port::rerun_holding_ports([HeldPort::tcp_and_udp; 2], own_process::ca_search)
    else {
        return;
    };
    let made = rcgen::generate_simple_self_signed(vec!["127.0.0.1".into()]).unwrap();
    let dir = tempfile::tempdir().unwrap();
    let [cert, key] = ["cert.pem", "key.pem"].map(|name| dir.path().join(name));
    std::fs::write(&cert, made.cert.pem()).unwrap();
    std::fs::write(&key, made.key_pair.serialize_pem()).unwrap();

    let variables = ["EPICS_CAS_TLS_CERT_FILE", "EPICS_CAS_TLS_CLIENT_CA_FILE"];
    for (port, variable) in ports.into_iter().zip(variables) {
        let refused = gateway(port, (variable, &cert)).output().unwrap();
        let said = String::from_utf8_lossy(&refused.stdout).into_owned()
            + &String::from_utf8_lossy(&refused.stderr);
        assert_eq!(refused.status.code(), Some(1), "{variable}: {said}");
        assert!(said.contains("TLS"), "{variable}: {said}");

        let child = gateway(port, (variable, &cert))
            .arg("--tls-cert")
            .arg(&cert)
            .arg("--tls-key")
            .arg(&key)
            .spawn()
            .unwrap();
        let _gateway = Gateway(child);
        let client = CaClient::new_with_config(CaClientConfig {
            tls: Some(TlsConfig::client_from_roots(
                tls::load_root_store(&cert).unwrap(),
            )),
            ..Default::default()
        })
        .await
        .unwrap();
        // One of the gateway's own PVs, so no IOC is needed behind it.
        let beat = client.create_channel("gw:heartbeat");
        beat.wait_connected(FACT_BUDGET)
            .await
            .unwrap_or_else(|e| panic!("{variable}: {e}"));
    }
}
