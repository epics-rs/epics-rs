//! A server whose build has no TLS does not start where the environment asks
//! for it, rather than serve plaintext.

#![cfg(not(feature = "experimental-rust-tls"))]

use epics_ca_rs::server::blocking_serving::BlockingRsrvSockets;

const VARS: [&str; 3] = [
    "EPICS_CAS_TLS_CERT_FILE",
    "EPICS_CAS_TLS_KEY_FILE",
    "EPICS_CAS_TLS_CLIENT_CA_FILE",
];

/// The variable a child has set: one child for each of them. `None` in the
/// parent.
fn one_set() -> Option<&'static str> {
    for var in VARS {
        if !own_process::rerun_with_env(&[(var, Some("/etc/epics/server.pem"))]) {
            return VARS.into_iter().find(|var| std::env::var_os(var).is_some());
        }
    }
    None
}

fn names_variable_and_feature(refused: impl std::fmt::Display, var: &str) {
    let refused = refused.to_string();
    assert!(refused.contains(var), "{refused}");
    assert!(refused.contains("experimental-rust-tls"), "{refused}");
}

#[cfg(tokio_backend)]
mod async_server {
    use super::*;
    use epics_ca_rs::server::CaServer;
    use std::sync::Arc;

    async fn server() -> Arc<CaServer> {
        let builder = CaServer::builder().port(0).tcp_port(0);
        Arc::new(builder.build().await.unwrap())
    }

    #[epics_macros_rs::epics_test]
    async fn does_not_start_with_a_variable_set() {
        let Some(var) = one_set() else { return };
        let run = server().await;
        let ended = tokio::time::timeout(fact_budget::FACT_BUDGET, run.run()).await;
        let refused = ended.expect("nothing is served").unwrap_err();
        names_variable_and_feature(refused, var);
    }

    #[epics_macros_rs::epics_test]
    async fn serves_with_every_variable_empty() {
        if own_process::rerun_with_env(&VARS.map(|var| (var, Some("")))) {
            return;
        }
        let server = server().await;
        let port = server.tcp_port();
        let mut running = tokio::task::JoinSet::new();
        running.spawn(async move { server.run().await });
        tokio::task::spawn_blocking(move || {
            raw_ca::connect_and_handshake(([127, 0, 0, 1], port).into())
        })
        .await
        .unwrap();
    }
}

#[test]
fn the_blocking_server_does_not_start_with_a_variable_set() {
    let Some(var) = one_set() else { return };
    let refused = BlockingRsrvSockets::bind(0, 0).err().expect("no server");
    names_variable_and_feature(refused, var);
}

#[test]
fn the_blocking_server_starts_with_every_variable_empty() {
    if own_process::rerun_with_env(&VARS.map(|var| (var, Some("")))) {
        return;
    }
    assert!(BlockingRsrvSockets::bind(0, 0).is_ok());
}
