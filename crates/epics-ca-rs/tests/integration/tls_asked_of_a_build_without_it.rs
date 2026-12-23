//! A client whose build has no TLS does not start where the environment asks
//! for it, rather than dial plaintext.

#![cfg(all(feature = "client-core", not(feature = "experimental-rust-tls")))]

use epics_ca_rs::client::CaClient;

const VARS: [&str; 4] = [
    "EPICS_CA_TLS_ROOTS_FILE",
    "EPICS_CA_TLS_CLIENT_CERT",
    "EPICS_CA_TLS_CLIENT_KEY",
    "EPICS_CA_TLS_SERVER_NAME",
];

#[epics_macros_rs::epics_test]
async fn a_set_tls_variable_stops_the_start() {
    for var in VARS {
        if own_process::rerun_with_env(&[(var, Some("ioc.example.com"))]) {
            continue;
        }
        let refused = CaClient::new().await.err().expect("no client").to_string();
        let set = VARS.into_iter().find(|var| std::env::var(var).is_ok());
        assert!(refused.contains(set.unwrap()), "{refused}");
        assert!(refused.contains("experimental-rust-tls"), "{refused}");
        return;
    }
}

#[epics_macros_rs::epics_test]
async fn an_empty_tls_variable_is_an_unset_one() {
    if own_process::rerun_with_env(&VARS.map(|var| (var, Some("")))) {
        return;
    }
    assert!(CaClient::new().await.is_ok());
}
