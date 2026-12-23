//! `CaClient::new` in a process with no descriptor left for one of its UDP
//! sockets is an error naming the socket, as `ca_context_create` fails for
//! libca (`udpiiu.cpp:174-182`, `cac.cpp:156`), and never a client whose
//! every operation answers `Shutdown`.

#![cfg(all(unix, feature = "client-core"))]

use std::fs::File;
use std::net::{Ipv4Addr, UdpSocket};
use std::time::Duration;

use epics_ca_rs::CaError;
use epics_ca_rs::client::CaClient;

/// Every descriptor the process may still open, held.
fn hold_every_descriptor() -> Vec<File> {
    std::iter::from_fn(|| File::open("/dev/null").ok()).collect()
}

#[epics_macros_rs::epics_test]
async fn a_client_without_a_udp_socket_is_an_error() {
    let Some([repeater]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], |[repeater]| {
            vec![
                ("EPICS_CA_AUTO_ADDR_LIST", "NO".to_string()),
                ("EPICS_CA_ADDR_LIST", "127.0.0.1:1".to_string()),
                ("EPICS_CA_REPEATER_PORT", repeater.to_string()),
            ]
        })
    else {
        return;
    };
    // Taken, so the client starts no repeater process.
    let _repeater = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, repeater)).expect("bind repeater");

    let mut limit = libc::rlimit {
        rlim_cur: 0,
        rlim_max: 0,
    };
    // SAFETY: `limit` is a valid rlimit for both calls.
    assert_eq!(
        unsafe { libc::getrlimit(libc::RLIMIT_NOFILE, &mut limit) },
        0
    );
    limit.rlim_cur = 256;
    // SAFETY: as above.
    assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_NOFILE, &limit) }, 0);

    let mut refusals = Vec::new();
    let client = loop {
        let mut held = hold_every_descriptor();
        held.truncate(held.len() - refusals.len());
        match CaClient::new().await {
            Ok(client) => break client,
            Err(CaError::Io(e)) => refusals.push(e.to_string()),
            Err(e) => panic!("not an I/O error: {e}"),
        }
    };
    let refused = |socket: &str| refusals.iter().any(|e| e.contains(socket));
    assert!(refused("UDP SEARCH socket"), "{refusals:?}");
    #[cfg(all(feature = "client", tokio_backend))]
    assert!(refused("UDP beacon socket"), "{refusals:?}");

    let ended = client
        .create_channel("NOBODY:SERVES:THIS")
        // not-a-wait: a dead client answers `Shutdown` at once, a live one never.
        .wait_connected(Duration::from_millis(200))
        .await;
    assert!(
        matches!(ended, Err(CaError::ChannelNotFound(_))),
        "{ended:?}"
    );
}
