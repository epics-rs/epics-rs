//! Below CA 4.5 a UDP search reply's `m_dataType` is not the server port.
//! `udpiiu::searchRespAction` (`udpiiu.cpp:722-729`) takes the port from
//! `m_dataType` only for a reply of minor 5 or later and uses the client's
//! EPICS_CA_SERVER_PORT (`udpiiu::serverPort`) otherwise.

#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use std::time::Duration;

use epics_ca_rs::client::CaClient;
use epics_ca_rs::protocol::{CA_PROTO_SEARCH, CaHeader};
use serial_test::serial;
use tokio::net::{TcpListener, UdpSocket};

/// Answer every SEARCH that reaches `udp` as a server of `minor` would, with
/// the reply's `m_dataType`, `m_count` and `m_cid` as given and the minor in
/// its payload.
async fn answer_searches(udp: UdpSocket, minor: u16, data_type: u16, count: u16, cid: u32) {
    let mut buf = [0u8; 4096];
    loop {
        let Ok((n, client)) = udp.recv_from(&mut buf).await else {
            return;
        };
        let mut off = 0;
        while off + CaHeader::SIZE <= n {
            let Ok(req) = CaHeader::from_bytes(&buf[off..n]) else {
                break;
            };
            if req.cmmd == CA_PROTO_SEARCH {
                let mut reply = CaHeader::new(CA_PROTO_SEARCH);
                reply.postsize = 8;
                reply.data_type = data_type;
                reply.count = count;
                reply.cid = cid;
                reply.available = req.available;
                let mut dg = reply.to_bytes().to_vec();
                let mut payload = [0u8; 8];
                payload[..2].copy_from_slice(&minor.to_be_bytes());
                dg.extend_from_slice(&payload);
                let _ = udp.send_to(&dg, client).await;
            }
            off += CaHeader::SIZE + req.postsize as usize;
        }
    }
}

/// Point the next client's searches at `search` and its server port at
/// `server`.
fn point_client_at(search: u16, server: u16) {
    // SAFETY: `#[serial(epics_env)]` keeps every env-touching test apart, and
    // `CaClient::new` snapshots its configuration.
    unsafe {
        std::env::set_var("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{search}"));
        std::env::set_var("EPICS_CA_AUTO_ADDR_LIST", "NO");
        std::env::set_var("EPICS_CA_SERVER_PORT", server.to_string());
    }
}

fn clear_client_env() {
    // SAFETY: `#[serial(epics_env)]`.
    unsafe {
        std::env::remove_var("EPICS_CA_ADDR_LIST");
        std::env::remove_var("EPICS_CA_AUTO_ADDR_LIST");
        std::env::remove_var("EPICS_CA_SERVER_PORT");
    }
}

/// A minor-4 reply naming another port in `m_dataType` is dialled at the
/// configured EPICS_CA_SERVER_PORT.
#[tokio::test(flavor = "multi_thread")]
#[serial(epics_env)]
async fn a_minor_4_search_reply_is_dialled_at_the_configured_server_port() {
    let udp = UdpSocket::bind(("127.0.0.1", 0)).await.expect("bind UDP");
    let tcp = TcpListener::bind(("127.0.0.1", 0)).await.expect("bind TCP");
    let other = TcpListener::bind(("127.0.0.1", 0)).await.expect("bind TCP");
    let search = udp.local_addr().unwrap().port();
    let server = tcp.local_addr().unwrap().port();
    let named = other.local_addr().unwrap().port();
    tokio::spawn(answer_searches(udp, 4, named, 0, u32::MAX));
    point_client_at(search, server);

    let client = CaClient::new().await.expect("CA client");
    let _ch = client.create_channel("LEGACY:V44");
    let dialled = tokio::time::timeout(Duration::from_secs(5), tcp.accept()).await;
    clear_client_env();
    drop(other);
    assert!(
        dialled.is_ok(),
        "the minor-4 reply's m_dataType was dialled as the server port"
    );
}
