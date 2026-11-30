//! Below CA 4.8 a UDP search reply's `m_cid` is not an address.
//! `udpiiu::searchRespAction` (`udpiiu.cpp:713-729`) takes the server address
//! from `m_cid` only for a reply of minor 8 or later and from the reply's UDP
//! source otherwise.

#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use std::net::Ipv4Addr;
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

/// A minor-7 reply whose `m_cid` holds 127.0.0.2 is dialled at its source,
/// 127.0.0.1, where the server listens.
#[tokio::test(flavor = "multi_thread")]
#[serial(epics_env)]
async fn a_minor_7_search_reply_is_dialled_at_its_source() {
    let udp = UdpSocket::bind(("127.0.0.1", 0)).await.expect("bind UDP");
    let tcp = TcpListener::bind(("127.0.0.1", 0)).await.expect("bind TCP");
    let search = udp.local_addr().unwrap().port();
    let server = tcp.local_addr().unwrap().port();
    let cid = u32::from(Ipv4Addr::new(127, 0, 0, 2));
    tokio::spawn(answer_searches(udp, 7, server, 0, cid));
    point_client_at(search, server);

    let client = CaClient::new().await.expect("CA client");
    let _ch = client.create_channel("LEGACY:V47");
    let dialled = tokio::time::timeout(Duration::from_secs(5), tcp.accept()).await;
    clear_client_env();
    assert!(
        dialled.is_ok(),
        "the minor-7 reply's m_cid was dialled as the server address"
    );
}
