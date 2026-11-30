//! Below CA 4.2 a channel connects on its claim. A pre-4.2 search reply
//! carries the channel's native type and count in `m_dataType` and `m_count`
//! (`udpiiu.cpp:731-740`), and on such a circuit the send thread connects the
//! channel as it sends the claim instead of waiting for a CREATE_CHAN reply
//! (`tcpiiu.cpp:117-130`).

#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use std::time::Duration;

use epics_ca_rs::DbFieldType;
use epics_ca_rs::client::CaClient;
use epics_ca_rs::protocol::{CA_PROTO_SEARCH, CaHeader};
use serial_test::serial;
use tokio::io::AsyncReadExt;
use tokio::net::{TcpListener, UdpSocket};

const SID: u32 = 0x5EED;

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

/// A minor-1 reply naming a one-element DOUBLE connects its channel on the
/// claim, from a server that never answers it.
#[tokio::test(flavor = "multi_thread")]
#[serial(epics_env)]
async fn a_minor_1_channel_connects_on_its_claim() {
    let udp = UdpSocket::bind(("127.0.0.1", 0)).await.expect("bind UDP");
    let tcp = TcpListener::bind(("127.0.0.1", 0)).await.expect("bind TCP");
    let search = udp.local_addr().unwrap().port();
    let server = tcp.local_addr().unwrap().port();
    tokio::spawn(answer_searches(udp, 1, DbFieldType::Double as u16, 1, SID));
    tokio::spawn(async move {
        while let Ok((mut stream, _)) = tcp.accept().await {
            tokio::spawn(async move {
                let mut sink = [0u8; 4096];
                while let Ok(1..) = stream.read(&mut sink).await {}
            });
        }
    });
    point_client_at(search, server);

    let client = CaClient::new().await.expect("CA client");
    let ch = client.create_channel("LEGACY:V41");
    let connected = ch.wait_connected(Duration::from_secs(5)).await;
    let info = ch.info().await;
    clear_client_env();
    assert!(
        connected.is_ok(),
        "the minor-1 channel did not connect on its claim"
    );
    let info = info.expect("the connected channel's info");
    assert_eq!(
        (info.native_type, info.element_count),
        (DbFieldType::Double, 1)
    );
}
