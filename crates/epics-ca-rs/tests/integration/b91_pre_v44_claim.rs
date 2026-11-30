//! Below CA 4.4 a claim names its channel by the sid the search reply set up,
//! with no name. `tcpiiu::createChannelRequest` (`tcpiiu.cpp:1501-1510`)
//! sends that sid, the reply's `m_cid`, on a circuit of minor 3 or less, and
//! `cac::createChannelRespAction` (`cac.cpp:1147-1152`) keeps it.

#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use std::time::Duration;

use epics_ca_rs::client::CaClient;
use epics_ca_rs::protocol::{CA_PROTO_CREATE_CHAN, CA_PROTO_SEARCH, CA_PROTO_VERSION, CaHeader};
use serial_test::serial;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, UdpSocket};

/// The sid in the reply's `m_cid`. It reads as 127.0.0.1, so a client that
/// takes `m_cid` for an address (B89) still reaches the server.
const SID: u32 = 0x7F00_0001;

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

/// On a minor-3 circuit the claim carries the search reply's sid and no
/// name. The reply's `m_dataType` is the configured server port and its sid
/// reads as the server's address, so neither B89 nor B90 decides where the
/// circuit goes.
#[tokio::test(flavor = "multi_thread")]
#[serial(epics_env)]
async fn a_minor_3_claim_names_the_search_replys_sid() {
    let udp = UdpSocket::bind(("127.0.0.1", 0)).await.expect("bind UDP");
    let tcp = TcpListener::bind(("127.0.0.1", 0)).await.expect("bind TCP");
    let search = udp.local_addr().unwrap().port();
    let server = tcp.local_addr().unwrap().port();
    tokio::spawn(answer_searches(udp, 3, server, 0, SID));
    point_client_at(search, server);

    let client = CaClient::new().await.expect("CA client");
    let _ch = client.create_channel("LEGACY:V43");
    let claim = tokio::time::timeout(Duration::from_secs(5), async {
        let (mut stream, _) = tcp.accept().await.expect("accept the circuit");
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = 3;
        stream
            .write_all(&version.to_bytes())
            .await
            .expect("send VERSION");
        loop {
            let mut head = [0u8; CaHeader::SIZE];
            stream.read_exact(&mut head).await.expect("read a frame");
            let hdr = CaHeader::from_bytes(&head).expect("parse a frame");
            let mut body = vec![0u8; hdr.postsize as usize];
            stream.read_exact(&mut body).await.expect("read its body");
            if hdr.cmmd == CA_PROTO_CREATE_CHAN {
                return (hdr.cid, hdr.postsize);
            }
        }
    })
    .await;
    clear_client_env();
    let claim = claim.expect("no claim reached the server");
    assert_eq!(
        claim,
        (SID, 0),
        "the minor-3 claim must carry the reply's sid and no name"
    );
}
