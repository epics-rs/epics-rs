//! Below CA 4.5 a UDP search reply's `m_dataType` is not the server port.
//! `udpiiu::searchRespAction` (`udpiiu.cpp:722-729`) takes the port from
//! `m_dataType` only for a reply of minor 5 or later and uses the client's
//! EPICS_CA_SERVER_PORT (`udpiiu::serverPort`) otherwise.

#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use std::net::Ipv4Addr;

use epics_ca_rs::client::CaClient;
use epics_ca_rs::protocol::{CA_PROTO_SEARCH, CaHeader};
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

/// The child's `search` and `server` ports, which the parent held for it,
/// with its client's searches pointed at `search` and its server port at
/// `server`; `None` in the parent.
#[must_use = "the test returns on None: its body already ran in the child"]
fn rerun_on_held_ports() -> Option<[u16; 2]> {
    named_port::rerun_holding_ports(
        [named_port::HeldPort::udp, named_port::HeldPort::tcp],
        |[search, server]| {
            vec![
                ("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{search}")),
                ("EPICS_CA_SERVER_PORT", server.to_string()),
            ]
        },
    )
}

/// A minor-4 reply naming another port in `m_dataType` is dialled at the
/// configured EPICS_CA_SERVER_PORT.
#[tokio::test(flavor = "multi_thread")]
async fn a_minor_4_search_reply_is_dialled_at_the_configured_server_port() {
    let Some([search, server]) = rerun_on_held_ports() else {
        return;
    };
    let udp = named_port::bind_udp_beside(Ipv4Addr::LOCALHOST, search).expect("bind UDP");
    udp.set_nonblocking(true).expect("nonblocking UDP");
    let udp = UdpSocket::from_std(udp).expect("UDP");
    let tcp = TcpListener::bind(("127.0.0.1", server))
        .await
        .expect("bind TCP");
    let other = TcpListener::bind(("127.0.0.1", 0)).await.expect("bind TCP");
    let named = other.local_addr().unwrap().port();
    tokio::spawn(answer_searches(udp, 4, named, 0, u32::MAX));

    let client = CaClient::new().await.expect("CA client");
    let _ch = client.create_channel("LEGACY:V44");
    let dialled = tokio::time::timeout(fact_budget::FACT_BUDGET, tcp.accept()).await;
    drop(other);
    assert!(
        dialled.is_ok(),
        "the minor-4 reply's m_dataType was dialled as the server port"
    );
}
