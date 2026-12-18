//! Below CA 4.2 a channel connects on its claim. A pre-4.2 search reply
//! carries the channel's native type and count in `m_dataType` and `m_count`
//! (`udpiiu.cpp:731-740`), and on such a circuit the send thread connects the
//! channel as it sends the claim instead of waiting for a CREATE_CHAN reply
//! (`tcpiiu.cpp:117-130`).

#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use epics_ca_rs::DbFieldType;
use std::net::Ipv4Addr;

use epics_ca_rs::client::CaClient;
use epics_ca_rs::protocol::{CA_PROTO_SEARCH, CaHeader};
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

/// A minor-1 reply naming a one-element DOUBLE connects its channel on the
/// claim, from a server that never answers it.
#[tokio::test(flavor = "multi_thread")]
async fn a_minor_1_channel_connects_on_its_claim() {
    let Some([search, server]) = rerun_on_held_ports() else {
        return;
    };
    let udp = named_port::bind_udp_beside(Ipv4Addr::LOCALHOST, search).expect("bind UDP");
    udp.set_nonblocking(true).expect("nonblocking UDP");
    let udp = UdpSocket::from_std(udp).expect("UDP");
    let tcp = TcpListener::bind(("127.0.0.1", server))
        .await
        .expect("bind TCP");
    tokio::spawn(answer_searches(udp, 1, DbFieldType::Double as u16, 1, SID));
    tokio::spawn(async move {
        while let Ok((mut stream, _)) = tcp.accept().await {
            tokio::spawn(async move {
                let mut sink = [0u8; 4096];
                while let Ok(1..) = stream.read(&mut sink).await {}
            });
        }
    });

    let client = CaClient::new().await.expect("CA client");
    let ch = client.create_channel("LEGACY:V41");
    let connected = ch.wait_connected(fact_budget::FACT_BUDGET).await;
    let info = ch.info().await;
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
