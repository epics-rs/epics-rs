//! A unicast SEARCH sent to a process that runs a PVA client and a PVA server
//! on one port is answered, whichever of the two bound the port first and over
//! either family. pvxs shares one socket per port between a process's client
//! and server (`UDPManager`, `udp_collector.cpp:618-637`), so the kernel has no
//! second socket of that process to hand the datagram to.

#![cfg(feature = "client")]

use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, UdpSocket};
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::Reactor;
use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::codec::PvaCodec;
use epics_pva_rs::config::Endpoint;
use epics_pva_rs::proto::Command;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::serving::{BoundPva, PvaServing};
use epics_pva_rs::server_native::{PvaServerConfig, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

const PV: &str = "UNICAST:PV";

/// Senders, each on a source port of its own: the kernel picks among
/// sockets sharing a port by the datagram's addresses, so one source would
/// test one pick.
const SENDERS: u16 = 32;

#[derive(Debug, Clone, Copy)]
enum Order {
    ClientFirst,
    ServerFirst,
}

#[derive(Debug, Clone, Copy)]
enum Kind {
    /// The IOC's server, on both backends.
    Native,
    #[cfg(tokio_backend)]
    Tokio,
}

enum Running {
    Native(Box<PvaServing>),
    #[cfg(tokio_backend)]
    Tokio(Box<epics_pva_rs::server_native::PvaServer>),
}

fn source() -> Arc<SharedSource> {
    let pv = SharedPV::build_mailbox();
    pv.open(
        FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        },
        PvField::Structure(PvStructure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
        }),
    )
    .expect("open the PV");
    let source = SharedSource::new();
    source.add(PV, pv);
    Arc::new(source)
}

/// A server listening on both families' wildcard on `port` (0: the kernel's
/// pick), and the port it holds.
fn start_server(kind: Kind, port: u16) -> (Running, u16) {
    let config = PvaServerConfig {
        tcp_port: 0,
        udp_port: port,
        interfaces: ["0.0.0.0:0", "[::]:0"]
            .map(|a| a.parse::<SocketAddr>().unwrap().into())
            .to_vec(),
        ..PvaServerConfig::isolated()
    };
    match kind {
        Kind::Native => {
            let bound = BoundPva::bind(source(), config).expect("bind the server");
            let port = bound
                .search()
                .as_ref()
                .expect("the search sockets bind")
                .local_port()
                .expect("the search port");
            let reactor = Reactor::current().expect("inside the test runtime");
            let serving = bound.serve(&reactor).expect("serve");
            (Running::Native(Box::new(serving)), port)
        }
        #[cfg(tokio_backend)]
        Kind::Tokio => {
            let server = epics_pva_rs::server_native::PvaServer::start(source(), config)
                .expect("start the server");
            let port = server.report().udp_port;
            (Running::Tokio(Box::new(server)), port)
        }
    }
}

impl Drop for Running {
    fn drop(&mut self) {
        match self {
            Self::Native(serving) => serving.server().shutdown(),
            #[cfg(tokio_backend)]
            Self::Tokio(server) => server.stop(),
        }
    }
}

/// A client whose beacon port is `port`, its sockets bound.
async fn start_client(port: u16) -> PvaClient {
    let client = PvaClient::builder()
        .broadcast_port(port)
        .addr_list(vec![Endpoint::parse("127.0.0.1", port).expect("endpoint")])
        .auto_addr_list(false)
        .timeout(FACT_BUDGET)
        .build();
    client.start().await.expect("the client binds its sockets");
    client
}

/// A number no socket holds, held by a fanout socket of this test until
/// dropped, so a client binds it first.
fn hold_a_number() -> (socket2::Socket, u16) {
    use socket2::{Domain, Protocol, Socket, Type};
    let sock = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP)).expect("UDP socket");
    epics_base_rs::net::PortUse::Shared
        .bind(
            &sock,
            SocketAddr::from((Ipv4Addr::UNSPECIFIED, 0)),
            epics_base_rs::net::PortOrigin::Chosen,
        )
        .expect("hold a number");
    let port = sock
        .local_addr()
        .ok()
        .and_then(|a| a.as_socket())
        .expect("the held number")
        .port();
    (sock, port)
}

/// The source ports of the unicast SEARCHes to `lo` on `port` that got no
/// SEARCH_RESPONSE. Each sender repeats its SEARCH until answered, so a
/// server still starting costs time and not an answer; a repeat comes from
/// the same source, which the kernel hands to the same socket.
fn unanswered(lo: IpAddr, port: u16) -> Vec<u16> {
    let codec = PvaCodec { big_endian: false };
    let senders: Vec<(UdpSocket, Vec<u8>)> = (0..SENDERS)
        .map(|i| {
            let sock =
                UdpSocket::bind((lo, 0)).unwrap_or_else(|e| panic!("bind a sender on {lo}: {e}"));
            sock.set_nonblocking(true).expect("non-blocking sender");
            let reply_port = sock.local_addr().expect("sender address").port();
            let search =
                codec.build_search(u32::from(i), u32::from(i), PV, [0; 4], reply_port, true);
            (sock, search)
        })
        .collect();
    let dest = SocketAddr::new(lo, port);
    let mut waiting: Vec<usize> = (0..senders.len()).collect();
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    let mut buf = [0u8; 1500];
    while !waiting.is_empty() && Instant::now() < deadline {
        for &i in &waiting {
            let (sock, search) = &senders[i];
            sock.send_to(search, dest).expect("send the SEARCH");
        }
        std::thread::sleep(Duration::from_millis(20));
        waiting.retain(|&i| {
            let sock = &senders[i].0;
            let mut answered = false;
            while let Ok(n) = sock.recv(&mut buf) {
                answered |= n >= 8 && buf[3] == Command::SearchResponse.code();
            }
            !answered
        });
    }
    waiting
        .into_iter()
        .map(|i| senders[i].0.local_addr().expect("sender address").port())
        .collect()
}

async fn unanswered_off_the_runtime(lo: IpAddr, port: u16) -> Vec<u16> {
    let (tx, rx) = tokio::sync::oneshot::channel();
    std::thread::spawn(move || {
        let _ = tx.send(unanswered(lo, port));
    });
    rx.await.expect("the senders' thread ends with its verdict")
}

async fn every_search_answered(kind: Kind, order: Order) {
    let (server, client, port) = match order {
        Order::ServerFirst => {
            let (server, port) = start_server(kind, 0);
            let client = start_client(port).await;
            (server, client, port)
        }
        Order::ClientFirst => {
            let (hold, port) = hold_a_number();
            let client = start_client(port).await;
            drop(hold);
            let (server, bound) = start_server(kind, port);
            assert_eq!(bound, port, "the server binds the client's number");
            (server, client, port)
        }
    };
    let mut lost = Vec::new();
    for lo in [
        IpAddr::V4(Ipv4Addr::LOCALHOST),
        IpAddr::V6(Ipv6Addr::LOCALHOST),
    ] {
        let missed = unanswered_off_the_runtime(lo, port).await;
        if !missed.is_empty() {
            lost.push(format!(
                "{lo}: {} of {SENDERS} unanswered, from ports {missed:?}",
                missed.len()
            ));
        }
    }
    drop(client);
    drop(server);
    assert!(
        lost.is_empty(),
        "{kind:?} server, {order:?}, port {port}: {}",
        lost.join("; ")
    );
}

#[epics_macros_rs::epics_test]
async fn the_native_server_answers_when_the_client_bound_first() {
    every_search_answered(Kind::Native, Order::ClientFirst).await;
}

#[epics_macros_rs::epics_test]
async fn the_native_server_answers_when_it_bound_first() {
    every_search_answered(Kind::Native, Order::ServerFirst).await;
}

#[cfg(tokio_backend)]
#[epics_macros_rs::epics_test]
async fn the_tokio_server_answers_when_the_client_bound_first() {
    every_search_answered(Kind::Tokio, Order::ClientFirst).await;
}

#[cfg(tokio_backend)]
#[epics_macros_rs::epics_test]
async fn the_tokio_server_answers_when_it_bound_first() {
    every_search_answered(Kind::Tokio, Order::ServerFirst).await;
}
