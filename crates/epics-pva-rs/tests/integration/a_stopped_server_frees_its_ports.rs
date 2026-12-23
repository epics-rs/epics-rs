//! A server that has stopped holds no port: the next one can bind its TCP and
//! its search port at once, on whatever thread it is started.

#![cfg(tokio_backend)]

use std::net::{Ipv4Addr, TcpListener, TcpStream, UdpSocket};
use std::sync::Arc;

use epics_pva_rs::PvaError;
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedSource};
use named_port::HeldPort;

#[derive(Clone, Copy, Debug)]
enum End {
    Stop,
    StopThenWait,
    Drop,
    WaitDropped,
    RunDropped,
    BoundDropped,
}

/// Runs on one thread, so none of the server's tasks has run between its end
/// and the binds.
#[tokio::test(flavor = "current_thread")]
async fn whatever_ends_a_server_frees_its_ports() {
    use End::*;
    for end in [
        Stop,
        StopThenWait,
        Drop,
        WaitDropped,
        RunDropped,
        BoundDropped,
    ] {
        let mut lost = Vec::new();
        while !end_and_rebind(end).await {
            lost.push(());
            assert!(lost.len() < named_port::ATTEMPTS, "{end:?}: no free number");
        }
    }
}

/// `false` when the server's start lost a number.
async fn end_and_rebind(end: End) -> bool {
    let (tcp, udp) = (HeldPort::tcp(), HeldPort::udp());
    let bound = match PvaServer::bind(PvaServerConfig {
        tcp_port: tcp.port,
        udp_port: udp.port,
        ..PvaServerConfig::isolated()
    }) {
        Ok(bound) => bound,
        Err(PvaError::Io(e)) if epics_base_rs::net::port_held(&e) => return false,
        Err(e) => panic!("bind: {e}"),
    };
    if bound.bound_tcp_port() != tcp.port {
        return false;
    }
    let (server, _client) = if matches!(end, End::BoundDropped) {
        drop(bound);
        (None, None)
    } else {
        let server = bound.start(Arc::new(SharedSource::new())).expect("start");
        let client = TcpStream::connect((Ipv4Addr::LOCALHOST, tcp.port)).expect("a client");
        while server.report().peers.is_empty() {
            tokio::task::yield_now().await;
        }
        (Some(server), Some(client))
    };
    // Kept to the end, as an owner that stops its server may keep it.
    let _kept = match (end, server) {
        (End::Stop, Some(server)) => {
            server.stop();
            Some(server)
        }
        (End::StopThenWait, Some(server)) => {
            server.stop();
            server.wait().await.expect("wait");
            None
        }
        (End::WaitDropped, Some(server)) => {
            let mut wait = Box::pin(server.wait());
            assert!(futures_util::poll!(&mut wait).is_pending());
            None
        }
        (End::RunDropped, Some(server)) => {
            let mut run = Box::pin(server.run());
            assert!(futures_util::poll!(&mut run).is_pending());
            None
        }
        _ => None,
    };
    TcpListener::bind((Ipv4Addr::LOCALHOST, tcp.port))
        .unwrap_or_else(|e| panic!("{end:?}: the TCP port is held: {e}"));
    UdpSocket::bind((Ipv4Addr::LOCALHOST, udp.port))
        .unwrap_or_else(|e| panic!("{end:?}: the search port is held: {e}"));
    true
}
