//! **A `CaServer::run` that is dropped takes everything it started with it.**
//!
//! `run` starts the listeners, the search responders and the introspection
//! endpoint as tasks of their own. A dropped `JoinHandle` detaches its task,
//! so an aborted server kept its clients and its ports.

#![cfg(tokio_backend)]

use std::net::{Ipv4Addr, SocketAddr};
use std::time::Duration;

use epics_base_rs::types::EpicsValue;
use epics_ca_rs::server::CaServer;
use raw_ca::{connect_and_handshake, create_channel};

/// Bind until it succeeds: an aborted task lets go at its next poll.
fn released<T>(what: &str, bind: impl Fn() -> std::io::Result<T>) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while let Err(e) = bind() {
        assert!(std::time::Instant::now() < deadline, "{what}: {e}");
        std::thread::sleep(Duration::from_millis(5));
    }
}

#[test]
fn an_aborted_run_leaves_nothing_serving() {
    // The server's number is leased too: one that port 0 gave it on 127.0.0.1
    // may be another program's on another address, and the binds below fail.
    let Some([http_port, ca_port]) = named_port::rerun_holding_ports(
        [named_port::HeldPort::tcp, named_port::HeldPort::tcp_and_udp],
        own_process::ca_name_servers,
    ) else {
        return;
    };
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("build runtime");
    let http = SocketAddr::from((Ipv4Addr::LOCALHOST, http_port));
    let server = rt.block_on(async {
        CaServer::builder()
            .port(ca_port)
            .tcp_port(ca_port)
            .pv("ABORTED:PV", EpicsValue::Double(1.0))
            .with_introspection(http)
            .build()
            .await
            .expect("build CA server")
    });
    assert_eq!((server.tcp_port(), server.udp_port()), (ca_port, ca_port));
    let run = rt.spawn(async move { server.run().await });

    let mut circuit = connect_and_handshake(SocketAddr::from((Ipv4Addr::LOCALHOST, ca_port)));
    create_channel(&mut circuit, 1, "ABORTED:PV");
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    let _request = loop {
        match std::net::TcpStream::connect(http) {
            Ok(s) => break s,
            Err(e) => assert!(std::time::Instant::now() < deadline, "introspection: {e}"),
        }
        std::thread::sleep(Duration::from_millis(5));
    };

    run.abort();

    circuit.expect_closed("the circuit of an aborted server");
    let any = Ipv4Addr::UNSPECIFIED;
    released("the TCP port", || {
        std::net::TcpListener::bind((any, ca_port))
    });
    released("the search port", || {
        std::net::UdpSocket::bind((any, ca_port))
    });
    released("the introspection port", || {
        std::net::TcpListener::bind(http)
    });
}
