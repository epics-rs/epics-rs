//! **The introspection endpoint reports the clients, channels and limits of
//! the server it belongs to.**
//!
//! `/info` counted no client, `/clients` listed none and `/queues` gave no
//! limit, whatever the server was doing.

#![cfg(tokio_backend)]

use std::io::{Read, Write};
use std::net::{Ipv4Addr, SocketAddr, TcpStream};
use std::time::Duration;

use epics_base_rs::types::EpicsValue;
use epics_ca_rs::server::CaServer;
use raw_ca::{connect_and_handshake, create_channel};

fn get(http: SocketAddr, route: &str) -> String {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    let mut c = loop {
        match TcpStream::connect(http) {
            Ok(c) => break c,
            Err(e) => assert!(std::time::Instant::now() < deadline, "introspection: {e}"),
        }
        std::thread::sleep(Duration::from_millis(5));
    };
    write!(c, "GET {route} HTTP/1.1\r\n\r\n").expect("request");
    let mut reply = String::new();
    c.read_to_string(&mut reply).expect("reply");
    let (head, body) = reply.split_once("\r\n\r\n").expect("a header and a body");
    assert!(head.contains(" 200 "), "{head}");
    body.to_owned()
}

#[test]
fn the_endpoint_reports_the_clients_channels_and_limits() {
    let Some([http_port]) = named_port::rerun_holding_ports([named_port::HeldPort::tcp], |ports| {
        let mut vars = own_process::ca_name_servers(ports);
        vars.extend([
            ("EPICS_CAS_MAX_CHANNELS", "7".to_string()),
            ("EPICS_CAS_MAX_SUBS_PER_CHAN", "3".to_string()),
            ("EPICS_CAS_RATE_LIMIT_MSGS_PER_SEC", "1000".to_string()),
            ("EPICS_CAS_RATE_LIMIT_BURST", "2000".to_string()),
        ]);
        vars
    }) else {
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
            .port(0)
            .tcp_port(0)
            .pv("SEEN:PV", EpicsValue::Double(1.0))
            .with_introspection(http)
            .build()
            .await
            .expect("build CA server")
    });
    let ca = SocketAddr::from((Ipv4Addr::LOCALHOST, server.tcp_port()));
    rt.spawn(async move { server.run().await });

    assert_eq!(get(http, "/clients"), r#"{"clients":[]}"#);
    let mut one = connect_and_handshake(ca);
    create_channel(&mut one, 1, "SEEN:PV");
    create_channel(&mut one, 2, "SEEN:PV");
    let two = connect_and_handshake(ca);

    let info = get(http, "/info");
    assert!(info.contains(r#""clients":2,"channels":2}"#), "{info}");
    let clients = get(http, "/clients");
    for c in [&one, &two] {
        let peer = format!("\"{}\"", c.stream().local_addr().unwrap());
        assert!(clients.contains(&peer), "{peer} is not in {clients}");
    }
    assert_eq!(
        get(http, "/queues"),
        r#"{"max_channels_per_client":7,"max_subs_per_channel":3,"rate_limit_msgs_per_sec":1000,"rate_limit_burst":2000}"#
    );

    let left = format!(
        r#"{{"clients":["{}"]}}"#,
        two.stream().local_addr().unwrap()
    );
    drop(one);
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while get(http, "/clients") != left {
        assert!(
            std::time::Instant::now() < deadline,
            "a client that left is listed"
        );
        std::thread::sleep(Duration::from_millis(5));
    }
    let info = get(http, "/info");
    assert!(info.contains(r#""clients":1,"channels":0}"#), "{info}");
}
