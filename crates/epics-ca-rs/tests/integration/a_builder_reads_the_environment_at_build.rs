//! `CaServerBuilder::build` is where a server built in code starts, as
//! `iocInit` is for an IOC, so it takes the environment as it is then.

#![cfg(tokio_backend)]

use std::net::{Ipv4Addr, SocketAddr};
use std::time::Duration;

use epics_base_rs::runtime::env;
use epics_ca_rs::server::CaServer;
use named_port::HeldPort;

#[test]
fn a_builder_reads_the_environment_at_build() {
    let Some([_early, port, http]) = named_port::rerun_holding_ports(
        [HeldPort::tcp_and_udp, HeldPort::tcp_and_udp, HeldPort::tcp],
        |[early, _, _]| {
            vec![
                ("EPICS_CAS_SERVER_PORT", early.to_string()),
                ("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1".to_string()),
                ("EPICS_CAS_AUTO_BEACON_ADDR_LIST", "NO".to_string()),
            ]
        },
    ) else {
        return;
    };
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("build runtime");
    let http = SocketAddr::from((Ipv4Addr::LOCALHOST, http));

    let builder = CaServer::builder();
    env::set("EPICS_CAS_SERVER_PORT", port.to_string());
    env::set("EPICS_CAS_INTROSPECTION_ADDR", http.to_string());
    let server = rt.block_on(builder.build()).expect("build CA server");

    assert_eq!((server.tcp_port(), server.udp_port()), (port, port));
    let _run = rt.spawn(async move { server.run().await });
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while let Err(e) = std::net::TcpStream::connect(http) {
        assert!(std::time::Instant::now() < deadline, "introspection: {e}");
        std::thread::sleep(Duration::from_millis(5));
    }
}
