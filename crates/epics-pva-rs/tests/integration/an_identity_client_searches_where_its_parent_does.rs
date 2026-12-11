//! A client derived under another identity (`with_asserted_identity`, the
//! gateway's per-peer upstream client) searches where its parent does: a PV
//! the parent reaches only through its own address list, the derived client
//! reaches too.

// RTEMS-EXEC-MODEL-ALLOW(1): checked - this runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::net::{Ipv4Addr, SocketAddrV4};
use std::sync::Arc;

use epics_base_rs::runtime::task::Reactor;
use epics_pva_rs::client_native::context::{AssertedIdentity, PvaClient};
use epics_pva_rs::config::Endpoint;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::blocking::{BlockingPvaServer, bind_udp_search};
use epics_pva_rs::server_native::{PvaServerConfig, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

const PV: &str = "IDENTITY:PV";

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn an_identity_client_finds_a_pv_only_its_parents_addr_list_reaches() {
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
    let config = PvaServerConfig::isolated();
    let search = bind_udp_search(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0), &config)
        .expect("bind the search socket");
    let search_port = search.local_addr().expect("search addr").port();
    let server = Arc::new(
        BlockingPvaServer::bind((Ipv4Addr::LOCALHOST, 0), Arc::new(source), config)
            .expect("bind the server"),
    );
    let reactor = Reactor::current().expect("inside the test runtime");
    let serving = server.clone();
    let searching = reactor.clone();
    std::thread::spawn(move || serving.serve(&reactor, || true));
    let answering = server.clone();
    std::thread::spawn(move || answering.serve_udp_search(search, &searching));

    // The server's own search port is the only route to it.
    let beacon_port = std::net::UdpSocket::bind("127.0.0.1:0")
        .and_then(|s| s.local_addr())
        .expect("a free UDP port")
        .port();
    let parent = PvaClient::builder()
        .addr_list(vec![
            Endpoint::parse("127.0.0.1", search_port).expect("endpoint"),
        ])
        .auto_addr_list(false)
        .broadcast_port(beacon_port)
        .timeout(FACT_BUDGET)
        .build();
    parent.pvget(PV).await.expect("the parent finds the PV");

    let derived = parent.with_asserted_identity(
        "alice",
        "peer-host",
        AssertedIdentity {
            downstream_method: "x509".into(),
            downstream_authority: "Test CA".into(),
        },
    );
    derived
        .pvget(PV)
        .await
        .expect("the identity client searched somewhere its parent does not");
    server.shutdown();
}
