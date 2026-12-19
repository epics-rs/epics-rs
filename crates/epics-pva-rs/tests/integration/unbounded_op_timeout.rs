//! `pvget -w 1e19`: a timeout past the clock's range means "never time out".
//!
//! pvxget hands `-w` to `epicsEvent::wait(double)` (tools/get.cpp:133), and
//! libCom clamps an event wait to ten years (`convertDoubleToWakeTime`,
//! posix/osdTime.cpp:97-100), so the GET simply completes. The client must do
//! the same with an operation budget that overflows `Instant`.

#![cfg(tokio_backend)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::task::Reactor;
use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::nt::typed::TypedNT;
use epics_pva_rs::pvalink::PvaLinkResolver;
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_get_with_an_unbounded_timeout_returns_the_value() {
    let pv = SharedPV::new();
    pv.open(f64::descriptor(), f64::to_pv_field(&7.25)).unwrap();
    let source = SharedSource::new();
    source.add("test:unbounded", pv);
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated test server must start");

    let client = PvaClient::builder()
        .server_addr(server.tcp_addr())
        // not-a-wait: the past-the-clock operation budget under test.
        .timeout(Duration::from_secs(10_000_000_000_000_000_000))
        .build();

    let got = tokio::time::timeout(fact_budget::FACT_BUDGET, client.pvget("test:unbounded"))
        .await
        .expect("GET with an unbounded timeout did not complete")
        .expect("GET with an unbounded timeout must succeed");
    assert_eq!(f64::from_pv_field(&got).expect("f64 value"), 7.25);

    drop(server);
}

/// pvxs `testqsrvWaitForLinkConnected` (ioc/pvalink.cpp:131-146) waits on the
/// same clamped `epicsEvent::wait`, so a link wait whose timeout is past the
/// clock's range returns once the link connects.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_link_wait_with_an_unbounded_timeout_sees_the_link_connect() {
    // The link registry's client, built by the resolver, finds the server
    // by name server only.
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::pva_name_servers)
    else {
        return;
    };
    let pv = SharedPV::new();
    pv.open(f64::descriptor(), f64::to_pv_field(&7.25)).unwrap();
    let source = SharedSource::new();
    source.add("test:link", pv);
    let config = PvaServerConfig {
        tcp_port: port,
        ..PvaServerConfig::isolated()
    };
    let server = PvaServer::start(Arc::new(source), config).expect("test server must start");
    assert_eq!(
        server.tcp_addr().port(),
        port,
        "the server lost the held number"
    );
    let resolver = PvaLinkResolver::new(Reactor::current().expect("inside the runtime"));

    let connected = tokio::time::timeout(
        fact_budget::FACT_BUDGET,
        resolver.wait_for_link_connected("test:link", Duration::MAX),
    )
    .await
    .expect("the link wait did not see the link connect");
    assert!(connected, "the link wait reported a timeout");

    drop(server);
}
