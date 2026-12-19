//! End-to-end mDNS smoke test.
//!
//! Spawns a Rust IOC with mDNS announce + a Rust client with mDNS
//! discovery, and verifies the client picks up the IOC's address
//! without any explicit `EPICS_CA_ADDR_LIST`.
//!
//! Built only with the `discovery` feature.

//!
//! `tokio_backend` as well as `discovery`: the case drives an
//! `epics_ca_rs::server::CaServer`, which is the async front-end, and a
//! `discovery::DiscoveryConfig`, whose backends await on `mdns-sd`'s sockets.
//! Under the `discovery` gate alone, an `EPICS_RS_BUILD_EXEC_BACKEND=thread
//! --features discovery` build did not compile this file — `CaServer` was
//! configured out from under it.

#![cfg(all(feature = "discovery", tokio_backend))]
#![cfg(feature = "client-core")]

use std::sync::Arc;
use std::time::Duration;

use epics_ca_rs::client::{CaClient, CaClientConfig};
use epics_ca_rs::discovery::DiscoveryConfig;
use epics_ca_rs::server::CaServer;

/// Opt-in: it needs the `discovery` feature, an up non-loopback IPv4
/// interface that carries multicast, and UDP 5353 open to `mdns-sd`'s
/// sockets on this host. It fails by timing out (60 s) where that is missing,
/// so it is not in the default loop; `--profile interop --run-ignored all
/// --features discovery` runs it.
#[ignore = "needs --features discovery and a multicast-capable non-loopback IPv4 interface; run with --profile interop --run-ignored all"]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn mdns_server_announce_to_client_discover() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |[port]| {
        // The announcer names this host's interface addresses, so the
        // server must answer there, not on LOOPBACK's 127.0.0.1 alone.
        vec![
            ("EPICS_CA_ADDR_LIST", String::new()),
            ("EPICS_CA_SERVER_PORT", port.to_string()),
            ("EPICS_CAS_INTF_ADDR_LIST", "0.0.0.0".to_string()),
        ]
    }) else {
        return;
    };
    // Without one, the announcer registers no address and the browser
    // never resolves: a 60 s ChannelNotFound, as in ns-run's lo-only netns.
    assert!(
        epics_base_rs::net::iface_v4::enumerate()
            .unwrap_or_default()
            .iter()
            .any(|i| i.is_eligible()),
        "precondition: no up non-loopback IPv4 interface to announce on"
    );
    // Build an IOC with a unique mDNS instance name to avoid colliding
    // with any other epics-ca-rs servers running on the developer's
    // machine.
    let instance = format!(
        "ca-rs-mdns-test-{}",
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_micros()
    );
    let server = CaServer::builder()
        .pv("MDNS:VAL", epics_base_rs::types::EpicsValue::Long(7777))
        .port(port)
        .tcp_port(0)
        .announce_mdns(&instance)
        .announce_txt("version", "test")
        .build()
        .await
        .expect("build");

    let server_arc = Arc::new(server);
    let server_clone = server_arc.clone();
    let server_task = tokio::spawn(async move {
        let _ = server_clone.run().await;
    });

    // Wait for mDNS announce to propagate.
    tokio::time::sleep(Duration::from_millis(1500)).await;

    // Client: ONLY use mDNS discovery, with an empty EPICS_CA_ADDR_LIST.
    let client = CaClient::new_with_config(CaClientConfig {
        discovery: Some(DiscoveryConfig::Mdns),
        ..Default::default()
    })
    .await
    .expect("client");

    let ch = client.create_channel("MDNS:VAL");
    ch.wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("connect via mDNS-discovered IOC");

    let (_, value) = ch
        .get_with_timeout(fact_budget::FACT_BUDGET)
        .await
        .expect("read");
    assert_eq!(value.to_f64().unwrap_or(0.0) as i64, 7777);

    server_task.abort();
}
