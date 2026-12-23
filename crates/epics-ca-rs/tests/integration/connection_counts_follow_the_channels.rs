//! What a client reports about its connections agrees with its channels.

#![cfg(all(feature = "client-core", tokio_backend))]

use std::net::{Ipv4Addr, UdpSocket};
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::client::{CaChannel, CaClient, ConnectionEvent};
use epics_ca_rs::server::CaServer;
use fact_budget::FACT_BUDGET;
use tokio::sync::broadcast;

/// A client and the database its server serves "FIRST" and "SECOND" from, in
/// a process of its own; `None` in the parent.
async fn client_and_server() -> Option<(CaClient, Arc<PvDatabase>, UdpSocket)> {
    let [port, repeater] = named_port::rerun_holding_ports(
        [named_port::HeldPort::udp, named_port::HeldPort::udp],
        |[port, repeater]| {
            vec![
                ("EPICS_CA_AUTO_ADDR_LIST", "NO".to_string()),
                ("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}")),
                ("EPICS_CA_REPEATER_PORT", repeater.to_string()),
            ]
        },
    )?;
    // Taken, so the client starts no repeater process.
    let repeater = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, repeater)).expect("bind repeater");
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .pv("FIRST", EpicsValue::Double(1.0))
        .pv("SECOND", EpicsValue::Double(2.0))
        .build()
        .await
        .expect("CA server");
    let db = server.database().clone();
    tokio::spawn(async move { server.run().await });
    let client = CaClient::new().await.expect("CA client");
    Some((client, db, repeater))
}

/// Wait for `wanted`, and until the client has done all that goes with it.
async fn until(
    client: &CaClient,
    events: &mut broadcast::Receiver<ConnectionEvent>,
    wanted: ConnectionEvent,
) {
    let seen = async { while events.recv().await.expect("the channel lives") != wanted {} };
    tokio::time::timeout(FACT_BUDGET, seen)
        .await
        .expect("the connection event");
    client.ioc_connection_count().await;
}

async fn connect(
    client: &CaClient,
    name: &str,
) -> (CaChannel, broadcast::Receiver<ConnectionEvent>) {
    let (channel, mut events) = client.create_channel_with_events(name, 0);
    until(client, &mut events, ConnectionEvent::Connected).await;
    (channel, events)
}

/// Every way out of the connected set takes a channel off the gauge: the
/// client drops it, or its server retires it.
#[cfg(feature = "observability")]
#[epics_macros_rs::epics_test]
async fn the_connected_gauge_counts_the_channels_connected_now() {
    let Some((client, db, _repeater)) = client_and_server().await else {
        return;
    };
    let metrics = metrics_exporter_prometheus::PrometheusBuilder::new()
        .install_recorder()
        .expect("the process has no recorder yet");
    let connected = || -> f64 {
        let page = metrics.render();
        page.lines()
            .find_map(|line| line.strip_prefix("ca_client_channels_connected "))
            .expect("the gauge is exported")
            .parse()
            .expect("a number")
    };

    let (first, _events) = connect(&client, "FIRST").await;
    let (_second, mut events) = connect(&client, "SECOND").await;
    assert_eq!(connected(), 2.0);

    drop(first);
    client.ioc_connection_count().await;
    assert_eq!(connected(), 1.0);

    db.remove_simple_pv("SECOND").await.expect("PV served");
    until(&client, &mut events, ConnectionEvent::Disconnected).await;
    assert_eq!(connected(), 0.0);
}

/// A channel's first connect is no reconnection, subscribed before it or not;
/// its return is one, subscribed or not.
#[epics_macros_rs::epics_test]
async fn a_reconnection_is_a_connect_after_the_first() {
    let Some((client, db, _repeater)) = client_and_server().await else {
        return;
    };
    let (watched, mut watched_events) = client.create_channel_with_events("LATER", 0);
    let _monitor = watched.subscribe().await.expect("subscription");
    db.add_pv("LATER", EpicsValue::Double(3.0)).await.unwrap();
    until(&client, &mut watched_events, ConnectionEvent::Connected).await;
    let (_plain, mut events) = connect(&client, "SECOND").await;
    let first_connects = client.diagnostics();
    assert_eq!(first_connects.connections, 2);
    assert_eq!(first_connects.reconnections, 0);
    assert_eq!(first_connects.subscriptions_restored, 0);

    db.remove_simple_pv("SECOND").await.expect("PV served");
    until(&client, &mut events, ConnectionEvent::Disconnected).await;
    db.add_pv("SECOND", EpicsValue::Double(4.0)).await.unwrap();
    until(&client, &mut events, ConnectionEvent::Connected).await;
    assert_eq!(client.diagnostics().reconnections, 1);
}
