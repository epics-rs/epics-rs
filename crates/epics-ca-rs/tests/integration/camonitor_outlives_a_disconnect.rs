//! `CaClient::camonitor` keeps watching a PV whose server goes away: the
//! callback gets the updates of the server's return, as C `camonitor`'s does.

#![cfg(all(feature = "client-core", tokio_backend))]

use std::net::{Ipv4Addr, UdpSocket};

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::client::{CaClient, ConnectionEvent};
use epics_ca_rs::server::CaServer;
use fact_budget::FACT_BUDGET;
use tokio::sync::broadcast;

async fn until(events: &mut broadcast::Receiver<ConnectionEvent>, wanted: ConnectionEvent) {
    while events.recv().await.expect("the channel lives") != wanted {}
}

#[epics_macros_rs::epics_test]
async fn camonitor_outlives_a_disconnect() {
    let Some([port, repeater]) = named_port::rerun_holding_ports(
        [named_port::HeldPort::udp, named_port::HeldPort::udp],
        |[port, repeater]| {
            vec![
                ("EPICS_CA_AUTO_ADDR_LIST", "NO".to_string()),
                ("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}")),
                ("EPICS_CA_REPEATER_PORT", repeater.to_string()),
            ]
        },
    ) else {
        return;
    };
    // Taken, so the client starts no repeater process.
    let _repeater = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, repeater)).expect("bind repeater");

    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .pv("WATCHED", EpicsValue::Double(1.0))
        .build()
        .await
        .expect("CA server");
    let db = server.database().clone();
    tokio::spawn(async move { server.run().await });

    let client = CaClient::new().await.expect("CA client");
    let witness = client.create_channel("WATCHED");
    let mut events = witness.connection_events();
    let (updates, mut seen) = mpsc::unbounded_channel();
    let monitor = client.camonitor("WATCHED", |value| {
        let _ = updates.send(value);
    });

    let outage = async {
        assert_eq!(seen.recv().await, Some(EpicsValue::Double(1.0)));
        db.remove_simple_pv("WATCHED").await.expect("PV served");
        until(&mut events, ConnectionEvent::Disconnected).await;
        db.add_pv("WATCHED", EpicsValue::Double(7.0)).await.unwrap();
        assert_eq!(seen.recv().await, Some(EpicsValue::Double(7.0)));
    };
    tokio::select! {
        ended = monitor => panic!("camonitor returned {ended:?}"),
        done = tokio::time::timeout(FACT_BUDGET, outage) => done.expect("the return's update"),
    }
}
