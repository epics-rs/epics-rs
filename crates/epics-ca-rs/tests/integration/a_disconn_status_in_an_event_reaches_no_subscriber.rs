//! A monitor event whose status is ECA_DISCONN says nothing about the
//! channel, which stays connected: libca hands it to the subscription's
//! exception (`cac.cpp:971-975`) and changes no connection state for it, and
//! `oldSubscription::exception` keeps that one status from the user
//! (`oldSubscription.cpp:80`).

#![cfg(feature = "client-core")]

use std::io::{Read, Write};
use std::net::{Ipv4Addr, TcpListener, TcpStream, UdpSocket};
use std::thread;

use epics_base_rs::types::{DBR_TIME_DOUBLE, EpicsValue};
use epics_ca_rs::DbFieldType;
use epics_ca_rs::client::{CaClient, ConnectionEvent};
use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_CREATE_CHAN, CA_PROTO_ECHO, CA_PROTO_EVENT_ADD,
    CA_PROTO_SEARCH, CA_PROTO_VERSION, CaHeader, ECA_DISCONN, ECA_NORMAL,
};
use fact_budget::FACT_BUDGET;

/// A name server and IOC in one: a DOUBLE channel, whose subscription gets a
/// value, an event with status ECA_DISCONN and a second value.
fn serve(mut circuit: TcpStream, port: u16) {
    let mut head = [0u8; CaHeader::SIZE];
    while circuit.read_exact(&mut head).is_ok() {
        let req = CaHeader::from_bytes(&head).expect("a request header");
        let mut body = vec![0u8; req.postsize.into()];
        circuit.read_exact(&mut body).expect("the request's body");
        let mut reply = CaHeader::new(req.cmmd);
        let mut frames = Vec::new();
        match req.cmmd {
            CA_PROTO_VERSION => reply.count = 13,
            CA_PROTO_ECHO => {}
            CA_PROTO_SEARCH => {
                reply.data_type = port;
                reply.cid = u32::MAX;
                reply.available = req.available;
            }
            CA_PROTO_CREATE_CHAN => {
                let mut rights = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
                rights.cid = req.cid;
                rights.available = 3;
                frames.extend_from_slice(&rights.to_bytes());
                reply.data_type = DbFieldType::Double as u16;
                reply.count = 1;
                reply.cid = req.cid;
                reply.available = 7;
            }
            CA_PROTO_EVENT_ADD => {
                assert_eq!(req.data_type, DBR_TIME_DOUBLE);
                for (status, value) in [(ECA_NORMAL, 1.0), (ECA_DISCONN, 0.0), (ECA_NORMAL, 2.0)] {
                    let mut event = req;
                    event.cid = status;
                    event.count = 1;
                    event.postsize = 24;
                    frames.extend_from_slice(&event.to_bytes());
                    frames.extend_from_slice(&[0; 16]);
                    frames.extend_from_slice(&f64::to_be_bytes(value));
                }
                if circuit.write_all(&frames).is_err() {
                    return;
                }
                continue;
            }
            _ => continue,
        }
        frames.extend_from_slice(&reply.to_bytes());
        if circuit.write_all(&frames).is_err() {
            return;
        }
    }
}

/// Serves the PV to the one client of a process of its own.
async fn client_of_the_mock() -> Option<CaClient> {
    let [port, repeater] = named_port::rerun_holding_ports(
        [named_port::HeldPort::tcp, named_port::HeldPort::udp],
        |[port, repeater]| {
            vec![
                ("EPICS_CA_AUTO_ADDR_LIST", "NO".to_string()),
                ("EPICS_CA_ADDR_LIST", String::new()),
                ("EPICS_CA_NAME_SERVERS", format!("127.0.0.1:{port}")),
                ("EPICS_CA_REPEATER_PORT", repeater.to_string()),
            ]
        },
    )?;
    // Taken for the process's life, so the client starts no repeater.
    let repeater = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, repeater)).expect("bind repeater");
    std::mem::forget(repeater);
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port)).expect("bind the server");
    thread::spawn(move || {
        for circuit in listener.incoming() {
            let circuit = circuit.expect("a circuit");
            thread::spawn(move || serve(circuit, port));
        }
    });
    Some(CaClient::new().await.expect("CA client"))
}

#[epics_macros_rs::epics_test]
async fn a_disconn_status_in_an_event_reaches_no_subscriber() {
    let Some(client) = client_of_the_mock().await else {
        return;
    };
    let (ch, mut connection) = client.create_channel_with_events("STATUS:PV", 0);
    ch.wait_connected(FACT_BUDGET).await.expect("connected");
    let mut monitor = ch.subscribe().await.expect("a subscription");
    let mut next = async || {
        epics_libcom_rs::runtime::task::timeout(FACT_BUDGET, monitor.recv())
            .await
            .expect("an event inside the budget")
            .expect("the subscription is live")
            .map(|update| update.value)
    };

    assert_eq!(next().await.ok(), Some(EpicsValue::Double(1.0)));
    assert_eq!(next().await.ok(), Some(EpicsValue::Double(2.0)));
    let mut events = Vec::new();
    while let Ok(event) = connection.try_recv() {
        events.push(event);
    }
    assert!(
        !events.contains(&ConnectionEvent::Disconnected),
        "{events:?}"
    );
}

#[epics_macros_rs::epics_test]
async fn camonitor_watches_on_past_a_disconn_status() {
    let Some(client) = client_of_the_mock().await else {
        return;
    };
    let mut values = Vec::new();
    let (seen_both, both) = epics_base_rs::runtime::sync::oneshot::channel();
    let mut seen_both = Some(seen_both);
    let monitor = client.camonitor("STATUS:PV", |value| {
        values.push(value);
        if values.len() == 2 {
            let _ = seen_both.take().expect("two values").send(values.clone());
        }
    });
    tokio::select! {
        ended = monitor => panic!("camonitor returned {ended:?}"),
        both = epics_libcom_rs::runtime::task::timeout(FACT_BUDGET, both) => assert_eq!(
            both.expect("both values inside the budget").expect("sent"),
            [EpicsValue::Double(1.0), EpicsValue::Double(2.0)]
        ),
    }
}
