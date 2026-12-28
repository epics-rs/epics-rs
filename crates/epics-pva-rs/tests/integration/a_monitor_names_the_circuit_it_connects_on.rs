//! A monitor's `Connected` names the circuit it connected on: a reconnect on
//! the circuit it had, which another channel keeps open, keeps the name, one
//! on a new circuit to the same server takes another.

#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;

use epics_base_rs::runtime::sync::mpsc::UnboundedReceiver;
use epics_pva_rs::ScalarType;
use epics_pva_rs::client_native::CacheAction;
use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::client_native::ops_v2::MonitorConnEvent;
use epics_pva_rs::client_native::server_conn::CircuitId;
use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;
use named_port::HeldPort;

const PV: &str = "CIRCUIT:PV";
const HOLDER: &str = "CIRCUIT:HOLDER";

/// `PvaServer::start` on `config`'s numbers, `None` when another socket took
/// one at the bind.
fn start_on_named_ports(source: &Arc<SharedSource>, config: &PvaServerConfig) -> Option<PvaServer> {
    let server = match PvaServer::start(source.clone(), config.clone()) {
        Ok(server) => server,
        Err(epics_pva_rs::PvaError::Io(e)) if epics_base_rs::net::port_held(&e) => return None,
        Err(e) => panic!(
            "server on {}/{} must start: {e}",
            config.tcp_port, config.udp_port
        ),
    };
    (server.report().tcp_port == config.tcp_port).then_some(server)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_names_the_circuit_it_connects_on() {
    let desc = NTScalar::new(ScalarType::Double).build();
    let source = SharedSource::new();
    for name in [PV, HOLDER] {
        let pv = SharedPV::build_mailbox();
        pv.open(
            desc.clone(),
            epics_pva_rs::pvdata::encode::default_value_for(&desc),
        )
        .expect("open the PV");
        source.add(name, pv);
    }
    let source = Arc::new(source);

    let mut lost = Vec::new();
    for _ in 0..named_port::ATTEMPTS {
        let held = (HeldPort::tcp_for_wildcard(), HeldPort::udp());
        if circuits_across_a_restart(&source, &held).await.is_some() {
            return;
        }
        lost.push((held.0.port, held.1.port));
    }
    panic!("a server start lost its TCP/UDP numbers on every attempt: {lost:?}");
}

/// The circuit `events` next names in a `Connected`.
async fn connected(events: &mut UnboundedReceiver<MonitorConnEvent>, what: &str) -> CircuitId {
    loop {
        let event = tokio::time::timeout(FACT_BUDGET, events.recv())
            .await
            .unwrap_or_else(|_| panic!("no {what} within {FACT_BUDGET:?}"))
            .expect("the monitor dropped its callbacks");
        if let MonitorConnEvent::Connected { circuit, .. } = event {
            return circuit;
        }
    }
}

/// `None` only when a server start lost a number.
async fn circuits_across_a_restart(
    source: &Arc<SharedSource>,
    (tcp, udp): &(HeldPort, HeldPort),
) -> Option<()> {
    let config = PvaServerConfig {
        tcp_port: tcp.port,
        udp_port: udp.port,
        ..PvaServerConfig::isolated()
    };
    let server1 = start_on_named_ports(source, &config)?;
    let client = PvaClient::builder()
        .timeout(FACT_BUDGET)
        .server_addr(std::net::SocketAddr::from(([127, 0, 0, 1], tcp.port)))
        .build();

    let monitor = async |pv: &str| {
        let (tx, events) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let on_event = move |event| {
            let _ = tx.send(event);
        };
        let handle = client
            .pvmonitor_handle(pv, |_, _| {}, on_event)
            .await
            .unwrap_or_else(|e| panic!("the monitor of {pv} must start: {e}"));
        (handle, events)
    };
    let (_holder, mut held) = monitor(HOLDER).await;
    let (_monitor, mut events) = monitor(PV).await;

    let first = connected(&mut events, "first connect").await;
    let holds = connected(&mut held, "first connect of the holder").await;
    assert_eq!(holds, first, "both channels are on one circuit");
    client.cache_clear_action(PV, CacheAction::Disconnect).await;
    assert_eq!(
        connected(&mut events, "reconnect on the live circuit").await,
        first,
        "a reconnect on the circuit it had keeps its name"
    );

    server1.stop();
    tokio::time::timeout(FACT_BUDGET, server1.wait())
        .await
        .expect("server1.wait() timed out")
        .expect("server1.wait() returned Err");
    let server2 = start_on_named_ports(source, &config)?;
    assert_ne!(
        connected(&mut events, "reconnect after the server returned").await,
        first,
        "a new circuit to the same server takes another name"
    );

    server2.stop();
    let _ = tokio::time::timeout(FACT_BUDGET, server2.wait()).await;
    Some(())
}
