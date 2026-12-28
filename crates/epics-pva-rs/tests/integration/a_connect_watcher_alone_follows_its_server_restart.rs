//! A connect watcher on a channel no other operation uses reports its
//! server's loss and reconnects when the server returns.
//!
//! pvxs runs every channel of a lost circuit through `Channel::disconnect`
//! (`clientconn.cpp:176-212`), which fires each connector's `onDisconnect`
//! and puts the channel back into search (`client.cpp:151-215`). Here the
//! connect watcher is the channel's only user, so nothing else re-drives it.

#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;

use epics_pva_rs::ScalarType;
use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;
use named_port::HeldPort;

const PV: &str = "CONNW:PV";

#[derive(Debug, PartialEq)]
enum Edge {
    Connected,
    Disconnected,
}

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
async fn a_connect_watcher_alone_follows_its_server_restart() {
    let desc = NTScalar::new(ScalarType::Double).build();
    let pv = SharedPV::build_mailbox();
    pv.open(
        desc.clone(),
        epics_pva_rs::pvdata::encode::default_value_for(&desc),
    )
    .expect("open the PV");
    let source = SharedSource::new();
    source.add(PV, pv);
    let source = Arc::new(source);

    let mut lost = Vec::new();
    for _ in 0..named_port::ATTEMPTS {
        let held = (HeldPort::tcp_for_wildcard(), HeldPort::udp());
        if watch_across_a_restart(&source, &held).await.is_some() {
            return;
        }
        lost.push((held.0.port, held.1.port));
    }
    panic!("a server start lost its TCP/UDP numbers on every attempt: {lost:?}");
}

/// `None` only when a server start lost a number.
async fn watch_across_a_restart(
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

    let (tx, mut edges) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let down = tx.clone();
    let _watch = client
        .connect(PV)
        .on_connect(move || {
            let _ = tx.send(Edge::Connected);
        })
        .on_disconnect(move || {
            let _ = down.send(Edge::Disconnected);
        })
        .exec()
        .await
        .expect("connect must start");
    let mut next = async |what: &str| {
        tokio::time::timeout(FACT_BUDGET, edges.recv())
            .await
            .unwrap_or_else(|_| panic!("no {what} within {FACT_BUDGET:?}"))
            .expect("the watcher dropped its callbacks")
    };

    // A fresh channel is not yet active, so pvxs's synthetic first edge.
    assert_eq!(next("initial edge").await, Edge::Disconnected);
    assert_eq!(next("first connect").await, Edge::Connected);

    server1.stop();
    tokio::time::timeout(FACT_BUDGET, server1.wait())
        .await
        .expect("server1.wait() timed out")
        .expect("server1.wait() returned Err");
    assert_eq!(
        next("on_disconnect after the server stopped").await,
        Edge::Disconnected
    );

    let server2 = start_on_named_ports(source, &config)?;
    assert_eq!(
        next("reconnect after the server returned").await,
        Edge::Connected
    );

    server2.stop();
    let _ = tokio::time::timeout(FACT_BUDGET, server2.wait()).await;
    Some(())
}
