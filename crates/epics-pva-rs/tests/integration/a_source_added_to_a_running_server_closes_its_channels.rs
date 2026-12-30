//! `SharedPV::close` disconnects the clients of a PV whatever came first, its
//! server's start or its registration, as pvxs `SharedPV::close` closes every
//! channel attached to the PV (`sharedpv.cpp:404-414`).

#![cfg(test)]
#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;

use epics_base_rs::runtime::sync::mpsc;
use epics_pva_rs::client_native::context::{ConnectHandle, PvaClient};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{CompositeSource, PvaServer, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

const PV: &str = "LATE:PV";

fn opened_pv() -> SharedPV {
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
    .unwrap();
    pv
}

fn source_of(pv: &SharedPV) -> Arc<SharedSource> {
    let source = SharedSource::new();
    source.add(PV, pv.clone());
    Arc::new(source)
}

/// A client's channel to [`PV`] on one server.
struct Watcher {
    connected: mpsc::UnboundedReceiver<bool>,
    _channel: ConnectHandle,
    _client: PvaClient,
}

impl Watcher {
    async fn connected(server: &PvaServer) -> Self {
        let (tx, connected) = mpsc::unbounded_channel();
        let (up, down) = (tx.clone(), tx);
        let client = server.client_config();
        let channel = client
            .connect(PV)
            .on_connect(move || {
                let _ = up.send(true);
            })
            .on_disconnect(move || {
                let _ = down.send(false);
            })
            .exec()
            .await
            .expect("connect");
        let mut watcher = Self {
            connected,
            _channel: channel,
            _client: client,
        };
        watcher.sees(true).await;
        watcher
    }

    async fn sees(&mut self, connected: bool) {
        tokio::time::timeout(FACT_BUDGET, async {
            while self.connected.recv().await.expect("the channel is held") != connected {}
        })
        .await
        .unwrap_or_else(|_| panic!("the channel never reported connected={connected}"));
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_source_added_to_a_running_server_closes_its_channels() {
    let registry = CompositeSource::new();
    let server = PvaServer::isolated(registry.clone()).expect("server start");
    let pv = opened_pv();
    registry.add_source("late", source_of(&pv), 0).unwrap();
    let mut watcher = Watcher::connected(&server).await;
    pv.close();
    watcher.sees(false).await;
}

/// The composite the source goes to is itself added after the start.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_source_added_below_a_late_composite_closes_its_channels() {
    let registry = CompositeSource::new();
    let server = PvaServer::isolated(registry.clone()).expect("server start");
    let nested = CompositeSource::new();
    registry.add_source("nested", nested.clone(), 0).unwrap();
    let pv = opened_pv();
    nested.add_source("late", source_of(&pv), 0).unwrap();
    let mut watcher = Watcher::connected(&server).await;
    pv.close();
    watcher.sees(false).await;
}

/// One registry behind two servers: a source added to it, and a PV added to a
/// source of it, are served by both.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pv_added_behind_two_servers_disconnects_the_clients_of_both() {
    for new_source in [true, false] {
        let registry = CompositeSource::new();
        let source = Arc::new(SharedSource::new());
        if !new_source {
            registry.add_source("shared", source.clone(), 0).unwrap();
        }
        let servers = [(); 2].map(|()| PvaServer::isolated(registry.clone()).expect("start"));
        let pv = opened_pv();
        source.add(PV, pv.clone());
        if new_source {
            registry.add_source("shared", source.clone(), 0).unwrap();
        }
        let mut watchers = Vec::new();
        for server in &servers {
            watchers.push(Watcher::connected(server).await);
        }
        pv.close();
        for mut watcher in watchers {
            watcher.sees(false).await;
        }
    }
}
