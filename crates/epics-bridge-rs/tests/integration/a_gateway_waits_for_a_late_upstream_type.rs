//! An upstream that takes longer than the gateway's `connect_timeout` to give
//! a channel's type has not refused it. The gateway's own refusal would end
//! the client's operation for good: a pvxs monitor never comes back from one.
#![cfg(all(feature = "pva-gateway", tokio_backend))]

use std::net::SocketAddr;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::task::Period;
use epics_base_rs::types::RecordName;
use epics_bridge_rs::pva_gateway::{PvaGateway, PvaGatewayConfig};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::context::CacheAction;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::error::PvaError;
use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue};
use epics_pva_rs::server_native::source::{ChannelContext, OpError};
use epics_pva_rs::server_native::{
    ChannelSource, MonitorStream, PvaServer, PvaServerConfig, SharedPV, SharedSource,
};
use fact_budget::FACT_BUDGET;
use tokio::sync::watch;
use tokio::task::JoinHandle;

use super::pva_gateway::CuttableProxy;

const PV: &str = "GW:LATE:TYPE";
const CONNECT_TIMEOUT: Duration = Duration::from_millis(300);

fn open(pv: &SharedPV) {
    pv.open(
        FieldDesc::Scalar(ScalarType::Double),
        PvField::Scalar(ScalarValue::Double(4.0)),
    )
    .unwrap();
}

fn client(addr: SocketAddr) -> PvaClient {
    PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build()
}

fn gateway_to(upstream: PvaClient) -> (PvaGateway, SocketAddr) {
    let cfg = PvaGatewayConfig {
        upstream_client: Some(Arc::new(upstream)),
        server_config: PvaServerConfig::isolated(),
        connect_timeout: CONNECT_TIMEOUT,
        cleanup_interval: Period::new(Duration::from_millis(200)).unwrap(),
        max_cache_entries: 8192,
        ..PvaGatewayConfig::default()
    };
    let reactor = epics_base_rs::runtime::task::Reactor::current().unwrap();
    let gateway = PvaGateway::start(&reactor, cfg).unwrap();
    let addr = SocketAddr::from(([127, 0, 0, 1], gateway.report().tcp_port));
    (gateway, addr)
}

/// A gateway to `source` and a client of it.
fn gateway<S: ChannelSource + 'static>(source: Arc<S>) -> (PvaServer, PvaGateway, PvaClient) {
    let upstream = PvaServer::start(source, PvaServerConfig::isolated()).unwrap();
    let (gateway, addr) = gateway_to(client(upstream.tcp_addr()));
    (upstream, gateway, client(addr))
}

/// A GET, a monitor's first value and a GET_FIELD of `PV`.
fn operations(client: &PvaClient) -> Vec<(&'static str, JoinHandle<Result<(), PvaError>>)> {
    let (get, monitor, info) = (client.clone(), client.clone(), client.clone());
    vec![
        (
            "GET",
            tokio::spawn(async move { get.pvget(PV).await.map(|_| ()) }),
        ),
        (
            "MONITOR",
            tokio::spawn(async move {
                let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
                let run =
                    monitor.pvmonitor_events(PV, None, MonitorEventMask::default(), move |event| {
                        if let MonitorEvent::Data { .. } = event {
                            let _ = tx.send(());
                        }
                    });
                tokio::select! {
                    ended = run => ended.map(|_| panic!("the monitor ended without a value")),
                    Some(()) = rx.recv() => Ok(()),
                }
            }),
        ),
        (
            "GET_FIELD",
            tokio::spawn(async move { info.pvinfo(PV).await.map(|_| ()) }),
        ),
    ]
}

async fn none_ends(operations: &mut [(&'static str, JoinHandle<Result<(), PvaError>>)]) {
    // absence-window: a refusal comes one connect_timeout after the request.
    tokio::time::sleep(4 * CONNECT_TIMEOUT).await;
    for (name, op) in operations {
        if op.is_finished() {
            panic!("{name} ended without a type: {:?}", op.await);
        }
    }
}

async fn all_succeed(operations: Vec<(&'static str, JoinHandle<Result<(), PvaError>>)>) {
    for (name, op) in operations {
        op.await
            .unwrap()
            .unwrap_or_else(|e| panic!("{name} failed: {e}"));
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_operation_waits_for_a_type_the_upstream_gives_late() {
    let pv = SharedPV::new();
    let source = Arc::new(SharedSource::new());
    source.add(PV, pv.clone());
    let (_upstream, _gateway, client) = gateway(source);
    let mut waiting = operations(&client);
    none_ends(&mut waiting).await;
    open(&pv);
    all_succeed(waiting).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_operation_waiting_for_a_type_outlives_the_upstream_channel() {
    let source = Arc::new(SharedSource::new());
    source.add(PV, SharedPV::new());
    let (_upstream, _gateway, client) = gateway(source.clone());
    let mut waiting = operations(&client);
    none_ends(&mut waiting).await;
    source.remove(PV);
    let pv = SharedPV::new();
    open(&pv);
    source.add(PV, pv);
    all_succeed(waiting).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_operation_waiting_for_a_type_outlives_the_upstream_circuit() {
    let pv = SharedPV::new();
    let source = Arc::new(SharedSource::new());
    source.add(PV, pv.clone());
    let upstream = PvaServer::start(source, PvaServerConfig::isolated()).unwrap();
    let proxy = CuttableProxy::start(upstream.tcp_addr()).await;
    let (_gateway, addr) = gateway_to(client(proxy.addr));
    let mut waiting = operations(&client(addr));
    none_ends(&mut waiting).await;
    proxy.cut();
    open(&pv);
    all_succeed(waiting).await;
}

/// An upstream that has every PV and never gives a type; it counts the reads
/// that wait for one.
struct NeverTyped(watch::Sender<usize>);

struct Waiting<'a>(&'a watch::Sender<usize>);

impl Drop for Waiting<'_> {
    fn drop(&mut self) {
        self.0.send_modify(|n| *n -= 1);
    }
}

impl ChannelSource for NeverTyped {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        None
    }
    async fn await_introspection(&self, _: &[u8], _: ChannelContext) -> Option<FieldDesc> {
        self.0.send_modify(|n| *n += 1);
        let _waiting = Waiting(&self.0);
        std::future::pending().await
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        None
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::denied("read-only"))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
}

async fn reads_reach(reads: &mut watch::Receiver<usize>, want: usize) {
    if tokio::time::timeout(FACT_BUDGET, reads.wait_for(|n| *n == want))
        .await
        .is_err()
    {
        panic!("{} reads wait upstream, not {want}", *reads.borrow());
    }
}

fn open_channels(server: &PvaServer) -> u64 {
    server.report().peers.iter().map(|(_, p)| p.channels).sum()
}

/// `pool` drops the channels nobody holds, as it does by itself every 10 s.
async fn channels_reach(server: &PvaServer, pool: &PvaClient, want: u64) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while open_channels(server) != want {
        assert!(
            std::time::Instant::now() < deadline,
            "{} channels are open upstream, not {want}",
            open_channels(server)
        );
        pool.cache_clear("").await;
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
}

/// `channels` channels of one client, each with a GET waiting for its type.
fn waiting_gets(client: &PvaClient, who: usize, channels: usize) -> Vec<JoinHandle<()>> {
    (0..channels)
        .map(|i| {
            let client = client.clone();
            tokio::spawn(async move {
                let ended = client.pvget(&format!("GW:NEVER:{who}:{i}")).await;
                panic!("GET {who}:{i} ended without a type: {ended:?}");
            })
        })
        .collect()
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn no_read_or_upstream_channel_outlives_the_clients_that_wait() {
    const CLIENTS: usize = 20;
    const CHANNELS: usize = 250;
    let (count, mut reads) = watch::channel(0);
    let upstream =
        PvaServer::start(Arc::new(NeverTyped(count)), PvaServerConfig::isolated()).unwrap();
    let pool = client(upstream.tcp_addr());
    let (gateway, addr) = gateway_to(pool.clone());
    let clients: Vec<_> = (0..CLIENTS)
        .map(|who| {
            let client = client(addr);
            let gets = waiting_gets(&client, who, CHANNELS);
            (client, gets)
        })
        .collect();
    reads_reach(&mut reads, CLIENTS * CHANNELS).await;
    assert_eq!(open_channels(&upstream), (CLIENTS * CHANNELS) as u64);

    // Every other client stays, with one GET left waiting.
    let mut stay = Vec::new();
    for (who, (client, mut gets)) in clients.into_iter().enumerate() {
        let kept = (who % 2 == 0).then(|| gets.remove(0));
        for get in &gets {
            get.abort();
        }
        for get in gets {
            assert!(get.await.unwrap_err().is_cancelled());
        }
        match kept {
            Some(get) => {
                client.cache_clear_action("", CacheAction::Drop).await;
                stay.push((client, get));
            }
            None => client.close(),
        }
    }
    reads_reach(&mut reads, stay.len()).await;
    channels_reach(&upstream, &pool, stay.len() as u64).await;
    assert_eq!(gateway.report().peer_count, stay.len());
    assert!(stay.iter().all(|(_, get)| !get.is_finished()));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn no_read_outlives_the_gateway() {
    const CHANNELS: usize = 100;
    let (count, mut reads) = watch::channel(0);
    let (_upstream, gateway, client) = gateway(Arc::new(NeverTyped(count)));
    let gets = waiting_gets(&client, 0, CHANNELS);
    reads_reach(&mut reads, CHANNELS).await;
    gateway.stop();
    reads_reach(&mut reads, 0).await;
    for get in gets {
        get.abort();
    }
}

struct NoType;

impl ChannelSource for NoType {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![PV.into()]
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        name == PV.as_bytes()
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        None
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        None
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::denied("read-only"))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_operation_ends_when_the_upstream_refuses_the_type() {
    let (_upstream, _gateway, client) = gateway(Arc::new(NoType));
    for (name, op) in operations(&client) {
        let ended = op.await.unwrap();
        assert!(
            matches!(ended, Err(PvaError::RemoteError(_))),
            "{name}: {ended:?}"
        );
    }
}
