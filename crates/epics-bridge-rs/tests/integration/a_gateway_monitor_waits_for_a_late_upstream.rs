//! An upstream that takes longer than the gateway's `connect_timeout` to
//! answer a monitor has not refused it: the gateway's client waits as long as
//! it wants to, and only a refusal ends its monitor: the upstream's own, or
//! that of a policy reloaded meanwhile.
#![cfg(all(feature = "pva-gateway", tokio_backend))]

use std::net::SocketAddr;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::{Period, Reactor};
use epics_base_rs::server::access_security::{AccessChecked, parse_acf};
use epics_base_rs::types::RecordName;
use epics_bridge_rs::pva_gateway::{PvaGateway, PvaGatewayConfig};
use epics_bridge_rs::pvlist::{PvListSyntax, parse_pvlist};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::context::CacheAction;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::error::PvaError;
use epics_pva_rs::pv_request::PvRequestExpr;
use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue};
use epics_pva_rs::server_native::source::{
    MonitorOpen, MonitorUpdate, RightsChanges, SourceRead, SubscriptionSeed,
};
use epics_pva_rs::server_native::{
    ChannelContext, ChannelSource, MonitorOptions, MonitorStream, OpError, PvaServer,
    PvaServerConfig,
};
use fact_budget::FACT_BUDGET;
use tokio::sync::{Semaphore, watch};
use tokio::task::JoinHandle;

use super::pva_gateway::CuttableProxy;

const CONNECT_TIMEOUT: Duration = Duration::from_millis(300);
const REFUSAL: &str = "no monitor of this PV";

/// An upstream that has every PV and answers a monitor once `answers` has a
/// permit for it; one of a `REFUSED:` PV is refused at once.
struct Late {
    waiting: watch::Sender<usize>,
    answers: Semaphore,
}

struct Waiting<'a>(&'a watch::Sender<usize>);

impl Drop for Waiting<'_> {
    fn drop(&mut self) {
        self.0.send_modify(|n| *n -= 1);
    }
}

fn value() -> PvField {
    PvField::Scalar(ScalarValue::Double(4.0))
}

impl ChannelSource for Late {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(FieldDesc::Scalar(ScalarType::Double))
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(value())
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
    async fn subscribe_seeded(
        &self,
        checked: AccessChecked,
        _: ChannelContext,
        _: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        if checked.pv_name().to_string().starts_with("REFUSED:") {
            return Err(OpError::failed(REFUSAL));
        }
        self.waiting.send_modify(|n| *n += 1);
        let _waiting = Waiting(&self.waiting);
        self.answers.acquire().await.unwrap().forget();
        // Never ended by a drop of its sender: the monitor stays open.
        let (open, updates) = mpsc::channel(1);
        std::mem::forget(open);
        Ok(Some(SubscriptionSeed {
            initial: Some(SourceRead::from(value())),
            updates: updates.into(),
            on_start: None,
            rights: RightsChanges::Polled,
            judge: None,
        }))
    }
}

struct Bench {
    source: Arc<Late>,
    waiting: watch::Receiver<usize>,
    upstream: PvaServer,
}

fn upstream() -> Bench {
    let (count, waiting) = watch::channel(0);
    let source = Arc::new(Late {
        waiting: count,
        answers: Semaphore::new(0),
    });
    let upstream = PvaServer::start(source.clone(), PvaServerConfig::isolated()).unwrap();
    Bench {
        source,
        waiting,
        upstream,
    }
}

impl Bench {
    async fn waiting_reach(&mut self, want: std::ops::RangeInclusive<usize>) {
        if tokio::time::timeout(FACT_BUDGET, self.waiting.wait_for(|n| want.contains(n)))
            .await
            .is_err()
        {
            let waiting = *self.waiting.borrow();
            panic!("{waiting} monitors wait upstream, not {want:?}");
        }
    }
}

fn client(addr: SocketAddr) -> PvaClient {
    PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build()
}

fn gateway_to(
    upstream: &PvaClient,
    connect_timeout: Duration,
    cleanup_interval: Duration,
    max_cache_entries: usize,
) -> (PvaGateway, PvaClient) {
    let cfg = PvaGatewayConfig {
        upstream_client: Some(Arc::new(upstream.clone())),
        server_config: PvaServerConfig::isolated(),
        connect_timeout,
        cleanup_interval: Period::new(cleanup_interval).unwrap(),
        max_cache_entries,
        ..PvaGatewayConfig::default()
    };
    let gateway = PvaGateway::start(&Reactor::current().unwrap(), cfg).unwrap();
    let addr = SocketAddr::from(([127, 0, 0, 1], gateway.report().tcp_port));
    (gateway, client(addr))
}

/// A monitor of `pv` until its first value.
fn monitor(client: &PvaClient, pv: String) -> JoinHandle<Result<(), PvaError>> {
    monitor_as(client, pv, None)
}

fn monitor_as(
    client: &PvaClient,
    pv: String,
    request: Option<PvRequestExpr>,
) -> JoinHandle<Result<(), PvaError>> {
    let client = client.clone();
    tokio::spawn(async move {
        let (tx, mut rx) = mpsc::unbounded_channel();
        let mask = MonitorEventMask::default();
        let run = client.pvmonitor_events(&pv, request.as_ref(), mask, move |event| {
            if let MonitorEvent::Data { .. } = event {
                let _ = tx.send(());
            }
        });
        tokio::select! {
            ended = run => ended.and(Err(PvaError::Finished)),
            Some(()) = rx.recv() => Ok(()),
        }
    })
}

async fn still_waits(monitor: &mut JoinHandle<Result<(), PvaError>>) {
    // absence-window: a refusal comes one connect_timeout after the request.
    tokio::time::sleep(4 * CONNECT_TIMEOUT).await;
    if monitor.is_finished() {
        panic!("the monitor ended unanswered: {:?}", monitor.await);
    }
}

async fn is_answered(monitor: JoinHandle<Result<(), PvaError>>) {
    tokio::time::timeout(FACT_BUDGET, monitor)
        .await
        .expect("the monitor is answered")
        .unwrap()
        .expect("with a value");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_waits_past_the_connect_timeout() {
    let mut bench = upstream();
    let pool = client(bench.upstream.tcp_addr());
    let (_gateway, client) = gateway_to(&pool, CONNECT_TIMEOUT, FACT_BUDGET, 8);
    let mut waiting = monitor(&client, "LATE".into());
    bench.waiting_reach(1..=1).await;
    still_waits(&mut waiting).await;
    bench.source.answers.add_permits(1);
    is_answered(waiting).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_waiting_monitor_outlives_the_upstream_circuit() {
    let mut bench = upstream();
    let proxy = CuttableProxy::start(bench.upstream.tcp_addr()).await;
    let (_gateway, client) = gateway_to(&client(proxy.addr), CONNECT_TIMEOUT, FACT_BUDGET, 8);
    let mut waiting = monitor(&client, "LATE".into());
    bench.waiting_reach(1..=1).await;
    proxy.cut();
    bench.waiting_reach(0..=0).await;
    bench.waiting_reach(1..=1).await;
    still_waits(&mut waiting).await;
    bench.source.answers.add_permits(1);
    is_answered(waiting).await;
}

/// The gateway has no limit to run out here: only the refusal can end it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_refused_monitor_ends_at_once_with_the_upstreams_error() {
    let bench = upstream();
    let pool = client(bench.upstream.tcp_addr());
    let (_gateway, client) = gateway_to(&pool, 60 * FACT_BUDGET, FACT_BUDGET, 8);
    let ended = tokio::time::timeout(FACT_BUDGET, monitor(&client, "REFUSED:PV".into()))
        .await
        .expect("the refusal arrives")
        .unwrap();
    match ended {
        Err(PvaError::RemoteError(status)) => {
            assert!(status.message().unwrap().contains(REFUSAL), "{status:?}");
        }
        ended => panic!("{ended:?}"),
    }
}

/// A reload may end one that waits, by the name and by the read right, and
/// leaves the others waiting: the plain monitors take the upstream's frames,
/// the pipelined ones its decoded values.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_reload_ends_the_waiting_monitors_it_no_longer_lets_read() {
    const OPS_ONLY: &str = "UAG(ops) { nobody_here }\n\
        ASG(DEFAULT) { RULE(0, READ) }\n\
        ASG(OPS) { RULE(0, READ) { UAG(ops) } }\n";
    let pvlist = |text: &str| Some(Arc::new(parse_pvlist(text, PvListSyntax::P4P).unwrap()));
    let pipelined = PvRequestExpr::parse("record[pipeline=true,queueSize=4]").unwrap();
    for by_name in [true, false] {
        let mut bench = upstream();
        let pool = client(bench.upstream.tcp_addr());
        let (gateway, client) = gateway_to(&pool, CONNECT_TIMEOUT, FACT_BUDGET, 8);
        let source = gateway.source();
        source.set_pvlist(pvlist(".* ALLOW\nGOES ALLOW OPS 0\n"));
        let both =
            |pv: &str| [None, Some(pipelined.clone())].map(|r| monitor_as(&client, pv.into(), r));
        let (goes, stays) = (both("GOES"), both("STAYS"));
        bench.waiting_reach(4..=4).await;

        if by_name {
            source.set_pvlist(pvlist(".* ALLOW\nGOES DENY\n"));
        } else {
            source.set_acf(Some(parse_acf(OPS_ONLY).unwrap())).await;
        }
        for monitor in goes {
            let ended = tokio::time::timeout(FACT_BUDGET, monitor)
                .await
                .expect("the refusal arrives")
                .unwrap();
            assert!(matches!(ended, Err(PvaError::RemoteError(_))), "{ended:?}");
        }
        bench.waiting_reach(2..=2).await;
        assert_eq!(source.live_subscribers(), 2);
        let [mut plain, mut pipelined] = stays;
        still_waits(&mut plain).await;
        still_waits(&mut pipelined).await;
        // Not one by one: the upstream answers whichever asked it first.
        bench.source.answers.add_permits(2);
        is_answered(plain).await;
        is_answered(pipelined).await;
    }
}

/// The subscribes that name no peer end by the pvlist alone, one per path.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvlist_ends_the_waiting_subscribes_it_no_longer_serves() {
    let pvlist = |text: &str| Some(Arc::new(parse_pvlist(text, PvListSyntax::P4P).unwrap()));
    let mut bench = upstream();
    let pool = client(bench.upstream.tcp_addr());
    let (gateway, _client) = gateway_to(&pool, CONNECT_TIMEOUT, FACT_BUDGET, 8);
    let source = gateway.source();
    source.set_pvlist(pvlist(".* ALLOW\n"));
    let both = |raw_pv: &'static [u8], pv: &'static [u8]| {
        let (raw, decoded) = (source.clone(), source.clone());
        [
            tokio::spawn(async move { raw.subscribe_raw(raw_pv).await.is_some() }),
            tokio::spawn(async move { decoded.subscribe(pv).await.is_some() }),
        ]
    };
    let goes = both(b"GOES:RAW", b"GOES:VALUE");
    let stays = both(b"STAYS:RAW", b"STAYS:VALUE");
    bench.waiting_reach(4..=4).await;
    source.set_pvlist(pvlist(".* ALLOW\nGOES:.* DENY\n"));
    for subscribe in goes {
        let opened = tokio::time::timeout(FACT_BUDGET, subscribe).await;
        assert!(!opened.expect("the subscribe still waits").unwrap());
    }
    bench.waiting_reach(2..=2).await;
    bench.source.answers.add_permits(2);
    for subscribe in stays {
        let opened = tokio::time::timeout(FACT_BUDGET, subscribe).await;
        assert!(opened.expect("the subscribe is answered").unwrap());
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn every_monitor_of_a_slow_upstream_is_answered() {
    const MONITORS: usize = 5000;
    let mut bench = upstream();
    let pool = client(bench.upstream.tcp_addr());
    let (_gateway, client) = gateway_to(&pool, CONNECT_TIMEOUT, FACT_BUDGET, 2 * MONITORS);
    let monitors: Vec<_> = (0..MONITORS)
        .map(|i| monitor(&client, format!("SLOW:{i}")))
        .collect();
    bench.waiting_reach(MONITORS..=usize::MAX).await;
    let source = bench.source.clone();
    let answering = tokio::spawn(async move {
        loop {
            // not-a-wait: the upstream's pace, seven connect_timeouts in all.
            tokio::time::sleep(Duration::from_millis(10)).await;
            source.answers.add_permits(25);
        }
    });
    for monitor in monitors {
        is_answered(monitor).await;
    }
    answering.abort();
}

fn open_channels(server: &PvaServer) -> u64 {
    server.report().peers.iter().map(|(_, p)| p.channels).sum()
}

/// `gateway` holds `want` names, the upstream as many channels and monitors
/// waiting. The gateway's `pool` drops the channels nobody holds, as it does
/// by itself every 10 s.
async fn only_wait(bench: &Bench, gateway: &PvaGateway, pool: &PvaClient, want: usize) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    loop {
        let cached = gateway.cache().entry_count().await;
        let open = open_channels(&bench.upstream);
        let waiting = *bench.waiting.borrow();
        if cached == want && open == want as u64 && waiting == want {
            return;
        }
        assert!(
            std::time::Instant::now() < deadline,
            "{cached} names cached, {open} channels open upstream, {waiting} monitors \
             waiting, not {want}"
        );
        pool.cache_clear("").await;
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
}

/// Clients that leave by closing their channels and by disconnecting, a cache
/// they filled behind them.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_client_that_leaves_while_it_waits_leaves_nothing_behind() {
    const CHANNELS: usize = 40;
    const SWEEP: Duration = Duration::from_millis(100);
    let bench = upstream();
    let pool = client(bench.upstream.tcp_addr());
    let (gateway, stays) = gateway_to(&pool, CONNECT_TIMEOUT, SWEEP, 2 * CHANNELS + 1);
    let leaves = client(SocketAddr::from((
        [127, 0, 0, 1],
        gateway.report().tcp_port,
    )));
    let mut kept = monitor(&stays, "KEPT".into());
    let of = |client: &PvaClient, who: &str| -> Vec<_> {
        (0..CHANNELS)
            .map(|i| monitor(client, format!("{who}:{i}")))
            .collect()
    };
    let closed = of(&stays, "CLOSED");
    let dropped = of(&leaves, "DROPPED");
    only_wait(&bench, &gateway, &pool, 2 * CHANNELS + 1).await;

    for monitor in closed {
        monitor.abort();
        assert!(monitor.await.unwrap_err().is_cancelled());
    }
    stays.cache_clear_action("", CacheAction::Drop).await;
    only_wait(&bench, &gateway, &pool, CHANNELS + 1).await;
    leaves.close();
    for monitor in dropped {
        monitor.await.unwrap().expect_err("its client closed");
    }
    only_wait(&bench, &gateway, &pool, 1).await;

    let next = of(&stays, "NEXT");
    only_wait(&bench, &gateway, &pool, CHANNELS + 1).await;
    still_waits(&mut kept).await;
    bench.source.answers.add_permits(CHANNELS + 1);
    is_answered(kept).await;
    for monitor in next {
        is_answered(monitor).await;
    }
}

/// The channel another client holds outlives the monitor, so only the
/// upstream's own end of the request takes it away: for a client that closes
/// and for one that gives up the monitor and keeps its channel.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_given_up_on_a_held_channel_ends_upstream() {
    let mut bench = upstream();
    let pool = client(bench.upstream.tcp_addr());
    let (gateway, holds) = gateway_to(&pool, FACT_BUDGET, FACT_BUDGET, 10);
    let addr = SocketAddr::from(([127, 0, 0, 1], gateway.report().tcp_port));
    let stays = client(addr);
    for _ in 0..5 {
        holds.pvget("LATE").await.unwrap();
        let leaves = client(addr);
        let left = monitor(&leaves, "LATE".into());
        bench.waiting_reach(1..=1).await;
        leaves.close();
        left.await.unwrap().expect_err("its client closed");
        bench.waiting_reach(0..=0).await;

        let given_up = monitor(&stays, "LATE".into());
        bench.waiting_reach(1..=1).await;
        given_up.abort();
        assert!(given_up.await.unwrap_err().is_cancelled());
        bench.waiting_reach(0..=0).await;
    }
    assert_eq!(open_channels(&bench.upstream), 1);
}
