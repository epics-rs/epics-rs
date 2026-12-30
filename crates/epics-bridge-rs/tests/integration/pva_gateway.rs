//! Integration tests for the PVA-to-PVA gateway.
//!
//! Topology:
//!
//! ```text
//!   [PvaClient] ─── PVA ───▶ [PvaGateway downstream]
//!                                 │
//!                                 ▼ (cache)
//!                          [PvaGateway upstream PvaClient]
//!                                 │
//!                                 ▼ PVA
//!                          [PvaServer with SharedPV]
//! ```
//!
//! Verifies: GET, MONITOR fan-out (single upstream subscription
//! shared across multiple downstream clients), and that
//! disappearing downstream subscribers don't abort the upstream
//! monitor task.

#![cfg(all(feature = "pva-gateway", tokio_backend))]

// The 25 cases below used to run under `EPICS_RS_BUILD_EXEC_BACKEND=thread
// --features pva-gateway` and passed there, which is what the census marker
// they carried recorded. They no longer compile in that combination:
// `PvaServer` moved from the target gate to `tokio_backend`, so the gateway
// this file stands does not exist on the reactor-free backend at all. The
// coverage they gave that combination is gone with it, not merely unaccounted
// for.

use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use std::net::SocketAddr;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::task::Period;
use epics_base_rs::types::RecordName;

/// The executor a test body spawns on. Every `#[tokio::test]` here is
/// already inside one; the gateway constructors now take it by value
/// instead of looking it up behind the caller's back.
fn test_reactor() -> epics_base_rs::runtime::task::Reactor {
    epics_base_rs::runtime::task::Reactor::current()
        .expect("this test body runs inside an executor")
}

use epics_bridge_rs::pva_gateway::{
    ChannelCache, GatewayChannelSource, MultiTenantPvaGatewayBuilder, PvaGateway, PvaGatewayConfig,
};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::pv_request::PvRequest;
use epics_pva_rs::pvdata::{
    FieldDesc, PvField, PvStructure, RpcReply, ScalarType, ScalarValue, TypedScalarArray, UnionItem,
};
use epics_pva_rs::server_native::source::{AccessChecked, ChannelContext, OpError, SourceRead};
use epics_pva_rs::server_native::{
    ChannelSource, PvaServer, PvaServerConfig, SearchContext, ServerReport, SharedPV, SharedSource,
};
use fact_budget::FACT_BUDGET;

/// `epics:nt/NTScalar:1.0` descriptor wrapping a `double value` —
/// the shape every real IOC / QSRV PV exposes. A bare top-level
/// `Scalar` is not a valid pvRequest narrowing target (`field(value)`
/// resolves to nothing — pvxs `request2mask` rejects it identically),
/// so the gateway integration fixture must serve a structured PV.
fn nt_double_desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

fn nt_double_value(v: f64) -> PvField {
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.fields
        .push(("value".into(), PvField::Scalar(ScalarValue::Double(v))));
    PvField::Structure(s)
}

/// Build a 1-PV upstream PvaServer on a random loopback port and
/// return (server, addr, shared_pv). The PV refuses every PUT, as a pvxs
/// `SharedPV` without `onPut` does.
fn spawn_upstream(pv_name: &str, initial: f64) -> (PvaServer, SocketAddr, SharedPV) {
    serve_upstream_pv(pv_name, SharedPV::new(), initial)
}

/// [`spawn_upstream`] with a mailbox PV, which posts every PUT it receives.
fn spawn_writable_upstream(pv_name: &str, initial: f64) -> (PvaServer, SocketAddr, SharedPV) {
    serve_upstream_pv(pv_name, SharedPV::build_mailbox(), initial)
}

fn serve_upstream_pv(
    pv_name: &str,
    pv: SharedPV,
    initial: f64,
) -> (PvaServer, SocketAddr, SharedPV) {
    pv.open(nt_double_desc(), nt_double_value(initial)).unwrap();
    let source = SharedSource::new();
    source.add(pv_name, pv.clone());

    let cfg = PvaServerConfig::isolated();
    let server = PvaServer::start(Arc::new(source), cfg).expect("test server must start");
    let bound = server.tcp_addr();
    (server, bound, pv)
}

/// A client of the gateway server of `report`, for a name it serves. Its limit
/// is shorter than the 40 s after which a client gives up a silent connection
/// and asks again, so a reply the gateway loses still fails the test. A name
/// the gateway denies is asked with `client_config`: the wait for it runs out.
fn client_of(report: ServerReport) -> PvaClient {
    PvaClient::builder()
        .server_addr(([127, 0, 0, 1], report.tcp_port).into())
        .timeout(FACT_BUDGET / 2)
        .build()
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn gateway_get_forwards_upstream_value() {
    let (_us_server, us_addr, us_pv) = spawn_upstream("GW:GET:PV", 42.5);
    // Upstream client pinned at the test server.
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );

    let server_config = PvaServerConfig::isolated();
    let cfg = PvaGatewayConfig {
        upstream_client: Some(upstream_client),
        server_config,
        cleanup_interval: Period::new(Duration::from_secs(60)).unwrap(),
        connect_timeout: FACT_BUDGET,
        max_cache_entries: 1024,
        max_subscribers: 1024,
        control_prefix: None,
        read_only: false,
        acl: None,
        audit: None,
        control_acf_path: None,
        control_reload_acf_path: None,
        policy: Default::default(),
        putlog: None,
        inp_client: None,
    };
    let gw = PvaGateway::start(&test_reactor(), cfg).expect("gateway start");

    // Downstream client pinned at the gateway.
    let ds = client_of(gw.report());
    let result = ds.pvget_full("GW:GET:PV").await.expect("downstream get");
    match result.value {
        PvField::Scalar(ScalarValue::Double(v)) => assert_eq!(v, 42.5),
        PvField::Structure(s) => match s.get_field("value") {
            Some(PvField::Scalar(ScalarValue::Double(v))) => assert_eq!(*v, 42.5),
            other => panic!("unexpected NTScalar value: {other:?}"),
        },
        other => panic!("unexpected value shape: {other:?}"),
    }

    // Sanity: upstream PV was not touched (we only read).
    assert!(us_pv.is_open());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn gateway_monitor_fans_out_to_two_clients() {
    let (_us_server, us_addr, us_pv) = spawn_upstream("GW:MON:PV", 0.0);
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );

    let server_config = PvaServerConfig::isolated();
    let cfg = PvaGatewayConfig {
        upstream_client: Some(upstream_client),
        server_config,
        cleanup_interval: Period::new(Duration::from_secs(60)).unwrap(),
        connect_timeout: FACT_BUDGET,
        max_cache_entries: 1024,
        max_subscribers: 1024,
        control_prefix: None,
        read_only: false,
        acl: None,
        audit: None,
        control_acf_path: None,
        control_reload_acf_path: None,
        policy: Default::default(),
        putlog: None,
        inp_client: None,
    };
    let gw = PvaGateway::start(&test_reactor(), cfg).expect("gateway start");

    // Two independent downstream clients, both pointed at gateway.
    let c1 = gw.client_config();
    let c2 = gw.client_config();

    let (tx1, mut rx1) = epics_base_rs::runtime::sync::mpsc::channel::<f64>(8);
    let (tx2, mut rx2) = epics_base_rs::runtime::sync::mpsc::channel::<f64>(8);

    let h1 = tokio::spawn(async move {
        let _ = c1
            .pvmonitor_events(
                "GW:MON:PV",
                None,
                MonitorEventMask::default(),
                move |event| {
                    let MonitorEvent::Data { value, .. } = &event else {
                        return;
                    };
                    if let Some(d) = scalar_double(value) {
                        let _ = tx1.try_send(d);
                    }
                },
            )
            .await;
    });
    let h2 = tokio::spawn(async move {
        let _ = c2
            .pvmonitor_events(
                "GW:MON:PV",
                None,
                MonitorEventMask::default(),
                move |event| {
                    let MonitorEvent::Data { value, .. } = &event else {
                        return;
                    };
                    if let Some(d) = scalar_double(value) {
                        let _ = tx2.try_send(d);
                    }
                },
            )
            .await;
    });

    // Drain initial events (both clients must see the seed value).
    let initial1 = recv_within(&mut rx1, FACT_BUDGET)
        .await
        .expect("client 1 initial");
    let initial2 = recv_within(&mut rx2, FACT_BUDGET)
        .await
        .expect("client 2 initial");
    assert_eq!(initial1, 0.0);
    assert_eq!(initial2, 0.0);

    // Push three updates upstream; both downstream clients should see
    // each one. We treat "received the last value" as success since
    // an under-loaded test runner can squash to-latest.
    for v in [1.0_f64, 2.0, 3.0] {
        us_pv.try_post(nt_double_value(v));
        // not-a-wait: a breather so the fan-out keeps up; only the last value is asserted.
        tokio::time::sleep(Duration::from_millis(80)).await;
    }

    for rx in [&mut rx1, &mut rx2] {
        fact_budget::barrier::until_async(
            "a downstream client never saw the last post",
            |_| false,
            |v: &f64| *v == 3.0,
            async |remaining| {
                tokio::time::timeout(remaining, rx.recv())
                    .await
                    .ok()
                    .flatten()
            },
        )
        .await;
    }

    h1.abort();
    h2.abort();
}

/// Wire-level single-seed through the gateway: a downstream MONITOR
/// START must deliver the connect-time value EXACTLY ONCE.
///
/// The gateway self-seeds: `subscribe_raw_inner` / `subscribe_inner`
/// used to push `entry.snapshot()` into the downstream stream before
/// forwarding upstream events, while the native server ALSO emitted its
/// own connect-time snapshot. A downstream monitor therefore saw the
/// current value twice at START.
///
/// The single MONITOR seed owner (`subscribe_seeded` /
/// `subscribe_raw_seeded`) returns the cached snapshot as the seed plus
/// an updates-only stream, captured atomically with the subscriber so
/// the broadcast's own copy of the snapshot is deduped out. The server
/// emits exactly one initial frame. Mirrors pva2pva, which copies one
/// `lastelem` per `start()` (`moncache.cpp:270-320`).
///
/// Pre-fix: two identical seed frames at START. Post-fix: exactly one.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn gateway_155_monitor_seeds_current_value_once() {
    let (_us_server, us_addr, us_pv) = spawn_upstream("GW:SEED155:PV", 7.0);
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );

    let server_config = PvaServerConfig::isolated();
    let cfg = PvaGatewayConfig {
        upstream_client: Some(upstream_client),
        server_config,
        cleanup_interval: Period::new(Duration::from_secs(60)).unwrap(),
        connect_timeout: FACT_BUDGET,
        max_cache_entries: 1024,
        max_subscribers: 1024,
        control_prefix: None,
        read_only: false,
        acl: None,
        audit: None,
        control_acf_path: None,
        control_reload_acf_path: None,
        policy: Default::default(),
        putlog: None,
        inp_client: None,
    };
    let gw = PvaGateway::start(&test_reactor(), cfg).expect("gateway start");
    let client = gw.client_config();

    let received = Arc::new(std::sync::Mutex::new(Vec::<f64>::new()));
    let cb = received.clone();
    let h = tokio::spawn(async move {
        let _ = client
            .pvmonitor_events(
                "GW:SEED155:PV",
                None,
                MonitorEventMask::default(),
                move |event| {
                    let MonitorEvent::Data { value, .. } = &event else {
                        return;
                    };
                    if let Some(d) = scalar_double(value) {
                        cb.lock().unwrap().push(d);
                    }
                },
            )
            .await;
    });

    // Wait until the seed has arrived.
    let deadline = epics_base_rs::runtime::task::deadline_from_now(FACT_BUDGET);
    while received.lock().unwrap().is_empty() && tokio::time::Instant::now() < deadline {
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
    // absence-window: a regressed SECOND seed frame, back-to-back with the first, lands here.
    tokio::time::sleep(Duration::from_millis(400)).await;
    assert_eq!(
        *received.lock().unwrap(),
        vec![7.0],
        "downstream MONITOR START must deliver the connect-time value exactly once \
         (double-seed regression delivers it twice)"
    );

    // One real upstream post delivers exactly one more frame.
    us_pv.try_post(nt_double_value(8.0));
    let deadline = epics_base_rs::runtime::task::deadline_from_now(FACT_BUDGET);
    while received.lock().unwrap().len() < 2 && tokio::time::Instant::now() < deadline {
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
    // absence-window: a duplicate seed after the update lands here.
    tokio::time::sleep(Duration::from_millis(200)).await;
    assert_eq!(
        *received.lock().unwrap(),
        vec![7.0, 8.0],
        "after one upstream post the wire carries seed(7.0) then update(8.0) — no duplicate seed"
    );

    h.abort();
}

fn scalar_double(field: &PvField) -> Option<f64> {
    match field {
        PvField::Scalar(ScalarValue::Double(d)) => Some(*d),
        PvField::Structure(s) => match s.get_field("value")? {
            PvField::Scalar(ScalarValue::Double(d)) => Some(*d),
            _ => None,
        },
        _ => None,
    }
}

async fn recv_within(
    rx: &mut epics_base_rs::runtime::sync::mpsc::Receiver<f64>,
    timeout: Duration,
) -> Option<f64> {
    tokio::time::timeout(timeout, rx.recv())
        .await
        .ok()
        .flatten()
}

/// Poll `cond` until it holds; fail with `what` after [`FACT_BUDGET`].
async fn wait_until(what: &str, cond: impl Fn() -> bool) {
    let deadline = epics_base_rs::runtime::task::deadline_from_now(FACT_BUDGET);
    while !cond() {
        assert!(tokio::time::Instant::now() < deadline, "{what}");
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
}

/// Ends `upstream` and waits until its port can be bound again:
/// `PvaServer::wait` returns before the listener is closed, and a server
/// started meanwhile falls back to another port.
async fn end_upstream(upstream: PvaServer) {
    let addr = upstream.tcp_addr();
    upstream.stop();
    upstream.wait().await.expect("the upstream ends");
    wait_until("the ended upstream still holds its port", || {
        let probe = tokio::net::TcpSocket::new_v4().unwrap();
        #[cfg(unix)]
        probe.set_reuseaddr(true).unwrap();
        probe.bind(addr).is_ok()
    })
    .await;
}

/// when `control_prefix` is set, downstream clients should be
/// able to `pvget <prefix>:cacheSize` and read the live cache entry
/// count without that name being forwarded upstream.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn gateway_control_prefix_cache_size() {
    let (_us_server, us_addr, _us_pv) = spawn_upstream("GW:CTRL:PV", 1.0);
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );

    let server_config = PvaServerConfig::isolated();
    let cfg = PvaGatewayConfig {
        upstream_client: Some(upstream_client),
        server_config,
        cleanup_interval: Period::new(Duration::from_secs(60)).unwrap(),
        connect_timeout: FACT_BUDGET,
        max_cache_entries: 1024,
        max_subscribers: 1024,
        control_prefix: Some("gw".to_string()),
        read_only: false,
        acl: None,
        audit: None,
        control_acf_path: None,
        control_reload_acf_path: None,
        policy: Default::default(),
        putlog: None,
        inp_client: None,
    };
    let gw = PvaGateway::start(&test_reactor(), cfg).expect("gateway start");

    let ds = client_of(gw.report());

    // Initial cache is empty.
    let snap = ds.pvget_full("gw:cacheSize").await.expect("cacheSize get");
    let v = match snap.value {
        PvField::Structure(s) => match s.get_field("value") {
            Some(PvField::Scalar(ScalarValue::Long(v))) => *v,
            other => panic!("unexpected cacheSize value shape: {other:?}"),
        },
        other => panic!("unexpected cacheSize wrapper: {other:?}"),
    };
    assert_eq!(v, 0, "fresh gateway cache is empty before any proxy GET");

    // Establish a downstream MONITOR to populate the cache, then re-read
    // cacheSize. A monitor (not a GET) warms the gateway monitor cache:
    // since the GET path forwards an upstream ChannelGet and no longer
    // touches the subscription-keyed monitor cache, only a monitor
    // inserts a cache entry. Keep the subscription alive across the read.
    let mon = gw.client_config();
    let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::channel::<f64>(8);
    let mon_task = tokio::spawn(async move {
        let _ = mon
            .pvmonitor_events(
                "GW:CTRL:PV",
                None,
                MonitorEventMask::default(),
                move |event| {
                    let MonitorEvent::Data { value, .. } = &event else {
                        return;
                    };
                    if let Some(d) = scalar_double(value) {
                        let _ = tx.try_send(d);
                    }
                },
            )
            .await;
    });

    // The monitor's seed is served from the gateway's cache entry.
    recv_within(&mut rx, FACT_BUDGET)
        .await
        .expect("the monitor's seed");

    let snap = ds
        .pvget_full("gw:cacheSize")
        .await
        .expect("cacheSize get post-monitor");
    let v = match snap.value {
        PvField::Structure(s) => match s.get_field("value") {
            Some(PvField::Scalar(ScalarValue::Long(v))) => *v,
            other => panic!("unexpected cacheSize value shape: {other:?}"),
        },
        other => panic!("unexpected cacheSize wrapper: {other:?}"),
    };
    assert!(v >= 1, "cacheSize should reflect the monitored PV; got {v}");

    mon_task.abort();
}

/// a multi-tenant gateway with two upstreams (each holding a
/// distinct PV) and one downstream that proxies both. Verifies
/// per-upstream isolation: PV "A:VAL" is only on upstream A, PV
/// "B:VAL" only on B, and a single downstream client reaches both
/// through the gateway.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn multi_tenant_gateway_routes_to_correct_upstream() {
    let (_us_a, addr_a, _pv_a) = spawn_upstream("A:VAL", 1.0);
    let (_us_b, addr_b, _pv_b) = spawn_upstream("B:VAL", 2.0);

    let client_a = Arc::new(
        PvaClient::builder()
            .server_addr(addr_a)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let client_b = Arc::new(
        PvaClient::builder()
            .server_addr(addr_b)
            .timeout(FACT_BUDGET)
            .build(),
    );

    let server_config = PvaServerConfig::isolated();

    let gw = MultiTenantPvaGatewayBuilder::new()
        .add_upstream("A", client_a)
        .add_upstream("B", client_b)
        .add_downstream("merged", server_config, &["A", "B"], None)
        // not-a-wait: the upstream without the name times out here before the next is asked.
        .connect_timeout(Duration::from_secs(2))
        .start(&test_reactor())
        .expect("multi-tenant start");

    assert_eq!(gw.upstream_count(), 2);
    assert_eq!(gw.downstream_count(), 1);

    // Build a downstream client pointed at the "merged" server.
    let server = gw.downstream("merged").expect("merged server present");
    let ds = PvaClient::builder()
        .server_addr(server.tcp_addr())
        .timeout(FACT_BUDGET)
        .build();

    let snap = ds.pvget_full("A:VAL").await.expect("A:VAL via gateway");
    let v = match snap.value {
        PvField::Scalar(ScalarValue::Double(v)) => v,
        PvField::Structure(s) => match s.get_field("value") {
            Some(PvField::Scalar(ScalarValue::Double(v))) => *v,
            other => panic!("unexpected A:VAL shape: {other:?}"),
        },
        other => panic!("unexpected A:VAL wrapper: {other:?}"),
    };
    assert_eq!(v, 1.0);

    let snap = ds.pvget_full("B:VAL").await.expect("B:VAL via gateway");
    let v = match snap.value {
        PvField::Scalar(ScalarValue::Double(v)) => v,
        PvField::Structure(s) => match s.get_field("value") {
            Some(PvField::Scalar(ScalarValue::Double(v))) => *v,
            other => panic!("unexpected B:VAL shape: {other:?}"),
        },
        other => panic!("unexpected B:VAL wrapper: {other:?}"),
    };
    assert_eq!(v, 2.0);
}

/// One NTScalar PV whose GETs each take `latency` and answer with how many
/// GETs have reached it.
struct GetCounter {
    name: &'static str,
    gets: Arc<std::sync::atomic::AtomicU32>,
    latency: Duration,
}

impl ChannelSource for GetCounter {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![self.name.into()]
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        name == self.name.as_bytes()
    }
    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        (name == self.name.as_bytes()).then(nt_double_desc)
    }
    async fn get_value(&self, _name: &[u8]) -> Option<PvField> {
        let gets = self.gets.load(std::sync::atomic::Ordering::SeqCst);
        Some(nt_double_value(gets.into()))
    }
    async fn put_value(&self, _name: &[u8], _value: PvField) -> Result<(), OpError> {
        Err(OpError::denied("read-only"))
    }
    async fn is_writable(&self, _name: &[u8]) -> bool {
        false
    }
    async fn subscribe(
        &self,
        _name: &[u8],
    ) -> Option<epics_pva_rs::server_native::MonitorStream<PvField>> {
        None
    }
    async fn read_checked(
        &self,
        _checked: AccessChecked,
        _ctx: ChannelContext,
    ) -> Option<SourceRead> {
        let gets = self.gets.fetch_add(1, std::sync::atomic::Ordering::SeqCst) + 1;
        // not-a-wait: how long this upstream takes to answer, the window the
        // GETs under test are made in.
        epics_base_rs::runtime::task::sleep(self.latency).await;
        Some(SourceRead::from(nt_double_value(gets.into())))
    }
}

/// p4p's `getholdoff`, per downstream: with or without a hold-off, three
/// GETs made while an upstream GET is in flight are answered by it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn multi_tenant_get_holdoff_combines_gets_upstream() {
    const PV: &str = "GW:HOLDOFF:PV";
    for holdoff in [Duration::ZERO, Duration::from_millis(500)] {
        let gets = Arc::new(std::sync::atomic::AtomicU32::new(0));
        let source = GetCounter {
            name: PV,
            gets: gets.clone(),
            latency: Duration::from_secs(1),
        };
        let us = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).expect("upstream");
        let client = Arc::new(
            PvaClient::builder()
                .server_addr(us.tcp_addr())
                .timeout(FACT_BUDGET)
                .build(),
        );
        let gw = MultiTenantPvaGatewayBuilder::new()
            .add_upstream("U", client)
            .add_downstream("D", PvaServerConfig::isolated(), &["U"], None)
            .downstream_get_holdoff(holdoff)
            .connect_timeout(FACT_BUDGET)
            .start(&test_reactor())
            .expect("multi-tenant start");
        let ds = client_of(gw.downstream("D").expect("downstream").report());

        let (a, b, c) = tokio::join!(ds.pvget_full(PV), ds.pvget_full(PV), ds.pvget_full(PV));
        let mut values: Vec<f64> = [a, b, c]
            .into_iter()
            .map(|r| scalar_double(&r.expect("GET through the gateway").value).expect("a double"))
            .collect();
        values.sort_by(f64::total_cmp);
        assert_eq!(values, [1.0; 3], "holdoff {holdoff:?}");
        assert_eq!(
            gets.load(std::sync::atomic::Ordering::SeqCst),
            1,
            "holdoff {holdoff:?}"
        );
    }
}

/// Two pvlist aliases of one upstream PV share its hold-off, as p4p keys
/// it by upstream channel: their overlapping GETs make one upstream GET.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn multi_tenant_get_holdoff_is_shared_by_aliases_of_one_upstream_pv() {
    const PV: &str = "GW:HOLDOFF:UP";
    let gets = Arc::new(std::sync::atomic::AtomicU32::new(0));
    let source = GetCounter {
        name: PV,
        gets: gets.clone(),
        latency: Duration::from_secs(1),
    };
    let us = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).expect("upstream");
    let client = Arc::new(
        PvaClient::builder()
            .server_addr(us.tcp_addr())
            .timeout(FACT_BUDGET)
            .build(),
    );
    let dir = tempfile::tempdir().unwrap();
    let pvlist = dir.path().join("gw.pvlist");
    std::fs::write(
        &pvlist,
        format!(".* ALLOW\nGW:ONE ALIAS {PV}\nGW:TWO ALIAS {PV}\n"),
    )
    .unwrap();
    let policy = epics_bridge_rs::pva_gateway::GatewayPolicy::load(
        epics_bridge_rs::pva_gateway::PolicyFiles {
            access: None,
            pvlist: Some(pvlist),
        },
    )
    .await
    .expect("pvlist loads");
    let gw = MultiTenantPvaGatewayBuilder::new()
        .add_upstream("U", client)
        .add_downstream("D", PvaServerConfig::isolated(), &["U"], None)
        .downstream_policy(policy, None)
        .downstream_get_holdoff(Duration::from_millis(500))
        .connect_timeout(FACT_BUDGET)
        .start(&test_reactor())
        .expect("multi-tenant start");
    let ds = client_of(gw.downstream("D").expect("downstream").report());

    let (one, two) = tokio::join!(ds.pvget_full("GW:ONE"), ds.pvget_full("GW:TWO"));
    let one = scalar_double(&one.expect("GET GW:ONE").value);
    let two = scalar_double(&two.expect("GET GW:TWO").value);
    assert_eq!((one, two), (Some(1.0), Some(1.0)));
    assert_eq!(gets.load(std::sync::atomic::Ordering::SeqCst), 1);
}

/// Regression: a per-downstream ACL deny list installed via
/// `downstream_access` must short-circuit a denied PV name before it
/// reaches *any* of that downstream's upstreams — and an allowed name
/// must still resolve. Pre-fix the multi-tenant builder wrapped each
/// proxy in NO middleware (`Arc::new(src)` straight into the
/// composite), so the deny list was silently inert and "SECRET:VAL"
/// resolved.
///
/// Boundary cases (one assertion each):
/// - denied name ("SECRET:VAL", upstream S) → must NOT resolve
/// - allowed name ("OPEN:VAL", upstream O)  → must resolve to 5.0
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn multi_tenant_downstream_acl_denies_pv() {
    let (_us_s, addr_s, _pv_s) = spawn_upstream("SECRET:VAL", 3.0);
    let (_us_o, addr_o, _pv_o) = spawn_upstream("OPEN:VAL", 5.0);

    let client_s = Arc::new(
        PvaClient::builder()
            .server_addr(addr_s)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let client_o = Arc::new(
        PvaClient::builder()
            .server_addr(addr_o)
            .timeout(FACT_BUDGET)
            .build(),
    );

    let server_config = PvaServerConfig::isolated();

    let acl = epics_bridge_rs::pva_gateway::AclConfig::default()
        .deny_regex(r"SECRET:.*")
        .unwrap();

    let gw = MultiTenantPvaGatewayBuilder::new()
        .add_upstream("S", client_s)
        .add_upstream("O", client_o)
        .add_downstream("restricted", server_config, &["S", "O"], None)
        .downstream_access(Some(acl), false, None)
        // not-a-wait: the upstream without the name times out here before the next is asked.
        .connect_timeout(Duration::from_secs(2))
        .start(&test_reactor())
        .expect("multi-tenant start");

    let server = gw
        .downstream("restricted")
        .expect("restricted server present");
    let ds = PvaClient::builder()
        .server_addr(server.tcp_addr())
        .timeout(FACT_BUDGET)
        .build();

    // Denied: the ACL short-circuits before reaching upstream S.
    // absence-window: the denied name must not resolve.
    let denied = tokio::time::timeout(Duration::from_secs(3), ds.pvget_full("SECRET:VAL")).await;
    match denied {
        Ok(Ok(snap)) => panic!("ACL-denied PV must not resolve: got {:?}", snap.value),
        Ok(Err(_)) | Err(_) => { /* denied / timed out — correct */ }
    }

    // Allowed: the same downstream still resolves an un-denied PV.
    let snap = ds
        .pvget_full("OPEN:VAL")
        .await
        .expect("OPEN:VAL via gateway");
    let v = match snap.value {
        PvField::Scalar(ScalarValue::Double(v)) => v,
        PvField::Structure(s) => match s.get_field("value") {
            Some(PvField::Scalar(ScalarValue::Double(v))) => *v,
            other => panic!("unexpected OPEN:VAL shape: {other:?}"),
        },
        other => panic!("unexpected OPEN:VAL wrapper: {other:?}"),
    };
    assert_eq!(v, 5.0);
}

/// Regression: a per-downstream `read_only` flag set via
/// `downstream_access` must reject every PUT on that downstream. Pre-fix
/// the multi-tenant builder inserted no `ReadOnlyLayer`, so a `read_only`
/// downstream silently forwarded PUTs upstream.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn multi_tenant_downstream_read_only_rejects_put() {
    let (_us, us_addr, us_pv) = spawn_upstream("MT:RO:PV", 7.0);
    let upstream = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );

    let server_config = PvaServerConfig::isolated();

    let gw = MultiTenantPvaGatewayBuilder::new()
        .add_upstream("U", upstream)
        .add_downstream("ro", server_config, &["U"], None)
        .downstream_access(None, true, None)
        .connect_timeout(FACT_BUDGET)
        .start(&test_reactor())
        .expect("multi-tenant start");

    let server = gw.downstream("ro").expect("ro server present");
    let ds = client_of(server.report());
    let err = ds
        .pvput("MT:RO:PV", "99")
        .await
        .expect_err("PUT through a read-only downstream must be rejected");
    let msg = err.to_string();
    assert!(
        msg.contains("Put permission denied by gateway"),
        "rejection must come from the gateway: {msg}"
    );

    // The upstream PV value is untouched — the PUT never reached it.
    let current = us_pv.current();
    match current.as_ref().and_then(scalar_double) {
        Some(v) => assert_eq!(v, 7.0, "read-only downstream must not forward the PUT"),
        None => panic!("unexpected upstream value: {current:?}"),
    }
}

// ── gateway middleware (ReadOnly / ACL / Audit) wiring ──

/// Build a gateway config pinned at `upstream` with an isolated
/// random-port downstream server.
fn gateway_cfg(upstream: Arc<PvaClient>) -> PvaGatewayConfig {
    PvaGatewayConfig {
        upstream_client: Some(upstream),
        server_config: PvaServerConfig::isolated(),
        cleanup_interval: Period::new(Duration::from_secs(60)).unwrap(),
        connect_timeout: FACT_BUDGET,
        max_cache_entries: 1024,
        max_subscribers: 1024,
        control_prefix: None,
        read_only: false,
        acl: None,
        audit: None,
        control_acf_path: None,
        control_reload_acf_path: None,
        policy: Default::default(),
        putlog: None,
        inp_client: None,
    }
}

/// Regression: a `read_only` gateway must reject every
/// downstream PUT. Pre-fix the `ReadOnlyLayer` was never inserted by
/// `PvaGateway::start`, so a `read_only` deployment silently
/// forwarded PUTs to the upstream.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn critical1_read_only_gateway_rejects_put() {
    let (_us, us_addr, us_pv) = spawn_upstream("GW:RO:PV", 7.0);
    let upstream = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let mut cfg = gateway_cfg(upstream);
    cfg.read_only = true;
    let gw = PvaGateway::start(&test_reactor(), cfg).expect("read-only gateway start");

    let ds = client_of(gw.report());
    let err = ds
        .pvput("GW:RO:PV", "99")
        .await
        .expect_err("PUT through a read-only gateway must be rejected");
    let msg = err.to_string();
    assert!(
        msg.contains("Put permission denied by gateway"),
        "rejection must come from the gateway: {msg}"
    );

    // The upstream PV value is untouched — the PUT never reached it.
    let current = us_pv.current();
    match current.as_ref().and_then(scalar_double) {
        Some(v) => assert_eq!(v, 7.0, "read-only gateway must not forward the PUT"),
        None => panic!("unexpected upstream value: {current:?}"),
    }
}

/// The upstream accounts that currently hold a validated connection.
fn upstream_accounts(us: &PvaServer) -> Vec<(String, String, u64, u64)> {
    us.report()
        .peers
        .into_iter()
        .filter_map(|(_, p)| {
            let (account, method) = p.credentials?;
            Some((account.to_string(), method, p.channels_created, p.ops_init))
        })
        .collect()
}

/// A downstream monitor with pvxs's default request, `field()`, shares the
/// upstream monitor a prefetch opened with none: both select every field
/// with no option.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_default_request_monitor_shares_the_prefetched_upstream_monitor() {
    const PV: &str = "GW:DEFAULT:PV";
    let (us, us_addr, _us_pv) = spawn_upstream(PV, 1.0);
    let upstream = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .user("gateway")
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw = PvaGateway::start(&test_reactor(), gateway_cfg(upstream)).expect("gateway start");
    // Every MONITOR frame the gateway sends upstream counts.
    let monitor_frames = || -> Vec<u64> {
        upstream_accounts(&us)
            .into_iter()
            .filter(|(account, ..)| account == "gateway")
            .map(|(.., frames)| frames)
            .collect()
    };
    gw.prefetch(&[PV]).await;
    let entry = gw.cache().peek(PV).await.expect("the prefetched entry");
    tokio::time::timeout(FACT_BUDGET, async {
        while entry.snapshot().is_none() {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .expect("the prefetched upstream monitor delivers its first value");
    let prefetched = monitor_frames();

    let mut pvxs_default = PvStructure::new("");
    pvxs_default
        .fields
        .push(("field".into(), PvField::Structure(PvStructure::new(""))));
    let (tx, mut updates) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let downstream = gw.client_config();
    let _monitor = downstream
        .pvmonitor_raw_frames_handle_with_request(
            PV,
            PvField::Structure(pvxs_default),
            move |_, _, _| {
                let _ = tx.send(());
            },
            |_| {},
        )
        .await
        .expect("downstream monitor");
    tokio::time::timeout(FACT_BUDGET, updates.recv())
        .await
        .expect("the downstream monitor gets its first update")
        .expect("the downstream monitor ended before its first update");
    assert_eq!(
        monitor_frames(),
        prefetched,
        "the downstream monitor opened no upstream monitor of its own"
    );
}

/// A credentialed peer's CREATE and MONITOR ride the gateway's shared upstream
/// connection under the gateway's own identity; only its PUT goes upstream
/// under its own account, so the IOC checks the write against the real user.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn reads_use_the_gateway_identity_and_puts_the_peer_account() {
    let (us, us_addr, _us_pv) = spawn_writable_upstream("GW:ID:PV", 1.0);
    let upstream = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .user("gateway")
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw = PvaGateway::start(&test_reactor(), gateway_cfg(upstream)).expect("gateway start");
    let alice = PvaClient::builder()
        .server_addr(SocketAddr::from(([127, 0, 0, 1], gw.report().tcp_port)))
        .user("alice")
        .timeout(FACT_BUDGET)
        .build();

    let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::channel::<f64>(16);
    let monitor = alice.clone();
    let h = tokio::spawn(async move {
        let _ = monitor
            .pvmonitor_events(
                "GW:ID:PV",
                None,
                MonitorEventMask::default(),
                move |event| {
                    let MonitorEvent::Data { value, .. } = &event else {
                        return;
                    };
                    if let Some(d) = scalar_double(value) {
                        let _ = tx.try_send(d);
                    }
                },
            )
            .await;
    });
    assert_eq!(
        recv_within(&mut rx, FACT_BUDGET)
            .await
            .expect("alice's monitor seed"),
        1.0
    );
    let accounts = upstream_accounts(&us);
    assert!(
        accounts.iter().all(|(account, ..)| account == "gateway"),
        "alice's create and monitor must open no upstream connection of her own: {accounts:?}"
    );

    alice.pvput("GW:ID:PV", "5").await.expect("alice's PUT");
    fact_budget::barrier::until_async(
        "alice's monitor never saw her PUT",
        |_| false,
        |v: &f64| *v == 5.0,
        async |remaining| {
            tokio::time::timeout(remaining, rx.recv())
                .await
                .ok()
                .flatten()
        },
    )
    .await;
    let accounts = upstream_accounts(&us);
    assert!(
        accounts
            .iter()
            .any(|(account, method, created, ops)| account == "alice"
                && method == "ca"
                && *created >= 1
                && *ops >= 1),
        "alice's PUT must reach the upstream under her own account: {accounts:?}"
    );
    h.abort();
}

/// `{value: double, tag: string}`, so a PUT can change a leaf other than
/// `value`.
fn tagged_desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "test:tagged/1.0".into(),
        fields: vec![
            ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
            ("tag".into(), FieldDesc::Scalar(ScalarType::String)),
        ]
        .into(),
    }
}

fn tagged(value: f64, tag: &str) -> PvField {
    let mut s = PvStructure::new("test:tagged/1.0");
    s.set("value", PvField::Scalar(ScalarValue::Double(value)));
    s.set("tag", PvField::Scalar(ScalarValue::String(tag.into())));
    PvField::Structure(s)
}

fn tag_of(field: &PvField) -> Option<String> {
    match field {
        PvField::Structure(s) => match s.get_field("tag")? {
            PvField::Scalar(ScalarValue::String(t)) => Some(t.to_string()),
            _ => None,
        },
        _ => None,
    }
}

/// The changed bitset marking only `leaf` of [`tagged_desc`].
fn marks(leaf: &str) -> epics_pva_rs::proto::BitSet {
    let mut changed = epics_pva_rs::proto::BitSet::new();
    changed.set(
        tagged_desc()
            .bit_for_path(leaf)
            .expect("leaf of tagged_desc"),
    );
    changed
}

/// A writable `tagged_desc` upstream behind a gateway with `acf`.
async fn tagged_gateway(
    pv_name: &str,
    acf: Option<&str>,
    audit: Option<Arc<dyn epics_bridge_rs::pva_gateway::AuditSink>>,
) -> (
    PvaServer,
    SharedPV,
    PvaGateway,
    SocketAddr,
    Option<tempfile::TempDir>,
) {
    let pv = SharedPV::build_mailbox();
    pv.open(tagged_desc(), tagged(1.0, "a")).unwrap();
    let source = SharedSource::new();
    source.add(pv_name, pv.clone());
    let us = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).expect("upstream");
    let upstream = Arc::new(
        PvaClient::builder()
            .server_addr(us.tcp_addr())
            .user("gateway")
            .timeout(FACT_BUDGET)
            .build(),
    );
    let mut cfg = gateway_cfg(upstream);
    cfg.audit = audit;
    let dir = match acf {
        Some(acf) => {
            let dir = tempfile::tempdir().unwrap();
            let path = dir.path().join("gw.acf");
            std::fs::write(&path, acf).unwrap();
            cfg.policy = epics_bridge_rs::pva_gateway::GatewayPolicy::load(
                epics_bridge_rs::pva_gateway::PolicyFiles {
                    access: Some(path),
                    pvlist: None,
                },
            )
            .await
            .expect("ACF loads");
            Some(dir)
        }
        None => None,
    };
    let gw = PvaGateway::start(&test_reactor(), cfg).expect("gateway start");
    let addr = SocketAddr::from(([127, 0, 0, 1], gw.report().tcp_port));
    (us, pv, gw, addr, dir)
}

fn peer(gw: SocketAddr, user: &str) -> PvaClient {
    PvaClient::builder()
        .server_addr(gw)
        .user(user)
        .timeout(FACT_BUDGET)
        .build()
}

/// Every PUT on one downstream put op goes upstream as exactly the leaves
/// it marked, on one upstream put op: a `tag`-only PUT moves `tag` and
/// leaves `value`, and two PUTs open one upstream op.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_session_forwards_only_its_marked_leaves_on_one_upstream_op() {
    let (us, us_pv, _gw, gw_addr, _dir) = tagged_gateway("GW:TAG:PV", None, None).await;
    let alice = peer(gw_addr, "alice");
    let mut session = alice
        .pvput_open("GW:TAG:PV", None)
        .await
        .expect("downstream put op");
    for tag in ["b", "c"] {
        session
            .put(&tagged(0.0, tag), &marks("tag"))
            .await
            .expect("tag PUT");
        let current = us_pv.current().expect("upstream value");
        assert_eq!(tag_of(&current).as_deref(), Some(tag), "{current:?}");
        assert_eq!(scalar_double(&current), Some(1.0), "{current:?}");
    }
    let ops: Vec<(u64, u64)> = upstream_accounts(&us)
        .into_iter()
        .filter(|(account, ..)| account == "alice")
        .map(|(_, _, created, ops)| (created, ops))
        .collect();
    assert_eq!(ops, [(1, 1)], "one upstream channel, one put op");
}

/// A downstream peer writes back what it read through the gateway from an
/// upstream type that names a member twice: the gateway forwards each member
/// in its place, by a whole PUT and by a marked one.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_is_forwarded_when_its_type_names_a_member_twice() {
    fn members<T>(m: Vec<(&str, T)>) -> Vec<(String, T)> {
        m.into_iter().map(|(n, t)| (n.to_string(), t)).collect()
    }
    fn row(m: Vec<(&str, PvField)>) -> PvStructure {
        PvStructure {
            struct_id: String::new(),
            fields: members(m),
        }
    }
    let rows_of = |a| FieldDesc::StructureArray {
        struct_id: String::new(),
        fields: members(vec![("a", a)]).into(),
    };
    let member = FieldDesc::Structure {
        struct_id: String::new(),
        fields: members(vec![
            ("x", rows_of(FieldDesc::Variant)),
            ("x", rows_of(FieldDesc::Scalar(ScalarType::Int))),
            ("y", FieldDesc::ScalarArray(ScalarType::Int)),
        ])
        .into(),
    };
    let desc = FieldDesc::Structure {
        struct_id: String::new(),
        fields: members(vec![(
            "value",
            FieldDesc::Union {
                struct_id: String::new(),
                variants: members(vec![("s", member)]),
            },
        )])
        .into(),
    };
    let held = |a: i32| {
        let rows = vec![Some(row(vec![("a", PvField::Scalar(ScalarValue::Int(a)))]))];
        PvField::Structure(row(vec![(
            "value",
            PvField::Union {
                selector: 0,
                variant_name: "s".into(),
                value: Box::new(PvField::Structure(row(vec![
                    ("x", PvField::StructureArray(vec![])),
                    ("x", PvField::StructureArray(rows)),
                    (
                        "y",
                        PvField::ScalarArrayTyped(TypedScalarArray::Int([].into())),
                    ),
                ]))),
            },
        )]))
    };

    let pv = SharedPV::build_mailbox();
    pv.open(desc.clone(), held(7)).unwrap();
    let source = SharedSource::new();
    source.add("GW:TWICE:PV", pv.clone());
    let us = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).expect("upstream");
    let upstream = PvaClient::builder()
        .server_addr(us.tcp_addr())
        .timeout(FACT_BUDGET)
        .build();
    let gw = PvaGateway::start(&test_reactor(), gateway_cfg(Arc::new(upstream))).expect("gateway");
    let alice = peer(
        SocketAddr::from(([127, 0, 0, 1], gw.report().tcp_port)),
        "alice",
    );

    let read = alice.pvget("GW:TWICE:PV").await.expect("GET");
    pv.try_post(held(8));
    alice
        .pvput_pv_field("GW:TWICE:PV", &read)
        .await
        .expect("whole PUT");
    assert_eq!(pv.current(), Some(held(7)));

    let mut changed = epics_pva_rs::proto::BitSet::new();
    changed.set(desc.bit_for_path("value").unwrap());
    let mut session = alice.pvput_open("GW:TWICE:PV", None).await.expect("put op");
    session.put(&held(9), &changed).await.expect("marked PUT");
    assert_eq!(pv.current(), Some(held(9)));
}

/// The gateway ACF gates every PUT on a put op: a user it does not let
/// write is refused through the session, one it does is not.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_session_is_refused_for_a_user_the_acf_denies() {
    let acf = "UAG(writers) {alice}\nASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE) { UAG(writers) }\n}\n";
    let (_us, us_pv, _gw, gw_addr, _dir) = tagged_gateway("GW:ACF:PV", Some(acf), None).await;
    let bob_client = peer(gw_addr, "bob");
    let mut bob = bob_client
        .pvput_open("GW:ACF:PV", None)
        .await
        .expect("bob's put op opens");
    let err = bob
        .put(&tagged(0.0, "bob"), &marks("tag"))
        .await
        .expect_err("bob may not write");
    assert!(
        err.to_string().contains("Put permission denied by gateway"),
        "{err}"
    );
    assert_eq!(
        tag_of(&us_pv.current().unwrap()).as_deref(),
        Some("a"),
        "bob's PUT must not reach the upstream"
    );
    let alice_client = peer(gw_addr, "alice");
    let mut alice = alice_client
        .pvput_open("GW:ACF:PV", None)
        .await
        .expect("alice's put op opens");
    alice
        .put(&tagged(0.0, "alice"), &marks("tag"))
        .await
        .expect("alice may write");
    assert_eq!(tag_of(&us_pv.current().unwrap()).as_deref(), Some("alice"));
}

/// A put op opened while the ACF refused its user forwards, once a reload
/// grants it, exactly the leaves each PUT marks: a leaf it did not mark keeps
/// its upstream value, also when the gateway itself may not read the PV.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_granted_after_its_op_opened_forwards_only_its_marked_leaves() {
    use epics_base_rs::server::access_security::{AccessGate, new_acf_cell, parse_acf};
    let refused = "ASG(DEFAULT) {\n RULE(1, READ)\n}\n";
    let granted = "ASG(DEFAULT) {\n RULE(1, WRITE)\n}\n";
    let alice_only = "UAG(ops) {alice}\nASG(DEFAULT) {\n RULE(1, WRITE) { UAG(ops) }\n}\n";
    for upstream_acf in [granted, alice_only] {
        let pv = SharedPV::build_mailbox();
        pv.open(tagged_desc(), tagged(42.0, "a")).unwrap();
        let source = SharedSource::new();
        source.add("GW:LATE:PV", pv.clone());
        let gate = AccessGate::required(
            new_acf_cell(Some(parse_acf(upstream_acf).unwrap())),
            Arc::new(|_| Box::pin(async { ("DEFAULT".to_string(), 1) })),
        );
        assert!(source.set_access_gate(gate).is_ok());
        let (_us, us_addr) = spawn_upstream_source(source);
        let upstream = Arc::new(
            PvaClient::builder()
                .server_addr(us_addr)
                .user("gateway")
                .timeout(FACT_BUDGET)
                .build(),
        );
        let gw = PvaGateway::start(&test_reactor(), gateway_cfg(upstream)).expect("gateway start");
        gw.source().set_acf(Some(parse_acf(refused).unwrap())).await;
        let alice = peer(
            SocketAddr::from(([127, 0, 0, 1], gw.report().tcp_port)),
            "alice",
        );
        let mut session = alice
            .pvput_open("GW:LATE:PV", None)
            .await
            .expect("the put op opens");
        session
            .put(&tagged(0.0, "refused"), &marks("tag"))
            .await
            .expect_err("no rule grants WRITE yet");
        assert_eq!(pv.current(), Some(tagged(42.0, "a")));

        gw.source().set_acf(Some(parse_acf(granted).unwrap())).await;
        session
            .put(&tagged(0.0, "b"), &marks("tag"))
            .await
            .expect("the rule grants it now");
        assert_eq!(
            pv.current(),
            Some(tagged(42.0, "b")),
            "upstream ACF: {upstream_acf}"
        );
    }
}

/// A put of the alarm alone reaches the upstream's put handler as that: the
/// `value` its client did not send arrives unmarked, on an op whose first put
/// was granted and on one a later ACF granted.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_alarm_only_put_reaches_the_upstream_without_a_value() {
    use epics_base_rs::server::access_security::parse_acf;
    const PV: &str = "GW:ALARM:PV";
    let desc = || FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![
            ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
            (
                "alarm".into(),
                FieldDesc::Structure {
                    struct_id: "alarm_t".into(),
                    fields: vec![
                        ("severity".into(), FieldDesc::Scalar(ScalarType::Int)),
                        ("status".into(), FieldDesc::Scalar(ScalarType::Int)),
                        ("message".into(), FieldDesc::Scalar(ScalarType::String)),
                    ]
                    .into(),
                },
            ),
        ]
        .into(),
    };
    let reading = |value: f64, severity: i32, message: &str| {
        let mut alarm = PvStructure::new("alarm_t");
        alarm.set("severity", PvField::Scalar(ScalarValue::Int(severity)));
        alarm.set("status", PvField::Scalar(ScalarValue::Int(0)));
        alarm.set(
            "message",
            PvField::Scalar(ScalarValue::String(message.into())),
        );
        let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
        s.set("value", PvField::Scalar(ScalarValue::Double(value)));
        s.set("alarm", PvField::Structure(alarm));
        PvField::Structure(s)
    };
    let refused = "ASG(DEFAULT) {\n RULE(1, READ)\n}\n";
    let granted = "ASG(DEFAULT) {\n RULE(1, WRITE)\n}\n";

    let pv = SharedPV::new();
    pv.open(desc(), reading(42.0, 0, "")).unwrap();
    let (sent, mut arrived) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    pv.on_put(move |_, put| {
        let marked: Vec<&str> = ["value", "alarm.severity", "alarm.status", "alarm.message"]
            .into_iter()
            .filter(|path| put.is_marked(path))
            .collect();
        let _ = sent.send((marked, put.get_as::<i32>("alarm.severity").ok()));
        Ok(())
    });
    let source = SharedSource::new();
    source.add(PV, pv);
    let (_us, us_addr) = spawn_upstream_source(source);
    let upstream = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw = PvaGateway::start(&test_reactor(), gateway_cfg(upstream)).expect("gateway start");
    let alice = peer(
        SocketAddr::from(([127, 0, 0, 1], gw.report().tcp_port)),
        "alice",
    );
    let mut alarm = epics_pva_rs::proto::BitSet::new();
    for leaf in ["alarm.severity", "alarm.message"] {
        alarm.set(desc().bit_for_path(leaf).unwrap());
    }
    for (severity, opened_under) in [(1, granted), (2, refused)] {
        gw.source()
            .set_acf(Some(parse_acf(opened_under).unwrap()))
            .await;
        let mut session = alice.pvput_open(PV, None).await.expect("the put op opens");
        gw.source().set_acf(Some(parse_acf(granted).unwrap())).await;
        session
            .put(&reading(0.0, severity, "from alice"), &alarm)
            .await
            .expect("the put is granted");
        assert_eq!(
            tokio::time::timeout(FACT_BUDGET, arrived.recv()).await,
            Ok(Some((
                vec!["alarm.severity", "alarm.message"],
                Some(severity)
            ))),
            "opened under {opened_under}"
        );
    }
}

/// An upstream enum with a tag beside it that refuses every read and takes
/// every put, handing on the leaves each one marks.
struct UnreadableUpstream(epics_base_rs::runtime::sync::mpsc::UnboundedSender<Vec<&'static str>>);

impl UnreadableUpstream {
    const PV: &'static str = "GW:UNREADABLE:PV";
    const LEAVES: [&'static str; 3] = ["value.index", "value.choices", "tag"];

    fn desc() -> FieldDesc {
        let value = FieldDesc::Structure {
            struct_id: "enum_t".into(),
            fields: vec![
                ("index".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("choices".into(), FieldDesc::ScalarArray(ScalarType::String)),
            ]
            .into(),
        };
        FieldDesc::Structure {
            struct_id: "test:enum/1.0".into(),
            fields: vec![
                ("value".into(), value),
                ("tag".into(), FieldDesc::Scalar(ScalarType::String)),
            ]
            .into(),
        }
    }
}

impl ChannelSource for UnreadableUpstream {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![Self::PV.into()]
    }
    async fn has_pv(&self, n: &[u8]) -> bool {
        n == Self::PV.as_bytes()
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(Self::desc())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        None
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::failed("a PUT arrives with its marks"))
    }
    async fn put_delta_checked(
        &self,
        _: AccessChecked,
        desc: Arc<FieldDesc>,
        changed: epics_pva_rs::proto::BitSet,
        _: &PvField,
        _: ChannelContext,
    ) -> Result<(), OpError> {
        let covers = |path: &str| {
            let above = path.match_indices('.').map(|(end, _)| &path[..end]);
            changed.get(0)
                || (above.chain([path])).any(|at| changed.get(desc.bit_for_path(at).unwrap()))
        };
        let _ = (self.0).send(
            Self::LEAVES
                .into_iter()
                .filter(|leaf| covers(leaf))
                .collect(),
        );
        Ok(())
    }
    async fn subscribe(
        &self,
        _: &[u8],
    ) -> Option<epics_pva_rs::server_native::MonitorStream<PvField>> {
        None
    }
}

/// Every way a put goes through the gateway writes the leaves its client sent
/// and no other, over an upstream whose value nobody can read to fill in the
/// rest.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_to_an_unreadable_upstream_writes_only_what_its_client_sent() {
    use epics_base_rs::server::access_security::parse_acf;
    const PV: &str = UnreadableUpstream::PV;
    let (sent, mut arrived) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let (_us, us_addr) = spawn_upstream_source(UnreadableUpstream(sent));
    let upstream = PvaClient::builder()
        .server_addr(us_addr)
        .timeout(FACT_BUDGET)
        .build();
    let gw = PvaGateway::start(&test_reactor(), gateway_cfg(Arc::new(upstream))).unwrap();
    let alice = peer(
        SocketAddr::from(([127, 0, 0, 1], gw.report().tcp_port)),
        "alice",
    );
    alice.pvget(PV).await.expect_err("nobody reads this PV");

    let source = gw.source();
    let set_acf = async |right: &str| {
        let acf = format!("ASG(DEFAULT) {{\n RULE(1, {right})\n}}\n");
        source.set_acf(Some(parse_acf(&acf).unwrap())).await;
    };
    let mut index = PvStructure::new("enum_t");
    index.set("index", PvField::Scalar(ScalarValue::Int(2)));
    let mut whole = PvStructure::new("test:enum/1.0");
    whole.set("value", PvField::Structure(index));
    let whole = PvField::Structure(whole);
    let mut index_alone = epics_pva_rs::proto::BitSet::new();
    index_alone.set(
        UnreadableUpstream::desc()
            .bit_for_path("value.index")
            .unwrap(),
    );

    let mut arrives = async |way: &str| {
        assert_eq!(
            tokio::time::timeout(FACT_BUDGET, arrived.recv()).await,
            Ok(Some(vec!["value.index"])),
            "{way}"
        );
    };
    for opened_with in ["WRITE", "READ"] {
        set_acf(opened_with).await;
        let mut op = alice.pvput_open(PV, None).await.expect("the put op opens");
        set_acf("WRITE").await;
        op.put(&whole, &index_alone).await.expect("a put on an op");
        arrives(&format!("a put on an op opened with {opened_with}")).await;
    }
    let ctx = alice_with(None);
    let checked = (source.access())
        .check(PV, &ctx.creds.host, "alice", &ctx.creds.method, "")
        .await;
    let put = source.put_value_checked(checked, whole.clone(), ctx);
    put.await.expect("a one-shot put of alice");
    arrives("a one-shot put of alice").await;
    let put = source.put_value(PV.as_bytes(), whole);
    put.await.expect("a one-shot put of nobody");
    arrives("a one-shot put of nobody").await;
}

/// A gateway source whose own upstream user is `gateway`, over an upstream
/// serving [`IDENTITY_PV`] with `acf`; the PV takes a PUT and answers an RPC.
async fn source_of_user_gateway(acf: Option<&str>) -> (PvaServer, SharedPV, GatewayChannelSource) {
    use epics_base_rs::server::access_security::{AccessGate, new_acf_cell, parse_acf};
    let pv = SharedPV::build_mailbox();
    pv.open(nt_double_desc(), nt_double_value(0.0)).unwrap();
    pv.on_rpc(|_, desc, value| Ok::<_, String>((desc, value)));
    let upstream = SharedSource::new();
    upstream.add(IDENTITY_PV, pv.clone());
    if let Some(acf) = acf {
        let gate = AccessGate::required(
            new_acf_cell(Some(parse_acf(acf).unwrap())),
            Arc::new(|_| Box::pin(async { ("DEFAULT".to_string(), 1) })),
        );
        assert!(upstream.set_access_gate(gate).is_ok());
    }
    let (us, us_addr) = spawn_upstream_source(upstream);
    let client = PvaClient::builder()
        .server_addr(us_addr)
        .user("gateway")
        .timeout(FACT_BUDGET)
        .build();
    let cache = ChannelCache::new(
        test_reactor(),
        Arc::new(client),
        Period::new(FACT_BUDGET).unwrap(),
    );
    (us, pv, GatewayChannelSource::new(cache))
}

const IDENTITY_PV: &str = "GW:IDENTITY:PV";

async fn checked_for(source: &GatewayChannelSource, ctx: &ChannelContext) -> AccessChecked {
    let creds = &ctx.creds;
    source
        .access()
        .check(IDENTITY_PV, &creds.host, &creds.account, &creds.method, "")
        .await
}

/// What a peer without an account of its own, or a call without a peer,
/// puts or calls goes upstream as `anonymous`: an upstream that grants the
/// right to the gateway's user alone refuses it, and one without an ACF takes
/// it. The upstream asks READ for an RPC, so that needs an ACF of its own.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_anonymous_put_or_rpc_goes_upstream_without_the_gateways_rights() {
    let gateway_writes = "UAG(gw) {gateway}\n\
                          ASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE) { UAG(gw) }\n}\n";
    let gateway_only = "UAG(gw) {gateway}\nASG(DEFAULT) {\n RULE(1, WRITE) { UAG(gw) }\n}\n";
    for (acf, puts, rpcs) in [
        (Some(gateway_writes), false, true),
        (Some(gateway_only), false, false),
        (None, true, true),
    ] {
        let (us, pv, source) = source_of_user_gateway(acf).await;
        let name = IDENTITY_PV.as_bytes();
        let mut next = 0.0;
        let mut value = || {
            next += 1.0;
            nt_double_value(next)
        };
        let mut outcomes: Vec<(String, bool, bool)> = Vec::new();

        let sent = value();
        let put = source.put_value(name, sent.clone()).await.is_ok();
        assert_eq!(pv.current() == Some(sent), put, "ACF {acf:?}: put, no peer");
        outcomes.push(("put, no peer".into(), put, puts));
        let rpc = source.rpc(name, nt_double_desc(), value()).await.is_ok();
        outcomes.push(("rpc, no peer".into(), rpc, rpcs));

        for (account, method) in [("anonymous", "anonymous"), ("", "anonymous"), ("", "ca")] {
            let who = format!("{account:?} by {method}");
            let ctx = ctx_from("127.0.0.1:1234", account, method);
            let checked = checked_for(&source, &ctx).await;

            let sent = value();
            let put = source
                .put_value_checked(checked.clone(), sent.clone(), ctx.clone())
                .await
                .is_ok();
            assert_eq!(pv.current() == Some(sent), put, "ACF {acf:?}: put, {who}");
            outcomes.push((format!("put, {who}"), put, puts));

            let sent = value();
            let op = source
                .open_put(checked.clone(), Arc::new(nt_double_desc()), ctx.clone())
                .await;
            let put = match op {
                Ok(sink) => sink
                    .expect("the gateway has no ACF, so the peer gets an op")
                    .put(checked.clone(), whole(), &sent, ctx.clone())
                    .await
                    .is_ok(),
                Err(_) => false,
            };
            assert_eq!(pv.current() == Some(sent), put, "ACF {acf:?}: op, {who}");
            outcomes.push((format!("put op, {who}"), put, puts));

            let rpc = source
                .rpc_checked(checked, nt_double_desc(), value(), ctx)
                .await
                .is_ok();
            outcomes.push((format!("rpc, {who}"), rpc, rpcs));
        }
        assert!(
            outcomes.iter().all(|(_, taken, due)| taken == due),
            "ACF {acf:?}, (what, taken, must be): {outcomes:?}"
        );
        let accounts = upstream_accounts(&us);
        assert!(
            accounts
                .iter()
                .all(|(account, method, ..)| account == "anonymous" && method == "anonymous"),
            "ACF {acf:?}: {accounts:?}"
        );
        assert_eq!(accounts.len(), 1, "anonymous peers share one connection");
    }
}

/// Over the wire: a client that logs in at the gateway as `anonymous` puts
/// and calls upstream as `anonymous`, and what it reads the gateway reads on
/// its own connection.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_anonymous_client_reaches_the_upstream_as_anonymous() {
    let gateway_writes = "UAG(gw) {gateway}\n\
                          ASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE) { UAG(gw) }\n}\n";
    for (acf, written) in [(Some(gateway_writes), 0.0), (None, 5.0)] {
        let (us, pv, source) = source_of_user_gateway(acf).await;
        let (_gw, gw_addr) = spawn_upstream_source(source);
        let client = PvaClient::builder()
            .server_addr(gw_addr)
            .timeout(FACT_BUDGET)
            .build()
            .with_anonymous_identity(epics_pva_rs::client::AssertedIdentity {
                downstream_method: "anonymous".into(),
                downstream_authority: String::new(),
            });

        client.pvget(IDENTITY_PV).await.expect("READ is granted");
        let logins = || {
            let mut logins: Vec<(String, String)> = upstream_accounts(&us)
                .into_iter()
                .map(|(account, method, ..)| (account, method))
                .collect();
            logins.sort();
            logins
        };
        let gateways = ("gateway".to_string(), "ca".to_string());
        assert_eq!(logins(), std::slice::from_ref(&gateways), "ACF {acf:?}");

        let put = client.pvput(IDENTITY_PV, "5").await;
        assert_eq!(put.is_ok(), acf.is_none(), "ACF {acf:?}: {put:?}");
        let value = pv.current();
        assert_eq!(value, Some(nt_double_value(written)), "ACF {acf:?}");
        client
            .pvrpc(IDENTITY_PV, &nt_double_desc(), &nt_double_value(1.0))
            .await
            .expect("the upstream asks READ for an RPC");
        let anonymous = ("anonymous".to_string(), "anonymous".to_string());
        assert_eq!(logins(), [anonymous, gateways], "ACF {acf:?}");
    }
}

/// The changed bitset marking a whole value.
fn whole() -> epics_pva_rs::proto::BitSet {
    let mut changed = epics_pva_rs::proto::BitSet::new();
    changed.set(0);
    changed
}

/// A peer that logs in as another user on its open connection puts as that
/// user on an op it opened before: the upstream grants WRITE to alice alone.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_op_puts_as_the_user_its_peer_is_logged_in_as() {
    let alice_only = "UAG(ops) {alice}\n\
                      ASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE) { UAG(ops) }\n}\n";
    let (_us, pv, source) = source_of_user_gateway(Some(alice_only)).await;
    let alice = ctx_from("127.0.0.1:1234", "alice", "ca");
    let mut op = source
        .open_put(
            checked_for(&source, &alice).await,
            Arc::new(nt_double_desc()),
            alice.clone(),
        )
        .await
        .expect("alice's op opens")
        .expect("the gateway has no ACF, so alice gets an op");
    let mut put = async |ctx: &ChannelContext, v: f64| {
        let checked = checked_for(&source, ctx).await;
        op.put(checked, whole(), &nt_double_value(v), ctx.clone())
            .await
    };

    put(&alice, 1.0).await.expect("alice may write");
    for (account, method) in [("bob", "ca"), ("", "anonymous")] {
        let other = ctx_from("127.0.0.1:1234", account, method);
        put(&other, 2.0)
            .await
            .expect_err("the upstream grants this user no WRITE");
        assert_eq!(pv.current(), Some(nt_double_value(1.0)), "{account:?}");
    }
    put(&alice, 3.0).await.expect("alice, logged in again, may");
    assert_eq!(pv.current(), Some(nt_double_value(3.0)));
}

/// Every PUT on a put op through an audited gateway records its row.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_session_audits_every_put() {
    let events = Arc::new(std::sync::Mutex::new(Vec::new()));
    let sink = {
        let events = events.clone();
        epics_bridge_rs::pva_gateway::ClosureAudit(move |ev| events.lock().unwrap().push(ev))
    };
    let (_us, _us_pv, _gw, gw_addr, _dir) =
        tagged_gateway("GW:AUD:PV", None, Some(Arc::new(sink))).await;
    let alice = peer(gw_addr, "alice");
    let mut session = alice
        .pvput_open("GW:AUD:PV", None)
        .await
        .expect("put op opens");
    for tag in ["x", "y"] {
        session
            .put(&tagged(0.0, tag), &marks("tag"))
            .await
            .expect("PUT");
    }
    let rows: Vec<(String, String, bool)> = events
        .lock()
        .unwrap()
        .iter()
        .filter(|ev| matches!(ev.event, epics_bridge_rs::pva_gateway::AuditEventKind::Put))
        .map(|ev| (ev.pv.clone(), ev.user.clone(), ev.error.is_empty()))
        .collect();
    assert_eq!(
        rows,
        [
            ("GW:AUD:PV".to_string(), "alice".to_string(), true),
            ("GW:AUD:PV".to_string(), "alice".to_string(), true),
        ]
    );
}

/// Regression: an ACL deny list installed on the gateway
/// config must short-circuit a denied PV name before it reaches the
/// upstream — `has_pv` / GET return "not found" at the `AclLayer`.
/// Pre-fix the `AclLayer` was never inserted, so the deny list was
/// silently inert.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn critical1_acl_layer_denies_pv() {
    let (_us, us_addr, _pv) = spawn_upstream("SECRET:PV", 3.0);
    let upstream = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let mut cfg = gateway_cfg(upstream);
    cfg.acl = Some(
        epics_bridge_rs::pva_gateway::AclConfig::default()
            .deny_regex(r"SECRET:.*")
            .unwrap(),
    );
    let gw = PvaGateway::start(&test_reactor(), cfg).expect("acl gateway start");

    let ds = gw.client_config();
    // absence-window: the ACL-denied PV must not resolve through the gateway.
    let result = tokio::time::timeout(Duration::from_secs(3), ds.pvget_full("SECRET:PV")).await;
    match result {
        Ok(Ok(snap)) => panic!("ACL-denied PV must not resolve: got {:?}", snap.value),
        Ok(Err(_)) | Err(_) => { /* denied / timed out — correct */ }
    }
}

/// Regression: an audit sink installed on the gateway
/// config receives a PUT audit event. The gateway is also `read_only`
/// here, which exercises layer ORDERING: `Audit` is outermost, so it
/// records the PUT even though the inner `ReadOnly` layer rejected it
/// — the event lands as `Denied`. Pre-fix the `AuditLayer` was never
/// inserted, so the PUT audit trail was silently empty.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn critical1_audit_layer_records_put() {
    use epics_bridge_rs::pva_gateway::{AuditEventKind, AuditResult, ClosureAudit};

    let (_us, us_addr, _pv) = spawn_upstream("GW:AUDIT:PV", 0.0);
    let upstream = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );

    let events: Arc<std::sync::Mutex<Vec<(String, AuditEventKind, AuditResult)>>> =
        Arc::new(std::sync::Mutex::new(Vec::new()));
    let sink_events = events.clone();
    let mut cfg = gateway_cfg(upstream);
    cfg.read_only = true;
    cfg.audit = Some(Arc::new(ClosureAudit(move |ev| {
        sink_events
            .lock()
            .unwrap()
            .push((ev.pv, ev.event, ev.result));
    })));
    let gw = PvaGateway::start(&test_reactor(), cfg).expect("audit gateway start");

    let ds = client_of(gw.report());
    // PUT is rejected by the inner ReadOnly layer; the outer Audit
    // layer must still record it.
    let _ = ds.pvput("GW:AUDIT:PV", "12").await;

    let recorded = events.lock().unwrap();
    assert!(
        recorded.iter().any(|(pv, kind, res)| pv == "GW:AUDIT:PV"
            && *kind == AuditEventKind::Put
            && *res == AuditResult::Denied),
        "Audit layer (outermost) must record the ReadOnly-denied PUT \
         for GW:AUDIT:PV as Denied; got {recorded:?}"
    );
}

/// typed PUT pass-through. Pre-fix the gateway re-encoded every
/// upstream PUT through `pvfield_to_pvput_string`; the function recursed
/// into the "value" sub-field and joined String array elements with spaces
/// before passing to `pvput`, which splits on commas —
/// so `value: ["hello world", "foo bar"]` became `value: ["hello world foo bar"]`
/// (1 element instead of 2). After fix the gateway calls `pvput_pv_field`
/// (typed), forwarding the PvField as-is.
///
/// Upstream parity: pvxs/src/clientget.cpp:305 — `to_wire_valid(R, temp)`
/// (no string encoding in the pvxs PUT path).
///
/// Fails on main: `pvfield_to_pvput_string` recurses to "value", space-joins
/// the array → `pvput` → `build_put_value` splits on commas → 1 element stored.
/// Passes after fix: `pvput_pv_field` sends the typed structure intact.
///
/// Calls `GatewayChannelSource::put_value` directly to avoid the
/// per-credential upstream-client routing issue: when the downstream
/// client sends "ca" auth with a non-empty OS username, `upstream_client_for`
/// creates a new client without `server_addr`, which falls through to
/// `Resolver::Search` and times out against the isolated test server.
/// Testing via the source directly stays on the shared cache client
/// (Direct resolver → always works) and still exercises the exact
/// `put_value` code path.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn br_r6_gateway_typed_put_passthrough() {
    // Upstream: a structure with a "value: String[]" sub-field.
    // request_to_mask succeeds for field(value) on this shape (server
    // finds the "value" entry), so the upstream monitor starts cleanly.
    // A plain SharedPV::new() rejects writes ("PUT not supported by this
    // PV", PutPolicy::Reject — pvxs has no implicit-writable SharedPV);
    // the gateway PUT must land in the upstream for the passthrough to be
    // observable, so the simulated upstream IOC is a writable mailbox.
    let pv = SharedPV::build_mailbox();
    let desc = FieldDesc::Structure {
        struct_id: "test:strarray/1.0".to_string(),
        fields: vec![(
            "value".to_string(),
            FieldDesc::ScalarArray(ScalarType::String),
        )]
        .into(),
    };
    let initial = PvField::Structure({
        let mut s = PvStructure::new("test:strarray/1.0");
        s.set(
            "value",
            PvField::ScalarArray(vec![ScalarValue::String("init".into())]),
        );
        s
    });
    pv.open(desc, initial).unwrap();
    let source = SharedSource::new();
    source.add("BR:R6:PV", pv.clone());

    let us_cfg = PvaServerConfig::isolated();
    let us = PvaServer::start(Arc::new(source), us_cfg).expect("upstream start");
    let us_addr = us.tcp_addr();

    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    // Use GatewayChannelSource directly — same put_value code path, no
    // downstream auth layer that would route to a per-credential client.
    let cache = ChannelCache::new(
        test_reactor(),
        upstream_client,
        Period::new(Duration::from_secs(60)).unwrap(),
    );
    let mut src = GatewayChannelSource::new(cache);
    src.connect_timeout = FACT_BUDGET;

    // Two strings with spaces: pvfield_to_pvput_string (main) recurses into
    // "value", joins with spaces → "hello world foo bar", then pvput's
    // comma-split yields 1 element. pvput_pv_field (fix) preserves both.
    let put_value = PvField::Structure({
        let mut s = PvStructure::new("test:strarray/1.0");
        s.set(
            "value",
            PvField::ScalarArray(vec![
                ScalarValue::String("hello world".into()),
                ScalarValue::String("foo bar".into()),
            ]),
        );
        s
    });
    src.put_value(b"BR:R6:PV", put_value)
        .await
        .expect("typed structure PUT through gateway source must succeed");

    let stored = pv.current().expect("upstream PV must have a current value");
    // Decode the string array from whatever PvField variant the server
    // stores. The server decodes wire bytes into ScalarArrayTyped (Arc-backed);
    // ScalarArray (Vec-backed) is the client-side construction form.
    let stored_strs: Option<Vec<String>> = match stored {
        PvField::Structure(ref s) => match s.get_field("value") {
            Some(PvField::ScalarArrayTyped(TypedScalarArray::String(arr))) => {
                Some(arr.iter().map(|s| s.to_string()).collect())
            }
            Some(PvField::ScalarArray(vals)) => Some(
                vals.iter()
                    .filter_map(|v| {
                        if let ScalarValue::String(s) = v {
                            Some(s.to_string())
                        } else {
                            None
                        }
                    })
                    .collect(),
            ),
            other => panic!("unexpected value shape in structure: {other:?}"),
        },
        other => panic!("unexpected top-level PvField: {other:?}"),
    };
    assert_eq!(
        stored_strs,
        Some(vec!["hello world".to_string(), "foo bar".to_string()]),
        "upstream must hold both array elements intact \
         (pre-fix space-join collapses to 1 element)",
    );
}

/// `is_writable` must proxy the UPSTREAM channel's connection state, not the
/// gateway's local monitor-cache presence. pva2pva
/// `GWChannel::getAccessRights` delegates to the connected upstream channel
/// (p2pApp/channel.cpp:92-96), so a connectable PV is "writable" even before
/// any prior op populated the cache — the pre-fix peek-only impl returned
/// `false` here. A PV the gateway cannot connect to is not writable.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn gateway_is_writable_proxies_upstream_connection_not_cache_presence() {
    let (_us_server, us_addr, _us_pv) = spawn_upstream("GW:WR:PV", 1.0);
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let cache = ChannelCache::new(
        test_reactor(),
        upstream_client,
        Period::new(Duration::from_secs(60)).unwrap(),
    );
    let mut src = GatewayChannelSource::new(cache);
    src.connect_timeout = FACT_BUDGET;

    // Connectable upstream PV → writable, WITHOUT any prior op having cached a
    // monitor. The pre-fix `self.cache.peek(name).is_some()` returned false on
    // this cold-cache probe; the connection-state proxy returns true.
    assert!(
        src.is_writable(b"GW:WR:PV").await,
        "is_writable must proxy the connectable upstream channel (cold cache)"
    );

    // A PV no upstream serves cannot be connected, so it is not writable — the
    // probe fails within `connect_timeout` rather than reporting a stale flag.
    src.connect_timeout = Duration::from_millis(400);
    assert!(
        !src.is_writable(b"GW:NOSUCH:PV").await,
        "is_writable must be false for a PV the gateway cannot connect to"
    );
}

/// typed-subscribe fallback delivers live updates.
///
/// `GatewayChannelSource::subscribe` routes through `subscribe_inner`
/// which bridges a `broadcast::Receiver<PvField>` (from `entry.subscribe()`)
/// to an mpsc channel. Pre-fix the typed broadcast sender `tx_inner` was
/// dropped before the `pvmonitor_raw_frames_handle` callback ran
/// (`let _ = tx_inner; // typed broadcast retired in raw path`), so
/// `bcast_rx.recv()` blocked forever — no decoded update ever reached the
/// subscriber. Downstream monitors using a pvRequest that forces the
/// decoded fallback (masked fields, pipelined, filtered, or
/// EPICS_PVA_GW_RAW_FRAMES=NO) received nothing.
///
/// Fails on main: `tx_inner` dropped → second value never sent → timeout.
/// Passes after fix: `tx_inner` moves into callback, `tx_inner.send(val)`
/// fires after each decoded event → update reaches the subscriber.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn br_r41_typed_subscribe_delivers_updates() {
    // Upstream: Structure { value: Double } — field(value) pvRequest
    // succeeds for this shape, so the upstream monitor starts cleanly.
    let pv = SharedPV::new();
    let desc = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![("value".to_string(), FieldDesc::Scalar(ScalarType::Double))].into(),
    };
    let initial = PvField::Structure({
        let mut s = PvStructure::new("");
        s.set("value", PvField::Scalar(ScalarValue::Double(1.0)));
        s
    });
    pv.open(desc, initial).unwrap();
    let source = SharedSource::new();
    source.add("BR:R41:PV", pv.clone());

    let us_cfg = PvaServerConfig::isolated();
    let us = PvaServer::start(Arc::new(source), us_cfg).expect("upstream start");
    let us_addr = us.tcp_addr();

    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let cache = ChannelCache::new(
        test_reactor(),
        upstream_client,
        Period::new(Duration::from_secs(60)).unwrap(),
    );
    let mut src = GatewayChannelSource::new(cache);
    src.connect_timeout = FACT_BUDGET;

    // subscribe() routes through subscribe_inner → typed broadcast
    // fallback path. Under the single-seed contract this ctx-less stream
    // is UPDATES-ONLY: the connect-time snapshot is delivered via
    // subscribe_seeded's seed (emitted by the native server), never
    // replayed into the stream. This test exercises the legacy stream
    // directly, so 1.0 is NOT delivered here — the regression guarded is
    // that live UPDATES flow through the typed broadcast.
    let mut rx = src
        .subscribe(b"BR:R41:PV")
        .await
        .expect("subscribe must return Some for a known PV");

    // Post an update upstream; the monitor callback fires, apply_monitor_event
    // decodes it, and (after fix) tx_inner sends it to the typed broadcast.
    let update_val = PvField::Structure({
        let mut s = PvStructure::new("");
        s.set("value", PvField::Scalar(ScalarValue::Double(42.0)));
        s
    });
    pv.try_post(update_val);

    // Drain until 42.0 arrives. The updates-only stream
    // carries no connect-time 1.0, so 42.0 is the first (and only) item.
    // Pre-fix: tx_inner was dropped → broadcast permanently empty → this
    // loop times out.
    let deadline = epics_base_rs::runtime::task::deadline_from_now(FACT_BUDGET);
    let update = loop {
        let remaining = deadline.saturating_duration_since(tokio::time::Instant::now());
        let v = tokio::time::timeout(remaining, rx.recv())
            .await
            .expect("update must arrive (pre-fix tx_inner dropped → blocks forever)")
            .expect("channel must be open");
        if scalar_double(&v) == Some(42.0) {
            break v;
        }
    };
    assert_eq!(
        scalar_double(&update),
        Some(42.0),
        "typed subscribe must deliver the post-initial update",
    );
}

/// Regression: a downstream monitor forced onto the DECODED path
/// (pipelined / field-masked / filtered) must receive the same
/// subscription-boundary (MONITOR FINISH) on an upstream descriptor change
/// as a raw-path-eligible monitor — it must NOT keep serving values under
/// its stale INIT descriptor.
///
/// Pre-fix the gateway carried the type-change / end-of-stream boundary only
/// on the RAW path (a `type_changed` raw event, the end-of-stream boundary
/// posted to raw subscribers alone). A downstream monitor that negotiated a
/// pipeline window (or a field projection / server-side filter) is served by
/// the gateway's DECODED path (`subscribe_seeded` → `MonitorUpdate` stream),
/// which carried bare values with no boundary marker — so the boundary was
/// invisible to it. Post-fix the fan-out's boundary goes to BOTH paths and
/// the decoded server loop turns the `MonitorUpdate::type_change()` into
/// MONITOR FINISH before encoding any value under the stale descriptor.
///
/// Upstream parity: pva2pva stops a monitor on a new upstream type
/// (`moncache.cpp:56-83`) and passes an upstream end-of-stream on as
/// downstream *unlisten* (`moncache.cpp:212-235`); pvxs treats reconnect / type-change
/// as a subscription boundary (`ioc/pvalink_channel.cpp:342-351 onTypeChange()`).
///
/// Topology: two downstream clients on the SAME gateway PV. The raw-vs-
/// decoded split is driven entirely by the pvRequest's pipeline option,
/// because every high-level client monitor builds `MonitorFlow` from it:
///   * `field(value)` — no pipeline option ⟹ `MonitorFlow.pipeline == false`
///     ⟹ the server negotiates no credit window ⟹ `window.is_none()` and
///     (full mask, no filter) ⟹ `raw_path_eligible` ⟹ gateway serves it via
///     the RAW fanout (`subscribe_raw_seeded`).
///   * `record[pipeline=true,queueSize=4]` — `pipeline == true` ⟹
///     `window.is_some()` defeats the raw-path gate ⟹ DECODED path
///     (`subscribe_seeded`, the `MonitorUpdate` stream this finding fixes).
/// After the upstream SharedPV is closed (descriptor change: old descriptor
/// revoked), BOTH `pvmonitor_events` tasks must observe
/// `MonitorEvent::Finished` and complete. Pre-fix the pipelined one never
/// gets a boundary on the decoded stream and hangs until this test's timeout.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn br_99_decoded_monitor_gets_finish_on_upstream_descriptor_change() {
    use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
    use epics_pva_rs::pv_request::PvRequestExpr;

    let (_us_server, us_addr, us_pv) = spawn_upstream("GW:BR99:PV", 1.0);
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw =
        PvaGateway::start(&test_reactor(), gateway_cfg(upstream_client)).expect("gateway start");

    let c_raw = gw.client_config();
    let c_pipe = gw.client_config();

    // Each monitor signals once it observes a subscription boundary
    // (`Finished`, or `Disconnected` as a fallback boundary shape).
    let (fin_raw_tx, mut fin_raw_rx) = epics_base_rs::runtime::sync::mpsc::channel::<()>(1);
    let (fin_pipe_tx, mut fin_pipe_rx) = epics_base_rs::runtime::sync::mpsc::channel::<()>(1);
    let seen_raw = Arc::new(std::sync::Mutex::new(Vec::<f64>::new()));
    let seen_pipe = Arc::new(std::sync::Mutex::new(Vec::<f64>::new()));
    let (raw_cb, pipe_cb) = (seen_raw.clone(), seen_pipe.clone());

    // pvxs default mask: maskConnected=true, maskDisconnected=false — so
    // both Finished and Disconnected reach the callback.
    let mask = MonitorEventMask::default();

    // Monitor #1: RAW-path eligible — `field(value)` is the full mask for
    // this single-field PV and carries no pipeline option, so the server
    // negotiates no credit window and routes it onto the raw fanout.
    let raw_req = PvRequestExpr::parse("field(value)").expect("parse pvRequest");
    let h_raw = tokio::spawn(async move {
        let _ = c_raw
            .pvmonitor_events("GW:BR99:PV", Some(&raw_req), mask, move |ev| {
                if let MonitorEvent::Data { value, .. } = &ev
                    && let Some(d) = scalar_double(value)
                {
                    raw_cb.lock().unwrap().push(d);
                }
                if matches!(ev, MonitorEvent::Finished | MonitorEvent::Disconnected) {
                    let _ = fin_raw_tx.try_send(());
                }
            })
            .await;
    });

    // Monitor #2: pipelined → DECODED path. `window.is_some()` makes
    // `raw_path_eligible` false in the native server, so this monitor is
    // served from the gateway's decoded `MonitorUpdate` stream.
    let pipe_req =
        PvRequestExpr::parse("record[pipeline=true,queueSize=4]").expect("parse pvRequest");
    let h_pipe = tokio::spawn(async move {
        let _ = c_pipe
            .pvmonitor_events("GW:BR99:PV", Some(&pipe_req), mask, move |ev| {
                if let MonitorEvent::Data { value, .. } = &ev
                    && let Some(d) = scalar_double(value)
                {
                    pipe_cb.lock().unwrap().push(d);
                }
                if matches!(ev, MonitorEvent::Finished | MonitorEvent::Disconnected) {
                    let _ = fin_pipe_tx.try_send(());
                }
            })
            .await;
    });

    // Both subscriptions take the seed (1.0) and the update through the
    // gateway's shared upstream monitor.
    let took = |seen: &std::sync::Mutex<Vec<f64>>, v: f64| seen.lock().unwrap().contains(&v);
    wait_until("both monitors take the seed", || {
        took(&seen_raw, 1.0) && took(&seen_pipe, 1.0)
    })
    .await;
    us_pv.try_post(nt_double_value(2.0));
    wait_until("both monitors take the update", || {
        took(&seen_raw, 2.0) && took(&seen_pipe, 2.0)
    })
    .await;

    // Upstream descriptor change: close() revokes the descriptor and drops
    // all subscribers. The upstream server sends MONITOR FINISH to the
    // gateway's upstream client; the gateway's upstream subscription ends and
    // `Fanout::end` sends the boundary on BOTH fanout streams.
    us_pv.close();

    // BOTH monitors must observe the boundary within the timeout. Pre-fix
    // the pipelined (decoded) monitor never does → its recv times out.
    tokio::time::timeout(FACT_BUDGET, fin_raw_rx.recv())
        .await
        .expect(
            "raw-path monitor must observe a boundary on upstream descriptor change (timed out)",
        )
        .expect("raw-path monitor boundary channel must not close empty");
    tokio::time::timeout(FACT_BUDGET, fin_pipe_rx.recv())
        .await
        .expect("decoded/pipelined monitor must observe a boundary on upstream descriptor change (pre-fix this hangs)")
        .expect("decoded/pipelined monitor boundary channel must not close empty");

    h_raw.abort();
    h_pipe.abort();
}

/// §12.10: a PLAIN upstream loss — the IOC dies, nothing is closed
/// gracefully — reaches the downstream monitor as a disconnect, its channel's
/// close, and revokes the gateway's cached value, so no later subscriber is
/// seeded with the dead IOC's value at NoAlarm. It ends no monitor: a MONITOR
/// FINISH would end it for good (see
/// `every_monitor_resumes_after_an_upstream_restart`).
///
/// The client's raw-frames handle re-subscribes INTERNALLY on
/// `MonitorEnd::ConnectionLost`, so on a plain loss it never returns; the
/// revocation comes from the handle's `MonitorConnEvent` stream. Unlike
/// `br_99_...` above, whose `SharedPV::close()` is a clean MONITOR FINISH that
/// does end the handle, only a plain circuit loss (`drop(server)`) shows it.
///
/// Proven by mutation: with the `conn_cb` wiring in
/// `channel_cache::spawn_upstream_monitor` removed, the cached value outlives
/// the upstream and this times out.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn gw_plain_upstream_loss_revokes_the_cached_value() {
    use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
    use epics_pva_rs::pv_request::PvRequestExpr;

    let (us_server, us_addr, us_pv) = spawn_upstream("GW:LOSS:PV", 1.0);
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw =
        PvaGateway::start(&test_reactor(), gateway_cfg(upstream_client)).expect("gateway start");
    let c = gw.client_config();

    let (left_tx, mut left_rx) = epics_base_rs::runtime::sync::mpsc::channel::<MonitorEvent>(1);
    let seen = Arc::new(std::sync::Mutex::new(Vec::<f64>::new()));
    let seen_cb = seen.clone();
    // `field(value)` is the full mask for this single-field PV and carries no
    // pipeline option, so the downstream monitor is raw-path eligible and is
    // served straight off the gateway's raw fanout.
    let req = PvRequestExpr::parse("field(value)").expect("parse pvRequest");
    let mon = tokio::spawn(async move {
        let _ = c
            .pvmonitor_events(
                "GW:LOSS:PV",
                Some(&req),
                MonitorEventMask::default(),
                move |ev| {
                    if let MonitorEvent::Data { value, .. } = &ev
                        && let Some(d) = scalar_double(value)
                    {
                        seen_cb.lock().unwrap().push(d);
                    }
                    if matches!(ev, MonitorEvent::Finished | MonitorEvent::Disconnected) {
                        let _ = left_tx.try_send(ev);
                    }
                },
            )
            .await;
    });

    // The downstream monitor takes the seed and an update through the
    // gateway's shared upstream monitor, whose snapshot is then cached.
    wait_until("the monitor takes the seed", || {
        seen.lock().unwrap().contains(&1.0)
    })
    .await;
    us_pv.try_post(nt_double_value(2.0));
    wait_until("the monitor takes the update", || {
        seen.lock().unwrap().contains(&2.0)
    })
    .await;

    // PLAIN upstream loss: the server value is dropped, which aborts its
    // listeners and interrupts every connection. No MONITOR FINISH, no
    // descriptor revocation — just a dead circuit. The gateway's upstream
    // subscription takes `MonitorEnd::ConnectionLost` and RE-SUBSCRIBES; its
    // handle does not return.
    drop(us_server);

    let left = tokio::time::timeout(FACT_BUDGET, left_rx.recv())
        .await
        .expect("a plain upstream loss must reach the downstream monitor")
        .expect("the event channel must not close empty");
    assert!(
        matches!(left, MonitorEvent::Disconnected),
        "a plain upstream loss ended the downstream monitor: {left:?}"
    );
    let deadline = epics_base_rs::runtime::task::deadline_from_now(FACT_BUDGET);
    while let Some(entry) = gw.cache().peek("GW:LOSS:PV").await
        && entry.snapshot().is_some()
    {
        assert!(
            tokio::time::Instant::now() < deadline,
            "the gateway still caches the lost upstream's value"
        );
        tokio::time::sleep(Duration::from_millis(20)).await;
    }

    mon.abort();
}

/// Every downstream monitor resumes on an upstream that restarts. A lost
/// upstream reaches a downstream monitor only as its channel's close, on
/// which the client re-creates the monitor; p4p masks its upstream monitor's
/// disconnect for that reason (`pvxs_gw.cpp:692`, closing at `:111-123`).
/// A MONITOR FINISH puts a pvxs subscription in `Done`
/// (`clientmon.cpp:743-744`), which a later disconnect leaves there
/// (`:399-401`). Many monitors on several workers, because each one's FINISH
/// went out on its own task while the channel close waited on its
/// connection's.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn every_monitor_resumes_after_an_upstream_restart() {
    const N: usize = 32;
    let names: Vec<String> = (0..N).map(|i| format!("GW:RESUME:{i}")).collect();
    let serve = |config: PvaServerConfig, value: f64| {
        let source = SharedSource::new();
        for name in &names {
            let pv = SharedPV::new();
            pv.open(nt_double_desc(), nt_double_value(value)).unwrap();
            source.add(name.as_str(), pv);
        }
        PvaServer::start(Arc::new(source), config).expect("upstream starts")
    };
    let held = named_port::HeldPort::tcp();
    let on_held = || PvaServerConfig {
        tcp_port: held.port,
        ..PvaServerConfig::isolated()
    };
    let us = serve(on_held(), 1.0);
    let us_addr = us.tcp_addr();
    assert_eq!(
        us_addr.port(),
        held.port,
        "a program bound the lease by name"
    );
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw =
        PvaGateway::start(&test_reactor(), gateway_cfg(upstream_client)).expect("gateway start");
    let client = Arc::new(gw.client_config());

    let seen = Arc::new(std::sync::Mutex::new(vec![Vec::<f64>::new(); N]));
    let finished = Arc::new(std::sync::Mutex::new(Vec::<String>::new()));
    let monitors: Vec<_> = names
        .iter()
        .enumerate()
        .map(|(i, name)| {
            let (client, name) = (client.clone(), name.clone());
            let (seen, finished) = (seen.clone(), finished.clone());
            tokio::spawn(async move {
                let cb_name = name.clone();
                let _ =
                    client
                        .pvmonitor_events(&name, None, MonitorEventMask::default(), move |ev| {
                            match &ev {
                                MonitorEvent::Data { value, .. } => {
                                    if let Some(d) = scalar_double(value) {
                                        seen.lock().unwrap()[i].push(d);
                                    }
                                }
                                MonitorEvent::Finished => {
                                    finished.lock().unwrap().push(cb_name.clone())
                                }
                                _ => {}
                            }
                        })
                        .await;
            })
        })
        .collect();
    let every_monitor_took = |v: f64| seen.lock().unwrap().iter().all(|s| s.contains(&v));
    wait_until("every monitor takes its seed", || every_monitor_took(1.0)).await;
    // Which reaches a client first, a FINISH or the close, is a race; the
    // stream the gateway source serves a monitor shows the FINISH every time.
    let mut stream = gw
        .source()
        .subscribe_raw(names[0].as_bytes())
        .await
        .expect("the gateway source serves a monitor");

    end_upstream(us).await;
    let us = serve(on_held(), 2.0);
    assert_eq!(us.tcp_addr(), us_addr, "the restarted upstream moved");

    let first = tokio::time::timeout(FACT_BUDGET, stream.recv())
        .await
        .expect("the restarted upstream's first update reaches the stream")
        .expect("the stream stays open");
    assert!(
        !first.type_changed,
        "an upstream restart ended the gateway's monitor stream"
    );
    let deadline = epics_base_rs::runtime::task::deadline_from_now(FACT_BUDGET);
    while !every_monitor_took(2.0) {
        let finished = finished.lock().unwrap().clone();
        assert!(
            finished.is_empty(),
            "an upstream restart ended these downstream monitors: {finished:?}"
        );
        let stuck = seen
            .lock()
            .unwrap()
            .iter()
            .filter(|s| !s.contains(&2.0))
            .count();
        assert!(
            tokio::time::Instant::now() < deadline,
            "{stuck} of {N} monitors never resumed on the restarted upstream"
        );
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    for monitor in monitors {
        monitor.abort();
    }
}

/// GW-60 lock (system-level false-positive regression).
///
/// The gateway's per-PV upstream fan-out posts each frame into every
/// downstream monitor's own queue, which squashes into its tail when full,
/// as pvxs's server queue coalesces to the latest value; a parity review once
/// graded a drop-oldest fan-out a wrong-data divergence from it.
///
/// This drives the FULL pipeline into the exact GW-60 condition: a slow,
/// pipelined downstream consumer against a fast upstream burst. The slow
/// consumer stops ACKing, the credit window closes, and the monitor's queue
/// fills and squashes into its tail. The client
/// must still converge to the FINAL posted value, and coalescing must actually
/// have happened (fewer deliveries than posts). If the squash regressed to
/// drop-oldest, or a stale trailing frame leaked as the final delivery,
/// `seen.last()` would not be the final post and this fails.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn gw60_slow_pipelined_downstream_converges_to_latest_under_overflow() {
    use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
    use epics_pva_rs::pv_request::PvRequestExpr;
    use std::sync::atomic::{AtomicBool, Ordering};

    fn extract_double(v: &PvField) -> Option<f64> {
        if let PvField::Structure(s) = v {
            for (name, f) in &s.fields {
                if name == "value"
                    && let PvField::Scalar(ScalarValue::Double(d)) = f
                {
                    return Some(*d);
                }
            }
        }
        None
    }

    let (_us, us_addr, us_pv) = spawn_upstream("GW:GW60:PV", 0.0);
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw =
        PvaGateway::start(&test_reactor(), gateway_cfg(upstream_client)).expect("gateway start");
    let c = gw.client_config();

    let seen = Arc::new(std::sync::Mutex::new(Vec::<f64>::new()));
    let seen_cb = seen.clone();
    let slow = Arc::new(AtomicBool::new(true));
    let slow_cb = slow.clone();
    let mask = MonitorEventMask::default();
    // pipeline=true → DECODED path with a credit window; queueSize=4 is a small
    // squash bound. A slow consumer starves the ACKs, closing the window so the
    // server's `pending` overflows into its squash path and the gateway source
    // broadcast ring laps behind it — the GW-60 condition end-to-end.
    let req = PvRequestExpr::parse("record[pipeline=true,queueSize=4]").expect("parse pvRequest");
    let h = tokio::spawn(async move {
        let _ = c
            .pvmonitor_events("GW:GW60:PV", Some(&req), mask, move |ev| {
                if let MonitorEvent::Data { value, .. } = ev {
                    if let Some(d) = extract_double(&value) {
                        seen_cb.lock().unwrap().push(d);
                    }
                    // Slow consumer: delay each delivery so ACKs lag and the
                    // server monitor queue overflows into its squash path.
                    if slow_cb.load(Ordering::Relaxed) {
                        // not-a-wait: the slow consumer's stall per delivery.
                        std::thread::sleep(Duration::from_millis(50));
                    }
                }
            })
            .await;
    });

    // Subscription establishes; the seed (0.0) is delivered.
    wait_until("the seed is delivered", || !seen.lock().unwrap().is_empty()).await;

    // Fast burst, far faster than the 50 ms/event slow consumer ⟹ overflow.
    const N: i64 = 80;
    for i in 1..=N {
        us_pv.try_post(nt_double_value(i as f64));
    }

    // The slow consumer chews the coalesced backlog down to the final post,
    // then stops slowing.
    wait_until(
        "the slow pipelined downstream never reached the final post (GW-60)",
        || seen.lock().unwrap().last() == Some(&(N as f64)),
    )
    .await;
    slow.store(false, Ordering::Relaxed);
    // absence-window: a stale trailing frame would follow the final post here.
    tokio::time::sleep(Duration::from_secs(2)).await;

    let seen_final = seen.lock().unwrap().clone();
    h.abort();

    assert!(
        !seen_final.is_empty(),
        "the monitor must deliver at least the seed plus some updates"
    );
    // Convergence: the LAST value delivered is the final posted value. A
    // drop-oldest ring that leaked a stale trailing frame as the final delivery
    // would fail here.
    assert_eq!(
        seen_final.last().copied(),
        Some(N as f64),
        "slow pipelined downstream must converge to the latest posted value \
         (GW-60): saw {seen_final:?}"
    );
    // Coalescing actually happened under overflow rather than every post being
    // delivered (seed 0.0 + coalesced updates ⟹ < N + 1).
    assert!(
        seen_final.len() < (N as usize),
        "overflow must coalesce, not deliver every post: {} deliveries for {N} posts",
        seen_final.len()
    );
}

/// A gateway peer's monitor queues no more than the queueSize it negotiated,
/// as a pvxs server monitor does (`servermon.cpp:270-287`): with the peer's
/// window closed, a flood of upstream updates squashes into the queue's tail
/// rather than queueing behind it, and the op counts each squash.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_gateway_peer_queues_no_more_than_its_queue_size() {
    use epics_pva_rs::pv_request::PvRequestExpr;
    use std::sync::Mutex;
    use std::sync::atomic::{AtomicBool, Ordering};

    const PV: &str = "GW:QSIZE:PV";
    const QUEUE_SIZE: usize = 4;
    const FLOOD: i64 = 150;
    fn value_of(v: &PvField) -> Option<f64> {
        let PvField::Structure(s) = v else {
            return None;
        };
        match s.get_field("value") {
            Some(PvField::Scalar(ScalarValue::Double(d))) => Some(*d),
            _ => None,
        }
    }
    fn watch(
        client: PvaClient,
        req: PvRequestExpr,
        seen: Arc<Mutex<Vec<f64>>>,
        held: Arc<AtomicBool>,
    ) -> tokio::task::JoinHandle<()> {
        tokio::spawn(async move {
            let _ = client
                .pvmonitor_events(PV, Some(&req), MonitorEventMask::default(), move |ev| {
                    if let MonitorEvent::Data { value, .. } = ev
                        && let Some(v) = value_of(&value)
                    {
                        seen.lock().unwrap().push(v);
                        while held.load(Ordering::Relaxed) {
                            // not-a-wait: a consumer that takes nothing, so it acks nothing
                            std::thread::sleep(Duration::from_millis(1));
                        }
                    }
                })
                .await;
        })
    }
    let last = |seen: &Arc<Mutex<Vec<f64>>>| seen.lock().unwrap().last().copied();

    let (_us, us_addr, us_pv) = spawn_upstream(PV, 0.0);
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw =
        PvaGateway::start(&test_reactor(), gateway_cfg(upstream_client)).expect("gateway start");
    let req = PvRequestExpr::parse("record[pipeline=true,queueSize=4]").expect("parse pvRequest");
    let held = Arc::new(AtomicBool::new(true));
    let held_seen = Arc::new(Mutex::new(Vec::new()));
    let held_peer = watch(
        gw.client_config(),
        req.clone(),
        held_seen.clone(),
        held.clone(),
    );
    // A peer that keeps up, on the same upstream monitor: once it has a post,
    // the held peer's queue has had it too.
    let probe_seen = Arc::new(Mutex::new(Vec::new()));
    let probe = watch(
        gw.client_config(),
        req,
        probe_seen.clone(),
        Arc::new(AtomicBool::new(false)),
    );
    wait_until("both peers get the seed", || {
        last(&held_seen).is_some() && last(&probe_seen).is_some()
    })
    .await;

    // More posts than the window holds, one at a time: the held peer's
    // window closes, so all that follows waits in its queue.
    for i in 1..=2 * QUEUE_SIZE {
        let v = -(i as f64);
        us_pv.try_post(nt_double_value(v));
        wait_until("the probe gets a window post", || {
            last(&probe_seen) == Some(v)
        })
        .await;
    }
    for i in 1..=FLOOD {
        us_pv.try_post(nt_double_value(i as f64));
        // not-a-wait: spaces the posts so each is its own upstream update
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
    wait_until("the probe gets the last post", || {
        last(&probe_seen) == Some(FLOOD as f64)
    })
    .await;
    held.store(false, Ordering::Relaxed);
    wait_until("the held peer gets the last post", || {
        last(&held_seen) == Some(FLOOD as f64)
    })
    .await;

    let report = gw.report();
    held_peer.abort();
    probe.abort();
    let ops: Vec<_> = report
        .peers
        .iter()
        .flat_map(|(_, p)| &p.channels_detail)
        .filter(|c| c.name == PV)
        .flat_map(|c| c.monitors.clone())
        .collect();
    let seen = held_seen.lock().unwrap().clone();
    let flooded = seen.iter().filter(|v| **v > 0.0).count();
    assert!(
        flooded <= QUEUE_SIZE,
        "{flooded} flood updates reached the held peer, more than its queueSize \
         of {QUEUE_SIZE}: {seen:?}"
    );
    assert!(
        ops.iter().all(|m| m.max_queue <= QUEUE_SIZE),
        "an op queued deeper than its queueSize: {ops:?}"
    );
    assert!(
        ops.iter().map(|m| m.n_squash).sum::<u64>() > 0,
        "the flood squashed in the held peer's queue, and its op counts it: {ops:?}"
    );
}

/// R18-25: one slow pipelined downstream must not starve its co-subscribers.
///
/// Two downstream monitors share ONE upstream monitor (same PV, same
/// credential). One is pipelined and never keeps up; the other is a plain
/// monitor that consumes everything instantly. The healthy one must keep
/// receiving updates while the slow one is stuck.
///
/// Pre-fix the gateway declared `monitor_watermarks = Some((0, 0))`, so the
/// slow op's every DATA emission drained its window to LOW and cast a *pause*
/// vote on the shared upstream. The aggregate rule ("pause iff every VOTING op
/// wants pause") counted only ops that had themselves crossed LOW — and a
/// non-pipelined op never crosses anything, so it never votes and its Resume
/// can never come. The slow client's single vote paused the upstream and the
/// healthy client stopped receiving: it saw the seed and nothing after.
///
/// pva2pva never throttles upstream (`moncache.cpp:133-137` polls the upstream
/// dry, with a bare `//TODO: flow control` where a throttle would go); a slow
/// downstream is absorbed in its own `overflowElement` and counted in
/// `ndropped` (`:151-174`). The gateway now does the same and declares no
/// watermarks at all.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn r18_25_slow_pipelined_downstream_does_not_starve_co_subscribers() {
    use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
    use epics_pva_rs::pv_request::PvRequestExpr;
    use std::sync::atomic::{AtomicBool, Ordering};

    fn extract_double(v: &PvField) -> Option<f64> {
        if let PvField::Structure(s) = v {
            for (name, f) in &s.fields {
                if name == "value"
                    && let PvField::Scalar(ScalarValue::Double(d)) = f
                {
                    return Some(*d);
                }
            }
        }
        None
    }

    let (_us, us_addr, us_pv) = spawn_upstream("GW:STARVE:PV", 0.0);
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw =
        PvaGateway::start(&test_reactor(), gateway_cfg(upstream_client)).expect("gateway start");

    // The slow one: pipelined with a tiny window, and it never returns from its
    // callback quickly enough to ACK. Its window closes and stays closed.
    let slow_client = gw.client_config();
    let slow_req = PvRequestExpr::parse("record[pipeline=true,queueSize=2]").expect("pvRequest");
    let (release, wedge) = std::sync::mpsc::channel::<()>();
    let wedged = Arc::new(AtomicBool::new(false));
    let wedged_cb = wedged.clone();
    let h_slow = tokio::spawn(async move {
        let _ = slow_client
            .pvmonitor_events(
                "GW:STARVE:PV",
                Some(&slow_req),
                MonitorEventMask::default(),
                move |ev| {
                    // Wedged until the test drops `release`: the window closes
                    // on its first delivery and never reopens.
                    if let MonitorEvent::Data { .. } = ev {
                        wedged_cb.store(true, Ordering::Relaxed);
                        let _ = wedge.recv();
                    }
                },
            )
            .await;
    });

    // The healthy one: a plain monitor on the same PV, consuming instantly.
    let fast_client = gw.client_config();
    let seen = Arc::new(std::sync::Mutex::new(Vec::<f64>::new()));
    let seen_cb = seen.clone();
    let h_fast = tokio::spawn(async move {
        let _ = fast_client
            .pvmonitor_events(
                "GW:STARVE:PV",
                None,
                MonitorEventMask::default(),
                move |ev| {
                    if let MonitorEvent::Data { value, .. } = ev
                        && let Some(d) = extract_double(&value)
                    {
                        seen_cb.lock().unwrap().push(d);
                    }
                },
            )
            .await;
    });

    // Both subscriptions take their seed; the slow one is then wedged inside
    // its first callback with a closed window.
    wait_until("both subscriptions take their seed", || {
        wedged.load(Ordering::Relaxed) && !seen.lock().unwrap().is_empty()
    })
    .await;
    let before = seen.lock().unwrap().len();

    // Upstream keeps posting. Every one of these must reach the healthy
    // downstream — the slow one's backpressure is its own problem.
    for i in 1..=20i64 {
        us_pv.try_post(nt_double_value(i as f64));
        // not-a-wait: spaces the posts; the wait for the last one follows.
        tokio::time::sleep(Duration::from_millis(30)).await;
    }
    wait_until(
        "the healthy co-subscriber never reached the latest post while the \
         slow pipelined client stalled",
        || seen.lock().unwrap().last() == Some(&20.0),
    )
    .await;

    let seen_final = seen.lock().unwrap().clone();
    drop(release);
    h_slow.abort();
    h_fast.abort();

    assert!(
        seen_final.len() > before,
        "the healthy co-subscriber received nothing after the slow pipelined \
         client stalled: the gateway paused the SHARED upstream on that \
         client's vote (saw {seen_final:?}, {before} of them before the posts)"
    );
    assert_eq!(
        seen_final.last().copied(),
        Some(20.0),
        "the healthy co-subscriber must track the upstream to its latest value, \
         saw {seen_final:?}"
    );
}

/// Spawn an upstream PvaServer serving `source` on a random loopback port;
/// return (server, addr). Mirrors `spawn_upstream`'s isolation.
fn spawn_upstream_source<S: ChannelSource + 'static>(source: S) -> (PvaServer, SocketAddr) {
    let cfg = PvaServerConfig::isolated();
    let server = PvaServer::start(Arc::new(source), cfg).expect("upstream array server must start");
    let bound = server.tcp_addr();
    (server, bound)
}

/// An upstream source that assigns only a SUBSET of its NT on a read —
/// the shape every real QSRV PV has (`IOCSource::get` fills part of a
/// `cloneEmpty()`, so `getProperties` never assigns
/// `control.minStep` & co.). It declares that subset with
/// [`SourceRead::marked`], which is what the upstream server frames.
struct PartialReadSource {
    pv_name: String,
}

/// `{double value, double spare}` — `spare` is the leaf the upstream
/// never assigns, so it must never reach a downstream client.
fn partial_desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![
            ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
            ("spare".into(), FieldDesc::Scalar(ScalarType::Double)),
        ]
        .into(),
    }
}

fn partial_value() -> PvField {
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.fields
        .push(("value".into(), PvField::Scalar(ScalarValue::Double(7.5))));
    s.fields
        .push(("spare".into(), PvField::Scalar(ScalarValue::Double(0.0))));
    PvField::Structure(s)
}

impl ChannelSource for PartialReadSource {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![self.pv_name.as_str().into()]
    }
    fn has_pv(&self, n: &[u8]) -> impl std::future::Future<Output = bool> + Send {
        let want = self.pv_name.clone().into_bytes();
        let got = n.to_vec();
        async move { got == want }
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(partial_desc())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(partial_value())
    }
    async fn read_checked(
        &self,
        _checked: AccessChecked,
        _ctx: ChannelContext,
    ) -> Option<SourceRead> {
        // Only `value` is assigned; `spare` is not.
        Some(SourceRead::marked(
            partial_value(),
            vec!["value".to_string()],
        ))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::denied("read-only fixture"))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(
        &self,
        _: &[u8],
    ) -> Option<epics_pva_rs::server_native::MonitorStream<PvField>> {
        None
    }
}

/// R16-33: a GET through the gateway must frame the leaves the UPSTREAM
/// marked, not a full mask.
///
/// The gateway decodes the upstream reply into a fully-populated `PvField`
/// — the decoder zero-fills every leaf the upstream did not send — so
/// re-framing "everything" downstream would ship a `spare` the upstream
/// never assigned (pva2pva forwards the upstream reply's own bitset,
/// `p2pApp/channel.cpp:109-115`). The downstream changed-bitset must carry
/// `value` and NOT `spare`.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn gateway_get_frames_upstream_marks_not_a_full_mask() {
    let pv = "GW:PARTIAL:PV";

    let us_cfg = PvaServerConfig::isolated();
    let us = PvaServer::start(
        Arc::new(PartialReadSource {
            pv_name: pv.to_string(),
        }),
        us_cfg,
    )
    .expect("upstream must start");
    let us_addr = us.tcp_addr();

    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw = PvaGateway::start(
        &test_reactor(),
        PvaGatewayConfig {
            upstream_client: Some(upstream_client.clone()),
            server_config: PvaServerConfig::isolated(),
            cleanup_interval: Period::new(Duration::from_secs(60)).unwrap(),
            connect_timeout: FACT_BUDGET,
            max_cache_entries: 1024,
            max_subscribers: 1024,
            control_prefix: None,
            read_only: false,
            acl: None,
            audit: None,
            control_acf_path: None,
            control_reload_acf_path: None,
            policy: Default::default(),
            putlog: None,
            inp_client: None,
        },
    )
    .expect("gateway start");

    // The upstream itself frames only `value` — the fact the gateway has to
    // preserve.
    let up = upstream_client
        .pvget_marked(pv)
        .await
        .expect("upstream get must succeed");
    assert_eq!(
        up.marked_paths(),
        Some(vec!["value".to_string()]),
        "upstream must frame only the leaf it assigned"
    );

    let down = client_of(gw.report())
        .pvget_marked(pv)
        .await
        .expect("downstream get must succeed");
    assert_eq!(
        down.marked_paths(),
        Some(vec!["value".to_string()]),
        "the gateway must forward the upstream's marks, not a full mask: {:?}",
        down.marked
    );
}

/// An upstream source whose MONITOR seed assigns only a SUBSET of its NT —
/// the shape a real QSRV monitor has (its first post marks the fields the
/// record actually filled). The `updates` sender is retained so the stream
/// stays open with no post-seed events: the gateway's cache then holds
/// exactly ONE upstream event, the seed with bits `[value]`.
struct MarkedMonitorSource {
    pv_name: String,
    // Keeps the update streams alive (never posts) so the upstream monitor
    // does not FINISH out from under the gateway.
    updates: std::sync::Mutex<
        Vec<epics_base_rs::runtime::sync::mpsc::Sender<epics_pva_rs::server_native::MonitorUpdate>>,
    >,
}

impl ChannelSource for MarkedMonitorSource {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![self.pv_name.as_str().into()]
    }
    fn has_pv(&self, n: &[u8]) -> impl std::future::Future<Output = bool> + Send {
        let want = self.pv_name.clone().into_bytes();
        let got = n.to_vec();
        async move { got == want }
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(partial_desc())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(partial_value())
    }
    /// The monitor seed: `value` assigned, `spare` not.
    async fn read_checked(
        &self,
        _checked: AccessChecked,
        _ctx: ChannelContext,
    ) -> Option<SourceRead> {
        Some(SourceRead::marked(
            partial_value(),
            vec!["value".to_string()],
        ))
    }
    async fn subscribe_checked_opts_marked(
        &self,
        _checked: AccessChecked,
        _ctx: ChannelContext,
        _opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<
        epics_pva_rs::server_native::MonitorStream<epics_pva_rs::server_native::MonitorUpdate>,
    > {
        let (tx, rx) = epics_base_rs::runtime::sync::mpsc::channel(4);
        self.updates.lock().unwrap().push(tx);
        Some(epics_pva_rs::server_native::MonitorStream::Channel(rx))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::denied("read-only fixture"))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(
        &self,
        _: &[u8],
    ) -> Option<epics_pva_rs::server_native::MonitorStream<PvField>> {
        None
    }
}

/// R18-28: the gateway's MONITOR seed declares the WHOLE STRUCTURE, however
/// the upstream marked the events that built the cached snapshot.
///
/// pva2pva — the C++ gateway this port's cache is modelled on — copies the
/// merged element into the starting MonitorUser's buffer and sets the root
/// bit: `elem->changedBitSet->set(0); // indicate all changed`
/// (`moncache.cpp:304-312`). Our encoder cannot emit bit 0, so the decodable
/// equivalent is the canonical full leaf bitset, i.e. `marked: None`.
///
/// Wire shape reproduced: the upstream monitor's seed frames bits `[value]`
/// only; the gateway's cache decodes and merges it, then seeds its downstream
/// monitor from that snapshot. R17-32 (`c05a56f6`) mistook pva2pva's UPDATE
/// rule (`:142`, copy the upstream changed bitset) for its SEED rule and made
/// the seed carry the upstream mark union — a seed that can omit `alarm` and
/// `timeStamp`. This test fails against that commit (`marked == Some(["value"])`).
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn r18_28_gateway_monitor_seed_declares_whole_structure() {
    let pv = "GW:MONMARK:PV";
    let (_us, us_addr) = spawn_upstream_source(MarkedMonitorSource {
        pv_name: pv.to_string(),
        updates: std::sync::Mutex::new(Vec::new()),
    });

    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let cache = ChannelCache::new(
        test_reactor(),
        upstream_client,
        Period::new(Duration::from_secs(60)).unwrap(),
    );
    let entry = cache
        .lookup(pv, FACT_BUDGET)
        .await
        .expect("the upstream monitor opens");
    tokio::time::timeout(FACT_BUDGET, async {
        while entry.snapshot().is_none() {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .expect("the upstream monitor's seed reaches the cache");
    let mut src = GatewayChannelSource::new(cache);
    src.connect_timeout = FACT_BUDGET;

    let ctx = ChannelContext {
        peer: "127.0.0.1:1234".parse().unwrap(),
        creds: std::sync::Arc::new(epics_pva_rs::server_native::config::ClientCredentials {
            account: "tester".to_string().into(),
            method: "anonymous".to_string(),
            host: "localhost".to_string(),
            authority: String::new(),
            roles: Vec::new(),
        }),
        pv_request: None,
        log: Default::default(),
    };
    let checked = src
        .revalidate_read(pv.as_bytes(), ctx.clone())
        .await
        .expect("read must be allowed by the default gate");

    let seed = src
        .subscribe_seeded(
            checked,
            ctx,
            epics_pva_rs::server_native::MonitorOptions::default(),
        )
        .await
        .expect("the gateway opens the monitor")
        .expect("the gateway must seed a monitor for a connectable upstream PV");
    let initial = seed
        .initial
        .expect("the cached upstream seed must be forwarded as the downstream seed");

    assert!(
        initial.marked.is_none(),
        "the monitor seed must declare the whole structure (pva2pva's root \
         bit, moncache.cpp:304-312); declaring only the upstream's marks \
         ({:?}) lets a seed omit alarm/timeStamp",
        initial.marked
    );
}

/// An upstream restart closes a put session's downstream channel, as p4p
/// closes every downstream channel of a lost upstream (pvxs_gw.cpp:111-123)
/// and pvAccess destroys the one pva2pva tells DISCONNECTED
/// (responseHandlers.cpp:879-905): the session's next put is not sent, and a
/// reopened session's first put reaches the restarted upstream.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_upstream_restart_closes_a_put_session_and_a_reopened_one_reaches_it() {
    const PV: &str = "GW:RESTART:PV";
    let held = named_port::HeldPort::tcp();
    let start = || {
        let pv = SharedPV::build_mailbox();
        pv.open(nt_double_desc(), nt_double_value(1.0)).unwrap();
        let source = SharedSource::new();
        source.add(PV, pv.clone());
        let config = PvaServerConfig {
            tcp_port: held.port,
            ..PvaServerConfig::isolated()
        };
        let us = PvaServer::start(Arc::new(source), config).expect("upstream starts");
        (us, pv)
    };
    let (us, _) = start();
    let us_addr = us.tcp_addr();
    assert_eq!(
        us_addr.port(),
        held.port,
        "a program bound the lease by name"
    );
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw =
        PvaGateway::start(&test_reactor(), gateway_cfg(upstream_client)).expect("gateway start");
    let client = client_of(gw.report());
    let (tx, mut edges) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let (up, down) = (tx.clone(), tx);
    let _watch = client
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
    let mut session = client.pvput_open(PV, None).await.expect("put op opens");
    let mut changed = epics_pva_rs::proto::BitSet::new();
    changed.set(nt_double_desc().bit_for_path("value").unwrap());
    session
        .put(&nt_double_value(2.0), &changed)
        .await
        .expect("put before the restart");
    let mut edge = async |want: bool, what: &str| {
        tokio::time::timeout(FACT_BUDGET, async {
            while edges.recv().await != Some(want) {}
        })
        .await
        .unwrap_or_else(|_| panic!("{what}"));
    };
    edge(true, "the downstream channel never connected").await;
    end_upstream(us).await;
    edge(
        false,
        "the upstream loss never closed the downstream channel",
    )
    .await;

    let (us, pv) = start();
    assert_eq!(us.tcp_addr(), us_addr, "the restarted upstream moved");
    edge(true, "the downstream channel never reconnected").await;

    let closed = session.put(&nt_double_value(4.0), &changed).await;
    assert!(
        matches!(
            closed,
            Err(epics_pva_rs::client_native::ops_v2::PutError::NotSent(_))
        ),
        "the closed session's put: {closed:?}"
    );
    let mut session = client.pvput_open(PV, None).await.expect("put op reopens");
    session
        .put(&nt_double_value(3.0), &changed)
        .await
        .expect("the first put of a reopened session");
    assert_eq!(pv.current().as_ref().and_then(scalar_double), Some(3.0));
}

/// A TCP forwarder to `upstream` whose open connections the test can cut
/// while it keeps accepting new ones.
pub(super) struct CuttableProxy {
    pub(super) addr: SocketAddr,
    links: Arc<std::sync::Mutex<Vec<tokio::task::JoinHandle<()>>>>,
    _accept: tokio::task::JoinHandle<()>,
}

impl CuttableProxy {
    pub(super) async fn start(upstream: SocketAddr) -> Self {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let links = Arc::new(std::sync::Mutex::new(Vec::new()));
        let accept_links = links.clone();
        let accept = tokio::spawn(async move {
            while let Ok((mut down, _)) = listener.accept().await {
                let link = tokio::spawn(async move {
                    if let Ok(mut up) = tokio::net::TcpStream::connect(upstream).await {
                        let _ = tokio::io::copy_bidirectional(&mut down, &mut up).await;
                    }
                });
                accept_links.lock().unwrap().push(link);
            }
        });
        Self {
            addr,
            links,
            _accept: accept,
        }
    }

    pub(super) fn cut(&self) {
        for link in self.links.lock().unwrap().drain(..) {
            link.abort();
        }
    }
}

/// An upstream whose first PUT is never answered; it counts every PUT and
/// reports each on `seen`.
struct SwallowingUpstream {
    puts: Arc<std::sync::atomic::AtomicUsize>,
    seen: epics_base_rs::runtime::sync::mpsc::UnboundedSender<()>,
}

impl SwallowingUpstream {
    const PV: &'static str = "GW:SWALLOW:PV";
}

struct SwallowingPut {
    puts: Arc<std::sync::atomic::AtomicUsize>,
    seen: epics_base_rs::runtime::sync::mpsc::UnboundedSender<()>,
}

impl epics_pva_rs::server_native::PutSink for SwallowingPut {
    fn desc(&self) -> Arc<FieldDesc> {
        Arc::new(nt_double_desc())
    }

    fn put<'a>(
        &'a mut self,
        _checked: AccessChecked,
        _changed: epics_pva_rs::proto::BitSet,
        _delta: &'a PvField,
        _ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>> {
        let first = self.puts.fetch_add(1, std::sync::atomic::Ordering::SeqCst) == 0;
        let _ = self.seen.send(());
        Box::pin(async move {
            if first {
                std::future::pending::<()>().await;
            }
            Ok(())
        })
    }

    fn get<'a>(
        &'a mut self,
        _checked: AccessChecked,
        _ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<SourceRead, OpError>> + Send + 'a>>
    {
        Box::pin(async { Ok(SourceRead::from(nt_double_value(1.0))) })
    }
}

impl ChannelSource for SwallowingUpstream {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![Self::PV.into()]
    }
    fn has_pv(&self, n: &[u8]) -> impl std::future::Future<Output = bool> + Send {
        let matches = n == Self::PV.as_bytes();
        async move { matches }
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(nt_double_desc())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(nt_double_value(1.0))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::failed("a PUT here goes through its op"))
    }
    async fn subscribe(
        &self,
        _: &[u8],
    ) -> Option<epics_pva_rs::server_native::MonitorStream<PvField>> {
        None
    }
    async fn open_put(
        &self,
        _checked: AccessChecked,
        _desc: Arc<FieldDesc>,
        _ctx: ChannelContext,
    ) -> Result<Option<Box<dyn epics_pva_rs::server_native::PutSink>>, OpError> {
        Ok(Some(Box::new(SwallowingPut {
            puts: self.puts.clone(),
            seen: self.seen.clone(),
        })))
    }
}

/// A PUT its client abandons after it reached the upstream still leaves its
/// audit row.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_abandoned_before_its_reply_is_audited() {
    let (seen, mut data) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let (_us, us_addr) = spawn_upstream_source(SwallowingUpstream {
        puts: Default::default(),
        seen,
    });
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let (row, mut rows) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let mut cfg = gateway_cfg(upstream_client);
    cfg.audit = Some(Arc::new(epics_bridge_rs::pva_gateway::ClosureAudit(
        move |ev| {
            let _ = row.send(ev);
        },
    )));
    let gw = PvaGateway::start(&test_reactor(), cfg).expect("gateway start");
    let alice = peer(
        SocketAddr::from(([127, 0, 0, 1], gw.report().tcp_port)),
        "alice",
    );
    let put = tokio::spawn(async move {
        let mut session = alice
            .pvput_open(SwallowingUpstream::PV, None)
            .await
            .expect("put op opens");
        let mut changed = epics_pva_rs::proto::BitSet::new();
        changed.set(nt_double_desc().bit_for_path("value").unwrap());
        session.put(&nt_double_value(2.0), &changed).await
    });
    tokio::time::timeout(FACT_BUDGET, data.recv())
        .await
        .expect("the DATA reaches the upstream");
    put.abort();
    let row = tokio::time::timeout(FACT_BUDGET, rows.recv())
        .await
        .expect("the abandoned PUT's row")
        .expect("the sink is alive");
    assert_eq!(row.pv, SwallowingUpstream::PV);
    assert_eq!(row.user, "alice");
    assert_eq!(
        row.result,
        epics_bridge_rs::pva_gateway::AuditResult::Failed
    );
}

/// A put whose DATA went out is never made again: the upstream circuit
/// drops before the upstream answers, the upstream saw exactly one DATA,
/// and the downstream put fails.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_lost_after_its_data_went_out_is_not_retried() {
    let puts = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let (seen, mut data) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let (_us, us_addr) = spawn_upstream_source(SwallowingUpstream {
        puts: puts.clone(),
        seen,
    });
    let proxy = CuttableProxy::start(us_addr).await;
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(proxy.addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw =
        PvaGateway::start(&test_reactor(), gateway_cfg(upstream_client)).expect("gateway start");
    let client = client_of(gw.report());
    let mut session = client
        .pvput_open(SwallowingUpstream::PV, None)
        .await
        .expect("put op opens");
    let mut changed = epics_pva_rs::proto::BitSet::new();
    changed.set(nt_double_desc().bit_for_path("value").unwrap());
    let put = tokio::spawn(async move { session.put(&nt_double_value(2.0), &changed).await });

    tokio::time::timeout(FACT_BUDGET, data.recv())
        .await
        .expect("the DATA reaches the upstream");
    proxy.cut();
    let result = tokio::time::timeout(FACT_BUDGET, put)
        .await
        .expect("the downstream put ends")
        .unwrap();
    assert!(result.is_err(), "{result:?}");
    assert_eq!(puts.load(std::sync::atomic::Ordering::SeqCst), 1);
}

/// A structure array whose every element holds the type's 1 MiB id, so that
/// `elements` of them decode to as many MiB from a message of about 3 MiB. A
/// server decodes no message from a client to more than 256 MiB.
fn long_ids(elements: usize) -> (FieldDesc, PvField) {
    let id = "i".repeat(1 << 20);
    let desc = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![(
            "value".into(),
            FieldDesc::StructureArray {
                struct_id: id.clone(),
                fields: vec![("s".into(), FieldDesc::Scalar(ScalarType::String))].into(),
            },
        )]
        .into(),
    };
    // A decode may take 256 bytes for each of its message.
    let texts = std::iter::once("p".repeat(2 << 20)).chain(std::iter::repeat(String::new()));
    let items = texts.take(elements).map(|text| {
        let mut item = PvStructure::new(&id);
        item.set("s", PvField::Scalar(ScalarValue::String(text.into())));
        Some(item)
    });
    let mut value = PvStructure::new("");
    value.set("value", PvField::StructureArray(items.collect()));
    (desc, PvField::Structure(value))
}

fn elements(value: &PvField) -> Option<usize> {
    let PvField::Structure(value) = value else {
        return None;
    };
    match value.get_field("value") {
        Some(PvField::StructureArray(items)) => Some(items.len()),
        _ => None,
    }
}

const PAST_A_SERVERS_CEILING: usize = 257;

fn long_ids_gateway(pv_name: &str, held: usize) -> (PvaServer, SharedPV, PvaGateway) {
    let pv = SharedPV::build_mailbox();
    let (desc, value) = long_ids(held);
    pv.open(desc, value).unwrap();
    let source = SharedSource::new();
    source.add(pv_name, pv.clone());
    let us = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).expect("upstream");
    let upstream = Arc::new(peer(us.tcp_addr(), "gateway"));
    let gw = PvaGateway::start(&test_reactor(), gateway_cfg(upstream)).expect("gateway start");
    (us, pv, gw)
}

/// What the gateway reads upstream it reads as a client, which holds no value
/// to a server's ceiling.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_upstream_value_past_a_servers_ceiling_is_read_and_monitored() {
    let (_us, _pv, gw) = long_ids_gateway("GW:LONG:PV", PAST_A_SERVERS_CEILING);
    let client = client_of(gw.report());
    let read = client.pvget("GW:LONG:PV").await.expect("GET");
    assert_eq!(elements(&read), Some(PAST_A_SERVERS_CEILING));

    let (seen, mut values) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let monitor = client.clone();
    tokio::spawn(async move {
        monitor
            .pvmonitor_events("GW:LONG:PV", None, MonitorEventMask::default(), move |ev| {
                if let MonitorEvent::Data { value, .. } = ev {
                    let _ = seen.send(elements(&value));
                }
            })
            .await
    });
    let first = tokio::time::timeout(FACT_BUDGET, values.recv())
        .await
        .expect("the monitor's first value");
    assert_eq!(first, Some(Some(PAST_A_SERVERS_CEILING)));
}

/// What a downstream client sends stays under the ceiling of the gateway's
/// server: the same value is refused as a PUT, and a short one is not.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_downstream_put_past_the_servers_ceiling_is_refused() {
    let (_us, pv, gw) = long_ids_gateway("GW:LONG:PUT", 1);
    let client = client_of(gw.report());
    for (sent, held) in [(PAST_A_SERVERS_CEILING, 1), (2, 2)] {
        let mut session = client
            .pvput_open("GW:LONG:PUT", None)
            .await
            .expect("put op");
        let result = session.put(&long_ids(sent).1, &whole()).await;
        assert_eq!(result.is_ok(), sent == held, "{sent} elements: {result:?}");
        let current = pv.current().expect("upstream value");
        assert_eq!(elements(&current), Some(held), "after {sent}");
    }
}

/// An upstream that answers a PUT INIT whose pvRequest selects fields with
/// the type they select, as pvDatabase does: the op is [`tagged_desc`] cut
/// to `value`. It records each put's `value`.
struct ProjectingUpstream(Arc<std::sync::Mutex<Vec<f64>>>);

impl ProjectingUpstream {
    const PV: &'static str = "GW:PROJ:PV";
}

fn value_only_desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "test:tagged/1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

fn value_only(value: f64) -> PvField {
    let mut s = PvStructure::new("test:tagged/1.0");
    s.set("value", PvField::Scalar(ScalarValue::Double(value)));
    PvField::Structure(s)
}

struct ProjectedPut(Arc<std::sync::Mutex<Vec<f64>>>);

impl epics_pva_rs::server_native::PutSink for ProjectedPut {
    fn desc(&self) -> Arc<FieldDesc> {
        Arc::new(value_only_desc())
    }

    fn put<'a>(
        &'a mut self,
        _checked: AccessChecked,
        _changed: epics_pva_rs::proto::BitSet,
        delta: &'a PvField,
        _ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>> {
        if let Some(v) = scalar_double(delta) {
            self.0.lock().unwrap().push(v);
        }
        Box::pin(async { Ok(()) })
    }

    fn get<'a>(
        &'a mut self,
        _checked: AccessChecked,
        _ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<SourceRead, OpError>> + Send + 'a>>
    {
        let last = self.0.lock().unwrap().last().copied().unwrap_or(1.0);
        Box::pin(async move { Ok(SourceRead::from(value_only(last))) })
    }
}

impl ChannelSource for ProjectingUpstream {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![Self::PV.into()]
    }
    fn has_pv(&self, n: &[u8]) -> impl std::future::Future<Output = bool> + Send {
        let matches = n == Self::PV.as_bytes();
        async move { matches }
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(tagged_desc())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(tagged(1.0, "a"))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::failed("a PUT here goes through its op"))
    }
    async fn subscribe(
        &self,
        _: &[u8],
    ) -> Option<epics_pva_rs::server_native::MonitorStream<PvField>> {
        None
    }
    async fn open_put(
        &self,
        _checked: AccessChecked,
        _desc: Arc<FieldDesc>,
        ctx: ChannelContext,
    ) -> Result<Option<Box<dyn epics_pva_rs::server_native::PutSink>>, OpError> {
        let selects = matches!(
            ctx.pv_request.as_deref(),
            Some(PvField::Structure(req)) if matches!(
                req.get_field("field"),
                Some(PvField::Structure(field)) if !field.fields.is_empty()
            )
        );
        Ok(selects.then(|| Box::new(ProjectedPut(self.0.clone())) as _))
    }
}

/// A downstream PUT op takes the type its upstream PUT op gives: with
/// `field(value)` against an upstream that projects it, the op is the
/// projection and its puts reach the upstream.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_op_takes_the_type_its_upstream_projects() {
    let puts = Arc::new(std::sync::Mutex::new(Vec::new()));
    let (_us, us_addr) = spawn_upstream_source(ProjectingUpstream(puts.clone()));
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw =
        PvaGateway::start(&test_reactor(), gateway_cfg(upstream_client)).expect("gateway start");
    let client = client_of(gw.report());
    let request = epics_pva_rs::pv_request::PvRequestExpr::parse("field(value)")
        .unwrap()
        .to_pv_field();
    let mut session = client
        .pvput_open(ProjectingUpstream::PV, Some(&request))
        .await
        .expect("the put op opens");
    assert_eq!(**session.introspection(), value_only_desc());
    let mut changed = epics_pva_rs::proto::BitSet::new();
    changed.set(value_only_desc().bit_for_path("value").unwrap());
    session
        .put(&value_only(4.0), &changed)
        .await
        .expect("the put reaches the upstream");
    assert_eq!(*puts.lock().unwrap(), [4.0]);
}

/// An upstream that records the pvRequest of every PUT, RPC and MONITOR it
/// is opened with.
struct RecordingUpstream {
    seen: epics_base_rs::runtime::sync::mpsc::UnboundedSender<Option<PvRequest>>,
    /// Keeps each monitor's stream open.
    posts: std::sync::Mutex<Vec<epics_base_rs::runtime::sync::mpsc::Sender<PvField>>>,
}

impl RecordingUpstream {
    const PV: &'static str = "GW:REQ:PV";

    fn saw(&self, ctx: &ChannelContext) {
        let _ = self.seen.send(ctx.pv_request.clone());
    }
}

impl ChannelSource for RecordingUpstream {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![Self::PV.into()]
    }
    async fn has_pv(&self, n: &[u8]) -> bool {
        n == Self::PV.as_bytes()
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(nt_double_desc())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(nt_double_value(1.0))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn put_delta_checked(
        &self,
        _: AccessChecked,
        _: Arc<FieldDesc>,
        _: epics_pva_rs::proto::BitSet,
        _: &PvField,
        ctx: ChannelContext,
    ) -> Result<(), OpError> {
        self.saw(&ctx);
        Ok(())
    }
    async fn rpc_checked(
        &self,
        _: AccessChecked,
        desc: FieldDesc,
        value: PvField,
        ctx: ChannelContext,
    ) -> Result<RpcReply, OpError> {
        self.saw(&ctx);
        Ok(RpcReply::from((desc, value)))
    }
    async fn subscribe(
        &self,
        _: &[u8],
    ) -> Option<epics_pva_rs::server_native::MonitorStream<PvField>> {
        None
    }
    async fn subscribe_checked_opts(
        &self,
        _: AccessChecked,
        ctx: ChannelContext,
        _: epics_pva_rs::server_native::source::MonitorOptions,
    ) -> Option<epics_pva_rs::server_native::MonitorStream<PvField>> {
        self.saw(&ctx);
        let (post, posts) = epics_base_rs::runtime::sync::mpsc::channel(1);
        self.posts.lock().unwrap().push(post);
        Some(epics_pva_rs::server_native::MonitorStream::Channel(posts))
    }
}

/// `field()` with a member `pick`.
fn picking(pick: PvField) -> PvField {
    let mut req = PvStructure::new("");
    req.set("field", PvField::Structure(PvStructure::new("")));
    req.set("pick", pick);
    PvField::Structure(req)
}

/// The gateway hands on the union a downstream request holds, on a PUT, an
/// RPC and a MONITOR, and gives each request that holds another its own
/// upstream monitor.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_union_in_a_request_reaches_the_upstream() {
    let int = |v| PvField::Scalar(ScalarValue::Int(v));
    let union = |selector, name: &str, value| PvField::Union {
        selector,
        variant_name: name.into(),
        value: Box::new(value),
    };
    let item = |selector, name: &str, value| {
        Some(UnionItem {
            selector,
            variant_name: name.into(),
            value,
        })
    };
    let (seen_tx, mut seen) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let (_us, us_addr) = spawn_upstream_source(RecordingUpstream {
        seen: seen_tx,
        posts: Default::default(),
    });
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw =
        PvaGateway::start(&test_reactor(), gateway_cfg(upstream_client)).expect("gateway start");
    let client = client_of(gw.report());
    let mut monitors = Vec::new();
    let mut asked = async || {
        let request = tokio::time::timeout(FACT_BUDGET, seen.recv()).await;
        request
            .expect("an upstream request")
            .flatten()
            .as_deref()
            .cloned()
    };
    for (sent, want) in [
        (union(1, "b", int(1)), union(0, "b", int(1))),
        (union(1, "b", int(2)), union(0, "b", int(2))),
        (union(2, "c", int(1)), union(0, "c", int(1))),
        (
            PvField::UnionArray(vec![item(2, "c", int(1)), None, item(1, "b", int(1))]),
            PvField::UnionArray(vec![item(1, "c", int(1)), None, item(0, "b", int(1))]),
        ),
    ] {
        let (sent, want) = (picking(sent), Some(picking(want)));
        let mut session = client
            .pvput_open(RecordingUpstream::PV, Some(&sent))
            .await
            .expect("the put op opens");
        let mut changed = epics_pva_rs::proto::BitSet::new();
        changed.set(1);
        session
            .put(&nt_double_value(4.0), &changed)
            .await
            .expect("the put reaches the upstream");
        assert_eq!(asked().await, want);
        client
            .pvrpc_with_request_value(
                RecordingUpstream::PV,
                &sent,
                &nt_double_desc(),
                &nt_double_value(1.0),
                FACT_BUDGET,
            )
            .await
            .expect("the RPC reaches the upstream");
        assert_eq!(asked().await, want);
        monitors.push(
            client
                .pvmonitor_raw_frames_handle_with_request(
                    RecordingUpstream::PV,
                    sent,
                    |_, _, _| {},
                    |_| {},
                )
                .await
                .expect("the monitor starts"),
        );
        assert_eq!(asked().await, want);
    }
}

/// Every op's upstream request is the downstream one, of the type it came
/// under: every member its unions could hold, the one it picks, and what an
/// `any` declares. Two monitors share an upstream one only if they ask alike.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_request_reaches_the_upstream_under_the_type_it_came_with() {
    const PV: &str = RecordingUpstream::PV;
    let (int, double) = (
        FieldDesc::Scalar(ScalarType::Int),
        FieldDesc::Scalar(ScalarType::Double),
    );
    let one = || PvField::Scalar(ScalarValue::Int(1));
    let members = || vec![("a".into(), int.clone()), ("b".into(), int.clone())];
    let pick = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![
            (
                "one".into(),
                FieldDesc::Union {
                    struct_id: String::new(),
                    variants: members(),
                },
            ),
            (
                "many".into(),
                FieldDesc::UnionArray {
                    struct_id: String::new(),
                    variants: members(),
                },
            ),
            ("any".into(), FieldDesc::Variant),
        ]
        .into(),
    };
    let desc = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![
            (
                "field".into(),
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: Vec::new().into(),
                },
            ),
            ("pick".into(), pick),
        ]
        .into(),
    };
    let request = |selector, name: &str| {
        let mut pick = PvStructure::new("");
        pick.set(
            "one",
            PvField::Union {
                selector,
                variant_name: name.into(),
                value: Box::new(one()),
            },
        );
        pick.set(
            "many",
            PvField::UnionArray(vec![
                None,
                Some(UnionItem {
                    selector: 1,
                    variant_name: "b".into(),
                    value: one(),
                }),
            ]),
        );
        pick.set(
            "any",
            PvField::Variant(Box::new(epics_pva_rs::pvdata::VariantValue {
                desc: Some(double.clone()),
                value: PvField::Scalar(ScalarValue::Double(5.0)),
            })),
        );
        PvRequest::typed(desc.clone(), picking(PvField::Structure(pick)))
    };
    let (seen_tx, mut seen) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let (_us, us_addr) = spawn_upstream_source(RecordingUpstream {
        seen: seen_tx,
        posts: Default::default(),
    });
    let upstream = PvaClient::builder()
        .server_addr(us_addr)
        .timeout(FACT_BUDGET)
        .build();
    let source = GatewayChannelSource::new(ChannelCache::new(
        test_reactor(),
        Arc::new(upstream),
        Period::new(FACT_BUDGET).unwrap(),
    ));
    let checked = || source.access().check(PV, "127.0.0.1", "alice", "ca", "");
    let mut asked_for = async |op: &str, want: PvRequest| {
        let asked = tokio::time::timeout(FACT_BUDGET, seen.recv())
            .await
            .unwrap_or_else(|_| panic!("{op}: no upstream request"));
        assert_eq!(asked, Some(Some(want)), "{op}");
    };
    let b = || request(1, "b");
    let second = || alice_with(Some(b().to_send().clone()));

    let desc = Arc::new(nt_double_desc());
    let mut changed = epics_pva_rs::proto::BitSet::new();
    changed.set(desc.bit_for_path("value").unwrap());
    let mut put = source
        .open_put(checked().await, desc.clone(), second())
        .await
        .expect("the put op opens")
        .expect("the gateway keeps a put op");
    put.put(checked().await, changed, &nt_double_value(2.0), second())
        .await
        .expect("put on its op");
    asked_for("a put on its op", b()).await;
    source
        .put_value_checked(checked().await, nt_double_value(2.0), second())
        .await
        .expect("one put");
    asked_for("one put", b()).await;

    source
        .rpc_checked(
            checked().await,
            nt_double_desc(),
            nt_double_value(1.0),
            second(),
        )
        .await
        .expect("RPC");
    asked_for("an RPC", b()).await;

    let monitor = async |request: PvRequest| {
        source
            .subscribe_seeded(
                checked().await,
                alice_with(Some(request.to_send().clone())),
                epics_pva_rs::server_native::MonitorOptions::default(),
            )
            .await
            .expect("the monitor is let in")
            .expect("the monitor starts")
    };
    let _second = monitor(b()).await;
    asked_for("a monitor", b()).await;
    // It opens none upstream: the next request seen is the third monitor's.
    let _the_same = monitor(b()).await;
    let _first = monitor(request(0, "a")).await;
    asked_for("a monitor that picks another member", request(0, "a")).await;
}

/// An upstream IOC that refuses every read and write with a `Status` of its
/// own — `Fatal`, with a message AND a stack. Everything the downstream client
/// is owed is in that Status; the gateway's only job is not to touch it.
struct RefusingUpstream;

impl RefusingUpstream {
    const PV: &'static str = "GW:R18_27:PV";
    const MESSAGE: &'static str = "record is locked by another client";
    const STACK: &'static str = "iocsource.cpp:397";

    fn refusal() -> epics_pva_rs::proto::Status {
        epics_pva_rs::proto::Status::Detailed {
            kind: epics_pva_rs::proto::StatusKind::Fatal,
            message: Self::MESSAGE.into(),
            stack: Self::STACK.into(),
        }
    }
}

impl ChannelSource for RefusingUpstream {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![Self::PV.into()]
    }
    fn has_pv(&self, n: &[u8]) -> impl std::future::Future<Output = bool> + Send {
        let matches = n == Self::PV.as_bytes();
        async move { matches }
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(nt_double_desc())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(nt_double_value(1.0))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::remote(Self::refusal()))
    }
    async fn read_checked(&self, _: AccessChecked, _: ChannelContext) -> Option<SourceRead> {
        None
    }
    async fn try_read_flat_checked(
        &self,
        _: AccessChecked,
        _: ChannelContext,
    ) -> Result<epics_pva_rs::server_native::source::FlatRead, OpError> {
        Err(OpError::remote(Self::refusal()))
    }
    async fn subscribe(
        &self,
        _: &[u8],
    ) -> Option<epics_pva_rs::server_native::MonitorStream<PvField>> {
        None
    }
}

/// R18-27: the gateway forwards the upstream `Status` VERBATIM.
///
/// The downstream client asked the upstream's question, so it is owed the
/// upstream's answer: kind `Fatal`, the upstream message, the upstream stack.
/// pva2pva cannot re-author it (the downstream requester is handed straight to
/// the upstream channel — `p2pApp/channel.cpp:117-127`); the Rust gateway has
/// two legs and must forward it explicitly.
///
/// Pre-fix the upstream reply was rendered with `format!("PUT INIT failed:
/// {:?}", init.status)` (`ops_v2.rs:1289`) and re-authored as a local `Error`,
/// so the wire carried a Rust `Debug` dump, the `Fatal` kind was downgraded to
/// `Error`, and the stack was dropped.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn r18_27_gateway_forwards_the_upstream_status_verbatim() {
    let (_us, us_addr) = spawn_upstream_source(RefusingUpstream);
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw =
        PvaGateway::start(&test_reactor(), gateway_cfg(upstream_client)).expect("gateway start");
    let client = client_of(gw.report());

    let err = client
        .pvput_pv_field(RefusingUpstream::PV, &nt_double_value(7.0))
        .await
        .expect_err("the upstream refuses this write, so the gateway PUT must fail");

    let status = match err {
        epics_pva_rs::error::PvaError::RemoteError(s) => s,
        other => panic!(
            "a non-success reply Status must reach the caller as RemoteError(Status), got: {other:?}"
        ),
    };
    assert_eq!(
        status,
        RefusingUpstream::refusal(),
        "the gateway must put the upstream's own Status on the downstream wire \
         (kind/message/stack intact), not a rendering of it"
    );
}

/// A GET the upstream refuses is answered downstream, through the gateway's
/// layers, with the upstream's own Status, as p4p answers each GET with the
/// upstream's error (`pvxs_gw.cpp:413-415`), not "PV not found" for a PV the
/// client has just connected to.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn the_gateway_forwards_the_upstream_get_refusal() {
    let (_us, us_addr) = spawn_upstream_source(RefusingUpstream);
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw =
        PvaGateway::start(&test_reactor(), gateway_cfg(upstream_client)).expect("gateway start");

    let err = client_of(gw.report())
        .pvget_full(RefusingUpstream::PV)
        .await
        .expect_err("the upstream refuses this read, so the gateway GET must fail");

    match err {
        epics_pva_rs::error::PvaError::RemoteError(status) => {
            assert_eq!(status, RefusingUpstream::refusal())
        }
        other => panic!("the GET must fail with the upstream's Status, got: {other:?}"),
    }
}

fn ctx_from(peer: &str, account: &str, method: &str) -> ChannelContext {
    ChannelContext {
        peer: peer.parse().unwrap(),
        creds: Arc::new(epics_pva_rs::server_native::config::ClientCredentials {
            account: account.to_string().into(),
            method: method.to_string(),
            host: "localhost".to_string(),
            authority: String::new(),
            roles: Vec::new(),
        }),
        pv_request: None,
        log: Default::default(),
    }
}

/// A PUT an ACF `TRAPWRITE` rule grants writes one p4p audit line naming
/// the downstream and the aliased upstream PV; a PUT under an untrapped
/// rule writes none. Both reach the upstream.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_trapwrite_put_writes_one_p4p_audit_line() {
    let (_us, us_addr, us_pv) = spawn_writable_upstream("US:PV", 0.0);
    let upstream_client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let cache = ChannelCache::new(
        test_reactor(),
        upstream_client,
        Period::new(Duration::from_secs(60)).unwrap(),
    );
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("put.log");
    let mut src = GatewayChannelSource::new(cache);
    src.connect_timeout = FACT_BUDGET;
    src.putlog = Some(Arc::new(epics_bridge_rs::putlog::PutLog::new(path.clone())));
    src.set_acf(Some(
        epics_base_rs::server::access_security::parse_acf(
            "ASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE)\n}\n\
             ASG(TRAPPED) {\n RULE(1, READ)\n RULE(1, WRITE, TRAPWRITE)\n}\n",
        )
        .unwrap(),
    ))
    .await;
    src.set_pvlist(Some(Arc::new(
        epics_bridge_rs::pvlist::parse_pvlist(
            ".* ALLOW\nGW:(.*) ALIAS US:\\1 TRAPPED\n",
            epics_bridge_rs::pvlist::PvListSyntax::P4P,
        )
        .unwrap(),
    )));
    let ctx = ctx_from("127.0.0.1:1234", "alice", "ca");

    for (pv, v) in [("GW:PV", 7.0), ("US:PV", 8.0)] {
        let checked = src
            .access()
            .check(
                pv,
                &ctx.creds.host,
                &ctx.creds.account,
                &ctx.creds.method,
                "",
            )
            .await;
        src.put_value_checked(checked, nt_double_value(v), ctx.clone())
            .await
            .unwrap_or_else(|e| panic!("PUT {pv}: {e:?}"));
    }

    assert_eq!(us_pv.current().as_ref().and_then(scalar_double), Some(8.0));
    let log = std::fs::read_to_string(&path).expect("the trapped PUT must create the put log");
    let lines: Vec<&str> = log.lines().collect();
    assert_eq!(lines.len(), 1, "one line per trapped PUT only: {log:?}");
    let shape = regex::Regex::new(
        r"^\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d{9} ca/alice@127\.0\.0\.1:1234 GW:PV as US:PV -> double = 7$",
    )
    .unwrap();
    assert!(
        shape.is_match(lines[0]),
        "p4p audit line shape: {:?}",
        lines[0]
    );
}

/// A gateway over `upstream` enforcing a policy loaded from a pvlist file
/// holding `pvlist` (no ACF).
async fn gateway_with_pvlist(
    upstream: SocketAddr,
    pvlist: &str,
) -> (PvaGateway, tempfile::TempDir) {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("gw.pvlist");
    std::fs::write(&path, pvlist).unwrap();
    let client = Arc::new(
        PvaClient::builder()
            .server_addr(upstream)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let mut cfg = gateway_cfg(client);
    cfg.policy = epics_bridge_rs::pva_gateway::GatewayPolicy::load(
        epics_bridge_rs::pva_gateway::PolicyFiles {
            access: None,
            pvlist: Some(path),
        },
    )
    .await
    .expect("pvlist loads");
    let gw = PvaGateway::start(&test_reactor(), cfg).expect("gateway start");
    (gw, dir)
}

fn get_double(result: epics_pva_rs::client::PvGetResult) -> f64 {
    match &result.value {
        PvField::Structure(s) => s.get_field("value").and_then(scalar_double),
        other => scalar_double(other),
    }
    .unwrap_or_else(|| panic!("unexpected value shape: {:?}", result.value))
}

/// The pvlist decides what the gateway answers: an allowed name is
/// forwarded, a `DENY`ed one is refused before any upstream channel opens,
/// though the upstream serves both.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvlist_deny_refuses_the_name_and_allow_forwards_it() {
    let source = SharedSource::new();
    for (name, value) in [("US:OPEN", 4.5), ("US:SECRET", 9.0)] {
        let pv = SharedPV::new();
        pv.open(nt_double_desc(), nt_double_value(value)).unwrap();
        source.add(name, pv);
    }
    let (_us, us_addr) = spawn_upstream_source(source);
    let direct = PvaClient::builder()
        .server_addr(us_addr)
        .timeout(FACT_BUDGET)
        .build();
    assert_eq!(
        get_double(
            direct
                .pvget_full("US:SECRET")
                .await
                .expect("the upstream serves the denied name")
        ),
        9.0
    );
    let (gw, _dir) = gateway_with_pvlist(us_addr, ".* ALLOW\nUS:SECRET.* DENY\n").await;

    assert_eq!(
        get_double(
            client_of(gw.report())
                .pvget_full("US:OPEN")
                .await
                .expect("allowed get")
        ),
        4.5
    );
    gw.client_config()
        .pvget_full("US:SECRET")
        .await
        .expect_err("a DENYed name must not be served");
    let cached: Vec<String> = gw
        .cache()
        .entry_status(64)
        .await
        .entries
        .into_iter()
        .map(|e| e.pv_name)
        .collect();
    assert!(
        !cached.iter().any(|n| n.starts_with("US:SECRET")),
        "a DENYed name must open no upstream channel: {cached:?}"
    );
}

/// `DENY FROM` names the peer's host: the loopback client is refused a name
/// every other name stays served to.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvlist_deny_from_refuses_the_named_peer() {
    let (_us, us_addr, _pv) = spawn_upstream("US:HOSTED", 1.0);
    let (gw, _dir) =
        gateway_with_pvlist(us_addr, ".* ALLOW\nUS:HOSTED DENY FROM 127.0.0.1\n").await;
    let ds = gw.client_config();
    ds.pvget_full("US:HOSTED")
        .await
        .expect_err("DENY FROM 127.0.0.1 must refuse the loopback peer");
    // The first search decides the name and a repeat, as a client retries,
    // opens the upstream channel; one after it is answered once it connects.
    let reactor = epics_base_rs::runtime::task::Reactor::current().unwrap();
    let search = SearchContext::new("10.1.1.1:40000".parse().unwrap(), &reactor);
    tokio::time::timeout(FACT_BUDGET, async {
        while !gw.source().claims(b"US:HOSTED", &search) {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .expect("a peer the rule does not name must still be answered");
}

/// An `ALIAS` serves the downstream name from the aliased upstream PV, and
/// the upstream cache holds the upstream name only.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvlist_alias_routes_to_the_upstream_name() {
    let (_us, us_addr, _pv) = spawn_upstream("US:REAL", 12.25);
    let (gw, _dir) = gateway_with_pvlist(us_addr, ".* ALLOW\nGW:(.*) ALIAS US:\\1\n").await;
    let ds = client_of(gw.report());

    assert_eq!(
        get_double(ds.pvget_full("GW:REAL").await.expect("alias get")),
        12.25
    );
    let cached: Vec<String> = gw
        .cache()
        .entry_status(64)
        .await
        .entries
        .into_iter()
        .map(|e| e.pv_name)
        .collect();
    assert!(cached.iter().any(|n| n == "US:REAL"), "{cached:?}");
    assert!(!cached.iter().any(|n| n == "GW:REAL"), "{cached:?}");
}

/// Swap `text`, read as the gateway reads a pvlist, into `gw`.
fn reload_pvlist(gw: &PvaGateway, text: &str) {
    gw.source().set_pvlist(Some(Arc::new(
        epics_bridge_rs::pvlist::parse_pvlist(text, epics_bridge_rs::pvlist::PvListSyntax::P4P)
            .unwrap(),
    )));
}

/// A client of `gw` whose monitor of `name` has delivered its first value,
/// that monitor, and the events it delivers from then on.
async fn monitoring(
    gw: &PvaGateway,
    name: &'static str,
) -> (
    PvaClient,
    tokio::task::JoinHandle<epics_pva_rs::PvaResult<()>>,
    epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<MonitorEvent>,
) {
    let (seen, mut events) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let client = gw.client_config();
    let monitoring = client.clone();
    let monitor = tokio::spawn(async move {
        monitoring
            .pvmonitor_events(name, None, MonitorEventMask::default(), move |ev| {
                let _ = seen.send(ev);
            })
            .await
    });
    tokio::time::timeout(FACT_BUDGET, async {
        while !matches!(
            events.recv().await.expect("the monitor ended unread"),
            MonitorEvent::Data { .. }
        ) {}
    })
    .await
    .expect("the monitor's first value");
    (client, monitor, events)
}

/// Asserts that `monitor` ends with the denial of `name`, and with no event
/// before it.
async fn assert_denied(
    name: &str,
    monitor: tokio::task::JoinHandle<epics_pva_rs::PvaResult<()>>,
    mut events: epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<MonitorEvent>,
) {
    let end = tokio::time::timeout(FACT_BUDGET, monitor)
        .await
        .expect("the monitor outlived the change")
        .unwrap();
    let error = end.expect_err("a denied monitor").to_string();
    let denied = format!("MONITOR denied by access security: '{name}'");
    assert!(error.contains(&denied), "{error}");
    let after = events.recv().await;
    assert!(after.is_none(), "{after:?}");
}

/// A reload that denies a name ends the monitor open on it at once, as a
/// revoked READ would, though its upstream never posts again, and refuses
/// the next GET of it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_reload_denying_a_name_ends_its_quiet_monitor_and_refuses_its_get() {
    let (_us, us_addr, _pv) = spawn_upstream("US:LIVE", 3.5);
    let (gw, _dir) = gateway_with_pvlist(us_addr, ".* ALLOW\n").await;
    let (client, monitor, events) = monitoring(&gw, "US:LIVE").await;

    reload_pvlist(&gw, ".* ALLOW\nUS:LIVE DENY\n");
    assert_denied("US:LIVE", monitor, events).await;
    client
        .pvget_full("US:LIVE")
        .await
        .expect_err("a GET of the denied name");
}

/// An ACF that revokes READ ends the monitor open on a PV whose upstream
/// never posts again.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_acf_revoking_read_ends_a_quiet_monitor() {
    let (_us, us_addr, _pv) = spawn_upstream("US:QUIET", 1.5);
    let (gw, _dir) = gateway_with_pvlist(us_addr, ".* ALLOW\n").await;
    let (_client, monitor, events) = monitoring(&gw, "US:QUIET").await;

    gw.source()
        .set_acf(Some(
            epics_base_rs::server::access_security::parse_acf(
                "UAG(none) { nobody }\nASG(DEFAULT) {\n RULE(1, READ) { UAG(none) }\n}\n",
            )
            .unwrap(),
        ))
        .await;
    assert_denied("US:QUIET", monitor, events).await;
}

/// A reload that allows a name the gateway refused serves it. The client
/// asked again is a new one: a refused direct CREATE holds its client off
/// for `DIRECT_RECONNECT_HOLDOFF`, which no reload shortens.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_reload_allowing_a_name_serves_it() {
    let (_us, us_addr, _pv) = spawn_upstream("US:LATER", 6.25);
    let (gw, _dir) = gateway_with_pvlist(us_addr, ".* ALLOW\nUS:LATER DENY\n").await;
    gw.client_config()
        .pvget_full("US:LATER")
        .await
        .expect_err("a GET of the denied name");

    reload_pvlist(&gw, ".* ALLOW\n");
    assert_eq!(
        get_double(
            client_of(gw.report())
                .pvget_full("US:LATER")
                .await
                .expect("served after the reload")
        ),
        6.25
    );
}

/// An `InpClient` whose inputs subscribe but never post.
struct SilentInput;

#[async_trait::async_trait]
impl epics_bridge_rs::acf_inp::InpClient for SilentInput {
    async fn watch(
        &self,
        _name: &str,
        sink: epics_bridge_rs::acf_inp::InpSink,
    ) -> Option<epics_bridge_rs::acf_inp::InpWatch> {
        Some(Box::new(sink))
    }
}

/// A client reaching the gateway before the ACF's `INP*` inputs hold their
/// first readings is held, as C serves no client before `gateAsCa` ends:
/// with an input that never posts it is answered only once the 4 s wait
/// is over, then refused by the CALC rule over the unread input.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_get_before_the_inp_first_readings_is_held_through_the_wait() {
    let (_us, us_addr, _pv) = spawn_upstream("US:HELD", 3.5);
    let dir = tempfile::tempdir().unwrap();
    let acf = dir.path().join("gw.acf");
    std::fs::write(
        &acf,
        "ASG(DEFAULT) {\n INPA(gw:enable)\n RULE(1, READ) { CALC(\"A=1\") }\n}\n",
    )
    .unwrap();
    let client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let mut cfg = gateway_cfg(client);
    cfg.policy = epics_bridge_rs::pva_gateway::GatewayPolicy::load(
        epics_bridge_rs::pva_gateway::PolicyFiles {
            access: Some(acf),
            pvlist: None,
        },
    )
    .await
    .expect("ACF loads");
    cfg.inp_client = Some(Arc::new(SilentInput));
    let started = std::time::Instant::now();
    let gw = PvaGateway::start(&test_reactor(), cfg).expect("gateway start");
    let ds = PvaClient::builder()
        .server_addr(SocketAddr::from(([127, 0, 0, 1], gw.report().tcp_port)))
        .timeout(FACT_BUDGET)
        .build();

    let refused = ds
        .pvget_full("US:HELD")
        .await
        .expect_err("an unread input keeps the CALC false");
    assert!(
        !matches!(refused, epics_pva_rs::error::PvaError::Timeout),
        "the GET was never answered"
    );
    let answered = started.elapsed();
    // not-a-wait: the 4 s first-readings wait (gateAsCa) is the value under test
    let hold = Duration::from_secs(4);
    assert!(
        answered >= hold,
        "answered after {answered:?}, inside the first-readings wait"
    );
}

/// Without an `inp_client` the ACF's `INP*` inputs are read through the
/// upstream client, as p4p reads them through its server's first client,
/// and each update moves the right of the next operation.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn the_acf_inputs_are_read_through_the_upstream_client() {
    let enable = SharedPV::new();
    enable.open(nt_double_desc(), nt_double_value(1.0)).unwrap();
    let gated = SharedPV::new();
    gated.open(nt_double_desc(), nt_double_value(2.5)).unwrap();
    let source = SharedSource::new();
    source.add("US:ENABLE", enable.clone());
    source.add("US:GATED", gated);
    let (_us, us_addr) = spawn_upstream_source(source);
    let dir = tempfile::tempdir().unwrap();
    let acf = dir.path().join("gw.acf");
    std::fs::write(
        &acf,
        "ASG(DEFAULT) {\n INPA(US:ENABLE)\n RULE(1, READ) { CALC(\"A=1\") }\n}\n",
    )
    .unwrap();
    let client = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let mut cfg = gateway_cfg(client);
    cfg.policy = epics_bridge_rs::pva_gateway::GatewayPolicy::load(
        epics_bridge_rs::pva_gateway::PolicyFiles {
            access: Some(acf),
            pvlist: None,
        },
    )
    .await
    .expect("ACF loads");
    let gw = PvaGateway::start(&test_reactor(), cfg).expect("gateway start");
    let ds = client_of(gw.report());

    assert_eq!(
        get_double(
            ds.pvget_full("US:GATED")
                .await
                .expect("A=1 grants the read")
        ),
        2.5
    );
    enable.try_post(nt_double_value(0.0));
    tokio::time::timeout(FACT_BUDGET, async {
        while ds.pvget_full("US:GATED").await.is_ok() {
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    })
    .await
    .expect("A=0 refuses the read");
}

/// How [`MonitorSetupSource`] answers a monitor.
#[derive(Clone, Copy)]
enum MonitorSetup {
    /// Refuses it at INIT.
    Refused,
    /// Opens it and ends it before posting anything.
    FinishedAtOnce,
    /// Leaves it unanswered, as a source declining it for good does: the
    /// server answers with pvxs's `Monitor Create implied error`.
    Unanswered,
}

struct MonitorSetupSource {
    setup: MonitorSetup,
    opens: Arc<std::sync::atomic::AtomicUsize>,
}

impl ChannelSource for MonitorSetupSource {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec!["US:SETUP".into()]
    }
    async fn has_pv(&self, n: &[u8]) -> bool {
        n == b"US:SETUP"
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(nt_double_desc())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(nt_double_value(1.0))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::denied("read-only fixture"))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(
        &self,
        _: &[u8],
    ) -> Option<epics_pva_rs::server_native::MonitorStream<PvField>> {
        None
    }
    async fn subscribe_seeded(
        &self,
        _: AccessChecked,
        _: ChannelContext,
        _: epics_pva_rs::server_native::MonitorOptions,
    ) -> epics_pva_rs::server_native::source::MonitorOpen<epics_pva_rs::server_native::MonitorUpdate>
    {
        self.opens
            .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        match self.setup {
            MonitorSetup::Refused => Err(OpError::remote(epics_pva_rs::proto::Status::error(
                "monitor refused upstream",
            ))),
            MonitorSetup::FinishedAtOnce => {
                let (_ended, updates) = epics_base_rs::runtime::sync::mpsc::channel(1);
                Ok(Some(
                    epics_pva_rs::server_native::source::SubscriptionSeed {
                        initial: None,
                        updates: updates.into(),
                        on_start: None,
                        rights: epics_pva_rs::server_native::source::RightsChanges::Polled,
                        judge: None,
                    },
                ))
            }
            MonitorSetup::Unanswered => Ok(None),
        }
    }
}

/// Two downstream monitors, one after the other, on an upstream answering
/// each monitor with `setup`: each is refused at its INIT with the error the
/// downstream client sees, and each opens an upstream monitor of its own.
async fn downstream_monitors_refused(setup: MonitorSetup) -> Vec<epics_pva_rs::error::PvaError> {
    let opens = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let (_us_server, us_addr) = spawn_upstream_source(MonitorSetupSource {
        setup,
        opens: opens.clone(),
    });
    let upstream = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw = PvaGateway::start(&test_reactor(), gateway_cfg(upstream)).expect("gateway start");
    let mut refusals = Vec::new();
    for n in 1..=2 {
        let client = gw.client_config();
        let ended = tokio::time::timeout(
            FACT_BUDGET,
            client.pvmonitor_events("US:SETUP", None, MonitorEventMask::default(), |_| {}),
        )
        .await
        .expect("the downstream monitor is answered");
        refusals.push(ended.expect_err("the downstream monitor is refused"));
        assert_eq!(
            opens.load(std::sync::atomic::Ordering::Relaxed),
            n,
            "each downstream monitor opens its own upstream monitor"
        );
    }
    refusals
}

fn remote_message(error: &epics_pva_rs::error::PvaError) -> Option<&str> {
    match error {
        epics_pva_rs::error::PvaError::RemoteError(status) => status.message(),
        _ => None,
    }
}

/// A monitor the upstream refuses is refused at the downstream INIT with the
/// upstream's own error, as p4p answers the monitors waiting on a failed
/// upstream setup with it (`pvxs_gw.cpp:697-719`).
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_the_upstream_refuses_is_refused_downstream_with_its_error() {
    for refusal in downstream_monitors_refused(MonitorSetup::Refused).await {
        assert_eq!(
            remote_message(&refusal),
            Some("monitor refused upstream"),
            "{refusal:?}"
        );
    }
}

/// A monitor whose upstream source leaves each setup unanswered is refused at
/// the downstream INIT with the upstream's error after one retry, long before
/// the gateway's wait ends: the status is pvxs's for a setup its source
/// declined for good as well as for one a full TX buffer deferred.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_the_upstream_leaves_unanswered_is_refused_after_one_retry() {
    let opens = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let (_us_server, us_addr) = spawn_upstream_source(MonitorSetupSource {
        setup: MonitorSetup::Unanswered,
        opens: opens.clone(),
    });
    let upstream = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let cfg = PvaGatewayConfig {
        connect_timeout: FACT_BUDGET,
        ..gateway_cfg(upstream)
    };
    let gw = PvaGateway::start(&test_reactor(), cfg).expect("gateway start");
    let ended = tokio::time::timeout(
        FACT_BUDGET / 2,
        gw.client_config()
            .pvmonitor_events("US:SETUP", None, MonitorEventMask::default(), |_| {}),
    )
    .await
    .expect("the downstream monitor is refused before the gateway's wait ends");
    let refusal = ended.expect_err("the downstream monitor is refused");
    assert_eq!(
        remote_message(&refusal),
        Some("Monitor Create implied error"),
        "{refusal:?}"
    );
    assert_eq!(opens.load(std::sync::atomic::Ordering::Relaxed), 2);
}

/// A monitor whose upstream monitor finishes right after its INIT is
/// accepted gets INIT OK and then FINISH, as p4p connects its setups on the
/// upstream INIT (`pvxs_gw.cpp:737-756`) and finishes them on the upstream's
/// `Finished` (`:626-641`).
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_whose_upstream_finishes_at_once_is_finished() {
    let (_us_server, us_addr) = spawn_upstream_source(MonitorSetupSource {
        setup: MonitorSetup::FinishedAtOnce,
        opens: Arc::default(),
    });
    let upstream = Arc::new(
        PvaClient::builder()
            .server_addr(us_addr)
            .timeout(FACT_BUDGET)
            .build(),
    );
    let gw = PvaGateway::start(&test_reactor(), gateway_cfg(upstream)).expect("gateway start");
    for _ in 0..2 {
        let events = Arc::new(std::sync::Mutex::new(Vec::new()));
        let log = events.clone();
        let ended = tokio::time::timeout(
            FACT_BUDGET,
            gw.client_config().pvmonitor_events(
                "US:SETUP",
                None,
                MonitorEventMask::default(),
                move |event| log.lock().unwrap().push(event),
            ),
        )
        .await
        .expect("the downstream monitor is answered");
        assert!(ended.is_ok(), "the downstream INIT is accepted: {ended:?}");
        let events = events.lock().unwrap();
        assert!(matches!(events[..], [MonitorEvent::Finished]), "{events:?}");
    }
}

/// An op of alice's whose INIT brought `pv_request`.
fn alice_with(pv_request: Option<PvField>) -> ChannelContext {
    ChannelContext {
        peer: SocketAddr::from(([127, 0, 0, 1], 0)),
        creds: Arc::new(epics_pva_rs::server_native::config::ClientCredentials {
            account: "alice".into(),
            method: "ca".into(),
            host: "127.0.0.1".into(),
            authority: String::new(),
            roles: Vec::new(),
        }),
        pv_request: pv_request.map(Into::into),
        log: Default::default(),
    }
}

/// Every way an RPC goes through a [`GatewayChannelSource`]: from a
/// downstream client, through the audit layer too, and without a peer.
struct RpcPaths {
    source: GatewayChannelSource,
    clients: [(&'static str, PvaClient); 2],
    _servers: [PvaServer; 2],
    audited: Arc<std::sync::Mutex<Vec<epics_bridge_rs::pva_gateway::AuditEvent>>>,
}

impl RpcPaths {
    const ALL: [&'static str; 3] = ["unaudited", "audited", "no peer"];

    fn new(upstream: PvaClient, rpc_timeout: Duration) -> Self {
        use epics_bridge_rs::pva_gateway::ClosureAudit;
        use epics_bridge_rs::pva_gateway::middleware::{AuditLayer, Layer};
        let cache = ChannelCache::new(
            test_reactor(),
            Arc::new(upstream),
            Period::new(FACT_BUDGET).unwrap(),
        );
        let mut source = GatewayChannelSource::new(cache);
        source.rpc_timeout = rpc_timeout;
        let audited = Arc::new(std::sync::Mutex::new(Vec::new()));
        let rows = audited.clone();
        let audit =
            AuditLayer::new(ClosureAudit(move |ev| rows.lock().unwrap().push(ev))).with_rpc();
        let servers = [
            PvaServer::start(Arc::new(source.clone()), PvaServerConfig::isolated()).unwrap(),
            PvaServer::start(
                Arc::new(audit.layer(source.clone())),
                PvaServerConfig::isolated(),
            )
            .unwrap(),
        ];
        let client = |server: &PvaServer| {
            PvaClient::builder()
                .server_addr(server.tcp_addr())
                .timeout(FACT_BUDGET)
                .build()
        };
        Self {
            source,
            clients: [
                ("unaudited", client(&servers[0])),
                ("audited", client(&servers[1])),
            ],
            _servers: servers,
            audited,
        }
    }

    async fn call(&self, path: &str, pv: &str) -> Result<RpcReply, String> {
        let (desc, value) = (nt_double_desc(), nt_double_value(1.0));
        match self.clients.iter().find(|(name, _)| *name == path) {
            Some((_, client)) => client
                .pvrpc(pv, &desc, &value)
                .await
                .map_err(|e| e.to_string()),
            None => self
                .source
                .rpc(pv.as_bytes(), desc, value)
                .await
                .map_err(|e| e.message),
        }
    }

    /// `SLOW_RPC` for a peer whose RPC INIT brought `pv_request`.
    async fn call_as_alice(
        &self,
        pv_request: Option<PvField>,
        desc: FieldDesc,
        value: PvField,
    ) -> Result<RpcReply, String> {
        let checked = self
            .source
            .access()
            .check(SLOW_RPC, "127.0.0.1", "alice", "ca", "")
            .await;
        self.source
            .rpc_checked(checked, desc, value, alice_with(pv_request))
            .await
            .map_err(|e| e.message)
    }
}

const SLOW_RPC: &str = "GW:RPC:SLOW";
const SILENT_RPC: &str = "GW:RPC:SILENT";

/// An upstream whose `GW:RPC:SLOW` reports each call and answers it once
/// `answer` lets it, and whose `GW:RPC:SILENT` never answers.
fn rpc_upstream() -> (
    PvaServer,
    epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<()>,
    Arc<tokio::sync::Notify>,
) {
    let source = SharedSource::new();
    let answer = Arc::new(tokio::sync::Notify::new());
    let (called, calls) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let slow = SharedPV::new();
    slow.open(nt_double_desc(), nt_double_value(0.0)).unwrap();
    let answered = answer.clone();
    slow.on_rpc_async(move |_, desc, value| {
        let (called, answered) = (called.clone(), answered.clone());
        async move {
            let _ = called.send(());
            answered.notified().await;
            Ok((desc, value))
        }
    });
    source.add(SLOW_RPC, slow);
    let silent = SharedPV::new();
    silent.open(nt_double_desc(), nt_double_value(0.0)).unwrap();
    silent.on_rpc_async(|_, _, _| std::future::pending::<Result<RpcReply, String>>());
    source.add(SILENT_RPC, silent);
    let server = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).unwrap();
    (server, calls, answer)
}

/// An audit sink that opts into more than PUTs gets the rows of both gateways'
/// other operations, with the peer that asked.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_gateway_audits_the_operations_its_sink_asks_for() {
    use epics_bridge_rs::pva_gateway::{AuditEvent, AuditEventKind, AuditSink};

    struct GetsAndRpcs(epics_base_rs::runtime::sync::mpsc::UnboundedSender<AuditEvent>);
    impl AuditSink for GetsAndRpcs {
        fn record(&self, event: AuditEvent) {
            let _ = self.0.send(event);
        }
        fn audits(&self, event: AuditEventKind) -> bool {
            matches!(event, AuditEventKind::Get | AuditEventKind::Rpc)
        }
    }

    let source = SharedSource::new();
    let pv = SharedPV::build_mailbox();
    pv.open(nt_double_desc(), nt_double_value(1.0)).unwrap();
    pv.on_rpc(|_, desc, value| Ok((desc, value)));
    source.add("AUDITED:PV", pv);
    let (us, us_addr) = spawn_upstream_source(source);
    let upstream = || {
        Arc::new(
            PvaClient::builder()
                .server_addr(us_addr)
                .timeout(FACT_BUDGET)
                .build(),
        )
    };
    let (sent, mut rows) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let sink: Arc<dyn AuditSink> = Arc::new(GetsAndRpcs(sent));

    let mut cfg = gateway_cfg(upstream());
    cfg.audit = Some(sink.clone());
    let single = PvaGateway::start(&test_reactor(), cfg).expect("gateway start");
    let multi = MultiTenantPvaGatewayBuilder::new()
        .add_upstream("U", upstream())
        .add_downstream("d", PvaServerConfig::isolated(), &["U"], None)
        .downstream_access(None, false, Some(sink))
        .connect_timeout(FACT_BUDGET)
        .start(&test_reactor())
        .expect("multi-tenant start");

    for (label, port) in [
        ("single-tenant", single.report().tcp_port),
        (
            "multi-tenant",
            multi.downstream("d").unwrap().tcp_addr().port(),
        ),
    ] {
        let alice = peer(SocketAddr::from(([127, 0, 0, 1], port)), "alice");
        alice.pvget("AUDITED:PV").await.expect("GET");
        alice.pvput("AUDITED:PV", "2").await.expect("PUT");
        alice
            .pvrpc("AUDITED:PV", &nt_double_desc(), &nt_double_value(3.0))
            .await
            .expect("RPC");
        // The RPC is the last operation, so its row ends the ones to expect;
        // the client's own readback before a PUT may add a GET.
        let mut kinds = Vec::new();
        while kinds.last() != Some(&AuditEventKind::Rpc) {
            let row = tokio::time::timeout(FACT_BUDGET, rows.recv())
                .await
                .unwrap_or_else(|_| panic!("{label}: no RPC row after {kinds:?}"))
                .expect("the sink lives");
            assert_eq!(row.pv, "AUDITED:PV", "{label}");
            assert_eq!(row.user, "alice", "{label}");
            kinds.push(row.event);
        }
        for kind in [AuditEventKind::Get, AuditEventKind::Put] {
            assert!(kinds.contains(&kind), "{label}: no {kind:?} in {kinds:?}");
        }
    }
    drop(us);
}

/// An RPC that outlasts the upstream client's own operation timeout is
/// answered: `rpc_timeout` is its only limit.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_rpc_slower_than_the_upstream_clients_timeout_is_answered() {
    let (us, mut calls, answer) = rpc_upstream();
    let upstream = || {
        PvaClient::builder()
            .server_addr(us.tcp_addr())
            // not-a-wait: the client timeout the RPC has to outlast.
            .timeout(Duration::from_millis(300))
            .build()
    };
    let paths = Arc::new(RpcPaths::new(upstream(), FACT_BUDGET));
    let witness = upstream();
    for path in RpcPaths::ALL {
        let caller = paths.clone();
        let call = tokio::spawn(async move { caller.call(path, SLOW_RPC).await });
        tokio::time::timeout(FACT_BUDGET, calls.recv())
            .await
            .unwrap_or_else(|_| panic!("{path}: the RPC reaches the upstream"));
        // An op started after this one times out, so this one has outlived
        // the client's own timeout.
        let expired = witness
            .pvrpc(SILENT_RPC, &nt_double_desc(), &nt_double_value(1.0))
            .await;
        assert!(
            matches!(expired, Err(epics_pva_rs::error::PvaError::Timeout)),
            "{expired:?}"
        );
        answer.notify_one();
        let reply = call.await.unwrap();
        assert!(
            matches!(&reply, Ok(epics_pva_rs::pvdata::RpcReply::Value(_, value)) if *value == nt_double_value(1.0)),
            "{path}: {reply:?}"
        );
    }
    let audited = paths.audited.lock().unwrap();
    assert!(
        audited
            .iter()
            .all(|ev| ev.result == epics_bridge_rs::pva_gateway::AuditResult::Ok)
            && audited.len() == 1,
        "{audited:?}"
    );
}

/// An unanswered RPC is refused at `rpc_timeout`, which the upstream
/// client's longer timeout does not extend.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_rpc_past_rpc_timeout_is_refused() {
    let (us, _calls, _answer) = rpc_upstream();
    let upstream = PvaClient::builder()
        .server_addr(us.tcp_addr())
        .timeout(FACT_BUDGET * 2)
        .build();
    let paths = RpcPaths::new(upstream, Duration::from_millis(300));
    let refusal = format!("upstream rpc timeout for {SILENT_RPC}");
    for path in RpcPaths::ALL {
        let reply = tokio::time::timeout(FACT_BUDGET, paths.call(path, SILENT_RPC))
            .await
            .unwrap_or_else(|_| panic!("{path}: refused at rpc_timeout"));
        assert!(
            matches!(&reply, Err(message) if message.contains(&refusal)),
            "{path}: {reply:?}"
        );
    }
    let audited = paths.audited.lock().unwrap();
    assert!(
        matches!(&audited[..], [ev] if ev.result
            == epics_bridge_rs::pva_gateway::AuditResult::Failed
            && ev.error == refusal),
        "{audited:?}"
    );
}

/// The time an RPC's upstream channel takes to connect counts in
/// `rpc_timeout`: a server that never speaks holds the RPC no longer.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_rpc_on_an_upstream_that_never_connects_ends_at_rpc_timeout() {
    let mute = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let upstream = PvaClient::builder()
        .server_addr(mute.local_addr().unwrap())
        .timeout(FACT_BUDGET * 2)
        .build();
    let paths = RpcPaths::new(upstream, Duration::from_millis(300));
    let reply = tokio::time::timeout(FACT_BUDGET, paths.call("no peer", SILENT_RPC))
        .await
        .expect("refused at rpc_timeout");
    assert_eq!(
        reply.err(),
        Some(format!("upstream rpc timeout for {SILENT_RPC}"))
    );
}

/// The next frame `from` sends, header and payload, or `None` at its end.
async fn next_frame(from: &mut tokio::net::tcp::OwnedReadHalf) -> Option<Vec<u8>> {
    use tokio::io::AsyncReadExt;
    let mut frame = vec![0u8; 8];
    from.read_exact(&mut frame).await.ok()?;
    let size: [u8; 4] = frame[4..].try_into().unwrap();
    let size = match (frame[2] & 0x01 != 0, frame[2] & 0x80 != 0) {
        (true, _) => 0,
        (false, true) => u32::from_be_bytes(size),
        (false, false) => u32::from_le_bytes(size),
    };
    frame.resize(8 + size as usize, 0);
    from.read_exact(&mut frame[8..]).await.ok()?;
    Some(frame)
}

fn is_app(frame: &[u8], command: epics_pva_rs::proto::Command) -> bool {
    frame[2] & 0x01 == 0 && frame[3] == command.code()
}

/// Forwards connections to `upstream` and reports the pvRequest bytes of
/// each RPC INIT a client sends over them.
async fn rpc_init_recorder(
    upstream: SocketAddr,
) -> (
    SocketAddr,
    epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<Vec<u8>>,
) {
    use epics_pva_rs::proto::Command;
    use tokio::io::AsyncWriteExt;
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let (init, inits) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    tokio::spawn(async move {
        while let Ok((down, _)) = listener.accept().await {
            let init = init.clone();
            tokio::spawn(async move {
                let up = tokio::net::TcpStream::connect(upstream).await.unwrap();
                let (mut from_up, mut to_up) = up.into_split();
                let (mut from_down, mut to_down) = down.into_split();
                tokio::spawn(async move {
                    let _ = tokio::io::copy(&mut from_up, &mut to_down).await;
                });
                while let Some(frame) = next_frame(&mut from_down).await {
                    // sid, ioid, subcommand, then an INIT's pvRequest.
                    if is_app(&frame, Command::Rpc) && frame[16] & 0x08 != 0 {
                        let _ = init.send(frame[17..].to_vec());
                    }
                    to_up.write_all(&frame).await.unwrap();
                }
            });
        }
    });
    (addr, inits)
}

/// Forwards connections to `upstream`, and has the channel of the first RPC
/// INIT destroyed in the very write that answers that INIT.
async fn first_rpc_channel_destroyer(upstream: SocketAddr) -> SocketAddr {
    use epics_pva_rs::proto::Command;
    use tokio::io::AsyncWriteExt;
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        let mut destroys = true;
        while let Ok((down, _)) = listener.accept().await {
            let up = tokio::net::TcpStream::connect(upstream).await.unwrap();
            let (mut from_up, mut to_up) = up.into_split();
            let (mut from_down, mut to_down) = down.into_split();
            tokio::spawn(async move {
                let _ = tokio::io::copy(&mut from_down, &mut to_up).await;
            });
            let mut destroys = std::mem::take(&mut destroys);
            tokio::spawn(async move {
                // sid, cid
                let mut channel = Vec::new();
                while let Some(mut frame) = next_frame(&mut from_up).await {
                    if is_app(&frame, Command::CreateChannel) {
                        channel = [&frame[12..16], &frame[8..12]].concat();
                    }
                    if is_app(&frame, Command::Rpc) && std::mem::take(&mut destroys) {
                        let size = match frame[2] & 0x80 != 0 {
                            true => 8u32.to_be_bytes(),
                            false => 8u32.to_le_bytes(),
                        };
                        let head = [frame[0], frame[1], frame[2]];
                        frame.extend(head);
                        frame.push(Command::DestroyChannel.code());
                        frame.extend(size);
                        frame.extend(&channel);
                    }
                    if to_down.write_all(&frame).await.is_err() {
                        return;
                    }
                }
            });
        }
    });
    addr
}

/// An RPC whose upstream channel is lost between the INIT's answer and the
/// argument is opened anew, and runs once. This holds the client alone, as the
/// proxy ends the channel: that a server asks its source at the INIT is held by
/// `an_operation_ahead_of_a_moved_channels_close_runs_on_the_new_upstream`.
// One thread: the client reads the answer and the loss before the RPC goes on.
#[tokio::test]
async fn an_rpc_whose_channel_is_lost_before_its_argument_is_opened_anew() {
    let (us, mut calls, answer) = rpc_upstream();
    let (recorder, mut inits) = rpc_init_recorder(us.tcp_addr()).await;
    let upstream = PvaClient::builder()
        .server_addr(first_rpc_channel_destroyer(recorder).await)
        .timeout(FACT_BUDGET)
        .build();
    let paths = RpcPaths::new(upstream, FACT_BUDGET);
    answer.notify_one();
    paths.call("no peer", SLOW_RPC).await.unwrap();
    assert!(inits.try_recv().is_ok() && inits.try_recv().is_ok());
    assert!(calls.try_recv().is_ok());
    assert!(calls.try_recv().is_err(), "it ran twice");
}

/// An RPC whose downstream sent no pvRequest goes upstream with the very
/// pvRequest bytes a plain `pvrpc` sends, with a peer and without one.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_rpc_without_a_pv_request_sends_what_pvrpc_sends() {
    let (us, _calls, answer) = rpc_upstream();
    let (addr, mut inits) = rpc_init_recorder(us.tcp_addr()).await;
    let upstream = || {
        PvaClient::builder()
            .server_addr(addr)
            .timeout(FACT_BUDGET)
            .build()
    };
    let (desc, value) = (nt_double_desc(), nt_double_value(1.0));
    answer.notify_one();
    upstream().pvrpc(SLOW_RPC, &desc, &value).await.unwrap();
    let plain = inits.recv().await.unwrap();

    let paths = RpcPaths::new(upstream(), FACT_BUDGET);
    answer.notify_one();
    paths.call("no peer", SLOW_RPC).await.unwrap();
    assert_eq!(inits.recv().await.unwrap(), plain, "without a peer");

    answer.notify_one();
    paths.call_as_alice(None, desc, value).await.unwrap();
    assert_eq!(inits.recv().await.unwrap(), plain, "for a peer");
}

/// A pvRequest or argument whose value is not of the type it declares is
/// refused at the gateway, not sent as that type's default.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_rpc_value_not_of_its_declared_type_is_refused() {
    let (us, mut calls, answer) = rpc_upstream();
    let upstream = PvaClient::builder()
        .server_addr(us.tcp_addr())
        .timeout(FACT_BUDGET)
        .build();
    let paths = RpcPaths::new(upstream, FACT_BUDGET);
    let string = PvField::Scalar(ScalarValue::String("abc".into()));
    let mut not_a_double = PvStructure::new("");
    not_a_double.set(
        "arg",
        PvField::Variant(Box::new(epics_pva_rs::pvdata::VariantValue {
            desc: Some(FieldDesc::Scalar(ScalarType::Double)),
            value: string.clone(),
        })),
    );
    let mut request = PvStructure::new("");
    request.set("arg", string.clone());
    let (desc, value) = (nt_double_desc(), nt_double_value(1.0));
    let double = FieldDesc::Scalar(ScalarType::Double);

    let mut refused = |what: &str, reply: Result<RpcReply, String>| {
        assert!(
            matches!(&reply, Err(message) if message.contains(what)),
            "{what}: {reply:?}"
        );
        assert!(calls.try_recv().is_err(), "{what} reached the upstream");
    };

    // One forwarded by mistake is answered, not waited on.
    answer.notify_one();
    let bad = Some(PvField::Structure(not_a_double));
    let reply = paths.call_as_alice(bad, desc.clone(), value.clone()).await;
    refused("pvRequest", reply);
    let reply = paths
        .call_as_alice(None, double.clone(), string.clone())
        .await;
    refused("argument", reply);
    let reply = paths.source.rpc(SLOW_RPC.as_bytes(), double, string).await;
    refused("argument", reply.map_err(|e| e.message));
    paths
        .call_as_alice(Some(PvField::Structure(request)), desc, value)
        .await
        .expect("a pvRequest of its own type is forwarded");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_running_gateway_ends_at_its_interrupter() {
    let us = PvaServer::isolated(Arc::new(SharedSource::new())).expect("upstream");
    let upstream = PvaClient::builder().server_addr(us.tcp_addr()).build();
    let gw = PvaGateway::start(&test_reactor(), gateway_cfg(Arc::new(upstream))).expect("gateway");
    let interrupter = gw.interrupter();
    let run = tokio::spawn(gw.run());
    interrupter.interrupt();
    tokio::time::timeout(FACT_BUDGET, run)
        .await
        .expect("run ends")
        .unwrap()
        .expect("run");
}
